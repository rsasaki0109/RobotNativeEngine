//! The robot on its board, and the forces on both.

use crate::course::Course;
use crate::pose;
use crate::snow::{self, Board, WIDTH_M};
use g1_parkour::plant::{Plant, State, CONTROL_HZ, PHYSICS_STEPS};
use g1_parkour::vault::{add_contact_shapes, GUARDS};
use g1_parkour::walk::{FEET, SOLE_MIDDLE};
use rne_ecs::Entity;
use rne_math::{Mat3, Quat, Vec3};
use rne_physics::{FixedJointDesc, RigidBody};
use rne_wbc::{WholeBodyConfig, WholeBodyController};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

const NAME: &str = "board";
/// From the board's base to the soles: board and bindings.
pub(crate) const THICK_M: f64 = 0.04;
/// From the middle of the board to each foot; the left one is in front.
pub(crate) const STANCE_M: f64 = 0.22;
/// Center of mass over the base.
pub(crate) const TALL_M: f64 = 0.62;
/// Half of the air's density times the area that the robot shows it.
const DRAG_NS2_M2: f64 = 0.25;

/// Frame of a robot's link that is z-up and looks to `ahead`.
pub(crate) fn facing(ahead: Vec3, up: Vec3) -> Quat {
    let left = up.cross(ahead).normalize();
    let ahead = left.cross(up);
    Quat::from_mat3(&Mat3::from_cols(ahead, left, up))
}

/// The robot with its feet on the board, and what it has in mind.
#[allow(missing_debug_implementations)] // It holds a whole simulation.
pub(crate) struct Rider {
    pub(crate) plant: Plant,
    board: Entity,
    pub(crate) controller: WholeBodyController,
    pub(crate) flier: WholeBodyController,
    /// Joint angles that it stands with.
    pub(crate) stand: Vec<f64>,
    /// The side of the turn that it is in, how many it has ended, and how much
    /// of the tightest turn it makes.
    pub(crate) aim: f64,
    pub(crate) turned: usize,
    pub(crate) share: f64,
    /// Control steps since the snow last touched the board.
    air: u64,
    /// Whether the next jump is a flip, how far around the board is, and how
    /// high the center of mass is over the soles in it.
    pub(crate) flips: bool,
    pub(crate) spun: f64,
    pub(crate) tall: f64,
    /// Where the board pointed as the trunk last followed it.
    pub(crate) looks: Vec3,
    /// Largest share of its limit that a motor gave.
    pub(crate) torque_share: f64,
}

/// The scene with the robot and the board, not yet put together.
fn scene() -> (Plant, Entity) {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let robot = root.join("assets/robots/unitree_g1_fused.rne.robot.toml");
    let dir = root.join("target/g1-snowboard-scenes");
    std::fs::create_dir_all(&dir).expect("a place for the scene");
    static SCENES: AtomicU32 = AtomicU32::new(0);
    let number = SCENES.fetch_add(1, Ordering::Relaxed);
    let file = dir.join(format!("{}-{number}.rne.scene.toml", std::process::id()));
    let shape = format!(
        "{{ shape = \"box\", size_m = [{}, 0.012, {WIDTH_M}]",
        snow::LENGTH_M + 0.3
    );
    let text = format!(
            "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 177\n\n[ground]\nenabled = false\n\n[[robots]]\npath = \"{}\"\n\n\
             [[objects]]\nname = \"{NAME}\"\ntranslation_m = [0.0, 0.0, 0.0]\nbody_type = \"dynamic\"\nmass_kg = {}\n\
             visual = {shape}, color_rgba = [0.1, 0.8, 0.7, 1.0] }}\ncollision = {shape} }}\nfriction = 0.1\n",
            robot.display(),
            snow::MASS_KG
        );
    std::fs::write(&file, text).expect("write the scene");
    let mut plant = Plant::load_at(&file, CONTROL_HZ * PHYSICS_STEPS as f64);
    std::fs::remove_file(&file).expect("remove the scene");
    add_contact_shapes(&mut plant, &GUARDS);
    let world = plant.sim.world_mut();
    let mut names = world.query::<(Entity, &rne_ecs::Name)>();
    let board = names
        .iter(world)
        .find(|(_, name)| name.0 == NAME)
        .expect("board")
        .0;
    let link = rne_robot::Link {
        robot: board,
        name: NAME.into(),
    };
    world.entity_mut(board).insert(link);
    (plant, board)
}

/// Puts the feet on the board where the course begins; gives where it is and
/// the joint angles.
fn mount(plant: &mut Plant, board: Entity, course: &Course) -> Vec<f64> {
    // Everything is posed with the board where it was loaded, and the snow
    // is taken from there.
    let normal = course.normal(0.0);
    let nose = (Vec3::X - normal * normal.x).normalize();
    let toes = nose.cross(normal);
    let turned = Quat::from_mat3(&Mat3::from_cols(nose, normal, toes));
    let at = Vec3::new(0.0, course.height(0.0), 0.0) + normal * -0.008;
    let sole = |foot: usize| {
        let along = if foot == 0 { STANCE_M } else { -STANCE_M };
        at + turned * Vec3::new(along, THICK_M, 0.0)
    };
    let foot = facing(toes, normal);
    let com = at + normal * TALL_M;
    plant.displace(0, Vec3::Y * 5.0);
    let slack = vec![vec![0.0; plant.bodies[0].joints.len()]];
    plant.step_parts(&slack, 1);
    let q = pose::stand(
        &plant.bodies[0],
        [(sole(0), foot), (sole(1), foot)],
        com,
        facing(toes, Vec3::Y),
    );
    let names = plant.bodies[0].joints.clone();
    let set: Vec<(&str, f64)> = names
        .iter()
        .map(String::as_str)
        .zip(q[6..].iter().copied())
        .collect();
    assert!(plant.sim.set_joint_positions(&set));
    let wanted = plant.bodies[0]
        .state_at(q.clone(), vec![0.0; q.len()])
        .motions[0]
        .world_transform;
    let pelvis = plant.state(0).motions[0].world_transform;
    let base = plant.bodies[0]
        .model
        .kinematic()
        .link_name(0)
        .expect("base")
        .to_string();
    let turn = (wanted.rotation * pelvis.rotation.inverse()).to_scaled_axis();
    assert!(plant.sim.tilt_named_body_rad(&base, turn.to_array()));
    plant.displace(0, wanted.translation - pelvis.translation);
    plant.step_parts(&slack, 1);
    let world = plant.sim.world_mut();
    world
        .entity_mut(board)
        .insert(rne_world::Transform3::from_translation_rotation(at, turned));
    for (foot, name) in FEET.iter().enumerate() {
        let along = if foot == 0 { STANCE_M } else { -STANCE_M };
        let link = plant.bodies[0].link(name);
        let relative = turned.inverse() * facing(toes, normal);
        if foot == 0 {
            world.entity_mut(board).insert(FixedJointDesc {
                parent: link,
                anchor_parent_m: SOLE_MIDDLE,
                anchor_child_m: Vec3::new(along, THICK_M, 0.0),
                relative_rotation: relative.inverse(),
            });
            continue;
        }
        world.entity_mut(link).insert(FixedJointDesc {
            parent: board,
            anchor_parent_m: Vec3::new(along, THICK_M, 0.0),
            anchor_child_m: SOLE_MIDDLE,
            relative_rotation: relative,
        });
    }
    q[6..].to_vec()
}

impl Rider {
    pub(crate) fn new(course: &Course) -> Self {
        let (mut plant, board) = scene();
        let stand = mount(&mut plant, board, course);
        let config = WholeBodyConfig {
            posture_weight: 1.0,
            torque_limits_nm: Some(plant.bodies[0].torque_limit_nm.clone()),
            enforce_torque_limits: true,
            ..WholeBodyConfig::default()
        };
        Self {
            flier: WholeBodyController::new(WholeBodyConfig {
                com_weight: 0.0,
                // The bindings hold it both ways.
                enforce_contact_cones: false,
                force_regularization: 1.0e-5,
                ..config.clone()
            }),
            controller: WholeBodyController::new(WholeBodyConfig {
                com_weight: 1.0e4,
                enforce_contact_cones: true,
                force_regularization: 1.0e-3,
                ..config
            }),
            plant,
            board,
            stand,
            aim: 0.0,
            turned: 0,
            share: 0.0,
            air: 0,
            flips: false,
            spun: 0.0,
            tall: TALL_M,
            looks: Vec3::ZERO,
            torque_share: 0.0,
        }
    }

    pub(crate) fn board(&self) -> Board {
        let body = self
            .plant
            .sim
            .world()
            .get::<RigidBody>(self.board)
            .expect("board");
        let pose = self.plant.sim.named_transform(NAME).expect("board");
        Board {
            at: pose.translation,
            turned: pose.rotation,
            velocity: body.linear_velocity_m_s,
            spin: body.angular_velocity_rad_s,
        }
    }

    /// Angular momentum of robot and board about their common middle along an
    /// axis, and inertia.
    pub(crate) fn whirl(&self, state: &State, board: &Board, axis: Vec3) -> (f64, f64) {
        let body = &self.plant.bodies[0];
        let mut parts = Vec::new();
        for (link, motion) in state.motions.iter().enumerate() {
            let inertia = body.model.link_inertia(link).expect("link");
            if inertia.mass_kg == 0.0 {
                continue;
            }
            let turn = motion.world_transform.rotation;
            let arm = turn * inertia.center_of_mass_m;
            let spin = motion.angular_velocity_world_rad_s;
            let own = turn
                * (Mat3::from_cols_array_2d(&inertia.inertia_about_com_kg_m2)
                    * (turn.inverse() * spin));
            let round = axis.dot(
                turn * (Mat3::from_cols_array_2d(&inertia.inertia_about_com_kg_m2)
                    * (turn.inverse() * axis)),
            );
            parts.push((
                inertia.mass_kg,
                motion.world_transform.translation + arm,
                motion.linear_velocity_world_m_s + spin.cross(arm),
                own.dot(axis),
                round,
            ));
        }
        let i = snow::MASS_KG / 12.0 * snow::LENGTH_M.powi(2);
        parts.push((
            snow::MASS_KG,
            board.at,
            board.velocity,
            board.spin.dot(axis) * i,
            i,
        ));
        let mass: f64 = parts.iter().map(|part| part.0).sum();
        let mid = parts
            .iter()
            .fold(Vec3::ZERO, |sum, part| sum + part.1 * part.0)
            / mass;
        let goes = parts
            .iter()
            .fold(Vec3::ZERO, |sum, part| sum + part.2 * part.0)
            / mass;
        parts.iter().fold((0.0, 0.0), |(l, i), part| {
            let arm = part.1 - mid;
            (
                l + part.3 + part.0 * arm.cross(part.2 - goes).dot(axis),
                i + part.4 + part.0 * (arm - axis * arm.dot(axis)).length_squared(),
            )
        })
    }

    /// Rides on for one control step, pushed aside with so much force. Gives
    /// what it was like at the start of it.
    pub(crate) fn step(&mut self, course: &Course, pushed_n: f64) -> State {
        let state = self.plant.state(0);
        let board = self.board();
        if snow::hold(&board, course).load > 0.0 {
            self.air = 0;
        } else {
            self.air += 1;
        }
        let torque = if self.air > 5 || course.past_lip(board.at.x, 0.7) {
            self.fly(&state, &board, course)
        } else {
            self.ride(&state, &board, course)
        };
        for (torque, limit) in torque.iter().zip(&self.plant.bodies[0].torque_limit_nm) {
            self.torque_share = self.torque_share.max(torque.abs() / limit);
        }
        let torque = [torque];
        for _ in 0..PHYSICS_STEPS {
            let board = self.board();
            let hold = snow::hold(&board, course);
            let air = -board.velocity * board.velocity.length() * DRAG_NS2_M2 + Vec3::Z * pushed_n;
            let sim = &mut self.plant.sim;
            assert!(sim.apply_named_link_wrench(NAME, board.at, hold.force, hold.moment));
            assert!(sim.apply_named_link_wrench("torso_link", state.com, air, Vec3::ZERO));
            self.plant.step_parts(&torque, 1);
        }
        state
    }
}
