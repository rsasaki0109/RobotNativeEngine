//! The simulated G1: its state in the controller's coordinates, and torques
//! back to its motors.

use rne_ai::{UrdfJointEffortTarget, UrdfSceneSim};
use rne_assets::{parse_scene_bundle_with_sources, UrdfSourceMap};
use rne_core::SimDuration;
use rne_dynamics::{link_motions, ArticulatedModel, LinkMotion};
use rne_ecs::Entity;
use rne_math::{Quat, Vec3};
use rne_physics::RigidBody;
use rne_robot::{FloatingBase, Joint, Robot};
use rne_wbc::{joint_limit_accelerations, JointRange};
use rne_world::Transform3;
use std::path::Path;

/// Control rate, and physics steps per control step.
pub const CONTROL_HZ: f64 = 500.0;
pub const PHYSICS_STEPS: usize = 4;
const SOLVER_ITERATIONS: usize = 4;

/// The path that stands for the G1 in [`Plant::from_text`].
pub const G1: &str = "unitree_g1_fused.rne.robot.toml";
const G1_ROBOT: &str = include_str!("../../assets/robots/unitree_g1_fused.rne.robot.toml");
const G1_URDF: &str = include_str!("../../assets/robots/g1_description/g1_23dof.rne.visual.urdf");

/// The robot's links stand z-up; the world is y-up.
pub fn upright() -> Quat {
    Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2)
}

/// One robot as the controller sees it: its dynamics and its motors.
#[allow(missing_debug_implementations)] // It holds a whole simulation or model.
pub struct Body {
    /// Rigid-body dynamics with a floating base.
    pub model: ArticulatedModel,
    /// Child link of each actuated joint, in the model's order.
    pub joints: Vec<String>,
    /// Torque limit of each joint, from the URDF.
    pub torque_limit_nm: Vec<f64>,
    /// Range and top speed of each joint, from the URDF.
    pub ranges: Vec<JointRange>,
    base: String,
}

/// A simulated scene with one or more robots in it.
#[allow(missing_debug_implementations)] // It holds a whole simulation or model.
pub struct Plant {
    /// The physics.
    pub sim: UrdfSceneSim,
    /// The robots, in the scene's order.
    pub bodies: Vec<Body>,
}

/// Measured state, in the model's coordinates.
#[derive(Clone, Debug)]
pub struct State {
    /// Configuration.
    pub q: Vec<f64>,
    /// Velocity.
    pub qd: Vec<f64>,
    /// Pose, velocity and velocity-product acceleration of every link.
    pub motions: Vec<LinkMotion>,
    /// Center of mass.
    pub com: Vec3,
    /// Its velocity.
    pub com_velocity: Vec3,
}

impl Plant {
    /// Loads a scene file and hands every joint of every robot to torques.
    ///
    /// # Panics
    ///
    /// When the scene does not load or a joint cannot be driven by torque.
    pub fn load(scene: &Path) -> Self {
        Self::load_at(scene, CONTROL_HZ)
    }

    /// The same with this many steps in a second. Forces that are put on links
    /// last for one physics step: to renew them in each, step this at
    /// `PHYSICS_STEPS` times the control rate with [`Self::step_parts`].
    pub fn load_at(scene: &Path, hz: f64) -> Self {
        let sim = UrdfSceneSim::from_scene_path_with_solver_iterations_and_fixed_delta(
            scene,
            SOLVER_ITERATIONS,
            SimDuration::from_ticks((1.0e9 / hz) as u64),
        )
        .expect("load the scene");
        Self::take(sim)
    }

    /// The same from the text of a scene file, without reading any file: a
    /// robot whose path is [`G1`] is this repository's G1.
    ///
    /// # Panics
    ///
    /// When the scene does not load or a joint cannot be driven by torque.
    pub fn from_text(scene: &str, hz: f64, solver_iterations: usize) -> Self {
        let at = Path::new("/embedded/scene.rne.scene.toml");
        let robot = at.with_file_name(G1);
        let robots = vec![(robot.clone(), G1_ROBOT); scene.matches(G1).count()];
        let mut sources = UrdfSourceMap::new();
        sources.insert(
            at.with_file_name("g1_description/g1_23dof.rne.visual.urdf"),
            G1_URDF,
        );
        // Its settings beyond the URDF, such as which links are fused, are
        // read from here.
        sources.insert(robot, G1_ROBOT);
        let bundle =
            parse_scene_bundle_with_sources(at, scene, &robots, Some(&sources)).expect("the scene");
        let step = SimDuration::from_ticks((1.0e9 / hz) as u64);
        let sim = UrdfSceneSim::from_scene_bundle(at, &bundle, &sources, solver_iterations, step)
            .expect("load the scene");
        Self::take(sim)
    }

    /// Hands every joint of every robot of a loaded scene to torques.
    ///
    /// # Panics
    ///
    /// When a joint cannot be driven by torque.
    pub fn take(mut sim: UrdfSceneSim) -> Self {
        // Hard ground: the soles sink a millimeter, not a centimeter.
        assert!(sim.set_contact_softness(120.0, 5.0));
        let mut robots: Vec<Entity> = sim
            .world()
            .iter_entities()
            .filter_map(|entity| entity.get::<Robot>().map(|_| entity.id()))
            .collect();
        robots.sort();
        let bodies: Vec<Body> = robots
            .into_iter()
            .map(|robot| Body::read(&mut sim, robot))
            .collect();
        for body in &bodies {
            for (joint, limit) in body.joints.iter().zip(&body.torque_limit_nm) {
                assert!(sim.configure_named_revolute_effort_actuation(joint, *limit));
            }
        }
        Self { sim, bodies }
    }

    /// Where a robot is and how it moves.
    pub fn state(&self, robot: usize) -> State {
        self.bodies[robot].state(&self.sim)
    }

    /// Whether any of these links touches something.
    pub fn touching(&self, links: &[&str]) -> bool {
        links
            .iter()
            .any(|link| self.sim.link_contact_impulse_ns(link) > 0.0)
    }

    /// Moves a robot by an offset, keeping its posture.
    pub fn displace(&mut self, robot: usize, offset_m: Vec3) {
        assert!(self
            .sim
            .displace_named_body_m(&self.bodies[robot].base, offset_m.to_array()));
    }

    /// One control step without any torque.
    pub fn step_slack(&mut self) {
        let slack: Vec<Vec<f64>> = self
            .bodies
            .iter()
            .map(|body| vec![0.0; body.joints.len()])
            .collect();
        self.step(&slack);
    }

    /// Holds these torques, a list for each robot, for one control step.
    pub fn step(&mut self, torque_nm: &[Vec<f64>]) {
        self.step_parts(torque_nm, PHYSICS_STEPS);
    }

    /// The same for one step of the rate it was loaded at, in so many parts.
    pub fn step_parts(&mut self, torque_nm: &[Vec<f64>], parts: usize) {
        let targets: Vec<UrdfJointEffortTarget<'_>> = self
            .bodies
            .iter()
            .zip(torque_nm)
            .flat_map(|(body, torques)| body.joints.iter().zip(torques))
            .map(|(joint, torque)| UrdfJointEffortTarget {
                link_name: joint,
                effort_nm: *torque,
            })
            .collect();
        self.sim
            .step_joint_effort_actuation_targets_substeps(&targets, parts)
            .expect("physics step");
    }
}

impl Body {
    /// Reads a robot of a loaded scene.
    ///
    /// # Panics
    ///
    /// When `robot` is not a robot with a base link and actuated joints.
    pub fn read(sim: &mut UrdfSceneSim, robot: Entity) -> Self {
        let world = sim.world_mut();
        let base = world.get::<Robot>(robot).expect("robot").base_link;
        let saved = world.get::<Transform3>(base).copied().unwrap_or_default();
        // The model measures the base from upright at the origin.
        world.entity_mut(base).insert((
            FloatingBase,
            Transform3::from_translation_rotation(Vec3::ZERO, upright()),
        ));
        let model = ArticulatedModel::from_robot(&*world, robot).expect("floating model");
        world.entity_mut(base).insert(saved);
        let kinematic = model.kinematic();
        let name_of = |link: Entity| {
            let index = kinematic.link_index(link).expect("link");
            kinematic.link_name(index).expect("name").to_string()
        };
        let mut joints = Vec::new();
        let mut torque_limit_nm = Vec::new();
        let mut ranges = Vec::new();
        for joint in kinematic.movable_joint_entities().iter().copied() {
            joints.push(name_of(kinematic.joint_child_link(joint).expect("child")));
            let limits = sim.world().get::<Joint>(joint).expect("joint").limits;
            torque_limit_nm.push(limits.max_effort);
            ranges.push(JointRange {
                lower: limits.lower,
                upper: limits.upper,
                speed: limits.max_velocity,
            });
        }
        let base = name_of(base);
        Self {
            model,
            joints,
            torque_limit_nm,
            ranges,
            base,
        }
    }

    /// Joint accelerations that keep every joint inside its range and speed.
    pub fn acceleration_bounds(&self, state: &State) -> Vec<(f64, f64)> {
        joint_limit_accelerations(&self.ranges, &state.q[6..], &state.qd[6..], 20.0, 60.0)
    }

    /// Place of the joint that moves `link`.
    pub fn joint(&self, link: &str) -> usize {
        self.joints
            .iter()
            .position(|name| name == link)
            .unwrap_or_else(|| panic!("no joint on {link}"))
    }

    /// A link by name.
    pub fn link(&self, name: &str) -> Entity {
        self.model
            .kinematic()
            .link_entity_by_name(name)
            .unwrap_or_else(|| panic!("no link {name}"))
    }

    /// Place of a link in the model.
    pub fn link_index(&self, name: &str) -> usize {
        self.model
            .kinematic()
            .link_index(self.link(name))
            .expect("link index")
    }

    fn state(&self, sim: &UrdfSceneSim) -> State {
        let nv = self.model.nv();
        let pose = sim.named_transform(&self.base).expect("base pose");
        let seen = sim
            .world()
            .get::<RigidBody>(self.link(&self.base))
            .copied()
            .expect("base body");
        let omega = seen.angular_velocity_rad_s;
        // The backend reports the velocity of the base's center of mass.
        let lever = self.model.link_inertia(0).map_or(Vec3::ZERO, |inertia| {
            pose.rotation * inertia.center_of_mass_m
        });
        let velocity = seen.linear_velocity_m_s - omega.cross(lever);
        let tilt = pose.rotation * upright().inverse();
        let (roll, pitch, yaw) = roll_pitch_yaw(tilt);
        let mut q = vec![0.0; nv];
        let mut qd = vec![0.0; nv];
        q[..3].copy_from_slice(&pose.translation.to_array());
        q[3..6].copy_from_slice(&[roll, pitch, yaw]);
        // Base velocity is a twist in the base's own frame.
        let into_base = pose.rotation.inverse();
        qd[..3].copy_from_slice(&(into_base * velocity).to_array());
        qd[3..6].copy_from_slice(&(into_base * omega).to_array());
        for (dof, joint) in self.joints.iter().enumerate() {
            q[6 + dof] = sim.named_joint_position(joint).expect("position");
            qd[6 + dof] = sim.named_joint_velocity(joint).expect("velocity");
        }
        self.state_at(q, qd)
    }

    /// The state with these coordinates and their speeds, the base's as a twist
    /// in its own frame.
    ///
    /// # Panics
    ///
    /// When there are not as many as the model has.
    pub fn state_at(&self, q: Vec<f64>, qd: Vec<f64>) -> State {
        let motions = link_motions(&self.model, &q, &qd).expect("link motions");
        let (mut mass, mut com, mut com_velocity) = (0.0, Vec3::ZERO, Vec3::ZERO);
        for (index, motion) in motions.iter().enumerate() {
            let Some(inertia) = self.model.link_inertia(index) else {
                continue;
            };
            let arm = motion.world_transform.rotation * inertia.center_of_mass_m;
            com += (motion.world_transform.translation + arm) * inertia.mass_kg;
            com_velocity += (motion.linear_velocity_world_m_s
                + motion.angular_velocity_world_rad_s.cross(arm))
                * inertia.mass_kg;
            mass += inertia.mass_kg;
        }
        State {
            q,
            qd,
            motions,
            com: com / mass,
            com_velocity: com_velocity / mass,
        }
    }
}

/// Angles with `rotation = Rz(yaw) Ry(pitch) Rx(roll)`, as the model reads
/// `q[3..6]`.
fn roll_pitch_yaw(rotation: Quat) -> (f64, f64, f64) {
    let x = rotation * Vec3::X;
    let y = rotation * Vec3::Y;
    let z = rotation * Vec3::Z;
    let pitch = (-x.z).clamp(-1.0, 1.0).asin();
    (y.z.atan2(z.z), pitch, x.y.atan2(x.x))
}
