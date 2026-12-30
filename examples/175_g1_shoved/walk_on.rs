//! The walk under fire: a straight line of footsteps, balls thrown at the
//! robot, and steps put elsewhere to stay up.

use g1_parkour::plant::{upright, Plant, CONTROL_HZ};
use g1_parkour::stage::{objects_toml, tiles, Block, Look, Moment, Recorder};
use g1_parkour::vault::{add_contact_shapes, Guard, GUARDS};
use g1_parkour::walk::{self, soles, Foothold, FEET, GRAVITY_M_S2};
use g1_shoved::strider::Strider;
use rne_ecs::{Entity, Name};
use rne_math::{Quat, Transform3, Vec3};
use rne_physics::{RigidBody, RigidBodyType};
use rne_render::{PbrMaterial, RenderSceneItem, VisualShape};

use std::path::PathBuf;

pub(crate) const DECK_M: f64 = 0.8;
const HALF_STANCE_M: f64 = 0.1185;
pub(crate) const SETTLE_S: f64 = 0.6;
/// A medicine ball.
pub(crate) const BALL_KG: f64 = 3.0;
const BALL_M: f64 = 0.12;
/// From where a ball comes, from the middle of the chest.
const THROWN_FROM_M: f64 = 1.3;
/// A foot this far from where it was going was put elsewhere.
const MOVED_M: f64 = 0.04;
/// How long a robot that fell is filmed.
const LIES_S: f64 = 1.0;
/// Eye and focus from the robot.
const SHOT: (Vec3, Vec3) = (Vec3::new(0.7, 1.05, 2.7), Vec3::new(0.15, -0.12, 0.0));

/// A ball thrown so that it is at the chest at `at_s`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Throw {
    pub(crate) at_s: f64,
    /// Which way it flies: 0 is the way the robot walks, a quarter turn is
    /// to its left.
    pub(crate) toward_rad: f64,
    pub(crate) speed_m_s: f64,
}

impl Throw {
    pub(crate) fn flight_s(&self) -> f64 {
        THROWN_FROM_M / self.speed_m_s
    }
}

/// How a walk went.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Report {
    pub(crate) fell: bool,
    pub(crate) seconds: f64,
    /// Horizontal momentum each ball gave up in its first 0.15 s of contact.
    pub(crate) shoves_ns: Vec<f64>,
    /// Steps put elsewhere than planned, and the furthest of them.
    pub(crate) moved_steps: usize,
    pub(crate) furthest_m: f64,
    /// Least way between the middles of the soles; legs do not feel each other.
    pub(crate) least_apart_m: f64,
    /// The quickest swing of a foot.
    pub(crate) quickest_s: f64,
    pub(crate) trunk_tilt_deg: f64,
    pub(crate) torque_share: f64,
    /// Where the feet stand in the end, against the plan.
    pub(crate) off_end_m: f64,
}

pub(crate) fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

pub(crate) fn floor() -> Block {
    Block::new("floor", Look::Deck, [-1.2, 11.0], 0.0, DECK_M, [0.16, 4.0])
}

fn load(balls: usize) -> Plant {
    use std::fmt::Write as _;
    static SCENES: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    let number = SCENES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let folder = root().join("target/g1-shoved-scenes");
    std::fs::create_dir_all(&folder).expect("scene directory");
    let scene = folder.join(format!("{}-{number}.rne.scene.toml", std::process::id()));
    let robot = root().join("assets/robots/unitree_g1_fused.rne.robot.toml");
    let mut text = format!(
        "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 175\n\n[ground]\nenabled = true\n\n[[robots]]\npath = \"{}\"\n{}",
        robot.display(),
        objects_toml(&[floor()])
    );
    for k in 0..balls {
        let shape = format!("{{ shape = \"sphere\", radius_m = {BALL_M}");
        write!(
            text,
            "\n[[objects]]\nname = \"ball{k}\"\ntranslation_m = [{}.0, -3.0, 0.0]\nbody_type = \"dynamic\"\nmass_kg = {BALL_KG}\n\
             visual = {shape}, color_rgba = [0.9, 0.3, 0.1, 1.0] }}\ncollision = {shape} }}\nfriction = 0.6\nrestitution = 0.1\n",
            -20 - k as i32
        )
        .expect("write to a string");
    }
    std::fs::write(&scene, text).expect("write the scene");
    let mut plant = Plant::load(&scene);
    std::fs::remove_file(&scene).expect("remove the scene");
    add_contact_shapes(&mut plant, &guards());
    for name in FEET {
        assert!(plant.sim.set_named_collider_friction(name, 1.0));
    }
    for k in 0..balls {
        assert!(plant
            .sim
            .set_named_body_kinematic(&format!("ball{k}"), true));
    }
    plant
}

fn foothold(foot: usize, x: f64) -> Foothold {
    let side = if foot == 0 {
        -HALF_STANCE_M
    } else {
        HALF_STANCE_M
    };
    Foothold {
        sole: Vec3::new(x, DECK_M, side),
        yaw: 0.0,
    }
}

/// Contact shapes of the trunk, arms and legs, for the balls to hit.
fn guards() -> Vec<Guard> {
    let mut guards = GUARDS.to_vec();
    for link in ["left_shoulder_yaw_link", "right_shoulder_yaw_link"] {
        guards.push((link, [0.07, 0.07, 0.17], [0.0, 0.0, -0.05]));
    }
    guards
}

fn name(ball: usize) -> String {
    format!("ball{ball}")
}

/// Lets go of a ball so that it meets the middle of the chest.
fn throw(plant: &mut Plant, ball: usize, throw: &Throw, chest: Vec3, walks: Vec3) {
    let flight_s = throw.flight_s();
    let way = Quat::from_rotation_y(throw.toward_rad) * Vec3::X;
    let from = chest + walks * flight_s - way * THROWN_FROM_M;
    let drop = Vec3::Y * (0.5 * GRAVITY_M_S2 * flight_s);
    let world = plant.sim.world_mut();
    let (entity, _) = world
        .query::<(Entity, &Name)>()
        .iter(world)
        .find(|(_, known)| known.0 == name(ball))
        .expect("the ball");
    let mut entity = world.entity_mut(entity);
    entity.insert(rne_world::Transform3::from_translation_rotation(
        from,
        Quat::IDENTITY,
    ));
    let mut body = entity.get_mut::<RigidBody>().expect("a body");
    body.body_type = RigidBodyType::Dynamic;
    body.linear_velocity_m_s = way * throw.speed_m_s + drop;
}

/// Where a ball is and its speed over the ground.
fn ball(plant: &Plant, ball: usize) -> (Vec3, Vec3) {
    let entity = plant.sim.named_transform(&name(ball)).expect("the ball");
    let world = plant.sim.world();
    let velocity = world
        .iter_entities()
        .find(|entity| {
            entity
                .get::<Name>()
                .is_some_and(|known| known.0 == name(ball))
        })
        .and_then(|entity| {
            entity
                .get::<RigidBody>()
                .map(|body| body.linear_velocity_m_s)
        })
        .expect("the ball's body");
    (entity.translation, Vec3::new(velocity.x, 0.0, velocity.z))
}

/// The balls, the way to go, where each foot came down, and, where that was
/// not where it was going, that place too.
fn drawn(plant: &Plant, balls: usize, strider: &Strider, goal_m: f64) -> Vec<RenderSceneItem> {
    let mut items: Vec<RenderSceneItem> = (0..balls)
        .map(|k| ball(plant, k).0)
        .filter(|at| at.y > 0.0)
        .map(|at| RenderSceneItem {
            shape: VisualShape::Sphere { radius_m: BALL_M },
            transform: Transform3 {
                translation: at,
                rotation: Quat::IDENTITY,
                // The sphere drawn is one across.
                scale: Vec3::splat(2.0 * BALL_M),
            },
            color_rgba: [1.0, 0.42, 0.05, 1.0],
            mesh: None,
            base_color_texture: None,
            material: PbrMaterial::default(),
        })
        .collect();
    let line =
        (0..=(goal_m / 0.12) as usize).map(|k| Vec3::new(0.12 * k as f64, DECK_M + 0.010, 0.0));
    items.push(tiles(line, [0.05, 0.03], [1.0, 0.7, 0.1], 0.8));
    let on_floor = |at: Vec3, up_m: f64| Vec3::new(at.x, DECK_M + up_m, at.z);
    for (foot, colour) in [[1.0, 0.1, 0.75], [0.1, 1.0, 1.0]].into_iter().enumerate() {
        let down: Vec<Vec3> = strider
            .landings
            .iter()
            .filter(|landing| landing.foot == foot)
            .map(|landing| on_floor(landing.at, 0.016))
            .collect();
        if !down.is_empty() {
            items.push(tiles(down, [0.16, 0.06], colour, 1.0));
        }
    }
    // Where feet that came down elsewhere had been going.
    let meant: Vec<Vec3> = strider
        .landings
        .iter()
        .filter(|landing| landing.off_m > MOVED_M)
        .map(|landing| on_floor(landing.meant, 0.013))
        .collect();
    if !meant.is_empty() {
        items.push(tiles(meant, [0.16, 0.06], [0.75, 0.75, 0.75], 0.25));
    }
    items
}

/// What the camera follows: the robot, but not its ups and downs.
fn looked_at(com: Vec3) -> Vec3 {
    Vec3::new(com.x, DECK_M + 0.66, 0.5 * com.z)
}

/// Walks to `goal_m` and stands there a second, or as long as `until_s`.
pub(crate) fn run(
    goal_m: f64,
    throws: &[Throw],
    reacts: bool,
    until_s: Option<f64>,
    film: bool,
) -> (Report, Vec<Moment>) {
    let mut plant = load(throws.len());
    walk::set_down(&mut plant, 0, [0, 1].map(|foot| foothold(foot, 0.0)));
    let mut strider = Strider::new(&plant.bodies[0], Vec3::new(goal_m, DECK_M, 0.0), reacts);
    let mut recorder = Recorder::new(film);
    let mut report = Report {
        fell: false,
        seconds: 0.0,
        shoves_ns: vec![0.0; throws.len()],
        moved_steps: 0,
        furthest_m: 0.0,
        quickest_s: 0.0,
        least_apart_m: f64::INFINITY,
        trunk_tilt_deg: 0.0,
        torque_share: 0.0,
        off_end_m: f64::INFINITY,
    };
    let mut speeds = vec![Vec3::ZERO; throws.len()];
    let mut stood_s = 0.0;
    for tick in 0..(40.0 * CONTROL_HZ) as usize {
        let t = tick as f64 / CONTROL_HZ;
        let state = plant.state(0);
        if tick == (SETTLE_S * CONTROL_HZ) as usize {
            strider.go(1, soles(&plant.bodies[0], &state));
        }
        for (k, thrown) in throws.iter().enumerate() {
            let leaves = ((thrown.at_s - thrown.flight_s()) * CONTROL_HZ).round() as usize;
            if tick == leaves {
                let torso = state.motions[strider.torso].world_transform;
                let chest = torso.translation + torso.rotation * Vec3::new(0.0, 0.0, 0.16);
                throw(
                    &mut plant,
                    k,
                    thrown,
                    chest,
                    state.com_velocity * Vec3::new(1.0, 0.0, 0.0),
                );
            }
            let since = t - (thrown.at_s - 0.5 * thrown.flight_s());
            if tick > leaves && since < 0.0 {
                speeds[k] = ball(&plant, k).1;
            } else if since > 0.0 && t < thrown.at_s + 0.15 {
                let lost = (speeds[k] - ball(&plant, k).1).length() * BALL_KG;
                report.shoves_ns[k] = report.shoves_ns[k].max(lost);
            }
        }
        let [left, right] = soles(&plant.bodies[0], &state);
        report.least_apart_m = report.least_apart_m.min((left - right).length());
        let touches = [plant.touching(&[FEET[0]]), plant.touching(&[FEET[1]])];
        let torque = strider.control(&plant.bodies[0], &state, touches, None);
        for (torque, limit) in torque.iter().zip(&plant.bodies[0].torque_limit_nm) {
            report.torque_share = report.torque_share.max(torque.abs() / limit);
        }
        let trunk = state.motions[strider.torso].world_transform.rotation * upright().inverse();
        let tilt = (trunk * Vec3::Y).angle_between(Vec3::Y).to_degrees();
        report.trunk_tilt_deg = report.trunk_tilt_deg.max(tilt);
        report.seconds = t;
        report.off_end_m = (state.com - Vec3::new(goal_m, state.com.y, 0.0)).length();
        if state.com.y < DECK_M + 0.4 {
            report.fell = true;
            // The film shows it go down, its motors off.
            let slack = vec![0.0; torque.len()];
            for _ in 0..if film {
                (LIES_S * CONTROL_HZ) as usize
            } else {
                0
            } {
                let com = plant.state(0).com;
                recorder.record(&plant, looked_at(com), SHOT, || {
                    drawn(&plant, throws.len(), &strider, goal_m)
                });
                plant.step(std::slice::from_ref(&slack));
            }
            break;
        }
        if until_s.is_some_and(|until_s| t > until_s) {
            break;
        }
        if t > SETTLE_S + 0.1 && strider.stands() {
            stood_s += 1.0 / CONTROL_HZ;
            if stood_s > 1.0 {
                break;
            }
        }
        recorder.record(&plant, looked_at(state.com), SHOT, || {
            drawn(&plant, throws.len(), &strider, goal_m)
        });
        plant.step(&[torque]);
    }
    report.moved_steps = strider
        .landings
        .iter()
        .filter(|l| l.off_m > MOVED_M)
        .count();
    report.furthest_m = strider.landings.iter().map(|l| l.off_m).fold(0.0, f64::max);
    report.quickest_s = strider
        .landings
        .iter()
        .map(|l| l.swing_s)
        .fold(f64::INFINITY, f64::min);
    (report, recorder.moments)
}
