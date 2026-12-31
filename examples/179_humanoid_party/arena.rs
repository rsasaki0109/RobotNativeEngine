//! The stage of a game and the robot on it: boxes and balls laid out from
//! memory, and what the robot feels of itself.

use crate::play::{channel, Channel};
use g1_parkour::plant::{upright, Body, Plant, State, CONTROL_HZ, G1};
use g1_parkour::vault::{self, Guard, GUARDS};
use g1_parkour::walk::{self, stand_angle, Foothold, FEET};
use rne_ecs::{Entity, Name};
use rne_math::{Quat, Vec3};
use rne_physics::{CommandedKinematicPose, RigidBody, RigidBodyType};
use rne_robot::Link;
use rne_world::Transform3;
use std::fmt::Write as _;

/// Motors of the robot.
pub const JOINTS: usize = 23;
/// Half the way between its feet.
pub const HALF_STANCE_M: f64 = 0.1185;
/// How far a joint target of 1 is from standing.
const REACH_RAD: f64 = 0.6;
/// Springs and dampers of the joint targets, against each motor's limit.
const SPRING: f64 = 1.3;
const DAMPER: f64 = 0.05;

/// How finely the physics of a game is worked out: no finer than it takes, so
/// that a phone keeps up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Physics {
    /// Steps for each of the controller's.
    pub steps: usize,
    /// Iterations of the contact solver in each.
    pub iterations: usize,
}

/// What a thing is made of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shape {
    /// Size along x, y and z.
    Box(Vec3),
    /// Radius.
    Ball(f64),
}

/// How a thing moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    /// Not at all.
    Fixed,
    /// Freely, with this mass.
    Loose(f64),
    /// As it is told, whatever it meets.
    Driven,
}

/// A thing on the stage.
#[derive(Clone, Debug)]
pub struct Thing {
    /// Its name.
    pub name: String,
    /// Its shape.
    pub shape: Shape,
    /// Its middle.
    pub at: Vec3,
    /// How it is turned.
    pub turned: Quat,
    /// How it moves.
    pub kind: Kind,
    /// Friction and bounce.
    pub grip: (f64, f64),
}

/// A robot standing on `feet` among `things`.
///
/// # Panics
///
/// When a thing cannot be laid out.
pub fn stage(things: &[Thing], feet: [Foothold; 2], physics: Physics) -> Plant {
    let mut text = format!(
        "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 178\n\n[ground]\nenabled = false\n\n\
         [[robots]]\npath = \"{G1}\"\n"
    );
    for thing in things {
        let shape = match thing.shape {
            Shape::Box(size) => format!(
                "{{ shape = \"box\", size_m = [{:.4}, {:.4}, {:.4}]",
                size.x, size.y, size.z
            ),
            Shape::Ball(radius_m) => {
                format!("{{ shape = \"sphere\", radius_m = {radius_m:.4}")
            }
        };
        let (roll, pitch, yaw) = roll_pitch_yaw(thing.turned);
        let body = match thing.kind {
            Kind::Fixed => String::new(),
            Kind::Loose(mass_kg) => {
                format!("body_type = \"dynamic\"\nmass_kg = {mass_kg:.3}\n")
            }
            Kind::Driven => "body_type = \"dynamic\"\nmass_kg = 10.0\n".into(),
        };
        write!(
            text,
            "\n[[objects]]\nname = \"{}\"\ntranslation_m = [{:.4}, {:.4}, {:.4}]\n\
             rotation_rpy_rad = [{roll:.5}, {pitch:.5}, {yaw:.5}]\n{body}\
             visual = {shape}, color_rgba = [0.8, 0.8, 0.8, 1.0] }}\ncollision = {shape} }}\n\
             friction = {:.2}\nrestitution = {:.2}\n",
            thing.name, thing.at.x, thing.at.y, thing.at.z, thing.grip.0, thing.grip.1
        )
        .expect("write to a string");
    }
    let mut plant = Plant::from_text(&text, CONTROL_HZ * physics.steps as f64, physics.iterations);
    vault::add_contact_shapes(&mut plant, &guards());
    for name in FEET {
        assert!(plant.sim.set_named_collider_friction(name, 1.0));
    }
    for thing in things.iter().filter(|thing| thing.kind == Kind::Driven) {
        assert!(plant.sim.set_named_body_kinematic(&thing.name, true));
        let entity = find(&plant, &thing.name);
        plant
            .sim
            .world_mut()
            .entity_mut(entity)
            .insert(CommandedKinematicPose);
    }
    for thing in things.iter().filter(|t| matches!(t.kind, Kind::Loose(_))) {
        // Only what is a link can be pulled at.
        let entity = find(&plant, &thing.name);
        plant.sim.world_mut().entity_mut(entity).insert(Link {
            robot: entity,
            name: thing.name.clone(),
        });
    }
    walk::set_down(&mut plant, 0, feet);
    // These shapes exist only once the physics has stepped.
    for hand in vault::HANDS {
        assert!(plant.sim.set_named_collider_friction(hand, 1.0));
    }
    // Setting it down took a moment: the loose things begin where they were
    // laid.
    for thing in things {
        if let Kind::Loose(_) = thing.kind {
            put(&mut plant, &thing.name, thing.at, Vec3::ZERO);
        }
    }
    plant
}

impl Thing {
    /// A box that stays where it is, by the middle of its top.
    pub fn block(name: impl Into<String>, top: Vec3, size: Vec3) -> Self {
        Self {
            name: name.into(),
            shape: Shape::Box(size),
            at: top - Vec3::Y * (0.5 * size.y),
            turned: Quat::IDENTITY,
            kind: Kind::Fixed,
            grip: (1.0, 0.0),
        }
    }
}

/// Angles with `rotation = Rz(yaw) Ry(pitch) Rx(roll)`.
fn roll_pitch_yaw(rotation: Quat) -> (f64, f64, f64) {
    let (x, y, z) = (rotation * Vec3::X, rotation * Vec3::Y, rotation * Vec3::Z);
    (
        y.z.atan2(z.z),
        (-x.z).clamp(-1.0, 1.0).asin(),
        x.y.atan2(x.x),
    )
}

/// Contact shapes of the trunk, arms and legs, shins down to the ankles.
fn guards() -> Vec<Guard> {
    let mut guards = GUARDS.to_vec();
    for link in ["left_shoulder_yaw_link", "right_shoulder_yaw_link"] {
        guards.push((link, [0.07, 0.07, 0.17], [0.0, 0.0, -0.05]));
    }
    guards
}

/// Both feet side by side, facing +x.
pub fn pair(x: f64, y: f64, z: f64) -> [Foothold; 2] {
    [-HALF_STANCE_M, HALF_STANCE_M].map(|side| Foothold {
        sole: Vec3::new(x, y, z + side),
        yaw: 0.0,
    })
}

/// One control step in which nothing but the robot acts.
pub fn tick(plant: &mut Plant, torque_nm: Vec<f64>, physics: Physics) {
    let torque = [torque_nm];
    for _ in 0..physics.steps {
        plant.step_parts(&torque, 1);
    }
}

/// A thing by name.
///
/// # Panics
///
/// When there is none.
pub fn find(plant: &Plant, name: &str) -> Entity {
    plant
        .sim
        .world()
        .iter_entities()
        .find(|entity| entity.get::<Name>().is_some_and(|known| known.0 == name))
        .unwrap_or_else(|| panic!("no {name} on the stage"))
        .id()
}

/// Sets a loose thing upright somewhere, moving like that.
///
/// # Panics
///
/// When there is no such thing.
pub fn put(plant: &mut Plant, name: &str, at: Vec3, velocity: Vec3) {
    let entity = find(plant, name);
    let mut entity = plant.sim.world_mut().entity_mut(entity);
    entity.insert(Transform3::from_translation_rotation(at, Quat::IDENTITY));
    let mut body = entity.get_mut::<RigidBody>().expect("a body");
    body.linear_velocity_m_s = velocity;
    body.angular_velocity_rad_s = Vec3::ZERO;
}

/// Moves a driven thing on to a place, or a loose one with its motion kept.
///
/// # Panics
///
/// When there is no such thing.
pub fn drive(plant: &mut Plant, name: &str, at: Vec3, rotation: Quat) {
    let entity = find(plant, name);
    plant
        .sim
        .world_mut()
        .entity_mut(entity)
        .insert(Transform3::from_translation_rotation(at, rotation));
}

/// Whether a loose thing is simulated, or stays where it is put.
pub fn hold(plant: &mut Plant, name: &str, held: bool) {
    let entity = find(plant, name);
    if let Some(mut body) = plant.sim.world_mut().get_mut::<RigidBody>(entity) {
        body.body_type = if held {
            RigidBodyType::Kinematic
        } else {
            RigidBodyType::Dynamic
        };
    }
}

/// Where a thing is and how fast it goes.
///
/// # Panics
///
/// When there is no such thing.
pub fn motion(plant: &Plant, name: &str) -> (Transform3, Vec3) {
    let pose = plant.sim.named_transform(name).expect("a thing");
    let velocity = plant
        .sim
        .world()
        .get::<RigidBody>(find(plant, name))
        .map_or(Vec3::ZERO, |body| body.linear_velocity_m_s);
    (pose, velocity)
}

/// What the robot feels of itself, the same in every game.
pub fn body_channels(joints: &[String]) -> Vec<Channel> {
    let mut channels = Vec::new();
    for axis in ["ahead", "left", "up"] {
        channels.push(channel(format!("up_{axis}"), "", -1.0, 1.0));
    }
    for axis in ["ahead", "left", "up"] {
        channels.push(channel(format!("speed_{axis}"), "m/s", -3.0, 3.0));
    }
    for axis in ["ahead", "left", "up"] {
        channels.push(channel(format!("turning_{axis}"), "rad/s", -6.0, 6.0));
    }
    for joint in joints {
        channels.push(channel(format!("angle_{joint}"), "rad", -3.0, 3.0));
    }
    for joint in joints {
        channels.push(channel(format!("rate_{joint}"), "rad/s", -20.0, 20.0));
    }
    channels
}

/// The values of [`body_channels`]: which way is up and how the pelvis moves,
/// in its own axes, and the joints.
pub fn body_sight(state: &State) -> Vec<f64> {
    let pelvis = state.motions[0];
    let into = pelvis.world_transform.rotation.inverse();
    let mut seen = Vec::with_capacity(9 + 2 * JOINTS);
    for vector in [
        Vec3::Y,
        pelvis.linear_velocity_world_m_s,
        pelvis.angular_velocity_world_rad_s,
    ] {
        seen.extend((into * vector).to_array());
    }
    seen.extend(&state.q[6..]);
    seen.extend(&state.qd[6..]);
    seen
}

/// Torques of springs and dampers toward joint targets from -1 to 1.
pub fn springs(body: &Body, state: &State, targets: &[f64]) -> Vec<f64> {
    body.joints
        .iter()
        .zip(targets)
        .zip(body.ranges.iter().zip(&body.torque_limit_nm))
        .enumerate()
        .map(|(dof, ((joint, target), (range, limit)))| {
            let target = if target.is_finite() { *target } else { 0.0 };
            let angle = stand_angle(joint) + REACH_RAD * target.clamp(-1.0, 1.0);
            let angle = angle.clamp(range.lower, range.upper);
            limit * (SPRING * (angle - state.q[6 + dof]) - DAMPER * state.qd[6 + dof])
        })
        .collect()
}

/// Torques of a robot that has fallen: brakes only.
pub fn slack(body: &Body, state: &State) -> Vec<f64> {
    body.torque_limit_nm
        .iter()
        .zip(&state.qd[6..])
        .map(|(limit, rate)| (-0.02 * limit * rate).clamp(-0.3 * limit, 0.3 * limit))
        .collect()
}

/// Which way the trunk faces, as an angle about +y.
pub fn heading(state: &State) -> f64 {
    let ahead = state.motions[0].world_transform.rotation * upright().inverse() * Vec3::X;
    (-ahead.z).atan2(ahead.x)
}
