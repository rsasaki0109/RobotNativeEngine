//! After a fall: it lets go of everything, and the snow stops it.

use crate::course::Course;
use g1_parkour::plant::{Plant, State};
use rne_math::Vec3;
use rne_physics::RigidBody;

/// Where the body can lie on the snow: a link, a place on it, and how thick it
/// is there.
const POINTS: [(&str, [f64; 3], f64); 12] = [
    ("torso_link", [0.0, 0.10, 0.25], 0.08),
    ("torso_link", [0.0, -0.10, 0.25], 0.08),
    ("torso_link", [0.0, 0.0, 0.43], 0.09),
    ("pelvis", [0.0, 0.08, -0.05], 0.08),
    ("pelvis", [0.0, -0.08, -0.05], 0.08),
    ("left_knee_link", [0.02, 0.0, 0.0], 0.06),
    ("right_knee_link", [0.02, 0.0, 0.0], 0.06),
    ("left_elbow_link", [0.0, 0.0, 0.0], 0.04),
    ("right_elbow_link", [0.0, 0.0, 0.0], 0.04),
    ("left_elbow_link", [0.22, 0.0, 0.0], 0.04),
    ("right_elbow_link", [0.22, 0.0, 0.0], 0.04),
    ("torso_link", [0.05, 0.0, 0.05], 0.08),
];
const STIFFNESS_N_M: f64 = 8000.0;
const DAMPING_NS_M: f64 = 250.0;
/// Soft snow holds back what digs into it.
const FRICTION: f64 = 0.45;

/// Puts what the snow does to the body on it for the next physics step.
pub(crate) fn lie(plant: &mut Plant, course: &Course) {
    for (link, place, thick_m) in POINTS {
        let Some(pose) = plant.sim.named_transform(link) else {
            continue;
        };
        let arm = pose.rotation * Vec3::from_array(place);
        let at = pose.translation + arm;
        let normal = course.normal(at.x);
        let depth = (course.height(at.x) - at.y) * normal.y + thick_m;
        if depth <= 0.0 {
            continue;
        }
        let entity = plant.bodies[0].link(link);
        let body = plant.sim.world().get::<RigidBody>(entity).copied();
        let body = body.unwrap_or_default();
        let velocity = body.linear_velocity_m_s + body.angular_velocity_rad_s.cross(arm);
        let sinks = -velocity.dot(normal);
        let press = (STIFFNESS_N_M * depth.min(0.2) + DAMPING_NS_M * sinks).clamp(0.0, 3000.0);
        let slides = velocity + normal * sinks;
        let speed = slides.length();
        let drag = slides * (-FRICTION * press / speed.max(0.3));
        plant
            .sim
            .apply_named_link_wrench(link, at, normal * press + drag, Vec3::ZERO);
    }
}

/// Torques of a body that only holds together: the motors brake their joints,
/// and pull them weakly to how it stood.
pub(crate) fn slack(plant: &Plant, state: &State, stand: &[f64]) -> Vec<f64> {
    plant.bodies[0]
        .torque_limit_nm
        .iter()
        .zip(state.q[6..].iter().zip(&state.qd[6..]).zip(stand))
        .map(|(limit, ((angle, rate), wanted))| {
            let holds = 0.12 * limit * (wanted - angle) - 0.012 * limit * rate;
            holds.clamp(-0.3 * limit, 0.3 * limit)
        })
        .collect()
}
