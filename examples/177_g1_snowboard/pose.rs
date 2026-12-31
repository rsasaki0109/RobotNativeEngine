//! A posture on the board.

use g1_parkour::plant::{upright, Body};
use g1_parkour::walk::{stand_angle, FEET, SOLE_MIDDLE};
use rne_dynamics::{center_of_mass, DenseMatrix};
use rne_math::{Quat, Vec3};

/// How the arms are held to the sides in the air.
pub(crate) fn tucked(link: &str) -> Option<f64> {
    let side = if link.starts_with("left") { 1.0 } else { -1.0 };
    if link.contains("shoulder_roll") {
        Some(0.2 * side)
    } else if link.contains("shoulder_pitch") {
        Some(0.1)
    } else if link.contains("shoulder_yaw") || link.contains("elbow") {
        Some(0.0)
    } else {
        None
    }
}

/// Whether the joint above a link is one of a leg.
pub(crate) fn of_leg(link: &str) -> bool {
    ["hip", "knee", "ankle"]
        .iter()
        .any(|part| link.contains(part))
}

/// How firmly the joint above a link keeps its posture on the snow. The legs
/// do the work; loose arms would flail to balance the robot.
pub(crate) fn keeps(link: &str) -> f64 {
    if of_leg(link) {
        0.3
    } else if link.contains("waist") || link.contains("torso") {
        1.0
    } else {
        4.0
    }
}

/// How the joints are held on the snow.
fn angle(link: &str) -> f64 {
    let side = if link.starts_with("left") { 1.0 } else { -1.0 };
    if link.contains("shoulder_roll") {
        0.75 * side
    } else if link.contains("shoulder_pitch") {
        0.1
    } else if link.contains("elbow") {
        1.1
    } else {
        stand_angle(link)
    }
}

/// The model's coordinates with the soles in these places, turned like this,
/// the trunk upright, and the center of mass there.
pub(crate) fn stand(body: &Body, soles: [(Vec3, Quat); 2], com: Vec3, trunk: Quat) -> Vec<f64> {
    let legs = (0..body.joints.len()).filter(|dof| of_leg(&body.joints[*dof]));
    let mut q = vec![0.0; 6];
    q.extend(body.joints.iter().map(|name| angle(name)));
    q[..3].copy_from_slice(&(com + Vec3::Y * 0.05).to_array());
    let yaw = trunk * upright().inverse() * Vec3::X;
    q[4] = -yaw.z.atan2(yaw.x);
    let free: Vec<usize> = (0..3).chain(legs.map(|dof| 6 + dof)).collect();
    for _ in 0..80 {
        let miss = |q: &[f64]| {
            let state = body.model.kinematic().forward_kinematics(q).expect("pose");
            let mut miss = Vec::with_capacity(15);
            for (name, (sole, turned)) in FEET.iter().zip(soles) {
                let now = state.link_transform(body.link(name)).expect("foot");
                let turn = turned * now.rotation.inverse();
                let turn = if turn.w < 0.0 { -turn } else { turn };
                miss.extend((sole - now.translation - now.rotation * SOLE_MIDDLE).to_array());
                miss.extend(turn.to_scaled_axis().to_array());
            }
            miss.extend((com - center_of_mass(&body.model, q).expect("mass")).to_array());
            miss
        };
        let off = miss(&q);
        let columns: Vec<Vec<f64>> = free
            .iter()
            .map(|dof| {
                let mut other = q.clone();
                other[*dof] += 1.0e-6;
                let moved = miss(&other);
                off.iter()
                    .zip(moved)
                    .map(|(a, b)| (a - b) / 1.0e-6)
                    .collect()
            })
            .collect();
        let count = off.len();
        let mut square = DenseMatrix::zeros(count, count);
        for row in 0..count {
            for other in 0..count {
                let sum: f64 = columns.iter().map(|line| line[row] * line[other]).sum();
                square.set(row, other, sum + if row == other { 1.0e-6 } else { 0.0 });
            }
        }
        let pull = square.solve(&off).expect("solvable");
        for (dof, line) in free.iter().zip(&columns) {
            let step: f64 = line.iter().zip(&pull).map(|(a, b)| a * b).sum();
            q[*dof] += step.clamp(-0.2, 0.2);
        }
    }
    q
}
