//! A posture that stands on the ball.

use g1_parkour::plant::{upright, Body};
use g1_parkour::walk::{stand_angle, FEET, SOLE_MIDDLE};
use rne_dynamics::{center_of_mass, DenseMatrix};
use rne_math::{Quat, Vec3};

/// A place for the middle of a sole and which way the foot is turned.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Place {
    pub(crate) sole: Vec3,
    pub(crate) rotation: Quat,
}

/// The model's coordinates with the feet in these places, the trunk upright
/// facing `yaw`, and the center of mass at a place.
pub(crate) fn stand(body: &Body, feet: [Place; 2], com: Vec3, yaw: f64) -> Vec<f64> {
    let legs: Vec<usize> = (0..body.joints.len())
        .filter(|dof| {
            let name = &body.joints[*dof];
            ["hip", "knee", "ankle"].iter().any(|part| name.contains(part))
        })
        .map(|dof| 6 + dof)
        .collect();
    let mut q = vec![0.0; 6];
    q.extend(body.joints.iter().map(|name| stand_angle(name)));
    q[..3].copy_from_slice(&(com + Vec3::Y * 0.05).to_array());
    let tilt = Quat::from_rotation_y(yaw);
    let forward = tilt * Vec3::X;
    // The model's angles are of Rz Ry Rx.
    q[4] = (-forward.z).asin();
    let free: Vec<usize> = (0..3).chain(legs).collect();
    let miss = |q: &[f64]| {
        let state = body.model.kinematic().forward_kinematics(q).expect("pose");
        let mut miss = Vec::with_capacity(15);
        for (name, place) in FEET.iter().zip(feet) {
            let now = state.link_transform(body.link(name)).expect("foot");
            let turn = place.rotation * now.rotation.inverse();
            let turn = if turn.w < 0.0 { -turn } else { turn };
            miss.extend((place.sole - now.translation - now.rotation * SOLE_MIDDLE).to_array());
            miss.extend(turn.to_scaled_axis().to_array());
        }
        miss.extend((com - center_of_mass(&body.model, q).expect("mass")).to_array());
        miss
    };
    for _ in 0..60 {
        let off = miss(&q);
        let columns: Vec<Vec<f64>> = free
            .iter()
            .map(|dof| {
                let mut other = q.clone();
                other[*dof] += 1.0e-6;
                let moved = miss(&other);
                off.iter().zip(moved).map(|(a, b)| (a - b) / 1.0e-6).collect()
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
    let _ = upright();
    q
}
