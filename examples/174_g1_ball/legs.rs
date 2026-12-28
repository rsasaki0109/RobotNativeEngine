//! How far the two legs are from each other. The simulation lets them pass
//! through one another, so that this has to be measured.

use g1_parkour::plant::{Body, State};
use rne_math::Vec3;

/// A rod with round ends on a link: its ends, and its radius.
type Rod = (&'static str, [Vec3; 2], f64);

/// The shin's upper and lower part, and the foot, as wide as their meshes are.
fn rods(foot: usize) -> [Rod; 3] {
    let [knee, ankle] = [
        ["left_knee_link", "left_ankle_roll_link"],
        ["right_knee_link", "right_ankle_roll_link"],
    ][foot];
    let shin = |z: f64| Vec3::new(0.01, 0.0, z);
    [
        (knee, [shin(-0.02), shin(-0.16)], 0.036),
        (knee, [shin(-0.16), shin(-0.29)], 0.028),
        (
            ankle,
            [Vec3::new(-0.027, 0.0, -0.02), Vec3::new(0.104, 0.0, -0.02)],
            0.038,
        ),
    ]
}

/// Least way between two stretches.
fn between(a: [Vec3; 2], b: [Vec3; 2]) -> f64 {
    let (along, other, off) = (a[1] - a[0], b[1] - b[0], a[0] - b[0]);
    let (aa, bb, ab) = (along.dot(along), other.dot(other), along.dot(other));
    let (ao, bo) = (along.dot(off), other.dot(off));
    let square = aa * bb - ab * ab;
    let s = if square > 1.0e-9 * aa * bb {
        ((ab * bo - bb * ao) / square).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let t = ((ab * s + bo) / bb).clamp(0.0, 1.0);
    let s = ((ab * t - ao) / aa).clamp(0.0, 1.0);
    (off + along * s - other * t).length()
}

/// Room between the legs, from the knees down; below zero when they are in
/// each other.
pub(crate) fn room(body: &Body, state: &State) -> f64 {
    let placed = [0, 1].map(|foot| {
        rods(foot).map(|(link, ends, radius)| {
            let pose = state.motions[body.link_index(link)].world_transform;
            (
                ends.map(|end| pose.translation + pose.rotation * end),
                radius,
            )
        })
    });
    let pairs = placed[0]
        .iter()
        .flat_map(|a| placed[1].iter().map(move |b| between(a.0, b.0) - a.1 - b.1));
    pairs.fold(f64::INFINITY, f64::min)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stretches_are_as_far_apart_as_they_look() {
        let x = [Vec3::ZERO, Vec3::X];
        let crossing = [Vec3::new(0.5, 0.3, -1.0), Vec3::new(0.5, 0.3, 1.0)];
        assert!((between(x, crossing) - 0.3).abs() < 1.0e-12);
        let beside = [Vec3::new(0.2, 0.0, 0.4), Vec3::new(0.7, 0.0, 0.4)];
        assert!((between(x, beside) - 0.4).abs() < 1.0e-12);
        let beyond = [Vec3::new(1.3, 0.4, 0.0), Vec3::new(2.0, 0.4, 0.0)];
        assert!((between(x, beyond) - 0.5).abs() < 1.0e-12);
        assert!((between(beyond, x) - 0.5).abs() < 1.0e-12);
    }
}
