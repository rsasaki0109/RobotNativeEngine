//! The arm's kinematics: forward kinematics and a closed-form top-down grasp IK.
//!
//! Five joints, all in the chassis frame (x forward, y left, z up, origin at the chassis
//! centre): turret yaw about z, then shoulder, elbow and wrist pitch about the turret's y axis
//! (positive pitch turns a link from forward towards down), then wrist roll about the hand's
//! approach axis. The grasp point is between the fingers, [`HAND_M`] from the wrist pitch joint.

use std::f32::consts::{FRAC_PI_2, PI};

/// The turret's yaw axis on the chassis top, chassis frame.
pub const TURRET_AT: [f32; 3] = [0.14, 0.0, 0.05];
/// The shoulder pitch joint above the turret joint.
pub const SHOULDER_UP_M: f32 = 0.32;
/// Upper arm: shoulder to elbow.
pub const UPPER_M: f32 = 0.40;
/// Forearm: elbow to wrist pitch.
pub const FORE_M: f32 = 0.35;
/// Wrist link: wrist pitch to wrist roll.
pub const WRIST_M: f32 = 0.04;
/// Wrist roll joint to the grasp point between the fingers.
pub const GRASP_M: f32 = 0.10;
/// Wrist pitch joint to the grasp point.
pub const HAND_M: f32 = WRIST_M + GRASP_M;

/// Joint limits, radians: yaw, shoulder, elbow, wrist pitch, wrist roll.
pub const LIMITS: [[f32; 2]; 5] = [
    [-2.8, 2.8],
    [-2.3, 1.7],
    [-0.3, 3.0],
    [-2.2, 2.2],
    [-2.9, 2.9],
];

/// Folded over the chassis for driving: upper arm up, forearm down, hand pointing back, all
/// inside the base's footprint and above a coffee table.
pub const STOW: [f32; 5] = [0.0, -1.45, 2.9, PI - 1.45, 0.0];
/// Reaching forward and down, ready to look at and grasp something in front.
pub const READY: [f32; 5] = [0.0, -0.6, 1.6, FRAC_PI_2 + 0.6 - 1.6, 0.0];

/// Upper arm and forearm straight up, hand pitched forward and down: the hand camera high
/// above the base, looking over table tops, for searching. The hand stays inside the base's
/// footprint. The camera looks about 30° down: at the height of a desk it sees from right in front
/// of the base to the end of its reach.
pub const SCAN: [f32; 5] = [0.0, -1.45, -0.12, 1.87, 0.0];

/// Holding something over the front of the base, hand down, for driving with it: inside the
/// base's footprint and above the tops of tables, so nothing the base clears can catch it.
pub fn carry() -> [f32; 5] {
    top_down(CARRY_AT, 0.0).expect("the carry pose is reachable")
}

/// The grasp point in the carry pose, chassis frame.
pub const CARRY_AT: [f32; 3] = [0.27, 0.0, 0.8];

/// The shoulder joint in the chassis frame.
pub fn shoulder() -> [f32; 3] {
    [TURRET_AT[0], TURRET_AT[1], TURRET_AT[2] + SHOULDER_UP_M]
}

/// The grasp point and the elbow and wrist positions for joint angles `q`, chassis frame.
pub fn forward(q: &[f32; 5]) -> Fk {
    let s = shoulder();
    let (sy, cy) = q[0].sin_cos();
    let dir = |pitch: f32| {
        let (sp, cp) = pitch.sin_cos();
        [cp * cy, cp * sy, -sp]
    };
    let add =
        |a: [f32; 3], d: [f32; 3], l: f32| [a[0] + l * d[0], a[1] + l * d[1], a[2] + l * d[2]];
    let elbow = add(s, dir(q[1]), UPPER_M);
    let wrist = add(elbow, dir(q[1] + q[2]), FORE_M);
    let grasp = add(wrist, dir(q[1] + q[2] + q[3]), HAND_M);
    Fk {
        elbow,
        wrist,
        grasp,
    }
}

/// Positions from [`forward`].
#[derive(Clone, Copy, Debug)]
pub struct Fk {
    pub elbow: [f32; 3],
    pub wrist: [f32; 3],
    pub grasp: [f32; 3],
}

/// Joint angles that put the grasp point at `target` (chassis frame) with the hand pointing
/// straight down and the fingers closing across a cube turned `cube_yaw` about z (chassis frame),
/// elbow up; `None` when out of reach or past a limit.
pub fn top_down(target: [f32; 3], cube_yaw: f32) -> Option<[f32; 5]> {
    let s = shoulder();
    let wrist = [target[0], target[1], target[2] + HAND_M];
    let dx = wrist[0] - TURRET_AT[0];
    let dy = wrist[1] - TURRET_AT[1];
    let r = dx.hypot(dy);
    let z = wrist[2] - s[2];
    let d = r.hypot(z);
    if d > UPPER_M + FORE_M - 1e-3 || d < (UPPER_M - FORE_M).abs() + 1e-3 || r < 0.05 {
        return None;
    }
    let yaw = dy.atan2(dx);
    let elevation = z.atan2(r);
    let beta = ((UPPER_M * UPPER_M + d * d - FORE_M * FORE_M) / (2.0 * UPPER_M * d))
        .clamp(-1.0, 1.0)
        .acos();
    let inner = ((UPPER_M * UPPER_M + FORE_M * FORE_M - d * d) / (2.0 * UPPER_M * FORE_M))
        .clamp(-1.0, 1.0)
        .acos();
    let q1 = -(elevation + beta);
    let q2 = PI - inner;
    let q3 = FRAC_PI_2 - q1 - q2;
    // With the hand down, roll turns the fingers' closing direction (the turret's y axis at
    // zero roll, at yaw + 90°) by -roll about z; any multiple of 90° fits a cube.
    let roll = wrap_quarter(yaw + FRAC_PI_2 - cube_yaw);
    let q = [yaw, q1, q2, q3, roll];
    within_limits(&q).then_some(q)
}

/// Like [`top_down`], for something that fits between the fingers one way only: they close along the
/// direction `closing` about z (chassis frame).
pub fn closing_along(target: [f32; 3], closing: f32) -> Option<[f32; 5]> {
    let mut q = top_down(target, closing)?;
    q[4] = (q[0] + PI - closing).rem_euclid(PI) - FRAC_PI_2;
    within_limits(&q).then_some(q)
}

/// Joint angles that put the grasp point at `target` (chassis frame) with the hand pitched `pitch`
/// below the horizontal, away from the turret, and the fingers closing level.
pub fn hand_out(target: [f32; 3], pitch: f32) -> Option<[f32; 5]> {
    let (sp, cp) = pitch.sin_cos();
    let (dx, dy) = (target[0] - TURRET_AT[0], target[1] - TURRET_AT[1]);
    let r = dx.hypot(dy) - HAND_M * cp;
    if r < 0.05 {
        return None;
    }
    // The hand of `top_down` hangs from the wrist: the same wrist, with the hand turned.
    let yaw = dy.atan2(dx);
    let (sy, cy) = yaw.sin_cos();
    let hanging = [
        TURRET_AT[0] + r * cy,
        TURRET_AT[1] + r * sy,
        target[2] + HAND_M * sp - HAND_M,
    ];
    let mut q = top_down(hanging, yaw + FRAC_PI_2)?;
    q[3] += pitch - FRAC_PI_2;
    q[4] = 0.0;
    within_limits(&q).then_some(q)
}

/// Whether every joint of `q` is within [`LIMITS`].
pub fn within_limits(q: &[f32; 5]) -> bool {
    q.iter()
        .zip(LIMITS.iter())
        .all(|(v, [lo, hi])| v.is_finite() && *v >= *lo && *v <= *hi)
}

/// `a` wrapped into [-45°, 45°) by multiples of 90°.
fn wrap_quarter(a: f32) -> f32 {
    let q = FRAC_PI_2;
    (a + q / 2.0).rem_euclid(q) - q / 2.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn top_down_reaches_its_target() {
        for target in [
            [0.55, 0.0, 0.3],
            [0.45, 0.2, 0.0],
            [0.5, -0.25, 0.62],
            [0.35, 0.1, -0.1],
        ] {
            let q = top_down(target, 0.3).expect("reachable");
            let fk = forward(&q);
            for i in 0..3 {
                assert!(
                    (fk.grasp[i] - target[i]).abs() < 1e-4,
                    "{target:?} -> {:?}",
                    fk.grasp
                );
            }
            // The hand points down.
            assert!((q[1] + q[2] + q[3] - FRAC_PI_2).abs() < 1e-5);
            // The elbow is above the line from shoulder to wrist.
            assert!(fk.elbow[2] > shoulder()[2].min(fk.wrist[2]));
        }
    }

    #[test]
    fn out_of_reach_is_none() {
        assert!(top_down([1.5, 0.0, 0.3], 0.0).is_none());
        assert!(top_down([TURRET_AT[0], 0.0, 0.2], 0.0).is_none());
    }

    #[test]
    fn roll_lines_the_fingers_up_with_the_cube() {
        // Straight ahead, a cube square to the chassis: fingers close along y, no roll.
        let q = top_down([0.5, 0.0, 0.2], 0.0).unwrap();
        assert!(q[4].abs() < 1e-5);
        let q = top_down([0.5, 0.0, 0.2], 0.4).unwrap();
        assert!((q[4] + 0.4).abs() < 1e-5);
    }

    #[test]
    fn the_fingers_close_along_the_direction_asked_for() {
        for closing in [-1.4, -0.3, 0.0, 0.8, 1.5, 3.0] {
            let q = closing_along([0.5, 0.2, 0.2], closing).unwrap();
            // At zero roll they close across the turret's direction; the roll turns them back.
            let off = q[0] + FRAC_PI_2 - q[4] - closing;
            assert!((off / PI - (off / PI).round()).abs() < 1e-5, "{closing}");
            assert!(q[4].abs() <= FRAC_PI_2 + 1e-5);
        }
    }

    #[test]
    fn hand_out_reaches_its_target() {
        for pitch in [0.0, 0.7, FRAC_PI_2] {
            let target = [0.7, -0.2, 0.5];
            let q = hand_out(target, pitch).unwrap();
            let grasp = forward(&q).grasp;
            for i in 0..3 {
                assert!((grasp[i] - target[i]).abs() < 1e-4, "{pitch}: {grasp:?}");
            }
            assert!((q[1] + q[2] + q[3] - pitch).abs() < 1e-5);
        }
    }

    #[test]
    fn presets_are_within_limits() {
        assert!(within_limits(&STOW));
        assert!(within_limits(&READY));
        assert!(within_limits(&carry()));
        assert!(within_limits(&SCAN));
    }
}
