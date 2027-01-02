//! An OpenArm v2.0 by its true lengths and joint limits: where its links are, and
//! which joints bring its wrist somewhere. Shoulder and wrist each have three axes
//! through one point, so the joints follow from where the hand is and from how far the
//! elbow is swung about the line between them. Also how near thick lines are.

use rne_math::{Quat, Transform3, Vec3};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

/// The joints, as `openarm_v2_right.rne.urdf` has them: where each is from the one
/// before, what it turns about, and from where to where.
pub(crate) const JOINTS: [([f64; 3], [f64; 3], [f64; 2]); 7] = [
    ([0.0, -0.0625, 0.0], [0.0, -1.0, 0.0], [-1.3963, 3.4907]),
    ([0.0, -0.06, 0.0], [-1.0, 0.0, 0.0], [-0.17453, 3.3161]),
    (
        [0.0, 0.0, -0.06625],
        [0.0, 0.0, -1.0],
        [-FRAC_PI_2, FRAC_PI_2],
    ),
    ([0.0, 0.0, -0.15375], [0.0, -1.0, 0.0], [0.0, 2.4435]),
    (
        [0.0, 0.0, -0.0955],
        [0.0, 0.0, -1.0],
        [-FRAC_PI_2, FRAC_PI_2],
    ),
    (
        [0.0, 0.0, -0.1205],
        [0.0, 1.0, 0.0],
        [-FRAC_PI_4, FRAC_PI_4],
    ),
    ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [-FRAC_PI_2, FRAC_PI_2]),
];
/// What the joints can do at most, in rad/s.
pub(crate) const SPEED_RAD_S: [f64; 7] = [16.755, 16.755, 5.4454, 5.4454, 20.944, 20.944, 20.944];
/// Shoulder to elbow, and elbow to wrist.
const UPPER_M: f64 = 0.06625 + 0.15375;
const FORE_M: f64 = 0.0955 + 0.1205;
pub(crate) type Joints = [f64; 7];

/// Places of base, links 1 to 6 and hand, by the shoulder and the joints.
pub(crate) fn links(shoulder: Vec3, mount: Quat, joints: &Joints) -> [Transform3; 8] {
    let mut at = Transform3 {
        translation: shoulder + mount * Vec3::new(0.0, 0.1225, 0.0),
        rotation: mount,
        scale: Vec3::ONE,
    };
    let mut places = [at; 8];
    for (k, ((from, axis, _), angle)) in JOINTS.iter().zip(joints).enumerate() {
        at = at.mul_transform(&Transform3 {
            translation: Vec3::from_array(*from),
            rotation: Quat::from_axis_angle(Vec3::from_array(*axis), *angle),
            scale: Vec3::ONE,
        });
        places[k + 1] = at;
    }
    places
}

/// The angle within these limits, turned fully around if that helps.
fn within([low, high]: [f64; 2], angle: f64) -> Option<f64> {
    [0.0, TAU, -TAU]
        .map(|by| angle + by)
        .into_iter()
        .find(|angle| (low..=high).contains(angle))
}

/// The joints that bring the hand here with the elbow swung by this much, if
/// the arm can do that. The wrist and the turn of the last link are as seen from the
/// shoulder, in the arm's own axes.
pub(crate) fn joints(w: Vec3, turned: Quat, swing: f64) -> [Option<Joints>; 2] {
    let d = w.length();
    let bent = (d * d - UPPER_M * UPPER_M - FORE_M * FORE_M) / (2.0 * UPPER_M * FORE_M);
    if !(-1.0..1.0).contains(&bent) {
        return [None; 2];
    }
    let elbow = bent.acos();
    let way = w / d;
    let along = (UPPER_M * UPPER_M + d * d - FORE_M * FORE_M) / (2.0 * d);
    let off = (UPPER_M * UPPER_M - along * along).max(0.0).sqrt();
    let side = way.cross(Vec3::Z).normalize_or(Vec3::X);
    let other = way.cross(side);
    let (sin, cos) = swing.sin_cos();
    let e = way * along + (side * cos + other * sin) * off;
    // The axes of the upper arm: up along it, and ahead where the elbow bends to.
    let z = -e / UPPER_M;
    let fore = (w - e) / FORE_M;
    let x = (fore - z * fore.dot(z)).normalize_or(z.any_orthonormal_vector());
    let y = z.cross(x);
    let upper = Quat::from_mat3(&rne_math::Mat3::from_cols(x, y, z));
    let rest = (upper * Quat::from_rotation_y(-elbow)).inverse() * turned;
    let (a, b) = (rest * Vec3::X, rest * Vec3::Z);
    let sixth = (-a.z).clamp(-1.0, 1.0).asin();
    let (fifth, seventh) = (a.y.atan2(a.x), (rest * Vec3::Y).z.atan2(b.z));
    let second = (-z.y).clamp(-1.0, 1.0).asin();
    [second, PI - second].map(|second| {
        let k = second.cos().signum();
        let first = (k * z.x).atan2(k * z.z);
        let third = (k * x.y).atan2(k * y.y);
        let found = [-first, -second, -third, elbow, -fifth, sixth, seventh];
        let mut fits = [0.0; 7];
        for (fit, (angle, (_, _, limits))) in fits.iter_mut().zip(found.iter().zip(&JOINTS)) {
            *fit = within(*limits, *angle)?;
        }
        Some(fits)
    })
}

/// A thick line: from, to, and its radius.
pub(crate) type Thick = (Vec3, Vec3, f64);

/// Upper arm and forearm.
pub(crate) fn limbs(shoulder: Vec3, mount: Quat, joints: &Joints) -> [Thick; 2] {
    let at = links(shoulder, mount, joints);
    let (elbow, wrist) = (at[4].translation, at[6].translation);
    [(shoulder, elbow, 0.046), (elbow, wrist, 0.040)]
}

/// How far a point is from a line between two, and how far along that is.
pub(crate) fn distance(p: Vec3, a: Vec3, b: Vec3) -> (f64, f64) {
    let way = b - a;
    let t = ((p - a).dot(way) / way.length_squared().max(1.0e-12)).clamp(0.0, 1.0);
    ((p - a - way * t).length(), t)
}

/// How close two lines come.
pub(crate) fn gap((a, b): (Vec3, Vec3), (c, d): (Vec3, Vec3)) -> f64 {
    let (u, v, w) = (b - a, d - c, a - c);
    let (uu, uv, vv) = (u.dot(u), u.dot(v), v.dot(v));
    let (uw, vw) = (u.dot(w), v.dot(w));
    let (flat, mut best) = (uu * vv - uv * uv, f64::INFINITY);
    if flat > 1.0e-12 {
        let (s, t) = ((uv * vw - vv * uw) / flat, (uu * vw - uv * uw) / flat);
        if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) {
            best = (a + u * s - c - v * t).length();
        }
    }
    [
        distance(a, c, d).0,
        distance(b, c, d).0,
        distance(c, a, b).0,
        distance(d, a, b).0,
    ]
    .into_iter()
    .fold(best, f64::min)
}
