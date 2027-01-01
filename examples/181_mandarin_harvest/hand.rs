//! The harvesting hand, in front of and below its camera: two fingers with
//! soft pads, and a pair of blades above them. It is drawn where the camera is
//! the origin and looks along -z.

use crate::form::Form;
use rne_math::{Quat, Vec3};
use rne_render::TriangleMesh;

/// Where the middle of a held fruit is, seen from the camera.
pub(crate) const GRIP: Vec3 = Vec3::new(0.0, -0.045, -0.122);
/// Half the gap between the pads of an open hand, and how far each blade opens.
pub(crate) const OPEN_M: f64 = 0.046;
pub(crate) const BLADES_RAD: f64 = 0.27;
/// Tip of the blades, and the screws that they turn about.
pub(crate) const TIP: Vec3 = Vec3::new(0.0, -0.0155, -0.140);
pub(crate) const SCREW: Vec3 = Vec3::new(0.0070, -0.0345, -0.066);

/// The parts of the hand, each of one material.
#[derive(Clone, Debug)]
pub(crate) struct Parts {
    /// Dark plastic, white rubber, steel.
    pub(crate) plastic: TriangleMesh,
    pub(crate) pads: TriangleMesh,
    pub(crate) steel: TriangleMesh,
}

/// Height of the pads' lower edge at this depth, and how high the pads are.
pub(crate) fn pad_low(z: f64) -> f64 {
    GRIP.y - 0.010 - 0.75 * (z + 0.122).max(0.0)
}
pub(crate) const PAD_HIGH_M: f64 = 0.0215;
/// From where to where the pads reach.
pub(crate) const PADS_Z: [f64; 2] = [-0.150, -0.084];

/// Draws the hand with half this gap between its pads, and its blades open by
/// this angle each.
pub(crate) fn hand(half_gap_m: f64, blades_rad: f64) -> Parts {
    let (mut plastic, mut pads, mut steel) = (Form::default(), Form::default(), Form::default());
    for side in [-1.0, 1.0] {
        finger(&mut plastic, &mut pads, side, half_gap_m);
        blade(&mut steel, side, blades_rad);
        // A screw with a dark socket.
        let up = blade_up();
        let at = Vec3::new(side * SCREW.x, SCREW.y, SCREW.z) + up * 0.0012;
        let ring = |r: f64, h: f64| (at + up * h, r);
        steel.tube(
            &[
                ring(0.0032, 0.0),
                ring(0.0032, 0.0012),
                ring(0.0028, 0.0016),
                ring(0.0017, 0.0016),
            ],
            20,
        );
        plastic.tube(&[ring(0.0018, 0.0014), ring(0.0001, 0.0013)], 6);
    }
    // What carries the blades.
    let (low, high) = (SCREW.y - 0.012, SCREW.y - 0.0022);
    steel.block(
        Vec3::new(-0.0135, low, SCREW.z - 0.006),
        Vec3::new(0.0135, high, -0.035),
    );
    plastic.block(
        Vec3::new(-0.032, low - 0.03, -0.055),
        Vec3::new(0.032, low, 0.0),
    );
    plastic.block(
        Vec3::new(-0.075, -0.100, -0.045),
        Vec3::new(0.075, -0.055, 0.01),
    );
    Parts {
        plastic: plastic.finish(),
        pads: pads.finish(),
        steel: steel.finish(),
    }
}

/// Square to the flat of the blades, upward.
fn blade_up() -> Vec3 {
    let ahead = (TIP - Vec3::new(0.0, SCREW.y, SCREW.z)).normalize();
    Vec3::X.cross(ahead).normalize()
}

fn blade(steel: &mut Form, side: f64, open_rad: f64) {
    let screw = Vec3::new(side * SCREW.x, SCREW.y, SCREW.z);
    let up = blade_up();
    let ahead = (TIP - Vec3::new(0.0, SCREW.y, SCREW.z)).normalize();
    let long = (TIP - Vec3::new(0.0, SCREW.y, SCREW.z)).length();
    let turn = Quat::from_axis_angle(up, -side * open_rad);
    // Seen from above, outward and ahead of the screw; the edge is a bevel.
    let at = |x: f64, z: f64, h: f64| {
        screw + turn * (Vec3::X * (side * (x - SCREW.x)) + ahead * z + up * h)
    };
    let edge = [[0.0024, 0.004], [0.0036, 0.020], [0.0003, long]];
    let back = [[0.0125, 0.0], [0.0125, -0.007], [0.0024, -0.007]];
    let outline: Vec<Vec3> = edge
        .iter()
        .chain(&back)
        .map(|[x, z]| at(*x, *z, 0.0))
        .collect();
    steel.plate(&outline, up * 0.0014);
    // The ground edge, a little lower at its rim.
    for k in 0..2 {
        let ([x0, z0], [x1, z1]) = (edge[k], edge[k + 1]);
        let wide = |z: f64| 0.0018 * (1.0 - z / long) + 0.0005;
        steel.face(&[
            at(x0 + wide(z0), z0, 0.00145),
            at(x1 + wide(z1), z1, 0.00145),
            at(x1 - 0.0002, z1, 0.0007),
            at(x0 - 0.0006, z0, 0.0007),
        ]);
    }
}

/// A finger: it comes up from below and reaches past the fruit, with a toothed
/// pad on its inner side.
fn finger(plastic: &mut Form, pads: &mut Form, side: f64, half_gap_m: f64) {
    let pad = 0.0045;
    let inner = half_gap_m + pad;
    let (root, tip) = (-0.070, -0.152);
    // Where it is at each depth, and how thick from in to out and up.
    let at = |x: f64, y: f64, z: f64| Vec3::new(side * x, pad_low(z) + y, z);
    let parts = 12;
    let shape = |k: usize| {
        let t = k as f64 / parts as f64;
        let wide = 0.0025 + 0.0125 * (1.0 - t.powi(3));
        (
            root + (tip - root) * t,
            wide,
            0.014 + 0.008 * (1.0 - t.powi(6)),
        )
    };
    for k in 0..parts {
        let ((z0, w0, h0), (z1, w1, h1)) = (shape(k), shape(k + 1));
        let ring = |z: f64, w: f64, h: f64| {
            [
                at(inner, 0.0, z),
                at(inner, h, z),
                at(inner + 0.7 * w, h, z),
                at(inner + w, 0.7 * h, z),
                at(inner + w, 0.0, z),
            ]
        };
        let (a, b) = (ring(z0, w0, h0), ring(z1, w1, h1));
        for j in 0..a.len() {
            let n = (j + 1) % a.len();
            plastic.face(&[a[j], b[j], b[n], a[n]]);
        }
        if k + 1 == parts {
            plastic.face(&b);
        }
    }
    // Teeth, each a wedge across the pad.
    let ([last, first], teeth) = (PADS_Z, 18);
    let step = (last - first) / f64::from(teeth);
    for k in 0..teeth {
        let z = first + step * f64::from(k);
        let points = [
            [inner, z],
            [half_gap_m + 0.0016, z],
            [half_gap_m, z + 0.5 * step],
            [half_gap_m + 0.0016, z + step],
            [inner, z + step],
        ];
        let wedge: Vec<Vec3> = points.iter().map(|[x, z]| at(*x, 0.0, *z)).collect();
        pads.plate(&wedge, Vec3::Y * PAD_HIGH_M);
    }
}
