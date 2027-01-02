//! The hand: two thin jaws that hold the stalk of a truss, blades just above them that
//! cut it, and a camera above. It is drawn where the camera is the origin and looks
//! along -z.

use crate::form::Form;
use crate::limb::Thick;
use rne_math::{Quat, Transform3, Vec3};
use rne_render::TriangleMesh;

/// Where a stalk is held, seen from the camera.
pub(crate) const GRIP: Vec3 = Vec3::new(0.0, -0.050, -0.165);
/// Half the gap between open jaws.
pub(crate) const OPEN_M: f64 = 0.032;
/// From where to where the jaws hold, and how far above them the blades cut.
pub(crate) const JAWS_Z: [f64; 2] = [-0.188, -0.115];
pub(crate) const CUT_UP_M: f64 = 0.009;
/// The wrist from the camera.
pub(crate) const WRIST: Vec3 = Vec3::new(0.0, -0.055, 0.060);
/// Radius of the lines that stand for the jaws.
const JAW_M: f64 = 0.007;

/// Where the camera is and how it looks: `turn` to the left from -z, `dip` down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Stand {
    pub(crate) at: Vec3,
    pub(crate) turn: f64,
    pub(crate) dip: f64,
}

impl Stand {
    pub(crate) fn rotation(&self) -> Quat {
        Quat::from_rotation_y(self.turn) * Quat::from_rotation_x(-self.dip)
    }

    pub(crate) fn pose(&self) -> Transform3 {
        Transform3 {
            translation: self.at,
            rotation: self.rotation(),
            scale: Vec3::ONE,
        }
    }

    pub(crate) fn grip(&self) -> Vec3 {
        self.pose().transform_point(GRIP)
    }

    /// The stand that holds a stalk here.
    pub(crate) fn holding(at: Vec3, turn: f64, dip: f64) -> Self {
        let stand = Self {
            at: Vec3::ZERO,
            turn,
            dip,
        };
        Self {
            at: at - stand.rotation() * GRIP,
            ..stand
        }
    }

    pub(crate) fn moved(&self, by: Vec3) -> Self {
        Self {
            at: self.at + by,
            ..*self
        }
    }

    pub(crate) fn toward(&self, to: &Self, part: f64) -> Self {
        Self {
            at: self.at.lerp(to.at, part),
            turn: self.turn + (to.turn - self.turn) * part,
            dip: self.dip + (to.dip - self.dip) * part,
        }
    }

    /// The hand as thick lines, the jaws first.
    pub(crate) fn lines(&self, half_gap_m: f64) -> [Thick; 5] {
        let x = half_gap_m + JAW_M;
        let line = |a: [f64; 3], b: [f64; 3], r: f64| {
            let at = |p| self.pose().transform_point(Vec3::from_array(p));
            (at(a), at(b), r)
        };
        [
            line([x, GRIP.y, -0.186], [x, -0.054, -0.07], JAW_M),
            line([-x, GRIP.y, -0.186], [-x, -0.054, -0.07], JAW_M),
            line([-0.028, -0.055, -0.052], [0.028, -0.055, -0.052], 0.020),
            line([0.0, -0.055, -0.04], WRIST.to_array(), 0.030),
            line([0.0, 0.0, 0.012], [0.0, -0.03, 0.02], 0.022),
        ]
    }
}

/// The hand in parts of one material each: dark plastic, rubber, steel.
pub(crate) fn hand(half_gap_m: f64, blades_m: f64) -> [TriangleMesh; 3] {
    let [mut plastic, mut pads, mut steel] = [Form::default(), Form::default(), Form::default()];
    let [tip, root] = [JAWS_Z[0], -0.060];
    for side in [-1.0, 1.0] {
        let inner = half_gap_m + 0.003;
        let outline = |high: f64| {
            [
                [inner, tip],
                [inner + 0.004, tip],
                [inner + 0.012, -0.10],
                [inner + 0.012, root],
                [inner, root],
            ]
            .map(|[x, z]| Vec3::new(side * x, high, z))
        };
        plastic.plate(&outline(GRIP.y - 0.006), Vec3::Y * 0.012);
        pads.block(
            Vec3::new((side * half_gap_m).min(side * inner), GRIP.y - 0.005, tip),
            Vec3::new(
                (side * half_gap_m).max(side * inner),
                GRIP.y + 0.005,
                JAWS_Z[1],
            ),
        );
        // A blade, its edge ground thin.
        let y = GRIP.y + CUT_UP_M - 0.001 + 0.0006 * side;
        let blade = [
            [blades_m, tip],
            [blades_m + 0.008, tip],
            [inner + 0.010, -0.11],
            [inner + 0.010, -0.085],
            [blades_m, -0.10],
        ]
        .map(|[x, z]| Vec3::new(side * x, y, z));
        steel.plate(&blade, Vec3::Y * 0.0012);
        steel.tube(
            &[
                (Vec3::new(side * (inner + 0.006), y, -0.092), 0.0030),
                (Vec3::new(side * (inner + 0.006), y + 0.004, -0.092), 0.0028),
            ],
            12,
        );
    }
    plastic.block(
        Vec3::new(-0.052, -0.073, -0.064),
        Vec3::new(0.052, -0.040, -0.036),
    );
    plastic.tube(
        &[
            (Vec3::new(0.0, -0.055, -0.036), 0.029),
            (WRIST - Vec3::Z * 0.02, 0.029),
            (WRIST - Vec3::Z * 0.01, 0.018),
        ],
        24,
    );
    // The camera on its bracket.
    plastic.block(
        Vec3::new(-0.030, -0.012, 0.004),
        Vec3::new(0.030, 0.012, 0.026),
    );
    plastic.block(
        Vec3::new(-0.008, -0.035, 0.006),
        Vec3::new(0.008, -0.012, 0.016),
    );
    [plastic, pads, steel].map(Form::finish)
}
