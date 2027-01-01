//! What comes of a grip, from where the fingers, the blades, the fruit and its
//! stalk are: nothing here knows what the hand was after.

use crate::hand::{pad_low, BLADES_RAD, GRIP, OPEN_M, PADS_Z, PAD_HIGH_M, SCREW, TIP};
use crate::pick::{hindrance, Outcome, Stand};
use crate::tree::{Tree, FLATNESS};
use rne_math::Vec3;

/// A fruit whose middle is further from the grip than this is not in the hand.
const IN_HAND_M: f64 = 0.06;
/// Blades that go deeper into the peel than this hurt it.
const PEEL_M: f64 = 0.001;

/// How a grip went.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Verdict {
    pub(crate) fruit: usize,
    /// The middle of the fruit from where the hand holds it best: right, up
    /// and back.
    pub(crate) off_m: Vec3,
    /// Both fingers get past it, and close on it with their pads.
    pub(crate) holds: bool,
    /// How much stalk is left on the fruit, if the blades get it.
    pub(crate) stub_m: Option<f64>,
    /// How deep the blades go into the fruit.
    pub(crate) peel_m: f64,
    /// Pieces of twig and other fruits that the hand went through.
    pub(crate) struck: usize,
}

impl Verdict {
    /// Looks at the fruits on the tree that a hand here has between its fingers.
    pub(crate) fn of(tree: &Tree, gone: &[usize], hand: &Stand) -> Option<Self> {
        let eye = hand.pose().inverse();
        let off = |k: usize| eye.transform_point(tree.fruits[k].at) - GRIP;
        let fruit = (0..tree.fruits.len())
            .filter(|k| !gone.contains(k))
            .min_by(|a, b| off(*a).length().total_cmp(&off(*b).length()))?;
        let off_m = off(fruit);
        if off_m.length() > IN_HAND_M {
            return None;
        }
        let it = &tree.fruits[fruit];
        let at = off_m + GRIP;
        let high = at.y - pad_low(at.z);
        let holds = at.x.abs() + it.radius_m < OPEN_M
            && (PADS_Z[0]..PADS_Z[1]).contains(&at.z)
            && (0.0..PAD_HIGH_M).contains(&high);
        let stalk: Vec<Vec3> = it.stalk.iter().map(|p| eye.transform_point(*p)).collect();
        // The blades in the frame of the fruit, where it is a ball of radius one.
        let round = |p: Vec3| {
            let p = hand.pose().transform_point(p) - it.at;
            Vec3::new(p.x, p.y / FLATNESS, p.z) / it.radius_m
        };
        let peel_m = blades()
            .map(|p| {
                let p = round(p);
                // It has a hollow where the stalk is.
                let skin = if p.y > 0.0 {
                    let wide = p.x.hypot(p.z) / p.length().max(1.0e-9);
                    1.0 - 0.07 * (1.0 - (wide / 0.45).min(1.0))
                } else {
                    1.0
                };
                (skin - p.length()) * it.radius_m * FLATNESS
            })
            .fold(0.0, f64::max);
        Some(Self {
            fruit,
            off_m,
            holds,
            stub_m: cut(&stalk),
            peel_m,
            struck: hindrance(tree, it, gone, hand).0,
        })
    }

    /// Whether the blades hurt the fruit.
    pub(crate) fn hurts(&self) -> bool {
        self.peel_m > PEEL_M
    }

    /// What the hand then has.
    pub(crate) fn outcome(&self) -> Outcome {
        Outcome {
            fruit: self.fruit,
            cuts: self.stub_m.is_some(),
            holds: self.holds && self.stub_m.is_some(),
            struck: self.struck,
        }
    }
}

/// From the screws ahead to the tip: where from, which way and how far.
fn ahead() -> (Vec3, Vec3, f64) {
    let from = Vec3::new(0.0, SCREW.y, SCREW.z);
    let way = TIP - from;
    (from, way.normalize(), way.length())
}

/// Points on the closed blades.
fn blades() -> impl Iterator<Item = Vec3> {
    let (from, way, long) = ahead();
    (0..=30).flat_map(move |k| {
        let t = f64::from(k) / 30.0;
        let wide = 0.0125 * (1.0 - t) + 0.0005;
        (-4..=4).map(move |j| from + way * (t * long) + Vec3::X * (wide * f64::from(j) / 4.0))
    })
}

/// How much of a stalk, which ends at the fruit, is left when the blades close:
/// it has to go through between them while they are open.
fn cut(stalk: &[Vec3]) -> Option<f64> {
    let (from, way, long) = ahead();
    let up = Vec3::X.cross(way).normalize();
    let mut left = 0.0;
    for pair in stalk.windows(2).rev() {
        let (b, a) = (pair[0], pair[1]);
        let (over_a, over_b) = ((a - from).dot(up), (b - from).dot(up));
        if over_a <= 0.0 && over_b > 0.0 {
            let t = over_a / (over_a - over_b);
            let p = a.lerp(b, t);
            let far = (p - from).dot(way);
            let gap = 0.002 + far * BLADES_RAD.sin();
            let inside = (0.004..long).contains(&far) && p.x.abs() < gap;
            return inside.then_some(left + (p - a).length());
        }
        left += (b - a).length();
    }
    None
}
