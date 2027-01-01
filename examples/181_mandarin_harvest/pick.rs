//! What the hand does: which fruits it picks and how it moves for them.

use crate::hand::{BLADES_RAD, GRIP, OPEN_M};
use crate::pile::INNER_M;
use crate::tree::{distance, Fruit, Tree};
use rne_math::{Quat, Transform3, Vec3};

/// Where the crate for the picked fruit stands, the middle of its floor inside,
/// and how it is turned.
pub(crate) const CRATE: Vec3 = Vec3::new(1.15, 0.50, 1.95);
pub(crate) const CRATE_TURN: f64 = 0.35;
/// How far the hand stops before the fruit, and then goes back.
const BEFORE_M: f64 = 0.17;

/// One pick from start to end.
pub(crate) const PICK_S: f64 = 11.0;
const CLOSES_S: f64 = 4.55;
const CUTS_S: f64 = 5.1;
const CUT_S: f64 = 5.35;
/// When the blades are through the stalk.
pub(crate) const CUT_OFF_S: f64 = CUT_S - 0.06;
/// When the hand lets the fruit go, in the crate.
const OPENS_S: f64 = 8.75;

/// Where the camera is and how it looks: `turn` to the left, `dip` down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Stand {
    pub(crate) at: Vec3,
    pub(crate) turn: f64,
    pub(crate) dip: f64,
}

impl Stand {
    fn rotation(&self) -> Quat {
        Quat::from_rotation_y(self.turn) * Quat::from_rotation_x(-self.dip)
    }

    /// The camera's pose.
    pub(crate) fn pose(&self) -> Transform3 {
        Transform3 {
            translation: self.at,
            rotation: self.rotation(),
            scale: Vec3::ONE,
        }
    }

    /// The stand from which a held fruit is here.
    fn holding(fruit: Vec3, turn: f64, dip: f64) -> Self {
        let stand = Self {
            at: Vec3::ZERO,
            turn,
            dip,
        };
        Self {
            at: fruit - stand.rotation() * GRIP,
            ..stand
        }
    }
}

/// What the hand is at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Phase {
    Look,
    Approach,
    Reach,
    Grip,
    Cut,
    Retreat,
    Carry,
    Release,
    Return,
}

impl Phase {
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Look => "look",
            Self::Approach => "approach",
            Self::Reach => "reach",
            Self::Grip => "grip",
            Self::Cut => "cut",
            Self::Retreat => "retreat",
            Self::Carry => "carry",
            Self::Release => "release",
            Self::Return => "return",
        }
    }

    fn at(time_s: f64) -> Self {
        [
            (0.5, Self::Look),
            (3.0, Self::Approach),
            (CLOSES_S, Self::Reach),
            (CUTS_S, Self::Grip),
            (CUT_S, Self::Cut),
            (6.3, Self::Retreat),
            (OPENS_S, Self::Carry),
            (9.2, Self::Release),
        ]
        .iter()
        .find(|(until, _)| time_s < *until)
        .map_or(Self::Return, |(_, phase)| *phase)
    }
}

/// The hand at an instant.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Moment {
    pub(crate) stand: Stand,
    pub(crate) half_gap_m: f64,
    pub(crate) blades_rad: f64,
    pub(crate) phase: Phase,
    /// The fruit has been cut off; the hand has let it go.
    pub(crate) cut: bool,
    pub(crate) let_go: bool,
}

/// One pick, planned.
#[derive(Clone, Debug)]
pub(crate) struct Pick {
    /// Which fruit of the tree.
    pub(crate) fruit: usize,
    /// Pieces of twig and other fruits that the hand goes through: it and the
    /// wood do not bend.
    pub(crate) struck: usize,
    radius_m: f64,
    /// A time it starts, how long it takes, and where it goes.
    moves: Vec<(f64, f64, Stand)>,
    start: Stand,
}

/// From 0 to 1 without a jerk.
fn smooth(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)
}

impl Pick {
    /// The hand at `time_s` after the start. Moves add up where they overlap.
    pub(crate) fn at(&self, time_s: f64) -> Moment {
        let mut stand = self.start;
        let mut from = self.start;
        for (start, long, to) in &self.moves {
            let part = smooth((time_s - start) / long);
            stand.at += (to.at - from.at) * part;
            stand.turn += (to.turn - from.turn) * part;
            stand.dip += (to.dip - from.dip) * part;
            from = *to;
        }
        let closed = smooth((time_s - CLOSES_S) / 0.45) - smooth((time_s - OPENS_S) / 0.35);
        let opens = smooth((time_s - 2.9) / 0.5) - smooth((time_s - CUTS_S) / 0.25);
        // The teeth go a little into the peel.
        let held = self.radius_m - 0.0008;
        Moment {
            stand,
            half_gap_m: OPEN_M + (held - OPEN_M) * closed,
            blades_rad: 0.02 + BLADES_RAD * opens,
            phase: Phase::at(time_s),
            cut: time_s >= CUT_OFF_S,
            let_go: time_s >= OPENS_S + 0.08,
        }
    }
}

/// How much is in the way of a hand that comes to this fruit from there.
fn hindrance(tree: &Tree, fruit: &Fruit, gone: &[usize], turn: f64, dip: f64) -> (usize, f64) {
    let hand = Stand::holding(fruit.at, turn, dip);
    let back = hand.rotation() * Vec3::Z;
    let (grip, eye) = (fruit.at + back * 0.03, hand.at);
    let paths = [
        (grip, grip + back * 0.45, 0.052),
        (eye - back * 0.05, eye + back * 0.35, 0.040),
    ];
    let (mut struck, mut cost) = (0, 0.0);
    for (a, b, thick) in paths {
        for (from, to, r) in &tree.lines {
            let gap = [0.0, 0.5, 1.0]
                .map(|t| distance(from.lerp(*to, t), a, b).0)
                .into_iter()
                .fold(f64::INFINITY, f64::min);
            if gap < thick + r {
                struck += 1;
                cost += 1.0 + 100.0 * r;
            }
        }
        for (k, other) in tree.fruits.iter().enumerate() {
            if gone.contains(&k) || other.at == fruit.at {
                continue;
            }
            if distance(other.at, a, b).0 < thick + other.radius_m {
                struck += 1;
                cost += 4.0;
            }
        }
    }
    (struck, cost)
}

/// Plans picks of the fruits that are easiest to reach from the front, one
/// after the other. The hand looks at the next fruit as it comes back.
pub(crate) fn plan(tree: &Tree, count: usize) -> Vec<Pick> {
    let mut gone: Vec<usize> = Vec::new();
    let mut ways = Vec::new();
    for _ in 0..count {
        let mut best: Option<(f64, (usize, usize), f64, f64)> = None;
        for (k, fruit) in tree.fruits.iter().enumerate() {
            let p = fruit.at;
            if gone.contains(&k) || p.z < 0.45 || !(0.75..1.5).contains(&p.y) || p.x.abs() > 0.75 {
                continue;
            }
            for turn in [-0.45, -0.2, 0.0, 0.2, 0.45] {
                for dip in [0.1, 0.2, 0.32] {
                    let straight = (turn - 0.6 * p.x).abs();
                    let (struck, cost) = hindrance(tree, fruit, &gone, turn, dip);
                    let cost = cost + straight - 0.8 * p.z;
                    if best.is_none_or(|(least, ..)| cost < least) {
                        best = Some((cost, (k, struck), turn, dip));
                    }
                }
            }
        }
        let Some((_, k, turn, dip)) = best else { break };
        gone.push(k.0);
        ways.push((k, turn, dip));
    }
    let look = |k: usize| {
        // Most of the tree in view, the fruit ahead.
        let p = tree.fruits[k].at;
        Stand {
            at: Vec3::new(0.6 * p.x, p.y.max(0.9) + 0.14, p.z + 0.72),
            turn: -0.25 * p.x,
            dip: 0.28,
        }
    };
    let mut start = ways.first().map(|(k, ..)| look(k.0));
    let mut picks = Vec::new();
    for (n, ((k, struck), turn, dip)) in ways.iter().enumerate() {
        let fruit = &tree.fruits[*k];
        let grip = Stand::holding(fruit.at, *turn, *dip);
        let back = grip.rotation() * Vec3::Z;
        let moved = |by: Vec3| Stand {
            at: grip.at + by,
            ..grip
        };
        // Into the crate, a little further along each time.
        let spot = Vec3::new(0.10 - 0.09 * (n % 3) as f64, 0.0, 0.03);
        let over = Quat::from_rotation_y(CRATE_TURN) * spot + CRATE;
        let down =
            |high: f64, dip: f64| Stand::holding(over + Vec3::Y * high, CRATE_TURN - 0.25, dip);
        let next = ways.get(n + 1).map_or(*k, |way| way.0 .0);
        let begin = start.unwrap_or(grip);
        picks.push(Pick {
            fruit: *k,
            struck: *struck,
            radius_m: fruit.radius_m,
            start: begin,
            moves: vec![
                (0.4, 2.7, moved(back * BEFORE_M)),
                (2.9, 1.6, grip),
                (5.45, 1.0, moved(back * 0.26 + Vec3::Y * 0.015)),
                (6.1, 1.9, down(INNER_M.y + 0.10, 1.05)),
                (7.7, 1.0, down(INNER_M.y * 0.5 + 0.13, 1.12)),
                (9.1, 0.8, down(INNER_M.y + 0.14, 1.0)),
                (9.5, 1.5, look(next)),
            ],
        });
        start = Some(look(next));
    }
    picks
}
