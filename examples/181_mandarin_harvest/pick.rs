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
/// When a hand that got nothing is back, and one that turned around before.
const EMPTY_S: f64 = 7.6;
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
    pub(crate) fn rotation(&self) -> Quat {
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
    pub(crate) fn holding(fruit: Vec3, turn: f64, dip: f64) -> Self {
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
    /// Whether it gets cut off, and whether the hand then holds it.
    pub(crate) cuts: bool,
    pub(crate) holds: bool,
    /// Whether the hand closes at all.
    grips: bool,
    /// How long all of it takes.
    pub(crate) long_s: f64,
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
        // A hand that feels nothing opens again on its way back.
        let opened_s = if self.holds { OPENS_S } else { 6.6 };
        let acts = f64::from(u8::from(self.grips));
        let closed = smooth((time_s - CLOSES_S) / 0.45) - smooth((time_s - opened_s) / 0.35);
        let opens = smooth((time_s - 2.9) / 0.5) - smooth((time_s - CUTS_S) / 0.25);
        let (closed, opens) = (closed * acts, opens * acts);
        // The teeth go a little into the peel.
        let held = self.radius_m - 0.0008;
        Moment {
            stand,
            half_gap_m: OPEN_M + (held - OPEN_M) * closed,
            blades_rad: 0.02 + BLADES_RAD * opens,
            phase: Phase::at(time_s),
            cut: self.cuts && time_s >= CUT_OFF_S,
            let_go: self.holds && time_s >= OPENS_S + 0.08,
        }
    }
}

/// What comes of a grip: which fruit, whether the stalk is cut, whether the
/// hand holds it, and how much it went through.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Outcome {
    pub(crate) fruit: usize,
    pub(crate) cuts: bool,
    pub(crate) holds: bool,
    pub(crate) struck: usize,
}

impl Pick {
    /// A hand that stands still at each of `ways`, and grips at the last of
    /// them, with this outcome, or turns around there. `crated` fruits were put down before.
    pub(crate) fn along(
        tree: &Tree,
        ways: &[Stand],
        (outcome, grips): (Option<Outcome>, bool),
        next: Stand,
        crated: usize,
    ) -> Self {
        let mut moves: Vec<(f64, f64, Stand)> = ways[1..]
            .iter()
            .enumerate()
            .map(|(k, way)| (0.4 + 0.8 * k as f64, 0.8, *way))
            .collect();
        let last = *ways.last().expect("a hand is somewhere");
        let back = Stand {
            at: last.at + last.rotation() * Vec3::Z * 0.26 + Vec3::Y * 0.015,
            ..last
        };
        let came = outcome.unwrap_or(Outcome {
            fruit: 0,
            cuts: false,
            holds: false,
            struck: 0,
        });
        let long_s = if came.holds {
            let [over, in_it, above] = into_crate(crated);
            moves.extend([
                (5.45, 1.0, back),
                (6.1, 1.9, over),
                (7.7, 1.0, in_it),
                (9.1, 0.8, above),
                (9.5, 1.5, next),
            ]);
            PICK_S
        } else if grips {
            moves.extend([(5.45, 1.0, back), (6.3, 1.2, next)]);
            EMPTY_S
        } else {
            let end = 0.4 + 0.8 * (ways.len() - 1) as f64;
            moves.push((end, 1.2, next));
            end + 1.3
        };
        Self {
            fruit: came.fruit,
            cuts: came.cuts,
            holds: came.holds,
            grips,
            long_s,
            struck: came.struck,
            radius_m: if came.holds {
                tree.fruits[came.fruit].radius_m
            } else {
                0.006
            },
            moves,
            start: ways[0],
        }
    }
}

/// What is in the way of a hand that goes straight to where it grips.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Hindrance {
    /// Pieces of twig, and the thickest of them, by half.
    pub(crate) twigs: usize,
    pub(crate) thickest_m: f64,
    pub(crate) fruits: usize,
    cost: f64,
}

impl Hindrance {
    pub(crate) const fn count(&self) -> usize {
        self.twigs + self.fruits
    }
}

/// Looks for what is in the way of a hand that comes to grip this fruit here.
pub(crate) fn hindrance(tree: &Tree, fruit: &Fruit, gone: &[usize], hand: &Stand) -> Hindrance {
    let back = hand.rotation() * Vec3::Z;
    let (grip, eye) = (hand.pose().transform_point(GRIP) + back * 0.03, hand.at);
    let paths = [
        (grip, grip + back * 0.45, 0.052),
        (eye - back * 0.05, eye + back * 0.35, 0.040),
    ];
    let mut found = Hindrance::default();
    for (a, b, thick) in paths {
        for (from, to, r) in &tree.lines {
            let gap = [0.0, 0.5, 1.0]
                .map(|t| distance(from.lerp(*to, t), a, b).0)
                .into_iter()
                .fold(f64::INFINITY, f64::min);
            if gap < thick + r {
                found.twigs += 1;
                found.thickest_m = found.thickest_m.max(*r);
                found.cost += 1.0 + 100.0 * r;
            }
        }
        for (k, other) in tree.fruits.iter().enumerate() {
            if gone.contains(&k) || other.at == fruit.at {
                continue;
            }
            if distance(other.at, a, b).0 < thick + other.radius_m {
                found.fruits += 1;
                found.cost += 4.0;
            }
        }
    }
    found
}

/// Over the crate, down into it and up again with the `n`th fruit, a little
/// further along each time.
fn into_crate(n: usize) -> [Stand; 3] {
    let spot = Vec3::new(0.10 - 0.09 * (n % 3) as f64, 0.0, 0.03);
    let over = Quat::from_rotation_y(CRATE_TURN) * spot + CRATE;
    [
        (INNER_M.y + 0.10, 1.05),
        (INNER_M.y * 0.5 + 0.13, 1.12),
        (INNER_M.y + 0.14, 1.0),
    ]
    .map(|(high, dip)| Stand::holding(over + Vec3::Y * high, CRATE_TURN - 0.25, dip))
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
                    let hand = Stand::holding(fruit.at, turn, dip);
                    let found = hindrance(tree, fruit, &gone, &hand);
                    let (struck, cost) = (found.count(), found.cost);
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
        let [over, in_it, above] = into_crate(n);
        let next = ways.get(n + 1).map_or(*k, |way| way.0 .0);
        let begin = start.unwrap_or(grip);
        picks.push(Pick {
            fruit: *k,
            cuts: true,
            holds: true,
            grips: true,
            long_s: PICK_S,
            struck: *struck,
            radius_m: fruit.radius_m,
            start: begin,
            moves: vec![
                (0.4, 2.7, moved(back * BEFORE_M)),
                (2.9, 1.6, grip),
                (5.45, 1.0, moved(back * 0.26 + Vec3::Y * 0.015)),
                (6.1, 1.9, over),
                (7.7, 1.0, in_it),
                (9.1, 0.8, above),
                (9.5, 1.5, look(next)),
            ],
        });
        start = Some(look(next));
    }
    picks
}
