//! Getting up after a fall, by the robot's own motors and from its own sensors: it folds its legs,
//! rolls over its lower side onto its belly if it does not lie on it, and pushes itself up.
//!
//! The simulation lets the legs pass through each other and through the body. The poses here keep
//! them apart, so that a real robot could go through them too.

use crate::own::Frame;
use rne_math::{Quat, Vec3};
use std::array::from_fn;

/// Hip, thigh and calf, in radians.
type Leg = [f64; 3];

/// The legs folded beside the body, and stretched to stand.
const FOLDED: Leg = [0.0, 1.36, -2.72];
const STANDING: Leg = [0.0, 0.8, -1.5];
/// Rolling over the right side: how long to take to each pose, in seconds, and the left and the
/// right legs' angles in it. Found by search, for the least that turns it over with the legs apart:
/// the legs swing over the body, press on the ground behind its back, and it falls on its belly.
const ROLL: [(f64, Leg, Leg); 5] = [
    (0.47, [0.44, 2.98, -2.72], [0.48, 1.36, -2.72]),
    (0.61, [0.44, 3.48, -0.98], [0.48, 2.34, -2.72]),
    (0.60, [0.51, 3.48, -0.98], [-1.04, 2.34, -1.42]),
    (0.60, FOLDED, FOLDED),
    (0.30, FOLDED, FOLDED),
];
/// How long folding the legs takes, standing up, and standing before it counts, in seconds.
const FOLD_S: f64 = 0.7;
const RISE_S: f64 = 1.0;
const STAND_S: f64 = 0.4;
/// Folded, it waits until it turns slower than this, in rad/s, and at most so long, in seconds.
const STILL_RAD_S: f64 = 0.4;
const WAIT_S: f64 = 1.0;
/// Cosine of the lean up to which it lies on its belly and can push itself up, and stands.
const ON_BELLY_COS: f64 = 0.8;
const UPRIGHT_COS: f64 = 0.88;
/// Standing, its feet carry at least this much together, in N: about half its weight.
const CARRIED_N: f64 = 75.0;
/// It rolls to the side it leans to, if the sine of that lean is at least this.
const LEANS_SIN: f64 = 0.1;
/// It tries so often.
const MOST_TRIES: u32 = 5;

/// How far it has got.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    /// It is at it.
    Going,
    /// It stands on its feet.
    Up,
    /// It has tried often enough.
    GaveUp,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Part {
    Fold,
    Wait,
    /// Which pose of [`ROLL`] it goes to.
    Roll(usize),
    Rise,
    Stand,
}

/// One attempt at getting up after another.
#[derive(Clone, Debug)]
pub struct GetUp {
    part: Part,
    /// Time in this part, in seconds.
    since_s: f64,
    /// The legs' angles at the start of this part.
    from: [f64; 12],
    /// Rolls over its left side instead of its right.
    left: bool,
    tries: u32,
}

impl GetUp {
    /// Starts with joint angles `q`, in the order of [`Frame`].
    pub fn new(q: [f64; 12]) -> Self {
        Self {
            part: Part::Fold,
            since_s: 0.0,
            from: q,
            left: false,
            tries: 0,
        }
    }

    /// Where to hold the joints now, in radians.
    pub fn targets(&self) -> [f64; 12] {
        let (to, takes_s) = match self.part {
            Part::Fold => ([FOLDED; 4], FOLD_S),
            Part::Wait => ([FOLDED; 4], 0.0),
            Part::Roll(pose) => {
                let (takes_s, left, right) = ROLL[pose];
                (self.sides(left, right), takes_s)
            }
            Part::Rise => ([STANDING; 4], RISE_S),
            Part::Stand => ([STANDING; 4], 0.0),
        };
        let share = if takes_s > 0.0 {
            (self.since_s / takes_s).min(1.0)
        } else {
            1.0
        };
        from_fn(|i| {
            let from = self.from[i];
            from + (to[i / 3][i % 3] - from) * share
        })
    }

    /// The four legs from the angles for a roll over the right side.
    fn sides(&self, left: Leg, right: Leg) -> [Leg; 4] {
        if self.left {
            let [left, right] = [left, right].map(|[hip, thigh, calf]| [-hip, thigh, calf]);
            [right, left, right, left]
        } else {
            [left, right, left, right]
        }
    }

    /// Takes in the sensors' readings after `dt_s` seconds; `turning_rad_s` is the gyro's.
    pub fn step(&mut self, frame: &Frame, turning_rad_s: Vec3, dt_s: f64) -> Progress {
        self.since_s += dt_s;
        let [x, y, z, w] = frame.attitude;
        let up = Quat::from_xyzw(x, y, z, w).conjugate() * Vec3::Z;
        match self.part {
            Part::Fold if self.since_s >= FOLD_S => self.go(Part::Wait),
            Part::Wait
                if turning_rad_s.length() < STILL_RAD_S && self.since_s > 0.05
                    || self.since_s >= WAIT_S =>
            {
                if self.tries == MOST_TRIES {
                    return Progress::GaveUp;
                }
                self.tries += 1;
                if up.z >= ON_BELLY_COS {
                    self.go(Part::Rise);
                } else {
                    // What stopped it on one side may not be on the other.
                    self.left = if self.tries > 1 {
                        !self.left
                    } else {
                        up.y < -LEANS_SIN
                    };
                    self.go(Part::Roll(0));
                }
            }
            Part::Roll(pose) if self.since_s >= ROLL[pose].0 => {
                self.go(if pose + 1 < ROLL.len() {
                    Part::Roll(pose + 1)
                } else {
                    Part::Wait
                });
            }
            Part::Rise if up.z < ON_BELLY_COS => self.start_over(frame),
            Part::Rise if self.since_s >= RISE_S => self.go(Part::Stand),
            Part::Stand if self.since_s >= STAND_S => {
                let carried_n: f64 = frame.foot_force.iter().sum();
                if up.z >= UPRIGHT_COS && carried_n >= CARRIED_N {
                    return Progress::Up;
                }
                self.start_over(frame);
            }
            _ => {}
        }
        Progress::Going
    }

    fn go(&mut self, part: Part) {
        self.since_s = f64::INFINITY;
        self.from = self.targets();
        self.part = part;
        self.since_s = 0.0;
    }

    fn start_over(&mut self, frame: &Frame) {
        self.part = Part::Fold;
        self.since_s = 0.0;
        self.from = frame.q;
    }
}
