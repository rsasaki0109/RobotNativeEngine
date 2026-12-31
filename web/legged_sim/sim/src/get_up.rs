//! Getting up after a fall, by the robot's own motors and from its own sensors: it folds its legs,
//! rolls over its lower side onto its belly if it does not lie on it, and pushes itself up.
//!
//! The simulation lets the legs pass through each other and through the body. The poses here keep
//! them apart, so that a real robot could go through them too.

use crate::own::Frame;
use rne_locomotion::{Quadruped, TrotParams};
use rne_math::{Quat, Vec3};
use std::array::from_fn;

/// Hip, thigh and calf, in radians.
type Leg = [f64; 3];

/// The legs folded beside the body.
const FOLDED: Leg = [0.0, 1.36, -2.72];
/// Furthest it stands with its feet out of the middle, on a slope, in metres.
const MOST_ASIDE_M: f64 = 0.13;
/// It may lie as steep as this, 11 degrees, on the edge of a step: only what is more is a slope.
const LEVEL_TAN: f64 = 0.2;
/// If it leaned too far as it stood up, it stretches the legs downhill next time, to lean up to so
/// much less than the ground, in radians.
const LESS_RAD: f64 = 0.4;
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
    /// It has leaned too far as it pushed itself up, or stood.
    is_steep: bool,
    /// The legs stretched to stand.
    standing: [Leg; 4],
    /// The gait that it stands up for.
    gait: TrotParams,
}

impl GetUp {
    /// Starts with joint angles `q`, in the order of [`Frame`], to stand as the `gait` stands.
    pub fn new(q: [f64; 12], gait: TrotParams) -> Self {
        Self {
            part: Part::Fold,
            since_s: 0.0,
            from: q,
            left: false,
            tries: 0,
            is_steep: false,
            standing: [FOLDED; 4],
            gait,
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
            Part::Rise => (self.standing, RISE_S),
            Part::Stand => (self.standing, 0.0),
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
    pub fn step(
        &mut self,
        go2: &Quadruped,
        frame: &Frame,
        turning_rad_s: Vec3,
        dt_s: f64,
    ) -> Progress {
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
                    self.standing = standing(go2, &self.gait, up, self.is_steep);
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
            Part::Rise if up.z < ON_BELLY_COS => {
                self.is_steep = true;
                self.start_over(frame);
            }
            Part::Rise if self.since_s >= RISE_S => self.go(Part::Stand),
            Part::Stand if self.since_s >= STAND_S => {
                let carried_n: f64 = frame.foot_force.iter().sum();
                if up.z >= UPRIGHT_COS && carried_n >= CARRIED_N {
                    return Progress::Up;
                }
                self.is_steep |= carried_n >= CARRIED_N;
                self.start_over(frame);
            }
            _ => {}
        }
        Progress::Going
    }

    /// Goes on to `part` from where the joints are held now.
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

/// The legs' angles to stand as the `gait` stands on ground square to the body, where `up` is up in the
/// body's frame: on a slope the feet are out of the middle, downhill, so that the weight is above them.
/// With `less` the body then leans [`LESS_RAD`] less than the ground.
pub fn standing(go2: &Quadruped, gait: &TrotParams, up: Vec3, less: bool) -> [Leg; 4] {
    let lean_rad = up.x.hypot(up.y).atan2(up.z);
    let feet = gait.stand_feet_m(go2, lean_rad.tan());
    let less_rad = if less { lean_rad.min(LESS_RAD) } else { 0.0 };
    let axis = Vec3::new(-up.y, up.x, 0.0).normalize_or_zero();
    // How the ground turns in the body's frame as the body rights itself.
    let turn = Quat::from_axis_angle(axis, -less_rad);
    let up = turn * up;
    from_fn(|leg| {
        let foot = feet[leg];
        let middle = Vec3::new(0.0, 0.0, foot.z);
        let foot = middle + turn * (foot - middle);
        let lean = Vec3::new(up.x, up.y, 0.0) / up.z;
        let slope = lean - lean.clamp_length_max(LEVEL_TAN);
        let aside = slope * foot.z;
        go2.leg_inverse_kinematics(leg, foot + aside.clamp_length_max(MOST_ASIDE_M))
    })
}
