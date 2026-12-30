//! What the feet tell of ground that is neither flat nor known: how high it
//! is, how it rises, and which corners of a sole are on it.

use g1_parkour::plant::{State, CONTROL_HZ};
use rne_math::Vec3;

const TICK_S: f64 = 1.0 / CONTROL_HZ;
/// How fast its height is taken from the foot that bears the weight.
const FOLLOWS_S: f64 = 0.15;
/// How much one step says about the slope.
const LEARNS: f64 = 0.7;
/// How much of that is how the foot in front lies, and not where it is.
const LIES: f64 = 0.5;
/// The steepest slope believed.
const STEEPEST: f64 = 0.3;
/// Feet closer than this say nothing about it.
const SPREAD_M: f64 = 0.12;
/// How far the middle of the body can be from a sole with the knee still bent.
const REACH_M: f64 = 0.70;

/// The ground as felt so far.
#[derive(Clone, Copy, Debug)]
pub struct Rough {
    /// How it rises ahead.
    pub slope: f64,
    /// Its height below the body.
    pub level_m: f64,
    /// Which corners of the soles feel it now.
    pub pads: [[bool; 4]; 2],
    /// Which have since the foot came down.
    down: [[bool; 4]; 2],
}

impl Rough {
    /// Level ground at this height, until the feet say otherwise.
    pub fn new(level_m: f64) -> Self {
        Self {
            slope: 0.0,
            level_m,
            pads: [[true; 4]; 2],
            down: [[true; 4]; 2],
        }
    }

    /// Height under the body, by the foot that bears it, or by both.
    pub(crate) fn follow(&mut self, state: &State, soles: [Vec3; 2], bears: Option<usize>) {
        let below = |sole: Vec3| sole.y + self.slope * (state.com.x - sole.x);
        let under = match bears {
            Some(foot) => below(soles[foot]),
            None => 0.5 * (below(soles[0]) + below(soles[1])),
        };
        self.level_m += self.slope * state.com_velocity.x * TICK_S;
        self.level_m += TICK_S / FOLLOWS_S * (under - self.level_m);
    }

    /// Learns the slope from two feet that both stand: from the way between
    /// them, and from how the one in front lies.
    pub(crate) fn learn(&mut self, front: Vec3, back: Vec3, lies: f64) {
        let ahead = front.x - back.x;
        if ahead.abs() > SPREAD_M {
            let rises = (front.y - back.y) / ahead;
            let seen = rises + LIES * (lies - rises);
            self.slope += LEARNS * (seen.clamp(-STEEPEST, STEEPEST) - self.slope);
        }
    }

    /// Takes note of the corners that touch. A foot with three of them down,
    /// or alone on the ground, is taken to stand on its whole sole.
    pub(crate) fn press(&mut self, planted: [bool; 2]) {
        for foot in 0..2 {
            let mut down = [false; 4];
            if planted[foot] {
                for (pad, down) in down.iter_mut().enumerate() {
                    *down = self.down[foot][pad] || self.pads[foot][pad];
                }
                let count = down.iter().filter(|down| **down).count();
                if count == 0 || count >= 3 || !planted[1 - foot] {
                    down = [true; 4];
                }
            }
            self.down[foot] = down;
        }
    }

    /// Whether this corner of a planted foot can be pushed on.
    pub(crate) fn bears(&self, foot: usize, pad: usize) -> bool {
        self.down[foot][pad]
    }

    /// The wanted height of the body, but no higher than its legs reach.
    pub(crate) fn reachable(height_m: f64, com: Vec3, sole: Vec3) -> f64 {
        let aside = Vec3::new(com.x - sole.x, 0.0, com.z - sole.z).length_squared();
        height_m.min(sole.y + (REACH_M * REACH_M - aside).max(0.2).sqrt())
    }
}
