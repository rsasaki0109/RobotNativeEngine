//! Ground that is neither flat nor known: how high it is, how it rises, and
//! which corners of a sole are on it, as told by the feet, or seen.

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
/// The ground that is seen under the body: how far ahead its middle is, how far
/// it reaches, and how fast the body takes it up.
const AHEAD_M: f64 = 0.1;
const AROUND_M: [f64; 2] = [0.30, 0.15];
const TAKES_S: f64 = 0.1;
/// The same from the places of the feet, how far before and behind.
const TREAD_AHEAD_M: f64 = 0.05;
const TREAD_M: f64 = 0.30;
const TREAD_TAKES_S: f64 = 0.15;
/// How far the middle of the body can be from a sole with the knee still bent.
const REACH_M: f64 = 0.70;

/// The ground as felt or seen so far.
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

    /// Height and slope under the body as seen, where they are.
    pub(crate) fn look(&mut self, state: &State, sight: &dyn Sight) {
        if let Some(lies) = sight.lies(state.com.x + AHEAD_M, state.com.z, AROUND_M) {
            let under = lies.height_m - lies.rises[0] * AHEAD_M;
            self.slope += TICK_S / TAKES_S * (lies.rises[0] - self.slope);
            self.level_m += TICK_S / TAKES_S * (under - self.level_m);
        }
    }

    /// Height and slope under the body from the feet's places, in their order.
    pub(crate) fn tread(&mut self, state: &State, places: &[Vec3]) {
        let height = |x: f64| {
            let after = places.iter().position(|place| place.x > x);
            match after {
                Some(0) => places[0].y,
                None => places.last().expect("places").y,
                Some(k) => {
                    let (a, b) = (places[k - 1], places[k]);
                    a.y + (b.y - a.y) * ((x - a.x) / (b.x - a.x).max(0.01)).clamp(0.0, 1.0)
                }
            }
        };
        let x = state.com.x + TREAD_AHEAD_M;
        let heights = [-1.0, -0.5, 0.0, 0.5, 1.0].map(|k| height(x + k * TREAD_M));
        let level = heights.iter().sum::<f64>() / 5.0;
        let slope = (heights[4] - heights[0]) / (2.0 * TREAD_M);
        let rate = TICK_S / TREAD_TAKES_S;
        self.slope += rate * (slope - self.slope);
        self.level_m += rate * (level - self.level_m) + self.slope * state.com_velocity.x * TICK_S;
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

/// How a piece of ground lies.
#[derive(Clone, Copy, Debug)]
pub struct Lies {
    /// Height of its middle.
    pub height_m: f64,
    /// How it rises along x and along z.
    pub rises: [f64; 2],
}

/// A place for a sole, by its middle.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    /// The highest thing seen where the sole would be.
    pub highest_m: f64,
    /// And the lowest; far below if some of it has not been seen.
    pub lowest_m: f64,
    /// Whether it is all seen, flat and level, and with room to spare.
    pub stands: bool,
    pub roomy: bool,
}

/// Ground that is seen before it is stepped on.
pub trait Sight {
    /// The piece around `(x, z)` that reaches `half_m` along x and z, if it is
    /// known.
    fn lies(&self, x: f64, z: f64, half_m: [f64; 2]) -> Option<Lies>;

    /// What it is like to step there.
    fn place(&self, x: f64, z: f64) -> Place;
}
