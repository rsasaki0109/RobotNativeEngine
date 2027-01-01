//! What the feet that stand tell of the ground: how slippery it is, from how
//! the body slows down while they slide, and whether it rocks under them.

use g1_parkour::plant::{State, CONTROL_HZ};
use g1_parkour::walk::{FRICTION, GRAVITY_M_S2, SOLE};
use rne_math::Vec3;
use std::collections::VecDeque;

const TICK_S: f64 = 1.0 / CONTROL_HZ;
/// A foot that slides has this many corners of its sole on the ground. One that
/// comes down on a bump slips a little on a single corner.
const LIES_ON: usize = 3;
/// Ground that turns under a sole moves it, by this much for each rad/s.
const TURNS_M: f64 = 0.2;
/// The share of the friction found that it counts on, how fast it takes that
/// up, and how fast it trusts the ground again, in 1/s.
const SURE: f64 = 0.85;
const TAKES_S: f64 = 0.02;
const TRUSTS: f64 = 0.02;
const LEAST_GRIP: f64 = 0.05;
/// Ground rocks when a sole that is flat on it turns this fast.
const ROCKS_RAD_S: f64 = 0.8;
/// So long of that and it is taken for loose; and firm again after this long.
const LOOSE_S: f64 = 0.02;
const FIRM_S: f64 = 20.0;
/// With this little grip its steps are smallest, and with this much as usual.
const GRIPS: [f64; 2] = [0.07, 0.30];

/// Before it tells sliding from rocking by how it moves on ground that is loose,
/// it has to have been so for this long, and to have this much grip.
const ROCKED_S: f64 = 0.5;
const ROCKED_GRIP: f64 = 0.5;

/// How it tells that a foot slides.
#[derive(Clone, Copy, Debug)]
struct Care {
    /// Each corner of the sole that touches moves this fast, and this much
    /// faster on loose ground.
    slides_m_s: f64,
    loose_m_s: f64,
    /// The body's acceleration is taken over this many ticks.
    span: usize,
    /// How well the body is pulled against the way that the foot slides, as a
    /// cosine.
    against: f64,
    /// Sliding that ends sooner than this was only the foot settling, and what it
    /// told of the friction is taken back.
    settles_s: f64,
    /// A foot that moves faster than this slides, whichever way and for however
    /// short: on ice it shakes to and fro.
    fast_m_s: f64,
}

/// For a robot that knows how it moves.
const KNOWN: Care = Care {
    slides_m_s: 0.03,
    loose_m_s: 0.0,
    span: 5,
    against: -1.0,
    settles_s: 0.02,
    fast_m_s: f64::INFINITY,
};
/// For one that has to tell that from its own sensors.
const FELT: Care = Care {
    slides_m_s: 0.05,
    loose_m_s: 0.1,
    span: 15,
    against: 0.7,
    settles_s: 0.01,
    fast_m_s: 0.3,
};

/// The ground as the feet have found it.
#[derive(Clone, Debug)]
pub struct Footing {
    /// The friction to count on.
    pub grip: f64,
    /// From one that has rocked to one that has not.
    pub firm: f64,
    /// How loose it has been for a while.
    rocked: f64,
    care: Care,
    speeds: VecDeque<Vec3>,
    /// How long a foot has slid without a break, and the grip before that.
    slid_s: f64,
    before: f64,
    /// Whether that was fast.
    fast: bool,
}

impl Default for Footing {
    fn default() -> Self {
        Self {
            grip: FRICTION,
            firm: 1.0,
            rocked: 0.0,
            care: KNOWN,
            speeds: VecDeque::new(),
            slid_s: 0.0,
            before: FRICTION,
            fast: false,
        }
    }
}

impl Footing {
    /// For a robot that tells from its own sensors how it moves.
    pub fn felt() -> Self {
        Self {
            care: FELT,
            ..Self::default()
        }
    }

    /// Takes note of the feet that stand, by their links and the corners that
    /// touch. `alone` when one of them has been the only one for a while.
    pub(crate) fn feel(&mut self, state: &State, feet: &[(usize, [bool; 4])], alone: bool) {
        let care = self.care;
        // All that pulls a sliding body along is friction, and all that holds
        // it up is the ground.
        self.speeds.push_back(state.com_velocity);
        if self.speeds.len() > care.span + 1 {
            self.speeds.pop_front();
        }
        let span_s = (self.speeds.len() - 1).max(1) as f64 * TICK_S;
        let pull = (state.com_velocity - self.speeds[0]) / span_s;
        let found = SURE * pull.x.hypot(pull.z) / (GRAVITY_M_S2 + pull.y).max(2.0);
        let trusts = self.grip > ROCKED_GRIP;
        let rocked = if trusts { self.rocked } else { 0.0 };
        let (mut slides, mut fast) = (false, false);
        for (link, pads) in feet {
            let link = &state.motions[*link];
            let turning = link.angular_velocity_world_rad_s;
            let tilting = turning.x.hypot(turning.z);
            let slowest = (0..4)
                .filter(|pad| pads[*pad])
                .map(|pad| {
                    let arm = link.world_transform.rotation * SOLE[pad];
                    let speed = link.linear_velocity_world_m_s + turning.cross(arm);
                    (speed.x.hypot(speed.z), speed)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let flat = pads.iter().filter(|pad| **pad).count() >= LIES_ON;
            slides |= flat
                && slowest.is_some_and(|(size, speed)| {
                    let against = -(pull.x * speed.x + pull.z * speed.z);
                    let races = size > care.fast_m_s + TURNS_M * tilting;
                    fast |= races;
                    size > care.slides_m_s + care.loose_m_s * rocked + TURNS_M * tilting
                        && (races
                            || care.against <= -1.0
                            || against >= care.against * size * pull.x.hypot(pull.z))
                });
            let rocks = alone && flat && tilting > ROCKS_RAD_S;
            if rocks && (trusts || care.loose_m_s <= 0.0) {
                self.firm = (self.firm - TICK_S / LOOSE_S).max(0.0);
            }
        }
        self.firm = (self.firm + TICK_S / FIRM_S).min(1.0);
        self.rocked += TICK_S / ROCKED_S * (1.0 - self.firm - self.rocked);
        if slides {
            if self.slid_s <= 0.0 {
                self.before = self.grip;
            }
            self.slid_s += TICK_S;
            self.fast |= fast;
            let lower = (found.max(LEAST_GRIP) - self.grip).min(0.0);
            self.grip += lower * TICK_S / TAKES_S;
        } else {
            if self.slid_s > 0.0 && self.slid_s < care.settles_s && !self.fast {
                self.grip = self.before;
            }
            self.slid_s = 0.0;
            self.fast = false;
            self.grip = (self.grip + TRUSTS * TICK_S).min(FRICTION);
        }
    }

    /// From the least to the most, by how slippery it is.
    pub(crate) fn between(&self, least: f64, most: f64) -> f64 {
        let share = (self.grip - GRIPS[0]) / (GRIPS[1] - GRIPS[0]);
        least + (most - least) * share.clamp(0.0, 1.0)
    }
}
