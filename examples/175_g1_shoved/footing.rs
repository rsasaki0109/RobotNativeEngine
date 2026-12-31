//! What the feet that stand tell of the ground: how slippery it is, from how
//! the body slows down while they slide, and whether it rocks under them.

use g1_parkour::plant::{State, CONTROL_HZ};
use g1_parkour::walk::{FRICTION, GRAVITY_M_S2, SOLE};
use rne_math::Vec3;
use std::collections::VecDeque;

const TICK_S: f64 = 1.0 / CONTROL_HZ;
/// A sole slides when each of its corners that touch moves this fast, more if
/// the ground turns under it: for each rad/s, by the second.
const SLIDES_M_S: f64 = 0.03;
const TURNS_M: f64 = 0.2;
/// The body's acceleration is taken over this many ticks.
const SPAN: usize = 5;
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

/// The ground as the feet have found it.
#[derive(Clone, Debug)]
pub struct Footing {
    /// The friction to count on.
    pub grip: f64,
    /// From one that has rocked to one that has not.
    pub firm: f64,
    speeds: VecDeque<Vec3>,
}

impl Default for Footing {
    fn default() -> Self {
        Self {
            grip: FRICTION,
            firm: 1.0,
            speeds: VecDeque::new(),
        }
    }
}

impl Footing {
    /// Takes note of the feet that stand, by their links and the corners that
    /// touch. `alone` when one of them has been the only one for a while.
    pub(crate) fn feel(&mut self, state: &State, feet: &[(usize, [bool; 4])], alone: bool) {
        let mut slides = false;
        for (link, pads) in feet {
            let link = &state.motions[*link];
            let turning = link.angular_velocity_world_rad_s;
            let tilting = turning.x.hypot(turning.z);
            let slowest = (0..4)
                .filter(|pad| pads[*pad])
                .map(|pad| {
                    let arm = link.world_transform.rotation * SOLE[pad];
                    let speed = link.linear_velocity_world_m_s + turning.cross(arm);
                    speed.x.hypot(speed.z)
                })
                .reduce(f64::min);
            slides |= slowest.is_some_and(|speed| speed > SLIDES_M_S + TURNS_M * tilting);
            let flat = pads.iter().filter(|pad| **pad).count() >= 3;
            if alone && flat && tilting > ROCKS_RAD_S {
                self.firm = (self.firm - TICK_S / LOOSE_S).max(0.0);
            }
        }
        self.firm = (self.firm + TICK_S / FIRM_S).min(1.0);
        // All that pulls a sliding body along is friction, and all that holds
        // it up is the ground.
        self.speeds.push_back(state.com_velocity);
        if self.speeds.len() > SPAN + 1 {
            self.speeds.pop_front();
        }
        let span_s = (self.speeds.len() - 1).max(1) as f64 * TICK_S;
        let pull = (state.com_velocity - self.speeds[0]) / span_s;
        let found = SURE * pull.x.hypot(pull.z) / (GRAVITY_M_S2 + pull.y).max(2.0);
        if slides {
            let lower = (found.max(LEAST_GRIP) - self.grip).min(0.0);
            self.grip += lower * TICK_S / TAKES_S;
        } else {
            self.grip = (self.grip + TRUSTS * TICK_S).min(FRICTION);
        }
    }

    /// From the least to the most, by how slippery it is.
    pub(crate) fn between(&self, least: f64, most: f64) -> f64 {
        let share = (self.grip - GRIPS[0]) / (GRIPS[1] - GRIPS[0]);
        least + (most - least) * share.clamp(0.0, 1.0)
    }
}
