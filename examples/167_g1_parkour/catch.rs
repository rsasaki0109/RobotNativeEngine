//! Quick steps that catch the body after a landing off balance.

use crate::jump::{quintic, LANDING_M};
use crate::plant::{Body, State};
use crate::walk::{smooth, Foothold, Walker, FEET, GRAVITY_M_S2, SOLE_MIDDLE};
use rne_math::{Quat, Vec3};
use rne_wbc::{FrameReference, FrameTask};

/// At most this many steps are taken.
pub(crate) const MOST: usize = 6;
/// How long a step takes, and how high the foot goes.
const SWING_S: f64 = 0.24;
const LIFT_M: f64 = 0.05;
/// Time to bring the weight onto the foot that stays, from between the two.
const SHIFT_S: f64 = 0.1;
/// The first step is taken this long after touching down, when the body falls
/// past the middle of the feet by this much, along and across the way, and no
/// longer sinks faster than this.
const FIRST_S: std::ops::Range<f64> = 0.2..0.45;
const PAST_M: f64 = 0.1;
const ASIDE_M: f64 = 0.09;
const SINKING_M_S: f64 = 0.8;
/// Later one is taken when it falls slowly, past this.
const SLOWLY_M: f64 = 0.07;
/// Another follows when it leaves one foot this far ahead of the other: feet
/// askew bear only on the strip between them.
const NEXT_S: std::ops::Range<f64> = 0.04..0.6;
const ASKEW_M: f64 = 0.12;

/// One foot on its way to where the body falls.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Catch {
    /// When the foot leaves the ground.
    since: f64,
    foot: usize,
    /// Where from, and where the other stands.
    from: Vec3,
    turned: Quat,
    other: Vec3,
    height: f64,
}

/// Where over the ground the body would come to rest if pressed from there.
pub(crate) fn tip_of(state: &State) -> Vec3 {
    state.com + state.com_velocity * (LANDING_M / GRAVITY_M_S2).sqrt()
}

/// Whether the body rests over `stand`.
pub(crate) fn at_rest(state: &State, stand: Vec3) -> bool {
    let off = tip_of(state) - stand;
    off.x.hypot(off.z) < 0.03 && state.com_velocity.length() < 0.08
}

/// The middles of the soles.
pub(crate) fn soles(walker: &Walker, state: &State) -> [Vec3; 2] {
    walker.feet.map(|foot| {
        let pose = state.motions[foot].world_transform;
        pose.translation + pose.rotation * SOLE_MIDDLE
    })
}

/// How far from one foot to the other the body falls, and the way there.
fn share(feet: [Vec3; 2], tip: Vec3) -> (f64, Vec3) {
    let along = (feet[1] - feet[0]) * Vec3::new(1.0, 0.0, 1.0);
    ((tip - feet[0]).dot(along) / along.length_squared(), along)
}

/// Where to come to rest over feet that stand askew: onto the strip between
/// them first, and along it to the middle.
pub(crate) fn rest(feet: [Vec3; 2], tip: Vec3, ground: f64) -> Vec3 {
    let (share, along) = share(feet, tip);
    let step = 0.05 / along.length();
    let share = share.clamp(0.0, 1.0);
    let mut at = feet[0] + along * (share + (0.5 - share).clamp(-step, step));
    at.y = ground;
    at
}

impl Catch {
    /// The step to take at `t`, if one is needed `into` after touching down,
    /// with `steps` taken before and `stand` between the feet.
    pub(crate) fn needed(
        walker: &Walker,
        state: &State,
        stand: Vec3,
        steps: usize,
        into: f64,
        t: f64,
    ) -> Option<Self> {
        let feet = soles(walker, state);
        let tip = tip_of(state);
        let off = tip - stand;
        let slowly = into > NEXT_S.end && off.x.hypot(off.z) > SLOWLY_M;
        let needed = if steps == 0 {
            FIRST_S.contains(&into)
                && state.com_velocity.y > -SINKING_M_S
                && (off.x.abs() > PAST_M || off.z.abs() > ASIDE_M)
                || slowly
        } else {
            NEXT_S.contains(&into) && (feet[1].x - feet[0].x).abs() > ASKEW_M || slowly
        };
        if !needed || steps >= MOST {
            return None;
        }
        // The foot that bears less goes, once the other bears it all.
        let (share, _) = share(feet, tip);
        let foot = usize::from(share < 0.5);
        let bears = if foot == 0 { share } else { 1.0 - share };
        Some(Self {
            since: t + SHIFT_S * (2.0 * (1.0 - bears)).clamp(0.0, 1.0),
            foot,
            from: feet[foot],
            turned: state.motions[walker.feet[foot]].world_transform.rotation,
            other: feet[1 - foot],
            height: state.com.y - stand.y,
        })
    }

    /// Whether the step is over.
    pub(crate) fn done(&self, t: f64) -> bool {
        t - self.since >= SWING_S
    }

    /// Whether this foot bears at `t`.
    pub(crate) fn bears(&self, foot: usize, t: f64) -> bool {
        foot != self.foot || t < self.since
    }

    /// Where under the standing foot to press, and where to step so as to
    /// catch the body.
    fn aim(&self, state: &State, t: f64) -> (Vec3, Vec3) {
        let left = (self.since + SWING_S - t).max(0.0);
        let omega = self.pull().sqrt();
        let tip = state.com + state.com_velocity / omega;
        let side = if self.foot == 0 { -1.0 } else { 1.0 };
        let mut press = self.other;
        press.x += (3.0 * (tip.x - press.x)).clamp(-0.06, 0.06);
        press.z += side * 0.015;
        // A little past where it falls, and wider.
        let far = press + (tip - press) * (omega * left).exp() - self.other;
        let step = Vec3::new(
            (1.2 * far.x).clamp(-0.4, 0.45),
            0.0,
            side * (side * far.z + 0.05).clamp(0.2, 0.5),
        );
        (press, self.other + step)
    }

    /// Acceleration for each meter the body is off the point it presses on.
    fn pull(&self) -> f64 {
        GRAVITY_M_S2 / self.height.max(0.4)
    }

    /// Acceleration of the center of mass at `t`, over ground this high.
    pub(crate) fn push(&self, state: &State, ground: f64, t: f64) -> Vec3 {
        let (mut press, _) = self.aim(state, t);
        if t < self.since {
            // Over to the foot that stays, by pressing on the other.
            press.z = self.from.z;
        }
        let mut push = (state.com - press) * self.pull();
        push.y = 120.0 * (ground + self.height - state.com.y) - 22.0 * state.com_velocity.y;
        push
    }

    /// Brings the foot there, and level to how it is to stand.
    pub(crate) fn task(
        &self,
        walker: &Walker,
        body: &Body,
        state: &State,
        to: &[Foothold; 2],
        t: f64,
    ) -> Option<FrameTask> {
        let into = t - self.since;
        if into < 0.0 {
            return None;
        }
        let (_, at) = self.aim(state, t);
        let u = (into / SWING_S).clamp(0.0, 1.0);
        let still = Vec3::ZERO;
        let (mut p, mut v, mut a) = quintic(self.from, still, at, still, still, SWING_S, into);
        // Up and down again on the way.
        let (w, d) = (1.0 - u, 16.0 * LIFT_M);
        p.y += d * (u * w).powi(2);
        v.y += d * 2.0 * u * w * (w - u) / SWING_S;
        a.y += d * 2.0 * ((w - u).powi(2) - 2.0 * u * w) / SWING_S.powi(2);
        let reference = FrameReference {
            position_m: p,
            velocity_m_s: v,
            acceleration_m_s2: a,
            rotation: self.turned.slerp(to[self.foot].rotation(), smooth(u)),
            angular_velocity_rad_s: still,
        };
        let mut task = FrameTask::track(
            body.link(FEET[self.foot]),
            SOLE_MIDDLE,
            &state.motions[walker.feet[self.foot]],
            &reference,
            900.0,
            60.0,
            1.0e3,
        );
        task.angular_weight = 1.0e2;
        Some(task)
    }
}
