//! Off the ball: the robot topples ahead over it, kicks it away backward, draws
//! its legs up over it, and lands on both feet.
//!
//! The top of the ball is as high as the robot's hips are when it stands, so
//! that no foot reaches the floor while the other is on the ball.

use crate::ball::{Ball, RADIUS_M};
use crate::course::Goal;
use crate::rider::TALL_M;
use g1_parkour::jump::{quintic, Jump, JumpGoal, Style};
use g1_parkour::plant::{Body, State};
use g1_parkour::vault::Carry;
use g1_parkour::walk::{Foothold, Walker, GRAVITY_M_S2};
use rne_math::{Quat, Vec3};

/// Between the middles of the soles as it lands.
const STANCE_M: f64 = 0.24;

/// How it gets off; found by search in simulation.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Way {
    /// How fast it rides ahead before.
    pub(crate) rides_m_s: f64,
    /// How far the feet are ahead of the line from the foot of the ball to the
    /// body as the robot topples, how far ahead of the ball the body is when it
    /// has toppled, and how much lower it is meanwhile.
    pub(crate) before_m: f64,
    pub(crate) topples_m: f64,
    pub(crate) deep_m: f64,
    /// How long the legs then stretch, and how fast the body goes up in the end.
    pub(crate) stretch_s: f64,
    pub(crate) up_m_s: f64,
    /// How much more slowly the ball rolls at the end of that: it is kicked back.
    pub(crate) kicks_m_s: f64,
    /// Pitch of the trunk before the legs stretch, and when the feet leave, and
    /// how fast it straightens then: what the legs turn against as they are drawn
    /// up.
    pub(crate) lean_rad: f64,
    pub(crate) leaves_rad: f64,
    pub(crate) straightens_rad_s: f64,
    /// The legs as they are drawn up, for which part of the flight, and how far
    /// ahead of the ball the feet are before they come down.
    hip_rad: f64,
    knee_rad: f64,
    ankle_rad: f64,
    tuck: f64,
    clear_m: f64,
    /// How far ahead of where the body will come to rest the feet land, how high
    /// it is over them then, and how far it gives.
    reach_m: f64,
    landing_m: f64,
    give_m: f64,
    /// Shoulders in the flight and at its end.
    arm_rad: f64,
    landing_arm_rad: f64,
}

impl Way {
    pub(crate) const COUNT: usize = 20;

    pub(crate) const fn from_array(v: [f64; Self::COUNT]) -> Self {
        let [rides_m_s, before_m, topples_m, deep_m, stretch_s, up_m_s, kicks_m_s, lean_rad, leaves_rad, straightens_rad_s, hip_rad, knee_rad, ankle_rad, tuck, clear_m, reach_m, landing_m, give_m, arm_rad, landing_arm_rad] =
            v;
        Self {
            rides_m_s,
            before_m,
            topples_m,
            deep_m,
            stretch_s,
            up_m_s,
            kicks_m_s,
            lean_rad,
            leaves_rad,
            straightens_rad_s,
            hip_rad,
            knee_rad,
            ankle_rad,
            tuck,
            clear_m,
            reach_m,
            landing_m,
            give_m,
            arm_rad,
            landing_arm_rad,
        }
    }
}

/// The jump from when the feet leave the ball on, which the robot faces along +x.
pub(crate) fn jump(way: &Way, state: &State, ball: &Ball, t: f64) -> Jump {
    let drop = state.com.y - way.landing_m;
    let up = state.com_velocity.y;
    let flight_s = (up + (up * up + 2.0 * GRAVITY_M_S2 * drop).max(0.0).sqrt()) / GRAVITY_M_S2;
    let rest = state.com + state.com_velocity * (flight_s + 0.6 * (0.62 / GRAVITY_M_S2).sqrt());
    let to = [-0.5, 0.5].map(|side| Foothold {
        sole: Vec3::new(rest.x, 0.0, rest.z + side * STANCE_M),
        yaw: 0.0,
    });
    let style = Style {
        crouch_m: 0.5,
        takeoff_m: 0.6,
        lean_rad: way.lean_rad,
        takeoff_lean_rad: way.leaves_rad,
        straighten_rad_s: 0.0,
        hip_rad: way.hip_rad,
        knee_rad: way.knee_rad,
        tuck: way.tuck,
        reach_m: way.reach_m,
        give_m: way.give_m,
        arm_rad: way.arm_rad,
        landing_arm_rad: way.landing_arm_rad,
        drive: 1.0,
        flight_s,
        split: 0.5,
    };
    let carry = Carry {
        speed_m_s: 0.0,
        raise_s: 0.0,
        ankle_rad: way.ankle_rad,
        landing_m: way.landing_m,
    };
    let goal = JumpGoal {
        to,
        clear_x_m: Some(ball.middle.x + RADIUS_M + way.clear_m),
        style,
    };
    Jump::falling(state, goal, Some(carry), t)
}

/// What the robot is doing to get off.
#[allow(clippy::large_enum_variant)] // One of these exists at a time.
pub(crate) enum Off {
    /// Both feet stay on the ball. The body was so far ahead of it at first, and
    /// the legs stretch since a time.
    Topple { from_m: f64, since: Option<f64> },
    /// It is off the ball, which rolled so then.
    Air {
        jump: Jump,
        walker: Walker,
        rolled: Vec3,
    },
}

impl Way {
    /// How far ahead of the ball the body is as it topples: a slower one must go
    /// farther to be as fast when it leaves.
    pub(crate) fn gone_m(&self, state: &State, ball: &Ball, goal: &Goal) -> f64 {
        let speed = goal.ahead(state.com_velocity);
        goal.ahead(state.com - ball.middle) + 0.3 * (speed - 0.6)
    }

    /// Whether a robot that rides some way is steady enough to get off. After a
    /// shove it takes some steps to be so again.
    pub(crate) fn may_go(&self, state: &State, ball: &Ball, goal: &Goal) -> bool {
        let into = Quat::from_rotation_y(-goal.yaw);
        let over = into * (state.com - ball.middle);
        let speed = into * state.com_velocity - Vec3::X * self.rides_m_s;
        over.x.abs() < 0.08
            && over.z.abs() < 0.03
            && over.y > RADIUS_M + TALL_M - 0.06
            && speed.x.abs() < 0.12
            && speed.z.abs() < 0.08
    }

    /// Pitch of the trunk and its rate, so long after the legs began to stretch.
    pub(crate) fn lean(&self, into: f64) -> (f64, f64) {
        let still = Vec3::ZERO;
        let (from, to) = (Vec3::X * self.lean_rad, Vec3::X * self.leaves_rad);
        let rate = Vec3::X * -self.straightens_rad_s;
        let (lean, leaning, _) = quintic(from, still, to, rate, still, self.stretch_s, into);
        (lean.x, leaning.x)
    }
}

impl Off {
    /// Whether the robot has touched the ball since it left it, which rolls on
    /// by itself.
    pub(crate) fn touched(&self, ball: &Ball) -> bool {
        match self {
            Self::Topple { .. } => false,
            Self::Air { rolled, .. } => (ball.velocity - *rolled).length() > 0.05,
        }
    }

    pub(crate) fn air(way: &Way, body: &Body, state: &State, ball: &Ball, t: f64) -> Self {
        Self::Air {
            jump: jump(way, state, ball, t),
            walker: Walker::new(body),
            rolled: ball.velocity,
        }
    }
}

/// Which way the trunk faces when it leans forward.
pub(crate) fn leaning(yaw: f64, lean_rad: f64) -> Quat {
    Quat::from_rotation_y(yaw) * Quat::from_rotation_z(-lean_rad)
}

/// The way that the search found.
pub(crate) const FOUND: [f64; Way::COUNT] = [
    0.373, 0.023, 0.101, 0.100, 0.098, 0.387, 0.432, 0.374, -0.095, 6.852, -2.169, 1.897, -0.456,
    0.364, 0.033, -0.060, 0.584, 0.123, -0.241, 1.125,
];
