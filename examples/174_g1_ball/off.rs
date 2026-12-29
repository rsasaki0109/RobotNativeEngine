//! Off the ball: the robot kicks it away backward, draws its legs up over it,
//! and lands on both feet.
//!
//! The top of the ball is as high as the robot's hips are when it stands, so
//! that no foot reaches the floor while the other is on the ball.

use crate::ball::{Ball, RADIUS_M};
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
    /// How fast the ball rolls back while the robot topples ahead over it, for
    /// how long, and how much lower it is meanwhile.
    pub(crate) back_m_s: f64,
    pub(crate) topples_s: f64,
    pub(crate) deep_m: f64,
    /// How long the legs then stretch, and how fast the body goes up in the end.
    pub(crate) stretch_s: f64,
    pub(crate) up_m_s: f64,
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
    pub(crate) const COUNT: usize = 19;

    pub(crate) const fn from_array(v: [f64; Self::COUNT]) -> Self {
        let [rides_m_s, back_m_s, topples_s, deep_m, stretch_s, up_m_s, lean_rad, leaves_rad, straightens_rad_s, hip_rad, knee_rad, ankle_rad, tuck, clear_m, reach_m, landing_m, give_m, arm_rad, landing_arm_rad] =
            v;
        Self {
            rides_m_s,
            back_m_s,
            topples_s,
            deep_m,
            stretch_s,
            up_m_s,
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
    /// Both feet stay on the ball since a time.
    Topple { since: f64 },
    /// It is off the ball.
    Air { jump: Jump, walker: Walker },
}

impl Way {
    /// Pitch of the trunk and its rate, so long after it began to topple.
    pub(crate) fn lean(&self, into: f64) -> (f64, f64) {
        let stretching = into - self.topples_s;
        let still = Vec3::ZERO;
        let (from, to, rate, seconds, at) = if stretching < 0.0 {
            (0.0, self.lean_rad, 0.0, self.topples_s, into)
        } else {
            let rate = -self.straightens_rad_s;
            (
                self.lean_rad,
                self.leaves_rad,
                rate,
                self.stretch_s,
                stretching,
            )
        };
        let (from, to, rate) = (Vec3::X * from, Vec3::X * to, Vec3::X * rate);
        let (lean, leaning, _) = quintic(from, still, to, rate, still, seconds, at);
        (lean.x, leaning.x)
    }
}

impl Off {
    pub(crate) fn air(way: &Way, body: &Body, state: &State, ball: &Ball, t: f64) -> Self {
        Self::Air {
            jump: jump(way, state, ball, t),
            walker: Walker::new(body),
        }
    }
}

/// Which way the trunk faces when it leans forward.
pub(crate) fn leaning(yaw: f64, lean_rad: f64) -> Quat {
    Quat::from_rotation_y(yaw) * Quat::from_rotation_z(-lean_rad)
}

/// The way that the search found.
pub(crate) const FOUND: [f64; Way::COUNT] = [
    0.667, -0.05, 0.255, 0.010, 0.150, 0.460, 0.290, -0.110, 7.500, -1.620, 1.760, -0.370, 0.350,
    0.025, -0.010, 0.597, 0.145, -0.290, 0.270,
];
