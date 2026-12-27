//! A two-footed jump: crouch, thrust, flight, landing.

use crate::catch::{self, Catch};
use crate::plant::{upright, Body, State};
use crate::vault::Carry;
use crate::walk::{
    hold_rotation, smooth, Foothold, Trace, Walker, FEET, FRICTION, GRAVITY_M_S2, SOLE, SOLE_MIDDLE,
};
use rne_math::{Quat, Vec3};
use rne_wbc::{ComTask, ContactPoint, FrameReference, FrameTask, PostureTask, WholeBodyProblem};

/// Heights of the center of mass over the soles, in landing and at rest.
pub(crate) const LANDING_M: f64 = 0.62;
/// Angle of the ankles while the legs are drawn up.
pub(crate) const ANKLE_RAD: f64 = -0.3;
const STAND_M: f64 = 0.672;
/// Weight of the thighs' roll and yaw while the legs are drawn up in a vault,
/// against the other joints'.
const APART: f64 = 4.0;
/// The feet are aimed until this long before they land.
const AIMED_S: f64 = 0.08;
/// Pitch the trunk is to have after a landing, and how long it takes to come
/// there after a vault: hurried, it would push the body back.
const LANDED_RAD: f64 = 0.6;
const LEANING_S: f64 = 0.35;
/// How long the robot takes to stand up after landing.
const SETTLE_S: f64 = 0.9;

/// How long it takes at most to come to rest after a vault.
const LONGEST_S: f64 = 3.0;

/// How a jump is made; found by search in simulation.
#[derive(Clone, Copy, Debug)]
pub struct Style {
    /// Center-of-mass height at the bottom of the crouch and at takeoff.
    pub crouch_m: f64,
    pub takeoff_m: f64,
    /// Forward pitch of the trunk in the crouch and at takeoff, and how fast
    /// it straightens as the feet leave.
    pub lean_rad: f64,
    pub takeoff_lean_rad: f64,
    pub straighten_rad_s: f64,
    /// Tucked hips and knees.
    pub hip_rad: f64,
    pub knee_rad: f64,
    /// Share of the flight in which the legs are tucked.
    pub tuck: f64,
    /// How far ahead of the plan the feet come down.
    pub reach_m: f64,
    /// How far the body gives after the feet touch.
    pub give_m: f64,
    /// Shoulder pitch when the feet leave and when they land.
    pub arm_rad: f64,
    pub landing_arm_rad: f64,
    /// Factor on the forward push, against what the thrust loses.
    pub drive: f64,
    pub flight_s: f64,
    /// Share of the tipping lever that is ahead of the middle of the feet.
    pub split: f64,
}

impl Style {
    pub const COUNT: usize = 15;

    pub fn to_array(self) -> [f64; Self::COUNT] {
        [
            self.crouch_m,
            self.takeoff_m,
            self.lean_rad,
            self.takeoff_lean_rad,
            self.straighten_rad_s,
            self.hip_rad,
            self.knee_rad,
            self.tuck,
            self.reach_m,
            self.give_m,
            self.arm_rad,
            self.landing_arm_rad,
            self.drive,
            self.flight_s,
            self.split,
        ]
    }

    pub const fn from_array(v: [f64; Self::COUNT]) -> Self {
        let [crouch_m, takeoff_m, lean_rad, takeoff_lean_rad, straighten_rad_s, hip_rad, knee_rad, tuck, reach_m, give_m, arm_rad, landing_arm_rad, drive, flight_s, split] =
            v;
        Self {
            crouch_m,
            takeoff_m,
            lean_rad,
            takeoff_lean_rad,
            straighten_rad_s,
            hip_rad,
            knee_rad,
            tuck,
            reach_m,
            give_m,
            arm_rad,
            landing_arm_rad,
            drive,
            flight_s,
            split,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct JumpGoal {
    pub to: [Foothold; 2],
    /// The legs stay tucked until both soles are past this x, if there is
    /// something to clear.
    pub clear_x_m: Option<f64>,
    pub style: Style,
}

/// The legs reaching for the ground: since when, and each sole's place,
/// velocity and rotation then.
#[derive(Clone, Copy, Debug)]
struct Reach {
    since: f64,
    soles: [(Vec3, Vec3, Quat); 2],
}

#[derive(Clone, Copy, Debug)]
struct Flight {
    since: f64,
    lands: f64,
    to: [Foothold; 2],
    /// None while the legs are tucked.
    reach: Option<Reach>,
}

/// What a phase asks of the body.
struct Command {
    /// Acceleration of the center of mass; none in the air.
    push: Option<Vec3>,
    /// Heading, forward pitch of the trunk, and its rate.
    yaw: f64,
    lean: f64,
    leaning: f64,
    /// Shoulder pitch and elbow.
    arm: f64,
    elbow: f64,
    tuck: bool,
}

#[derive(Clone, Copy, Debug)]
#[allow(clippy::large_enum_variant)] // One of these exists at a time.
enum Phase {
    Crouch,
    Thrust,
    Flight(Flight),
    Landing { since: f64, height: f64 },
    Catch(Catch),
}

#[derive(Clone, Copy, Debug)]
pub struct Jump {
    goal: JumpGoal,
    stand: Vec3,
    com: Vec3,
    yaw: f64,
    crouch_s: f64,
    thrust_s: f64,
    settle_s: f64,
    lever: Vec3,
    takeoff_velocity: Vec3,
    phase: Phase,
    /// Height of the center of mass over the ground that a flight ends at, and
    /// angle of the ankles in it.
    landing_m: f64,
    ankle_rad: f64,
    /// How many steps it took to catch itself; none if it is not to.
    steps: Option<usize>,
    /// Pitch of the trunk as the feet touched down after a vault.
    touched_rad: f64,
    /// Whether it has come to rest; only asked after a vault.
    at_rest: bool,
}

fn middle(feet: &[Foothold; 2]) -> Vec3 {
    (feet[0].sole + feet[1].sole) * 0.5
}

/// Position, velocity and acceleration on the quintic from `(p0, v0)`,
/// unaccelerated, to `(p1, v1, a1)` after `t1`.
pub fn quintic(
    p0: Vec3,
    v0: Vec3,
    p1: Vec3,
    v1: Vec3,
    a1: Vec3,
    t1: f64,
    t: f64,
) -> (Vec3, Vec3, Vec3) {
    let u = (t / t1).clamp(0.0, 1.0);
    let (d, v, a) = (p1 - p0 - v0 * t1, (v1 - v0) * t1, a1 * (t1 * t1));
    let c3 = d * 10.0 - v * 4.0 + a * 0.5;
    let c4 = d * -15.0 + v * 7.0 - a;
    let c5 = d * 6.0 - v * 3.0 + a * 0.5;
    (
        p0 + v0 * (u * t1) + (c3 + (c4 + c5 * u) * u) * u.powi(3),
        v0 + (c3 * 3.0 + (c4 * 4.0 + c5 * 5.0 * u) * u) * (u * u / t1),
        (c3 * 6.0 + (c4 * 12.0 + c5 * 20.0 * u) * u) * (u / (t1 * t1)),
    )
}

/// Height, vertical speed and acceleration of the center of mass in the thrust.
pub(crate) fn rise(style: &Style, up: f64, thrust_s: f64, t: f64) -> (f64, f64, f64) {
    let (p, v, a) = quintic(
        Vec3::Y * style.crouch_m,
        Vec3::ZERO,
        Vec3::Y * style.takeoff_m,
        Vec3::Y * up,
        Vec3::Y * (-0.5 * GRAVITY_M_S2),
        thrust_s,
        t,
    );
    (p.y, v.y, a.y)
}

/// Distance ahead of the center of pressure, its rate and its rate's rate, `t`
/// into the thrust and per unit of distance at its start.
pub(crate) fn tip(style: &Style, up: f64, thrust_s: f64, t: f64) -> (f64, f64, f64) {
    tip_from((1.0, 0.0), style, up, thrust_s, t)
}

/// The same from any distance and rate.
pub(crate) fn tip_from(
    (mut x, mut v): (f64, f64),
    style: &Style,
    up: f64,
    thrust_s: f64,
    t: f64,
) -> (f64, f64, f64) {
    const STEP_S: f64 = 1.0e-4;
    let pull = |at: f64| {
        let (height, _, push) = rise(style, up, thrust_s, at);
        (GRAVITY_M_S2 + push) / height
    };
    let steps = (t / STEP_S).round() as usize;
    for k in 0..steps {
        v += x * pull(k as f64 * STEP_S) * STEP_S;
        x += v * STEP_S;
    }
    (x, v, x * pull(t))
}

/// Joint targets that draw both legs up to these hip, knee and ankle angles.
pub(crate) fn pull_legs_in(
    body: &Body,
    state: &State,
    [hip, knee, ankle]: [f64; 3],
    angles: &mut [f64],
    accelerations: &mut [f64],
) {
    for side in ["left", "right"] {
        for (joint, angle) in [("hip_pitch", hip), ("knee", knee), ("ankle_pitch", ankle)] {
            let dof = body.joint(&format!("{side}_{joint}_link"));
            angles[dof] = angle;
            // Pull the legs in much harder than the rest is held.
            accelerations[dof] = 300.0 * (angle - state.q[6 + dof]) - 20.0 * state.qd[6 + dof];
        }
    }
}

/// Keeps the thighs from swinging in or out, where the feet would cross.
pub(crate) fn keep_legs_apart(
    body: &Body,
    state: &State,
    angles: &[f64],
    accelerations: &mut [f64],
) {
    for side in ["left", "right"] {
        for joint in ["hip_roll", "hip_yaw"] {
            let dof = body.joint(&format!("{side}_{joint}_link"));
            accelerations[dof] =
                200.0 * (angles[dof] - state.q[6 + dof]) - 28.0 * state.qd[6 + dof];
        }
    }
}

/// How much each joint's target matters while the legs are drawn up: the
/// thighs' roll and yaw much more than the rest.
pub(crate) fn apart_factor(joint: &str) -> f64 {
    if joint.contains("hip_roll") || joint.contains("hip_yaw") {
        APART
    } else {
        1.0
    }
}

impl Jump {
    pub fn new(state: &State, feet: [Foothold; 2], goal: JumpGoal) -> Self {
        let stand = middle(&feet);
        let land = middle(&goal.to);
        let crouch_s = 0.6;
        let style = goal.style;
        let rise = land.y + LANDING_M - stand.y - style.takeoff_m;
        let up = rise / style.flight_s + 0.5 * GRAVITY_M_S2 * style.flight_s;
        let thrust_s = 2.1 * (style.takeoff_m - style.crouch_m) / up;
        // The body starts ahead of the pressure under the feet by a lever and
        // tips forward as it is thrust up, so the push always passes through
        // the center of mass and the robot leaves without turning.
        let tipping = tip(&style, up, thrust_s, thrust_s);
        // It lands as far behind the feet as it needs to come to rest there.
        let tip_s = (LANDING_M / GRAVITY_M_S2).sqrt();
        let across = Vec3::new(land.x - stand.x, 0.0, land.z - stand.z);
        let lever = across * style.drive
            / (tipping.1 * (style.flight_s + tip_s) + tipping.0 - 1.0 + style.split);
        let takeoff_velocity = lever * tipping.1 + Vec3::Y * up;
        Self {
            goal,
            stand,
            com: state.com,
            yaw: 0.5 * (feet[0].yaw + feet[1].yaw),
            crouch_s,
            thrust_s,
            settle_s: SETTLE_S,
            landing_m: LANDING_M,
            ankle_rad: ANKLE_RAD,
            steps: None,
            touched_rad: LANDED_RAD,
            at_rest: true,
            lever,
            takeoff_velocity,
            phase: Phase::Crouch,
        }
    }

    /// Whether the feet are off the ground.
    pub fn airborne(&self) -> bool {
        matches!(self.phase, Phase::Flight(_))
    }

    /// Once landed for a moment, how far the point the body would come to rest
    /// over is from the middle of the feet.
    pub fn tipping_m(&self, state: &State, t: f64) -> f64 {
        match self.phase {
            Phase::Landing { since, .. } if t - since > 0.12 => {
                let omega = (GRAVITY_M_S2 / LANDING_M).sqrt();
                let mut off = state.com + state.com_velocity / omega - self.stand;
                off.y = 0.0;
                off.length()
            }
            _ => 0.0,
        }
    }

    /// Whether the robot has landed and stood up; after a vault also whether
    /// it has come to rest, if that does not take too long.
    pub fn done(&self, t: f64) -> bool {
        let Phase::Landing { since, .. } = self.phase else {
            return false;
        };
        let into = t - since;
        into > self.settle_s && (self.at_rest || into > LONGEST_S)
    }

    /// The flight that begins at `t`.
    fn fly(&self, state: &State, t: f64) -> Phase {
        // From here the center of mass only falls: aim the feet by it.
        let ground = middle(&self.goal.to).y;
        let drop = state.com.y - (ground + self.landing_m);
        let vy = state.com_velocity.y;
        let flight = (vy + (vy * vy + 2.0 * GRAVITY_M_S2 * drop).max(0.0).sqrt()) / GRAVITY_M_S2;
        let tip_s = (LANDING_M / GRAVITY_M_S2).sqrt();
        // About half of the speed is lost to the ground on touching.
        let rest = state.com + state.com_velocity * (flight + 0.6 * tip_s);
        let mut off = rest - middle(&self.goal.to);
        off.y = 0.0;
        let off = off.clamp_length_max(0.20);
        let ahead = Quat::from_rotation_y(self.yaw) * Vec3::X;
        let to = self.goal.to.map(|foot| Foothold {
            sole: foot.sole + off + ahead * self.goal.style.reach_m,
            ..foot
        });
        Phase::Flight(Flight {
            since: t,
            lands: t + flight,
            to,
            reach: None,
        })
    }

    /// A jump already in the air at `t`: only its flight and landing are left.
    /// With `carry` it ends, and holds its ankles, as that says.
    pub(crate) fn falling(state: &State, goal: JumpGoal, carry: Option<Carry>, t: f64) -> Self {
        let mut jump = Self {
            goal,
            stand: middle(&goal.to),
            com: state.com,
            yaw: 0.5 * (goal.to[0].yaw + goal.to[1].yaw),
            crouch_s: 0.0,
            thrust_s: 0.0,
            settle_s: SETTLE_S,
            landing_m: LANDING_M,
            ankle_rad: ANKLE_RAD,
            steps: None,
            touched_rad: LANDED_RAD,
            at_rest: true,
            lever: Vec3::ZERO,
            takeoff_velocity: state.com_velocity,
            phase: Phase::Crouch,
        };
        if let Some(carry) = carry {
            jump.steps = Some(0);
            jump.at_rest = false;
            (jump.landing_m, jump.ankle_rad) = (carry.landing_m, carry.ankle_rad);
        }
        jump.phase = jump.fly(state, t);
        jump
    }

    fn clear(&self, walker: &Walker, state: &State) -> bool {
        self.goal.clear_x_m.is_none_or(|clear| {
            walker.feet.iter().all(|foot| {
                let pose = state.motions[*foot].world_transform;
                (pose.translation + pose.rotation * SOLE_MIDDLE).x > clear
            })
        })
    }

    fn advance(&mut self, walker: &Walker, touching: bool, state: &State, t: f64) {
        // Hands that brush on the way change the fall: aim again until the
        // feet are nearly down.
        if let Phase::Flight(flight) = self.phase {
            if self.goal.clear_x_m.is_some() && flight.lands - t > AIMED_S {
                if let Phase::Flight(aimed) = self.fly(state, t) {
                    self.phase = Phase::Flight(Flight {
                        lands: aimed.lands,
                        to: aimed.to,
                        ..flight
                    });
                }
            }
        }
        match self.phase {
            Phase::Landing { since, .. } => {
                let Some(steps) = self.steps else { return };
                self.at_rest = catch::at_rest(state, self.stand);
                let into = t - since;
                if let Some(step) = Catch::needed(walker, state, self.stand, steps, into, t) {
                    self.steps = Some(steps + 1);
                    self.phase = Phase::Catch(step);
                } else if steps > 0 {
                    let feet = catch::soles(walker, state);
                    self.stand = catch::rest(feet, catch::tip_of(state), self.stand.y);
                }
            }
            Phase::Catch(step) if step.done(t) => {
                let height = state.com.y - self.stand.y;
                self.phase = Phase::Landing { since: t, height };
            }
            Phase::Crouch if t >= self.crouch_s => self.phase = Phase::Thrust,
            Phase::Thrust if t >= self.crouch_s + self.thrust_s => {
                self.phase = self.fly(state, t);
            }
            Phase::Flight(flight)
                if flight.reach.is_none()
                    && t - flight.since > self.goal.style.tuck * (flight.lands - flight.since)
                    && self.clear(walker, state) =>
            {
                let soles = walker.feet.map(|foot| {
                    let motion = &state.motions[foot];
                    let turned = motion.world_transform.rotation;
                    let arm = turned * SOLE_MIDDLE;
                    let moving = motion.linear_velocity_world_m_s
                        + motion.angular_velocity_world_rad_s.cross(arm);
                    (motion.world_transform.translation + arm, moving, turned)
                });
                self.phase = Phase::Flight(Flight {
                    reach: Some(Reach { since: t, soles }),
                    ..flight
                });
            }
            Phase::Flight(Flight { since, lands, .. })
                if t - since > 0.6 * (lands - since) && (touching || t > lands + 0.05) =>
            {
                if self.steps.is_some() {
                    let up = state.motions[walker.torso].world_transform.rotation * Vec3::Z;
                    self.touched_rad = up.x.atan2(up.y);
                }
                let feet = catch::soles(walker, state);
                self.stand = (feet[0] + feet[1]) * 0.5;
                self.stand.y = middle(&self.goal.to).y;
                self.yaw = 0.5 * (self.goal.to[0].yaw + self.goal.to[1].yaw);
                self.phase = Phase::Landing {
                    since: t,
                    height: state.com.y - self.stand.y,
                };
            }
            _ => {}
        }
    }

    /// What the phase under way asks for at `t`.
    fn command(&self, state: &State, t: f64) -> Command {
        let style = self.goal.style;
        let track = |p: Vec3, v: Vec3, a: Vec3| {
            Some(a + (p - state.com) * 150.0 + (v - state.com_velocity) * 24.0)
        };
        let mut command = Command {
            push: None,
            yaw: self.yaw,
            lean: 0.0,
            leaning: 0.0,
            arm: 0.2,
            elbow: 0.9,
            tuck: false,
        };
        match self.phase {
            Phase::Crouch => {
                let bottom = self.stand + self.lever * style.split + Vec3::Y * style.crouch_m;
                let rest = Vec3::ZERO;
                let (p, v, a) = quintic(self.com, rest, bottom, rest, rest, self.crouch_s, t);
                // The arms wind up behind.
                let u = smooth(t / self.crouch_s);
                command.arm += 0.9 * u;
                command.elbow -= 0.6 * u;
                command.lean = style.lean_rad * u;
                command.push = track(p, v, a);
            }
            Phase::Thrust => {
                let into = t - self.crouch_s;
                let up = self.takeoff_velocity.y;
                let (py, vy, ay) = rise(&style, up, self.thrust_s, into);
                let (px, vx, ax) = tip(&style, up, self.thrust_s, into);
                command.push = track(
                    self.stand + self.lever * (px - 1.0 + style.split) + Vec3::Y * py,
                    self.lever * vx + Vec3::Y * vy,
                    self.lever * ax + Vec3::Y * ay,
                );
                let (trunk, rate, _) = quintic(
                    Vec3::X * style.lean_rad,
                    Vec3::ZERO,
                    Vec3::X * style.takeoff_lean_rad,
                    Vec3::X * -style.straighten_rad_s,
                    Vec3::ZERO,
                    self.thrust_s,
                    into,
                );
                (command.lean, command.leaning) = (trunk.x, rate.x);
                // And swing through.
                let u = smooth(into / self.thrust_s);
                command.arm = 1.1 + (style.arm_rad - 1.1) * u;
                command.elbow = 0.3 + 0.5 * u;
            }
            Phase::Flight(flight) => {
                let u = smooth((t - flight.since) / (flight.lands - flight.since));
                command.yaw += (0.5 * (flight.to[0].yaw + flight.to[1].yaw) - self.yaw) * u;
                command.arm = style.arm_rad + (style.landing_arm_rad - style.arm_rad) * u;
                command.elbow = 0.8;
                command.lean = style.takeoff_lean_rad;
                command.tuck = flight.reach.is_none();
            }
            Phase::Catch(step) => {
                command.push = Some(step.push(state, self.stand.y, t));
                command.lean = 0.3;
            }
            Phase::Landing { since, height } => {
                let into = t - since;
                command.arm =
                    style.landing_arm_rad + (0.2 - style.landing_arm_rad) * smooth(into / 0.7);
                command.lean = LANDED_RAD * (1.0 - smooth((into - 0.2) / 0.7));
                if self.steps == Some(0) {
                    let from = self.touched_rad;
                    command.lean = from + (command.lean - from) * smooth(into / LEANING_S);
                }
                let omega = (GRAVITY_M_S2 / LANDING_M).sqrt();
                let tip = state.com + state.com_velocity / omega;
                let pressure = self.stand + (tip - self.stand) * (1.0 + 4.0 / omega);
                let mut push = (state.com - pressure) * (omega * omega);
                // Give under the impact, then stand up.
                let low = height.min(LANDING_M) - style.give_m;
                let target = low + (STAND_M - low) * smooth((into - 0.15) / 0.6);
                push.y =
                    120.0 * (self.stand.y + target - state.com.y) - 22.0 * state.com_velocity.y;
                command.push = Some(push);
            }
        }
        command
    }

    /// Tasks that bring the soles to where they will land.
    fn reach_tasks(&self, walker: &Walker, body: &Body, state: &State, t: f64) -> Vec<FrameTask> {
        let Phase::Flight(Flight {
            lands,
            to,
            reach: Some(reach),
            ..
        }) = self.phase
        else {
            return Vec::new();
        };
        let left = lands - reach.since;
        let into = t - reach.since;
        (0..2)
            .map(|foot| {
                let (from, moving, turned) = reach.soles[foot];
                let rest = Vec3::ZERO;
                let (p, v, a) = quintic(from, moving, to[foot].sole, rest, rest, left, into);
                let reference = FrameReference {
                    position_m: p,
                    velocity_m_s: v,
                    acceleration_m_s2: a,
                    rotation: turned.slerp(to[foot].rotation(), smooth(into / left)),
                    angular_velocity_rad_s: Vec3::ZERO,
                };
                let mut task = FrameTask::track(
                    body.link(FEET[foot]),
                    SOLE_MIDDLE,
                    &state.motions[walker.feet[foot]],
                    &reference,
                    900.0,
                    60.0,
                    1.0e3,
                );
                task.angular_weight = 1.0e2;
                task
            })
            .collect()
    }

    /// Joint targets: the arms as commanded, the legs tucked when they are to
    /// be, and how much each joint's target matters.
    fn posture(
        &self,
        walker: &Walker,
        body: &Body,
        state: &State,
        command: &Command,
    ) -> (PostureTask, Vec<f64>) {
        let style = self.goal.style;
        let mut angles = walker.posture.clone();
        let mut accelerations = vec![0.0; angles.len()];
        for side in ["left", "right"] {
            angles[body.joint(&format!("{side}_shoulder_pitch_link"))] = command.arm;
            angles[body.joint(&format!("{side}_elbow_link"))] = command.elbow;
        }
        if command.tuck {
            let legs = [style.hip_rad, style.knee_rad, self.ankle_rad];
            pull_legs_in(body, state, legs, &mut angles, &mut accelerations);
            if self.goal.clear_x_m.is_some() {
                keep_legs_apart(body, state, &angles, &mut accelerations);
            }
        }
        let apart = command.tuck && self.goal.clear_x_m.is_some();
        // In the air the arms must not be flung about to hold the trunk.
        let factors = body
            .joints
            .iter()
            .map(|name| {
                let arm = ["shoulder", "elbow", "wrist"];
                if command.push.is_none() && arm.iter().any(|part| name.contains(part)) {
                    30.0
                } else if apart {
                    apart_factor(name)
                } else {
                    1.0
                }
            })
            .collect();
        let task = PostureTask {
            desired_joint_positions: angles,
            desired_joint_velocities: None,
            desired_joint_accelerations: Some(accelerations),
            position_gain_s_inv2: 100.0,
            velocity_gain_s_inv: 20.0,
        };
        (task, factors)
    }

    /// Torques at `t` since the jump began. `touching` tells whether a foot
    /// touches anything.
    pub fn control(
        &mut self,
        walker: &Walker,
        body: &Body,
        touching: bool,
        state: &State,
        t: f64,
    ) -> (Vec<f64>, Trace) {
        self.advance(walker, touching, state, t);
        let command = self.command(state, t);
        let mut frames = self.reach_tasks(walker, body, state, t);
        if let Phase::Catch(step) = self.phase {
            frames.extend(step.task(walker, body, state, &self.goal.to, t));
        }
        let contacts: Vec<ContactPoint> = if command.push.is_some() {
            FEET.iter()
                .enumerate()
                .filter(|(foot, _)| match self.phase {
                    Phase::Catch(step) => step.bears(*foot, t),
                    _ => true,
                })
                .flat_map(|(_, foot)| {
                    let link = body.link(foot);
                    SOLE.map(|point| ContactPoint::new(link, point, FRICTION))
                })
                .collect()
        } else {
            Vec::new()
        };
        let com = command.push.map(|push| ComTask {
            desired_position_m: state.com,
            desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: push,
            position_gain_s_inv2: 0.0,
            velocity_gain_s_inv: 0.0,
        });
        let heading = Quat::from_rotation_y(command.yaw);
        let facing = heading * Quat::from_rotation_z(-command.lean) * upright();
        let turning = heading * Vec3::Z * -command.leaning;
        let weight = if com.is_some() { 3.0e2 } else { 1.0 };
        for link in [0, walker.torso] {
            frames.push(hold_rotation(
                body,
                link,
                &state.motions[link],
                facing,
                turning,
                200.0,
                weight,
            ));
        }
        let (posture, factors) = self.posture(walker, body, state, &command);
        let solution = walker
            .controller
            .solve_problem(
                &body.model,
                &state.q,
                &state.qd,
                &WholeBodyProblem {
                    contacts: &contacts,
                    com: com.as_ref(),
                    posture: Some(&posture),
                    posture_joint_factors: Some(&factors),
                    frames: &frames,
                    joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
                    ..WholeBodyProblem::default()
                },
            )
            .expect("whole-body solve");
        (
            solution.joint_torque_nm,
            Trace {
                off_plan_m: 0.0,
                saturated: solution.torque_saturated,
            },
        )
    }
}
