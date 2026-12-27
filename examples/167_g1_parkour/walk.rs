//! Footsteps, the center-of-mass motion that carries the body over them, and
//! the whole-body control that realizes both.

use crate::plant::{upright, Body, Plant, State, CONTROL_HZ};
use rne_dynamics::LinkMotion;
use rne_math::{Quat, Vec3};
use rne_wbc::{
    ComTask, ContactPoint, FrameReference, FrameTask, PostureTask, WholeBodyConfig,
    WholeBodyController, WholeBodyProblem,
};

pub const GRAVITY_M_S2: f64 = 9.81;
/// Corners of the sole in the foot link's frame, where its four contact
/// spheres touch.
pub const SOLE: [Vec3; 4] = [
    Vec3::new(-0.05, 0.025, -0.035),
    Vec3::new(-0.05, -0.025, -0.035),
    Vec3::new(0.12, 0.03, -0.035),
    Vec3::new(0.12, -0.03, -0.035),
];
/// Middle of the sole in the foot link's frame.
pub const SOLE_MIDDLE: Vec3 = Vec3::new(0.035, 0.0, -0.035);
pub const FEET: [&str; 2] = ["left_ankle_roll_link", "right_ankle_roll_link"];
pub const FRICTION: f64 = 0.7;
/// How fast a foot goes on down that should be standing and is not.
const SINKS_M_S: f64 = 0.15;

/// A place for a foot: the middle of its sole and its heading about +y.
#[derive(Clone, Copy, Debug)]
pub struct Foothold {
    pub sole: Vec3,
    pub yaw: f64,
}

impl Foothold {
    pub fn rotation(&self) -> Quat {
        Quat::from_rotation_y(self.yaw) * upright()
    }
}

/// One step: which foot goes where, and how long it takes.
#[derive(Clone, Copy, Debug)]
pub struct Step {
    /// 0 is the left foot, 1 the right.
    pub foot: usize,
    pub to: Foothold,
    pub double_s: f64,
    pub swing_s: f64,
    pub lift_m: f64,
    /// Share of the swing that passes before the foot, going up, goes ahead.
    pub wait: f64,
}

#[derive(Clone, Copy, Debug)]
struct Knot {
    zmp: Vec3,
    dcm: Vec3,
}

/// The planned motion over a list of steps.
#[derive(Clone, Debug)]
pub struct WalkPlan {
    steps: Vec<Step>,
    /// When each step starts, and the end.
    starts: Vec<f64>,
    /// Where both feet stand before each step, and at the end.
    stances: Vec<[Foothold; 2]>,
    knots: Vec<Knot>,
    omega: f64,
    height_m: f64,
    inward_m: f64,
}

const KNOT_S: f64 = 1.0 / CONTROL_HZ;

pub fn smooth(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)
}

/// Rate of [`smooth`] and its rate.
fn smooth_rates(u: f64) -> (f64, f64) {
    let u = u.clamp(0.0, 1.0);
    (
        30.0 * u * u * (1.0 - u) * (1.0 - u),
        60.0 * u * (1.0 - u) * (1.0 - 2.0 * u),
    )
}

impl WalkPlan {
    /// Plans from standing on `feet` with the center of mass `height_m` above
    /// the soles. The zero-moment point stays under the standing foot and
    /// crosses over in double support; the divergent part of the motion is
    /// integrated back from rest at the end, which is what keeps it bounded.
    pub fn new(feet: [Foothold; 2], height_m: f64, steps: Vec<Step>, settle_s: f64) -> Self {
        Self::leaning_in(feet, height_m, steps, settle_s, 0.0)
    }

    /// The same with the weight `inward_m` from the middle of the standing
    /// foot toward the other. On a foot that finds hold only under a part of
    /// its sole, the body then rather tips to where the other foot catches it.
    pub fn leaning_in(
        feet: [Foothold; 2],
        height_m: f64,
        steps: Vec<Step>,
        settle_s: f64,
        inward_m: f64,
    ) -> Self {
        let omega = (GRAVITY_M_S2 / height_m).sqrt();
        let middle = |feet: &[Foothold; 2]| (feet[0].sole + feet[1].sole) * 0.5;
        let mut stances = vec![feet];
        let mut starts = Vec::new();
        let mut clock = settle_s;
        let mut zmp = Vec::new();
        let hold = |zmp: &mut Vec<Vec3>, from: Vec3, to: Vec3, seconds: f64| {
            let count = (seconds / KNOT_S).round() as usize;
            for k in 0..count {
                zmp.push(from.lerp(to, smooth(k as f64 / count as f64)));
            }
        };
        let mut at = middle(&feet);
        hold(&mut zmp, at, at, settle_s);
        for step in &steps {
            let mut feet = stances[stances.len() - 1];
            starts.push(clock);
            // Roll from heel to toe over the standing foot.
            let mut stand = feet[1 - step.foot];
            let inward = if step.foot == 0 { -inward_m } else { inward_m };
            stand.sole += Quat::from_rotation_y(stand.yaw) * Vec3::Z * inward;
            let ahead = Quat::from_rotation_y(stand.yaw) * Vec3::X;
            let travel = (step.to.sole - feet[step.foot].sole).dot(ahead);
            let roll = ahead * (0.12 * travel).clamp(-0.03, 0.03);
            hold(&mut zmp, at, stand.sole - roll, step.double_s);
            hold(&mut zmp, stand.sole - roll, stand.sole + roll, step.swing_s);
            at = stand.sole + roll;
            clock += step.double_s + step.swing_s;
            feet[step.foot] = step.to;
            stances.push(feet);
        }
        starts.push(clock);
        let last = middle(&stances[stances.len() - 1]);
        hold(&mut zmp, at, last, 0.35);
        hold(&mut zmp, last, last, 1.2);

        // Backward for the divergent component, forward for the rest.
        let grow = (omega * KNOT_S).exp();
        let mut dcm = vec![last; zmp.len()];
        for k in (0..zmp.len() - 1).rev() {
            dcm[k] = zmp[k] + (dcm[k + 1] - zmp[k]) / grow;
        }
        let knots = zmp
            .into_iter()
            .zip(dcm)
            .map(|(zmp, dcm)| Knot { zmp, dcm })
            .collect();
        Self {
            steps,
            starts,
            stances,
            knots,
            omega,
            height_m,
            inward_m,
        }
    }

    pub fn duration_s(&self) -> f64 {
        self.knots.len() as f64 * KNOT_S
    }

    /// The foot in the air at `t`: 0 is the left one.
    pub fn foot_in_air(&self, t: f64) -> Option<usize> {
        let (index, into) = self.step_at(t)?;
        let step = &self.steps[index];
        (into >= step.double_s).then_some(step.foot)
    }

    /// The plan with the foot now in the air put down where it catches the
    /// body, which is about to tip elsewhere than planned; the steps after it
    /// stay. `None` when that is no more than `least_m` away, or no foot is
    /// between its first and last fifth of the way. The foot stays at least
    /// `apart_m` to its side of the other.
    pub fn catching(&self, state: &State, t: f64, least_m: f64, apart_m: f64) -> Option<Self> {
        const MOST_M: f64 = 0.06;
        let (index, into) = self.step_at(t)?;
        let step = self.steps[index];
        let u = (into - step.double_s) / step.swing_s;
        if !(0.2..0.8).contains(&u) {
            return None;
        }
        let grows = (self.omega * (1.0 - u) * step.swing_s).exp();
        let by = (self.off_plan(state, t) * grows).clamp_length_max(MOST_M);
        if by.length() < least_m {
            return None;
        }
        let stand = self.stances[index][1 - step.foot];
        let side = if step.foot == 0 { -1.0 } else { 1.0 };
        let aside = Quat::from_rotation_y(stand.yaw) * Vec3::Z * side;
        let mut steps = self.steps.clone();
        let to = &mut steps[index].to.sole;
        *to += by;
        *to += aside * (apart_m - (*to - stand.sole).dot(aside)).max(0.0);
        Some(Self::leaning_in(
            self.stances[0],
            self.height_m,
            steps,
            self.starts[0],
            self.inward_m,
        ))
    }

    /// Where over the ground the body is about to tip to, from where it is
    /// planned to.
    fn off_plan(&self, state: &State, t: f64) -> Vec3 {
        let knot = self.knots[((t / KNOT_S) as usize).min(self.knots.len() - 1)];
        let off = state.com + state.com_velocity / self.omega - knot.dcm;
        Vec3::new(off.x, 0.0, off.z)
    }

    /// How much later than at `t` the plan has the body where it is about to
    /// tip to now, in seconds: a body that was pushed outward over the
    /// standing foot takes longer to come back. Zero where the plan rests.
    pub fn ahead_s(&self, state: &State, t: f64) -> f64 {
        const RESTS_M_S: f64 = 0.08;
        let knot = self.knots[((t / KNOT_S) as usize).min(self.knots.len() - 1)];
        let mut goes = (knot.dcm - knot.zmp) * self.omega;
        goes.y = 0.0;
        self.off_plan(state, t).dot(goes) / goes.length_squared().max(RESTS_M_S * RESTS_M_S)
    }

    /// Height of the center of mass at `t` and its rate, for ground with
    /// steps: it begins to rise or sink before the foot gets there.
    fn smooth_height(&self, t: f64) -> (f64, f64) {
        /// Time looked behind and ahead.
        const REACH_S: f64 = 0.25;
        let reach = (REACH_S / KNOT_S) as usize;
        let last = self.knots.len() - 1;
        let now = ((t / KNOT_S) as usize).min(last);
        let (from, to) = (now.saturating_sub(reach), now + reach);
        let ground = |k: usize| self.knots[k.min(last)].zmp.y;
        let mean = (from..=to).map(ground).sum::<f64>() / (to - from + 1) as f64;
        let rate = (ground(to) - ground(from)) / ((to - from) as f64 * KNOT_S);
        (mean + self.height_m, rate)
    }

    /// The step under way at `t`, if any, and how far into it.
    fn step_at(&self, t: f64) -> Option<(usize, f64)> {
        let index = self.starts.iter().rposition(|start| *start <= t)?;
        (index < self.steps.len()).then(|| (index, t - self.starts[index]))
    }

    /// The last swing begun by `t` and how far into it, beyond 1 once it
    /// should be over.
    fn swing_at(&self, t: f64) -> Option<(usize, f64)> {
        let into = |index: usize| t - self.starts[index] - self.steps[index].double_s;
        let index = (0..self.steps.len()).rev().find(|k| into(*k) >= 0.0)?;
        Some((index, into(index) / self.steps[index].swing_s))
    }

    fn stance_at(&self, t: f64) -> &[Foothold; 2] {
        let done = self.starts.iter().filter(|start| **start <= t).count();
        // At `starts[k]` the stance is `stances[k]`.
        &self.stances[done.saturating_sub(1)]
    }
}

/// What the controller did, for the checks.
#[derive(Clone, Copy, Debug, Default)]
pub struct Trace {
    /// Where the body is about to tip to, against the plan.
    pub off_plan_m: f64,
    /// Whether a motor was at its limit.
    pub saturated: bool,
}

/// Whole-body control of the G1: walking, and what jumping shares with it.
#[derive(Clone, Debug)]
pub struct Walker {
    pub controller: WholeBodyController,
    pub posture: Vec<f64>,
    pub feet: [usize; 2],
    pub torso: usize,
    /// Tasks beside walking, such as reaching with a hand.
    pub extra: Vec<FrameTask>,
    /// Walks for ground with edges and steps: the heel of a swinging foot
    /// rises, since an ankle cannot hold the sole level high up behind the
    /// body, the center of mass goes up and down smoothly, and the trunk may
    /// give way a little to the swinging legs.
    pub over_edges: bool,
    /// Which feet are felt to stand. A foot that comes down early then stands
    /// where it is, and one that finds no ground goes on down. `None` goes by
    /// the plan's clock.
    pub down: Option<[bool; 2]>,
    /// How fast a standing foot that moves is brought to rest, in 1/s; with
    /// zero it is only kept from moving faster.
    pub steadies_s_inv: f64,
    /// Swing-foot pose when it left the ground.
    liftoff: Option<(usize, Vec3, Quat)>,
}

impl Walker {
    pub fn new(body: &Body) -> Self {
        let posture = body.joints.iter().map(|name| stand_angle(name)).collect();
        Self {
            controller: WholeBodyController::new(WholeBodyConfig {
                com_weight: 1.0e3,
                posture_weight: 1.0,
                torque_limits_nm: Some(body.torque_limit_nm.clone()),
                enforce_torque_limits: true,
                enforce_contact_cones: true,
                force_regularization: 1.0e-3,
                ..WholeBodyConfig::default()
            }),
            posture,
            feet: FEET.map(|name| body.link_index(name)),
            torso: body.link_index("torso_link"),
            extra: Vec::new(),
            over_edges: false,
            down: None,
            steadies_s_inv: 0.0,
            liftoff: None,
        }
    }

    /// Torques for time `t` of `plan`.
    pub fn control(
        &mut self,
        body: &Body,
        state: &State,
        plan: &WalkPlan,
        t: f64,
    ) -> (Vec<f64>, Trace) {
        let knot = plan.knots[((t / KNOT_S) as usize).min(plan.knots.len() - 1)];
        let omega = plan.omega;
        // Where the body will tip to, against the plan; the zero-moment point
        // is moved past it to push it back.
        let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
        let dcm = flat(state.com + state.com_velocity / omega);
        let error = dcm - flat(knot.dcm);
        let zmp = flat(knot.zmp) + error * (1.0 + 4.0 / omega);
        let mut push = (flat(state.com) - zmp) * (omega * omega);
        let (height, rise) = if self.over_edges {
            plan.smooth_height(t)
        } else {
            (knot.zmp.y + plan.height_m, 0.0)
        };
        push.y = 100.0 * (height - state.com.y) + 20.0 * (rise - state.com_velocity.y);
        let com = ComTask {
            desired_position_m: state.com,
            desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: push,
            position_gain_s_inv2: 0.0,
            velocity_gain_s_inv: 0.0,
        };

        let stance = plan.stance_at(t);
        let mut planted = [true; 2];
        let mut frames = self.extra.clone();
        let mut swinging = None;
        if let Some((index, u)) = plan.swing_at(t) {
            let foot = plan.steps[index].foot;
            // Before the next step the last one is still under way for a foot
            // that has not come down.
            let is_up = self.down.map_or(u < 1.0, |down| !down[foot]);
            if is_up {
                planted[foot] = false;
                swinging = Some((index, u));
            }
        }
        if swinging.is_none() {
            // The next swing begins elsewhere, though it may be of the same
            // number in another plan.
            self.liftoff = None;
        }
        if let Some((index, u)) = swinging {
            let step = &plan.steps[index];
            let motion = &state.motions[self.feet[step.foot]];
            let (_, from, from_rotation) = match self.liftoff {
                Some(liftoff) if liftoff.0 == index => liftoff,
                _ => {
                    let pose = motion.world_transform;
                    let sole = pose.translation + pose.rotation * SOLE_MIDDLE;
                    self.liftoff = Some((index, sole, pose.rotation));
                    (index, sole, pose.rotation)
                }
            };
            let mut reference = if self.over_edges {
                swing_over_edges(step, from, from_rotation, u.min(1.0))
            } else {
                swing(step, from, from_rotation, u.min(1.0))
            };
            let late_s = (u - 1.0).max(0.0) * step.swing_s;
            if late_s > 0.0 {
                reference.position_m.y -= SINKS_M_S * late_s;
                reference.velocity_m_s.y -= SINKS_M_S;
            }
            frames.push(FrameTask::track(
                body.link(FEET[step.foot]),
                SOLE_MIDDLE,
                motion,
                &reference,
                900.0,
                60.0,
                1.0e3,
            ));
        }
        let mut contacts = Vec::new();
        for foot in 0..2 {
            if planted[foot] {
                let link = body.link(FEET[foot]);
                contacts.extend(SOLE.map(|point| ContactPoint::new(link, point, FRICTION)));
            }
        }

        // Trunk upright, facing the way the feet do.
        let mut heading = 0.5 * (stance[0].yaw + stance[1].yaw);
        if let Some((index, u)) = swinging {
            let step = &plan.steps[index];
            let after = 0.5 * (step.to.yaw + stance[1 - step.foot].yaw);
            heading += smooth(u) * (after - heading);
        }
        let facing = Quat::from_rotation_y(heading) * upright();
        for link in [0, self.torso] {
            frames.push(hold_rotation(
                body,
                link,
                &state.motions[link],
                facing,
                Vec3::ZERO,
                200.0,
                if self.over_edges { 30.0 } else { 3.0e2 },
            ));
        }
        // Each arm swings with the opposite leg.
        let mut angles = self.posture.clone();
        for (side, name) in ["left", "right"].into_iter().enumerate() {
            let ahead = facing * Vec3::X;
            let foot = |k: usize| state.motions[self.feet[k]].world_transform.translation;
            let lead = (foot(1 - side) - foot(side)).dot(ahead);
            let dof = body.joint(&format!("{name}_shoulder_pitch_link"));
            angles[dof] -= 1.2 * lead;
        }
        let posture = PostureTask {
            desired_joint_positions: angles,
            desired_joint_velocities: None,
            desired_joint_accelerations: None,
            position_gain_s_inv2: 60.0,
            velocity_gain_s_inv: 15.0,
        };
        let solution = self
            .controller
            .solve_problem(
                &body.model,
                &state.q,
                &state.qd,
                &WholeBodyProblem {
                    contacts: &contacts,
                    com: Some(&com),
                    posture: Some(&posture),
                    frames: &frames,
                    joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
                    contact_velocity_gain_s_inv: self.steadies_s_inv,
                    ..WholeBodyProblem::default()
                },
            )
            .expect("whole-body solve");
        (
            solution.joint_torque_nm,
            Trace {
                off_plan_m: error.length(),
                saturated: solution.torque_saturated,
            },
        )
    }
}

pub fn hold_rotation(
    body: &Body,
    link: usize,
    motion: &LinkMotion,
    rotation: Quat,
    angular_velocity_rad_s: Vec3,
    gain: f64,
    weight: f64,
) -> FrameTask {
    let reference = FrameReference {
        position_m: Vec3::ZERO,
        velocity_m_s: Vec3::ZERO,
        acceleration_m_s2: Vec3::ZERO,
        rotation,
        angular_velocity_rad_s,
    };
    FrameTask::track(
        body.model.link_entity(link).expect("link"),
        Vec3::ZERO,
        motion,
        &reference,
        gain,
        2.0 * gain.sqrt(),
        weight,
    )
    .orientation_only()
}

/// The swinging sole: a straight path with a smooth clock, and a hump.
pub fn swing(step: &Step, from: Vec3, from_rotation: Quat, u: f64) -> FrameReference {
    let rate = 1.0 / step.swing_s;
    let (across, height) = (step.to.sole - from, step.lift_m);
    // The way across may wait for the foot to rise.
    let ahead = 1.0 / (1.0 - step.wait);
    let s = smooth((u - step.wait) * ahead);
    let (ds, dds) = smooth_rates((u - step.wait) * ahead);
    let (ds, dds) = (ds * ahead, dds * ahead * ahead);
    // 64 u^3 (1-u)^3 rises to 1 halfway and starts and ends at rest.
    let v = u * (1.0 - u);
    let hump = 64.0 * v.powi(3);
    let slope = 1.0 - 2.0 * u;
    let dhump = 192.0 * v * v * slope;
    let ddhump = 384.0 * v * slope * slope - 384.0 * v * v;
    let turn = step.to.rotation() * from_rotation.inverse();
    let turn = if turn.w < 0.0 { -turn } else { turn };
    let turn = turn.to_scaled_axis();
    FrameReference {
        position_m: from + across * s + Vec3::Y * (height * hump),
        velocity_m_s: (across * ds + Vec3::Y * (height * dhump)) * rate,
        acceleration_m_s2: (across * dds + Vec3::Y * (height * ddhump)) * (rate * rate),
        rotation: Quat::from_scaled_axis(turn * s) * from_rotation,
        angular_velocity_rad_s: turn * (ds * rate),
    }
}

/// How far the toes of a foot rising by `lift_m` point down on the way.
pub fn heel_rise(lift_m: f64) -> f64 {
    (6.0 * (lift_m - 0.04)).clamp(0.0, 0.6)
}

/// Share of the swing over which the heel is up.
const HEEL_UP: f64 = 0.8;

/// How far toward [`heel_rise`] the heel is at `u` of the swing, and the rate
/// of that.
pub fn heel_share(u: f64) -> (f64, f64) {
    let v = (u / HEEL_UP).clamp(0.0, 1.0);
    let w = v * (1.0 - v);
    (64.0 * w.powi(3), 192.0 * w * w * (1.0 - 2.0 * v) / HEEL_UP)
}

/// Share of the swing over which a foot goes up or down a step.
const CLIMB: f64 = 0.7;

/// How far into going `up_m` up a step, or down, a foot is at `u` of its
/// swing: up at once, down only late.
pub fn step_clock(u: f64, up_m: f64) -> f64 {
    let since = if up_m > 0.0 { 0.0 } else { 1.0 - CLIMB };
    ((u - since) / CLIMB).clamp(0.0, 1.0)
}

/// The swinging sole between places of different height, with a hump of
/// `lift_m` on top, and with its heel up on the way.
fn swing_over_edges(step: &Step, from: Vec3, from_rotation: Quat, u: f64) -> FrameReference {
    let up_m = step.to.sole.y - from.y;
    let mut level = *step;
    level.to.sole.y = from.y;
    let mut reference = swing(&level, from, from_rotation, u);
    let clock = step_clock(u, up_m);
    let (ds, dds) = smooth_rates(clock);
    let rate = 1.0 / (CLIMB * step.swing_s);
    reference.position_m.y += up_m * smooth(clock);
    reference.velocity_m_s.y += up_m * ds * rate;
    reference.acceleration_m_s2.y += up_m * dds * rate * rate;
    let (share, rate) = heel_share(u);
    let toes_down = reference.rotation * Vec3::Y * heel_rise(step.lift_m);
    reference.rotation = Quat::from_scaled_axis(toes_down * share) * reference.rotation;
    reference.angular_velocity_rad_s += toes_down * (rate / step.swing_s);
    reference
}

/// Standing posture: knees a little bent, elbows bent, arms clear of the body.
pub fn stand_angle(link: &str) -> f64 {
    let side = if link.starts_with("left") { 1.0 } else { -1.0 };
    if link.contains("hip_pitch") {
        -0.35
    } else if link.contains("knee") {
        0.7
    } else if link.contains("ankle_pitch") {
        -0.35
    } else if link.contains("shoulder_pitch") {
        0.2
    } else if link.contains("shoulder_roll") {
        0.2 * side
    } else if link.contains("elbow") {
        0.9
    } else {
        0.0
    }
}

const HAND: &str = "right_wrist_roll_rubber_hand";
/// In the hand's frame.
const FINGERTIP: Vec3 = Vec3::new(0.11, 0.0, 0.0);

/// The right fingertip.
pub fn fingertip(body: &Body, state: &State) -> Vec3 {
    let pose = state.motions[body.link_index(HAND)].world_transform;
    pose.translation + pose.rotation * FINGERTIP
}

/// Bringing the right hand over a button, down on it, and back.
#[derive(Clone, Copy, Debug)]
pub struct Press {
    from: Vec3,
    button: Vec3,
}

impl Press {
    const OVER_S: f64 = 1.4;
    const DOWN_S: f64 = 0.35;
    const UP_S: f64 = 0.35;
    const BACK_S: f64 = 0.9;
    /// When the hand is down.
    pub const PRESSED_S: f64 = Self::OVER_S + Self::DOWN_S;
    /// When it is back.
    pub const DURATION_S: f64 = Self::PRESSED_S + Self::UP_S + Self::BACK_S;

    /// Starts from where the hand is.
    pub fn new(body: &Body, state: &State, button: Vec3) -> Self {
        Self {
            from: fingertip(body, state),
            button,
        }
    }

    /// Up beside the body first and then forward, so that the hand comes over
    /// what the button stands on and not through it.
    fn reach_over(&self, over: Vec3, t: f64) -> (Vec3, Vec3, Vec3) {
        let up = Self::OVER_S * 0.6;
        let ahead = Self::OVER_S * 0.35;
        let rest = Vec3::ZERO;
        let part = |last: f64, t: f64| {
            let (p, v, a) =
                crate::jump::quintic(rest, rest, Vec3::ONE, rest, rest, last, t.clamp(0.0, last));
            (p.x, v.x, a.x)
        };
        let rising = part(up, t);
        let going = part(Self::OVER_S - ahead, t - ahead);
        let way = over - self.from;
        let by = |rising: f64, going: f64| Vec3::new(way.x * going, way.y * rising, way.z * going);
        (
            self.from + by(rising.0, going.0),
            by(rising.1, going.1),
            by(rising.2, going.2),
        )
    }

    /// The hand's task at `t`.
    pub fn task(&self, body: &Body, state: &State, t: f64) -> FrameTask {
        let over = self.button + Vec3::Y * 0.10;
        let down = self.button - Vec3::Y * 0.02;
        let rest = Vec3::ZERO;
        let move_by = |from, to, last, t| crate::jump::quintic(from, rest, to, rest, rest, last, t);
        let up_from = Self::PRESSED_S + Self::UP_S;
        let (position_m, velocity_m_s, acceleration_m_s2) = if t < Self::OVER_S {
            self.reach_over(over, t)
        } else if t < Self::PRESSED_S {
            move_by(over, down, Self::DOWN_S, t - Self::OVER_S)
        } else if t < up_from {
            move_by(down, over, Self::UP_S, t - Self::PRESSED_S)
        } else {
            let (p, v, a) =
                self.reach_over(over, Self::OVER_S * (1.0 - (t - up_from) / Self::BACK_S));
            let pace = -Self::OVER_S / Self::BACK_S;
            (p, v * pace, a * pace * pace)
        };
        let reference = FrameReference {
            position_m,
            velocity_m_s,
            acceleration_m_s2,
            rotation: Quat::IDENTITY,
            angular_velocity_rad_s: rest,
        };
        let motion = &state.motions[body.link_index(HAND)];
        FrameTask::track(
            body.link(HAND),
            FINGERTIP,
            motion,
            &reference,
            200.0,
            28.0,
            3.0e2,
        )
        .position_only()
    }

    /// How far the fingertip is from the button's middle, once it is down.
    pub fn pressed_m(&self, body: &Body, state: &State) -> Option<f64> {
        let mut off = fingertip(body, state) - self.button;
        let low = off.y < 0.01;
        off.y = 0.0;
        (low && off.length() < 0.08).then(|| off.length())
    }
}

/// Height of the center of mass over the soles, walking.
pub const HEIGHT_M: f64 = 0.662;

/// Middles of the soles.
pub fn soles(body: &Body, state: &State) -> [Vec3; 2] {
    FEET.map(|foot| {
        let pose = state.motions[body.link_index(foot)].world_transform;
        pose.translation + pose.rotation * SOLE_MIDDLE
    })
}

/// Where the feet stand now, on the ground they were meant for.
pub fn standing_on(body: &Body, state: &State, meant: [Foothold; 2]) -> [Foothold; 2] {
    let now = soles(body, state);
    [0, 1].map(|k| Foothold {
        sole: Vec3::new(now[k].x, meant[k].sole.y, now[k].z),
        yaw: meant[k].yaw,
    })
}

/// Sets robot `robot` of the plant, a G1, standing with its soles on `feet`.
pub fn set_down(plant: &mut Plant, robot: usize, feet: [Foothold; 2]) {
    // Pose it high above everything, then set it down.
    plant.displace(robot, Vec3::Y * 5.0);
    plant.step_slack();
    let names = plant.bodies[robot].joints.clone();
    let pose: Vec<(&str, f64)> = names
        .iter()
        .map(|joint| (joint.as_str(), stand_angle(joint)))
        .collect();
    assert!(plant.sim.set_joint_positions(&pose));
    let now = soles(&plant.bodies[robot], &plant.state(robot));
    plant.displace(robot, (feet[0].sole + feet[1].sole - now[0] - now[1]) * 0.5);
    plant.step_slack();
}
