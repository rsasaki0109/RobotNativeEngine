//! Walking that decides every step anew: where the foot in the air comes down
//! and when, from where the body is about to tip to.
//!
//! The body is taken for a mass on a light leg. Its *tipping point*, the
//! center of mass plus its velocity over `omega`, runs away from the foot it
//! stands on, faster the further it is from it. A foot put down a certain
//! way behind that point lets the walk go on as before.

use g1_parkour::plant::{upright, Body, State, CONTROL_HZ};
use g1_parkour::walk::{
    hold_rotation, soles, stand_angle, FEET, FRICTION, GRAVITY_M_S2, HEIGHT_M, SOLE, SOLE_MIDDLE,
};
use rne_math::Vec3;
use rne_wbc::{
    ComTask, ContactPoint, FrameReference, FrameTask, PostureTask, WholeBodyConfig,
    WholeBodyController, WholeBodyProblem,
};

const TICK_S: f64 = 1.0 / CONTROL_HZ;
/// Both feet stand at the start of a step, then one swings.
const DOUBLE_S: f64 = 0.10;
/// The weight first has to come over to one foot.
const FIRST_S: f64 = 0.5;
const SWING_S: f64 = 0.46;
/// The quickest swing.
const QUICK_S: f64 = 0.24;
const LIFT_M: f64 = 0.06;
/// Between the middles of the feet, sideways: walking, least and most.
const WIDTH_M: f64 = 0.237;
const APART_M: [f64; 2] = [0.15, 0.60];
/// Longest step.
const LONGEST_M: f64 = 0.50;
pub(crate) const STRIDE_M: f64 = 0.28;
/// Furthest back to its line in one step.
const RETURNS_M: f64 = 0.05;
/// From the middle of the sole to where the ground can push.
const SOLE_HALF_M: Vec3 = Vec3::new(0.065, 0.0, 0.022);
/// How far both feet together can move it.
const SHIFTS_M: Vec3 = Vec3::new(0.10, 0.0, 0.10);
/// How hard the ankles pull the tipping point back.
const PULL: f64 = 2.0;
/// A foot is not led elsewhere this short before it lands.
const LAST_S: f64 = 0.06;
/// What a quicker step costs, against one that goes elsewhere.
const HASTE: f64 = 0.3;
const SINKS_M_S: f64 = 0.15;

fn omega() -> f64 {
    (GRAVITY_M_S2 / HEIGHT_M).sqrt()
}

fn flat(v: Vec3) -> Vec3 {
    Vec3::new(v.x, 0.0, v.z)
}

/// Where a foot is on its way, and how it moves.
#[derive(Clone, Copy, Debug, Default)]
struct Way {
    at: Vec3,
    velocity: Vec3,
    acceleration: Vec3,
}

/// One axis, one tick on: smoothly to rest at `to` in `left_s`.
fn glide(at: &mut f64, velocity: &mut f64, acceleration: &mut f64, to: f64, left_s: f64) {
    let t = left_s.max(2.0 * TICK_S);
    let jerk = (60.0 * (to - *at) - 36.0 * *velocity * t - 9.0 * *acceleration * t * t) / t.powi(3);
    *at += (*velocity + (0.5 * *acceleration + jerk * TICK_S / 6.0) * TICK_S) * TICK_S;
    *velocity += (*acceleration + 0.5 * jerk * TICK_S) * TICK_S;
    *acceleration += jerk * TICK_S;
}

/// What the walk is doing.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// On both feet, not going anywhere.
    Stands,
    /// In a step: the foot that swings and how long the step has lasted.
    Steps { foot: usize, into_s: f64 },
}

/// A step that has ended.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Landing {
    pub(crate) foot: usize,
    pub(crate) at: Vec3,
    /// Where it was going when nothing was the matter, and how far that is.
    pub(crate) meant: Vec3,
    pub(crate) off_m: f64,
    pub(crate) swing_s: f64,
}

/// The walk, step by step.
#[derive(Debug)]
pub(crate) struct Strider {
    controller: WholeBodyController,
    posture: Vec<f64>,
    feet: [usize; 2],
    pub(crate) torso: usize,
    phase: Phase,
    way: Way,
    /// Where the swinging foot goes, how long its swing is, and where it
    /// would go had nothing happened.
    to: Vec3,
    swing_s: f64,
    double_s: f64,
    /// How long the weight stays where it is, the foot having come down early.
    hold_s: f64,
    usual: Vec3,
    /// Pushing point at the start of the step.
    from: Vec3,
    /// Where to stop.
    goal: Vec3,
    pub(crate) landings: Vec<Landing>,
    pub(crate) reacts: bool,
    calm: usize,
}

impl Strider {
    pub(crate) fn new(body: &Body, goal: Vec3, reacts: bool) -> Self {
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
            posture: body.joints.iter().map(|name| stand_angle(name)).collect(),
            feet: FEET.map(|name| body.link_index(name)),
            torso: body.link_index("torso_link"),
            phase: Phase::Stands,
            way: Way::default(),
            to: Vec3::ZERO,
            swing_s: SWING_S,
            double_s: DOUBLE_S,
            hold_s: 0.0,
            usual: Vec3::ZERO,
            from: Vec3::ZERO,
            goal,
            landings: Vec::new(),
            reacts,
            calm: 0,
        }
    }

    pub(crate) fn stands(&self) -> bool {
        self.phase == Phase::Stands
    }

    /// Starts to walk with this foot.
    pub(crate) fn go(&mut self, foot: usize, soles: [Vec3; 2]) {
        self.from = flat(soles[0] + soles[1]) * 0.5;
        self.phase = Phase::Steps { foot, into_s: 0.0 };
        self.swing_s = SWING_S;
        self.double_s = FIRST_S;
        self.hold_s = 0.0;
        self.calm = 0;
    }

    /// Decides the step under way; gives where the ground is to push.
    fn decide(&mut self, foot: usize, into_s: f64, state: &State, soles: [Vec3; 2]) -> Vec3 {
        let w = omega();
        let tip = flat(state.com + state.com_velocity / w);
        let stand = flat(soles[1 - foot]);
        let side = if foot == 0 { -1.0 } else { 1.0 };
        // The usual step: ahead, and a little toward the line.
        let ahead = (self.goal.x - stand.x).clamp(-STRIDE_M, STRIDE_M);
        let middle = stand.z + 0.5 * side * WIDTH_M;
        let back = (0.5 * (self.goal.z - middle)).clamp(-RETURNS_M, RETURNS_M);
        let usual = stand + Vec3::new(ahead, 0.0, side * WIDTH_M + back);
        // How far the tipping point is to be from the new foot when the weight
        // comes over it, for the walk to go on like that.
        let grows = (w * (DOUBLE_S + SWING_S)).exp();
        let lead = Vec3::new(
            ahead / (grows - 1.0),
            0.0,
            back / (grows - 1.0) - side * WIDTH_M / (grows + 1.0),
        );
        self.usual = usual;
        // The weight goes over to the standing foot meanwhile.
        let (from, hold_s, double_s) = (self.from, self.hold_s, self.double_s);
        let over_at = |into_s: f64| {
            let shift = (into_s - hold_s) / (double_s - hold_s);
            from.lerp(stand, shift.clamp(0.0, 1.0))
        };
        let over = over_at(into_s);
        // Where the tipping point is off if the step ends in `left` seconds,
        // now and by then.
        let off = |left: f64| -> (Vec3, Vec3) {
            let late = (double_s - into_s).max(0.0);
            let at_shift_end = stand + (usual + lead - stand) * (-w * (left - late)).exp();
            // Back through the shift, on which the pushing point moves evenly.
            let mut wanted = at_shift_end;
            let count = (late / 0.01).ceil() as usize;
            for k in 0..count {
                let h = late / count as f64;
                let push = over_at(double_s - (k as f64 + 0.5) * h);
                wanted = push + (wanted - push) * (-w * h).exp();
            }
            let now = tip - wanted;
            let mut then = now;
            let count = (left / 0.01).ceil().max(1.0) as usize;
            let h = left / count as f64;
            for k in 0..count {
                let least = if k as f64 * h < late {
                    SHIFTS_M
                } else {
                    SOLE_HALF_M
                };
                let pull = (then * PULL).clamp(-least, least);
                then = pull + (then - pull) * (w * h).exp();
            }
            (now, then)
        };
        let left_of = |swing_s: f64| double_s + swing_s - into_s + 0.5 * DOUBLE_S;
        let swung = into_s - self.double_s;
        let within = |to: Vec3| {
            let by = to - stand;
            let [near, wide] = APART_M;
            let (x, z) = (
                by.x.clamp(-LONGEST_M, LONGEST_M),
                (side * by.z).clamp(near, wide),
            );
            stand + Vec3::new(x, 0.0, side * z)
        };
        if self.reacts && swung < self.swing_s - LAST_S {
            let mut best = f64::INFINITY;
            let soonest = QUICK_S.max(swung + LAST_S).min(SWING_S);
            for k in 0..=12 {
                let swing_s = SWING_S + (soonest - SWING_S) * f64::from(k) / 12.0;
                let wish = usual + off(left_of(swing_s)).1;
                let to = within(wish);
                let price = 100.0 * (wish - to).length_squared()
                    + (to - usual).length_squared()
                    + HASTE * (swing_s - SWING_S).powi(2);
                if price < best {
                    best = price;
                    self.swing_s = swing_s;
                    self.to = to;
                }
            }
        } else if !self.reacts {
            self.to = usual;
        }
        let (now, _) = off(left_of(self.swing_s).max(0.02));
        let other = flat(soles[foot]);
        if into_s < self.double_s {
            let push = over + now * PULL;
            push.clamp(
                stand.min(other) - SOLE_HALF_M,
                stand.max(other) + SOLE_HALF_M,
            )
        } else {
            over + (now * PULL).clamp(-SOLE_HALF_M, SOLE_HALF_M)
        }
    }

    /// Torques for the next tick. `touches` says which feet feel the ground.
    pub(crate) fn control(&mut self, body: &Body, state: &State, touches: [bool; 2]) -> Vec<f64> {
        let soles = soles(body, state);
        let mut planted = [true; 2];
        let mut frames = Vec::new();
        let push_at = match self.phase {
            Phase::Stands => {
                let middle = flat(soles[0] + soles[1]) * 0.5;
                let tip = flat(state.com + state.com_velocity / omega());
                middle + (tip - middle) * PULL
            }
            Phase::Steps { foot, into_s } => {
                let push_at = self.decide(foot, into_s, state, soles);
                if into_s >= self.double_s {
                    planted[foot] = false;
                    frames.push(self.swing(body, state, foot, into_s - self.double_s));
                } else {
                    self.way = Way {
                        at: soles[foot],
                        ..Way::default()
                    };
                }
                push_at
            }
        };
        let torque = self.solve(body, state, planted, frames, push_at);
        self.advance(soles, touches);
        torque
    }

    /// Leads the foot in the air one tick on.
    fn swing(&mut self, body: &Body, state: &State, foot: usize, swung_s: f64) -> FrameTask {
        let left_s = self.swing_s - swung_s;
        let way = &mut self.way;
        if left_s > 0.0 {
            let to = self.to;
            glide(
                &mut way.at.x,
                &mut way.velocity.x,
                &mut way.acceleration.x,
                to.x,
                left_s,
            );
            glide(
                &mut way.at.z,
                &mut way.velocity.z,
                &mut way.acceleration.z,
                to.z,
                left_s,
            );
            let top_s = 0.4 * self.swing_s - swung_s;
            let (height, by_s) = if top_s > 0.02 {
                (self.goal.y + LIFT_M, top_s)
            } else {
                (self.goal.y, left_s)
            };
            glide(
                &mut way.at.y,
                &mut way.velocity.y,
                &mut way.acceleration.y,
                height,
                by_s,
            );
        } else {
            way.velocity = Vec3::Y * -SINKS_M_S;
            way.acceleration = Vec3::ZERO;
            way.at.y -= SINKS_M_S * TICK_S;
        }
        let reference = FrameReference {
            position_m: way.at,
            velocity_m_s: way.velocity,
            acceleration_m_s2: way.acceleration,
            rotation: upright(),
            angular_velocity_rad_s: Vec3::ZERO,
        };
        FrameTask::track(
            body.link(FEET[foot]),
            SOLE_MIDDLE,
            &state.motions[self.feet[foot]],
            &reference,
            900.0,
            60.0,
            1.0e3,
        )
    }

    /// The clock, and which foot is next.
    fn advance(&mut self, soles: [Vec3; 2], touches: [bool; 2]) {
        let Phase::Steps { foot, into_s } = self.phase else {
            return;
        };
        let swung = into_s + TICK_S - self.double_s;
        let down = touches[foot] && swung > 0.6 * self.swing_s;
        if !down {
            self.phase = Phase::Steps {
                foot,
                into_s: into_s + TICK_S,
            };
            return;
        }
        let off_m = flat(soles[foot] - self.usual).length();
        self.landings.push(Landing {
            foot,
            at: soles[foot],
            meant: self.usual,
            off_m,
            swing_s: swung,
        });
        let middle = (soles[0] + soles[1]) * 0.5;
        let there = flat(middle - self.goal).length() < 0.05 && off_m < 0.04;
        self.calm = if there { self.calm + 1 } else { 0 };
        self.from = flat(soles[1 - foot]);
        self.hold_s = (self.swing_s - swung).max(0.0);
        self.swing_s = SWING_S;
        self.double_s = DOUBLE_S + self.hold_s;
        self.phase = if self.calm >= 2 {
            Phase::Stands
        } else {
            Phase::Steps {
                foot: 1 - foot,
                into_s: 0.0,
            }
        };
    }

    /// Whole-body control: the ground's push at `push_at`, and the rest.
    fn solve(
        &self,
        body: &Body,
        state: &State,
        planted: [bool; 2],
        mut frames: Vec<FrameTask>,
        push_at: Vec3,
    ) -> Vec<f64> {
        let mut push = (flat(state.com) - push_at) * omega().powi(2);
        let height = self.goal.y + HEIGHT_M;
        push.y = 100.0 * (height - state.com.y) - 20.0 * state.com_velocity.y;
        let com = ComTask {
            desired_position_m: state.com,
            desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: push,
            position_gain_s_inv2: 0.0,
            velocity_gain_s_inv: 0.0,
        };
        let mut contacts = Vec::new();
        for foot in (0..2).filter(|foot| planted[*foot]) {
            let link = body.link(FEET[foot]);
            contacts.extend(SOLE.map(|point| ContactPoint::new(link, point, FRICTION)));
        }
        for link in [0, self.torso] {
            let motion = &state.motions[link];
            frames.push(hold_rotation(
                body,
                link,
                motion,
                upright(),
                Vec3::ZERO,
                200.0,
                30.0,
            ));
        }
        // Each arm swings with the opposite leg.
        let mut angles = self.posture.clone();
        for (side, name) in ["left", "right"].into_iter().enumerate() {
            let foot = |k: usize| state.motions[self.feet[k]].world_transform.translation.x;
            let dof = body.joint(&format!("{name}_shoulder_pitch_link"));
            angles[dof] -= 1.2 * (foot(1 - side) - foot(side));
        }
        let posture = PostureTask {
            desired_joint_positions: angles,
            desired_joint_velocities: None,
            desired_joint_accelerations: None,
            position_gain_s_inv2: 60.0,
            velocity_gain_s_inv: 15.0,
        };
        self.controller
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
                    ..WholeBodyProblem::default()
                },
            )
            .expect("whole-body solve")
            .joint_torque_nm
    }
}
