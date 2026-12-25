//! Whole-body trotting of the Go2: diagonal legs in turn, the body steered by
//! where the feet push and where they step.

use crate::jump::quintic;
use crate::plant::{upright, Body, Plant, State, CONTROL_HZ};
use crate::walk::{hold_rotation, smooth, GRAVITY_M_S2};
use rne_math::{Quat, Vec3};
use rne_wbc::{
    ComTask, ContactPoint, FrameReference, FrameTask, PostureTask, WholeBodyConfig,
    WholeBodyController, WholeBodyProblem,
};

/// Legs in the order used here; 0 and 3 step together, and 1 and 2.
pub const LEGS: [&str; 4] = ["FL", "FR", "RL", "RR"];
/// The bottom of the foot in the calf's frame, and the ball it is part of.
pub const FOOT: Vec3 = Vec3::new(-0.002, 0.0, -0.213);
/// Radius of that ball.
pub const FOOT_RADIUS_M: f64 = 0.022;
const FRICTION: f64 = 0.6;

/// How the dog should move.
#[derive(Clone, Copy, Debug, Default)]
pub struct TrotCommand {
    /// Speed ahead and to the left, in the body's heading.
    pub forward_m_s: f64,
    /// See `forward_m_s`.
    pub left_m_s: f64,
    /// Turning rate, counter-clockwise from above.
    pub turn_rad_s: f64,
}

/// Shape of the gait.
#[derive(Clone, Copy, Debug)]
pub struct Gait {
    /// Time from one foot's landing to its next.
    pub period_s: f64,
    /// Share of it that the foot stands.
    pub duty: f64,
    /// How high a foot swings.
    pub lift_m: f64,
    /// Height of the body's middle over the ground.
    pub height_m: f64,
}

impl Default for Gait {
    fn default() -> Self {
        Self {
            period_s: 0.42,
            duty: 0.56,
            lift_m: 0.07,
            height_m: 0.30,
        }
    }
}

/// Whole-body trot of one Go2.
#[derive(Clone, Debug)]
pub struct Trotter {
    controller: WholeBodyController,
    /// The gait in use.
    pub gait: Gait,
    calves: [usize; 4],
    /// Hips as seen from the base, moved out to where the legs hang from.
    hips: [Vec3; 4],
    posture: Vec<f64>,
    /// Heading to hold.
    pub heading_rad: f64,
    phase: f64,
    /// Whether the legs step at all.
    stepping: bool,
    /// Where each swinging foot left the ground.
    liftoff: [Option<Vec3>; 4],
    command: TrotCommand,
}

/// Standing angle of a Go2 joint, by its child link.
pub fn stand_angle(link: &str) -> f64 {
    if link.contains("thigh") {
        0.79
    } else if link.contains("calf") {
        -1.58
    } else {
        0.0
    }
}

impl Trotter {
    /// A trotter for this Go2, standing.
    pub fn new(body: &Body, heading_rad: f64) -> Self {
        Self {
            controller: WholeBodyController::new(WholeBodyConfig {
                com_weight: 1.0e2,
                posture_weight: 0.1,
                torque_limits_nm: Some(body.torque_limit_nm.clone()),
                enforce_torque_limits: true,
                enforce_contact_cones: true,
                force_regularization: 1.0e-3,
                ..WholeBodyConfig::default()
            }),
            gait: Gait::default(),
            calves: LEGS.map(|leg| body.link_index(&format!("{leg}_calf"))),
            hips: [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)]
                .map(|(ahead, left)| Vec3::new(0.1934 * ahead, 0.142 * left, 0.0)),
            posture: body.joints.iter().map(|link| stand_angle(link)).collect(),
            heading_rad,
            phase: 0.0,
            stepping: false,
            liftoff: [None; 4],
            command: TrotCommand::default(),
        }
    }

    /// Sets robot `robot` of the plant standing with the middle of its feet at
    /// `place`, on its own heading of zero.
    pub fn set_down(plant: &mut Plant, robot: usize, place: Vec3) -> Self {
        plant.displace(robot, Vec3::Y * 5.0);
        plant.step_slack();
        let names = plant.bodies[robot].joints.clone();
        let pose: Vec<(&str, f64)> = names
            .iter()
            .map(|joint| (joint.as_str(), stand_angle(joint)))
            .collect();
        assert!(plant.sim.set_joint_positions(&pose));
        let trotter = Self::new(&plant.bodies[robot], 0.0);
        let feet = trotter.feet(&plant.state(robot));
        let mut offset = place - feet.iter().fold(Vec3::ZERO, |a, b| a + *b) * 0.25;
        offset.y = place.y - feet.iter().map(|f| f.y).fold(f64::INFINITY, f64::min);
        plant.displace(robot, offset);
        plant.step_slack();
        trotter
    }

    /// Bottoms of the feet.
    pub fn feet(&self, state: &State) -> [Vec3; 4] {
        self.calves.map(|calf| {
            let pose = state.motions[calf].world_transform;
            pose.translation + pose.rotation * FOOT - Vec3::Y * FOOT_RADIUS_M
        })
    }

    /// Which feet are meant to stand now.
    pub fn standing(&self) -> [bool; 4] {
        [0, 1, 2, 3].map(|leg| !self.stepping || self.cycle(leg) < self.gait.duty)
    }

    /// Where a leg is in its cycle: it lands at 0.
    fn cycle(&self, leg: usize) -> f64 {
        let half = if leg == 0 || leg == 3 { 0.0 } else { 0.5 };
        (self.phase + half).fract()
    }

    /// Torques for one control step on ground at `ground(x, z)`.
    pub fn control(
        &mut self,
        body: &Body,
        state: &State,
        command: TrotCommand,
        ground: &dyn Fn(f64, f64) -> f64,
        extra: &[FrameTask],
    ) -> (Vec<f64>, bool) {
        let dt = 1.0 / CONTROL_HZ;
        // The command is eased in: a full step from rest would trip it.
        let ease = |now: f64, to: f64, rate: f64| now + (to - now).clamp(-rate * dt, rate * dt);
        self.command = TrotCommand {
            forward_m_s: ease(self.command.forward_m_s, command.forward_m_s, 1.2),
            left_m_s: ease(self.command.left_m_s, command.left_m_s, 1.0),
            turn_rad_s: ease(self.command.turn_rad_s, command.turn_rad_s, 3.0),
        };
        let command = self.command;
        self.heading_rad += command.turn_rad_s * dt;
        let heading = Quat::from_rotation_y(self.heading_rad);
        let velocity = heading * Vec3::new(command.forward_m_s, 0.0, -command.left_m_s);
        let speed = velocity.length() + 0.2 * command.turn_rad_s.abs();
        let feet = self.feet(state);

        // Start with all feet down; stop once two pairs have closed up.
        if !self.stepping && speed > 0.02 {
            self.stepping = true;
            self.phase = 0.0;
        } else if self.stepping {
            self.phase = (self.phase + dt / self.gait.period_s).fract();
            let rest = state.com_velocity.length() < 0.08;
            let closed = (0..4).all(|leg| self.cycle(leg) < self.gait.duty);
            if speed < 0.02 && rest && closed {
                self.stepping = false;
            }
        }
        let standing = self.standing();

        let stand_s = self.gait.duty * self.gait.period_s;
        let swing_s = self.gait.period_s - stand_s;
        let mut contacts = Vec::new();
        let mut frames = extra.to_vec();
        for leg in 0..4 {
            let link = body.link(&format!("{}_calf", LEGS[leg]));
            if standing[leg] {
                self.liftoff[leg] = None;
                let motion = &state.motions[self.calves[leg]];
                let down = motion.world_transform.rotation.inverse() * -Vec3::Y;
                contacts.push(ContactPoint::new(
                    link,
                    FOOT + down * FOOT_RADIUS_M,
                    FRICTION,
                ));
                continue;
            }
            let from = *self.liftoff[leg].get_or_insert(feet[leg]);
            let u = (self.cycle(leg) - self.gait.duty) / (1.0 - self.gait.duty);
            let left = swing_s * (1.0 - u);
            // Land where the coming stance is centered under the hip, further
            // out by how much too fast the body goes.
            let hip = Vec3::new(self.hips[leg].x, 0.0, -self.hips[leg].y);
            let turn = command.turn_rad_s * (left + 0.5 * stand_s);
            let hip = Quat::from_rotation_y(turn) * heading * hip;
            let moving = Vec3::new(state.com_velocity.x, 0.0, state.com_velocity.z);
            let gain = 0.5 * (self.gait.height_m / GRAVITY_M_S2).sqrt();
            let base = state.motions[0].world_transform.translation;
            let mut to = base
                + hip
                + moving * left
                + velocity * (0.5 * stand_s)
                + (moving - velocity) * (0.5 * stand_s + gain);
            to.y = ground(to.x, to.z) - 0.004;
            frames.push(self.swing(link, leg, state, from, to, u));
        }

        // The body: hold its height and speed, level, on its heading.
        let under = if contacts.is_empty() {
            ground(state.com.x, state.com.z)
        } else {
            let (sum, count) = (0..4)
                .filter(|leg| standing[*leg])
                .fold((0.0, 0.0), |(sum, count), leg| {
                    (sum + ground(feet[leg].x, feet[leg].z), count + 1.0)
                });
            sum / count
        };
        let mut push = (velocity - state.com_velocity) * 8.0;
        if !self.stepping {
            // At rest, stay over the middle of the feet.
            let middle = feet.iter().fold(Vec3::ZERO, |a, b| a + *b) * 0.25;
            push += (middle - state.com) * 30.0;
        }
        push.y = 200.0 * (under + self.gait.height_m - state.com.y) - 28.0 * state.com_velocity.y;
        let com = ComTask {
            desired_position_m: state.com,
            desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: push,
            position_gain_s_inv2: 0.0,
            velocity_gain_s_inv: 0.0,
        };
        frames.push(hold_rotation(
            body,
            0,
            &state.motions[0],
            heading * upright(),
            Vec3::Y * command.turn_rad_s,
            300.0,
            3.0e2,
        ));
        let posture = PostureTask {
            desired_joint_positions: self.posture.clone(),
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
                    com: (!contacts.is_empty()).then_some(&com),
                    posture: Some(&posture),
                    frames: &frames,
                    joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
                    contact_velocity_gain_s_inv: 30.0,
                    ..WholeBodyProblem::default()
                },
            )
            .expect("whole-body solve");
        (solution.joint_torque_nm, solution.torque_saturated)
    }

    /// Carries a foot from `from` to `to`, `u` of the way through its swing.
    fn swing(
        &self,
        link: rne_ecs::Entity,
        leg: usize,
        state: &State,
        from: Vec3,
        to: Vec3,
        u: f64,
    ) -> FrameTask {
        let swing_s = (1.0 - self.gait.duty) * self.gait.period_s;
        let rest = Vec3::ZERO;
        let (p, v, a) = quintic(from, rest, to, rest, rest, swing_s, u * swing_s);
        let rate = 1.0 / swing_s;
        let (s, slope) = (u * (1.0 - u), 1.0 - 2.0 * u);
        let lift = self.gait.lift_m;
        let up = Vec3::Y;
        let reference = FrameReference {
            position_m: p + up * (lift * 64.0 * s.powi(3) + FOOT_RADIUS_M),
            velocity_m_s: v + up * (lift * 192.0 * s * s * slope * rate),
            acceleration_m_s2: a + up * (lift * 384.0 * s * (slope * slope - s) * rate * rate),
            rotation: Quat::IDENTITY,
            angular_velocity_rad_s: rest,
        };
        // Full grip only once it is under way, or it jerks off the ground.
        let weight = 1.0e3 * (0.2 + 0.8 * smooth(4.0 * u));
        FrameTask::track(
            link,
            FOOT,
            &state.motions[self.calves[leg]],
            &reference,
            1600.0,
            80.0,
            weight,
        )
        .position_only()
    }
}
