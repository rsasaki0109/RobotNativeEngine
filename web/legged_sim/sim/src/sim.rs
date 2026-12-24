//! A Unitree Go2 on a course: RNE's hard-contact quadruped simulation, its feedback trot, the
//! commands and pushes, and what became of the walk.

use crate::course::{self, Kind};
use rne_locomotion::{
    go2_learning::collision_spheres, JointCommand, LocomotionError, Quadruped, QuadrupedTerrainSim,
    TerrainSimConfig, TrotController, TrotParams, VelocityCommand,
};
use rne_math::{Quat, Vec3};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// Physics and control step, in seconds.
pub const DT_S: f64 = 0.002;
/// Most the command may ask for: forward and sideways in m/s, turning in rad/s.
pub const MAX_COMMAND: [f64; 3] = [1.0, 0.4, 1.0];
/// How fast the command that reaches the gait follows the one asked for, per second.
const COMMAND_RATE: [f64; 3] = [1.0, 0.8, 2.0];
/// How long a push lasts, in seconds.
const PUSH_S: f64 = 0.1;
/// It has fallen when it leans further than this, or its body is this close to the ground.
const FALLEN_TILT_RAD: f64 = 1.0;
const FALLEN_HEIGHT_M: f64 = 0.12;
/// How close to the edge of the course its middle may come, in metres.
const EDGE_M: f64 = 0.6;
/// It stands still at the start of a run for this long, in seconds.
const SETTLE_S: f64 = 0.5;
/// Joint gains while it walks (N·m/rad, N·m·s/rad), and damping alone once it has fallen.
const GAINS: [f64; 2] = [100.0, 3.0];
const LIMP_GAINS: [f64; 2] = [0.0, 2.0];
/// Time constant of the measured speed shown, in seconds: about one gait cycle.
const SPEED_TAU_S: f64 = 0.36;
/// Leg prefixes, in the order everything per leg is given in.
pub const LEGS: [&str; 4] = ["FL", "FR", "RL", "RR"];

/// What a run is made of. The same options give the same run.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct Options {
    /// The course.
    pub course: Kind,
    /// How hard it is, in the course's own unit ([`Kind::levels`]); the usual level if absent.
    pub level: Option<f64>,
    /// Shapes the bumps of [`Kind::Rough`].
    pub seed: u64,
    /// Coulomb friction between the robot and the ground.
    pub friction: f64,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            course: Kind::Flat,
            level: None,
            seed: 1,
            friction: 0.8,
        }
    }
}

/// Where the run stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    /// On its feet.
    Up,
    /// Fallen; its joints only damp until [`Sim::stand_up`].
    Fallen,
    /// It walked off the side or the end of the course, and the simulation stands still.
    Left,
}

/// One leg's part of [`Status`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Foot {
    /// Whether the foot pressed on the ground during the last step.
    pub down: bool,
    /// Ground reaction force on it in the locomotion frame, in N, averaged since the last frame.
    pub force_n: [f64; 3],
}

/// Everything the page shows besides the poses.
#[derive(Clone, Debug, Serialize)]
pub struct Status {
    /// Simulated time, in seconds.
    pub time_s: f64,
    /// See [`Phase`].
    pub phase: Phase,
    /// Whether it steps, or stands on four feet.
    pub stepping: bool,
    /// Whether [`Sim::walk_course`] steers.
    pub on_course: bool,
    /// How long the walk over the course took, once it crossed the finish line.
    pub finished_s: Option<f64>,
    /// Falls so far.
    pub falls: u32,
    /// Body position in the locomotion frame, in metres.
    pub position_m: [f64; 3],
    /// Heading from the course's direction, in radians, positive to the left.
    pub heading_rad: f64,
    /// Height of the body above the ground below it, in metres.
    pub height_m: f64,
    /// Lean from upright, in radians.
    pub tilt_rad: f64,
    /// The command the gait follows now: forward, left (m/s) and turning left (rad/s).
    pub command: [f64; 3],
    /// The same, measured and averaged over about a gait cycle.
    pub measured: [f64; 3],
    /// Highest share of its torque limit any joint used since the last frame.
    pub torque_share: f64,
    /// Front left, front right, rear left, rear right.
    pub feet: [Foot; 4],
}

/// The simulation.
pub struct Sim {
    go2: Arc<Quadruped>,
    plant: QuadrupedTerrainSim,
    trot: TrotController,
    /// Kinematic links drawn: the body, then hip, thigh, calf and foot of each leg.
    drawn: Vec<usize>,
    time_s: f64,
    settle_until_s: f64,
    phase: Phase,
    stepping: bool,
    wanted: [f64; 3],
    command: [f64; 3],
    measured: [f64; 3],
    /// Speed and start time of a walk over the whole course.
    walk: Option<(f64, f64)>,
    finished_s: Option<f64>,
    falls: u32,
    /// Body-frame push in N, and when it ends.
    push: Option<(Vec3, f64)>,
    impulses: [Vec3; 4],
    down: [bool; 4],
    since_frame_s: f64,
    torque_share: f64,
}

impl Sim {
    /// A Go2 standing at the start of the course.
    pub fn new(options: &Options) -> Result<Self, LocomotionError> {
        let go2 = Arc::new(Quadruped::go2()?);
        let level = options.level.unwrap_or(options.course.levels()[1]);
        let terrain = course::terrain(options.course, level, options.seed);
        let config = TerrainSimConfig {
            step_time_s: DT_S,
            position_gain_nm_rad: GAINS[0],
            velocity_gain_nm_s_rad: GAINS[1],
            friction_coefficient: options.friction,
            ..TerrainSimConfig::default()
        };
        let mut plant = QuadrupedTerrainSim::new(go2.clone(), terrain, config)?;
        plant.set_body_spheres(collision_spheres(&go2)?)?;
        plant.reset_standing(course::START_X_M, 0.0, 0.0)?;
        let links = go2.model().kinematic();
        let index = |name: String| {
            links
                .link_entity_by_name(&name)
                .and_then(|entity| links.link_index(entity))
                .ok_or(LocomotionError::MissingLink(name))
        };
        let mut drawn = vec![index("base".to_owned())?];
        for leg in LEGS {
            for part in ["hip", "thigh", "calf", "foot"] {
                drawn.push(index(format!("{leg}_{part}"))?);
            }
        }
        Ok(Self {
            go2,
            plant,
            trot: TrotController::new(TrotParams::default()),
            drawn,
            time_s: 0.0,
            settle_until_s: SETTLE_S,
            phase: Phase::Up,
            stepping: false,
            wanted: [0.0; 3],
            command: [0.0; 3],
            measured: [0.0; 3],
            walk: None,
            finished_s: None,
            falls: 0,
            push: None,
            impulses: [Vec3::ZERO; 4],
            down: [true; 4],
            since_frame_s: 0.0,
            torque_share: 0.0,
        })
    }

    /// Asks the gait for forward and sideways (left) speed in m/s and turning (left) in rad/s, and
    /// ends a walk over the course. All zero makes it stand.
    pub fn drive(&mut self, command: [f64; 3]) {
        self.walk = None;
        self.wanted = clamp_command(command);
    }

    /// Walks from here to the finish line at `speed` m/s, steering back to the course's middle.
    pub fn walk_course(&mut self, speed: f64) {
        let [speed, ..] = clamp_command([speed, 0.0, 0.0]);
        self.walk = Some((speed, self.time_s));
        self.finished_s = None;
    }

    /// Pushes the body for 0.1 s with `impulse_n_s` along its own forward and left directions.
    pub fn push(&mut self, impulse_n_s: [f64; 2]) {
        let force = Vec3::new(impulse_n_s[0], impulse_n_s[1], 0.0) / PUSH_S;
        if force.is_finite() {
            self.push = Some((force, self.time_s + PUSH_S));
        }
    }

    /// Sets the friction with the ground.
    pub fn set_friction(&mut self, friction: f64) -> Result<(), LocomotionError> {
        self.plant.set_friction_coefficient(friction)
    }

    /// Changes the gait: the stride's period in seconds and how high the feet lift, in metres.
    pub fn set_gait(&mut self, period_s: f64, lift_m: f64) {
        if period_s.is_finite() && lift_m.is_finite() {
            self.trot = TrotController::new(TrotParams {
                period_s: period_s.clamp(0.24, 0.6),
                swing_height_m: lift_m.clamp(0.02, 0.15),
                ..TrotParams::default()
            });
        }
    }

    /// Sets it on its feet where it is, facing the same way.
    pub fn stand_up(&mut self) -> Result<(), LocomotionError> {
        if self.phase == Phase::Left {
            return Ok(());
        }
        let state = self.plant.base_state();
        let at = state.position_m;
        self.plant.reset_standing(at.x, at.y, state.heading_rad())?;
        self.plant.set_pd_gains(GAINS[0], GAINS[1])?;
        self.trot.reset();
        self.phase = Phase::Up;
        self.stepping = false;
        self.walk = None;
        (self.wanted, self.command, self.measured) = ([0.0; 3], [0.0; 3], [0.0; 3]);
        self.settle_until_s = self.time_s + SETTLE_S;
        Ok(())
    }

    /// Runs for `steps` steps of [`DT_S`].
    pub fn step(&mut self, steps: usize) -> Result<(), LocomotionError> {
        for _ in 0..steps {
            if self.phase == Phase::Left {
                break;
            }
            self.step_once()?;
        }
        Ok(())
    }

    fn step_once(&mut self) -> Result<(), LocomotionError> {
        let state = self.plant.base_state();
        if let Some((speed, _)) = self.walk {
            // Aims at a point on the middle line 1.5 m ahead.
            let aim = (-state.position_m.y).atan2(1.5);
            self.wanted = clamp_command([speed, 0.0, 2.0 * wrap(aim - state.heading_rad())]);
        }
        let joints = if self.phase == Phase::Fallen {
            JointCommand::positions(self.plant.joint_positions_rad().to_vec())
        } else {
            self.gait(&state)
        };
        let push = match self.push {
            Some((force, until_s)) if self.time_s < until_s => {
                Quat::from_rotation_z(state.heading_rad()) * force
            }
            _ => {
                self.push = None;
                Vec3::ZERO
            }
        };
        let step = self.plant.step(&joints, push)?;
        self.time_s += DT_S;
        self.since_frame_s += DT_S;
        for leg in 0..4 {
            self.impulses[leg] += step.outcomes[leg].impulse_world_n_s;
            self.down[leg] = step.foot_loaded(leg);
        }
        for (torque, limit) in step.actuator_torques.iter().zip(self.go2.effort_limits()) {
            self.torque_share = self.torque_share.max(torque.abs() / limit);
        }
        self.judge()
    }

    fn gait(&mut self, state: &rne_locomotion::BaseState) -> JointCommand {
        for ((command, wanted), rate) in self.command.iter_mut().zip(self.wanted).zip(COMMAND_RATE)
        {
            *command += (wanted - *command).clamp(-rate * DT_S, rate * DT_S);
        }
        let asked = self.wanted != [0.0; 3] || self.command != [0.0; 3];
        if self.time_s < self.settle_until_s {
            self.command = [0.0; 3];
        } else if !self.stepping && asked {
            self.stepping = true;
            self.trot.reset();
        } else if self.stepping && !asked {
            // Stops when a pair of feet has just come down and it no longer moves.
            let half = (self.trot.phase() * 2.0).fract();
            let speed = self.measured[0].hypot(self.measured[1]);
            self.stepping = half > 2.0 * DT_S / self.trot.params().period_s || speed > 0.1;
        }
        if !self.stepping {
            return self.trot.stand_targets(&self.go2, state);
        }
        let [forward_m_s, lateral_m_s, yaw_rate_rad_s] = self.command;
        let command = VelocityCommand {
            forward_m_s,
            lateral_m_s,
            yaw_rate_rad_s,
        };
        self.trot.update(&self.go2, state, &command, DT_S)
    }

    /// After a step: the speed shown, and whether it fell, left or finished.
    fn judge(&mut self) -> Result<(), LocomotionError> {
        let state = self.plant.base_state();
        let level = state.level_linear_velocity_m_s();
        let now = [level.x, level.y, state.angular_velocity_rad_s.z];
        for (mean, now) in self.measured.iter_mut().zip(now) {
            *mean += (now - *mean) * DT_S / SPEED_TAU_S;
        }
        let at = state.position_m;
        let [half_x, half_y] = course::SIZE_M.map(|size| 0.5 * size - EDGE_M);
        if at.x.abs() > half_x || at.y.abs() > half_y {
            self.phase = Phase::Left;
            self.walk = None;
            return Ok(());
        }
        if self.phase == Phase::Up
            && (state.tilt_rad() > FALLEN_TILT_RAD
                || self.plant.base_clearance_m()? < FALLEN_HEIGHT_M)
        {
            self.phase = Phase::Fallen;
            self.falls += 1;
            self.walk = None;
            self.stepping = false;
            (self.wanted, self.command) = ([0.0; 3], [0.0; 3]);
            self.plant.set_pd_gains(LIMP_GAINS[0], LIMP_GAINS[1])?;
        }
        if let Some((_, from_s)) = self.walk {
            if at.x > course::FINISH_X_M {
                self.finished_s = Some(self.time_s - from_s);
                self.drive([0.0; 3]);
            }
        }
        Ok(())
    }

    /// The state for the page, averaging forces and torques since the last call.
    pub fn status(&mut self) -> Result<Status, LocomotionError> {
        let state = self.plant.base_state();
        let span_s = std::mem::take(&mut self.since_frame_s);
        let impulses = std::mem::take(&mut self.impulses);
        let feet = std::array::from_fn(|leg| Foot {
            down: self.down[leg],
            force_n: if span_s > 0.0 {
                (impulses[leg] / span_s).to_array()
            } else {
                [0.0; 3]
            },
        });
        Ok(Status {
            time_s: self.time_s,
            phase: self.phase,
            stepping: self.stepping,
            on_course: self.walk.is_some(),
            finished_s: self.finished_s,
            falls: self.falls,
            position_m: state.position_m.to_array(),
            heading_rad: state.heading_rad(),
            height_m: self.plant.base_clearance_m()?,
            tilt_rad: state.tilt_rad(),
            command: self.command,
            measured: self.measured,
            torque_share: std::mem::take(&mut self.torque_share),
            feet,
        })
    }

    /// Seven numbers per drawn link: its position in metres and its orientation as x, y, z, w, for
    /// the body and then the hip, thigh, calf and foot of each of [`LEGS`].
    pub fn poses(&self) -> Result<Vec<f32>, LocomotionError> {
        let kinematics = self
            .go2
            .model()
            .kinematic()
            .forward_kinematics(self.plant.q())?;
        let mut poses = Vec::with_capacity(self.drawn.len() * 7);
        for &link in &self.drawn {
            let pose = kinematics.transforms()[link];
            let (p, r) = (pose.translation, pose.rotation);
            poses.extend([p.x, p.y, p.z, r.x, r.y, r.z, r.w].map(|value| value as f32));
        }
        Ok(poses)
    }

    /// The robot in the simulation.
    pub fn plant(&self) -> &QuadrupedTerrainSim {
        &self.plant
    }
}

fn clamp_command(command: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| {
        if command[i].is_finite() {
            command[i].clamp(-MAX_COMMAND[i], MAX_COMMAND[i])
        } else {
            0.0
        }
    })
}

/// `angle` within half a turn of zero.
fn wrap(angle: f64) -> f64 {
    let (sin, cos) = angle.sin_cos();
    sin.atan2(cos)
}
