//! Model-based trot for the Unitree Go2 with feet (`unitree_go2_jump`), on joint torques.
//!
//! This is the controller of example 126, as Pinocchio-based quadruped stacks run it:
//!
//! * **Kinematics.** Each leg's joint origins and axes come from the simulated link
//!   frames; the foot's linear Jacobian column for a revolute joint is
//!   `axis x (foot - joint)`.
//! * **Stance.** Each planted foot takes its share of the weight plus a virtual
//!   spring-damper on its own hip height, which levels pitch and roll leg by leg, and
//!   horizontal force toward the commanded velocity and yaw rate; joints apply
//!   `tau = -J^T f`.
//! * **Swing.** The foot lands where the Raibert heuristic says, along a lifted arc
//!   tracked by Cartesian PD, `tau = J^T (Kp e - Kd v)`.
//!
//! Torques are clamped to the URDF effort limits (23.7 N·m hip and thigh, 45.43 N·m
//! calf), joint speeds to the URDF's 30.1 rad/s (hip and thigh) and 15.7 rad/s (calf).
//! The controller runs at
//! [`UNITREE_GO2_MODEL_TROT_CONTROL_HZ`]; [`UnitreeGo2ModelTrot::stand_up`] sets the
//! scene's step to match.

use super::{unitree_go2_trot_targets, UnitreeGo2GaitCommand, UrdfJointTorqueTarget, UrdfSceneSim};
use rne_core::SimDuration;
use rne_math::{Hertz, Vec3};

/// Control rate of the model-based trot, in hertz.
pub const UNITREE_GO2_MODEL_TROT_CONTROL_HZ: f64 = 500.0;

const GRAVITY_M_S2: f64 = 9.81;
/// Declared total mass of the Go2 (`unitree_go2_jump`, 16.087 kg).
const MASS_KG: f64 = 16.1;
/// URDF effort limits: hip, thigh, calf.
const EFFORT_NM: [f64; 3] = [23.7, 23.7, 45.43];
/// URDF speed limits: hip, thigh, calf.
const MAX_JOINT_SPEED_RAD_S: [f64; 3] = [30.1, 30.1, 15.7];
const LEGS: [[&str; 4]; 4] = [
    ["FL_hip", "FL_thigh", "FL_calf", "FL_foot"],
    ["FR_hip", "FR_thigh", "FR_calf", "FR_foot"],
    ["RL_hip", "RL_thigh", "RL_calf", "RL_foot"],
    ["RR_hip", "RR_thigh", "RR_calf", "RR_foot"],
];
/// Trot: diagonal pairs in phase.
const PHASE_OFFSETS: [f64; 4] = [0.0, 0.5, 0.5, 0.0];
const GAIT_PERIOD_S: f64 = 0.4;
const DUTY: f64 = 0.5;
const STANCE_HEIGHT_M: f64 = 0.30;
const STEP_HEIGHT_M: f64 = 0.06;
/// Foot sphere centre height when resting on the floor.
const FOOT_GROUND_Y_M: f64 = 0.022;
const HEIGHT_STIFFNESS_N_PER_M: f64 = 600.0;
const HEIGHT_DAMPING_N_S_PER_M: f64 = 40.0;
const VELOCITY_GAIN_N_S_PER_M: f64 = 300.0;
const YAW_RATE_GAIN_N_S: f64 = 30.0;
const SWING_STIFFNESS_N_PER_M: f64 = 400.0;
const SWING_DAMPING_N_S_PER_M: f64 = 12.0;
const RAIBERT_GAIN_S: f64 = 0.1;
/// Trunk levelling (see [`UnitreeGo2ModelTrot::with_level_trunk`]).
const PITCH_TRIM_GAIN_N_PER_RAD_S: f64 = 40.0;
const MAX_PITCH_TRIM_N: f64 = 40.0;
/// Standing: horizontal spring holding the base where standing began, and the
/// heading loop's gain.
const STAND_POSITION_GAIN_N_PER_M: f64 = 1000.0;
const STAND_HEADING_GAIN_PER_S: f64 = 2.0;
/// A foot this far above its resting height is still swinging.
const FOOT_DOWN_TOLERANCE_M: f64 = 0.015;

/// Walking command for [`UnitreeGo2ModelTrot`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UnitreeGo2TrotCommand {
    /// Signed speed along the body's current facing, in m/s. Negative walks backward.
    pub forward_speed_m_s: f64,
    /// Yaw rate about the world up axis, in rad/s; positive turns left.
    pub yaw_rate_rad_s: f64,
}

/// State of the model-based Go2 trot.
#[derive(Clone, Debug)]
pub struct UnitreeGo2ModelTrot {
    mass_kg: f64,
    step: u64,
    liftoff: [Vec3; 4],
    in_stance: [bool; 4],
    previous_yaw_rad: f64,
    heading_rad: f64,
    /// Base position and heading held while standing.
    stand_anchor: Option<(Vec3, f64)>,
    /// The step the current walk started on, for its command ease-in.
    walk_start_step: Option<u64>,
    /// Seconds over which a walk eases its command in from standing; zero
    /// walks at the full command from the first step.
    command_ease_in_s: f64,
    level_trunk: bool,
    /// Lift moved from each rear stance foot to each front one, in newtons.
    pitch_trim_n: f64,
}

/// One leg's kinematic state, read from the simulated link frames.
struct Leg {
    joints: [&'static str; 3],
    origins: [Vec3; 3],
    axes: [Vec3; 3],
    foot: Vec3,
    joint_rates: [f64; 3],
}

impl Leg {
    fn read(sim: &UrdfSceneSim, names: [&'static str; 4]) -> Self {
        // URDF joint axes: hip abduction about x, thigh and calf about y.
        let local_axes = [Vec3::X, Vec3::Y, Vec3::Y];
        let mut origins = [Vec3::ZERO; 3];
        let mut axes = [Vec3::ZERO; 3];
        let mut joint_rates = [0.0; 3];
        for i in 0..3 {
            let pose = sim.named_transform(names[i]).expect("leg link pose");
            origins[i] = pose.translation;
            axes[i] = (pose.rotation * local_axes[i]).normalize();
            joint_rates[i] = sim.named_joint_velocity(names[i]).expect("joint rate");
        }
        let foot = sim
            .named_transform(names[3])
            .expect("foot pose")
            .translation;
        Self {
            joints: [names[0], names[1], names[2]],
            origins,
            axes,
            foot,
            joint_rates,
        }
    }

    /// Linear Jacobian columns of the foot point.
    fn jacobian(&self) -> [Vec3; 3] {
        std::array::from_fn(|i| self.axes[i].cross(self.foot - self.origins[i]))
    }

    /// Foot velocity relative to the base, `J qdot`.
    fn foot_velocity_rel(&self) -> Vec3 {
        let jacobian = self.jacobian();
        (0..3).fold(Vec3::ZERO, |sum, i| sum + jacobian[i] * self.joint_rates[i])
    }

    /// Joint torques that make the foot exert force `f`: `J^T f`, clamped.
    fn torques_for(&self, f: Vec3) -> [f64; 3] {
        let jacobian = self.jacobian();
        std::array::from_fn(|i| jacobian[i].dot(f).clamp(-EFFORT_NM[i], EFFORT_NM[i]))
    }
}

impl UnitreeGo2ModelTrot {
    /// Stands the Go2 up on position servos at the scene's own rate, then switches the
    /// scene to [`UNITREE_GO2_MODEL_TROT_CONTROL_HZ`] for torque control.
    pub fn stand_up(sim: &mut UrdfSceneSim) -> Self {
        sim.configure_position_motors(180.0, 18.0, EFFORT_NM[0]);
        let stand = unitree_go2_trot_targets(
            0,
            UnitreeGo2GaitCommand {
                stride_rad: 0.0,
                foot_lift_rad: 0.0,
                ..UnitreeGo2GaitCommand::default()
            },
        );
        for _ in 0..240 {
            sim.step_joint_position_targets(&stand);
        }
        sim.set_fixed_delta(SimDuration::from_hertz(Hertz::new(
            UNITREE_GO2_MODEL_TROT_CONTROL_HZ,
        )));
        let previous_yaw_rad = sim.observe().base_relative_yaw_rad;
        Self {
            mass_kg: MASS_KG,
            step: 0,
            liftoff: [Vec3::ZERO; 4],
            in_stance: [true; 4],
            previous_yaw_rad,
            heading_rad: 0.0,
            stand_anchor: None,
            walk_start_step: None,
            command_ease_in_s: 0.0,
            level_trunk: false,
            pitch_trim_n: 0.0,
        }
    }

    /// Uses `mass_kg` for the stance legs' weight share instead of the bare Go2's
    /// declared 16.1 kg, for a Go2 carrying a payload such as an arm.
    pub fn with_total_mass_kg(mut self, mass_kg: f64) -> Self {
        if mass_kg.is_finite() && mass_kg > 0.0 {
            self.mass_kg = mass_kg;
        }
        self
    }

    /// Eases each walk's forward and yaw-rate command in linearly over
    /// `seconds` from standing (after [`Self::stand_up`] or [`Self::stand`]),
    /// so its first steps are short. On the 16.087 kg `unitree_go2_jump` a
    /// full-speed first step can tip the Go2 into a stumble that drops its body
    /// below 0.11 m; one second avoids it. Off (zero) by default; a negative
    /// or non-finite value leaves it unchanged.
    pub fn with_command_ease_in_s(mut self, seconds: f64) -> Self {
        if seconds.is_finite() && seconds >= 0.0 {
            self.command_ease_in_s = seconds;
        }
        self
    }

    /// Keeps the trunk level while trotting. The hip-height springs alone leave the
    /// Go2 about 6 degrees nose-down; with this set, the trunk's pitch is integrated
    /// into a lift added to the front feet and taken from the rear ones. It settles
    /// over about eight seconds; a faster trim makes the trunk rock. Off by default.
    pub fn with_level_trunk(mut self) -> Self {
        self.level_trunk = true;
        self
    }

    /// Controller steps taken since [`Self::stand_up`].
    pub fn steps(&self) -> u64 {
        self.step
    }

    /// Time since [`Self::stand_up`], in seconds.
    pub fn time_s(&self) -> f64 {
        self.step as f64 / UNITREE_GO2_MODEL_TROT_CONTROL_HZ
    }

    /// Unwrapped heading change since [`Self::stand_up`], in radians; positive is left.
    pub fn heading_rad(&self) -> f64 {
        self.heading_rad
    }

    /// Stands on all four feet, holding the base where standing began, and steps
    /// the scene once.
    ///
    /// Use it while the arm works: a trot keeps stepping, and reaction forces from
    /// the arm push a stepping body around. Each planted foot takes its share of
    /// the weight and the hip-height spring of the trot, plus horizontal force from
    /// a 1000 N/m spring toward the held position and the trot's velocity damping,
    /// and yaw torque toward the held heading. A foot still in the air when
    /// standing begins is lowered under its hip first. The next [`Self::step`]
    /// resumes the trot.
    pub fn stand(&mut self, sim: &mut UrdfSceneSim) {
        self.walk_start_step = None;
        let observed = sim.observe();
        let base = sim.named_transform("base").expect("base pose");
        let facing = base.rotation * Vec3::X;
        let yaw = (-facing.z).atan2(facing.x);
        let body_center = Vec3::new(observed.base_x_m, 0.0, observed.base_z_m);
        let (anchor, anchor_yaw) = *self.stand_anchor.get_or_insert((body_center, yaw));
        let body_velocity = Vec3::new(
            observed.base_linear_velocity_x_m_s,
            observed.base_linear_velocity_y_m_s,
            observed.base_linear_velocity_z_m_s,
        );
        let flat_velocity = Vec3::new(body_velocity.x, 0.0, body_velocity.z);
        let yaw_rate = observed.base_angular_velocity_y_rad_s;
        let mut heading_error = anchor_yaw - yaw;
        while heading_error > std::f64::consts::PI {
            heading_error -= std::f64::consts::TAU;
        }
        while heading_error < -std::f64::consts::PI {
            heading_error += std::f64::consts::TAU;
        }
        let yaw_rate_cmd = STAND_HEADING_GAIN_PER_S * heading_error;

        let legs: Vec<Leg> = LEGS.iter().map(|names| Leg::read(sim, *names)).collect();
        let planted: [bool; 4] = std::array::from_fn(|index| {
            self.in_stance[index] || legs[index].foot.y < FOOT_GROUND_Y_M + FOOT_DOWN_TOLERANCE_M
        });
        let stance_count = planted.iter().filter(|p| **p).count().max(1) as f64;
        let mut torques: Vec<UrdfJointTorqueTarget<'_>> = Vec::with_capacity(12);
        for (index, leg) in legs.iter().enumerate() {
            let hip = leg.origins[1];
            let force = if planted[index] {
                self.in_stance[index] = true;
                let hip_height = hip.y - leg.foot.y;
                let hip_rise_rate = -leg.foot_velocity_rel().y;
                let lift = self.mass_kg * GRAVITY_M_S2 / stance_count
                    + HEIGHT_STIFFNESS_N_PER_M * (STANCE_HEIGHT_M - hip_height)
                    - HEIGHT_DAMPING_N_S_PER_M * hip_rise_rate;
                let lever = Vec3::new(leg.foot.x, 0.0, leg.foot.z) - body_center;
                let tangent = Vec3::Y.cross(lever).normalize_or_zero();
                let push = ((anchor - body_center) * STAND_POSITION_GAIN_N_PER_M
                    - flat_velocity * VELOCITY_GAIN_N_S_PER_M)
                    / stance_count
                    + tangent * (YAW_RATE_GAIN_N_S * (yaw_rate_cmd - yaw_rate));
                -Vec3::new(push.x, lift.max(0.0), push.z)
            } else {
                // Lower a swinging foot under its hip.
                let target = Vec3::new(hip.x, FOOT_GROUND_Y_M, hip.z);
                let foot_velocity = leg.foot_velocity_rel() + body_velocity;
                (target - leg.foot) * SWING_STIFFNESS_N_PER_M
                    - foot_velocity * SWING_DAMPING_N_S_PER_M
            };
            let tau = leg.torques_for(force);
            for ((joint, torque), most) in leg.joints.iter().zip(tau).zip(MAX_JOINT_SPEED_RAD_S) {
                torques.push(UrdfJointTorqueTarget {
                    link_name: joint,
                    torque_nm: torque,
                    max_velocity_rad_s: most,
                });
            }
        }
        sim.step_joint_torques(&torques);
        self.track_heading(sim);
    }

    fn track_heading(&mut self, sim: &UrdfSceneSim) {
        let after = sim.observe();
        let mut delta = after.base_relative_yaw_rad - self.previous_yaw_rad;
        while delta > std::f64::consts::PI {
            delta -= std::f64::consts::TAU;
        }
        while delta < -std::f64::consts::PI {
            delta += std::f64::consts::TAU;
        }
        self.heading_rad += delta;
        self.previous_yaw_rad = after.base_relative_yaw_rad;
        self.step += 1;
    }

    /// Computes leg torques for `command`, steps the scene once, and tracks heading.
    pub fn step(&mut self, sim: &mut UrdfSceneSim, command: UnitreeGo2TrotCommand) {
        self.stand_anchor = None;
        let t_s = self.time_s();
        // From standing, the walk eases its command in over
        // `command_ease_in_s`, so the first steps are short.
        let walk_start = *self.walk_start_step.get_or_insert(self.step);
        let ease = if self.command_ease_in_s > 0.0 {
            ((self.step - walk_start) as f64
                / (self.command_ease_in_s * UNITREE_GO2_MODEL_TROT_CONTROL_HZ))
                .min(1.0)
        } else {
            1.0
        };
        let observed = sim.observe();
        let base = sim.named_transform("base").expect("base pose");
        let facing = base.rotation * Vec3::X;
        let flat_facing = Vec3::new(facing.x, 0.0, facing.z).normalize_or_zero();
        let body_velocity = Vec3::new(
            observed.base_linear_velocity_x_m_s,
            observed.base_linear_velocity_y_m_s,
            observed.base_linear_velocity_z_m_s,
        );
        let flat_velocity = Vec3::new(body_velocity.x, 0.0, body_velocity.z);
        let body_center = Vec3::new(observed.base_x_m, 0.0, observed.base_z_m);
        let yaw_rate = observed.base_angular_velocity_y_rad_s;
        let yaw_rate_cmd = command.yaw_rate_rad_s * ease;
        let velocity_cmd = flat_facing * (command.forward_speed_m_s * ease);

        let phases: [f64; 4] =
            std::array::from_fn(|i| (t_s / GAIT_PERIOD_S + PHASE_OFFSETS[i]) % 1.0);
        let stance_count = phases.iter().filter(|p| **p < DUTY).count().max(1) as f64;
        let stance_s = GAIT_PERIOD_S * DUTY;
        let mut torques: Vec<UrdfJointTorqueTarget<'_>> = Vec::with_capacity(12);
        let legs = LEGS.map(|names| Leg::read(sim, names));
        if self.level_trunk {
            self.pitch_trim_n = (self.pitch_trim_n
                - facing.y.asin() * PITCH_TRIM_GAIN_N_PER_RAD_S
                    / UNITREE_GO2_MODEL_TROT_CONTROL_HZ)
                .clamp(-MAX_PITCH_TRIM_N, MAX_PITCH_TRIM_N);
        }
        for (index, leg) in legs.iter().enumerate() {
            let hip = leg.origins[1];
            let force = if phases[index] < DUTY {
                self.in_stance[index] = true;
                // Ground reaction wanted at this foot.
                let hip_height = hip.y - leg.foot.y;
                let hip_rise_rate = -leg.foot_velocity_rel().y;
                let lift = self.mass_kg * GRAVITY_M_S2 / stance_count
                    + if index < 2 {
                        self.pitch_trim_n
                    } else {
                        -self.pitch_trim_n
                    }
                    + HEIGHT_STIFFNESS_N_PER_M * (STANCE_HEIGHT_M - hip_height)
                    - HEIGHT_DAMPING_N_S_PER_M * hip_rise_rate;
                let velocity_error = velocity_cmd - flat_velocity;
                let lever = Vec3::new(leg.foot.x, 0.0, leg.foot.z) - body_center;
                let tangent = Vec3::Y.cross(lever).normalize_or_zero();
                let push = velocity_error * (VELOCITY_GAIN_N_S_PER_M / stance_count)
                    + tangent * (YAW_RATE_GAIN_N_S * (yaw_rate_cmd - yaw_rate));
                // The foot pushes the ground the other way: tau = -J^T f.
                -Vec3::new(push.x, lift.max(0.0), push.z)
            } else {
                if self.in_stance[index] {
                    self.liftoff[index] = leg.foot;
                    self.in_stance[index] = false;
                }
                let swing = ((phases[index] - DUTY) / (1.0 - DUTY)).clamp(0.0, 1.0);
                let hip_ground = Vec3::new(hip.x, 0.0, hip.z);
                let from_center = hip_ground - body_center;
                let touchdown = hip_ground
                    + flat_velocity * (stance_s * 0.5)
                    + (flat_velocity - velocity_cmd) * RAIBERT_GAIN_S
                    + Vec3::Y.cross(from_center) * (yaw_rate_cmd * stance_s * 0.5);
                let blend = 0.5 - 0.5 * (std::f64::consts::PI * swing).cos();
                let liftoff = self.liftoff[index];
                let target = Vec3::new(
                    liftoff.x + (touchdown.x - liftoff.x) * blend,
                    FOOT_GROUND_Y_M + STEP_HEIGHT_M * (std::f64::consts::PI * swing).sin(),
                    liftoff.z + (touchdown.z - liftoff.z) * blend,
                );
                let foot_velocity = leg.foot_velocity_rel() + body_velocity;
                (target - leg.foot) * SWING_STIFFNESS_N_PER_M
                    - foot_velocity * SWING_DAMPING_N_S_PER_M
            };
            let tau = leg.torques_for(force);
            for ((joint, torque), most) in leg.joints.iter().zip(tau).zip(MAX_JOINT_SPEED_RAD_S) {
                torques.push(UrdfJointTorqueTarget {
                    link_name: joint,
                    torque_nm: torque,
                    max_velocity_rad_s: most,
                });
            }
        }
        sim.step_joint_torques(&torques);
        self.track_heading(sim);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn level_trunk_takes_out_the_nose_down_lean() {
        let path = crate::asset_path::bundled_asset_path(
            std::path::Path::new("scenes").join("unitree_go2_jump.rne.scene.toml"),
        );
        // Mean trunk pitch over the last two of ten seconds, in degrees.
        let lean_deg = |level: bool| {
            let mut sim = UrdfSceneSim::from_scene_path(&path).expect("spawn the Go2");
            let mut trot = UnitreeGo2ModelTrot::stand_up(&mut sim).with_command_ease_in_s(1.0);
            if level {
                trot = trot.with_level_trunk();
            }
            let command = UnitreeGo2TrotCommand {
                forward_speed_m_s: 0.5,
                yaw_rate_rad_s: 0.0,
            };
            let mut sum = 0.0;
            for step in 0..5000 {
                trot.step(&mut sim, command);
                if step >= 4000 {
                    let nose = sim.named_transform("base").expect("base").rotation * Vec3::X;
                    sum += nose.y.asin().to_degrees();
                }
            }
            sum / 1000.0
        };
        // Measured: -5.6 and -0.4 degrees.
        assert!(lean_deg(false) < -4.0);
        assert!(lean_deg(true).abs() < 1.5);
    }

    #[test]
    fn trots_backward_for_ten_seconds() {
        let path = crate::asset_path::bundled_asset_path(
            std::path::Path::new("scenes").join("unitree_go2_jump.rne.scene.toml"),
        );
        let mut sim = UrdfSceneSim::from_scene_path(&path).expect("spawn the Go2");
        let mut trot = UnitreeGo2ModelTrot::stand_up(&mut sim);
        let start = sim.observe();
        let initial_heading_rad = trot.heading_rad();
        let command = UnitreeGo2TrotCommand {
            forward_speed_m_s: -0.1,
            yaw_rate_rad_s: 0.0,
        };
        for _ in 0..(10.0 * UNITREE_GO2_MODEL_TROT_CONTROL_HZ) as usize {
            trot.step(&mut sim, command);
            assert!(
                sim.observe().base_y_m >= 0.15,
                "fell at {:.3} s",
                trot.time_s()
            );
            assert!((trot.heading_rad() - initial_heading_rad).abs() < 0.2);
        }
        let end = sim.observe();
        assert!(end.base_x_m < start.base_x_m - 0.5, "{start:?} -> {end:?}");
    }

    /// Issue #346: importing the Go2 left its feet and head as loose bodies at
    /// the spawn point while the robot walked off on its calves, and the "foot"
    /// contacts read those loose bodies.
    #[test]
    fn the_dynamic_go2_takes_its_feet_and_head_along() {
        let path = super::super::unitree_go2_dynamic_scene_path();
        let mut sim = UrdfSceneSim::from_scene_path(&path).expect("spawn the Go2");
        let attached = [
            ("FL_calf", "FL_foot"),
            ("FR_calf", "FR_foot"),
            ("RL_calf", "RL_foot"),
            ("RR_calf", "RR_foot"),
            ("base", "Head_upper"),
            ("base", "Head_lower"),
        ];
        let position = |sim: &UrdfSceneSim, name: &str| {
            sim.named_transform(name)
                .unwrap_or_else(|| panic!("link {name}"))
                .translation
        };
        let distances = |sim: &UrdfSceneSim| {
            attached.map(|(parent, child)| (position(sim, child) - position(sim, parent)).length())
        };
        let spawned = distances(&sim);
        let mut trot = UnitreeGo2ModelTrot::stand_up(&mut sim);
        let start = position(&sim, "base");
        let command = UnitreeGo2TrotCommand {
            forward_speed_m_s: 0.3,
            yaw_rate_rad_s: 0.0,
        };
        let steps = (5.0 * UNITREE_GO2_MODEL_TROT_CONTROL_HZ) as usize;
        let mut loaded = [0_usize; 4];
        for _ in 0..steps {
            trot.step(&mut sim, command);
            for ((parent, child), (now, before)) in
                attached.iter().zip(distances(&sim).iter().zip(&spawned))
            {
                assert!(
                    (now - before).abs() < 1.0e-3,
                    "{child} came off {parent} at {:.3} s: {before:.3} m, now {now:.3} m",
                    trot.time_s()
                );
            }
            for (count, leg) in loaded.iter_mut().zip(&LEGS) {
                *count += usize::from(sim.link_contact_impulse_ns(leg[3]) > 0.0);
            }
        }
        let walked = position(&sim, "base").x - start.x;
        // Measured: 0.61 m, each foot loaded in 19 to 32 % of the steps.
        assert!(walked > 0.4, "the Go2 should walk, moved {walked:.3} m");
        // A loose foot on the floor is always loaded; a walking one also swings.
        for (count, leg) in loaded.iter().zip(&LEGS) {
            assert!(
                (steps / 10..steps * 9 / 10).contains(count),
                "{} should strike and swing: loaded {count} of {steps} steps",
                leg[3]
            );
        }
    }

    #[test]
    fn command_ease_in_shortens_the_first_steps() {
        let path = crate::asset_path::bundled_asset_path(
            std::path::Path::new("scenes").join("unitree_go2_jump.rne.scene.toml"),
        );
        let command = UnitreeGo2TrotCommand {
            forward_speed_m_s: 0.3,
            yaw_rate_rad_s: 0.0,
        };
        let walked = |ease_in_s: f64| {
            let mut sim = UrdfSceneSim::from_scene_path(&path).expect("spawn the Go2");
            let mut trot =
                UnitreeGo2ModelTrot::stand_up(&mut sim).with_command_ease_in_s(ease_in_s);
            let start = sim.observe().base_x_m;
            // A quarter of a second: the eased walk is commanded at most a
            // quarter of full speed.
            for _ in 0..125 {
                trot.step(&mut sim, command);
            }
            sim.observe().base_x_m - start
        };
        let full = walked(0.0);
        let eased = walked(1.0);
        assert!(
            eased < full,
            "easing in should walk less at first: eased {eased:.4} m, full {full:.4} m"
        );
        // A negative or non-finite duration is ignored.
        let mut sim = UrdfSceneSim::from_scene_path(&path).expect("spawn the Go2");
        let trot = UnitreeGo2ModelTrot::stand_up(&mut sim)
            .with_command_ease_in_s(1.0)
            .with_command_ease_in_s(-1.0)
            .with_command_ease_in_s(f64::NAN);
        assert_eq!(trot.command_ease_in_s, 1.0);
    }

    #[test]
    fn stand_stops_a_walking_go2_and_holds_it_in_place() {
        let path = crate::asset_path::bundled_asset_path(
            std::path::Path::new("scenes").join("unitree_go2_jump.rne.scene.toml"),
        );
        let mut sim = UrdfSceneSim::from_scene_path(&path).expect("spawn the Go2");
        let mut trot = UnitreeGo2ModelTrot::stand_up(&mut sim);
        let command = UnitreeGo2TrotCommand {
            forward_speed_m_s: 0.2,
            yaw_rate_rad_s: 0.0,
        };
        for _ in 0..500 {
            trot.step(&mut sim, command);
        }
        let walking = sim.observe();
        assert!(
            walking.base_linear_velocity_x_m_s > 0.05,
            "the Go2 should be walking: {walking:?}"
        );
        let facing = |sim: &UrdfSceneSim| {
            let facing = sim.named_transform("base").expect("base").rotation * Vec3::X;
            (-facing.z).atan2(facing.x)
        };
        let yaw = facing(&sim);
        for _ in 0..500 {
            trot.stand(&mut sim);
        }
        let standing = sim.observe();
        let drift =
            (standing.base_x_m - walking.base_x_m).hypot(standing.base_z_m - walking.base_z_m);
        // Measured: 0.017 m of drift, 0.015 m/s, 0.001 rad, 0.315 m high.
        assert!(drift < 0.05, "stand let the body drift {drift:.3} m");
        assert!(
            standing.base_linear_velocity_x_m_s.abs() < 0.03,
            "the body should have stopped: {standing:?}"
        );
        assert!(
            (facing(&sim) - yaw).abs() < 0.02,
            "stand should hold the heading"
        );
        assert!(standing.base_y_m > 0.25, "the body sagged: {standing:?}");
        // Every foot is down.
        for foot in ["FL_foot", "FR_foot", "RL_foot", "RR_foot"] {
            let height = sim.named_transform(foot).expect("foot").translation.y;
            assert!(
                height < FOOT_GROUND_Y_M + FOOT_DOWN_TOLERANCE_M,
                "{foot} is {height:.3} m up"
            );
        }
    }
}
