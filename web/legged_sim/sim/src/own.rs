//! Your own gait in place of the built-in one: what it is told (the robot's sensors, never the
//! truth) and what it answers (a command for each motor, as a real Go2's low-level interface takes).

use crate::sight::Sight;
use rne_locomotion::{go2_learning::SplitMix64, BaseState, Quadruped};
use rne_math::{Quat, Vec3};
use serde::{Deserialize, Serialize};

use crate::sim::{DT_S, LEGS};

/// Physics steps a second.
pub const STEP_HZ: usize = 500;
const GRAVITY_M_S2: f64 = 9.81;
/// Noise of one sample (one standard deviation), and of the biases drawn once a run.
const GYRO_NOISE_RAD_S: f64 = 0.01;
const GYRO_BIAS_RAD_S: f64 = 0.005;
const ACCEL_NOISE_M_S2: f64 = 0.1;
const ACCEL_BIAS_M_S2: f64 = 0.05;
const JOINT_NOISE_RAD: f64 = 0.001;
const JOINT_RATE_NOISE_RAD_S: f64 = 0.05;
const FOOT_FORCE_NOISE_N: f64 = 3.0;
/// How fast the attitude filter follows the direction of gravity, per second.
const LEVELLING_PER_S: f64 = 0.4;
/// Stiffest gains taken, in N·m/rad and N·m·s/rad.
const MAX_GAINS: [f64; 2] = [500.0, 20.0];

/// One IMU sample at the body's origin, in the body's frame (x forward, y left, z up).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    /// Simulated time, in seconds.
    pub time_s: f64,
    /// Acceleration without gravity taken out: a level robot at rest reads +9.81 along z.
    pub accel_m_s2: Vec3,
    /// Angular velocity.
    pub gyro_rad_s: Vec3,
}

/// The robot's sensors, with seeded noise.
#[derive(Clone, Debug)]
pub struct Sensors {
    noise: SplitMix64,
    gyro_bias: Vec3,
    accel_bias: Vec3,
    velocity_m_s: Vec3,
    /// The IMU's own estimate of the attitude; its heading starts at zero and drifts.
    attitude: Quat,
    samples: Vec<ImuSample>,
}

impl Sensors {
    /// Sensors of a robot in `state`, with biases drawn from `seed`.
    pub fn new(seed: u64, state: &BaseState) -> Self {
        let mut noise = SplitMix64(seed ^ 0x4c45_4753_494d_0001);
        let gyro_bias = gaussian(&mut noise) * GYRO_BIAS_RAD_S;
        let accel_bias = gaussian(&mut noise) * ACCEL_BIAS_M_S2;
        Self {
            noise,
            gyro_bias,
            accel_bias,
            velocity_m_s: state.linear_velocity_m_s,
            attitude: state.tilt(),
            samples: Vec::new(),
        }
    }

    /// The robot was put into `state`: the attitude filter starts anew.
    pub fn reset(&mut self, state: &BaseState) {
        self.velocity_m_s = state.linear_velocity_m_s;
        self.attitude = state.tilt();
        self.samples.clear();
    }

    /// Samples the IMU after a physics step that ended in `state` at `time_s`.
    pub fn sample(&mut self, state: &BaseState, time_s: f64) {
        let acceleration = (state.linear_velocity_m_s - self.velocity_m_s) / DT_S;
        self.velocity_m_s = state.linear_velocity_m_s;
        let to_body = state.rotation.conjugate();
        let accel_m_s2 = to_body * (acceleration + Vec3::new(0.0, 0.0, GRAVITY_M_S2))
            + self.accel_bias
            + gaussian(&mut self.noise) * ACCEL_NOISE_M_S2;
        let gyro_rad_s = to_body * state.angular_velocity_rad_s
            + self.gyro_bias
            + gaussian(&mut self.noise) * GYRO_NOISE_RAD_S;
        // A complementary filter: the gyro, pulled towards the measured direction of gravity
        // where the acceleration is near enough to it.
        let up = self.attitude.conjugate() * Vec3::Z;
        let length = accel_m_s2.length();
        let trust = (1.0 - (length / GRAVITY_M_S2 - 1.0).abs() / 0.5).max(0.0);
        let correction = if trust > 0.0 {
            (accel_m_s2 / length).cross(up) * (LEVELLING_PER_S * trust)
        } else {
            Vec3::ZERO
        };
        let turn = Quat::from_scaled_axis((gyro_rad_s + correction) * DT_S);
        self.attitude = (self.attitude * turn).normalize();
        self.samples.push(ImuSample {
            time_s,
            accel_m_s2,
            gyro_rad_s,
        });
    }

    /// The IMU samples since the last call.
    pub fn take_samples(&mut self) -> Vec<ImuSample> {
        std::mem::take(&mut self.samples)
    }

    /// The IMU's attitude estimate: x, y, z, w, from the body's frame to a level one.
    pub fn attitude(&self) -> [f64; 4] {
        let Quat { x, y, z, w } = self.attitude;
        [x, y, z, w]
    }

    /// `values` with noise of standard deviation `sigma`.
    fn noisy(&mut self, values: [f64; 12], sigma: f64) -> [f64; 12] {
        values.map(|value| value + self.noise.normal() * sigma)
    }
}

fn gaussian(noise: &mut SplitMix64) -> Vec3 {
    Vec3::new(noise.normal(), noise.normal(), noise.normal())
}

/// One of a frame's arrays, as numpy names them.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Array {
    /// Its name.
    pub name: &'static str,
    /// Its type.
    pub dtype: &'static str,
    /// Its shape, row by row.
    pub shape: Vec<usize>,
}

/// The ground around the feet as the LiDAR has seen it, for your gait: heights at the points of a
/// grid that goes and turns with the body but stays level.
pub struct GroundGrid {
    /// Seconds between two of them, at least.
    pub period_s: f64,
    /// Between neighbouring points, in metres.
    pub cell_m: f64,
    /// How many points ahead and to the left.
    pub shape: [usize; 2],
}

/// The one that is sent.
pub const GROUND: GroundGrid = GroundGrid {
    period_s: 0.05,
    cell_m: 0.04,
    shape: [31, 17],
};

impl GroundGrid {
    /// Where its first point is, ahead and to the left of the body, in metres: the body is in the middle.
    pub fn first_m(&self) -> [f64; 2] {
        self.shape.map(|n| -0.5 * (n - 1) as f64 * self.cell_m)
    }

    /// What `sight` has seen there, above the body, as the bytes of an array; NaN where nothing.
    pub fn look(&self, sight: &Sight) -> (Array, Vec<u8>) {
        let [x, y] = self.first_m();
        let at = |i: usize, j: usize| {
            let (i, j) = (i as f64 * self.cell_m, j as f64 * self.cell_m);
            sight.height_m(x + i, y + j).map_or(f32::NAN, |z| z as f32)
        };
        let [rows, columns] = self.shape;
        let bytes = (0..rows)
            .flat_map(|i| (0..columns).flat_map(move |j| at(i, j).to_le_bytes()))
            .collect();
        let array = Array {
            name: "ground",
            dtype: "<f4",
            shape: self.shape.to_vec(),
        };
        (array, bytes)
    }
}

/// What the gait is told each time it is asked, besides the IMU samples. Joints are in the order
/// of [`about`]'s `joints`, feet in that of [`LEGS`].
#[derive(Clone, Debug, Serialize)]
pub struct Frame {
    /// Speed asked for: forward and left in m/s, turning left in rad/s.
    pub command: [f64; 3],
    /// How often the robot got up or was set back on its feet; when it grows, start the gait anew.
    pub resets: u32,
    /// It lies on the ground, and is to get up: only for a gait that does so.
    pub getting_up: bool,
    /// Joint angles, in radians.
    pub q: [f64; 12],
    /// Joint rates, in rad/s.
    pub dq: [f64; 12],
    /// Motor torques over the last step, in N·m.
    pub tau: [f64; 12],
    /// How hard the ground presses on each foot, in N.
    pub foot_force: [f64; 4],
    /// [`Sensors::attitude`].
    pub attitude: [f64; 4],
    /// The arrays that come with it: [`GROUND`]'s `ground`, when it is time for it.
    pub arrays: Vec<Array>,
}

impl Frame {
    /// The frame from true joint states and foot forces.
    pub fn new(
        sensors: &mut Sensors,
        command: [f64; 3],
        resets: u32,
        [q, dq, tau]: [[f64; 12]; 3],
        foot_force: [f64; 4],
    ) -> Self {
        Self {
            command,
            resets,
            getting_up: false,
            q: sensors.noisy(q, JOINT_NOISE_RAD),
            dq: sensors.noisy(dq, JOINT_RATE_NOISE_RAD_S),
            tau,
            foot_force: foot_force
                .map(|force| (force + sensors.noise.normal() * FOOT_FORCE_NOISE_N).max(0.0)),
            attitude: sensors.attitude(),
            arrays: Vec::new(),
        }
    }
}

/// One number for every joint, or one for each.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum PerJoint {
    /// The same for all.
    All(f64),
    /// In the order of [`about`]'s `joints`.
    Each([f64; 12]),
}

impl PerJoint {
    fn values(self) -> [f64; 12] {
        match self {
            Self::All(value) => [value; 12],
            Self::Each(values) => values,
        }
    }
}

/// The gait's answer. Each motor gives `kp (q - angle) + kd (dq - rate) + tau`, within its limit,
/// until the next answer; the first two terms are evaluated at every physics step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default)]
pub struct Reply {
    /// Joint angles to go to, in radians. Without them the built-in program stands.
    pub q: Option<[f64; 12]>,
    /// Joint rates to go to, in rad/s; zero if absent.
    pub dq: Option<PerJoint>,
    /// Stiffness, in N·m/rad.
    pub kp: Option<PerJoint>,
    /// Damping, in N·m·s/rad.
    pub kd: Option<PerJoint>,
    /// Torque on top, in N·m; zero if absent.
    pub tau: Option<PerJoint>,
    /// The gait's own estimate of its forward and left speed in m/s, to compare with the truth.
    pub velocity: Option<[f64; 2]>,
}

/// [`Reply`] checked and complete.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorCommand {
    /// Angles, in radians.
    pub q: [f64; 12],
    /// Rates, in rad/s.
    pub dq: [f64; 12],
    /// Stiffnesses, in N·m/rad.
    pub kp: [f64; 12],
    /// Dampings, in N·m·s/rad.
    pub kd: [f64; 12],
    /// Torques on top, in N·m.
    pub tau: [f64; 12],
}

impl Reply {
    /// The command, `None` without joint angles, or what is wrong with it.
    pub fn motors(&self) -> Result<Option<MotorCommand>, String> {
        let Some(q) = self.q else {
            return Ok(None);
        };
        let zero = PerJoint::All(0.0);
        let command = MotorCommand {
            q,
            dq: self.dq.unwrap_or(zero).values(),
            kp: self.kp.ok_or("an answer with q needs kp")?.values(),
            kd: self.kd.ok_or("an answer with q needs kd")?.values(),
            tau: self.tau.unwrap_or(zero).values(),
        };
        for (name, gains, most) in [
            ("kp", command.kp, MAX_GAINS[0]),
            ("kd", command.kd, MAX_GAINS[1]),
        ] {
            if !gains.iter().all(|gain| (0.0..=most).contains(gain)) {
                return Err(format!("{name} is not between 0 and {most}"));
            }
        }
        let finite = |values: [f64; 12]| values.iter().all(|value| value.is_finite());
        if !(finite(command.q) && finite(command.dq) && finite(command.tau)) {
            return Err("the answer has a number that is not finite".to_owned());
        }
        Ok(Some(command))
    }
}

/// What the gait is told once, as JSON: the joints' order and limits, the legs' geometry, the
/// mass, the pose it starts in, the sensors' noise and the rates it may choose.
pub fn about(go2: &Quadruped) -> serde_json::Value {
    let joints: Vec<String> = LEGS
        .iter()
        .flat_map(|leg| ["hip", "thigh", "calf"].map(|part| format!("{leg}_{part}")))
        .collect();
    let per_joint = |values: &[f64]| {
        let ordered = go2.legs().iter().flat_map(|leg| leg.joints);
        ordered.map(|joint| values[joint]).collect::<Vec<_>>()
    };
    let legs: Vec<_> = go2
        .legs()
        .iter()
        .zip(LEGS)
        .map(|(leg, name)| {
            serde_json::json!({
                "name": name,
                "hip": leg.hip_offset_m.to_array(),
                "thigh_offset_y": leg.thigh_offset_y_m,
                "thigh": leg.thigh_length_m,
                "calf": leg.calf_length_m,
                "stand_foot": leg.stand_foot_m.to_array(),
            })
        })
        .collect();
    serde_json::json!({
        "sim": "legged_sim",
        "robot": {
            "name": "Unitree Go2",
            "mass_kg": go2.mass_kg(),
            "center_of_mass": go2.stand_com_m().to_array(),
            "foot_radius_m": go2.foot_radius_m(),
            "joints": joints,
            "legs": legs,
            "stand_q": per_joint(go2.stand_pose_rad()),
            "torque_limit_nm": per_joint(go2.effort_limits()),
            "max_gains": MAX_GAINS,
        },
        "imu": {
            "rate_hz": STEP_HZ,
            "acceleration_unit": "m/s^2",
            "gyro_noise_rad_s": GYRO_NOISE_RAD_S,
            "gyro_bias_rad_s": GYRO_BIAS_RAD_S,
            "accel_noise_m_s2": ACCEL_NOISE_M_S2,
            "accel_bias_m_s2": ACCEL_BIAS_M_S2,
        },
        "lidar": crate::lidar::about(),
        "ground": {
            "period_s": GROUND.period_s,
            "cell_m": GROUND.cell_m,
            "shape": GROUND.shape,
            "first": GROUND.first_m(),
        },
        "navigation": crate::own_nav::about(),
        "joint_noise_rad": JOINT_NOISE_RAD,
        "joint_rate_noise_rad_s": JOINT_RATE_NOISE_RAD_S,
        "foot_force_noise_n": FOOT_FORCE_NOISE_N,
        "default_rate_hz": 100,
        "rates_hz": [50, 100, 125, 250, 500],
    })
}
