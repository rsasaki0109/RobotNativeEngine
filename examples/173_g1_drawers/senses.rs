//! What the robot feels of its own body: the angles of its joints and the
//! inertial sensor in its pelvis, both with the errors of real ones.

use rne_core::{DeterministicRng, SimTime};
use rne_data::ImuSample;
use rne_ecs::{Entity, World};
use rne_math::Vec3;
use rne_sensor::{
    sample_imu_stateful_with_kinematics, ImuAxisErrors, ImuKinematicState, ImuSpec, ImuState,
    SensorNoiseKey,
};

/// Noise of a joint's angle and speed, and how far off its zero is.
const ANGLE_RAD: f64 = 0.0003;
const SPEED_RAD_S: f64 = 0.02;
const ZERO_RAD: f64 = 0.002;
/// How much a new reading of a speed counts against those before.
const SMOOTH: f64 = 0.4;
/// The inertial sensor's biases when it is turned on.
const GYRO_BIAS_RAD_S: f64 = 0.005;
const ACCEL_BIAS_M_S2: f64 = 0.05;

/// The sensors of the body.
#[derive(Debug)]
pub(crate) struct Senses {
    dice: DeterministicRng,
    spec: ImuSpec,
    state: ImuState,
    kinematics: ImuKinematicState,
    samples: u64,
    zeros: Vec<f64>,
    /// Angles and speeds of the joints, as last measured.
    pub(crate) angles: Vec<f64>,
    pub(crate) speeds: Vec<f64>,
}

impl Senses {
    pub(crate) fn new(seed: u64, joints: usize) -> Self {
        let mut dice = DeterministicRng::new(seed ^ 0x5E45E);
        let mut bias = |size: f64| Vec3::from_array([0; 3].map(|_| size * normal(&mut dice)));
        // As the data sheet of a Bosch BMI088, and a little worse.
        let spec = ImuSpec {
            seed,
            gyro: ImuAxisErrors {
                random_walk: 3.5e-4,
                bias_instability: 3.0e-4,
                bias_correlation_time_s: 100.0,
                turn_on_bias: bias(GYRO_BIAS_RAD_S),
                ..ImuAxisErrors::default()
            },
            accel: ImuAxisErrors {
                random_walk: 2.5e-3,
                bias_instability: 1.0e-3,
                bias_correlation_time_s: 100.0,
                turn_on_bias: bias(ACCEL_BIAS_M_S2),
                ..ImuAxisErrors::default()
            },
            gyro_range_rad_s: 34.9,
            accel_range_m_s2: 58.8,
            ..ImuSpec::default()
        };
        let zeros = (0..joints).map(|_| ZERO_RAD * normal(&mut dice)).collect();
        Self {
            dice,
            spec,
            state: ImuState::default(),
            kinematics: ImuKinematicState::default(),
            samples: 0,
            zeros,
            angles: vec![0.0; joints],
            speeds: vec![0.0; joints],
        }
    }

    /// Reads the joints' angles and speeds.
    pub(crate) fn feel_joints(&mut self, real: impl Iterator<Item = (f64, f64)>) {
        for (k, (angle, speed)) in real.enumerate() {
            self.angles[k] = angle + self.zeros[k] + ANGLE_RAD * normal(&mut self.dice);
            let felt = speed + SPEED_RAD_S * normal(&mut self.dice);
            self.speeds[k] += SMOOTH * (felt - self.speeds[k]);
        }
    }

    /// Reads the inertial sensor, which sits in the middle of the pelvis's
    /// mass.
    pub(crate) fn feel_motion(&mut self, world: &World, pelvis: Entity, now: SimTime) -> ImuSample {
        let key = SensorNoiseKey::new(self.spec.seed, 173, 0, self.samples);
        self.samples += 1;
        sample_imu_stateful_with_kinematics(
            world,
            pelvis,
            &self.spec,
            key,
            now,
            &mut self.state,
            &mut self.kinematics,
        )
    }
}

/// A number spread like a bell of width one.
pub(crate) fn normal(dice: &mut DeterministicRng) -> f64 {
    let radius = (-2.0 * dice.uniform_f64(1.0e-12, 1.0).ln()).sqrt();
    radius * dice.uniform_f64(0.0, std::f64::consts::TAU).cos()
}
