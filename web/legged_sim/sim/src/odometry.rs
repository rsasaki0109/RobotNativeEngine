//! Where the robot has gone since the start, from its legs and its IMU.

use crate::own::{Frame, ImuSample};
use rne_locomotion::{BaseState, Quadruped};
use rne_math::{Quat, Vec3};
use rne_nav::Pose2d;

use crate::sim::DT_S;

const GRAVITY_M_S2: f64 = 9.81;
/// Load from which a foot counts as standing, in N.
const CONTACT_N: f64 = 25.0;
/// Before it has stood for so long, in seconds, a foot may still slide from its swing, and does not tell the speed.
const LANDING_S: f64 = 0.02;
/// How fast the speed follows the standing feet, against the accelerometer's, per second.
const LEG_RATE_PER_S: f64 = 28.0;

/// How fast the lean gives way to what the speeds say of it, per second, and the gyro's bias to
/// the lean, per second squared.
const LEAN_RATE_PER_S: f64 = 1.0;
const BIAS_RATE_PER_S2: f64 = 0.1;

/// The estimate, in a level frame that starts below the body, on the ground, along its heading.
#[derive(Clone, Debug)]
pub struct Odometry {
    /// Of the body.
    pub position_m: Vec3,
    /// Of the body, in m/s.
    pub velocity_m_s: Vec3,
    /// Of the body; its heading drifts.
    pub attitude: Quat,
    /// The gyro's bias, but for the part about the vertical, in rad/s.
    gyro_bias_rad_s: Vec3,
    /// Of the body, in rad/s, in the level frame.
    turning_rad_s: Vec3,
    started: bool,
    /// How long each foot has stood, in seconds, up to [`LANDING_S`].
    stood_s: [f64; 4],
}

impl Odometry {
    /// Standing with joint angles `q`, in the order of [`Frame`].
    pub fn new(go2: &Quadruped, q: [f64; 12]) -> Self {
        let height: f64 = (0..4).map(|leg| -foot(go2, leg, q).z).sum::<f64>() / 4.0;
        Self {
            position_m: Vec3::new(0.0, 0.0, height + go2.foot_radius_m()),
            velocity_m_s: Vec3::ZERO,
            attitude: Quat::IDENTITY,
            gyro_bias_rad_s: Vec3::ZERO,
            turning_rad_s: Vec3::ZERO,
            started: false,
            stood_s: [LANDING_S; 4],
        }
    }

    /// Takes in one physics step's sensor readings.
    pub fn step(&mut self, go2: &Quadruped, frame: &Frame, imu: &ImuSample) {
        if !self.started {
            // Standing still, the IMU knows how it leans.
            let [x, y, z, w] = frame.attitude;
            self.attitude = Quat::from_xyzw(x, y, z, w);
            self.started = true;
        }
        let gyro_rad_s = imu.gyro_rad_s - self.gyro_bias_rad_s;
        self.attitude = (self.attitude * Quat::from_scaled_axis(gyro_rad_s * DT_S)).normalize();
        let gravity = Vec3::new(0.0, 0.0, GRAVITY_M_S2);
        self.velocity_m_s += (self.attitude * imu.accel_m_s2 - gravity) * DT_S;
        let up = self.attitude.conjugate() * Vec3::Z;
        let (mut seen, mut standing) = (Vec3::ZERO, 0.0);
        for leg in 0..4 {
            let stood_s = &mut self.stood_s[leg];
            if frame.foot_force[leg] < CONTACT_N {
                *stood_s = 0.0;
                continue;
            }
            *stood_s = (*stood_s + DT_S).min(LANDING_S);
            if *stood_s < LANDING_S {
                continue;
            }
            const NUDGE_S: f64 = 1.0e-4;
            let moved = |by: f64| std::array::from_fn(|i| frame.q[i] + frame.dq[i] * by);
            let swing = (foot(go2, leg, moved(NUDGE_S)) - foot(go2, leg, moved(-NUDGE_S)))
                / (2.0 * NUDGE_S);
            // The middle of a round foot moves over the ground as the foot rolls on it.
            let [hip, thigh, calf]: [f64; 3] = std::array::from_fn(|i| frame.dq[leg * 3 + i]);
            let (sin, cos) = frame.q[leg * 3].sin_cos();
            let bend = thigh + calf;
            let shank = gyro_rad_s + Vec3::new(hip, bend * cos, bend * sin);
            let rolls = shank.cross(up * go2.foot_radius_m());
            seen += rolls - swing - gyro_rad_s.cross(foot(go2, leg, frame.q));
            standing += 1.0;
        }
        if standing > 0.0 {
            let seen = self.attitude * (seen / standing);
            let off = seen - self.velocity_m_s;
            self.velocity_m_s += off * (LEG_RATE_PER_S * DT_S);
            // With a wrong lean, gravity seems to speed the body up, and the legs always tell
            // otherwise the same way. A walking body's lean from the accelerometer alone is
            // a degree off, and level ground then seems to rise.
            let lean = Vec3::new(-off.y, off.x, 0.0) * (LEG_RATE_PER_S / GRAVITY_M_S2);
            let turn = Quat::from_scaled_axis(lean * (LEAN_RATE_PER_S * DT_S));
            self.attitude = (turn * self.attitude).normalize();
            self.gyro_bias_rad_s -= self.attitude.conjugate() * lean * (BIAS_RATE_PER_S2 * DT_S);
        }
        self.position_m += self.velocity_m_s * DT_S;
        self.turning_rad_s = self.attitude * gyro_rad_s;
    }

    /// Takes in the IMU while the robot falls and lies: it turns, and where to is not known.
    pub fn tumble(&mut self, imu: &ImuSample) {
        let gyro_rad_s = imu.gyro_rad_s - self.gyro_bias_rad_s;
        self.attitude = (self.attitude * Quat::from_scaled_axis(gyro_rad_s * DT_S)).normalize();
    }

    /// It is turned from one attitude to another at once, as it is thrown down: the gyro feels that.
    pub fn throw(&mut self, from: Quat, to: Quat) {
        self.attitude = (self.attitude * from.conjugate() * to).normalize();
    }

    /// It stands again, and goes on from the place where it fell. The IMU knows how it leans:
    /// `attitude`, of any heading.
    pub fn stand(&mut self, attitude: Quat) {
        let ahead = attitude * Vec3::X;
        let turn = self.pose().yaw_rad - ahead.y.atan2(ahead.x);
        self.attitude = Quat::from_rotation_z(turn) * attitude;
        self.velocity_m_s = Vec3::ZERO;
        self.turning_rad_s = Vec3::ZERO;
        self.stood_s = [LANDING_S; 4];
    }

    /// What it takes for the gyro's bias.
    pub fn gyro_bias_rad_s(&self) -> Vec3 {
        self.gyro_bias_rad_s
    }

    /// The ground rises by so much more per metre ahead and to the left than it seemed: the body leans
    /// otherwise.
    pub fn lean(&mut self, ahead: f64, left: f64) {
        let heading = Quat::from_rotation_z(self.pose().yaw_rad);
        let turn = heading * Vec3::new(left, -ahead, 0.0);
        self.attitude = (Quat::from_scaled_axis(turn) * self.attitude).normalize();
    }

    /// The body as the robot itself takes it to be, for a gait. The place and the heading are from the start.
    pub fn state(&self) -> BaseState {
        BaseState {
            position_m: self.position_m,
            rotation: self.attitude,
            linear_velocity_m_s: self.velocity_m_s,
            angular_velocity_rad_s: self.turning_rad_s,
        }
    }

    /// Position and heading on the plane.
    pub fn pose(&self) -> Pose2d {
        let ahead = self.attitude * Vec3::X;
        Pose2d::new(self.position_m.x, self.position_m.y, ahead.y.atan2(ahead.x))
    }
}

/// The middle of a foot in the body's frame.
fn foot(go2: &Quadruped, leg: usize, q: [f64; 12]) -> Vec3 {
    go2.leg_forward_kinematics(leg, std::array::from_fn(|i| q[leg * 3 + i]))
}
