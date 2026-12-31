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
/// Turning faster than this, in rad/s, the feet slip. It is more than the body sways as it walks: to leave
/// out part of a sway would tell of a turn that there is not.
const MOST_TURN_RAD_S: f64 = 0.7;
/// So many steps are averaged where a stance begins and where it ends, and it counts for so many
/// of these blocks at most.
const BLOCK: usize = 10;
const MOST_BLOCKS: usize = 100;
/// If the feet seem to turn by more than this, in radians, they slide.
const SLIDES_RAD: f64 = 0.005;
/// The gyro's bias is hardly more than this, in rad/s.
const MOST_BIAS_RAD_S: f64 = 0.03;
/// A stance longer than this, in seconds, tells little more: the feet creep.
const CREEPS_S: f64 = 0.4;
/// What is known of the bias before the feet said anything, and the most they can say, in m²·s²: the
/// feet's distances and the stance's time, squared.
const LEAST_KNOWN_M2_S2: f64 = 0.003;
const MOST_KNOWN_M2_S2: f64 = 20.0;
/// Fallen, it lies still while for so long, in seconds, it turns slower than this and the pull it
/// feels stays the same to this, and is gravity's.
const REST_S: f64 = 0.1;
const RESTS_RAD_S: f64 = 0.5;
const RESTS_M_S2: f64 = 1.5;
/// Its speed runs off evenly, and as much more for each time it turns so fast, in rad/s.
const RUNS_OFF_RAD_S: f64 = 1.0;
/// Its place is off by about this share of the way it took back then, and by so much at least and at
/// most, in metres.
const OFF_SHARE: f64 = 0.2;
const OFF_M: [f64; 2] = [0.15, 1.0];
/// And so much of the lean is taken from the pull.
const LEANS: f64 = 0.4;

/// What the feet did since the same ones stand.
#[derive(Clone, Debug, Default)]
struct Stance {
    stands: [bool; 4],
    steps: usize,
    /// How far each foot rolled, in metres.
    rolled: [Vec3; 4],
    /// Where they were from the body, in metres, without the rolling: the mean of the block under
    /// way, of the first and of the last.
    block: [Vec3; 4],
    first: [Vec3; 4],
    last: [Vec3; 4],
    /// The turn taken off the gyro as its bias.
    removed_rad: f64,
}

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
    /// What the standing feet say of the part about the vertical: that times how much they have
    /// said, and how much, in m²·s².
    turn_bias: [f64; 2],
    /// How long it has taken that bias off, in seconds.
    turns_for_s: f64,
    /// See [`Self::leaving_turn_bias`].
    leaves_turn_bias: bool,
    stance: Stance,
    /// How much of the way since it fell it took back as it lay still, in metres.
    taken_back_m: f64,
    /// Fallen: the turn and the pull of the readings under way, summed over time, and how long.
    rest: (Vec3, Vec3, f64),
    /// The pull before that, in m/s².
    pulled: Vec3,
    /// How far its speed may have run off since it last lay still, and that added up over time.
    runs_off: [f64; 2],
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
            turn_bias: [0.0, LEAST_KNOWN_M2_S2],
            turns_for_s: 0.0,
            leaves_turn_bias: false,
            stance: Stance::default(),
            taken_back_m: 0.0,
            rest: Default::default(),
            pulled: Vec3::ZERO,
            runs_off: [0.0; 2],
            turning_rad_s: Vec3::ZERO,
            started: false,
            stood_s: [LANDING_S; 4],
        }
    }

    /// Leaves the gyro's bias about the vertical in: a program of one's own is told that the odometry
    /// drifts, and may measure and take off that bias itself.
    pub fn leaving_turn_bias(mut self) -> Self {
        self.leaves_turn_bias = true;
        self
    }

    /// Takes in one physics step's sensor readings.
    pub fn step(&mut self, go2: &Quadruped, frame: &Frame, imu: &ImuSample) {
        if !self.started {
            // Standing still, the IMU knows how it leans.
            let [x, y, z, w] = frame.attitude;
            self.attitude = Quat::from_xyzw(x, y, z, w);
            self.started = true;
        }
        let gyro_rad_s = self.without_bias(imu);
        self.attitude = (self.attitude * Quat::from_scaled_axis(gyro_rad_s * DT_S)).normalize();
        let gravity = Vec3::new(0.0, 0.0, GRAVITY_M_S2);
        self.velocity_m_s += (self.attitude * imu.accel_m_s2 - gravity) * DT_S;
        let up = self.attitude.conjugate() * Vec3::Z;
        let (mut seen, mut standing) = (Vec3::ZERO, 0.0);
        let mut feet = [None; 4];
        for (leg, felt) in feet.iter_mut().enumerate() {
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
            let at = foot(go2, leg, frame.q);
            let speed = rolls - swing - gyro_rad_s.cross(at);
            *felt = Some((self.attitude * at, self.attitude * rolls));
            seen += speed;
            standing += 1.0;
        }
        if gyro_rad_s.z.abs() < MOST_TURN_RAD_S {
            self.feel_turn(feet, imu.gyro_rad_s.z - gyro_rad_s.z);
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

    /// Feet that stand stay where they are to each other. If they seem to turn, the gyro's bias is
    /// not what was taken off, `removed_rad_s`. `feet`: where they are from the body, and how fast
    /// they roll, along the level frame's axes.
    fn feel_turn(&mut self, feet: [Option<(Vec3, Vec3)>; 4], removed_rad_s: f64) {
        let stance = &mut self.stance;
        let same = feet.map(|foot| foot.is_some()) == stance.stands;
        if !same || stance.steps == MOST_BLOCKS * BLOCK {
            let done = std::mem::take(stance);
            self.stance.stands = feet.map(|foot| foot.is_some());
            self.learn(&done);
        }
        let stance = &mut self.stance;
        for (leg, foot) in feet.into_iter().enumerate() {
            if let Some((at, rolls)) = foot {
                stance.rolled[leg] += rolls * DT_S;
                stance.block[leg] += (at - stance.rolled[leg]) / BLOCK as f64;
            }
        }
        stance.removed_rad += removed_rad_s * DT_S;
        stance.steps += 1;
        if stance.steps.is_multiple_of(BLOCK) {
            let block = std::mem::take(&mut stance.block);
            if stance.steps == BLOCK {
                stance.first = block;
            }
            stance.last = block;
        }
    }

    /// Takes what a stance that is over tells about the gyro's bias.
    fn learn(&mut self, stance: &Stance) {
        let blocks = stance.steps / BLOCK;
        let count = stance.stands.iter().filter(|stands| **stands).count();
        if blocks < 2 || count < 2 {
            return;
        }
        let time_s = ((blocks - 1) * BLOCK) as f64 * DT_S;
        let standing = || (0..4).filter(|leg| stance.stands[*leg]);
        let middle = |at: &[Vec3; 4]| standing().map(|leg| at[leg]).sum::<Vec3>() / count as f64;
        let [first, last] = [&stance.first, &stance.last].map(|at| (at, middle(at)));
        let (mut turn, mut size_m2) = (0.0, 0.0);
        for leg in standing() {
            let from = first.0[leg] - first.1;
            let to = last.0[leg] - last.1;
            turn += from.x * to.y - from.y * to.x;
            size_m2 += from.x * from.x + from.y * from.y;
        }
        let rate = stance.removed_rad / (stance.steps as f64 * DT_S) + turn / size_m2 / time_s;
        // Standing long the feet creep.
        let weight = size_m2 / (time_s.powi(-2) + CREEPS_S.powi(-2));
        let unknown = MOST_BIAS_RAD_S * LEAST_KNOWN_M2_S2 / self.turn_bias[1];
        if (rate - self.turn_bias_rad_s()).abs() > unknown + SLIDES_RAD / time_s {
            return;
        }
        let before_rad_s = self.turn_bias_rad_s();
        let [sum, so_far] = &mut self.turn_bias;
        *sum += rate * weight;
        *so_far += weight;
        if *so_far > MOST_KNOWN_M2_S2 {
            *sum *= MOST_KNOWN_M2_S2 / *so_far;
            *so_far = MOST_KNOWN_M2_S2;
        }
        if !self.leaves_turn_bias {
            // It was off by as much all the time: mostly before the first step, when it knew nothing.
            let turn_rad = (before_rad_s - self.turn_bias_rad_s()) * self.turns_for_s;
            let turn = Quat::from_rotation_z(turn_rad);
            self.attitude = (turn * self.attitude).normalize();
            self.velocity_m_s = turn * self.velocity_m_s;
        }
    }

    /// The gyro's bias about the vertical, as far as the standing feet know it, in rad/s.
    pub fn turn_bias_rad_s(&self) -> f64 {
        self.turn_bias[0] / self.turn_bias[1]
    }

    /// Takes in the IMU while the robot falls and lies. It alone tells how it turns and slides, which
    /// soon runs off; but whenever the robot lies still, its speed is known to be none.
    pub fn tumble(&mut self, imu: &ImuSample) {
        let gyro_rad_s = self.without_bias(imu);
        self.attitude = (self.attitude * Quat::from_scaled_axis(gyro_rad_s * DT_S)).normalize();
        let gravity = Vec3::new(0.0, 0.0, GRAVITY_M_S2);
        let speeds_up = self.attitude * imu.accel_m_s2 - gravity;
        self.velocity_m_s += speeds_up * DT_S;
        self.position_m.x += self.velocity_m_s.x * DT_S;
        self.position_m.y += self.velocity_m_s.y * DT_S;
        self.runs_off[0] += (1.0 + gyro_rad_s.length() / RUNS_OFF_RAD_S) * DT_S;
        self.runs_off[1] += self.runs_off[0] * DT_S;
        let (turning, pull, time_s) = &mut self.rest;
        *turning += gyro_rad_s * DT_S;
        *pull += imu.accel_m_s2 * DT_S;
        *time_s += DT_S;
        if *time_s < REST_S - 1.0e-9 {
            return;
        }
        let (turning, pull) = (*turning / *time_s, *pull / *time_s);
        self.rest = Default::default();
        let is_same = (pull - self.pulled).length() < RESTS_M_S2;
        self.pulled = pull;
        if turning.length() > RESTS_RAD_S
            || !is_same
            || (pull.length() - GRAVITY_M_S2).abs() > RESTS_M_S2
        {
            return;
        }
        // It lies still, and leans as it is pulled.
        self.comes_to_rest();
        let up = (self.attitude * pull).normalize();
        let lean = Vec3::new(up.y, -up.x, 0.0) * LEANS;
        self.attitude = (Quat::from_scaled_axis(lean) * self.attitude).normalize();
    }

    /// It has no speed now: what is left of it ran off since it last had none, and took it along.
    fn comes_to_rest(&mut self) {
        let [now, over_time] = std::mem::take(&mut self.runs_off);
        if now > 0.0 {
            let back = self.velocity_m_s * (over_time / now);
            self.position_m.x -= back.x;
            self.position_m.y -= back.y;
            self.taken_back_m += back.x.hypot(back.y);
        }
        self.velocity_m_s = Vec3::ZERO;
    }

    /// It is turned from one attitude to another at once, as it is thrown down: the gyro feels that.
    pub fn throw(&mut self, from: Quat, to: Quat) {
        self.velocity_m_s = Vec3::ZERO;
        self.attitude = (self.attitude * from.conjugate() * to).normalize();
    }

    /// Its place is known again.
    pub fn is_found(&mut self) {
        self.taken_back_m = 0.0;
    }

    /// How far off its place may be after the fall, in metres.
    pub fn slid_off_m(&self) -> f64 {
        (OFF_SHARE * self.taken_back_m).clamp(OFF_M[0], OFF_M[1])
    }

    /// It stands again, and goes on from the place where it fell. The IMU knows how it leans:
    /// `attitude`, of any heading.
    pub fn stand(&mut self, attitude: Quat) {
        let ahead = attitude * Vec3::X;
        let turn = self.pose().yaw_rad - ahead.y.atan2(ahead.x);
        self.attitude = Quat::from_rotation_z(turn) * attitude;
        // It may have struggled up without ever lying still.
        self.comes_to_rest();
        self.turning_rad_s = Vec3::ZERO;
        self.stood_s = [LANDING_S; 4];
        self.stance = Stance::default();
        self.rest = Default::default();
    }

    /// What the gyro reads without its bias.
    fn without_bias(&mut self, imu: &ImuSample) -> Vec3 {
        self.turns_for_s += DT_S;
        let mut bias = self.gyro_bias_rad_s;
        if !self.leaves_turn_bias {
            bias.z = self.turn_bias_rad_s();
        }
        imu.gyro_rad_s - bias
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

#[cfg(test)]
mod tests {
    use super::*;

    const TURNS_RAD_S: f64 = 0.012;

    /// The robot stands with its joints at rest, for one step; the gyro and the pull have errors.
    fn standing() -> (Quadruped, Frame, ImuSample) {
        let go2 = Quadruped::go2().unwrap();
        let frame = Frame {
            command: [0.0; 3],
            resets: 0,
            getting_up: false,
            arrays: Vec::new(),
            q: std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
            dq: [0.0; 12],
            tau: [0.0; 12],
            foot_force: [40.0; 4],
            attitude: [0.0, 0.0, 0.0, 1.0],
        };
        let imu = ImuSample {
            time_s: 0.0,
            accel_m_s2: Vec3::Z * GRAVITY_M_S2,
            gyro_rad_s: Vec3::Z * TURNS_RAD_S,
        };
        (go2, frame, imu)
    }

    #[test]
    fn the_standing_feet_tell_the_gyros_bias() {
        let (go2, mut frame, imu) = standing();
        let mut odometry = Odometry::new(&go2, frame.q);
        for step in 0..5000 {
            // Two feet stand at a time, as in a trot.
            let first = step / 125 % 2 == 0;
            frame.foot_force = std::array::from_fn(|leg| {
                let stands = (leg == 0 || leg == 3) == first;
                f64::from(u8::from(stands)) * 80.0
            });
            odometry.step(&go2, &frame, &imu);
        }
        odometry.feel_turn([None; 4], 0.0);
        let bias_rad_s = odometry.turn_bias_rad_s();
        assert!((bias_rad_s - TURNS_RAD_S).abs() < 5.0e-4, "{bias_rad_s}");
        // The feet slide, by far more than any gyro is off.
        for turn in [1.0, -1.0, 1.0] {
            let feet = |step: i32| {
                let turned = Quat::from_rotation_z(turn * 0.2 * f64::from(step) * DT_S);
                std::array::from_fn(|leg| Some((turned * foot(&go2, leg, frame.q), Vec3::Z * 0.0)))
            };
            for step in 0..200 {
                odometry.feel_turn(feet(step), bias_rad_s);
            }
            odometry.feel_turn([None; 4], bias_rad_s);
        }
        assert_eq!(odometry.turn_bias_rad_s(), bias_rad_s);
        // For a program of one's own it stays in.
        let mut drifts = Odometry::new(&go2, frame.q).leaving_turn_bias();
        for _ in 0..500 {
            drifts.step(&go2, &frame, &imu);
        }
        let turned_rad = drifts.pose().yaw_rad;
        let all_rad = TURNS_RAD_S * 500.0 * DT_S;
        assert!((turned_rad - all_rad).abs() < 1.0e-6, "{turned_rad}");
    }

    #[test]
    fn fallen_the_imu_tells_how_far_it_slid() {
        let (go2, frame, mut imu) = standing();
        imu.gyro_rad_s = Vec3::ZERO;
        let mut odometry = Odometry::new(&go2, frame.q);
        odometry.step(&go2, &frame, &imu);
        let start = odometry.position_m;
        // It is pushed to 2 m/s within 0.1 s and slides to rest in 1 s, 1.1 m in all; then it lies.
        for step in 0..1500 {
            let speeds_up = match step {
                0..50 => 20.0,
                50..550 => -2.0,
                _ => 0.0,
            };
            // It bumps along the ground, and the accelerometer is off by a little.
            let bumps = match step {
                0..550 if step / 50 % 2 == 0 => 2.0,
                0..550 => -2.0,
                _ => 0.0,
            };
            imu.accel_m_s2 = Vec3::new(speeds_up + 0.1, 0.0, GRAVITY_M_S2 + bumps);
            odometry.tumble(&imu);
        }
        let slid_m = odometry.position_m.x - start.x;
        assert!((slid_m - 1.1).abs() < 0.05, "{slid_m}");
        assert!(odometry.velocity_m_s.length() < 0.05);
        let off_m = odometry.slid_off_m();
        assert!((OFF_M[0]..0.3).contains(&off_m), "{off_m}");
        odometry.is_found();
        assert_eq!(odometry.slid_off_m(), OFF_M[0]);
    }

    #[test]
    fn struggling_up_without_a_rest_takes_it_nowhere() {
        let (go2, frame, mut imu) = standing();
        let mut odometry = Odometry::new(&go2, frame.q);
        odometry.step(&go2, &frame, &imu);
        let start = odometry.position_m;
        // For 6 s it rolls about where it is, and the accelerometer is off by a little.
        for step in 0..3000 {
            let rolls = if step / 250 % 2 == 0 { 2.0 } else { -2.0 };
            imu.gyro_rad_s = Vec3::new(rolls, 0.0, 0.0);
            let pull = odometry.attitude.conjugate() * Vec3::Z * GRAVITY_M_S2;
            imu.accel_m_s2 = pull + odometry.attitude.conjugate() * Vec3::X * 0.5;
            odometry.tumble(&imu);
        }
        let off_m = (odometry.position_m - start).x;
        assert!(off_m > 5.0, "{off_m}");
        odometry.stand(Quat::IDENTITY);
        let off_m = (odometry.position_m - start).x;
        assert!(off_m.abs() < 0.2, "{off_m}");
        // It knows that it may be off.
        assert_eq!(odometry.slid_off_m(), OFF_M[1]);
    }
}
