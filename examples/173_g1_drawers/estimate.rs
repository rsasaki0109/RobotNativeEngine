//! Where the pelvis is and how it moves, from the inertial sensor and the feet
//! that stand on the floor: an extended Kalman filter over the errors.

use crate::stance::{heading, turn, upright, SOLE};
use rne_math::{Mat3, Quat, Transform3, Vec3};

/// Errors of the place, speed and rotation (in the pelvis's own frame), of the
/// sensor's two biases, of the soles' places and of the feet's headings.
const PLACE: usize = 0;
const SPEED: usize = 3;
const TILT: usize = 6;
const GYRO: usize = 9;
const ACCEL: usize = 12;
const FEET: usize = 15;
const YAWS: usize = 21;
const COUNT: usize = 23;
type Square = [[f64; COUNT]; COUNT];

const GRAVITY_M_S2: Vec3 = Vec3::new(0.0, -9.81, 0.0);
/// Densities of the noise of the turning rate and the acceleration, and how
/// fast their biases wander.
const GYRO_NOISE: f64 = 1.0e-3;
const ACCEL_NOISE: f64 = 2.0e-2;
const GYRO_WANDERS: f64 = 5.0e-5;
const ACCEL_WANDERS: f64 = 5.0e-4;
/// How a standing foot creeps, in meters and radians per root second.
const CREEPS_M: f64 = 2.0e-3;
const CREEPS_RAD: f64 = 2.0e-3;
/// How well the legs tell a sole's place, that it is flat, its heading, and
/// how level the floor is where it comes down. A sole tips onto its edge when the body sways, for
/// as long as that lasts, so how flat it is counts for little.
const LEG_M: f64 = 3.0e-3;
const FLAT_RAD: f64 = 0.2;
const HEADING_RAD: f64 = 5.0e-3;
const FLOOR_M: f64 = 8.0e-3;

/// The filter.
#[derive(Clone, Debug)]
pub(crate) struct Estimate {
    /// Of the inertial sensor.
    place: Vec3,
    speed: Vec3,
    /// Of the pelvis's link.
    rotation: Quat,
    turning: Vec3,
    gyro_bias: Vec3,
    accel_bias: Vec3,
    soles: [Vec3; 2],
    yaws: [f64; 2],
    planted: [bool; 2],
    spread: Box<Square>,
    /// The sensor's place in the pelvis's link.
    lever: Vec3,
}

impl Estimate {
    /// Begins at rest in a known posture.
    pub(crate) fn new(pelvis: Transform3, lever: Vec3) -> Self {
        let mut spread = Box::new([[0.0; COUNT]; COUNT]);
        for (first, size) in [
            (PLACE, 0.01),
            (SPEED, 0.02),
            (TILT, 0.02),
            (GYRO, 0.01),
            (ACCEL, 0.1),
        ] {
            for k in first..first + 3 {
                spread[k][k] = size * size;
            }
        }
        Self {
            place: pelvis.translation + pelvis.rotation * lever,
            speed: Vec3::ZERO,
            rotation: pelvis.rotation,
            turning: Vec3::ZERO,
            gyro_bias: Vec3::ZERO,
            accel_bias: Vec3::ZERO,
            soles: [Vec3::ZERO; 2],
            yaws: [0.0; 2],
            planted: [false; 2],
            spread,
            lever,
        }
    }

    /// The pelvis's place and rotation.
    pub(crate) fn pelvis(&self) -> Transform3 {
        let at = self.place - self.rotation * self.lever;
        Transform3::from_translation_rotation(at, self.rotation)
    }

    /// Its speed and turning rate, both in its own frame.
    pub(crate) fn twist(&self) -> [Vec3; 2] {
        let speed = self.rotation.inverse() * self.speed;
        [speed - self.turning.cross(self.lever), self.turning]
    }

    /// Where the feet's links stand, level.
    pub(crate) fn feet(&self) -> [Transform3; 2] {
        [0, 1].map(|foot| {
            let turned = Quat::from_rotation_y(self.yaws[foot]) * upright();
            let sole = self.soles[foot];
            let at = sole - turned * SOLE;
            Transform3::from_translation_rotation(at, turned)
        })
    }

    /// Goes on by a sample of the turning rate and the acceleration.
    pub(crate) fn go_on(&mut self, rate: Vec3, force: Vec3, dt: f64) {
        let turning = rate - self.gyro_bias;
        let force = force - self.accel_bias;
        let middle = self.rotation * Quat::from_scaled_axis(self.turning * 0.5 * dt);
        let gain = middle * force + GRAVITY_M_S2;
        self.place += self.speed * dt + gain * 0.5 * dt * dt;
        self.speed += gain * dt;
        let spin = (self.turning + turning) * 0.5 * dt;
        self.rotation = (self.rotation * Quat::from_scaled_axis(spin)).normalize();
        self.turning = turning;

        let mut step = identity();
        let rotation = Mat3::from_quat(middle);
        let back = Mat3::from_quat(Quat::from_scaled_axis(-spin));
        let pushed = rotation * cross(force) * -dt;
        put(&mut step, PLACE, SPEED, Mat3::IDENTITY * dt);
        put(&mut step, SPEED, TILT, pushed);
        put(&mut step, SPEED, ACCEL, rotation * -dt);
        put(&mut step, TILT, TILT, back);
        put(&mut step, TILT, GYRO, Mat3::IDENTITY * -dt);
        self.carry(&step);
        for (first, count, density) in [
            (SPEED, 3, ACCEL_NOISE),
            (TILT, 3, GYRO_NOISE),
            (GYRO, 3, GYRO_WANDERS),
            (ACCEL, 3, ACCEL_WANDERS),
            (FEET, 6, CREEPS_M),
            (YAWS, 2, CREEPS_RAD),
        ] {
            for k in first..first + count {
                self.spread[k][k] += density * density * dt;
            }
        }
    }

    /// Corrects itself by the feet that stand, `legs` being the feet's links
    /// as the joints have them in the pelvis's link.
    pub(crate) fn stand(&mut self, legs: [Transform3; 2], planted: [bool; 2]) {
        for foot in 0..2 {
            if !planted[foot] {
                self.planted[foot] = false;
                continue;
            }
            let leg = legs[foot];
            let sole = leg.translation + leg.rotation * SOLE;
            let link = self.rotation * leg.rotation;
            let has_landed = !self.planted[foot];
            if has_landed {
                // It has just been put down, no matter where.
                self.planted[foot] = true;
                self.soles[foot] = self.place + self.rotation * (sole - self.lever);
                self.yaws[foot] = heading(link * upright().inverse());
                let places = FEET + 3 * foot;
                for k in (places..places + 3).chain([YAWS + foot]) {
                    for other in 0..COUNT {
                        self.spread[k][other] = 0.0;
                        self.spread[other][k] = 0.0;
                    }
                    self.spread[k][k] = 1.0;
                }
            }
            self.correct(foot, sole - self.lever, link, has_landed);
        }
    }

    fn correct(&mut self, foot: usize, seen: Vec3, link: Quat, has_landed: bool) {
        let back = Mat3::from_quat(self.rotation.inverse());
        let meant = back * (self.soles[foot] - self.place);
        let places = FEET + 3 * foot;
        let mut rows = Vec::with_capacity(7);
        let off = seen - meant;
        let lean = cross(meant);
        for axis in 0..3 {
            let mut row = [0.0; COUNT];
            for k in 0..3 {
                row[PLACE + k] = -back.col(k)[axis];
                row[places + k] = back.col(k)[axis];
                row[TILT + k] = lean.col(k)[axis];
            }
            rows.push((off[axis], row, LEG_M));
        }
        // The sole is flat and its heading stays.
        let flat = Quat::from_rotation_y(self.yaws[foot]) * upright();
        let off = turn(link, flat);
        let rotation = Mat3::from_quat(self.rotation);
        for axis in 0..3 {
            let mut row = [0.0; COUNT];
            for k in 0..3 {
                row[TILT + k] = rotation.col(k)[axis];
            }
            if axis == 1 {
                row[YAWS + foot] = -1.0;
            }
            let trust = if axis == 1 { HEADING_RAD } else { crate::room::envf("FLAT", 3.0) };
            rows.push((off[axis], row, trust));
        }
        if has_landed {
            let mut row = [0.0; COUNT];
            row[places + 1] = 1.0;
            rows.push((-self.soles[foot].y, row, FLOOR_M));
        }
        self.learn(&rows);
    }

    /// Takes in what was measured: how far off it was, how each error adds to
    /// that, and the noise, one number after the other.
    fn learn(&mut self, rows: &[(f64, [f64; COUNT], f64)]) {
        let mut error = [0.0; COUNT];
        for (off, row, noise) in rows {
            let along: [f64; COUNT] = std::array::from_fn(|k| {
                let line = &self.spread[k];
                line.iter().zip(row).map(|(a, b)| a * b).sum()
            });
            let dot = |a: &[f64; COUNT]| -> f64 { a.iter().zip(row).map(|(a, b)| a * b).sum() };
            let size = dot(&along) + noise * noise;
            let left = off - dot(&error);
            for k in 0..COUNT {
                let gain = along[k] / size;
                error[k] += gain * left;
                for (cell, other) in self.spread[k].iter_mut().zip(&along) {
                    *cell -= gain * other;
                }
            }
        }
        let part = |first: usize| Vec3::new(error[first], error[first + 1], error[first + 2]);
        self.place += part(PLACE);
        self.speed += part(SPEED);
        self.rotation = (self.rotation * Quat::from_scaled_axis(part(TILT))).normalize();
        self.turning -= part(GYRO);
        self.gyro_bias += part(GYRO);
        self.accel_bias += part(ACCEL);
        for foot in 0..2 {
            self.soles[foot] += part(FEET + 3 * foot);
            self.yaws[foot] += error[YAWS + foot];
        }
    }

    /// Tells all in another frame, level and on the floor like this one.
    pub(crate) fn reframe(&mut self, frame: Transform3) {
        let into = frame.rotation.inverse();
        self.place = into * (self.place - frame.translation);
        self.speed = into * self.speed;
        self.rotation = into * self.rotation;
        for foot in 0..2 {
            self.soles[foot] = into * (self.soles[foot] - frame.translation);
            self.yaws[foot] -= heading(frame.rotation);
        }
        let mut step = identity();
        for first in [PLACE, SPEED, FEET, FEET + 3] {
            put(&mut step, first, first, Mat3::from_quat(into));
        }
        self.carry(&step);
    }

    /// Carries the spread of the errors along.
    fn carry(&mut self, step: &Square) {
        let mut half = [[0.0; COUNT]; COUNT];
        for (to, line) in half.iter_mut().zip(step) {
            for (part, from) in line.iter().zip(self.spread.iter()) {
                if *part != 0.0 {
                    for (cell, value) in to.iter_mut().zip(from) {
                        *cell += part * value;
                    }
                }
            }
        }
        for (row, from) in half.iter().enumerate() {
            for (column, line) in step.iter().enumerate() {
                self.spread[row][column] = line.iter().zip(from).map(|(a, b)| a * b).sum();
            }
        }
    }
}

fn identity() -> Square {
    std::array::from_fn(|row| std::array::from_fn(|column| f64::from(u8::from(row == column))))
}

fn put(to: &mut Square, row: usize, column: usize, block: Mat3) {
    for down in 0..3 {
        for right in 0..3 {
            to[row + down][column + right] = block.col(right)[down];
        }
    }
}

/// The matrix that takes the cross product with `v` on the left.
fn cross(v: Vec3) -> Mat3 {
    Mat3::from_cols(
        Vec3::new(0.0, v.z, -v.y),
        Vec3::new(-v.z, 0.0, v.x),
        Vec3::new(v.y, -v.x, 0.0),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Where a swaying pelvis is.
    fn sway(t: f64) -> Transform3 {
        let at = Vec3::new(0.05 * (1.3 * t).sin(), 0.75, 0.04 * (2.1 * t).sin());
        let turned = Vec3::new(0.05 * (1.7 * t).sin(), 0.1 * t.sin(), 0.04 * t.cos());
        Transform3::from_translation_rotation(at, Quat::from_scaled_axis(turned) * upright())
    }

    #[test]
    fn it_finds_its_tilt_and_speed_in_spite_of_the_sensors_biases() {
        const DT: f64 = 0.002;
        let (gyro, accel) = (Vec3::new(0.01, -0.008, 0.005), Vec3::new(0.05, -0.04, 0.06));
        let feet = [-0.12, 0.12].map(|across| {
            Transform3::from_translation_rotation(Vec3::new(0.0, -SOLE.z, across), upright())
        });
        let mut estimate = Estimate::new(sway(0.0), Vec3::ZERO);
        let speed = |t: f64| (sway(t + DT).translation - sway(t - DT).translation) / (2.0 * DT);
        for step in 1..5000 {
            let t = f64::from(step) * DT;
            let (was, now) = (sway(t - DT), sway(t));
            let gain = (speed(t) - speed(t - DT)) / DT;
            let force = now.rotation.inverse() * (gain - GRAVITY_M_S2);
            let rate = (was.rotation.inverse() * now.rotation).to_scaled_axis() / DT;
            estimate.go_on(rate + gyro, force + accel, DT);
            let into = now.rotation.inverse();
            let legs = feet.map(|foot| {
                Transform3::from_translation_rotation(
                    into * (foot.translation - now.translation),
                    into * foot.rotation,
                )
            });
            // One foot after the other is in the air.
            let phase = (step / 250) % 4;
            estimate.stand(legs, [phase != 1, phase != 3]);
        }
        let t = 4999.0 * DT;
        let (real, taken) = (sway(t), estimate.pelvis());
        let tilt = (real.rotation * taken.rotation.inverse()).to_scaled_axis();
        assert!(tilt.x.hypot(tilt.z) < 0.01, "{tilt}");
        assert!(real.translation.distance(taken.translation) < 0.02);
        let off = estimate.rotation * estimate.twist()[0] - speed(t);
        assert!(off.length() < 0.02, "{off}");
        assert!(
            estimate.gyro_bias.distance(gyro) < 0.003,
            "{}",
            estimate.gyro_bias
        );
    }
}
