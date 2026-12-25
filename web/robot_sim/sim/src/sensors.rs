//! The robot's sensors, measured from the physics: a 360° 2D LiDAR, a forward depth camera,
//! a colour-and-depth camera in the hand, a gyro, and wheel encoders integrated into odometry.
//!
//! Each sensor sees the building, loose objects and people, never the robot itself (a real robot
//! masks its own returns). Noise is Gaussian from a seeded generator, so a run repeats.

use crate::look::Lamps;
use crate::physics::{Physics, VISIBLE};
use crate::robot::{Robot, CAMERA_AT, CAMERA_TILT, LIDAR_AT, WHEEL_R};
use rapier3d::prelude::*;
use rne_nav::{FrameId, LaserScan2d, Pose2d};

/// LiDAR: beams per turn, range limits and range noise.
pub const LIDAR_BEAMS: usize = 720;
pub const LIDAR_MIN_M: f32 = 0.12;
pub const LIDAR_MAX_M: f32 = 8.0;
const LIDAR_SIGMA_M: f64 = 0.01;

/// Depth camera: pixels, fields of view, range, and noise growing with the square of range.
pub const DEPTH_W: usize = 64;
pub const DEPTH_H: usize = 40;
const DEPTH_HFOV: f32 = 1.4;
const DEPTH_VFOV: f32 = 1.0;
pub const DEPTH_MAX_M: f32 = 3.5;
const DEPTH_SIGMA_PER_M2: f32 = 0.003;

/// The noise of a depth camera at a range.
pub(crate) fn depth_sigma(range_m: f32) -> f32 {
    DEPTH_SIGMA_PER_M2 * range_m * range_m
}

/// Hand camera: pixels, square field of view and range. It sits on the side of the hand, off
/// the fingers' closing line, and looks along the approach axis tilted in towards it, so that it
/// sees past a cube held between the fingers to the surface below.
pub const WRIST_W: usize = 48;
pub const WRIST_H: usize = 48;
const WRIST_FOV: f32 = 1.0;
const WRIST_MAX_M: f32 = 1.5;
/// Its mount on the hand (hand frame: x along the approach axis, y across the fingers) and its
/// tilt towards the approach axis.
const WRIST_AT: [f32; 3] = [0.02, 0.0, 0.07];
const WRIST_TILT: f32 = 0.23;

/// Gyro bias and white noise, rad/s.
const GYRO_BIAS: f64 = 0.003;
const GYRO_SIGMA: f64 = 0.01;
/// The wheels stand still below this rate, for this long, before the gyro's bias is measured,
/// as an average over this many of the last readings.
const STILL_RAD_S: f64 = 0.05;
const STILL_S: f64 = 0.2;
const BIAS_READINGS: f64 = 2000.0;
/// Each wheel radius as the odometry believes it, relative to the true one: a calibration
/// error that makes the odometry drift.
const WHEEL_SCALE: [f64; 2] = [1.012, 0.994];

/// A seeded Gaussian generator (SplitMix64 and Box-Muller).
#[derive(Clone, Debug)]
pub struct Noise {
    state: u64,
    spare: Option<f64>,
}

impl Noise {
    pub fn new(seed: u64) -> Self {
        Self {
            state: seed ^ 0x9e37_79b9_7f4a_7c15,
            spare: None,
        }
    }

    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Uniform in (0, 1].
    pub fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 1.0) / (1u64 << 53) as f64
    }

    /// Standard normal.
    pub fn gauss(&mut self) -> f64 {
        if let Some(s) = self.spare.take() {
            return s;
        }
        let (u, v) = (self.uniform(), self.uniform());
        let r = (-2.0 * u.ln()).sqrt();
        let (s, c) = (std::f64::consts::TAU * v).sin_cos();
        self.spare = Some(r * s);
        r * c
    }
}

/// One LiDAR scan: the scan in the sensor frame, and its returns in the world for drawing.
pub struct Scan {
    pub scan: LaserScan2d,
    pub world_points: Vec<f32>,
}

/// The LiDAR's mounting on the base, as SLAM takes it.
pub fn lidar_from_base() -> Pose2d {
    Pose2d::new(LIDAR_AT[0] as f64, LIDAR_AT[1] as f64, 0.0)
}

/// Sweeps the LiDAR once at the robot's current pose.
pub fn lidar(physics: &Physics, robot: &Robot, noise: &mut Noise, time_s: f64) -> Scan {
    let base = robot.base_pose(physics);
    let origin = base * point![LIDAR_AT[0], LIDAR_AT[1], LIDAR_AT[2]];
    let increment = std::f64::consts::TAU / LIDAR_BEAMS as f64;
    let no_return = 2.0 * LIDAR_MAX_M as f64;
    let mut ranges = Vec::with_capacity(LIDAR_BEAMS);
    let mut world_points = Vec::new();
    for i in 0..LIDAR_BEAMS {
        let a = -std::f64::consts::PI + i as f64 * increment;
        let dir = base.rotation * vector![a.cos() as f32, a.sin() as f32, 0.0];
        match physics.cast(origin, dir, LIDAR_MAX_M, VISIBLE) {
            Some((_, toi)) if toi >= LIDAR_MIN_M => {
                let r = (toi as f64 + LIDAR_SIGMA_M * noise.gauss()).max(LIDAR_MIN_M as f64);
                ranges.push(r);
                let p = origin + dir * r as f32;
                world_points.extend_from_slice(&[p.x, p.y, p.z]);
            }
            _ => ranges.push(no_return),
        }
    }
    Scan {
        scan: LaserScan2d {
            time_s,
            frame: FrameId::new("lidar"),
            angle_min_rad: -std::f64::consts::PI,
            angle_increment_rad: increment,
            range_min_m: LIDAR_MIN_M as f64,
            range_max_m: LIDAR_MAX_M as f64,
            ranges_m: ranges,
        },
        world_points,
    }
}

/// One depth image as points in the base frame (x forward, y left, z up from the chassis
/// centre), with whether each ray hit something, and the same points in the world for drawing.
#[derive(Clone, Debug)]
pub struct Depth {
    /// (x, y, z) in the base frame per pixel; a ray with no return holds its farthest point.
    pub base_points: Vec<[f32; 3]>,
    pub hit: Vec<bool>,
    /// Each pixel's colour as the camera sees it (0xRRGGBB, 0 for nothing), row-major from the top
    /// left.
    pub colors: Vec<u32>,
    /// What the robot takes each pixel for: see [`crate::perception`]. Nothing until it has looked.
    pub labels: Vec<u8>,
    /// Each pixel's range from the camera, metres (the farthest for no return).
    pub ranges: Vec<f32>,
    pub world_points: Vec<f32>,
    /// The camera's position in the base frame.
    pub origin: [f32; 3],
    /// The camera's pose in the base frame, its image size and the tangents of half its fields
    /// of view.
    pub camera: Isometry<Real>,
    pub size: [usize; 2],
    pub tan: [f32; 2],
}

impl Depth {
    /// Whether the camera looked right through base-frame point `p`: every pixel around where
    /// `p` is in the image reaches at least `beyond_m` further. False when `p` is out of view.
    pub fn sees_past(&self, p: [f32; 3], beyond_m: f32) -> bool {
        let c = self
            .camera
            .inverse_transform_point(&point![p[0], p[1], p[2]]);
        if c.x < 0.05 {
            return false;
        }
        let pixel = |along: f32, tan: f32, n: usize| {
            (((1.0 - along / (c.x * tan)) / 2.0 * n as f32) - 0.5).round() as isize
        };
        let col = pixel(c.y, self.tan[0], self.size[0]);
        let row = pixel(c.z, self.tan[1], self.size[1]);
        let [w, h] = [self.size[0] as isize, self.size[1] as isize];
        if col < 1 || row < 1 || col >= w - 1 || row >= h - 1 {
            return false;
        }
        let far = c.coords.norm() + beyond_m;
        (row - 1..=row + 1)
            .flat_map(|r| (col - 1..=col + 1).map(move |c| (r * w + c) as usize))
            .all(|i| self.ranges[i] > far)
    }
}

/// The camera's pose on the base: at [`CAMERA_AT`], looking forward and tilted down.
pub fn camera_from_base() -> Isometry<Real> {
    Isometry::new(
        vector![CAMERA_AT[0], CAMERA_AT[1], CAMERA_AT[2]],
        vector![0.0, CAMERA_TILT, 0.0],
    )
}

/// Takes one depth image at the robot's current pose.
pub fn depth(physics: &Physics, robot: &Robot, lamps: &Lamps, noise: &mut Noise) -> Depth {
    let base = robot.base_pose(physics);
    let camera = Camera {
        in_base: camera_from_base(),
        width: DEPTH_W,
        height: DEPTH_H,
        hfov: DEPTH_HFOV,
        vfov: DEPTH_VFOV,
        max_m: DEPTH_MAX_M,
    };
    camera.render(physics, &base, lamps, noise)
}

/// The hand camera's pose on the base, from the arm's joints (here read from the bodies, as the
/// joint encoders would give them).
pub fn wrist_from_base(physics: &Physics, robot: &Robot) -> Isometry<Real> {
    let mount = Isometry::new(
        vector![WRIST_AT[0], WRIST_AT[1], WRIST_AT[2]],
        vector![0.0, WRIST_TILT, 0.0],
    );
    robot.base_pose(physics).inverse() * physics.bodies[robot.links[4]].position() * mount
}

/// Takes one hand-camera image.
pub fn wrist(physics: &Physics, robot: &Robot, lamps: &Lamps, noise: &mut Noise) -> Depth {
    wrist_to(physics, robot, lamps, noise, WRIST_MAX_M)
}

/// A hand-camera image that sees as far as the head camera, for searching from above.
pub fn wrist_far(physics: &Physics, robot: &Robot, lamps: &Lamps, noise: &mut Noise) -> Depth {
    wrist_to(physics, robot, lamps, noise, DEPTH_MAX_M)
}

fn wrist_to(
    physics: &Physics,
    robot: &Robot,
    lamps: &Lamps,
    noise: &mut Noise,
    max_m: f32,
) -> Depth {
    let base = robot.base_pose(physics);
    let camera = Camera {
        in_base: wrist_from_base(physics, robot),
        width: WRIST_W,
        height: WRIST_H,
        hfov: WRIST_FOV,
        vfov: WRIST_FOV,
        max_m,
    };
    camera.render(physics, &base, lamps, noise)
}

/// A pinhole depth camera looking along its x axis (y left, z up in the image).
struct Camera {
    in_base: Isometry<Real>,
    width: usize,
    height: usize,
    hfov: f32,
    vfov: f32,
    max_m: f32,
}

impl Camera {
    fn render(
        &self,
        physics: &Physics,
        base: &Isometry<Real>,
        lamps: &Lamps,
        noise: &mut Noise,
    ) -> Depth {
        let cam = self.in_base;
        let world_cam = base * cam;
        let origin = world_cam * Point::origin();
        let n = self.width * self.height;
        let mut out = Depth {
            base_points: Vec::with_capacity(n),
            hit: Vec::with_capacity(n),
            colors: Vec::with_capacity(n),
            labels: vec![0; n],
            ranges: Vec::with_capacity(n),
            world_points: Vec::new(),
            origin: [
                cam.translation.vector.x,
                cam.translation.vector.y,
                cam.translation.vector.z,
            ],
            camera: cam,
            size: [self.width, self.height],
            tan: [(self.hfov / 2.0).tan(), (self.vfov / 2.0).tan()],
        };
        let fx = (self.hfov / 2.0).tan();
        let fy = (self.vfov / 2.0).tan();
        for row in 0..self.height {
            for col in 0..self.width {
                let u = 1.0 - 2.0 * (col as f32 + 0.5) / self.width as f32;
                let v = 1.0 - 2.0 * (row as f32 + 0.5) / self.height as f32;
                let ray_cam = vector![1.0, u * fx, v * fy].normalize();
                let dir = world_cam.rotation * ray_cam;
                let seen = physics.cast_color(origin, dir, self.max_m, VISIBLE);
                let (range, hit, color) = match seen {
                    Some((toi, rgb, normal)) => {
                        let r = toi + depth_sigma(toi) * noise.gauss() as f32;
                        (r, true, lamps.seen(rgb, normal, noise))
                    }
                    None => (self.max_m, false, 0),
                };
                let p_cam = ray_cam * range;
                let p_base = cam * Point::from(p_cam);
                out.base_points.push([p_base.x, p_base.y, p_base.z]);
                out.hit.push(hit);
                out.colors.push(color);
                out.ranges.push(range);
                if hit {
                    let p = origin + dir * range;
                    out.world_points.extend_from_slice(&[p.x, p.y, p.z]);
                }
            }
        }
        out
    }
}

/// Wheel odometry with the gyro for heading, as most indoor robots fuse them. The gyro's bias is
/// measured whenever the wheels stand still.
#[derive(Clone, Debug)]
pub struct Odometry {
    pub pose: Pose2d,
    pub distance_m: f64,
    bias: f64,
    /// The bias as measured, and from how many readings (at most [`BIAS_READINGS`]).
    measured_bias: f64,
    readings: f64,
    still_s: f64,
}

impl Odometry {
    pub fn new(seed_noise: &mut Noise) -> Self {
        Self {
            pose: Pose2d::new(0.0, 0.0, 0.0),
            distance_m: 0.0,
            bias: GYRO_BIAS
                * (if seed_noise.uniform() < 0.5 {
                    -1.0
                } else {
                    1.0
                }),
            measured_bias: 0.0,
            readings: 0.0,
            still_s: 0.0,
        }
    }

    /// Integrates one physics step: the encoders' wheel rates and the gyro's yaw rate.
    pub fn step(&mut self, physics: &Physics, robot: &Robot, noise: &mut Noise, dt: f64) {
        let rates = robot.wheel_rates(physics);
        let r = WHEEL_R as f64;
        let left = rates[0] as f64 * r * WHEEL_SCALE[0];
        let right = rates[1] as f64 * r * WHEEL_SCALE[1];
        let v = 0.5 * (left + right);
        let chassis = &physics.bodies[robot.chassis];
        let up = chassis.rotation() * Vector::z();
        let raw = chassis.angvel().dot(&up) as f64 + self.bias + GYRO_SIGMA * noise.gauss();
        if rates.iter().all(|r| (r.abs() as f64) < STILL_RAD_S) {
            self.still_s += dt;
        } else {
            self.still_s = 0.0;
        }
        // Once the base has come to rest.
        if self.still_s > STILL_S {
            self.readings = (self.readings + 1.0).min(BIAS_READINGS);
            self.measured_bias += (raw - self.measured_bias) / self.readings;
        }
        let gyro = raw - self.measured_bias;
        let yaw = self.pose.yaw_rad + 0.5 * gyro * dt;
        self.pose = Pose2d::new(
            self.pose.x_m + v * dt * yaw.cos(),
            self.pose.y_m + v * dt * yaw.sin(),
            wrap(self.pose.yaw_rad + gyro * dt),
        );
        self.distance_m += (v * dt).abs();
    }
}

/// An angle wrapped into [-π, π).
pub fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// The planar pose (x, y, yaw) of a 3D pose.
pub fn planar(p: &Isometry<Real>) -> Pose2d {
    let x = p.rotation * Vector::x();
    Pose2d::new(
        p.translation.x as f64,
        p.translation.y as f64,
        (x.y as f64).atan2(x.x as f64),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_sees_past_only_what_is_in_view_and_nearer_than_everything_around_it() {
        // Looking along x from the origin at a wall 2 m away, whose lower half is at 1 m.
        let size = [9, 9];
        let ranges = (0..81).map(|i| if i / 9 < 5 { 2.0 } else { 1.0 }).collect();
        let image = Depth {
            base_points: Vec::new(),
            hit: vec![true; 81],
            colors: vec![0; 81],
            labels: vec![0; 81],
            ranges,
            world_points: Vec::new(),
            origin: [0.0; 3],
            camera: Isometry::identity(),
            size,
            tan: [0.5, 0.5],
        };
        assert!(image.sees_past([1.0, 0.0, 0.25], 0.15));
        // Nothing seen beyond it by enough, a nearer thing next to it, behind, out of view.
        assert!(!image.sees_past([1.9, 0.0, 0.5], 0.15));
        assert!(!image.sees_past([1.0, 0.0, 0.0], 0.15));
        assert!(!image.sees_past([-1.0, 0.0, 0.25], 0.15));
        assert!(!image.sees_past([1.0, 2.0, 0.25], 0.15));
    }
}
