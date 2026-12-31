//! The drone and its sensors: a [`MultirotorFlight`] body (RNE's bounded
//! position-velocity-acceleration cascade with a tilting attitude), a
//! forward stereo camera pitched down, an IMU, and optionally the visloc-rs
//! server estimating its pose from them.
//!
//! The flight steps at 200 Hz. The IMU is the body's specific force,
//! `R^T (a + g)`, and its rate, from consecutive attitudes, with 113's
//! noise. The cameras render the stage at 20 Hz (640x480, 1.2 rad vertical
//! field of view, 6 cm baseline, pitched [`PITCH_RAD`] down, 10 cm ahead of
//! the body centre). cam0's depth (exact, the render's) is the drone's depth
//! camera, up to `range_m`.
//!
//! With `--visloc SERVER DIR` each frame goes to visloc-rs
//! `basalt_vio_stream_server` with the IMU since the last one (as example
//! 164 does), and its corrected pose is the drone's estimate; without it the
//! estimate is the truth; with `--simulate` both the pictures and the
//! estimate are stand-ins ([`crate::simulated`]). `DIR` gets the run as a
//! `EuRoC` tree with `preview_rgb/cam0` and `preview_depth/cam0` every third
//! frame and the true trajectory in the VIO world's convention
//! (`slam/trajectory_truth.tum`), so `tools/visual_active_slam_tsdf.py` takes
//! it (a simulated run has the true trajectory only).
//!
//! Frames: RNE's world is Y up; the body is x forward, y up, z right
//! (`Quat::from_rotation_y(yaw)` turns it); the VIO world is gravity-aligned
//! at the first frame, x forward, y left, z up, at the body's start.

use crate::air::Gusts;
use crate::map3d::CameraModel;
use crate::scale::{scale, Scale};
use crate::simulated::{gaussian, Estimator, Simulation, FRAMES_PER_PICTURE, MATCH_INLIERS};
use crate::world::Stage;
use rne_core::SimDuration;
use rne_ecs::{spawn_named, Entity, World};
use rne_math::{Quat, Seconds, Vec3};
use rne_physics::RigidBody;
use rne_render::{Camera, RenderBackend};
use rne_render_wgpu::WgpuRenderBackend;
use rne_robot::{command_multirotor, multirotor_flight, MultirotorFlight};
use rne_world::Transform3;
use rne_world::WorldRandom;
use std::fmt::Write as _;
use std::fs;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

const WIDTH: u32 = 640;
const HEIGHT: u32 = 480;
const FOV_Y_RAD: f64 = 1.2;
pub(crate) const PITCH_RAD: f64 = 0.35;
const CAMERA_FORWARD_M: f64 = 0.10;
const IMU_DT_S: f64 = 0.005;
const IMU_DT_NS: i64 = 5_000_000;
const IMU_PER_FRAME: u64 = 10;
const PREVIEW_EVERY: u64 = 3;
/// The IMU's noise in one sample (m/s^2, rad/s). It has no bias.
const ACCEL_NOISE: f64 = 0.016;
const GYRO_NOISE: f64 = 0.000_282;
/// How fast visloc-rs is told its biases may wander (per root second):
/// hardly, for they do not.
const ACCEL_BIAS_WALK: f64 = 1e-5;
const GYRO_BIAS_WALK: f64 = 1e-7;
/// The drone rests on its pad with the IMU on this long before the first
/// image (10.1 s): visloc-rs levels its first pose and takes the biases from
/// the mean of 10 s. With 0.5 s the gyro's bias is good to 3e-5 rad/s only,
/// and the heading turns by 0.4 degrees in a flight of 240 s.
const REST_TICKS: u64 = 2020;
pub(crate) const REST_S: f64 = REST_TICKS as f64 * IMU_DT_S;
const GRAVITY: f64 = 9.81;

/// The drone's camera as the planner sees it.
pub(crate) fn camera_model() -> CameraModel {
    CameraModel {
        offset: Vec3::new(CAMERA_FORWARD_M, 0.0, -0.5 * scale().baseline_m),
        pitch_rad: PITCH_RAD,
        focal_px: (f64::from(HEIGHT) / 2.0) / (FOV_Y_RAD / 2.0).tan(),
        width: WIDTH,
        height: HEIGHT,
    }
}

/// Velocity the flight controller asks for per metre off its target.
pub(crate) const POSITION_GAIN_S_INV: f64 = 1.2;

/// An indoor drone: slow, gentle, and quick to stop.
fn flight() -> MultirotorFlight {
    MultirotorFlight {
        max_horizontal_speed_m_s: scale().speed_m_s,
        max_climb_speed_m_s: scale().climb_m_s,
        max_acceleration_m_s2: scale().acceleration_m_s2,
        max_yaw_rate_rad_s: scale().yaw_rate_rad_s,
        max_tilt_rad: scale().tilt_rad,
        position_gain_s_inv: POSITION_GAIN_S_INV,
        velocity_gain_s_inv: 3.0,
        attitude_response_s: 0.1,
        ..MultirotorFlight::default()
    }
}

struct Server {
    child: Child,
    to: BufWriter<ChildStdin>,
    from: BufReader<ChildStdout>,
}

impl Server {
    /// Sends one message and reads the server's one-line answer.
    fn ask(&mut self, message: &str) -> String {
        self.to
            .write_all(message.as_bytes())
            .and_then(|()| self.to.flush())
            .expect("send to the visloc-rs server");
        let mut line = String::new();
        self.from
            .read_line(&mut line)
            .expect("read the visloc-rs server");
        line
    }
}

/// A frame another drone can match its own against: cam0's image and
/// depth, and where this drone's estimate had the body then.
#[derive(Clone, Debug)]
pub(crate) struct Snapshot {
    pub(crate) t: i64,
    pub(crate) cam0: PathBuf,
    pub(crate) depth: PathBuf,
    pub(crate) estimate: Transform3,
    /// Where it was: only a simulated match may use it.
    pub(crate) truth: Transform3,
}

/// Where a drone's estimate comes from.
#[derive(Clone, Copy)]
pub(crate) enum Source<'a> {
    /// The true pose.
    Truth,
    /// The visloc-rs server at this path, with more options.
    Visloc(&'a str, &'a [String]),
    /// A stand-in for the server and the renderer.
    Simulated(&'a Simulation),
}

/// A match of this drone's newest frame to another's [`Snapshot`]: the
/// frame's time, this camera's pose in the other camera's frame (`OpenCV`
/// axes), and the inliers.
pub(crate) struct PeerMatch {
    pub(crate) t: i64,
    pub(crate) translation: Vec3,
    pub(crate) rotation: Quat,
    pub(crate) inliers: usize,
}

/// Contacts closer together than this (s) count as one collision.
const CONTACT_GAP_S: f64 = 1.0;

/// What the depth camera saw in the last frame, in the world: with the
/// true pose (for scoring) and with the estimate (for the map).
pub(crate) struct DepthFrame {
    pub(crate) points_true: Vec<Vec3>,
    pub(crate) origin_est: Vec3,
    pub(crate) points_est: Vec<Vec3>,
    /// Whether the image around each point has texture a tracker can use.
    pub(crate) textured: Vec<bool>,
    /// How much of the image (0 to 1) has that texture.
    pub(crate) textured_share: f64,
    /// Where the camera saw nothing in range: ends of rays through free
    /// space, with the estimate.
    pub(crate) misses_est: Vec<Vec3>,
}

pub(crate) struct Rig {
    world: World,
    drone: Entity,
    /// The renderer, except in a simulated flight.
    backend: Option<WgpuRenderBackend>,
    camera: Camera,
    rng: WorldRandom,
    tick: u64,
    dir: PathBuf,
    server: Option<Server>,
    simulated: Option<Estimator>,
    start: Transform3,
    last_rotation: Quat,
    imu_lines: String,
    cam_csv: String,
    imu_csv: String,
    gt_tum: String,
    truth_tum: String,
    estimate: Transform3,
    errors: Vec<f64>,
    frames: Vec<DepthFrame>,
    pub(crate) collisions: usize,
    /// Where each collision happened.
    pub(crate) contacts: Vec<Vec3>,
    /// The tick of the last step that touched the stage.
    last_contact: Option<u64>,
    /// The direction the drone was moving in when it last bumped into
    /// something, until [`Rig::take_bump`] (what a flight controller feels
    /// as a jolt in the accelerometer).
    bump: Option<Vec3>,
    air: Gusts,
    pub(crate) corrections: usize,
    /// The newest frame's time, and the newest frame with a saved depth
    /// image until [`Rig::take_snapshot`].
    frame_t: i64,
    snapshot: Option<Snapshot>,
}

/// The VIO world's axes (x forward, y left, z up) in the start body's
/// (x forward, y up, z right).
fn vio_to_body() -> Quat {
    Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2)
}

impl Rig {
    /// Drone `id` resting at `pad` facing `yaw`; `source` gives its
    /// estimate, and `air` what it flies through.
    pub(crate) fn new(
        id: usize,
        stage: &Stage,
        pad: Vec3,
        yaw: f64,
        dir: &Path,
        source: Source,
        air: Gusts,
    ) -> Self {
        let subs: &[&str] = match source {
            Source::Simulated(_) => &["slam"],
            _ => &[
                "mav0/cam0/data",
                "mav0/cam1/data",
                "mav0/imu0",
                "preview_rgb/cam0",
                "preview_depth/cam0",
                "slam",
            ],
        };
        for sub in subs {
            fs::create_dir_all(dir.join(sub)).expect("create the run directory");
        }
        fs::write(dir.join("visloc_calib.json"), calibration()).expect("write the calibration");
        let mut world = World::new();
        let drone = spawn_named(&mut world, "drone");
        let mut body = flight();
        body.yaw_rad = yaw;
        body.target_yaw_rad = yaw;
        body.target_position_m = pad;
        let start = Transform3::from_translation_rotation(pad, Quat::from_rotation_y(yaw));
        world
            .entity_mut(drone)
            .insert((body, start, RigidBody::default()));
        let (server, simulated) = match source {
            Source::Truth => (None, None),
            Source::Visloc(path, extra) => (Some(start_server(path, extra, dir)), None),
            Source::Simulated(simulation) => {
                (None, Some(Estimator::new(simulation.clone(), id, start)))
            }
        };
        let mut rig = Self {
            world,
            drone,
            backend: simulated
                .is_none()
                .then(|| WgpuRenderBackend::new().expect("wgpu")),
            camera: Camera {
                far_m: scale().far_m,
                ..Camera::new(WIDTH, HEIGHT, FOV_Y_RAD)
            },
            rng: WorldRandom::new(0x0d_0e_e5 + id as u64),
            tick: 0,
            dir: dir.to_path_buf(),
            server,
            simulated,
            start,
            last_rotation: start.rotation,
            imu_lines: String::new(),
            cam_csv: String::from("#timestamp [ns],filename\n"),
            imu_csv: String::from(
                "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],\
                 a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n",
            ),
            gt_tum: String::new(),
            truth_tum: String::from("# timestamp tx ty tz qx qy qz qw\n"),
            estimate: start,
            errors: Vec::new(),
            frames: Vec::new(),
            collisions: 0,
            contacts: Vec::new(),
            last_contact: None,
            bump: None,
            air,
            corrections: 0,
            frame_t: 0,
            snapshot: None,
        };
        for tick in 0..=REST_TICKS {
            rig.tick = tick;
            rig.imu(Vec3::ZERO, Vec3::new(0.0, GRAVITY, 0.0));
        }
        rig.render(stage, &[]);
        rig
    }

    pub(crate) fn time_s(&self) -> f64 {
        self.tick as f64 * IMU_DT_S
    }

    pub(crate) fn truth(&self) -> Transform3 {
        *self
            .world
            .get::<Transform3>(self.drone)
            .expect("drone pose")
    }

    pub(crate) fn velocity(&self) -> Vec3 {
        self.world
            .get::<MultirotorFlight>(self.drone)
            .expect("flight")
            .velocity_m_s
    }

    /// The pose the drone plans on.
    pub(crate) const fn estimate(&self) -> Transform3 {
        self.estimate
    }

    /// The estimate's heading (RNE's sense).
    pub(crate) fn estimate_yaw(&self) -> f64 {
        let x = self.estimate.rotation * Vec3::X;
        (-x.z).atan2(x.x)
    }

    /// The last contact was the legs landing, not a collision.
    pub(crate) fn touched_down(&mut self) {
        if self.contacts.pop().is_some() {
            self.collisions -= 1;
        }
    }

    /// Whether the drone is pressing on something: touched it within the
    /// last tenth of a second.
    pub(crate) fn in_contact(&self) -> bool {
        let recent = (0.1 / IMU_DT_S) as u64;
        self.last_contact.is_some_and(|t| self.tick <= t + recent)
    }

    /// The direction of the last bump since the last call, if any.
    pub(crate) fn take_bump(&mut self) -> Option<Vec3> {
        self.bump.take()
    }

    /// Takes the depth camera's frames since the last call.
    pub(crate) fn take_frames(&mut self) -> Vec<DepthFrame> {
        std::mem::take(&mut self.frames)
    }

    /// Climbs and sinks at most `climb_m_s` from now on.
    pub(crate) fn limit_climb(&mut self, climb_m_s: f64) {
        if let Some(mut flight) = self.world.get_mut::<MultirotorFlight>(self.drone) {
            flight.max_climb_speed_m_s = climb_m_s;
        }
    }

    /// Flies for `dt` towards `target` (in the estimate's frame: the offset
    /// from the estimate is applied to the true body, as a flight controller
    /// on the estimate would) facing `yaw`. A sphere of `radius` touching
    /// the stage stops the drone where it was (a collision). The cameras
    /// see the other drones at `others` (true body position and rotation).
    pub(crate) fn fly(
        &mut self,
        stage: &Stage,
        target: Vec3,
        yaw: f64,
        dt: f64,
        radius: f64,
        others: &[(Vec3, Quat)],
    ) {
        let steps = (dt / IMU_DT_S).round() as usize;
        let dt_step = SimDuration::from_seconds(Seconds::new(IMU_DT_S));
        for _ in 0..steps {
            let truth = self.truth();
            // The controller closes its loop on the estimate.
            let true_target = truth.translation + (target - self.estimate.translation);
            let yaw_offset = crate::map3d::wrap(yaw - self.estimate_yaw());
            let truth_yaw = {
                let x = truth.rotation * Vec3::X;
                (-x.z).atan2(x.x)
            };
            let _ = command_multirotor(
                &mut self.world,
                self.drone,
                true_target,
                truth_yaw + yaw_offset,
            );
            let air = self.air.step(IMU_DT_S);
            self.world.entity_mut(self.drone).insert(air);
            let before = self.truth();
            let velocity_before = self.velocity();
            multirotor_flight(&mut self.world, dt_step);
            let mut after = self.truth();
            let mut acceleration = (self.velocity() - velocity_before) / IMU_DT_S;
            // The flight moves by its new velocity for the whole step; under
            // the constant acceleration the IMU reports, it moves by the mean.
            after.translation =
                before.translation + (velocity_before + self.velocity()) * (0.5 * IMU_DT_S);
            if stage.collides(after.translation, radius)
                && !stage.collides(before.translation, radius)
            {
                // One collision per contact, not per blocked step: a drone
                // pushed back and pressing on again is the same collision.
                let gap = (CONTACT_GAP_S / IMU_DT_S) as u64;
                if self.last_contact.is_none_or(|last| self.tick > last + gap) {
                    self.collisions += 1;
                    self.contacts.push(after.translation);
                    let moved = after.translation - before.translation;
                    let direction = if moved.length() > 1e-6 {
                        moved
                    } else {
                        velocity_before
                    };
                    self.bump = Some(direction.normalize_or_zero());
                }
                self.last_contact = Some(self.tick);
                after.translation = before.translation;
                acceleration = -velocity_before / IMU_DT_S;
                let mut flight = *self
                    .world
                    .get::<MultirotorFlight>(self.drone)
                    .expect("flight");
                flight.velocity_m_s = Vec3::ZERO;
                self.world.entity_mut(self.drone).insert(flight);
            }
            self.world.entity_mut(self.drone).insert(after);
            let (omega, force) = rate_and_force(self.last_rotation, after.rotation, acceleration);
            self.last_rotation = after.rotation;
            self.tick += 1;
            self.imu(omega, force);
            if self.tick.is_multiple_of(IMU_PER_FRAME) {
                self.render(stage, others);
            }
        }
    }

    fn imu(&mut self, omega: Vec3, force: Vec3) {
        if self.simulated.is_some() {
            return;
        }
        let t = self.tick as i64 * IMU_DT_NS;
        let w = [omega.x, omega.y, omega.z];
        let a = [force.x, force.y, force.z];
        let mut fields = [0.0; 6];
        for i in 0..3 {
            fields[i] = w[i] + GYRO_NOISE * gaussian(&mut self.rng);
            fields[3 + i] = a[i] + ACCEL_NOISE * gaussian(&mut self.rng);
        }
        let text = fields
            .iter()
            .map(|v| format!("{v:.9}"))
            .collect::<Vec<_>>()
            .join(" ");
        let _ = writeln!(self.imu_lines, "I {t} {text}");
        let _ = writeln!(self.imu_csv, "{t},{}", text.replace(' ', ","));
    }

    /// The pose in the renderer's convention of a camera `lateral` metres to
    /// the right of the body truly at `truth`.
    fn view(truth: Transform3, lateral: f64) -> rne_math::Transform3 {
        let local = Transform3::from_translation_rotation(
            Vec3::new(CAMERA_FORWARD_M, 0.0, lateral),
            Quat::from_rotation_z(-PITCH_RAD) * Quat::from_rotation_y(-std::f64::consts::FRAC_PI_2),
        );
        let world = truth.mul_transform(&local);
        rne_math::Transform3::from_translation_rotation(world.translation, world.rotation)
    }

    /// Renders the stereo pair at the true pose, sends it to the server (if
    /// any) and keeps cam0's depth.
    fn render(&mut self, stage: &Stage, others: &[(Vec3, Quat)]) {
        if self.simulated.is_some() {
            self.render_simulated();
            return;
        }
        let scene = stage.scene_at(self.time_s(), others);
        let scene = scene.as_ref();
        let t = self.tick as i64 * IMU_DT_NS;
        let truth = self.truth();
        let name = format!("{t}.png");
        let mut depth = Vec::new();
        let mut texture = Vec::new();
        let mut preview = false;
        for (side, lateral) in [
            ("cam0", -0.5 * scale().baseline_m),
            ("cam1", 0.5 * scale().baseline_m),
        ] {
            if side == "cam1" && self.server.is_none() {
                continue;
            }
            let pass = self
                .backend
                .as_mut()
                .expect("a renderer")
                .render_scene_camera(
                    &self.camera,
                    &Self::view(truth, lateral),
                    scene,
                    scale().sky_rgba,
                )
                .expect("render the camera");
            if self.server.is_some() {
                write_gray_png(
                    &self.dir.join(format!("mav0/{side}/data/{name}")),
                    &pass.color.rgba8,
                );
            }
            if side == "cam0" {
                depth.clone_from(&pass.depth.depth_m);
                texture = texture_mask(&pass.color.rgba8, WIDTH, TEXTURE);
                if (self.tick / IMU_PER_FRAME).is_multiple_of(PREVIEW_EVERY) {
                    write_rgb_png(
                        &self.dir.join(format!("preview_rgb/cam0/{name}")),
                        &pass.color.rgba8,
                    );
                    write_depth_png(
                        &self.dir.join(format!("preview_depth/cam0/{name}")),
                        &pass.depth.depth_m,
                    );
                    preview = true;
                }
            }
        }
        let _ = writeln!(self.cam_csv, "{t},{name}");
        self.log_truth(t, truth);
        if self.server.is_some() {
            self.exchange(t, &name);
            self.frame_t = t;
            if preview {
                self.snapshot = Some(Snapshot {
                    t,
                    cam0: self.dir.join(format!("mav0/cam0/data/{name}")),
                    depth: self.dir.join(format!("preview_depth/cam0/{name}")),
                    estimate: self.estimate,
                    truth,
                });
            }
        } else {
            self.estimate = truth;
        }
        self.errors
            .push((self.estimate.translation - truth.translation).length());
        self.keep_depth(truth, &depth, &texture, 1);
    }

    /// The frame of a simulated flight: the estimate, and now and then a
    /// picture.
    fn render_simulated(&mut self) {
        let t = self.tick as i64 * IMU_DT_NS;
        let truth = self.truth();
        self.log_truth(t, truth);
        let simulated = self.simulated.as_mut().expect("a simulated flight");
        self.estimate = simulated.step(t, truth, self.estimate);
        self.frame_t = t;
        self.errors
            .push((self.estimate.translation - truth.translation).length());
        let frame = self.tick / IMU_PER_FRAME;
        if frame.is_multiple_of(PREVIEW_EVERY) {
            self.snapshot = Some(Snapshot {
                t,
                cam0: PathBuf::new(),
                depth: PathBuf::new(),
                estimate: self.estimate,
                truth,
            });
        }
        if frame.is_multiple_of(FRAMES_PER_PICTURE) {
            let view = Self::view(truth, -0.5 * scale().baseline_m);
            let camera = Camera {
                far_m: scale().far_m,
                ..Camera::new(WIDTH / SMALLER, HEIGHT / SMALLER, FOV_Y_RAD)
            };
            let picture = simulated
                .simulation
                .picture(&camera, &view, scale().sky_rgba);
            let texture = texture_mask(&picture.color.rgba8, camera.width, SMALL_TEXTURE);
            self.keep_depth(truth, &picture.depth.depth_m, &texture, SMALLER);
        }
    }

    /// The true pose at frame `t`, for `gt.tum` and `slam/trajectory_truth.tum`.
    fn log_truth(&mut self, t: i64, truth: Transform3) {
        let q = truth.rotation;
        let p = truth.translation;
        let _ = writeln!(
            self.gt_tum,
            "{t} {} {} {} {} {} {} {}",
            p.x, p.y, p.z, q.x, q.y, q.z, q.w
        );
        // The truth in the VIO world's convention, for the TSDF tool.
        let (tv, qv) = self.to_vio(truth);
        let _ = writeln!(
            self.truth_tum,
            "{} {} {} {} {} {} {} {}",
            t as f64 * 1e-9,
            tv.x,
            tv.y,
            tv.z,
            qv.x,
            qv.y,
            qv.z,
            qv.w
        );
    }

    /// Keeps what the depth camera at the body truly at `truth` saw, in
    /// images `smaller` times smaller than the camera's.
    fn keep_depth(&mut self, truth: Transform3, depth: &[f32], texture: &[bool], smaller: u32) {
        let model = camera_model();
        let (origin_true, rot_true) = model.pose_of(truth);
        let (origin_est, rot_est) = model.pose_of(self.estimate);
        let (local, textured, misses) = back_project(depth, texture, &model, smaller);
        let textured_share =
            texture.iter().filter(|t| **t).count() as f64 / texture.len().max(1) as f64;
        self.frames.push(DepthFrame {
            points_true: local.iter().map(|p| origin_true + rot_true * *p).collect(),
            origin_est,
            points_est: local.iter().map(|p| origin_est + rot_est * *p).collect(),
            textured,
            textured_share,
            misses_est: misses.iter().map(|p| origin_est + rot_est * *p).collect(),
        });
    }

    /// A body pose in the VIO world.
    fn to_vio(&self, body: Transform3) -> (Vec3, Quat) {
        let to = vio_to_body().inverse() * self.start.rotation.inverse();
        (
            to * (body.translation - self.start.translation),
            (to * body.rotation).normalize(),
        )
    }

    fn exchange(&mut self, t: i64, name: &str) {
        let server = self.server.as_mut().expect("server");
        let cam = |side: &str| self.dir.join(format!("mav0/{side}/data/{name}"));
        let message = format!(
            "{}F {t} {} {}\n",
            std::mem::take(&mut self.imu_lines),
            cam("cam0").display(),
            cam("cam1").display()
        );
        server
            .to
            .write_all(message.as_bytes())
            .and_then(|()| server.to.flush())
            .expect("send a frame to the visloc-rs server");
        let mut line = String::new();
        server
            .from
            .read_line(&mut line)
            .expect("read the visloc-rs server");
        let v: Vec<f64> = line
            .split_whitespace()
            .skip(2)
            .map(|f| f.parse().expect("server pose"))
            .collect();
        assert!(v.len() == 16, "visloc-rs server: {line:?} (see server.log)");
        let p = Vec3::new(v[0], v[1], v[2]);
        let q = Quat::from_xyzw(v[3], v[4], v[5], v[6]).normalize();
        let from = self.start.rotation * vio_to_body();
        self.estimate = Transform3::from_translation_rotation(
            self.start.translation + from * p,
            (from * q).normalize(),
        );
        self.corrections = v[15] as usize;
    }

    /// The newest frame with a depth image since the last call.
    pub(crate) fn take_snapshot(&mut self) -> Option<Snapshot> {
        self.snapshot.take()
    }

    /// Matches the newest cam0 image to another drone's snapshot (the
    /// server's `M`), searching near where `guess` (this camera in the
    /// other's frame, from the estimates) puts it; `None` without a server
    /// or a match.
    pub(crate) fn match_peer(&mut self, peer: &Snapshot, guess: (Vec3, Quat)) -> Option<PeerMatch> {
        if let Some(simulated) = self.simulated.as_mut() {
            let (translation, rotation) = simulated.match_to(&camera_model(), peer.truth)?;
            return Some(PeerMatch {
                t: self.frame_t,
                translation,
                rotation,
                inliers: MATCH_INLIERS,
            });
        }
        let query = self
            .dir
            .join(format!("mav0/cam0/data/{}.png", self.frame_t));
        let (t, q) = guess;
        let line = self.server.as_mut()?.ask(&format!(
            "M {} {} {} {} {} {} {} {} {} {}\n",
            query.display(),
            peer.cam0.display(),
            peer.depth.display(),
            t.x,
            t.y,
            t.z,
            q.x,
            q.y,
            q.z,
            q.w
        ));
        let v: Vec<f64> = line
            .split_whitespace()
            .skip(1)
            .map(|f| f.parse().expect("server match"))
            .collect();
        (v.len() == 8 && v[0] >= 1.0).then(|| PeerMatch {
            t: self.frame_t,
            translation: Vec3::new(v[1], v[2], v[3]),
            rotation: Quat::from_xyzw(v[4], v[5], v[6], v[7]).normalize(),
            inliers: v[0] as usize,
        })
    }

    /// Appends a match to `DIR/meetings.txt`, for solving every drone's
    /// map together after the flight: this frame's time, the other drone
    /// (from 1), its frame's time, this camera in that camera's frame
    /// (`OpenCV` axes) as `tx ty tz qx qy qz qw`, the inliers, and whether
    /// the match passed the gate.
    pub(crate) fn log_match(&self, peer: usize, peer_t: i64, found: &PeerMatch, kept: bool) {
        let (p, q) = (found.translation, found.rotation);
        let line = format!(
            "{} {} {peer_t} {} {} {} {} {} {} {} {} {}\n",
            found.t,
            peer + 1,
            p.x,
            p.y,
            p.z,
            q.x,
            q.y,
            q.z,
            q.w,
            found.inliers,
            u8::from(kept)
        );
        let path = self.dir.join("meetings.txt");
        let mut file = fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .expect("open meetings.txt");
        file.write_all(line.as_bytes()).expect("write meetings.txt");
    }

    /// Tells the server where the body was at frame `t` (the server's `A`),
    /// with the position (m) and yaw (degrees) noise; whether it took it.
    pub(crate) fn add_prior(
        &mut self,
        t: i64,
        body: Transform3,
        sigma_m: f64,
        sigma_deg: f64,
    ) -> bool {
        if let Some(simulated) = self.simulated.as_mut() {
            self.estimate = simulated.correct(t, body, self.estimate);
            return true;
        }
        let (p, q) = self.to_vio(body);
        let Some(server) = self.server.as_mut() else {
            return false;
        };
        let line = server.ask(&format!(
            "A {t} {sigma_m} {sigma_deg} {} {} {} {} {} {} {}\n",
            p.x, p.y, p.z, q.x, q.y, q.z, q.w
        ));
        line.trim() == "A ok"
    }

    /// Mean and largest estimate error so far (m).
    pub(crate) fn error(&self) -> (f64, f64) {
        let n = self.errors.len().max(1) as f64;
        (
            self.errors.iter().sum::<f64>() / n,
            self.errors.iter().copied().fold(0.0, f64::max),
        )
    }

    /// In a simulated flight, the mean error a joint solve should leave (m).
    pub(crate) fn solved_error_m(&self) -> Option<f64> {
        self.simulated.as_ref().map(Estimator::solved_error_m)
    }

    /// Ends the run: the server's final optimization and the manifests.
    pub(crate) fn finish(mut self) {
        if let Some(mut server) = self.server.take() {
            let _ = server.to.write_all(b"Q\n");
            let _ = server.to.flush();
            drop(server.to);
            let status = server.child.wait().expect("wait for the visloc-rs server");
            assert!(status.success(), "visloc-rs server failed (see server.log)");
        }
        fs::write(self.dir.join("gt.tum"), &self.gt_tum).expect("write the ground truth");
        fs::write(self.dir.join("slam/trajectory_truth.tum"), &self.truth_tum)
            .expect("write the true trajectory");
        if self.simulated.is_some() {
            return;
        }
        for side in ["cam0", "cam1"] {
            fs::write(
                self.dir.join(format!("mav0/{side}/data.csv")),
                &self.cam_csv,
            )
            .expect("write a camera manifest");
        }
        fs::write(self.dir.join("mav0/imu0/data.csv"), &self.imu_csv).expect("write the IMU");
    }
}

impl CameraModel {
    /// The camera's centre and rotation (`OpenCV`) for a body pose.
    pub(crate) fn pose_of(&self, body: Transform3) -> (Vec3, Quat) {
        (
            body.translation + body.rotation * self.offset,
            body.rotation * self.body_from_camera(),
        )
    }

    /// The body pose whose camera is at `centre` turned by `rotation`
    /// ([`CameraModel::pose_of`] backwards).
    pub(crate) fn body_of(&self, centre: Vec3, rotation: Quat) -> Transform3 {
        let body = (rotation * self.body_from_camera().inverse()).normalize();
        Transform3::from_translation_rotation(centre - body * self.offset, body)
    }
}

/// Camera-frame (`OpenCV`) points for every 4th pixel with depth in range,
/// whether each sits on texture (see [`texture_mask`]), and, where
/// `clear_misses`, the pixels that saw nothing in range (the sky, or far
/// away) as points at the range: space the camera saw through. Of images
/// `smaller` times smaller than the camera's, as many pixels.
fn back_project(
    depth: &[f32],
    texture: &[bool],
    model: &CameraModel,
    smaller: u32,
) -> (Vec<Vec3>, Vec<bool>, Vec<Vec3>) {
    let (width, height) = ((WIDTH / smaller) as usize, (HEIGHT / smaller) as usize);
    let (cx, cy) = (width as f64 / 2.0, height as f64 / 2.0);
    let focal_px = model.focal_px / f64::from(smaller);
    let step = 4 / smaller as usize;
    let range = scale().range_m;
    let mut points = Vec::new();
    let mut textured = Vec::new();
    let mut misses = Vec::new();
    for v in (0..height).step_by(step) {
        for u in (0..width).step_by(step) {
            let i = v * width + u;
            let d = f64::from(depth[i]);
            let ray = Vec3::new(
                (u as f64 + 0.5 - cx) / focal_px,
                (v as f64 + 0.5 - cy) / focal_px,
                1.0,
            );
            if d > 0.05 && d <= range {
                points.push(ray * d);
                textured.push(texture.get(i).copied().unwrap_or(false));
            } else if scale().clear_misses && !(d > 0.0 && d <= 0.05) {
                misses.push(ray.normalize() * range);
            }
        }
    }
    (points, textured, misses)
}

/// What counts as texture.
#[derive(Clone, Copy)]
struct Texture {
    /// Mean intensity gradient (|dx| + |dy|, 0–255 grey levels) over a window
    /// at or above which a pixel counts as textured: edges and grain pass,
    /// blank walls do not.
    gradient: f64,
    /// Half the side of that window (px).
    half_window_px: usize,
}
const TEXTURE: Texture = Texture {
    gradient: 2.0,
    half_window_px: 4,
};
/// The simulated camera's pictures are this many times smaller. The ray
/// tracer takes a pixel's centre and not its mean, which makes them rougher:
/// with this gradient they are textured where the renderer's are, on 95% of
/// the pixels of 40 views of the city.
const SMALLER: u32 = 2;
const SMALL_TEXTURE: Texture = Texture {
    gradient: 5.0,
    half_window_px: 2,
};

/// Which pixels of an RGBA image sit on texture a feature tracker can
/// follow.
fn texture_mask(rgba: &[u8], width: u32, look: Texture) -> Vec<bool> {
    let w = width as usize;
    let h = rgba.len() / (4 * w);
    let grey = |x: usize, y: usize| {
        let p = &rgba[4 * (y * w + x)..];
        0.299 * f64::from(p[0]) + 0.587 * f64::from(p[1]) + 0.114 * f64::from(p[2])
    };
    // An integral image of the gradient, one row and column of padding.
    let mut sum = vec![0.0; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row = 0.0;
        for x in 0..w {
            let g = grey(x, y);
            let dx = if x + 1 < w {
                (grey(x + 1, y) - g).abs()
            } else {
                0.0
            };
            let dy = if y + 1 < h {
                (grey(x, y + 1) - g).abs()
            } else {
                0.0
            };
            row += dx + dy;
            sum[(y + 1) * (w + 1) + x + 1] = sum[y * (w + 1) + x + 1] + row;
        }
    }
    let r = look.half_window_px;
    let mut mask = vec![false; w * h];
    for y in 0..h {
        let (y0, y1) = (y.saturating_sub(r), (y + r + 1).min(h));
        for x in 0..w {
            let (x0, x1) = (x.saturating_sub(r), (x + r + 1).min(w));
            let total = sum[y1 * (w + 1) + x1] - sum[y0 * (w + 1) + x1] - sum[y1 * (w + 1) + x0]
                + sum[y0 * (w + 1) + x0];
            mask[y * w + x] = total / ((y1 - y0) * (x1 - x0)) as f64 >= look.gradient;
        }
    }
    mask
}

/// The server's options for its own loops at this scale.
fn loop_options(scale: &Scale) -> Vec<String> {
    [
        ("--loop-depth", scale.loop_depth_m),
        ("--loop-pointwise", scale.loop_pointwise_deg),
        ("--loop-sigma-scale", scale.loop_sigma_scale),
        ("--loop-tilt", scale.loop_tilt_deg),
        ("--loop-yaw", scale.loop_yaw_deg),
        ("--odometry-yaw-sigma", scale.odometry_yaw_sigma_deg),
    ]
    .into_iter()
    .filter_map(|(name, value)| Some([name.to_string(), value?.to_string()]))
    .flatten()
    .collect()
}

/// `extra`: more of the server's options (`--odometry-sigma` with `--meet`).
fn start_server(server: &str, extra: &[String], dir: &Path) -> Server {
    let config = std::env::var("VISLOC_CONFIG").unwrap_or_else(|_| {
        Path::new(server)
            .ancestors()
            .nth(4)
            .map(|root| root.join("configs/basalt/variants/accurate_imu/config.json"))
            .expect("set VISLOC_CONFIG to visloc-rs's Basalt config")
            .display()
            .to_string()
    });
    let mut child = Command::new(server)
        .arg("--calibration")
        .arg(dir.join("visloc_calib.json"))
        .arg("--config")
        .arg(&config)
        .arg("--out-dir")
        .arg(dir.join("slam"))
        .arg("--save-map")
        .arg(dir.join("map"))
        // Correct the answers on every accepted loop (a 4-DoF pose graph)
        // rather than when the background optimization merges, a minute
        // later at this map size.
        .arg("--pose-graph")
        .args(loop_options(scale()))
        // It starts from rest; without this the first window's velocity is
        // free, and over plain ground the images throw it half a metre off.
        .arg("--static-hold")
        .args(scale().moving_tracks.then_some("--moving-tracks"))
        .args(extra)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::from(
            fs::File::create(dir.join("server.log")).expect("create the server log"),
        ))
        .spawn()
        .expect("start the visloc-rs server");
    Server {
        to: BufWriter::new(child.stdin.take().expect("server stdin")),
        from: BufReader::new(child.stdout.take().expect("server stdout")),
        child,
    }
}

/// The cameras' calibration: pinhole (double-sphere with xi = alpha = 0),
/// 200 Hz IMU in the body frame.
fn calibration() -> String {
    let model = camera_model();
    // Pixel (0, 0) is the first pixel's centre to visloc-rs, so the image's
    // centre is half a pixel before the middle of the size.
    let (cx, cy) = (0.5 * f64::from(WIDTH - 1), 0.5 * f64::from(HEIGHT - 1));
    let f = model.focal_px;
    let q = model.body_from_camera();
    let cam = |pz: f64| {
        format!(
            r#"{{"px": {CAMERA_FORWARD_M}, "py": 0.0, "pz": {pz}, "qx": {}, "qy": {}, "qz": {}, "qw": {}}}"#,
            q.x, q.y, q.z, q.w
        )
    };
    let intrinsics = format!(
        r#"{{"camera_type": "ds", "intrinsics": {{"fx": {f}, "fy": {f}, "cx": {cx}, "cy": {cy}, "xi": 0.0, "alpha": 0.0}}}}"#
    );
    // visloc-rs takes densities: a sample's noise is theirs times the root of
    // the rate.
    let density = |sample: f64| sample * IMU_DT_S.sqrt();
    let xyz = |v: f64| format!("[{v}, {v}, {v}]");
    let identity =
        r#"{"px": 0.0, "py": 0.0, "pz": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}"#;
    format!(
        r#"{{
  "value0": {{
    "T_imu_cam": [{}, {}],
    "intrinsics": [{intrinsics}, {intrinsics}],
    "resolution": [[{WIDTH}, {HEIGHT}], [{WIDTH}, {HEIGHT}]],
    "calib_accel_bias": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "calib_gyro_bias": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "imu_update_rate": 200.0,
    "accel_noise_std": {},
    "gyro_noise_std": {},
    "accel_bias_std": {},
    "gyro_bias_std": {},
    "T_mocap_world": {identity},
    "T_imu_marker": {identity},
    "mocap_time_offset_ns": 0,
    "mocap_to_imu_offset_ns": 0,
    "cam_time_offset_ns": 0
  }}
}}
"#,
        cam(-0.5 * scale().baseline_m),
        cam(0.5 * scale().baseline_m),
        xyz(density(ACCEL_NOISE)),
        xyz(density(GYRO_NOISE)),
        xyz(ACCEL_BIAS_WALK),
        xyz(GYRO_BIAS_WALK)
    )
}

/// What an IMU reads over one step from attitude `from` to `to` at a
/// constant `acceleration` (world): the body's rate, and the specific force
/// in the attitude halfway, where a preintegration applies it.
fn rate_and_force(from: Quat, to: Quat, acceleration: Vec3) -> (Vec3, Vec3) {
    let (axis, angle) = (from.inverse() * to).to_axis_angle();
    let halfway = from * Quat::from_axis_angle(axis, 0.5 * angle);
    (
        axis * (angle / IMU_DT_S),
        halfway.inverse() * (acceleration + Vec3::new(0.0, GRAVITY, 0.0)),
    )
}

fn write_gray_png(path: &Path, rgba: &[u8]) {
    let luma: Vec<u8> = rgba
        .chunks_exact(4)
        .map(|p| {
            (0.299 * f64::from(p[0]) + 0.587 * f64::from(p[1]) + 0.114 * f64::from(p[2]))
                .round()
                .clamp(0.0, 255.0) as u8
        })
        .collect();
    write_png(path, png::ColorType::Grayscale, png::BitDepth::Eight, &luma);
}

fn write_rgb_png(path: &Path, rgba: &[u8]) {
    let rgb: Vec<u8> = rgba
        .chunks_exact(4)
        .flat_map(|p| [p[0], p[1], p[2]])
        .collect();
    write_png(path, png::ColorType::Rgb, png::BitDepth::Eight, &rgb);
}

/// 16-bit millimetres, 0 where nothing was hit.
fn write_depth_png(path: &Path, depth_m: &[f32]) {
    let bytes: Vec<u8> = depth_m
        .iter()
        .map(|&d| {
            if d.is_finite() && d > 0.0 && d < 65.0 {
                (f64::from(d) * 1000.0).round() as u16
            } else {
                0
            }
        })
        .flat_map(u16::to_be_bytes)
        .collect();
    write_png(
        path,
        png::ColorType::Grayscale,
        png::BitDepth::Sixteen,
        &bytes,
    );
}

fn write_png(path: &Path, color: png::ColorType, depth: png::BitDepth, data: &[u8]) {
    let file = fs::File::create(path).expect("create an image");
    let mut encoder = png::Encoder::new(BufWriter::new(file), WIDTH, HEIGHT);
    encoder.set_color(color);
    encoder.set_depth(depth);
    encoder
        .write_header()
        .and_then(|mut w| w.write_image_data(data))
        .expect("write an image");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn visloc_is_told_the_noise_the_imu_has() {
        let text = calibration();
        let told = |key: &str| -> f64 {
            let from = text.find(key).expect(key) + key.len() + 4;
            let rest = &text[from..];
            rest[..rest.find(',').expect("a list")]
                .parse()
                .expect("a number")
        };
        // What visloc-rs makes of it for one sample at 200 Hz.
        assert!((told("accel_noise_std") * 200f64.sqrt() - ACCEL_NOISE).abs() < 1e-9);
        assert!((told("gyro_noise_std") * 200f64.sqrt() - GYRO_NOISE).abs() < 1e-9);
    }

    #[test]
    fn a_smaller_depth_image_gives_the_same_points() {
        let model = camera_model();
        // A wall 10 m ahead of the camera.
        let of = |smaller: u32| {
            let pixels = (WIDTH / smaller * (HEIGHT / smaller)) as usize;
            back_project(&vec![10.0; pixels], &vec![true; pixels], &model, smaller).0
        };
        let (full, half) = (of(1), of(2));
        assert_eq!(full.len(), half.len());
        for (a, b) in full.iter().zip(&half) {
            // Their pixels' centres are half a small pixel apart.
            assert!((*a - *b).length() < 10.0 / model.focal_px, "{a} {b}");
        }
    }

    #[test]
    fn integrating_the_imu_gives_back_a_turning_climb() {
        let gravity = Vec3::new(0.0, GRAVITY, 0.0);
        let attitude = |k: usize| {
            let t = k as f64 * IMU_DT_S;
            Quat::from_rotation_y(1.5 * t) * Quat::from_rotation_z(0.3 * (2.0 * t).sin())
        };
        let (mut rotation, mut velocity, mut expected) = (attitude(0), Vec3::ZERO, Vec3::ZERO);
        for k in 0..400 {
            let t = k as f64 * IMU_DT_S;
            let acceleration = Vec3::new(2.0 * t.cos(), 0.5, -t.sin());
            let (omega, force) = rate_and_force(attitude(k), attitude(k + 1), acceleration);
            // As visloc-rs integrates it: the force turned by half the step.
            let angle = omega.length() * IMU_DT_S;
            let axis = omega.normalize_or_zero();
            let halfway = rotation * Quat::from_axis_angle(axis, 0.5 * angle);
            velocity += (halfway * force - gravity) * IMU_DT_S;
            rotation = (rotation * Quat::from_axis_angle(axis, angle)).normalize();
            expected += acceleration * IMU_DT_S;
        }
        assert!((velocity - expected).length() < 1e-9);
        assert!(rotation.angle_between(attitude(400)) < 1e-6);
    }

    #[test]
    fn the_city_tells_the_server_how_far_to_trust_its_own_loops() {
        let options = loop_options(&crate::scale::CITY).join(" ");
        assert_eq!(
            options,
            "--loop-depth 60 --loop-pointwise 0.5 --loop-sigma-scale 2 \
             --loop-tilt 0.2 --loop-yaw 0.3 --odometry-yaw-sigma 0.02"
        );
        assert!(loop_options(&crate::scale::APARTMENT).is_empty());
    }
}
