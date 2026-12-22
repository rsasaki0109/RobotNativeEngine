//! `--visloc SERVER DIR`: the robot steers on visual SLAM (P4,
//! `docs/PLAN_ACTIVE_SLAM.md`). A stereo camera is rendered from the mesh
//! interior (`RNE_MESH_SCENE`, the ReplicaCAD stage) at the true pose, an
//! IMU is simulated from the true motion, and both go frame by frame to
//! visloc-rs `basalt_vio_stream_server` (stereo-inertial VIO with the online
//! mapper's corrections), whose pose replaces the LiDAR SLAM estimate: the
//! robot plans, follows paths and integrates the camera map on it.
//!
//! The sensors are 113's: 640x480 stereo at 20 Hz, 1.2 rad vertical field
//! of view, 6 cm baseline, 0.2 m ahead of and 0.35 m above the base (itself
//! 0.25 m above the floor); the IMU at the base, 200 Hz, with the noise
//! `visloc_calib.json` states. To give the IMU a smooth signal the base's
//! speed and turn rate follow the commands with bounded acceleration, in
//! 5 ms steps. `DIR` gets the run as a `EuRoC` tree (`mav0/{cam0,cam1,imu0}`,
//! `gt.tum`, `visloc_calib.json`, a colour `preview_rgb/cam0` image and its
//! depth, `preview_depth/cam0` (16-bit, millimetres, 0 where nothing was
//! hit), every third frame) and the server's output in `DIR/slam` and `DIR/map`, so the
//! visual SLAM tools take it like a 113 export.
//!
//! The camera map is built from cam0's depth image (an RGB-D camera; the
//! render's depth, exact), not the LiDAR. Points 0.15-1.2 m above the floor
//! are obstacles, and a cell an obstacle was seen in stays one: under a table
//! the floor shows between the legs, but the robot cannot pass. Floor points
//! mark their cells free, and so does the space between the camera and the
//! nearest obstacle or farthest floor point in each direction. Neither the robot's pose nor its map then comes from the LiDAR (its
//! 2D SLAM still runs, only for the report's "SLAM err" column).
//!
//! Frames: 164's plan is RNE's (x, z) with the heading negated (see
//! `camera::RouteLog`); the IMU is RNE's base (x forward, y up, z right),
//! and the VIO world is gravity-aligned at the first frame (x forward,
//! y left, z up).

use crate::apartment::APARTMENT_OFFSET;
use crate::worlds::Scene;
use rne_math::{Quat, Transform3, Vec3};
use rne_nav::Pose2d;
use rne_render::{
    load_mesh_parts, Camera, RenderBackend, RenderScene, RenderSceneItem, VisualShape,
};
use rne_render_wgpu::WgpuRenderBackend;
use rne_world::WorldRandom;
use std::fmt::Write as _;
use std::fs;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

const WIDTH: u32 = 640;
const HEIGHT: u32 = 480;
const FOV_Y_RAD: f64 = 1.2;
const CAMERA_FORWARD_M: f64 = 0.20;
const CAMERA_UP_M: f64 = 0.35;
const BASELINE_M: f64 = 0.06;
const BASE_HEIGHT_M: f64 = 0.25;
const CLEAR: [f32; 4] = [0.05, 0.06, 0.08, 1.0];
/// IMU period, and IMU samples per camera frame (20 Hz).
const IMU_DT_NS: i64 = 5_000_000;
const IMU_PER_FRAME: u64 = 10;
const IMU_RATE_HZ: f64 = 200.0;
const ACCEL_NOISE: f64 = 0.016;
const GYRO_NOISE: f64 = 0.000_282;
/// Bounds on the base's acceleration, so the IMU sees a smooth motion.
const MAX_ACCEL_M_S2: f64 = 2.0;
const MAX_ANGULAR_ACCEL_RAD_S2: f64 = 8.0;
const GRAVITY: f64 = 9.81;
/// A colour preview of cam0 every this many frames, for the figures.
const PREVIEW_EVERY: u64 = 3;

/// The camera, the IMU and the visloc-rs server for one run.
pub(crate) struct VisualSlam {
    dir: PathBuf,
    server: Child,
    to_server: BufWriter<ChildStdin>,
    from_server: BufReader<ChildStdout>,
    backend: WgpuRenderBackend,
    scene: RenderScene,
    camera: Camera,
    start: Pose2d,
    rng: WorldRandom,
    /// The base's speed and turn rate (164's sense: positive turns towards +y).
    linear: f64,
    angular: f64,
    tick: u64,
    imu_lines: String,
    cam_csv: String,
    imu_csv: String,
    gt_tum: String,
    /// The latest visual estimate, in the map frame (the start at the origin).
    estimate: Pose2d,
    /// Estimate error against truth, per frame (m).
    errors: Vec<f64>,
    /// What the latest cam0 depth image saw, in the base frame.
    depth: DepthView,
    /// Corrections the mapper has made, and the frame's tracked features.
    pub(crate) corrections: usize,
    pub(crate) observations: usize,
}

fn mesh_scene() -> RenderScene {
    let path = std::env::var("RNE_MESH_SCENE").expect("--visloc needs RNE_MESH_SCENE");
    let offset = Vec3::new(APARTMENT_OFFSET.0, 0.0, APARTMENT_OFFSET.1);
    let mut scene = RenderScene::new();
    for mut part in load_mesh_parts(Path::new(&path)).expect("load RNE_MESH_SCENE") {
        // ReplicaCAD's textures run v the other way (113's RNE_MESH_FLIP_V).
        for uv in &mut part.mesh.texcoords {
            uv[1] = 1.0 - uv[1];
        }
        scene.items.push(RenderSceneItem {
            transform: Transform3::from_translation_rotation(offset, Quat::IDENTITY),
            shape: VisualShape::DynamicMesh,
            color_rgba: part.base_color_rgba.unwrap_or([1.0; 4]),
            mesh: Some(std::sync::Arc::new(part.mesh)),
            base_color_texture: part.base_color_texture.map(std::sync::Arc::new),
            material: part.material,
        });
    }
    scene
}

/// RNE's base transform at a 164 pose.
fn base_transform(pose: Pose2d) -> Transform3 {
    Transform3::from_translation_rotation(
        Vec3::new(pose.x_m, BASE_HEIGHT_M, pose.y_m),
        Quat::from_rotation_y(-pose.yaw_rad),
    )
}

/// One stereo side's camera (113's `camera_pose`).
fn camera_pose(base: Transform3, lateral_m: f64) -> Transform3 {
    base.mul_transform(&Transform3::from_translation_rotation(
        Vec3::new(CAMERA_FORWARD_M, CAMERA_UP_M, lateral_m),
        Quat::from_rotation_y(-std::f64::consts::FRAC_PI_2),
    ))
}

/// What a depth image saw in one direction from the base: an obstacle at
/// `range_m` (`hit`), or free floor out to `range_m`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Beam {
    /// From the base's forward axis, positive to the right (164's sense).
    pub(crate) angle_rad: f64,
    pub(crate) range_m: f64,
    pub(crate) hit: bool,
}

/// Height band of the obstacles (the floor plan's, `drjohnson.rs`), and
/// the floor's top.
const OBSTACLE_BAND_M: (f64, f64) = (0.15, 1.2);
const FLOOR_TOP_M: f64 = 0.08;
/// Depth beams: bin width, pixel stride, and range.
const BEAM_BIN_RAD: f64 = 0.01;
const DEPTH_STRIDE: usize = 2;
const DEPTH_RANGE_M: f64 = 4.0;

/// What a depth image saw, in the base frame (x forward, then right):
/// per direction, a beam to the nearest obstacle or the farthest floor
/// point; and the floor and obstacle points themselves (every
/// [`POINT_STRIDE`]th pixel).
#[derive(Clone, Debug, Default)]
pub(crate) struct DepthView {
    pub(crate) beams: Vec<Beam>,
    pub(crate) floor: Vec<(f64, f64)>,
    pub(crate) obstacles: Vec<(f64, f64)>,
    /// The camera's centre and every [`POINT_STRIDE`]th pixel's point within
    /// [`DEPTH_RANGE_M`], as (forward, height above the floor, right).
    pub(crate) origin: [f64; 3],
    pub(crate) points: Vec<[f64; 3]>,
    /// The true pose the image was rendered at (for scoring only).
    pub(crate) truth: Pose2d,
}

/// The depth camera for a view: its centre in the base frame (forward,
/// height above the floor, right) and its field of view (horizontal,
/// vertical).
pub(crate) fn camera_geometry() -> ([f64; 3], (f64, f64)) {
    let f = (f64::from(HEIGHT) / 2.0) / (FOV_Y_RAD / 2.0).tan();
    let fov_x = 2.0 * (f64::from(WIDTH) / 2.0 / f).atan();
    (
        [
            CAMERA_FORWARD_M,
            BASE_HEIGHT_M + CAMERA_UP_M,
            -0.5 * BASELINE_M,
        ],
        (fov_x, FOV_Y_RAD),
    )
}

const POINT_STRIDE: usize = 4;

/// The depth image of the camera at `lateral_m` from the base.
fn depth_view(depth_m: &[f32], lateral_m: f64) -> DepthView {
    let f = (f64::from(HEIGHT) / 2.0) / (FOV_Y_RAD / 2.0).tan();
    let (cx, cy) = (f64::from(WIDTH) / 2.0, f64::from(HEIGHT) / 2.0);
    let half = (cx / f).atan() + 0.05;
    let bins = (2.0 * half / BEAM_BIN_RAD).ceil() as usize;
    let mut obstacle = vec![f64::INFINITY; bins];
    let mut floor = vec![0.0_f64; bins];
    let mut view = DepthView {
        origin: [CAMERA_FORWARD_M, BASE_HEIGHT_M + CAMERA_UP_M, lateral_m],
        ..DepthView::default()
    };
    for v in (0..HEIGHT as usize).step_by(DEPTH_STRIDE) {
        for u in (0..WIDTH as usize).step_by(DEPTH_STRIDE) {
            let d = f64::from(depth_m[v * WIDTH as usize + u]);
            if !(d > 0.05 && d < DEPTH_RANGE_M + 1.0) {
                continue;
            }
            let x = CAMERA_FORWARD_M + d;
            let z = lateral_m + (u as f64 + 0.5 - cx) / f * d;
            let height = BASE_HEIGHT_M + CAMERA_UP_M - (v as f64 + 0.5 - cy) / f * d;
            let range = x.hypot(z);
            if range > DEPTH_RANGE_M {
                continue;
            }
            let point = u.is_multiple_of(POINT_STRIDE) && v.is_multiple_of(POINT_STRIDE);
            if point {
                view.points.push([x, height, z]);
            }
            let bin = ((z.atan2(x) + half) / BEAM_BIN_RAD) as usize;
            if height > OBSTACLE_BAND_M.0 && height < OBSTACLE_BAND_M.1 {
                if bin < bins {
                    obstacle[bin] = obstacle[bin].min(range);
                }
                if point {
                    view.obstacles.push((x, z));
                }
            } else if height < FLOOR_TOP_M {
                if bin < bins {
                    floor[bin] = floor[bin].max(range);
                }
                if point {
                    view.floor.push((x, z));
                }
            }
        }
    }
    view.beams = (0..bins)
        .filter_map(|i| {
            let angle_rad = -half + (i as f64 + 0.5) * BEAM_BIN_RAD;
            let range_m = if obstacle[i].is_finite() {
                obstacle[i]
            } else {
                floor[i]
            };
            (range_m > 0.0).then_some(Beam {
                angle_rad,
                range_m,
                hit: obstacle[i].is_finite(),
            })
        })
        .collect();
    view
}

fn gaussian(rng: &mut WorldRandom) -> f64 {
    let u = rng.uniform_f64(1e-12, 1.0);
    let v = rng.uniform_f64(0.0, 1.0);
    (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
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
    let file = fs::File::create(path).expect("create a camera image");
    let mut encoder = png::Encoder::new(BufWriter::new(file), WIDTH, HEIGHT);
    encoder.set_color(png::ColorType::Grayscale);
    encoder.set_depth(png::BitDepth::Eight);
    encoder
        .write_header()
        .and_then(|mut w| w.write_image_data(&luma))
        .expect("write a camera image");
}

fn write_rgb_png(path: &Path, rgba: &[u8]) {
    let rgb: Vec<u8> = rgba
        .chunks_exact(4)
        .flat_map(|p| [p[0], p[1], p[2]])
        .collect();
    let file = fs::File::create(path).expect("create a preview image");
    let mut encoder = png::Encoder::new(BufWriter::new(file), WIDTH, HEIGHT);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    encoder
        .write_header()
        .and_then(|mut w| w.write_image_data(&rgb))
        .expect("write a preview image");
}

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
    let file = fs::File::create(path).expect("create a depth image");
    let mut encoder = png::Encoder::new(BufWriter::new(file), WIDTH, HEIGHT);
    encoder.set_color(png::ColorType::Grayscale);
    encoder.set_depth(png::BitDepth::Sixteen);
    encoder
        .write_header()
        .and_then(|mut w| w.write_image_data(&bytes))
        .expect("write a depth image");
}

fn wrap(angle: f64) -> f64 {
    (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

impl VisualSlam {
    /// Starts the server and sends the first frame, the robot at rest at
    /// `start`.
    pub(crate) fn start(server: &str, dir: &Path, start: Pose2d) -> Self {
        for sub in [
            "mav0/cam0/data",
            "mav0/cam1/data",
            "mav0/imu0",
            "preview_rgb/cam0",
            "preview_depth/cam0",
        ] {
            fs::create_dir_all(dir.join(sub)).expect("create the export directory");
        }
        fs::write(dir.join("visloc_calib.json"), calibration()).expect("write the calibration");
        let config = std::env::var("VISLOC_CONFIG").unwrap_or_else(|_| {
            Path::new(server)
                .ancestors()
                .nth(4)
                .map(|root| {
                    root.join("configs/basalt/variants/official_euroc_ds/euroc_config.json")
                })
                .expect("set VISLOC_CONFIG to visloc-rs's Basalt config")
                .display()
                .to_string()
        });
        let mut command = Command::new(server);
        command
            .arg("--calibration")
            .arg(dir.join("visloc_calib.json"))
            .arg("--config")
            .arg(&config)
            .arg("--out-dir")
            .arg(dir.join("slam"))
            .arg("--save-map")
            .arg(dir.join("map"))
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::from(
                fs::File::create(dir.join("server.log")).expect("create the server log"),
            ));
        let mut child = command.spawn().expect("start the visloc-rs server");
        let to_server = BufWriter::new(child.stdin.take().expect("server stdin"));
        let from_server = BufReader::new(child.stdout.take().expect("server stdout"));
        let mut slam = Self {
            dir: dir.to_path_buf(),
            server: child,
            to_server,
            from_server,
            backend: WgpuRenderBackend::new().expect("wgpu"),
            scene: mesh_scene(),
            camera: Camera::new(WIDTH, HEIGHT, FOV_Y_RAD),
            start,
            rng: WorldRandom::new(0x5_1a_7e),
            linear: 0.0,
            angular: 0.0,
            tick: 0,
            imu_lines: String::new(),
            cam_csv: String::from("#timestamp [ns],filename\n"),
            imu_csv: String::from(
                "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],\
                 a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n",
            ),
            gt_tum: String::new(),
            estimate: Pose2d::IDENTITY,
            errors: Vec::new(),
            depth: DepthView::default(),
            corrections: 0,
            observations: 0,
        };
        slam.imu(0.0);
        slam.frame(start);
        slam
    }

    /// What the latest depth image saw, from the base.
    pub(crate) const fn depth(&self) -> &DepthView {
        &self.depth
    }

    /// The latest visual estimate (map frame).
    pub(crate) const fn estimate(&self) -> Pose2d {
        self.estimate
    }

    fn time_ns(&self) -> i64 {
        self.tick as i64 * IMU_DT_NS
    }

    /// One IMU sample at the current tick, for a body accelerating at
    /// `forward` m/s^2 along its heading.
    fn imu(&mut self, forward: f64) {
        let t = self.time_ns();
        // Body frame: x forward, y up, z right; 164's positive turn is to
        // the right, so the centripetal acceleration is +z and the rate
        // about +y is negative.
        let a = [forward, GRAVITY, self.linear * self.angular];
        let w = [0.0, -self.angular, 0.0];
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

    /// Drives the base for `dt` towards `(linear, angular)` from `truth`,
    /// stopping where `collides` says it would hit something. Returns the
    /// new pose and whether it bumped.
    pub(crate) fn drive(
        &mut self,
        truth: Pose2d,
        linear: f64,
        angular: f64,
        dt: f64,
        collides: impl Fn(f64, f64) -> bool,
    ) -> (Pose2d, bool) {
        let h = IMU_DT_NS as f64 * 1e-9;
        let steps = (dt / h).round() as usize;
        let mut pose = truth;
        let mut bumped = false;
        for _ in 0..steps {
            let dv = (linear - self.linear).clamp(-MAX_ACCEL_M_S2 * h, MAX_ACCEL_M_S2 * h);
            let dw = (angular - self.angular)
                .clamp(-MAX_ANGULAR_ACCEL_RAD_S2 * h, MAX_ANGULAR_ACCEL_RAD_S2 * h);
            let v0 = self.linear;
            self.linear += dv;
            self.angular += dw;
            let v = 0.5 * (v0 + self.linear);
            let yaw = pose.yaw_rad + 0.5 * self.angular * h;
            let next = Pose2d::new(
                pose.x_m + v * h * yaw.cos(),
                pose.y_m + v * h * yaw.sin(),
                wrap(pose.yaw_rad + self.angular * h),
            );
            let mut forward = dv / h;
            if collides(next.x_m, next.y_m) {
                // A bump: the base stops dead (a jolt the IMU feels).
                bumped = true;
                forward = -self.linear / h;
                self.linear = 0.0;
                pose.yaw_rad = next.yaw_rad;
            } else {
                pose = next;
            }
            self.tick += 1;
            self.imu(forward.clamp(-50.0, 50.0));
            if self.tick.is_multiple_of(IMU_PER_FRAME) {
                self.frame(pose);
            }
        }
        (pose, bumped)
    }

    /// Renders the stereo pair at `truth`, sends it with the IMU since the
    /// last frame, and takes the server's pose.
    fn frame(&mut self, truth: Pose2d) {
        let t = self.time_ns();
        let base = base_transform(truth);
        let name = format!("{t}.png");
        for (side, lateral) in [("cam0", -0.5 * BASELINE_M), ("cam1", 0.5 * BASELINE_M)] {
            let pass = self
                .backend
                .render_scene_camera(
                    &self.camera,
                    &camera_pose(base, lateral),
                    &self.scene,
                    CLEAR,
                )
                .expect("render the camera");
            write_gray_png(
                &self.dir.join(format!("mav0/{side}/data/{name}")),
                &pass.color.rgba8,
            );
            if side == "cam0" {
                self.depth = depth_view(&pass.depth.depth_m, lateral);
                self.depth.truth = truth;
            }
            if side == "cam0" && (self.tick / IMU_PER_FRAME).is_multiple_of(PREVIEW_EVERY) {
                write_rgb_png(
                    &self.dir.join(format!("preview_rgb/cam0/{name}")),
                    &pass.color.rgba8,
                );
                write_depth_png(
                    &self.dir.join(format!("preview_depth/cam0/{name}")),
                    &pass.depth.depth_m,
                );
            }
        }
        let _ = writeln!(self.cam_csv, "{t},{name}");
        let q = Quat::from_rotation_y(-truth.yaw_rad);
        let _ = writeln!(
            self.gt_tum,
            "{t} {} {BASE_HEIGHT_M} {} {} {} {} {}",
            truth.x_m, truth.y_m, q.x, q.y, q.z, q.w
        );
        let cam = |side: &str| self.dir.join(format!("mav0/{side}/data/{name}"));
        let message = format!(
            "{}F {t} {} {}\n",
            std::mem::take(&mut self.imu_lines),
            cam("cam0").display(),
            cam("cam1").display()
        );
        self.to_server
            .write_all(message.as_bytes())
            .and_then(|()| self.to_server.flush())
            .expect("send a frame to the visloc-rs server");
        let mut line = String::new();
        self.from_server
            .read_line(&mut line)
            .expect("read the visloc-rs server");
        let v: Vec<f64> = line
            .split_whitespace()
            .skip(2)
            .map(|f| f.parse().expect("server pose"))
            .collect();
        assert!(v.len() == 16, "visloc-rs server: {line:?} (see server.log)");
        // The IMU's forward axis (x) in the VIO world gives the heading.
        let (qx, qy, qz, qw) = (v[3], v[4], v[5], v[6]);
        let hx = 1.0 - 2.0 * (qy * qy + qz * qz);
        let hy = 2.0 * (qx * qy + qw * qz);
        self.estimate = Pose2d::new(v[0], -v[1], -hy.atan2(hx));
        self.observations = v[14] as usize;
        self.corrections = v[15] as usize;
        let truth_map = self.start.inverse().compose(truth);
        self.errors
            .push((self.estimate.x_m - truth_map.x_m).hypot(self.estimate.y_m - truth_map.y_m));
    }

    /// Mean and largest estimate error so far (m).
    pub(crate) fn error(&self) -> (f64, f64) {
        let n = self.errors.len().max(1) as f64;
        (
            self.errors.iter().sum::<f64>() / n,
            self.errors.iter().copied().fold(0.0, f64::max),
        )
    }

    /// Ends the run: the server's final optimization, its trajectories and
    /// map, and the `EuRoC` manifests.
    pub(crate) fn finish(mut self) {
        let _ = self.to_server.write_all(b"Q\n");
        let _ = self.to_server.flush();
        drop(self.to_server);
        let status = self.server.wait().expect("wait for the visloc-rs server");
        assert!(status.success(), "visloc-rs server failed (see server.log)");
        for side in ["cam0", "cam1"] {
            fs::write(
                self.dir.join(format!("mav0/{side}/data.csv")),
                &self.cam_csv,
            )
            .expect("write a camera manifest");
        }
        fs::write(self.dir.join("mav0/imu0/data.csv"), &self.imu_csv).expect("write the IMU");
        fs::write(self.dir.join("gt.tum"), &self.gt_tum).expect("write the ground truth");
    }
}

/// 113's calibration (double-sphere with xi = alpha = 0, a pinhole), at
/// 200 Hz.
fn calibration() -> String {
    let f = (f64::from(HEIGHT) / 2.0) / (FOV_Y_RAD / 2.0).tan();
    // Pixel (0, 0) is the first pixel's centre to visloc-rs, so the image's
    // centre is half a pixel before the middle of the size.
    let (cx, cy) = (0.5 * f64::from(WIDTH - 1), 0.5 * f64::from(HEIGHT - 1));
    // RNE's camera is OpenGL (x right, y up, -z forward), Basalt's OpenCV.
    let q = Quat::from_rotation_y(-std::f64::consts::FRAC_PI_2)
        * Quat::from_rotation_x(std::f64::consts::PI);
    let cam = |pz: f64| {
        format!(
            r#"{{"px": {CAMERA_FORWARD_M}, "py": {CAMERA_UP_M}, "pz": {pz}, "qx": {}, "qy": {}, "qz": {}, "qw": {}}}"#,
            q.x, q.y, q.z, q.w
        )
    };
    let intrinsics = format!(
        r#"{{"camera_type": "ds", "intrinsics": {{"fx": {f}, "fy": {f}, "cx": {cx}, "cy": {cy}, "xi": 0.0, "alpha": 0.0}}}}"#
    );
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
    "imu_update_rate": {IMU_RATE_HZ},
    "accel_noise_std": [{ACCEL_NOISE}, {ACCEL_NOISE}, {ACCEL_NOISE}],
    "gyro_noise_std": [{GYRO_NOISE}, {GYRO_NOISE}, {GYRO_NOISE}],
    "accel_bias_std": [0.001, 0.001, 0.001],
    "gyro_bias_std": [0.0001, 0.0001, 0.0001],
    "T_mocap_world": {identity},
    "T_imu_marker": {identity},
    "mocap_time_offset_ns": 0,
    "mocap_to_imu_offset_ns": 0,
    "cam_time_offset_ns": 0
  }}
}}
"#,
        cam(-0.5 * BASELINE_M),
        cam(0.5 * BASELINE_M)
    )
}

/// Whether `scene` is the apartment the camera renders.
pub(crate) fn supported(scene: &Scene) -> bool {
    scene.name == "replicacad"
}
