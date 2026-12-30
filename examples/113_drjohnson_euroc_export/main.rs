//! Exports a diff-drive episode in the Dr Johnson 3DGS lab as `EuRoC` stereo+IMU.
//!
//! Rendering uses the photorealistic 3DGS house background
//! (`assets/environments/house_3dgs`) composited with an empty mesh foreground
//! via `render_hybrid_scene_camera`. Physics (including the body-frame IMU)
//! runs in a matching collision scene. Output layout is the standard EuRoC
//! `mav0/{cam0,cam1,imu0}` + `gt.tum` + `visloc_calib.json` tree, plus
//! `preview_rgb/{cam0,cam1}/<ns>.png` for visualization.
//!
//! Usage: `113_drjohnson_euroc_export OUTPUT_DIR`
//!
//! Optional, from the environment:
//!
//! - `RNE_WALKERS=DIR`: people walking across the route, as splat actors
//!   sorted with the scene (see `walkers.rs`); `RNE_WALKER_COUNT` (4, at
//!   most 6) and `RNE_WALKER_SCALE` (1). `RNE_WALKER_MODE=ahead` keeps them
//!   crossing just in front of the robot instead of pacing lines across its
//!   route; `RNE_WALKER_MODE=route` has them walk the route loop all episode,
//!   each its own way round and pace, as on a pavement; `RNE_WALKER_MODE=crowd`
//!   has them walk on their own across,
//!   towards and ahead of the robot, appearing ahead again once passed;
//!   `RNE_WALKER_MODE=still` has them stand at the start of their lines all
//!   episode. Their positions go to `people.csv`.
//! - `RNE_WALKER_SCENE=FILE` (with `RNE_WALKERS`): walkers with roles from a
//!   TOML scene: visiting points of interest and standing at them, passing
//!   between portals, walking and chatting in pairs, standing in circles
//!   (`guest`), marching a route in procession (`marcher`); they detour round
//!   obstacle boxes and yield to the robot (see `scene_walkers.rs`). Up to 64
//!   walkers then (`RNE_WALKER_COUNT`), the models reused in turn. Scenes
//!   under `scenes/`, e.g. `drjohnson_party` (17), `truck_parade` (20) and
//!   `drjohnson_crowd`, `drjohnson_crowd48`, `drjohnson_crowd64` (32-64).
//! - `RNE_START_WAYPOINT=N`: start the route at waypoint N (0), for a query
//!   episode that differs from the map's.
//! - Always: `wheel_odom.tum`, the base's wheel odometry (2 % distance and
//!   3 % turn error, see `wheel_odom.rs`) in its own z-up frame (x forward,
//!   y left), seconds. The body is the IMU rotated by -90 deg about x.
//! - `RNE_SPLAT_MANIFEST=FILE`: render another splat scene instead of Dr
//!   Johnson (its ground at world y = 0, metric scale), with
//!   `RNE_WAYPOINTS="x,z;x,z;..."` (RNE world, closed loop; `x,z,yaw` turns in
//!   place to that heading there, and `RNE_ROUTE_ONCE` stops at the end) as the route and
//!   `RNE_MAX_STEPS` (2400 = 40 s) as the length. The collision scene stays
//!   the flat Dr Johnson one, so the route must avoid the scene's objects.
//! - `RNE_MESH_SCENE=FILE.glb`: render a textured mesh interior instead of
//!   the splat (no walkers, no fixed overview camera), shifted by
//!   `RNE_MESH_OFFSET=x,z`. `--mesh-test OUT` renders four views from its
//!   centre to check one.
//! - `RNE_PEOPLE_MASKS=1` (with `RNE_WALKERS`): also `mav0/cam0_mask/<ns>.png`, the
//!   walkers' silhouettes in cam0 (255 where they change the image, occlusion
//!   included), from a second cam0 render with them hidden.
//! - `RNE_OVERVIEW=x,y,z,tx,ty,tz`: film the episode from this point (RNE
//!   world) looking at that one, 20 frames a second into `preview_fixed/`,
//!   instead of from the robot: the same people doing the same things, whole.
//!   No camera images are exported then.
//! - `RNE_NO_PREVIEW=1`: skip the colour previews (every 20th `cam0` one is
//!   kept) and the fixed overview camera, which halves the rendering.

mod scene_walkers;
mod walkers;
mod wheel_odom;

use std::error::Error;
use std::fs::{self, File};
use std::io::{self, BufWriter};
use std::path::{Path, PathBuf};

use rne_ai::{
    build_visual_render_scene, DiffDriveAction, DiffDriveEpisode, DiffDriveEpisodeConfig,
    DiffDriveRewardConfig, Episode,
};
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{
    load_mesh_parts, validate_gaussian_splat_manifest_with_override, Camera, HybridRenderScene,
    RenderBackend, RenderScene, RenderSceneItem, VisualShape,
};
use rne_render_3dgs::{
    load_gaussian_splat_background, render_hybrid_scene_camera, GaussianSplatBackground,
};
use rne_render_wgpu::WgpuRenderBackend;
use rne_sensor::{sample_imu_stateful, ImuSpec, ImuState, SensorNoiseKey};

const MAX_STEPS: u64 = 2_400; // 40 s at the 1/60 s fixed step
const CAMERA_PERIOD_STEPS: u64 = 3; // 20 Hz
const CAMERA_WIDTH: u32 = 640;
const CAMERA_HEIGHT: u32 = 480;
const CAMERA_FOV_Y_RAD: f64 = 1.2;
const CAMERA_FORWARD_M: f64 = 0.20;
const CAMERA_HEIGHT_OFFSET_M: f64 = 0.35;
const STEREO_BASELINE_M: f64 = 0.06;
const IMU_UPDATE_RATE_HZ: f64 = 60.0;
const CLEAR_COLOR: [f32; 4] = [0.05, 0.06, 0.08, 1.0];
// Fixed overview camera (third-person "sute-kame") for demo videos.
const FIXED_PERIOD_STEPS: u64 = 6;
const FIXED_FOV_Y_RAD: f64 = 0.9;
const FIXED_POS: [f64; 3] = [-1.2, 1.5, -2.9];
const FIXED_TARGET: [f64; 3] = [-2.0, 0.2, -4.0];
// Closed waypoint route (RNE world x,z): a ~1.4x1.2 m rounded rectangle over
// the open rug, giving longer translation + 4 corners (VIO excitation) and
// frequent revisit (map matching) while staying in the clean camera view.
const WAYPOINTS: &[[f64; 2]] = &[
    [-1.0, -4.6],
    [-0.9, -3.0],
    [-2.9, -3.0],
    [-2.9, -4.6],
    [-2.0, -4.8],
];
const WAYPOINT_REACHED_M: f64 = 0.35;
/// Turning in place at a look waypoint: rate, and the heading error that ends it.
const LOOK_TURN_RAD_S: f64 = 2.0;
const LOOK_DONE_RAD: f64 = 0.08;
const DRIVE_FORWARD_RAD_S: f64 = 4.0;
const DRIVE_TURN_GAIN: f64 = 4.0;
const DRIVE_TURN_MAX_RAD_S: f64 = 4.0;

/// Differential-drive waypoint follower. Returns wheel velocities.
///
/// A waypoint with a heading (`x,z,yaw`, not NaN) is a look: on reaching it
/// the robot turns in place to that heading before going on. A route from
/// `RNE_WAYPOINTS` with `RNE_ROUTE_ONCE` stops at its last waypoint instead
/// of looping.
fn follow_route(
    route: &[[f64; 3]],
    waypoint_index: &mut usize,
    x: f64,
    z: f64,
    yaw: f64,
) -> DiffDriveAction {
    let once = std::env::var_os("RNE_ROUTE_ONCE").is_some();
    if once && *waypoint_index >= route.len() {
        return DiffDriveAction {
            left_velocity_rad_s: 0.0,
            right_velocity_rad_s: 0.0,
        };
    }
    let wrap = |mut a: f64| {
        while a > std::f64::consts::PI {
            a -= std::f64::consts::TAU;
        }
        while a < -std::f64::consts::PI {
            a += std::f64::consts::TAU;
        }
        a
    };
    let target = route[*waypoint_index % route.len()];
    let dx = target[0] - x;
    let dz = target[1] - z;
    if (dx * dx + dz * dz).sqrt() < WAYPOINT_REACHED_M {
        if target[2].is_finite() {
            let error = wrap(target[2] - yaw);
            if error.abs() > LOOK_DONE_RAD {
                let turn = (DRIVE_TURN_GAIN * error).clamp(-LOOK_TURN_RAD_S, LOOK_TURN_RAD_S);
                return DiffDriveAction {
                    left_velocity_rad_s: -turn,
                    right_velocity_rad_s: turn,
                };
            }
        }
        *waypoint_index += 1;
        if once && *waypoint_index >= route.len() {
            return DiffDriveAction {
                left_velocity_rad_s: 0.0,
                right_velocity_rad_s: 0.0,
            };
        }
        *waypoint_index %= route.len();
    }
    let target = route[*waypoint_index % route.len()];
    let desired_yaw = (-(target[1] - z)).atan2(target[0] - x);
    let error = wrap(desired_yaw - yaw);
    let turn = (DRIVE_TURN_GAIN * error).clamp(-DRIVE_TURN_MAX_RAD_S, DRIVE_TURN_MAX_RAD_S);
    DiffDriveAction {
        left_velocity_rad_s: DRIVE_FORWARD_RAD_S - turn,
        right_velocity_rad_s: DRIVE_FORWARD_RAD_S + turn,
    }
}

/// Look-at view for an RNE camera (forward -Z, up +Y).
fn fixed_view() -> Transform3 {
    view_from_to(FIXED_POS, FIXED_TARGET)
}

/// `RNE_OVERVIEW`: "x,y,z,x,y,z", an eye and the point it looks at.
fn parse_overview(text: &str) -> Option<([f64; 3], [f64; 3])> {
    let v: Vec<f64> = text
        .split(',')
        .map(|f| f.trim().parse().ok())
        .collect::<Option<_>>()?;
    let [x, y, z, tx, ty, tz] = v[..] else {
        return None;
    };
    Some(([x, y, z], [tx, ty, tz]))
}

/// A level camera at `pos` looking at `target`.
fn view_from_to(pos: [f64; 3], target: [f64; 3]) -> Transform3 {
    let pos = Vec3::new(pos[0], pos[1], pos[2]);
    let target = Vec3::new(target[0], target[1], target[2]);
    let dir = (target - pos).normalize();
    let yaw = (-dir.x).atan2(-dir.z);
    let pitch = dir.y.asin();
    let rotation = Quat::from_rotation_y(yaw) * Quat::from_rotation_x(pitch);
    Transform3::from_translation_rotation(pos, rotation)
}

fn focal_length_px() -> f64 {
    (CAMERA_HEIGHT as f64 / 2.0) / (CAMERA_FOV_Y_RAD / 2.0).tan()
}

/// Camera pose for one stereo side: base frame, lateral offset along Z.
fn camera_pose(base: Transform3, lateral_m: f64) -> Transform3 {
    base.mul_transform(&Transform3::from_translation_rotation(
        Vec3::new(CAMERA_FORWARD_M, CAMERA_HEIGHT_OFFSET_M, lateral_m),
        Quat::from_rotation_y(-std::f64::consts::FRAC_PI_2),
    ))
}

/// RGBA8 -> 8-bit luma (`EuRoC` grayscale convention).
/// 255 where the walkers change a pixel (any channel by more than 8), else 0.
fn people_mask(with_people: &[u8], without: &[u8]) -> Vec<u8> {
    with_people
        .chunks_exact(4)
        .zip(without.chunks_exact(4))
        .map(|(a, b)| {
            let changed = a[..3].iter().zip(&b[..3]).any(|(x, y)| x.abs_diff(*y) > 8);
            if changed {
                255
            } else {
                0
            }
        })
        .collect()
}

fn rgba_to_luma(rgba: &[u8]) -> Vec<u8> {
    rgba.chunks_exact(4)
        .map(|p| {
            let luma = 0.299 * p[0] as f64 + 0.587 * p[1] as f64 + 0.114 * p[2] as f64;
            luma.round().clamp(0.0, 255.0) as u8
        })
        .collect()
}

fn write_gray_png(path: &Path, width: u32, height: u32, luma: &[u8]) -> Result<(), Box<dyn Error>> {
    let file = File::create(path)?;
    let writer = BufWriter::new(file);
    let mut encoder = png::Encoder::new(writer, width, height);
    encoder.set_color(png::ColorType::Grayscale);
    encoder.set_depth(png::BitDepth::Eight);
    let mut png_writer = encoder.write_header()?;
    png_writer.write_image_data(luma)?;
    Ok(())
}

fn write_rgb_png(path: &Path, width: u32, height: u32, rgba8: &[u8]) -> Result<(), Box<dyn Error>> {
    let rgb: Vec<u8> = rgba8
        .chunks_exact(4)
        .flat_map(|p| [p[0], p[1], p[2]])
        .collect();
    let file = File::create(path)?;
    let writer = BufWriter::new(file);
    let mut encoder = png::Encoder::new(writer, width, height);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut png_writer = encoder.write_header()?;
    png_writer.write_image_data(&rgb)?;
    Ok(())
}

/// The splat scene: `RNE_SPLAT_MANIFEST`, else Dr Johnson.
fn splat_manifest(workspace: &Path) -> PathBuf {
    std::env::var_os("RNE_SPLAT_MANIFEST").map_or_else(
        || {
            workspace
                .join("assets/environments/voxel51_drjohnson_3dgs/voxel51_drjohnson.rne.splat.toml")
        },
        PathBuf::from,
    )
}

/// Parse `"x,z;x,z;..."` into waypoints (at least two).
fn parse_route(text: &str) -> Result<Vec<[f64; 3]>, String> {
    let route = text
        .split(';')
        .filter(|point| !point.trim().is_empty())
        .map(|point| {
            let values: Result<Vec<f64>, _> =
                point.split(',').map(|v| v.trim().parse::<f64>()).collect();
            match values.as_deref() {
                Ok([x, z]) if x.is_finite() && z.is_finite() => Ok([*x, *z, f64::NAN]),
                Ok([x, z, yaw]) if x.is_finite() && z.is_finite() && yaw.is_finite() => {
                    Ok([*x, *z, *yaw])
                }
                _ => Err(format!("bad waypoint {point:?}, expected x,z or x,z,yaw")),
            }
        })
        .collect::<Result<Vec<_>, _>>()?;
    if route.len() < 2 {
        return Err("RNE_WAYPOINTS needs at least two waypoints".into());
    }
    Ok(route)
}

/// The route (`RNE_WAYPOINTS`, else the Dr Johnson loop) and the step count
/// (`RNE_MAX_STEPS`, else 40 s).
fn route_from_env() -> Result<(Vec<[f64; 3]>, u64), String> {
    let route = match std::env::var("RNE_WAYPOINTS") {
        Ok(text) => parse_route(&text)?,
        Err(_) => WAYPOINTS.iter().map(|&[x, z]| [x, z, f64::NAN]).collect(),
    };
    let steps = match std::env::var("RNE_MAX_STEPS") {
        Ok(text) => text
            .trim()
            .parse::<u64>()
            .ok()
            .filter(|&n| n > 0)
            .ok_or_else(|| format!("bad RNE_MAX_STEPS {text:?}"))?,
        Err(_) => MAX_STEPS,
    };
    Ok((route, steps))
}

/// Render the robot at its spawn pose from the fixed camera (fast appearance check).
fn robot_preview(output: &Path) -> Result<(), Box<dyn Error>> {
    fs::create_dir_all(output)?;
    let workspace = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let scene_path = workspace.join("assets/scenes/drjohnson_nav.rne.scene.toml");
    let manifest = workspace
        .join("assets/environments/voxel51_drjohnson_3dgs/voxel51_drjohnson.rne.splat.toml");
    let mut environment = DiffDriveEpisode::new(DiffDriveEpisodeConfig {
        max_steps: MAX_STEPS,
        goal_x_m: 1.0e9,
        reward: DiffDriveRewardConfig::default(),
        scene_path: Some(scene_path),
        rng_seed: 7,
        ..DiffDriveEpisodeConfig::default()
    });
    environment.reset();
    let world = environment.simulation().world();
    let mut backend = WgpuRenderBackend::new()
        .map_err(|error| io::Error::other(format!("wgpu unavailable: {error}")))?;
    let splat_env = validate_gaussian_splat_manifest_with_override(&manifest, None)
        .map_err(|error| io::Error::other(format!("splat manifest: {error}")))?;
    let mut background = load_gaussian_splat_background(backend.device(), &splat_env)
        .map_err(|error| io::Error::other(format!("splat background: {error}")))?;
    let mut foreground = build_visual_render_scene(world);
    foreground.items.retain(|item| {
        let s = item.transform.scale;
        s.x.max(s.y).max(s.z) < 2.0
    });
    let hybrid = HybridRenderScene::new(splat_env, foreground);
    let camera = Camera::new(CAMERA_WIDTH, CAMERA_HEIGHT, FIXED_FOV_Y_RAD);
    let pass = render_hybrid_scene_camera(
        &mut backend,
        &mut background,
        &camera,
        &fixed_view(),
        &hybrid,
        CLEAR_COLOR,
    )
    .map_err(|error| io::Error::other(format!("preview render: {error}")))?;
    write_rgb_png(
        &output.join("robot_preview.png"),
        pass.color.width,
        pass.color.height,
        &pass.color.rgba8,
    )?;
    println!("wrote {}", output.display());
    Ok(())
}

/// Render a few fixed candidate views without running the episode (fast framing check).
fn fixed_test(output: &Path) -> Result<(), Box<dyn Error>> {
    fs::create_dir_all(output)?;
    let workspace = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let scene_path = workspace.join("assets/scenes/drjohnson_nav.rne.scene.toml");
    let manifest = workspace
        .join("assets/environments/voxel51_drjohnson_3dgs/voxel51_drjohnson.rne.splat.toml");
    let mut environment = DiffDriveEpisode::new(DiffDriveEpisodeConfig {
        max_steps: MAX_STEPS,
        goal_x_m: 1.0e9,
        reward: DiffDriveRewardConfig::default(),
        scene_path: Some(scene_path),
        rng_seed: 7,
        ..DiffDriveEpisodeConfig::default()
    });
    environment.reset();
    let world = environment.simulation().world();
    let mut backend = WgpuRenderBackend::new()
        .map_err(|error| io::Error::other(format!("wgpu unavailable: {error}")))?;
    let splat_env = validate_gaussian_splat_manifest_with_override(&manifest, None)
        .map_err(|error| io::Error::other(format!("splat manifest: {error}")))?;
    let mut background = load_gaussian_splat_background(backend.device(), &splat_env)
        .map_err(|error| io::Error::other(format!("splat background: {error}")))?;
    let mut foreground = build_visual_render_scene(world);
    foreground.items.retain(|item| {
        let s = item.transform.scale;
        s.x.max(s.y).max(s.z) < 2.0
    });
    let hybrid = HybridRenderScene::new(splat_env, foreground);
    let camera = Camera::new(CAMERA_WIDTH, CAMERA_HEIGHT, FIXED_FOV_Y_RAD);
    let candidates: &[([f64; 3], [f64; 3])] = &[
        ([-2.8, 2.6, 0.4], [-0.3, 0.1, -3.3]),
        ([-3.0, 3.2, -0.6], [-0.3, 0.1, -3.3]),
        ([-2.2, 3.0, 0.8], [-0.3, 0.1, -3.3]),
        ([0.2, 3.0, -0.8], [-0.3, 0.1, -3.3]),
    ];
    for (index, (pos, target)) in candidates.iter().enumerate() {
        let dir = (Vec3::new(target[0], target[1], target[2]) - Vec3::new(pos[0], pos[1], pos[2]))
            .normalize();
        let yaw = (-dir.x).atan2(-dir.z);
        let pitch = dir.y.asin();
        let view = Transform3::from_translation_rotation(
            Vec3::new(pos[0], pos[1], pos[2]),
            Quat::from_rotation_y(yaw) * Quat::from_rotation_x(pitch),
        );
        let pass = render_hybrid_scene_camera(
            &mut backend,
            &mut background,
            &camera,
            &view,
            &hybrid,
            CLEAR_COLOR,
        )
        .map_err(|error| io::Error::other(format!("fixed render: {error}")))?;
        write_rgb_png(
            &output.join(format!("fixed_{index}.png")),
            pass.color.width,
            pass.color.height,
            &pass.color.rgba8,
        )?;
    }
    println!(
        "wrote {} fixed candidates to {}",
        candidates.len(),
        output.display()
    );
    Ok(())
}

/// The grid `--localizability-grid` renders: base positions (RNE world
/// `x`, `z`) every 0.25 m over the open floor around the route, each facing
/// eight ways.
const GRID_X: (f64, f64) = (-3.4, -0.4);
const GRID_Z: (f64, f64) = (-5.3, -2.5);
const GRID_STEP_M: f64 = 0.25;
const GRID_YAWS: usize = 8;
/// Base height of the Dr Johnson robot (its scene spawn).
const GRID_BASE_Y_M: f64 = 0.25;

/// A base pose on the floor: RNE world `x`, `z` and yaw.
type FloorPose = (f64, f64, f64);

/// The localizability grid's poses.
fn grid_poses() -> Vec<FloorPose> {
    let columns = ((GRID_X.1 - GRID_X.0) / GRID_STEP_M).round() as usize + 1;
    let rows = ((GRID_Z.1 - GRID_Z.0) / GRID_STEP_M).round() as usize + 1;
    let mut poses = Vec::new();
    for row in 0..rows {
        for column in 0..columns {
            for k in 0..GRID_YAWS {
                poses.push((
                    GRID_X.0 + column as f64 * GRID_STEP_M,
                    GRID_Z.0 + row as f64 * GRID_STEP_M,
                    std::f64::consts::TAU * k as f64 / GRID_YAWS as f64,
                ));
            }
        }
    }
    poses
}

/// Poses `x,z,yaw` one per line (`#` comments), for `RNE_POSES`.
fn read_poses(path: &Path) -> Result<Vec<FloorPose>, Box<dyn Error>> {
    let mut poses = Vec::new();
    for line in fs::read_to_string(path)?.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let v: Vec<f64> = line.split(',').map(str::parse).collect::<Result<_, _>>()?;
        if v.len() != 3 {
            return Err(io::Error::other(format!("RNE_POSES line needs x,z,yaw: {line}")).into());
        }
        poses.push((v[0], v[1], v[2]));
    }
    Ok(poses)
}

/// Renders the left camera at every pose of the localizability grid (or,
/// with `RNE_POSES=FILE`, at the poses listed there), as a
/// `EuRoC` `mav0/cam0` folder (one image per pose, 1 ms apart) and
/// `grid.csv` (`timestamp_ns,x,z,yaw`), so a localizer can be run over it
/// and its result read back per pose.
fn localizability_grid(output: &Path) -> Result<(), Box<dyn Error>> {
    let data = output.join("mav0/cam0/data");
    fs::create_dir_all(&data)?;
    fs::create_dir_all(output.join("mav0/imu0"))?;
    fs::write(
        output.join("mav0/imu0/data.csv"),
        "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n",
    )?;
    let workspace = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let manifest = splat_manifest(&workspace);
    let mut backend = WgpuRenderBackend::new()
        .map_err(|error| io::Error::other(format!("wgpu unavailable: {error}")))?;
    let splat_env = validate_gaussian_splat_manifest_with_override(&manifest, None)
        .map_err(|error| io::Error::other(format!("splat manifest: {error}")))?;
    let mut background = load_gaussian_splat_background(backend.device(), &splat_env)
        .map_err(|error| io::Error::other(format!("splat background: {error}")))?;
    let hybrid = HybridRenderScene::new(splat_env, RenderScene::new());
    let camera = Camera::new(CAMERA_WIDTH, CAMERA_HEIGHT, CAMERA_FOV_Y_RAD);
    let mut cam0_csv = String::from("#timestamp [ns],filename\n");
    let mut grid_csv = String::from("timestamp_ns,x,z,yaw\n");
    let poses = match std::env::var("RNE_POSES") {
        Ok(path) => read_poses(Path::new(&path))?,
        Err(_) => grid_poses(),
    };
    let mut index = 0_u64;
    for &(x, z, yaw) in &poses {
        let base = Transform3::from_translation_rotation(
            Vec3::new(x, GRID_BASE_Y_M, z),
            Quat::from_rotation_y(yaw),
        );
        let pass = render_hybrid_scene_camera(
            &mut backend,
            &mut background,
            &camera,
            &camera_pose(base, -0.5 * STEREO_BASELINE_M),
            &hybrid,
            CLEAR_COLOR,
        )
        .map_err(|error| io::Error::other(format!("grid render: {error}")))?;
        index += 1;
        let timestamp_ns = index * 1_000_000;
        let name = format!("{timestamp_ns}.png");
        write_gray_png(
            &data.join(&name),
            pass.color.width,
            pass.color.height,
            &rgba_to_luma(&pass.color.rgba8),
        )?;
        cam0_csv.push_str(&format!("{timestamp_ns},{name}\n"));
        grid_csv.push_str(&format!("{timestamp_ns},{x:.3},{z:.3},{yaw:.6}\n"));
    }
    fs::write(output.join("mav0/cam0/data.csv"), cam0_csv)?;
    fs::write(output.join("grid.csv"), grid_csv)?;
    println!("rendered {index} grid views to {}", output.display());
    Ok(())
}

/// A textured mesh scene (glTF), drawn as one item per material part
/// (`RNE_MESH_SCENE`), in place of the splat: its file coordinates shifted by
/// `RNE_MESH_OFFSET=x,z` (0,0) in x and z.
fn mesh_render_scene(path: &Path) -> Result<RenderScene, Box<dyn Error>> {
    let offset = match std::env::var("RNE_MESH_OFFSET") {
        Ok(text) => {
            let v: Vec<f64> = text
                .split(',')
                .map(|x| x.trim().parse())
                .collect::<Result<_, _>>()
                .map_err(|_| io::Error::other(format!("bad RNE_MESH_OFFSET {text:?}")))?;
            match v[..] {
                [x, z] => Vec3::new(x, 0.0, z),
                _ => return Err(io::Error::other("RNE_MESH_OFFSET is x,z").into()),
            }
        }
        Err(_) => Vec3::ZERO,
    };
    let mut scene = RenderScene::new();
    for part in load_mesh_parts(path)? {
        scene.items.push(RenderSceneItem {
            transform: Transform3::from_translation_rotation(offset, Quat::IDENTITY),
            shape: VisualShape::DynamicMesh,
            color_rgba: part.base_color_rgba.map_or([1.0; 4], |c| c),
            mesh: Some(std::sync::Arc::new(part.mesh)),
            base_color_texture: part.base_color_texture.map(std::sync::Arc::new),
            material: part.material,
        });
    }
    Ok(scene)
}

/// `--mesh-test OUT`: the bounds of `RNE_MESH_SCENE` and a few camera views
/// from its centre, to check a mesh scene before using it.
fn mesh_test(output: &Path) -> Result<(), Box<dyn Error>> {
    fs::create_dir_all(output)?;
    let path = std::env::var("RNE_MESH_SCENE").map_err(|_| io::Error::other("RNE_MESH_SCENE"))?;
    let scene = mesh_render_scene(Path::new(&path))?;
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for item in &scene.items {
        for p in &item.mesh.as_ref().expect("mesh").positions {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    println!("{} parts, bounds {lo:?} .. {hi:?}", scene.items.len());
    let mut backend = WgpuRenderBackend::new()
        .map_err(|error| io::Error::other(format!("wgpu unavailable: {error}")))?;
    let camera = Camera::new(CAMERA_WIDTH, CAMERA_HEIGHT, CAMERA_FOV_Y_RAD);
    let centre = Vec3::new(
        0.5 * f64::from(lo[0] + hi[0]),
        GRID_BASE_Y_M,
        0.5 * f64::from(lo[2] + hi[2]),
    );
    for k in 0..4 {
        let yaw = std::f64::consts::FRAC_PI_2 * f64::from(k);
        let base = Transform3::from_translation_rotation(centre, Quat::from_rotation_y(yaw));
        let pass = backend
            .render_scene_camera(&camera, &camera_pose(base, 0.0), &scene, CLEAR_COLOR)
            .map_err(|error| io::Error::other(format!("mesh render: {error}")))?;
        write_rgb_png(
            &output.join(format!("view_{k}.png")),
            pass.color.width,
            pass.color.height,
            &pass.color.rgba8,
        )?;
    }
    Ok(())
}

#[allow(clippy::too_many_lines)] // TODO(cleanup): split (223/150 lines); see PR body
fn main() -> Result<(), Box<dyn Error>> {
    if let Some(out) = std::env::args().skip_while(|a| a != "--mesh-test").nth(1) {
        return mesh_test(Path::new(&out));
    }
    let raw_args: Vec<String> = std::env::args().skip(1).collect();
    if raw_args.iter().any(|a| a == "--localizability-grid") {
        let output = raw_args
            .iter()
            .find(|a| !a.starts_with("--"))
            .map(PathBuf::from)
            .ok_or_else(|| {
                io::Error::other(
                    "usage: 113_drjohnson_euroc_export OUTPUT_DIR --localizability-grid",
                )
            })?;
        return localizability_grid(&output);
    }
    if raw_args.iter().any(|a| a == "--robot-preview") {
        let output = raw_args
            .iter()
            .find(|a| !a.starts_with("--"))
            .map(PathBuf::from)
            .ok_or_else(|| {
                io::Error::other("usage: 113_drjohnson_euroc_export OUTPUT_DIR [--robot-preview]")
            })?;
        return robot_preview(&output);
    }
    if raw_args.iter().any(|a| a == "--fixed-test") {
        let output = raw_args
            .iter()
            .find(|a| !a.starts_with("--"))
            .map(PathBuf::from)
            .ok_or_else(|| {
                io::Error::other("usage: 113_drjohnson_euroc_export OUTPUT_DIR [--fixed-test]")
            })?;
        return fixed_test(&output);
    }
    let output = std::env::args_os()
        .nth(1)
        .map(PathBuf::from)
        .ok_or_else(|| io::Error::other("usage: 113_drjohnson_euroc_export OUTPUT_DIR"))?;
    for dir in [
        output.join("mav0/cam0/data"),
        output.join("mav0/cam1/data"),
        output.join("mav0/imu0"),
        output.join("preview_rgb/cam0"),
        output.join("preview_rgb/cam1"),
        output.join("preview_fixed"),
    ] {
        fs::create_dir_all(dir)?;
    }

    let workspace = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let scene_path = workspace.join("assets/scenes/drjohnson_nav.rne.scene.toml");
    let manifest = splat_manifest(&workspace);
    let (route, max_steps) = route_from_env().map_err(io::Error::other)?;

    // Start pose comes from the scene robot asset
    // (dataset_diff_drive_drjohnson: calibrated Dr Johnson spawn).
    let mut environment = DiffDriveEpisode::new(DiffDriveEpisodeConfig {
        max_steps,
        goal_x_m: 1.0e9,
        reward: DiffDriveRewardConfig::default(),
        scene_path: Some(scene_path),
        rng_seed: 7,
        ..DiffDriveEpisodeConfig::default()
    });
    let initial = environment.reset();
    if initial.is_done() {
        return Err(io::Error::other("episode ended during reset").into());
    }
    let mut observation = initial.observation;
    let mut backend = WgpuRenderBackend::new()
        .map_err(|error| io::Error::other(format!("wgpu unavailable: {error}")))?;
    let splat_env = validate_gaussian_splat_manifest_with_override(&manifest, None)
        .map_err(|error| io::Error::other(format!("splat manifest: {error}")))?;
    // Optional: walkers (RNE_WALKERS), a shifted start waypoint
    // (RNE_START_WAYPOINT), no preview images (RNE_NO_PREVIEW).
    let mut walkers = walkers::Walkers::from_env();
    if let Some(w) = walkers.as_mut() {
        // The walkers keep to the route's positions (headings aside).
        w.set_route(&route.iter().map(|&[x, z, _]| [x, z]).collect::<Vec<_>>());
    }
    // RNE_WALKER_SCENE: walkers with roles (scene_walkers.rs).
    let mut scene_walkers = match (std::env::var_os("RNE_WALKER_SCENE"), walkers.as_ref()) {
        (Some(path), Some(w)) => Some(
            scene_walkers::SceneWalkers::load(Path::new(&path), w.phases.len())
                .map_err(|error| io::Error::other(format!("walker scene: {error}")))?,
        ),
        _ => None,
    };
    let mut background = match &walkers {
        Some(w) => GaussianSplatBackground::from_environment_with_actors(
            backend.device(),
            &splat_env,
            w.actors(),
        ),
        None => load_gaussian_splat_background(backend.device(), &splat_env),
    }
    .map_err(|error| io::Error::other(format!("splat background: {error}")))?;
    let no_preview = std::env::var_os("RNE_NO_PREVIEW").is_some();
    let overview = std::env::var("RNE_OVERVIEW")
        .ok()
        .map(|text| parse_overview(&text).expect("RNE_OVERVIEW: x,y,z,tx,ty,tz"));
    let people_masks = std::env::var_os("RNE_PEOPLE_MASKS").is_some();
    if people_masks {
        fs::create_dir_all(output.join("mav0/cam0_mask"))?;
    }
    let mut people_csv = String::from("timestamp_ns,walker,x,z,yaw_phase\n");
    let hybrid = HybridRenderScene::new(splat_env.clone(), RenderScene::new());
    let mesh_scene = std::env::var("RNE_MESH_SCENE")
        .ok()
        .map(|path| mesh_render_scene(Path::new(&path)))
        .transpose()?;
    let camera = Camera::new(CAMERA_WIDTH, CAMERA_HEIGHT, CAMERA_FOV_Y_RAD);
    // Carries the last velocity, so the accelerometer feels the robot's motion.
    let mut imu_state = ImuState::default();

    let mut cam0_csv = String::from("#timestamp [ns],filename\n");
    let mut cam1_csv = String::from("#timestamp [ns],filename\n");
    let mut imu_csv = String::from(
        "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n",
    );
    let mut gt_tum = String::new();
    let mut wheel = wheel_odom::WheelOdometry::new(11);
    let mut wheel_tum = String::from("# timestamp tx ty tz qx qy qz qw\n");
    let mut frames = 0_u64;
    let mut imu_count = 0_u64;

    let mut waypoint_index: usize = std::env::var("RNE_START_WAYPOINT")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    for step in 0..max_steps {
        let action = follow_route(
            &route,
            &mut waypoint_index,
            observation.base_x_m,
            observation.base_z_m,
            observation.base_yaw_rad,
        );
        let result = environment.step(action);
        observation = result.observation;
        let sim = environment.simulation();
        let timestamp_ns = sim.sim_time().ticks();
        let world = sim.world();

        let (gyro, accel) = base_imu(&environment, imu_count, &mut imu_state);
        imu_csv.push_str(&format!(
            "{timestamp_ns},{},{},{},{},{},{}\n",
            gyro.x, gyro.y, gyro.z, accel.x, accel.y, accel.z,
        ));
        imu_count += 1;

        let base = Transform3::from_translation_rotation(
            Vec3::new(
                observation.base_x_m,
                observation.base_y_m,
                observation.base_z_m,
            ),
            Quat::from_rotation_y(observation.base_yaw_rad),
        );
        if step % CAMERA_PERIOD_STEPS == 0 {
            // The actors shown in this frame, and where.
            let mut walker_poses: Vec<(usize, Transform3)> = Vec::new();
            if let Some(w) = walkers.as_mut() {
                let t_s = timestamp_ns as f64 * 1e-9;
                let mut shown = Vec::new();
                for i in 0..w.phases.len() {
                    if scene_walkers.as_ref().is_some_and(|sw| i >= sw.len()) {
                        continue;
                    }
                    let (pose, phase) = if let Some(sw) = scene_walkers.as_mut() {
                        let (pose, phase) = sw.state(
                            i,
                            t_s,
                            (observation.base_x_m, observation.base_z_m),
                            w.scale,
                            w.strides[i],
                            w.gait_phases(i),
                        );
                        let standing = sw.stands(i).then(|| w.standing_frame(i, t_s)).flatten();
                        (pose, standing.unwrap_or(phase))
                    } else if w.route_mode {
                        w.state_route(i, t_s)
                    } else if w.crowd {
                        w.state_crowd(
                            i,
                            t_s,
                            observation.base_x_m,
                            observation.base_z_m,
                            observation.base_yaw_rad,
                        )
                    } else if w.ahead {
                        w.state_ahead(
                            i,
                            t_s,
                            observation.base_x_m,
                            observation.base_z_m,
                            observation.base_yaw_rad,
                        )
                    } else {
                        w.state(i, t_s)
                    };
                    shown.push((i, pose, phase));
                    people_csv.push_str(&format!(
                        "{timestamp_ns},{i},{:.4},{:.4},{phase}\n",
                        pose.translation.x, pose.translation.z
                    ));
                }
                let yaw = observation.base_yaw_rad;
                let (eye, ahead) = match overview {
                    Some((eye, target)) => {
                        ((eye[0], eye[2]), (target[0] - eye[0], target[2] - eye[2]))
                    }
                    None => (
                        (observation.base_x_m, observation.base_z_m),
                        (yaw.cos(), -yaw.sin()),
                    ),
                };
                let drawn = w.draw(&shown, eye, ahead);
                for actor in 0..background.actor_count() {
                    if !drawn.iter().any(|d| d.0 == actor) {
                        background
                            .set_actor_pose(backend.queue(), actor, None)
                            .map_err(|error| io::Error::other(format!("walker: {error}")))?;
                    }
                }
                for (actor, pose, asset) in drawn {
                    background
                        .replace_actor_asset(backend.queue(), actor, asset)
                        .and_then(|()| {
                            background.set_actor_pose(backend.queue(), actor, Some(&pose))
                        })
                        .map_err(|error| io::Error::other(format!("walker: {error}")))?;
                    walker_poses.push((actor, pose));
                }
            }
            for (side, lateral, csv) in [
                (0_u16, -0.5 * STEREO_BASELINE_M, &mut cam0_csv),
                (1_u16, 0.5 * STEREO_BASELINE_M, &mut cam1_csv),
            ] {
                if overview.is_some() {
                    continue;
                }
                let pose = camera_pose(base, lateral);
                let pass = match &mesh_scene {
                    Some(scene) => backend.render_scene_camera(&camera, &pose, scene, CLEAR_COLOR),
                    None => render_hybrid_scene_camera(
                        &mut backend,
                        &mut background,
                        &camera,
                        &pose,
                        &hybrid,
                        CLEAR_COLOR,
                    ),
                }
                .map_err(|error| io::Error::other(format!("render: {error}")))?;
                let luma = rgba_to_luma(&pass.color.rgba8);
                let name = format!("{timestamp_ns}.png");
                let dir = if side == 0 { "cam0" } else { "cam1" };
                write_gray_png(
                    &output.join(format!("mav0/{dir}/data/{name}")),
                    pass.color.width,
                    pass.color.height,
                    &luma,
                )?;
                if !no_preview || (side == 0 && frames.is_multiple_of(20)) {
                    write_rgb_png(
                        &output.join(format!("preview_rgb/{dir}/{name}")),
                        pass.color.width,
                        pass.color.height,
                        &pass.color.rgba8,
                    )?;
                }
                if side == 0 && people_masks && mesh_scene.is_none() && !walker_poses.is_empty() {
                    for (i, _) in &walker_poses {
                        background
                            .set_actor_pose(backend.queue(), *i, None)
                            .map_err(|error| io::Error::other(format!("walker: {error}")))?;
                    }
                    let empty = render_hybrid_scene_camera(
                        &mut backend,
                        &mut background,
                        &camera,
                        &pose,
                        &hybrid,
                        CLEAR_COLOR,
                    )
                    .map_err(|error| io::Error::other(format!("mask render: {error}")))?;
                    for (i, walker_pose) in &walker_poses {
                        background
                            .set_actor_pose(backend.queue(), *i, Some(walker_pose))
                            .map_err(|error| io::Error::other(format!("walker: {error}")))?;
                    }
                    let mask = people_mask(&pass.color.rgba8, &empty.color.rgba8);
                    write_gray_png(
                        &output.join(format!("mav0/cam0_mask/{name}")),
                        pass.color.width,
                        pass.color.height,
                        &mask,
                    )?;
                }
                csv.push_str(&format!("{timestamp_ns},{name}\n"));
            }
            frames += 1;
        }

        // Fixed overview camera: URDF LinkVisuals (base mesh, mast, bar).
        let fixed_period = if overview.is_some() {
            CAMERA_PERIOD_STEPS
        } else {
            FIXED_PERIOD_STEPS
        };
        if !no_preview && mesh_scene.is_none() && step % fixed_period == 0 {
            let fixed_view = overview.map_or_else(fixed_view, |(eye, at)| view_from_to(eye, at));
            let fixed_camera = Camera::new(CAMERA_WIDTH, CAMERA_HEIGHT, FIXED_FOV_Y_RAD);
            // The robot is drawn over the people (they are not in the splat's
            // depth), so a film of them goes without it.
            let mut foreground = if overview.is_some() {
                RenderScene::new()
            } else {
                build_visual_render_scene(world)
            };
            foreground.items.retain(|item| {
                let s = item.transform.scale;
                s.x.max(s.y).max(s.z) < 2.0
            });
            let hybrid_fixed = HybridRenderScene::new(splat_env.clone(), foreground);
            let fixed = render_hybrid_scene_camera(
                &mut backend,
                &mut background,
                &fixed_camera,
                &fixed_view,
                &hybrid_fixed,
                CLEAR_COLOR,
            )
            .map_err(|error| io::Error::other(format!("fixed render: {error}")))?;
            write_rgb_png(
                &output.join(format!("preview_fixed/{timestamp_ns}.png")),
                fixed.color.width,
                fixed.color.height,
                &fixed.color.rgba8,
            )?;
        }

        let odometry = wheel.step(
            observation.base_x_m,
            observation.base_z_m,
            observation.base_yaw_rad,
        );
        wheel_tum.push_str(&wheel_odom::tum_line(timestamp_ns, odometry));
        let q = Quat::from_rotation_y(observation.base_yaw_rad);
        gt_tum.push_str(&format!(
            "{timestamp_ns} {} {} {} {} {} {} {}\n",
            observation.base_x_m, observation.base_y_m, observation.base_z_m, q.x, q.y, q.z, q.w,
        ));

        if result.is_done() {
            break;
        }
    }

    fs::write(output.join("mav0/cam0/data.csv"), cam0_csv)?;
    fs::write(output.join("mav0/cam1/data.csv"), cam1_csv)?;
    fs::write(output.join("mav0/imu0/data.csv"), imu_csv)?;
    fs::write(output.join("gt.tum"), gt_tum)?;
    fs::write(output.join("wheel_odom.tum"), wheel_tum)?;
    if walkers.is_some() {
        fs::write(output.join("people.csv"), people_csv)?;
    }

    let f = focal_length_px();
    // Pixel (0, 0) is the first pixel's centre to visloc-rs, so the image's
    // centre is half a pixel before the middle of the size.
    let (cx, cy) = (
        0.5 * f64::from(CAMERA_WIDTH - 1),
        0.5 * f64::from(CAMERA_HEIGHT - 1),
    );
    // RNE's camera frame is OpenGL (x right, y up, -z forward); Basalt's camera
    // frame is OpenCV (x right, y down, +z forward), so compose with a 180 deg
    // flip about the camera x axis.
    let q = Quat::from_rotation_y(-std::f64::consts::FRAC_PI_2)
        * Quat::from_rotation_x(std::f64::consts::PI);
    let calib = format!(
        r#"{{
  "value0": {{
    "T_imu_cam": [
      {{"px": {fwd}, "py": {up}, "pz": {neg_half_b}, "qx": {qx}, "qy": {qy}, "qz": {qz}, "qw": {qw}}},
      {{"px": {fwd}, "py": {up}, "pz": {half_b}, "qx": {qx}, "qy": {qy}, "qz": {qz}, "qw": {qw}}}
    ],
    "intrinsics": [
      {{"camera_type": "ds", "intrinsics": {{"fx": {f}, "fy": {f}, "cx": {cx}, "cy": {cy}, "xi": 0.0, "alpha": 0.0}}}},
      {{"camera_type": "ds", "intrinsics": {{"fx": {f}, "fy": {f}, "cx": {cx}, "cy": {cy}, "xi": 0.0, "alpha": 0.0}}}}
    ],
    "resolution": [[{w}, {h}], [{w}, {h}]],
    "calib_accel_bias": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "calib_gyro_bias": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "imu_update_rate": {rate},
    "accel_noise_std": [0.016, 0.016, 0.016],
    "gyro_noise_std": [0.000282, 0.000282, 0.000282],
    "accel_bias_std": [0.001, 0.001, 0.001],
    "gyro_bias_std": [0.0001, 0.0001, 0.0001],
    "T_mocap_world": {{"px": 0.0, "py": 0.0, "pz": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}},
    "T_imu_marker": {{"px": 0.0, "py": 0.0, "pz": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0}},
    "mocap_time_offset_ns": 0,
    "mocap_to_imu_offset_ns": 0,
    "cam_time_offset_ns": 0
  }}
}}
"#,
        fwd = CAMERA_FORWARD_M,
        up = CAMERA_HEIGHT_OFFSET_M,
        half_b = 0.5 * STEREO_BASELINE_M,
        neg_half_b = -0.5 * STEREO_BASELINE_M,
        qx = q.x,
        qy = q.y,
        qz = q.z,
        qw = q.w,
        w = CAMERA_WIDTH,
        h = CAMERA_HEIGHT,
        rate = IMU_UPDATE_RATE_HZ,
    );
    fs::write(output.join("visloc_calib.json"), calib)?;

    println!(
        "exported {frames} stereo frames, {imu_count} imu samples to {}",
        output.display()
    );
    Ok(())
}

/// The base's noise-free IMU now: angular velocity (rad/s) and specific force
/// (m/s^2), body frame. `state` holds the last sample's velocity: the
/// accelerometer needs it to feel the robot speed up and turn, not gravity alone.
fn base_imu(environment: &DiffDriveEpisode, index: u64, state: &mut ImuState) -> (Vec3, Vec3) {
    let sim = environment.simulation();
    let spec = ImuSpec::default();
    let sample = sample_imu_stateful(
        sim.world(),
        sim.robot().base_link,
        &spec,
        SensorNoiseKey::new(0, spec.seed, 0, index),
        sim.sim_time(),
        state,
    );
    (
        sample.angular_velocity_rad_s,
        sample.linear_acceleration_m_s2,
    )
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use rne_ai::{DiffDriveAction, DiffDriveEpisode, DiffDriveEpisodeConfig, Episode};
    use rne_sensor::ImuState;

    use super::{
        base_imu, parse_overview, parse_route, people_mask, view_from_to, Vec3, IMU_UPDATE_RATE_HZ,
    };

    #[test]
    fn imu_feels_the_robot_turning() {
        let workspace = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let mut environment = DiffDriveEpisode::new(DiffDriveEpisodeConfig {
            goal_x_m: 1.0e9,
            scene_path: Some(workspace.join("assets/scenes/drjohnson_nav.rne.scene.toml")),
            ..DiffDriveEpisodeConfig::default()
        });
        let mut last = environment.reset().observation;
        let mut state = ImuState::default();
        for step in 0..30 {
            // A steady turn while driving.
            let now = environment
                .step(DiffDriveAction {
                    left_velocity_rad_s: 3.0,
                    right_velocity_rad_s: 5.0,
                })
                .observation;
            let (gyro, a) = base_imu(&environment, step, &mut state);
            let speed_m_s = (now.base_x_m - last.base_x_m).hypot(now.base_z_m - last.base_z_m)
                * IMU_UPDATE_RATE_HZ;
            last = now;
            if step < 20 {
                continue;
            }
            let centripetal = speed_m_s * gyro.y.abs();
            assert!(centripetal > 0.1, "the robot turns: {centripetal}");
            assert!(
                (a.x.hypot(a.z) - centripetal).abs() < 0.02 * centripetal,
                "{a:?} against {centripetal}"
            );
            assert!((a.y - 9.81).abs() < 1e-6, "gravity: {a:?}");
        }
    }

    #[test]
    fn an_overview_looks_from_one_point_at_another() {
        let (eye, target) = parse_overview("1, 2,3, 1,2,-1").unwrap();
        let view = view_from_to(eye, target);
        let ahead = view.rotation * Vec3::new(0.0, 0.0, -1.0);
        assert!((ahead - Vec3::new(0.0, 0.0, -1.0)).length() < 1e-9);
        assert_eq!(view.translation, Vec3::new(1.0, 2.0, 3.0));
        assert!(parse_overview("1,2,3").is_none());
        assert!(parse_overview("1,2,3,4,5,x").is_none());
    }

    #[test]
    fn people_mask_marks_the_pixels_the_walkers_change() {
        // Three RGBA pixels: unchanged, changed by 9 in green, changed by 8 only.
        let with = [10, 20, 30, 255, 10, 29, 30, 255, 18, 20, 30, 255];
        let without = [10, 20, 30, 255, 10, 20, 30, 255, 10, 20, 30, 0];
        assert_eq!(people_mask(&with, &without), vec![0, 255, 0]);
    }

    #[test]
    fn route_parses_and_rejects_bad_input() {
        let route = parse_route("1,2; -3.5,4 ;").unwrap();
        assert_eq!(
            route.iter().map(|p| [p[0], p[1]]).collect::<Vec<_>>(),
            vec![[1.0, 2.0], [-3.5, 4.0]]
        );
        assert!(route.iter().all(|p| p[2].is_nan()));
        assert_eq!(parse_route("1,2;3,4,0.5").unwrap()[1], [3.0, 4.0, 0.5]);
        assert!(parse_route("1,2").is_err());
        assert!(parse_route("1,2;3").is_err());
        assert!(parse_route("1,2;3,4,5,6").is_err());
        assert!(parse_route("1,2;x,4").is_err());
    }
}
