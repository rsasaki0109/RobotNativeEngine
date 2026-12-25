//! Draws a scene, or a run as an animation, to a PNG on the CPU.

use super::lidar::scans;
use super::package::has_extension;
use super::stepper::{Motion, RecordingStepper, RunStepper};
use crate::{build_episode_setup, EpisodeSetup};
use anyhow::{bail, ensure, Context as _, Result};
use rne_ai::{build_visual_render_scene, SCENE_RECORDING_EXTENSION};
use rne_assets::{is_scene_asset_path, load_scene_bundle, mesh_package_roots, RunPhysicsBackend};
use rne_ecs::Name;
use rne_math::{Quat, Transform3, Vec3};
use rne_physics::RaycastQuery;
use rne_render::{Camera, MeshRenderCache, RenderScene, TriangleMesh, VisualShape};
use rne_render_cpu::{CpuRayTracer, CpuRayTracerConfig};
use rne_robot::{Link, Robot};
use rne_world::world_transform_of;
use std::collections::HashMap;
use std::fs::File;
use std::io::BufWriter;
use std::num::NonZeroUsize;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

const SKY_RGBA: [f32; 4] = [0.62, 0.72, 0.85, 1.0];
const GROUND_RGBA: [f32; 4] = [0.42, 0.42, 0.40, 1.0];
const GRID_RGBA: [f32; 4] = [0.22, 0.22, 0.22, 1.0];
/// Grid lines drawn on each side of the robot, one metre apart.
const GRID_HALF_LINES: i32 = 10;
const FOV_Y_RAD: f64 = 0.7;
const MAX_SIDE_PX: u32 = 4096;
const MARKER_RGBA: [f32; 4] = [0.1, 0.75, 0.3, 1.0];
/// Radius of a marked point, as a part of the camera's distance.
const MARKER_SCALE: f64 = 0.015;
const SCAN_RGBA: [f32; 4] = [0.95, 0.12, 0.2, 1.0];
/// Radius of a LiDAR return's marker, as a part of the camera's distance.
const SCAN_MARKER_SCALE: f64 = 0.004;
/// Frame rate of a run's animation, in hertz.
const ANIMATION_HZ: u16 = 10;
/// Longest animation, in frames; a longer run is cut there.
const MAX_FRAMES: usize = 300;

/// Arguments of `rne-asset preview`.
#[derive(clap::Args, Debug)]
pub(crate) struct PreviewArgs {
    /// `.rne.scene.toml` for a still; `.rne.run.toml`, or an `.rne-recording`
    /// from `SceneSim` in Python, for an animated PNG.
    path: PathBuf,
    /// Output PNG. An animation plays in any browser.
    #[arg(short, long, default_value = "preview.png")]
    out: PathBuf,
    /// Image width in pixels (default: 800, or 560 for an animation).
    #[arg(long, value_parser = clap::value_parser!(u32).range(16..=i64::from(MAX_SIDE_PX)))]
    width: Option<u32>,
    /// Image height in pixels (default: 600, or 420 for an animation).
    #[arg(long, value_parser = clap::value_parser!(u32).range(16..=i64::from(MAX_SIDE_PX)))]
    height: Option<u32>,
    /// Compass angle to look from, in degrees; 0 looks at the robot's front (+X).
    #[arg(long, default_value_t = 60.0, allow_negative_numbers = true)]
    azimuth_deg: f64,
    /// Angle above the horizon to look from, in degrees. By default 25, or
    /// higher where something would hide the robot.
    #[arg(long, allow_negative_numbers = true)]
    elevation_deg: Option<f64>,
    /// Move the camera away (above 1) or closer (below 1).
    #[arg(long, default_value_t = 1.0)]
    zoom_out: f64,
}

impl PreviewArgs {
    fn is_animation(&self) -> bool {
        super::is_run_manifest_path(&self.path) || self.is_recording()
    }

    fn is_recording(&self) -> bool {
        self.path
            .extension()
            .is_some_and(|extension| extension == SCENE_RECORDING_EXTENSION)
    }

    fn size(&self) -> (u32, u32) {
        let (width, height) = if self.is_animation() {
            (560, 420)
        } else {
            (800, 600)
        };
        (self.width.unwrap_or(width), self.height.unwrap_or(height))
    }
}

/// Renders the scene, run or recording named by `args` to a PNG file.
pub(crate) fn preview_command(args: &PreviewArgs) -> Result<()> {
    ensure!(
        args.azimuth_deg.is_finite()
            && args.elevation_deg.is_none_or(|angle| angle.abs() < 90.0)
            && args.zoom_out.is_finite()
            && args.zoom_out > 0.0,
        "the elevation must lie between -90 and 90 degrees and --zoom-out must be above zero"
    );
    if is_scene_asset_path(&args.path) {
        let setup = build_episode_setup(&args.path, None, RunPhysicsBackend::Rapier)?;
        let mut renderer = SceneRenderer::new(&args.path, args, &setup, &[])?;
        let scene = renderer.capture(&setup)?;
        write_png(args, &renderer.draw(&[scene]))?;
    } else if args.is_recording() {
        write_png(args, &render_recording(args)?)?;
    } else if args.is_animation() {
        let mut run = RunStepper::new(&args.path)?;
        let scene = run.scene.clone();
        write_png(args, &render_motion(args, &scene, &[], &mut run)?)?;
    } else {
        bail!("expected a .rne.scene.toml, .rne.run.toml or .{SCENE_RECORDING_EXTENSION} file");
    }
    println!("wrote {}", args.out.display());
    Ok(())
}

fn render_recording(args: &PreviewArgs) -> Result<Vec<Vec<u8>>> {
    let mut motion = RecordingStepper::new(&args.path)?;
    let scene = motion.recording.scene.clone();
    let markers: Vec<Vec3> = motion
        .recording
        .markers_m
        .iter()
        .copied()
        .map(Vec3::from)
        .collect();
    let frames = render_motion(args, &scene, &markers, &mut motion)?;
    // Not before the end, which a long recording's drawing does not reach.
    let finished = !motion.advance()?;
    let error_m = motion.end_error_m();
    if finished && error_m > 1.0e-3 {
        eprintln!(
            "warning: this is not what was recorded: a robot ends {error_m:.3} m away from where \
             it did. Did the scene, the robot or the engine change since?"
        );
    }
    Ok(frames)
}

/// Draws a motion at [`ANIMATION_HZ`].
fn render_motion(
    args: &PreviewArgs,
    scene: &Path,
    markers: &[Vec3],
    motion: &mut impl Motion,
) -> Result<Vec<Vec<u8>>> {
    let mut renderer = SceneRenderer::new(scene, args, motion.setup(), markers)?;
    let mut scenes = vec![renderer.capture(motion.setup())?];
    while motion.advance()? {
        let time_s = motion.time_s();
        if time_s * f64::from(ANIMATION_HZ) >= scenes.len() as f64 {
            if scenes.len() == MAX_FRAMES {
                eprintln!("the animation stops at {time_s:.0} s of simulated time");
                break;
            }
            scenes.push(renderer.capture(motion.setup())?);
        }
    }
    eprintln!("drawing {} frames", scenes.len());
    Ok(renderer.draw(&scenes))
}

/// What one frame shows, and how far the robot has moved over the ground.
struct CapturedScene {
    scene: RenderScene,
    moved: Vec3,
}

struct SceneRenderer {
    camera: Camera,
    meshes: MeshRenderCache,
    /// Addresses of loaded meshes to their copies for `upright_textures`.
    upright: HashMap<usize, Arc<TriangleMesh>>,
    mesh_roots: Vec<PathBuf>,
    /// First robot's base link and where it stood when the camera was placed.
    followed: Option<(rne_ecs::Entity, Vec3)>,
    /// Point the camera looks at in the first frame, and the robot's radius.
    center: Vec3,
    radius_m: f64,
    distance_m: f64,
    candidates: Vec<ViewCandidate>,
    /// Points to mark, in the world.
    markers: Vec<Vec3>,
}

/// A direction to look from and the free distance along it in every frame so far.
struct ViewCandidate {
    rotation: Quat,
    clear_m: f64,
}

impl SceneRenderer {
    /// Places the camera so that every robot and marker fits in the first frame.
    fn new(
        scene: &Path,
        args: &PreviewArgs,
        setup: &EpisodeSetup,
        markers: &[Vec3],
    ) -> Result<Self> {
        let bundle = load_scene_bundle(scene)?;
        let (width, height) = args.size();
        let mut renderer = Self {
            camera: Camera {
                width,
                height,
                fov_y_rad: FOV_Y_RAD,
                near_m: 0.01,
                far_m: 1000.0,
            },
            meshes: MeshRenderCache::new(),
            upright: HashMap::new(),
            mesh_roots: mesh_package_roots(&bundle),
            followed: setup.controller_robots.first().and_then(|(_, robot)| {
                let base = setup.world.get::<Robot>(*robot)?.base_link;
                Some((base, world_transform_of(&setup.world, base).translation))
            }),
            center: Vec3::ZERO,
            radius_m: 0.0,
            distance_m: 0.0,
            candidates: Vec::new(),
            markers: markers.to_vec(),
        };
        let items = renderer.scene_items(setup)?;
        (renderer.center, renderer.radius_m) = robot_bounds(setup, &items);
        // Leave room to see what a moving robot meets.
        let room = if args.is_animation() { 1.5 } else { 1.0 };
        let shown_m = markers
            .iter()
            .map(|marker| marker.distance(renderer.center))
            .fold(renderer.radius_m * room, f64::max);
        renderer.distance_m = shown_m / (FOV_Y_RAD * 0.5).sin() * args.zoom_out;
        // Yaw about +Y takes the camera's own +Z (backward) to the direction
        // it stands in, so 90 degrees of yaw stands it in front, on +X.
        let yaw = std::f64::consts::FRAC_PI_2 - args.azimuth_deg.to_radians();
        let elevations_deg = args
            .elevation_deg
            .map_or_else(|| vec![25.0, 40.0, 55.0, 70.0, 85.0], |angle| vec![angle]);
        renderer.candidates = elevations_deg
            .into_iter()
            .map(|angle: f64| ViewCandidate {
                rotation: Quat::from_rotation_y(yaw) * Quat::from_rotation_x(-angle.to_radians()),
                clear_m: f64::INFINITY,
            })
            .collect();
        Ok(renderer)
    }

    /// How far the robot has moved over the ground since the first frame.
    fn moved(&self, setup: &EpisodeSetup) -> Vec3 {
        self.followed.map_or(Vec3::ZERO, |(base, start)| {
            let mut moved = world_transform_of(&setup.world, base).translation - start;
            moved.y = 0.0;
            moved
        })
    }

    /// Notes what stands between the robot and each camera position now.
    fn watch_view(&mut self, setup: &EpisodeSetup) -> Result<()> {
        let center = self.center + self.moved(setup);
        for candidate in &mut self.candidates {
            let direction = candidate.rotation * Vec3::Z;
            let hits = setup
                .backend
                .raycast(
                    setup.physics_world,
                    RaycastQuery {
                        origin_m: center,
                        direction,
                        max_distance_m: self.distance_m,
                    },
                )
                .map_err(|error| anyhow::anyhow!("raycast: {error}"))?;
            // Only what is fixed in place counts: the robot may hit itself.
            let blocked_m = hits
                .iter()
                .filter(|hit| setup.world.get::<Link>(hit.entity).is_none())
                .map(|hit| hit.distance_m)
                .fold(f64::INFINITY, f64::min);
            candidate.clear_m = candidate.clear_m.min(blocked_m);
        }
        Ok(())
    }

    /// Takes the lowest clear view, or else stands inside the closest obstacle
    /// of the most open one, such as under a ceiling.
    fn choose_view(&self) -> Transform3 {
        let clear = |candidate: &&ViewCandidate| candidate.clear_m > self.distance_m;
        let open = |a: &&ViewCandidate, b: &&ViewCandidate| a.clear_m.total_cmp(&b.clear_m);
        let best = self
            .candidates
            .iter()
            .find(clear)
            .or_else(|| self.candidates.iter().max_by(open));
        let Some(best) = best else {
            return Transform3::IDENTITY;
        };
        // Never closer than the robot's own size: that shows nothing.
        let distance_m = self
            .distance_m
            .min((best.clear_m * 0.95).max(self.radius_m * 1.2));
        Transform3::from_translation_rotation(
            self.center + best.rotation * Vec3::Z * distance_m,
            best.rotation,
        )
    }

    fn scene_items(&mut self, setup: &EpisodeSetup) -> Result<RenderScene> {
        let mut scene = build_visual_render_scene(&setup.world);
        let roots: Vec<&Path> = self.mesh_roots.iter().map(PathBuf::as_path).collect();
        self.meshes.resolve_scene(&mut scene, &roots)?;
        self.upright_textures(&mut scene);
        Ok(scene)
    }

    /// OBJ and COLLADA count texture rows from the bottom. The ray tracer counts
    /// them from the top, as glTF does, and would draw the others upside down.
    fn upright_textures(&mut self, scene: &mut RenderScene) {
        for item in &mut scene.items {
            let VisualShape::Mesh { path, .. } = &item.shape else {
                continue;
            };
            let from_bottom = ["obj", "dae"]
                .iter()
                .any(|extension| has_extension(Path::new(path), extension));
            let Some(mesh) = item.mesh.as_mut() else {
                continue;
            };
            if !from_bottom || item.base_color_texture.is_none() {
                continue;
            }
            // `meshes` keeps every loaded mesh, so an address is not used again.
            let upright = self
                .upright
                .entry(Arc::as_ptr(mesh) as usize)
                .or_insert_with(|| {
                    let mut copy = TriangleMesh::clone(mesh);
                    for texcoord in &mut copy.texcoords {
                        texcoord[1] = 1.0 - texcoord[1];
                    }
                    Arc::new(copy)
                });
            *mesh = Arc::clone(upright);
        }
    }

    /// Records what the scene looks like now, to be drawn later.
    fn capture(&mut self, setup: &EpisodeSetup) -> Result<CapturedScene> {
        self.watch_view(setup)?;
        let mut scene = self.scene_items(setup)?;
        let moved = self.moved(setup);
        draw_ground(&mut scene, setup, self.center + moved);
        draw_scans(&mut scene, setup, self.distance_m * SCAN_MARKER_SCALE);
        for marker in &self.markers {
            scene.items.push(RenderScene::item_from_visual(
                rne_world::Transform3::from_translation_rotation(*marker, Quat::IDENTITY),
                VisualShape::Sphere {
                    radius_m: self.distance_m * MARKER_SCALE,
                },
                MARKER_RGBA,
                rne_world::Transform3::IDENTITY,
            ));
        }
        Ok(CapturedScene { scene, moved })
    }

    /// Draws every scene from one view that suits them all.
    fn draw(&self, scenes: &[CapturedScene]) -> Vec<Vec<u8>> {
        let view = self.choose_view();
        let draw_one = |captured: &CapturedScene, threads: usize| {
            let mut view = view;
            // Follow the robot over the ground, but let it rise and fall.
            view.translation += captured.moved;
            let tracer = CpuRayTracer::new(CpuRayTracerConfig {
                threads,
                // Smooth edges matter in a still; an animation has many frames.
                samples_per_axis: if scenes.len() > 1 { 1 } else { 2 },
                ..CpuRayTracerConfig::default()
            });
            let output = tracer.render(&self.camera, &view, &captured.scene, SKY_RGBA);
            output.color.rgba8
        };
        if let [only] = scenes {
            return vec![draw_one(only, 0)];
        }
        // One thread per frame also spreads the preparation of large meshes.
        let next = AtomicUsize::new(0);
        let workers = std::thread::available_parallelism().map_or(1, NonZeroUsize::get);
        let mut frames: Vec<(usize, Vec<u8>)> = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..workers.min(scenes.len()))
                .map(|_| {
                    scope.spawn(|| {
                        let mut drawn = Vec::new();
                        loop {
                            let index = next.fetch_add(1, Ordering::Relaxed);
                            let Some(captured) = scenes.get(index) else {
                                return drawn;
                            };
                            drawn.push((index, draw_one(captured, 1)));
                        }
                    })
                })
                .collect();
            handles
                .into_iter()
                .flat_map(|handle| match handle.join() {
                    Ok(drawn) => drawn,
                    Err(panic) => std::panic::resume_unwind(panic),
                })
                .collect()
        });
        frames.sort_unstable_by_key(|(index, _)| *index);
        frames.into_iter().map(|(_, pixels)| pixels).collect()
    }
}

/// Marks what each LiDAR sees now with a red dot per return.
fn draw_scans(scene: &mut RenderScene, setup: &EpisodeSetup, radius_m: f64) {
    let mut dots = empty_mesh();
    for scan in scans(setup) {
        for point in scan.cloud.points_m {
            let base = u32::try_from(dots.positions.len()).unwrap_or(u32::MAX);
            for direction in [
                Vec3::X,
                Vec3::NEG_X,
                Vec3::Y,
                Vec3::NEG_Y,
                Vec3::Z,
                Vec3::NEG_Z,
            ] {
                let corner = point + direction * radius_m;
                dots.positions
                    .push(corner.to_array().map(|value| value as f32));
                dots.normals
                    .push(direction.to_array().map(|value| value as f32));
                dots.texcoords.push([0.0; 2]);
            }
            for x in [0, 1] {
                for y in [2, 3] {
                    for z in [4, 5] {
                        // Mirroring an odd number of axes flips the winding.
                        let corners = if (x + y + z) % 2 == 0 {
                            [x, y, z]
                        } else {
                            [x, z, y]
                        };
                        dots.indices.extend(corners.map(|corner| base + corner));
                    }
                }
            }
        }
    }
    if !dots.indices.is_empty() {
        scene
            .items
            .push(RenderScene::item_from_dynamic_mesh(dots, SCAN_RGBA));
    }
}

fn empty_mesh() -> TriangleMesh {
    TriangleMesh {
        positions: Vec::new(),
        normals: Vec::new(),
        texcoords: Vec::new(),
        indices: Vec::new(),
        skinning: None,
    }
}

/// Colours the scene's flat ground and rules it with lines one metre apart,
/// which shows at a glance whether a model came in at the right size.
fn draw_ground(scene: &mut RenderScene, setup: &EpisodeSetup, center: Vec3) {
    let ground = setup.world.iter_entities().find_map(|entity| {
        let name = setup.world.get::<Name>(entity.id())?;
        (name.0 == "ground").then(|| world_transform_of(&setup.world, entity.id()).translation)
    });
    let Some(ground) = ground else { return };
    for item in &mut scene.items {
        if item.transform.translation == ground && matches!(item.shape, VisualShape::Box { .. }) {
            item.color_rgba = GROUND_RGBA;
        }
    }
    // One mesh cut into cells, which the tracer searches much faster than long
    // separate boxes.
    let mut grid = empty_mesh();
    let mut quad = |x: f64, z: f64, half_x: f64, half_z: f64| {
        let base = u32::try_from(grid.positions.len()).unwrap_or(u32::MAX);
        for (sign_x, sign_z) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)] {
            let point = [x + sign_x * half_x, 0.001, z + sign_z * half_z];
            grid.positions.push(point.map(|value| value as f32));
            grid.normals.push([0.0, 1.0, 0.0]);
            grid.texcoords.push([0.0; 2]);
        }
        grid.indices
            .extend([0, 1, 2, 0, 2, 3].map(|corner| base + corner));
    };
    for line in -GRID_HALF_LINES..=GRID_HALF_LINES {
        for cell in -GRID_HALF_LINES..GRID_HALF_LINES {
            let (across, along) = (f64::from(line), f64::from(cell) + 0.5);
            let (x, z) = (center.x.round(), center.z.round());
            quad(x + across, z + along, 0.005, 0.5);
            quad(x + along, z + across, 0.5, 0.005);
        }
    }
    scene
        .items
        .push(RenderScene::item_from_dynamic_mesh(grid, GRID_RGBA));
}

/// Centre and radius of a sphere around the robots, or around the origin in a
/// scene without robots.
fn robot_bounds(setup: &EpisodeSetup, scene: &RenderScene) -> (Vec3, f64) {
    let mut links = Bounds::EMPTY;
    for entity in setup.world.iter_entities() {
        if setup.world.get::<Link>(entity.id()).is_some() {
            links.add(world_transform_of(&setup.world, entity.id()).translation);
        }
    }
    if !links.min.is_finite() || !links.max.is_finite() {
        return (Vec3::Y, 3.0);
    }
    // Link origins sit at the joints. Render items do not say whose they are,
    // so take the robot-sized ones that are centred on the robot.
    let reach_m = (links.max - links.min).length() + 0.5;
    let link_center = (links.min + links.max) * 0.5;
    let mut robot = links;
    for item in &scene.items {
        let mut bounds = Bounds::EMPTY;
        if let Some(mesh) = &item.mesh {
            for position in &mesh.positions {
                bounds.add(
                    item.transform
                        .transform_point(Vec3::from(position.map(f64::from))),
                );
            }
        } else {
            for corner in 0..8 {
                let sign = |bit: i32| if corner & bit == 0 { -0.5 } else { 0.5 };
                let point = Vec3::new(sign(1), sign(2), sign(4));
                bounds.add(item.transform.transform_point(point));
            }
        }
        let center = (bounds.min + bounds.max) * 0.5;
        if (bounds.max - bounds.min).length() < reach_m && center.distance(link_center) < reach_m {
            robot.add(bounds.min);
            robot.add(bounds.max);
        }
    }
    let radius_m = (robot.max - robot.min).length() * 0.5;
    ((robot.min + robot.max) * 0.5, radius_m.max(0.05))
}

struct Bounds {
    min: Vec3,
    max: Vec3,
}

impl Bounds {
    const EMPTY: Self = Self {
        min: Vec3::INFINITY,
        max: Vec3::NEG_INFINITY,
    };

    fn add(&mut self, point: Vec3) {
        self.min = self.min.min(point);
        self.max = self.max.max(point);
    }
}

fn write_png(args: &PreviewArgs, frames: &[Vec<u8>]) -> Result<()> {
    if let Some(parent) = args.out.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let file = File::create(&args.out).with_context(|| format!("create {}", args.out.display()))?;
    let (width, height) = args.size();
    let mut encoder = png::Encoder::new(BufWriter::new(file), width, height);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    if frames.len() > 1 {
        encoder.set_animated(u32::try_from(frames.len())?, 0)?;
        encoder.set_frame_delay(1, ANIMATION_HZ)?;
    }
    let mut writer = encoder.write_header()?;
    for frame in frames {
        writer.write_image_data(frame)?;
    }
    writer.finish()?;
    Ok(())
}
