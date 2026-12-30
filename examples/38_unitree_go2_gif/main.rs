//! Renders the official Unitree Go2 URDF trotting under RNE physics to README media.

use std::fs;
use std::path::{Path, PathBuf};

use png::{BitDepth, ColorType, Encoder};
use rne_ai::{
    build_visual_render_scene, UnitreeGo2ModelTrot, UnitreeGo2TrotCommand, UrdfSceneSim,
    UNITREE_GO2_MODEL_TROT_CONTROL_HZ,
};
use rne_math::{Transform3, Vec3};
use rne_render::{
    Camera, MeshRenderCache, RenderBackend, RenderScene, RenderSceneItem, VisualShape,
};
use rne_render_wgpu::{CameraOrbit, WgpuRenderBackend};

const WIDTH: u32 = 960;
const HEIGHT: u32 = 540;
/// Three seconds in real time.
const FRAME_COUNT: usize = 60;
const FRAME_RATE_HZ: f64 = 20.0;
const FORWARD_SPEED_M_S: f64 = 0.5;
/// Walked before the first frame, so the capture opens in a steady trot with the
/// trunk already level.
const LEAD_IN_S: f64 = 8.0;
const CLEAR_COLOR: [f32; 4] = [0.035, 0.05, 0.08, 1.0];

fn main() {
    if std::env::var("RNE_SKIP_GPU").is_ok() {
        return;
    }
    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let media_dir = repo_root.join("docs/media");
    let frames_dir = media_dir.join("unitree-go2-frames");
    let _ = fs::remove_dir_all(&frames_dir);
    fs::create_dir_all(&frames_dir).expect("create Go2 frame directory");

    let scene_path = repo_root.join("assets/scenes/unitree_go2_jump.rne.scene.toml");
    let mut sim = UrdfSceneSim::from_scene_path(&scene_path).expect("load the torque-driven Go2");
    let mut trot = UnitreeGo2ModelTrot::stand_up(&mut sim)
        .with_command_ease_in_s(1.0)
        .with_level_trunk();
    let command = UnitreeGo2TrotCommand {
        forward_speed_m_s: FORWARD_SPEED_M_S,
        yaw_rate_rad_s: 0.0,
    };
    while trot.time_s() < LEAD_IN_S {
        trot.step(&mut sim, command);
    }
    let start = sim.observe();
    let steps_per_frame = (UNITREE_GO2_MODEL_TROT_CONTROL_HZ / FRAME_RATE_HZ).round() as u64;

    let mut backend = WgpuRenderBackend::new().expect("initialize wgpu");
    let camera = Camera::new(WIDTH, HEIGHT, std::f64::consts::FRAC_PI_4);
    let mesh_roots: Vec<PathBuf> = sim.mesh_package_roots().to_vec();
    let mesh_root_refs: Vec<&Path> = mesh_roots.iter().map(PathBuf::as_path).collect();
    let mut mesh_cache = MeshRenderCache::new();

    for frame in 0..FRAME_COUNT {
        for _ in 0..steps_per_frame {
            trot.step(&mut sim, command);
        }
        let now = sim.observe();
        let mut scene = build_visual_render_scene(sim.world());
        // Colliders without a visual are drawn as plain shapes; keep the meshes.
        scene
            .items
            .retain(|item| matches!(item.shape, VisualShape::Mesh { .. }));
        append_checker_floor(&mut scene, start.base_x_m, start.base_z_m, 0.25);
        mesh_cache
            .resolve_scene(&mut scene, &mesh_root_refs)
            .expect("resolve official Go2 meshes");
        if frame == 0 {
            let meshes = scene
                .items
                .iter()
                .filter(|item| matches!(item.shape, VisualShape::Mesh { .. }))
                .count();
            assert!(
                meshes >= 13,
                "expected official Go2 mesh visuals, got {meshes}"
            );
        }
        let orbit = CameraOrbit {
            // A fixed height, so the body's own bob stays visible.
            focus: Vec3::new(now.base_x_m, 0.2, now.base_z_m),
            yaw_rad: 0.5,
            pitch_rad: 1.35,
            distance_m: 1.35,
        };
        let output = backend
            .render_scene_camera(&camera, &orbit.camera_transform(), &scene, CLEAR_COLOR)
            .expect("render Go2 frame");
        if frame == 0 {
            let unique = output
                .color
                .rgba8
                .chunks_exact(4)
                .collect::<std::collections::HashSet<_>>()
                .len();
            assert!(unique > 2, "Go2 frame should contain rendered geometry");
        }
        write_png(
            &frames_dir.join(format!("frame-{frame:03}.png")),
            &output.color.rgba8,
            output.color.width,
            output.color.height,
        )
        .expect("write Go2 frame");
    }

    let walked_m = sim.observe().base_x_m - start.base_x_m;
    println!("walked {walked_m:.2} m on camera");
    assert!(walked_m > 1.0, "the Go2 must walk, got {walked_m:.2} m");

    let gif_path = media_dir.join("unitree-go2.gif");
    build_gif(&frames_dir, &gif_path).expect("encode Go2 gif");
    let poster = image::open(frames_dir.join("frame-009.png")).expect("read poster frame");
    poster
        .save(media_dir.join("unitree-go2.png"))
        .expect("write Go2 poster");
    let _ = fs::remove_dir_all(&frames_dir);
    println!(
        "rendered official Unitree Go2 media to {}",
        gif_path.display()
    );
}

fn append_checker_floor(scene: &mut RenderScene, center_x_m: f64, center_z_m: f64, tile_m: f64) {
    for row in -15..=15 {
        for column in -15..=15 {
            let color = if (row + column) & 1 == 0 {
                [0.11, 0.15, 0.21, 1.0]
            } else {
                [0.055, 0.075, 0.11, 1.0]
            };
            scene.items.push(RenderSceneItem {
                transform: Transform3 {
                    translation: Vec3::new(
                        center_x_m + column as f64 * tile_m,
                        -0.008,
                        center_z_m + row as f64 * tile_m,
                    ),
                    rotation: rne_math::Quat::IDENTITY,
                    scale: Vec3::new(tile_m * 0.96, 0.008, tile_m * 0.96),
                },
                shape: VisualShape::Box { size_m: Vec3::ONE },
                color_rgba: color,
                mesh: None,
                base_color_texture: None,
                material: Default::default(),
            });
        }
    }
}

fn build_gif(frames_dir: &Path, gif_path: &Path) -> std::io::Result<()> {
    let status = std::process::Command::new("ffmpeg")
        .args([
            "-y",
            "-framerate",
            &FRAME_RATE_HZ.to_string(),
            "-i",
            &frames_dir.join("frame-%03d.png").to_string_lossy(),
            "-vf",
            "scale=800:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=160[p];[s1][p]paletteuse=dither=none:diff_mode=rectangle",
            &gif_path.to_string_lossy(),
        ])
        .status()?;
    status
        .success()
        .then_some(())
        .ok_or_else(|| std::io::Error::other("ffmpeg Go2 gif encode failed"))
}

fn write_png(path: &Path, rgba: &[u8], width: u32, height: u32) -> std::io::Result<()> {
    let file = fs::File::create(path)?;
    let mut encoder = Encoder::new(file, width, height);
    encoder.set_color(ColorType::Rgba);
    encoder.set_depth(BitDepth::Eight);
    let mut writer = encoder.write_header()?;
    writer.write_image_data(rgba).map_err(std::io::Error::other)
}
