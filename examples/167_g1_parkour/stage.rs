//! The arena: blocks over dark water at night, a crowd with light sticks
//! behind, and robots drawn with their own meshes.
//!
//! Every frame is a recorded moment of the simulation.

pub use crate::scene::*;
use rne_math::{Mat4, Quat, Transform3, Vec3};
use rne_render::{Camera, EnvironmentLighting, EnvironmentMap, RenderBackend, RenderScene};
use rne_render_wgpu::{SunLight, WgpuRenderBackend};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Draws the moments among the blocks that stay in place, as PNG files; with
/// a `gif_path`, small, and every other one of them, and makes the GIF.
/// `still` picks a single frame.
///
/// # Errors
///
/// When there is no renderer or a file cannot be written.
pub fn render_film(
    blocks: &[Block],
    moments: &[Moment],
    frames_dir: &Path,
    gif_path: Option<PathBuf>,
    still: Option<usize>,
) -> std::io::Result<()> {
    let mut backend = WgpuRenderBackend::new().map_err(std::io::Error::other)?;
    backend.set_environment(night());
    let (width, height) = if gif_path.is_some() {
        (512, 288)
    } else {
        (1280, 720)
    };
    let mut camera = Camera::new(width, height, 0.72);
    camera.near_m = 0.1;
    camera.far_m = 200.0;
    if still.is_none() && frames_dir.exists() {
        fs::remove_dir_all(frames_dir)?;
    }
    fs::create_dir_all(frames_dir)?;
    let fixed = arena(blocks);
    let views = views(moments);
    // The short cut shows every other moment.
    let every = if gif_path.is_some() { 2 } else { 1 };
    for (index, (moment, view)) in moments.iter().zip(&views).step_by(every).enumerate() {
        if still.is_some_and(|wanted| wanted != index) {
            continue;
        }
        // One key light from the camera's side, its shadows kept sharp by
        // following the robot.
        backend.set_sun(SunLight {
            direction: [0.35, 1.0, 0.45],
            ambient: 0.75,
            diffuse: 1.15,
            shadow_strength: 0.75,
            shadow_focus: Some((moment.follow.to_array(), 5.0)),
        });
        let mut scene = RenderScene::default();
        scene.items.extend(fixed.iter().cloned());
        scene.items.extend(moment.items.iter().cloned());
        let output = backend
            .render_scene_camera(&camera, view, &scene, [0.01, 0.012, 0.03, 1.0])
            .map_err(std::io::Error::other)?;
        write_png(
            &frames_dir.join(format!("frame-{index:03}.png")),
            &output.color.rgba8,
            (width, height),
        )?;
    }
    let (Some(gif_path), None) = (gif_path, still) else {
        return Ok(());
    };
    let script = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tools/encode_gif.py");
    let status = std::process::Command::new("python3")
        .arg(script)
        .arg(frames_dir)
        .arg(gif_path)
        .args(["--fps", "12", "--colors", "64"])
        .status()?;
    if !status.success() {
        return Err(std::io::Error::other("encode_gif.py failed"));
    }
    Ok(())
}

/// The camera at each moment.
fn views(moments: &[Moment]) -> Vec<Transform3> {
    let Some(first) = moments.first() else {
        return Vec::new();
    };
    let mut follow = first.follow;
    let (mut eye, mut focus) = first.shot;
    moments
        .iter()
        .map(|moment| {
            follow = follow.lerp(moment.follow, 0.16);
            let (to_eye, to_focus) = moment.shot;
            eye = eye.lerp(to_eye, 0.05);
            focus = focus.lerp(to_focus, 0.05);
            look_at(follow + eye, follow + focus)
        })
        .collect()
}

fn look_at(eye: Vec3, target: Vec3) -> Transform3 {
    let back = (eye - target).normalize();
    let right = Vec3::Y.cross(back).normalize();
    let up = back.cross(right);
    Transform3 {
        translation: eye,
        rotation: Quat::from_mat4(&Mat4::from_cols(
            right.extend(0.0),
            up.extend(0.0),
            back.extend(0.0),
            Vec3::ZERO.extend(1.0),
        )),
        scale: Vec3::ONE,
    }
}

/// The dark, with rows of floodlights high on both sides.
fn night() -> EnvironmentLighting {
    const W: u32 = 1024;
    const H: u32 = 512;
    let mut rgba32f = Vec::with_capacity((W * H * 4) as usize);
    for row in 0..H {
        let up = f64::from(H / 2) - f64::from(row) - 0.5;
        let elevation = up / f64::from(H) * std::f64::consts::PI;
        for column in 0..W {
            let turn = f64::from(column) / f64::from(W) * 24.0;
            let lamp = (0.55..0.68).contains(&elevation) && turn.fract() < 0.34;
            let glow = (0.10 + 0.25 * (1.0 - elevation.abs()).max(0.0)) as f32;
            let rgb = if lamp {
                [9.0, 8.6, 8.0]
            } else if elevation > 0.0 {
                [0.24 * glow, 0.30 * glow, 0.62 * glow]
            } else {
                [0.10 * glow, 0.20 * glow, 0.36 * glow]
            };
            rgba32f.extend_from_slice(&[rgb[0], rgb[1], rgb[2], 1.0]);
        }
    }
    EnvironmentLighting {
        map: Some(Arc::new(
            EnvironmentMap::from_rgba32f(W, H, rgba32f).expect("night"),
        )),
        intensity: 1.0,
        diffuse_strength: 1.0,
        specular_strength: 0.7,
        rotation_rad: 0.0,
    }
}

/// Writes a picture of eight-bit colors with alpha.
///
/// # Errors
///
/// When the file cannot be written.
pub fn write_png(path: &Path, rgba: &[u8], size: (u32, u32)) -> std::io::Result<()> {
    let file = fs::File::create(path)?;
    let mut encoder = png::Encoder::new(file, size.0, size.1);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    encoder
        .write_header()?
        .write_image_data(rgba)
        .map_err(std::io::Error::other)
}
