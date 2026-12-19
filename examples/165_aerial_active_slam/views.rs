//! `--render-views POSES DIR`: the stage drawn from cameras the caller
//! chooses, for videos of a run (`tools/aerial_meet_3d.py`).
//!
//! `POSES` is text. Its first line is `width height fov_y_rad far_m`. Each
//! further line is one picture: the camera's position and rotation in RNE's
//! world (Y up; the camera looks down its -Z with +Y up), `x y z qx qy qz
//! qw`, then the scene time `t_s` and any number of drones to draw, each
//! the same seven numbers for its body. Picture `k` (from 0) goes to
//! `DIR/k.png` (RGB) and `DIR/k.depth` (little-endian `f32` metres along the
//! view axis, as the renderer gives them; not finite where nothing was hit).

use crate::movers::DroneLook;
use crate::scale::scale;
use crate::world::Stage;
use rne_math::{Quat, Vec3};
use rne_render::{Camera, RenderBackend};
use rne_render_wgpu::WgpuRenderBackend;
use std::fs;
use std::io::BufWriter;
use std::path::Path;

fn numbers(line: &str) -> Vec<f64> {
    line.split_whitespace()
        .map(|v| v.parse().unwrap_or_else(|_| panic!("not a number: {v}")))
        .collect()
}

fn pose(v: &[f64]) -> (Vec3, Quat) {
    (
        Vec3::new(v[0], v[1], v[2]),
        Quat::from_xyzw(v[3], v[4], v[5], v[6]).normalize(),
    )
}

/// `--render-views POSES DIR` on the command line: draws the pictures and
/// says so, for the caller to stop there.
pub(crate) fn from_args(stage: &mut Stage) -> bool {
    let mut args = std::env::args()
        .skip_while(|a| a != "--render-views")
        .skip(1);
    let Some(poses) = args.next() else {
        return false;
    };
    let out = args.next().expect("--render-views POSES DIR");
    stage.drone_look = Some(DroneLook::new(scale().drone_radius_m));
    render(stage, poses.as_ref(), out.as_ref());
    true
}

/// Draws every picture `poses` asks for into `out`.
pub(crate) fn render(stage: &Stage, poses: &Path, out: &Path) {
    let text = fs::read_to_string(poses).expect("read the poses");
    let mut lines = text.lines().filter(|l| !l.trim().is_empty());
    let head = numbers(
        lines
            .next()
            .expect("a first line: width height fov_y_rad far_m"),
    );
    let (width, height) = (head[0] as u32, head[1] as u32);
    let camera = Camera {
        far_m: head[3],
        ..Camera::new(width, height, head[2])
    };
    fs::create_dir_all(out).expect("create the output directory");
    let mut backend = WgpuRenderBackend::new().expect("wgpu");
    for (k, line) in lines.enumerate() {
        let v = numbers(line);
        assert!(
            v.len() >= 8 && (v.len() - 8).is_multiple_of(7),
            "line {k}: x y z qx qy qz qw t [drones]"
        );
        let (eye, rotation) = pose(&v);
        let drones: Vec<(Vec3, Quat)> = v[8..].chunks_exact(7).map(pose).collect();
        let scene = stage.scene_at(v[7], &drones);
        let at = rne_math::Transform3::from_translation_rotation(eye, rotation);
        let pass = backend
            .render_scene_camera(&camera, &at, scene.as_ref(), scale().sky_rgba)
            .expect("render a view");
        let rgb: Vec<u8> = pass
            .color
            .rgba8
            .chunks_exact(4)
            .flat_map(|p| [p[0], p[1], p[2]])
            .collect();
        let file = fs::File::create(out.join(format!("{k}.png"))).expect("create an image");
        let mut encoder = png::Encoder::new(BufWriter::new(file), width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        encoder
            .write_header()
            .and_then(|mut w| w.write_image_data(&rgb))
            .expect("write an image");
        let depth: Vec<u8> = pass
            .depth
            .depth_m
            .iter()
            .flat_map(|d| d.to_le_bytes())
            .collect();
        fs::write(out.join(format!("{k}.depth")), depth).expect("write a depth image");
    }
}
