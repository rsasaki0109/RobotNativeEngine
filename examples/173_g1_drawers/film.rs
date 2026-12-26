//! The film: the recorded moments in a room with a slatted wall.

use crate::arm::{Arm, CONTROL_HZ};
use png::{BitDepth, ColorType, Encoder};
use rne_ai::build_visual_render_scene;
use rne_math::{Mat4, Quat, Transform3, Vec3};
use rne_render::{
    Camera, MeshRenderCache, PbrMaterial, RenderBackend, RenderScene, RenderSceneItem, VisualShape,
};
use rne_render_wgpu::{SunLight, WgpuRenderBackend};
use std::path::{Path, PathBuf};

/// Frames a second, of recording and of film.
const FILM_HZ: f64 = 25.0;
/// The camera, from the point it looks at.
const EYE: Vec3 = Vec3::new(-0.10, 0.46, 1.36);
/// What it looks at when the hand is over the unit, and how much of the
/// hand's way it follows.
const FOCUS: Vec3 = Vec3::new(0.30, 0.96, 0.12);
const FOLLOW: f64 = 0.3;

/// Records moments of a simulation.
#[derive(Debug, Default)]
pub(crate) struct Recorder {
    meshes: MeshRenderCache,
    /// What was seen, and where the palm was.
    moments: Vec<(RenderScene, Vec3)>,
}

impl Recorder {
    /// Call at every control step.
    pub(crate) fn record(&mut self, arm: &Arm) {
        if !arm.steps.is_multiple_of((CONTROL_HZ / FILM_HZ) as u64) {
            return;
        }
        let mut scene = build_visual_render_scene(arm.sim.world());
        let roots: Vec<&Path> = arm
            .sim
            .mesh_package_roots()
            .iter()
            .map(PathBuf::as_path)
            .collect();
        self.meshes
            .resolve_scene(&mut scene, &roots)
            .expect("the robot's meshes");
        self.moments.push((scene, arm.palm()));
    }

    /// Draws every so many of the moments as PNG files.
    ///
    /// # Errors
    ///
    /// When there is no renderer or a file cannot be written.
    pub(crate) fn render(
        &self,
        dir: &Path,
        (width, height): (u32, u32),
        every: usize,
    ) -> std::io::Result<()> {
        if dir.exists() {
            std::fs::remove_dir_all(dir)?;
        }
        std::fs::create_dir_all(dir)?;
        let mut backend = WgpuRenderBackend::new().map_err(std::io::Error::other)?;
        backend.set_sun(SunLight {
            direction: [-0.45, 1.0, 0.75],
            ambient: 0.62,
            diffuse: 0.85,
            shadow_strength: 0.55,
            shadow_focus: Some(([0.4, 0.8, 0.0], 1.8)),
        });
        let mut camera = Camera::new(width, height, 0.62);
        camera.near_m = 0.05;
        camera.far_m = 30.0;
        let room = room();
        let mut focus = FOCUS;
        for (index, (moment, palm)) in self.moments.iter().enumerate() {
            focus = focus.lerp(FOCUS + (*palm - FOCUS) * FOLLOW, 0.04);
            if index % every != 0 {
                continue;
            }
            let mut scene = moment.clone();
            scene.items.extend(room.iter().cloned());
            let view = look_at(focus + EYE, focus);
            let output = backend
                .render_scene_camera(&camera, &view, &scene, [0.05, 0.05, 0.05, 1.0])
                .map_err(std::io::Error::other)?;
            let path = dir.join(format!("frame-{:04}.png", index / every));
            write_png(&path, &output.color.rgba8, (width, height))?;
        }
        Ok(())
    }
}

fn block(at: [f64; 3], size: [f64; 3], colour: [f32; 3], roughness: f32) -> RenderSceneItem {
    let shape = VisualShape::Box {
        size_m: Vec3::from_array(size),
    };
    let [r, g, b] = colour;
    let place =
        rne_world::Transform3::from_translation_rotation(Vec3::from_array(at), Quat::IDENTITY);
    let mut item = RenderScene::item_from_visual(
        place,
        shape,
        [r, g, b, 1.0],
        rne_world::Transform3::default(),
    );
    item.material = PbrMaterial::new([r, g, b, 1.0], roughness, 0.0, [0.0; 3]);
    item
}

/// Floor, the slatted wall behind the table, and the post that holds the
/// robot by its hips.
fn room() -> Vec<RenderSceneItem> {
    const WALL_Z: f64 = -0.95;
    let mut items = vec![
        block([0.5, -0.01, 0.5], [7.0, 0.04, 7.0], [0.16, 0.15, 0.14], 0.7),
        block(
            [0.5, 1.4, WALL_Z - 0.03],
            [7.0, 2.8, 0.03],
            [0.10, 0.055, 0.03],
            0.9,
        ),
        block(
            [-0.17, 0.42, 0.0],
            [0.08, 0.84, 0.08],
            [0.04, 0.04, 0.045],
            0.4,
        ),
        block(
            [-0.10, 0.82, 0.0],
            [0.14, 0.05, 0.10],
            [0.04, 0.04, 0.045],
            0.4,
        ),
        block(
            [-0.17, 0.02, 0.0],
            [0.50, 0.03, 0.55],
            [0.04, 0.04, 0.045],
            0.4,
        ),
    ];
    for k in 0..60 {
        let shade = 0.88 + 0.12 * ((k * 7 % 11) as f32 / 10.0);
        let wood = [0.46, 0.27, 0.13].map(|c| c * shade);
        let x = -0.9 + 0.05 * f64::from(k);
        items.push(block([x, 1.4, WALL_Z], [0.032, 2.8, 0.03], wood, 0.6));
    }
    items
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

fn write_png(path: &Path, rgba: &[u8], (width, height): (u32, u32)) -> std::io::Result<()> {
    let file = std::io::BufWriter::new(std::fs::File::create(path)?);
    let mut encoder = Encoder::new(file, width, height);
    encoder.set_color(ColorType::Rgba);
    encoder.set_depth(BitDepth::Eight);
    encoder
        .write_header()?
        .write_image_data(rgba)
        .map_err(std::io::Error::other)
}
