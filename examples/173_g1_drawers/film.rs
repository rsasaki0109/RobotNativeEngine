//! The film: the recorded moments in a room with a slatted wall.

use crate::arm::{Arm, CONTROL_HZ};
use crate::camera::SIZE;
use crate::room::TABLE_M;
use crate::sight::Seen;
use png::{BitDepth, ColorType, Encoder};
use rne_ai::build_visual_render_scene;
use rne_math::{Mat4, Quat, Transform3, Vec3};
use rne_render::{
    Camera, MeshRenderCache, PbrMaterial, RenderBackend, RenderScene, RenderSceneItem, VisualShape,
};
use rne_render_wgpu::{SunLight, WgpuRenderBackend};
use std::path::{Path, PathBuf};
use std::rc::Rc;

/// Frames a second, of recording and of film.
const FILM_HZ: f64 = 25.0;
/// The camera, from the point it looks at.
const EYE: Vec3 = Vec3::new(-0.35, 0.50, 2.15);
/// What it looks at when the hand is over the unit, and how much of the
/// hand's way it follows.
const FOCUS: Vec3 = Vec3::new(0.24, 0.66, 0.05);
const FOLLOW: f64 = 0.15;
/// Where the robot works, and how the camera shifts and draws back for each
/// meter that it is away from there.
const WORKS_X_M: f64 = 0.04;
const SHIFT: f64 = 0.5;
const BACK: f64 = 0.3;
/// How long a shove shows, which itself is over at once.
const ARROW_S: f64 = 0.5;

/// Records moments of a simulation.
#[derive(Debug, Default)]
pub(crate) struct Recorder {
    meshes: MeshRenderCache,
    /// The scene, where the palm was, how far the robot was from where it
    /// works, and its last look.
    moments: Vec<(RenderScene, Vec3, f64, Option<Rc<Seen>>)>,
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
        if let Some((at, force_n)) = arm.shoved(ARROW_S) {
            scene.items.extend(arrow(at, force_n.normalize()));
        }
        self.moments.push((
            scene,
            arm.home.translation + arm.home.rotation * arm.palm(),
            WORKS_X_M - arm.home.translation.x - (arm.home.rotation * arm.place("pelvis")).x,
            arm.seen.clone(),
        ));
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
        let room = furniture();
        let mut focus = None;
        for (index, (moment, palm, away, seen)) in self.moments.iter().enumerate() {
            let away = away.max(0.0);
            let hand = (*palm + Vec3::X * away - FOCUS) * FOLLOW;
            let aim = (FOCUS + hand - Vec3::X * away * SHIFT, 1.0 + away * BACK);
            let (at, back) = focus.map_or(aim, |(at, back): (Vec3, f64)| {
                (at.lerp(aim.0, 0.04), back + (aim.1 - back) * 0.04)
            });
            focus = Some((at, back));
            if index % every != 0 {
                continue;
            }
            let mut scene = moment.clone();
            scene.items.extend(room.iter().cloned());
            let view = look_at(at + EYE * back, at);
            let mut output = backend
                .render_scene_camera(&camera, &view, &scene, [0.05, 0.05, 0.05, 1.0])
                .map_err(std::io::Error::other)?;
            if let Some(seen) = seen {
                inset(&mut output.color.rgba8, (width, height), seen);
            }
            let path = dir.join(format!("frame-{:04}.png", index / every));
            write_png(&path, &output.color.rgba8, (width, height))?;
        }
        Ok(())
    }
}

/// Draws what the robot saw into the lower right corner, each picture a quarter
/// as wide as the film's: the depths, the nearer the brighter and red where
/// there are none, and the colors, with what it took for a bar or the roll in
/// bright green.
fn inset(rgba: &mut [u8], (width, height): (u32, u32), seen: &Seen) {
    let mut look = seen.shot.rgba.clone();
    for pixel in &seen.marked {
        look[4 * pixel..4 * pixel + 3].copy_from_slice(&[60, 255, 90]);
    }
    let depths = seen.shot.depth_m.iter().flat_map(|depth| match depth {
        Some(depth) => {
            let near = (255.0 * (1.0 - (depth - 0.2) / 2.3)).clamp(20.0, 255.0) as u8;
            [near, near, near, 255]
        }
        None => [110, 20, 20, 255],
    });
    let depths: Vec<u8> = depths.collect();
    let wide = width / 4;
    let tall = wide * SIZE.1 / SIZE.0;
    let edge = (width / 320).max(1);
    let top = height - tall - 3 * edge;
    for (picture, left) in [
        (look, width - wide - 3 * edge),
        (depths, width - 2 * wide - 4 * edge),
    ] {
        for row in 0..tall + 2 * edge {
            for column in 0..wide + 2 * edge {
                let to = 4 * ((top - edge + row) * width + left - edge + column) as usize;
                let inside =
                    (edge..wide + edge).contains(&column) && (edge..tall + edge).contains(&row);
                let color = if inside {
                    let (x, y) = (
                        (column - edge) * SIZE.0 / wide,
                        (row - edge) * SIZE.1 / tall,
                    );
                    let from = 4 * (y * SIZE.0 + x) as usize;
                    [picture[from], picture[from + 1], picture[from + 2]]
                } else {
                    [235; 3]
                };
                rgba[to..to + 3].copy_from_slice(&color);
            }
        }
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

/// An arrow that pushes on a place at the height of the chest.
fn arrow(at: Vec3, toward: Vec3) -> [RenderSceneItem; 2] {
    const RED: [f32; 4] = [0.95, 0.12, 0.05, 1.0];
    let turned = Quat::from_rotation_y(heading(toward));
    [(0.36, [0.26, 0.035, 0.035]), (0.20, [0.08, 0.09, 0.09])].map(|(before, size)| {
        let place = rne_world::Transform3::from_translation_rotation(at - toward * before, turned);
        let shape = VisualShape::Box {
            size_m: Vec3::from_array(size),
        };
        let mut item =
            RenderScene::item_from_visual(place, shape, RED, rne_world::Transform3::default());
        item.material = PbrMaterial::new(RED, 0.5, 0.0, [0.5, 0.05, 0.02]);
        item
    })
}

/// Turn about +y that takes +x to a direction.
fn heading(toward: Vec3) -> f64 {
    (-toward.z).atan2(toward.x)
}

/// Floor, the slatted wall behind the table, and the table's legs.
pub(crate) fn furniture() -> Vec<RenderSceneItem> {
    const WALL_Z: f64 = -0.95;
    let mut items = vec![
        // Its top is the real floor's: there are thin boards on it.
        block(
            [0.0, -0.0195, 0.5],
            [9.0, 0.04, 7.0],
            [0.16, 0.15, 0.14],
            0.7,
        ),
        block(
            [0.0, 1.4, WALL_Z - 0.03],
            [9.0, 2.8, 0.03],
            [0.10, 0.055, 0.03],
            0.9,
        ),
    ];
    // The table's legs, out of everything's way.
    for (x, z) in [(0.32, -0.51), (1.04, -0.51), (0.32, 0.71), (1.04, 0.71)] {
        let tall = TABLE_M - 0.04;
        let at = [x, 0.5 * tall, z];
        items.push(block(at, [0.05, tall, 0.05], [0.62, 0.62, 0.62], 0.6));
    }
    for k in 0..150 {
        let shade = 0.88 + 0.12 * ((k * 7 % 11) as f32 / 10.0);
        let wood = [0.46, 0.27, 0.13].map(|c| c * shade);
        let x = -3.9 + 0.05 * f64::from(k);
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
