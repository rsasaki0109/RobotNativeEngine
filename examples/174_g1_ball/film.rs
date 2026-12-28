//! The film: the recorded moments on a tiled floor.

use crate::ball::RADIUS_M;
use crate::course::Course;
use crate::load::{self, Load};
use g1_parkour::plant::{Plant, CONTROL_HZ};
use png::{BitDepth, ColorType, Encoder};
use rne_ai::build_visual_render_scene;
use rne_math::{Mat4, Quat, Transform3, Vec3};
use rne_render::{
    Camera, MeshRenderCache, PbrMaterial, RenderBackend, RenderScene, RenderSceneItem,
    TriangleMesh, VisualShape,
};
use rne_render_wgpu::{SunLight, WgpuRenderBackend};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Frames a second, of recording and of film.
const FILM_HZ: f64 = 25.0;
/// Gores of the ball, and rows of facets on each.
const GORES: usize = 8;
const ROWS: usize = 24;
const COLUMNS: usize = 6;

/// Records moments of a simulation.
#[derive(Debug, Default)]
pub(crate) struct Recorder {
    meshes: MeshRenderCache,
    ticks: u64,
    moments: Vec<(RenderScene, Vec3)>,
}

impl Recorder {
    /// Call at every control step.
    pub(crate) fn record(
        &mut self,
        plant: &Plant,
        ball: Transform3,
        load: Option<Load>,
        shove: Option<(Vec3, Vec3)>,
    ) {
        self.ticks += 1;
        if !(self.ticks - 1).is_multiple_of((CONTROL_HZ / FILM_HZ) as u64) {
            return;
        }
        let mut scene = build_visual_render_scene(plant.sim.world());
        scene
            .items
            .retain(|item| matches!(item.shape, VisualShape::Mesh { .. }));
        let roots: Vec<&Path> = plant
            .sim
            .mesh_package_roots()
            .iter()
            .map(PathBuf::as_path)
            .collect();
        self.meshes
            .resolve_scene(&mut scene, &roots)
            .expect("the robot's meshes");
        for (odd, color) in [(0, [0.92, 0.20, 0.07, 1.0]), (1, [0.93, 0.92, 0.88, 1.0])] {
            scene.items.push(item(
                ball,
                VisualShape::DynamicMesh,
                Some(Arc::new(gores(odd))),
                color,
                0.35,
            ));
        }
        if let Some(load) = load {
            let card = PbrMaterial::new([0.72, 0.48, 0.24, 1.0], 0.8, 0.0, [0.0; 3]);
            let tape = PbrMaterial::new([0.90, 0.82, 0.62, 1.0], 0.4, 0.0, [0.0; 3]);
            let band = load::SIZE_M * Vec3::new(1.0, 1.0, 0.0) + Vec3::new(0.002, 0.002, 0.05);
            for (size, material) in [(load::SIZE_M, card), (band, tape)] {
                let part = cuboid(load.middle, load.rotation, size, material);
                scene.items.push(part);
            }
        }
        if let Some((at, force)) = shove {
            scene.items.extend(arrow(at, force.normalize()));
        }
        self.moments.push((scene, ball.translation));
    }

    /// Draws the moments as PNG files, and as a GIF if there is a place for one.
    ///
    /// # Errors
    ///
    /// When there is no renderer or a file cannot be written.
    pub(crate) fn render(
        &self,
        course: &Course,
        things: &[(String, Vec3, Vec3)],
        dir: &Path,
        gif: Option<PathBuf>,
    ) -> std::io::Result<()> {
        let (width, height, every) = if gif.is_some() {
            (512, 288, 2)
        } else {
            (1280, 720, 1)
        };
        if dir.exists() {
            std::fs::remove_dir_all(dir)?;
        }
        std::fs::create_dir_all(dir)?;
        let mut backend = WgpuRenderBackend::new().map_err(std::io::Error::other)?;
        let mut camera = Camera::new(width, height, 0.62);
        camera.near_m = 0.05;
        camera.far_m = 60.0;
        let mut fixed = floor();
        fixed.extend(around(things));
        fixed.push(way(course));
        fixed.extend(circle(course.end()));
        let mut focus = None;
        for (index, (moment, ball)) in self.moments.iter().enumerate() {
            let aim = Vec3::new(ball.x, 1.06, 0.6 * ball.z);
            let at = focus.map_or(aim, |at: Vec3| at.lerp(aim, 0.08));
            focus = Some(at);
            if index % every != 0 {
                continue;
            }
            backend.set_sun(SunLight {
                direction: [0.5, 1.0, 0.65],
                ambient: 0.6,
                diffuse: 0.95,
                shadow_strength: 0.6,
                shadow_focus: Some((at.to_array(), 3.0)),
            });
            let mut scene = moment.clone();
            scene.items.extend(fixed.iter().cloned());
            let view = look_at(at + Vec3::new(1.7 * course.ahead().x, 1.15, 2.8), at);
            let output = backend
                .render_scene_camera(&camera, &view, &scene, [0.055, 0.065, 0.085, 1.0])
                .map_err(std::io::Error::other)?;
            write_png(
                &dir.join(format!("frame-{:04}.png", index / every)),
                &output.color.rgba8,
                (width, height),
            )?;
        }
        let Some(gif) = gif else {
            return Ok(());
        };
        let script = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tools/encode_gif.py");
        let status = std::process::Command::new("python3")
            .arg(script)
            .arg(dir)
            .arg(gif)
            .args(["--fps", "12", "--colors", "64"])
            .status()?;
        if status.success() {
            Ok(())
        } else {
            Err(std::io::Error::other("encode_gif.py failed"))
        }
    }
}

fn item(
    transform: Transform3,
    shape: VisualShape,
    mesh: Option<Arc<TriangleMesh>>,
    color_rgba: [f32; 4],
    rough: f32,
) -> RenderSceneItem {
    RenderSceneItem {
        transform,
        shape,
        color_rgba,
        mesh,
        base_color_texture: None,
        material: PbrMaterial::new(color_rgba, rough, 0.0, [0.0; 3]),
    }
}

/// Every other gore of the ball, so that one sees it roll.
fn gores(odd: usize) -> TriangleMesh {
    let mut mesh = empty();
    for gore in (odd..GORES).step_by(2) {
        let first = mesh.positions.len() as u32;
        for row in 0..=ROWS {
            let down = std::f64::consts::PI * row as f64 / ROWS as f64;
            for column in 0..=COLUMNS {
                let turn = std::f64::consts::TAU * (gore as f64 + column as f64 / COLUMNS as f64)
                    / GORES as f64;
                // Its poles on the sides, so that rolling forward shows.
                let out = Vec3::new(down.sin() * turn.cos(), down.sin() * turn.sin(), down.cos());
                push(&mut mesh, out * RADIUS_M, out);
            }
        }
        let wide = COLUMNS as u32 + 1;
        for row in 0..ROWS as u32 {
            for column in 0..COLUMNS as u32 {
                let a = first + row * wide + column;
                mesh.indices
                    .extend([a, a + wide, a + 1, a + 1, a + wide, a + wide + 1]);
            }
        }
    }
    mesh
}

/// The posts of the gates and the table.
fn around(things: &[(String, Vec3, Vec3)]) -> Vec<RenderSceneItem> {
    const COLORS: [[f32; 4]; 3] = [
        [0.10, 0.45, 0.95, 1.0],
        [0.10, 0.75, 0.35, 1.0],
        [0.75, 0.25, 0.85, 1.0],
    ];
    const WOOD: [f32; 4] = [0.55, 0.36, 0.20, 1.0];
    let thing = |(k, (name, middle, size)): (usize, &(String, Vec3, Vec3))| {
        let post = name.starts_with("post");
        let color = if post {
            COLORS[k / 2 % COLORS.len()]
        } else {
            WOOD
        };
        let material = PbrMaterial::new(color, 0.4, 0.0, [0.0; 3]);
        cuboid(*middle, Quat::IDENTITY, *size, material)
    };
    things.iter().enumerate().map(thing).collect()
}

/// The circle to stop in, painted on the floor as two rings.
fn circle(middle: Vec3) -> Vec<RenderSceneItem> {
    const YELLOW: [f32; 4] = [0.95, 0.75, 0.10, 1.0];
    const PIECES: u32 = 64;
    let ring = |(from, to): (f64, f64)| {
        let mut mesh = empty();
        for piece in 0..=PIECES {
            let turn = std::f64::consts::TAU * f64::from(piece) / f64::from(PIECES);
            for far in [from, to] {
                let at = Vec3::new(far * turn.cos(), 0.002, -far * turn.sin());
                push(&mut mesh, at, Vec3::Y);
            }
        }
        for first in (0..PIECES).map(|piece| 2 * piece) {
            mesh.indices.extend([0, 1, 3, 0, 3, 2].map(|k| first + k));
        }
        item(
            Transform3::from_translation_rotation(middle, Quat::IDENTITY),
            VisualShape::DynamicMesh,
            Some(Arc::new(mesh)),
            YELLOW,
            0.6,
        )
    };
    [(0.02, 0.06), (0.40, 0.45)].into_iter().map(ring).collect()
}

/// The way that the ball is to go, painted on the floor.
fn way(course: &Course) -> RenderSceneItem {
    const WHITE: [f32; 4] = [0.80, 0.82, 0.86, 1.0];
    const PIECES: u32 = 300;
    let mut mesh = empty();
    for piece in 0..=PIECES {
        let part = f64::from(piece) / f64::from(PIECES);
        let goal = course.at(course.begin_s + part * (course.end_s - course.begin_s));
        let aside = Quat::from_rotation_y(goal.yaw) * Vec3::Z * 0.01;
        for at in [goal.ball - aside, goal.ball + aside] {
            push(&mut mesh, at + Vec3::Y * 0.0015, Vec3::Y);
        }
    }
    for first in (0..PIECES).map(|piece| 2 * piece) {
        mesh.indices.extend([0, 1, 3, 0, 3, 2].map(|k| first + k));
    }
    item(
        Transform3::IDENTITY,
        VisualShape::DynamicMesh,
        Some(Arc::new(mesh)),
        WHITE,
        0.6,
    )
}

fn empty() -> TriangleMesh {
    TriangleMesh {
        positions: Vec::new(),
        normals: Vec::new(),
        texcoords: Vec::new(),
        indices: Vec::new(),
        skinning: None,
    }
}

fn push(mesh: &mut TriangleMesh, at: Vec3, normal: Vec3) {
    mesh.positions.push(at.to_array().map(|v| v as f32));
    mesh.normals.push(normal.to_array().map(|v| v as f32));
    mesh.texcoords.push([0.0; 2]);
}

/// Tiles in two shades, each shade one mesh.
fn floor() -> Vec<RenderSceneItem> {
    const TILE_M: f64 = 0.5;
    [[0.20, 0.23, 0.28, 1.0], [0.13, 0.155, 0.19, 1.0]]
        .into_iter()
        .enumerate()
        .map(|(shade, color)| {
            let mut mesh = empty();
            for i in -24..32 {
                for j in -40..14 {
                    if (i + j + 100) as usize % 2 != shade {
                        continue;
                    }
                    let first = mesh.positions.len() as u32;
                    for (x, z) in [(0, 0), (0, 1), (1, 1), (1, 0)] {
                        let at = Vec3::new(f64::from(i + x), 0.0, f64::from(j + z));
                        push(&mut mesh, at * TILE_M, Vec3::Y);
                    }
                    mesh.indices.extend([0, 1, 2, 0, 2, 3].map(|k| first + k));
                }
            }
            item(
                Transform3::IDENTITY,
                VisualShape::DynamicMesh,
                Some(Arc::new(mesh)),
                color,
                0.6,
            )
        })
        .collect()
}

/// A red arrow whose point is where the shove acts.
fn arrow(at: Vec3, toward: Vec3) -> [RenderSceneItem; 2] {
    const RED: [f32; 4] = [0.95, 0.12, 0.05, 1.0];
    let turned = Quat::from_rotation_y(heading(toward));
    [(0.36, [0.26, 0.035, 0.035]), (0.20, [0.08, 0.09, 0.09])].map(|(before, size)| {
        let glow = PbrMaterial::new(RED, 0.5, 0.0, [0.5, 0.05, 0.02]);
        cuboid(at - toward * before, turned, Vec3::from_array(size), glow)
    })
}

fn cuboid(middle: Vec3, turned: Quat, size_m: Vec3, material: PbrMaterial) -> RenderSceneItem {
    let place = rne_world::Transform3::from_translation_rotation(middle, turned);
    let shape = VisualShape::Box { size_m };
    let mut item = RenderScene::item_from_visual(
        place,
        shape,
        material.base_color_rgba,
        rne_world::Transform3::default(),
    );
    item.material = material;
    item
}

/// Turn about +y that takes +x to a direction.
fn heading(toward: Vec3) -> f64 {
    (-toward.z).atan2(toward.x)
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
