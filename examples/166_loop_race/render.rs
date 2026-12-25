//! Draws the race above a city at dusk: a lit road that hangs in the air, the
//! towers under it, six cars lofted from cross-sections, and a camera that
//! rides the road with them, upside down when they are.
//!
//! Every frame is a recorded moment of the race.

use crate::course::{Course, WIDTH_M};
use crate::{CarPose, Entry, Furniture, Moment, ENTRIES, SLIDER_HALF};
use rne_math::{Mat4, Quat, Transform3, Vec3};
use rne_render::{
    Camera, EnvironmentLighting, EnvironmentMap, ImageFrame, PbrMaterial, RenderBackend,
    RenderScene, RenderSceneItem, TriangleMesh, VisualShape,
};
use rne_render_wgpu::WgpuRenderBackend;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// The car the edit follows: last on the grid, first at the flag.
const HERO: usize = 5;

/// Where a shot is filmed from.
#[derive(Clone, Copy)]
enum View {
    /// Behind the hero, riding the road.
    Chase { back_m: f64, up_m: f64 },
    /// Ahead of the hero, looking back at the pack.
    Front { ahead_m: f64, up_m: f64 },
    /// A fixed post beside a section, turning to follow the hero.
    Post { at_m: f64, side_m: f64, up_m: f64 },
}

pub(crate) fn render_race(
    course: &Course,
    furniture: &Furniture,
    moments: &[Moment],
    frames_dir: &Path,
    gif_path: Option<PathBuf>,
) -> std::io::Result<()> {
    let mut backend = WgpuRenderBackend::new().map_err(std::io::Error::other)?;
    backend.set_environment(dusk());
    let (width, height) = if gif_path.is_some() {
        (512, 288)
    } else {
        (1280, 720)
    };
    let mut camera = Camera::new(width, height, 1.05);
    camera.near_m = 0.3;
    camera.far_m = 3000.0;
    let still: Option<usize> = std::env::args()
        .skip_while(|argument| argument != "--still")
        .nth(1)
        .and_then(|value| value.parse().ok());
    if still.is_none() && frames_dir.exists() {
        fs::remove_dir_all(frames_dir)?;
    }
    fs::create_dir_all(frames_dir)?;
    let mut fixed = road(course, furniture);
    fixed.extend(city(course));
    let models: Vec<CarModel> = ENTRIES.iter().map(CarModel::build).collect();

    for (index, (moment, view)) in cut(course, moments, gif_path.is_some())
        .into_iter()
        .enumerate()
    {
        if still.is_some_and(|wanted| wanted != index) {
            continue;
        }
        let eye = view_transform(course, moment, view);
        let mut scene = RenderScene::default();
        scene.items.extend(fixed.iter().cloned());
        for (car, model) in moment.cars.iter().zip(&models) {
            model.push(&mut scene, course, car);
        }
        push_sliders(&mut scene, course, furniture, moment.time_s);
        let output = backend
            .render_scene_camera(&camera, &eye, &scene, [0.05, 0.04, 0.12, 1.0])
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

/// The edit: the start, then the first lap's stunts and the second lap's dive
/// and finish, each filmed while the hero is there. The short cut keeps three
/// shots and every other moment.
fn cut<'a>(course: &Course, moments: &'a [Moment], short: bool) -> Vec<(&'a Moment, View)> {
    let lap = course.length_m();
    let section = |name: &str| {
        course
            .sections
            .iter()
            .find(|section| section.name == name)
            .expect("section")
    };
    let chase = View::Chase {
        back_m: 9.5,
        up_m: 3.4,
    };
    let (first, bank, screw, second, drop) = (
        section("loop"),
        section("high bank"),
        section("corkscrew"),
        section("second loop"),
        section("drop bank"),
    );
    // (from, to) in meters raced by the hero, and the camera.
    let shots = [
        (
            0.0,
            first.from_m - 70.0,
            View::Front {
                ahead_m: 62.0,
                up_m: 4.5,
            },
        ),
        (first.from_m - 70.0, first.to_m + 6.0, chase),
        (
            bank.from_m + 60.0,
            bank.to_m - 60.0,
            View::Front {
                ahead_m: 15.0,
                up_m: 3.0,
            },
        ),
        (
            screw.from_m - 25.0,
            screw.to_m - 10.0,
            View::Post {
                at_m: 0.5 * (screw.from_m + screw.to_m),
                side_m: 48.0,
                up_m: 10.0,
            },
        ),
        (lap + screw.from_m - 5.0, lap + screw.to_m, chase),
        (
            lap + second.from_m - 30.0,
            lap + second.to_m,
            View::Post {
                at_m: second.from_m - 24.0,
                side_m: 9.5,
                up_m: 3.0,
            },
        ),
        (lap + second.to_m + 60.0, lap + drop.from_m - 20.0, chase),
        (lap + drop.to_m + 150.0, 2.0 * lap + 10.0, chase),
    ];
    let mut raced = 0.0;
    let mut previous = moments[0].cars[HERO].s_m;
    let progress: Vec<f64> = moments
        .iter()
        .map(|moment| {
            let s = moment.cars[HERO].s_m;
            raced += course.ahead(previous, s);
            previous = s;
            raced + moments[0].cars[HERO].s_m
        })
        .collect();
    let mut frames = Vec::new();
    let kept = [1, 3, 5];
    for (index, (from, to, view)) in shots.into_iter().enumerate() {
        if short && !kept.contains(&index) {
            continue;
        }
        let every = if short { 2 } else { 1 };
        for (moment, at) in moments.iter().zip(&progress).step_by(every) {
            if (from..to).contains(at) {
                frames.push((moment, view));
            }
        }
    }
    frames
}

fn view_transform(course: &Course, moment: &Moment, view: View) -> Transform3 {
    let hero = &moment.cars[HERO];
    let on_road = |s: f64, offset: f64, up: f64| {
        let sample = course.at(s);
        sample.point(offset) + sample.normal * up
    };
    let (eye, focus, up) = match view {
        View::Chase { back_m, up_m } => (
            on_road(hero.s_m - back_m, 0.75 * hero.offset_m, up_m),
            on_road(hero.s_m + 9.0, 0.6 * hero.offset_m, 0.9),
            course.at(hero.s_m - 2.0).normal,
        ),
        View::Front { ahead_m, up_m } => (
            on_road(hero.s_m + ahead_m, 0.3 * hero.offset_m, up_m),
            on_road(hero.s_m, 0.6 * hero.offset_m, 0.8),
            course.at(hero.s_m + ahead_m).normal,
        ),
        View::Post { at_m, side_m, up_m } => {
            let base = course.at(at_m);
            let flat = Vec3::new(base.right.x, 0.0, base.right.z).normalize();
            (
                base.position + flat * side_m + Vec3::Y * up_m,
                on_road(hero.s_m, hero.offset_m, 0.6),
                Vec3::Y,
            )
        }
    };
    let back = (eye - focus).normalize();
    let right = up.cross(back).normalize();
    let rotation = axes(right, back.cross(right), back);
    Transform3::from_translation_rotation(eye, rotation)
}

fn write_png(path: &Path, rgba: &[u8], size: (u32, u32)) -> std::io::Result<()> {
    let file = fs::File::create(path)?;
    let mut encoder = png::Encoder::new(file, size.0, size.1);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    encoder
        .write_header()?
        .write_image_data(rgba)
        .map_err(std::io::Error::other)
}

// ------------------------------------------------------------------- sky

/// Colour of the sky by height, from the horizon (0) to overhead (1).
fn sky_colour(up: f32) -> [f32; 3] {
    let stops = [
        (0.0, [1.00, 0.42, 0.30]),
        (0.10, [0.72, 0.20, 0.42]),
        (0.30, [0.20, 0.09, 0.36]),
        (0.65, [0.04, 0.04, 0.17]),
        (1.0, [0.012, 0.015, 0.07]),
    ];
    let up = up.clamp(0.0, 1.0);
    for pair in stops.windows(2) {
        let ((a, ca), (b, cb)) = (pair[0], pair[1]);
        if up <= b {
            let t = (up - a) / (b - a);
            return std::array::from_fn(|i| ca[i] + (cb[i] - ca[i]) * t);
        }
    }
    stops[4].1
}

/// The dusk sky with its stars, which lights the scene and shows behind it.
fn dusk() -> EnvironmentLighting {
    const W: u32 = 1536;
    const H: u32 = 768;
    let mut rgba32f = Vec::with_capacity((W * H * 4) as usize);
    for row in 0..H {
        let polar = std::f32::consts::PI * (row as f32 + 0.5) / H as f32;
        let up = polar.cos();
        let [r, g, b] = if up > 0.0 {
            sky_colour(up)
        } else {
            // Light thrown up by the city.
            [0.34, 0.20, 0.34].map(|c| c * (1.0 + up).max(0.4))
        };
        for _ in 0..W {
            rgba32f.extend_from_slice(&[r, g, b, 1.0]);
        }
    }
    let mut dice = Dice(0x1234_5678);
    for _ in 0..1400 {
        let x = (dice.unit() * f64::from(W)) as u32 % W;
        let y = (dice.unit() * 0.42 * f64::from(H)) as u32;
        let shine = (0.3 + 2.2 * dice.unit().powi(3)) as f32;
        let at = ((y * W + x) * 4) as usize;
        rgba32f[at..at + 3].copy_from_slice(&[shine, shine, 1.15 * shine]);
    }
    EnvironmentLighting {
        map: Some(Arc::new(
            EnvironmentMap::from_rgba32f(W, H, rgba32f).expect("dusk"),
        )),
        intensity: 1.0,
        diffuse_strength: 1.1,
        specular_strength: 0.6,
        rotation_rad: 0.0,
    }
}

// ------------------------------------------------------------- primitives

/// A small deterministic random stream.
struct Dice(u32);

impl Dice {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        f64::from(self.0) / f64::from(u32::MAX)
    }
}

#[derive(Clone, Copy)]
struct Finish {
    colour: [f32; 3],
    roughness: f32,
    metallic: f32,
    emissive: [f32; 3],
}

impl Finish {
    const fn matte(colour: [f32; 3]) -> Self {
        Self {
            colour,
            roughness: 0.8,
            metallic: 0.0,
            emissive: [0.0; 3],
        }
    }
    const fn gloss(colour: [f32; 3]) -> Self {
        Self {
            colour,
            roughness: 0.22,
            metallic: 0.25,
            emissive: [0.0; 3],
        }
    }
    const fn glowing(mut self, emissive: [f32; 3]) -> Self {
        self.emissive = emissive;
        self
    }
    fn light(colour: [f32; 3], strength: f32) -> Self {
        Self::matte(colour).glowing(colour.map(|c| c * strength))
    }
    fn material(self) -> PbrMaterial {
        let [r, g, b] = self.colour;
        PbrMaterial::new([r, g, b, 1.0], self.roughness, self.metallic, self.emissive)
    }
}

#[derive(Clone, Default)]
struct Mesh {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    texcoords: Vec<[f32; 2]>,
    indices: Vec<u32>,
}

impl Mesh {
    fn vertex(&mut self, position: Vec3, normal: Vec3, uv: [f32; 2]) {
        self.positions.push(position.to_array().map(|v| v as f32));
        self.normals.push(normal.to_array().map(|v| v as f32));
        self.texcoords.push(uv);
    }

    /// A flat quad with corners in order around its edge, facing `normal`.
    fn quad(&mut self, corners: [Vec3; 4], normal: Vec3, uv: [[f32; 2]; 4]) {
        let base = self.positions.len() as u32;
        for (corner, uv) in corners.into_iter().zip(uv) {
            self.vertex(corner, normal, uv);
        }
        let wound = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
        let order = if wound.dot(normal) > 0.0 {
            [0, 1, 2, 0, 2, 3]
        } else {
            [0, 2, 1, 0, 3, 2]
        };
        self.indices.extend(order.map(|i| base + i));
    }

    /// An axis-aligned box in the frame `(position, rotation)`.
    fn cuboid(&mut self, position: Vec3, rotation: Quat, half: Vec3) {
        let axes = [Vec3::X * half.x, Vec3::Y * half.y, Vec3::Z * half.z];
        for i in 0..3 {
            let (u, v) = (axes[(i + 1) % 3], axes[(i + 2) % 3]);
            for sign in [-1.0, 1.0] {
                let out = axes[i] * sign;
                let corners =
                    [-u - v, u - v, u + v, v - u].map(|c| position + rotation * (out + c));
                self.quad(corners, rotation * out.normalize(), [[0.0; 2]; 4]);
            }
        }
    }

    /// A skin over rings of points, each ring closed, smooth-shaded, with
    /// both ends capped. Rings run toward +x, seen from behind clockwise or
    /// not: the winding is fixed from the shape.
    fn loft(&mut self, rings: &[Vec<Vec3>]) {
        let base = self.positions.len() as u32;
        let around = rings[0].len();
        let middle =
            |ring: &[Vec3]| ring.iter().fold(Vec3::ZERO, |a, b| a + *b) / ring.len() as f64;
        for (r, ring) in rings.iter().enumerate() {
            let (before, after) = (
                &rings[r.saturating_sub(1)],
                &rings[(r + 1).min(rings.len() - 1)],
            );
            let centre = middle(ring);
            for i in 0..around {
                let along = after[i] - before[i];
                let across = ring[(i + 1) % around] - ring[(i + around - 1) % around];
                let mut normal = along.cross(across).normalize_or_zero();
                if normal.dot(ring[i] - centre) < 0.0 {
                    normal = -normal;
                }
                self.vertex(ring[i], normal, [0.0; 2]);
            }
        }
        for r in 0..rings.len() - 1 {
            let centre = middle(&rings[r]);
            for i in 0..around {
                let j = (i + 1) % around;
                let at = |r: usize, i: usize| base + (r * around + i) as u32;
                let (a, b, c) = (rings[r][i], rings[r][j], rings[r + 1][i]);
                let outward = (b - a).cross(c - a).dot(a - centre) > 0.0;
                let (a, b, c, d) = (at(r, i), at(r, j), at(r + 1, i), at(r + 1, j));
                self.indices.extend(if outward {
                    [a, b, c, b, d, c]
                } else {
                    [a, c, b, b, c, d]
                });
            }
        }
        for (ring, out) in [(&rings[0], -1.0), (&rings[rings.len() - 1], 1.0)] {
            let start = self.positions.len() as u32;
            let normal = Vec3::X * out;
            self.vertex(middle(ring), normal, [0.0; 2]);
            for p in ring {
                self.vertex(*p, normal, [0.0; 2]);
            }
            for i in 0..around {
                let j = (i + 1) % around;
                let facing = (ring[i] - middle(ring))
                    .cross(ring[j] - middle(ring))
                    .dot(normal)
                    > 0.0;
                let (a, b) = (start + 1 + i as u32, start + 1 + j as u32);
                self.indices
                    .extend(if facing { [start, a, b] } else { [start, b, a] });
            }
        }
    }

    fn item(self, finish: Finish) -> RenderSceneItem {
        let material = finish.material();
        let [r, g, b] = finish.colour;
        RenderSceneItem {
            transform: Transform3 {
                translation: Vec3::ZERO,
                rotation: Quat::IDENTITY,
                scale: Vec3::ONE,
            },
            shape: VisualShape::DynamicMesh,
            color_rgba: [r, g, b, 1.0],
            mesh: Some(Arc::new(TriangleMesh {
                positions: self.positions,
                normals: self.normals,
                texcoords: self.texcoords,
                indices: self.indices,
                skinning: None,
            })),
            base_color_texture: None,
            material,
        }
    }
}

// ------------------------------------------------------------------- road

/// The road as a slab with lit edges, lane marks, ribs under it and glowing
/// arrows on the boost strips.
fn road(course: &Course, furniture: &Furniture) -> Vec<RenderSceneItem> {
    let n = course.samples.len();
    let half = 0.5 * WIDTH_M;
    let mut top = Mesh::default();
    let mut under = Mesh::default();
    let mut rail = [Mesh::default(), Mesh::default()];
    let mut marks = Mesh::default();
    let mut ribs = Mesh::default();
    let mut arrows = Mesh::default();
    let none = [[0.0; 2]; 4];
    // A strip of road surface between two samples, `up` above it.
    let strip = |mesh: &mut Mesh, i: usize, j: usize, from: f64, to: f64, up: f64| {
        let (a, b) = (&course.samples[i % n], &course.samples[j % n]);
        let side = if up < 0.0 { -1.0 } else { 1.0 };
        mesh.quad(
            [
                a.point(from) + a.normal * up,
                b.point(from) + b.normal * up,
                b.point(to) + b.normal * up,
                a.point(to) + a.normal * up,
            ],
            a.normal * side,
            none,
        );
    };
    for i in (0..n).step_by(2) {
        strip(&mut top, i, i + 2, -half, half, 0.0);
        strip(&mut under, i, i + 2, -half, half, -0.5);
        let (a, b) = (&course.samples[i], &course.samples[(i + 2) % n]);
        for (mesh, side) in rail.iter_mut().zip([-1.0, 1.0]) {
            for (from, to, up) in [(half, half + 0.35, 0.3), (half, half + 0.35, -0.3)] {
                strip(mesh, i, i + 2, side * from, side * to, up);
            }
            for (edge, out) in [(half + 0.35, side), (half, -side)] {
                let p = |s: &crate::course::Sample, up: f64| s.point(side * edge) + s.normal * up;
                mesh.quad(
                    [p(a, -0.3), p(b, -0.3), p(b, 0.3), p(a, 0.3)],
                    a.right * out,
                    none,
                );
            }
        }
        if (i / 8) % 3 == 0 {
            for lane in [-half / 3.0, half / 3.0] {
                strip(&mut marks, i, i + 2, lane - 0.09, lane + 0.09, 0.02);
            }
        }
        if i % 16 == 0 {
            let rotation = frame_of(a.forward, a.normal);
            ribs.cuboid(
                a.position - a.normal * 0.6,
                rotation,
                Vec3::new(0.12, 0.08, half),
            );
        }
        // The chequered line.
        if i < 6 {
            for square in 0..14 {
                if (square + i / 2) % 2 == 0 {
                    let from = -half + f64::from(square as u32);
                    strip(&mut marks, i, i + 2, from, from + 1.0, 0.03);
                }
            }
        }
    }
    for (from, to) in &furniture.boosts {
        let mut s = *from;
        while s < *to {
            for side in [-1.0, 1.0] {
                for lane in [-4.0, 0.0, 4.0] {
                    let p = |along: f64, offset: f64| {
                        let sample = course.at(s + along);
                        sample.point(lane + offset) + sample.normal * 0.04
                    };
                    arrows.quad(
                        [
                            p(2.2, 0.0),
                            p(3.2, 0.0),
                            p(1.0, side * 1.5),
                            p(0.0, side * 1.5),
                        ],
                        course.at(s).normal,
                        none,
                    );
                }
            }
            s += 4.0;
        }
    }
    let [left, right] = rail;
    vec![
        top.item(Finish {
            colour: [0.055, 0.06, 0.085],
            roughness: 0.55,
            metallic: 0.0,
            emissive: [0.0; 3],
        }),
        under.item(Finish::matte([0.10, 0.10, 0.16])),
        left.item(Finish::light([0.05, 0.75, 1.0], 1.0)),
        right.item(Finish::light([1.0, 0.12, 0.62], 1.0)),
        marks.item(Finish::light([0.85, 0.88, 1.0], 0.55)),
        ribs.item(Finish::light([0.35, 0.25, 1.0], 0.8)),
        arrows.item(Finish::light([1.0, 0.72, 0.08], 1.1)),
    ]
}

/// The rotation whose axes are `x`, `y` and `z`.
fn axes(x: Vec3, y: Vec3, z: Vec3) -> Quat {
    let corner = Vec3::ZERO.extend(1.0);
    Quat::from_mat4(&Mat4::from_cols(
        x.extend(0.0),
        y.extend(0.0),
        z.extend(0.0),
        corner,
    ))
}

fn frame_of(forward: Vec3, up: Vec3) -> Quat {
    axes(forward, up, forward.cross(up))
}

fn push_sliders(scene: &mut RenderScene, course: &Course, furniture: &Furniture, time_s: f64) {
    let mut body = Mesh::default();
    let mut bands = Mesh::default();
    for slider in &furniture.sliders {
        let sample = course.at(slider.at_m);
        let rotation = frame_of(sample.forward, sample.normal);
        let base = sample.point(slider.offset_m(time_s));
        body.cuboid(
            base + sample.normal * (SLIDER_HALF.y + 0.1),
            rotation,
            SLIDER_HALF - Vec3::splat(0.04),
        );
        for up in [0.35, 1.15, 1.95] {
            bands.cuboid(
                base + sample.normal * up,
                rotation,
                Vec3::new(SLIDER_HALF.x, 0.16, SLIDER_HALF.z),
            );
        }
        // The rail it slides on.
        bands.cuboid(
            sample.position + sample.normal * 0.02,
            rotation,
            Vec3::new(0.08, 0.02, 0.5 * WIDTH_M),
        );
    }
    scene
        .items
        .push(body.item(Finish::gloss([0.10, 0.10, 0.13])));
    scene
        .items
        .push(bands.item(Finish::light([1.0, 0.22, 0.04], 1.3)));
}

// ------------------------------------------------------------------- city

/// Towers on a street grid, as tall as the road above them allows, with lit
/// windows, on a ground of glowing streets.
fn city(course: &Course) -> Vec<RenderSceneItem> {
    const BLOCK_M: f64 = 46.0;
    let mut dice = Dice(0x0bad_cafe);
    let mut towers: Vec<Mesh> = (0..3).map(|_| Mesh::default()).collect();
    let mut crowns = Mesh::default();
    let mut streets = Mesh::default();
    let (x0, x1, z0, z1) = (-24, 24, -20, 22);
    for ix in x0..x1 {
        for iz in z0..z1 {
            let centre = Vec3::new(f64::from(ix) * BLOCK_M, 0.0, f64::from(iz) * BLOCK_M);
            let (hx, hz) = (9.0 + 7.0 * dice.unit(), 9.0 + 7.0 * dice.unit());
            let mut tall = 16.0 + 40.0 * dice.unit() + 170.0 * dice.unit().powi(4);
            let kind = (dice.unit() * 3.0) as usize % 3;
            // Leave air around the road.
            let reach = hx.max(hz) * 1.42 + 0.5 * WIDTH_M + 14.0;
            for sample in course.samples.iter().step_by(6) {
                let away = (sample.position.x - centre.x).hypot(sample.position.z - centre.z);
                if away < reach {
                    let lowest = sample.position.y - 0.5 * WIDTH_M * (1.0 - sample.normal.y.abs());
                    tall = tall.min(lowest - 9.0);
                }
            }
            if tall < 5.0 {
                continue;
            }
            tower(&mut towers[kind], &mut crowns, centre, hx, hz, tall);
        }
    }
    let (left, right) = (f64::from(x0) * BLOCK_M, f64::from(x1) * BLOCK_M);
    let (near, far) = (f64::from(z0) * BLOCK_M, f64::from(z1) * BLOCK_M);
    let mut lay = |a: Vec3, b: Vec3| {
        streets.quad(
            [a, Vec3::new(b.x, a.y, a.z), b, Vec3::new(a.x, a.y, b.z)],
            Vec3::Y,
            [[0.0; 2]; 4],
        );
    };
    for ix in x0..x1 {
        let x = (f64::from(ix) + 0.5) * BLOCK_M;
        lay(Vec3::new(x - 1.6, 0.1, near), Vec3::new(x + 1.6, 0.1, far));
    }
    for iz in z0..z1 {
        let z = (f64::from(iz) + 0.5) * BLOCK_M;
        lay(
            Vec3::new(left, 0.15, z - 1.6),
            Vec3::new(right, 0.15, z + 1.6),
        );
    }
    let mut ground = Mesh::default();
    ground.quad(
        [
            Vec3::new(-2600.0, 0.0, -2600.0),
            Vec3::new(2600.0, 0.0, -2600.0),
            Vec3::new(2600.0, 0.0, 2600.0),
            Vec3::new(-2600.0, 0.0, 2600.0),
        ],
        Vec3::Y,
        [[0.0; 2]; 4],
    );
    let mut items = vec![
        ground.item(Finish::matte([0.05, 0.045, 0.09])),
        streets.item(Finish::light([1.0, 0.55, 0.22], 0.55)),
        crowns.item(Finish::light([0.35, 0.75, 1.0], 0.9)),
    ];
    let tints = [[1.0, 0.78, 0.45], [0.55, 0.8, 1.0], [1.0, 0.6, 0.75]];
    for (index, (mesh, tint)) in towers.into_iter().zip(tints).enumerate() {
        let mut item = mesh.item(Finish::matte([0.11, 0.10, 0.18]).glowing([1.0; 3]));
        item.material.emissive_texture = Some(windows(tint, 77 + index as u32));
        items.push(item);
    }
    items
}

/// A tower in two steps with a lit crown line. One texture repeat covers
/// 16 windows by 16 floors.
fn tower(mesh: &mut Mesh, crowns: &mut Mesh, centre: Vec3, hx: f64, hz: f64, tall: f64) {
    let shoulder = if tall > 50.0 { 0.72 * tall } else { tall };
    let mut stack = vec![(0.0, shoulder, 1.0)];
    if shoulder < tall {
        stack.push((shoulder, tall, 0.66));
    }
    for (low, high, scale) in stack {
        let (hx, hz) = (hx * scale, hz * scale);
        let ring = [(-hx, -hz), (hx, -hz), (hx, hz), (-hx, hz)];
        for i in 0..4 {
            let (a, b) = (ring[i], ring[(i + 1) % 4]);
            let wide = ((b.0 - a.0).abs() + (b.1 - a.1).abs()) / 48.0;
            let p = |(x, z): (f64, f64), y: f64| centre + Vec3::new(x, y, z);
            let out = Vec3::new(a.0 + b.0, 0.0, a.1 + b.1).normalize();
            let (v0, v1) = ((-low / 56.0) as f32, (-high / 56.0) as f32);
            mesh.quad(
                [p(a, low), p(b, low), p(b, high), p(a, high)],
                out,
                [[0.0, v0], [wide as f32, v0], [wide as f32, v1], [0.0, v1]],
            );
        }
        mesh.quad(
            ring.map(|(x, z)| centre + Vec3::new(x, high, z)),
            Vec3::Y,
            [[0.002, 0.002]; 4],
        );
    }
    if tall > 40.0 {
        let (hx, hz) = if shoulder < tall {
            (0.66 * hx, 0.66 * hz)
        } else {
            (hx, hz)
        };
        let top = centre + Vec3::Y * tall;
        for side in [-1.0, 1.0] {
            crowns.cuboid(
                top + Vec3::Z * (side * hz),
                Quat::IDENTITY,
                Vec3::new(hx, 0.3, 0.2),
            );
            crowns.cuboid(
                top + Vec3::X * (side * hx),
                Quat::IDENTITY,
                Vec3::new(0.2, 0.3, hz),
            );
        }
    }
}

/// A repeating facade of dark and lit windows.
fn windows(tint: [f32; 3], seed: u32) -> Arc<ImageFrame> {
    const CELLS: u32 = 16;
    const CELL: u32 = 8;
    let size = CELLS * CELL;
    let mut dice = Dice(seed.wrapping_mul(2_654_435_761));
    let lit: Vec<f32> = (0..CELLS * CELLS)
        .map(|_| {
            if dice.unit() < 0.3 {
                (0.25 + 0.75 * dice.unit()) as f32
            } else {
                0.03
            }
        })
        .collect();
    let mut rgba = Vec::with_capacity((size * size * 4) as usize);
    for y in 0..size {
        for x in 0..size {
            let glass = (1..7).contains(&(x % CELL)) && (2..7).contains(&(y % CELL));
            let shine = if glass {
                lit[(y / CELL * CELLS + x / CELL) as usize]
            } else {
                0.0
            };
            rgba.extend(tint.map(|c| ((c * shine).powf(1.0 / 2.2) * 255.0) as u8));
            rgba.push(255);
        }
    }
    Arc::new(ImageFrame::from_rgba8(size, size, rgba))
}

// -------------------------------------------------------------------- cars

/// A car's meshes in its own frame: +x forward, +y up, +z right.
struct CarModel {
    /// Body parts that ride with the car.
    parts: Vec<RenderSceneItem>,
    wheel: Vec<RenderSceneItem>,
    livery: [f32; 3],
}

/// A rounded-box cross-section at `x`: half width, floor, top, and how much
/// the top narrows.
fn ring(x: f64, half: f64, low: f64, high: f64, tuck: f64, z: f64) -> Vec<Vec3> {
    const POINTS: usize = 28;
    (0..POINTS)
        .map(|i| {
            let angle = std::f64::consts::TAU * i as f64 / POINTS as f64;
            let round = |v: f64| v.signum() * v.abs().powf(0.55);
            let (across, up) = (round(angle.cos()), 0.5 + 0.5 * round(angle.sin()));
            Vec3::new(
                x,
                low + (high - low) * up,
                z + across * half * (1.0 - tuck * up),
            )
        })
        .collect()
}

impl CarModel {
    fn build(entry: &Entry) -> Self {
        let paint = Finish::gloss(entry.livery);
        let carbon = Finish::gloss([0.035, 0.035, 0.045]);
        let glass = Finish {
            colour: [0.02, 0.03, 0.05],
            roughness: 0.05,
            metallic: 0.6,
            emissive: [0.0; 3],
        };
        let mut body = Mesh::default();
        body.loft(&[
            ring(-2.25, 0.70, 0.30, 0.62, 0.2, 0.0),
            ring(-1.9, 0.86, 0.17, 0.72, 0.25, 0.0),
            ring(-1.2, 0.84, 0.12, 0.74, 0.3, 0.0),
            ring(-0.4, 0.74, 0.10, 0.68, 0.3, 0.0),
            ring(0.5, 0.70, 0.10, 0.58, 0.3, 0.0),
            ring(1.3, 0.74, 0.11, 0.47, 0.25, 0.0),
            ring(1.9, 0.70, 0.13, 0.36, 0.2, 0.0),
            ring(2.3, 0.46, 0.15, 0.25, 0.2, 0.0),
        ]);
        // Arches over each wheel.
        for (x, high) in [(1.35, 0.72), (-1.35, 0.84)] {
            for side in [-1.0, 1.0] {
                let z = side * 0.82;
                body.loft(&[
                    ring(x - 0.62, 0.12, 0.30, 0.42, 0.2, z),
                    ring(x - 0.36, 0.17, 0.42, high - 0.06, 0.3, z),
                    ring(x, 0.18, 0.50, high, 0.35, z),
                    ring(x + 0.34, 0.17, 0.42, high - 0.08, 0.3, z),
                    ring(x + 0.62, 0.11, 0.26, 0.38, 0.2, z),
                ]);
            }
        }
        // Wing plane.
        body.cuboid(
            Vec3::new(-2.1, 1.08, 0.0),
            Quat::from_rotation_z(0.14),
            Vec3::new(0.24, 0.025, 0.92),
        );
        let mut canopy = Mesh::default();
        canopy.loft(&[
            ring(-1.35, 0.22, 0.62, 0.78, 0.3, 0.0),
            ring(-0.7, 0.42, 0.58, 1.02, 0.42, 0.0),
            ring(-0.1, 0.46, 0.52, 1.06, 0.45, 0.0),
            ring(0.5, 0.42, 0.44, 0.84, 0.42, 0.0),
            ring(1.05, 0.28, 0.42, 0.55, 0.3, 0.0),
        ]);
        let mut dark = Mesh::default();
        dark.cuboid(
            Vec3::new(0.0, 0.09, 0.0),
            Quat::IDENTITY,
            Vec3::new(2.2, 0.03, 0.86),
        );
        for side in [-1.0, 1.0] {
            dark.cuboid(
                Vec3::new(-2.0, 0.86, side * 0.5),
                Quat::IDENTITY,
                Vec3::new(0.12, 0.24, 0.02),
            );
            dark.cuboid(
                Vec3::new(-2.1, 1.08, side * 0.93),
                Quat::IDENTITY,
                Vec3::new(0.3, 0.13, 0.015),
            );
        }
        let mut lamps = Mesh::default();
        for side in [-1.0, 1.0] {
            lamps.cuboid(
                Vec3::new(1.93, 0.36, side * 0.48),
                Quat::from_rotation_y(side * 0.35),
                Vec3::new(0.1, 0.025, 0.15),
            );
        }
        let mut glow = Mesh::default();
        for side in [-1.0, 1.0] {
            glow.cuboid(
                Vec3::new(0.0, 0.1, side * 0.88),
                Quat::IDENTITY,
                Vec3::new(1.7, 0.02, 0.02),
            );
        }
        let mut tyre = Mesh::default();
        tyre.loft(&turned(&[
            (-0.15, 0.30),
            (-0.11, 0.35),
            (0.11, 0.35),
            (0.15, 0.30),
        ]));
        let mut rim = Mesh::default();
        rim.loft(&turned(&[(-0.16, 0.22), (0.16, 0.22)]));
        let mut spokes = Mesh::default();
        for spoke in 0..3 {
            spokes.cuboid(
                Vec3::ZERO,
                Quat::from_rotation_z(f64::from(spoke) * std::f64::consts::PI / 3.0),
                Vec3::new(0.2, 0.025, 0.17),
            );
        }
        Self {
            parts: vec![
                body.item(paint),
                canopy.item(glass),
                dark.item(carbon),
                lamps.item(Finish::light([0.9, 0.95, 1.0], 1.6)),
                glow.item(Finish::light(entry.livery, 1.2)),
            ],
            wheel: vec![
                tyre.item(Finish::matte([0.02, 0.02, 0.025])),
                rim.item(Finish::light(entry.livery, 0.35)),
                spokes.item(Finish::gloss([0.5, 0.52, 0.56])),
            ],
            livery: entry.livery,
        }
    }

    fn push(&self, scene: &mut RenderScene, course: &Course, car: &CarPose) {
        let sample = course.at(car.s_m);
        let surface = sample.surface(car.offset_m);
        let rotation = frame_of(surface.along, surface.up) * Quat::from_rotation_y(-car.slip_rad);
        let origin = sample.point(car.offset_m) + surface.up * 0.03;
        let mut place = |item: &RenderSceneItem, at: Vec3, turn: Quat| {
            let mut item = item.clone();
            item.transform.translation = origin + rotation * at;
            item.transform.rotation = rotation * turn;
            scene.items.push(item);
        };
        for part in &self.parts {
            place(part, Vec3::ZERO, Quat::IDENTITY);
        }
        let spin = Quat::from_rotation_z(-(car.s_m / 0.35) % std::f64::consts::TAU);
        for x in [1.35, -1.35] {
            for side in [-1.0, 1.0] {
                for part in &self.wheel {
                    place(part, Vec3::new(x, 0.35, side * 0.82), spin);
                }
            }
        }
        // Tail light, brighter under braking, and two exhausts that stretch
        // with speed.
        let mut tail = Mesh::default();
        tail.cuboid(
            Vec3::new(-2.26, 0.56, 0.0),
            Quat::IDENTITY,
            Vec3::new(0.02, 0.035, 0.62),
        );
        let red = if car.braking { 2.0 } else { 0.7 };
        place(
            &tail.item(Finish::light([1.0, 0.05, 0.06], red)),
            Vec3::ZERO,
            Quat::IDENTITY,
        );
        let flame = 0.1 + 0.012 * car.speed_m_s;
        let mut jets = Mesh::default();
        for side in [-0.34, 0.34] {
            jets.loft(&[
                ring(-2.24 - flame, 0.005, 0.395, 0.405, 0.0, side),
                ring(-2.24 - 0.4 * flame, 0.04, 0.36, 0.44, 0.0, side),
                ring(-2.24, 0.07, 0.33, 0.47, 0.0, side),
            ]);
        }
        let hot = self.livery.map(|c| 0.25 + 0.75 * c);
        place(
            &jets.item(Finish::light(hot, 1.4)),
            Vec3::ZERO,
            Quat::IDENTITY,
        );
    }
}

/// Rings turned about z from `(z, radius)` pairs.
fn turned(profile: &[(f64, f64)]) -> Vec<Vec<Vec3>> {
    profile
        .iter()
        .map(|(z, radius)| {
            (0..24)
                .map(|i| {
                    let angle = std::f64::consts::TAU * f64::from(i) / 24.0;
                    Vec3::new(radius * angle.cos(), radius * angle.sin(), *z)
                })
                .collect()
        })
        .collect()
}
