//! Draws the heat at night on a plaza among lit towers: LED gates on stands,
//! balls swinging from gantries, bars turning on masts, and four racing quads built from their parts,
//! each trailing its last second of flight in its own colour.
//!
//! The cut: a close camera on the pads for the staggered start, cameras at a
//! ball and a bar, and chase cameras on the crash and on the first and the
//! last pass. Every frame is a recorded moment.

use crate::course::{Course, GATES, GATE_BAR_M, GATE_OPENING_M};
use crate::hazards::{Hazard, CABLE_RADIUS_M, GANTRY_M, MAST_RADIUS_M};
use crate::quad::{spin, Quad, ROTORS, ROTOR_RADIUS_M, ROTOR_UP_M};
use crate::{Contact, Moment, Other, PILOTS};
use rne_math::{Quat, Transform3 as MathTransform, Vec3};
use rne_render::{
    Camera, EnvironmentLighting, EnvironmentMap, ImageFrame, PbrMaterial, RenderBackend,
    RenderScene, RenderSceneItem, TriangleMesh, VisualShape,
};
use rne_render_wgpu::{CameraOrbit, WgpuRenderBackend};
use rne_world::Transform3;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Frame size of the GIF, and of a film.
const GIF_SIZE: (u32, u32) = (560, 315);
const FILM_SIZE: (u32, u32) = (1280, 720);
/// Seconds of flight trailed behind each drone.
const TRAIL_S: f64 = 0.8;
/// LED colour of each gate, in course order.
const GATE_COLOURS: [[f32; 3]; 4] = [
    [1.0, 0.25, 0.1],
    [0.1, 0.6, 1.0],
    [0.9, 0.2, 1.0],
    [0.2, 1.0, 0.4],
];

/// Where a shot's camera looks from.
#[derive(Clone, Copy)]
struct Shot {
    focus: Vec3,
    yaw_rad: f64,
    pitch_rad: f64,
    distance_m: f64,
}

impl Shot {
    fn orbit(&self) -> CameraOrbit {
        CameraOrbit {
            focus: self.focus,
            yaw_rad: self.yaw_rad,
            pitch_rad: self.pitch_rad,
            distance_m: self.distance_m,
        }
    }
}

/// Renders the edit as PNG files, recorded at `record_hz`; with a `gif_path`,
/// small, and makes the GIF.
pub(crate) fn render_race(
    course: &Course,
    moments: &[Moment],
    passes: &[(f64, usize, usize)],
    contacts: &[Contact],
    frames_dir: &Path,
    gif_path: Option<&Path>,
    record_hz: f64,
) -> std::io::Result<()> {
    let _ = fs::remove_dir_all(frames_dir);
    fs::create_dir_all(frames_dir)?;
    let mut backend = WgpuRenderBackend::new().map_err(std::io::Error::other)?;
    backend.set_environment(night());
    let (width, height) = if gif_path.is_some() {
        GIF_SIZE
    } else {
        FILM_SIZE
    };
    let mut camera = Camera::new(width, height, 0.85);
    camera.far_m = 400.0;
    let still: Option<usize> = std::env::args()
        .skip_while(|argument| argument != "--still")
        .nth(1)
        .and_then(|value| value.parse().ok());
    let mut arena = arena(course);
    arena.extend(city());
    for hazard in &moments[0].hazards {
        push_mount(&mut arena, course, hazard);
    }
    for (frame, (index, shot)) in cut(course, moments, passes, contacts, record_hz)
        .into_iter()
        .enumerate()
    {
        if still.is_some_and(|wanted| wanted != frame) {
            continue;
        }
        let moment = &moments[index];
        let mut scene = RenderScene::default();
        scene.items.extend(arena.iter().cloned());
        for hazard in &moment.hazards {
            push_hazard(&mut scene.items, hazard);
        }
        let trail_from = index.saturating_sub((TRAIL_S * record_hz) as usize);
        for (drone, pilot) in PILOTS.iter().enumerate() {
            let trail: Vec<Vec3> = moments[trail_from..=index]
                .iter()
                .map(|past| past.drones[drone].position)
                .collect();
            push_trail(&mut scene, &trail, pilot.led);
            push_quad(
                &mut scene,
                &moment.drones[drone],
                pilot.frame,
                pilot.led,
                moment.time_s,
            );
        }
        let output = backend
            .render_scene_camera(
                &camera,
                &shot.orbit().camera_transform(),
                &scene,
                [0.05, 0.03, 0.10, 1.0],
            )
            .map_err(std::io::Error::other)?;
        write_png(
            &frames_dir.join(format!("frame-{frame:03}.png")),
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
        .args(["--fps", "12", "--colors", "80"])
        .status()?;
    if !status.success() {
        return Err(std::io::Error::other("encode_gif.py failed"));
    }
    Ok(())
}

/// A camera behind `focus`, looking along `direction`. The orbit puts the
/// camera along (sin yaw, cos yaw) in (x, z) from its focus, so behind a
/// direction (dx, dz) is atan2(-dx, -dz).
fn behind(focus: Vec3, direction: Vec3, distance_m: f64, pitch_rad: f64) -> Shot {
    Shot {
        focus,
        yaw_rad: (-direction.x).atan2(-direction.z) + 0.3,
        pitch_rad,
        distance_m,
    }
}

/// The edit: the launch from behind the pads, a post at a swinging ball and
/// one at a turning bar while the field comes through them, then in the
/// order they happened a knock, a crash, and the closest pair through the first
/// and the last passes.
fn cut(
    course: &Course,
    moments: &[Moment],
    passes: &[(f64, usize, usize)],
    contacts: &[Contact],
    record_hz: f64,
) -> Vec<(usize, Shot)> {
    let first_pass = passes.first().map_or(f64::INFINITY, |pass| pass.0);
    let last_pass = passes.last().map_or(0.0, |pass| pass.0);
    let direction_at = |position: Vec3| {
        let index = course.project(position, 0, course.len() / 2);
        course.tangent[(index + 15) % course.len()]
    };
    let start = moments[0]
        .drones
        .iter()
        .fold(Vec3::ZERO, |sum, d| sum + d.position)
        * 0.25;
    let mut pads = behind(start + Vec3::Y * 0.9, direction_at(start), 3.4, 1.38);
    // From the side: a gate stands right behind them.
    pads.yaw_rad += 0.5;
    // Posts look back at the drones from past the hazard.
    let post = |hazard: &Hazard| {
        let middle = hazard.middle();
        (middle, behind(middle, -direction_at(middle), 7.5, 1.38))
    };
    let mut frames = Vec::new();
    for (index, moment) in moments.iter().enumerate() {
        if (0.8..3.4).contains(&moment.time_s) {
            frames.push((index, pads));
        }
    }
    // Each post films from just before a drone arrives to just after it left.
    for (hazard, window) in [(0, 9.0..18.0), (1, 9.0..20.0)] {
        let (middle, shot) = post(&moments[0].hazards[hazard]);
        for (index, moment) in moments.iter().enumerate() {
            let near = moment.drones.iter().any(|drone| {
                let offset = drone.position - middle;
                let along = offset.dot(direction_at(middle));
                offset.length() < 12.0 && (-11.0..5.0).contains(&along)
            });
            if window.contains(&moment.time_s) && near {
                frames.push((index, shot));
            }
        }
    }
    // Half of the way to the target in a twelfth of a second.
    let ease = 1.0 - 0.5_f64.powf(12.0 / record_hz);
    let mut late = crashes(moments, contacts, ease, &direction_at);
    let crashes: Vec<usize> = late.iter().map(|(index, _)| *index).collect();
    let mut eased: Option<Vec3> = None;
    for (index, moment) in moments.iter().enumerate() {
        let t = moment.time_s;
        let shown = (first_pass - 1.5..first_pass + 1.0).contains(&t)
            || (last_pass - 3.0..last_pass + 1.0).contains(&t);
        if shown && !crashes.contains(&index) {
            let pair = closest_pair(moment);
            let way = direction_at(pair);
            late.push((index, chase(&mut eased, ease, pair, way, 4.0)));
        } else {
            eased = None;
        }
    }
    late.sort_by_key(|(index, _)| *index);
    frames.extend(late);
    frames
}

/// Close behind a drone that others knocked, and behind the first one that
/// breaks until it lies on the ground.
fn crashes(
    moments: &[Moment],
    contacts: &[Contact],
    ease: f64,
    direction_at: &dyn Fn(Vec3) -> Vec3,
) -> Vec<(usize, Shot)> {
    let knocked = contacts
        .iter()
        .filter(|contact| matches!(contact.other, Other::Drone(_)))
        .max_by(|a, b| a.closing_m_s.total_cmp(&b.closing_m_s))
        .map(|contact| (contact.drone, contact.time_s, 1.2));
    let broke = moments.iter().find_map(|moment| {
        let broken = |quad: &Quad| quad.broken.contains(&true);
        let who = moment.drones.iter().position(broken)?;
        Some((who, moment.time_s, 2.0))
    });
    let mut frames = Vec::new();
    for (who, hit_s, after_s) in knocked.into_iter().chain(broke) {
        let mut eased = None;
        let mut way = Vec3::X;
        for (index, moment) in moments.iter().enumerate() {
            if !(hit_s - 1.2..hit_s + after_s).contains(&moment.time_s) {
                continue;
            }
            let quad = &moment.drones[who];
            // The camera keeps looking the way it did behind one that falls.
            if quad.armed {
                way = direction_at(quad.position);
            }
            frames.push((index, chase(&mut eased, ease, quad.position, way, 2.4)));
        }
    }
    frames
}

/// A chase camera behind `target`, eased so it follows smoothly.
fn chase(
    eased: &mut Option<Vec3>,
    ease: f64,
    target: Vec3,
    direction: Vec3,
    distance_m: f64,
) -> Shot {
    let focus = match eased {
        Some(previous) => *previous + (target - *previous) * ease,
        None => target,
    };
    *eased = Some(focus);
    behind(focus, direction, distance_m, 1.28)
}

/// The middle of the two drones closest to each other.
fn closest_pair(moment: &Moment) -> Vec3 {
    let mut best = (f64::INFINITY, Vec3::ZERO);
    for a in 0..moment.drones.len() {
        for b in a + 1..moment.drones.len() {
            let (pa, pb) = (moment.drones[a].position, moment.drones[b].position);
            let distance = (pa - pb).length();
            if distance < best.0 {
                best = (distance, (pa + pb) * 0.5);
            }
        }
    }
    best.1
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

/// Nightfall over the city: a warm band low down, violet above it, near black
/// overhead, with stars.
fn night() -> EnvironmentLighting {
    const W: u32 = 1024;
    const H: u32 = 512;
    let stops: [(f32, [f32; 3]); 4] = [
        (0.0, [0.75, 0.30, 0.22]),
        (0.16, [0.42, 0.13, 0.34]),
        (0.45, [0.10, 0.06, 0.24]),
        (1.0, [0.012, 0.015, 0.06]),
    ];
    let mut rgba32f = Vec::with_capacity((W * H * 4) as usize);
    for row in 0..H {
        let up = (std::f32::consts::PI * (row as f32 + 0.5) / H as f32).cos();
        let [r, g, b] = if up < 0.0 {
            // Street light thrown up from below.
            [0.20, 0.13, 0.16]
        } else {
            let next = stops
                .iter()
                .position(|stop| up <= stop.0)
                .unwrap_or(3)
                .max(1);
            let ((low, from), (high, to)) = (stops[next - 1], stops[next]);
            let t = (up - low) / (high - low);
            std::array::from_fn(|i| from[i] + (to[i] - from[i]) * t)
        };
        for _ in 0..W {
            rgba32f.extend_from_slice(&[r, g, b, 1.0]);
        }
    }
    let mut seed = 0x2545_f491_u32;
    for _ in 0..500 {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let (x, y) = ((seed >> 8) % W, (seed >> 20) % (H * 2 / 5));
        let shine = 0.4 + (seed % 97) as f32 / 97.0;
        let at = ((y * W + x) * 4) as usize;
        rgba32f[at..at + 3].copy_from_slice(&[shine; 3]);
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

// ---------------------------------------------------------------- primitives

#[derive(Clone, Copy)]
struct Finish {
    color: [f32; 4],
    roughness: f32,
    metallic: f32,
    emissive: [f32; 3],
}

const fn matte(color: [f32; 4]) -> Finish {
    Finish {
        color,
        roughness: 0.8,
        metallic: 0.0,
        emissive: [0.0; 3],
    }
}

const fn glow(light: [f32; 3]) -> Finish {
    Finish {
        color: [light[0], light[1], light[2], 1.0],
        roughness: 0.3,
        metallic: 0.0,
        emissive: light,
    }
}

const CARBON: Finish = Finish {
    color: [0.06, 0.06, 0.07, 1.0],
    roughness: 0.35,
    metallic: 0.25,
    emissive: [0.0; 3],
};

fn item(transform: Transform3, shape: VisualShape, finish: Finish) -> RenderSceneItem {
    let mut item =
        RenderScene::item_from_visual(transform, shape, finish.color, Transform3::IDENTITY);
    item.material = PbrMaterial::new(
        finish.color,
        finish.roughness,
        finish.metallic,
        finish.emissive,
    );
    item
}

fn cuboid(center: Vec3, rotation: Quat, half: Vec3, finish: Finish) -> RenderSceneItem {
    item(
        Transform3::from_translation_rotation(center, rotation),
        VisualShape::Box { size_m: half * 2.0 },
        finish,
    )
}

fn cylinder(
    center: Vec3,
    rotation: Quat,
    radius_m: f64,
    length_m: f64,
    finish: Finish,
) -> RenderSceneItem {
    item(
        Transform3::from_translation_rotation(center, rotation),
        VisualShape::Cylinder { radius_m, length_m },
        finish,
    )
}

// --------------------------------------------------------------------- arena

/// Everything that does not move: the field, the gates on their stands, and
/// the course markers.
fn arena(course: &Course) -> Vec<RenderSceneItem> {
    let mut items = Vec::new();
    items.push(field());
    items.extend(field_grid());
    for (gate, (x, y, z)) in GATES.iter().enumerate() {
        let direction = course.tangent[course.gate_index[gate]];
        push_gate(
            &mut items,
            Vec3::new(*x, *y, *z),
            direction,
            GATE_COLOURS[gate % GATE_COLOURS.len()],
        );
    }
    // Ground markers under the course line every 3 m, so its shape reads
    // from the wide shot.
    for index in (0..course.len()).step_by(30) {
        let point = course.points[index];
        items.push(cuboid(
            Vec3::new(point.x, 0.02, point.z),
            Quat::IDENTITY,
            Vec3::new(0.12, 0.01, 0.12),
            glow([0.25, 0.25, 0.3]),
        ));
    }
    items
}

/// Faint lines every 4 m across the field, for a sense of speed.
fn field_grid() -> Vec<RenderSceneItem> {
    let mut items = Vec::new();
    let line = glow([0.06, 0.08, 0.07]);
    let mut x = -40.0;
    while x <= 56.0 {
        items.push(cuboid(
            Vec3::new(x, 0.005, 18.0),
            Quat::IDENTITY,
            Vec3::new(0.02, 0.004, 38.0),
            line,
        ));
        x += 4.0;
    }
    let mut z = -20.0;
    while z <= 56.0 {
        items.push(cuboid(
            Vec3::new(8.0, 0.005, z),
            Quat::IDENTITY,
            Vec3::new(48.0, 0.004, 0.02),
            line,
        ));
        z += 4.0;
    }
    items
}

const WARNING: [f32; 3] = [1.0, 0.28, 0.05];

/// What a hazard hangs from or turns on: a gantry over the path for a ball,
/// a mast beside the path's middle for a bar.
fn push_mount(items: &mut Vec<RenderSceneItem>, course: &Course, hazard: &Hazard) {
    let steel = matte([0.32, 0.30, 0.12, 1.0]);
    match *hazard {
        Hazard::Ball { pivot, .. } => {
            let across = course.left[course.project(hazard.middle(), 0, course.len() / 2)];
            let rotation = Quat::from_rotation_arc(Vec3::X, across);
            let reach = GANTRY_M;
            items.push(cuboid(
                pivot + Vec3::Y * 0.15,
                rotation,
                Vec3::new(reach + 0.15, 0.15, 0.15),
                steel,
            ));
            for side in [-1.0, 1.0] {
                let foot = pivot + across * (side * reach);
                items.push(cuboid(
                    Vec3::new(foot.x, 0.5 * pivot.y, foot.z),
                    rotation,
                    Vec3::new(0.13, 0.5 * pivot.y, 0.13),
                    steel,
                ));
            }
        }
        Hazard::Bar { hub, .. } => {
            items.push(cuboid(
                Vec3::new(hub.x, 0.5 * hub.y, hub.z),
                Quat::IDENTITY,
                Vec3::new(MAST_RADIUS_M, 0.5 * hub.y, MAST_RADIUS_M),
                steel,
            ));
        }
    }
}

/// The moving part: a striped ball on its cable, or a banded bar.
fn push_hazard(items: &mut Vec<RenderSceneItem>, hazard: &Hazard) {
    let (a, b, radius) = hazard.capsule(0.0);
    match *hazard {
        Hazard::Ball { pivot, .. } => {
            let cable = pivot - a;
            let hang = Quat::from_rotation_arc(Vec3::Y, cable.normalize());
            items.push(item(
                Transform3::from_translation_rotation(a, hang),
                VisualShape::Sphere { radius_m: radius },
                matte([0.10, 0.10, 0.12, 1.0]),
            ));
            let flat = hang * Quat::from_rotation_arc(Vec3::Z, Vec3::Y);
            for (up, ring) in [(0.0, 1.03), (0.5, 0.9), (-0.5, 0.9)] {
                items.push(cylinder(
                    a + hang * Vec3::Y * (up * radius),
                    flat,
                    radius * ring,
                    0.07,
                    glow(WARNING),
                ));
            }
            items.push(cylinder(
                (a + pivot) * 0.5,
                flat,
                CABLE_RADIUS_M,
                cable.length(),
                matte([0.5, 0.5, 0.55, 1.0]),
            ));
        }
        Hazard::Bar { .. } => {
            let rotation = Quat::from_rotation_arc(Vec3::X, (b - a).normalize());
            let length = (b - a).length() + 2.0 * radius;
            for piece in 0..9 {
                let along = (f64::from(piece) + 0.5) / 9.0 - 0.5;
                items.push(cuboid(
                    (a + b) * 0.5 + rotation * Vec3::X * (along * length),
                    rotation,
                    Vec3::new(length / 18.0, 0.8 * radius, 0.8 * radius),
                    if piece % 2 == 0 {
                        glow(WARNING)
                    } else {
                        matte([0.10, 0.10, 0.12, 1.0])
                    },
                ));
            }
        }
    }
}

/// Towers with lit windows on every side of the plaza, in three window
/// colours, each colour one mesh.
fn city() -> Vec<RenderSceneItem> {
    let mut seed = 0x51ed_270b_u32;
    let mut unit = move || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        f64::from(seed) / f64::from(u32::MAX)
    };
    let mut meshes = [Facades::default(), Facades::default(), Facades::default()];
    let (block, lane) = (17.0, 5.0);
    for ix in -8_i32..=9 {
        for iz in -7_i32..=8 {
            let (x, z) = (f64::from(ix) * block + 8.0, f64::from(iz) * block + 18.0);
            // The plaza stays open.
            if (-30.0..46.0).contains(&x) && (-14.0..48.0).contains(&z) {
                continue;
            }
            let half = (block - lane) * (0.36 + 0.14 * unit());
            let ring = (f64::from(ix).abs().max(f64::from(iz).abs()) - 2.0).max(0.0);
            let tall = 11.0 + 16.0 * unit() + (6.0 + 9.0 * unit()) * ring;
            meshes[(unit() * 3.0) as usize % 3].tower(x, z, half, tall);
        }
    }
    let tints = [[1.0, 0.74, 0.40], [0.55, 0.78, 1.0], [1.0, 0.62, 0.72]];
    meshes
        .into_iter()
        .zip(tints)
        .enumerate()
        .map(|(index, (mesh, tint))| mesh.item(windows(tint, 41 + index as u32)))
        .collect()
}

/// Tower walls collected into one mesh. One texture repeat covers 16 windows
/// by 16 floors, 24 m by 28 m.
#[derive(Default)]
struct Facades {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    texcoords: Vec<[f32; 2]>,
    indices: Vec<u32>,
}

impl Facades {
    fn tower(&mut self, x: f64, z: f64, half: f64, tall: f64) {
        let ring = [(-half, -half), (half, -half), (half, half), (-half, half)];
        let at = |(dx, dz): (f64, f64), y: f64| Vec3::new(x + dx, y, z + dz);
        for side in 0..4 {
            let (a, b) = (ring[side], ring[(side + 1) % 4]);
            let normal = Vec3::new(a.0 + b.0, 0.0, a.1 + b.1).normalize();
            let shift = (x * 0.37 + z * 0.11).fract().abs();
            let wide = shift + 2.0 * half / 24.0;
            let high = -tall / 28.0;
            self.quad(
                [at(a, 0.0), at(b, 0.0), at(b, tall), at(a, tall)],
                normal,
                [[shift, 0.0], [wide, 0.0], [wide, high], [shift, high]],
            );
        }
        // The roof samples a wall between windows.
        self.quad(ring.map(|c| at(c, tall)), Vec3::Y, [[0.002, 0.002]; 4]);
    }

    fn quad(&mut self, corners: [Vec3; 4], normal: Vec3, uv: [[f64; 2]; 4]) {
        let base = self.positions.len() as u32;
        for (corner, uv) in corners.into_iter().zip(uv) {
            self.positions.push(corner.to_array().map(|v| v as f32));
            self.normals.push(normal.to_array().map(|v| v as f32));
            self.texcoords.push(uv.map(|v| v as f32));
        }
        let wound = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
        let order = if wound.dot(normal) > 0.0 {
            [0, 1, 2, 0, 2, 3]
        } else {
            [0, 2, 1, 0, 3, 2]
        };
        self.indices.extend(order.map(|i| base + i));
    }

    fn item(self, windows: Arc<ImageFrame>) -> RenderSceneItem {
        let colour = [0.07, 0.07, 0.10, 1.0];
        let mut material = PbrMaterial::new(colour, 0.8, 0.0, [0.8; 3]);
        material.emissive_texture = Some(windows);
        RenderSceneItem {
            transform: MathTransform {
                translation: Vec3::ZERO,
                rotation: Quat::IDENTITY,
                scale: Vec3::ONE,
            },
            shape: VisualShape::DynamicMesh,
            color_rgba: colour,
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

/// A repeating facade of dark and lit windows.
fn windows(tint: [f32; 3], mut seed: u32) -> Arc<ImageFrame> {
    const CELLS: u32 = 16;
    const CELL: u32 = 8;
    let lit: Vec<f32> = (0..CELLS * CELLS)
        .map(|_| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let draw = (seed >> 16) as f32 / 65_535.0;
            if draw < 0.35 {
                0.2 + 1.8 * draw
            } else {
                0.02
            }
        })
        .collect();
    let size = CELLS * CELL;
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

/// The dark paving of the plaza.
fn field() -> RenderSceneItem {
    let (x0, x1, z0, z1) = (-140.0_f32, 160.0_f32, -110.0_f32, 160.0_f32);
    let mesh = TriangleMesh {
        positions: vec![[x0, 0.0, z0], [x1, 0.0, z0], [x1, 0.0, z1], [x0, 0.0, z1]],
        normals: vec![[0.0, 1.0, 0.0]; 4],
        texcoords: vec![[0.0; 2]; 4],
        // Counter-clockwise seen from above.
        indices: vec![0, 2, 1, 0, 3, 2],
        skinning: None,
    };
    let colour = [0.055, 0.06, 0.075, 1.0];
    RenderSceneItem {
        transform: MathTransform {
            translation: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            scale: Vec3::ONE,
        },
        shape: VisualShape::DynamicMesh,
        color_rgba: colour,
        mesh: Some(Arc::new(mesh)),
        base_color_texture: None,
        material: PbrMaterial::new(colour, 0.5, 0.0, [0.0; 3]),
    }
}

/// A square gate: a padded frame with LED strips on its inner edges, facing
/// along `direction`, on a stand down to the ground with a weighted base.
fn push_gate(items: &mut Vec<RenderSceneItem>, centre: Vec3, direction: Vec3, light: [f32; 3]) {
    let facing = Vec3::new(direction.x, 0.0, direction.z).normalize();
    // The frame lies in the plane across `facing`: its local x is `facing`.
    let rotation = Quat::from_rotation_arc(Vec3::X, facing);
    let half = 0.5 * GATE_OPENING_M;
    let bar = GATE_BAR_M;
    let padding = matte([0.12, 0.12, 0.14, 1.0]);
    for (offset, extent) in [
        (
            Vec3::new(0.0, half + bar, 0.0),
            Vec3::new(bar, bar, half + 2.0 * bar),
        ),
        (
            Vec3::new(0.0, -half - bar, 0.0),
            Vec3::new(bar, bar, half + 2.0 * bar),
        ),
        (Vec3::new(0.0, 0.0, half + bar), Vec3::new(bar, half, bar)),
        (Vec3::new(0.0, 0.0, -half - bar), Vec3::new(bar, half, bar)),
    ] {
        items.push(cuboid(
            centre + rotation * offset,
            rotation,
            extent,
            padding,
        ));
        // The LED strip along the inner face of the bar.
        let inward = -offset.normalize();
        items.push(cuboid(
            centre + rotation * (offset + inward * (bar + 0.01)),
            rotation,
            if offset.y.abs() > 0.0 {
                Vec3::new(0.035, 0.03, half)
            } else {
                Vec3::new(0.035, half, 0.03)
            },
            glow([light[0] * 1.6, light[1] * 1.6, light[2] * 1.6]),
        ));
    }
    // Stand: a post from the bottom bar to a weighted base.
    let bottom = centre.y - half - 2.0 * bar;
    if bottom > 0.05 {
        let post = Vec3::new(centre.x, 0.5 * bottom, centre.z);
        items.push(cuboid(
            post,
            rotation,
            Vec3::new(0.06, 0.5 * bottom, 0.06),
            matte([0.35, 0.36, 0.4, 1.0]),
        ));
    }
    items.push(cuboid(
        Vec3::new(centre.x, 0.08, centre.z),
        rotation,
        Vec3::new(0.5, 0.08, 0.5),
        matte([0.2, 0.2, 0.22, 1.0]),
    ));
    items.push(cuboid(
        Vec3::new(centre.x, 0.165, centre.z),
        rotation,
        Vec3::new(0.52, 0.006, 0.52),
        glow([light[0] * 0.6, light[1] * 0.6, light[2] * 0.6]),
    ));
}

// ---------------------------------------------------------------------- drone

/// The last stretch of a drone's flight as a thin glowing line, fading
/// toward the oldest end.
fn push_trail(scene: &mut RenderScene, trail: &[Vec3], light: [f32; 3]) {
    let count = trail.len();
    for (age, pair) in trail.windows(2).enumerate() {
        let span = pair[1] - pair[0];
        if span.length() < 1e-3 {
            continue;
        }
        let fresh = ((age + 1) as f64 / count as f64) as f32;
        scene.items.push(cylinder(
            (pair[0] + pair[1]) * 0.5,
            Quat::from_rotation_arc(Vec3::Z, span.normalize()),
            0.018,
            span.length(),
            glow([light[0] * fresh, light[1] * fresh, light[2] * fresh]),
        ));
    }
}

/// A 7-inch racing quad drawn at its simulated pose: carbon X frame and
/// stack, motor bells, three-blade props with a spinning disc, a tilted FPV
/// camera, battery on top, antennas, and LED strips under the arms. The body
/// frame is +x forward, +y up.
fn push_quad(scene: &mut RenderScene, pose: &Quad, frame: [f32; 4], light: [f32; 3], time_s: f64) {
    let rotation = pose.rotation;
    let origin = pose.position;
    let at = |x: f64, y: f64, z: f64| origin + rotation * Vec3::new(x, y, z);
    let push = |scene: &mut RenderScene, item: RenderSceneItem| scene.items.push(item);
    // Frame: two crossed arms and a centre plate stack.
    for angle in [std::f64::consts::FRAC_PI_4, -std::f64::consts::FRAC_PI_4] {
        push(
            scene,
            cuboid(
                at(0.0, 0.0, 0.0),
                rotation * Quat::from_rotation_y(angle),
                Vec3::new(0.2, 0.006, 0.018),
                CARBON,
            ),
        );
    }
    push(
        scene,
        cuboid(
            at(0.0, 0.0, 0.0),
            rotation,
            Vec3::new(0.06, 0.004, 0.045),
            CARBON,
        ),
    );
    push(
        scene,
        cuboid(
            at(0.0, 0.035, 0.0),
            rotation,
            Vec3::new(0.055, 0.003, 0.04),
            CARBON,
        ),
    );
    for (x, z) in [
        (0.045, 0.03),
        (0.045, -0.03),
        (-0.045, 0.03),
        (-0.045, -0.03),
    ] {
        push(
            scene,
            cylinder(
                at(x, 0.018, z),
                rotation * Quat::from_rotation_x(std::f64::consts::FRAC_PI_2),
                0.004,
                0.035,
                matte([0.7, 0.7, 0.72, 1.0]),
            ),
        );
    }
    // Canopy in the team colour, and the battery strapped on top.
    push(
        scene,
        cuboid(
            at(0.01, 0.052, 0.0),
            rotation,
            Vec3::new(0.05, 0.014, 0.035),
            Finish {
                color: frame,
                roughness: 0.4,
                metallic: 0.05,
                emissive: [0.0; 3],
            },
        ),
    );
    push(
        scene,
        cuboid(
            at(-0.01, 0.085, 0.0),
            rotation,
            Vec3::new(0.055, 0.018, 0.025),
            matte([0.12, 0.12, 0.13, 1.0]),
        ),
    );
    push(
        scene,
        cuboid(
            at(-0.01, 0.085, 0.0),
            rotation,
            Vec3::new(0.006, 0.019, 0.026),
            matte([0.8, 0.1, 0.1, 1.0]),
        ),
    );
    // FPV camera tilted up 30 degrees, the way racers fly fast.
    let camera_tilt = rotation * Quat::from_rotation_z(0.52);
    push(
        scene,
        cuboid(
            at(0.075, 0.02, 0.0),
            camera_tilt,
            Vec3::new(0.012, 0.012, 0.012),
            matte([0.1, 0.1, 0.1, 1.0]),
        ),
    );
    push(
        scene,
        cylinder(
            at(0.09, 0.028, 0.0),
            camera_tilt * Quat::from_rotation_y(std::f64::consts::FRAC_PI_2),
            0.007,
            0.012,
            Finish {
                color: [0.05, 0.05, 0.08, 1.0],
                roughness: 0.05,
                metallic: 0.7,
                emissive: [0.0; 3],
            },
        ),
    );
    // Antennas trailing up and back.
    for side in [-1.0, 1.0] {
        push(
            scene,
            cylinder(
                at(-0.07, 0.07, side * 0.02),
                rotation
                    * Quat::from_rotation_arc(
                        Vec3::Z,
                        Vec3::new(-0.5, 1.0, side * 0.3).normalize(),
                    ),
                0.003,
                0.08,
                matte([0.15, 0.15, 0.15, 1.0]),
            ),
        );
    }
    push_rotors(scene, pose, frame, light, time_s);
}

/// Motors, three-blade props over a blur disc, and the arm LED strips.
fn push_rotors(
    scene: &mut RenderScene,
    pose: &Quad,
    frame: [f32; 4],
    light: [f32; 3],
    time_s: f64,
) {
    let rotation = pose.rotation;
    let origin = pose.position;
    let at = |x: f64, y: f64, z: f64| origin + rotation * Vec3::new(x, y, z);
    let push = |scene: &mut RenderScene, item: RenderSceneItem| scene.items.push(item);
    // Motors, props and the LED strip under each arm.
    let turned = if pose.armed { time_s * 180.0 } else { 0.0 };
    for (index, (x, z)) in ROTORS.into_iter().enumerate() {
        let direction = spin(index);
        let upright = rotation * Quat::from_rotation_x(std::f64::consts::FRAC_PI_2);
        push(
            scene,
            cylinder(
                at(x, 0.018, z),
                upright,
                0.016,
                0.026,
                Finish {
                    color: frame,
                    roughness: 0.3,
                    metallic: 0.6,
                    emissive: [0.0; 3],
                },
            ),
        );
        push(
            scene,
            cylinder(
                at(x, 0.034, z),
                upright,
                0.006,
                0.008,
                matte([0.75, 0.75, 0.78, 1.0]),
            ),
        );
        // A faint disc where the blades are a blur, and three blades at
        // this instant.
        let broken = pose.broken[index];
        if pose.armed && !broken {
            push(
                scene,
                cylinder(
                    at(x, ROTOR_UP_M, z),
                    upright,
                    ROTOR_RADIUS_M,
                    0.002,
                    Finish {
                        color: [0.14, 0.14, 0.16, 1.0],
                        roughness: 0.6,
                        metallic: 0.0,
                        emissive: [0.01, 0.01, 0.012],
                    },
                ),
            );
        }
        // A broken prop keeps one blade.
        for blade in 0..if broken { 1 } else { 3 } {
            let angle = direction * turned + f64::from(blade) * std::f64::consts::TAU / 3.0;
            let yaw = Quat::from_rotation_y(angle);
            push(
                scene,
                cuboid(
                    at(x, 0.04, z) + rotation * (yaw * Vec3::new(0.045, 0.0, 0.0)),
                    rotation * yaw,
                    Vec3::new(0.045, 0.002, 0.009),
                    matte([0.9, 0.9, 0.92, 1.0]),
                ),
            );
        }
        // LED strips along the arm, under it and on top.
        let along = rotation * Quat::from_rotation_y(-(z / x).atan());
        for y in [-0.009, 0.009] {
            push(
                scene,
                cuboid(
                    at(x * 0.55, y, z * 0.55),
                    along,
                    Vec3::new(0.06, 0.003, 0.007),
                    glow(light),
                ),
            );
        }
    }
}
