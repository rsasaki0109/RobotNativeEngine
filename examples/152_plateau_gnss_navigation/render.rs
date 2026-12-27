//! 3D render of a run through the PLATEAU city with RNE's wgpu renderer:
//! the LOD2 buildings (glass towers and concrete), the terrain, the street
//! furniture, the robot with its trail coloured by localization source, the
//! ray-traced satellite signals (line of sight green, NLOS red through their
//! reflection points, diffraction purple), the LiDAR beams and returns
//! (cyan), and pedestrians and rain when the run has them, from a chase
//! camera. PNG frames plus `frames.json` (for `encode.py`'s HUD) go to the
//! output directory.

use crate::figures::{Batch, Figures};
use crate::gnss::SolutionLabel;
use crate::nav::{FrameRecord, RunReport, LIDAR_HEIGHT_M};
use crate::plateau::PlateauCity;
use crate::streets::{Streets, ASPHALT_TILE_M, ROAD_LIFT_M};
use rne_gnss::{trace_satellite, GnssScene, PathKind, SignalPath, SurfaceMaterial};
use rne_math::{Quat, Vec3};
use rne_nav::Pose2d;
use rne_render::{
    Camera, EnvironmentLighting, EnvironmentMap, PbrMaterial, RenderBackend, RenderScene,
    RenderSceneItem, TriangleMesh,
};
use rne_render_wgpu::{CameraOrbit, TaaSettings, WgpuRenderBackend};
use rne_slam::LocalizationSource;
use std::f64::consts::{PI, TAU};
use std::path::Path;
use std::sync::Arc;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// The pictures' size without `--render-size`.
const DEFAULT_SIZE: (u32, u32) = (960, 540);
/// Satellite rays are drawn this far toward the sky, meters.
const SKY_REACH_M: f64 = 160.0;

/// ENU (east, north, up) to the renderer's Y-up frame (x east, y up, z south).
pub(crate) fn p(e: f64, n: f64, u: f64) -> Vec3 {
    Vec3::new(e, u, -n)
}

fn pv(v: Vec3) -> Vec3 {
    p(v.x, v.y, v.z)
}

#[derive(Default)]
pub(crate) struct SolidMesh {
    pub(crate) positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    texcoords: Vec<[f32; 2]>,
    indices: Vec<u32>,
}

impl SolidMesh {
    fn triangle(&mut self, corners: [Vec3; 3], normal: Vec3) {
        let base = self.positions.len() as u32;
        self.positions
            .extend(corners.map(|c| c.as_vec3().to_array()));
        self.normals.extend([normal.as_vec3().to_array(); 3]);
        self.texcoords.extend([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]);
        self.indices.extend([base, base + 1, base + 2]);
    }

    /// A triangle with texture coordinates.
    pub(crate) fn textured(&mut self, corners: [Vec3; 3], normal: Vec3, uv: [[f32; 2]; 3]) {
        self.triangle(corners, normal);
        let n = self.texcoords.len();
        self.texcoords[n - 3..].copy_from_slice(&uv);
    }

    pub(crate) fn face(&mut self, points: [Vec3; 4], normal: Vec3) {
        self.triangle([points[0], points[1], points[2]], normal);
        self.triangle([points[0], points[2], points[3]], normal);
    }

    /// An oriented box in renderer coordinates.
    fn box_at(&mut self, center: Vec3, half: Vec3, rotation: Quat) {
        let corner = |x: f64, y: f64, z: f64| {
            center + rotation * Vec3::new(x * half.x, y * half.y, z * half.z)
        };
        let (a, b, c, d) = (
            corner(-1., -1., -1.),
            corner(1., -1., -1.),
            corner(1., 1., -1.),
            corner(-1., 1., -1.),
        );
        let (e, f, g, h) = (
            corner(-1., -1., 1.),
            corner(1., -1., 1.),
            corner(1., 1., 1.),
            corner(-1., 1., 1.),
        );
        for (points, normal) in [
            ([a, d, c, b], -Vec3::Z),
            ([e, f, g, h], Vec3::Z),
            ([b, c, g, f], Vec3::X),
            ([e, h, d, a], -Vec3::X),
            ([d, h, g, c], Vec3::Y),
            ([a, b, f, e], -Vec3::Y),
        ] {
            self.face(points, rotation * normal);
        }
    }

    /// A beam of square cross-section between two renderer points.
    fn beam(&mut self, a: Vec3, b: Vec3, width: f64) {
        let delta = b - a;
        let length = delta.length();
        if length < 1.0e-6 {
            return;
        }
        let rotation = Quat::from_rotation_arc(Vec3::X, delta / length);
        self.box_at(
            (a + b) * 0.5,
            Vec3::new(length * 0.5, width * 0.5, width * 0.5),
            rotation,
        );
    }

    pub(crate) fn item(
        self,
        color: [f32; 4],
        roughness: f32,
        metallic: f32,
        emissive: [f32; 3],
    ) -> RenderSceneItem {
        let mut item = RenderScene::item_from_dynamic_mesh(
            TriangleMesh {
                positions: self.positions,
                normals: self.normals,
                texcoords: self.texcoords,
                indices: self.indices,
                skinning: None,
            },
            [1.0; 4],
        );
        item.material = PbrMaterial::new(color, roughness, metallic, emissive);
        item
    }
}

pub(crate) fn linear(rgb: [u8; 3]) -> [f32; 4] {
    let c = rgb.map(|v| {
        let s = f32::from(v) / 255.0;
        if s <= 0.04045 {
            s / 12.92
        } else {
            ((s + 0.055) / 1.055).powf(2.4)
        }
    });
    [c[0], c[1], c[2], 1.0]
}

fn push(
    scene: &mut RenderScene,
    mesh: SolidMesh,
    color: [f32; 4],
    roughness: f32,
    metallic: f32,
    emissive: [f32; 3],
) {
    if !mesh.positions.is_empty() {
        scene
            .items
            .push(mesh.item(color, roughness, metallic, emissive));
    }
}

/// A clear-day sky.
fn environment() -> EnvironmentLighting {
    let (width, height) = (64, 32);
    let mut rgba = Vec::new();
    for row in 0..height {
        let y = row as f32 / (height - 1) as f32;
        for _ in 0..width {
            let (r, g, b) = if y < 0.5 {
                let up = 1.0 - y * 2.0;
                (0.58 - 0.35 * up, 0.70 - 0.30 * up, 0.93 - 0.12 * up)
            } else {
                (0.34, 0.32, 0.29)
            };
            rgba.extend([r, g, b, 1.0]);
        }
    }
    EnvironmentLighting {
        map: Some(Arc::new(
            EnvironmentMap::from_rgba32f(width, height, rgba).expect("environment"),
        )),
        intensity: 0.9,
        diffuse_strength: 1.1,
        specular_strength: 0.3,
        rotation_rad: 0.0,
    }
}

/// Buildings, furniture, terrain and the planned route.
fn static_city(city: &PlateauCity, route: &[(f64, f64)]) -> (RenderScene, Streets) {
    let mut scene = RenderScene::new();
    let (mut glass, mut concrete, mut roofs) = (
        SolidMesh::default(),
        SolidMesh::default(),
        SolidMesh::default(),
    );
    for tri in city.mesh.triangles() {
        if city
            .buildings
            .get(tri.object as usize)
            .is_some_and(|b| b.textured)
        {
            continue; // drawn with its photos below
        }
        let mesh = if tri.material == SurfaceMaterial::ABSORBER {
            continue; // ground, closure surfaces, and furniture (`props.rs`)
        } else if tri.normal.z > 0.7 {
            &mut roofs
        } else if tri.material == SurfaceMaterial::GLASS {
            &mut glass
        } else {
            &mut concrete
        };
        crate::streets::wall(mesh, tri.vertices, tri.normal);
    }
    let windows = crate::streets::windows();
    for (mesh, colour, roughness, metallic) in [
        (glass, linear([120, 150, 175]), 0.18, 0.55),
        (concrete, linear([225, 218, 206]), 0.85, 0.0),
    ] {
        if !mesh.positions.is_empty() {
            let mut item = mesh.item(colour, roughness, metallic, [0.0; 3]);
            item.base_color_texture = Some(windows.clone());
            scene.items.push(item);
        }
    }
    push(
        &mut scene,
        roofs,
        linear([150, 148, 145]),
        0.9,
        0.0,
        [0.0; 3],
    );
    scene.items.extend(facade_items(city));
    if let Some(scenery) = &city.scenery {
        scene
            .items
            .extend(crate::streets::scenery_items(&scenery.solids));
    }
    scene.items.extend(crate::props::prop_items(city, route));

    // The streets and the ground around the route.
    let (mut x0, mut y0, mut x1, mut y1) = (
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    );
    for &(x, y) in route {
        x0 = x0.min(x);
        y0 = y0.min(y);
        x1 = x1.max(x);
        y1 = y1.max(y);
    }
    let margin = 220.0;
    let streets = Streets::new(city, [x0 - margin, y0 - margin, x1 + margin, y1 + margin]);
    let mut roads = SolidMesh::default();
    for corners in city.roads.iter() {
        drape(city, *corners, &mut roads);
    }
    scene
        .items
        .extend(crate::streets::street_items(city, &streets, roads));
    if let Some(scenery) = &city.scenery {
        scene
            .items
            .extend(crate::streets::cover_items(city, scenery));
    }

    // The planned route as a faint line on the ground.
    let mut line = SolidMesh::default();
    for pair in route.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        line.beam(
            p(
                a.0,
                a.1,
                city.ground_m(a.0, a.1) + streets.surface_m(a.0, a.1) + 0.03,
            ),
            p(
                b.0,
                b.1,
                city.ground_m(b.0, b.1) + streets.surface_m(b.0, b.1) + 0.03,
            ),
            if cinematic() { 0.1 } else { 0.25 },
        );
    }
    push(
        &mut scene,
        line,
        linear([235, 235, 225]),
        0.7,
        0.0,
        [0.25, 0.25, 0.22],
    );
    (scene, streets)
}

/// Draws a flat ENU road triangle on the terrain, split until its edges are
/// at most 4 m so it follows the slopes, textured as asphalt.
fn drape(city: &PlateauCity, corners: [Vec3; 3], mesh: &mut SolidMesh) {
    let [a, b, c] = corners;
    let longest = (a - b).length().max((b - c).length()).max((c - a).length());
    if longest > 4.0 {
        let (ab, bc, ca) = ((a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5);
        for part in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
            drape(city, part, mesh);
        }
        return;
    }
    let lifted = corners.map(|v| p(v.x, v.y, city.ground_m(v.x, v.y) + ROAD_LIFT_M));
    crate::streets::flat(mesh, lifted, ASPHALT_TILE_M);
}

/// Atlas size, pixels (within every GPU's texture limit).
const ATLAS_PX: u32 = 4096;
/// Between the pictures of a previewed walk, meters.
const PREVIEW_STEP_M: f64 = 20.0;
/// A photo whose grey levels spread less than this (RMS, of 255) is blank.
const BLANK_TONE_SPREAD: f64 = 7.0;
/// Most atlases to use: 64 MB each.
const MAX_ATLASES: u32 = 20;
/// Edge pixels repeated around each photo, so filtering does not bleed.
const ATLAS_PAD_PX: u32 = 2;

/// Where a photo's `[u, v]` lies in its atlas, the photo in cell `slot` of
/// cells `cell` pixels wide. CityGML's v runs up from the image's lower
/// edge, and so does the renderer's over the whole atlas.
fn atlas_uv(slot: u32, cell: u32, [u, v]: [f32; 2]) -> [f32; 2] {
    let per_row = ATLAS_PX / cell;
    let (cx, cy) = ((slot % per_row) * cell, (slot / per_row) * cell);
    let (size, inner) = (ATLAS_PX as f32, (cell - 2 * ATLAS_PAD_PX) as f32);
    let x = (cx + ATLAS_PAD_PX) as f32 + u.clamp(0.0, 1.0) * inner;
    let row = (cy + ATLAS_PAD_PX) as f32 + (1.0 - v.clamp(0.0, 1.0)) * inner;
    [x / size, 1.0 - row / size]
}

/// Whether a photo is one even tone.
fn is_blank(photo: &image::GrayImage) -> bool {
    let n = photo.as_raw().len().max(1) as f64;
    let mean = photo.as_raw().iter().map(|v| f64::from(*v)).sum::<f64>() / n;
    let square = photo
        .as_raw()
        .iter()
        .map(|v| (f64::from(*v) - mean).powi(2))
        .sum::<f64>();
    (square / n).sqrt() < BLANK_TONE_SPREAD
}

/// The photo-textured buildings: their photos packed into atlases (one
/// draw item each) and their untextured surfaces in plain concrete.
fn facade_items(city: &PlateauCity) -> Vec<RenderSceneItem> {
    let facades = &city.facades;
    if facades.images.is_empty() {
        return Vec::new();
    }
    // Cells as large as the photo count allows.
    let total = facades.images.len() as u32;
    let mut cell = 512;
    while cell > 32 && total.div_ceil((ATLAS_PX / cell).pow(2)) > MAX_ATLASES {
        cell /= 2;
    }
    let per_row = ATLAS_PX / cell;
    let per_atlas = per_row * per_row;
    let inner = cell - 2 * ATLAS_PAD_PX;
    let atlases = total.div_ceil(per_atlas) as usize;
    let mut pixels = vec![vec![0_u8; (ATLAS_PX * ATLAS_PX * 4) as usize]; atlases];
    let mut missing = 0;
    // Photos with nothing on them: walls the survey flight did not see.
    let mut blank = vec![false; facades.images.len()];
    for (k, path) in facades.images.iter().enumerate() {
        let index = k;
        let k = k as u32;
        let (atlas, slot) = ((k / per_atlas) as usize, k % per_atlas);
        let (cx, cy) = ((slot % per_row) * cell, (slot / per_row) * cell);
        let Ok(photo) = image::open(path) else {
            missing += 1;
            continue;
        };
        blank[index] = is_blank(&photo.to_luma8());
        let photo = image::imageops::resize(
            &photo.to_rgba8(),
            inner,
            inner,
            image::imageops::FilterType::Triangle,
        );
        for y in 0..cell {
            for x in 0..cell {
                let sx = x.saturating_sub(ATLAS_PAD_PX).min(inner - 1);
                let sy = y.saturating_sub(ATLAS_PAD_PX).min(inner - 1);
                let o = (((cy + y) * ATLAS_PX + cx + x) * 4) as usize;
                pixels[atlas][o..o + 4].copy_from_slice(&photo.get_pixel(sx, sy).0);
            }
        }
    }
    if missing > 0 {
        println!("  {missing} facade photos could not be read");
    }
    let mut meshes: Vec<SolidMesh> = (0..atlases).map(|_| SolidMesh::default()).collect();
    let mut plain = SolidMesh::default();
    for facade in &facades.triangles {
        let corners = facade.vertices.map(pv);
        let normal = (corners[1] - corners[0])
            .cross(corners[2] - corners[0])
            .normalize_or_zero();
        match facade.texture {
            Some((image, uv)) if !blank[image as usize] => {
                let (atlas, slot) = ((image / per_atlas) as usize, image % per_atlas);
                let uv = uv.map(|uv| atlas_uv(slot, cell, uv));
                meshes[atlas].textured(corners, normal, uv);
            }
            _ => crate::streets::wall(
                &mut plain,
                facade.vertices,
                Vec3::new(normal.x, -normal.z, normal.y),
            ),
        }
    }
    let mut items = Vec::new();
    for (mesh, rgba) in meshes.into_iter().zip(pixels) {
        if mesh.positions.is_empty() {
            continue;
        }
        // Aerial photos are dark beside the renderer's untextured greys.
        let mut item = mesh.item([1.25, 1.25, 1.25, 1.0], 0.8, 0.0, [0.0; 3]);
        item.base_color_texture = Some(Arc::new(rne_render::ImageFrame::from_rgba8(
            ATLAS_PX, ATLAS_PX, rgba,
        )));
        items.push(item);
    }
    if !plain.positions.is_empty() {
        let mut item = plain.item(linear([205, 201, 193]), 0.85, 0.0, [0.0; 3]);
        item.base_color_texture = Some(crate::streets::windows());
        items.push(item);
    }
    println!(
        "  {} facade photos in {atlases} atlases ({cell} px each), {} textured triangles",
        facades.images.len(),
        facades.triangles.len()
    );
    items
}

/// The robot, its trail, the satellite signals and the LiDAR returns.
fn frame_items(
    scene: &mut RenderScene,
    gnss_scene: &GnssScene,
    city: &PlateauCity,
    streets: &Streets,
    run: &RunReport,
    frame: &FrameRecord,
    (figures, eye): (&mut Figures, Vec3),
) {
    let (x, y, yaw) = (frame.truth.x_m, frame.truth.y_m, frame.truth.yaw_rad);
    let z = frame.ground_m + streets.surface_m(x, y);
    let mut batch = Batch::default();
    figures.push_rover(&mut batch, p(x, y, z), yaw);
    let thin = if cinematic() { 0.4 } else { 1.0 };

    // Trail coloured by localization source.
    let mut trails = [
        SolidMesh::default(),
        SolidMesh::default(),
        SolidMesh::default(),
    ];
    // The track is sampled every 0.5 s; this frame's tick is in it.
    let upto = ((frame.t / 0.5).round() as usize + 1).min(run.track.len());
    for pair in run.track[..upto].windows(2) {
        let (a, b) = (pair[0].0, pair[1].0);
        let k = match pair[1].2 {
            LocalizationSource::Gnss => 0,
            LocalizationSource::Lidar => 1,
            LocalizationSource::DeadReckoning => 2,
        };
        trails[k].beam(
            p(
                a.x_m,
                a.y_m,
                city.ground_m(a.x_m, a.y_m) + streets.surface_m(a.x_m, a.y_m) + 0.07,
            ),
            p(
                b.x_m,
                b.y_m,
                city.ground_m(b.x_m, b.y_m) + streets.surface_m(b.x_m, b.y_m) + 0.07,
            ),
            0.35 * thin,
        );
    }
    let [gnss_trail, lidar_trail, dr_trail] = trails;
    push(
        scene,
        gnss_trail,
        linear([50, 120, 255]),
        0.5,
        0.0,
        [0.1, 0.25, 0.6],
    );
    push(
        scene,
        lidar_trail,
        linear([230, 50, 230]),
        0.5,
        0.0,
        [0.5, 0.1, 0.5],
    );
    push(
        scene,
        dr_trail,
        linear([255, 140, 0]),
        0.5,
        0.0,
        [0.6, 0.3, 0.0],
    );

    push_ghost(scene, city, streets, run, frame);
    push_signals(scene, gnss_scene, frame);
    if frame.scan3d.is_empty() {
        push_lidar(scene, city, frame);
    } else {
        push_lidar3d(scene, frame);
    }
    figures.walk(&frame.movers.people);
    let mut shade = SolidMesh::default();
    for (i, &(px, py)) in frame.movers.people.iter().enumerate() {
        let feet = p(px, py, city.ground_m(px, py) + streets.surface_m(px, py));
        if (feet.x - eye.x).hypot(feet.z - eye.z) < 1.5 {
            continue; // walking through the camera
        }
        figures.push_person(&mut batch, i, feet, eye, frame.rain);
        spot(&mut shade, feet, 0.0, (0.3, 0.24));
    }
    for v in &frame.movers.vehicles {
        if cinematic() && blocks_view(v, (eye.x, -eye.z), (x, y)) {
            continue;
        }
        figures.push_vehicle(&mut batch, v);
        let under = p(v.center.0, v.center.1, v.ground_m);
        spot(&mut shade, under, v.yaw_rad, (v.half.0, v.half.1));
    }
    batch.finish(scene);
    spot(&mut shade, p(x, y, z), yaw, (0.5, 0.32));
    push(scene, shade, linear([34, 35, 38]), 0.95, 0.0, [0.0; 3]);
    push_rain(scene, frame);
}

/// The tracked satellite signals at the rear antenna.
fn push_signals(scene: &mut RenderScene, gnss_scene: &GnssScene, frame: &FrameRecord) {
    let (mut los, mut nlos, mut diffracted) = (
        SolidMesh::default(),
        SolidMesh::default(),
        SolidMesh::default(),
    );
    if let Some(epoch) = &frame.epoch {
        let antenna = epoch.antenna_enu_m;
        let trace = crate::nav::receiver_config().trace;
        let only_bent = cinematic();
        for o in &epoch.observations {
            let Some(primary) = o.primary() else { continue };
            if !primary.path.is_tracked() {
                continue;
            }
            let direct = matches!(
                primary.path,
                SignalPath::LineOfSight | SignalPath::LineOfSightMultipath
            );
            if only_bent && direct {
                continue;
            }
            let (sin_az, cos_az) = o.azimuth_rad.sin_cos();
            let (sin_el, cos_el) = o.elevation_rad.sin_cos();
            let u = Vec3::new(sin_az * cos_el, cos_az * cos_el, sin_el);
            let mut points = vec![antenna];
            let mesh = match primary.path {
                SignalPath::LineOfSight | SignalPath::LineOfSightMultipath => &mut los,
                SignalPath::Diffracted => &mut diffracted,
                _ => &mut nlos,
            };
            if !matches!(
                primary.path,
                SignalPath::LineOfSight | SignalPath::LineOfSightMultipath
            ) {
                let propagation = trace_satellite(gnss_scene, antenna, u, &trace);
                if let Some(path) = propagation
                    .paths
                    .iter()
                    .filter(|p| p.kind != PathKind::Direct)
                    .min_by(|a, b| {
                        (a.excess_delay_m - primary.excess_path_m)
                            .abs()
                            .total_cmp(&(b.excess_delay_m - primary.excess_path_m).abs())
                    })
                {
                    points.extend(path.points_m.iter().copied());
                }
            }
            let last = *points.last().expect("antenna");
            points.push(last + u * SKY_REACH_M);
            for pair in points.windows(2) {
                mesh.beam(
                    pv(pair[0]),
                    pv(pair[1]),
                    if only_bent { 0.06 } else { 0.18 },
                );
            }
        }
    }
    push(
        scene,
        los,
        linear([60, 230, 120]),
        0.4,
        0.0,
        [0.15, 0.9, 0.35],
    );
    push(
        scene,
        nlos,
        linear([255, 60, 50]),
        0.4,
        0.0,
        [1.0, 0.15, 0.1],
    );
    push(
        scene,
        diffracted,
        linear([170, 90, 255]),
        0.4,
        0.0,
        [0.55, 0.25, 1.0],
    );
}

/// The LiDAR scan: a beam from the sensor to every fourth return, and the
/// returns themselves.
fn push_lidar(scene: &mut RenderScene, city: &PlateauCity, frame: &FrameRecord) {
    let (mut beams, mut hits) = (SolidMesh::default(), SolidMesh::default());
    let (x, y) = (frame.truth.x_m, frame.truth.y_m);
    let sensor = p(x, y, frame.ground_m + LIDAR_HEIGHT_M);
    for (i, &(px, py)) in frame.scan.iter().enumerate() {
        let hit = p(px, py, city.ground_m(px, py) + LIDAR_HEIGHT_M);
        if i % 4 == 0 {
            beams.beam(sensor, hit, 0.03);
        }
        hits.box_at(hit, Vec3::splat(0.1), Quat::IDENTITY);
    }
    push(
        scene,
        beams,
        linear([40, 200, 230]),
        0.4,
        0.0,
        [0.05, 0.35, 0.45],
    );
    push(
        scene,
        hits,
        linear([60, 240, 255]),
        0.4,
        0.0,
        [0.2, 0.9, 1.0],
    );
}

/// A 3D LiDAR scan: every other return as a small cube, coloured from cyan
/// near the ground to white up the facades.
fn push_lidar3d(scene: &mut RenderScene, frame: &FrameRecord) {
    let mut bands: [SolidMesh; 3] = Default::default();
    let half = if cinematic() { 0.032 } else { 0.07 };
    for (i, point) in frame.scan3d.iter().enumerate() {
        if i % 2 != 0 {
            continue;
        }
        let height = point.z - frame.ground_m;
        let band = if height < 1.5 {
            0
        } else if height < 6.0 {
            1
        } else {
            2
        };
        bands[band].box_at(pv(*point), Vec3::splat(half), Quat::IDENTITY);
    }
    for (mesh, (colour, glow)) in bands.into_iter().zip([
        ([40, 230, 255], [0.15, 0.8, 1.0]),
        ([120, 240, 255], [0.4, 0.85, 1.0]),
        ([220, 250, 255], [0.75, 0.9, 1.0]),
    ]) {
        push(scene, mesh, linear(colour), 0.4, 0.0, glow);
    }
}

/// The localizer without GNSS (`--ghost`): a red robot where it thinks the
/// robot is, under a tall red pole so it reads from the chase camera, its
/// track so far in red, and a red line to the robot.
fn push_ghost(
    scene: &mut RenderScene,
    city: &PlateauCity,
    streets: &Streets,
    run: &RunReport,
    frame: &FrameRecord,
) {
    let Some(ghost) = frame.ghost else { return };
    let at = |q: Pose2d, lift: f64| {
        p(
            q.x_m,
            q.y_m,
            city.ground_m(q.x_m, q.y_m) + streets.surface_m(q.x_m, q.y_m) + lift,
        )
    };
    let mut body = SolidMesh::default();
    body.box_at(
        at(ghost, 0.3),
        Vec3::new(0.45, 0.25, 0.3),
        Quat::from_rotation_y(ghost.yaw_rad),
    );
    body.beam(at(ghost, 0.6), at(ghost, 3.0), 0.12);
    body.box_at(at(ghost, 3.2), Vec3::new(0.3, 0.3, 0.3), Quat::IDENTITY);
    let mut trail = SolidMesh::default();
    let poses: Vec<Pose2d> = run
        .frames
        .iter()
        .take_while(|f| f.t <= frame.t + 1.0e-9)
        .filter_map(|f| f.ghost)
        .collect();
    for pair in poses.windows(2) {
        trail.beam(at(pair[0], 0.1), at(pair[1], 0.1), 0.25);
    }
    let mut gap = SolidMesh::default();
    gap.beam(at(frame.truth, 0.8), at(ghost, 0.8), 0.08);
    push(
        scene,
        body,
        linear([235, 30, 30]),
        0.4,
        0.0,
        [0.8, 0.05, 0.05],
    );
    push(
        scene,
        trail,
        linear([200, 40, 40]),
        0.5,
        0.0,
        [0.45, 0.05, 0.05],
    );
    push(
        scene,
        gap,
        linear([255, 60, 40]),
        0.5,
        0.0,
        [0.7, 0.1, 0.05],
    );
}

/// Whether a vehicle comes within a meter of the line on the ground from the
/// camera to the robot: the low camera rides in the traffic, and would show
/// nothing but its side, or its inside.
fn blocks_view(v: &crate::traffic::VehicleBox, eye: (f64, f64), robot: (f64, f64)) -> bool {
    const MARGIN_M: f64 = 1.0;
    let (sin, cos) = v.yaw_rad.sin_cos();
    (0..=24).any(|k| {
        let t = f64::from(k) / 24.0;
        let dx = eye.0 + (robot.0 - eye.0) * t - v.center.0;
        let dy = eye.1 + (robot.1 - eye.1) * t - v.center.1;
        (dx * cos + dy * sin).abs() < v.half.0 + MARGIN_M
            && (dy * cos - dx * sin).abs() < v.half.1 + MARGIN_M
    })
}

/// A dark ellipse on the ground under something: the city's shadow map is
/// too coarse to ground people and cars.
fn spot(mesh: &mut SolidMesh, at: Vec3, yaw_rad: f64, (a, b): (f64, f64)) {
    let turn = Quat::from_rotation_y(yaw_rad);
    let rim = |k: i32| {
        let (s, c) = (TAU * f64::from(k) / 20.0).sin_cos();
        // A squarer outline than an ellipse's.
        let round = |v: f64| v.signum() * v.abs().powf(0.6);
        at + turn * Vec3::new(a * round(c), 0.012, b * round(s))
    };
    let centre = at + Vec3::Y * 0.012;
    for k in 0..20 {
        mesh.triangle([centre, rim(k + 1), rim(k)], Vec3::Y);
    }
}

/// Rain streaks around the robot, different every frame (deterministic).
fn push_rain(scene: &mut RenderScene, frame: &FrameRecord) {
    if !frame.rain {
        return;
    }
    let mut streaks = SolidMesh::default();
    let mut state = (frame.t * 1000.0) as u64 ^ 0x9E37_79B9_7F4A_7C15;
    let mut next = || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (state >> 11) as f64 / (1_u64 << 53) as f64
    };
    for _ in 0..900 {
        let (dx, dy) = (next() * 50.0 - 25.0, next() * 50.0 - 25.0);
        let z = frame.ground_m + next() * 14.0;
        let (ex, ey) = (frame.truth.x_m + dx, frame.truth.y_m + dy);
        streaks.beam(p(ex, ey, z), p(ex + 0.04, ey, z + 0.55), 0.012);
    }
    push(
        scene,
        streaks,
        linear([200, 210, 225]),
        0.2,
        0.0,
        [0.25, 0.27, 0.3],
    );
}

/// A chase camera that follows behind the robot, smoothed.
struct Chase {
    yaw: f64,
    focus: Vec3,
    initialized: bool,
    /// `--render-cinematic`: low and close behind the robot.
    cinematic: bool,
}

/// `--render-cinematic`: a low camera close behind the robot, and only the
/// reflected and diffracted signals (the scenery shows; the line-of-sight
/// rays would hide it).
fn cinematic() -> bool {
    crate::flags::args().any(|a| a == "--render-cinematic")
}

impl Chase {
    fn update(&mut self, frame: &FrameRecord) -> CameraOrbit {
        let heading = frame.truth.yaw_rad;
        let yaw = (-heading.cos()).atan2(heading.sin());
        let (lift, pitch, distance) = chase_view(self.cinematic, look_up());
        let focus = p(frame.truth.x_m, frame.truth.y_m, frame.ground_m + lift);
        if self.initialized {
            let mut delta = yaw - self.yaw;
            while delta > PI {
                delta -= TAU;
            }
            while delta < -PI {
                delta += TAU;
            }
            self.yaw += 0.25 * delta;
            self.focus += (focus - self.focus) * 0.7;
        } else {
            *self = Self {
                yaw,
                focus,
                initialized: true,
                cinematic: self.cinematic,
            };
        }
        CameraOrbit {
            yaw_rad: self.yaw,
            pitch_rad: pitch,
            distance_m: distance,
            focus: self.focus,
        }
    }
}

/// `--render-look-up`: the cinematic camera aims nearly level, for towers.
fn look_up() -> bool {
    crate::flags::args().any(|a| a == "--render-look-up")
}

/// How far above the robot the chase camera aims (m), its pitch from the
/// vertical (rad) and its distance (m).
fn chase_view(cinematic: bool, look_up: bool) -> (f64, f64, f64) {
    match (cinematic, look_up) {
        // About 4 m up and 10 m behind, the horizon in view.
        (true, false) => (1.2, 1.3, 10.5),
        // The same height, the robot in the lower third.
        (true, true) => (3.2, 1.5, 10.5),
        (false, _) => (3.0, 0.95, 42.0),
    }
}

/// `--render-size WxH`: the pictures' size in pixels, 960x540 without it.
fn picture_size() -> Result<(u32, u32)> {
    match crate::flags::args()
        .skip_while(|a| a != "--render-size")
        .nth(1)
    {
        Some(text) => parse_size(&text)
            .ok_or_else(|| format!("--render-size takes WxH, such as 1280x720, not {text}").into()),
        None => Ok(DEFAULT_SIZE),
    }
}

fn parse_size(text: &str) -> Option<(u32, u32)> {
    let (w, h) = text.split_once('x')?;
    let size = (w.parse().ok()?, h.parse().ok()?);
    (size.0 > 0 && size.1 > 0).then_some(size)
}

fn write_png(path: &Path, width: u32, height: u32, rgba: &[u8]) -> Result<()> {
    let file = std::fs::File::create(path)?;
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), width, height);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.write_header()?.write_image_data(rgba)?;
    Ok(())
}

/// What the HUD's top-down map needs when there is a ghost: the route and
/// the road triangles around it and around the ghost's track, rounded to
/// decimetres.
fn minimap(city: &PlateauCity, route: &[(f64, f64)], run: &RunReport) -> serde_json::Value {
    let ghosts: Vec<(f64, f64)> = run
        .frames
        .iter()
        .filter_map(|f| f.ghost.map(|g| (g.x_m, g.y_m)))
        .collect();
    if ghosts.is_empty() {
        return serde_json::Value::Null;
    }
    let (mut lo, mut hi) = (
        (f64::INFINITY, f64::INFINITY),
        (f64::NEG_INFINITY, f64::NEG_INFINITY),
    );
    for &(x, y) in route.iter().chain(&ghosts) {
        lo = (lo.0.min(x), lo.1.min(y));
        hi = (hi.0.max(x), hi.1.max(y));
    }
    let margin = 30.0;
    let inside = |v: &Vec3| {
        v.x > lo.0 - margin && v.x < hi.0 + margin && v.y > lo.1 - margin && v.y < hi.1 + margin
    };
    let dm = |v: f64| (v * 10.0).round() / 10.0;
    let roads: Vec<[f64; 6]> = city
        .roads
        .iter()
        .filter(|t| t.iter().any(inside))
        .map(|[a, b, c]| [dm(a.x), dm(a.y), dm(b.x), dm(b.y), dm(c.x), dm(c.y)])
        .collect();
    serde_json::json!({
        "bounds": [lo.0 - margin, lo.1 - margin, hi.0 + margin, hi.1 + margin],
        "route": route.iter().map(|&(x, y)| [dm(x), dm(y)]).collect::<Vec<_>>(),
        "roads": roads,
    })
}

/// Renders the city alone at eight points along the route, alternately from
/// the chase camera's distance and from 140 m (`--render-preview`), without
/// running the robot.
pub(crate) fn preview(dir: &Path, city: &PlateauCity, route: &[(f64, f64)]) -> Result<()> {
    let (width, height) = picture_size()?;
    std::fs::create_dir_all(dir)?;
    let mut backend = WgpuRenderBackend::new()?;
    backend.set_environment(environment());
    let (scene, _) = static_city(city, route);
    let mut camera = Camera::new(width, height, 0.9);
    camera.far_m = if city.scenery.is_some() {
        1500.0
    } else {
        900.0
    };
    if cinematic() {
        return preview_walk(dir, city, route, &mut backend, &camera, &scene);
    }
    for k in 0..8 {
        let i = (k * (route.len() - 2)) / 7;
        let (a, b) = (route[i], route[i + 1]);
        let heading = (b.1 - a.1).atan2(b.0 - a.0);
        let orbit = CameraOrbit {
            yaw_rad: (-heading.cos()).atan2(heading.sin()),
            pitch_rad: if k % 2 == 0 { 0.95 } else { 0.55 },
            distance_m: if k % 2 == 0 { 42.0 } else { 140.0 },
            focus: p(a.0, a.1, city.ground_m(a.0, a.1) + 3.0),
        };
        let image = backend.render_scene_camera(
            &camera,
            &orbit.camera_transform(),
            &scene,
            [0.58, 0.70, 0.93, 1.0],
        )?;
        write_png(
            &dir.join(format!("preview_{k}.png")),
            width,
            height,
            &image.color.rgba8,
        )?;
    }
    let mut camera = Camera::new(width, height, 0.7);
    camera.far_m = 200.0;
    for (k, (yaw_rad, pitch_rad, distance_m, focus)) in [
        (0.7, 1.35, 10.0, Vec3::new(1.0, 1.0, -2.0)),
        (0.5, 1.4, 5.0, Vec3::new(0.6, 0.8, 0.0)),
        (-0.7, 1.2, 14.0, Vec3::new(0.0, 0.8, -3.0)),
    ]
    .into_iter()
    .enumerate()
    {
        let view = CameraOrbit {
            yaw_rad,
            pitch_rad,
            distance_m,
            focus,
        }
        .camera_transform();
        let eye = view.translation;
        let scene = lineup(eye)?;
        let image = backend.render_scene_camera(&camera, &view, &scene, [0.58, 0.70, 0.93, 1.0])?;
        let path = dir.join(format!("figures_{k}.png"));
        write_png(&path, width, height, &image.color.rgba8)?;
    }
    println!(
        "  wrote 8 previews and 3 of the figures to {}",
        dir.display()
    );
    Ok(())
}

/// `--render-preview` with `--render-cinematic`: the city from the robot's
/// low camera every [`PREVIEW_STEP_M`] along the route, to choose a scene.
fn preview_walk(
    dir: &Path,
    city: &PlateauCity,
    route: &[(f64, f64)],
    backend: &mut WgpuRenderBackend,
    camera: &Camera,
    scene: &RenderScene,
) -> Result<()> {
    let (lift, pitch_rad, distance_m) = chase_view(true, look_up());
    let (mut walked, mut next) = (0.0, 0.0);
    for pair in route.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if walked >= next {
            next += PREVIEW_STEP_M;
            let heading = (b.1 - a.1).atan2(b.0 - a.0);
            let view = CameraOrbit {
                yaw_rad: (-heading.cos()).atan2(heading.sin()),
                pitch_rad,
                distance_m,
                focus: p(a.0, a.1, city.ground_m(a.0, a.1) + lift),
            }
            .camera_transform();
            let image =
                backend.render_scene_camera(camera, &view, scene, [0.58, 0.70, 0.93, 1.0])?;
            let path = dir.join(format!("walk_{walked:04.0}m.png"));
            write_png(&path, camera.width, camera.height, &image.color.rgba8)?;
        }
        walked += (b.0 - a.0).hypot(b.1 - a.1);
    }
    println!("  wrote the walk's previews to {}", dir.display());
    Ok(())
}

/// The robot, a row of people and the vehicles on a bare floor.
fn lineup(eye: Vec3) -> Result<RenderScene> {
    let mut scene = RenderScene::new();
    let mut floor = SolidMesh::default();
    floor.box_at(
        Vec3::new(0.0, -0.05, 0.0),
        Vec3::new(40.0, 0.05, 40.0),
        Quat::IDENTITY,
    );
    push(
        &mut scene,
        floor,
        linear([110, 112, 116]),
        0.9,
        0.0,
        [0.0; 3],
    );
    let mut figures = Figures::new()?;
    let mut batch = Batch::default();
    figures.push_rover(&mut batch, Vec3::new(1.2, 0.0, 1.6), 0.0);
    let people = |t: f64| -> Vec<(f64, f64)> {
        (0..10)
            .map(|k| (f64::from(k) * 0.75 - 3.0 + t, 0.4))
            .collect()
    };
    (0..8).for_each(|k| figures.walk(&people(f64::from(k) * 0.07)));
    for (i, (x, y)) in people(0.49).into_iter().enumerate() {
        figures.push_person(&mut batch, i, p(x, y, 0.0), eye, i > 4);
    }
    for (id, half, x, y) in [
        (0, (2.25, 0.9, 0.75), 4.5, 3.4),
        (5, (2.25, 0.9, 0.75), -0.8, 3.4),
        (7, (2.25, 0.9, 0.75), -6.0, 3.4),
        (1, (3.75, 1.15, 1.5), 6.0, 7.5),
        (0, (5.5, 1.25, 1.6), -4.5, 8.0),
    ] {
        figures.push_vehicle(
            &mut batch,
            &crate::traffic::VehicleBox {
                id,
                center: (x, y),
                ground_m: 0.0,
                yaw_rad: 0.0,
                half,
            },
        );
    }
    batch.finish(&mut scene);
    Ok(scene)
}

/// Renders every `--render-stride`-th recorded frame of the run.
pub(crate) fn render(
    dir: &Path,
    city: &PlateauCity,
    route: &[(f64, f64)],
    _base: Vec3,
    run: &RunReport,
) -> Result<()> {
    let stride: usize = crate::flags::args()
        .skip_while(|a| a != "--render-stride")
        .nth(1)
        .map_or(Ok(2), |v| v.parse())?;
    let (width, height) = picture_size()?;
    std::fs::create_dir_all(dir)?;
    let mut backend = WgpuRenderBackend::new()?;
    backend.set_environment(environment());
    backend.set_taa(TaaSettings {
        enabled: false,
        ..TaaSettings::default()
    });
    let gnss_scene = GnssScene {
        mesh: Some(city.mesh.clone()),
        ..GnssScene::open_sky()
    };
    let (base_scene, streets) = static_city(city, route);
    let mut camera = Camera::new(width, height, 0.9);
    camera.far_m = if city.scenery.is_some() {
        1500.0
    } else {
        900.0
    };
    let mut chase = Chase {
        yaw: 0.0,
        focus: Vec3::ZERO,
        initialized: false,
        cinematic: cinematic(),
    };
    let mut figures = Figures::new()?;
    // `--render-from S` / `--render-to S`: only the frames of that stretch of
    // the run.
    let seconds = |flag: &str| -> Result<Option<f64>> {
        Ok(
            match crate::flags::args().skip_while(|a| a != flag).nth(1) {
                Some(v) => Some(v.parse()?),
                None => None,
            },
        )
    };
    let (from_s, to_s) = (seconds("--render-from")?, seconds("--render-to")?);
    let started = std::time::Instant::now();
    let mut index = Vec::new();
    let write_index = |index: &Vec<serde_json::Value>| -> Result<()> {
        std::fs::write(
            dir.join("frames.json"),
            serde_json::to_string(&serde_json::json!({
                "area": city.name,
                "constellation": run.constellation,
                "map": minimap(city, route, run),
                "frames": index,
            }))?,
        )?;
        Ok(())
    };
    let frames = run
        .frames
        .iter()
        .filter(|f| from_s.is_none_or(|s| f.t >= s) && to_s.is_none_or(|s| f.t <= s));
    for (k, frame) in frames.step_by(stride.max(1)).enumerate() {
        let orbit = chase.update(frame);
        let mut scene = base_scene.clone();
        let eye = orbit.camera_transform().translation;
        let models = (&mut figures, eye);
        frame_items(&mut scene, &gnss_scene, city, &streets, run, frame, models);
        let image = backend.render_scene_camera(
            &camera,
            &orbit.camera_transform(),
            &scene,
            [0.58, 0.70, 0.93, 1.0],
        )?;
        let name = format!("frame_{k:04}.png");
        write_png(&dir.join(&name), width, height, &image.color.rgba8)?;
        let error =
            (frame.estimate.x_m - frame.truth.x_m).hypot(frame.estimate.y_m - frame.truth.y_m);
        let (los, nlos) = frame.epoch.as_ref().map_or((0, 0), |e| {
            (
                e.count(SignalPath::LineOfSight) + e.count(SignalPath::LineOfSightMultipath),
                e.count(SignalPath::NonLineOfSight) + e.count(SignalPath::Diffracted),
            )
        });
        index.push(serde_json::json!({
            "file": name,
            "t": frame.t,
            "source": format!("{:?}", frame.source),
            "solution": match frame.label {
                Some(SolutionLabel::Fixed) => "RTK fixed",
                Some(SolutionLabel::Float) => "RTK float",
                Some(SolutionLabel::Single) => "single point",
                _ => "no solution",
            },
            "error_m": error,
            "ghost_error_m": frame.ghost.map(|g| {
                (g.x_m - frame.truth.x_m).hypot(g.y_m - frame.truth.y_m)
            }),
            "truth": [frame.truth.x_m, frame.truth.y_m],
            "ghost": frame.ghost.map(|g| [g.x_m, g.y_m]),
            "los": los,
            "nlos": nlos,
            "gnss": frame.status.gnss,
            "lidar": frame.status.lidar,
            "event": frame.status.event,
            "weather": match (
                !frame.movers.vehicles.is_empty(),
                frame.movers.people.is_empty(),
                frame.rain,
            ) {
                (true, _, false) => "rush hour",
                (true, _, true) => "rush hour + rain",
                (false, true, false) => "",
                (false, false, false) => "crowd",
                (false, true, true) => "rain",
                (false, false, true) => "crowd + rain",
            },
        }));
        if k % 50 == 0 {
            // Kept up to date, so that a render cut short can still be encoded.
            write_index(&index)?;
            println!(
                "    rendered frame {k} (t = {:.0} s, {:.0} s elapsed)",
                frame.t,
                started.elapsed().as_secs_f64()
            );
        }
    }
    write_index(&index)?;
    println!("  wrote {} frames to {}", index.len(), dir.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{atlas_uv, blocks_view, parse_size, ATLAS_PAD_PX, ATLAS_PX};
    use crate::traffic::VehicleBox;

    #[test]
    fn render_size_is_width_x_height() {
        assert_eq!(parse_size("1280x720"), Some((1280, 720)));
        for wrong in ["1280", "0x720", "1280x", "ax7", "-1x5"] {
            assert_eq!(parse_size(wrong), None, "{wrong}");
        }
    }

    #[test]
    fn a_photo_is_read_from_its_own_atlas_cell_the_right_way_up() {
        let cell = 512;
        let per_row = ATLAS_PX / cell;
        let slot = per_row + 2; // the second row's third cell
        for (v, row) in [(1.0, ATLAS_PAD_PX), (0.0, cell - ATLAS_PAD_PX)] {
            let [x, y] = atlas_uv(slot, cell, [0.0, v]);
            // The renderer's shader samples at one minus the coordinate.
            let texel = [x, 1.0 - y].map(|c| (c * ATLAS_PX as f32).round() as u32);
            assert_eq!(texel, [2 * cell + ATLAS_PAD_PX, cell + row]);
        }
    }

    #[test]
    fn a_vehicle_between_the_camera_and_the_robot_blocks_the_view() {
        let truck = |x: f64, y: f64| VehicleBox {
            id: 0,
            center: (x, y),
            ground_m: 0.0,
            yaw_rad: 0.0,
            half: (3.75, 1.15, 1.5),
        };
        let (eye, robot) = ((-10.0, 0.0), (0.0, 0.0));
        assert!(blocks_view(&truck(-12.0, 0.5), eye, robot)); // around the camera
        assert!(blocks_view(&truck(-5.0, 1.5), eye, robot));
        assert!(!blocks_view(&truck(-5.0, 3.0), eye, robot)); // in the next lane
        assert!(!blocks_view(&truck(8.0, 0.0), eye, robot)); // ahead
    }
}
