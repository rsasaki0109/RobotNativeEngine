//! 3D render of a run through the PLATEAU city with RNE's wgpu renderer:
//! the LOD2 buildings (glass towers and concrete), the terrain, the street
//! furniture, the robot with its trail coloured by localization source, the
//! ray-traced satellite signals (line of sight green, NLOS red through their
//! reflection points, diffraction purple), the LiDAR beams and returns
//! (cyan), and pedestrians and rain when the run has them, from a chase
//! camera. PNG frames plus `frames.json` (for `encode.py`'s HUD) go to the
//! output directory.

use crate::gnss::{SolutionLabel, LEVER_ARMS_M};
use crate::nav::{FrameRecord, RunReport, LIDAR_HEIGHT_M};
use crate::plateau::{self, PlateauCity};
use crate::props::{self, Kit, Person};
use crate::relief::Walls;
use crate::roads::Streets;
use crate::rooftops::Rooftops;
use crate::streets::{hash, noise, ASPHALT_TILE_M, ROAD_LIFT_M};
use crate::traffic::{Movers, Street};
use rne_gnss::{trace_satellite, GnssScene, PathKind, SignalPath, SurfaceMaterial};
use rne_math::{Quat, Vec3};
use rne_nav::Pose2d;
use rne_render::{
    Camera, EnvironmentLighting, EnvironmentMap, PbrMaterial, RenderBackend, RenderScene,
    RenderSceneItem, TriangleMesh,
};
use rne_render_wgpu::{CameraOrbit, SunLight, TaaSettings, WgpuRenderBackend};
use rne_slam::LocalizationSource;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::path::Path;
use std::sync::Arc;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// The pictures' size without `--render-size`.
const DEFAULT_SIZE: (u32, u32) = (960, 540);
/// Frames are rendered at this many times their size and averaged down: the
/// renderer draws one sample per pixel, and window bars, railings and
/// leaves would crawl.
const SUPERSAMPLE: u32 = 2;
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
    pub(crate) indices: Vec<u32>,
}

impl SolidMesh {
    pub(crate) fn triangle(&mut self, corners: [Vec3; 3], normal: Vec3) {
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

    /// A triangle with a normal per corner, for rounded shapes.
    pub(crate) fn smooth(&mut self, corners: [Vec3; 3], normals: [Vec3; 3]) {
        self.triangle(corners, normals[0]);
        let n = self.normals.len();
        self.normals[n - 3..].copy_from_slice(&normals.map(|v| v.as_vec3().to_array()));
    }

    pub(crate) fn scale_texcoords(&mut self, scale: f32) {
        for uv in &mut self.texcoords {
            *uv = uv.map(|v| v * scale);
        }
    }

    pub(crate) fn face(&mut self, points: [Vec3; 4], normal: Vec3) {
        self.triangle([points[0], points[1], points[2]], normal);
        self.triangle([points[0], points[2], points[3]], normal);
    }

    /// An oriented box in renderer coordinates.
    pub(crate) fn box_at(&mut self, center: Vec3, half: Vec3, rotation: Quat) {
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

/// `--render-golden-hour`: a low sun from the west-southwest under a warm
/// evening sky, with the shadow map kept around the robot.
fn golden_hour() -> bool {
    crate::flags::args().any(|a| a == "--render-golden-hour")
}

/// The sky and the sun of the render, and the colour it clears to: midday
/// by default, softer under a white sky in the `rain`.
fn lighting(backend: &mut WgpuRenderBackend, rain: bool) -> [f32; 4] {
    // Toward the sun in the renderer's frame (x east, y up, z south).
    let toward = |elevation_deg: f64, azimuth_deg: f64| {
        let (elevation, azimuth) = (elevation_deg.to_radians(), azimuth_deg.to_radians());
        let v = p(
            elevation.cos() * azimuth.sin(),
            elevation.cos() * azimuth.cos(),
            elevation.sin(),
        );
        [v.x as f32, v.y as f32, v.z as f32]
    };
    if golden_hour() {
        backend.set_environment(evening_environment());
        // 15 degrees up, from the west-southwest.
        backend.set_sun(SunLight {
            direction: toward(15.0, 250.0),
            ambient: 0.34,
            diffuse: 0.95,
            shadow_strength: 0.88,
            shadow_focus: None,
        });
        return [0.96, 0.74, 0.52, 1.0];
    }
    backend.set_environment(environment(rain));
    backend.set_sun(SunLight {
        direction: toward(56.0, 205.0),
        ambient: if rain { 0.30 } else { 0.08 },
        diffuse: if rain { 0.9 } else { 2.6 },
        shadow_strength: if rain { 0.6 } else { 0.95 },
        shadow_focus: None,
    });
    if rain {
        [0.68, 0.71, 0.75, 1.0]
    } else {
        [0.58, 0.72, 0.92, 1.0]
    }
}

/// Keeps the shadow map around the robot, where its texels are fine enough
/// for railings, people and lamps.
fn focus_shadows(backend: &mut WgpuRenderBackend, focus: Vec3) {
    let sun = SunLight {
        shadow_focus: Some(([focus.x, focus.y, focus.z], 70.0)),
        ..backend.sun()
    };
    backend.set_sun(sun);
}

/// An evening sky: deep blue overhead, orange toward the horizon, warm
/// ground light.
fn evening_environment() -> EnvironmentLighting {
    let (width, height) = (64, 32);
    let mut rgba = Vec::new();
    for row in 0..height {
        let y = row as f32 / (height - 1) as f32;
        for _ in 0..width {
            let (r, g, b) = if y < 0.5 {
                // 0 at the zenith, 1 at the horizon.
                let h = (y * 2.0).powf(1.6);
                (0.28 + 0.70 * h, 0.36 + 0.36 * h, 0.62 - 0.12 * h)
            } else {
                (0.42, 0.33, 0.26)
            };
            rgba.extend([r, g, b, 1.0]);
        }
    }
    EnvironmentLighting {
        map: Some(Arc::new(
            EnvironmentMap::from_rgba32f(width, height, rgba).expect("environment"),
        )),
        intensity: 0.85,
        diffuse_strength: 1.0,
        specular_strength: 0.45,
        rotation_rad: 0.0,
    }
}

/// The day's sky with clouds, over a band of buildings: what the glass
/// mirrors.
fn environment(rain: bool) -> EnvironmentLighting {
    let (width, height) = (256, 128);
    let mut rgba = Vec::new();
    for row in 0..height {
        let y = f64::from(row) / f64::from(height - 1);
        for column in 0..width {
            let x = f64::from(column) / f64::from(width);
            let up = 1.0 - y * 2.0;
            // Roofs at different heights along the horizon.
            let skyline = 0.10 + 0.16 * hash(i64::from(column / 5), 3, 131);
            let c = if up > skyline {
                let puff = 0.6 * noise(x, y * 2.0, 8, 132) + 0.4 * noise(x, y * 2.0, 24, 133);
                let cloud = ((puff - 0.48) * 5.0).clamp(0.0, 1.0);
                if rain {
                    [0.62, 0.65, 0.69].map(|v| v + 0.16 * cloud)
                } else {
                    let blue = [0.52 - 0.28 * up, 0.68 - 0.28 * up, 0.95 - 0.12 * up];
                    [0, 1, 2].map(|k| blue[k] + (1.0 - blue[k]) * 0.85 * cloud)
                }
            } else if up > 0.0 {
                let tone = 0.22 + 0.22 * hash(i64::from(column / 5), 4, 131);
                [tone, tone * 0.98, tone * 0.95]
            } else {
                [0.25, 0.25, 0.26]
            };
            rgba.extend([c[0] as f32, c[1] as f32, c[2] as f32, 1.0]);
        }
    }
    EnvironmentLighting {
        map: Some(Arc::new(
            EnvironmentMap::from_rgba32f(width, height, rgba).expect("environment"),
        )),
        intensity: 1.35,
        diffuse_strength: 0.9,
        specular_strength: 1.3,
        rotation_rad: 0.0,
    }
}

/// `--render-photos`: PLATEAU's facade photos where they were fetched
/// (`fetch_plateau_tokyo.py --textures`), instead of the procedural facades.
/// The photos are oblique aerial imagery, blurred and often skewed across
/// the walls; the procedural storeys and windows read better up close.
fn photos(city: &PlateauCity) -> bool {
    !city.facades.images.is_empty() && crate::flags::args().any(|a| a == "--render-photos")
}

/// The chase camera's lines to the robot along the route (ENU), a metre
/// or two apart and through the turns, for the rooftops to keep clear.
fn sights(city: &PlateauCity, route: &[(f64, f64)]) -> Vec<(Vec3, Vec3)> {
    let mut sights = Vec::new();
    let mut heading: Option<f64> = None;
    let pitches = [CHASE_PITCH_RAD, STEEP_PITCHES_RAD[0], STEEP_PITCHES_RAD[1]];
    let mut swung = (0.0, CHASE_PITCH_RAD);
    for pair in route.windows(2) {
        let ((ax, ay), (bx, by)) = (pair[0], pair[1]);
        let length = (bx - ax).hypot(by - ay);
        let next = (by - ay).atan2(bx - ax);
        let from = heading.unwrap_or(next);
        let turn = (next - from + PI).rem_euclid(TAU) - PI;
        let steps = (length / 2.0).ceil().max(6.0) as usize;
        for k in 0..steps {
            let s = k as f64 / steps as f64;
            // The camera eases into a turn over the first metres.
            let yaw = from + turn * (s * length / 6.0).min(1.0);
            let (x, y) = (ax + s * (bx - ax), ay + s * (by - ay));
            let focus = Vec3::new(x, y, city.ground_m(x, y) + CHASE_LIFT_M);
            let to = swing(city, (focus, yaw), CHASE_DISTANCE_M, &pitches, swung);
            swung.0 += 0.4 * (to.0 - swung.0);
            swung.1 += 0.4 * (to.1 - swung.1);
            let yaw = yaw + swung.0;
            let distance = standoff(CHASE_DISTANCE_M, CHASE_PITCH_RAD, swung.1);
            let back = distance * swung.1.sin();
            let eye = focus
                + Vec3::new(
                    -yaw.cos() * back,
                    -yaw.sin() * back,
                    distance * swung.1.cos(),
                );
            sights.push((focus, eye));
        }
        heading = Some(next);
    }
    sights
}

/// Buildings, furniture, terrain and the planned route.
fn static_city(city: &PlateauCity, route: &[(f64, f64)]) -> (RenderScene, Streets) {
    let mut scene = RenderScene::new();
    let (mut glass, mut concrete, mut roofs) = (
        SolidMesh::default(),
        SolidMesh::default(),
        SolidMesh::default(),
    );
    let mut walls = Walls::default();
    let mut rooftops = Rooftops::default();
    let photos = photos(city);
    for tri in city.mesh.triangles() {
        if (photos || city.scenery.is_some())
            && city
                .buildings
                .get(tri.object as usize)
                .is_some_and(|b| b.textured)
        {
            continue; // drawn with its photos or the scenery below
        }
        let bridge = (plateau::BRIDGE_OBJECT_BASE..1_000_000).contains(&tri.object);
        if bridge && photos {
            continue; // drawn with the facades, photos where fetched
        }
        let corners = tri.vertices.map(pv);
        let normal = pv(tri.normal);
        let mesh = if tri.material == SurfaceMaterial::ABSORBER {
            continue; // ground and closure surfaces; the furniture is below
        } else if tri.normal.z > 0.7 {
            if !bridge
                && (tri.object as usize) < city.buildings.len()
                && rooftops.add(tri.object as usize, tri.normal, tri.vertices)
            {
                continue;
            }
            &mut roofs
        } else if city
            .buildings
            .get(tri.object as usize)
            .filter(|_| !bridge)
            .is_some_and(|_| {
                walls.add(
                    tri.object as usize,
                    tri.material == SurfaceMaterial::GLASS,
                    tri.vertices,
                )
            })
        {
            continue;
        } else if tri.material == SurfaceMaterial::GLASS {
            &mut glass
        } else {
            &mut concrete
        };
        mesh.triangle(corners, normal);
        // Both sides, as the facades above.
        mesh.triangle([corners[0], corners[2], corners[1]], -normal);
    }
    push(
        &mut scene,
        glass,
        linear([120, 150, 175]),
        0.18,
        0.55,
        [0.0; 3],
    );
    push(
        &mut scene,
        concrete,
        // Weathered concrete: a lighter grey burns out in a low sun.
        linear([172, 165, 154]),
        0.85,
        0.0,
        [0.0; 3],
    );
    push(
        &mut scene,
        roofs,
        linear([150, 148, 145]),
        0.9,
        0.0,
        [0.0; 3],
    );
    if photos {
        scene.items.extend(facade_items(city, route, &mut walls));
    }
    let sights = sights(city, route);
    scene.items.extend(walls.items(city, route, &sights));
    scene.items.extend(rooftops.items(&city.buildings, &sights));
    if let Some(scenery) = &city.scenery {
        scene
            .items
            .extend(crate::streets::scenery_items(&scenery.solids));
    }
    let mut kit = Kit::default();
    props::furniture(&mut kit, city, route, &sights);
    scene.items.extend(kit.items());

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

    route_line(&mut scene, city, &streets, route);
    (scene, streets)
}

/// The planned route as a faint line on the ground.
fn route_line(
    scene: &mut RenderScene,
    city: &PlateauCity,
    streets: &Streets,
    route: &[(f64, f64)],
) {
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
            0.25,
        );
    }
    push(
        scene,
        line,
        linear([235, 235, 225]),
        0.7,
        0.0,
        [0.25, 0.25, 0.22],
    );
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
/// Edge pixels repeated around each photo, so filtering does not bleed.
const ATLAS_PAD_PX: u32 = 2;

/// Atlases at most (each `ATLAS_PX` square, RGBA).
const MAX_ATLASES: usize = 10;

/// Where a photo sits in the atlases: atlas, corner and cell size, pixels.
#[derive(Clone, Copy)]
struct Slot {
    atlas: usize,
    x: u32,
    y: u32,
    cell: u32,
}

/// Distance in the plane from `(x, y)` to the polyline `route`, metres.
fn route_distance(route: &[(f64, f64)], x: f64, y: f64) -> f64 {
    route
        .windows(2)
        .map(|s| {
            let ((ax, ay), (bx, by)) = (s[0], s[1]);
            let (dx, dy) = (bx - ax, by - ay);
            let t =
                (((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy).max(1.0e-9)).clamp(0.0, 1.0);
            (x - ax - t * dx).hypot(y - ay - t * dy)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Packs the photos into atlases, sharper the nearer the route their
/// building stands (the chase camera is never far from it): 1024 px cells
/// within 40 m, 512 within 100 m, 256 beyond, never above the photo's own
/// size. Until the atlases fit [`MAX_ATLASES`] the tiers are pulled in
/// toward the route, then every cell is capped at half the size.
fn pack_photos(city: &PlateauCity, route: &[(f64, f64)]) -> (Vec<Slot>, usize) {
    let facades = &city.facades;
    let n = facades.images.len();
    let mut distance = vec![f64::INFINITY; n];
    for facade in &facades.triangles {
        if let Some((image, _)) = facade.texture {
            let v = facade.vertices[0];
            let d = &mut distance[image as usize];
            if *d > 0.0 {
                *d = d.min(route_distance(route, v.x, v.y));
            }
        }
    }
    let largest: Vec<u32> = facades
        .images
        .iter()
        .map(|path| {
            image::image_dimensions(path)
                .map_or(128, |(w, h)| w.max(h).next_power_of_two().clamp(32, 1024))
        })
        .collect();
    let (mut scale, mut cap) = (1.0, 1024);
    loop {
        let cells: Vec<u32> = (0..n)
            .map(|k| {
                let d = distance[k] / scale;
                let tier = if d < 40.0 {
                    1024
                } else if d < 100.0 {
                    512
                } else {
                    256
                };
                tier.min(largest[k]).min(cap)
            })
            .collect();
        let area: u64 = cells.iter().map(|&c| u64::from(c) * u64::from(c)).sum();
        let capacity = (MAX_ATLASES as u64) * u64::from(ATLAS_PX) * u64::from(ATLAS_PX);
        if area <= capacity * 9 / 10 || cap <= 32 {
            // Largest cells first, each size filling rows of the current
            // atlas (sizes are powers of two, so rows stay aligned).
            let mut order: Vec<usize> = (0..n).collect();
            order.sort_by_key(|&k| std::cmp::Reverse(cells[k]));
            let mut slots = vec![
                Slot {
                    atlas: 0,
                    x: 0,
                    y: 0,
                    cell: 32
                };
                n
            ];
            let (mut atlas, mut x, mut y, mut row) = (0, 0, 0, 0);
            for k in order {
                let cell = cells[k];
                if x + cell > ATLAS_PX {
                    x = 0;
                    y += row;
                    row = 0;
                }
                if y + cell > ATLAS_PX {
                    atlas += 1;
                    (x, y, row) = (0, 0, 0);
                }
                slots[k] = Slot { atlas, x, y, cell };
                x += cell;
                row = row.max(cell);
            }
            return (slots, atlas + 1);
        }
        scale *= 0.8;
        if scale < 0.05 {
            (scale, cap) = (1.0, cap / 2);
        }
    }
}

/// The photo-textured buildings: their photos packed into atlases (one
/// draw item each) and their untextured walls procedural.
fn facade_items(
    city: &PlateauCity,
    route: &[(f64, f64)],
    walls: &mut Walls,
) -> Vec<RenderSceneItem> {
    let facades = &city.facades;
    if facades.images.is_empty() {
        return Vec::new();
    }
    let (slots, atlases) = pack_photos(city, route);
    // Opaque grey where no photo lands: a triangle whose texture coordinates
    // reach an empty cell would otherwise draw clear pixels that still hide
    // what stands behind it.
    let grey: Vec<u8> = [128_u8, 124, 118, 255]
        .into_iter()
        .cycle()
        .take((ATLAS_PX * ATLAS_PX * 4) as usize)
        .collect();
    let mut pixels = vec![grey; atlases];
    let mut missing = 0;
    for (k, path) in facades.images.iter().enumerate() {
        let Slot {
            atlas,
            x: cx,
            y: cy,
            cell,
        } = slots[k];
        let inner = cell - 2 * ATLAS_PAD_PX;
        let Ok(photo) = image::open(path) else {
            missing += 1;
            continue;
        };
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
                // Opaque: a photo with an alpha channel (some bridges') would
                // otherwise draw clear pixels that still hide what is behind.
                let [r, g, b, _] = photo.get_pixel(sx, sy).0;
                pixels[atlas][o..o + 4].copy_from_slice(&[r, g, b, 255]);
            }
        }
    }
    if missing > 0 {
        println!("  {missing} facade photos could not be read");
    }
    let mut meshes: Vec<SolidMesh> = (0..atlases).map(|_| SolidMesh::default()).collect();
    let mut plain = SolidMesh::default();
    let size = ATLAS_PX as f32;
    for facade in &facades.triangles {
        let corners = facade.vertices.map(pv);
        let normal = (corners[1] - corners[0])
            .cross(corners[2] - corners[0])
            .normalize_or_zero();
        match facade.texture {
            Some((image, uv)) => {
                let Slot {
                    atlas,
                    x: cx,
                    y: cy,
                    cell,
                } = slots[image as usize];
                let inner = cell - 2 * ATLAS_PAD_PX;
                // CityGML's v runs up from the image's lower edge.
                let uv = uv.map(|[u, v]| {
                    [
                        (cx as f32 + ATLAS_PAD_PX as f32 + u.clamp(0.0, 1.0) * inner as f32) / size,
                        (cy as f32
                            + ATLAS_PAD_PX as f32
                            + (1.0 - v.clamp(0.0, 1.0)) * inner as f32)
                            / size,
                    ]
                });
                // Both sides: where a multi-part building's surface came
                // out inward, its walls were culled and the sky showed
                // through them.
                meshes[atlas].textured(corners, normal, uv);
                meshes[atlas].textured(
                    [corners[0], corners[2], corners[1]],
                    -normal,
                    [uv[0], uv[2], uv[1]],
                );
            }
            None if city.buildings.get(facade.object as usize).is_some_and(|_| {
                walls.add(facade.object as usize, facade.glass, facade.vertices)
            }) => {}
            None => {
                plain.triangle(corners, normal);
                plain.triangle([corners[0], corners[2], corners[1]], -normal);
            }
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
        // A mid-grey render, as the photos are: a light one burns out in the sun.
        items.push(plain.item(linear([138, 132, 124]), 0.85, 0.0, [0.0; 3]));
    }
    let mut sizes = std::collections::BTreeMap::new();
    for slot in &slots {
        *sizes.entry(slot.cell).or_insert(0) += 1;
    }
    println!(
        "  {} facade photos in {atlases} atlases (px: count {sizes:?}), {} textured triangles",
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
) {
    let (x, y, yaw) = (frame.truth.x_m, frame.truth.y_m, frame.truth.yaw_rad);
    let z = frame.ground_m + streets.surface_m(x, y);
    let mut kit = Kit::default();
    props::robot(&mut kit, x, y, z, yaw);
    let mut antennas = SolidMesh::default();
    for lever in LEVER_ARMS_M {
        let (s, c) = yaw.sin_cos();
        let (ax, ay) = (x + lever.x * c - lever.y * s, y + lever.x * s + lever.y * c);
        antennas.box_at(
            p(ax, ay, z + 0.66),
            Vec3::new(0.07, 0.03, 0.07),
            Quat::IDENTITY,
        );
    }
    push(
        scene,
        antennas,
        linear([240, 240, 240]),
        0.4,
        0.2,
        [0.3, 0.3, 0.3],
    );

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
            0.35,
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
    push_people(
        &mut kit,
        city,
        Some(streets),
        &frame.movers,
        around(run, frame),
        (frame.t, frame.rain),
    );
    props::vehicles(&mut kit, &frame.movers.vehicles);
    scene.items.extend(kit.items());
    push_rain(scene, frame);
}

/// The ways the tracked satellite signals take to the rear antenna: from the
/// antenna over what bends them to [`SKY_REACH_M`] up.
fn signal_ways(gnss_scene: &GnssScene, frame: &FrameRecord) -> Vec<(SignalPath, Vec<Vec3>)> {
    let Some(epoch) = &frame.epoch else {
        return Vec::new();
    };
    let antenna = epoch.antenna_enu_m;
    let trace = crate::nav::receiver_config().trace;
    let mut ways = Vec::new();
    for o in &epoch.observations {
        let Some(primary) = o.primary().filter(|p| p.path.is_tracked()) else {
            continue;
        };
        let (sin_az, cos_az) = o.azimuth_rad.sin_cos();
        let (sin_el, cos_el) = o.elevation_rad.sin_cos();
        let u = Vec3::new(sin_az * cos_el, cos_az * cos_el, sin_el);
        let mut points = vec![antenna];
        if !is_direct(primary.path) {
            let propagation = trace_satellite(gnss_scene, antenna, u, &trace);
            let excess = |path: &rne_gnss::PropagationPath| {
                (path.excess_delay_m - primary.excess_path_m).abs()
            };
            if let Some(path) = propagation
                .paths
                .iter()
                .filter(|p| p.kind != PathKind::Direct)
                .min_by(|a, b| excess(a).total_cmp(&excess(b)))
            {
                points.extend(path.points_m.iter().copied());
            }
        }
        let last = *points.last().expect("antenna");
        points.push(last + u * SKY_REACH_M);
        ways.push((primary.path, points));
    }
    ways
}

fn is_direct(path: SignalPath) -> bool {
    matches!(
        path,
        SignalPath::LineOfSight | SignalPath::LineOfSightMultipath
    )
}

/// What `--render-overlay` writes of a frame, for a picture of it over the
/// surveyed point cloud (scripts/render_drive_scene.py). The LiDAR returns are in
/// scans.bin, `scan` of them per frame, and the buildings' triangles in
/// buildings.bin. The robot and the people around it are in bodies.bin, `bodies`
/// triangles per frame, and in bodies-colours.bin, red, green, blue and glow each.
fn overlay(gnss_scene: &GnssScene, frame: &FrameRecord) -> serde_json::Value {
    let rounded = |v: &Vec3| [v.x, v.y, v.z].map(|c| (c * 100.0).round() / 100.0);
    let ways: Vec<_> = signal_ways(gnss_scene, frame)
        .iter()
        .map(|(path, points)| {
            let kind = match path {
                p if is_direct(*p) => "direct",
                SignalPath::Diffracted => "diffracted",
                _ => "reflected",
            };
            serde_json::json!({"kind": kind, "points": points.iter().map(rounded).collect::<Vec<_>>()})
        })
        .collect();
    serde_json::json!({
        "t": frame.t,
        "ground": frame.ground_m,
        "truth": [frame.truth.x_m, frame.truth.y_m, frame.truth.yaw_rad],
        "estimate": [frame.estimate.x_m, frame.estimate.y_m],
        "signals": ways,
        "scan": frame.scan3d.len(),
        "people": frame.movers.people,
    })
}

/// What `--render-overlay` writes of the frames together ([`overlay`]).
#[derive(Default)]
struct Overlays {
    frames: Vec<serde_json::Value>,
    scans: Vec<Vec3>,
    corners: Vec<Vec3>,
    colours: Vec<u8>,
}

impl Overlays {
    fn push(
        &mut self,
        gnss_scene: &GnssScene,
        city: &PlateauCity,
        run: &RunReport,
        frame: &FrameRecord,
    ) {
        let (corners, colours) = bodies(city, run, frame);
        let mut shown = overlay(gnss_scene, frame);
        shown["bodies"] = serde_json::json!(corners.len() / 3);
        self.frames.push(shown);
        self.corners.extend(corners);
        self.colours.extend(colours);
        self.scans.extend_from_slice(&frame.scan3d);
    }

    fn write(&self, dir: &Path, city: &PlateauCity) -> Result<()> {
        let frames = serde_json::to_string(&self.frames)?;
        std::fs::write(dir.join("overlay.json"), frames)?;
        write_points(&dir.join("scans.bin"), &self.scans)?;
        write_points(&dir.join("bodies.bin"), &self.corners)?;
        std::fs::write(dir.join("bodies-colours.bin"), &self.colours)?;
        let solid = city.cloud_world.as_ref();
        let solid = solid.map_or(city.mesh.triangles(), |w| w.mesh.triangles());
        let walls: Vec<_> = solid.iter().flat_map(|t| t.vertices).collect();
        write_points(&dir.join("buildings.bin"), &walls)
    }
}

/// Points as little-endian 32-bit floats, east, north, up, one after the other.
fn write_points(path: &Path, points: &[Vec3]) -> Result<()> {
    let bytes: Vec<u8> = points
        .iter()
        .flat_map(|p| [p.x, p.y, p.z])
        .flat_map(|c| (c as f32).to_le_bytes())
        .collect();
    std::fs::write(path, bytes)?;
    Ok(())
}

/// The tracked satellite signals at the rear antenna.
fn push_signals(scene: &mut RenderScene, gnss_scene: &GnssScene, frame: &FrameRecord) {
    let (mut los, mut nlos, mut diffracted) = (
        SolidMesh::default(),
        SolidMesh::default(),
        SolidMesh::default(),
    );
    for (path, points) in signal_ways(gnss_scene, frame) {
        let mesh = match path {
            p if is_direct(p) && cinematic() => continue,
            p if is_direct(p) => &mut los,
            SignalPath::Diffracted => &mut diffracted,
            _ => &mut nlos,
        };
        for pair in points.windows(2) {
            mesh.beam(pv(pair[0]), pv(pair[1]), 0.18);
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
/// How far ground returns are drawn above the ground: over the covers (a
/// curb's 0.15 m up) and their 0.07 m boxes.
const GROUND_RETURN_LIFT_M: f64 = 0.2;

fn push_lidar3d(scene: &mut RenderScene, frame: &FrameRecord) {
    let mut bands: [SolidMesh; 3] = Default::default();
    for (i, point) in frame.scan3d.iter().enumerate() {
        if i % 2 != 0 {
            continue;
        }
        let height = point.z - frame.ground_m;
        // Returns off the ground: drawn just above the field and verge
        // covers, which lie a curb's height up and would hide them.
        let point = if height < 0.3 {
            Vec3::new(point.x, point.y, point.z + GROUND_RETURN_LIFT_M)
        } else {
            *point
        };
        let band = if height < 1.5 {
            0
        } else if height < 6.0 {
            1
        } else {
            2
        };
        bands[band].box_at(pv(point), Vec3::splat(0.07), Quat::IDENTITY);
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

/// Where the people of a frame are.
type Positions = Vec<(f64, f64)>;

/// Who is where a frame earlier and a frame later, to tell who walks where.
fn around<'a>(run: &'a RunReport, frame: &FrameRecord) -> Option<(&'a Positions, &'a Positions)> {
    let now = run.frames.partition_point(|f| f.t < frame.t);
    let people = |k: usize| run.frames.get(k).map(|f| &f.movers.people);
    now.checked_sub(1).and_then(people).zip(people(now + 1))
}

/// How far from the robot people are in the close view's bodies.bin, m.
const BODIES_REACH_M: f64 = 40.0;

/// The robot and the people around it, standing on the bare ground: the corners of
/// their triangles, and their colours and glow.
fn bodies(city: &PlateauCity, run: &RunReport, frame: &FrameRecord) -> (Vec<Vec3>, Vec<u8>) {
    let (x, y) = (frame.truth.x_m, frame.truth.y_m);
    let mut kit = Kit::default();
    props::robot(&mut kit, x, y, frame.ground_m, frame.truth.yaw_rad);
    let when = (frame.t, false);
    push_people(
        &mut kit,
        city,
        None,
        &frame.movers,
        around(run, frame),
        when,
    );
    let (mut corners, mut colours) = (Vec::new(), Vec::new());
    for (triangle, colour) in kit.triangles() {
        if (triangle[0].x - x).hypot(triangle[0].y - y) < BODIES_REACH_M {
            corners.extend(triangle);
            colours.extend(colour);
        }
    }
    (corners, colours)
}

/// The people of a frame, facing where they walk (`around`: the same people
/// just before and after).
fn push_people(
    kit: &mut Kit,
    city: &PlateauCity,
    streets: Option<&Streets>,
    movers: &Movers,
    around: Option<(&Positions, &Positions)>,
    (t, rain): (f64, bool),
) {
    let people: Vec<Person> = movers
        .people
        .iter()
        .enumerate()
        .map(|(i, &(x, y))| {
            let heading = around
                .and_then(|(a, b)| a.get(i).zip(b.get(i)))
                .and_then(|(&a, &b)| props::heading(a, b));
            Person {
                at: Vec3::new(
                    x,
                    y,
                    city.ground_m(x, y) + streets.map_or(0.0, |s| s.surface_m(x, y)),
                ),
                yaw: heading.unwrap_or_else(|| props::idle_heading(i)),
                walking: heading.is_some(),
            }
        })
        .collect();
    props::people(kit, &people, t, rain);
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
    for _ in 0..400 {
        let (dx, dy) = (next() * 50.0 - 25.0, next() * 50.0 - 25.0);
        let z = frame.ground_m + next() * 14.0;
        let (ex, ey) = (frame.truth.x_m + dx, frame.truth.y_m + dy);
        streaks.beam(p(ex, ey, z), p(ex + 0.05, ey, z + 0.7), 0.025);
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

/// The chase camera's distance from its focus, its pitch from the vertical
/// and the focus above the ground.
const CHASE_DISTANCE_M: f64 = 42.0;
const CHASE_PITCH_RAD: f64 = 0.95;
const CHASE_LIFT_M: f64 = 3.0;
/// Steeper pitches from the vertical, for streets so narrow that the
/// buildings beside them hide the robot from behind.
const STEEP_PITCHES_RAD: [f64; 2] = [0.65, 0.35];

/// A chase camera that follows behind the robot, smoothed.
struct Chase {
    yaw: f64,
    focus: Vec3,
    initialized: bool,
    /// `--render-cinematic`: low and close behind the robot.
    cinematic: bool,
    /// How far it is swung around the robot from behind it ([`swing`]).
    swing: f64,
    /// Its pitch from the vertical, eased toward [`swing`]'s.
    pitch: f64,
    /// The camera's distance from the focus, shortened where a building
    /// stands between them.
    distance: f64,
}

/// How far the chase camera stands off at a pitch, given how far at the
/// `preferred` one: nearer the steeper it looks down, among the roofs rather
/// than above them.
fn standoff(distance: f64, preferred: f64, pitch: f64) -> f64 {
    distance * (1.0 - 0.7 * (preferred - pitch)).clamp(0.5, 1.0)
}

/// How far to swing the camera around the robot, from behind it along `yaw`
/// (the ENU heading), so that no building hides the street: on a sidewalk the
/// facade beside it would fill half the picture. Returns the swing and which
/// of `pitches` (from the vertical, the preferred one first) shows it best;
/// `was` is the present swing and pitch.
fn swing(
    city: &PlateauCity,
    (focus, yaw): (Vec3, f64),
    distance: f64,
    pitches: &[f64],
    was: (f64, f64),
) -> (f64, f64) {
    if city.ways.is_none() {
        return (0.0, pitches[0]);
    }
    let sees = |from: Vec3, to: Vec3| {
        let d = to - from;
        city.mesh.raycast(from, d.normalize(), d.length()).is_none()
    };
    let score = |offset: f64, pitch: f64| {
        let (sin, cos) = (yaw + offset).sin_cos();
        let distance = standoff(distance, pitches[0], pitch);
        let eye = focus
            + Vec3::new(
                -cos * distance * pitch.sin(),
                -sin * distance * pitch.sin(),
                distance * pitch.cos(),
            );
        // The robot counts most, then the street around it in the picture.
        let mut score = if sees(focus, eye) { 6.0 } else { 0.0 };
        for (ahead, aside) in [
            (-12.0, -8.0),
            (-12.0, 8.0),
            (0.0, -14.0),
            (0.0, 14.0),
            (15.0, -14.0),
            (15.0, 14.0),
            (15.0, 0.0),
        ] {
            let q = focus + Vec3::new(ahead * cos - aside * sin, ahead * sin + aside * cos, 0.0);
            score += f64::from(u8::from(!city.mesh.contains(q) && sees(q, eye)));
        }
        // Walls close to the camera fill the picture without hiding the robot.
        let ahead = (focus - eye).normalize();
        let right = Vec3::new(sin, -cos, 0.0);
        for across in [-0.7, -0.45, -0.2, 0.2, 0.45, 0.7] {
            for up in [-0.1, 0.25] {
                let ray = ahead + right * across + Vec3::new(0.0, 0.0, up);
                let near = city.mesh.raycast(eye, ray.normalize(), 0.7 * distance);
                score -= 0.6 * f64::from(u8::from(near.is_some()));
            }
        }
        let steep = 3.0 * (pitches[0] - pitch) + 2.0 * (pitch - was.1).abs();
        score - 0.8 * offset.abs() - 1.2 * (offset - was.0).abs() - steep
    };
    pitches
        .iter()
        .flat_map(|&pitch| (-7..=7).map(move |k| (0.2 * f64::from(k), pitch)))
        .map(|(offset, pitch)| (score(offset, pitch), (offset, pitch)))
        .fold((f64::NEG_INFINITY, (0.0, pitches[0])), |best, x| {
            if x.0 > best.0 {
                x
            } else {
                best
            }
        })
        .1
}

/// `--render-cinematic`: a low camera close behind the robot, and only the
/// reflected and diffracted signals (the scenery shows; the line-of-sight
/// rays would hide it).
fn cinematic() -> bool {
    crate::flags::args().any(|a| a == "--render-cinematic")
}

/// `--render-skyline`: as `--render-cinematic`, but the camera looks nearly
/// level from farther back, so the buildings stand against the sky.
fn skyline() -> bool {
    crate::flags::args().any(|a| a == "--render-skyline")
}

/// `--render-look-up`: the cinematic camera aims nearly level from close
/// behind, the robot in the lower third, for towers.
fn look_up() -> bool {
    crate::flags::args().any(|a| a == "--render-look-up")
}

/// How far above the robot the chase camera aims (m), its pitch from the
/// vertical (rad) and its distance (m).
fn chase_view(cinematic: bool) -> (f64, f64, f64) {
    if skyline() {
        // Nearly level from farther back: the towers stand against the
        // sky above the robot.
        (6.0, 1.36, 26.0)
    } else if cinematic && look_up() {
        (3.2, 1.47, 10.5)
    } else if cinematic {
        // About 6 m up and 17 m behind, the horizon in view.
        (1.8, 1.22, 18.0)
    } else {
        (CHASE_LIFT_M, CHASE_PITCH_RAD, CHASE_DISTANCE_M)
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

impl Chase {
    fn update(&mut self, frame: &FrameRecord, city: &PlateauCity) -> CameraOrbit {
        let heading = frame.truth.yaw_rad;
        let yaw = (-heading.cos()).atan2(heading.sin());
        let (lift, pitch, distance) = chase_view(self.cinematic);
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
                swing: 0.0,
                pitch: 0.0,
                distance: 0.0,
            };
        }
        // Back from the renderer's frame (x east, y up, z south) to ENU.
        let enu = |v: Vec3| Vec3::new(v.x, -v.z, v.y);
        // The renderer's yaw is a quarter turn behind the ENU heading.
        let heading = self.yaw + FRAC_PI_2;
        let mut pitches = vec![pitch];
        if !skyline() && !self.cinematic {
            pitches.extend(STEEP_PITCHES_RAD);
        }
        let first = self.distance <= 0.0;
        if first {
            self.pitch = pitch;
        }
        let to = swing(
            city,
            (enu(self.focus), heading),
            distance,
            &pitches,
            (self.swing, self.pitch),
        );
        let ease = if first { 1.0 } else { 0.25 };
        self.swing += ease * (to.0 - self.swing);
        self.pitch += ease * (to.1 - self.pitch);
        let distance = standoff(distance, pitch, self.pitch);
        // At a corner the camera behind the robot can end up inside a
        // building, which then shows its back faces (none) and the sky
        // through them: pull in to just in front of the first facade
        // between the focus and the camera, at once, and ease back out.
        let mut orbit = CameraOrbit {
            yaw_rad: self.yaw + self.swing,
            pitch_rad: pitch_rad(self.pitch),
            distance_m: distance,
            focus: self.focus,
        };
        let eye = orbit.camera_transform().translation;
        let (from, to) = (enu(self.focus), enu(eye));
        let clear = city
            .mesh
            .raycast(from, (to - from).normalize(), distance)
            .map_or(distance, |(t, _)| (t - 1.5).max(4.0));
        self.distance = if self.distance <= 0.0 || clear < self.distance {
            clear
        } else {
            self.distance + 0.15 * (clear - self.distance)
        };
        orbit.distance_m = self.distance;
        orbit
    }
}

fn pitch_rad(pitch: f64) -> f64 {
    pitch.clamp(0.2, FRAC_PI_2 - 0.1)
}

/// A supersampled image at its final size.
fn averaged(rgba: &[u8], (width, height): (u32, u32)) -> Vec<u8> {
    let s = SUPERSAMPLE as usize;
    let (width, height) = (width as usize, height as usize);
    let mut out = Vec::with_capacity(width * height * 4);
    for y in 0..height {
        for x in 0..width {
            for channel in 0..4 {
                let sum: usize = (0..s * s)
                    .map(|k| {
                        let (px, py) = (x * s + k % s, y * s + k / s);
                        usize::from(rgba[(py * width * s + px) * 4 + channel])
                    })
                    .sum();
                out.push(((sum + s * s / 2) / (s * s)) as u8);
            }
        }
    }
    out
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
    std::fs::create_dir_all(dir)?;
    let size = picture_size()?;
    let mut backend = WgpuRenderBackend::new()?;
    let clear = lighting(&mut backend, false);
    let (mut scene, streets) = static_city(city, route);
    // The rush hour's people and vehicles, standing still.
    let street = Street::new(city, route, crate::rush_hour(), 7);
    let (before, now, after) = (
        street.at(59.0, route[0], city),
        street.at(60.0, route[0], city),
        street.at(61.0, route[0], city),
    );
    let mut kit = Kit::default();
    let around = Some((&before.people, &after.people));
    push_people(&mut kit, city, Some(&streets), &now, around, (60.0, false));
    props::vehicles(&mut kit, &now.vehicles);
    scene.items.extend(kit.items());
    let mut camera = Camera::new(size.0 * SUPERSAMPLE, size.1 * SUPERSAMPLE, 0.9);
    camera.far_m = if city.scenery.is_some() {
        1500.0
    } else {
        900.0
    };
    if cinematic() {
        return preview_walk(dir, city, route, &mut backend, &camera, (&scene, clear));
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
        focus_shadows(&mut backend, orbit.focus);
        let image =
            backend.render_scene_camera(&camera, &orbit.camera_transform(), &scene, clear)?;
        write_png(
            &dir.join(format!("preview_{k}.png")),
            size.0,
            size.1,
            &averaged(&image.color.rgba8, size),
        )?;
    }
    println!("  wrote 8 previews to {}", dir.display());
    Ok(())
}

/// Between the pictures of a previewed walk, meters.
const PREVIEW_STEP_M: f64 = 20.0;

/// `--render-preview` with `--render-cinematic`: the city from the robot's
/// low camera every [`PREVIEW_STEP_M`] along the route, to choose a scene.
fn preview_walk(
    dir: &Path,
    city: &PlateauCity,
    route: &[(f64, f64)],
    backend: &mut WgpuRenderBackend,
    camera: &Camera,
    (scene, clear): (&RenderScene, [f32; 4]),
) -> Result<()> {
    let size = picture_size()?;
    let (lift, pitch, distance_m) = chase_view(true);
    let (mut walked, mut next) = (0.0, 0.0);
    for pair in route.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if walked >= next {
            next += PREVIEW_STEP_M;
            let heading = (b.1 - a.1).atan2(b.0 - a.0);
            let orbit = CameraOrbit {
                yaw_rad: (-heading.cos()).atan2(heading.sin()),
                pitch_rad: pitch_rad(pitch),
                distance_m,
                focus: p(a.0, a.1, city.ground_m(a.0, a.1) + lift),
            };
            focus_shadows(backend, orbit.focus);
            let image =
                backend.render_scene_camera(camera, &orbit.camera_transform(), scene, clear)?;
            write_png(
                &dir.join(format!("walk_{walked:04.0}m.png")),
                size.0,
                size.1,
                &averaged(&image.color.rgba8, size),
            )?;
        }
        walked += (b.0 - a.0).hypot(b.1 - a.1);
    }
    println!("  wrote the walk's previews to {}", dir.display());
    Ok(())
}

/// The satellites above the horizon at a frame, for the sky plot of
/// `encode.py`: `[azimuth deg, elevation deg, path, system, PRN]`, the path one of
/// `los`, `nlos`, `diffracted` or `blocked`, the system `G`, `E`, `J` or `C`.
fn sky_plot(frame: &FrameRecord) -> Vec<serde_json::Value> {
    let Some(epoch) = &frame.epoch else {
        return Vec::new();
    };
    epoch
        .observations
        .iter()
        .filter(|o| o.elevation_rad > 0.0)
        .map(|o| {
            let path = match o.primary().map(|p| p.path) {
                Some(SignalPath::LineOfSight | SignalPath::LineOfSightMultipath) => "los",
                Some(SignalPath::NonLineOfSight) => "nlos",
                Some(SignalPath::Diffracted) => "diffracted",
                _ => "blocked",
            };
            let system = match o.id.system {
                rne_gnss::GnssSystem::Gps => "G",
                rne_gnss::GnssSystem::Galileo => "E",
                rne_gnss::GnssSystem::Qzss => "J",
                rne_gnss::GnssSystem::BeiDou => "C",
            };
            serde_json::json!([
                (o.azimuth_rad.to_degrees() * 10.0).round() / 10.0,
                (o.elevation_rad.to_degrees() * 10.0).round() / 10.0,
                path,
                system,
                o.id.prn
            ])
        })
        .collect()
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
    std::fs::create_dir_all(dir)?;
    let size = picture_size()?;
    let mut backend = WgpuRenderBackend::new()?;
    let clear = lighting(&mut backend, run.frames.iter().any(|f| f.rain));
    backend.set_taa(TaaSettings {
        enabled: false,
        ..TaaSettings::default()
    });
    let gnss_scene = GnssScene {
        mesh: Some(city.mesh.clone()),
        ..GnssScene::open_sky()
    };
    let (base_scene, streets) = static_city(city, route);
    let mut camera = Camera::new(size.0 * SUPERSAMPLE, size.1 * SUPERSAMPLE, 0.9);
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
        swing: 0.0,
        pitch: 0.0,
        distance: 0.0,
    };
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
    let index_only = crate::flags::args().any(|a| a == "--render-index-only");
    // `--render-overlay`: also overlay.json, what the frames show of the run.
    let with_overlay = crate::flags::args().any(|a| a == "--render-overlay");
    let started = std::time::Instant::now();
    let mut index = Vec::new();
    let mut overlays = Overlays::default();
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
        let orbit = chase.update(frame, city);
        let name = format!("frame_{k:04}.png");
        // `--render-index-only`: rewrite frames.json for frames already
        // rendered (the run is deterministic), without rendering them again.
        if !index_only {
            let mut scene = base_scene.clone();
            frame_items(&mut scene, &gnss_scene, city, &streets, run, frame);
            focus_shadows(&mut backend, orbit.focus);
            let image =
                backend.render_scene_camera(&camera, &orbit.camera_transform(), &scene, clear)?;
            write_png(
                &dir.join(&name),
                size.0,
                size.1,
                &averaged(&image.color.rgba8, size),
            )?;
        }
        if with_overlay {
            overlays.push(&gnss_scene, city, run, frame);
        }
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
            "sky": sky_plot(frame),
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
    if with_overlay {
        overlays.write(dir, city)?;
    }
    println!("  wrote {} frames to {}", index.len(), dir.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::parse_size;

    #[test]
    fn render_size_is_width_x_height() {
        assert_eq!(parse_size("1280x720"), Some((1280, 720)));
        for wrong in ["1280", "0x720", "1280x", "ax7", "-1x5"] {
            assert_eq!(parse_size(wrong), None, "{wrong}");
        }
    }
}
