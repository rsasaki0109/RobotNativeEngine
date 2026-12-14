//! A PLATEAU city block (`--city DIR`): the LOD2 buildings of Tokyo's
//! 2020 `CityGML` around Shibuya's scramble crossing, with their photo
//! textures, on a terrain interpolated from the buildings' ground heights,
//! with the roads draped on it. The tiles come from
//! `scripts/fetch_plateau_tokyo.py --textures` (3D City Model (Tokyo 23
//! wards) 2020, Project PLATEAU / MLIT, CC BY 4.0 compatible).
//!
//! The frame is the renderer's (x east, y up, z south), with the origin on
//! the ground at the crossing.

use crate::world::Stage;
use rne_math::Vec3;
use rne_plateau::BuildingSurface;
use rne_render::{ImageFrame, PbrMaterial, RenderScene, RenderSceneItem, TriangleMesh};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// The tiles (third-level meshes) around Shibuya station.
const TILES: [&str; 4] = ["53393585", "53393586", "53393595", "53393596"];
/// Shibuya scramble crossing (latitude, longitude): the origin.
const CENTRE: (f64, f64) = (35.659_42, 139.700_56);
/// The take-off pad (x, z): on the crossing.
pub(crate) const PAD: (f64, f64) = (0.0, 0.0);
/// Half the side of the square flown over (m).
pub(crate) const HALF_M: f64 = 120.0;
/// The map's top above the crossing (m).
const TOP_M: f64 = 60.0;
/// Terrain grid cell (m).
const TERRAIN_CELL_M: f64 = 2.0;
/// Roads sit this far above the terrain, so they win the depth test.
const ROAD_LIFT_M: f64 = 0.05;
/// One tile of the ground textures covers this (m).
const PAVING_TILE_M: f64 = 6.0;
/// Atlas size for the facade photos (px), the largest cell a photo gets,
/// and the most atlases.
const ATLAS_PX: u32 = 4096;
const MAX_CELL_PX: u32 = 1024;
const MAX_ATLASES: u32 = 8;
const PAD_PX: u32 = 2;
/// Earth radius for the local tangent plane (m).
const EARTH_M: f64 = 6_378_137.0;

/// A triangle with optional photo coordinates (image index, uv).
struct Facade {
    corners: [Vec3; 3],
    photo: Option<(u32, [[f32; 2]; 3])>,
}

/// The local frame of a `CityGML` vertex (latitude, longitude degrees,
/// height above sea level).
fn to_local(lat: f64, lon: f64, h: f64) -> Vec3 {
    let e = (lon - CENTRE.1).to_radians() * EARTH_M * CENTRE.0.to_radians().cos();
    let n = (lat - CENTRE.0).to_radians() * EARTH_M;
    Vec3::new(e, h, -n)
}

/// Whether `p` is over the block, give or take `margin`.
fn inside(p: Vec3, margin: f64) -> bool {
    p.x.abs() <= HALF_M + margin && p.z.abs() <= HALF_M + margin
}

/// The buildings over the block: each one's surfaces (heights above sea
/// level) and its ground height, and the photos they use.
#[derive(Default)]
struct Buildings {
    list: Vec<(Vec<Facade>, f64)>,
    images: Vec<PathBuf>,
}

impl Buildings {
    fn load(dir: &Path) -> Self {
        let mut buildings = Self::default();
        let mut image_index: HashMap<PathBuf, u32> = HashMap::new();
        for tile in TILES {
            let path = dir.join(format!("{tile}_bldg_6697_2_op.gml"));
            let Ok(xml) = std::fs::read_to_string(&path) else {
                println!(
                    "  {} missing (scripts/fetch_plateau_tokyo.py)",
                    path.display()
                );
                continue;
            };
            let parsed = rne_plateau::parse_building_triangles(&xml)
                .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            let folder = path.parent().map(PathBuf::from).unwrap_or_default();
            for building in parsed {
                let corners: Vec<[Vec3; 3]> = building
                    .triangles
                    .iter()
                    .map(|t| t.vertices.map(|v| to_local(v[0], v[1], v[2])))
                    .collect();
                let Some(first) = corners.first() else {
                    continue;
                };
                let (mut lo, mut hi) = (first[0], first[0]);
                for v in corners.iter().flatten() {
                    lo = lo.min(*v);
                    hi = hi.max(*v);
                }
                let centre = 0.5 * (lo + hi);
                if !inside(centre, 0.0) {
                    continue;
                }
                // Outward in this frame (CityGML winds in latitude-longitude
                // order).
                let volume: f64 = corners
                    .iter()
                    .map(|[a, b, c]| (*a - centre).dot((*b - centre).cross(*c - centre)))
                    .sum();
                let flip = volume < 0.0;
                let photos: Vec<Option<u32>> = building
                    .images
                    .iter()
                    .map(|uri| {
                        let path = folder.join(uri);
                        path.exists().then(|| {
                            *image_index.entry(path.clone()).or_insert_with(|| {
                                buildings.images.push(path);
                                (buildings.images.len() - 1) as u32
                            })
                        })
                    })
                    .collect();
                let mut facades = Vec::new();
                for (t, &[a, b, c]) in building.triangles.iter().zip(&corners) {
                    if matches!(t.surface, BuildingSurface::Ground) {
                        continue;
                    }
                    let photo = t.texture.and_then(|tex| {
                        let image = photos.get(tex.image as usize).copied().flatten()?;
                        let uv = tex.uv.map(|[u, v]| [u as f32, v as f32]);
                        Some((image, if flip { [uv[0], uv[2], uv[1]] } else { uv }))
                    });
                    facades.push(Facade {
                        corners: if flip { [a, c, b] } else { [a, b, c] },
                        photo,
                    });
                }
                buildings.list.push((facades, lo.y));
            }
        }
        assert!(
            !buildings.list.is_empty(),
            "no PLATEAU buildings in {} (run scripts/fetch_plateau_tokyo.py --textures)",
            dir.display()
        );
        buildings
    }
}

/// The ground: the buildings' ground heights interpolated on a grid,
/// relative to the crossing's.
struct Terrain {
    corner: f64,
    n: usize,
    heights: Vec<f64>,
    /// The crossing's ground above sea level.
    origin_m: f64,
}

impl Terrain {
    fn new(buildings: &Buildings) -> Self {
        let feet: Vec<(Vec3, f64)> = buildings
            .list
            .iter()
            .map(|(facades, ground)| {
                let mut centre = Vec3::ZERO;
                for f in facades {
                    centre += f.corners[0];
                }
                (centre / facades.len().max(1) as f64, *ground)
            })
            .collect();
        let ground_at = |x: f64, z: f64| {
            let (mut sum, mut weight) = (0.0, 0.0);
            for (c, g) in &feet {
                let d = (c.x - x).hypot(c.z - z);
                if d < 80.0 {
                    let w = 1.0 / (d + 10.0).powi(2);
                    sum += w * g;
                    weight += w;
                }
            }
            (weight > 0.0).then(|| sum / weight)
        };
        let origin_m = ground_at(0.0, 0.0).unwrap_or(0.0);
        let n = (2.0 * (HALF_M + 10.0) / TERRAIN_CELL_M).ceil() as usize + 1;
        let corner = -(HALF_M + 10.0);
        let heights = (0..n * n)
            .map(|k| {
                let (x, z) = (
                    corner + (k % n) as f64 * TERRAIN_CELL_M,
                    corner + (k / n) as f64 * TERRAIN_CELL_M,
                );
                ground_at(x, z).map_or(0.0, |g| g - origin_m)
            })
            .collect();
        Self {
            corner,
            n,
            heights,
            origin_m,
        }
    }

    /// The ground height at (x, z).
    fn at(&self, x: f64, z: f64) -> f64 {
        let n = self.n;
        let gx = ((x - self.corner) / TERRAIN_CELL_M).clamp(0.0, (n - 2) as f64);
        let gz = ((z - self.corner) / TERRAIN_CELL_M).clamp(0.0, (n - 2) as f64);
        let (i, k) = (gx.floor() as usize, gz.floor() as usize);
        let (fx, fz) = (gx - i as f64, gz - k as f64);
        let h = |i: usize, k: usize| self.heights[k * n + i];
        (h(i, k) * (1.0 - fx) + h(i + 1, k) * fx) * (1.0 - fz)
            + (h(i, k + 1) * (1.0 - fx) + h(i + 1, k + 1) * fx) * fz
    }

    fn lowest(&self) -> f64 {
        self.heights.iter().copied().fold(f64::INFINITY, f64::min)
    }

    /// The grid as paved ground; its triangles go to `solid` too.
    fn item(&self, solid: &mut Vec<[Vec3; 3]>) -> RenderSceneItem {
        let n = self.n;
        let at = |i: usize, k: usize| {
            Vec3::new(
                self.corner + i as f64 * TERRAIN_CELL_M,
                self.heights[k * n + i],
                self.corner + k as f64 * TERRAIN_CELL_M,
            )
        };
        let mut ground = Mesh::default();
        for k in 0..n - 1 {
            for i in 0..n - 1 {
                for tri in [
                    [at(i, k), at(i, k + 1), at(i + 1, k)],
                    [at(i + 1, k), at(i, k + 1), at(i + 1, k + 1)],
                ] {
                    solid.push(tri);
                    ground.flat(tri);
                }
            }
        }
        ground.item([0.75, 0.73, 0.70, 1.0], Some(paving(false)))
    }
}

/// Loads the block from the tiles in `dir`.
pub(crate) fn load(dir: &Path) -> Stage {
    let buildings = Buildings::load(dir);
    let terrain = Terrain::new(&buildings);
    let mut solid: Vec<[Vec3; 3]> = Vec::new();
    let mut scene = RenderScene::new();
    let (items, atlases, missing) = facade_items(&buildings, terrain.origin_m, &mut solid);
    scene.items.extend(items);
    scene.items.push(terrain.item(&mut solid));
    let (roads, road_count) = road_item(dir, &terrain);
    scene.items.extend(roads);
    println!(
        "  {} buildings, {} facade photos ({missing} unreadable) in {atlases} atlases, {road_count} roads; ground {:.1} m above sea level at the crossing",
        buildings.list.len(),
        buildings.images.len(),
        terrain.origin_m
    );
    let low = terrain.lowest();
    Stage::new(
        scene,
        &solid,
        Vec3::new(-HALF_M, low - 1.0, -HALF_M),
        Vec3::new(HALF_M, TOP_M, HALF_M),
        low - 1.0,
    )
}

/// The buildings, `ground_m` lower, as draw items: their photos packed into
/// atlases, untextured surfaces in plain concrete. Their triangles go to
/// `solid`. Also the atlas count and the photos that could not be read.
fn facade_items(
    buildings: &Buildings,
    ground_m: f64,
    solid: &mut Vec<[Vec3; 3]>,
) -> (Vec<RenderSceneItem>, usize, usize) {
    let images = &buildings.images;
    let lift = Vec3::new(0.0, -ground_m, 0.0);
    // Cells as large as the photo count allows.
    let mut cell_px = MAX_CELL_PX;
    while cell_px > 64 && (images.len() as u32).div_ceil((ATLAS_PX / cell_px).pow(2)) > MAX_ATLASES
    {
        cell_px /= 2;
    }
    let per_row = ATLAS_PX / cell_px;
    let per_atlas = per_row * per_row;
    let atlases = (images.len() as u32).div_ceil(per_atlas).max(1) as usize;
    let mut meshes: Vec<Mesh> = (0..atlases).map(|_| Mesh::default()).collect();
    let mut plain = Mesh::default();
    let inner = cell_px - 2 * PAD_PX;
    for f in buildings.list.iter().flat_map(|(facades, _)| facades) {
        let corners = f.corners.map(|c| c + lift);
        solid.push(corners);
        match f.photo {
            Some((image, uv)) => {
                let (atlas, slot) = ((image / per_atlas) as usize, image % per_atlas);
                let (cx, cy) = ((slot % per_row) * cell_px, (slot / per_row) * cell_px);
                // CityGML's v runs up from the photo's lower edge.
                let uv = uv.map(|[u, v]| {
                    [
                        (cx as f32 + PAD_PX as f32 + u.clamp(0.0, 1.0) * inner as f32)
                            / ATLAS_PX as f32,
                        (cy as f32 + PAD_PX as f32 + (1.0 - v.clamp(0.0, 1.0)) * inner as f32)
                            / ATLAS_PX as f32,
                    ]
                });
                meshes[atlas].both_sides(corners, uv);
            }
            None => plain.both_sides(corners, [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]),
        }
    }
    let grey: Vec<u8> = [128_u8, 124, 118, 255]
        .into_iter()
        .cycle()
        .take((ATLAS_PX * ATLAS_PX * 4) as usize)
        .collect();
    let mut pixels = vec![grey; atlases];
    let mut missing = 0;
    for (k, path) in images.iter().enumerate() {
        let k = k as u32;
        let (atlas, slot) = ((k / per_atlas) as usize, k % per_atlas);
        let (cx, cy) = ((slot % per_row) * cell_px, (slot / per_row) * cell_px);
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
        for y in 0..cell_px {
            for x in 0..cell_px {
                let (sx, sy) = (
                    x.saturating_sub(PAD_PX).min(inner - 1),
                    y.saturating_sub(PAD_PX).min(inner - 1),
                );
                let o = (((cy + y) * ATLAS_PX + cx + x) * 4) as usize;
                let [r, g, b, _] = photo.get_pixel(sx, sy).0;
                pixels[atlas][o..o + 4].copy_from_slice(&[r, g, b, 255]);
            }
        }
    }
    let mut items = Vec::new();
    for (mesh, rgba) in meshes.into_iter().zip(pixels) {
        if !mesh.is_empty() {
            items.push(mesh.item(
                [1.2, 1.2, 1.2, 1.0],
                Some(ImageFrame::from_rgba8(ATLAS_PX, ATLAS_PX, rgba)),
            ));
        }
    }
    if !plain.is_empty() {
        items.push(plain.item([0.26, 0.24, 0.22, 1.0], Some(concrete())));
    }
    (items, atlases, missing)
}

/// The roads over the block, draped on the terrain, and how many the
/// tiles hold.
fn road_item(dir: &Path, terrain: &Terrain) -> (Option<RenderSceneItem>, usize) {
    let mut roads = Mesh::default();
    let mut count = 0;
    for tile in TILES {
        let path = dir.join(format!("{tile}_tran_6668_op.gml"));
        let Ok(xml) = std::fs::read_to_string(&path) else {
            continue;
        };
        for road in rne_plateau::parse_road_triangles(&xml).unwrap_or_default() {
            count += 1;
            for t in road.triangles {
                let flat = t.map(|v| to_local(v[0], v[1], 0.0));
                if flat.iter().any(|p| inside(*p, 10.0)) {
                    drape(flat, terrain, &mut roads);
                }
            }
        }
    }
    let item = (!roads.is_empty()).then(|| roads.item([0.55, 0.55, 0.57, 1.0], Some(paving(true))));
    (item, count)
}

/// Splits a flat road triangle until its edges are at most 4 m, so it
/// follows the terrain, and lays it on it.
fn drape(corners: [Vec3; 3], terrain: &Terrain, mesh: &mut Mesh) {
    let [a, b, c] = corners;
    if (a - b).length().max((b - c).length()).max((c - a).length()) > 4.0 {
        let (ab, bc, ca) = ((a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5);
        for part in [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]] {
            drape(part, terrain, mesh);
        }
        return;
    }
    let lifted = corners.map(|v| Vec3::new(v.x, terrain.at(v.x, v.z) + ROAD_LIFT_M, v.z));
    mesh.flat(lifted);
}

/// A paving texture: concrete slabs, or asphalt with aggregate (`road`).
/// Grain a tracker can hold on to, seen from above.
fn paving(road: bool) -> ImageFrame {
    const N: u32 = 512;
    let mut rgba = Vec::with_capacity((N * N * 4) as usize);
    let mut seed = if road { 0x9e37_79b9_u32 } else { 0x85eb_ca6b };
    let mut next = move || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed
    };
    let noise: Vec<f32> = (0..N * N)
        .map(|_| (next() % 1000) as f32 / 1000.0)
        .collect();
    let blur = |x: u32, y: u32, r: u32| {
        let mut s = 0.0;
        for dy in 0..r {
            for dx in 0..r {
                s += noise[(((y + dy) % N) * N + (x + dx) % N) as usize];
            }
        }
        s / (r * r) as f32
    };
    for y in 0..N {
        for x in 0..N {
            let grain = noise[(y * N + x) as usize];
            let blotch = blur(x, y, 12);
            let v = if road {
                0.30 + 0.25 * grain + 0.35 * (blotch - 0.5)
            } else {
                let joint = x % 128 < 3 || y % 128 < 3;
                if joint {
                    0.35
                } else {
                    0.62 + 0.18 * grain + 0.4 * (blotch - 0.5)
                }
            };
            let c = (v.clamp(0.0, 1.0) * 255.0) as u8;
            rgba.extend([c, c, c.saturating_sub(4), 255]);
        }
    }
    ImageFrame::from_rgba8(N, N, rgba)
}

/// Weathered concrete for the walls without photos.
fn concrete() -> ImageFrame {
    const N: u32 = 256;
    let mut seed = 0x27d4_eb2f_u32;
    let rgba = (0..N * N)
        .flat_map(|k| {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            let (x, y) = (k % N, k / N);
            let line = x % 64 < 2 || y % 64 < 2;
            let v = if line { 150 } else { 200 + (seed % 40) as u8 };
            [v, v, v - 6, 255]
        })
        .collect();
    ImageFrame::from_rgba8(N, N, rgba)
}

/// Triangles for one draw item.
#[derive(Default)]
struct Mesh {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    texcoords: Vec<[f32; 2]>,
    indices: Vec<u32>,
}

impl Mesh {
    fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    fn push(&mut self, corners: [Vec3; 3], uv: [[f32; 2]; 3]) {
        let normal = (corners[1] - corners[0])
            .cross(corners[2] - corners[0])
            .normalize_or_zero();
        let base = self.positions.len() as u32;
        self.positions
            .extend(corners.map(|c| [c.x as f32, c.y as f32, c.z as f32]));
        self.normals
            .extend([[normal.x as f32, normal.y as f32, normal.z as f32]; 3]);
        self.texcoords.extend(uv);
        self.indices.extend([base, base + 1, base + 2]);
    }

    /// Both faces: some LOD2 parts come out inward, and a culled wall would
    /// show the sky.
    fn both_sides(&mut self, corners: [Vec3; 3], uv: [[f32; 2]; 3]) {
        self.push(corners, uv);
        self.push([corners[0], corners[2], corners[1]], [uv[0], uv[2], uv[1]]);
    }

    /// A ground triangle facing up, textured by world position.
    fn flat(&mut self, corners: [Vec3; 3]) {
        let up = (corners[1] - corners[0]).cross(corners[2] - corners[0]).y >= 0.0;
        let corners = if up {
            corners
        } else {
            [corners[0], corners[2], corners[1]]
        };
        let uv = corners.map(|c| [(c.x / PAVING_TILE_M) as f32, (c.z / PAVING_TILE_M) as f32]);
        self.push(corners, uv);
    }

    fn item(self, color: [f32; 4], texture: Option<ImageFrame>) -> RenderSceneItem {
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
        item.material = PbrMaterial::new(color, 0.9, 0.0, [0.0; 3]);
        item.base_color_texture = texture.map(Arc::new);
        item
    }
}
