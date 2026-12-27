//! PLATEAU LOD2 buildings as a GNSS ray-tracing mesh in a local ENU frame.

use rne_gnss::{EnuFrame, Geodetic, MeshTriangle, SurfaceMaterial, TriangleMesh};
use rne_math::Vec3;
use rne_plateau::BuildingSurface;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Geoid height above the GRS80 ellipsoid around central Tokyo (GSIGEO2011),
/// meters: PLATEAU heights are orthometric (Tokyo Peil), GNSS needs
/// ellipsoidal ones.
pub(crate) const GEOID_TOKYO_M: f64 = 36.7;
/// Buildings at least this tall are treated as glass curtain-wall towers;
/// lower ones as concrete (PLATEAU's 2020 Tokyo LOD2 has no facade material).
pub(crate) const GLASS_TOWER_HEIGHT_M: f64 = 45.0;

/// One building of the loaded area.
#[derive(Clone, Debug)]
pub(crate) struct Building {
    /// Footprint bounds `[x0, y0, x1, y1]` in ENU meters.
    pub(crate) bounds: [f64; 4],
    /// Lowest point (ground) and highest point in ENU meters.
    pub(crate) z_range: (f64, f64),
    /// Whether the render draws it from its photo textures
    /// ([`PlateauCity::facades`]) or the synthetic scenery
    /// ([`PlateauCity::scenery`]) instead of the ray-tracing mesh.
    #[cfg_attr(not(feature = "capture"), allow(dead_code))]
    pub(crate) textured: bool,
}

/// One triangle of a photo-textured building, for drawing.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(not(feature = "capture"), allow(dead_code))]
pub(crate) struct Facade {
    /// ENU vertices, wound outward.
    pub(crate) vertices: [Vec3; 3],
    /// The photo and the vertices' texture coordinates (`CityGML`'s, v up),
    /// or `None` for an untextured surface of a textured building.
    pub(crate) texture: Option<(u32, [[f32; 2]; 3])>,
    /// The building's index in [`PlateauCity::buildings`] (bridges: past
    /// the end) and whether the ray tracing has this surface as glass.
    pub(crate) object: u32,
    pub(crate) glass: bool,
}

/// The photo textures of the loaded buildings.
#[derive(Clone, Debug, Default)]
pub(crate) struct Facades {
    /// The image files ([`Facade::texture`] indexes them).
    pub(crate) images: Vec<PathBuf>,
    pub(crate) triangles: Vec<Facade>,
}

/// The loaded city: an ENU frame at a station and its buildings as a mesh.
#[derive(Clone, Debug)]
pub(crate) struct PlateauCity {
    pub(crate) name: String,
    pub(crate) frame: EnuFrame,
    pub(crate) mesh: Arc<TriangleMesh>,
    pub(crate) buildings: Vec<Building>,
    /// Photo-textured buildings' triangles, where the textures were fetched
    /// (`fetch_plateau_tokyo.py --textures`).
    #[cfg_attr(not(feature = "capture"), allow(dead_code))]
    pub(crate) facades: Arc<Facades>,
    /// Road surfaces (`tran`, LOD1) as ENU triangles at height zero, for
    /// drawing on the terrain.
    #[cfg_attr(not(feature = "capture"), allow(dead_code))]
    pub(crate) roads: Arc<Vec<[Vec3; 3]>>,
    /// The roads' intersections (PLATEAU's road polygons without a section
    /// type), one triangle list per polygon.
    pub(crate) junctions: Arc<Vec<Vec<[Vec3; 3]>>>,
    /// The hedges [`Self::add_osm_scenery`] placed, as surveyed (the
    /// prior map has them so; a run sees them as [`crate::nav`]'s
    /// foliage model does).
    pub(crate) hedges: Arc<Vec<HedgePiece>>,
    /// Where the survey (the prior map) puts each OpenStreetMap object
    /// against where it stands: an offset per mesh object, m (see
    /// [`Self::as_surveyed`]).
    osm_survey_error: Arc<HashMap<u32, (f64, f64)>>,
    /// The OpenStreetMap objects' footprints where they stand, for fitting
    /// the survey to a run's scans (`crate::remap`).
    pub(crate) osm_pieces: Arc<Vec<OsmPiece>>,
    /// The centre of the scramble crossing, where the area has one.
    pub(crate) scramble: Option<(f64, f64)>,
    /// Where the robot, the people and the vehicles go, once planned over
    /// the sidewalks and carriageways ([`crate::ways`]).
    pub(crate) ways: Option<Arc<crate::ways::Ways>>,
    /// Terrain heights on a grid (see [`TERRAIN_CELL_M`]).
    terrain: Vec<f64>,
    terrain_half_cells: usize,
    /// What the render draws of a synthetic area, instead of its mesh and
    /// paved ground.
    #[cfg_attr(not(feature = "capture"), allow(dead_code))]
    pub(crate) scenery: Option<Arc<Scenery>>,
    /// With `--pointcloud-world --lidar3d`, what the 3D LiDAR sees in
    /// place of [`Self::mesh`]: PLATEAU's buildings and Tokyo's point cloud
    /// ([`crate::survey::CloudWorld`]).
    pub(crate) cloud_world: Option<Arc<crate::survey::CloudWorld>>,
}

/// A ground cover of a synthetic area.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(not(feature = "capture"), allow(dead_code))]
pub(crate) enum Cover {
    /// Lawn and verges.
    Grass,
    /// Flooded rice paddy, young plants in rows.
    Paddy,
    /// Vegetable rows on dark soil.
    Rows,
    /// Ploughed soil.
    Soil,
    /// Concrete (driveways).
    Concrete,
    /// Packed earth (paths between the fields).
    Dirt,
}

/// The surface pattern of a synthetic solid, tinted by its colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(not(feature = "capture"), allow(dead_code))]
pub(crate) enum Finish {
    Plain,
    /// Horizontal lap siding.
    Siding,
    /// Rendered wall.
    Stucco,
    /// Roof tiles in rows down the slope.
    Tiles,
    /// Concrete blocks.
    Blocks,
    Leaves,
    Bark,
}

/// Triangles of a synthetic area in one colour (sRGB), roughness and
/// finish.
pub(crate) type Solid = ([u8; 3], f32, Finish, Vec<[Vec3; 3]>);

/// What the render draws of a synthetic area: solids in colours and
/// finishes (the same objects the sensor mesh has, plus windows, doors,
/// wires and the hills) and ground covers over the grass.
#[derive(Clone, Debug, Default)]
#[cfg_attr(not(feature = "capture"), allow(dead_code))]
pub(crate) struct Scenery {
    /// Triangles by colour (sRGB), roughness and finish, wound outward.
    pub(crate) solids: Vec<Solid>,
    /// Ground covers as ENU quads.
    pub(crate) ground: Vec<(Cover, [(f64, f64); 4])>,
}

/// Terrain grid spacing, meters.
const TERRAIN_CELL_M: f64 = 2.0;
/// The buildings this near a point say how high its ground is, meters.
const GROUND_REACH_M: f64 = 60.0;

impl Facades {
    /// Indexes the fetched ones of `uris` (relative to `folder`).
    fn add_images(
        &mut self,
        index: &mut HashMap<PathBuf, u32>,
        folder: &Path,
        uris: &[String],
    ) -> Vec<Option<u32>> {
        uris.iter()
            .map(|uri| {
                let path = folder.join(uri);
                path.exists().then(|| {
                    *index.entry(path.clone()).or_insert_with(|| {
                        self.images.push(path);
                        (self.images.len() - 1) as u32
                    })
                })
            })
            .collect()
    }

    /// The tiles' bridges, railway viaducts and pedestrian decks (`brid`,
    /// next to the building files) within `radius_m`: drawn, and added to
    /// `sensed` as concrete for GNSS and the LiDAR (a viaduct over a street
    /// hides the sky and shows in the scans). They are open surfaces, so both
    /// sides of each triangle are kept. Returns how many were added.
    fn add_bridges(
        &mut self,
        paths: &[PathBuf],
        to_enu: &dyn Fn([f64; 3]) -> Vec3,
        radius_m: f64,
        index: &mut HashMap<PathBuf, u32>,
        sensed: &mut Vec<MeshTriangle>,
    ) -> Result<usize, String> {
        let mut count = 0;
        for path in paths {
            let Some(brid) = sibling(path, "brid_6697_op.gml") else {
                continue;
            };
            let Ok(xml) = std::fs::read_to_string(&brid) else {
                continue;
            };
            let folder = brid.parent().map(PathBuf::from).unwrap_or_default();
            for bridge in rne_plateau::parse_bridge_triangles(&xml)
                .map_err(|e| format!("{}: {e}", brid.display()))?
            {
                let corners: Vec<[Vec3; 3]> = bridge
                    .triangles
                    .iter()
                    .map(|t| t.vertices.map(to_enu))
                    .collect();
                if !corners.iter().flatten().any(|c| c.x.hypot(c.y) <= radius_m) {
                    continue;
                }
                let images = self.add_images(index, &folder, &bridge.images);
                let object = BRIDGE_OBJECT_BASE + count as u32;
                count += 1;
                for [a, b, c] in &corners {
                    for vertices in [[*a, *b, *c], [*a, *c, *b]] {
                        if let Some(tri) =
                            MeshTriangle::new(vertices, SurfaceMaterial::CONCRETE, object)
                        {
                            sensed.push(tri);
                        }
                    }
                }
                for (t, [a, b, c]) in bridge.triangles.iter().zip(corners) {
                    let texture = t.texture.and_then(|tex| {
                        let image = images[tex.image as usize]?;
                        Some((image, tex.uv.map(|[u, v]| [u as f32, v as f32])))
                    });
                    self.triangles.push(Facade {
                        vertices: [a, b, c],
                        texture,
                        object,
                        glass: false,
                    });
                    self.triangles.push(Facade {
                        vertices: [a, c, b],
                        texture: texture.map(|(image, uv)| (image, [uv[0], uv[2], uv[1]])),
                        object,
                        glass: false,
                    });
                }
            }
        }
        Ok(count)
    }
}

/// Object ids of bridges in the sensor mesh, after the buildings' and
/// before the street furniture's.
pub(crate) const BRIDGE_OBJECT_BASE: u32 = 500_000;

/// The file of another PLATEAU theme for the same mesh as `path` (a
/// building file): `53393586_bldg_6697_2_op.gml` and `"tran_6668_op.gml"`
/// give `53393586_tran_6668_op.gml`.
fn sibling(path: &Path, suffix: &str) -> Option<PathBuf> {
    let name = path.file_name()?.to_str()?;
    let mesh = name.split('_').next()?;
    Some(path.with_file_name(format!("{mesh}_{suffix}")))
}

/// Road and intersection triangles.
type Roads = (Vec<[Vec3; 3]>, Vec<Vec<[Vec3; 3]>>);

/// The road surfaces of the tiles' transportation files (next to the
/// building files) within `radius_m` of the origin, and the intersections
/// among them: PLATEAU splits its roads into sections (`uro:sectionType`)
/// and the intersections between them, which have none.
fn load_roads(
    paths: &[PathBuf],
    to_enu: &dyn Fn([f64; 3]) -> Vec3,
    radius_m: f64,
) -> Result<Roads, String> {
    let mut roads = Vec::new();
    let mut junctions = Vec::new();
    for path in paths {
        let Some(tran) = sibling(path, "tran_6668_op.gml") else {
            continue;
        };
        let Ok(xml) = std::fs::read_to_string(&tran) else {
            continue;
        };
        let sections: std::collections::HashSet<&str> = xml
            .split("<tran:Road gml:id=\"")
            .skip(1)
            .filter_map(|chunk| {
                let id = chunk.split('"').next()?;
                let body = chunk.split("</tran:Road>").next()?;
                body.contains("sectionType").then_some(id)
            })
            .collect();
        for road in rne_plateau::parse_road_triangles(&xml)
            .map_err(|e| format!("{}: {e}", tran.display()))?
        {
            let junction = !sections.contains(road.id.as_str());
            let mut polygon = Vec::new();
            for triangle in road.triangles {
                let corners = triangle.map(|v| {
                    let p = to_enu([v[0], v[1], 0.0]);
                    Vec3::new(p.x, p.y, 0.0)
                });
                if corners.iter().any(|c| c.x.hypot(c.y) <= radius_m) {
                    roads.push(corners);
                    if junction {
                        polygon.push(corners);
                    }
                }
            }
            if !polygon.is_empty() {
                junctions.push(polygon);
            }
        }
    }
    Ok((roads, junctions))
}

impl PlateauCity {
    /// Loads the buildings of `CityGML` tiles within `radius_m` of `center`
    /// (latitude, longitude degrees). The ENU origin is at `center` on the
    /// ground (`ground_tp_m`, Tokyo Peil height).
    pub(crate) fn load(
        name: &str,
        paths: &[PathBuf],
        center: (f64, f64),
        ground_tp_m: f64,
        radius_m: f64,
    ) -> Result<Self, String> {
        let mut parsed = Vec::new();
        for path in paths {
            let xml =
                std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
            let folder = path.parent().map(PathBuf::from).unwrap_or_default();
            parsed.extend(
                rne_plateau::parse_building_triangles(&xml)
                    .map_err(|e| format!("{}: {e}", path.display()))?
                    .into_iter()
                    .map(|b| (b, folder.clone())),
            );
        }
        let frame = EnuFrame::new(Geodetic::from_degrees(
            center.0,
            center.1,
            ground_tp_m + GEOID_TOKYO_M,
        ));
        let to_enu = |v: [f64; 3]| {
            frame.ecef_to_enu(Geodetic::from_degrees(v[0], v[1], v[2] + GEOID_TOKYO_M).to_ecef())
        };
        let mut triangles = Vec::new();
        let mut buildings = Vec::new();
        let mut facades = Facades::default();
        let mut image_index: HashMap<PathBuf, u32> = HashMap::new();
        for (building, folder) in parsed {
            let corners: Vec<[Vec3; 3]> = building
                .triangles
                .iter()
                .map(|t| t.vertices.map(to_enu))
                .collect();
            let (mut lo, mut hi) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY));
            for v in corners.iter().flatten() {
                lo = lo.min(*v);
                hi = hi.max(*v);
            }
            let centre = 0.5 * (lo + hi);
            if corners.is_empty() || centre.x.hypot(centre.y) > radius_m {
                continue;
            }
            // CityGML winding is defined in the CRS's (latitude, longitude)
            // axis order; make each building's surface face outward in ENU
            // (positive enclosed volume).
            let volume: f64 = corners
                .iter()
                .map(|[a, b, c]| (*a - centre).dot((*b - centre).cross(*c - centre)))
                .sum();
            let flip = volume < 0.0;
            let height = hi.z - lo.z;
            let wall = if height >= GLASS_TOWER_HEIGHT_M {
                SurfaceMaterial::GLASS
            } else {
                SurfaceMaterial::CONCRETE
            };
            let object = buildings.len() as u32;
            // The building's photos, where they were fetched.
            let images = facades.add_images(&mut image_index, &folder, &building.images);
            let textured = images.iter().any(Option::is_some);
            for (t, [a, b, c]) in building.triangles.iter().zip(&corners) {
                let material = match t.surface {
                    BuildingSurface::Wall | BuildingSurface::Unknown => wall,
                    // Closure surfaces close a building part where LOD2 split
                    // it; where nothing stands against them they face the
                    // street like a wall.
                    BuildingSurface::Roof
                    | BuildingSurface::OuterCeiling
                    | BuildingSurface::Closure => SurfaceMaterial::CONCRETE,
                    // Ground surfaces are never seen from outside.
                    _ => SurfaceMaterial::ABSORBER,
                };
                let vertices = if flip { [*a, *c, *b] } else { [*a, *b, *c] };
                if let Some(tri) = MeshTriangle::new(vertices, material, object) {
                    triangles.push(tri);
                }
                if textured && material != SurfaceMaterial::ABSORBER {
                    let texture = t.texture.and_then(|tex| {
                        let image = images[tex.image as usize]?;
                        let uv = tex.uv.map(|[u, v]| [u as f32, v as f32]);
                        Some((image, if flip { [uv[0], uv[2], uv[1]] } else { uv }))
                    });
                    facades.triangles.push(Facade {
                        vertices,
                        texture,
                        object,
                        glass: material == SurfaceMaterial::GLASS,
                    });
                }
            }
            buildings.push(Building {
                bounds: [lo.x, lo.y, hi.x, hi.y],
                z_range: (lo.z, hi.z),
                textured,
            });
        }
        facades.add_bridges(paths, &to_enu, radius_m, &mut image_index, &mut triangles)?;
        if buildings.is_empty() {
            return Err(format!("no buildings within {radius_m} m of {center:?}"));
        }
        // Roads reach past the buildings, as far as the render's terrain.
        let (roads, junctions) = load_roads(paths, &to_enu, radius_m + 300.0)?;
        let mut city = Self {
            name: name.to_string(),
            frame,
            mesh: Arc::new(TriangleMesh::new(triangles)),
            buildings,
            facades: Arc::new(facades),
            roads: Arc::new(roads),
            junctions: Arc::new(junctions),
            scramble: None,
            ways: None,
            terrain: Vec::new(),
            terrain_half_cells: (radius_m / TERRAIN_CELL_M).ceil() as usize + 1,
            hedges: Arc::new(Vec::new()),
            osm_survey_error: Arc::new(HashMap::new()),
            osm_pieces: Arc::new(Vec::new()),
            scenery: None,
            cloud_world: None,
        };
        let n = 2 * city.terrain_half_cells + 1;
        let half = city.terrain_half_cells as f64;
        let near = city.buildings_by_cell();
        city.terrain = (0..n * n)
            .map(|k| {
                let x = ((k % n) as f64 - half) * TERRAIN_CELL_M;
                let y = ((k / n) as f64 - half) * TERRAIN_CELL_M;
                city.ground_idw(x, y, &near)
            })
            .collect();
        Ok(city)
    }

    /// A synthetic area (see [`crate::suburb`]): its sensor mesh, the
    /// objects in it (all drawn from `scenery`), its roads, flat terrain out
    /// to `extent_m` and what the render draws.
    pub(crate) fn synthetic(
        name: &str,
        center: (f64, f64),
        triangles: Vec<MeshTriangle>,
        buildings: Vec<Building>,
        roads: Vec<[Vec3; 3]>,
        extent_m: f64,
        scenery: Scenery,
    ) -> Self {
        let frame = EnuFrame::new(Geodetic::from_degrees(center.0, center.1, GEOID_TOKYO_M));
        let terrain_half_cells = (extent_m / TERRAIN_CELL_M).ceil() as usize + 1;
        let n = 2 * terrain_half_cells + 1;
        Self {
            name: name.to_string(),
            frame,
            mesh: Arc::new(TriangleMesh::new(triangles)),
            buildings,
            facades: Arc::new(Facades::default()),
            roads: Arc::new(roads),
            junctions: Arc::new(Vec::new()),
            scramble: None,
            ways: None,
            terrain: vec![0.0; n * n],
            terrain_half_cells,
            hedges: Arc::new(Vec::new()),
            osm_survey_error: Arc::new(HashMap::new()),
            osm_pieces: Arc::new(Vec::new()),
            scenery: Some(Arc::new(scenery)),
            cloud_world: None,
        }
    }

    /// Ground height at a point, interpolated from the terrain grid.
    pub(crate) fn ground_m(&self, x: f64, y: f64) -> f64 {
        let n = 2 * self.terrain_half_cells + 1;
        let half = self.terrain_half_cells as f64;
        let gx = (x / TERRAIN_CELL_M + half).clamp(0.0, (n - 2) as f64);
        let gy = (y / TERRAIN_CELL_M + half).clamp(0.0, (n - 2) as f64);
        let (i, j) = (gx.floor() as usize, gy.floor() as usize);
        let (fx, fy) = (gx - i as f64, gy - j as f64);
        let h = |i: usize, j: usize| self.terrain[j * n + i];
        (1.0 - fy) * ((1.0 - fx) * h(i, j) + fx * h(i + 1, j))
            + fy * ((1.0 - fx) * h(i, j + 1) + fx * h(i + 1, j + 1))
    }

    /// Ground height at a point from the bases of nearby buildings (PLATEAU
    /// buildings stand on the terrain), inverse-distance weighted. `near` is
    /// [`Self::buildings_by_cell`].
    fn ground_idw(&self, x: f64, y: f64, near: &HashMap<(i64, i64), Vec<usize>>) -> f64 {
        let (mut sum, mut weight) = (0.0, 0.0);
        let cell = (
            (x / GROUND_REACH_M).floor() as i64,
            (y / GROUND_REACH_M).floor() as i64,
        );
        for &n in near.get(&cell).into_iter().flatten() {
            let b = &self.buildings[n];
            let dx = (b.bounds[0] - x).max(x - b.bounds[2]).max(0.0);
            let dy = (b.bounds[1] - y).max(y - b.bounds[3]).max(0.0);
            let d = dx.hypot(dy);
            if d < GROUND_REACH_M {
                let w = 1.0 / (d + 5.0).powi(2);
                sum += w * b.z_range.0;
                weight += w;
            }
        }
        if weight > 0.0 {
            sum / weight
        } else {
            0.0
        }
    }

    /// Per square cell of [`GROUND_REACH_M`], the buildings that can be
    /// within that of a point in it, in order.
    fn buildings_by_cell(&self) -> HashMap<(i64, i64), Vec<usize>> {
        let cell = |v: f64| (v / GROUND_REACH_M).floor() as i64;
        let mut cells: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (n, b) in self.buildings.iter().enumerate() {
            for i in cell(b.bounds[0]) - 1..=cell(b.bounds[2]) + 1 {
                for j in cell(b.bounds[1]) - 1..=cell(b.bounds[3]) + 1 {
                    cells.entry((i, j)).or_default().push(n);
                }
            }
        }
        cells
    }

    /// Puts the terrain on surveyed ground: `ground` holds heights above
    /// Tokyo Peil per square metre (by the floor of east and north). A grid
    /// node takes the mean of the cells within 1.5 m of it; around the
    /// survey, the last correction carries on over the estimate from the
    /// buildings, so that no step is left at its edge. Returns the
    /// corrections (survey minus estimate, m) at the surveyed nodes.
    pub(crate) fn set_ground(&mut self, ground: &HashMap<(i64, i64), f64>) -> Vec<f64> {
        let n = 2 * self.terrain_half_cells + 1;
        let half = self.terrain_half_cells as f64;
        let mut shift: Vec<Option<f64>> = (0..n * n)
            .map(|k| {
                let x = ((k % n) as f64 - half) * TERRAIN_CELL_M;
                let y = ((k / n) as f64 - half) * TERRAIN_CELL_M;
                let (i, j) = (x.floor() as i64, y.floor() as i64);
                let (mut sum, mut count) = (0.0, 0.0);
                for key in (-1..=0).flat_map(|a| (-1..=0).map(move |b| (i + a, j + b))) {
                    if let Some(z) = ground.get(&key) {
                        sum += z;
                        count += 1.0;
                    }
                }
                (count > 0.0).then(|| {
                    let g = Geodetic::from_ecef(self.frame.enu_to_ecef(Vec3::new(x, y, 0.0)));
                    sum / count + GEOID_TOKYO_M - g.height_m - self.terrain[k]
                })
            })
            .collect();
        let known: Vec<f64> = shift.iter().copied().flatten().collect();
        let mut edge: Vec<usize> = (0..n * n).filter(|&k| shift[k].is_some()).collect();
        while !edge.is_empty() {
            // The ring of nodes next to the known ones: their mean.
            let mut ring: std::collections::BTreeMap<usize, (f64, f64)> =
                std::collections::BTreeMap::new();
            for &k in &edge {
                let (i, j) = (k % n, k / n);
                let around = [
                    (i > 0).then(|| k - 1),
                    (i + 1 < n).then_some(k + 1),
                    (j > 0).then(|| k - n),
                    (j + 1 < n).then_some(k + n),
                ];
                for m in around.into_iter().flatten().filter(|&m| shift[m].is_none()) {
                    let r = ring.entry(m).or_default();
                    r.0 += shift[k].expect("known");
                    r.1 += 1.0;
                }
            }
            edge = ring.keys().copied().collect();
            for (m, (sum, count)) in ring {
                shift[m] = Some(sum / count);
            }
        }
        for (z, d) in self.terrain.iter_mut().zip(&shift) {
            *z += d.unwrap_or(0.0);
        }
        known
    }

    /// Adds the street furniture LOD2 models leave out along a route: utility
    /// poles and signposts every 6-14 m (an irregular, fixed sequence) about
    /// 0.8 m in front of the facades on both sides, and a vending machine
    /// against the facade at every fourth spot. With ways planned over the
    /// sidewalks, the poles stand at the curb. They are part of the city
    /// for the sensors and the prior map (GNSS treats them as small
    /// absorbers). Returns how many were placed.
    pub(crate) fn add_street_furniture(&mut self, route: &[(f64, f64)]) -> usize {
        const SPACING_M: [f64; 8] = [6.0, 9.0, 13.0, 7.0, 11.0, 8.0, 14.0, 10.0];
        let mut triangles = self.mesh.triangles().to_vec();
        let mut placed: Vec<(f64, f64)> = Vec::new();
        let mut object = self.buildings.len() as u32 + 1_000_000;
        let (mut k, mut carry) = (0_usize, 0.0);
        for leg in route.windows(2) {
            let (a, b) = (leg[0], leg[1]);
            let length = (b.0 - a.0).hypot(b.1 - a.1);
            if length < 1.0e-6 {
                continue;
            }
            let (dx, dy) = ((b.0 - a.0) / length, (b.1 - a.1) / length);
            let mut s = SPACING_M[k % SPACING_M.len()] - carry;
            while s < length {
                let (px, py) = (a.0 + dx * s, a.1 + dy * s);
                let ground = self.ground_m(px, py);
                for side in [-1.0, 1.0] {
                    let (nx, ny) = (-dy * side, dx * side);
                    let Some((h, _)) = self.mesh.raycast(
                        Vec3::new(px, py, ground + 1.0),
                        Vec3::new(nx, ny, 0.0),
                        25.0,
                    ) else {
                        continue;
                    };
                    let vending = k % 4 == 3;
                    let offset = if vending { h - 0.4 } else { h - 0.8 };
                    let mut spot = (px + nx * offset, py + ny * offset);
                    if let Some(ways) = &self.ways {
                        // Off the carriageway and out of the robot's way;
                        // poles stand at the curb where there is a sidewalk.
                        if !vending {
                            if let Some(curb) = ways.curb((px, py), (nx, ny), h, k % 2 == 0) {
                                spot = curb;
                            }
                        }
                        if !ways.may_stand(spot) {
                            continue;
                        }
                    } else if offset < 1.8 {
                        continue;
                    }
                    let (cx, cy) = spot;
                    if placed.iter().any(|q| (q.0 - cx).hypot(q.1 - cy) < 3.0) {
                        continue;
                    }
                    let z = self.ground_m(cx, cy);
                    let (half_along, half_across, height) = if vending {
                        (0.5, 0.35, 1.8)
                    } else {
                        (0.15, 0.15, 8.0)
                    };
                    // Axis-aligned along the street direction's dominant axis.
                    let (hx, hy) = if dx.abs() > dy.abs() {
                        (half_along, half_across)
                    } else {
                        (half_across, half_along)
                    };
                    triangles.extend(rne_gnss::box_triangles(
                        Vec3::new(cx - hx, cy - hy, z - 0.5),
                        Vec3::new(cx + hx, cy + hy, z + height),
                        SurfaceMaterial::ABSORBER,
                        object,
                    ));
                    object += 1;
                    placed.push((cx, cy));
                }
                k += 1;
                s += SPACING_M[k % SPACING_M.len()];
            }
            carry = length - (s - SPACING_M[k % SPACING_M.len()]);
        }
        self.mesh = Arc::new(TriangleMesh::new(triangles));
        placed.len()
    }

    /// Adds what OpenStreetMap maps within [`OSM_REACH_M`] of a route and
    /// LOD2 leaves out: hedges (`barrier=hedge`, 1.0 m tall and 0.8 m
    /// wide), fences (`barrier=fence`, 1.2 m, 0.1 m thick) and low walls
    /// (`barrier=wall` or `retaining_wall`, 1.0 m, 0.25 m thick) as boxes along
    /// each way, cut into pieces of at most 5 m, and trees (`natural=tree`)
    /// as 0.4 m trunks 3 m tall. A `height` tag overrides the default.
    /// Nothing within 1.5 m of the route itself is placed (the mapped
    /// position is a metre or two off, and the route was planned without
    /// them). Like the street furniture they are in the city for the
    /// sensors, and small absorbers for GNSS. The city has them where
    /// OpenStreetMap does; the robot's survey of them is off by an error
    /// of `survey_sigma_m` (1-sigma per axis), fixed per way and per tree:
    /// see [`Self::as_surveyed`].
    pub(crate) fn add_osm_scenery(
        &mut self,
        osm: &rne_opendata::OsmData,
        route: &[(f64, f64)],
        survey_sigma_m: f64,
    ) -> OsmScenery {
        const PIECE_M: f64 = 5.0;
        let local = |(lat, lon): (f64, f64)| {
            let p = self
                .frame
                .ecef_to_enu(Geodetic::from_degrees(lat, lon, 0.0).to_ecef());
            (p.x, p.y)
        };
        let from_route = |x: f64, y: f64| {
            route
                .windows(2)
                .map(|s| segment_distance((x, y), s[0], s[1]))
                .fold(f64::INFINITY, f64::min)
        };
        let mut triangles = self.mesh.triangles().to_vec();
        let mut object = self.buildings.len() as u32 + 2_000_000;
        let mut added = OsmScenery::default();
        let mut hedges = self.hedges.as_ref().clone();
        let mut survey_error = self.osm_survey_error.as_ref().clone();
        let mut footprints = self.osm_pieces.as_ref().clone();
        // The survey's error for an OSM id: a 2D Gaussian, fixed per id.
        let error = |id: i64| {
            let key = id as u64;
            let u = 1.0 - crate::lidar3d::unit_hash(key, 0x05E1);
            let angle = std::f64::consts::TAU * crate::lidar3d::unit_hash(key, 0x05E2);
            let r = survey_sigma_m * (-2.0 * u.ln()).sqrt();
            (r * angle.cos(), r * angle.sin())
        };
        for way in &osm.ways {
            let (default_height, thickness, hedge) = match way.tag("barrier") {
                Some("hedge") => (1.0, 0.8, true),
                Some("fence") => (1.2, 0.1, false),
                Some("wall" | "retaining_wall") => (1.0, 0.25, false),
                _ => continue,
            };
            let height = way
                .tag("height")
                .and_then(|h| h.trim_end_matches(" m").parse::<f64>().ok())
                .filter(|h| *h > 0.0 && *h < 10.0)
                .unwrap_or(default_height);
            let points: Vec<(f64, f64)> = way
                .nodes
                .iter()
                .filter_map(|id| osm.nodes.get(id).copied().map(local))
                .collect();
            for pair in points.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                let length = (b.0 - a.0).hypot(b.1 - a.1);
                let pieces = (length / PIECE_M).ceil().max(1.0) as usize;
                for k in 0..pieces {
                    let t0 = k as f64 / pieces as f64;
                    let t1 = (k + 1) as f64 / pieces as f64;
                    let p0 = (a.0 + (b.0 - a.0) * t0, a.1 + (b.1 - a.1) * t0);
                    let p1 = (a.0 + (b.0 - a.0) * t1, a.1 + (b.1 - a.1) * t1);
                    let (cx, cy) = (0.5 * (p0.0 + p1.0), 0.5 * (p0.1 + p1.1));
                    let near = segment_distance_to_route(route, p0, p1);
                    if near < OSM_CLEAR_M || from_route(cx, cy) > OSM_REACH_M {
                        continue;
                    }
                    let piece = length / pieces as f64;
                    let yaw = (b.1 - a.1).atan2(b.0 - a.0);
                    triangles.extend(oriented_box(
                        (cx, cy, self.ground_m(cx, cy)),
                        yaw,
                        (piece, thickness, height),
                        object,
                    ));
                    survey_error.insert(object, error(way.id));
                    footprints.push(OsmPiece {
                        group: way.id,
                        object,
                        center: (cx, cy),
                        yaw,
                        size_m: (piece, thickness),
                    });
                    if hedge {
                        hedges.push(HedgePiece {
                            center: (cx, cy),
                            yaw,
                            length_m: piece,
                            width_m: thickness,
                            object,
                        });
                    }
                    object += 1;
                    if hedge {
                        added.hedges_m += piece;
                    } else {
                        added.fences_m += piece;
                    }
                }
            }
        }
        let trees = osm.node_tags.iter().filter_map(|(id, tags)| {
            (tags.get("natural").map(String::as_str) == Some("tree"))
                .then(|| osm.nodes.get(id).map(|&p| (*id, local(p))))
                .flatten()
        });
        for (id, (x, y)) in trees {
            if from_route(x, y) < OSM_CLEAR_M || from_route(x, y) > OSM_REACH_M {
                continue;
            }
            survey_error.insert(object, error(id));
            footprints.push(OsmPiece {
                // Node and way ids are separate: trees go negative.
                group: -id,
                object,
                center: (x, y),
                yaw: 0.0,
                size_m: (0.4, 0.4),
            });
            triangles.extend(oriented_box(
                (x, y, self.ground_m(x, y)),
                0.0,
                (0.4, 0.4, 3.0),
                object,
            ));
            object += 1;
            added.trees += 1;
        }
        self.mesh = Arc::new(TriangleMesh::new(triangles));
        self.hedges = Arc::new(hedges);
        self.osm_survey_error = Arc::new(survey_error);
        self.osm_pieces = Arc::new(footprints);
        added
    }

    /// Where the survey puts an OpenStreetMap object against where it
    /// stands, m (zero for anything else).
    pub(crate) fn osm_survey_error(&self, object: u32) -> (f64, f64) {
        self.osm_survey_error
            .get(&object)
            .copied()
            .unwrap_or((0.0, 0.0))
    }

    /// The same city with its OpenStreetMap objects standing elsewhere:
    /// each object in `moves` moved by that much in the world (its mesh,
    /// footprint and hedge piece), while the prior map keeps it where it
    /// was (its survey error takes the opposite move).
    pub(crate) fn with_osm_relocated(&self, moves: &HashMap<u32, (f64, f64)>) -> Self {
        let shifted = |object: u32, (x, y): (f64, f64)| {
            let (dx, dy) = moves.get(&object).copied().unwrap_or((0.0, 0.0));
            (x + dx, y + dy)
        };
        let triangles = self
            .mesh
            .triangles()
            .iter()
            .filter_map(|tri| match moves.get(&tri.object) {
                Some(&(dx, dy)) => MeshTriangle::new(
                    tri.vertices.map(|p| Vec3::new(p.x + dx, p.y + dy, p.z)),
                    tri.material,
                    tri.object,
                ),
                None => Some(*tri),
            })
            .collect();
        let mut survey_error = self.osm_survey_error.as_ref().clone();
        for (object, (dx, dy)) in moves {
            if let Some(e) = survey_error.get_mut(object) {
                *e = (e.0 - dx, e.1 - dy);
            }
        }
        Self {
            mesh: Arc::new(TriangleMesh::new(triangles)),
            osm_pieces: Arc::new(
                self.osm_pieces
                    .iter()
                    .map(|p| OsmPiece {
                        center: shifted(p.object, p.center),
                        ..*p
                    })
                    .collect(),
            ),
            hedges: Arc::new(
                self.hedges
                    .iter()
                    .map(|h| HedgePiece {
                        center: shifted(h.object, h.center),
                        ..*h
                    })
                    .collect(),
            ),
            osm_survey_error: Arc::new(survey_error),
            ..self.clone()
        }
    }

    /// The same city with its survey corrected: each OpenStreetMap object
    /// in `moves` moved by that much in the prior map (`crate::remap`).
    pub(crate) fn with_survey_moved(&self, moves: &HashMap<u32, (f64, f64)>) -> Self {
        let mut survey_error = self.osm_survey_error.as_ref().clone();
        for (object, (dx, dy)) in moves {
            if let Some(e) = survey_error.get_mut(object) {
                *e = (e.0 + dx, e.1 + dy);
            }
        }
        Self {
            osm_survey_error: Arc::new(survey_error),
            ..self.clone()
        }
    }

    /// The city as the robot's survey has it: each OpenStreetMap object
    /// moved by its survey error, the rest unchanged. `None` when there is
    /// no OSM scenery, or its survey is exact.
    pub(crate) fn as_surveyed(&self) -> Option<Self> {
        if self.osm_survey_error.values().all(|e| *e == (0.0, 0.0)) {
            return None;
        }
        Some(self.with_osm_moved(true))
    }

    /// The city's buildings (and bridges) alone: no street furniture
    /// (`add_street_furniture`) and no OpenStreetMap objects.
    pub(crate) fn buildings_only(&self) -> Self {
        let first_furniture = self.buildings.len() as u32 + 1_000_000;
        let triangles = self
            .mesh
            .triangles()
            .iter()
            .filter(|tri| tri.object < first_furniture)
            .copied()
            .collect();
        Self {
            mesh: Arc::new(TriangleMesh::new(triangles)),
            ..self.clone()
        }
    }

    /// The city without its OpenStreetMap objects; `None` when it has none.
    pub(crate) fn without_osm(&self) -> Option<Self> {
        (!self.osm_survey_error.is_empty()).then(|| self.with_osm_moved(false))
    }

    /// The OSM objects moved by their survey errors, or left out.
    fn with_osm_moved(&self, keep: bool) -> Self {
        let triangles = self
            .mesh
            .triangles()
            .iter()
            .filter_map(|tri| match self.osm_survey_error.get(&tri.object) {
                Some(&(dx, dy)) if keep => MeshTriangle::new(
                    tri.vertices.map(|p| Vec3::new(p.x + dx, p.y + dy, p.z)),
                    tri.material,
                    tri.object,
                ),
                Some(_) => None,
                None => Some(*tri),
            })
            .collect();
        Self {
            mesh: Arc::new(TriangleMesh::new(triangles)),
            ..self.clone()
        }
    }

    /// The same city with other surface materials: walls of buildings at
    /// least `glass_from_m` tall as glass curtain walls, and, when `wet`,
    /// rain-wet surfaces (stronger reflectors).
    pub(crate) fn restyled(&self, glass_from_m: f64, wet: bool) -> Self {
        let triangles = self
            .mesh
            .triangles()
            .iter()
            .map(|tri| {
                let mut tri = *tri;
                if tri.material != SurfaceMaterial::ABSORBER {
                    // Street furniture keeps its material.
                    if let Some(building) = self.buildings.get(tri.object as usize) {
                        let height = building.z_range.1 - building.z_range.0;
                        tri.material = if tri.normal.z <= 0.7 && height >= glass_from_m {
                            SurfaceMaterial::GLASS
                        } else {
                            SurfaceMaterial::CONCRETE
                        };
                    }
                    if wet {
                        tri.material = crate::crowd::wet(tri.material);
                    }
                }
                tri
            })
            .collect();
        Self {
            mesh: Arc::new(TriangleMesh::new(triangles)),
            ..self.clone()
        }
    }

    /// Roof height under a point (for drawing), or `None` on open ground.
    pub(crate) fn roof_m(&self, x: f64, y: f64) -> Option<f64> {
        let top = 1000.0;
        self.mesh
            .raycast(Vec3::new(x, y, top), Vec3::NEG_Z, 2.0 * top)
            .map(|(t, _)| top - t)
    }
}

/// How far from the route [`PlateauCity::add_osm_scenery`] adds objects:
/// the LiDAR's range, m.
pub(crate) const OSM_REACH_M: f64 = 40.0;

/// How close to the route an OSM object may stand, m: the route is drawn
/// through PLATEAU's streets, and an object nearer than this would stand
/// in the way.
pub(crate) const OSM_CLEAR_M: f64 = 1.5;

/// One OpenStreetMap object's footprint (a piece of a way, or a tree):
/// a box where it stands, ENU m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct OsmPiece {
    /// The OSM way (or, negated, the tree node) the piece belongs to: the
    /// survey error is the same over it.
    pub(crate) group: i64,
    /// The mesh object id.
    pub(crate) object: u32,
    /// Where the piece stands, m.
    pub(crate) center: (f64, f64),
    pub(crate) yaw: f64,
    /// Length along `yaw` and width across it, m.
    pub(crate) size_m: (f64, f64),
}

impl OsmPiece {
    /// Whether the piece, moved by `shift`, keeps [`OSM_CLEAR_M`] from the
    /// route (its centre line, as `PlateauCity::add_osm_scenery` checks).
    pub(crate) fn clear_of(&self, route: &[(f64, f64)], shift: (f64, f64)) -> bool {
        let (c, s) = (self.yaw.cos(), self.yaw.sin());
        let half = 0.5 * self.size_m.0;
        let (x, y) = (self.center.0 + shift.0, self.center.1 + shift.1);
        segment_distance_to_route(
            route,
            (x - c * half, y - s * half),
            (x + c * half, y + s * half),
        ) >= OSM_CLEAR_M
    }
}

/// One piece of a hedge as surveyed: a box `length_m` along `yaw` and
/// `width_m` across, centred on `center` (ENU m).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct HedgePiece {
    pub(crate) center: (f64, f64),
    pub(crate) yaw: f64,
    pub(crate) length_m: f64,
    pub(crate) width_m: f64,
    /// The mesh object id (a stable key for its per-run change).
    pub(crate) object: u32,
}

impl HedgePiece {
    /// Whether a point is inside the piece when it is `width_m` wide.
    pub(crate) fn contains(&self, (x, y): (f64, f64), width_m: f64) -> bool {
        let (c, s) = (self.yaw.cos(), self.yaw.sin());
        let (dx, dy) = (x - self.center.0, y - self.center.1);
        (c * dx + s * dy).abs() <= 0.5 * self.length_m && (-s * dx + c * dy).abs() <= 0.5 * width_m
    }
}

/// What [`PlateauCity::add_osm_scenery`] added.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct OsmScenery {
    /// Hedges, m.
    pub(crate) hedges_m: f64,
    /// Fences and walls, m.
    pub(crate) fences_m: f64,
    /// Tree trunks.
    pub(crate) trees: usize,
}

/// Distance from a point to a segment, m.
fn segment_distance(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 {
        (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
}

/// The least distance between a short segment and a route, m (sampled
/// along the segment every 0.25 m).
fn segment_distance_to_route(route: &[(f64, f64)], p0: (f64, f64), p1: (f64, f64)) -> f64 {
    let steps = ((p1.0 - p0.0).hypot(p1.1 - p0.1) / 0.25).ceil().max(1.0) as usize;
    (0..=steps)
        .map(|i| {
            let t = i as f64 / steps as f64;
            let p = (p0.0 + (p1.0 - p0.0) * t, p0.1 + (p1.1 - p0.1) * t);
            route
                .windows(2)
                .map(|s| segment_distance(p, s[0], s[1]))
                .fold(f64::INFINITY, f64::min)
        })
        .fold(f64::INFINITY, f64::min)
}

/// A box standing on `(x, y, ground)`, `size` = (length along `yaw`,
/// width, height), sunk 0.5 m into the ground like the street furniture;
/// an absorber for GNSS.
pub(crate) fn oriented_box(
    (x, y, ground): (f64, f64, f64),
    yaw: f64,
    (length, width, height): (f64, f64, f64),
    object: u32,
) -> Vec<MeshTriangle> {
    let (c, s) = (yaw.cos(), yaw.sin());
    rne_gnss::box_triangles(
        Vec3::new(-0.5 * length, -0.5 * width, ground - 0.5),
        Vec3::new(0.5 * length, 0.5 * width, ground + height),
        SurfaceMaterial::ABSORBER,
        object,
    )
    .into_iter()
    .filter_map(|t| {
        let v = t
            .vertices
            .map(|p| Vec3::new(x + c * p.x - s * p.y, y + s * p.x + c * p.y, p.z));
        MeshTriangle::new(v, t.material, t.object)
    })
    .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_moved_osm_piece_must_keep_clear_of_the_route() {
        // A 5 m hedge along a route on the x axis, 2 m north of it.
        let route = [(-20.0, 0.0), (20.0, 0.0)];
        let hedge = OsmPiece {
            group: 1,
            object: 7,
            center: (0.0, 2.0),
            yaw: 0.0,
            size_m: (5.0, 0.8),
        };
        assert!(hedge.clear_of(&route, (0.0, 0.0)));
        assert!(hedge.clear_of(&route, (3.0, -0.5)));
        assert!(!hedge.clear_of(&route, (0.0, -0.6)));
        // Turned across the route, its end comes close.
        let across = OsmPiece {
            yaw: std::f64::consts::FRAC_PI_2,
            center: (0.0, 3.5),
            ..hedge
        };
        assert!(!across.clear_of(&route, (0.0, 0.0)));
    }

    #[test]
    fn the_terrain_moves_onto_surveyed_ground_and_carries_the_correction_out() {
        let mut city = PlateauCity::synthetic(
            "test",
            (35.6905, 139.6955),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            200.0,
            Scenery::default(),
        );
        // The road surveyed 3 m above the origin's level in a 20 m square.
        let level = Geodetic::from_ecef(city.frame.enu_to_ecef(Vec3::ZERO)).height_m;
        let ground: HashMap<(i64, i64), f64> = (-10..10)
            .flat_map(|i| (-10..10).map(move |j| ((i, j), level - GEOID_TOKYO_M + 3.0)))
            .collect();
        let before = city.ground_m(0.0, 0.0);
        let corrections = city.set_ground(&ground);
        assert!(!corrections.is_empty());
        for d in corrections {
            assert!((d - (3.0 - before)).abs() < 0.01, "{d}");
        }
        for (x, y) in [(0.0, 0.0), (7.3, -6.1), (60.0, 40.0)] {
            assert!((city.ground_m(x, y) - 3.0).abs() < 0.01, "{x}, {y}");
        }
        // Nothing surveyed: nothing moves.
        let same = city.ground_m(5.0, 5.0);
        assert!(city.set_ground(&HashMap::new()).is_empty());
        assert_eq!(city.ground_m(5.0, 5.0), same);
    }

    #[test]
    fn osm_hedges_fences_and_trees_stand_beside_the_route() {
        let center = (35.6905, 139.6955);
        let mut city = PlateauCity::synthetic(
            "test",
            center,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            200.0,
            Scenery::default(),
        );
        // Degrees per metre at the center.
        let (dlat, dlon) = (
            1.0 / 110_940.0,
            1.0 / (111_320.0 * center.0.to_radians().cos()),
        );
        let at = |x: f64, y: f64| (center.0 + y * dlat, center.1 + x * dlon);
        let mut osm = rne_opendata::OsmData::default();
        let mut node = |id: i64, x: f64, y: f64| {
            osm.nodes.insert(id, at(x, y));
            id
        };
        let hedge = vec![node(1, -20.0, 5.0), node(2, 20.0, 5.0)];
        let fence = vec![node(3, -20.0, -3.0), node(4, 20.0, -3.0)];
        // Across the route: only the parts at least 1.5 m off it stay.
        let across = vec![node(5, 10.0, -10.0), node(6, 10.0, 10.0)];
        let far = vec![node(7, -20.0, 80.0), node(8, 20.0, 80.0)];
        node(9, 0.0, 10.0);
        node(10, 0.0, 0.5);
        let way = |id: i64, nodes: Vec<i64>, kind: &str| rne_opendata::OsmWay {
            id,
            nodes,
            tags: [("barrier".to_string(), kind.to_string())].into(),
        };
        osm.ways = vec![
            way(100, hedge, "hedge"),
            way(101, fence, "fence"),
            way(102, across, "hedge"),
            way(103, far, "hedge"),
        ];
        for id in [9, 10] {
            osm.node_tags
                .insert(id, [("natural".to_string(), "tree".to_string())].into());
        }
        let route = [(-30.0, 0.0), (30.0, 0.0)];
        let mut exact = city.clone();
        assert_eq!(exact.add_osm_scenery(&osm, &route, 0.0).trees, 1);
        assert!(exact.as_surveyed().is_none());
        let added = city.add_osm_scenery(&osm, &route, 1.0);
        // 40 m of hedge along the route and the 20 m across it less the
        // pieces (up to 5 m) over the route, and nothing 80 m away. The
        // test's degrees-to-metres scale is a little off the ENU frame's.
        assert!(
            added.hedges_m > 40.0 + 10.0 && added.hedges_m < 40.0 + 17.0,
            "{added:?}"
        );
        assert!((added.fences_m - 40.0).abs() < 0.2, "{added:?}");
        // The tree on the route is left out.
        assert_eq!(added.trees, 1);
        // A scan at 0.3 m from the route sees the hedge 5 m to the north
        // (its near face 0.4 m closer) and the fence 3 m to the south.
        let up = |x: f64, d: Vec3| {
            city.mesh
                .raycast(Vec3::new(x, 0.0, 0.3), d, 30.0)
                .map(|h| h.0)
        };
        let north = up(-5.0, Vec3::new(0.0, 1.0, 0.0)).expect("hedge");
        assert!((north - 4.6).abs() < 0.05, "{north}");
        let south = up(-5.0, Vec3::new(0.0, -1.0, 0.0)).expect("fence");
        assert!((south - 2.95).abs() < 0.05, "{south}");
        // The hedge is 1 m tall: a beam at 1.5 m passes over it.
        let over = city
            .mesh
            .raycast(Vec3::new(-5.0, 0.0, 1.5), Vec3::new(0.0, 1.0, 0.0), 30.0);
        assert!(over.is_none());
        // The survey has each way and tree off by its own error (here the
        // hedge's and the fence's, seen from the route), the buildings
        // and the rest where they are.
        let surveyed = city.as_surveyed().expect("survey error");
        let off = |d: Vec3, expected: f64| {
            let at = surveyed
                .mesh
                .raycast(Vec3::new(-5.0, 0.0, 0.3), d, 30.0)
                .map(|h| h.0)
                .expect("still there");
            at - expected
        };
        let (hedge_off, fence_off) = (
            off(Vec3::new(0.0, 1.0, 0.0), north),
            off(Vec3::new(0.0, -1.0, 0.0), south),
        );
        assert!(
            hedge_off.abs() > 1e-3 && hedge_off.abs() < 4.0,
            "{hedge_off}"
        );
        assert!(
            fence_off.abs() > 1e-3 && fence_off.abs() < 4.0,
            "{fence_off}"
        );
        assert!((hedge_off - fence_off).abs() > 1e-3);
        assert_eq!(surveyed.mesh.triangles().len(), city.mesh.triangles().len());
    }
}
