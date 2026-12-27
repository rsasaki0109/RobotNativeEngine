//! The open maps against Tokyo's airborne laser point cloud
//! (`--pointcloud-survey`).
//!
//! Tokyo publishes its 23 wards as a classified laser point cloud (2023,
//! 16+ points per square metre; `scripts/fetch_open_geodata.py tokyopc`).
//! It is a survey of what stands there, independent of PLATEAU and
//! OpenStreetMap, so it measures how far off those are:
//!
//! * each OSM hedge, fence and tree, moved onto the point cloud's returns
//!   at the planar LiDAR's height near it as `--osm-remap` moves it onto a
//!   run's scans ([`crate::remap::fit`]): what `--osm-survey-error` only
//!   assumed;
//! * PLATEAU's building footprints against where the point cloud stands
//!   tall: the shift that best lines them up, and how well they overlap.

mod changes;

use crate::nav::{build_prior_map, distance_to_route};
use crate::plateau::PlateauCity;
use crate::remap;
use crate::standing::Return;
use changes::Changes;
use rne_gnss::Geodetic;
use rne_gnss::TriangleMesh;
use rne_math::Vec3;
use rne_opendata::{geodetic_to_plane, sheet_500, LasPoints, CLASS_GROUND};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::PathBuf;
use std::sync::Arc;

/// The plane rectangular zone of Tokyo's data.
const ZONE: u8 = 9;

/// How far from the route points are kept, m (the OSM scenery's reach).
const REACH_M: f64 = 45.0;

/// The ground grid's cell, m.
const GROUND_CELL_M: f64 = 1.0;

/// Returns this high above the ground are what the planar LiDAR (0.3 m)
/// and the OSM objects (hedges 1 m, fences 1.2 m) share, m.
const LOW_BAND_M: (f64, f64) = (0.15, 1.2);

/// A cell is built over when most of the returns this far above the
/// ground in it are single (a roof; leaves give several per pulse), m.
const TALL_M: f64 = 3.0;

/// The footprint comparison's cell, m.
const FOOTPRINT_CELL_M: f64 = 0.5;

/// How far the footprint comparison shifts PLATEAU, m.
const FOOTPRINT_SEARCH_M: f64 = 3.0;

/// Returns this high above the ground are taken for something standing on
/// it in the planar LiDAR's way (0.3 m up): hedges, planters, bicycles,
/// cars, poles, m. An airborne survey sees their tops, not under them; a
/// tree's canopy (above) is left out, and with it the trunk under it.
const CLUTTER_BAND_M: (f64, f64) = (0.15, 1.6);

/// The cell the clutter is gathered in, m.
const CLUTTER_CELL_M: f64 = 0.2;

/// Returns a clutter cell's 3 x 3 neighbourhood needs, so that a stray
/// return does not stand a post in the street.
const CLUTTER_MIN_RETURNS: u32 = 3;

/// Clutter this close to the route is cleared, m: the route is drawn
/// through PLATEAU's streets, and whatever stood on it on the survey day
/// (a parked car, a delivery van) would block it.
const CLUTTER_ROUTE_CLEAR_M: f64 = 1.0;

/// The point cloud near a route, in the city's ENU frame.
struct Cloud {
    /// Non-ground returns: east, north, height above the ground, and
    /// whether the pulse had more than one return (leaves let the beam
    /// through; roofs and walls do not).
    points: Vec<([f32; 3], bool)>,
    /// How many ground cells had a ground return.
    ground_cells: usize,
    /// The mean height of the ground returns per [`GROUND_CELL_M`] cell, m
    /// above Tokyo Peil.
    ground: HashMap<(i64, i64), f64>,
    sheets: Vec<String>,
    /// Returns left out as of something only passing (`--standing-only`).
    gone: usize,
}

/// Plane rectangular coordinates to the city's ENU, as an affine map fitted
/// on three points a hundred metres apart (exact to well under a
/// millimetre over a few hundred metres).
struct PlaneToEnu {
    origin: (f64, f64),
    east: (f64, f64),
    north: (f64, f64),
}

impl PlaneToEnu {
    fn new(city: &PlateauCity) -> Self {
        let plane = |e: f64, n: f64| {
            let g = Geodetic::from_ecef(city.frame.enu_to_ecef(Vec3::new(e, n, 0.0)));
            geodetic_to_plane(
                ZONE,
                g.latitude_rad.to_degrees(),
                g.longitude_rad.to_degrees(),
            )
            .expect("zone IX")
        };
        let (p0, pe, pn) = (plane(0.0, 0.0), plane(100.0, 0.0), plane(0.0, 100.0));
        // ENU = A (plane - p0); A is the inverse of the columns
        // (pe - p0) / 100 and (pn - p0) / 100.
        let (a, b) = ((pe.0 - p0.0) / 100.0, (pn.0 - p0.0) / 100.0);
        let (c, d) = ((pe.1 - p0.1) / 100.0, (pn.1 - p0.1) / 100.0);
        let det = a * d - b * c;
        Self {
            origin: p0,
            east: (d / det, -b / det),
            north: (-c / det, a / det),
        }
    }

    fn enu(&self, x: f64, y: f64) -> (f64, f64) {
        let (dx, dy) = (x - self.origin.0, y - self.origin.1);
        (
            self.east.0 * dx + self.east.1 * dy,
            self.north.0 * dx + self.north.1 * dy,
        )
    }
}

/// `--pointcloud-survey`: compares the area's OSM scenery and PLATEAU
/// buildings with the point cloud and prints what it finds.
pub(crate) fn run(city: &PlateauCity, route: &[(f64, f64)]) -> Result<(), String> {
    let started = std::time::Instant::now();
    let cloud = load(city, route)?;
    println!(
        "  point cloud: sheets {}; {} m² of ground returns and {} other returns within {REACH_M:.0} m of the route ({:.1} s)",
        cloud.sheets.join(" "),
        cloud.ground_cells,
        cloud.points.len(),
        started.elapsed().as_secs_f64()
    );
    osm_against_cloud(city, route, &cloud);
    footprints_against_cloud(city, route, &cloud);
    Ok(())
}

/// What the point cloud has standing low near the route
/// ([`CLUTTER_BAND_M`]), for `--pointcloud-world`.
pub(crate) struct Clutter {
    /// The centres of the [`CLUTTER_CELL_M`] cells with something in
    /// them, ENU m.
    pub(crate) cells: Vec<(f64, f64)>,
    /// The cell size, m.
    pub(crate) cell_m: f64,
    /// Cells cleared from the route's way ([`CLUTTER_ROUTE_CLEAR_M`]).
    pub(crate) cleared: usize,
}

/// The point cloud's low returns near the route, gathered in cells: all
/// of them (the world for `--pointcloud-world`), and those of pulses that
/// came back once (the map for `--pointcloud-map`: walls, planters,
/// bollards, cars; leaves let the beam through and return it several
/// times, and the scans they give are left out of the matches as
/// unmapped).
pub(crate) fn clutter(
    city: &PlateauCity,
    route: &[(f64, f64)],
) -> Result<(Clutter, Clutter), String> {
    let cloud = load(city, route)?;
    Ok((
        clutter_cells(&cloud, route, false),
        clutter_cells(&cloud, route, true),
    ))
}

/// Gathers the cloud's low returns in cells; `solid_only` keeps the
/// pulses that came back once.
fn clutter_cells(cloud: &Cloud, route: &[(f64, f64)], solid_only: bool) -> Clutter {
    let key = |x: f64| (x / CLUTTER_CELL_M).floor() as i64;
    let mut counts: HashMap<(i64, i64), u32> = HashMap::new();
    for (p, _) in cloud
        .points
        .iter()
        .filter(|(_, several)| !(solid_only && *several))
    {
        if (CLUTTER_BAND_M.0..=CLUTTER_BAND_M.1).contains(&f64::from(p[2])) {
            *counts
                .entry((key(f64::from(p[0])), key(f64::from(p[1]))))
                .or_default() += 1;
        }
    }
    let mut cleared = 0;
    let cells = counts
        .keys()
        .filter(|&&(i, j)| {
            let around: u32 = (-1..=1)
                .flat_map(|di| (-1..=1).map(move |dj| (i + di, j + dj)))
                .filter_map(|k| counts.get(&k))
                .sum();
            around >= CLUTTER_MIN_RETURNS
        })
        .map(|&(i, j)| {
            (
                (i as f64 + 0.5) * CLUTTER_CELL_M,
                (j as f64 + 0.5) * CLUTTER_CELL_M,
            )
        })
        .filter(|&(x, y)| {
            let clear = distance_to_route(route, x, y) >= CLUTTER_ROUTE_CLEAR_M;
            cleared += usize::from(!clear);
            clear
        })
        .collect();
    Clutter {
        cells,
        cell_m: CLUTTER_CELL_M,
        cleared,
    }
}

/// The voxel of the 3D world, m.
const VOXEL_M: f64 = 0.3;
/// Height above the ground of the lowest voxel's floor, m (below it is the
/// ground's own return).
const VOXEL_BASE_M: f64 = 0.15;
/// Voxel levels per column (one bit each): up to 19.35 m.
const VOXEL_LEVELS: usize = 64;
/// Within [`CLUTTER_ROUTE_CLEAR_M`] of the route, voxels below this height
/// are cleared (a canopy over the way stays), m.
const VOXEL_CLEAR_BELOW_M: f64 = 2.5;

/// A crown ([`Voxels::crowns`]) is mostly leaves with nothing under it
/// below this height, m.
const CROWN_MIN_BASE_M: f64 = 2.0;
/// ... and reaches at least this high, m.
const CROWN_MIN_TOP_M: f64 = 4.0;
/// Tree tops closer than this are one tree, m (`--tree-spacing` sets
/// another: [`tree_spacing_m`]).
const TREE_SPACING_M: f64 = 4.0;

/// `--tree-spacing <m>`: tree tops closer than this are one tree; 4 m
/// without it.
pub(crate) fn tree_spacing_m() -> f64 {
    static SPACING: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *SPACING.get_or_init(|| {
        crate::flags::args()
            .skip_while(|a| a != "--tree-spacing")
            .nth(1)
            .and_then(|v| v.parse().ok())
            .filter(|m: &f64| *m > 0.0)
            .unwrap_or(TREE_SPACING_M)
    })
}
/// A trunk's side, m (a street tree's trunk is 0.2-0.4 m across).
const TRUNK_SIDE_M: f64 = 0.3;
/// No trunk is placed this close to the route, m (as OpenStreetMap's trees).
const TRUNK_ROUTE_CLEAR_M: f64 = 1.5;

/// A listed tree's trunk is at least this thick, and at most, m.
const LISTED_TRUNK_SIDE_M: (f64, f64) = (0.1, 1.2);
/// A listed tree stands for the inferred trunks within this much of it, or
/// within half its crown's width if that is more, m.
const LISTED_TREE_REACH_M: f64 = 2.0;
/// A listed tree with no crown of the point cloud over it branches out this
/// high, m.
const LISTED_CROWN_BASE_M: f64 = 2.5;

/// A tree trunk `--trunks` stands under a crown of the point cloud, or
/// `--street-trees` where Tokyo's register lists a tree.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Trunk {
    /// East, north, m.
    pub(crate) at: (f64, f64),
    /// The ground under it, m.
    pub(crate) ground_m: f64,
    /// Up to the crown, above the ground, m.
    pub(crate) height_m: f64,
    /// Its square section's side, m.
    pub(crate) side_m: f64,
    /// From the register (`--street-trees`), not inferred.
    pub(crate) listed: bool,
}

/// `--trunks`: the point-cloud world's trees stand on trunks
/// ([`cloud_world`]), and the map has them, leaves or not.
/// `--street-trees` implies it.
pub(crate) fn trunks() -> bool {
    static TRUNKS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *TRUNKS.get_or_init(|| street_trees() || crate::flags::args().any(|a| a == "--trunks"))
}

/// `--street-trees`: the trees along the metropolitan roads stand where
/// Tokyo's register has them, as thick as their listed girth
/// ([`listed_trees`]); elsewhere the trunks are inferred from the crowns.
pub(crate) fn street_trees() -> bool {
    static LISTED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *LISTED.get_or_init(|| crate::flags::args().any(|a| a == "--street-trees"))
}

/// A tree of the register: where it stands (east, north, m), its trunk's
/// girth (m, if listed) and its crown's width (m, if listed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ListedTree {
    pub(crate) at: (f64, f64),
    pub(crate) girth_m: Option<f64>,
    pub(crate) crown_m: Option<f64>,
}

/// The register's tall trees within [`REACH_M`] of `route`, from
/// `target/opendata/gairoju/tall_trees.csv`
/// (`scripts/fetch_open_geodata.py gairoju`; Tokyo Metropolitan Government
/// Bureau of Construction, 都道の街路樹, CC BY).
pub(crate) fn listed_trees(
    city: &PlateauCity,
    route: &[(f64, f64)],
) -> Result<Vec<ListedTree>, String> {
    let path = "target/opendata/gairoju/tall_trees.csv";
    let text = std::fs::read_to_string(path).map_err(|e| {
        format!("{path}: {e}: run `python3 scripts/fetch_open_geodata.py gairoju` first")
    })?;
    let (lat0, lon0) = {
        let g = Geodetic::from_ecef(city.frame.enu_to_ecef(Vec3::ZERO));
        (g.latitude_rad.to_degrees(), g.longitude_rad.to_degrees())
    };
    Ok(parse_listed_trees(&text, (lat0, lon0), |lat, lon| {
        let p = city
            .frame
            .ecef_to_enu(Geodetic::from_degrees(lat, lon, 0.0).to_ecef());
        let at = (p.x, p.y);
        (distance_to_route(route, at.0, at.1) <= REACH_M).then_some(at)
    }))
}

/// The rows of the register (`lon,lat,girth_cm,crown_m,...`) within about
/// a kilometre of `near` (latitude, longitude), placed by `place`.
fn parse_listed_trees(
    text: &str,
    near: (f64, f64),
    place: impl Fn(f64, f64) -> Option<(f64, f64)>,
) -> Vec<ListedTree> {
    let number = |s: Option<&str>| s.and_then(|v| v.trim().parse::<f64>().ok());
    text.lines()
        .skip(1)
        .filter_map(|line| {
            let mut fields = line.split(',');
            let lon = number(fields.next())?;
            let lat = number(fields.next())?;
            if (lat - near.0).abs() > 0.01 || (lon - near.1).abs() > 0.012 {
                return None;
            }
            let girth_m = number(fields.next())
                .filter(|g| *g > 0.0)
                .map(|g| g / 100.0);
            let crown_m = number(fields.next()).filter(|c| *c > 0.0);
            Some(ListedTree {
                at: place(lat, lon)?,
                girth_m,
                crown_m,
            })
        })
        .collect()
}

/// The trunks: the listed trees (their side the girth's diameter, up to
/// the lowest crown voxel over them, else [`LISTED_CROWN_BASE_M`]), and the
/// inferred ones (`crowns`, as [`Voxels::crowns`]) that no listed tree
/// stands for; none within [`TRUNK_ROUTE_CLEAR_M`] of the route.
fn place_trunks(
    crowns: &[((f64, f64), f64)],
    listed: &[ListedTree],
    route: &[(f64, f64)],
    ground: impl Fn(f64, f64) -> f64,
) -> Vec<Trunk> {
    let clear = |(x, y): (f64, f64)| distance_to_route(route, x, y) >= TRUNK_ROUTE_CLEAR_M;
    let reach = |t: &ListedTree| LISTED_TREE_REACH_M.max(0.5 * t.crown_m.unwrap_or(0.0));
    let apart = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
    let mut trunks: Vec<Trunk> = listed
        .iter()
        .filter(|t| clear(t.at))
        .map(|t| {
            let base = crowns
                .iter()
                .filter(|(at, _)| apart(*at, t.at) <= reach(t))
                .map(|&(_, base)| base)
                .fold(f64::INFINITY, f64::min);
            Trunk {
                at: t.at,
                ground_m: ground(t.at.0, t.at.1),
                height_m: if base.is_finite() {
                    base + VOXEL_M
                } else {
                    LISTED_CROWN_BASE_M
                },
                side_m: t.girth_m.map_or(TRUNK_SIDE_M, |g| {
                    (g / std::f64::consts::PI).clamp(LISTED_TRUNK_SIDE_M.0, LISTED_TRUNK_SIDE_M.1)
                }),
                listed: true,
            }
        })
        .collect();
    trunks.extend(
        crowns
            .iter()
            .filter(|&&(at, _)| clear(at) && listed.iter().all(|t| apart(at, t.at) > reach(t)))
            .map(|&(at, base)| Trunk {
                at,
                ground_m: ground(at.0, at.1),
                // Into the crown's lowest voxel.
                height_m: base + VOXEL_M,
                side_m: TRUNK_SIDE_M,
                listed: false,
            }),
    );
    trunks
}

/// The 3D LiDAR's world with `--pointcloud-world`: PLATEAU's buildings and
/// the point cloud in voxels.
#[derive(Debug)]
pub(crate) struct CloudWorld {
    /// PLATEAU's buildings, without OSM's objects or the synthetic poles.
    pub(crate) mesh: Arc<TriangleMesh>,
    /// What of the walls has changed since the map (`--street-changes`).
    changes: Option<Changes>,
    pub(crate) voxels: Voxels,
    /// The map's voxels ([`cloud_world`]).
    pub(crate) map: Voxels,
    /// With `--trunks`, the trunks under the crowns (in `mesh`, but for what
    /// `--street-changes` moves).
    pub(crate) trunks: Vec<Trunk>,
}

impl CloudWorld {
    /// The first of the world's buildings and trunks along a beam: the range, up
    /// to `max_t`, and the triangle.
    pub(crate) fn mesh_range(&self, origin: Vec3, dir: Vec3, max_t: f64) -> Option<(f64, usize)> {
        let (t, n) = self.mesh.raycast(origin, dir, max_t)?;
        let Some(changes) = self.changes else {
            return Some((t, n));
        };
        let wall = &self.mesh.triangles()[n];
        let t = changes.behind_wall((wall.object, wall.normal), (origin + dir * t, dir), t);
        (t <= max_t).then_some((t, n))
    }

    /// The trunks' sides as map points with normals, one per
    /// [`VOXEL_M`] of height on each side, like the voxels' faces.
    pub(crate) fn trunk_surface(&self) -> Vec<(Vec3, Vec3)> {
        let mut out = Vec::new();
        let mapped = map_trunks_flag();
        for t in self.trunks.iter().filter(|t| mapped.has(t)) {
            let half = 0.5 * t.side_m;
            let levels = (t.height_m / VOXEL_M).floor() as usize;
            for k in 0..levels {
                let z = t.ground_m + VOXEL_BASE_M + (k as f64 + 0.5) * VOXEL_M;
                for n in [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y] {
                    out.push((Vec3::new(t.at.0 + n.x * half, t.at.1 + n.y * half, z), n));
                }
            }
        }
        out
    }
}

/// Which trunks the 3D map has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum MapTrunks {
    /// Every trunk of the world.
    All,
    /// Those of the register (`--street-trees`).
    Listed,
    /// None.
    Without,
}

impl MapTrunks {
    fn has(self, trunk: &Trunk) -> bool {
        match self {
            Self::All => true,
            Self::Listed => trunk.listed,
            Self::Without => false,
        }
    }
}

/// `--map-trunks all|listed|none`: which of the world's trunks the map has.
/// An airborne survey sees no trunks, and those inferred from the crowns
/// stand no nearer a real one than chance.
fn map_trunks_flag() -> MapTrunks {
    let given = crate::flags::args()
        .skip_while(|a| a != "--map-trunks")
        .nth(1);
    match given.as_deref() {
        None | Some("all") => MapTrunks::All,
        Some("listed") => MapTrunks::Listed,
        Some("none") => MapTrunks::Without,
        Some(other) => panic!("--map-trunks {other}: all, listed or none"),
    }
}

/// `--standing-only`: leaves out of the point cloud what stood there on some
/// of the survey's passes only ([`crate::standing`]): people, vehicles.
pub(crate) fn standing_only_flag() -> bool {
    crate::flags::args().any(|a| a == "--standing-only")
}

/// `--clear-vehicles`: leaves out of the point cloud's world and map the
/// vehicles that stood or drove on the roads as the survey plane passed.
pub(crate) fn clear_vehicles_flag() -> bool {
    crate::flags::args().any(|a| a == "--clear-vehicles")
}

/// `--wall-offsets SIGMA_M`: the walls the 3D LiDAR sees stand off the
/// map's, each by its own normal draw ([`move_walls`]). 0 without the flag.
pub(crate) fn wall_offsets_flag() -> f64 {
    crate::flags::args()
        .skip_while(|a| a != "--wall-offsets")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .filter(|v: &f64| *v > 0.0)
        .unwrap_or(0.0)
}

/// Farthest a building's corner moves in [`move_walls`], in sigmas.
const MOVE_MAX_SIGMAS: f64 = 3.0;

/// Moves the walls of buildings along their normals by a fixed draw of
/// standard deviation `sigma_m` per side of a building (the eighth of the
/// compass it faces). A corner goes where its moved walls meet, so the
/// walls stay joined and the roof follows.
fn move_walls(triangles: &mut [rne_gnss::MeshTriangle], sigma_m: f64) {
    let corner = |object: u32, v: Vec3| {
        let mm = |x: f64| (x * 1000.0).round() as i64;
        (object, mm(v.x), mm(v.y))
    };
    // Per corner, the walls that meet there: side to normal.
    let mut corners: HashMap<(u32, i64, i64), BTreeMap<u8, Vec3>> = HashMap::new();
    for t in triangles.iter() {
        let Some(side) = crate::lidar3d::wall_side(t.normal) else {
            continue;
        };
        let n = Vec3::new(t.normal.x, t.normal.y, 0.0).normalize();
        for v in t.vertices {
            corners
                .entry(corner(t.object, v))
                .or_default()
                .entry(side)
                .or_insert(n);
        }
    }
    let moved: HashMap<_, Vec3> = corners
        .into_iter()
        .map(|(key, walls)| {
            // Least squares for the move that has each wall's offset along
            // its normal.
            let (mut xx, mut xy, mut yy, mut x, mut y) = (1.0e-3, 0.0, 1.0e-3, 0.0, 0.0);
            for (side, n) in walls {
                let offset = sigma_m * wall_draw(key.0, side);
                xx += n.x * n.x;
                xy += n.x * n.y;
                yy += n.y * n.y;
                x += n.x * offset;
                y += n.y * offset;
            }
            let det = xx * yy - xy * xy;
            let by = Vec3::new((yy * x - xy * y) / det, (xx * y - xy * x) / det, 0.0);
            let most = MOVE_MAX_SIGMAS * sigma_m;
            (key, by * (most / by.length().max(most)))
        })
        .collect();
    for t in triangles {
        let vertices = t.vertices.map(|v| {
            v + moved
                .get(&corner(t.object, v))
                .copied()
                .unwrap_or(Vec3::ZERO)
        });
        if let Some(new) = rne_gnss::MeshTriangle::new(vertices, t.material, t.object) {
            *t = new;
        }
    }
}

/// A fixed standard normal draw for a side of a building (another set of
/// draws with `--wall-seed K`).
fn wall_draw(object: u32, side: u8) -> f64 {
    static SEED: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
    let seed = SEED.get_or_init(|| {
        crate::flags::args()
            .skip_while(|a| a != "--wall-seed")
            .nth(1)
            .and_then(|v| v.parse().ok())
            .unwrap_or(0)
    });
    let key = seed << 40 | u64::from(object) << 3 | u64::from(side);
    let u = |salt| crate::lidar3d::unit_hash(key, salt);
    (-2.0 * (1.0 - u(71)).ln()).sqrt() * (std::f64::consts::TAU * u(72)).cos()
}

/// The road areas near a route, in cells of [`ROAD_CELL_M`].
pub(crate) struct RoadCells(std::collections::HashSet<(i64, i64)>);

/// The cell of [`RoadCells`], m.
const ROAD_CELL_M: f64 = 0.5;

impl RoadCells {
    /// The cells whose centres the road triangles cover.
    fn new(roads: &[[Vec3; 3]], route: &[(f64, f64)]) -> Self {
        let mut cells = std::collections::HashSet::new();
        for t in roads {
            let c = (t[0] + t[1] + t[2]) / 3.0;
            let reach = t.iter().fold(0.0_f64, |r, v| r.max((*v - c).length()));
            if distance_to_route(route, c.x, c.y) > REACH_M + reach {
                continue;
            }
            let cell = |v: f64| (v / ROAD_CELL_M).floor() as i64;
            let lo = t[0].min(t[1]).min(t[2]);
            let hi = t[0].max(t[1]).max(t[2]);
            for i in cell(lo.x)..=cell(hi.x) {
                for j in cell(lo.y)..=cell(hi.y) {
                    let (x, y) = (
                        (i as f64 + 0.5) * ROAD_CELL_M,
                        (j as f64 + 0.5) * ROAD_CELL_M,
                    );
                    let side = |a: Vec3, b: Vec3| (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x);
                    let s = [side(t[0], t[1]), side(t[1], t[2]), side(t[2], t[0])];
                    if s.iter().all(|&v| v >= 0.0) || s.iter().all(|&v| v <= 0.0) {
                        cells.insert((i, j));
                    }
                }
            }
        }
        Self(cells)
    }

    fn contains(&self, x: f64, y: f64) -> bool {
        self.0.contains(&(
            (x / ROAD_CELL_M).floor() as i64,
            (y / ROAD_CELL_M).floor() as i64,
        ))
    }
}

/// What [`Voxels::build`] changes of the survey.
#[derive(Clone, Copy, Default)]
struct Edits<'a> {
    /// A survey from some time ago (`--aged-map`).
    aged: bool,
    /// Without the voxels that are mostly leaves (`--leafless-map`).
    leafless: bool,
    /// Without the vehicles on these roads (`--clear-vehicles`).
    clear_vehicles: Option<&'a RoadCells>,
}

/// Nothing on wheels is higher than this, m; what reaches it is a pole, a
/// wall or a deck.
const VEHICLE_TOP_M: f64 = 4.0;
/// The lowest roof of a vehicle, m.
const VEHICLE_ROOF_M: f64 = 1.0;
/// Length and width of the vehicles taken out, as their voxels show them, m.
const VEHICLE_LENGTH_M: (f64, f64) = (2.4, 13.5);
const VEHICLE_WIDTH_M: (f64, f64) = (1.0, 3.4);
/// How much of its box a vehicle seen from above fills, at least.
const VEHICLE_FILL: f64 = 0.55;

/// Leaves out the vehicles on the road: groups of 8-connected columns
/// standing below [`VEHICLE_TOP_M`] on it that have a vehicle's length,
/// width and height, fill their box and are not mostly leaves. `kept` says
/// which voxels are leaves. Returns how many were left out.
fn clear_vehicles_from(
    columns: &mut HashMap<(i64, i64), u64>,
    kept: &HashMap<(i64, i64, i64), bool>,
    on_road: impl Fn(i64, i64) -> bool,
) -> usize {
    let top_levels = ((VEHICLE_TOP_M - VOXEL_BASE_M) / VOXEL_M).round() as u32;
    let below = (1_u64 << top_levels) - 1;
    // Something below the top, and nothing at it. (Of a bus the survey has
    // the roof only, hanging 3 m up.)
    let low = |bits: u64| bits & below != 0 && bits >> (top_levels - 1) & 1 == 0;
    let mut starts: Vec<(i64, i64)> = columns
        .iter()
        .filter(|&(&(i, j), &b)| low(b) && on_road(i, j))
        .map(|(&k, _)| k)
        .collect();
    starts.sort_unstable();
    let candidates: std::collections::HashSet<(i64, i64)> = starts.iter().copied().collect();
    let mut seen: BTreeSet<(i64, i64)> = BTreeSet::new();
    let mut vehicles = 0;
    for start in starts {
        if !seen.insert(start) {
            continue;
        }
        let (mut object, mut stack) = (vec![start], vec![start]);
        while let Some((i, j)) = stack.pop() {
            for (di, dj) in (-1..=1).flat_map(|di| (-1..=1).map(move |dj| (di, dj))) {
                let next = (i + di, j + dj);
                if candidates.contains(&next) && seen.insert(next) {
                    object.push(next);
                    stack.push(next);
                }
            }
        }
        let height = |k: &(i64, i64)| 64 - (columns[k] & below).leading_zeros();
        let roof = object.iter().map(height).max().unwrap_or(0);
        if VOXEL_BASE_M + f64::from(roof) * VOXEL_M < VEHICLE_ROOF_M {
            continue;
        }
        let (mut leaves, mut all) = (0_usize, 0_usize);
        for &(i, j) in &object {
            for k in 0..i64::from(top_levels) {
                if let Some(&l) = kept.get(&(i, j, k)) {
                    leaves += usize::from(l);
                    all += 1;
                }
            }
        }
        let (length, width) = extent(&object);
        let fill = object.len() as f64 * VOXEL_M * VOXEL_M / (length * width);
        if 2 * leaves > all
            || !(VEHICLE_LENGTH_M.0..=VEHICLE_LENGTH_M.1).contains(&length)
            || !(VEHICLE_WIDTH_M.0..=VEHICLE_WIDTH_M.1).contains(&width)
            || fill < VEHICLE_FILL
        {
            continue;
        }
        vehicles += 1;
        for k in &object {
            let bits = columns.get_mut(k).expect("an object's column");
            // What hangs over it (a canopy, a deck) stays.
            *bits &= !below;
        }
    }
    vehicles
}

/// Length and width, m, of the smallest box around the columns, over
/// headings 5 degrees apart.
fn extent(object: &[(i64, i64)]) -> (f64, f64) {
    (0..18)
        .map(|k| {
            let (s, c) = (f64::from(k) * 5.0_f64).to_radians().sin_cos();
            let mut b = [
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            ];
            for &(i, j) in object {
                let (x, y) = (i as f64 * VOXEL_M, j as f64 * VOXEL_M);
                let (u, v) = (c * x + s * y, c * y - s * x);
                b = [b[0].min(u), b[1].max(u), b[2].min(v), b[3].max(v)];
            }
            let (u, v) = (b[1] - b[0] + VOXEL_M, b[3] - b[2] + VOXEL_M);
            (u.max(v), u.min(v))
        })
        .min_by(|a, b| (a.0 * a.1).total_cmp(&(b.0 * b.1)))
        .expect("headings")
}

/// `--survey-ground`: whether the terrain is the point cloud's ground along
/// the route, not the estimate from the buildings' bases.
pub(crate) fn survey_ground_flag() -> bool {
    crate::flags::args().any(|a| a == "--survey-ground")
}

/// Puts the city's terrain on the point cloud's ground returns within reach
/// of the route ([`PlateauCity::set_ground`]) and prints how far off the
/// estimate from the buildings was.
pub(crate) fn survey_ground(city: &mut PlateauCity, route: &[(f64, f64)]) -> Result<(), String> {
    let cloud = load(city, route)?;
    let mut off = city.set_ground(&cloud.ground);
    off.sort_by(f64::total_cmp);
    let q = |f: f64| {
        off.get(((off.len().max(1) - 1) as f64 * f) as usize)
            .copied()
            .unwrap_or(f64::NAN)
    };
    println!(
        "  terrain from the point cloud's ground at {} nodes: above the estimate from the buildings' bases by {:+.2} m (median; p10 {:+.2}, p90 {:+.2})",
        off.len(),
        q(0.5),
        q(0.1),
        q(0.9)
    );
    Ok(())
}

/// The point cloud's returns near the route in [`VOXEL_M`] voxels, by
/// columns: a bit per level above the column's ground. A voxel counts when
/// its 3 x 3 x 3 neighbourhood holds at least [`CLUTTER_MIN_RETURNS`]
/// returns. An airborne survey sees tops and not sides, so a column with
/// something below 1.6 m (a hedge, a car) is filled from the ground up to
/// it; a canopy stays where its returns are, with what is under it as the
/// survey saw it (trunks mostly not).
#[derive(Debug)]
pub(crate) struct Voxels {
    x0: f64,
    y0: f64,
    /// Height above the ground of the lowest level's floor, m.
    base_m: f64,
    nx: usize,
    ny: usize,
    bits: Vec<u64>,
    /// Which of `bits` are mostly leaves.
    leaves: Vec<u64>,
    ground: Vec<f32>,
    /// Voxels in the world.
    pub(crate) occupied: usize,
    /// Columns cleared from the route's way.
    pub(crate) cleared: usize,
    /// Aged ([`Voxels::build`]): vegetation voxels left out as grown since.
    pub(crate) eroded: usize,
    /// Aged: low objects left out as moved since, of those small enough.
    pub(crate) moved: (usize, usize),
    /// Vehicles left out ([`Edits::clear_vehicles`]).
    pub(crate) vehicles: usize,
    /// The crowns: where each tree's trunk would stand (the centre of its
    /// crown), and how high the crown's lowest voxel is above the ground,
    /// m. Found before aging.
    pub(crate) crowns: Vec<((f64, f64), f64)>,
}

/// Takes off the outer voxels of what is mostly leaves; returns how many.
fn erode_leaves(kept: &mut HashMap<(i64, i64, i64), bool>) -> usize {
    const FACES: [(i64, i64, i64); 6] = [
        (1, 0, 0),
        (-1, 0, 0),
        (0, 1, 0),
        (0, -1, 0),
        (0, 0, 1),
        (0, 0, -1),
    ];
    let outer: Vec<_> = kept
        .iter()
        .filter(|&(&(i, j, k), &leaves)| {
            leaves
                && FACES
                    .iter()
                    .any(|&(di, dj, dk)| !kept.contains_key(&(i + di, j + dj, k + dk)))
        })
        .map(|(&key, _)| key)
        .collect();
    for key in &outer {
        kept.remove(key);
    }
    outer.len()
}

impl Voxels {
    /// The voxels of every `stride`th return, on a grid shifted by
    /// `phase` voxels (all three axes). `aged` makes them a survey from
    /// some time ago (`--aged-map`): the vegetation has grown a voxel since,
    /// so the outer voxels of what is mostly leaves (pulses with several
    /// returns) are not there; and of the low objects standing apart, at
    /// most [`MOVABLE_M`] across and nothing above
    /// [`VOXEL_CLEAR_BELOW_M`] (cars, bicycles, benches, planters), a third
    /// have been moved since and are left out. `leafless` leaves out the
    /// voxels that are mostly leaves (`--leafless-map`).
    fn build(
        cloud: &Cloud,
        route: &[(f64, f64)],
        ground_m: impl Fn(f64, f64) -> f64,
        (stride, phase): (usize, f64),
        edits: Edits,
    ) -> Self {
        let Edits {
            aged,
            leafless,
            clear_vehicles,
        } = edits;
        let shift = phase * VOXEL_M;
        let key = |x: f32| ((f64::from(x) - shift) / VOXEL_M).floor() as i64;
        // Returns per voxel: all, and those of pulses with several.
        let mut counts: HashMap<(i64, i64, i64), (u32, u32)> = HashMap::new();
        for (p, several) in cloud.points.iter().step_by(stride.max(1)) {
            let level = ((f64::from(p[2]) - VOXEL_BASE_M - shift) / VOXEL_M).floor();
            if (0.0..VOXEL_LEVELS as f64).contains(&level) {
                let count = counts
                    .entry((key(p[0]), key(p[1]), level as i64))
                    .or_default();
                count.0 += 1;
                count.1 += u32::from(*several);
            }
        }
        // The voxels kept, and whether each is mostly leaves.
        let mut kept: HashMap<(i64, i64, i64), bool> = HashMap::new();
        for (&(i, j, k), &(all, several)) in &counts {
            let around: u32 = (-1..=1)
                .flat_map(|di| (-1..=1).flat_map(move |dj| (-1..=1).map(move |dk| (di, dj, dk))))
                .filter_map(|(di, dj, dk)| counts.get(&(i + di, j + dj, k + dk)))
                .map(|c| c.0)
                .sum();
            if around >= CLUTTER_MIN_RETURNS {
                kept.insert((i, j, k), 2 * several > all);
            }
        }
        let crowns = crowns(&kept, shift);
        let mut eroded = 0;
        if aged {
            eroded = erode_leaves(&mut kept);
        }
        if leafless {
            kept.retain(|_, leaves| !*leaves);
        }
        let mut columns: HashMap<(i64, i64), u64> = HashMap::new();
        for &(i, j, k) in kept.keys() {
            *columns.entry((i, j)).or_default() |= 1 << k;
        }
        let low_levels = ((CLUTTER_BAND_M.1 - VOXEL_BASE_M) / VOXEL_M).ceil() as u32;
        let clear_levels = ((VOXEL_CLEAR_BELOW_M - VOXEL_BASE_M) / VOXEL_M).ceil() as u32;
        let mut cleared = 0;
        for (&(i, j), bits) in &mut columns {
            let low = *bits & ((1_u64 << low_levels) - 1);
            if low != 0 {
                let top = 63 - low.leading_zeros();
                *bits |= (1_u64 << (top + 1)) - 1;
            }
            let (x, y) = (
                shift + (i as f64 + 0.5) * VOXEL_M,
                shift + (j as f64 + 0.5) * VOXEL_M,
            );
            if distance_to_route(route, x, y) < CLUTTER_ROUTE_CLEAR_M
                && *bits & ((1_u64 << clear_levels) - 1) != 0
            {
                *bits &= !((1_u64 << clear_levels) - 1);
                cleared += 1;
            }
        }
        let vehicles = clear_vehicles.map_or(0, |road| {
            clear_vehicles_from(&mut columns, &kept, |i, j| {
                road.contains(
                    shift + (i as f64 + 0.5) * VOXEL_M,
                    shift + (j as f64 + 0.5) * VOXEL_M,
                )
            })
        });
        columns.retain(|_, bits| *bits != 0);
        let moved = if aged {
            move_low_objects(&mut columns, clear_levels)
        } else {
            (0, 0)
        };
        let (i0, j0, i1, j1) = columns
            .keys()
            .fold((i64::MAX, i64::MAX, i64::MIN, i64::MIN), |b, &(i, j)| {
                (b.0.min(i), b.1.min(j), b.2.max(i), b.3.max(j))
            });
        if columns.is_empty() {
            return Self {
                x0: 0.0,
                y0: 0.0,
                base_m: VOXEL_BASE_M,
                nx: 0,
                ny: 0,
                bits: Vec::new(),
                leaves: Vec::new(),
                ground: Vec::new(),
                occupied: 0,
                cleared,
                eroded,
                moved,
                vehicles,
                crowns,
            };
        }
        let (nx, ny) = ((i1 - i0 + 1) as usize, (j1 - j0 + 1) as usize);
        let (x0, y0) = (shift + i0 as f64 * VOXEL_M, shift + j0 as f64 * VOXEL_M);
        let mut bits = vec![0_u64; nx * ny];
        let mut ground = vec![0.0_f32; nx * ny];
        let mut leaves = vec![0_u64; nx * ny];
        for (&(i, j, level), _) in kept.iter().filter(|(_, &l)| l) {
            if columns.contains_key(&(i, j)) {
                leaves[(j - j0) as usize * nx + (i - i0) as usize] |= 1 << level;
            }
        }
        let mut occupied = 0;
        for (&(i, j), &b) in &columns {
            let k = (j - j0) as usize * nx + (i - i0) as usize;
            bits[k] = b;
            let (x, y) = (
                shift + (i as f64 + 0.5) * VOXEL_M,
                shift + (j as f64 + 0.5) * VOXEL_M,
            );
            ground[k] = ground_m(x, y) as f32;
            occupied += b.count_ones() as usize;
        }
        Self {
            x0,
            y0,
            base_m: VOXEL_BASE_M + shift,
            nx,
            ny,
            bits,
            leaves,
            ground,
            occupied,
            cleared,
            eroded,
            moved,
            vehicles,
            crowns,
        }
    }

    /// The voxels' surfaces as map points with normals: each voxel with an
    /// empty neighbour across a face, its normal pointing away from its
    /// occupied neighbours (up where that cancels), the point on the face
    /// that way.
    pub(crate) fn surface(&self) -> Vec<(Vec3, Vec3)> {
        let bits = |i: isize, j: isize| {
            if i < 0 || j < 0 || i >= self.nx as isize || j >= self.ny as isize {
                0
            } else {
                self.bits[j as usize * self.nx + i as usize]
            }
        };
        let occupied = |i: isize, j: isize, k: isize| {
            (0..VOXEL_LEVELS as isize).contains(&k) && bits(i, j) >> k & 1 == 1
        };
        let mut out = Vec::new();
        for j in 0..self.ny as isize {
            for i in 0..self.nx as isize {
                let column = bits(i, j);
                if column == 0 {
                    continue;
                }
                let ground = f64::from(self.ground[j as usize * self.nx + i as usize]);
                for k in 0..VOXEL_LEVELS as isize {
                    if column >> k & 1 == 0 {
                        continue;
                    }
                    let faces = [
                        (1, 0, 0),
                        (-1, 0, 0),
                        (0, 1, 0),
                        (0, -1, 0),
                        (0, 0, 1),
                        (0, 0, -1),
                    ];
                    if faces
                        .iter()
                        .all(|&(di, dj, dk)| occupied(i + di, j + dj, k + dk))
                    {
                        continue;
                    }
                    let mut away = Vec3::ZERO;
                    for di in -1..=1 {
                        for dj in -1..=1 {
                            for dk in -1..=1 {
                                if occupied(i + di, j + dj, k + dk) {
                                    away -= Vec3::new(di as f64, dj as f64, dk as f64);
                                }
                            }
                        }
                    }
                    let normal = if away.length() < 0.5 {
                        Vec3::Z
                    } else {
                        away / away.length()
                    };
                    let center = Vec3::new(
                        self.x0 + (i as f64 + 0.5) * VOXEL_M,
                        self.y0 + (j as f64 + 0.5) * VOXEL_M,
                        ground + self.base_m + (k as f64 + 0.5) * VOXEL_M,
                    );
                    out.push((center + normal * (0.5 * VOXEL_M), normal));
                }
            }
        }
        out
    }

    /// How high above the ground the voxel at a point is (its middle), m,
    /// and whether it is mostly leaves.
    pub(crate) fn at(&self, p: Vec3) -> Option<(f64, bool)> {
        let (i, j) = ((p.x - self.x0) / VOXEL_M, (p.y - self.y0) / VOXEL_M);
        if i < 0.0 || j < 0.0 || i >= self.nx as f64 || j >= self.ny as f64 {
            return None;
        }
        let n = j as usize * self.nx + i as usize;
        let k = ((p.z - f64::from(self.ground[n]) - self.base_m) / VOXEL_M).floor();
        ((0.0..VOXEL_LEVELS as f64).contains(&k) && self.bits[n] >> k as u32 & 1 == 1).then(|| {
            (
                self.base_m + (k + 0.5) * VOXEL_M,
                self.leaves[n] >> k as u32 & 1 == 1,
            )
        })
    }

    /// The range along the unit ray from `origin` to the first voxel it
    /// enters, before `max_t`.
    pub(crate) fn raycast(&self, origin: Vec3, dir: Vec3, max_t: f64) -> Option<f64> {
        if self.nx == 0 || dir.x.hypot(dir.y) < 1.0e-9 {
            return None;
        }
        // Clip to the grid's extent.
        let (x1, y1) = (
            self.x0 + self.nx as f64 * VOXEL_M,
            self.y0 + self.ny as f64 * VOXEL_M,
        );
        let slab = |o: f64, d: f64, lo: f64, hi: f64| {
            if d.abs() < 1.0e-12 {
                if (lo..hi).contains(&o) {
                    (f64::NEG_INFINITY, f64::INFINITY)
                } else {
                    (f64::INFINITY, f64::NEG_INFINITY)
                }
            } else {
                let (a, b) = ((lo - o) / d, (hi - o) / d);
                (a.min(b), a.max(b))
            }
        };
        let (ax, bx) = slab(origin.x, dir.x, self.x0, x1);
        let (ay, by) = slab(origin.y, dir.y, self.y0, y1);
        let (enter, leave) = (ax.max(ay).max(0.0), bx.min(by).min(max_t));
        if enter >= leave {
            return None;
        }
        let at = |t: f64| origin + dir * t;
        let p = at(enter + 1.0e-9);
        let mut i = (((p.x - self.x0) / VOXEL_M).floor() as isize).clamp(0, self.nx as isize - 1);
        let mut j = (((p.y - self.y0) / VOXEL_M).floor() as isize).clamp(0, self.ny as isize - 1);
        let step = |d: f64| if d >= 0.0 { 1 } else { -1 };
        let (si, sj) = (step(dir.x), step(dir.y));
        let next = |idx: isize, s: isize, o: f64, d: f64, base: f64| {
            if d.abs() < 1.0e-12 {
                f64::INFINITY
            } else {
                let edge = base + (idx + isize::from(s > 0)) as f64 * VOXEL_M;
                (edge - o) / d
            }
        };
        let mut tx = next(i, si, origin.x, dir.x, self.x0);
        let mut ty = next(j, sj, origin.y, dir.y, self.y0);
        let (dtx, dty) = (
            VOXEL_M / dir.x.abs().max(1.0e-12),
            VOXEL_M / dir.y.abs().max(1.0e-12),
        );
        let mut t = enter;
        loop {
            let exit = tx.min(ty).min(leave);
            let k = j as usize * self.nx + i as usize;
            let bits = self.bits[k];
            if bits != 0 {
                if let Some(hit) =
                    self.first_level(bits, f64::from(self.ground[k]), origin, dir, (t, exit))
                {
                    return Some(hit);
                }
            }
            if exit >= leave {
                return None;
            }
            t = exit;
            if tx <= ty {
                i += si;
                tx += dtx;
            } else {
                j += sj;
                ty += dty;
            }
            if i < 0 || j < 0 || i >= self.nx as isize || j >= self.ny as isize {
                return None;
            }
        }
    }

    /// Where the ray, within a column between `t0` and `t1`, first enters
    /// one of its levels.
    fn first_level(
        &self,
        bits: u64,
        ground_m: f64,
        origin: Vec3,
        dir: Vec3,
        (t0, t1): (f64, f64),
    ) -> Option<f64> {
        let level = |z: f64| (z - ground_m - self.base_m) / VOXEL_M;
        let (l0, l1) = (level(origin.z + dir.z * t0), level(origin.z + dir.z * t1));
        let (lo, hi) = (l0.min(l1), l0.max(l1));
        if hi < 0.0 || lo >= VOXEL_LEVELS as f64 {
            return None;
        }
        let (lo, hi) = (lo.max(0.0) as u32, (hi as u32).min(VOXEL_LEVELS as u32 - 1));
        let mask = (u64::MAX >> (63 - hi)) & (u64::MAX << lo);
        let hits = bits & mask;
        if hits == 0 {
            return None;
        }
        // The level entered first: the lowest going up, the highest going
        // down; the ray enters it at its floor or ceiling, or at the column's
        // side if already within it.
        if dir.z.abs() < 1.0e-12 {
            return Some(t0);
        }
        let face = if dir.z > 0.0 {
            hits.trailing_zeros()
        } else {
            64 - hits.leading_zeros()
        };
        let z = ground_m + self.base_m + f64::from(face) * VOXEL_M;
        Some(((z - origin.z) / dir.z).clamp(t0, t1))
    }
}

/// The widest a low object standing apart can be and still be moved
/// ([`Voxels::build`]), m: a car's length and a little.
const MOVABLE_M: f64 = 6.0;

/// Of the share of movable objects gone or moved since an aged survey.
const MOVED_SHARE: f64 = 0.35;

/// Leaves out a [`MOVED_SHARE`] of the low objects standing apart (columns
/// with nothing at or above `clear_levels`, 8-connected, at most
/// [`MOVABLE_M`] across), picked by a fixed hash. Returns how many were
/// left out, and of how many.
fn move_low_objects(columns: &mut HashMap<(i64, i64), u64>, clear_levels: u32) -> (usize, usize) {
    let low = |bits: u64| bits >> clear_levels == 0;
    let mut seen: BTreeSet<(i64, i64)> = BTreeSet::new();
    let (mut moved, mut movable) = (0, 0);
    let mut starts: Vec<(i64, i64)> = columns
        .iter()
        .filter(|&(_, &b)| low(b))
        .map(|(&k, _)| k)
        .collect();
    starts.sort_unstable();
    let widest = (MOVABLE_M / VOXEL_M).round() as i64;
    for start in starts {
        if !seen.insert(start) {
            continue;
        }
        // The object: low columns 8-connected to `start`; it stands apart
        // when no column next to it has anything higher.
        let (mut object, mut stack, mut apart) = (vec![start], vec![start], true);
        while let Some((i, j)) = stack.pop() {
            for (di, dj) in (-1..=1).flat_map(|di| (-1..=1).map(move |dj| (di, dj))) {
                let next = (i + di, j + dj);
                match columns.get(&next) {
                    Some(&b) if !low(b) => apart = false,
                    Some(_) if seen.insert(next) => {
                        object.push(next);
                        stack.push(next);
                    }
                    _ => {}
                }
            }
        }
        let (i0, j0, i1, j1) = object
            .iter()
            .fold((i64::MAX, i64::MAX, i64::MIN, i64::MIN), |b, &(i, j)| {
                (b.0.min(i), b.1.min(j), b.2.max(i), b.3.max(j))
            });
        if !apart || i1 - i0 >= widest || j1 - j0 >= widest {
            continue;
        }
        movable += 1;
        let key = (start.0 as u64) << 32 ^ (start.1 as u64 & 0xFFFF_FFFF);
        if crate::lidar3d::unit_hash(key, 0xA6ED) < MOVED_SHARE {
            moved += 1;
            for k in &object {
                columns.remove(k);
            }
        }
    }
    (moved, movable)
}

/// The 3D world for `--pointcloud-world --lidar3d`, and the voxels its
/// map is made of with `--pointcloud-map`: every other return, on a grid
/// shifted half a voxel, so that the map is a second sampling of the street
/// and not the world's own voxels; `aged` (`--aged-map`) ages that sampling
/// and `leafless` (`--leafless-map`) leaves out the leaves
/// ([`Voxels::build`]).
pub(crate) fn cloud_world(
    city: &PlateauCity,
    route: &[(f64, f64)],
    aged: bool,
    leafless: bool,
) -> Result<CloudWorld, String> {
    let cloud = load(city, route)?;
    if standing_only_flag() {
        println!(
            "  {} of the point cloud's {} returns off the ground left out: of people and vehicles, there on some of the survey's passes only",
            cloud.gone,
            cloud.gone + cloud.points.len()
        );
    }
    let ground = |x: f64, y: f64| city.ground_m(x, y);
    let road = clear_vehicles_flag().then(|| RoadCells::new(&city.roads, route));
    let edits = Edits {
        clear_vehicles: road.as_ref(),
        ..Edits::default()
    };
    let mut voxels = Voxels::build(&cloud, route, ground, (1, 0.0), edits);
    let trunks: Vec<Trunk> = if trunks() {
        let listed = if street_trees() {
            listed_trees(city, route)?
        } else {
            Vec::new()
        };
        place_trunks(&voxels.crowns, &listed, route, ground)
    } else {
        Vec::new()
    };
    let changes = Changes::from_flags();
    if let Some(changes) = changes {
        let way = |x: f64, y: f64| distance_to_route(route, x, y) < CLUTTER_ROUTE_CLEAR_M;
        let moved = voxels.change(changes, ground, way);
        println!("  {moved} voxels of the street are not where the map has them");
    }
    let mut mesh = city.buildings_only().mesh.triangles().to_vec();
    let offsets_m = wall_offsets_flag();
    if offsets_m > 0.0 {
        move_walls(&mut mesh, offsets_m);
    }
    for (n, t) in trunks.iter().enumerate() {
        // An inferred trunk stands nowhere near a real one.
        let mut t = *t;
        if let Some(changes) = changes.filter(|_| !t.listed) {
            t.at = changes.trunk(t.at);
            t.ground_m = ground(t.at.0, t.at.1);
            if distance_to_route(route, t.at.0, t.at.1) < TRUNK_ROUTE_CLEAR_M {
                continue;
            }
        }
        mesh.extend(crate::plateau::oriented_box(
            (t.at.0, t.at.1, t.ground_m),
            0.0,
            (t.side_m, t.side_m, t.height_m),
            TRUNK_OBJECT + n as u32,
        ));
    }
    Ok(CloudWorld {
        mesh: Arc::new(TriangleMesh::new(mesh)),
        changes,
        voxels,
        map: Voxels::build(
            &cloud,
            route,
            ground,
            (2, 0.5),
            Edits {
                aged,
                leafless,
                ..edits
            },
        ),
        trunks,
    })
}

/// The first trunk's object id in the point-cloud world's mesh.
pub(crate) const TRUNK_OBJECT: u32 = 3_500_000;

/// The crowns among `kept` voxels (each `true` when mostly leaves), as
/// [`Voxels::crowns`]: columns mostly of leaves, with nothing below
/// [`CROWN_MIN_BASE_M`] and reaching [`CROWN_MIN_TOP_M`]; the highest is a
/// tree top, nothing within [`tree_spacing_m`] of it another, and each
/// column belongs to the nearest top within that, whose trunk stands under
/// the centre of its columns.
fn crowns(kept: &HashMap<(i64, i64, i64), bool>, shift: f64) -> Vec<((f64, f64), f64)> {
    let height = |k: i64| VOXEL_BASE_M + shift + k as f64 * VOXEL_M;
    // Per column: lowest and highest level, leaf voxels, voxels.
    let mut columns: HashMap<(i64, i64), (i64, i64, u32, u32)> = HashMap::new();
    for (&(i, j, k), &leaves) in kept {
        let c = columns.entry((i, j)).or_insert((k, k, 0, 0));
        c.0 = c.0.min(k);
        c.1 = c.1.max(k);
        c.2 += u32::from(leaves);
        c.3 += 1;
    }
    let mut crown: Vec<((i64, i64), i64, i64)> = columns
        .iter()
        .filter(|(_, &(lo, hi, leaves, all))| {
            height(lo) >= CROWN_MIN_BASE_M
                && height(hi) + VOXEL_M >= CROWN_MIN_TOP_M
                && 2 * leaves > all
        })
        .map(|(&key, &(lo, hi, _, _))| (key, lo, hi))
        .collect();
    crown.sort_unstable_by_key(|&((i, j), _, hi)| (std::cmp::Reverse(hi), i, j));
    let spacing = tree_spacing_m();
    let reach = (spacing / VOXEL_M).ceil() as i64;
    let cell = |(i, j): (i64, i64)| (i.div_euclid(reach), j.div_euclid(reach));
    let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    let mut tops: Vec<(i64, i64)> = Vec::new();
    let nearest = |grid: &HashMap<(i64, i64), Vec<usize>>, tops: &[(i64, i64)], key: (i64, i64)| {
        let (ci, cj) = cell(key);
        (-1..=1)
            .flat_map(|di| (-1..=1).map(move |dj| (ci + di, cj + dj)))
            .filter_map(|c| grid.get(&c))
            .flatten()
            .map(|&n| {
                let (i, j) = tops[n];
                (
                    ((i - key.0).pow(2) + (j - key.1).pow(2)) as f64 * VOXEL_M * VOXEL_M,
                    n,
                )
            })
            .filter(|&(d2, _)| d2 < spacing * spacing)
            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
            .map(|(_, n)| n)
    };
    for &(key, _, _) in &crown {
        if nearest(&grid, &tops, key).is_none() {
            grid.entry(cell(key)).or_default().push(tops.len());
            tops.push(key);
        }
    }
    // Each tree's columns: the sum of their positions, how many, and the
    // lowest level.
    let mut trees = vec![(0.0, 0.0, 0_u32, i64::MAX); tops.len()];
    for &((i, j), lo, _) in &crown {
        if let Some(n) = nearest(&grid, &tops, (i, j)) {
            let t = &mut trees[n];
            t.0 += shift + (i as f64 + 0.5) * VOXEL_M;
            t.1 += shift + (j as f64 + 0.5) * VOXEL_M;
            t.2 += 1;
            t.3 = t.3.min(lo);
        }
    }
    trees
        .into_iter()
        .map(|(x, y, n, lo)| ((x / f64::from(n), y / f64::from(n)), height(lo)))
        .collect()
}

/// The sheets covering the route, read and kept near it.
fn load(city: &PlateauCity, route: &[(f64, f64)]) -> Result<Cloud, String> {
    let to_enu = PlaneToEnu::new(city);
    let plane = |e: f64, n: f64| {
        let g = Geodetic::from_ecef(city.frame.enu_to_ecef(Vec3::new(e, n, 0.0)));
        geodetic_to_plane(
            ZONE,
            g.latitude_rad.to_degrees(),
            g.longitude_rad.to_degrees(),
        )
        .expect("zone IX")
    };
    // The sheets: every 50 m along the route, out to the reach.
    let mut sheets = BTreeSet::new();
    for s in route.windows(2) {
        let length = (s[1].0 - s[0].0).hypot(s[1].1 - s[0].1);
        for k in 0..=(length / 50.0).ceil() as usize {
            let t = (k as f64 * 50.0 / length).min(1.0);
            let (x, y) = (
                s[0].0 + (s[1].0 - s[0].0) * t,
                s[0].1 + (s[1].1 - s[0].1) * t,
            );
            for (dx, dy) in [
                (0.0, 0.0),
                (-1.0, -1.0),
                (-1.0, 1.0),
                (1.0, -1.0),
                (1.0, 1.0),
            ] {
                let (px, py) = plane(x + dx * REACH_M, y + dy * REACH_M);
                sheets.extend(sheet_500(ZONE, px, py));
            }
        }
    }
    // Which 2 m cells are within reach (cheaper than the route per point).
    let (x0, y0, x1, y1) = route.iter().fold(
        (
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ),
        |b, &(x, y)| (b.0.min(x), b.1.min(y), b.2.max(x), b.3.max(y)),
    );
    let (x0, y0) = (x0 - REACH_M - 2.0, y0 - REACH_M - 2.0);
    let width = ((x1 - x0 + REACH_M + 2.0) / 2.0).ceil() as usize + 1;
    let height = ((y1 - y0 + REACH_M + 2.0) / 2.0).ceil() as usize + 1;
    let near: Vec<bool> = (0..width * height)
        .map(|k| {
            let (cx, cy) = (
                x0 + ((k % width) as f64 + 0.5) * 2.0,
                y0 + ((k / width) as f64 + 0.5) * 2.0,
            );
            distance_to_route(route, cx, cy) <= REACH_M + 1.5
        })
        .collect();
    let cell = |e: f64, n: f64| {
        let (i, j) = (((e - x0) / 2.0).floor(), ((n - y0) / 2.0).floor());
        (i >= 0.0 && j >= 0.0 && (i as usize) < width && (j as usize) < height)
            .then(|| j as usize * width + i as usize)
    };
    let mut ground: HashMap<(i64, i64), f64> = HashMap::new();
    let mut means: HashMap<(i64, i64), (f64, f64)> = HashMap::new();
    let mut others: Vec<(f64, f64, f64, bool, f64)> = Vec::new();
    // The ground's returns too, for `--standing-only`.
    let standing_only = standing_only_flag();
    let mut ground_seen: Vec<(f64, f64, f64, f64)> = Vec::new();
    for sheet in &sheets {
        let path = PathBuf::from(format!("target/opendata/tokyopc/{sheet}.las"));
        let bytes = std::fs::read(&path).map_err(|e| {
            format!(
                "{}: {e}: run `python3 scripts/fetch_open_geodata.py tokyopc --sheets {}` first",
                path.display(),
                sheets.iter().cloned().collect::<Vec<_>>().join(" ")
            )
        })?;
        let points = LasPoints::new(&bytes).map_err(|e| format!("{}: {e}", path.display()))?;
        for (p, time_s) in points.with_gps_time() {
            let time_s = time_s.unwrap_or(f64::NAN);
            // Class 7 is noise, 18 high noise.
            if matches!(p.classification, 7 | 18) {
                continue;
            }
            let (e, n) = to_enu.enu(p.x, p.y);
            if !cell(e, n).is_some_and(|k| near[k]) {
                continue;
            }
            if p.classification == CLASS_GROUND {
                let key = (
                    (e / GROUND_CELL_M).floor() as i64,
                    (n / GROUND_CELL_M).floor() as i64,
                );
                let z = ground.entry(key).or_insert(f64::INFINITY);
                *z = z.min(p.z);
                let m = means.entry(key).or_insert((0.0, 0.0));
                m.0 += p.z;
                m.1 += 1.0;
                if standing_only {
                    ground_seen.push((e, n, p.z, time_s));
                }
            } else {
                others.push((e, n, p.z, p.number_of_returns > 1, time_s));
            }
        }
    }
    let ground_cells = ground.len();
    let ground = fill_ground(ground);
    let seen = |(e, n, z, several, time_s): (f64, f64, f64, bool, f64)| {
        let key = (
            (e / GROUND_CELL_M).floor() as i64,
            (n / GROUND_CELL_M).floor() as i64,
        );
        ground.get(&key).map(|g| Return {
            at: (e, n),
            height_m: z - g,
            several,
            time_s,
        })
    };
    let mut returns: Vec<Return> = others.into_iter().filter_map(seen).collect();
    let passing = if standing_only {
        let others = returns.len();
        returns.extend(
            ground_seen
                .into_iter()
                .filter_map(|(e, n, z, t)| seen((e, n, z, false, t))),
        );
        let mut passing = crate::standing::passing(&returns);
        returns.truncate(others);
        passing.truncate(others);
        passing
    } else {
        vec![false; returns.len()]
    };
    let gone = passing.iter().filter(|p| **p).count();
    let points = returns
        .iter()
        .zip(passing)
        .filter(|(_, passing)| !passing)
        .map(|(r, _)| ([r.at.0 as f32, r.at.1 as f32, r.height_m as f32], r.several))
        .collect();
    Ok(Cloud {
        points,
        ground_cells,
        ground: means.into_iter().map(|(k, (z, n))| (k, z / n)).collect(),
        sheets: sheets.into_iter().collect(),
        gone,
    })
}

/// The ground under buildings and trees, where no ground return reached:
/// the lowest ground within a growing neighbourhood (up to 40 m).
fn fill_ground(mut ground: HashMap<(i64, i64), f64>) -> HashMap<(i64, i64), f64> {
    let Some(((i0, j0), (i1, j1))) =
        ground
            .keys()
            .fold(None, |b: Option<((i64, i64), (i64, i64))>, &(i, j)| {
                Some(b.map_or(((i, j), (i, j)), |((a, b2), (c, d))| {
                    ((a.min(i), b2.min(j)), (c.max(i), d.max(j)))
                }))
            })
    else {
        return ground;
    };
    for _ in 0..40 {
        let mut added = Vec::new();
        for i in i0..=i1 {
            for j in j0..=j1 {
                if ground.contains_key(&(i, j)) {
                    continue;
                }
                let around = [(1, 0), (-1, 0), (0, 1), (0, -1)]
                    .iter()
                    .filter_map(|(di, dj)| ground.get(&(i + di, j + dj)))
                    .fold(f64::INFINITY, |a, &b| a.min(b));
                if around.is_finite() {
                    added.push(((i, j), around));
                }
            }
        }
        if added.is_empty() {
            break;
        }
        ground.extend(added);
    }
    ground
}

/// The kind of an OSM piece, by its footprint (see `add_osm_scenery`).
fn kind(size: (f64, f64)) -> &'static str {
    match size {
        (l, w) if l < 0.5 && w < 0.5 => "trees",
        (_, w) if w > 0.5 => "hedges",
        (_, w) if w > 0.2 => "walls",
        _ => "fences",
    }
}

/// Each OSM object's move onto the point cloud's low returns near it
/// (where it stands, against where OSM has it), and how many returns
/// there were.
fn fit_osm(
    city: &PlateauCity,
    route: &[(f64, f64)],
    cloud: &Cloud,
) -> (HashMap<u32, (f64, f64)>, usize) {
    let gate = remap::Gate::new(city, route);
    let low: Vec<(f64, f64)> = cloud
        .points
        .iter()
        .map(|(p, _)| p)
        .filter(|p| (LOW_BAND_M.0..=LOW_BAND_M.1).contains(&f64::from(p[2])))
        .map(|p| (f64::from(p[0]), f64::from(p[1])))
        .filter(|p| gate.keeps(*p))
        .collect();
    (remap::fit(&gate, &low), low.len())
}

/// A move per mesh object id, m.
type Moves = HashMap<u32, (f64, f64)>;

/// `--osm-real-world`: where Tokyo's point cloud puts each of the city's
/// OSM objects, as a move from where OSM has it, and how many moves were
/// left out because they would put the object in the route's way (within
/// [`crate::plateau::OSM_CLEAR_M`]; the route is drawn through PLATEAU's streets, not
/// round the real hedges). Objects it cannot place stay.
pub(crate) fn osm_moves(
    city: &PlateauCity,
    route: &[(f64, f64)],
) -> Result<(Moves, usize), String> {
    let mut moves = fit_osm(city, route, &load(city, route)?).0;
    let before = moves.len();
    let clear: HashMap<u32, bool> = city
        .osm_pieces
        .iter()
        .map(|p| {
            (
                p.object,
                moves.get(&p.object).is_none_or(|m| p.clear_of(route, *m)),
            )
        })
        .collect();
    moves.retain(|object, _| clear.get(object).copied().unwrap_or(true));
    Ok((moves.clone(), before - moves.len()))
}

/// Per kind of OSM object: how many pieces, how many fitted, and how far
/// each fitted one moved (in all, and across it), m.
type KindFit = (usize, usize, Vec<f64>, Vec<f64>);

/// Moves each OSM object onto the point cloud's low returns near it and
/// prints how far, by kind.
fn osm_against_cloud(city: &PlateauCity, route: &[(f64, f64)], cloud: &Cloud) {
    if city.osm_pieces.is_empty() {
        println!("  OSM: no scenery here");
        return;
    }
    let (moves, low) = fit_osm(city, route, cloud);
    let mut by_kind: HashMap<&str, KindFit> = HashMap::new();
    for piece in city.osm_pieces.iter() {
        let entry = by_kind.entry(kind(piece.size_m)).or_default();
        entry.0 += 1;
        if let Some(&(dx, dy)) = moves.get(&piece.object) {
            entry.1 += 1;
            entry.2.push(dx.hypot(dy));
            entry
                .3
                .push((-piece.yaw.sin() * dx + piece.yaw.cos() * dy).abs());
        }
    }
    println!(
        "  OSM against the point cloud ({} returns {:.2}-{:.2} m above the ground near them):",
        low, LOW_BAND_M.0, LOW_BAND_M.1
    );
    let mut kinds: Vec<_> = by_kind.into_iter().collect();
    kinds.sort_by_key(|(k, _)| *k);
    for (kind, (all, fitted, mut off, mut across)) in kinds {
        off.sort_by(f64::total_cmp);
        across.sort_by(f64::total_cmp);
        let rms = |v: &[f64]| (v.iter().map(|d| d * d).sum::<f64>() / v.len().max(1) as f64).sqrt();
        let pct = |v: &[f64], q: f64| {
            v.get(((v.len() as f64 - 1.0) * q).round() as usize)
                .copied()
                .unwrap_or(f64::NAN)
        };
        println!(
            "    {kind:<7} {fitted} of {all} pieces fitted: off by {:.2} m RMS (median {:.2}, 90 % {:.2} m), across them {:.2} m RMS (median {:.2}, 90 % {:.2} m)",
            rms(&off),
            pct(&off, 0.5),
            pct(&off, 0.9),
            rms(&across),
            pct(&across, 0.5),
            pct(&across, 0.9),
        );
    }
}

/// PLATEAU's footprints (the planar slice of the buildings) against the
/// cells the point cloud stands tall in: the overlap as they are and the
/// shift that maximizes it.
fn footprints_against_cloud(city: &PlateauCity, route: &[(f64, f64)], cloud: &Cloud) {
    let bare = city.without_osm().unwrap_or_else(|| city.clone());
    let slice = build_prior_map(&bare, route);
    let origin = slice.origin();
    let scale = (FOOTPRINT_CELL_M / slice.resolution_m()).round() as usize;
    let (width, height) = (slice.width() / scale, slice.height() / scale);
    let mut plateau = vec![false; width * height];
    for j in 0..height * scale {
        for i in 0..width * scale {
            if slice.is_occupied(rne_nav::GridCoord {
                x: i as isize,
                y: j as isize,
            }) {
                plateau[(j / scale) * width + i / scale] = true;
            }
        }
    }
    // Per cell: tall returns that were single and that were not.
    let mut returns = vec![(0u32, 0u32); width * height];
    for (p, several) in &cloud.points {
        let (i, j) = (
            ((f64::from(p[0]) - origin.x_m) / FOOTPRINT_CELL_M).floor(),
            ((f64::from(p[1]) - origin.y_m) / FOOTPRINT_CELL_M).floor(),
        );
        if i < 0.0 || j < 0.0 || i as usize >= width || j as usize >= height {
            continue;
        }
        let k = j as usize * width + i as usize;
        if f64::from(p[2]) >= TALL_M {
            if *several {
                returns[k].1 += 1;
            } else {
                returns[k].0 += 1;
            }
        }
    }
    let tall: Vec<bool> = returns.iter().map(|(one, more)| one > more).collect();
    // Only cells within reach of the route that the cloud covers count.
    let counted: Vec<bool> = (0..width * height)
        .map(|k| {
            let c = (
                origin.x_m + ((k % width) as f64 + 0.5) * FOOTPRINT_CELL_M,
                origin.y_m + ((k / width) as f64 + 0.5) * FOOTPRINT_CELL_M,
            );
            distance_to_route(route, c.0, c.1) <= REACH_M - FOOTPRINT_SEARCH_M
        })
        .collect();
    let iou = |si: isize, sj: isize| {
        let (mut both, mut either) = (0usize, 0usize);
        for j in 0..height as isize {
            for i in 0..width as isize {
                let k = j as usize * width + i as usize;
                if !counted[k] {
                    continue;
                }
                let (pi, pj) = (i - si, j - sj);
                let p = pi >= 0
                    && pj >= 0
                    && (pi as usize) < width
                    && (pj as usize) < height
                    && plateau[pj as usize * width + pi as usize];
                both += usize::from(p && tall[k]);
                either += usize::from(p || tall[k]);
            }
        }
        both as f64 / either.max(1) as f64
    };
    let n = (FOOTPRINT_SEARCH_M / FOOTPRINT_CELL_M) as isize;
    let mut best = (iou(0, 0), 0, 0);
    let at_zero = best.0;
    for sj in -n..=n {
        for si in -n..=n {
            let v = iou(si, sj);
            if v > best.0 {
                best = (v, si, sj);
            }
        }
    }
    println!(
        "  PLATEAU footprints against the point cloud's roofs (single returns {TALL_M:.0} m up; {FOOTPRINT_CELL_M} m cells within {:.0} m of the route): overlap (IoU) {:.2} as they are, {:.2} shifted ({:+.1}, {:+.1}) m east, north",
        REACH_M - FOOTPRINT_SEARCH_M,
        at_zero,
        best.0,
        best.1 as f64 * FOOTPRINT_CELL_M,
        best.2 as f64 * FOOTPRINT_CELL_M
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ground_reaches_under_a_building_from_the_lowest_side() {
        // Ground returns around a 3 x 3 m building, higher to the east.
        let mut ground = HashMap::new();
        for i in -3..=3_i64 {
            for j in -3..=3_i64 {
                if i.abs() > 1 || j.abs() > 1 {
                    ground.insert((i, j), 40.0 + 0.1 * i as f64);
                }
            }
        }
        let filled = fill_ground(ground);
        assert_eq!(filled.len(), 49);
        // The west ring cell takes the ground west of it (39.8 m), and the
        // centre the lowest of its filled neighbours, that one.
        assert!((filled[&(0, 0)] - 39.8).abs() < 1e-9);
        assert!((filled[&(-1, 0)] - 39.8).abs() < 1e-9);
    }

    #[test]
    fn clutter_needs_a_few_returns_and_keeps_off_the_route() {
        let at = |x: f32, y: f32, h: f32| ([x, y, h], false);
        let mut points = vec![
            // A stray return 5 m north of the route: no clutter.
            at(0.0, 5.0, 0.5),
            // Canopy over the route: too high.
            at(2.0, 0.1, 4.0),
            at(2.0, 0.1, 4.1),
            at(2.0, 0.1, 4.2),
            // A car on the route: cleared.
            at(4.0, 0.1, 1.2),
            at(4.0, 0.1, 1.3),
            at(4.1, 0.1, 1.4),
        ];
        // A hedge top 3 m north: a 1 x 0.4 m patch of returns.
        for k in 0..10 {
            points.push(at(10.0 + 0.1 * k as f32, 3.05, 1.0));
            points.push(at(10.0 + 0.1 * k as f32, 3.25, 1.0));
        }
        let cloud = Cloud {
            points,
            ground_cells: 0,
            ground: HashMap::new(),
            sheets: Vec::new(),
            gone: 0,
        };
        let clutter = clutter_cells(&cloud, &[(-20.0, 0.0), (20.0, 0.0)], false);
        assert!(clutter.cleared >= 1);
        assert!(!clutter.cells.is_empty());
        assert!(clutter
            .cells
            .iter()
            .all(|&(x, y)| (9.9..11.1).contains(&x) && (2.9..3.5).contains(&y)));
    }

    #[test]
    fn rays_stop_at_the_voxels_and_pass_under_a_canopy() {
        let mut points = Vec::new();
        for k in 0..4 {
            let d = 0.1 * k as f32;
            // A hedge top 1 m high, 5 m east: filled down to the ground.
            points.push(([5.05 + d, 0.05, 1.0], false));
            points.push(([5.05 + d, 0.15, 1.0], false));
            // A canopy 4-5 m up, 10 m north.
            points.push(([0.05 + d, 10.05, 4.5], true));
            points.push(([0.05 + d, 10.15, 4.5], true));
        }
        let cloud = Cloud {
            points,
            ground_cells: 0,
            ground: HashMap::new(),
            sheets: Vec::new(),
            gone: 0,
        };
        let voxels = Voxels::build(
            &cloud,
            &[(-50.0, -20.0), (50.0, -20.0)],
            |_, _| 0.0,
            (1, 0.0),
            Edits::default(),
        );
        assert!(voxels.occupied > 0);
        let origin = Vec3::new(0.0, 0.15, 0.6);
        // Level east at 0.6 m: the filled hedge stops it about 5 m on.
        let t = voxels.raycast(origin, Vec3::X, 60.0).unwrap();
        assert!((4.7..5.2).contains(&t), "{t}");
        // Level north passes under the canopy; a ray up 15 degrees meets it.
        let north = Vec3::new(0.0, 1.0, 0.0);
        assert_eq!(voxels.raycast(Vec3::new(0.1, 0.0, 0.6), north, 60.0), None);
        let up = Vec3::new(0.0, 15f64.to_radians().cos(), 15f64.to_radians().sin());
        let t = voxels.raycast(Vec3::new(0.1, -4.0, 0.6), up, 60.0).unwrap();
        let hit = Vec3::new(0.1, -4.0, 0.6) + up * t;
        assert!(
            (3.5..5.0).contains(&hit.z) && (9.0..11.0).contains(&hit.y),
            "{hit:?}"
        );
        // The hedge's west face is in the map facing west, on the face.
        let surface = voxels.surface();
        assert!(surface
            .iter()
            .any(|(p, n)| (p.x - 4.8).abs() < 0.05 && p.z < 0.6 && n.x < -0.5));
    }

    #[test]
    fn a_listed_tree_stands_for_the_trunks_under_its_crown() {
        let text = "lon,lat,girth_cm,crown_m,height_m,species\n\
                    139.7000,35.6900,157,8,12,ケヤキ\n\
                    139.7001,35.6901,,,6,イチョウ\n\
                    139.8000,35.6900,100,4,8,far away\n";
        // A metre east per 1e-5 degree of longitude, north per latitude.
        let listed = parse_listed_trees(text, (35.69, 139.70), |lat, lon| {
            Some(((lon - 139.70) * 1.0e5, (lat - 35.69) * 1.0e5))
        });
        assert_eq!(listed.len(), 2);
        assert!((listed[0].girth_m.unwrap() - 1.57).abs() < 1e-9);
        assert_eq!((listed[1].girth_m, listed[1].crown_m), (None, None));
        let crowns = [
            ((2.0, 1.0), 3.15),   // under the first's 8 m crown
            ((10.0, 12.5), 2.85), // 2.5 m from the second: another tree
            ((30.0, 0.0), 4.05),
        ];
        let trunks = place_trunks(
            &crowns,
            &listed,
            &[(-50.0, -20.0), (50.0, -20.0)],
            |_, _| 0.0,
        );
        assert_eq!(trunks.len(), 4);
        let first = trunks[0];
        assert!(first.listed && (first.side_m - 0.5).abs() < 1e-3);
        assert!((first.height_m - 3.45).abs() < 1e-9);
        // No crown over the second: it branches out at 2.5 m, 0.3 m thick.
        assert_eq!((trunks[1].height_m, trunks[1].side_m), (2.5, 0.3));
        assert!(trunks[2..].iter().all(|t| !t.listed));
    }

    #[test]
    fn an_aged_survey_has_smaller_trees_and_some_cars_elsewhere() {
        let mut points = Vec::new();
        // A crown of leaves 3 x 3 x 3 voxels, 4.65-5.55 m up.
        for (i, j, k) in
            (0..3).flat_map(|i| (0..3).flat_map(move |j| (0..3).map(move |k| (i, j, k))))
        {
            let at = [
                0.15 + 0.3 * i as f32,
                30.15 + 0.3 * j as f32,
                4.8 + 0.3 * k as f32,
            ];
            points.extend([(at, true); 3]);
        }
        // Forty cars' tops (0.6 x 0.6 m, 1.2 m up) 3 m apart, and a hedge
        // 10 m long.
        for c in 0..40 {
            for (dx, dy) in [(0.0, 0.0), (0.3, 0.0), (0.0, 0.3), (0.3, 0.3)] {
                let at = [3.0 * c as f32 + 0.15 + dx, 50.15 + dy, 1.2];
                points.extend([(at, false); 3]);
            }
        }
        for x in 0..34 {
            points.extend([([0.15 + 0.3 * x as f32, 60.15, 1.0], false); 3]);
        }
        let cloud = Cloud {
            points,
            ground_cells: 0,
            ground: HashMap::new(),
            sheets: Vec::new(),
            gone: 0,
        };
        let build = |aged| {
            Voxels::build(
                &cloud,
                &[(-50.0, -20.0), (150.0, -20.0)],
                |_, _| 0.0,
                (1, 0.0),
                Edits {
                    aged,
                    ..Edits::default()
                },
            )
        };
        let (new, old) = (build(false), build(true));
        // Without the leaves: the crown is gone, cars and hedge stay.
        let bare = Voxels::build(
            &cloud,
            &[(-50.0, -20.0), (150.0, -20.0)],
            |_, _| 0.0,
            (1, 0.0),
            Edits {
                leafless: true,
                ..Edits::default()
            },
        );
        assert!(bare
            .raycast(Vec3::new(-5.0, 30.45, 5.1), Vec3::X, 20.0)
            .is_none());
        assert!(bare
            .raycast(Vec3::new(-5.0, 60.15, 0.6), Vec3::X, 20.0)
            .is_some());
        assert!(bare
            .raycast(Vec3::new(-5.0, 50.15, 0.6), Vec3::X, 20.0)
            .is_some());
        assert_eq!((new.eroded, new.moved), (0, (0, 0)));
        // One tree, its trunk under the crown's centre, up to 4.65 m; the
        // cars and the hedge are not crowns.
        assert_eq!(new.crowns.len(), 1);
        let ((x, y), base) = new.crowns[0];
        assert!(
            (x - 0.45).abs() < 1e-6 && (y - 30.45).abs() < 1e-6,
            "{x} {y}"
        );
        assert!((base - 4.65).abs() < 1e-6, "{base}");
        // The crown's outer 26 voxels are gone, its heart stays.
        assert_eq!(old.eroded, 26);
        assert!(old
            .raycast(Vec3::new(-5.0, 30.45, 5.1), Vec3::X, 20.0)
            .is_some());
        assert!(old
            .raycast(Vec3::new(-5.0, 30.15, 5.1), Vec3::X, 20.0)
            .is_none());
        // The cars may have moved, the hedge not.
        assert_eq!(old.moved.1, 40);
        assert!((6..=22).contains(&old.moved.0), "{:?}", old.moved);
        assert!(old
            .raycast(Vec3::new(-5.0, 60.15, 0.6), Vec3::X, 20.0)
            .is_some());
    }

    #[test]
    fn moved_walls_keep_their_direction_and_stay_joined() {
        let house = crate::plateau::oriented_box((0.0, 0.0, 0.0), 0.4, (12.0, 8.0, 10.0), 5);
        let mut moved = house.clone();
        move_walls(&mut moved, 0.5);
        for (a, b) in house.iter().zip(&moved) {
            assert!(a.normal.dot(b.normal) > 0.999);
            if a.normal.z.abs() < 0.3 {
                let side = (a.normal.y.atan2(a.normal.x) / std::f64::consts::FRAC_PI_4)
                    .round()
                    .rem_euclid(8.0) as u8;
                let by = (b.vertices[0] - a.vertices[0]).dot(a.normal);
                assert!((by - 0.5 * wall_draw(5, side)).abs() < 0.01, "{by}");
            }
        }
        // Corners that were one point still are.
        let points = |m: &[rne_gnss::MeshTriangle]| {
            m.iter()
                .flat_map(|t| t.vertices)
                .map(|v| [v.x, v.y, v.z].map(|c| (c * 1.0e4).round() as i64))
                .collect::<std::collections::HashSet<_>>()
                .len()
        };
        assert_eq!(points(&house), points(&moved));
        // The draws have the spread they are asked for.
        let draws: Vec<f64> = (0..4000).map(|n| wall_draw(n / 8, (n % 8) as u8)).collect();
        let mean = draws.iter().sum::<f64>() / 4000.0;
        let sd = (draws.iter().map(|d| (d - mean).powi(2)).sum::<f64>() / 4000.0).sqrt();
        assert!(mean.abs() < 0.05 && (sd - 1.0).abs() < 0.05, "{mean} {sd}");
    }

    #[test]
    fn vehicles_on_the_road_are_left_out_and_the_rest_stays() {
        let mut points = Vec::new();
        let mut roof = |x0: f32, y0: f32, (l, w): (f32, f32), h: f32, leaves: bool| {
            for i in 0..(l / 0.1) as usize {
                for j in 0..(w / 0.1) as usize {
                    points.push(([x0 + 0.1 * i as f32, y0 + 0.1 * j as f32, h], leaves));
                }
            }
        };
        roof(0.0, 0.0, (4.5, 1.8), 1.5, false); // a car on the road
        roof(10.0, 0.0, (10.5, 2.5), 3.1, false); // a bus: its roof only
        roof(30.0, 0.0, (4.5, 1.8), 1.5, false); // a car off the road
        roof(0.0, 6.0, (25.0, 0.9), 1.0, false); // a long low wall
        roof(10.0, 10.0, (4.5, 1.8), 1.5, true); // a bush
        let cloud = Cloud {
            points,
            ground_cells: 0,
            ground: HashMap::new(),
            sheets: Vec::new(),
            gone: 0,
        };
        let v = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let route = [(-50.0, -20.0), (50.0, -20.0)];
        let road = RoadCells::new(
            &[
                [v(-5.0, -5.0), v(25.0, -5.0), v(25.0, 15.0)],
                [v(-5.0, -5.0), v(25.0, 15.0), v(-5.0, 15.0)],
            ],
            &route,
        );
        let edits = Edits {
            clear_vehicles: Some(&road),
            ..Edits::default()
        };
        let voxels = Voxels::build(&cloud, &route, |_, _| 0.0, (1, 0.0), edits);
        assert_eq!(voxels.vehicles, 2);
        let stands = |x: f64, y: f64, z: f64| voxels.at(Vec3::new(x, y, z)).is_some();
        assert!(!stands(2.0, 1.0, 1.4) && !stands(15.0, 1.0, 3.0));
        assert!(stands(32.0, 1.0, 1.4) && stands(12.0, 6.4, 0.9));
        assert_eq!(
            voxels.at(Vec3::new(12.0, 11.0, 1.4)).map(|v| v.1),
            Some(true)
        );
    }

    #[test]
    fn the_map_keeps_what_returned_the_beam_once() {
        let route = [(-20.0, 0.0), (20.0, 0.0)];
        let mut points = Vec::new();
        for k in 0..5 {
            // A planter 3 m north: single returns.
            points.push(([0.1 * k as f32, 3.05, 0.6], false));
            // Shrubs 3 m south: the beam goes on through the leaves.
            points.push(([0.1 * k as f32, -3.05, 0.6], true));
        }
        let cloud = Cloud {
            points,
            ground_cells: 0,
            ground: HashMap::new(),
            sheets: Vec::new(),
            gone: 0,
        };
        let world = clutter_cells(&cloud, &route, false);
        let map = clutter_cells(&cloud, &route, true);
        assert!(world.cells.iter().any(|&(_, y)| y < 0.0));
        assert!(map.cells.iter().any(|&(_, y)| y > 0.0));
        assert!(map.cells.iter().all(|&(_, y)| y > 0.0));
    }

    #[test]
    fn osm_pieces_are_told_apart_by_their_footprint() {
        assert_eq!(kind((0.4, 0.4)), "trees");
        assert_eq!(kind((5.0, 0.8)), "hedges");
        assert_eq!(kind((5.0, 0.25)), "walls");
        assert_eq!(kind((5.0, 0.1)), "fences");
    }
}
