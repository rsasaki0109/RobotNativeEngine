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

use crate::nav::{build_prior_map, distance_to_route};
use crate::plateau::PlateauCity;
use crate::remap;
use rne_gnss::Geodetic;
use rne_math::Vec3;
use rne_opendata::{geodetic_to_plane, sheet_500, LasPoints, CLASS_GROUND};
use std::collections::{BTreeSet, HashMap};
use std::path::PathBuf;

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
    sheets: Vec<String>,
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
    let mut others: Vec<(f64, f64, f64, bool)> = Vec::new();
    for sheet in &sheets {
        let path = PathBuf::from(format!("target/opendata/tokyopc/{sheet}.las"));
        let bytes = std::fs::read(&path).map_err(|e| {
            format!(
                "{}: {e}: run `python3 scripts/fetch_open_geodata.py tokyopc --sheets {}` first",
                path.display(),
                sheets.iter().cloned().collect::<Vec<_>>().join(" ")
            )
        })?;
        for p in LasPoints::new(&bytes).map_err(|e| format!("{}: {e}", path.display()))? {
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
            } else {
                others.push((e, n, p.z, p.number_of_returns > 1));
            }
        }
    }
    let ground_cells = ground.len();
    let ground = fill_ground(ground);
    let points = others
        .into_iter()
        .filter_map(|(e, n, z, several)| {
            let key = (
                (e / GROUND_CELL_M).floor() as i64,
                (n / GROUND_CELL_M).floor() as i64,
            );
            ground
                .get(&key)
                .map(|g| ([e as f32, n as f32, (z - g) as f32], several))
        })
        .collect();
    Ok(Cloud {
        points,
        ground_cells,
        sheets: sheets.into_iter().collect(),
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
            sheets: Vec::new(),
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
            sheets: Vec::new(),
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
