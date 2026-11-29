//! Example 166: Mt. Tsukuba from open data — real terrain and the real sky.
//!
//! Four GSI elevation tiles (国土地理院 標高タイル `dem_png`, zoom 14, about
//! 10 m) around Mt. Tsukuba become a 3.6 km x 3.6 km ENU elevation grid.
//! On it:
//!
//! * a terrain-aware `rne_nav` costmap (slopes over 20° cost more, over 34°
//!   are lethal) plans a route from Tsukuba-san shrine (about 270 m) to the
//!   Nyotai-san summit (877 m), and
//! * the terrain becomes a GNSS mesh, so the mountain blocks, reflects and
//!   diffracts the real 2026-11-26 sky (IGS broadcast ephemerides, as in
//!   example 165) at the shrine, on the slope and on the summit.
//!
//! Run: `cargo run --release -p tsukuba_terrain --example 166_tsukuba_terrain
//! [-- --smoke] [--png out.png]`

use rne_gnss::{
    gnss_time_from_calendar, parse_rinex3_navigation, AtmosphereConfig, Constellation, FixStatus,
    GnssReceiver, GnssScene, GnssSystem, ReceiverConfig, SignalPath, SurfaceMaterial,
};
use rne_math::Vec3;
use rne_nav::{
    apply_terrain_layer, plan_path, Costmap, CostmapConfig, ElevationConfig, ElevationMap,
    GlobalPlannerConfig, Path2d, Pose2d, TerrainConfig,
};
use rne_opendata::{decode_gsi_png, DemMosaic, ElevationGrid, TileId};
use std::sync::Arc;

const TILES: [(u32, u32, &[u8]); 4] = [
    (
        14567,
        6420,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14567/6420.png"),
    ),
    (
        14568,
        6420,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14568/6420.png"),
    ),
    (
        14567,
        6421,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14567/6421.png"),
    ),
    (
        14568,
        6421,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14568/6421.png"),
    ),
];
const BRDC: &str = include_str!("../../assets/gnss/brdc_20261126_0204.rnx");

/// Grid centre, size and spacing.
const CENTRE_DEG: (f64, f64) = (36.2265, 140.0977);
const SIZE_M: f64 = 3_600.0;
const SPACING_M: f64 = 10.0;
/// GSIGEO2011 geoid height around Mt. Tsukuba.
const GEOID_M: f64 = 40.0;
const SHRINE_DEG: (f64, f64) = (36.2122, 140.1006);
const SUMMIT_DEG: (f64, f64) = (36.2254, 140.1068);
/// GNSS sites: name and latitude/longitude.
const SITES: [(&str, (f64, f64)); 4] = [
    ("Tsukuba-san shrine", SHRINE_DEG),
    ("south-slope gully", (36.2200, 140.1030)),
    ("north foot", (36.2380, 140.0900)),
    ("Nyotai-san summit", SUMMIT_DEG),
];
/// Antenna height above the terrain.
const ANTENNA_M: f64 = 1.5;

fn mosaic() -> DemMosaic {
    let mut mosaic = DemMosaic::new();
    for (x, y, bytes) in TILES {
        let tile = decode_gsi_png(TileId { z: 14, x, y }, bytes).expect("bundled tile decodes");
        mosaic.insert(tile).expect("one zoom level");
    }
    mosaic
}

fn terrain() -> ElevationGrid {
    ElevationGrid::sample(
        &mosaic(),
        CENTRE_DEG.0,
        CENTRE_DEG.1,
        SIZE_M,
        SIZE_M,
        SPACING_M,
        GEOID_M,
    )
    .expect("grid inside the bundled tiles")
}

/// ENU (east, north) of a latitude/longitude on the grid's frame.
fn enu_of(grid: &ElevationGrid, (lat, lon): (f64, f64)) -> (f64, f64) {
    let p = grid
        .frame
        .ecef_to_enu(rne_gnss::Geodetic::from_degrees(lat, lon, 0.0).to_ecef());
    (p.x, p.y)
}

/// The costmap's plane is (east, south).
fn plane(east: f64, north: f64) -> Vec3 {
    Vec3::new(east, -north, 0.0)
}

/// Route statistics.
#[derive(Clone, Debug)]
struct Route {
    path: Path2d,
    length_m: f64,
    climb_m: f64,
    max_slope_deg: f64,
    straight_max_slope_deg: f64,
}

fn plan_route(grid: &ElevationGrid) -> Route {
    let n = grid.columns;
    let half = 0.5 * (n - 1) as f64 * SPACING_M;
    // Cell centres on the samples: origin at the north-west corner minus
    // half a cell, in the (east, south) plane.
    let origin = Pose2d::new(-half - 0.5 * SPACING_M, -half - 0.5 * SPACING_M, 0.0);
    let mut elevation = ElevationMap::new(
        grid.columns,
        grid.rows,
        SPACING_M,
        origin,
        ElevationConfig { max_step_m: 1.0 },
    )
    .expect("valid elevation map");
    elevation.integrate(&grid.world_points());
    let occupancy = elevation.to_obstacle_grid().expect("grid");
    let mut costmap = Costmap::from_occupancy(
        &occupancy,
        &CostmapConfig {
            inscribed_radius_m: 0.0,
            inflation_radius_m: 0.0,
            // ElevationMap marks known cells free at log-odds -0.4 (p = 0.40).
            free_probability: 0.45,
            ..CostmapConfig::default()
        },
    )
    .expect("costmap");
    apply_terrain_layer(
        &mut costmap,
        &elevation,
        &TerrainConfig {
            max_traversable_slope_rad: 20.0_f64.to_radians(),
            lethal_slope_rad: 34.0_f64.to_radians(),
            lethal_step_m: 50.0,
            slope_cost: 250.0,
        },
    )
    .expect("same geometry");
    let (se, sn) = enu_of(grid, SHRINE_DEG);
    let (ge, gn) = enu_of(grid, SUMMIT_DEG);
    let path = plan_path(
        &costmap,
        plane(se, sn),
        plane(ge, gn),
        &GlobalPlannerConfig {
            cost_weight: 2.0,
            ..GlobalPlannerConfig::default()
        },
    )
    .expect("a route up the mountain exists");
    let (mut climb, mut max_slope, mut length) = (0.0_f64, 0.0_f64, 0.0);
    let profile = |path: &Path2d, step: f64| {
        let total = path.length_m();
        let count = (total / step).ceil() as usize;
        (0..=count)
            .filter_map(|k| path.point_at_distance((k as f64 * step).min(total)))
            .map(|p| (p.x, -p.y, grid.height_at(p.x, -p.y).unwrap_or(0.0)))
            .collect::<Vec<_>>()
    };
    let samples = profile(&path, 20.0);
    for w in samples.windows(2) {
        let d = (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1);
        let dz = w[1].2 - w[0].2;
        length += d.hypot(dz);
        climb += dz.max(0.0);
        if d > 1.0 {
            max_slope = max_slope.max((dz.abs() / d).atan().to_degrees());
        }
    }
    let straight = Path2d::from_points(&[plane(se, sn), plane(ge, gn)]);
    let mut straight_max = 0.0_f64;
    for w in profile(&straight, 20.0).windows(2) {
        let d = (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1);
        if d > 1.0 {
            straight_max = straight_max.max(((w[1].2 - w[0].2).abs() / d).atan().to_degrees());
        }
    }
    Route {
        path,
        length_m: length,
        climb_m: climb,
        max_slope_deg: max_slope,
        straight_max_slope_deg: straight_max,
    }
}

/// Fraction of the sky between `mask_deg` and the zenith (solid-angle
/// weighted) hidden by the terrain mesh, seen from `antenna`.
fn hidden_sky_fraction(scene: &GnssScene, antenna: Vec3, mask_deg: f64) -> f64 {
    let (mut hidden, mut total) = (0.0, 0.0);
    for a in 0..72 {
        let az = (f64::from(a) * 5.0).to_radians();
        let mut el_deg = mask_deg + 0.5;
        while el_deg < 90.0 {
            let el = el_deg.to_radians();
            let weight = el.cos();
            let dir = Vec3::new(az.sin() * el.cos(), az.cos() * el.cos(), el.sin());
            total += weight;
            if scene.occluded(antenna, dir, 1.0e5) {
                hidden += weight;
            }
            el_deg += 1.0;
        }
    }
    hidden / total
}

/// GNSS statistics at one site over a sweep of epochs.
#[derive(Clone, Copy, Debug)]
struct SiteStats {
    line_of_sight: f64,
    nlos_tracked: f64,
    availability: f64,
    hdop: f64,
    horizontal_p95_m: f64,
}

fn gnss_site(
    scene: &GnssScene,
    constellation: &Constellation,
    config: ReceiverConfig,
    grid: &ElevationGrid,
    antenna: Vec3,
    epochs: usize,
    interval_s: f64,
) -> SiteStats {
    let mut receiver = GnssReceiver::new(config).expect("receiver");
    let (mut los, mut nlos, mut hdop, mut errors) = (0.0, 0.0, 0.0, Vec::new());
    for k in 0..epochs {
        let t = k as f64 * interval_s;
        let epoch = receiver.observe(scene, constellation, &grid.frame, antenna, t);
        let fix = receiver.solve(&epoch, &grid.frame);
        for o in &epoch.observations {
            match o.signals.first().map(|s| s.path) {
                Some(SignalPath::LineOfSight | SignalPath::LineOfSightMultipath) => los += 1.0,
                Some(SignalPath::NonLineOfSight | SignalPath::Diffracted) => nlos += 1.0,
                _ => {}
            }
        }
        if fix.status != FixStatus::NoFix {
            hdop += fix.dop.hdop;
            let e = fix.position_enu_m - antenna;
            errors.push(e.x.hypot(e.y));
        }
    }
    errors.sort_by(f64::total_cmp);
    let n = epochs as f64;
    SiteStats {
        line_of_sight: los / n,
        nlos_tracked: nlos / n,
        availability: errors.len() as f64 / n,
        hdop: hdop / errors.len().max(1) as f64,
        horizontal_p95_m: errors
            .get(((errors.len().max(1) - 1) as f64 * 0.95).round() as usize)
            .copied()
            .unwrap_or(f64::NAN),
    }
}

/// The real four-system sky at 02:30 GPS time and a matching receiver.
fn real_sky() -> (Constellation, ReceiverConfig) {
    let nav = parse_rinex3_navigation(BRDC).expect("bundled RINEX");
    let epoch = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 26, 2, 30, 0.0);
    let sky = nav.constellation_at(
        epoch,
        &[
            GnssSystem::Gps,
            GnssSystem::Galileo,
            GnssSystem::Qzss,
            GnssSystem::BeiDou,
        ],
    );
    let config = ReceiverConfig {
        epoch,
        atmosphere: AtmosphereConfig {
            klobuchar: nav.gps_klobuchar.unwrap_or_default(),
            ..AtmosphereConfig::default()
        },
        ..ReceiverConfig::default()
    };
    (sky, config)
}

/// Scenes without and with the terrain mesh (no flat ground plane either way).
fn scenes(grid: &ElevationGrid) -> (GnssScene, GnssScene) {
    let mut flat = GnssScene::open_sky();
    flat.ground = None;
    let mut mountain = flat.clone();
    mountain.mesh = Some(Arc::new(grid.to_gnss_mesh(3, SurfaceMaterial::GROUND, 0)));
    (flat, mountain)
}

fn site_antenna(grid: &ElevationGrid, site: (f64, f64)) -> Vec3 {
    let (e, n) = enu_of(grid, site);
    Vec3::new(
        e,
        n,
        grid.height_at(e, n).expect("site on the grid") + ANTENNA_M,
    )
}

fn write_png(path: &str, grid: &ElevationGrid, route: &Route) -> std::io::Result<()> {
    let (w, h) = (grid.columns, grid.rows);
    let (lo, hi) = grid.height_range_m();
    let mut rgb = vec![0u8; w * h * 3];
    let light = Vec3::new(-1.0, 1.0, 1.0).normalize();
    for r in 0..h {
        for c in 0..w {
            let at = |c: usize, r: usize| grid.up_m[r.min(h - 1) * w + c.min(w - 1)];
            let dzdx = (at(c + 1, r) - at(c.saturating_sub(1), r)) / (2.0 * SPACING_M);
            let dzdy = (at(c, r.saturating_sub(1)) - at(c, r + 1)) / (2.0 * SPACING_M);
            let normal = Vec3::new(-dzdx, -dzdy, 1.0).normalize();
            let shade = normal.dot(light).clamp(0.0, 1.0);
            let t = (at(c, r) - lo) / (hi - lo);
            let base = [70.0 + 120.0 * t, 120.0 + 60.0 * t, 70.0 + 110.0 * t];
            for k in 0..3 {
                rgb[(r * w + c) * 3 + k] = (base[k] * (0.35 + 0.75 * shade)).min(255.0) as u8;
            }
        }
    }
    let total = route.path.length_m();
    let mut d = 0.0;
    while d <= total {
        if let Some(p) = route.path.point_at_distance(d) {
            let c = (p.x / SPACING_M + 0.5 * (w - 1) as f64).round() as isize;
            let r = (p.y / SPACING_M + 0.5 * (h - 1) as f64).round() as isize;
            for (dc, dr) in [(0, 0), (1, 0), (0, 1), (-1, 0), (0, -1)] {
                let (cc, rr) = (c + dc, r + dr);
                if cc >= 0 && rr >= 0 && (cc as usize) < w && (rr as usize) < h {
                    let i = (rr as usize * w + cc as usize) * 3;
                    rgb[i..i + 3].copy_from_slice(&[230, 40, 40]);
                }
            }
        }
        d += 2.0;
    }
    let file = std::io::BufWriter::new(std::fs::File::create(path)?);
    let mut encoder = png::Encoder::new(file, w as u32, h as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(std::io::Error::other)?;
    writer
        .write_image_data(&rgb)
        .map_err(std::io::Error::other)?;
    Ok(())
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let smoke = args.iter().any(|a| a == "--smoke");
    let png_path = args
        .iter()
        .position(|a| a == "--png")
        .and_then(|i| args.get(i + 1).cloned());

    let grid = terrain();
    let (lo, hi) = grid.height_range_m();
    let steep = |deg: f64| {
        let mut count = 0usize;
        let mut total = 0usize;
        for r in 1..grid.rows - 1 {
            for c in 1..grid.columns - 1 {
                let p = grid.sample_enu(c, r);
                if let Some(s) = grid.slope_at(p.x, p.y) {
                    total += 1;
                    count += usize::from(s.to_degrees() > deg);
                }
            }
        }
        100.0 * count as f64 / total as f64
    };
    println!(
        "GSI DEM (10 m) around Mt. Tsukuba: {} x {} samples at {SPACING_M} m, relief {:.0} m; slopes > 20 deg: {:.1} %, > 34 deg: {:.1} %",
        grid.columns,
        grid.rows,
        hi - lo,
        steep(20.0),
        steep(34.0)
    );

    let route = plan_route(&grid);
    println!(
        "Route shrine -> Nyotai-san: {:.0} m walked, {:.0} m climbed, steepest 20 m stretch {:.1} deg (straight line would reach {:.1} deg)",
        route.length_m, route.climb_m, route.max_slope_deg, route.straight_max_slope_deg
    );
    if let Some(path) = &png_path {
        write_png(path, &grid, &route).expect("write PNG");
        println!("Wrote {path}");
    }

    // GNSS: the real sky from 02:30 to 03:30, with and without the mountain.
    let (sky, config) = real_sky();
    let (flat, mountain) = scenes(&grid);
    let (epochs, interval_s) = if smoke { (3, 600.0) } else { (61, 60.0) };
    println!(
        "\nReal sky 2026-11-26 02:30-03:30 GPST, {epochs} epochs; 10 deg mask\n{:<20} {:>7} {:>8} {:>6} {:>6} {:>7} {:>6} {:>8}",
        "site", "hidden", "terrain", "LOS", "NLOS", "avail", "HDOP", "p95 [m]"
    );
    for (name, site) in SITES {
        let antenna = site_antenna(&grid, site);
        let hidden = hidden_sky_fraction(&mountain, antenna, 10.0);
        for (label, scene) in [("off", &flat), ("on", &mountain)] {
            let s = gnss_site(scene, &sky, config, &grid, antenna, epochs, interval_s);
            println!(
                "{name:<20} {:>6.0}% {label:>8} {:>6.1} {:>6.1} {:>6.0}% {:>6.2} {:>8.2}",
                100.0 * hidden,
                s.line_of_sight,
                s.nlos_tracked,
                100.0 * s.availability,
                s.hdop,
                s.horizontal_p95_m
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn route_and_terrain_masking_are_physical() {
        let grid = terrain();
        let (lo, hi) = grid.height_range_m();
        assert!(hi - lo > 600.0, "relief {}", hi - lo);
        let route = plan_route(&grid);
        // The summit is ~600 m above the shrine and ~1.5 km away.
        assert!(route.climb_m > 550.0, "{route:?}");
        assert!(route.length_m > 1_600.0, "{route:?}");
        assert!(
            route.max_slope_deg < route.straight_max_slope_deg,
            "{route:?}"
        );

        let (sky, config) = real_sky();
        let (flat, mountain) = scenes(&grid);
        let gully = site_antenna(&grid, SITES[1].1);
        let summit = site_antenna(&grid, SUMMIT_DEG);
        assert!(hidden_sky_fraction(&mountain, gully, 10.0) > 0.2);
        assert!(hidden_sky_fraction(&mountain, summit, 10.0) < 0.01);
        let open = gnss_site(&flat, &sky, config, &grid, gully, 1, 60.0);
        let shaded = gnss_site(&mountain, &sky, config, &grid, gully, 1, 60.0);
        // The gully's walls hide satellites.
        assert!(
            shaded.line_of_sight + 3.0 < open.line_of_sight,
            "{open:?} {shaded:?}"
        );
    }
}
