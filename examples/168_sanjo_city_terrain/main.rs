//! Example 168: a real town on real ground — PLATEAU buildings on the GSI
//! 5 m laser DEM, under the real GNSS sky.
//!
//! The PLATEAU 2025 model of Sanjo City (mesh 56383756 around Kita-Sanjo
//! Station, bundled with example 46, CC BY 4.0) and four GSI DEM5A tiles
//! (laser survey, zoom 15, about 4 m pixels, its voids over water filled
//! from DEM10B; 出典：国土地理院) share the
//! JGD2011 datum and orthometric heights. The example
//!
//! 1. checks the two data sets against each other: how far each building's
//!    base is from the DEM ground under it;
//! 2. joins terrain and buildings into one GNSS mesh and traces the real
//!    2026-11-26 03:00 sky (IGS broadcast ephemerides) at every street point,
//!    against the usual simplification of buildings on a flat ground plane;
//! 3. optionally writes a map (`--png out.png`): hillshade, buildings by
//!    height, street points by satellites in view.
//!
//! Run: `cargo run --release -p sanjo_city_terrain --example 168_sanjo_city_terrain [-- --smoke] [--png out.png]`

use rne_gnss::{
    gnss_time_from_calendar, parse_rinex3_navigation, Constellation, GnssReceiver, GnssScene,
    GnssSystem, MeshTriangle, ReceiverConfig, SignalPath, SurfaceMaterial, TraceConfig,
    TriangleMesh,
};
use rne_math::Vec3;
use rne_opendata::{
    decode_gsi_png, place_on_terrain, terrain_and_city_mesh, DemMosaic, ElevationGrid, GeoSolid,
    HeightMode, PlacedSolid, TileId,
};
use std::sync::Arc;

const BUILDINGS: &str =
    include_str!("../46_plateau_drone_gif/assets/sanjo_2025/56383756_bldg_6697.gml");
const TILES: [(u32, u32, &[u8]); 4] = [
    (
        29031,
        12681,
        include_bytes!("../../assets/terrain/gsi_dem5a_png/15/29031/12681.png"),
    ),
    (
        29032,
        12681,
        include_bytes!("../../assets/terrain/gsi_dem5a_png/15/29032/12681.png"),
    ),
    (
        29031,
        12682,
        include_bytes!("../../assets/terrain/gsi_dem5a_png/15/29031/12682.png"),
    ),
    (
        29032,
        12682,
        include_bytes!("../../assets/terrain/gsi_dem5a_png/15/29032/12682.png"),
    ),
];
/// DEM10B (zoom 14, about 10 m) to fill the laser DEM's voids over water.
const COARSE_TILES: [(u32, u32, &[u8]); 4] = [
    (
        14515,
        6340,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14515/6340.png"),
    ),
    (
        14516,
        6340,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14516/6340.png"),
    ),
    (
        14515,
        6341,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14515/6341.png"),
    ),
    (
        14516,
        6341,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14516/6341.png"),
    ),
];
const BRDC: &str = include_str!("../../assets/gnss/brdc_20261126_0204.rnx");
/// Centre of the PLATEAU mesh.
const CENTRE_DEG: (f64, f64) = (37.6319, 138.9551);
const SIZE_M: f64 = 700.0;
const SPACING_M: f64 = 4.0;
/// GSIGEO2011 geoid height around Sanjo, approximately.
const GEOID_M: f64 = 38.7;
/// Street points: every 10 m within this radius of the centre.
const STREET_RADIUS_M: f64 = 140.0;

fn mosaic(z: u8, tiles: &[(u32, u32, &[u8])]) -> DemMosaic {
    let mut mosaic = DemMosaic::new();
    for &(x, y, bytes) in tiles {
        mosaic
            .insert(decode_gsi_png(TileId { z, x, y }, bytes).expect("bundled tile"))
            .expect("one zoom");
    }
    mosaic
}

fn grid() -> ElevationGrid {
    let (fine, coarse) = (mosaic(15, &TILES), mosaic(14, &COARSE_TILES));
    ElevationGrid::sample_layered(
        &[&fine, &coarse],
        CENTRE_DEG.0,
        CENTRE_DEG.1,
        SIZE_M,
        SIZE_M,
        SPACING_M,
        GEOID_M,
    )
    .expect("grid inside the tiles")
}

fn buildings(grid: &ElevationGrid, mode: HeightMode) -> Vec<PlacedSolid> {
    let solids: Vec<GeoSolid> = rne_plateau::parse_building_triangles(BUILDINGS)
        .expect("bundled CityGML parses")
        .into_iter()
        .map(|b| GeoSolid {
            id: b.id,
            triangles: b.triangles.iter().map(|t| t.vertices).collect(),
        })
        .collect();
    place_on_terrain(grid, &solids, mode)
}

/// Median and 95th percentile of |x|, and the median of x.
fn stats(values: &[f64]) -> (f64, f64, f64) {
    let mut v: Vec<f64> = values.to_vec();
    v.sort_by(f64::total_cmp);
    let mut a: Vec<f64> = values.iter().map(|x| x.abs()).collect();
    a.sort_by(f64::total_cmp);
    let at = |s: &[f64], p: f64| s[((s.len() - 1) as f64 * p).round() as usize];
    (at(&v, 0.5), at(&a, 0.5), at(&a, 0.95))
}

/// Street points: ENU (east, north) on a 10 m lattice, outside every
/// footprint (2 m margin).
fn street_points(solids: &[PlacedSolid], step_m: f64) -> Vec<(f64, f64)> {
    let mut points = Vec::new();
    let n = (STREET_RADIUS_M / step_m) as i32;
    for i in -n..=n {
        for j in -n..=n {
            let (e, nn) = (f64::from(i) * step_m, f64::from(j) * step_m);
            if e.hypot(nn) <= STREET_RADIUS_M && !solids.iter().any(|s| s.covers(e, nn, 2.0)) {
                points.push((e, nn));
            }
        }
    }
    points
}

/// Satellites in line of sight at one point.
fn line_of_sight(
    scene: &GnssScene,
    sky: &Constellation,
    config: ReceiverConfig,
    grid: &ElevationGrid,
    antenna: Vec3,
) -> usize {
    let mut receiver = GnssReceiver::new(config).expect("receiver");
    let epoch = receiver.observe(scene, sky, &grid.frame, antenna, 0.0);
    epoch
        .observations
        .iter()
        .filter(|o| {
            matches!(
                o.signals.first().map(|s| s.path),
                Some(SignalPath::LineOfSight | SignalPath::LineOfSightMultipath)
            )
        })
        .count()
}

/// Per street point, line-of-sight satellites for the flat-ground scene and
/// the terrain scene.
fn sky_survey(grid: &ElevationGrid, points: &[(f64, f64)]) -> Vec<(usize, usize)> {
    let nav = parse_rinex3_navigation(BRDC).expect("bundled RINEX");
    let epoch = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 26, 3, 0, 0.0);
    let sky = nav.constellation_at(
        epoch,
        &[
            GnssSystem::Gps,
            GnssSystem::Galileo,
            GnssSystem::Qzss,
            GnssSystem::BeiDou,
        ],
    );
    // Line of sight is all the survey counts: no reflections or diffraction.
    let config = ReceiverConfig {
        epoch,
        trace: TraceConfig {
            max_reflections: 0,
            diffraction: false,
            ..TraceConfig::default()
        },
        ..ReceiverConfig::default()
    };
    // The usual simplification: buildings at their source heights on a flat
    // ground plane at the datum (the DEM at the centre).
    let source = buildings(grid, HeightMode::Source);
    let mut flat = GnssScene::open_sky();
    flat.mesh = Some(Arc::new(TriangleMesh::new(
        source
            .iter()
            .enumerate()
            .flat_map(|(i, s)| {
                s.triangles_m.iter().filter_map(move |t| {
                    MeshTriangle::new(*t, SurfaceMaterial::CONCRETE, i as u32 + 1)
                })
            })
            .collect(),
    )));
    // Real ground: the DEM (32 m triangles) under the same buildings.
    let mut real = GnssScene::open_sky();
    real.ground = None;
    real.mesh = Some(Arc::new(terrain_and_city_mesh(
        grid,
        &source,
        8,
        SurfaceMaterial::CONCRETE,
    )));
    points
        .iter()
        .map(|&(e, n)| {
            let ground = grid.height_at(e, n).expect("street point on the grid");
            (
                line_of_sight(&flat, &sky, config, grid, Vec3::new(e, n, 1.5)),
                line_of_sight(&real, &sky, config, grid, Vec3::new(e, n, ground + 1.5)),
            )
        })
        .collect()
}

fn write_png(
    path: &str,
    grid: &ElevationGrid,
    solids: &[PlacedSolid],
    points: &[(f64, f64)],
    survey: &[(usize, usize)],
) -> std::io::Result<()> {
    let (w, h) = (grid.columns, grid.rows);
    let (lo, hi) = grid.height_range_m();
    let mut rgb = vec![0u8; w * h * 3];
    let light = Vec3::new(-1.0, 1.0, 1.5).normalize();
    let half = 0.5 * (w - 1) as f64 * SPACING_M;
    for r in 0..h {
        for c in 0..w {
            let at = |c: usize, r: usize| grid.up_m[r.min(h - 1) * w + c.min(w - 1)];
            let dzdx = (at(c + 1, r) - at(c.saturating_sub(1), r)) / (2.0 * SPACING_M);
            let dzdy = (at(c, r.saturating_sub(1)) - at(c, r + 1)) / (2.0 * SPACING_M);
            let shade = Vec3::new(-dzdx, -dzdy, 1.0)
                .normalize()
                .dot(light)
                .clamp(0.0, 1.0);
            let t = ((at(c, r) - lo) / (hi - lo).max(0.1)).clamp(0.0, 1.0);
            let base = [90.0 + 110.0 * t, 130.0 + 70.0 * t, 90.0 + 60.0 * t];
            let (e, n) = (c as f64 * SPACING_M - half, half - r as f64 * SPACING_M);
            let mut colour = base.map(|b| b * (0.45 + 0.65 * shade));
            if let Some(s) = solids.iter().find(|s| s.covers(e, n, 0.0)) {
                let height = (s.top_up_m() - s.base_up_m).clamp(0.0, 25.0) / 25.0;
                colour = [
                    150.0 + 100.0 * height,
                    150.0 - 60.0 * height,
                    160.0 - 120.0 * height,
                ];
            }
            for k in 0..3 {
                rgb[(r * w + c) * 3 + k] = colour[k].min(255.0) as u8;
            }
        }
    }
    for (&(e, n), &(_, real)) in points.iter().zip(survey) {
        let c = ((e + half) / SPACING_M).round() as usize;
        let r = ((half - n) / SPACING_M).round() as usize;
        let t = (real as f64 / 35.0).clamp(0.0, 1.0);
        let colour = [(255.0 * (1.0 - t)) as u8, (60.0 + 170.0 * t) as u8, 255];
        for (dc, dr) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
            let i = ((r + dr).min(h - 1) * w + (c + dc).min(w - 1)) * 3;
            rgb[i..i + 3].copy_from_slice(&colour);
        }
    }
    let file = std::io::BufWriter::new(std::fs::File::create(path)?);
    let mut encoder = png::Encoder::new(file, w as u32, h as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(std::io::Error::other)?;
    writer.write_image_data(&rgb).map_err(std::io::Error::other)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let smoke = args.iter().any(|a| a == "--smoke");
    let png_path = args
        .iter()
        .position(|a| a == "--png")
        .and_then(|i| args.get(i + 1).cloned());

    let grid = grid();
    let (lo, hi) = grid.height_range_m();
    let solids = buildings(&grid, HeightMode::Source);
    let offsets: Vec<f64> = solids.iter().map(|s| s.source_offset_m).collect();
    let (median, abs_median, abs_p95) = stats(&offsets);
    println!(
        "GSI DEM5A {} x {} at {SPACING_M} m: ground {:.1}-{:.1} m relative to the centre",
        grid.columns, grid.rows, lo, hi
    );
    println!(
        "PLATEAU buildings on the DEM: {} placed; base minus DEM ground: median {median:+.2} m, |median| {abs_median:.2} m, |p95| {abs_p95:.2} m",
        solids.len()
    );

    let points = street_points(&solids, if smoke { 40.0 } else { 10.0 });
    let survey = sky_survey(&grid, &points);
    let mean = |f: fn(&(usize, usize)) -> usize| {
        survey.iter().map(|s| f(s) as f64).sum::<f64>() / survey.len() as f64
    };
    let share = |f: fn(&(usize, usize)) -> usize| {
        100.0 * survey.iter().filter(|s| f(s) >= 20).count() as f64 / survey.len() as f64
    };
    let differ = survey.iter().filter(|(a, b)| a != b).count();
    println!(
        "Real sky 2026-11-26 03:00 GPST at {} street points: line of sight {:.1} (flat ground) vs {:.1} (DEM); >= 20 in view {:.0} % vs {:.0} %; {differ} points differ",
        points.len(),
        mean(|s| s.0),
        mean(|s| s.1),
        share(|s| s.0),
        share(|s| s.1)
    );
    if let Some(path) = png_path {
        write_png(&path, &grid, &solids, &points, &survey).expect("write PNG");
        println!("Wrote {path}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plateau_sits_on_the_dem_and_the_sky_survey_runs() {
        let grid = grid();
        let solids = buildings(&grid, HeightMode::Source);
        assert!(solids.len() > 150, "{}", solids.len());
        let offsets: Vec<f64> = solids.iter().map(|s| s.source_offset_m).collect();
        let (_, abs_median, abs_p95) = stats(&offsets);
        // Two independent surveys of the same town agree on the ground.
        assert!(abs_median < 0.5 && abs_p95 < 1.5, "{abs_median} {abs_p95}");
        let points = street_points(&solids, 60.0);
        let survey = sky_survey(&grid, &points);
        assert!(
            survey.iter().all(|&(flat, real)| flat > 5 && real > 5),
            "{survey:?}"
        );
    }
}
