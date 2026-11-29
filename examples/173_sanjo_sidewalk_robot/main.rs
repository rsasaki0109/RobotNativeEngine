//! Example 173: a sidewalk robot on real roads, localizing with GNSS and LiDAR.
//!
//! At Kita-Sanjo Station, from open data only: the PLATEAU buildings on the
//! GSI laser DEM (example 168), OpenStreetMap's roads (example 172) and the
//! real IGS sky of 2026-11-20 13:40 JST (example 169). A delivery robot
//! follows the OSM foot route between example 169's depot and drop points
//! at 1.2 m/s. It senses:
//!
//! * wheel odometry with a 1 % scale error and a 0.06 °/s gyro bias;
//! * single-point GNSS at 2 Hz, its antenna 1 m up, ray traced through the
//!   terrain and the buildings under the real sky;
//! * a 360-beam planar LiDAR 0.5 m up (30 m or 60 m range), ray cast
//!   against the same buildings, matched against an occupancy map
//!   rasterized from the PLATEAU solids.
//!
//! `rne_slam::HybridLocalizer` steers the robot, either led by GNSS (its
//! default: GNSS outdoors, LiDAR Monte Carlo localization where GNSS
//! degrades) or led by LiDAR (GNSS only for RTK-grade fixes, which
//! single-point positioning never gives); a GNSS + odometry EKF and dead
//! reckoning run alongside for comparison.
//!
//! Run: `cargo run --release -p sanjo_sidewalk_robot --example 173_sanjo_sidewalk_robot [-- --smoke]`

use rne_core::DeterministicRng;
use rne_gnss::{
    gnss_time_from_calendar, parse_rinex3_navigation, AtmosphereConfig, Constellation, FixStatus,
    GnssReceiver, GnssScene, GnssSystem, MeshTriangle, ReceiverConfig, SurfaceMaterial,
    TraceConfig, TriangleMesh,
};
use rne_math::Vec3;
use rne_nav::{
    pure_pursuit_follow, EkfFusion, FrameId, GridCoord, LaserScan2d, OccupancyGrid, Path2d, Pose2d,
    PurePursuitConfig, VelocityCommand2d,
};
use rne_opendata::{
    building_solids, decode_gsi_png, parse_osm_xml, place_on_terrain, terrain_and_city_mesh,
    DemMosaic, ElevationGrid, GeoSolid, HeightMode, RoadGraph, TileId, Travel,
};
use rne_slam::{AbsolutePositionFix, AmclConfig, FixKind, HybridLocalizer, HybridLocalizerConfig};
use std::f64::consts::TAU;
use std::sync::Arc;

const OSM: &str = include_str!("../../assets/osm/kita_sanjo.osm");
const BUILDINGS: &str =
    include_str!("../46_plateau_drone_gif/assets/sanjo_2025/56383756_bldg_6697.gml");
const BRDC: &str = include_str!("../../assets/gnss/brdc_20261120_0305.rnx");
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
const CENTRE_DEG: (f64, f64) = (37.6319, 138.9551);
const GEOID_M: f64 = 38.7;
const STOPS: [(f64, f64); 4] = [
    (-130.0, -110.0),
    (60.0, -40.0),
    (70.0, 100.0),
    (-60.0, 60.0),
];
const DT_S: f64 = 0.1;
const SPEED_M_S: f64 = 1.2;
const GNSS_EVERY: usize = 5;
const LIDAR_EVERY: usize = 2;
const LIDAR_BEAMS: usize = 360;
/// Range of the map margin: the longest LiDAR used.
const LIDAR_RANGE_M: f64 = 60.0;
const LIDAR_HEIGHT_M: f64 = 0.5;
const ANTENNA_HEIGHT_M: f64 = 1.0;
const MAP_RESOLUTION_M: f64 = 0.25;

/// The town, its roads and the localizer's map.
struct World {
    grid: ElevationGrid,
    scene: GnssScene,
    /// Buildings only: what the planar LiDAR sees on these flat streets
    /// (the coarse terrain mesh is for GNSS).
    lidar_mesh: Arc<TriangleMesh>,
    map: OccupancyGrid,
    route: Vec<Vec<Vec3>>,
    /// PLATEAU buildings and OSM buildings added outside PLATEAU's tile.
    building_counts: (usize, usize),
}

fn mosaic(z: u8, tiles: &[(u32, u32, &[u8])]) -> DemMosaic {
    let mut mosaic = DemMosaic::new();
    for &(x, y, bytes) in tiles {
        mosaic
            .insert(decode_gsi_png(TileId { z, x, y }, bytes).expect("bundled tile"))
            .expect("one zoom");
    }
    mosaic
}

fn world() -> World {
    let (fine, coarse) = (mosaic(15, &TILES), mosaic(14, &COARSE_TILES));
    let grid = ElevationGrid::sample_layered(
        &[&fine, &coarse],
        CENTRE_DEG.0,
        CENTRE_DEG.1,
        700.0,
        700.0,
        4.0,
        GEOID_M,
    )
    .expect("grid inside the tiles");
    let solids: Vec<GeoSolid> = rne_plateau::parse_building_triangles(BUILDINGS)
        .expect("bundled CityGML")
        .into_iter()
        .map(|b| GeoSolid {
            id: b.id,
            triangles: b.triangles.iter().map(|t| t.vertices).collect(),
        })
        .collect();
    let mut buildings = place_on_terrain(&grid, &solids, HeightMode::Source);
    // PLATEAU's tile covers only the station area; outside it, OSM's
    // footprints (extruded from the DEM) stand in.
    let osm = parse_osm_xml(OSM).expect("bundled OSM");
    let plateau_count = buildings.len();
    let osm_buildings: Vec<_> = place_on_terrain(
        &grid,
        &building_solids(&osm, &grid, 6.0),
        HeightMode::Source,
    )
    .into_iter()
    .filter(|o| {
        let (e, n) = (
            0.5 * (o.footprint_min_m.x + o.footprint_max_m.x),
            0.5 * (o.footprint_min_m.y + o.footprint_max_m.y),
        );
        !buildings[..plateau_count]
            .iter()
            .any(|p| p.covers(e, n, 2.0))
    })
    .collect();
    let osm_count = osm_buildings.len();
    buildings.extend(osm_buildings);
    let mut scene = GnssScene::open_sky();
    scene.ground = None;
    scene.mesh = Some(Arc::new(terrain_and_city_mesh(
        &grid,
        &buildings,
        8,
        SurfaceMaterial::CONCRETE,
    )));
    let lidar_mesh = Arc::new(TriangleMesh::new(
        buildings
            .iter()
            .enumerate()
            .flat_map(|(i, b)| {
                b.triangles_m.iter().filter_map(move |t| {
                    MeshTriangle::new(*t, SurfaceMaterial::CONCRETE, i as u32 + 1)
                })
            })
            .collect(),
    ));

    // Route: OSM foot paths between the stops.
    let roads = RoadGraph::from_osm(&osm, &grid, Travel::Foot);
    let mut stops = STOPS.to_vec();
    stops.push(STOPS[0]);
    let route: Vec<Vec<Vec3>> = stops
        .windows(2)
        .map(|w| {
            let a = roads.nearest_node(w[0].0, w[0].1).expect("roads");
            let b = roads.nearest_node(w[1].0, w[1].1).expect("roads");
            roads.shortest_path(a, b).expect("connected").0
        })
        .collect();

    // The map: cells whose centre, at LiDAR height, is inside a building.
    let (lo, hi) = route.iter().flatten().fold(
        (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY)),
        |(lo, hi), p| (lo.min(*p), hi.max(*p)),
    );
    let margin = LIDAR_RANGE_M + 5.0;
    let (x0, y0) = (lo.x - margin, lo.y - margin);
    let width = ((hi.x - lo.x + 2.0 * margin) / MAP_RESOLUTION_M) as usize;
    let height = ((hi.y - lo.y + 2.0 * margin) / MAP_RESOLUTION_M) as usize;
    let mut map =
        OccupancyGrid::new(width, height, MAP_RESOLUTION_M, Pose2d::new(x0, y0, 0.0)).expect("map");
    for y in 0..height {
        for x in 0..width {
            let coord = GridCoord {
                x: x as isize,
                y: y as isize,
            };
            let c = map.grid_to_world(coord);
            let ground = grid.height_at(c.x, c.y).unwrap_or(0.0);
            if lidar_mesh.contains(Vec3::new(c.x, c.y, ground + LIDAR_HEIGHT_M)) {
                map.mark_occupied(coord);
            } else {
                map.mark_free(coord);
            }
        }
    }
    World {
        grid,
        scene,
        lidar_mesh,
        map,
        route,
        building_counts: (plateau_count, osm_count),
    }
}

fn gaussian(rng: &mut DeterministicRng) -> f64 {
    let u1 = rng.uniform_f64(1.0e-12, 1.0);
    let u2 = rng.uniform_f64(0.0, 1.0);
    (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
}

fn integrate(pose: Pose2d, v: f64, w: f64, dt: f64) -> Pose2d {
    let yaw = pose.yaw_rad + 0.5 * w * dt;
    Pose2d::new(
        pose.x_m + v * dt * yaw.cos(),
        pose.y_m + v * dt * yaw.sin(),
        rne_nav::wrap_angle(pose.yaw_rad + w * dt),
    )
}

fn lidar_scan(
    world: &World,
    pose: Pose2d,
    range_m: f64,
    t: f64,
    rng: &mut DeterministicRng,
) -> LaserScan2d {
    let ground = world.grid.height_at(pose.x_m, pose.y_m).unwrap_or(0.0);
    let origin = Vec3::new(pose.x_m, pose.y_m, ground + LIDAR_HEIGHT_M);
    let ranges_m = (0..LIDAR_BEAMS)
        .map(|beam| {
            let angle = pose.yaw_rad + TAU * beam as f64 / LIDAR_BEAMS as f64;
            let noise = 0.02 * gaussian(rng);
            match world.scene.raycast(
                origin,
                Vec3::new(angle.cos(), angle.sin(), 0.0),
                LIDAR_RANGE_M,
            ) {
                Some(hit) => hit.distance_m + noise,
                None => f64::INFINITY,
            }
        })
        .collect();
    LaserScan2d {
        time_s: t,
        frame: FrameId::new("laser"),
        angle_min_rad: 0.0,
        angle_increment_rad: TAU / LIDAR_BEAMS as f64,
        range_min_m: 0.05,
        range_max_m: range_m,
        ranges_m,
    }
}

fn sky() -> (Constellation, ReceiverConfig) {
    let nav = parse_rinex3_navigation(BRDC).expect("bundled RINEX");
    let epoch = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 20, 4, 40, 18.0);
    let constellation = nav.constellation_at(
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
        update_rate_hz: 1.0 / (GNSS_EVERY as f64 * DT_S),
        atmosphere: AtmosphereConfig {
            klobuchar: nav.gps_klobuchar.unwrap_or_default(),
            ..AtmosphereConfig::default()
        },
        trace: TraceConfig {
            max_reflections: 1,
            max_interaction_distance_m: 60.0,
            ..TraceConfig::default()
        },
        ..ReceiverConfig::default()
    };
    (constellation, config)
}

/// Errors of one localizer over the run.
#[derive(Clone, Debug, Default)]
struct Track {
    errors: Vec<f64>,
}

impl Track {
    fn push(&mut self, estimate: Pose2d, truth: Pose2d) {
        self.errors
            .push((estimate.x_m - truth.x_m).hypot(estimate.y_m - truth.y_m));
    }

    fn rmse(&self) -> f64 {
        (self.errors.iter().map(|e| e * e).sum::<f64>() / self.errors.len().max(1) as f64).sqrt()
    }

    fn percentile(&self, p: f64) -> f64 {
        let mut v = self.errors.clone();
        v.sort_by(f64::total_cmp);
        v.get(((v.len().max(1) - 1) as f64 * p).round() as usize)
            .copied()
            .unwrap_or(f64::NAN)
    }
}

/// The run's outcome.
#[derive(Clone, Debug, Default)]
struct Report {
    distance_m: f64,
    duration_s: f64,
    hybrid: Track,
    gnss_ekf: Track,
    dead_reckoning: Track,
    stop_errors_m: Vec<f64>,
    fixes: usize,
    lidar_share: f64,
    clearance_m: f64,
    /// Seconds the robot's true position was inside a building outline.
    inside_s: f64,
}

/// Who leads the hybrid localizer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Lead {
    /// The default: GNSS outdoors, LiDAR where GNSS degrades.
    Gnss,
    /// LiDAR wherever the map covers; GNSS only for RTK-grade fixes, which
    /// single-point positioning never gives.
    Lidar,
}

fn run(world: &World, legs: usize, lead: Lead, lidar_range_m: f64) -> Report {
    let (constellation, receiver_config) = sky();
    let mut receiver = GnssReceiver::new(receiver_config).expect("receiver");
    let first = world.route[0][0];
    let second = world.route[0][1];
    let start = Pose2d::new(
        first.x,
        first.y,
        (second.y - first.y).atan2(second.x - first.x),
    );
    let localizer = HybridLocalizerConfig {
        amcl: AmclConfig {
            particle_count: 600,
            ..AmclConfig::default()
        },
        // Example 152's settings for PLATEAU streets: scan matches fused
        // with their degeneracy-aware covariance (featureless corridors
        // pin only across the street), a run of agreeing GNSS fixes
        // re-anchors a drifting estimate, and the wheels and gyro are
        // calibrated wherever something else holds the robot.
        lidar_anisotropic: true,
        lidar_gate_chi_square: 16.0,
        gnss_reanchor_fixes: 15,
        gnss_reanchor_min_departure_ratio: 0.5,
        odometry_scale_calibration: true,
        gyro_bias_calibration: true,
        ..HybridLocalizerConfig::default()
    };
    let localizer = match lead {
        Lead::Gnss => localizer,
        // Single-point fixes (metres of sigma) never meet a 0.5 m bar: GNSS
        // hands over at once and LiDAR leads wherever the map covers.
        Lead::Lidar => HybridLocalizerConfig {
            enter_gnss_min_kind: FixKind::Float,
            max_horizontal_std_m: 0.5,
            ..localizer
        },
    };
    let mut hybrid = HybridLocalizer::new(world.map.clone(), start, localizer).expect("localizer");
    let mut ekf =
        EkfFusion::with_initial_state(localizer.ekf, start, VelocityCommand2d::ZERO).expect("ekf");
    let mut rng = DeterministicRng::new(0x173);
    let (mut truth, mut odom) = (start, start);
    let mut report = Report {
        clearance_m: f64::INFINITY,
        ..Report::default()
    };
    let follow = PurePursuitConfig {
        lookahead_m: 2.0,
        max_linear_m_s: SPEED_M_S,
        max_angular_rad_s: 1.0,
        goal_tolerance_m: 0.5,
        slow_radius_m: 0.0,
    };
    let mut lidar_ticks = 0usize;
    let mut tick = 0usize;
    for leg in world.route.iter().take(legs) {
        for segment in leg.windows(2) {
            let last = std::ptr::eq(segment.last().unwrap(), leg.last().unwrap());
            let path = Path2d::from_points(&[segment[0], segment[1]]);
            let config = PurePursuitConfig {
                slow_radius_m: if last { 1.5 } else { 0.0 },
                goal_tolerance_m: if last { 0.3 } else { follow.goal_tolerance_m },
                ..follow
            };
            let deadline = tick + 3_000;
            while tick < deadline {
                let estimate = hybrid.pose();
                let result = pure_pursuit_follow(&path, estimate, &config).expect("follow");
                if result.reached {
                    break;
                }
                let heading = (segment[1].y - estimate.y_m).atan2(segment[1].x - estimate.x_m);
                let error = rne_nav::wrap_angle(heading - estimate.yaw_rad);
                let command = if error.abs() > 0.9 {
                    VelocityCommand2d::new(0.0, config.max_angular_rad_s * error.signum())
                } else {
                    result.command
                };
                let t = tick as f64 * DT_S;
                let before = truth;
                truth = integrate(truth, command.linear_m_s, command.angular_rad_s, DT_S);
                report.distance_m += (truth.x_m - before.x_m).hypot(truth.y_m - before.y_m);
                let odom_v = command.linear_m_s * 1.01 + 0.01 * gaussian(&mut rng);
                let odom_w = command.angular_rad_s + 0.001 + 0.005 * gaussian(&mut rng);
                odom = integrate(odom, odom_v, odom_w, DT_S);
                hybrid.predict(DT_S, odom_v, odom_w).expect("predict");
                ekf.predict(DT_S).expect("predict");
                ekf.update_odometry(
                    odom_v,
                    odom_w,
                    localizer.odometry_linear_variance,
                    localizer.odometry_angular_variance,
                )
                .expect("odometry");

                if tick.is_multiple_of(GNSS_EVERY) {
                    let ground = world.grid.height_at(truth.x_m, truth.y_m).unwrap_or(0.0);
                    let antenna = Vec3::new(truth.x_m, truth.y_m, ground + ANTENNA_HEIGHT_M);
                    for fix in
                        receiver.step(&world.scene, &constellation, &world.grid.frame, antenna, t)
                    {
                        let position =
                            (fix.status != FixStatus::NoFix).then_some(AbsolutePositionFix {
                                time_s: fix.measurement_time_s,
                                x_m: fix.position_enu_m.x,
                                y_m: fix.position_enu_m.y,
                                horizontal_std_m: fix.horizontal_std_m,
                                satellites_used: fix.satellites_used,
                                hdop: fix.dop.hdop,
                                consistent: fix.consistent,
                                satellites_excluded: fix.excluded.len(),
                                kind: FixKind::Single,
                            });
                        hybrid.update_gnss(position.as_ref(), t).expect("gnss");
                        if let Some(p) = position {
                            report.fixes += 1;
                            let variance = (p.horizontal_std_m * p.horizontal_std_m)
                                .max(localizer.min_gnss_variance_m2);
                            ekf.update_position(p.x_m, p.y_m, variance)
                                .expect("gnss ekf");
                        }
                    }
                }
                if tick.is_multiple_of(LIDAR_EVERY) {
                    let scan = lidar_scan(world, truth, lidar_range_m, t, &mut rng);
                    report.clearance_m = report
                        .clearance_m
                        .min(scan.ranges_m.iter().copied().fold(f64::INFINITY, f64::min));
                    hybrid
                        .update_lidar(&scan, odom, Pose2d::IDENTITY, t)
                        .expect("lidar");
                    lidar_ticks +=
                        usize::from(hybrid.source() == rne_slam::LocalizationSource::Lidar);
                }
                let ground = world.grid.height_at(truth.x_m, truth.y_m).unwrap_or(0.0);
                if world.lidar_mesh.contains(Vec3::new(
                    truth.x_m,
                    truth.y_m,
                    ground + LIDAR_HEIGHT_M,
                )) {
                    report.inside_s += DT_S;
                }
                report.hybrid.push(hybrid.pose(), truth);
                report.gnss_ekf.push(ekf.pose(), truth);
                report.dead_reckoning.push(odom, truth);
                tick += 1;
            }
        }
        let goal = *leg.last().unwrap();
        report
            .stop_errors_m
            .push((truth.x_m - goal.x).hypot(truth.y_m - goal.y));
    }
    report.duration_s = tick as f64 * DT_S;
    report.lidar_share = lidar_ticks as f64 / (tick / LIDAR_EVERY).max(1) as f64;
    report
}

fn main() {
    let smoke = std::env::args().any(|a| a == "--smoke");
    let world = world();
    let occupied = world.map.log_odds().iter().filter(|&&v| v > 0).count();
    println!(
        "Kita-Sanjo: {} OSM legs, {:.0} m of road; map {} x {} cells at {MAP_RESOLUTION_M} m ({occupied} occupied)",
        world.route.len(),
        world.route.iter().map(|l| l.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>()).sum::<f64>(),
        world.map.width(),
        world.map.height()
    );
    let inside = world
        .route
        .iter()
        .flat_map(|leg| leg.windows(2))
        .flat_map(|w| (0..10).map(move |k| w[0] + (w[1] - w[0]) * (f64::from(k) / 10.0)))
        .filter(|p| {
            let ground = world.grid.height_at(p.x, p.y).unwrap_or(0.0);
            world
                .lidar_mesh
                .contains(Vec3::new(p.x, p.y, ground + LIDAR_HEIGHT_M))
        })
        .count();
    println!(
        "Buildings: {} PLATEAU + {} OSM outside PLATEAU's tile; OSM route samples inside a building: {inside}",
        world.building_counts.0, world.building_counts.1
    );
    let legs = if smoke { 1 } else { 4 };
    for (lead, range) in [(Lead::Gnss, 30.0), (Lead::Lidar, 30.0), (Lead::Lidar, 60.0)] {
        let report = run(&world, legs, lead, range);
        println!(
            "\n{}, {range:.0} m LiDAR: walked {:.0} m in {:.0} s; {} GNSS fixes; LiDAR in charge {:.0} % of scans; {:.1} s inside a building outline",
            match lead {
                Lead::Gnss => "Hybrid led by GNSS (single point)",
                Lead::Lidar => "Hybrid led by LiDAR (GNSS only if RTK-grade)",
            },
            report.distance_m,
            report.duration_s,
            report.fixes,
            100.0 * report.lidar_share,
            report.inside_s
        );
        println!(
            "{:<26} {:>8} {:>8} {:>8}",
            "localizer", "RMSE", "p95", "max"
        );
        for (name, track) in [
            ("hybrid (steers the robot)", &report.hybrid),
            ("GNSS + odometry EKF", &report.gnss_ekf),
            ("dead reckoning", &report.dead_reckoning),
        ] {
            println!(
                "{name:<26} {:>6.2} m {:>6.2} m {:>6.2} m",
                track.rmse(),
                track.percentile(0.95),
                track.percentile(1.0)
            );
        }
        let stops: Vec<String> = report
            .stop_errors_m
            .iter()
            .map(|e| format!("{e:.2} m"))
            .collect();
        println!("stop errors: {}", stops.join(", "));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lidar_on_the_plateau_map_beats_single_point_gnss() {
        let world = world();
        let gnss = run(&world, 1, Lead::Gnss, 30.0);
        let lidar = run(&world, 1, Lead::Lidar, 60.0);
        assert!(lidar.distance_m > 150.0, "{lidar:?}");
        // A 60 m LiDAR on the PLATEAU map beats single-point GNSS among
        // the buildings, and both beat the wheels.
        assert!(
            lidar.hybrid.rmse() < gnss.hybrid.rmse(),
            "{} {}",
            lidar.hybrid.rmse(),
            gnss.hybrid.rmse()
        );
        assert!(lidar.hybrid.rmse() < 1.0, "{}", lidar.hybrid.rmse());
        assert!(gnss.hybrid.rmse() < 3.0, "{}", gnss.hybrid.rmse());
        assert!(lidar.dead_reckoning.rmse() > lidar.hybrid.rmse());
        assert!(lidar.stop_errors_m[0] < 1.0, "{:?}", lidar.stop_errors_m);
    }
}
