//! Example 169: a delivery drone in a real town on a real afternoon.
//!
//! Everything comes from open data for Kita-Sanjo Station, Sanjo City, on
//! 2026-11-20 from 13:40 JST:
//!
//! * the town: PLATEAU 2025 buildings (CC BY 4.0) on the GSI 5 m laser DEM
//!   (出典：国土地理院), as in example 168;
//! * the wind: JMA AMeDAS 三条 (Sanjo, station 54396, 0.9 km away;
//!   出典：気象庁), 6-7 m/s westerly in ten-minute means, carried from the
//!   10 m anemometer to the drone's height with a suburban power law;
//! * the GNSS sky: that day's IGS broadcast ephemerides (CC BY 4.0), ray
//!   traced through terrain and buildings at the drone's antenna.
//!
//! The drone (`rne_robot::MultirotorFlight` with `MultirotorAero`) flies from
//! a depot to three drop points and back. Each leg cruises 15 m above the
//! highest roof or ground under its path, descends to 3 m above the ground
//! at the drop, hovers 10 s, and climbs out. It steers by its GNSS fix
//! horizontally (built-in single-point solution at 2 Hz) and by a
//! rangefinder vertically, so drop accuracy is what the real sky between
//! the real buildings allows. A second run in still air with perfect
//! positioning is the baseline.
//!
//! Run: `cargo run --release -p sanjo_drone_delivery --example 169_sanjo_drone_delivery [-- --smoke]`

use rne_core::SimDuration;
use rne_ecs::{spawn_named, World};
use rne_gnss::{
    gnss_time_from_calendar, parse_rinex3_navigation, AtmosphereConfig, Constellation, FixStatus,
    GnssReceiver, GnssScene, GnssSystem, ReceiverConfig, SurfaceMaterial, TraceConfig,
};
use rne_math::{Seconds, Vec3};
use rne_opendata::{
    decode_gsi_png, parse_amedas_point_json, place_on_terrain, terrain_and_city_mesh, DemMosaic,
    ElevationGrid, GeoSolid, HeightMode, PlacedSolid, TileId, WeatherObservation,
    AMEDAS_ANEMOMETER_HEIGHT_M, WIND_SHEAR_SUBURBAN,
};
use rne_robot::{multirotor_flight, MultirotorAero, MultirotorFlight};
use rne_world::Transform3;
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
/// One real afternoon: November day, broadcast ephemerides and AMeDAS
/// Sanjo observations from 12:00 JST.
#[derive(Clone, Copy, Debug)]
struct Day {
    day: u32,
    brdc: &'static str,
    amedas: &'static str,
}

macro_rules! day {
    ($d:literal, $brdc:literal, $amedas:literal) => {
        Day {
            day: $d,
            brdc: include_str!($brdc),
            amedas: include_str!($amedas),
        }
    };
}

/// 2026-11-20 (the windy afternoon of the main run) to 2026-11-27.
const DAYS: [Day; 8] = [
    day!(
        20,
        "../../assets/gnss/brdc_20261120_0305.rnx",
        "../../assets/weather/amedas_54396_20261120_12.json"
    ),
    day!(
        21,
        "../../assets/gnss/days/brdc_20261121_0405.rnx",
        "../../assets/weather/sanjo_days/amedas_54396_20261121_12.json"
    ),
    day!(
        22,
        "../../assets/gnss/days/brdc_20261122_0405.rnx",
        "../../assets/weather/sanjo_days/amedas_54396_20261122_12.json"
    ),
    day!(
        23,
        "../../assets/gnss/days/brdc_20261123_0405.rnx",
        "../../assets/weather/sanjo_days/amedas_54396_20261123_12.json"
    ),
    day!(
        24,
        "../../assets/gnss/days/brdc_20261124_0405.rnx",
        "../../assets/weather/sanjo_days/amedas_54396_20261124_12.json"
    ),
    day!(
        25,
        "../../assets/gnss/days/brdc_20261125_0405.rnx",
        "../../assets/weather/sanjo_days/amedas_54396_20261125_12.json"
    ),
    day!(
        26,
        "../../assets/gnss/days/brdc_20261126_0405.rnx",
        "../../assets/weather/sanjo_days/amedas_54396_20261126_12.json"
    ),
    day!(
        27,
        "../../assets/gnss/days/brdc_20261127_0405.rnx",
        "../../assets/weather/sanjo_days/amedas_54396_20261127_12.json"
    ),
];
/// The mission starts at 13:40 JST, as the westerly peaks: 100 minutes into
/// the AMeDAS file, which starts at 12:00 JST.
const START_OFFSET_S: f64 = 6_000.0;
const CENTRE_DEG: (f64, f64) = (37.6319, 138.9551);
const GEOID_M: f64 = 38.7;
const STEP_HZ: f64 = 50.0;
const GNSS_HZ: f64 = 2.0;
const CLEARANCE_M: f64 = 15.0;
const DROP_HEIGHT_M: f64 = 3.0;
const DROP_HOVER_S: f64 = 10.0;
/// Waypoint reached: horizontal and vertical tolerance in meters.
const REACHED_M: f64 = 0.8;
/// Depot and drop points (ENU east, north), nudged to the nearest open spot.
const STOPS: [(f64, f64); 4] = [
    (-130.0, -110.0),
    (60.0, -40.0),
    (70.0, 100.0),
    (-60.0, 60.0),
];

/// The town on the ground.
struct Town {
    grid: ElevationGrid,
    buildings: Vec<PlacedSolid>,
    scene: GnssScene,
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

fn town() -> Town {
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
        .expect("bundled CityGML parses")
        .into_iter()
        .map(|b| GeoSolid {
            id: b.id,
            triangles: b.triangles.iter().map(|t| t.vertices).collect(),
        })
        .collect();
    let buildings = place_on_terrain(&grid, &solids, HeightMode::Source);
    let mut scene = GnssScene::open_sky();
    scene.ground = None;
    scene.mesh = Some(Arc::new(terrain_and_city_mesh(
        &grid,
        &buildings,
        8,
        SurfaceMaterial::CONCRETE,
    )));
    Town {
        grid,
        buildings,
        scene,
    }
}

impl Town {
    /// Highest ground or roof at (east, north), with a lateral margin.
    fn surface_up(&self, east: f64, north: f64, margin_m: f64) -> f64 {
        let ground = self.grid.height_at(east, north).unwrap_or(0.0);
        self.buildings
            .iter()
            .filter(|b| b.covers(east, north, margin_m))
            .map(PlacedSolid::top_up_m)
            .fold(ground, f64::max)
    }

    fn ground(&self, east: f64, north: f64) -> f64 {
        self.grid.height_at(east, north).unwrap_or(0.0)
    }

    /// The open point nearest (east, north): no footprint within 3 m.
    fn open_spot(&self, (east, north): (f64, f64)) -> (f64, f64) {
        let mut best = (f64::INFINITY, (east, north));
        for i in -20..=20 {
            for j in -20..=20 {
                let (e, n) = (east + f64::from(i), north + f64::from(j));
                if !self.buildings.iter().any(|b| b.covers(e, n, 3.0)) {
                    let d = f64::from(i).hypot(f64::from(j));
                    if d < best.0 {
                        best = (d, (e, n));
                    }
                }
            }
        }
        best.1
    }

    /// Cruise height for a leg: the highest surface under it plus clearance.
    fn cruise_up(&self, from: (f64, f64), to: (f64, f64)) -> f64 {
        let length = (to.0 - from.0).hypot(to.1 - from.1);
        let steps = (length / 2.0).ceil().max(1.0) as usize;
        (0..=steps)
            .map(|k| {
                let f = k as f64 / steps as f64;
                self.surface_up(
                    from.0 + f * (to.0 - from.0),
                    from.1 + f * (to.1 - from.1),
                    10.0,
                )
            })
            .fold(f64::NEG_INFINITY, f64::max)
            + CLEARANCE_M
    }
}

/// ENU (east, north, up) to RNE world (x east, y up, z south).
fn world(p: Vec3) -> Vec3 {
    Vec3::new(p.x, p.z, -p.y)
}

fn enu(p: Vec3) -> Vec3 {
    Vec3::new(p.x, -p.z, p.y)
}

/// Statistics of one leg.
#[derive(Clone, Copy, Debug, Default)]
struct Leg {
    cruise_agl_m: f64,
    wind_cruise_m_s: f64,
    max_tilt_deg: f64,
    hover_tilt_deg: f64,
    cruise_gnss_error_m: f64,
    drop_gnss_error_m: f64,
    drop_error_m: f64,
    min_clearance_m: f64,
    duration_s: f64,
}

/// Flight conditions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Conditions {
    /// Real wind, real-sky GNSS.
    Real,
    /// Still air, perfect positioning.
    Ideal,
}

struct Flight<'a> {
    town: &'a Town,
    conditions: Conditions,
    weather: Vec<WeatherObservation>,
    sky: Constellation,
    receiver: GnssReceiver,
    world: World,
    drone: rne_ecs::Entity,
    time_s: f64,
    /// GNSS horizontal error (estimate − truth), ENU.
    error_m: Vec3,
    errors: Vec<(f64, f64)>,
    /// Whether clearance is being tracked (cruise legs only).
    cruising: bool,
}

impl<'a> Flight<'a> {
    fn new(town: &'a Town, conditions: Conditions, start: Vec3, day: Day) -> Self {
        let nav = parse_rinex3_navigation(day.brdc).expect("bundled RINEX");
        // 13:40 JST = 04:40 UTC = 04:40:18 GPST.
        let epoch = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, day.day, 4, 40, 18.0);
        let sky = nav.constellation_at(
            epoch,
            &[
                GnssSystem::Gps,
                GnssSystem::Galileo,
                GnssSystem::Qzss,
                GnssSystem::BeiDou,
            ],
        );
        let receiver = GnssReceiver::new(ReceiverConfig {
            epoch,
            update_rate_hz: GNSS_HZ,
            atmosphere: AtmosphereConfig {
                klobuchar: nav.gps_klobuchar.unwrap_or_default(),
                ..AtmosphereConfig::default()
            },
            trace: TraceConfig {
                max_reflections: 1,
                ..TraceConfig::default()
            },
            ..ReceiverConfig::default()
        })
        .expect("receiver");
        let mut world = World::new();
        let drone = spawn_named(&mut world, "delivery_drone");
        world.entity_mut(drone).insert((
            Transform3 {
                translation: world_pos(start),
                ..Transform3::IDENTITY
            },
            MultirotorFlight {
                target_position_m: world_pos(start),
                max_horizontal_speed_m_s: 10.0,
                max_climb_speed_m_s: 3.0,
                // A loaded delivery drone, gentler than the racing default.
                max_acceleration_m_s2: 4.0,
                ..MultirotorFlight::default()
            },
            MultirotorAero::default(),
        ));
        Self {
            town,
            conditions,
            weather: parse_amedas_point_json(day.amedas).expect("bundled AMeDAS"),
            sky,
            receiver,
            world,
            drone,
            time_s: 0.0,
            error_m: Vec3::ZERO,
            errors: Vec::new(),
            cruising: false,
        }
    }

    fn truth(&self) -> Vec3 {
        enu(self
            .world
            .get::<Transform3>(self.drone)
            .unwrap()
            .translation)
    }

    fn wind_at(&self, height_agl_m: f64) -> Vec3 {
        if self.conditions == Conditions::Ideal {
            return Vec3::ZERO;
        }
        // Ten-minute means from 12:00 JST, interpolated.
        let t = self.time_s + START_OFFSET_S;
        let k = (t / 600.0).floor() as usize;
        let f = t / 600.0 - k as f64;
        let at = |i: usize| {
            self.weather[i.min(self.weather.len() - 1)]
                .wind_world_at_height_m_s(
                    height_agl_m,
                    AMEDAS_ANEMOMETER_HEIGHT_M,
                    WIND_SHEAR_SUBURBAN,
                )
                .unwrap_or(Vec3::ZERO)
        };
        at(k) * (1.0 - f) + at(k + 1) * f
    }

    /// One control step toward `goal` (ENU). Returns the believed position.
    fn step(&mut self, goal: Vec3, leg: &mut Leg) -> Vec3 {
        let truth = self.truth();
        let agl = truth.z - self.town.ground(truth.x, truth.y);
        // GNSS fixes (real conditions): the horizontal error of the latest fix.
        if self.conditions == Conditions::Real {
            let fixes = self.receiver.step(
                &self.town.scene,
                &self.sky,
                &self.town.grid.frame,
                truth + Vec3::new(0.0, 0.0, 0.2),
                self.time_s,
            );
            if let Some(fix) = fixes.last() {
                if fix.status != FixStatus::NoFix {
                    let e = fix.position_enu_m - truth;
                    self.error_m = Vec3::new(e.x, e.y, 0.0);
                    self.errors.push((agl, e.x.hypot(e.y)));
                }
            }
        }
        let believed = truth + self.error_m;
        // Steering on the belief moves the truth by the error.
        let target = goal - self.error_m;
        let wind = self.wind_at(agl);
        {
            let mut aero = self.world.get_mut::<MultirotorAero>(self.drone).unwrap();
            aero.wind_m_s = wind;
        }
        self.world
            .get_mut::<MultirotorFlight>(self.drone)
            .unwrap()
            .target_position_m = world_pos(target);
        multirotor_flight(
            &mut self.world,
            SimDuration::from_seconds(Seconds::new(1.0 / STEP_HZ)),
        );
        self.time_s += 1.0 / STEP_HZ;
        let t = self.world.get::<Transform3>(self.drone).unwrap();
        let tilt = (t.rotation * Vec3::Y)
            .y
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        leg.max_tilt_deg = leg.max_tilt_deg.max(tilt);
        let now = enu(t.translation);
        if self.cruising {
            let clearance = now.z - self.town.surface_up(now.x, now.y, 0.0);
            leg.min_clearance_m = leg.min_clearance_m.min(clearance);
            leg.wind_cruise_m_s = leg.wind_cruise_m_s.max(wind.length());
        }
        believed
    }

    /// Flies to `goal` until the belief is within tolerance (or a timeout).
    fn go(&mut self, goal: Vec3, leg: &mut Leg) {
        let deadline = self.time_s + 600.0;
        while self.time_s < deadline {
            let believed = self.step(goal, leg);
            let speed = self
                .world
                .get::<MultirotorFlight>(self.drone)
                .unwrap()
                .velocity_m_s
                .length();
            let d = believed - goal;
            if d.x.hypot(d.y) < REACHED_M && d.z.abs() < REACHED_M && speed < 0.5 {
                return;
            }
        }
    }

    fn hover(&mut self, goal: Vec3, seconds: f64, leg: &mut Leg) {
        let end = self.time_s + seconds;
        let (mut sum, mut count) = (0.0, 0.0);
        while self.time_s < end {
            self.step(goal, leg);
            let t = self.world.get::<Transform3>(self.drone).unwrap();
            sum += (t.rotation * Vec3::Y)
                .y
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees();
            count += 1.0;
        }
        // Mean tilt: the steady lean into the wind, not the corrections.
        leg.hover_tilt_deg = sum / count;
    }

    fn leg(&mut self, from: (f64, f64), to: (f64, f64)) -> Leg {
        let mut leg = Leg {
            min_clearance_m: f64::INFINITY,
            ..Leg::default()
        };
        let start_s = self.time_s;
        let cruise = self.town.cruise_up(from, to);
        leg.cruise_agl_m = cruise - self.town.ground(to.0, to.1);
        let errors_before = self.errors.len();
        self.go(Vec3::new(from.0, from.1, cruise), &mut leg);
        self.cruising = true;
        self.go(Vec3::new(to.0, to.1, cruise), &mut leg);
        self.cruising = false;
        let cruise_errors = self.errors.len();
        let drop = Vec3::new(to.0, to.1, self.town.ground(to.0, to.1) + DROP_HEIGHT_M);
        self.go(drop, &mut leg);
        let low_start = self.errors.len();
        self.hover(drop, DROP_HOVER_S, &mut leg);
        let truth = self.truth();
        leg.drop_error_m = (truth.x - to.0).hypot(truth.y - to.1);
        let mean = |s: &[(f64, f64)]| s.iter().map(|e| e.1).sum::<f64>() / s.len().max(1) as f64;
        leg.cruise_gnss_error_m = mean(&self.errors[errors_before..cruise_errors]);
        leg.drop_gnss_error_m = mean(&self.errors[low_start..]);
        self.go(Vec3::new(to.0, to.1, cruise), &mut leg);
        leg.duration_s = self.time_s - start_s;
        leg
    }
}

fn world_pos(p: Vec3) -> Vec3 {
    world(p)
}

fn mission(town: &Town, conditions: Conditions, legs: usize) -> Vec<Leg> {
    mission_on(town, conditions, legs, DAYS[0])
}

fn mission_on(town: &Town, conditions: Conditions, legs: usize, day: Day) -> Vec<Leg> {
    let stops: Vec<(f64, f64)> = STOPS.iter().map(|&s| town.open_spot(s)).collect();
    let depot = stops[0];
    let start = Vec3::new(depot.0, depot.1, town.ground(depot.0, depot.1) + 0.3);
    let mut flight = Flight::new(town, conditions, start, day);
    let mut route = stops.clone();
    route.push(depot);
    route
        .windows(2)
        .take(legs)
        .map(|w| flight.leg(w[0], w[1]))
        .collect()
}

/// One afternoon's full round (real conditions).
#[derive(Clone, Copy, Debug)]
struct DayResult {
    day: u32,
    station_wind_m_s: f64,
    cruise_wind_m_s: f64,
    hover_tilt_deg: f64,
    mean_drop_error_m: f64,
    max_drop_error_m: f64,
    min_clearance_m: f64,
    duration_s: f64,
}

impl DayResult {
    /// Every parcel within 1.5 m of its spot and no roof approached.
    fn delivered(&self) -> bool {
        self.max_drop_error_m <= 1.5 && self.min_clearance_m > 0.0
    }
}

/// The same round on every bundled afternoon.
fn study(town: &Town) -> Vec<DayResult> {
    DAYS.iter()
        .map(|&day| {
            let legs = mission_on(town, Conditions::Real, 4, day);
            // AMeDAS mean over 13:40-14:00 JST (100-120 minutes into the file).
            let winds: Vec<f64> = parse_amedas_point_json(day.amedas)
                .unwrap_or_default()
                .iter()
                .filter(|o| (10..=12).contains(&(o.time_jst.3 * 6 + o.time_jst.4 / 10 - 72)))
                .filter_map(|o| o.wind_speed_m_s)
                .collect();
            let station = winds.iter().sum::<f64>() / winds.len().max(1) as f64;
            let drops: Vec<f64> = legs.iter().take(3).map(|l| l.drop_error_m).collect();
            DayResult {
                day: day.day,
                station_wind_m_s: station,
                cruise_wind_m_s: legs.iter().map(|l| l.wind_cruise_m_s).fold(0.0, f64::max),
                hover_tilt_deg: legs.iter().take(3).map(|l| l.hover_tilt_deg).sum::<f64>() / 3.0,
                mean_drop_error_m: drops.iter().sum::<f64>() / drops.len() as f64,
                max_drop_error_m: drops.iter().copied().fold(0.0, f64::max),
                min_clearance_m: legs
                    .iter()
                    .map(|l| l.min_clearance_m)
                    .fold(f64::INFINITY, f64::min),
                duration_s: legs.iter().map(|l| l.duration_s).sum(),
            }
        })
        .collect()
}

fn main() {
    let smoke = std::env::args().any(|a| a == "--smoke");
    let legs = if smoke { 1 } else { 4 };
    let town = town();
    let names = [
        "depot -> drop 1",
        "drop 1 -> drop 2",
        "drop 2 -> drop 3",
        "drop 3 -> depot",
    ];
    println!(
        "Kita-Sanjo 2026-11-20 13:40 JST: {} PLATEAU buildings on the GSI DEM; AMeDAS Sanjo wind {:.1}-{:.1} m/s at 10 m",
        town.buildings.len(),
        parse_amedas_point_json(DAYS[0].amedas)
            .unwrap()
            .iter()
            .filter_map(|o| o.wind_speed_m_s)
            .fold(f64::INFINITY, f64::min),
        parse_amedas_point_json(DAYS[0].amedas)
            .unwrap()
            .iter()
            .filter_map(|o| o.wind_speed_m_s)
            .fold(0.0, f64::max)
    );
    for conditions in [Conditions::Ideal, Conditions::Real] {
        println!(
            "\n{}\n{:<17} {:>7} {:>7} {:>10} {:>10} {:>10} {:>9} {:>9} {:>6}",
            match conditions {
                Conditions::Ideal => "Still air, perfect positioning",
                Conditions::Real => "Real wind, real-sky GNSS (SPP) + rangefinder",
            },
            "leg",
            "cruise",
            "wind",
            "hover tilt",
            "GNSS crz",
            "GNSS drop",
            "drop err",
            "min clr",
            "time"
        );
        for (name, leg) in names.iter().zip(mission(&town, conditions, legs)) {
            let gnss = |e: f64| match conditions {
                Conditions::Ideal => "-".to_string(),
                Conditions::Real => format!("{e:.2} m"),
            };
            println!(
                "{name:<17} {:>5.1} m {:>4.1}m/s {:>9.1}° {:>10} {:>10} {:>7.2} m {:>7.1} m {:>5.0}s",
                leg.cruise_agl_m,
                leg.wind_cruise_m_s,
                leg.hover_tilt_deg,
                gnss(leg.cruise_gnss_error_m),
                gnss(leg.drop_gnss_error_m),
                leg.drop_error_m,
                leg.min_clearance_m,
                leg.duration_s
            );
        }
    }
    if smoke {
        return;
    }
    println!(
        "\nThe same round at 13:40 JST on eight real afternoons (real wind and sky each day)\n{:<11} {:>9} {:>9} {:>10} {:>10} {:>9} {:>7} {:>9}",
        "day", "wind 10m", "cruise", "hover tilt", "drop mean", "drop max", "time", "delivered"
    );
    let results = study(&town);
    for r in &results {
        println!(
            "2026-11-{:02} {:>5.1} m/s {:>5.1} m/s {:>9.1}° {:>8.2} m {:>7.2} m {:>6.0}s {:>9}",
            r.day,
            r.station_wind_m_s,
            r.cruise_wind_m_s,
            r.hover_tilt_deg,
            r.mean_drop_error_m,
            r.max_drop_error_m,
            r.duration_s,
            if r.delivered() { "yes" } else { "no" }
        );
    }
    let ok = results.iter().filter(|r| r.delivered()).count();
    let times: Vec<f64> = results.iter().map(|r| r.duration_s).collect();
    println!(
        "{ok} of {} afternoons delivered within 1.5 m; round time {:.0}-{:.0} s",
        results.len(),
        times.iter().copied().fold(f64::INFINITY, f64::min),
        times.iter().copied().fold(0.0, f64::max)
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deliveries_clear_the_town_and_land_where_gnss_allows() {
        let town = town();
        let ideal = mission(&town, Conditions::Ideal, 1);
        let real = mission(&town, Conditions::Real, 1);
        for leg in ideal.iter().chain(&real) {
            // Cruise never comes below a roof or the ground.
            assert!(leg.min_clearance_m > 0.0, "{leg:?}");
        }
        assert!(ideal[0].drop_error_m < 0.5, "{ideal:?}");
        // Holding against the wind at the drop takes tilt; still air none.
        assert!(ideal[0].hover_tilt_deg < 0.5, "{ideal:?}");
        assert!(real[0].hover_tilt_deg > 3.0, "{real:?}");
        // Real-sky single-point GNSS: metre-level drops, not tens of metres.
        assert!(real[0].drop_error_m < 3.0, "{real:?}");
        assert!(real[0].wind_cruise_m_s > 5.0, "{real:?}");
    }
}
