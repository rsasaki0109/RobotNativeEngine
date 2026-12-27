//! Ray-traced GNSS in real Tokyo streets: PLATEAU LOD2 buildings around
//! Shibuya and Shinjuku stations.
//!
//! Fetch the CityGML tiles once (about 80 MB, read straight out of the
//! official archive):
//!
//! ```bash
//! python3 scripts/fetch_plateau_tokyo.py
//! cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation
//! ```

// Shared with example 151, which uses all of it.
mod aliasing;
mod avoid;
mod crowd;
mod explain;
#[cfg(feature = "capture")]
mod facades;
mod flags;
#[allow(dead_code)]
#[path = "../151_gnss_lidar_navigation/gnss.rs"]
mod gnss;
mod lidar3d;
mod nav;
mod passes;
mod plateau;
#[cfg(feature = "capture")]
mod props;
#[cfg(feature = "capture")]
mod relief;
mod remap;
#[cfg(feature = "capture")]
mod render;
mod roads;
#[cfg(feature = "capture")]
mod rooftops;
mod shadow;
mod standing;
#[cfg(feature = "capture")]
mod streets;
mod suburb;
mod survey;
mod traffic;
mod urbannav;
mod urbannav_lidar;
mod urbannav_revisits;
mod urbannav_rtk;
mod ways;

#[cfg(feature = "capture")]
fn render_area(
    dir: &Path,
    city: &PlateauCity,
    route: &[(f64, f64)],
    base: Vec3,
    run: &RunReport,
) -> Result<(), String> {
    render::render(dir, city, route, base, run).map_err(|e| e.to_string())
}

#[cfg(feature = "capture")]
fn preview_area(dir: &Path, city: &PlateauCity, route: &[(f64, f64)]) -> Result<(), String> {
    render::preview(dir, city, route).map_err(|e| e.to_string())
}

#[cfg(not(feature = "capture"))]
fn preview_area(_dir: &Path, _city: &PlateauCity, _route: &[(f64, f64)]) -> Result<(), String> {
    Err("--render-preview needs `--features capture`".into())
}

#[cfg(not(feature = "capture"))]
fn render_area(
    _dir: &Path,
    _city: &PlateauCity,
    _route: &[(f64, f64)],
    _base: Vec3,
    _run: &RunReport,
) -> Result<(), String> {
    Err("--render needs `--features capture`".into())
}

use crowd::{Air, Weather};
use nav::{RunOptions, RunReport};
use plateau::PlateauCity;
use rne_gnss::Constellation;
use rne_math::Vec3;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// A station area: the PLATEAU tile and the ENU origin.
struct Area {
    name: &'static str,
    slug: &'static str,
    tiles: &'static [&'static str],
    center: (f64, f64),
    ground_tp_m: f64,
    /// Walking route waypoints in ENU meters; the route between them is
    /// planned over the streets.
    waypoints: &'static [(f64, f64)],
    /// RTK reference station: a pole in a nearby park (latitude, longitude
    /// degrees), beyond the loaded buildings so its sky is open.
    base: (f64, f64),
    /// Run only when named with `--area` (the open areas that show what
    /// GNSS adds), not by default.
    by_name_only: bool,
    /// Without tiles: the synthetic suburb's road length, its open middle
    /// and the tunnel in it ([`suburb::build`]), meters.
    synthetic: (f64, f64, f64),
    /// The OpenStreetMap extract of hedges, fences and trees the area adds
    /// (the `--bbox` of `scripts/fetch_open_geodata.py osm`), if it has one.
    osm_bbox: Option<&'static str>,
}

const AREAS: [Area; 6] = [
    Area {
        name: "Shibuya",
        slug: "shibuya",
        tiles: &["53393585", "53393586", "53393595", "53393596"],
        center: (35.6590, 139.7010),
        ground_tp_m: 15.0,
        // The scramble crossing, west up the Dogenzaka side, north up Koen-dori,
        // and back to the crossing.
        waypoints: &[(-40.0, 47.0), (-180.0, 70.0), (25.0, 250.0), (-40.0, 47.0)],
        // Yoyogi Park, about 1.3 km north-west.
        base: (35.6690, 139.6950),
        by_name_only: false,
        synthetic: (0.0, 0.0, 0.0),
        osm_bbox: Some("139.6983,35.6589,139.7019,35.6618"),
    },
    Area {
        name: "Shinjuku",
        slug: "shinjuku",
        tiles: &["53394525", "53394526", "53394535", "53394536"],
        // The west exit and the Nishi-Shinjuku skyscrapers.
        center: (35.6905, 139.6955),
        ground_tp_m: 38.0,
        // From the west exit side west among the towers, north, and back.
        waypoints: &[
            (140.0, -140.0),
            (-100.0, 33.0),
            (33.0, 180.0),
            (140.0, -140.0),
        ],
        // Shinjuku Gyoen, about 1.4 km east-south-east.
        base: (35.6850, 139.7090),
        by_name_only: false,
        synthetic: (0.0, 0.0, 0.0),
        osm_bbox: Some("139.6937,35.6887,139.6977,35.6927"),
    },
    Area {
        name: "Shinjuku Central Park",
        slug: "park",
        tiles: &["53394524", "53394525", "53394534", "53394535"],
        // The park west of the Nishi-Shinjuku towers: open sky, and nothing
        // a LiDAR map of buildings has within reach in the middle of it.
        center: (35.6895, 139.6905),
        ground_tp_m: 40.0,
        // From the towers west into the park, its length north to south, and
        // back.
        waypoints: &[
            (100.0, -60.0),
            (-60.0, -10.0),
            (-70.0, 200.0),
            (-60.0, -200.0),
            (100.0, -60.0),
        ],
        // Shinjuku Gyoen, about 1.8 km east-south-east.
        base: (35.6850, 139.7090),
        by_name_only: true,
        synthetic: (0.0, 0.0, 0.0),
        osm_bbox: Some("139.6888,35.6870,139.6925,35.6920"),
    },
    Area {
        name: "Suburb",
        slug: "suburb",
        // No tiles: [`suburb::build`], a straight road with houses at
        // both ends and fields in the middle.
        tiles: &[],
        center: (35.7000, 139.4500),
        ground_tp_m: 0.0,
        waypoints: &[(-560.0, 0.0), (560.0, 0.0)],
        // A field about 1 km south.
        base: (35.6910, 139.4500),
        by_name_only: true,
        synthetic: (SUBURB_LENGTH_M, SUBURB_OPEN_M, 0.0),
        osm_bbox: None,
    },
    Area {
        name: "Tunnel",
        slug: "tunnel",
        // No tiles: the suburb with a tunnel through a ridge in the middle
        // of its fields ([`suburb::build`]).
        tiles: &[],
        center: (35.7000, 139.4500),
        ground_tp_m: 0.0,
        waypoints: &[(-560.0, 0.0), (560.0, 0.0)],
        base: (35.6910, 139.4500),
        by_name_only: true,
        synthetic: (SUBURB_LENGTH_M, SUBURB_OPEN_M, TUNNEL_M),
        osm_bbox: None,
    },
    Area {
        name: "Long tunnel",
        slug: "longtunnel",
        // No tiles: a 2.4 km road, a kilometre of tunnel in the middle of
        // 1.7 km of fields, the towns at both ends ([`suburb::build`]).
        tiles: &[],
        center: (35.7000, 139.4500),
        ground_tp_m: 0.0,
        waypoints: &[(-1160.0, 0.0), (1160.0, 0.0)],
        base: (35.6910, 139.4500),
        by_name_only: true,
        synthetic: (2400.0, 1700.0, 1000.0),
        osm_bbox: None,
    },
];

/// The synthetic suburb's road length and its open middle, meters.
const SUBURB_LENGTH_M: f64 = 1200.0;
const SUBURB_OPEN_M: f64 = 500.0;
/// The tunnel area's tunnel, in the middle of the open stretch, meters.
const TUNNEL_M: f64 = 300.0;

/// Radius of buildings loaded around each station, meters.
const LOAD_RADIUS_M: f64 = 450.0;
/// Radius of the street survey, meters.
const SURVEY_RADIUS_M: f64 = 300.0;
const SURVEY_STEP_M: f64 = 3.0;
const ANTENNA_HEIGHT_M: f64 = 1.5;
const ELEVATION_MASK_DEG: f64 = 10.0;

/// How far the robot's prior map has each OpenStreetMap object from where
/// it stands, 1-sigma per axis, m: `--osm-survey-error <m>`, else 0 (the
/// map is the robot's own survey). About 1 m (1.25 m on average) is a map
/// taken from OpenStreetMap itself: objects traced from aerial imagery.
fn osm_survey_error_m() -> f64 {
    flags::args()
        .skip_while(|a| a != "--osm-survey-error")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .filter(|v: &f64| *v >= 0.0)
        .unwrap_or(0.0)
}

/// Adds the area's OpenStreetMap hedges, fences, walls and trees along the
/// route, if it has an extract (Shibuya and Nishi-Shinjuku), unless
/// `--no-osm-scenery`.
fn add_osm_scenery(
    area: &Area,
    city: &mut PlateauCity,
    route: &[(f64, f64)],
) -> Result<(), String> {
    let Some(bbox) = area.osm_bbox else {
        return Ok(());
    };
    if flags::args().any(|a| a == "--no-osm-scenery") {
        return Ok(());
    }
    let path = PathBuf::from(format!(
        "target/opendata/osm/bbox_{}.osm",
        bbox.replace(',', "_")
    ));
    let text = std::fs::read_to_string(&path).map_err(|e| {
        format!(
            "{}: {e}: run `python3 scripts/fetch_open_geodata.py osm --bbox {bbox}` first",
            path.display()
        )
    })?;
    let osm = rne_opendata::parse_osm_xml(&text).map_err(|e| e.to_string())?;
    let sigma = osm_survey_error_m();
    let added = city.add_osm_scenery(&osm, route, sigma);
    println!(
        "  OpenStreetMap: {:.0} m of hedges, {:.0} m of fences and walls, {} trees within {:.0} m of the route",
        added.hedges_m,
        added.fences_m,
        added.trees,
        plateau::OSM_REACH_M
    );
    if sigma > 0.0 {
        println!("  the prior map has them {sigma} m off (1-sigma per axis, per way and tree)");
    }
    if flags::args().any(|a| a == "--osm-real-world") {
        let (moves, in_the_way) = survey::osm_moves(city, route)?;
        let rms = (moves.values().map(|(x, y)| x * x + y * y).sum::<f64>()
            / moves.len().max(1) as f64)
            .sqrt();
        *city = city.with_osm_relocated(&moves);
        println!(
            "  the world has {} of {} OSM objects where Tokyo's point cloud puts them ({rms:.2} m RMS from OSM; {in_the_way} left where OSM has them, as there they would stand in the route's way); the prior map keeps OSM's",
            moves.len(),
            city.osm_pieces.len()
        );
    }
    let map_sigma = nav::osm_map_sigma_m();
    if map_sigma > 0.0 {
        println!("  the localizers take them as {map_sigma} m uncertain (1-sigma)");
    }
    Ok(())
}

/// The area's PLATEAU buildings, or the synthetic suburb for an area
/// without tiles.
fn load_city(area: &Area, data: &Path) -> Result<PlateauCity, String> {
    if area.tiles.is_empty() {
        let (length, open, tunnel) = area.synthetic;
        return Ok(suburb::build(area.name, area.center, length, open, tunnel));
    }
    let paths: Vec<PathBuf> = area
        .tiles
        .iter()
        .map(|mesh| data.join(format!("{mesh}_bldg_6697_2_op.gml")))
        .collect();
    if let Some(missing) = paths.iter().find(|p| !p.exists()) {
        return Err(format!(
            "{} is missing: run `python3 scripts/fetch_plateau_tokyo.py` first",
            missing.display()
        ));
    }
    PlateauCity::load(
        area.name,
        &paths,
        area.center,
        area.ground_tp_m,
        LOAD_RADIUS_M,
    )
}

/// `--urbannav-rtk DIR`, `--urbannav-lidar SCANS`, `--urbannav-revisits MATCHES`, `--shadow-matching CSV` or `--urbannav CSV`:
/// the checks against the
/// UrbanNav drive, if asked for.
fn urbannav_mode(data: &Path, beidou: bool) -> Option<Result<(), String>> {
    let value = |flag: &str| flags::args().skip_while(|a| a != flag).nth(1);
    if let Some(dir) = value("--urbannav-rtk") {
        return Some(urbannav_rtk::run(data, Path::new(&dir), beidou));
    }
    if let Some(matches) = value("--urbannav-revisits") {
        return Some(urbannav_revisits::run(Path::new(&matches)));
    }
    if let Some(scans) = value("--urbannav-lidar") {
        return Some(urbannav_lidar::run(data, Path::new(&scans)));
    }
    if let Some(csv) = value("--shadow-matching") {
        return Some(shadow::run(data, Path::new(&csv)));
    }
    value("--urbannav").map(|csv| urbannav::run(data, Path::new(&csv)))
}

/// The robot's route, and the ways of everyone else, over the sidewalks,
/// crossings and carriageways; with `--road-route`, or in an area without
/// them, a route blind to them, with the crowd and the traffic beside it.
fn plan(city: &mut PlateauCity, area: &Area) -> Vec<(f64, f64)> {
    if !flags::args().any(|a| a == "--road-route") {
        city.scramble = (area.slug == "shibuya").then(|| area.waypoints[0]);
        city.ways = ways::Ways::plan(city, area.waypoints).map(Arc::new);
    }
    let Some(ways) = &city.ways else {
        return nav::plan_route(city, area.waypoints);
    };
    let shares: Vec<String> = ways
        .shares()
        .iter()
        .map(|(name, share)| format!("{share:.0} % {name}"))
        .collect();
    println!(
        "  on foot: {}; {:.0} % of the pavements 1.5 m or more from the curb; {} signalled crossings",
        shares.join(", "),
        ways.off_the_curb(),
        ways.signals.len()
    );
    ways.route.clone()
}

/// Where the city model is: `--data DIR`.
fn data_dir() -> PathBuf {
    PathBuf::from(
        flags::args()
            .skip_while(|a| a != "--data")
            .nth(1)
            .unwrap_or_else(|| "target/plateau/tokyo23".to_string()),
    )
}

/// `--replay TRACE[,TRACE...]`: traces written with `--record-trace`.
fn replay_flag() -> Option<Vec<PathBuf>> {
    let list = flags::args().skip_while(|a| a != "--replay").nth(1)?;
    Some(list.split(',').map(PathBuf::from).collect())
}

fn main() -> Result<(), String> {
    let data = data_dir();
    let survey_only = flags::args().any(|a| a == "--survey");
    let quick = flags::args().any(|a| a == "--quick");
    let use_lidar3d = flags::args().any(|a| a == "--lidar3d");
    let avoid = flags::args().any(|a| a == "--avoid");
    let beidou = flags::args().any(|a| a == "--beidou");
    let conditions = flags::args().any(|a| a == "--conditions");
    let seeds = seed_range()?;
    let only_config = flags::args().skip_while(|a| a != "--config").nth(1);
    let render_dir = flags::args()
        .skip_while(|a| a != "--render")
        .nth(1)
        .map(PathBuf::from);
    let constellations = survey_constellations();
    if let Some(result) = urbannav_mode(&data, beidou) {
        return result;
    }
    let only = flags::args().skip_while(|a| a != "--area").nth(1);
    for area in AREAS.iter().filter(|a| {
        only.as_ref()
            .map_or(!a.by_name_only, |o| o.eq_ignore_ascii_case(a.slug))
    }) {
        let started = std::time::Instant::now();
        let mut city = load_city(area, &data)?;
        println!(
            "{}: {} buildings, {} triangles, {} diffraction edges within {LOAD_RADIUS_M} m ({:.1} s)",
            city.name,
            city.buildings.len(),
            city.mesh.triangles().len(),
            city.mesh.diffraction_edges().len(),
            started.elapsed().as_secs_f64()
        );
        let mut qzss_survey = None;
        for (label, constellation) in &constellations {
            let survey = survey(&city, constellation);
            survey.print(label);
            qzss_survey = Some(survey);
        }
        let survey = qzss_survey.expect("survey");
        if survey_only {
            let png = PathBuf::from(format!("target/152_{}_sky.png", area.slug));
            write_map(&png, &city, &survey, &[], None, &[])?;
            println!("  wrote {}", png.display());
            continue;
        }
        let route = plan(&mut city, area);
        // The synthetic suburb has its own poles.
        // With `--pointcloud-world` the point cloud has the real poles, and a
        // map from PLATEAU and OSM has no synthetic ones.
        let furniture = if area.tiles.is_empty() || pointcloud_world() {
            0
        } else {
            city.add_street_furniture(&route)
        };
        add_osm_scenery(area, &mut city, &route)?;
        let length: f64 = route
            .windows(2)
            .map(|s| (s[1].0 - s[0].0).hypot(s[1].1 - s[0].1))
            .sum();
        let base = base_station(&city, area.base);
        println!(
            "  route: {length:.0} m over {} waypoints, {furniture} poles and vending machines along it; RTK base in a park at ({:.0}, {:.0}, {:.0}) m",
            route.len(),
            base.x,
            base.y,
            base.z
        );
        describe_pointcloud_world(&city, &route)?;
        if flags::args().any(|a| a == "--pointcloud-survey") {
            survey::run(&city, &route)?;
            continue;
        }
        if flags::args().any(|a| a == "--aliasing") {
            let marks = aliasing::run(&city, &route)?;
            let png = PathBuf::from(format!("target/152_{}_aliasing.png", area.slug));
            write_map(&png, &city, &survey, &route, None, &marks)?;
            println!("  wrote {}", png.display());
            continue;
        }
        if let Some(dir) = flags::args().skip_while(|a| a != "--render-preview").nth(1) {
            preview_area(&Path::new(&dir).join(area.slug), &city, &route)?;
            continue;
        }
        let mut main_run = None;
        let runs = if conditions {
            condition_runs()
        } else {
            standard_runs(
                render_dir.is_some(),
                flags::args().any(|a| a == "--render-weather"),
            )
        };
        let cloud = use_lidar3d
            .then(|| lidar3d_world(&mut city, &route))
            .transpose()?;
        let weather = weather_flag()?;
        let mut ran = false;
        for (label, options, glass_from_m) in runs {
            let options = RunOptions {
                weather: weather.unwrap_or(options.weather),
                ..options
            };
            if let Some(only) = &only_config {
                if !label.contains(only.as_str()) {
                    continue;
                }
            }
            if quick && std::mem::replace(&mut ran, true) {
                break;
            }
            let styled = (options.weather.rain || glass_from_m != plateau::GLASS_TOWER_HEIGHT_M)
                .then(|| city.restyled(glass_from_m, options.weather.rain));
            let mut summary = Vec::new();
            for seed in seeds.clone() {
                if let Some(traces) = replay_flag() {
                    nav::replay::run(&city, &route, options, cloud.as_ref(), &traces)?;
                    return Ok(());
                }
                let started = std::time::Instant::now();
                let options = with_flags(RunOptions {
                    seed,
                    lidar3d: use_lidar3d,
                    beidou,
                    avoid,
                    ..options
                });
                let styled = styled.as_ref().unwrap_or(&city);
                let report = if options.osm_remap {
                    remap_and_run(styled, &route, base, options, cloud.as_ref())
                } else {
                    nav::run(styled, &route, base, options, cloud.as_ref())
                };
                print_report(label, &report, started.elapsed().as_secs_f64());
                summary.push(report.summary());
                if seed == 0 {
                    main_run.get_or_insert(report);
                }
            }
            if seeds.end - seeds.start > 1 {
                print_summary(label, &summary);
            }
        }
        let png = PathBuf::from(format!("target/152_{}_sky.png", area.slug));
        write_map(&png, &city, &survey, &route, main_run.as_ref(), &[])?;
        println!("  wrote {}", png.display());
        if let (Some(dir), Some(run)) = (&render_dir, &main_run) {
            render_area(&dir.join(area.slug), &city, &route, base, run)?;
        }
    }
    Ok(())
}

/// The constellations the sky survey compares.
/// Dry weather with a dense crowd, a scramble crossing and traffic.
fn rush_hour() -> Weather {
    Weather {
        pedestrians: RUSH_HOUR_PEDESTRIANS,
        rain: false,
        scramble: SCRAMBLE_CROSSERS,
        vehicles: RUSH_HOUR_VEHICLES,
        air: Air::Clear,
    }
}

/// The seeds to run: `--seeds N` of them (1 by default) from
/// `--first-seed K` (0 by default), so a long sweep can be split over
/// several processes.
fn seed_range() -> Result<std::ops::Range<u64>, String> {
    let number = |flag: &str, default: u64| -> Result<u64, String> {
        flags::args()
            .skip_while(|a| a != flag)
            .nth(1)
            .map_or(Ok(default), |n| n.parse())
            .map_err(|e| format!("{flag}: {e}"))
    };
    let first = number("--first-seed", 0)?;
    Ok(first..first + number("--seeds", 1)?)
}

/// `--weather crowd|rain|rush|street|fog|snow`: the runs' conditions, as in
/// `--conditions` (a crowd along the route; the crowd in rain; rush hour,
/// with a scramble crossing and traffic), `street` (rush hour without the
/// scramble crossing, which only Shibuya has), or the crowd in dense fog or
/// falling snow ([`Air`]).
fn weather_flag() -> Result<Option<Weather>, String> {
    let Some(name) = flags::args().skip_while(|a| a != "--weather").nth(1) else {
        return Ok(None);
    };
    let crowd = Weather {
        pedestrians: PEDESTRIANS,
        ..Weather::default()
    };
    Ok(Some(match name.as_str() {
        "clear" => Weather::default(),
        "crowd" => crowd,
        "rain" => Weather {
            rain: true,
            ..crowd
        },
        "rush" => rush_hour(),
        "street" => Weather {
            pedestrians: RUSH_HOUR_PEDESTRIANS,
            vehicles: RUSH_HOUR_VEHICLES,
            ..Weather::default()
        },
        "fog" => Weather {
            air: Air::Fog,
            ..crowd
        },
        "snow" => Weather {
            air: Air::Snow,
            ..crowd
        },
        other => {
            return Err(format!(
                "--weather {other}: clear, crowd, rain, rush, street, fog or snow"
            ))
        }
    }))
}

/// `--osm-remap`: a mapping run keeps the scan points near the mapped
/// OpenStreetMap objects and the map's objects are moved onto them
/// ([`remap::fit`]), [`remap_passes`] times, each on the map the one before
/// corrected; a run on the corrected map is the one reported. Prints each
/// mapping run and how far the map is off before and after it.
fn remap_and_run(
    city: &PlateauCity,
    route: &[(f64, f64)],
    base: Vec3,
    options: RunOptions,
    cloud: Option<&lidar3d::Map3d>,
) -> RunReport {
    let mut map = city.clone();
    for pass in 1..=remap_passes() {
        let started = std::time::Instant::now();
        let mapping = nav::run(&map, route, base, options, cloud);
        print_report(
            &format!("  mapping run {pass}"),
            &mapping,
            started.elapsed().as_secs_f64(),
        );
        let moves = remap::fit(&remap::Gate::new(&map, route), &mapping.osm_points);
        let corrected = map.with_survey_moved(&moves);
        let (before, after) = (osm_map_error(&map), osm_map_error(&corrected));
        println!(
            "    map: {} of {} OSM objects moved ({} scan points); error RMS {:.2} m -> {:.2} m, across them {:.2} m -> {:.2} m",
            moves.len(),
            city.osm_pieces.len(),
            mapping.osm_points.len(),
            before.0,
            after.0,
            before.1,
            after.1
        );
        map = corrected;
    }
    nav::run(
        &map,
        route,
        base,
        RunOptions {
            osm_remap: false,
            osm_map_sigma_m: remap_sigma_m().unwrap_or(options.osm_map_sigma_m),
            ..options
        },
        cloud,
    )
}

/// RMS of the prior map's OSM survey error, and of its part across the
/// pieces (what a scan of a straight hedge can see; trees count whole), m.
fn osm_map_error(city: &PlateauCity) -> (f64, f64) {
    let n = city.osm_pieces.len().max(1) as f64;
    let (all, across) = city.osm_pieces.iter().fold((0.0, 0.0), |(a, b), p| {
        let (dx, dy) = city.osm_survey_error(p.object);
        let across = if p.size_m.0 > p.size_m.1 {
            (-p.yaw.sin() * dx + p.yaw.cos() * dy).powi(2)
        } else {
            dx * dx + dy * dy
        };
        (a + dx * dx + dy * dy, b + across)
    });
    ((all / n).sqrt(), (across / n).sqrt())
}

/// `--osm-remap-passes <n>`: how many mapping runs correct the map before
/// the reported run, each on the map the one before corrected (default 1).
fn remap_passes() -> usize {
    flags::args()
        .skip_while(|a| a != "--osm-remap-passes")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .filter(|n: &usize| *n >= 1)
        .unwrap_or(1)
}

/// `--osm-remap-sigma <m>`: the OSM objects' uncertainty on the corrected
/// map (else that of `--osm-map-sigma`).
fn remap_sigma_m() -> Option<f64> {
    flags::args()
        .skip_while(|a| a != "--osm-remap-sigma")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .filter(|v: &f64| *v >= 0.0)
}

/// `--ghost` and `--unknown-start` on a run's options.
fn with_flags(options: RunOptions) -> RunOptions {
    RunOptions {
        ghost: flags::args().any(|a| a == "--ghost"),
        unknown_start: flags::args().any(|a| a == "--unknown-start"),
        lidarloc: flags::args().any(|a| a == "--lidarloc"),
        osm_map_sigma_m: nav::osm_map_sigma_m(),
        osm_remap: flags::args().any(|a| a == "--osm-remap"),
        realistic_sensors: flags::args().any(|a| a == "--realistic-sensors"),
        ..options
    }
}

/// `--map-gap S0:S1` leaves the stretch of the route from S0 to S1 meters
/// out of the 3D LiDAR's map; `--map-shift S0:S1:DX:DY` moves the facades
/// along that stretch by (DX, DY) meters in the map, as if they had been
/// rebuilt since the survey.
fn map_edit() -> lidar3d::MapEdit {
    let numbers = |flag: &str| {
        flags::args().skip_while(|a| a != flag).nth(1).map(|v| {
            v.split(':')
                .map(|n| {
                    n.parse::<f64>()
                        .unwrap_or_else(|e| panic!("{flag} {v}: {e}"))
                })
                .collect::<Vec<_>>()
        })
    };
    lidar3d::MapEdit {
        gap: numbers("--map-gap").map(|v| (v[0], v[1])),
        shift: numbers("--map-shift").map(|v| ((v[0], v[1]), (v[2], v[3]))),
        aged: flags::args().any(|a| a == "--aged-map"),
    }
}

fn survey_constellations() -> [(&'static str, Constellation); 3] {
    [
        ("GPS+Galileo", nav::constellation_for(false, false)),
        ("GPS+Galileo+QZSS", nav::constellation_for(true, false)),
        ("+BeiDou (all four)", nav::constellation_for(true, true)),
    ]
}

/// The configurations compared by default, as `(label, options, glass
/// curtain walls from this height)`; `record` keeps frames of the first,
/// which runs at rush hour in the rain with `weather`.
fn standard_runs(record: bool, weather: bool) -> Vec<(&'static str, RunOptions, f64)> {
    vec![
        (
            if weather {
                "map-aided GNSS + QZSS, rush hour + rain"
            } else {
                "map-aided GNSS + QZSS"
            },
            RunOptions {
                map_aided_gnss: true,
                qzss: true,
                record,
                factor_graph: false,
                weather: if weather {
                    Weather {
                        rain: true,
                        ..rush_hour()
                    }
                } else {
                    Weather::default()
                },
                seed: 0,
                lidar3d: false,
                beidou: false,
                avoid: false,
                ghost: false,
                unknown_start: false,
                lidarloc: false,
                osm_map_sigma_m: 0.0,
                osm_remap: false,
                realistic_sensors: false,
            },
        ),
        (
            "GNSS + QZSS, no map aid",
            RunOptions {
                map_aided_gnss: false,
                qzss: true,
                record: false,
                factor_graph: false,
                weather: Weather::default(),
                seed: 0,
                lidar3d: false,
                beidou: false,
                avoid: false,
                ghost: false,
                unknown_start: false,
                lidarloc: false,
                osm_map_sigma_m: 0.0,
                osm_remap: false,
                realistic_sensors: false,
            },
        ),
        (
            "factor graph",
            RunOptions {
                map_aided_gnss: true,
                qzss: true,
                record: false,
                factor_graph: true,
                weather: Weather::default(),
                seed: 0,
                lidar3d: false,
                beidou: false,
                avoid: false,
                ghost: false,
                unknown_start: false,
                lidarloc: false,
                osm_map_sigma_m: 0.0,
                osm_remap: false,
                realistic_sensors: false,
            },
        ),
        (
            "factor graph, no map aid",
            RunOptions {
                map_aided_gnss: false,
                qzss: true,
                record: false,
                factor_graph: true,
                weather: Weather::default(),
                seed: 0,
                lidar3d: false,
                beidou: false,
                avoid: false,
                ghost: false,
                unknown_start: false,
                lidarloc: false,
                osm_map_sigma_m: 0.0,
                osm_remap: false,
                realistic_sensors: false,
            },
        ),
        (
            "map-aided GNSS, no QZSS",
            RunOptions {
                map_aided_gnss: true,
                qzss: false,
                record: false,
                factor_graph: false,
                weather: Weather::default(),
                seed: 0,
                lidar3d: false,
                beidou: false,
                avoid: false,
                ghost: false,
                unknown_start: false,
                lidarloc: false,
                osm_map_sigma_m: 0.0,
                osm_remap: false,
                realistic_sensors: false,
            },
        ),
    ]
    .into_iter()
    .map(|(label, options)| (label, options, plateau::GLASS_TOWER_HEIGHT_M))
    .collect()
}

/// Pedestrians along the route in the crowd conditions.
const PEDESTRIANS: usize = 60;
/// Pedestrians along the route at rush hour, and people on the scramble
/// crossing at the route's start.
const RUSH_HOUR_PEDESTRIANS: usize = 150;
const SCRAMBLE_CROSSERS: usize = 120;
/// Vehicles on the street at rush hour.
const RUSH_HOUR_VEHICLES: usize = 40;

/// `--conditions`: the main configuration, hybrid and factor graph, in clear
/// weather, in a crowd, in rain, and with more glass, as `(label, options, glass curtain walls from this height)`.
fn condition_runs() -> Vec<(&'static str, RunOptions, f64)> {
    let options = |weather, factor_graph| RunOptions {
        map_aided_gnss: true,
        qzss: true,
        record: false,
        factor_graph,
        weather,
        seed: 0,
        lidar3d: false,
        beidou: false,
        avoid: false,
        ghost: false,
        unknown_start: false,
        lidarloc: false,
        osm_map_sigma_m: 0.0,
        osm_remap: false,
        realistic_sensors: false,
    };
    let crowd = Weather {
        pedestrians: PEDESTRIANS,
        rain: false,
        scramble: 0,
        vehicles: 0,
        air: Air::Clear,
    };
    let rain = Weather {
        pedestrians: PEDESTRIANS,
        rain: true,
        scramble: 0,
        vehicles: 0,
        air: Air::Clear,
    };
    // Rush hour: a denser crowd along the route, a scramble crossing at its
    // start and end, and traffic on the street.
    let rush = rush_hour();
    let glass = plateau::GLASS_TOWER_HEIGHT_M;
    let clear = Weather::default();
    vec![
        ("clear, hybrid", options(clear, false), glass),
        ("clear, factor graph", options(clear, true), glass),
        ("crowd, hybrid", options(crowd, false), glass),
        ("crowd, factor graph", options(crowd, true), glass),
        ("crowd + rain, hybrid", options(rain, false), glass),
        ("crowd + rain, factor graph", options(rain, true), glass),
        ("glass from 20 m, hybrid", options(clear, false), 20.0),
        ("glass from 20 m, factor graph", options(clear, true), 20.0),
        ("rush hour, hybrid", options(rush, false), glass),
        ("rush hour, factor graph", options(rush, true), glass),
    ]
}

/// The RTK reference station: an antenna on a 2 m pole in a park, at street
/// level (a base hundreds of metres above the rover would leave a
/// tropospheric difference that the double differences do not cancel).
fn base_station(city: &PlateauCity, (lat, lon): (f64, f64)) -> Vec3 {
    let at = city
        .frame
        .ecef_to_enu(rne_gnss::Geodetic::from_degrees(lat, lon, 0.0).to_ecef());
    Vec3::new(at.x, at.y, city.ground_m(at.x, at.y) + 2.0)
}

fn print_report(label: &str, report: &RunReport, wall_s: f64) {
    let (rmse, max) = report.rmse_max();
    let [fixed, float, single, none] = report.fix_shares();
    let epochs = report.epochs.max(1) as f64;
    println!(
        "  {label:<24} goal {} in {:.0} s ({:.0} m); error RMSE {rmse:.2} m, max {max:.2} m; \
         RTK fixed {fixed:.0} % float {float:.0} % single {single:.0} % none {none:.0} %",
        if report.reached {
            "reached"
        } else {
            "NOT reached"
        },
        report.duration_s,
        report.distance_m,
    );
    println!(
        "  {:<24} sky: {:.1} tracked ({:.1} LOS, {:.1} NLOS/diffracted); GNSS {:.0} s, LiDAR {:.0} s, \
         dead reckoning {:.0} s (longest {:.1} s, {} safety stops); waited for obstacles {:.0} s, for walk signals {:.0} s; \
         someone within 0.5 m {:.1} s; min LiDAR clearance {:.2} m; odometry scale {:.4}, gyro bias {:.4} rad/s [{wall_s:.0} s]",
        "",
        report.tracked / epochs,
        report.los / epochs,
        report.nlos / epochs,
        report.time_in[0],
        report.time_in[1],
        report.time_in[2],
        report.longest_dead_reckoning_s,
        report.safety_stops,
        report.obstacle_wait_s,
        report.signal_wait_s,
        report.close_s,
        report.clearance_m,
        report.odometry_scale.0,
        report.odometry_scale.1,
    );
    if !report.claims.is_empty() {
        let n = report.claims.len() as f64;
        println!(
            "  {:<24} the localizer claims {:.2} m (mean sigma); the truth lay outside its 99.7 % ellipse {:.0} % of the time",
            "",
            report.claims.iter().map(|c| c.0).sum::<f64>() / n,
            100.0 * report.claims.iter().filter(|c| c.1).count() as f64 / n,
        );
    }
    if let Some(share) = report.foggy_share {
        println!(
            "  {:<24} fog detector (auto): {:.0} % of the 3D scans taken as in dense fog",
            "",
            100.0 * share
        );
    }
    if report.vehicle_hidden_epochs > 0 {
        println!(
            "  {:<24} vehicles hid satellites the buildings left in view in {:.0} % of epochs \
             ({:.2} per epoch on average)",
            "",
            100.0 * report.vehicle_hidden_epochs as f64 / epochs,
            report.vehicle_hidden / epochs,
        );
    }
    if !report.ghost_errors.is_empty() {
        let e = &report.ghost_errors;
        let rmse = (e.iter().map(|v| v * v).sum::<f64>() / e.len() as f64).sqrt();
        println!(
            "  {:<24} without GNSS (--ghost): error RMSE {rmse:.2} m, max {:.2} m; odometry scale {:.4}, gyro bias {:.4} rad/s",
            "",
            e.iter().copied().fold(0.0, f64::max),
            report.ghost_odometry_scale.map_or(1.0, |s| s.0),
            report.ghost_odometry_scale.map_or(0.0, |s| s.1),
        );
    }
}

/// One line over several seeds: goals reached, median and worst RMSE, the
/// worst error and the longest dead reckoning.
fn print_summary(label: &str, runs: &[nav::RunSummary]) {
    let mut rmse: Vec<f64> = runs.iter().map(|r| r.rmse_m).collect();
    rmse.sort_by(f64::total_cmp);
    let fold = |f: fn(&nav::RunSummary) -> f64| runs.iter().map(f).fold(0.0, f64::max);
    println!(
        "  {label:<24} SUMMARY over {} seeds: goal reached {}/{}; RMSE median {:.2} m, worst {:.2} m; max error {:.2} m; longest dead reckoning {:.1} s",
        runs.len(),
        runs.iter().filter(|r| r.reached).count(),
        runs.len(),
        rmse[rmse.len() / 2],
        rmse.last().copied().unwrap_or(0.0),
        fold(|r| r.max_m),
        fold(|r| r.longest_dead_reckoning_s),
    );
}

/// Satellites in view at each street point.
struct Survey {
    /// `(x, y, line-of-sight satellites, satellites above the mask)`.
    points: Vec<(f64, f64, usize, usize)>,
}

impl Survey {
    fn print(&self, name: &str) {
        let n = self.points.len().max(1) as f64;
        let share = |f: &dyn Fn(usize) -> bool| {
            100.0 * self.points.iter().filter(|p| f(p.2)).count() as f64 / n
        };
        let mean_los = self.points.iter().map(|p| p.2 as f64).sum::<f64>() / n;
        let mean_up = self.points.iter().map(|p| p.3 as f64).sum::<f64>() / n;
        println!(
            "  {name:<17} {} street points: {mean_los:.1} of {mean_up:.1} satellites in line of sight; \
             >= 8: {:.0} % of points, < 4: {:.0} %",
            self.points.len(),
            share(&|c| c >= 8),
            share(&|c| c < 4)
        );
    }
}

fn satellite_directions(city: &PlateauCity, constellation: &Constellation, at: Vec3) -> Vec<Vec3> {
    let rx = city.frame.enu_to_ecef(at);
    let epoch = nav::receiver_config().epoch;
    (0..constellation.len())
        .filter_map(|i| {
            let d = city
                .frame
                .ecef_vector_to_enu(constellation.position_ecef(i, epoch, nav::sky_epoch_s()) - rx)
                .normalize();
            (d.z.asin().to_degrees() >= ELEVATION_MASK_DEG).then_some(d)
        })
        .collect()
}

fn survey(city: &PlateauCity, constellation: &Constellation) -> Survey {
    let directions = satellite_directions(city, constellation, Vec3::ZERO);
    let mut points = Vec::new();
    let steps = (SURVEY_RADIUS_M / SURVEY_STEP_M) as i32;
    for iy in -steps..=steps {
        for ix in -steps..=steps {
            let (x, y) = (f64::from(ix) * SURVEY_STEP_M, f64::from(iy) * SURVEY_STEP_M);
            if x.hypot(y) > SURVEY_RADIUS_M {
                continue;
            }
            let ground = city.ground_m(x, y);
            let antenna = Vec3::new(x, y, ground + ANTENNA_HEIGHT_M);
            // Skip points inside or under buildings (and decks).
            if city.roof_m(x, y).is_some_and(|roof| roof > antenna.z) {
                continue;
            }
            let los = directions
                .iter()
                .filter(|d| !city.mesh.occluded(antenna, **d, f64::INFINITY))
                .count();
            points.push((x, y, los, directions.len()));
        }
    }
    Survey { points }
}

fn write_map(
    path: &Path,
    city: &PlateauCity,
    survey: &Survey,
    route: &[(f64, f64)],
    run: Option<&RunReport>,
    marks: &[(f64, f64, [u8; 3])],
) -> Result<(), String> {
    const PX_PER_M: f64 = 1.5;
    let half = SURVEY_RADIUS_M;
    let size = (2.0 * half * PX_PER_M) as usize;
    let mut rgb = vec![0_u8; size * size * 3];
    let mut los_at = std::collections::HashMap::new();
    for &(x, y, los, _) in &survey.points {
        los_at.insert(
            (
                (x / SURVEY_STEP_M).round() as i64,
                (y / SURVEY_STEP_M).round() as i64,
            ),
            los,
        );
    }
    for row in 0..size {
        for col in 0..size {
            let x = col as f64 / PX_PER_M - half;
            let y = half - row as f64 / PX_PER_M;
            let colour = if let Some(roof) = city.roof_m(x, y) {
                let shade = (90.0 + (roof - city.ground_m(x, y)).clamp(0.0, 200.0) * 0.6) as u8;
                [shade, shade, shade.saturating_add(8)]
            } else if let Some(&los) = los_at.get(&(
                (x / SURVEY_STEP_M).round() as i64,
                (y / SURVEY_STEP_M).round() as i64,
            )) {
                // Red (few) → yellow → green (many satellites).
                let f = (los as f64 / 12.0).clamp(0.0, 1.0);
                [
                    (255.0 * (2.0 - 2.0 * f).min(1.0)) as u8,
                    (220.0 * (2.0 * f).min(1.0)) as u8,
                    40,
                ]
            } else {
                [30, 30, 34]
            };
            let i = (row * size + col) * 3;
            rgb[i..i + 3].copy_from_slice(&colour);
        }
    }
    let mut plot = |x: f64, y: f64, colour: [u8; 3], radius: i64| {
        let col = ((x + half) * PX_PER_M) as i64;
        let row = ((half - y) * PX_PER_M) as i64;
        for dr in -radius..=radius {
            for dc in -radius..=radius {
                let (r, c) = (row + dr, col + dc);
                if r >= 0 && c >= 0 && (r as usize) < size && (c as usize) < size {
                    let i = (r as usize * size + c as usize) * 3;
                    rgb[i..i + 3].copy_from_slice(&colour);
                }
            }
        }
    };
    // The planned route in white, then the walked track coloured by the
    // localization source (blue GNSS, magenta LiDAR, orange dead reckoning).
    for pair in route.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let steps = ((b.0 - a.0).hypot(b.1 - a.1) * PX_PER_M * 2.0)
            .ceil()
            .max(1.0) as usize;
        for k in 0..=steps {
            let f = k as f64 / steps as f64;
            plot(
                a.0 + f * (b.0 - a.0),
                a.1 + f * (b.1 - a.1),
                [255, 255, 255],
                1,
            );
        }
    }
    if let Some(run) = run {
        for (truth, _, source) in &run.track {
            let colour = match source {
                rne_slam::LocalizationSource::Gnss => [40, 110, 255],
                rne_slam::LocalizationSource::Lidar => [230, 40, 230],
                rne_slam::LocalizationSource::DeadReckoning => [255, 140, 0],
            };
            plot(truth.x_m, truth.y_m, colour, 1);
        }
    }
    for &(x, y, colour) in marks {
        plot(x, y, colour, 2);
    }
    let file = std::fs::File::create(path).map_err(|e| e.to_string())?;
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), size as u32, size as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(|e| e.to_string())?;
    writer.write_image_data(&rgb).map_err(|e| e.to_string())
}

/// The 3D LiDAR's world and prior map. With `--pointcloud-world` the
/// LiDAR sees the point cloud's voxels too; the map is the mesh and
/// terrain along the route, or with `--pointcloud-map` PLATEAU's
/// buildings and the surfaces of the point cloud.
fn lidar3d_world(city: &mut PlateauCity, route: &[(f64, f64)]) -> Result<lidar3d::Map3d, String> {
    if pointcloud_world() {
        let world = survey::cloud_world(city, route, map_edit().aged, lidar3d::leafless())?;
        println!(
            "  the 3D LiDAR sees PLATEAU's buildings and {} voxels ({VOXEL:.1} m) of the point cloud ({} columns cleared from the route's way)",
            world.voxels.occupied,
            world.voxels.cleared,
            VOXEL = 0.3
        );
        if survey::trunks() {
            let listed = world.trunks.iter().filter(|t| t.listed).count();
            println!(
                "  the point cloud's trees stand on {} trunks up to their crowns: {listed} where Tokyo's street tree register lists them, {} inferred from the crowns (0.3 m square)",
                world.trunks.len(),
                world.trunks.len() - listed
            );
        }
        if flags::args().any(|a| a == "--pointcloud-map") {
            println!(
                "  the 3D map has {} of the point cloud's voxels{}",
                world.map.occupied,
                if lidar3d::leafless() {
                    " (no leaves)"
                } else {
                    ""
                }
            );
        }
        if map_edit().aged && flags::args().any(|a| a == "--pointcloud-map") {
            println!(
                "  the map's survey is aged: {} voxels of leaves grown over since, {} of {} small low objects moved",
                world.map.eroded, world.map.moved.0, world.map.moved.1
            );
        }
        city.cloud_world = Some(Arc::new(world));
    }
    Ok(match city.cloud_world.as_ref() {
        Some(world) if flags::args().any(|a| a == "--pointcloud-map") => lidar3d::build_map(
            &city.buildings_only(),
            route,
            lidar3d::RANGE_M + 4.0,
            map_edit(),
            &[world.map.surface(), world.trunk_surface()].concat(),
        ),
        _ => lidar3d::build_map(city, route, lidar3d::RANGE_M + 4.0, map_edit(), &[]),
    })
}

/// Whether `--pointcloud-world` or `--pointcloud-map` was given.
fn pointcloud_world() -> bool {
    flags::args().any(|a| a == "--pointcloud-world" || a == "--pointcloud-map")
}

/// With `--pointcloud-world`, how much of Tokyo's point cloud the LiDAR
/// sees along `route`.
fn describe_pointcloud_world(city: &PlateauCity, route: &[(f64, f64)]) -> Result<(), String> {
    if pointcloud_world() {
        let (clutter, map) = survey::clutter(city, route)?;
        let area = |c: &survey::Clutter| c.cells.len() as f64 * c.cell_m * c.cell_m;
        let map = if flags::args().any(|a| a == "--pointcloud-map") {
            format!(
                "the map is PLATEAU's buildings and the single returns of it ({:.0} m²)",
                area(&map)
            )
        } else {
            "the map is as before".to_owned()
        };
        println!(
            "  the planar LiDAR sees PLATEAU's buildings and Tokyo's point cloud: {:.0} m² of it stands 0.15-1.6 m tall within reach ({} cells cleared from the route's way); {map}",
            area(&clutter),
            clutter.cleared
        );
    }
    Ok(())
}
