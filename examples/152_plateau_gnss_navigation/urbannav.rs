//! `--urbannav CSV`: the ray tracer against a real drive through Shinjuku.
//!
//! The CSV (from `urbannav.py`) lists, once a second along the UrbanNav
//! Tokyo "Shinjuku" run, every GPS, Galileo, QZSS and BeiDou satellite
//! above 5° at the true antenna position, with the C/N0 the u-blox receiver
//! measured (empty when it did not track the satellite). Each direction is traced
//! through the PLATEAU model of the same streets: line of sight, NLOS (only
//! a reflected or diffracted path reaches the antenna) or blocked. The
//! measured C/N0 of each class shows whether the model's predictions are
//! the ones the street produced, and the measured pseudorange errors
//! whether the extra path length the model predicts for an NLOS signal is
//! the delay the receiver saw.

use crate::plateau::PlateauCity;
use rne_gnss::{
    azimuth_elevation, trace_satellite, Geodetic, GnssScene, GnssSystem, PathKind, SatelliteId,
    SignalKind,
};
use rne_math::Vec3;
use std::path::{Path, PathBuf};

/// The tiles the drive crosses (PLATEAU third-level meshes).
const TILES: [&str; 6] = [
    "53394514", "53394515", "53394524", "53394525", "53394534", "53394535",
];
/// The drive's centre and the radius of buildings loaded around it.
const CENTER: (f64, f64) = (35.6890, 139.6900);
const RADIUS_M: f64 = 1_300.0;
/// Tokyo Peil height of the ground around the centre, meters.
const GROUND_TP_M: f64 = 38.0;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Class {
    LineOfSight,
    /// Only reflected or diffracted paths reach the antenna.
    Nlos,
    Blocked,
}

/// One satellite at one epoch.
pub(crate) struct Row {
    pub(crate) tow_s: f64,
    /// The RINEX system letter (G, E, J, C).
    pub(crate) system: char,
    /// The satellite number within its system.
    pub(crate) prn: u8,
    pub(crate) lat_deg: f64,
    pub(crate) lon_deg: f64,
    pub(crate) height_m: f64,
    pub(crate) az_deg: f64,
    pub(crate) el_deg: f64,
    pub(crate) cn0_dbhz: Option<f64>,
    /// The code's single difference to the base station less the true
    /// ranges (m), when both receivers tracked the satellite.
    pub(crate) code_sd_m: Option<f64>,
}

/// What the model predicts for one satellite-epoch.
struct Prediction {
    class: Class,
    /// The excess delay of the path the receiver tracks (m): 0 in line of
    /// sight, the strongest reflection or diffraction otherwise.
    excess_m: Option<f64>,
    /// The C/N0 of that path before multipath fading (dB-Hz).
    cn0_dbhz: Option<f64>,
    /// The reflections on that path: 0 for a path diffracted over an edge
    /// (or the direct one).
    bounces: u8,
}

pub(crate) fn read(path: &Path) -> Result<Vec<Row>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut rows = Vec::new();
    for line in text.lines().skip(1) {
        let f: Vec<&str> = line.split(',').collect();
        if f.len() < 8 {
            continue;
        }
        let num = |s: &str| s.trim().parse::<f64>().map_err(|e| format!("{line}: {e}"));
        rows.push(Row {
            tow_s: num(f[0])?,
            system: f[4].trim().chars().next().unwrap_or('?'),
            prn: f[4]
                .trim()
                .get(1..)
                .and_then(|n| n.parse().ok())
                .unwrap_or(0),
            lat_deg: num(f[1])?,
            lon_deg: num(f[2])?,
            height_m: num(f[3])?,
            az_deg: num(f[5])?,
            el_deg: num(f[6])?,
            cn0_dbhz: (!f[7].trim().is_empty()).then(|| num(f[7])).transpose()?,
            code_sd_m: f
                .get(8)
                .filter(|s| !s.trim().is_empty())
                .map(|s| num(s))
                .transpose()?,
        });
    }
    Ok(rows)
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

/// Loads the PLATEAU tiles the drive crosses from `data` and validates
/// against the CSV.
pub(crate) fn run(data: &Path, csv: &Path) -> Result<(), String> {
    validate(&load_city(data)?, csv)
}

/// The PLATEAU buildings around the drive, from `data`.
pub(crate) fn load_city(data: &Path) -> Result<PlateauCity, String> {
    let paths: Vec<PathBuf> = TILES
        .iter()
        .map(|mesh| data.join(format!("{mesh}_bldg_6697_2_op.gml")))
        .collect();
    if let Some(missing) = paths.iter().find(|p| !p.exists()) {
        return Err(format!(
            "{} is missing: run `python3 scripts/fetch_plateau_tokyo.py {}` first",
            missing.display(),
            TILES.join(" ")
        ));
    }
    let started = std::time::Instant::now();
    let city = PlateauCity::load(
        "Shinjuku (UrbanNav drive)",
        &paths,
        CENTER,
        GROUND_TP_M,
        RADIUS_M,
    )?;
    println!(
        "{}: {} buildings, {} triangles ({:.1} s)",
        city.name,
        city.buildings.len(),
        city.mesh.triangles().len(),
        started.elapsed().as_secs_f64()
    );
    Ok(city)
}

/// The model's prediction for one satellite-epoch at the antenna (ENU).
fn predict(
    city: &PlateauCity,
    scene: &GnssScene,
    config: &rne_gnss::ReceiverConfig,
    row: &Row,
    antenna: Vec3,
) -> Prediction {
    let (az, el) = (row.az_deg.to_radians(), row.el_deg.to_radians());
    let u = Vec3::new(az.sin() * el.cos(), az.cos() * el.cos(), el.sin());
    let signal = match row.system {
        'E' => SignalKind::GalE1,
        'J' => SignalKind::QzsL1Ca,
        'C' => SignalKind::BdsB1I,
        _ => SignalKind::GpsL1Ca,
    };
    if !city.mesh.occluded(antenna, u, 3_000.0) {
        Prediction {
            class: Class::LineOfSight,
            excess_m: Some(0.0),
            cn0_dbhz: Some(config.signal.antenna_cn0_dbhz(signal, el)),
            bounces: 0,
        }
    } else {
        // As the simulated receiver does: it tracks the strongest path.
        let propagation = trace_satellite(scene, antenna, u, &config.trace);
        let strongest = propagation
            .indirect_paths()
            .map(|p| {
                let (_, arrival_el) = azimuth_elevation(p.arrival_direction);
                let power = config.signal.antenna_cn0_dbhz(signal, arrival_el)
                    - p.loss_db(signal.wavelength_m());
                (
                    power,
                    p.excess_delay_m,
                    match p.kind {
                        PathKind::Reflected { bounces } => bounces,
                        _ => 0,
                    },
                )
            })
            .max_by(|a, b| a.0.total_cmp(&b.0));
        match strongest {
            Some((power, excess, bounces)) => Prediction {
                class: Class::Nlos,
                excess_m: Some(excess),
                cn0_dbhz: Some(power),
                bounces,
            },
            None => Prediction {
                class: Class::Blocked,
                excess_m: None,
                cn0_dbhz: None,
                bounces: 0,
            },
        }
    }
}

/// Traces every satellite-epoch of the CSV and prints how the measured
/// signals compare with the predictions.
fn validate(city: &PlateauCity, csv: &Path) -> Result<(), String> {
    let rows = read(csv)?;
    let scene = GnssScene {
        mesh: Some(city.mesh.clone()),
        ..GnssScene::open_sky()
    };
    let config = crate::nav::receiver_config();
    let mut predictions = Vec::with_capacity(rows.len());
    let mut simulated = Vec::with_capacity(rows.len());
    let mut heights = Vec::new();
    let mut last_tow = f64::NAN;
    for row in &rows {
        let antenna = city
            .frame
            .ecef_to_enu(Geodetic::from_degrees(row.lat_deg, row.lon_deg, row.height_m).to_ecef());
        if row.tow_s != last_tow {
            heights.push(antenna.z - city.ground_m(antenna.x, antenna.y));
            last_tow = row.tow_s;
        }
        let (az, el) = (row.az_deg.to_radians(), row.el_deg.to_radians());
        let u = Vec3::new(az.sin() * el.cos(), az.cos() * el.cos(), el.sin());
        simulated.push(simulate(&config, &scene, row, antenna, u));
        predictions.push(predict(city, &scene, &config, row, antenna));
    }
    let classes: Vec<Class> = predictions.iter().map(|p| p.class).collect();
    let epochs = heights.len();
    println!(
        "UrbanNav Shinjuku: {} satellite-epochs (GPS, Galileo, QZSS, BeiDou above 5°) over {epochs} s; \
         the reference point is {:.1} m above the PLATEAU terrain (median)",
        rows.len(),
        median(heights)
    );
    println!("  predicted          share   tracked   C/N0 median   C/N0 >= 40 dB-Hz");
    for (class, name) in [
        (Class::LineOfSight, "line of sight"),
        (Class::Nlos, "NLOS"),
        (Class::Blocked, "blocked"),
    ] {
        let members: Vec<&Row> = rows
            .iter()
            .zip(&classes)
            .filter(|(_, c)| **c == class)
            .map(|(r, _)| r)
            .collect();
        let tracked: Vec<f64> = members.iter().filter_map(|r| r.cn0_dbhz).collect();
        let strong = tracked.iter().filter(|c| **c >= 40.0).count();
        println!(
            "  {name:<17} {:5.1} %   {:5.1} %   {:6.1} dB-Hz   {:5.1} %",
            100.0 * members.len() as f64 / rows.len() as f64,
            100.0 * tracked.len() as f64 / members.len().max(1) as f64,
            median(tracked),
            100.0 * strong as f64 / members.len().max(1) as f64,
        );
    }
    // How well the model's line-of-sight call predicts a strong signal.
    let (mut tp, mut fp, mut fn_, mut tn) = (0, 0, 0, 0);
    for (row, class) in rows.iter().zip(&classes) {
        let strong = row.cn0_dbhz.is_some_and(|c| c >= 40.0);
        match (*class == Class::LineOfSight, strong) {
            (true, true) => tp += 1,
            (true, false) => fp += 1,
            (false, true) => fn_ += 1,
            (false, false) => tn += 1,
        }
    }
    let accuracy = f64::from(tp + tn) / rows.len() as f64;
    let open_sky = f64::from(tp + fn_) / rows.len() as f64;
    println!(
        "  line of sight vs a strong (>= 40 dB-Hz) signal: agree {:.0} % of satellite-epochs \
         (an open-sky guess: {:.0} %); of predicted line of sight {:.0} % strong, of strong \
         signals {:.0} % predicted line of sight",
        100.0 * accuracy,
        100.0 * open_sky,
        100.0 * f64::from(tp) / f64::from((tp + fp).max(1)),
        100.0 * f64::from(tp) / f64::from((tp + fn_).max(1)),
    );
    print_by_system(&rows, &classes);
    // Against elevation alone (the best mask, chosen after the fact), over
    // all satellites and between 20 and 60 degrees, where the street decides.
    let strong = |r: &Row| r.cn0_dbhz.is_some_and(|c| c >= 40.0);
    let agree = |band: (f64, f64), predict: &dyn Fn(&Row, Class) -> bool| {
        let members: Vec<(&Row, &Class)> = rows
            .iter()
            .zip(&classes)
            .filter(|(r, _)| (band.0..band.1).contains(&r.el_deg))
            .collect();
        let hits = members
            .iter()
            .filter(|(r, c)| predict(r, **c) == strong(r))
            .count();
        hits as f64 / members.len().max(1) as f64
    };
    for band in [(0.0, 90.1), (20.0, 60.0)] {
        let model = agree(band, &|_, c| c == Class::LineOfSight);
        let (mask, by_elevation) = (5..90)
            .map(|m| (m, agree(band, &|r, _| r.el_deg >= f64::from(m))))
            .fold((0, 0.0), |best, x| if x.1 > best.1 { x } else { best });
        println!(
            "  elevation {:>2.0}-{:<2.0} deg: the model agrees with the signal {:.1} %, the best \
             elevation mask ({mask} deg) {:.1} %",
            band.0,
            band.1.min(90.0),
            100.0 * model,
            100.0 * by_elevation
        );
    }
    // Per epoch: satellites the model predicts in line of sight vs tracked
    // strongly.
    let mut per_epoch: Vec<(f64, usize, usize)> = Vec::new();
    for (row, class) in rows.iter().zip(&classes) {
        if per_epoch.last().is_none_or(|e| e.0 != row.tow_s) {
            per_epoch.push((row.tow_s, 0, 0));
        }
        let e = per_epoch.last_mut().expect("epoch");
        e.1 += usize::from(*class == Class::LineOfSight);
        e.2 += usize::from(row.cn0_dbhz.is_some_and(|c| c >= 40.0));
    }
    let n = per_epoch.len() as f64;
    let mean = |f: &dyn Fn(&(f64, usize, usize)) -> f64| per_epoch.iter().map(f).sum::<f64>() / n;
    let (mp, ms) = (mean(&|e| e.1 as f64), mean(&|e| e.2 as f64));
    let cov = mean(&|e| (e.1 as f64 - mp) * (e.2 as f64 - ms));
    let (sp, ss) = (
        mean(&|e| (e.1 as f64 - mp).powi(2)).sqrt(),
        mean(&|e| (e.2 as f64 - ms).powi(2)).sqrt(),
    );
    println!(
        "  per second: {mp:.1} satellites predicted in line of sight, {ms:.1} tracked at >= 40 dB-Hz; \
         correlation {:.2}",
        cov / (sp * ss)
    );
    print_pseudoranges(&rows, &predictions);
    print_simulated_receiver(&rows, &simulated);
    Ok(())
}

/// A row label of the simulated-receiver table and its members.
type Group<'a> = (&'a str, &'a dyn Fn(&Simulated) -> bool);

/// What the example's simulated receiver sees of one satellite-epoch:
/// whether the satellite is in line of sight, and the C/N0 of the path it
/// would track (before the tracking threshold; `None` with no path). The
/// same propagation (traced and unmodelled paths) and tracking choice as
/// `GnssReceiver`, on the primary signal of the satellite's system.
pub(crate) struct Simulated {
    pub(crate) line_of_sight: bool,
    /// Whether the tracked path is an unmodelled one (none was traced).
    pub(crate) unmodelled: bool,
    pub(crate) cn0_dbhz: Option<f64>,
}

pub(crate) fn simulate(
    receiver: &rne_gnss::ReceiverConfig,
    scene: &GnssScene,
    row: &Row,
    antenna: Vec3,
    direction: Vec3,
) -> Option<Simulated> {
    let (system, signal) = match row.system {
        'G' => (GnssSystem::Gps, SignalKind::GpsL1Ca),
        'E' => (GnssSystem::Galileo, SignalKind::GalE1),
        'J' => (GnssSystem::Qzss, SignalKind::QzsL1Ca),
        'C' => (GnssSystem::BeiDou, SignalKind::BdsB1I),
        _ => return None,
    };
    let elevation = row.el_deg.to_radians();
    if elevation < receiver.elevation_mask_rad {
        return None;
    }
    let id = SatelliteId {
        system,
        prn: row.prn,
    };
    let propagation = receiver.propagation(scene, id, antenna, direction, elevation);
    Some(Simulated {
        line_of_sight: propagation.line_of_sight,
        unmodelled: propagation
            .paths
            .iter()
            .any(|p| p.kind == PathKind::Scattered),
        cn0_dbhz: rne_gnss::tracked_path(&receiver.signal, signal, &propagation)
            .map(|t| t.cn0_dbhz),
    })
}

/// The simulated receiver against the real one on the same satellites at
/// the same places: how often each tracks a satellite in and out of line
/// of sight, and at what C/N0.
fn print_simulated_receiver(rows: &[Row], simulated: &[Option<Simulated>]) {
    let threshold = crate::nav::tracking_threshold_dbhz();
    let quantiles = |mut v: Vec<f64>| {
        if v.is_empty() {
            return "    -".to_string();
        }
        v.sort_by(f64::total_cmp);
        let q = |f: f64| v[((v.len() - 1) as f64 * f).round() as usize];
        format!("{:4.0} / {:2.0} / {:2.0}", q(0.1), q(0.5), q(0.9))
    };
    let pairs: Vec<(&Row, &Simulated)> = rows
        .iter()
        .zip(simulated)
        .filter_map(|(r, s)| s.as_ref().map(|s| (r, s)))
        .collect();
    let epochs = {
        let mut t: Vec<u64> = pairs.iter().map(|(r, _)| r.tow_s.to_bits()).collect();
        t.dedup();
        t.len().max(1) as f64
    };
    println!(
        "  the simulated receiver on the same satellites (above the {:.0}° mask, {} satellite-epochs):",
        crate::nav::receiver_config().elevation_mask_rad.to_degrees(),
        pairs.len()
    );
    println!(
        "  simulated sky        share   tracked: real / sim at {threshold:.0} / sim at 28 dB-Hz   \
         C/N0 p10 / median / p90: real / sim"
    );
    let groups: [Group; 5] = [
        ("line of sight", &|s| s.line_of_sight),
        ("not in line of sight", &|s| !s.line_of_sight),
        ("  traced path", &|s| {
            !s.line_of_sight && !s.unmodelled && s.cn0_dbhz.is_some()
        }),
        ("  unmodelled path", &|s| s.unmodelled),
        ("  no path", &|s| !s.line_of_sight && s.cn0_dbhz.is_none()),
    ];
    for (name, member) in groups {
        let members: Vec<&(&Row, &Simulated)> = pairs.iter().filter(|(_, s)| member(s)).collect();
        let n = members.len().max(1) as f64;
        let real: Vec<f64> = members.iter().filter_map(|(r, _)| r.cn0_dbhz).collect();
        let sim_at = |t: f64| -> Vec<f64> {
            members
                .iter()
                .filter_map(|(_, s)| s.cn0_dbhz.filter(|c| *c >= t))
                .collect()
        };
        let sim = sim_at(threshold);
        println!(
            "  {name:<20} {:5.1} %   {:5.1} % / {:5.1} % / {:5.1} %   {} dB-Hz / {} dB-Hz",
            100.0 * members.len() as f64 / pairs.len().max(1) as f64,
            100.0 * real.len() as f64 / n,
            100.0 * sim.len() as f64 / n,
            100.0 * sim_at(28.0).len() as f64 / n,
            quantiles(real),
            quantiles(sim),
        );
    }
    // The threshold at which the simulated receiver tracks as many of the
    // satellites out of line of sight as the real one did.
    let hidden: Vec<&(&Row, &Simulated)> = pairs.iter().filter(|(_, s)| !s.line_of_sight).collect();
    let real_share = hidden.iter().filter(|(r, _)| r.cn0_dbhz.is_some()).count() as f64
        / hidden.len().max(1) as f64;
    let sim_share = |t: f64| {
        hidden
            .iter()
            .filter(|(_, s)| s.cn0_dbhz.is_some_and(|c| c >= t))
            .count() as f64
            / hidden.len().max(1) as f64
    };
    let matching = (10..=35)
        .map(f64::from)
        .min_by(|a, b| {
            (sim_share(*a) - real_share)
                .abs()
                .total_cmp(&(sim_share(*b) - real_share).abs())
        })
        .unwrap_or(f64::NAN);
    println!(
        "  out of line of sight the simulated receiver tracks the real share ({:.1} %) at a \
         {matching:.0} dB-Hz threshold ({:.1} %)",
        100.0 * real_share,
        100.0 * sim_share(matching)
    );
    let count = |f: &dyn Fn(&(&Row, &Simulated)) -> bool| {
        pairs.iter().filter(|p| f(p)).count() as f64 / epochs
    };
    println!(
        "  per second: real {:.1} tracked ({:.1} not in simulated line of sight), simulated {:.1} \
         ({:.1})",
        count(&|(r, _)| r.cn0_dbhz.is_some()),
        count(&|(r, s)| r.cn0_dbhz.is_some() && !s.line_of_sight),
        count(&|(_, s)| s.cn0_dbhz.is_some_and(|c| c >= threshold)),
        count(&|(_, s)| !s.line_of_sight && s.cn0_dbhz.is_some_and(|c| c >= threshold)),
    );
}

fn percentile(mut v: Vec<f64>, q: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * q).round() as usize]
}

/// Each satellite-epoch's measured code error (m), by row index.
///
/// A code single difference holds the rover's error and the two receivers'
/// clocks: one offset per epoch, plus a constant per system (the receivers'
/// inter-system biases). Both are the median over the strong (>= 45 dB-Hz)
/// signals, which are within a meter of the truth whatever the model says, so
/// the residual left is the rover's own code error, independent of the model.
fn code_errors(rows: &[Row]) -> Vec<(usize, f64)> {
    const STRONG_DBHZ: f64 = 45.0;
    let strong = |r: &Row| r.code_sd_m.is_some() && r.cn0_dbhz.is_some_and(|c| c >= STRONG_DBHZ);
    // Epochs as index ranges (rows come sorted by time).
    let mut epochs: Vec<std::ops::Range<usize>> = Vec::new();
    for (i, row) in rows.iter().enumerate() {
        match epochs.last_mut() {
            Some(e) if rows[e.start].tow_s == row.tow_s => e.end = i + 1,
            _ => epochs.push(i..i + 1),
        }
    }
    let systems = ['G', 'E', 'J', 'C'];
    // GPS's clock per epoch, then each system's constant offset from it.
    let gps_clock: Vec<Option<f64>> = epochs
        .iter()
        .map(|e| {
            let v: Vec<f64> = rows[e.clone()]
                .iter()
                .filter(|r| r.system == 'G' && strong(r))
                .filter_map(|r| r.code_sd_m)
                .collect();
            (v.len() >= 2).then(|| median(v))
        })
        .collect();
    let offsets: Vec<f64> = systems
        .iter()
        .map(|&system| {
            let v: Vec<f64> = epochs
                .iter()
                .zip(&gps_clock)
                .filter_map(|(e, c)| c.map(|c| (e, c)))
                .flat_map(|(e, c)| {
                    rows[e.clone()]
                        .iter()
                        .filter(move |r| r.system == system && strong(r))
                        .filter_map(move |r| r.code_sd_m.map(|sd| sd - c))
                })
                .collect();
            if v.is_empty() {
                0.0
            } else {
                median(v)
            }
        })
        .collect();
    let offset = |system: char| {
        systems
            .iter()
            .position(|s| *s == system)
            .map_or(0.0, |k| offsets[k])
    };
    // One clock per epoch from every strong signal; the residuals.
    let mut residuals: Vec<(usize, f64)> = Vec::new();
    for e in &epochs {
        let v: Vec<f64> = rows[e.clone()]
            .iter()
            .filter(|r| strong(r))
            .filter_map(|r| r.code_sd_m.map(|sd| sd - offset(r.system)))
            .collect();
        if v.len() < 4 {
            continue;
        }
        let clock = median(v);
        for i in e.clone() {
            if let Some(sd) = rows[i].code_sd_m {
                residuals.push((i, sd - offset(rows[i].system) - clock));
            }
        }
    }
    residuals
}

/// The code errors the drive measured against the ones the model predicts.
fn print_pseudoranges(rows: &[Row], predictions: &[Prediction]) {
    let residuals = code_errors(rows);
    println!(
        "  code error (single difference to the base, clocks removed): {} satellite-epochs",
        residuals.len()
    );
    println!(
        "  predicted          measured median  p90      > 5 m    model median  p90      > 5 m"
    );
    for (class, name) in [
        (Class::LineOfSight, "line of sight"),
        (Class::Nlos, "NLOS (reflected)"),
        (Class::Blocked, "blocked"),
    ] {
        let members: Vec<(f64, Option<f64>)> = residuals
            .iter()
            .filter(|(i, _)| predictions[*i].class == class)
            .map(|(i, e)| (*e, predictions[*i].excess_m))
            .collect();
        let measured: Vec<f64> = members.iter().map(|m| m.0).collect();
        let model: Vec<f64> = members.iter().filter_map(|m| m.1).collect();
        let over = |v: &[f64]| {
            100.0 * v.iter().filter(|e| **e > 5.0).count() as f64 / v.len().max(1) as f64
        };
        let model_text = if model.is_empty() {
            "(no path)".to_string()
        } else {
            format!(
                "{:6.1} m  {:6.1} m  {:5.1} %",
                percentile(model.clone(), 0.5),
                percentile(model.clone(), 0.9),
                over(&model)
            )
        };
        println!(
            "  {name:<17} {:6.1} m       {:6.1} m  {:5.1} %   {model_text}",
            percentile(measured.clone(), 0.5),
            percentile(measured.clone(), 0.9),
            over(&measured),
        );
    }
    for (bounces, name) in [
        (1, "reflected once"),
        (2, "reflected twice"),
        (0, "diffracted"),
    ] {
        let members: Vec<(f64, f64)> = residuals
            .iter()
            .filter(|(i, _)| {
                predictions[*i].class == Class::Nlos && predictions[*i].bounces == bounces
            })
            .filter_map(|(i, e)| predictions[*i].excess_m.map(|x| (*e, x)))
            .collect();
        let measured: Vec<f64> = members.iter().map(|m| m.0).collect();
        let model: Vec<f64> = members.iter().map(|m| m.1).collect();
        let paired: Vec<f64> = members.iter().map(|m| m.0 - m.1).collect();
        println!(
            "    of which {name:<15} {:5}: measured median {:5.1} m, p90 {:5.1} m; \
             model median {:5.1} m, p90 {:5.1} m; measured minus model, satellite by \
             satellite, median {:+5.1} m",
            members.len(),
            percentile(measured.clone(), 0.5),
            percentile(measured, 0.9),
            percentile(model.clone(), 0.5),
            percentile(model, 0.9),
            percentile(paired, 0.5)
        );
    }
    // Satellite by satellite in NLOS: does the predicted delay match?
    let nlos: Vec<(f64, f64)> = residuals
        .iter()
        .filter(|(i, _)| predictions[*i].class == Class::Nlos)
        .filter_map(|(i, e)| predictions[*i].excess_m.map(|x| (*e, x)))
        .collect();
    let n = nlos.len() as f64;
    let (mm, mp) = (
        nlos.iter().map(|x| x.0).sum::<f64>() / n,
        nlos.iter().map(|x| x.1).sum::<f64>() / n,
    );
    let cov = nlos.iter().map(|x| (x.0 - mm) * (x.1 - mp)).sum::<f64>() / n;
    let sm = (nlos.iter().map(|x| (x.0 - mm).powi(2)).sum::<f64>() / n).sqrt();
    let sp = (nlos.iter().map(|x| (x.1 - mp).powi(2)).sum::<f64>() / n).sqrt();
    let within =
        |tol: f64| 100.0 * nlos.iter().filter(|x| (x.0 - x.1).abs() <= tol).count() as f64 / n;
    println!(
        "  NLOS satellite by satellite: predicted and measured delay correlate {:.2}; \
         within 5 m of each other {:.0} %, within 20 m {:.0} %; median |difference| {:.1} m",
        cov / (sm * sp),
        within(5.0),
        within(20.0),
        median(nlos.iter().map(|x| (x.0 - x.1).abs()).collect())
    );
    // C/N0: the model's against the receiver's, where both exist.
    for (class, name) in [(Class::LineOfSight, "line of sight"), (Class::Nlos, "NLOS")] {
        let d: Vec<f64> = rows
            .iter()
            .zip(predictions)
            .filter(|(_, p)| p.class == class)
            .filter_map(|(r, p)| Some(r.cn0_dbhz? - p.cn0_dbhz?))
            .collect();
        println!(
            "  C/N0 {name}: measured minus model median {:+.1} dB (p10 {:+.1}, p90 {:+.1}) over {} tracked",
            percentile(d.clone(), 0.5),
            percentile(d.clone(), 0.1),
            percentile(d.clone(), 0.9),
            d.len()
        );
    }
}

/// How often the line-of-sight call agrees with a strong signal, per system.
fn print_by_system(rows: &[Row], classes: &[Class]) {
    let mut by_system = String::new();
    for (letter, name) in [
        ('G', "GPS"),
        ('E', "Galileo"),
        ('J', "QZSS"),
        ('C', "BeiDou"),
    ] {
        let members: Vec<(&Row, &Class)> = rows
            .iter()
            .zip(classes)
            .filter(|(r, _)| r.system == letter)
            .collect();
        if members.is_empty() {
            continue;
        }
        let hits = members
            .iter()
            .filter(|(r, c)| (**c == Class::LineOfSight) == r.cn0_dbhz.is_some_and(|c| c >= 40.0))
            .count();
        by_system.push_str(&format!(
            " {name} {:.0} % ({});",
            100.0 * hits as f64 / members.len() as f64,
            members.len()
        ));
    }
    println!(
        "  agreement by system (satellite-epochs):{}",
        by_system.trim_end_matches(';')
    );
}
