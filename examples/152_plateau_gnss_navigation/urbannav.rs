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
    trace_satellite, Geodetic, GnssScene, GnssSystem, PathKind, Propagation, SatelliteId,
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
    /// Only a reflected path reaches the antenna, or one is the strongest.
    Nlos,
    /// The strongest path is diffracted over or around an edge.
    Diffracted,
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
    /// The pseudorange's measured error (rover minus base, less the true
    /// geometry and the clocks), meters, where the base tracked it too.
    pub(crate) pr_error_m: Option<f64>,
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
            pr_error_m: f
                .get(8)
                .filter(|v| !v.trim().is_empty())
                .map(|v| num(v))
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

/// Traces every satellite-epoch of the CSV and prints how the measured
/// signals compare with the predictions.
fn validate(city: &PlateauCity, csv: &Path) -> Result<(), String> {
    let rows = read(csv)?;
    let scene = GnssScene {
        mesh: Some(city.mesh.clone()),
        ..GnssScene::open_sky()
    };
    let receiver = crate::nav::receiver_config();
    let trace = receiver.trace;
    let mut simulated = Vec::with_capacity(rows.len());
    let mut classes = Vec::with_capacity(rows.len());
    let mut delays = Vec::with_capacity(rows.len());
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
        let (class, delay) = if !city.mesh.occluded(antenna, u, 3_000.0) {
            (Class::LineOfSight, Some(0.0))
        } else {
            match tracked_path(&trace_satellite(&scene, antenna, u, &trace)) {
                Some((delay, true)) => (Class::Diffracted, Some(delay)),
                Some((delay, false)) => (Class::Nlos, Some(delay)),
                None => (Class::Blocked, None),
            }
        };
        classes.push(class);
        delays.push(delay);
        simulated.push(simulate(&receiver, &scene, row, antenna, u));
    }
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
            .filter(|(_, c)| c.coarse() == class)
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
    print_pseudorange_errors(&rows, &classes, &delays);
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

impl Class {
    /// Diffracted counted as NLOS (only an indirect path).
    fn coarse(self) -> Self {
        match self {
            Self::Diffracted => Self::Nlos,
            other => other,
        }
    }
}

/// The extra path length of the path a receiver would track among the
/// indirect ones: the strongest at L1 (the receiver model's choice; the
/// antenna's gain by arrival direction is left out), the shortest of equals;
/// and whether it is diffracted.
fn tracked_path(propagation: &Propagation) -> Option<(f64, bool)> {
    const L1_WAVELENGTH_M: f64 = 0.190_293_672_798;
    propagation
        .indirect_paths()
        .min_by(|a, b| {
            a.loss_db(L1_WAVELENGTH_M)
                .total_cmp(&b.loss_db(L1_WAVELENGTH_M))
                .then(a.excess_delay_m.total_cmp(&b.excess_delay_m))
        })
        .map(|p| (p.excess_delay_m, p.kind == PathKind::Diffracted))
}

/// The measured pseudorange errors by predicted class, and for the NLOS
/// signals how the measured delay compares with the predicted one.
fn print_pseudorange_errors(rows: &[Row], classes: &[Class], delays: &[Option<f64>]) {
    let quantile = |mut v: Vec<f64>, q: f64| {
        if v.is_empty() {
            return f64::NAN;
        }
        v.sort_by(f64::total_cmp);
        v[((v.len() - 1) as f64 * q).round() as usize]
    };
    let measured: Vec<(f64, Class, Option<f64>)> = rows
        .iter()
        .zip(classes)
        .zip(delays)
        .filter_map(|((r, c), d)| r.pr_error_m.map(|e| (e, *c, *d)))
        .collect();
    println!(
        "  pseudorange errors measured ({} tracked satellite-epochs, rover minus base, less the \
         true geometry and the clocks):",
        measured.len()
    );
    println!("  predicted          count   measured p10 / median / p90    > 5 m   predicted delay median");
    for (class, name) in [
        (Class::LineOfSight, "line of sight"),
        (Class::Nlos, "NLOS, reflected"),
        (Class::Diffracted, "NLOS, diffracted"),
        (Class::Blocked, "blocked"),
    ] {
        let errors: Vec<f64> = measured
            .iter()
            .filter(|m| m.1 == class)
            .map(|m| m.0)
            .collect();
        let late = errors.iter().filter(|e| **e > 5.0).count();
        let predicted: Vec<f64> = measured
            .iter()
            .filter(|m| m.1 == class)
            .filter_map(|m| m.2)
            .collect();
        println!(
            "  {name:<17} {:6}   {:6.1} / {:5.1} / {:5.1} m       {:5.1} %   {}",
            errors.len(),
            quantile(errors.clone(), 0.1),
            quantile(errors.clone(), 0.5),
            quantile(errors.clone(), 0.9),
            100.0 * late as f64 / errors.len().max(1) as f64,
            if predicted.is_empty() {
                "-".to_string()
            } else {
                format!("{:.1} m", quantile(predicted, 0.5))
            }
        );
    }
    // For NLOS: does the predicted delay say how late the signal is, better
    // than one constant (the median measured NLOS error)?
    let nlos: Vec<(f64, f64)> = measured
        .iter()
        .filter(|m| m.1.coarse() == Class::Nlos)
        .filter_map(|m| m.2.map(|d| (m.0, d)))
        .collect();
    if nlos.len() < 2 {
        return;
    }
    let constant = quantile(nlos.iter().map(|n| n.0).collect(), 0.5);
    let model_abs = quantile(nlos.iter().map(|(e, d)| (e - d).abs()).collect(), 0.5);
    let constant_abs = quantile(
        nlos.iter().map(|(e, _)| (e - constant).abs()).collect(),
        0.5,
    );
    let within = |tol: f64| {
        100.0 * nlos.iter().filter(|(e, d)| (e - d).abs() <= tol).count() as f64 / nlos.len() as f64
    };
    let n = nlos.len() as f64;
    let (me, md) = (
        nlos.iter().map(|n| n.0).sum::<f64>() / n,
        nlos.iter().map(|n| n.1).sum::<f64>() / n,
    );
    let cov = nlos.iter().map(|(e, d)| (e - me) * (d - md)).sum::<f64>() / n;
    let (se, sd) = (
        (nlos.iter().map(|(e, _)| (e - me).powi(2)).sum::<f64>() / n).sqrt(),
        (nlos.iter().map(|(_, d)| (d - md).powi(2)).sum::<f64>() / n).sqrt(),
    );
    println!(
        "  NLOS: measured minus predicted delay, median |difference| {model_abs:.1} m (one constant, \
         {constant:.1} m: {constant_abs:.1} m); within 3 m {:.0} %, within 10 m {:.0} %; \
         correlation {:.2}",
        within(3.0),
        within(10.0),
        cov / (se * sd)
    );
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
