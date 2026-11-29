//! Example 171: the simulated receiver against a real one, and calibrated on it.
//!
//! TSKB is the IGS reference station at GSI in Tsukuba (Trimble Alloy, AOAD/M_T
//! choke-ring antenna). Its observations of 2026-11-26 02:00-04:00 GPST
//! (`assets/gnss/tskb_20261126_0204_5min.rnx`, every 5 minutes, CC BY 4.0) and
//! the broadcast ephemerides of the same hours give a real receiver under the
//! real sky. The simulated receiver is put at TSKB's coordinates under the same
//! sky, and both are compared on GPS L1 C/A:
//!
//! 1. **C/N0 against elevation.** The simulation's antenna model is linear in
//!    `sin(elevation)` between a horizon and a zenith C/N0. A least-squares fit
//!    to TSKB's S1C calibrates both, and the table shows the default and the
//!    calibrated model against the real station.
//! 2. **Pseudorange residuals.** Real and simulated C1C go through the same
//!    single-frequency processing (broadcast orbit and clock, Klobuchar,
//!    Saastamoinen, a common clock per epoch removed); the spread of what is
//!    left shows whether the simulated error budget is the real one's size,
//!    with the default ionosphere truth (1.4 x Klobuchar) and with the real
//!    ionosphere of that hour from a UPC global ionosphere map
//!    (`assets/gnss/upc_gim_20261126_0204.inx`), and finally with IGS rapid
//!    precise orbits and clocks as the truth so that the broadcast error is
//!    the real one (`assets/gnss/igs_rapid_orb_20261126_0045_0515.sp3`).
//!
//! Run: `cargo run --release -p tskb_sim2real --example 171_tskb_sim2real`

use rne_gnss::{
    azimuth_elevation, parse_ionex, parse_rinex3_navigation, parse_rinex3_observation, parse_sp3,
    saastamoinen_delay_m, EnuFrame, Geodetic, GnssReceiver, GnssScene, GnssSystem, GnssTime,
    IonexMaps, PreciseOrbits, ReceiverConfig, RinexNavigation, SatelliteId, SignalConfig,
    SignalKind, EARTH_ROTATION_RAD_S, SPEED_OF_LIGHT_M_S,
};
use rne_math::Vec3;
use std::sync::Arc;

const OBS: &str = include_str!("../../assets/gnss/tskb_20261126_0204_5min.rnx");
const GIM: &str = include_str!("../../assets/gnss/upc_gim_20261126_0204.inx");
const SP3: &str = include_str!("../../assets/gnss/igs_rapid_orb_20261126_0045_0515.sp3");
const NAV: &str = include_str!("../../assets/gnss/brdc_20261126_0204.rnx");
const MASK_DEG: f64 = 10.0;
/// Six IGS stations in Japan, 2026-11-26 02:00-04:00 GPST every 5 minutes.
const STATIONS: [(&str, &str); 6] = [
    ("TSKB", OBS),
    (
        "MIZU",
        include_str!("../../assets/gnss/mizu_20261126_0204_5min.rnx"),
    ),
    (
        "USUD",
        include_str!("../../assets/gnss/usud_20261126_0204_5min.rnx"),
    ),
    (
        "STK2",
        include_str!("../../assets/gnss/stk2_20261126_0204_5min.rnx"),
    ),
    (
        "CCJ2",
        include_str!("../../assets/gnss/ccj2_20261126_0204_5min.rnx"),
    ),
    (
        "AIRA",
        include_str!("../../assets/gnss/aira_20261126_0204_5min.rnx"),
    ),
];

/// One GPS L1 C/A measurement.
#[derive(Clone, Copy, Debug)]
struct Sample {
    epoch: usize,
    id: SatelliteId,
    elevation_rad: f64,
    pseudorange_m: f64,
    cn0_dbhz: f64,
}

/// Broadcast model of one pseudorange: geometric range at transmission
/// (with Sagnac), satellite clock (with relativity, optionally less TGD),
/// Klobuchar and Saastamoinen.
fn model_range(
    nav: &RinexNavigation,
    id: SatelliteId,
    time: GnssTime,
    receiver: Vec3,
    pseudorange_m: f64,
    apply_tgd: bool,
) -> Option<(f64, f64)> {
    let record = nav.nearest(id, time, 7_200.0)?;
    let broadcast = record.broadcast();
    let mut flight = pseudorange_m / SPEED_OF_LIGHT_M_S;
    let mut sat = Vec3::ZERO;
    for _ in 0..3 {
        let transmit = time.add_seconds(-flight);
        let p = broadcast.position_ecef(transmit);
        let (sin, cos) = (EARTH_ROTATION_RAD_S * flight).sin_cos();
        sat = Vec3::new(cos * p.x + sin * p.y, -sin * p.x + cos * p.y, p.z);
        flight = (sat - receiver).length() / SPEED_OF_LIGHT_M_S;
    }
    let transmit = time.add_seconds(-flight);
    let mut clock = record.clock_bias_s(transmit) + broadcast.relativistic_clock_s(transmit);
    if apply_tgd {
        clock -= record.tgd_s;
    }
    let frame = EnuFrame::new(Geodetic::from_ecef(receiver));
    let (azimuth, elevation) =
        azimuth_elevation(frame.ecef_vector_to_enu((sat - receiver).normalize()));
    let g = Geodetic::from_ecef(receiver);
    let klobuchar = nav.gps_klobuchar.unwrap_or_default();
    let iono = klobuchar.delay_l1_m(time, g.latitude_rad, g.longitude_rad, azimuth, elevation);
    let tropo = saastamoinen_delay_m(g.latitude_rad, g.height_m, elevation, 0.7);
    Some((
        (sat - receiver).length() - SPEED_OF_LIGHT_M_S * clock + iono + tropo,
        elevation,
    ))
}

/// Residuals after removing each epoch's median (the receiver clock).
fn residuals(
    nav: &RinexNavigation,
    samples: &[Sample],
    times: &[GnssTime],
    receiver: Vec3,
    apply_tgd: bool,
) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for (epoch, &time) in times.iter().enumerate() {
        let mut raw: Vec<(f64, f64)> = samples
            .iter()
            .filter(|s| s.epoch == epoch)
            .filter_map(|s| {
                model_range(nav, s.id, time, receiver, s.pseudorange_m, apply_tgd)
                    .map(|(model, el)| (s.pseudorange_m - model, el))
            })
            .collect();
        if raw.len() < 4 {
            continue;
        }
        let mut sorted: Vec<f64> = raw.iter().map(|r| r.0).collect();
        sorted.sort_by(f64::total_cmp);
        let median = sorted[sorted.len() / 2];
        for r in &mut raw {
            r.0 -= median;
        }
        out.extend(raw);
    }
    out
}

/// The real station's GPS L1 C/A samples above the mask.
fn real_samples(nav: &RinexNavigation, text: &str) -> (Vec<Sample>, Vec<GnssTime>, Vec3) {
    let obs = parse_rinex3_observation(text).expect("bundled observation file");
    let receiver = obs.approx_position_ecef_m;
    let frame = EnuFrame::new(Geodetic::from_ecef(receiver));
    let mut samples = Vec::new();
    let mut times = Vec::new();
    for (epoch, e) in obs.epochs.iter().enumerate() {
        times.push(e.time);
        for s in e
            .satellites
            .iter()
            .filter(|s| s.id.system == GnssSystem::Gps)
        {
            let (Some(range), Some(cn0)) = (obs.value(s, "C1C"), obs.value(s, "S1C")) else {
                continue;
            };
            let Some(record) = nav.nearest(s.id, e.time, 7_200.0) else {
                continue;
            };
            let dir =
                frame.ecef_vector_to_enu((record.position_ecef(e.time) - receiver).normalize());
            let (_, elevation_rad) = azimuth_elevation(dir);
            if elevation_rad.to_degrees() >= MASK_DEG {
                samples.push(Sample {
                    epoch,
                    id: s.id,
                    elevation_rad,
                    pseudorange_m: range,
                    cn0_dbhz: cn0,
                });
            }
        }
    }
    (samples, times, receiver)
}

/// The simulated receiver at the same place and times.
fn simulated_samples(
    nav: &RinexNavigation,
    times: &[GnssTime],
    receiver: Vec3,
    signal: SignalConfig,
    ionosphere: Option<Arc<IonexMaps>>,
    precise: Option<Arc<PreciseOrbits>>,
) -> Vec<Sample> {
    let frame = EnuFrame::new(Geodetic::from_ecef(receiver));
    let epoch0 = times[0];
    let mut sky = nav.constellation_at(epoch0, &[GnssSystem::Gps]);
    // With the real orbits and clocks as truth the broadcast error is the
    // real one, so the statistical satellite error is switched off.
    let satellite_error_std_m = if precise.is_some() { 0.0 } else { 0.6 };
    if let Some(orbits) = precise {
        sky = sky.with_precise_truth(orbits);
    }
    let mut sim = GnssReceiver::new(ReceiverConfig {
        epoch: epoch0,
        signal,
        elevation_mask_rad: MASK_DEG.to_radians(),
        satellite_error_std_m,
        atmosphere: rne_gnss::AtmosphereConfig {
            klobuchar: nav.gps_klobuchar.unwrap_or_default(),
            ..rne_gnss::AtmosphereConfig::default()
        },
        ..ReceiverConfig::default()
    })
    .expect("receiver");
    sim.set_true_ionosphere(ionosphere);
    // A reference station: open sky, antenna on a pillar 1.5 m above a roof.
    let mut scene = GnssScene::open_sky();
    if let Some(ground) = scene.ground.as_mut() {
        ground.height_m = -1.5;
    }
    let mut samples = Vec::new();
    for (epoch, time) in times.iter().enumerate() {
        let observed = sim.observe(&scene, &sky, &frame, Vec3::ZERO, time.seconds_since(epoch0));
        for o in &observed.observations {
            let Some(l1) = o.signals.iter().find(|s| s.signal == SignalKind::GpsL1Ca) else {
                continue;
            };
            if let Some(range) = l1.pseudorange_m {
                samples.push(Sample {
                    epoch,
                    id: o.id,
                    elevation_rad: o.elevation_rad,
                    pseudorange_m: range,
                    cn0_dbhz: l1.cn0_dbhz,
                });
            }
        }
    }
    samples
}

/// The library fit of the antenna pattern to the samples' C/N0.
fn fit_cn0(samples: &[Sample]) -> (f64, f64) {
    let points: Vec<(f64, f64)> = samples
        .iter()
        .map(|s| (s.elevation_rad, s.cn0_dbhz))
        .collect();
    let fitted = SignalConfig::default()
        .fitted_to_cn0(&points)
        .expect("samples span elevations");
    (fitted.cn0_horizon_dbhz, fitted.cn0_zenith_dbhz)
}

fn bin_mean(samples: &[Sample], lo_deg: f64, hi_deg: f64) -> Option<f64> {
    let v: Vec<f64> = samples
        .iter()
        .filter(|s| (lo_deg..hi_deg).contains(&s.elevation_rad.to_degrees()))
        .map(|s| s.cn0_dbhz)
        .collect();
    (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64)
}

fn rms(v: &[f64]) -> f64 {
    (v.iter().map(|x| x * x).sum::<f64>() / v.len().max(1) as f64).sqrt()
}

/// Comparison results.
#[derive(Clone, Debug)]
struct Report {
    fitted: (f64, f64),
    cn0_rms_default_db: f64,
    cn0_rms_calibrated_db: f64,
    residual_rms_real_m: f64,
    residual_rms_sim_m: f64,
    residual_rms_gim_m: f64,
    residual_rms_precise_m: f64,
    tracked_real: f64,
    tracked_sim: f64,
}

fn compare(print: bool) -> Report {
    let nav = parse_rinex3_navigation(NAV).expect("bundled RINEX");
    let (real, times, receiver) = real_samples(&nav, OBS);
    let default_signal = SignalConfig::default();
    let fitted = fit_cn0(&real);
    let calibrated_signal = SignalConfig {
        cn0_horizon_dbhz: fitted.0,
        cn0_zenith_dbhz: fitted.1,
        ..default_signal
    };
    let sim_default = simulated_samples(&nav, &times, receiver, default_signal, None, None);
    let sim_calibrated = simulated_samples(&nav, &times, receiver, calibrated_signal, None, None);
    let gim = Arc::new(parse_ionex(GIM).expect("bundled IONEX"));
    let sim_gim = simulated_samples(
        &nav,
        &times,
        receiver,
        calibrated_signal,
        Some(gim.clone()),
        None,
    );
    let precise = Arc::new(parse_sp3(SP3).expect("bundled SP3"));
    let sim_real = simulated_samples(
        &nav,
        &times,
        receiver,
        calibrated_signal,
        Some(gim),
        Some(precise),
    );

    // C/N0 error of each model against the real samples, by elevation bin.
    let bins: Vec<(f64, f64)> = (1..9)
        .map(|k| (10.0 * f64::from(k), 10.0 * f64::from(k + 1)))
        .collect();
    let mut errors = (Vec::new(), Vec::new());
    if print {
        println!(
            "TSKB (IGS, Tsukuba) 2026-11-26 02:00-04:00 GPST, GPS L1 C/A, {} real samples\n\nC/N0 [dB-Hz] by elevation\n{:>9} {:>7} {:>9} {:>11}",
            real.len(),
            "elev",
            "TSKB",
            "default",
            "calibrated"
        );
    }
    for (lo, hi) in &bins {
        let (Some(r), Some(d), Some(c)) = (
            bin_mean(&real, *lo, *hi),
            bin_mean(&sim_default, *lo, *hi),
            bin_mean(&sim_calibrated, *lo, *hi),
        ) else {
            continue;
        };
        errors.0.push(d - r);
        errors.1.push(c - r);
        if print {
            println!("{lo:>3.0}-{hi:<3.0}°  {r:>7.1} {d:>9.1} {c:>11.1}");
        }
    }
    let real_res: Vec<f64> = residuals(&nav, &real, &times, receiver, true)
        .iter()
        .map(|r| r.0)
        .collect();
    // The simulation models no group delay, so none is removed from it.
    let sim_res: Vec<f64> = residuals(&nav, &sim_default, &times, receiver, false)
        .iter()
        .map(|r| r.0)
        .collect();
    let gim_res: Vec<f64> = residuals(&nav, &sim_gim, &times, receiver, false)
        .iter()
        .map(|r| r.0)
        .collect();
    let precise_res: Vec<f64> = residuals(&nav, &sim_real, &times, receiver, false)
        .iter()
        .map(|r| r.0)
        .collect();
    let per_epoch = |s: &[Sample]| s.len() as f64 / times.len() as f64;
    let report = Report {
        fitted,
        cn0_rms_default_db: rms(&errors.0),
        cn0_rms_calibrated_db: rms(&errors.1),
        residual_rms_real_m: rms(&real_res),
        residual_rms_sim_m: rms(&sim_res),
        residual_rms_gim_m: rms(&gim_res),
        residual_rms_precise_m: rms(&precise_res),
        tracked_real: per_epoch(&real),
        tracked_sim: per_epoch(&sim_default),
    };
    if print {
        println!(
            "\nfit to TSKB: horizon {:.1} dB-Hz, zenith {:.1} dB-Hz (default 36.0 / 48.0)\nbin error RMS: default {:.2} dB, calibrated {:.2} dB",
            report.fitted.0, report.fitted.1, report.cn0_rms_default_db, report.cn0_rms_calibrated_db
        );
        println!(
            "\nGPS above {MASK_DEG}°: {:.1} tracked per epoch (TSKB) vs {:.1} (simulated)\npseudorange residual RMS after broadcast corrections and a per-epoch clock:\n  TSKB {:.2} m; simulated {:.2} m (ionosphere 1.4 x Klobuchar), {:.2} m (UPC global ionosphere map),\n  {:.2} m (GIM + IGS precise orbits and clocks as truth, no statistical satellite error)",
            report.tracked_real,
            report.tracked_sim,
            report.residual_rms_real_m,
            report.residual_rms_sim_m,
            report.residual_rms_gim_m,
            report.residual_rms_precise_m
        );
    }
    report
}

/// One station in the survey.
#[derive(Clone, Debug)]
struct StationRow {
    name: &'static str,
    hardware: String,
    fitted: (f64, f64),
    rms_default_db: f64,
    rms_own_db: f64,
    rms_tskb_db: f64,
    residual_real_m: f64,
    residual_sim_m: f64,
}

/// Bin-mean C/N0 error RMS of a simulated sample set against the real one.
fn bin_rms(real: &[Sample], sim: &[Sample]) -> f64 {
    let errors: Vec<f64> = (1..9)
        .filter_map(|k| {
            let (lo, hi) = (10.0 * f64::from(k), 10.0 * f64::from(k + 1));
            Some(bin_mean(sim, lo, hi)? - bin_mean(real, lo, hi)?)
        })
        .collect();
    rms(&errors)
}

/// Every station: its own fit, TSKB's fit and the default against it, and
/// pseudorange residuals with the real ionosphere and orbits as truth.
fn survey() -> Vec<StationRow> {
    let nav = parse_rinex3_navigation(NAV).expect("bundled RINEX");
    let gim = Arc::new(parse_ionex(GIM).expect("bundled IONEX"));
    let precise = Arc::new(parse_sp3(SP3).expect("bundled SP3"));
    let (tskb_samples, _, _) = real_samples(&nav, OBS);
    let tskb = fit_cn0(&tskb_samples);
    let with = |(h, z): (f64, f64)| SignalConfig {
        cn0_horizon_dbhz: h,
        cn0_zenith_dbhz: z,
        ..SignalConfig::default()
    };
    STATIONS
        .iter()
        .map(|&(name, text)| {
            let obs = parse_rinex3_observation(text).expect("bundled observation file");
            let (real, times, receiver) = real_samples(&nav, text);
            let own = fit_cn0(&real);
            let sim = |signal| simulated_samples(&nav, &times, receiver, signal, None, None);
            let truth = simulated_samples(
                &nav,
                &times,
                receiver,
                with(own),
                Some(gim.clone()),
                Some(precise.clone()),
            );
            let res = |samples: &[Sample], tgd| -> f64 {
                rms(&residuals(&nav, samples, &times, receiver, tgd)
                    .iter()
                    .map(|r| r.0)
                    .collect::<Vec<_>>())
            };
            StationRow {
                name,
                hardware: format!(
                    "{} / {}",
                    obs.receiver,
                    obs.antenna.split_whitespace().next().unwrap_or("")
                ),
                fitted: own,
                rms_default_db: bin_rms(&real, &sim(SignalConfig::default())),
                rms_own_db: bin_rms(&real, &sim(with(own))),
                rms_tskb_db: bin_rms(&real, &sim(with(tskb))),
                residual_real_m: res(&real, true),
                residual_sim_m: res(&truth, false),
            }
        })
        .collect()
}

fn main() {
    compare(true);
    println!(
        "\nSix IGS stations, same hours, GPS L1 C/A\n{:<5} {:<28} {:>13} | {:>8} {:>8} {:>9} | {:>8} {:>8}",
        "", "receiver / antenna", "fit hor/zen", "default", "own fit", "TSKB fit", "res real", "res sim"
    );
    for r in survey() {
        println!(
            "{:<5} {:<28} {:>5.1} / {:>4.1} | {:>5.2} dB {:>5.2} dB {:>6.2} dB | {:>6.2} m {:>6.2} m",
            r.name,
            r.hardware,
            r.fitted.0,
            r.fitted.1,
            r.rms_default_db,
            r.rms_own_db,
            r.rms_tskb_db,
            r.residual_real_m,
            r.residual_sim_m
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calibration_brings_the_simulated_cn0_to_the_real_station() {
        let report = compare(false);
        assert!(
            report.cn0_rms_calibrated_db < report.cn0_rms_default_db,
            "{report:?}"
        );
        assert!(report.cn0_rms_calibrated_db < 1.5, "{report:?}");
        // The same processing leaves metre-level residuals in both.
        assert!(
            report.residual_rms_real_m > 0.3 && report.residual_rms_real_m < 5.0,
            "{report:?}"
        );
        assert!(
            report.residual_rms_sim_m > 0.3 && report.residual_rms_sim_m < 5.0,
            "{report:?}"
        );
        assert!(
            (report.tracked_real - report.tracked_sim).abs() < 1.5,
            "{report:?}"
        );
    }

    #[test]
    fn every_station_is_better_with_its_own_fit() {
        let rows = survey();
        assert_eq!(rows.len(), 6);
        for r in &rows {
            assert!(r.rms_own_db < r.rms_default_db, "{r:?}");
            assert!(r.rms_own_db < 1.5, "{r:?}");
            assert!(r.residual_sim_m > 0.3 && r.residual_real_m > 0.3, "{r:?}");
        }
    }
}
