//! Example 165: the real GNSS sky from open IGS broadcast ephemerides.
//!
//! The simulation's nominal constellations are idealised slot layouts. This
//! example loads a real IGS merged broadcast navigation file (an excerpt of
//! `BRDC00IGS_R_20263300000_01D_MN.rnx`, 2026-11-26 02:00-04:00 GPS time,
//! CC BY 4.0), builds the real GPS + Galileo + QZSS + BeiDou sky over
//! Tsukuba at 03:00, takes the published Klobuchar coefficients, and runs
//! the same receiver in open sky and in a 20 m wide street canyon of 40 m
//! buildings, against the nominal constellation for comparison.
//!
//! Run: `cargo run -p real_sky_gnss --example 165_real_sky_gnss [-- --smoke]`

use rne_gnss::{
    gnss_time_from_calendar, parse_rinex3_navigation, AtmosphereConfig, Constellation, EnuFrame,
    FixStatus, Geodetic, GnssReceiver, GnssScene, GnssSystem, ReceiverConfig, SceneBox, SignalPath,
    SurfaceMaterial,
};
use rne_math::Vec3;

const BRDC: &str = include_str!("../../assets/gnss/brdc_20261126_0204.rnx");
const SYSTEMS: [GnssSystem; 4] = [
    GnssSystem::Gps,
    GnssSystem::Galileo,
    GnssSystem::Qzss,
    GnssSystem::BeiDou,
];

/// Statistics of one run.
#[derive(Clone, Debug, PartialEq)]
struct RunStats {
    /// Mean number of satellites above the mask.
    above_mask: f64,
    /// Mean number with a direct line of sight.
    line_of_sight: f64,
    /// Mean number tracked through reflections or diffraction only.
    nlos: f64,
    /// Fraction of epochs with a fix.
    availability: f64,
    /// Mean HDOP over fixes.
    hdop: f64,
    /// 50th and 95th percentile horizontal errors in meters.
    horizontal_p50_m: f64,
    horizontal_p95_m: f64,
}

fn street_canyon() -> GnssScene {
    // A north-south street: 20 m wide, 40 m buildings on both sides.
    let mut scene = GnssScene::open_sky();
    for (x0, x1) in [(-40.0, -10.0), (10.0, 40.0)] {
        for y in [-150.0, -50.0, 50.0] {
            scene.add_box(SceneBox::building(
                x0,
                y + 2.0,
                x1,
                y + 98.0,
                40.0,
                SurfaceMaterial::GLASS,
            ));
        }
    }
    scene
}

fn run(
    scene: &GnssScene,
    constellation: &Constellation,
    config: ReceiverConfig,
    frame: &EnuFrame,
    duration_s: f64,
) -> RunStats {
    let mut receiver = GnssReceiver::new(config).expect("valid receiver config");
    let antenna = Vec3::new(0.0, 0.0, 1.5);
    let (mut above, mut los, mut nlos, mut epochs) = (0.0, 0.0, 0.0, 0usize);
    let (mut hdop, mut errors) = (0.0, Vec::new());
    let mut fixes = 0usize;
    let steps = (duration_s * config.update_rate_hz).round() as usize;
    for step in 0..=steps {
        let t = step as f64 / config.update_rate_hz;
        let epoch = receiver.observe(scene, constellation, frame, antenna, t);
        let fix = receiver.solve(&epoch, frame);
        epochs += 1;
        for satellite in &epoch.observations {
            let Some(primary) = satellite.signals.first() else {
                continue;
            };
            match primary.path {
                SignalPath::BelowMask => {}
                SignalPath::LineOfSight | SignalPath::LineOfSightMultipath => {
                    above += 1.0;
                    los += 1.0;
                }
                SignalPath::NonLineOfSight | SignalPath::Diffracted => {
                    above += 1.0;
                    nlos += 1.0;
                }
                _ => above += 1.0,
            }
        }
        if fix.status != FixStatus::NoFix {
            fixes += 1;
            hdop += fix.dop.hdop;
            let e = fix.position_enu_m - antenna;
            errors.push(e.x.hypot(e.y));
        }
    }
    errors.sort_by(f64::total_cmp);
    let pct = |p: f64| {
        if errors.is_empty() {
            f64::NAN
        } else {
            errors[((errors.len() - 1) as f64 * p).round() as usize]
        }
    };
    let n = epochs as f64;
    RunStats {
        above_mask: above / n,
        line_of_sight: los / n,
        nlos: nlos / n,
        availability: fixes as f64 / n,
        hdop: if fixes > 0 {
            hdop / fixes as f64
        } else {
            f64::NAN
        },
        horizontal_p50_m: pct(0.5),
        horizontal_p95_m: pct(0.95),
    }
}

fn sky(constellation: &Constellation, frame: &EnuFrame) -> Vec<String> {
    let receiver = frame.enu_to_ecef(Vec3::ZERO);
    let mut rows = Vec::new();
    for satellite in constellation.satellites() {
        let d =
            frame.ecef_vector_to_enu((satellite.orbit.position_ecef(0.0) - receiver).normalize());
        let elevation = d.z.asin().to_degrees();
        if elevation > 10.0 {
            let azimuth = d.x.atan2(d.y).to_degrees().rem_euclid(360.0);
            rows.push(format!(
                "{} az {azimuth:5.1} el {elevation:4.1}",
                satellite.id
            ));
        }
    }
    rows
}

fn main() {
    let smoke = std::env::args().any(|a| a == "--smoke");
    let duration_s = if smoke { 20.0 } else { 600.0 };
    let nav = parse_rinex3_navigation(BRDC).expect("bundled RINEX parses");
    let epoch = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 26, 3, 0, 0.0);
    let frame = EnuFrame::new(Geodetic::from_degrees(36.0827, 140.0763, 30.0));

    let real = nav.constellation_at(epoch, &SYSTEMS);
    let nominal = Constellation::gps_galileo_qzss_beidou_nominal();
    let real_config = ReceiverConfig {
        epoch,
        atmosphere: AtmosphereConfig {
            klobuchar: nav.gps_klobuchar.unwrap_or_default(),
            ..AtmosphereConfig::default()
        },
        ..ReceiverConfig::default()
    };
    let nominal_config = ReceiverConfig {
        epoch,
        ..ReceiverConfig::default()
    };

    println!(
        "IGS broadcast ephemerides: {} records, {} satellites; real sky has {} satellites ({} nominal)",
        nav.ephemerides.len(),
        nav.satellites().len(),
        real.len(),
        nominal.len()
    );
    let rows = sky(&real, &frame);
    println!(
        "Above 10 deg over Tsukuba at 2026-11-26 03:00 GPST: {}",
        rows.len()
    );
    if !smoke {
        for row in &rows {
            println!("  {row}");
        }
    }

    let canyon = street_canyon();
    println!(
        "\n{:<22} {:>6} {:>6} {:>6} {:>7} {:>6} {:>8} {:>8}",
        "scenario", "above", "LOS", "NLOS", "avail", "HDOP", "p50 [m]", "p95 [m]"
    );
    for (name, scene, constellation, config) in [
        (
            "open sky / nominal",
            GnssScene::open_sky(),
            &nominal,
            nominal_config,
        ),
        ("open sky / real", GnssScene::open_sky(), &real, real_config),
        ("canyon / nominal", canyon.clone(), &nominal, nominal_config),
        ("canyon / real", canyon.clone(), &real, real_config),
    ] {
        let s = run(&scene, constellation, config, &frame, duration_s);
        println!(
            "{name:<22} {:>6.1} {:>6.1} {:>6.1} {:>6.0}% {:>6.2} {:>8.2} {:>8.2}",
            s.above_mask,
            s.line_of_sight,
            s.nlos,
            100.0 * s.availability,
            s.hdop,
            s.horizontal_p50_m,
            s.horizontal_p95_m
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn real_sky_runs_and_the_canyon_hurts() {
        let nav = parse_rinex3_navigation(BRDC).unwrap();
        let epoch = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 26, 3, 0, 0.0);
        let frame = EnuFrame::new(Geodetic::from_degrees(36.0827, 140.0763, 30.0));
        let real = nav.constellation_at(epoch, &SYSTEMS);
        assert!(real.len() > 80, "{}", real.len());
        let config = ReceiverConfig {
            epoch,
            ..ReceiverConfig::default()
        };
        let open = run(&GnssScene::open_sky(), &real, config, &frame, 10.0);
        let canyon = run(&street_canyon(), &real, config, &frame, 10.0);
        assert!(open.above_mask > 25.0, "{open:?}");
        assert!(
            open.availability > 0.99 && open.horizontal_p95_m < 10.0,
            "{open:?}"
        );
        assert!(canyon.line_of_sight < open.line_of_sight, "{canyon:?}");
        assert!(canyon.nlos > 0.0, "{canyon:?}");
    }
}
