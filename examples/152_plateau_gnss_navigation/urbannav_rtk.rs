//! `--urbannav-rtk DIR`: the simulated GNSS replayed along the UrbanNav
//! Tokyo Shinjuku drive.
//!
//! The robot's GNSS pipeline (two antennas, a base station, libgnss++ RTK)
//! is driven along the drive's reference trajectory (`reference.csv`, its
//! 10 Hz Applanix solution, taken at 5 Hz as the u-blox measured) under
//! the sky of that morning (the broadcast ephemerides in `base.nav`), with
//! the base station where the dataset's was (`base_trimble.obs`, about
//! 9 km away), through the PLATEAU model of the same streets. The share of
//! the time RTK is fixed, and how far the fixed solutions are off, can then
//! be set against libgnss++ on the drive's own RINEX (see the README).

use crate::gnss::{RobotGnss, SolutionLabel, LEVER_ARMS_M};
use rne_adapter_gnsspp::{Navigation, Rtk, SolutionStatus};
use rne_gnss::Geodetic;
use rne_gnss::{
    BodyPose, Constellation, GnssEpoch, GnssScene, GnssSystem, GnssTime, NavigationMessage,
    ObservationEpoch, RinexNavigation, RinexObservations, SatelliteObservation, SignalKind,
    SignalObservation, SignalPath,
};
use rne_math::Vec3;
use std::path::Path;

/// One 5 Hz pose of the drive: GPS time of week and the reference point.
struct Pose {
    tow_s: f64,
    geodetic: Geodetic,
    /// Heading from north, clockwise, degrees.
    heading_deg: f64,
}

fn read_reference(path: &Path, rate_hz: u32) -> Result<Vec<Pose>, String> {
    let stride = i64::from(10 / rate_hz.clamp(1, 10));
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut poses = Vec::new();
    for line in text.lines().skip(1) {
        let f: Vec<f64> = line
            .split(',')
            .map(|v| v.trim().parse().unwrap_or(f64::NAN))
            .collect();
        if f.len() < 11 || f[..5].iter().any(|v| !v.is_finite()) {
            continue;
        }
        // The u-blox measured at 5 Hz, on even tenths of a second.
        if (f[0] * 10.0).round() as i64 % stride != 0 {
            continue;
        }
        poses.push(Pose {
            tow_s: f[0],
            geodetic: Geodetic::from_degrees(f[2], f[3], f[4]),
            heading_deg: f[10],
        });
    }
    Ok(poses)
}

/// The base station's position from its RINEX header.
fn base_position(path: &Path) -> Result<Vec3, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let line = text
        .lines()
        .find(|l| l.contains("APPROX POSITION XYZ"))
        .ok_or_else(|| format!("{}: no APPROX POSITION XYZ", path.display()))?;
    let v: Vec<f64> = line[..60]
        .split_whitespace()
        .filter_map(|v| v.parse().ok())
        .collect();
    match v[..] {
        [x, y, z] => Ok(Vec3::new(x, y, z)),
        _ => Err(format!("{}: bad APPROX POSITION XYZ", path.display())),
    }
}

/// What both replays share: the drive's poses, its sky and its base.
struct Drive {
    poses: Vec<Pose>,
    /// GPS time of week of simulation time zero.
    start_s: f64,
    /// GPS time of simulation time zero.
    epoch: GnssTime,
    navigation: RinexNavigation,
    constellation: Constellation,
    base_ecef_m: Vec3,
    rate_hz: u32,
}

impl Drive {
    fn load(dir: &Path, beidou: bool, rate_hz: u32) -> Result<Self, String> {
        let poses = read_reference(&dir.join("reference.csv"), rate_hz)?;
        let (Some(first), Some(last)) = (poses.first(), poses.last()) else {
            return Err("reference.csv has no poses".to_string());
        };
        let nav_path = dir.join("base.nav");
        let nav_text = std::fs::read_to_string(&nav_path)
            .map_err(|e| format!("{}: {e}", nav_path.display()))?;
        let navigation =
            rne_gnss::parse_rinex3_navigation(&nav_text).map_err(|e| format!("{e:?}"))?;
        // Simulation time zero: the first pose's whole second, on Wednesday
        // 19 December 2018 (day 3 of GPS week 2032).
        let start_s = first.tow_s.floor();
        let of_day = (start_s - 3.0 * 86_400.0) as u32;
        let epoch = rne_gnss::gnss_time_from_calendar(
            GnssSystem::Gps,
            2018,
            12,
            19,
            of_day / 3600,
            of_day / 60 % 60,
            f64::from(of_day % 60),
        );
        let mut systems = vec![GnssSystem::Gps, GnssSystem::Galileo, GnssSystem::Qzss];
        if beidou {
            systems.push(GnssSystem::BeiDou);
        }
        let middle = epoch.add_seconds(0.5 * (last.tow_s - start_s));
        let constellation = navigation.constellation_at(middle, &systems);
        Ok(Self {
            base_ecef_m: base_position(&dir.join("base_trimble.obs"))?,
            poses,
            start_s,
            epoch,
            navigation,
            constellation,
            rate_hz,
        })
    }

    fn duration_s(&self) -> f64 {
        self.poses.last().map_or(0.0, |p| p.tow_s) - self.start_s
    }

    fn rtk_navigation(&self) -> Result<Navigation, String> {
        Navigation::new(&NavigationMessage::from_constellation(
            &self.constellation,
            self.epoch,
            0.5 * self.duration_s(),
            self.navigation.gps_klobuchar.unwrap_or_default(),
        ))
        .map_err(|e| format!("{e:?}"))
    }
}

/// RTK solution counts (none, single, float, fixed) and the fixed
/// solutions' horizontal errors.
#[derive(Default)]
struct Tally {
    counts: [usize; 4],
    fixed_errors_m: Vec<f64>,
}

impl Tally {
    fn add(&mut self, label: SolutionLabel, fixed_error_m: Option<f64>) {
        self.counts[label as usize] += 1;
        if label == SolutionLabel::Fixed {
            self.fixed_errors_m.extend(fixed_error_m);
        }
    }

    fn print(mut self, poses: usize, started: std::time::Instant) {
        let n = poses.max(1) as f64;
        let share = |l: SolutionLabel| 100.0 * self.counts[l as usize] as f64 / n;
        println!(
            "  RTK fixed {:.1} %, float {:.1} %, single {:.1} %, none {:.1} % of the {poses} poses \
             ({:.0} s)",
            share(SolutionLabel::Fixed),
            share(SolutionLabel::Float),
            share(SolutionLabel::Single),
            share(SolutionLabel::None),
            started.elapsed().as_secs_f64()
        );
        let e = &mut self.fixed_errors_m;
        e.sort_by(f64::total_cmp);
        let q = |f: f64| {
            e.get(((e.len().max(1) - 1) as f64 * f).round() as usize)
                .copied()
                .unwrap_or(f64::NAN)
        };
        println!(
            "  fixed: horizontal error median {:.2} m, p90 {:.2} m, p99 {:.2} m; over 2 m {:.1} %",
            q(0.5),
            q(0.9),
            q(0.99),
            100.0 * e.iter().filter(|v| **v > 2.0).count() as f64 / e.len().max(1) as f64
        );
    }
}

/// `--urbannav-rtk DIR`: replays the drive in `dir` (the dataset's
/// `Shinjuku` folder) in simulation, or with `--real` runs the same RTK on
/// the drive's own RINEX, at `--rate` Hz (5, the u-blox's, by default; 1
/// matches the base's rate without holding it), with `--l1` on L1-band
/// signals only; prints the RTK solution shares and the fixed solutions'
/// errors.
pub(crate) fn run(data: &Path, dir: &Path, beidou: bool) -> Result<(), String> {
    let rate_hz = std::env::args()
        .skip_while(|a| a != "--rate")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .unwrap_or(5);
    let drive = Drive::load(dir, beidou, rate_hz)?;
    println!(
        "UrbanNav Shinjuku, {}: {} poses at {rate_hz} Hz over {:.0} s, {}",
        if std::env::args().any(|a| a == "--real") {
            "the drive's own RINEX"
        } else {
            "simulated"
        },
        drive.poses.len(),
        drive.duration_s(),
        if beidou {
            "GPS, Galileo, QZSS, BeiDou"
        } else {
            "GPS, Galileo, QZSS"
        },
    );
    if std::env::args().any(|a| a == "--real") {
        return run_real(&drive, dir);
    }
    let city = crate::urbannav::load_city(data)?;
    run_simulated(&drive, &city)
}

fn run_simulated(drive: &Drive, city: &crate::plateau::PlateauCity) -> Result<(), String> {
    let mut receiver = crate::nav::receiver_config();
    receiver.epoch = drive.epoch;
    receiver.update_rate_hz = f64::from(drive.rate_hz);
    receiver.dual_frequency = !single_frequency();
    receiver.atmosphere.klobuchar = drive.navigation.gps_klobuchar.unwrap_or_default();
    let mut gnss = RobotGnss::new(
        &drive.constellation,
        city.frame,
        receiver,
        0.5 * drive.duration_s(),
        city.frame.ecef_to_enu(drive.base_ecef_m),
    );
    let scene = GnssScene {
        mesh: Some(city.mesh.clone()),
        ..GnssScene::open_sky()
    };
    let (mut tally, started) = (Tally::default(), std::time::Instant::now());
    for pose in &drive.poses {
        let antenna = city.frame.ecef_to_enu(pose.geodetic.to_ecef());
        let yaw = (90.0 - pose.heading_deg).to_radians();
        // The rear antenna (the RTK rover) at the reference point.
        let rear = LEVER_ARMS_M[1];
        let truth = BodyPose {
            x_m: antenna.x - rear.x * yaw.cos() + rear.y * yaw.sin(),
            y_m: antenna.y - rear.x * yaw.sin() - rear.y * yaw.cos(),
            z_m: antenna.z - rear.z,
            yaw_rad: yaw,
        };
        let time_s = pose.tow_s - drive.start_s;
        let outputs = gnss.step(&scene, None, &drive.constellation, truth, truth, time_s);
        let output = outputs.first();
        let label = output.map_or(SolutionLabel::None, |o| o.label);
        let error = output
            .and_then(|o| o.fix.as_ref())
            .map(|fix| (fix.x_m - truth.x_m).hypot(fix.y_m - truth.y_m));
        tally.add(label, error);
    }
    tally.print(drive.poses.len(), started);
    Ok(())
}

/// The signals both receivers of the drive share with the simulation's
/// signal set, and their RINEX code attributes (rover, base): GPS and QZSS
/// L1 C/A and L2C, Galileo E1, BeiDou B1I (the second Galileo and BeiDou
/// frequencies the receivers tracked, E5b and B2I, are not simulated).
const SIGNALS: [(GnssSystem, SignalKind, &str, &str); 6] = [
    (GnssSystem::Gps, SignalKind::GpsL1Ca, "1C", "1C"),
    (GnssSystem::Gps, SignalKind::GpsL2C, "2L", "2X"),
    (GnssSystem::Qzss, SignalKind::QzsL1Ca, "1C", "1C"),
    (GnssSystem::Qzss, SignalKind::QzsL2C, "2L", "2X"),
    (GnssSystem::Galileo, SignalKind::GalE1, "1C", "1X"),
    (GnssSystem::BeiDou, SignalKind::BdsB1I, "1I", "1I"),
];

/// One RINEX epoch as a [`GnssEpoch`] at GPS time `at`: the observations
/// are moved from the epoch's own time to `at` along their Doppler (the
/// rover and base tags differ by 2 ms).
fn to_epoch(
    file: &RinexObservations,
    epoch: &ObservationEpoch,
    rover: bool,
    at: GnssTime,
    systems: &[GnssSystem],
) -> GnssEpoch {
    let dt = at.seconds_since(epoch.time);
    let mut observations = Vec::new();
    for record in &epoch.satellites {
        if !systems.contains(&record.id.system) {
            continue;
        }
        let mut signals = Vec::new();
        for (system, kind, rover_code, base_code) in SIGNALS {
            if system != record.id.system || (single_frequency() && !kind.is_primary()) {
                continue;
            }
            let code = if rover { rover_code } else { base_code };
            let value = |t: char| file.value(record, &format!("{t}{code}"));
            let (Some(pseudorange), Some(cn0)) = (value('C'), value('S')) else {
                continue;
            };
            let doppler = value('D');
            let range_rate = -doppler.unwrap_or(0.0) * kind.wavelength_m();
            let mut signal = SignalObservation::untracked(kind, SignalPath::LineOfSight);
            signal.cn0_dbhz = cn0;
            signal.pseudorange_m = Some(pseudorange + range_rate * dt);
            signal.carrier_phase_cycles = value('L')
                .filter(|_| doppler.is_some())
                .map(|l| l - doppler.unwrap_or(0.0) * dt);
            signal.doppler_hz = doppler;
            signal.loss_of_lock = file.lli(record, &format!("L{code}")) & 1 != 0;
            signals.push(signal);
        }
        if signals.is_empty() {
            continue;
        }
        observations.push(SatelliteObservation {
            id: record.id,
            azimuth_rad: 0.0,
            elevation_rad: 0.0,
            satellite_ecef_m: Vec3::ZERO,
            relativistic_correction_m: 0.0,
            satellite_clock_m: 0.0,
            signals,
        });
    }
    observations.sort_by_key(|o| o.id);
    GnssEpoch {
        time_s: 0.0,
        time: at,
        antenna_enu_m: Vec3::ZERO,
        observations,
    }
}

/// `--base-hold S`: use a base epoch up to `S` seconds old, its
/// observations moved to the rover's time along their Doppler (0: only the
/// base epoch of the same second).
fn base_hold_s() -> f64 {
    std::env::args()
        .skip_while(|a| a != "--base-hold")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.0)
}

/// `--l1`: L1-band signals only, in the simulation and on the real data.
fn single_frequency() -> bool {
    std::env::args().any(|a| a == "--l1")
}

fn read_observations(path: &Path) -> Result<RinexObservations, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    rne_gnss::parse_rinex3_observation(&text).map_err(|e| format!("{}: {e:?}", path.display()))
}

fn run_real(drive: &Drive, dir: &Path) -> Result<(), String> {
    let rover = read_observations(&dir.join("rover_ublox.obs"))?;
    let base = read_observations(&dir.join("base_trimble.obs"))?;
    let navigation = drive.rtk_navigation()?;
    let mut rtk =
        Rtk::with_config(&crate::gnss::rover_rtk_config()).map_err(|e| format!("{e:?}"))?;
    rtk.set_base_position(drive.base_ecef_m)
        .map_err(|e| format!("{e:?}"))?;
    let systems: Vec<GnssSystem> = drive
        .constellation
        .satellites()
        .iter()
        .map(|s| s.id.system)
        .collect();
    let frame = rne_gnss::EnuFrame::new(Geodetic::from_ecef(drive.base_ecef_m));
    let (mut tally, started) = (Tally::default(), std::time::Instant::now());
    let mut base_index = 0;
    for pose in &drive.poses {
        // The rover epoch of this pose (2 ms after it) and the base epoch of
        // the same whole second, if both were recorded.
        let wanted = drive.epoch.add_seconds(pose.tow_s - drive.start_s);
        let rover_epoch = rover
            .epochs
            .binary_search_by(|e| e.time.seconds_since(wanted).total_cmp(&0.0))
            .unwrap_or_else(|i| i);
        let rover_epoch = [rover_epoch.saturating_sub(1), rover_epoch]
            .into_iter()
            .filter_map(|i| rover.epochs.get(i))
            .find(|e| e.time.seconds_since(wanted).abs() < 0.05);
        while base
            .epochs
            .get(base_index + 1)
            .is_some_and(|e| e.time.seconds_since(wanted) <= 0.05)
        {
            base_index += 1;
        }
        let base_epoch = base
            .epochs
            .get(base_index)
            .filter(|e| e.time.seconds_since(wanted).abs() < 0.05 + base_hold_s());
        let (Some(rover_epoch), Some(base_epoch)) = (rover_epoch, base_epoch) else {
            tally.add(SolutionLabel::None, None);
            continue;
        };
        let at = rover_epoch.time;
        let solution = rtk.process(
            &to_epoch(&rover, rover_epoch, true, at, &systems),
            None,
            &to_epoch(&base, base_epoch, false, at, &systems),
            Some(drive.base_ecef_m),
            &navigation,
        );
        let Ok(solution) = solution else {
            tally.add(SolutionLabel::None, None);
            continue;
        };
        let label = match solution.status {
            SolutionStatus::Fixed => SolutionLabel::Fixed,
            SolutionStatus::Float => SolutionLabel::Float,
            s if s.has_position() => SolutionLabel::Single,
            _ => SolutionLabel::None,
        };
        let truth = frame.ecef_to_enu(pose.geodetic.to_ecef());
        let fix = frame.ecef_to_enu(solution.position_ecef_m);
        tally.add(label, Some((fix.x - truth.x).hypot(fix.y - truth.y)));
    }
    tally.print(drive.poses.len(), started);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_5_hz_poses_and_the_base_position() {
        let dir = std::env::temp_dir().join(format!("rne_urbannav_rtk_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let reference = dir.join("reference.csv");
        std::fs::write(
            &reference,
            "GPS TOW (s), GPS Week, Latitude (deg), Longitude (deg), Ellipsoid Height (m), X, Y, Z, Roll, Pitch, Heading\n\
             281275.10, 2032, 35.687, 139.692, 80.27, 0, 0, 0, 0, 0, 258.8\n\
             281275.20, 2032, 35.687, 139.692, 80.27, 0, 0, 0, 0, 0, 258.9\n\
             281275.30, 2032, 35.687, 139.692, 80.27, 0, 0, 0, 0, 0, 259.0\n\
             281275.40, 2032, 35.687, 139.692, 80.27, 0, 0, 0, 0, 0, 259.1\n",
        )
        .unwrap();
        let poses = read_reference(&reference, 5).unwrap();
        assert_eq!(poses.len(), 2);
        assert!((poses[0].tow_s - 281_275.2).abs() < 1.0e-9);
        assert!((poses[1].heading_deg - 259.1).abs() < 1.0e-9);
        let base = dir.join("base.obs");
        std::fs::write(
            &base,
            " -3961904.4341  3348994.2660  3698211.7067                  APPROX POSITION XYZ \n",
        )
        .unwrap();
        let position = base_position(&base).unwrap();
        assert!((position.x + 3_961_904.4341).abs() < 1.0e-6);
        assert!((position.z - 3_698_211.7067).abs() < 1.0e-6);
        std::fs::remove_dir_all(&dir).ok();
    }
}
