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
    SignalObservation, SignalPath, EARTH_ROTATION_RAD_S, SPEED_OF_LIGHT_M_S,
};
use rne_math::Vec3;
use std::path::Path;

/// One 5 Hz pose of the drive: GPS time of week and the reference point.
struct Pose {
    tow_s: f64,
    geodetic: Geodetic,
    /// Heading from north, clockwise, degrees.
    heading_deg: f64,
    /// Horizontal speed, m/s.
    speed_m_s: f64,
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
        if f.len() < 13 || f[..5].iter().any(|v| !v.is_finite()) {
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
            speed_m_s: f[11].hypot(f[12]),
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

/// RTK solution counts (none, single, float, fixed) and, per kind, the
/// solutions' horizontal errors and those errors over the sigma the
/// solution reported.
#[derive(Default)]
struct Tally {
    counts: [usize; 4],
    errors_m: [Vec<f64>; 4],
    normalized: [Vec<f64>; 4],
}

/// The `f` quantile of sorted `v` (NaN when empty).
fn quantile(v: &[f64], f: f64) -> f64 {
    v.get(((v.len().max(1) - 1) as f64 * f).round() as usize)
        .copied()
        .unwrap_or(f64::NAN)
}

impl Tally {
    /// Counts a solution of kind `label`; `error` is its horizontal error
    /// and reported horizontal sigma, meters, when it has a position.
    fn add(&mut self, label: SolutionLabel, error: Option<(f64, f64)>) {
        let k = label as usize;
        self.counts[k] += 1;
        if let Some((e, sigma)) = error {
            self.errors_m[k].push(e);
            if sigma.is_finite() && sigma > 0.0 {
                self.normalized[k].push(e / sigma);
            }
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
        for v in self.errors_m.iter_mut().chain(self.normalized.iter_mut()) {
            v.sort_by(f64::total_cmp);
        }
        for (label, name) in [
            (SolutionLabel::Fixed, "fixed"),
            (SolutionLabel::Float, "float"),
            (SolutionLabel::Single, "single"),
        ] {
            let (e, z) = (
                &self.errors_m[label as usize],
                &self.normalized[label as usize],
            );
            println!(
                "  {name}: horizontal error median {:.2} m, p90 {:.2} m, p99 {:.2} m; over 2 m \
                 {:.1} %; error / reported sigma median {:.2}, p90 {:.2}, over 3 {:.1} %",
                quantile(e, 0.5),
                quantile(e, 0.9),
                quantile(e, 0.99),
                100.0 * e.iter().filter(|v| **v > 2.0).count() as f64 / e.len().max(1) as f64,
                quantile(z, 0.5),
                quantile(z, 0.9),
                100.0 * z.iter().filter(|v| **v > 3.0).count() as f64 / z.len().max(1) as f64,
            );
        }
    }
}

/// Horizontal one-sigma, meters, of `solution`'s ECEF covariance at
/// `frame`'s origin (NaN when it reported none).
fn horizontal_sigma_m(frame: &rne_gnss::EnuFrame, solution: &rne_adapter_gnsspp::Solution) -> f64 {
    let c = solution.covariance_ecef_m2;
    let quad = |a: Vec3| {
        let v = [a.x, a.y, a.z];
        (0..3)
            .map(|i| (0..3).map(|j| v[i] * c[i][j] * v[j]).sum::<f64>())
            .sum::<f64>()
    };
    (quad(frame.enu_vector_to_ecef(Vec3::X)) + quad(frame.enu_vector_to_ecef(Vec3::Y))).sqrt()
}

/// `--urbannav-rtk DIR`: replays the drive in `dir` (the dataset's
/// `Shinjuku` folder) in simulation, or with `--real` runs the same RTK on
/// the drive's own RINEX, at `--rate` Hz (5, the u-blox's, by default; 1
/// matches the base's rate without holding it), with `--l1` on L1-band
/// signals only; prints the RTK solution shares and, for fixed, float and
/// single solutions, the horizontal errors and the errors over the sigma
/// each solution reported. `--real --export-solutions OUT` writes each
/// solution's kind, time and offset east and north of the reference as CSV,
/// for `urbannav_matches.py --rtk`.
pub(crate) fn run(data: &Path, dir: &Path, beidou: bool) -> Result<(), String> {
    let rate_hz = crate::flags::args()
        .skip_while(|a| a != "--rate")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .unwrap_or(5);
    let drive = Drive::load(dir, beidou, rate_hz)?;
    println!(
        "UrbanNav Shinjuku, {}: {} poses at {rate_hz} Hz over {:.0} s, {}",
        if crate::flags::args().any(|a| a == "--real") {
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
    if crate::flags::args().any(|a| a == "--real") {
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
    // `--base-km D`: the base moved toward the route's centre, D km from
    // it, along the line to the real one (at the real one's height).
    let mut base_enu_m = city.frame.ecef_to_enu(drive.base_ecef_m);
    if let Some(km) = crate::flags::args()
        .skip_while(|a| a != "--base-km")
        .nth(1)
        .and_then(|v| v.parse::<f64>().ok())
    {
        let horizontal = Vec3::new(base_enu_m.x, base_enu_m.y, 0.0);
        let moved = horizontal * (1000.0 * km / horizontal.length().max(1.0));
        base_enu_m = Vec3::new(moved.x, moved.y, base_enu_m.z);
    }
    // `--base-height H`: the base H m above the city's ground plane.
    if let Some(height) = crate::flags::args()
        .skip_while(|a| a != "--base-height")
        .nth(1)
        .and_then(|v| v.parse::<f64>().ok())
    {
        base_enu_m.z = height;
    }
    let base_ecef_m = city.frame.enu_to_ecef(base_enu_m);
    let mut gnss = RobotGnss::new(
        &drive.constellation,
        city.frame,
        receiver,
        0.5 * drive.duration_s(),
        base_enu_m,
    );
    let scene = GnssScene {
        mesh: Some(city.mesh.clone()),
        ..GnssScene::open_sky()
    };
    let (mut tally, started) = (Tally::default(), std::time::Instant::now());
    let (mut still, mut moving) = scatters();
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
        if let (Some(rover), Some(base)) = (gnss.rear_epoch(), gnss.base_epoch()) {
            if (rover.time_s - time_s).abs() < 1.0e-6 && (base.time_s - time_s).abs() < 1.0e-6 {
                let rover_ecef_m = city.frame.enu_to_ecef(rover.antenna_enu_m);
                for (scatter, active) in [
                    (&mut still, pose.speed_m_s < STILL_M_S),
                    (&mut moving, pose.speed_m_s > MOVING_M_S),
                ] {
                    scatter.add(
                        &drive.constellation,
                        drive.epoch,
                        rover,
                        rover_ecef_m,
                        base,
                        base_ecef_m,
                        active,
                    );
                }
            }
        }
        let output = outputs.first();
        let label = output.map_or(SolutionLabel::None, |o| o.label);
        let error = output.and_then(|o| o.fix.as_ref()).map(|fix| {
            let e = (fix.x_m - truth.x_m).hypot(fix.y_m - truth.y_m);
            (e, fix.horizontal_std_m)
        });
        tally.add(label, error);
    }
    tally.print(drive.poses.len(), started);
    still.print("standing still");
    moving.print("moving, 10 s windows");
    Ok(())
}

/// The two scatter measurements: within stops, and over 10 s windows
/// while the vehicle drives.
fn scatters() -> (Scatter, Scatter) {
    (
        Scatter::default(),
        Scatter {
            window_s: 10.0,
            ..Scatter::default()
        },
    )
}

/// Above this speed the vehicle counts as moving, m/s.
const MOVING_M_S: f64 = 2.0;

/// The dataset's base station is not where its RINEX header puts it: RTK
/// fixed solutions against that position sit 0.72 m west, 0.03 m south
/// and 0.06 m below the reference trajectory, the same in every
/// direction of travel (interquartile range 7 cm over 5,591 fixed epochs
/// of a forward-backward libgnss++ run). Moved by that much, ENU meters.
const BASE_HEADER_ERROR_ENU_M: Vec3 = Vec3::new(-0.72, -0.03, -0.06);

/// The base station's position corrected for its header's error.
fn corrected_base(header_ecef_m: Vec3) -> Vec3 {
    rne_gnss::EnuFrame::new(Geodetic::from_ecef(header_ecef_m))
        .enu_to_ecef(-BASE_HEADER_ERROR_ENU_M)
}

/// Below this speed the vehicle counts as standing still, m/s.
const STILL_M_S: f64 = 0.05;

/// Carrier phase and code scatter while the vehicle stands still: for
/// each satellite's L1 signal, the rover-minus-base single difference less
/// the true geometry, differenced epoch to epoch (which removes the
/// ambiguity), less the epoch's median over the satellites (the receiver
/// clocks), summed back up along each unbroken 1 Hz arc and detrended. What
/// is left is the noise and the multipath that change within a stop; the
/// constant part (the antenna's offset from the reference point, the
/// atmosphere over the baseline) goes with the trend.
#[derive(Default)]
struct Scatter {
    /// Per satellite: the open arc of (time, phase, code) residual sums.
    arcs: std::collections::BTreeMap<rne_gnss::SatelliteId, Arc>,
    /// The previous epoch's single differences, per satellite.
    previous: std::collections::BTreeMap<rne_gnss::SatelliteId, (f64, f64, f64)>,
    /// Detrended residuals, meters, with the rover's C/N0.
    phase: Vec<(f64, f64)>,
    code: Vec<(f64, f64)>,
    /// Arcs are closed (and detrended) after this long, seconds (0: only
    /// when they break or the epochs stop being active).
    window_s: f64,
}

#[derive(Default)]
struct Arc {
    samples: Vec<(f64, f64, f64, f64)>,
    phase_sum: f64,
    code_sum: f64,
}

impl Scatter {
    /// Adds one epoch of a stop. `still` false closes every arc.
    #[allow(clippy::too_many_arguments)]
    fn add(
        &mut self,
        constellation: &Constellation,
        epoch0: GnssTime,
        rover: &GnssEpoch,
        rover_ecef_m: Vec3,
        base: &GnssEpoch,
        base_ecef_m: Vec3,
        active: bool,
    ) {
        if !active {
            let ids: Vec<_> = self.arcs.keys().copied().collect();
            ids.into_iter().for_each(|id| self.close(id));
            self.previous.clear();
            return;
        }
        let t = rover.time.seconds_since(epoch0);
        let mut single = Vec::new();
        for (index, satellite) in constellation.satellites().iter().enumerate() {
            let id = satellite.id;
            let find = |e: &GnssEpoch| {
                e.observations
                    .iter()
                    .find(|o| o.id == id)
                    .and_then(|o| o.primary().cloned())
            };
            let (Some(r), Some(b)) = (find(rover), find(base)) else {
                continue;
            };
            let (Some(rp), Some(bp), Some(rc), Some(bc)) = (
                r.carrier_phase_cycles,
                b.carrier_phase_cycles,
                r.pseudorange_m,
                b.pseudorange_m,
            ) else {
                continue;
            };
            let range = |at: Vec3| {
                let mut tau = 0.07;
                let mut p = Vec3::ZERO;
                for _ in 0..2 {
                    p = constellation.position_ecef(index, epoch0, t - tau);
                    let w = EARTH_ROTATION_RAD_S * tau;
                    p = Vec3::new(
                        p.x * w.cos() + p.y * w.sin(),
                        p.y * w.cos() - p.x * w.sin(),
                        p.z,
                    );
                    tau = (p - at).length() / SPEED_OF_LIGHT_M_S;
                }
                (p - at).length()
            };
            let geometry = range(rover_ecef_m) - range(base_ecef_m);
            let lambda = r.signal.wavelength_m();
            let phase = lambda * (rp - bp) - geometry;
            let code = rc - bc - geometry;
            let broken = r.loss_of_lock || b.loss_of_lock;
            single.push((id, phase, code, r.cn0_dbhz, broken));
        }
        // Epoch-to-epoch changes, less their median (the clocks).
        let mut deltas = Vec::new();
        for &(id, phase, code, cn0, broken) in &single {
            match self.previous.get(&id) {
                Some(&(pt, pp, pc)) if !broken && t - pt < 1.5 => {
                    deltas.push((id, phase - pp, code - pc, cn0));
                }
                _ => self.close(id),
            }
        }
        let median = |mut v: Vec<f64>| {
            v.sort_by(f64::total_cmp);
            v.get(v.len() / 2).copied().unwrap_or(0.0)
        };
        let (mp, mc) = (
            median(deltas.iter().map(|d| d.1).collect()),
            median(deltas.iter().map(|d| d.2).collect()),
        );
        let mut full = Vec::new();
        if deltas.len() >= 4 {
            for (id, dp, dc, cn0) in deltas {
                let arc = self.arcs.entry(id).or_default();
                arc.phase_sum += dp - mp;
                arc.code_sum += dc - mc;
                arc.samples.push((t, arc.phase_sum, arc.code_sum, cn0));
                if self.window_s > 0.0 && t - arc.samples[0].0 >= self.window_s - 0.5 {
                    full.push(id);
                }
            }
        }
        full.into_iter().for_each(|id| self.close(id));
        self.previous = single.iter().map(|s| (s.0, (t, s.1, s.2))).collect();
    }

    fn close(&mut self, id: rne_gnss::SatelliteId) {
        let Some(arc) = self.arcs.remove(&id) else {
            return;
        };
        let n = arc.samples.len();
        if n < 10 {
            return;
        }
        // Detrend (least-squares line) each series.
        let fit = |k: usize| {
            let (st, sy) = arc
                .samples
                .iter()
                .fold((0.0, 0.0), |a, s| (a.0 + s.0, a.1 + [s.1, s.2][k]));
            let (mt, my) = (st / n as f64, sy / n as f64);
            let (sxy, sxx) = arc.samples.iter().fold((0.0, 0.0), |a, s| {
                (
                    a.0 + (s.0 - mt) * ([s.1, s.2][k] - my),
                    a.1 + (s.0 - mt).powi(2),
                )
            });
            let slope = sxy / sxx.max(1.0e-9);
            move |s: &(f64, f64, f64, f64)| [s.1, s.2][k] - my - slope * (s.0 - mt)
        };
        let (phase, code) = (fit(0), fit(1));
        for s in &arc.samples {
            self.phase.push((phase(s), s.3));
            self.code.push((code(s), s.3));
        }
    }

    fn print(mut self, what: &str) {
        let ids: Vec<_> = self.arcs.keys().copied().collect();
        ids.into_iter().for_each(|id| self.close(id));
        let spread = |v: &[(f64, f64)], lo: f64, hi: f64| {
            let mut r: Vec<f64> = v
                .iter()
                .filter(|(_, c)| (lo..hi).contains(c))
                .map(|(r, _)| *r)
                .collect();
            r.sort_by(f64::total_cmp);
            let q = |f: f64| {
                r.get(((r.len().max(1) - 1) as f64 * f) as usize)
                    .copied()
                    .unwrap_or(f64::NAN)
            };
            (r.len(), (q(0.75) - q(0.25)) / 1.349, q(0.95) - q(0.05))
        };
        println!("  {what}: L1 residuals, robust sigma (IQR/1.349) and 5-95 % width:");
        for (lo, hi) in [
            (0.0, 99.0),
            (25.0, 35.0),
            (35.0, 40.0),
            (40.0, 45.0),
            (45.0, 99.0),
        ] {
            let (n, ps, pw) = spread(&self.phase, lo, hi);
            let (_, cs, cw) = spread(&self.code, lo, hi);
            println!(
                "    C/N0 {lo:>2.0}-{hi:<2.0} dB-Hz: {n:>6} samples; phase {:.1} mm ({:.0} mm), code {:.2} m ({:.1} m)",
                1000.0 * ps,
                1000.0 * pw,
                cs,
                cw
            );
        }
    }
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
            // LLI bit 1: the half-cycle ambiguity is not resolved yet; such
            // a phase cannot take an integer ambiguity, so it is left out.
            let lli = file.lli(record, &format!("L{code}"));
            signal.carrier_phase_cycles = value('L')
                .filter(|_| doppler.is_some() && lli & 2 == 0)
                .map(|l| l - doppler.unwrap_or(0.0) * dt);
            signal.doppler_hz = doppler;
            signal.loss_of_lock = lli & 1 != 0;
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
    crate::flags::args()
        .skip_while(|a| a != "--base-hold")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.0)
}

/// `--l1`: L1-band signals only, in the simulation and on the real data.
fn single_frequency() -> bool {
    crate::flags::args().any(|a| a == "--l1")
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
    let base_ecef_m = corrected_base(drive.base_ecef_m);
    rtk.set_base_position(base_ecef_m)
        .map_err(|e| format!("{e:?}"))?;
    let systems: Vec<GnssSystem> = drive
        .constellation
        .satellites()
        .iter()
        .map(|s| s.id.system)
        .collect();
    let frame = rne_gnss::EnuFrame::new(Geodetic::from_ecef(drive.base_ecef_m));
    let (mut tally, started) = (Tally::default(), std::time::Instant::now());
    let (mut still, mut moving) = scatters();
    let mut exported = String::from("kind,tow_s,dx,dy,sigma\n");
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
        let rover_obs = to_epoch(&rover, rover_epoch, true, at, &systems);
        let base_obs = to_epoch(&base, base_epoch, false, at, &systems);
        for (scatter, active) in [
            (&mut still, pose.speed_m_s < STILL_M_S),
            (&mut moving, pose.speed_m_s > MOVING_M_S),
        ] {
            scatter.add(
                &drive.constellation,
                drive.epoch,
                &rover_obs,
                pose.geodetic.to_ecef(),
                &base_obs,
                base_ecef_m,
                active,
            );
        }
        let solution = rtk.process(&rover_obs, None, &base_obs, Some(base_ecef_m), &navigation);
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
        let error = (fix.x - truth.x).hypot(fix.y - truth.y);
        let sigma = horizontal_sigma_m(&frame, &solution);
        tally.add(label, Some((error, sigma)));
        let kind = ["none", "single", "float", "fixed"][label as usize];
        let (east, north) = (fix.x - truth.x, fix.y - truth.y);
        exported += &format!("{kind},{:.2},{east:.4},{north:.4},{sigma:.4}\n", pose.tow_s);
    }
    tally.print(drive.poses.len(), started);
    if let Some(out) = crate::flags::args()
        .skip_while(|a| a != "--export-solutions")
        .nth(1)
    {
        std::fs::write(&out, exported).map_err(|e| format!("{out}: {e}"))?;
    }
    still.print("standing still");
    moving.print("moving, 10 s windows");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scatter_removes_ambiguities_clocks_and_geometry() {
        // A still rover and a base 10 km apart see every GPS satellite with
        // exact phases plus an integer ambiguity and a jumping clock: the
        // residuals are zero but for a 2 mm wobble put on one satellite.
        let constellation = Constellation::gps_nominal();
        let epoch0 = GnssTime::new(2032, 281_275.0);
        let frame = rne_gnss::EnuFrame::new(Geodetic::from_degrees(35.69, 139.69, 40.0));
        let (rover_m, base_m) = (
            frame.enu_to_ecef(Vec3::ZERO),
            frame.enu_to_ecef(Vec3::new(10_000.0, 0.0, 0.0)),
        );
        let wobbled = (0..constellation.len()).find(|&i| {
            frame
                .ecef_to_enu(constellation.position_ecef(i, epoch0, 0.0))
                .z
                > 0.0
        });
        let epoch_at = |t: f64, at: Vec3, clock_m: f64, wobble: bool| {
            let observations = constellation
                .satellites()
                .iter()
                .enumerate()
                .filter_map(|(index, satellite)| {
                    let mut tau = 0.07;
                    let mut p = Vec3::ZERO;
                    for _ in 0..2 {
                        p = constellation.position_ecef(index, epoch0, t - tau);
                        let w = EARTH_ROTATION_RAD_S * tau;
                        p = Vec3::new(
                            p.x * w.cos() + p.y * w.sin(),
                            p.y * w.cos() - p.x * w.sin(),
                            p.z,
                        );
                        tau = (p - at).length() / SPEED_OF_LIGHT_M_S;
                    }
                    let up = (frame.ecef_to_enu(p)).z > 0.0;
                    up.then(|| {
                        let range = (p - at).length()
                            + clock_m
                            + if wobble && Some(index) == wobbled {
                                0.002 * (t * 1.3).sin()
                            } else {
                                0.0
                            };
                        let kind = SignalKind::GpsL1Ca;
                        let mut signal =
                            SignalObservation::untracked(kind, SignalPath::LineOfSight);
                        signal.cn0_dbhz = 45.0;
                        signal.pseudorange_m = Some(range);
                        signal.carrier_phase_cycles =
                            Some(range / kind.wavelength_m() + f64::from(index as u32) * 1_000.0);
                        SatelliteObservation {
                            id: satellite.id,
                            azimuth_rad: 0.0,
                            elevation_rad: 0.0,
                            satellite_ecef_m: p,
                            relativistic_correction_m: 0.0,
                            satellite_clock_m: 0.0,
                            signals: vec![signal],
                        }
                    })
                })
                .collect();
            GnssEpoch {
                time_s: t,
                time: epoch0.add_seconds(t),
                antenna_enu_m: Vec3::ZERO,
                observations,
            }
        };
        let mut scatter = Scatter::default();
        for k in 0..60 {
            let t = f64::from(k);
            let rover = epoch_at(t, rover_m, 300.0 * (t * 0.7).sin(), true);
            let base = epoch_at(t, base_m, -50.0 * t, false);
            scatter.add(&constellation, epoch0, &rover, rover_m, &base, base_m, true);
        }
        scatter.add(
            &constellation,
            epoch0,
            &epoch_at(60.0, rover_m, 0.0, false),
            rover_m,
            &epoch_at(60.0, base_m, 0.0, false),
            base_m,
            false,
        );
        assert!(scatter.phase.len() > 300, "{}", scatter.phase.len());
        let largest = scatter
            .phase
            .iter()
            .map(|(r, _)| r.abs())
            .fold(0.0, f64::max);
        assert!(largest < 0.004, "{largest}");
        assert!(largest > 0.001, "{largest}");
    }

    #[test]
    fn reads_the_5_hz_poses_and_the_base_position() {
        let dir = std::env::temp_dir().join(format!("rne_urbannav_rtk_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let reference = dir.join("reference.csv");
        std::fs::write(
            &reference,
            "GPS TOW (s), GPS Week, Latitude (deg), Longitude (deg), Ellipsoid Height (m), X, Y, Z, Roll, Pitch, Heading\n\
             281275.10, 2032, 35.687, 139.692, 80.27, 0, 0, 0, 0, 0, 258.8, 0.5, 0\n\
             281275.20, 2032, 35.687, 139.692, 80.27, 0, 0, 0, 0, 0, 258.9, 0.5, 0\n\
             281275.30, 2032, 35.687, 139.692, 80.27, 0, 0, 0, 0, 0, 259.0, 0.5, 0\n\
             281275.40, 2032, 35.687, 139.692, 80.27, 0, 0, 0, 0, 0, 259.1, 0.5, 0\n",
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
