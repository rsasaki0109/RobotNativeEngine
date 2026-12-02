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
use rne_gnss::{BodyPose, Geodetic, GnssScene, GnssSystem};
use rne_math::Vec3;
use std::path::Path;

/// One 5 Hz pose of the drive: GPS time of week and the reference point.
struct Pose {
    tow_s: f64,
    geodetic: Geodetic,
    /// Heading from north, clockwise, degrees.
    heading_deg: f64,
}

fn read_reference(path: &Path) -> Result<Vec<Pose>, String> {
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
        // The u-blox measured at 5 Hz: every other tenth of a second.
        if (f[0] * 10.0).round() as i64 % 2 != 0 {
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

/// Replays the drive in `dir` (the dataset's `Shinjuku` folder) and prints
/// the RTK solution shares and the fixed solutions' errors.
pub(crate) fn run(data: &Path, dir: &Path, beidou: bool) -> Result<(), String> {
    let city = crate::urbannav::load_city(data)?;
    let poses = read_reference(&dir.join("reference.csv"))?;
    let (Some(first), Some(last)) = (poses.first(), poses.last()) else {
        return Err("reference.csv has no poses".to_string());
    };
    let nav_path = dir.join("base.nav");
    let nav_text =
        std::fs::read_to_string(&nav_path).map_err(|e| format!("{}: {e}", nav_path.display()))?;
    let navigation = rne_gnss::parse_rinex3_navigation(&nav_text).map_err(|e| format!("{e:?}"))?;
    // Simulation time zero is the start of the GPS week's day 3 (the
    // drive was on Wednesday 19 December 2018) plus the first pose's
    // second of that day.
    let day_s = 3.0 * 86_400.0;
    let start_s = first.tow_s.floor();
    let of_day = (start_s - day_s) as u32;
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
    let mut receiver = crate::nav::receiver_config();
    receiver.epoch = epoch;
    receiver.atmosphere.klobuchar = navigation.gps_klobuchar.unwrap_or_default();
    let base_enu_m = city
        .frame
        .ecef_to_enu(base_position(&dir.join("base_trimble.obs"))?);
    let mut gnss = RobotGnss::new(
        &constellation,
        city.frame,
        receiver,
        0.5 * (last.tow_s - start_s),
        base_enu_m,
    );
    let scene = GnssScene {
        mesh: Some(city.mesh.clone()),
        ..GnssScene::open_sky()
    };
    println!(
        "UrbanNav Shinjuku replay: {} poses at 5 Hz over {:.0} s, {}; base {:.1} km away",
        poses.len(),
        last.tow_s - first.tow_s,
        if beidou {
            "GPS, Galileo, QZSS, BeiDou"
        } else {
            "GPS, Galileo, QZSS"
        },
        Vec3::new(base_enu_m.x, base_enu_m.y, 0.0).length() / 1000.0
    );
    let (mut counts, mut fixed_errors) = ([0_usize; 4], Vec::new());
    let started = std::time::Instant::now();
    for pose in &poses {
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
        let outputs = gnss.step(
            &scene,
            None,
            &constellation,
            truth,
            truth,
            pose.tow_s - start_s,
        );
        let label = outputs.first().map_or(SolutionLabel::None, |o| o.label);
        counts[label as usize] += 1;
        if label == SolutionLabel::Fixed {
            if let Some(fix) = outputs.first().and_then(|o| o.fix.as_ref()) {
                fixed_errors.push((fix.x_m - truth.x_m).hypot(fix.y_m - truth.y_m));
            }
        }
    }
    let n = poses.len().max(1) as f64;
    let share = |l: SolutionLabel| 100.0 * counts[l as usize] as f64 / n;
    fixed_errors.sort_by(f64::total_cmp);
    let q = |f: f64| {
        fixed_errors
            .get(((fixed_errors.len().max(1) - 1) as f64 * f).round() as usize)
            .copied()
            .unwrap_or(f64::NAN)
    };
    println!(
        "  RTK fixed {:.1} %, float {:.1} %, single {:.1} %, none {:.1} % of the poses ({:.0} s)",
        share(SolutionLabel::Fixed),
        share(SolutionLabel::Float),
        share(SolutionLabel::Single),
        share(SolutionLabel::None),
        started.elapsed().as_secs_f64()
    );
    println!(
        "  fixed: horizontal error median {:.2} m, p90 {:.2} m, p99 {:.2} m; over 2 m {:.1} %",
        q(0.5),
        q(0.9),
        q(0.99),
        100.0 * fixed_errors.iter().filter(|e| **e > 2.0).count() as f64
            / fixed_errors.len().max(1) as f64
    );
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
        let poses = read_reference(&reference).unwrap();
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
