//! `--urbannav-lidar SCANS`: the 3D LiDAR model against the real scans of
//! the UrbanNav Tokyo Shinjuku drive.
//!
//! `urbannav_lidar.py` decodes the drive's VLP-32C packets into beams
//! (direction and range, or no return), once a second. Each scan is placed
//! at the drive's reference pose (`reference.csv`: the Applanix solution,
//! with roll and pitch), each firing column at its own time. The LiDAR's
//! mounting and the scans' clock offset are not published with the
//! dataset; they are estimated here as the ones under which the most beams
//! that look up onto the facades return where the PLATEAU model of the
//! same streets has them. Every beam is then cast through the model from
//! the same pose, so each real return can be set against the one the
//! simulation would give: on a modelled surface, in front of one (cars,
//! trees, people, signs, elevated roads the model lacks), behind one or
//! missing. Last, the real and the simulated beams of each scan are
//! matched against the point-cloud map, as the robot's localizer matches
//! its scans, so the fit and the error the model promises can be set
//! against what the street gives.

use crate::lidar3d;
use crate::plateau::PlateauCity;
use crate::traffic::{vehicle_range, VehicleBox};
use rne_gnss::Geodetic;
use rne_math::Vec3;
use rne_nav::Pose2d;
use rne_slam::PointCloudMatch;
use std::path::Path;

/// Seconds from the Unix epoch to the start of GPS week 2032, less the 18
/// leap seconds GPS time was ahead of UTC in December 2018.
const GPS_WEEK_START_UNIX_S: f64 = 315_964_800.0 + 2032.0 * 604_800.0 - 18.0;
/// Beams are compared out to this range, meters (the robot's LiDAR model
/// reaches 60 m).
const COMPARE_RANGE_M: f64 = 60.0;
/// Real and simulated ranges within this of each other agree, meters.
const AGREE_M: f64 = 0.3;
/// Returns closer than this are the car itself, meters.
const MIN_RANGE_M: f64 = 2.5;
/// Half-width of the map's corridor around the drive, meters.
const CORRIDOR_M: f64 = 70.0;

/// One reference pose: GPS time of week, position, attitude (degrees).
#[derive(Clone, Copy)]
struct Reference {
    tow_s: f64,
    lat_deg: f64,
    lon_deg: f64,
    height_m: f64,
    roll_deg: f64,
    pitch_deg: f64,
    heading_deg: f64,
}

fn read_reference(path: &Path) -> Result<Vec<Reference>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut out = Vec::new();
    for line in text.lines().skip(1) {
        let f: Vec<f64> = line
            .split(',')
            .map(|v| v.trim().parse().unwrap_or(f64::NAN))
            .collect();
        if f.len() < 11 || f.iter().take(11).any(|v| !v.is_finite()) {
            continue;
        }
        out.push(Reference {
            tow_s: f[0],
            lat_deg: f[2],
            lon_deg: f[3],
            height_m: f[4],
            roll_deg: f[8],
            pitch_deg: f[9],
            heading_deg: f[10],
        });
    }
    Ok(out)
}

/// The reference at `tow_s`, interpolated (angles along the short way).
fn reference_at(refs: &[Reference], tow_s: f64) -> Option<Reference> {
    let i = refs.partition_point(|r| r.tow_s <= tow_s);
    let (a, b) = (refs.get(i.checked_sub(1)?)?, refs.get(i)?);
    if b.tow_s - a.tow_s > 0.5 {
        return None;
    }
    let f = (tow_s - a.tow_s) / (b.tow_s - a.tow_s);
    let lerp = |x: f64, y: f64| x + (y - x) * f;
    let angle = |x: f64, y: f64| x + (y - x + 540.0).rem_euclid(360.0) * f - 180.0 * f;
    Some(Reference {
        tow_s,
        lat_deg: lerp(a.lat_deg, b.lat_deg),
        lon_deg: lerp(a.lon_deg, b.lon_deg),
        height_m: lerp(a.height_m, b.height_m),
        roll_deg: lerp(a.roll_deg, b.roll_deg),
        pitch_deg: lerp(a.pitch_deg, b.pitch_deg),
        heading_deg: angle(a.heading_deg, b.heading_deg),
    })
}

/// One decoded scan: Unix time and beams (azimuth, elevation, range; range
/// 0 for no return), in the LiDAR's frame (x forward, y left, z up).
struct Scan {
    unix_s: f64,
    beams: Vec<(f32, f32, f32)>,
}

fn read_scans(path: &Path) -> Result<Vec<Scan>, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut scans = Vec::new();
    let mut at = 0;
    let take = |at: &mut usize, n: usize| -> Result<&[u8], String> {
        let s = bytes
            .get(*at..*at + n)
            .ok_or_else(|| format!("{}: truncated", path.display()))?;
        *at += n;
        Ok(s)
    };
    let f32_at = |s: &[u8], i: usize| f32::from_le_bytes([s[i], s[i + 1], s[i + 2], s[i + 3]]);
    while at < bytes.len() {
        let head = take(&mut at, 12)?;
        let unix_s = f64::from_le_bytes(head[..8].try_into().map_err(|_| "header")?);
        let n = u32::from_le_bytes(head[8..12].try_into().map_err(|_| "header")?) as usize;
        let body = take(&mut at, 12 * n)?;
        let beams = (0..n)
            .map(|k| {
                (
                    f32_at(body, 12 * k),
                    f32_at(body, 12 * k + 4),
                    f32_at(body, 12 * k + 8),
                )
            })
            .collect();
        scans.push(Scan { unix_s, beams });
    }
    Ok(scans)
}

/// The LiDAR's mounting on the car: yaw from the car's heading (radians)
/// and offset from the reference point (forward, left, up, meters).
#[derive(Clone, Copy, Debug)]
struct Mounting {
    yaw_rad: f64,
    offset_m: Vec3,
    /// Whether the decoded azimuths run the other way.
    mirrored: bool,
    /// Seconds added to the scans' stamps to put them on GPS time, at
    /// [`DRIVE_MIDDLE_S`].
    dt_s: f64,
    /// How much that grows, seconds per second: the recording computer's
    /// clock was not kept on GPS time.
    drift: f64,
    /// The sensor's own roll and pitch on the car, radians (right side
    /// down and nose up positive, about the sensor's axes before `yaw_rad`):
    /// the drive's VLP-32C is mounted pitched about 15° nose down.
    tilt_rad: (f64, f64),
}

/// The middle of the Shinjuku drive, GPS seconds of the week.
const DRIVE_MIDDLE_S: f64 = 282_340.0;

impl Mounting {
    /// The scan's stamp in GPS seconds of the week.
    fn gps_s(&self, scan: &Scan) -> f64 {
        let stamp = scan.unix_s - GPS_WEEK_START_UNIX_S;
        stamp + self.dt_s + self.drift * (stamp - DRIVE_MIDDLE_S)
    }
}

/// One beam of a placed scan, in the level sensor frame of the scan's
/// time (x along the sensor's heading then): where the sensor was when it
/// fired (the car moves up to 1.5 m during a revolution), its direction,
/// and its real range.
#[derive(Clone, Copy)]
struct Beam {
    origin: Vec3,
    dir: Vec3,
    range: Option<f64>,
}

/// A scan placed on the drive: the true sensor pose and height at the
/// scan's time, and its beams.
struct Placed {
    sensor: Pose2d,
    z_m: f64,
    beams: Vec<Beam>,
    /// Vehicles the simulated beams also see (`--sim-vehicles`).
    vehicles: Vec<VehicleBox>,
}

fn rotate_z(v: Vec3, a: f64) -> Vec3 {
    let (s, c) = a.sin_cos();
    Vec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z)
}

/// Rotates a vector of the car's frame (x forward, y left, z up) into the
/// level frame along its heading, by its roll (right side down positive)
/// and pitch (nose up positive).
fn level(v: Vec3, roll_rad: f64, pitch_rad: f64) -> Vec3 {
    let (sr, cr) = roll_rad.sin_cos();
    let v = Vec3::new(v.x, cr * v.y - sr * v.z, sr * v.y + cr * v.z);
    let (sp, cp) = pitch_rad.sin_cos();
    Vec3::new(cp * v.x - sp * v.z, v.y, sp * v.x + cp * v.z)
}

/// Seconds a VLP-32C takes for a revolution at its 10 Hz.
const REVOLUTION_S: f64 = 0.1;

/// The sensor's position (map frame), heading and attitude at `tow_s`.
fn sensor_at(
    city: &PlateauCity,
    refs: &[Reference],
    tow_s: f64,
    mount: Mounting,
) -> Option<(Vec3, f64, f64, f64)> {
    let r = reference_at(refs, tow_s)?;
    let p = city
        .frame
        .ecef_to_enu(Geodetic::from_degrees(r.lat_deg, r.lon_deg, r.height_m).to_ecef());
    let yaw = (90.0 - r.heading_deg).to_radians();
    let (roll, pitch) = (r.roll_deg.to_radians(), r.pitch_deg.to_radians());
    let at = p + rotate_z(level(mount.offset_m, roll, pitch), yaw);
    Some((at, yaw, roll, pitch))
}

/// Places `scan` (its header stamp taken as the end of the revolution)
/// at the reference, each firing column at its own time.
fn place(city: &PlateauCity, refs: &[Reference], scan: &Scan, mount: Mounting) -> Option<Placed> {
    let end = mount.gps_s(scan);
    let (at, yaw, _, _) = sensor_at(city, refs, end, mount)?;
    let columns = (scan.beams.len() / 32).max(1);
    let mut beams = Vec::with_capacity(scan.beams.len());
    for (c, column) in scan.beams.chunks(32).enumerate() {
        let t = end - REVOLUTION_S * (1.0 - c as f64 / columns as f64);
        let (here, here_yaw, roll, pitch) = sensor_at(city, refs, t, mount)?;
        let origin = rotate_z(here - at, -yaw);
        for &(az, el, range) in column {
            let az = if mount.mirrored {
                -f64::from(az)
            } else {
                f64::from(az)
            };
            let el = f64::from(el);
            let d = Vec3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin());
            let d = rotate_z(level(d, mount.tilt_rad.0, mount.tilt_rad.1), mount.yaw_rad);
            let range = f64::from(range);
            beams.push(Beam {
                origin,
                dir: rotate_z(level(d, roll, pitch), here_yaw - yaw),
                range: (range > 0.0).then_some(range),
            });
        }
    }
    Some(Placed {
        sensor: Pose2d::new(at.x, at.y, yaw),
        z_m: at.z,
        beams,
        vehicles: Vec::new(),
    })
}

/// The range along a beam to the first surface of the simulated world
/// (the static world of [`static_range`] and the scan's vehicles), and
/// whether it is the terrain.
fn simulated_range(city: &PlateauCity, s: &Placed, beam: &Beam) -> Option<(f64, bool)> {
    let solid = static_range(city, s, beam);
    if s.vehicles.is_empty() {
        return solid;
    }
    let origin =
        Vec3::new(s.sensor.x_m, s.sensor.y_m, s.z_m) + rotate_z(beam.origin, s.sensor.yaw_rad);
    let world = rotate_z(beam.dir, s.sensor.yaw_rad);
    match (vehicle_range(&s.vehicles, origin, world), solid) {
        (Some(v), Some((t, _))) if v < t => Some((v, false)),
        (Some(v), None) if v <= COMPARE_RANGE_M => Some((v, false)),
        (_, solid) => solid,
    }
}

/// The range along a beam to the first PLATEAU surface or the terrain
/// (and, with `--pointcloud-world`, the point cloud's voxels and the
/// trunks), and whether it is the terrain.
fn static_range(city: &PlateauCity, s: &Placed, beam: &Beam) -> Option<(f64, bool)> {
    let origin =
        Vec3::new(s.sensor.x_m, s.sensor.y_m, s.z_m) + rotate_z(beam.origin, s.sensor.yaw_rad);
    let world = rotate_z(beam.dir, s.sensor.yaw_rad);
    // With `--pointcloud-world`, as the robot's LiDAR sees it: PLATEAU's
    // buildings (and the trunks) and the point cloud's voxels.
    let cloud = city.cloud_world.as_deref();
    let mesh = match cloud {
        Some(w) => w.mesh_range(origin, world, COMPARE_RANGE_M),
        None => city.mesh.raycast(origin, world, COMPARE_RANGE_M),
    }
    .map(|(t, _)| t);
    let ground = lidar3d::ground_hit(city, origin, world, COMPARE_RANGE_M);
    let solid = match (mesh, ground) {
        (Some(m), Some(g)) if g < m => Some((g, true)),
        (Some(m), _) => Some((m, false)),
        (None, Some(g)) => Some((g, true)),
        (None, None) => None,
    };
    let reach = solid.map_or(COMPARE_RANGE_M, |(t, _)| t);
    match cloud.and_then(|w| w.voxels.raycast(origin, world, reach)) {
        Some(t) => Some((t, false)),
        None => solid,
    }
}

/// The scan's real returns (or, with `simulated`, the model's returns
/// along the same beams, with the model's range noise), as points in the
/// level sensor frame, reduced for matching.
fn points(city: &PlateauCity, s: &Placed, simulated: bool) -> Vec<Vec3> {
    let mut rng = rne_core::DeterministicRng::new(s.sensor.x_m.to_bits() ^ s.sensor.y_m.to_bits());
    let all: Vec<Vec3> = s
        .beams
        .iter()
        .filter_map(|beam| {
            let range = if simulated {
                simulated_range(city, s, beam)
                    .map(|(r, _)| r + 0.02 * crate::nav::gaussian(&mut rng))
            } else {
                beam.range
                    .filter(|r| (MIN_RANGE_M..=COMPARE_RANGE_M).contains(r))
            }?;
            Some(beam.origin + beam.dir * range)
        })
        .collect();
    lidar3d::downsample(&all)
}

/// Per-beam outcome counts.
#[derive(Default)]
struct Beams {
    /// Both return, within [`AGREE_M`]: on terrain, on a building.
    agree: [usize; 2],
    /// The real return is nearer than the model's surface.
    nearer: [usize; 2],
    /// The real return is beyond the model's surface.
    beyond: [usize; 2],
    /// The model's surface returns nothing in reality.
    lost: [usize; 2],
    /// A real return where the model has nothing.
    unmodelled: usize,
    /// Neither returns.
    open: usize,
}

impl Beams {
    fn merge(&mut self, other: &Self) {
        for (mine, theirs) in [
            (&mut self.agree, &other.agree),
            (&mut self.nearer, &other.nearer),
            (&mut self.beyond, &other.beyond),
            (&mut self.lost, &other.lost),
        ] {
            mine[0] += theirs[0];
            mine[1] += theirs[1];
        }
        self.unmodelled += other.unmodelled;
        self.open += other.open;
    }

    fn add(&mut self, real: Option<f64>, sim: Option<(f64, bool)>) {
        let real = real.filter(|r| (MIN_RANGE_M..=COMPARE_RANGE_M).contains(r));
        match (real, sim) {
            (Some(r), Some((m, ground))) => {
                let k = usize::from(!ground);
                if (r - m).abs() <= AGREE_M {
                    self.agree[k] += 1;
                } else if r < m {
                    self.nearer[k] += 1;
                } else {
                    self.beyond[k] += 1;
                }
            }
            (None, Some((_, ground))) => self.lost[usize::from(!ground)] += 1,
            (Some(_), None) => self.unmodelled += 1,
            (None, None) => self.open += 1,
        }
    }

    fn print(&self, name: &str) {
        println!("  {name}:");
        let modelled = |k: usize| self.agree[k] + self.nearer[k] + self.beyond[k] + self.lost[k];
        let pct = |a: usize, b: usize| 100.0 * a as f64 / b.max(1) as f64;
        for (k, name) in [(1, "on a building"), (0, "on the terrain")] {
            let n = modelled(k);
            println!(
                "    model hits {name}: {n} beams; real return within {AGREE_M} m {:.1} %, \
                 nearer {:.1} %, beyond {:.1} %, none {:.1} %",
                pct(self.agree[k], n),
                pct(self.nearer[k], n),
                pct(self.beyond[k], n),
                pct(self.lost[k], n)
            );
        }
        let real = self
            .agree
            .iter()
            .chain(&self.nearer)
            .chain(&self.beyond)
            .sum::<usize>()
            + self.unmodelled;
        println!(
            "    real returns within {COMPARE_RANGE_M} m: {real}; on a modelled surface {:.1} %, \
             nearer than one {:.1} %, beyond one {:.1} %, where the model has nothing {:.1} %; \
             beams with neither {}",
            pct(self.agree.iter().sum(), real),
            pct(self.nearer.iter().sum(), real),
            pct(self.beyond.iter().sum(), real),
            pct(self.unmodelled, real),
            self.open
        );
    }
}

/// What a simulated beam ends on, for [`Sources`].
const SOURCES: [&str; 8] = [
    "terrain",
    "PLATEAU building",
    "tree trunk",
    "leaves",
    "cloud, under 2 m",
    "cloud, 2-4.5 m",
    "cloud, above 4.5 m",
    "simulated vehicle",
];

/// Per thing the simulated beams end on: how many do, and of those how
/// many real returns lie on it, nearer, beyond, or are missing.
#[derive(Default)]
struct Sources {
    returns: [[usize; 4]; SOURCES.len()],
    /// Points on the map (within 0.2 m) from the true pose, and all of
    /// them: of the real returns along the beams, then the simulated.
    fits: [[[f64; 2]; 2]; SOURCES.len()],
}

impl Sources {
    /// Counts the beam; returns what its simulated range ends on.
    fn add(&mut self, city: &PlateauCity, s: &Placed, beam: &Beam, sim: (f64, bool)) -> usize {
        let (range, terrain) = sim;
        let origin =
            Vec3::new(s.sensor.x_m, s.sensor.y_m, s.z_m) + rotate_z(beam.origin, s.sensor.yaw_rad);
        let world = rotate_z(beam.dir, s.sensor.yaw_rad);
        let cloud = city.cloud_world.as_deref();
        let mesh = cloud.map_or(&city.mesh, |w| &w.mesh);
        let source = if terrain {
            0
        } else if vehicle_range(&s.vehicles, origin, world).is_some_and(|v| v <= range) {
            7
        } else if let Some((_, n)) = mesh.raycast(origin, world, range + 1.0e-6) {
            let object = mesh.triangles()[n].object;
            1 + usize::from(object >= crate::survey::TRUNK_OBJECT)
        } else {
            match cloud.and_then(|w| w.voxels.at(origin + world * (range + 1.0e-3))) {
                Some((_, true)) => 3,
                Some((h, false)) if h < 2.0 => 4,
                Some((h, false)) if h < 4.5 => 5,
                _ => 6,
            }
        };
        let real = beam
            .range
            .filter(|r| (MIN_RANGE_M..=COMPARE_RANGE_M).contains(r));
        let k = match real {
            Some(r) if (r - range).abs() <= AGREE_M => 0,
            Some(r) if r < range => 1,
            Some(_) => 2,
            None => 3,
        };
        self.returns[source][k] += 1;
        source
    }

    /// Counts how many of a source's real and simulated returns (level
    /// sensor frame) lie on the map from the true pose.
    fn add_fits(
        &mut self,
        source: usize,
        points: [&[Vec3]; 2],
        s: &Placed,
        map: &rne_slam::PointCloudMap,
    ) {
        let config = rne_slam::PointCloudMatchConfig {
            max_iterations: 1,
            min_inliers: 0,
            ..measuring_config()
        };
        for (fit, points) in self.fits[source].iter_mut().zip(points) {
            let m = map.match_scan(points, s.sensor, s.z_m, &config);
            fit[0] += m.map_or(0.0, |m| m.fit_fraction) * points.len() as f64;
            fit[1] += points.len() as f64;
        }
    }

    fn merge(&mut self, other: &Self) {
        for (a, b) in self
            .returns
            .iter_mut()
            .flatten()
            .zip(other.returns.iter().flatten())
        {
            *a += b;
        }
        for (a, b) in self
            .fits
            .iter_mut()
            .flatten()
            .flatten()
            .zip(other.fits.iter().flatten().flatten())
        {
            *a += b;
        }
    }

    fn print(&self) {
        let all: usize = self.returns.iter().flatten().sum();
        println!("  what the simulated beams end on, and the real return along them:");
        for (name, v) in SOURCES.iter().zip(&self.returns) {
            let n: usize = v.iter().sum();
            let pct = |a: usize, b: usize| 100.0 * a as f64 / b.max(1) as f64;
            println!(
                "    {name:20} {:5.1} % of beams; within {AGREE_M} m {:4.1} %, nearer {:4.1} %, \
                 beyond {:4.1} %, none {:4.1} %",
                pct(n, all),
                pct(v[0], n),
                pct(v[1], n),
                pct(v[2], n),
                pct(v[3], n)
            );
        }
        println!(
            "  on the map (within 0.2 m) from the true pose, by what the simulated beam ends on:"
        );
        for (name, [real, sim]) in SOURCES.iter().zip(&self.fits) {
            println!(
                "    {name:20} real {:.2} of {:.0} returns, simulated {:.2} of {:.0}",
                real[0] / real[1].max(1.0),
                real[1],
                sim[0] / sim[1].max(1.0),
                sim[1]
            );
        }
    }
}

/// The matching config with no inlier floor, so that every match reports.
fn measuring_config() -> rne_slam::PointCloudMatchConfig {
    rne_slam::PointCloudMatchConfig {
        min_inlier_fraction: 0.0,
        ..lidar3d::match_config()
    }
}

/// Whether the robot's localizer would use the match: the inlier floor of
/// [`lidar3d::match_config`] and [`lidar3d::acceptable`].
fn usable(m: &PointCloudMatch) -> bool {
    m.inlier_fraction >= lidar3d::match_config().min_inlier_fraction
        && lidar3d::acceptable(m, lidar3d::MIN_FIT)
}

/// Lowest elevation of the beams the mounting is fitted on, radians: above
/// the cars and buses around the car, on the facades.
const FACADE_MIN_ELEVATION_RAD: f64 = 0.035;

/// Share of the sampled scans' facade beams (real range 5-60 m) whose real
/// range is within 0.5 m of the model's, with `mount`.
fn facade_agreement(
    city: &PlateauCity,
    refs: &[Reference],
    sample: &[&Scan],
    mount: Mounting,
) -> f64 {
    let (mut agree, mut n) = (0usize, 0usize);
    for scan in sample {
        let Some(s) = place(city, refs, scan, mount) else {
            continue;
        };
        for beam in &s.beams {
            let Some(range) = beam.range.filter(|r| (5.0..=COMPARE_RANGE_M).contains(r)) else {
                continue;
            };
            if beam.dir.z < FACADE_MIN_ELEVATION_RAD.sin() {
                continue;
            }
            n += 1;
            agree += usize::from(
                simulated_range(city, &s, beam).is_some_and(|(m, _)| (m - range).abs() <= 0.5),
            );
        }
    }
    agree as f64 / n.max(1) as f64
}

/// Estimates the mounting and the clock on the facade beams of 40 scans
/// spread over the drive: the yaw, the offset forward, left and up, and the
/// time offset, each by a search for the best [`facade_agreement`], twice
/// over.
fn calibrate(
    city: &PlateauCity,
    refs: &[Reference],
    scans: &[&Scan],
    tilt_rad: (f64, f64),
) -> Mounting {
    let sample: Vec<&Scan> = scans
        .iter()
        .step_by((scans.len() / 40).max(1))
        .copied()
        .collect();
    let mut mount = Mounting {
        yaw_rad: 0.0,
        offset_m: Vec3::new(0.0, 0.0, 0.0),
        mirrored: false,
        dt_s: 0.0,
        drift: 0.0,
        tilt_rad,
    };
    let mut score = facade_agreement(city, refs, &sample, mount);
    for round in 0..2 {
        let scale = if round == 0 { 1.0 } else { 0.25 };
        for axis in 0..5 {
            for k in -8..=8 {
                let mut m = mount;
                let step = scale * f64::from(k);
                match axis {
                    0 => m.yaw_rad += (1.5 * step).to_radians(),
                    1 => m.offset_m.x += 0.25 * step,
                    2 => m.offset_m.y += 0.25 * step,
                    3 => m.offset_m.z += 0.25 * step,
                    _ => m.dt_s += 0.1 * step,
                }
                let fit = facade_agreement(city, refs, &sample, m);
                if fit > score {
                    (score, mount) = (fit, m);
                }
            }
        }
        println!(
            "  mounting, round {}: yaw {:.2}°, offset forward {:.2} m, left {:.2} m, up {:.2} m, \
             clock {:+.3} s; {:.1} % of the facade beams agree",
            round + 1,
            mount.yaw_rad.to_degrees(),
            mount.offset_m.x,
            mount.offset_m.y,
            mount.offset_m.z,
            mount.dt_s,
            100.0 * score
        );
    }
    let mirrored = facade_agreement(
        city,
        refs,
        &sample,
        Mounting {
            mirrored: true,
            ..mount
        },
    );
    println!("  mirrored instead: {:.1} %", 100.0 * mirrored);
    mount
}

/// Returns this far from the ground plane are on it, meters (the first
/// passes, then the last).
const GROUND_BAND_M: (f64, f64) = (0.4, 0.1);

/// The sensor's roll and pitch on the car (as in [`Mounting::tilt_rad`])
/// from the road under it: in every fifth scan, a plane is fitted to the
/// returns within 25 m by least squares, keeping those near it (starting
/// from a road 2 m below, flat), and the plane's median slopes are the
/// tilt (the road's own slopes average out over the drive). Prints the
/// tilt and the sensor's height above the road.
fn ground_tilt(scans: &[&Scan]) -> ((f64, f64), f64) {
    let (mut along, mut across, mut height) = (Vec::new(), Vec::new(), Vec::new());
    for scan in scans.iter().step_by(5) {
        let points: Vec<Vec3> = scan
            .beams
            .iter()
            .filter(|b| (MIN_RANGE_M..25.0).contains(&f64::from(b.2)))
            .map(|&(az, el, r)| {
                let (az, el, r) = (f64::from(az), f64::from(el), f64::from(r));
                Vec3::new(
                    r * el.cos() * az.cos(),
                    r * el.cos() * az.sin(),
                    r * el.sin(),
                )
            })
            .collect();
        if let Some(p) = fit_ground(&points) {
            along.push(p[0]);
            across.push(p[1]);
            height.push(p[2]);
        }
    }
    let median = |v: &mut Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v.get(v.len() / 2).copied().unwrap_or(0.0)
    };
    let (a, b, h) = (median(&mut along), median(&mut across), median(&mut height));
    // A nose-down sensor sees the road rise ahead: pitch = -atan(dz/dx);
    // a right-down one sees it rise on the right (y left): roll = -atan(dz/dy).
    let tilt = (-b.atan(), -a.atan());
    // The plane's height at the sensor along the sensor's z, to its
    // distance from the sensor.
    let h = h / (1.0 + a * a + b * b).sqrt();
    println!(
        "  sensor tilt from the road ({} scans): pitch {:.2}°, roll {:.2}°, {:.2} m above it",
        along.len(),
        tilt.1.to_degrees(),
        tilt.0.to_degrees(),
        -h
    );
    (tilt, -h)
}

/// `mount` with its height set so that the sensor stands `road_m` above
/// the model's terrain (median over every tenth scan), as the road under
/// the real scans has it: the facades fix the height only loosely.
fn match_height(
    city: &PlateauCity,
    refs: &[Reference],
    scans: &[&Scan],
    mount: Mounting,
    road_m: f64,
) -> Mounting {
    let mut heights: Vec<f64> = scans
        .iter()
        .step_by(10)
        .filter_map(|scan| {
            let t = mount.gps_s(scan);
            let (at, ..) = sensor_at(city, refs, t, mount)?;
            Some(at.z - city.ground_m(at.x, at.y))
        })
        .collect();
    heights.sort_by(f64::total_cmp);
    let Some(&model) = heights.get(heights.len() / 2) else {
        return mount;
    };
    let mut m = mount;
    m.offset_m.z += road_m - model;
    let q = |f: f64| heights[((heights.len() - 1) as f64 * f) as usize] - model;
    println!(
        "  the terrain against the drive's own heights: p10 {:+.2}, p25 {:+.2}, p75 {:+.2}, \
         p90 {:+.2} m about the median",
        -q(0.9),
        -q(0.75),
        -q(0.25),
        -q(0.1)
    );
    println!(
        "  sensor height above the model's terrain {model:.2} m, above the real road \
         {road_m:.2} m: offset up {:.2} m -> {:.2} m",
        mount.offset_m.z, m.offset_m.z
    );
    m
}

/// Least-squares plane `z = a x + b y + c` through the points near it,
/// as `[a, b, c]`: refined from road planes 1.5-2.5 m below, tilted -30°
/// to 30° forward, keeping the one with the most points near it.
fn fit_ground(points: &[Vec3]) -> Option<[f64; 3]> {
    let mut best: Option<([f64; 3], usize)> = None;
    for slope_deg in (-30..=30).step_by(5) {
        for depth in [1.5, 2.0, 2.5] {
            let start = [f64::from(slope_deg).to_radians().tan(), 0.0, -depth];
            if let Some((p, n)) = refine_ground(points, start) {
                if best.is_none_or(|(_, m)| n > m) {
                    best = Some((p, n));
                }
            }
        }
    }
    best.map(|(p, _)| p)
}

/// Refines the plane `p` by least squares on the points near it, and
/// counts them at the end.
fn refine_ground(points: &[Vec3], mut p: [f64; 3]) -> Option<([f64; 3], usize)> {
    let near =
        |p: [f64; 3], q: &Vec3, band: f64| (q.z - (p[0] * q.x + p[1] * q.y + p[2])).abs() <= band;
    for pass in 0..8 {
        let band = if pass < 4 {
            GROUND_BAND_M.0
        } else {
            GROUND_BAND_M.1
        };
        // Normal equations.
        let (mut m, mut v, mut n) = ([[0.0; 3]; 3], [0.0; 3], 0);
        for q in points.iter().filter(|q| near(p, q, band)) {
            let row = [q.x, q.y, 1.0];
            for i in 0..3 {
                for j in 0..3 {
                    m[i][j] += row[i] * row[j];
                }
                v[i] += row[i] * q.z;
            }
            n += 1;
        }
        if n < 200 {
            return None;
        }
        p = solve3(m, v)?;
    }
    let n = points
        .iter()
        .filter(|q| near(p, q, GROUND_BAND_M.1))
        .count();
    Some((p, n))
}

/// Solves the 3x3 system `m x = v` (Cramer's rule).
fn solve3(m: [[f64; 3]; 3], v: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: [[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(m);
    if d.abs() < 1.0e-12 {
        return None;
    }
    let mut x = [0.0; 3];
    for (k, out) in x.iter_mut().enumerate() {
        let mut mk = m;
        for i in 0..3 {
            mk[i][k] = v[i];
        }
        *out = det(mk) / d;
    }
    Some(x)
}

/// Fit, error and usability of matches, real or simulated.
#[derive(Default)]
struct Matches {
    fits: Vec<f64>,
    inliers: Vec<f64>,
    errors_m: Vec<f64>,
    yaw_errors_deg: Vec<f64>,
    /// Signed offsets of the match from the truth, in the truth's frame:
    /// forward, left (m) and yaw (degrees).
    offsets: [Vec<f64>; 3],
    usable: usize,
    failed: usize,
}

impl Matches {
    fn add(&mut self, m: Option<PointCloudMatch>, truth: Pose2d) {
        let Some(m) = m else {
            self.failed += 1;
            return;
        };
        self.fits.push(m.fit_fraction);
        self.inliers.push(m.inlier_fraction);
        self.usable += usize::from(usable(&m));
        self.errors_m
            .push((m.pose.x_m - truth.x_m).hypot(m.pose.y_m - truth.y_m));
        let dyaw = (m.pose.yaw_rad - truth.yaw_rad + std::f64::consts::PI)
            .rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        self.yaw_errors_deg.push(dyaw.abs().to_degrees());
        let d = rotate_z(
            Vec3::new(m.pose.x_m - truth.x_m, m.pose.y_m - truth.y_m, 0.0),
            -truth.yaw_rad,
        );
        self.offsets[0].push(d.x);
        self.offsets[1].push(d.y);
        self.offsets[2].push(dyaw.to_degrees());
    }

    fn print(mut self, name: &str) {
        let n = self.fits.len() + self.failed;
        for v in [
            &mut self.fits,
            &mut self.inliers,
            &mut self.errors_m,
            &mut self.yaw_errors_deg,
        ]
        .into_iter()
        .chain(self.offsets.iter_mut())
        {
            v.sort_by(f64::total_cmp);
        }
        let q = |v: &[f64], f: f64| {
            v.get(((v.len().max(1) - 1) as f64 * f).round() as usize)
                .copied()
                .unwrap_or(f64::NAN)
        };
        println!(
            "  {name}: {n} scans; fit (on a surface within 0.2 m) p10 / median / p90 {:.2} / \
             {:.2} / {:.2}; within 1 m {:.2}; usable {:.1} %; error median {:.2} m, p90 {:.2} m, \
             yaw p90 {:.2}°; median offset forward {:+.2} m, left {:+.2} m, yaw {:+.2}° \
             (p25-p75 {:.2} m, {:.2} m, {:.2}°); no match {}",
            q(&self.fits, 0.1),
            q(&self.fits, 0.5),
            q(&self.fits, 0.9),
            q(&self.inliers, 0.5),
            100.0 * self.usable as f64 / n.max(1) as f64,
            q(&self.errors_m, 0.5),
            q(&self.errors_m, 0.9),
            q(&self.yaw_errors_deg, 0.9),
            q(&self.offsets[0], 0.5),
            q(&self.offsets[1], 0.5),
            q(&self.offsets[2], 0.5),
            q(&self.offsets[0], 0.75) - q(&self.offsets[0], 0.25),
            q(&self.offsets[1], 0.75) - q(&self.offsets[1], 0.25),
            q(&self.offsets[2], 0.75) - q(&self.offsets[2], 0.25),
            self.failed
        );
    }
}

/// Cells of [`CELL_M`] within [`CORRIDOR_M`] of the drive.
struct Corridor {
    cells: std::collections::HashSet<(i64, i64)>,
}

/// Cell size of [`Corridor`], meters.
const CELL_M: f64 = 10.0;

impl Corridor {
    fn new(route: &[(f64, f64)]) -> Self {
        let reach = (CORRIDOR_M / CELL_M).ceil() as i64;
        let mut cells = std::collections::HashSet::new();
        for &(x, y) in route {
            let (i, j) = ((x / CELL_M).floor() as i64, (y / CELL_M).floor() as i64);
            for di in -reach..=reach {
                for dj in -reach..=reach {
                    cells.insert((i + di, j + dj));
                }
            }
        }
        Self { cells }
    }

    fn contains(&self, x: f64, y: f64) -> bool {
        self.cells
            .contains(&((x / CELL_M).floor() as i64, (y / CELL_M).floor() as i64))
    }
}

/// Surfaces of the map numbered from here on are the point cloud's, those
/// below PLATEAU's walls.
const CLOUD_SURFACES: u32 = 1 << 31;
/// The columns the point cloud is cut into, whose sides are off together, m.
const CLOUD_COLUMN_M: f64 = 2.0;

/// The prior map as [`lidar3d::build_map`] samples it (the exact PLATEAU
/// surfaces up to [`lidar3d::MAP_MAX_HEIGHT_M`] above the ground and the
/// open terrain, every [`lidar3d::MAP_SPACING_M`]), around the drive.
fn corridor_map(
    city: &PlateauCity,
    route: &[(f64, f64)],
    extra: &[(Vec3, Vec3)],
) -> rne_slam::PointCloudMap {
    let started = std::time::Instant::now();
    let corridor = Corridor::new(route);
    let spacing = lidar3d::MAP_SPACING_M;
    let (mut points, mut normals, mut walls) = (Vec::new(), Vec::new(), Vec::new());
    let mut numbers = lidar3d::WallNumbers::default();
    for triangle in city.mesh.triangles() {
        let [a, b, c] = triangle.vertices;
        let wall = numbers.of(triangle);
        if ![a, b, c].iter().any(|v| corridor.contains(v.x, v.y)) {
            continue;
        }
        let longest = (b - a).length().max((c - b).length()).max((a - c).length());
        let k = (longest / spacing).ceil().max(1.0) as usize;
        for i in 0..=k {
            for j in 0..=(k - i) {
                let (u, v) = (i as f64 / k as f64, j as f64 / k as f64);
                let p = a + (b - a) * u + (c - a) * v;
                if p.z - city.ground_m(p.x, p.y) <= lidar3d::MAP_MAX_HEIGHT_M {
                    points.push(p);
                    normals.push(triangle.normal);
                    walls.push(wall);
                }
            }
        }
    }
    let mut cells: Vec<_> = corridor.cells.iter().copied().collect();
    cells.sort_unstable();
    let steps = (CELL_M / spacing).round() as i64;
    for (i, j) in cells {
        for a in 0..steps {
            for b in 0..steps {
                let x = (i as f64) * CELL_M + a as f64 * spacing;
                let y = (j as f64) * CELL_M + b as f64 * spacing;
                let z = city.ground_m(x, y);
                if city.mesh.contains(Vec3::new(x, y, z + 0.3)) {
                    continue;
                }
                let e = 0.5;
                let gx = (city.ground_m(x + e, y) - city.ground_m(x - e, y)) / (2.0 * e);
                let gy = (city.ground_m(x, y + e) - city.ground_m(x, y - e)) / (2.0 * e);
                points.push(Vec3::new(x, y, z));
                normals.push(Vec3::new(-gx, -gy, 1.0));
            }
        }
    }
    let mut cloud = 0;
    for &(p, n) in extra {
        if corridor.contains(p.x, p.y) {
            cloud += 1;
            points.push(p);
            normals.push(n);
        }
    }
    // The ground is no surface that stands off; the point cloud's are the
    // sides of 2 m columns.
    walls.resize(points.len() - cloud, 0);
    let mut columns = std::collections::HashMap::new();
    for n in points.len() - cloud..points.len() {
        let (p, side) = (points[n], lidar3d::wall_side(normals[n]));
        walls.push(side.map_or(0, |side| {
            let next = CLOUD_SURFACES + columns.len() as u32;
            let cell = |v: f64| (v / CLOUD_COLUMN_M).floor() as i32;
            *columns.entry((cell(p.x), cell(p.y), side)).or_insert(next)
        }));
    }
    if let Some(warp) = lidar3d::Warp::from_flag() {
        warp.describe(route);
        for p in &mut points {
            *p = warp.moved(*p);
        }
    }
    let map = rne_slam::PointCloudMap::new(&points, &normals, 1.0)
        .and_then(|m| m.with_surfaces(walls))
        .expect("point-cloud map");
    println!(
        "  3D LiDAR map: {} points ({:.1} s)",
        map.len(),
        started.elapsed().as_secs_f64()
    );
    map
}

/// `--mounting YAW_DEG,FORWARD_M,LEFT_M,UP_M,CLOCK_S`: a mounting fitted
/// before, instead of fitting it again.
/// `--mounting yaw,forward,left,up,clock[,pitch,roll[,drift]]` (degrees, meters,
/// seconds, and parts per million the clock drifts); without pitch and roll, the
/// sensor's tilt is `tilt_rad`.
fn mounting_flag(tilt_rad: (f64, f64)) -> Option<Mounting> {
    let given = crate::flags::args()
        .skip_while(|a| a != "--mounting")
        .nth(1)?;
    mounting_from(&given, tilt_rad)
}

/// The mounting written as `--mounting` takes it.
fn mounting_from(given: &str, tilt_rad: (f64, f64)) -> Option<Mounting> {
    let v: Vec<f64> = given.split(',').filter_map(|x| x.parse().ok()).collect();
    let (tilt_rad, drift_ppm) = match v[..] {
        [_, _, _, _, _] => (tilt_rad, 0.0),
        [.., pitch, roll] if v.len() == 7 => ((roll.to_radians(), pitch.to_radians()), 0.0),
        [.., pitch, roll, drift] if v.len() == 8 => {
            ((roll.to_radians(), pitch.to_radians()), drift)
        }
        _ => return None,
    };
    Some(Mounting {
        yaw_rad: v[0].to_radians(),
        offset_m: Vec3::new(v[1], v[2], v[3]),
        mirrored: false,
        dt_s: v[4],
        drift: drift_ppm * 1.0e-6,
        tilt_rad,
    })
}

/// `--drive-half 1|2`: judges the first or the second half of the drive
/// only, to fit on one and test on the other.
fn drive_half() -> Option<usize> {
    crate::flags::args()
        .skip_while(|a| a != "--drive-half")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .filter(|h| (1..=2).contains(h))
}

/// `--scan-step N`: judges every `N`th scan of the drive only.
fn scan_step() -> usize {
    crate::flags::args()
        .skip_while(|a| a != "--scan-step")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .map_or(1, |n: usize| n.max(1))
}

/// One scan judged: the beams that look up and the rest, what they end on,
/// the matches (real and simulated from off the truth, real from the truth)
/// and the true pose.
type Judged = (Beams, Beams, Sources, [Option<PointCloudMatch>; 3], Pose2d);

/// Judges one scan against the model and the map; `None` off the reference.
fn judge(
    city: &PlateauCity,
    refs: &[Reference],
    scan: &Scan,
    mount: Mounting,
    street: Option<&Street>,
    map: &rne_slam::PointCloudMap,
) -> Option<Judged> {
    let mut s = place(city, refs, scan, mount)?;
    if let Some(street) = street {
        s.vehicles = street.around(city, &s, scan.unix_s - GPS_WEEK_START_UNIX_S);
    }
    let (mut up, mut down) = (Beams::default(), Beams::default());
    let mut sources = Sources::default();
    let mut ends = vec![(Vec::new(), Vec::new()); SOURCES.len()];
    for beam in &s.beams {
        let beams = if beam.dir.z >= FACADE_MIN_ELEVATION_RAD.sin() {
            &mut up
        } else {
            &mut down
        };
        let sim = simulated_range(city, &s, beam);
        if let Some(sim) = sim {
            let (seen, cast) = &mut ends[sources.add(city, &s, beam, sim)];
            cast.push(beam.origin + beam.dir * sim.0);
            seen.extend(
                beam.range
                    .filter(|r| (MIN_RANGE_M..=COMPARE_RANGE_M).contains(r))
                    .map(|r| beam.origin + beam.dir * r),
            );
        }
        beams.add(beam.range, sim);
    }
    for (source, (seen, cast)) in ends.iter().enumerate() {
        let reduced = [seen, cast].map(|p| lidar3d::downsample(p));
        sources.add_fits(source, [&reduced[0], &reduced[1]], &s, map);
    }
    // From a start 1 m off (rotating with the drive) and 2° off.
    let a = s.sensor.x_m + s.sensor.y_m;
    let start = Pose2d::new(
        s.sensor.x_m + a.cos(),
        s.sensor.y_m + a.sin(),
        s.sensor.yaw_rad + 2.0_f64.to_radians(),
    );
    let (seen, cast) = (points(city, &s, false), points(city, &s, true));
    let matches = [(&seen, start), (&cast, start), (&seen, s.sensor)]
        .map(|(p, from)| map.match_scan(p, from, s.z_m, &measuring_config()));
    Some((up, down, sources, matches, s.sensor))
}

/// `--urbannav-lidar SCANS`: compares the decoded real scans in `scans`
/// with the model along the drive (`--reference CSV`, the dataset's
/// `reference.csv`; by default under `target/urbannav/Shinjuku`).
pub(crate) fn run(data: &Path, scans: &Path) -> Result<(), String> {
    let reference = crate::flags::args()
        .skip_while(|a| a != "--reference")
        .nth(1)
        .unwrap_or_else(|| "target/urbannav/Shinjuku/reference.csv".to_string());
    let refs = read_reference(Path::new(&reference))?;
    let scans = read_scans(scans)?;
    let on_drive: Vec<&Scan> = scans
        .iter()
        .filter(|s| reference_at(&refs, s.unix_s - GPS_WEEK_START_UNIX_S).is_some())
        .collect();
    println!(
        "UrbanNav Shinjuku LiDAR: {} scans, {} on the reference trajectory",
        scans.len(),
        on_drive.len()
    );
    let mut city = crate::urbannav::load_city(data)?;
    let route: Vec<(f64, f64)> = refs
        .iter()
        .step_by(10)
        .map(|r| {
            let p = city
                .frame
                .ecef_to_enu(Geodetic::from_degrees(r.lat_deg, r.lon_deg, r.height_m).to_ecef());
            (p.x, p.y)
        })
        .collect();
    let sparse: Vec<(f64, f64)> = route.iter().step_by(5).copied().collect();
    if crate::survey::survey_ground_flag() {
        crate::survey::survey_ground(&mut city, &sparse)?;
    }
    let (tilt, road_m) = ground_tilt(&on_drive);
    let mount = match mounting_flag(tilt) {
        Some(m) => m,
        None => calibrate(&city, &refs, &on_drive, tilt),
    };
    let mount = match_height(&city, &refs, &on_drive, mount, road_m);
    let map = if crate::nav::pointcloud_world_flag() {
        let world = crate::survey::cloud_world(&city, &sparse, false, lidar3d::leafless())?;
        println!(
            "  the LiDAR sees PLATEAU's buildings and {} voxels of the point cloud, {} trunks; \
             {} vehicles of the survey left out",
            world.voxels.occupied,
            world.trunks.len(),
            world.voxels.vehicles
        );
        let extra = [world.map.surface(), world.trunk_surface()].concat();
        city.cloud_world = Some(std::sync::Arc::new(world));
        corridor_map(&city.buildings_only(), &route, &extra)
    } else {
        corridor_map(&city, &route, &[])
    };
    let street = sim_vehicles_flag().map(|per_100m| Street::new(&route, refs[0].tow_s, per_100m));
    if crate::flags::args().any(|a| a == "--count-vehicles") {
        count_vehicles(&city, &refs, &on_drive, mount, street.as_ref());
        return Ok(());
    }
    if let Some(out) = crate::flags::args()
        .skip_while(|a| a != "--export-scans")
        .nth(1)
    {
        return export_scans(
            &city,
            &refs,
            &on_drive,
            mount,
            street.as_ref(),
            &map,
            Path::new(&out),
        );
    }
    if let Some(out) = crate::flags::args()
        .skip_while(|a| a != "--export-walls")
        .nth(1)
    {
        return export_walls(&city, &refs, &on_drive, mount, Path::new(&out));
    }
    if let Some(out) = crate::flags::args()
        .skip_while(|a| a != "--export-beams")
        .nth(1)
    {
        let out = Path::new(&out);
        return export_beams(&city, &refs, &on_drive, mount, street.as_ref(), out);
    }
    if let Some(out) = crate::flags::args()
        .skip_while(|a| a != "--export-matches")
        .nth(1)
    {
        return export_matches(
            &city,
            &refs,
            &on_drive,
            mount,
            street.as_ref(),
            &map,
            Path::new(&out),
        );
    }
    if crate::flags::args().any(|a| a == "--robust-match") {
        robust_match(&city, &refs, &on_drive, mount, street.as_ref(), &map);
        return Ok(());
    }
    if crate::flags::args().any(|a| a == "--self-map") {
        self_map(&city, &refs, &on_drive, mount);
        return Ok(());
    }
    let (mut up, mut down) = (Beams::default(), Beams::default());
    let (mut real, mut sim, mut held) =
        (Matches::default(), Matches::default(), Matches::default());
    let step = scan_step();
    let half = on_drive.len() / 2;
    let part = match drive_half() {
        Some(1) => &on_drive[..half],
        Some(_) => &on_drive[half..],
        None => &on_drive[..],
    };
    let judged: Vec<&Scan> = part.iter().step_by(step).copied().collect();
    let judge = |scan: &&Scan| judge(&city, &refs, scan, mount, street.as_ref(), &map);
    let workers = std::thread::available_parallelism().map_or(1, usize::from);
    let results: Vec<_> = std::thread::scope(|scope| {
        let handles: Vec<_> = judged
            .chunks(judged.len().div_ceil(workers).max(1))
            .map(|part| scope.spawn(|| part.iter().filter_map(judge).collect::<Vec<_>>()))
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().expect("a judging thread"))
            .collect()
    });
    let mut sources = Sources::default();
    for (u, d, by, [r, m, h], truth) in results {
        sources.merge(&by);
        up.merge(&u);
        down.merge(&d);
        real.add(r, truth);
        sim.add(m, truth);
        held.add(h, truth);
    }
    up.print("beams 2° or more above level");
    down.print("beams below that");
    sources.print();
    real.print("real scans, from a start 1 m and 2° off");
    sim.print("simulated scans, same beams, from that start");
    held.print("real scans, from the true pose");
    Ok(())
}

/// The band, meters relative to the sensor, of returns counted as
/// standing on the road (the sensor is about 2.3 m up: 0.3-3.5 m above the
/// road), so that the terrain model's error does not enter.
const ROAD_BAND_M: (f64, f64) = (-2.0, 1.2);
/// Reach, meters, of the vehicle count around the sensor.
const COUNT_REACH_M: f64 = 30.0;
/// A return this much nearer than the static world is something it lacks.
const UNMAPPED_NEARER_M: f64 = 1.0;
/// Fewest returns (of the decoded quarter of the beams) of a counted
/// object, and its least and greatest footprint extent, meters.
const OBJECT_MIN_RETURNS: usize = 12;
const OBJECT_EXTENT_M: (f64, f64) = (1.5, 14.0);

/// `--count-vehicles` (with `--pointcloud-map`): per scan, the objects on
/// the road the static world (PLATEAU, the point cloud, the trunks) lacks:
/// returns in [`ROAD_BAND_M`] within [`COUNT_REACH_M`] that come
/// [`UNMAPPED_NEARER_M`] nearer than the static world, gathered into 1 m
/// cells joined with their neighbours, kept when vehicle-sized. Prints
/// their count per scan and per 100 m of the drive's street in view,
/// moving and standing still, in the real scans and (with
/// `--sim-vehicles`) in the simulated ones, so the simulated traffic can
/// be set to the real density.
fn count_vehicles(
    city: &PlateauCity,
    refs: &[Reference],
    scans: &[&Scan],
    mount: Mounting,
    street: Option<&Street>,
) {
    let mut counts: [[Vec<usize>; 2]; 2] = Default::default();
    for scan in scans {
        let Some(mut s) = place(city, refs, scan, mount) else {
            continue;
        };
        if let Some(street) = street {
            s.vehicles = street.around(city, &s, scan.unix_s - GPS_WEEK_START_UNIX_S);
        }
        let speed = sensor_speed(city, refs, scan, mount);
        let moving = if speed > 2.0 {
            0
        } else if speed < 0.3 {
            1
        } else {
            continue;
        };
        let (mut real, mut sim) = (Cells::new(), Cells::new());
        for beam in &s.beams {
            let world = static_range(city, &s, beam).map_or(f64::INFINITY, |(t, _)| t);
            let real_range = beam
                .range
                .filter(|r| (MIN_RANGE_M..=COMPARE_RANGE_M).contains(r));
            for (cells, range) in [
                (&mut real, real_range),
                (&mut sim, simulated_range(city, &s, beam).map(|(t, _)| t)),
            ] {
                let Some(r) = range else { continue };
                let p = beam.origin + beam.dir * r;
                if (ROAD_BAND_M.0..=ROAD_BAND_M.1).contains(&p.z)
                    && p.x.hypot(p.y) <= COUNT_REACH_M
                    && world - r > UNMAPPED_NEARER_M
                {
                    *cells
                        .entry((p.x.floor() as i64, p.y.floor() as i64))
                        .or_default() += 1;
                }
            }
        }
        counts[0][moving].push(vehicle_sized(&real));
        counts[1][moving].push(vehicle_sized(&sim));
    }
    for (scans, counts) in ["real", "simulated"].into_iter().zip(counts) {
        if scans == "simulated" && street.is_none() {
            continue;
        }
        for (name, mut v) in ["moving (> 2 m/s)", "standing (< 0.3 m/s)"]
            .into_iter()
            .zip(counts)
        {
            v.sort_unstable();
            let mean = v.iter().sum::<usize>() as f64 / v.len().max(1) as f64;
            println!(
                "  unmapped objects on the road within {COUNT_REACH_M} m, {scans} scans, {name}: \
                 {} scans; per scan p25 / median / p75 {} / {} / {}, mean {mean:.1} \
                 ({:.1} per 100 m of street)",
                v.len(),
                v.get(v.len() / 4).copied().unwrap_or(0),
                v.get(v.len() / 2).copied().unwrap_or(0),
                v.get(3 * v.len() / 4).copied().unwrap_or(0),
                100.0 * mean / (2.0 * COUNT_REACH_M)
            );
        }
    }
}

/// Returns per 1 m cell.
type Cells = std::collections::HashMap<(i64, i64), usize>;

/// The vehicle-sized groups of neighbouring cells: at least
/// [`OBJECT_MIN_RETURNS`] returns over an extent in [`OBJECT_EXTENT_M`].
fn vehicle_sized(cells: &Cells) -> usize {
    let mut seen = std::collections::HashSet::new();
    let mut objects = 0;
    for &start in cells.keys() {
        if !seen.insert(start) {
            continue;
        }
        let (mut stack, mut returns) = (vec![start], 0);
        let (mut lo, mut hi) = (start, start);
        while let Some((i, j)) = stack.pop() {
            returns += cells[&(i, j)];
            lo = (lo.0.min(i), lo.1.min(j));
            hi = (hi.0.max(i), hi.1.max(j));
            for di in -1..=1 {
                for dj in -1..=1 {
                    let n = (i + di, j + dj);
                    if cells.contains_key(&n) && seen.insert(n) {
                        stack.push(n);
                    }
                }
            }
        }
        let extent = ((hi.0 - lo.0 + 1) as f64).max((hi.1 - lo.1 + 1) as f64);
        if returns >= OBJECT_MIN_RETURNS
            && (OBJECT_EXTENT_M.0..=OBJECT_EXTENT_M.1).contains(&extent)
        {
            objects += 1;
        }
    }
    objects
}

/// Lateral offsets, meters (left positive), of the lanes vehicles take
/// around the drive: its own lane (ahead and behind), and the next one
/// and the one after on either side.
const STREET_LANES_M: [f64; 5] = [0.0, 3.3, -3.3, 6.6, -6.6];
/// Vehicles in the drive's own lane keep this far ahead or behind, meters.
const OWN_LANE_GAP_M: f64 = 7.0;
/// Reach of the street around the sensor, meters along the drive.
const STREET_REACH_M: f64 = 40.0;

/// `--sim-vehicles PER_100M`: vehicles per 100 m of street for the
/// simulated beams.
fn sim_vehicles_flag() -> Option<f64> {
    crate::flags::args()
        .skip_while(|a| a != "--sim-vehicles")
        .nth(1)
        .and_then(|v| v.parse().ok())
}

/// The drive's street: buses, trucks and cars (the shares of
/// [`crate::traffic`]) placed at random in [`STREET_LANES_M`] along the
/// drive's own path around each scan, at a given density, each scan on
/// its own draw (each is matched on its own). A vehicle is left out where
/// its footprint would be inside a building or overlap one already
/// placed.
struct Street {
    route: Vec<(f64, f64)>,
    cumulative_m: Vec<f64>,
    start_tow_s: f64,
    per_100m: f64,
}

impl Street {
    /// `route` is the drive once a second from `start_tow_s`.
    fn new(route: &[(f64, f64)], start_tow_s: f64, per_100m: f64) -> Self {
        let mut cumulative_m = vec![0.0];
        for pair in route.windows(2) {
            let step = (pair[1].0 - pair[0].0).hypot(pair[1].1 - pair[0].1);
            cumulative_m.push(cumulative_m.last().expect("start") + step);
        }
        Self {
            route: route.to_vec(),
            cumulative_m,
            start_tow_s,
            per_100m,
        }
    }

    /// The point `lateral_m` left of the drive at arc length `s_m`, and
    /// the drive's heading there.
    fn along(&self, s_m: f64, lateral_m: f64) -> Option<(f64, f64, f64)> {
        let k = self.cumulative_m.partition_point(|&c| c <= s_m);
        if k == 0 || k >= self.route.len() {
            return None;
        }
        let (a, b) = (self.route[k - 1], self.route[k]);
        let step = (b.0 - a.0).hypot(b.1 - a.1);
        if step < 0.5 {
            return None;
        }
        let f = (s_m - self.cumulative_m[k - 1]) / step;
        let (dx, dy) = ((b.0 - a.0) / step, (b.1 - a.1) / step);
        Some((
            a.0 + f * (b.0 - a.0) - dy * lateral_m,
            a.1 + f * (b.1 - a.1) + dx * lateral_m,
            dy.atan2(dx),
        ))
    }

    /// The vehicles around the scan `s` taken at `tow_s`.
    fn around(&self, city: &PlateauCity, s: &Placed, tow_s: f64) -> Vec<VehicleBox> {
        let index = ((tow_s - self.start_tow_s).round().max(0.0) as usize)
            .min(self.route.len().saturating_sub(1));
        let here = self.cumulative_m[index];
        let mut rng = rne_core::DeterministicRng::new(tow_s.to_bits());
        let wanted = self.per_100m * 2.0 * STREET_REACH_M / 100.0;
        let count =
            wanted.floor() as usize + usize::from(rng.uniform_f64(0.0, 1.0) < wanted.fract());
        let mut placed: Vec<(VehicleBox, usize, f64)> = Vec::new();
        for _ in 0..count {
            let lane = (rng.uniform_f64(0.0, STREET_LANES_M.len() as f64) as usize)
                .min(STREET_LANES_M.len() - 1);
            let offset = rng.uniform_f64(-STREET_REACH_M, STREET_REACH_M);
            let pick = rng.uniform_f64(0.0, 1.0);
            let size = if pick < 0.15 {
                (11.0, 2.5, 3.2)
            } else if pick < 0.35 {
                (7.5, 2.3, 3.0)
            } else {
                (4.5, 1.8, 1.5)
            };
            let (hl, hw) = (0.5 * size.0, 0.5 * size.1);
            if lane == 0 && offset.abs() < OWN_LANE_GAP_M + hl {
                continue;
            }
            let Some((x, y, yaw)) = self.along(here + offset, STREET_LANES_M[lane]) else {
                continue;
            };
            if (x - s.sensor.x_m).hypot(y - s.sensor.y_m) < OWN_LANE_GAP_M {
                continue;
            }
            let overlaps = placed
                .iter()
                .any(|(v, l, o)| *l == lane && (o - offset).abs() < v.half.0 + hl + 1.0);
            let ground = city.ground_m(x, y);
            let (sin, cos) = yaw.sin_cos();
            let inside = [(0.0, 0.0), (hl, hw), (hl, -hw), (-hl, hw), (-hl, -hw)]
                .iter()
                .any(|(a, b)| {
                    city.mesh.contains(Vec3::new(
                        x + a * cos - b * sin,
                        y + a * sin + b * cos,
                        ground + 1.0,
                    ))
                });
            if overlaps || inside {
                continue;
            }
            placed.push((
                VehicleBox {
                    id: placed.len(),
                    center: (x, y),
                    ground_m: ground,
                    yaw_rad: yaw,
                    half: (hl, hw, 0.5 * size.2),
                },
                lane,
                offset,
            ));
        }
        placed.into_iter().map(|(v, ..)| v).collect()
    }
}

/// The sensor's horizontal speed at the scan, m/s.
fn sensor_speed(city: &PlateauCity, refs: &[Reference], scan: &Scan, mount: Mounting) -> f64 {
    let t = mount.gps_s(scan);
    match (
        sensor_at(city, refs, t - 0.5, mount),
        sensor_at(city, refs, t + 0.5, mount),
    ) {
        (Some((a, ..)), Some((b, ..))) => (b.x - a.x).hypot(b.y - a.y),
        _ => f64::NAN,
    }
}

/// Revisits matched from the true pose: per pair, whether the visits ran
/// the same way (headings within 45°) or opposite ways (within 45° of
/// 180°), the scan's speed and the other visit's (m/s), and the match's
/// offset (forward, left, meters; yaw, degrees) in the scan's frame.
///
/// A mounting off by `e` forward and `l` left, and a clock off by `dt`,
/// place each scan `e + v dt` too far ahead and `l` too far left, along
/// its own heading; the other visit's map is off the same way along its
/// heading. Two visits the same way see `dt (v' - v)` forward of it; two
/// opposite ways `-2e - dt (v + v')` forward and `-2l` left. The
/// mounting's yaw turns each scan about its own sensor, which the match on
/// the other visit's map hardly sees either way.
#[derive(Default)]
struct Revisits {
    same: Vec<(f64, f64, [f64; 3])>,
    opposite: Vec<(f64, f64, [f64; 3])>,
}

/// Least-squares line `y = a + b x`, as `(a, b, n)`.
fn line_fit(points: &[(f64, f64)]) -> (f64, f64, usize) {
    let n = points.len() as f64;
    let (sx, sy) = points
        .iter()
        .fold((0.0, 0.0), |a, p| (a.0 + p.0, a.1 + p.1));
    let (mx, my) = (sx / n.max(1.0), sy / n.max(1.0));
    let (sxx, sxy) = points.iter().fold((0.0, 0.0), |a, p| {
        (a.0 + (p.0 - mx).powi(2), a.1 + (p.0 - mx) * (p.1 - my))
    });
    let b = if sxx > 1.0e-9 { sxy / sxx } else { 0.0 };
    (my - b * mx, b, points.len())
}

impl Revisits {
    fn add(&mut self, placed: &[Placed], k: usize, j: usize, m: &PointCloudMatch) {
        let speed = |i: usize| {
            let (a, b) = (
                &placed[i.saturating_sub(1)],
                &placed[(i + 1).min(placed.len() - 1)],
            );
            (b.sensor.x_m - a.sensor.x_m).hypot(b.sensor.y_m - a.sensor.y_m) / 2.0
        };
        let (s, o) = (&placed[k].sensor, &placed[j].sensor);
        let turn = (o.yaw_rad - s.yaw_rad).cos();
        let d = rotate_z(
            Vec3::new(m.pose.x_m - s.x_m, m.pose.y_m - s.y_m, 0.0),
            -s.yaw_rad,
        );
        let dyaw = (m.pose.yaw_rad - s.yaw_rad + std::f64::consts::PI)
            .rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        let entry = (speed(k), speed(j), [d.x, d.y, dyaw.to_degrees()]);
        if turn > std::f64::consts::FRAC_1_SQRT_2 {
            self.same.push(entry);
        } else if turn < -std::f64::consts::FRAC_1_SQRT_2 {
            self.opposite.push(entry);
        }
    }

    /// Prints the median offsets of each kind, and the clock (from the
    /// visits the same way: forward offset against `v' - v`) and the
    /// offsets (from the visits opposite ways, if any) they call for.
    fn print(&self, mount: Mounting) {
        let median = |v: &[(f64, f64, [f64; 3])], i: usize| {
            let mut x: Vec<f64> = v.iter().map(|e| e.2[i]).collect();
            x.sort_by(f64::total_cmp);
            x.get(x.len() / 2).copied().unwrap_or(f64::NAN)
        };
        for (name, v) in [
            ("the same way", &self.same),
            ("opposite ways", &self.opposite),
        ] {
            println!(
                "  revisits {name}: {} scans; median offset forward {:+.2} m, left {:+.2} m, \
                 yaw {:+.2}°",
                v.len(),
                median(v, 0),
                median(v, 1),
                median(v, 2)
            );
        }
        // Failed matches (offsets of 1.5 m or more) left out.
        let (a, dt, n) = line_fit(
            &self
                .same
                .iter()
                .filter(|e| e.2[0].abs() < 1.5)
                .map(|e| (e.1 - e.0, e.2[0]))
                .collect::<Vec<_>>(),
        );
        println!(
            "  the same way, forward offset against the speed difference ({n} scans): \
             {a:+.2} m {dt:+.3} s x (v' - v), so the clock is off by {dt:+.3} s"
        );
        let (mut e, mut l) = (0.0, 0.0);
        if self.opposite.len() >= 10 {
            let (a, _, _) = line_fit(
                &self
                    .opposite
                    .iter()
                    .filter(|e| e.2[0].abs() < 1.5)
                    .map(|e| (e.0 + e.1, e.2[0] + dt * (e.0 + e.1)))
                    .collect::<Vec<_>>(),
            );
            (e, l) = (-a / 2.0, -median(&self.opposite, 1) / 2.0);
        }
        println!(
            "  so: --mounting {:.2},{:.2},{:.2},{:.2},{:.3},{:.2},{:.2},{:.1}",
            mount.yaw_rad.to_degrees(),
            mount.offset_m.x - e,
            mount.offset_m.y - l,
            mount.offset_m.z,
            mount.dt_s - dt,
            mount.tilt_rad.1.to_degrees(),
            mount.tilt_rad.0.to_degrees(),
            mount.drift * 1.0e6
        );
    }
}

/// Reach of the exported returns around the sensor, meters, without
/// `--export-reach`.
const EXPORT_REACH_M: f64 = 45.0;

/// `--export-scans OUT [--export-range FIRST,COUNT] [--export-reach M]`: for the scans
/// FIRST..FIRST+COUNT of the drive (by default 300 and 150), writes the
/// real returns and the simulated ones along the same beams (with
/// `--sim-vehicles`, its traffic) within M ([`EXPORT_REACH_M`]), as points in
/// the level sensor frame, and each one's fit to the map from the true
/// pose, for `urbannav_lidar_frames.py` and `urbannav_lidar_flight.py` to
/// draw. Per scan: f64 GPS time of week, f32 real fit, f32 simulated fit,
/// u32 real and u32 simulated point counts, f64 east, north, up and yaw of
/// the sensor frame in the city, then f32 x, y, z of each point, real first.
fn export_scans(
    city: &PlateauCity,
    refs: &[Reference],
    scans: &[&Scan],
    mount: Mounting,
    street: Option<&Street>,
    map: &rne_slam::PointCloudMap,
    out: &Path,
) -> Result<(), String> {
    let range: Vec<usize> = crate::flags::args()
        .skip_while(|a| a != "--export-range")
        .nth(1)
        .map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect())
        .unwrap_or_default();
    let (first, count) = match range[..] {
        [first, count] => (first, count),
        _ => (300, 150),
    };
    let reach = crate::flags::args()
        .skip_while(|a| a != "--export-reach")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .map_or(EXPORT_REACH_M, |m: f64| m.min(COMPARE_RANGE_M));
    let config = measuring_config();
    let mut bytes = Vec::new();
    let mut written = 0;
    for scan in scans.iter().skip(first).take(count) {
        let Some(mut s) = place(city, refs, scan, mount) else {
            continue;
        };
        let tow = scan.unix_s - GPS_WEEK_START_UNIX_S;
        if let Some(street) = street {
            s.vehicles = street.around(city, &s, tow);
        }
        let fit = |simulated: bool| {
            map.match_scan(&points(city, &s, simulated), s.sensor, s.z_m, &config)
                .map_or(0.0, |m| m.fit_fraction)
        };
        let near = |r: f64| (MIN_RANGE_M..=reach).contains(&r);
        let real: Vec<Vec3> = s
            .beams
            .iter()
            .filter_map(|b| b.range.filter(|&r| near(r)).map(|r| b.origin + b.dir * r))
            .collect();
        let sim: Vec<Vec3> = s
            .beams
            .iter()
            .filter_map(|b| {
                simulated_range(city, &s, b)
                    .map(|(r, _)| r)
                    .filter(|&r| near(r))
                    .map(|r| b.origin + b.dir * r)
            })
            .collect();
        bytes.extend(tow.to_le_bytes());
        bytes.extend((fit(false) as f32).to_le_bytes());
        bytes.extend((fit(true) as f32).to_le_bytes());
        bytes.extend((real.len() as u32).to_le_bytes());
        bytes.extend((sim.len() as u32).to_le_bytes());
        for v in [s.sensor.x_m, s.sensor.y_m, s.z_m, s.sensor.yaw_rad] {
            bytes.extend(v.to_le_bytes());
        }
        for p in real.iter().chain(&sim) {
            for v in [p.x, p.y, p.z] {
                bytes.extend((v as f32).to_le_bytes());
            }
        }
        written += 1;
    }
    std::fs::write(out, bytes).map_err(|e| format!("{}: {e}", out.display()))?;
    println!("  {written} scans written to {}", out.display());
    Ok(())
}

/// `--export-walls OUT [--scan-step N]`: where the real beams along the
/// drive that meet a PLATEAU building return, for `urbannav_walls.py`. Per
/// beam, f32: the scan's GPS time of week, the building, the real range, the
/// range to the model's surface, that point's east, north and height above
/// the ground, the cosine between beam and surface normal, the normal's up
/// component, and the beam's east and north direction.
fn export_walls(
    city: &PlateauCity,
    refs: &[Reference],
    scans: &[&Scan],
    mount: Mounting,
    out: &Path,
) -> Result<(), String> {
    let buildings = city.buildings_only();
    let mesh = &buildings.mesh;
    let (mut bytes, mut beams) = (Vec::new(), 0);
    for scan in scans.iter().step_by(scan_step()) {
        let Some(s) = place(city, refs, scan, mount) else {
            continue;
        };
        let tow = scan.unix_s - GPS_WEEK_START_UNIX_S;
        for beam in &s.beams {
            let Some(range) = beam
                .range
                .filter(|r| (MIN_RANGE_M..=COMPARE_RANGE_M).contains(r))
            else {
                continue;
            };
            let origin = Vec3::new(s.sensor.x_m, s.sensor.y_m, s.z_m)
                + rotate_z(beam.origin, s.sensor.yaw_rad);
            let world = rotate_z(beam.dir, s.sensor.yaw_rad);
            let Some((t, n)) = mesh.raycast(origin, world, range + 3.0) else {
                continue;
            };
            let (triangle, at) = (&mesh.triangles()[n], origin + world * t);
            for v in [
                tow,
                f64::from(triangle.object),
                range,
                t,
                at.x,
                at.y,
                at.z - city.ground_m(at.x, at.y),
                triangle.normal.dot(world),
                triangle.normal.z,
                world.x,
                world.y,
            ] {
                bytes.extend((v as f32).to_le_bytes());
            }
            beams += 1;
        }
    }
    std::fs::write(out, bytes).map_err(|e| format!("{}: {e}", out.display()))?;
    println!(
        "  {beams} beams that meet a building written to {}",
        out.display()
    );
    Ok(())
}

/// `--export-beams OUT [--scan-step N]`: every beam as the drive's sensor and
/// the simulated one see it, for `urbannav_beams.py`. Per beam, f32: the scan's GPS
/// time of week, what the simulated beam ends on (its place in [`SOURCES`], -1
/// for nothing), its range, the real one (0 for no return), the beam's
/// start (east, north, height, m) and direction, and how high above the ground the
/// simulated and the real return lie. `OUT.trunks` has the simulated trunks:
/// east, north, ground, height and side, m.
fn export_beams(
    city: &PlateauCity,
    refs: &[Reference],
    scans: &[&Scan],
    mount: Mounting,
    street: Option<&Street>,
    out: &Path,
) -> Result<(), String> {
    let write = |path: &Path, values: &[f32]| {
        let bytes: Vec<u8> = values.iter().flat_map(|v| v.to_le_bytes()).collect();
        std::fs::write(path, bytes).map_err(|e| format!("{}: {e}", path.display()))
    };
    let mut values: Vec<f32> = Vec::new();
    for scan in scans.iter().step_by(scan_step()) {
        let Some(mut s) = place(city, refs, scan, mount) else {
            continue;
        };
        let tow = scan.unix_s - GPS_WEEK_START_UNIX_S;
        if let Some(street) = street {
            s.vehicles = street.around(city, &s, tow);
        }
        for beam in &s.beams {
            let sim = simulated_range(city, &s, beam);
            let source = sim.map_or(-1.0, |sim| {
                Sources::default().add(city, &s, beam, sim) as f64
            });
            let from = Vec3::new(s.sensor.x_m, s.sensor.y_m, s.z_m)
                + rotate_z(beam.origin, s.sensor.yaw_rad);
            let dir = rotate_z(beam.dir, s.sensor.yaw_rad);
            let above = |range: f64| {
                let p = from + dir * range;
                p.z - city.ground_m(p.x, p.y)
            };
            let (cast, seen) = (sim.map_or(0.0, |(t, _)| t), beam.range.unwrap_or(0.0));
            values.extend(
                [
                    tow,
                    source,
                    cast,
                    seen,
                    from.x,
                    from.y,
                    from.z,
                    dir.x,
                    dir.y,
                    dir.z,
                    above(cast),
                    above(seen),
                ]
                .map(|v| v as f32),
            );
        }
    }
    write(out, &values)?;
    let trunks = city.cloud_world.as_deref().map_or(&[][..], |w| &w.trunks);
    let trunks: Vec<f32> = trunks
        .iter()
        .flat_map(|t| [t.at.0, t.at.1, t.ground_m, t.height_m, t.side_m])
        .map(|v| v as f32)
        .collect();
    let mut name = out.as_os_str().to_owned();
    name.push(".trunks");
    write(Path::new(&name), &trunks)?;
    println!(
        "  {} beams written to {}, and {} trunks",
        values.len() / 12,
        out.display(),
        trunks.len() / 5
    );
    Ok(())
}

/// Where within 0.8 m of `at` the scan agrees with the map best
/// ([`rne_slam::PointCloudMap::agreement`], 0.1 m wide), to 5 cm, the heading
/// kept: unlike a match, not pulled by what stands beside mapped surfaces.
fn consensus(map: &rne_slam::PointCloudMap, points: &[Vec3], at: Pose2d, z_m: f64) -> Pose2d {
    let best_of = |around: Pose2d, step: f64, reach: i32| {
        (-reach..=reach)
            .flat_map(|i| (-reach..=reach).map(move |j| (i, j)))
            .map(|(i, j)| {
                let (x, y) = (step * f64::from(i), step * f64::from(j));
                let pose = Pose2d::new(around.x_m + x, around.y_m + y, around.yaw_rad);
                (map.agreement(points, pose, z_m, 0.1), pose)
            })
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map_or(around, |(_, pose)| pose)
    };
    best_of(best_of(at, 0.1, 8), 0.05, 1)
}

/// A return, for [`parts`].
struct PartReturn {
    /// In the level sensor frame.
    at: Vec3,
    /// What its beam should end on ([`SOURCES`]; their number for nothing).
    source: usize,
    /// How much farther it is than that, meters.
    beyond_m: f64,
    height_m: f64,
    /// The eighth of the turn its beam points into.
    eighth: i64,
}

/// Parts of a scan's real (or simulated) returns to match on their own, by name, for
/// `--export-matches OUT --by-part`: without what the beams of one source
/// ([`SOURCES`]) return, without returns the static world lacks, and disjoint
/// halves. Each keeps the terrain's beams (they hold the height).
fn parts(city: &PlateauCity, s: &Placed, simulated: bool) -> Vec<(String, Vec<Vec3>)> {
    let mut sources = Sources::default();
    let returns: Vec<PartReturn> = s
        .beams
        .iter()
        .filter_map(|beam| {
            let range = if simulated {
                simulated_range(city, s, beam).map(|(r, _)| r)
            } else {
                beam.range
                    .filter(|r| (MIN_RANGE_M..=COMPARE_RANGE_M).contains(r))
            }?;
            let at = beam.origin + beam.dir * range;
            let world = rotate_z(at, s.sensor.yaw_rad);
            let ground = city.ground_m(s.sensor.x_m + world.x, s.sensor.y_m + world.y);
            let eighth = (beam.dir.y.atan2(beam.dir.x) / std::f64::consts::FRAC_PI_4).floor();
            let sim = static_range(city, s, beam);
            Some(PartReturn {
                at,
                source: sim.map_or(SOURCES.len(), |sim| sources.add(city, s, beam, sim)),
                beyond_m: sim.map_or(f64::NEG_INFINITY, |(t, _)| range - t),
                height_m: s.z_m + at.z - ground,
                eighth: eighth as i64,
            })
        })
        .collect();
    let only = |keep: &dyn Fn(&PartReturn) -> bool| {
        let kept: Vec<Vec3> = returns.iter().filter(|r| keep(r)).map(|r| r.at).collect();
        lidar3d::downsample(&kept)
    };
    let mut parts: Vec<(String, Vec<Vec3>)> = (1..SOURCES.len() - 1)
        .map(|k| {
            let name = SOURCES[k].replace(',', "");
            (format!("no {name}"), only(&|r| r.source != k))
        })
        .collect();
    let mut add = |name: &str, keep: &dyn Fn(&PartReturn) -> bool| {
        parts.push((name.to_string(), only(keep)));
    };
    add("no unmapped nearer", &|r| r.beyond_m > -UNMAPPED_NEARER_M);
    add("no beyond", &|r| r.beyond_m < UNMAPPED_NEARER_M);
    add("neither", &|r| r.beyond_m.abs() < UNMAPPED_NEARER_M);
    add("buildings", &|r| r.source <= 1);
    add("cloud", &|r| r.source == 0 || (2..=6).contains(&r.source));
    add("low", &|r| r.source == 0 || r.height_m < 4.5);
    add("high", &|r| r.source == 0 || r.height_m >= 4.5);
    add("even eighths", &|r| r.source == 0 || r.eighth % 2 == 0);
    add("odd eighths", &|r| r.source == 0 || r.eighth % 2 != 0);
    parts
}

/// The scans where the drive passes twice: within 5 m of one taken over two
/// minutes before or after, thinned to one every 2 m.
fn revisited<'a>(
    city: &PlateauCity,
    refs: &[Reference],
    scans: &[&'a Scan],
    mount: Mounting,
) -> Vec<&'a Scan> {
    let mut placed: Vec<(&Scan, Vec3)> = Vec::new();
    for scan in scans {
        if let Some((at, ..)) = sensor_at(city, refs, mount.gps_s(scan), mount) {
            if placed.last().is_none_or(|(_, p)| (at - *p).length() >= 2.0) {
                placed.push((scan, at));
            }
        }
    }
    let twice = |(scan, at): &(&Scan, Vec3)| {
        placed.iter().any(|(other, p)| {
            (other.unix_s - scan.unix_s).abs() > 120.0 && (p.x - at.x).hypot(p.y - at.y) < 5.0
        })
    };
    placed
        .iter()
        .filter(|s| twice(s))
        .map(|(scan, _)| *scan)
        .collect()
}

/// `--export-matches OUT [--scan-step N] [--by-part] [--revisits-only]`: how
/// far off the real and the simulated scans' matches from the true pose are, and how far walls a metre
/// out, and the sides of the point cloud's columns, would put them
/// ([`rne_slam::PointCloudMap::offset_error`]), for
/// `urbannav_matches.py`. A CSV line per match.
fn export_matches(
    city: &PlateauCity,
    refs: &[Reference],
    scans: &[&Scan],
    mount: Mounting,
    street: Option<&Street>,
    map: &rne_slam::PointCloudMap,
    out: &Path,
) -> Result<(), String> {
    let scans = if crate::flags::args().any(|a| a == "--revisits-only") {
        revisited(city, refs, scans, mount)
    } else {
        scans.to_vec()
    };
    let scans: Vec<&Scan> = scans.into_iter().step_by(scan_step()).collect();
    let by_consensus = crate::flags::args().any(|a| a == "--by-consensus");
    let by_part = crate::flags::args().any(|a| a == "--by-part");
    let lines = |scan: &&Scan| {
        let mut s = place(city, refs, scan, mount)?;
        let tow = scan.unix_s - GPS_WEEK_START_UNIX_S;
        if let Some(street) = street {
            s.vehicles = street.around(city, &s, tow);
        }
        let at = s.sensor;
        let line = |kind: &str, p: Vec<Vec3>| {
            // The search is slow: only the parts whose agreement tells.
            if by_consensus
                && !["real", "buildings", "cloud"]
                    .iter()
                    .any(|k| kind.ends_with(k))
            {
                return None;
            }
            let mut m = map.match_scan(&p, at, s.z_m, &measuring_config())?;
            if by_consensus {
                // The road is flat: it fits anywhere.
                let standing: Vec<Vec3> = p
                    .iter()
                    .filter(|p| {
                        let w = rotate_z(**p, at.yaw_rad);
                        s.z_m + p.z - city.ground_m(at.x_m + w.x, at.y_m + w.y) > 0.3
                    })
                    .copied()
                    .collect();
                (m.pose, m.z_m) = (consensus(map, &standing, at, s.z_m), s.z_m);
            }
            let of = |cloud: bool| {
                let sigma = move |n| f64::from(u8::from((n >= CLOUD_SURFACES) == cloud));
                map.offset_error(&p, &m, sigma, &measuring_config())
            };
            let (walls, cloud) = (of(false)?, of(true)?);
            let [own_x, own_y] = m.position_covariance_m2;
            let [walls_x, walls_y] = walls.position_covariance_m2;
            let [cloud_x, cloud_y] = cloud.position_covariance_m2;
            let values = [
                tow,
                at.x_m,
                at.y_m,
                at.yaw_rad,
                m.pose.x_m - at.x_m,
                m.pose.y_m - at.y_m,
                rne_nav::wrap_angle(m.pose.yaw_rad - at.yaw_rad),
                own_x[0],
                own_x[1],
                own_y[1],
                walls_x[0],
                walls_x[1],
                walls_y[1],
                walls.yaw_variance_rad2,
                cloud_x[0],
                cloud_x[1],
                cloud_y[1],
                cloud.yaw_variance_rad2,
                m.fit_fraction,
                m.inlier_fraction,
                f64::from(u8::from(usable(&m))),
            ];
            let values = values.map(|v| format!("{v:.7}")).join(",");
            Some(format!("{kind},{values}\n"))
        };
        let mut written = vec![
            line("real", points(city, &s, false)),
            line("simulated", points(city, &s, true)),
        ];
        if by_part {
            for (kind, p) in parts(city, &s, true) {
                written.push(line(&format!("simulated {kind}"), p));
            }
            for (kind, p) in parts(city, &s, false) {
                written.push(line(&kind, p));
            }
        }
        Some(written)
    };
    let workers = std::thread::available_parallelism().map_or(1, usize::from);
    let written: Vec<String> = std::thread::scope(|scope| {
        let handles: Vec<_> = scans
            .chunks(scans.len().div_ceil(workers).max(1))
            .map(|part| scope.spawn(|| part.iter().filter_map(lines).collect::<Vec<_>>()))
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().expect("a matching thread"))
            .flatten()
            .flatten()
            .collect()
    });
    let header = "kind,tow_s,x,y,yaw,dx,dy,dyaw,own_xx,own_xy,own_yy,\
                  walls_xx,walls_xy,walls_yy,walls_yaw,\
                  cloud_xx,cloud_xy,cloud_yy,cloud_yaw,fit,inliers,usable\n";
    std::fs::write(out, header.to_string() + &written.concat())
        .map_err(|e| format!("{}: {e}", out.display()))?;
    println!("  {} matches written to {}", written.len(), out.display());
    Ok(())
}

/// Ways of matching a scan from a start off the truth, set side by side
/// by `--robust-match`.
#[derive(Clone, Copy, Debug)]
enum Matcher {
    /// One match with the example's settings (1 m correspondences).
    Plain,
    /// Correspondences within 3 m, then 2 m, then 1 m (Huber 0.3, 0.2,
    /// 0.1 m), each from where the last ended: a start a metre or two
    /// degrees off leaves far points more than 1 m from their surfaces.
    CoarseToFine,
    /// Plain matches from the start's yaw and 1.5° and 3° either side,
    /// keeping the one with the most of the scan on the map.
    YawStarts,
    /// [`Matcher::YawStarts`], each start coarse to fine.
    YawStartsCoarseToFine,
    /// A plain match without the remapping that keeps the start's
    /// position along a weakly pinned direction.
    NoRemap,
    /// [`Matcher::YawStarts`] without that remapping.
    YawStartsNoRemap,
}

impl Matcher {
    /// The ones `--robust-match` runs.
    const RUN: [Matcher; 6] = [
        Matcher::Plain,
        Matcher::CoarseToFine,
        Matcher::YawStarts,
        Matcher::YawStartsCoarseToFine,
        Matcher::NoRemap,
        Matcher::YawStartsNoRemap,
    ];

    fn run(
        self,
        map: &rne_slam::PointCloudMap,
        scan: &[Vec3],
        start: Pose2d,
        z_m: f64,
    ) -> Option<PointCloudMatch> {
        let mut config = measuring_config();
        if matches!(self, Matcher::NoRemap | Matcher::YawStartsNoRemap) {
            config.remap_weak_ratio = 0.0;
        }
        match self {
            Matcher::Plain | Matcher::NoRemap => map.match_scan(scan, start, z_m, &config),
            Matcher::YawStartsCoarseToFine => [-3.0_f64, -1.5, 0.0, 1.5, 3.0]
                .into_iter()
                .filter_map(|d| {
                    let s = Pose2d::new(start.x_m, start.y_m, start.yaw_rad + d.to_radians());
                    Matcher::CoarseToFine.run(map, scan, s, z_m)
                })
                .max_by(|a, b| a.fit_fraction.total_cmp(&b.fit_fraction)),
            Matcher::CoarseToFine => {
                let (mut pose, mut z) = (start, z_m);
                for (gate, huber) in [(3.0, 0.3), (2.0, 0.2)] {
                    let coarse = rne_slam::PointCloudMatchConfig {
                        max_correspondence_distance_m: gate,
                        huber_m: huber,
                        ..config
                    };
                    if let Some(m) = map.match_scan(scan, pose, z, &coarse) {
                        (pose, z) = (m.pose, m.z_m);
                    }
                }
                map.match_scan(scan, pose, z, &config)
            }
            Matcher::YawStarts | Matcher::YawStartsNoRemap => [-3.0_f64, -1.5, 0.0, 1.5, 3.0]
                .into_iter()
                .filter_map(|d| {
                    let s = Pose2d::new(start.x_m, start.y_m, start.yaw_rad + d.to_radians());
                    map.match_scan(scan, s, z_m, &config)
                })
                .max_by(|a, b| a.fit_fraction.total_cmp(&b.fit_fraction)),
        }
    }
}

/// `--robust-match`: every eighth scan, real and simulated, matched by
/// each [`Matcher`] from the start 1 m and 2° off the truth.
fn robust_match(
    city: &PlateauCity,
    refs: &[Reference],
    scans: &[&Scan],
    mount: Mounting,
    street: Option<&Street>,
    map: &rne_slam::PointCloudMap,
) {
    let mut real: Vec<Matches> = Matcher::RUN.iter().map(|_| Matches::default()).collect();
    let mut sim: Vec<Matches> = Matcher::RUN.iter().map(|_| Matches::default()).collect();
    let mut truth = Matches::default();
    for scan in scans.iter().step_by(8) {
        let Some(mut s) = place(city, refs, scan, mount) else {
            continue;
        };
        if let Some(street) = street {
            s.vehicles = street.around(city, &s, scan.unix_s - GPS_WEEK_START_UNIX_S);
        }
        let a = s.sensor.x_m + s.sensor.y_m;
        let start = Pose2d::new(
            s.sensor.x_m + a.cos(),
            s.sensor.y_m + a.sin(),
            s.sensor.yaw_rad + 2.0_f64.to_radians(),
        );
        let (r, m) = (points(city, &s, false), points(city, &s, true));
        truth.add(Matcher::Plain.run(map, &r, s.sensor, s.z_m), s.sensor);
        for (k, matcher) in Matcher::RUN.iter().enumerate() {
            real[k].add(matcher.run(map, &r, start, s.z_m), s.sensor);
            sim[k].add(matcher.run(map, &m, start, s.z_m), s.sensor);
        }
    }
    truth.print("real scans, Plain, from the true pose");
    for (k, matcher) in Matcher::RUN.iter().enumerate() {
        std::mem::take(&mut real[k]).print(&format!("real scans, {matcher:?}"));
        std::mem::take(&mut sim[k]).print(&format!("simulated scans, {matcher:?}"));
    }
}

/// Time, s, a revisit must come after (or before) a scan to count.
const REVISIT_AFTER_S: f64 = 120.0;

/// `--self-map`: each scan where the drive comes back within 5 m of
/// itself, matched against a map made from the real scans of the other
/// visit (the drive split at half time), from the true pose and from a
/// start 1 m and 2° off. The map is the street as it was that morning,
/// placed with the same mounting, so what this does not fit is neither
/// the model nor the years since the survey.
fn self_map(city: &PlateauCity, refs: &[Reference], scans: &[&Scan], mount: Mounting) {
    let started = std::time::Instant::now();
    let placed: Vec<Placed> = scans
        .iter()
        .filter_map(|s| place(city, refs, s, mount))
        .collect();
    let half = placed.len() / 2;
    let world = |s: &Placed| -> Vec<Vec3> {
        let origin = Vec3::new(s.sensor.x_m, s.sensor.y_m, s.z_m);
        points(city, s, false)
            .into_iter()
            .map(|p| origin + rotate_z(p, s.sensor.yaw_rad))
            .collect()
    };
    let build = |part: &[Placed]| {
        let all: Vec<Vec3> = part.iter().flat_map(world).collect();
        let points = rne_slam::voxel_downsample(&all, 0.2);
        let normals = rne_slam::estimate_normals(&points, 0.6);
        let (kept, normals): (Vec<Vec3>, Vec<Vec3>) = points
            .into_iter()
            .zip(normals)
            .filter_map(|(p, n)| n.map(|n| (p, n)))
            .unzip();
        rne_slam::PointCloudMap::new(&kept, &normals, 1.0).expect("scan map")
    };
    let maps = [build(&placed[..half]), build(&placed[half..])];
    println!(
        "  maps from the drive's own scans: {} and {} points ({:.0} s)",
        maps[0].len(),
        maps[1].len(),
        started.elapsed().as_secs_f64()
    );
    let config = measuring_config();
    let (mut held, mut off) = (Matches::default(), Matches::default());
    let mut pairs = Revisits::default();
    for (k, s) in placed.iter().enumerate() {
        // Scans are a second apart: a revisit is another visit's scan within
        // 5 m, more than REVISIT_AFTER_S away in time.
        let other = if k < half {
            half..placed.len()
        } else {
            0..half
        };
        let revisit = other
            .into_iter()
            .filter(|&j| k.abs_diff(j) as f64 > REVISIT_AFTER_S)
            .map(|j| {
                let o = &placed[j];
                (
                    (o.sensor.x_m - s.sensor.x_m).hypot(o.sensor.y_m - s.sensor.y_m),
                    j,
                )
            })
            .filter(|(d, _)| *d < 5.0)
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, j)) = revisit else {
            continue;
        };
        let map = &maps[usize::from(k < half)];
        let scan = points(city, s, false);
        let m = map.match_scan(&scan, s.sensor, s.z_m, &config);
        if let Some(m) = &m {
            pairs.add(&placed, k, j, m);
        }
        held.add(m, s.sensor);
        let a = s.sensor.x_m + s.sensor.y_m;
        let start = Pose2d::new(
            s.sensor.x_m + a.cos(),
            s.sensor.y_m + a.sin(),
            s.sensor.yaw_rad + 2.0_f64.to_radians(),
        );
        off.add(map.match_scan(&scan, start, s.z_m, &config), s.sensor);
    }
    held.print("real scans on the other visit's map, from the true pose");
    pairs.print(mount);
    off.print("real scans on the other visit's map, from a start 1 m and 2° off");
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(tow_s: f64, heading_deg: f64) -> Reference {
        Reference {
            tow_s,
            lat_deg: 35.0,
            lon_deg: 139.0,
            height_m: 40.0,
            roll_deg: 0.0,
            pitch_deg: 0.0,
            heading_deg,
        }
    }

    #[test]
    fn a_mounting_s_clock_drifts_about_the_middle_of_the_drive() {
        let steady = mounting_from("9,0,0.5,-0.9,0.5,-14,0.1", (0.0, 0.0)).expect("7 values");
        let drifting = mounting_from("9,0,0.5,-0.9,0.5,-14,0.1,32", (0.0, 0.0)).expect("8 values");
        let after = |s: f64| Scan {
            unix_s: GPS_WEEK_START_UNIX_S + DRIVE_MIDDLE_S + s,
            beams: Vec::new(),
        };
        let clock = |m: &Mounting, s: f64| m.gps_s(&after(s)) - DRIVE_MIDDLE_S - s;
        assert!((clock(&steady, 1000.0) - 0.5).abs() < 1.0e-5);
        assert!((clock(&drifting, 0.0) - 0.5).abs() < 1.0e-5);
        assert!((clock(&drifting, 1000.0) - 0.532).abs() < 1.0e-5);
        assert!(mounting_from("9,0,0.5", (0.0, 0.0)).is_none());
    }

    #[test]
    fn heading_interpolates_the_short_way_round() {
        let refs = [at(0.0, 350.0), at(0.1, 10.0)];
        let r = reference_at(&refs, 0.05).expect("between");
        assert!(
            (r.heading_deg.rem_euclid(360.0) - 0.0).abs() < 1.0e-9
                || (r.heading_deg - 360.0).abs() < 1.0e-9
        );
        let r = reference_at(&[at(0.0, 10.0), at(0.1, 20.0)], 0.025).expect("between");
        assert!((r.heading_deg - 12.5).abs() < 1.0e-9);
        // Outside the trajectory, or across a gap, there is no pose.
        assert!(reference_at(&refs, 0.2).is_none());
        assert!(reference_at(&[at(0.0, 0.0), at(1.0, 0.0)], 0.5).is_none());
    }

    #[test]
    fn nose_up_pitch_and_right_down_roll_tilt_the_beams() {
        let pitch = 10.0_f64.to_radians();
        let forward = level(Vec3::new(1.0, 0.0, 0.0), 0.0, pitch);
        assert!((forward.z - pitch.sin()).abs() < 1.0e-12);
        let roll = 5.0_f64.to_radians();
        let left = level(Vec3::new(0.0, 1.0, 0.0), roll, 0.0);
        assert!((left.z - roll.sin()).abs() < 1.0e-12);
    }

    #[test]
    fn the_road_under_a_tilted_sensor_gives_its_tilt() {
        // A sensor 2 m above a flat road, pitched 15° nose down and rolled
        // 3° right side down.
        let (roll, pitch) = (3.0_f64.to_radians(), -15.0_f64.to_radians());
        let mut beams = Vec::new();
        for a in 0..360 {
            for e in 0..32 {
                let (az, el) = (
                    f64::from(a).to_radians(),
                    (-25.0 + f64::from(e)).to_radians(),
                );
                let d = Vec3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin());
                let down = -level(d, roll, pitch).z;
                let range = if down > 0.0 { 2.0 / down } else { 0.0 };
                beams.push((az as f32, el as f32, range as f32));
            }
        }
        let scan = Scan { unix_s: 0.0, beams };
        let ((r, p), h) = ground_tilt(&[&scan]);
        assert!((h - 2.0).abs() < 0.05, "height {h}");
        assert!(
            (r - roll).abs() < 0.2_f64.to_radians(),
            "roll {}",
            r.to_degrees()
        );
        assert!(
            (p - pitch).abs() < 0.2_f64.to_radians(),
            "pitch {}",
            p.to_degrees()
        );
    }
}
