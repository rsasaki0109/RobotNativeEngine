//! A 16-ring 3D LiDAR on the robot, ray traced through the PLATEAU mesh,
//! and its prior map: points sampled from the same mesh and the terrain.

use crate::crowd::{Air, Weather, PEDESTRIAN_HEIGHT_M, PEDESTRIAN_RADIUS_M};
use crate::nav::gaussian;
use crate::plateau::PlateauCity;
use crate::traffic::{vehicle_range, Movers};
use rne_adapter_lidarloc::{GlobalSearch, LidarLoc, LidarLocConfig, Reacquisition, Tracking};
use rne_core::DeterministicRng;
use rne_math::Vec3;
use rne_math::{DQuat, Mat4};
use rne_nav::Pose2d;
use rne_slam::{voxel_downsample, PointCloudMap, PointCloudMatch, PointCloudMatchConfig};

/// Rings from -15 to +15 degrees, 2 degrees apart (a VLP-16-like sensor).
pub(crate) const RINGS: usize = 16;
/// Azimuth steps per revolution.
pub(crate) const AZIMUTHS: usize = 360;
/// Azimuth steps per revolution of a real VLP-16 at 10 Hz (0.2 degrees), for
/// pictures (`--render-overlay`); the localizer uses every fifth of them.
pub(crate) const FULL_AZIMUTHS: usize = 1800;
/// Maximum range, meters.
pub(crate) const RANGE_M: f64 = 60.0;
/// Height of the sensor above the ground, meters; it is held level.
pub(crate) const SENSOR_HEIGHT_M: f64 = 0.6;
const NOISE_M: f64 = 0.02;
/// Map points are kept up to this height above the local ground, meters
/// (the top ring reaches 0.6 + 60 tan 15° ≈ 16.7 m at full range).
pub(crate) const MAP_MAX_HEIGHT_M: f64 = 18.0;
/// Spacing of the map's samples on facades and the ground, meters.
pub(crate) const MAP_SPACING_M: f64 = 0.4;
/// Scan voxel size for matching, meters.
const SCAN_VOXEL_M: f64 = 0.6;

fn elevation(ring: usize) -> f64 {
    (-15.0 + 2.0 * ring as f64).to_radians()
}

/// One scan in the level sensor frame (x forward), from the sensor at
/// `pose` (planar) and height `ground_m + SENSOR_HEIGHT_M`. Pedestrians are
/// upright cylinders; rain drops returns, adds noise and returns some beams
/// early off drops; fog and snow shorten the reach and return beams off
/// themselves ([`Air::through`]). The random draws per ray are fixed, so runs stay
/// comparable. With `sweep`, the robot's forward speed and turn rate, the
/// scan is not instantaneous: the head turns once in [`SWEEP_S`], each
/// azimuth is measured from where the sensor was then, and the points are
/// reported in the frame at `pose` (the end of the sweep) without
/// deskewing, as a spinning LiDAR's driver hands them over.
#[allow(clippy::too_many_arguments)]
pub(crate) fn scan(
    city: &PlateauCity,
    movers: &Movers,
    weather: Weather,
    pose: Pose2d,
    ground_m: f64,
    sweep: Option<(f64, f64)>,
    rng: &mut DeterministicRng,
) -> Vec<Vec3> {
    scan_in_steps(AZIMUTHS, city, movers, weather, pose, ground_m, sweep, rng)
}

/// [`scan`] with other than [`AZIMUTHS`] steps per revolution.
#[allow(clippy::too_many_arguments)]
pub(crate) fn scan_in_steps(
    azimuths: usize,
    city: &PlateauCity,
    movers: &Movers,
    weather: Weather,
    pose: Pose2d,
    ground_m: f64,
    sweep: Option<(f64, f64)>,
    rng: &mut DeterministicRng,
) -> Vec<Vec3> {
    let (rain, air) = (weather.rain, weather.air);
    let end = Vec3::new(pose.x_m, pose.y_m, ground_m + SENSOR_HEIGHT_M);
    let mut out = Vec::with_capacity(RINGS * azimuths);
    for ring in 0..RINGS {
        let (sin_el, cos_el) = elevation(ring).sin_cos();
        for k in 0..azimuths {
            let az = std::f64::consts::TAU * k as f64 / azimuths as f64;
            // Where the sensor was when it measured this azimuth: `ago`
            // seconds before the end of the sweep, moving back along the arc.
            let (origin, yaw) = match sweep {
                Some((v, w)) => {
                    let ago = SWEEP_S * (1.0 - k as f64 / azimuths as f64);
                    let yaw = pose.yaw_rad - w * ago;
                    let heading = pose.yaw_rad - 0.5 * w * ago;
                    let back = v * ago;
                    (
                        Vec3::new(
                            end.x - back * heading.cos(),
                            end.y - back * heading.sin(),
                            end.z,
                        ),
                        yaw,
                    )
                }
                None => (end, pose.yaw_rad),
            };
            let (noise, drop, rain_hit, rain_range) = (
                gaussian(rng),
                rng.uniform_f64(0.0, 1.0),
                rng.uniform_f64(0.0, 1.0),
                rng.uniform_f64(0.3, 4.0),
            );
            // Three more in fog or snow only, so clear runs are as before.
            let air_draws = if air == Air::Clear {
                [0.0; 3]
            } else {
                [(); 3].map(|()| rng.uniform_f64(0.0, 1.0))
            };
            let (sin_w, cos_w) = (yaw + az).sin_cos();
            let world = Vec3::new(cos_el * cos_w, cos_el * sin_w, sin_el);
            let solid = match city.cloud_world.as_ref() {
                Some(w) => w.mesh_range(origin, world, RANGE_M),
                None => city.mesh.raycast(origin, world, RANGE_M),
            };
            let mut range = solid.map_or(f64::INFINITY, |(t, _)| t);
            if let Some(t) = ground_hit(city, origin, world, range) {
                range = t;
            }
            if let Some(t) = city
                .cloud_world
                .as_ref()
                .and_then(|w| w.voxels.raycast(origin, world, range.min(RANGE_M)))
            {
                range = t;
            }
            if let Some(t) = person_hit(city, &movers.people, origin, world) {
                range = range.min(t);
            }
            if let Some(t) = vehicle_range(&movers.vehicles, origin, world) {
                range = range.min(t);
            }
            let seen = (range.is_finite() && range <= RANGE_M).then_some(range);
            let Some(range) = air.through(seen, air_draws).filter(|&r| r <= RANGE_M) else {
                continue;
            };
            let range = if rain {
                if drop < 0.15 {
                    continue;
                }
                if rain_hit < 0.02 && rain_range < range {
                    rain_range
                } else {
                    range + 3.0 * NOISE_M * noise
                }
            } else {
                range + NOISE_M * noise
            };
            if sweep.is_some() {
                // The point in the world, then in the frame at the end.
                let p = origin + world * range - end;
                let (sin_y, cos_y) = pose.yaw_rad.sin_cos();
                out.push(Vec3::new(
                    cos_y * p.x + sin_y * p.y,
                    -sin_y * p.x + cos_y * p.y,
                    p.z,
                ));
            } else {
                let (sin_a, cos_a) = az.sin_cos();
                out.push(Vec3::new(cos_el * cos_a, cos_el * sin_a, sin_el) * range);
            }
        }
    }
    out
}

/// Time the LiDAR's head takes to turn once, seconds (10 Hz).
pub(crate) const SWEEP_S: f64 = 0.1;

/// First crossing of the terrain along a downward ray before `max_t`.
pub(crate) fn ground_hit(city: &PlateauCity, origin: Vec3, dir: Vec3, max_t: f64) -> Option<f64> {
    if dir.z >= -1.0e-3 {
        return None;
    }
    // The terrain is smooth: a few fixed-point steps on its height.
    let mut t = (origin.z - city.ground_m(origin.x, origin.y)) / -dir.z;
    for _ in 0..4 {
        let p = origin + dir * t;
        t = (origin.z - city.ground_m(p.x, p.y)) / -dir.z;
    }
    (t > 0.0 && t < max_t).then_some(t)
}

/// Range to the nearest pedestrian (an upright cylinder) along a ray.
fn person_hit(city: &PlateauCity, people: &[(f64, f64)], origin: Vec3, dir: Vec3) -> Option<f64> {
    let horizontal = dir.x.hypot(dir.y);
    if horizontal < 1.0e-9 {
        return None;
    }
    let (dx, dy) = (dir.x / horizontal, dir.y / horizontal);
    people
        .iter()
        .filter_map(|&(px, py)| {
            let (fx, fy) = (origin.x - px, origin.y - py);
            let b = fx * dx + fy * dy;
            let c = fx * fx + fy * fy - PEDESTRIAN_RADIUS_M * PEDESTRIAN_RADIUS_M;
            let disc = b * b - c;
            let along = -b - disc.max(0.0).sqrt();
            if disc < 0.0 || along <= 0.0 {
                return None;
            }
            let t = along / horizontal;
            let z = origin.z + dir.z * t - city.ground_m(px, py);
            (0.0..=PEDESTRIAN_HEIGHT_M).contains(&z).then_some(t)
        })
        .fold(None, |best: Option<f64>, t| {
            Some(best.map_or(t, |b| b.min(t)))
        })
}

/// How the prior map differs from the city, by stretches of the route
/// (meters along it: a point belongs to the stretch its nearest route point
/// lies in).
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct MapEdit {
    /// Nothing mapped here yet.
    pub gap: Option<(f64, f64)>,
    /// The buildings here were rebuilt since the survey: the map has their
    /// facades this far (east, north, meters) from where they stand.
    pub shift: Option<((f64, f64), (f64, f64))>,
    /// An aged survey ([`Aging`], [`phantom_cars`]) instead of the world's
    /// exact surfaces.
    pub aged: bool,
}

/// `--map-warp SIGMA_M[,LENGTH_M]`: a smooth random shift of the whole prior
/// map, walls and point cloud alike, another one with `--warp-seed K`. Its
/// east and north parts have the standard deviation `SIGMA_M` and the
/// correlation `exp(-d² / 2 LENGTH_M²)` over the distance `d`: UrbanNav's real
/// scans show 0.27 m and 30 m in Shinjuku.
pub(crate) struct Warp {
    /// Wave numbers (radians per meter) and the phases of the two parts.
    waves: Vec<[f64; 4]>,
    amplitude_m: f64,
}

/// Waves summed in a [`Warp`].
const WARP_WAVES: u64 = 48;

impl Warp {
    pub(crate) fn from_flag() -> Option<Self> {
        let seed = crate::flags::args()
            .skip_while(|a| a != "--warp-seed")
            .nth(1)
            .map_or(0, |v| v.parse().expect("--warp-seed K"));
        Self::sized("--map-warp", "30", seed)
    }

    /// `--pass-error SIGMA_M[,LENGTH_M]`: how far off the matches of one pass
    /// (one seed of the noise) are for reasons that are gone the next time.
    /// UrbanNav's real scans show about 0.15 m and 6 m. That is too short
    /// for a warp of the map, which a scan would average out, so it is added
    /// to the matches themselves.
    pub(crate) fn of_pass(seed: u64) -> Option<Self> {
        Self::sized("--pass-error", "6", 0x9A55 + seed)
    }

    /// The shift of `flag SIGMA_M[,LENGTH_M]`.
    fn sized(flag: &str, length_m: &str, seed: u64) -> Option<Self> {
        let given = crate::flags::args().skip_while(|a| a != flag).nth(1)?;
        let (sigma, length) = given.split_once(',').unwrap_or((&given, length_m));
        let number = |v: &str| -> f64 {
            v.parse()
                .ok()
                .filter(|v| *v > 0.0)
                .unwrap_or_else(|| panic!("{flag} {given}: positive numbers"))
        };
        Some(Self::new(number(sigma), number(length), seed))
    }

    fn new(sigma_m: f64, length_m: f64, seed: u64) -> Self {
        let waves = (0..WARP_WAVES)
            .map(|k| {
                let u = |salt| unit_hash(seed << 16 | k, salt);
                // A Gaussian correlation has Gaussian wave numbers.
                let radius = (-2.0 * (1.0 - u(81)).ln()).sqrt() / length_m;
                let (sin, cos) = (std::f64::consts::TAU * u(82)).sin_cos();
                let [east, north] = [u(83), u(84)].map(|u| std::f64::consts::TAU * u);
                [radius * cos, radius * sin, east, north]
            })
            .collect();
        Self {
            waves,
            amplitude_m: sigma_m * (2.0 / WARP_WAVES as f64).sqrt(),
        }
    }

    /// Where the map has the point that stands at `p`.
    pub(crate) fn moved(&self, p: Vec3) -> Vec3 {
        let (mut east, mut north) = (0.0, 0.0);
        for [kx, ky, a, b] in &self.waves {
            let phase = kx * p.x + ky * p.y;
            east += (phase + a).cos();
            north += (phase + b).cos();
        }
        p + Vec3::new(east, north, 0.0) * self.amplitude_m
    }

    /// `m`, off by the shift where it lies.
    pub(crate) fn misplaced(&self, mut m: PointCloudMatch) -> PointCloudMatch {
        let at = self.moved(Vec3::new(m.pose.x_m, m.pose.y_m, 0.0));
        (m.pose.x_m, m.pose.y_m) = (at.x, at.y);
        m
    }

    /// Says how far off the map is along `route` (RMS per axis).
    pub(crate) fn describe(&self, route: &[(f64, f64)]) {
        let square: f64 = route
            .iter()
            .map(|&(x, y)| {
                let p = Vec3::new(x, y, 0.0);
                (self.moved(p) - p).length_squared()
            })
            .sum();
        println!(
            "  the 3D map is warped, {:.2} m per axis along the route (RMS)",
            (0.5 * square / route.len().max(1) as f64).sqrt()
        );
    }
}

/// The 3D LiDAR's prior map: indexed for matching, and its points (for
/// lidar_localization_ros2's registration with `--lidarloc`).
pub(crate) struct Map3d {
    pub(crate) cloud: PointCloudMap,
    pub(crate) points: Vec<Vec3>,
}

/// A fixed pseudo-random number in [0, 1) for `key` and `salt`.
pub(crate) fn unit_hash(key: u64, salt: u64) -> f64 {
    let mut h = key.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ salt.wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
    h ^= h >> 31;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 29;
    (h >> 11) as f64 / (1_u64 << 53) as f64
}

/// A fixed standard normal draw for a point (Box-Muller on two hashes).
fn point_gaussian(p: Vec3, salt: u64) -> f64 {
    let key = ((p.x * 1000.0) as i64 as u64)
        ^ ((p.y * 1000.0) as i64 as u64).rotate_left(21)
        ^ ((p.z * 1000.0) as i64 as u64).rotate_left(42);
    let u1 = unit_hash(key, salt).max(1.0e-12);
    let u2 = unit_hash(key, salt ^ 0x5555);
    (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
}

/// An aged survey (`--aged-map`): where a map point ends up, if anywhere.
/// The survey's own error is 2 cm of noise per point and a slow warp of up
/// to about 8 cm across the area (a SLAM map's drift); since then a third
/// of the street furniture and a quarter of the trees and hedges have gone
/// or moved, so the map has none of them.
struct Aging;

impl Aging {
    const NOISE_M: f64 = 0.02;
    const FURNITURE_GONE: f64 = 0.35;
    const VEGETATION_GONE: f64 = 0.25;

    /// Whether the map still has an object (by the mesh's object id).
    fn keeps(object: u32, vegetation: bool) -> bool {
        let gone = if object >= 1_000_000 {
            Self::FURNITURE_GONE
        } else if vegetation {
            Self::VEGETATION_GONE
        } else {
            0.0
        };
        unit_hash(u64::from(object), 0xA6ED) >= gone
    }

    /// Where the survey put a point.
    fn surveyed(p: Vec3) -> Vec3 {
        let w =
            |x: f64, period: f64, phase: f64| (std::f64::consts::TAU * x / period + phase).sin();
        let warp = Vec3::new(
            0.05 * w(p.x, 180.0, 0.3) + 0.03 * w(p.y, 130.0, 1.1),
            0.05 * w(p.y, 170.0, 2.0) + 0.03 * w(p.x, 120.0, 0.7),
            0.02 * w(p.x + p.y, 150.0, 1.7),
        );
        let noise = Vec3::new(
            point_gaussian(p, 1),
            point_gaussian(p, 2),
            point_gaussian(p, 3),
        ) * Self::NOISE_M;
        p + warp + noise
    }
}

/// Cars parked at the kerb when the map was surveyed and gone since
/// (`--aged-map`): every 45-75 m along the route, 3.5 m to one side where
/// the street is open and built up, the box surfaces of a 4.4 x 1.8 x 1.5 m
/// car.
fn phantom_cars(city: &PlateauCity, route: &[(f64, f64)]) -> (Vec<Vec3>, Vec<Vec3>) {
    let (mut points, mut normals) = (Vec::new(), Vec::new());
    let (mut walked, mut next, mut k) = (0.0, 30.0, 0_u64);
    for leg in route.windows(2) {
        let (a, b) = (leg[0], leg[1]);
        let length = (b.0 - a.0).hypot(b.1 - a.1);
        if length < 1.0e-6 {
            continue;
        }
        let (dx, dy) = ((b.0 - a.0) / length, (b.1 - a.1) / length);
        while next < walked + length {
            let s = next - walked;
            let side = if unit_hash(k, 0xCA5) < 0.5 { 1.0 } else { -1.0 };
            let (cx, cy) = (
                a.0 + dx * s - dy * side * 3.5,
                a.1 + dy * s + dx * side * 3.5,
            );
            let ground = city.ground_m(cx, cy);
            // Parked where the street is built up: a facade within 20 m
            // across from the kerb.
            let built_up = [1.0, -1.0].iter().any(|s: &f64| {
                city.mesh
                    .raycast(
                        Vec3::new(cx, cy, ground + 1.0),
                        Vec3::new(-dy * s, dx * s, 0.0),
                        20.0,
                    )
                    .is_some()
            });
            let free = built_up
                && !city.mesh.contains(Vec3::new(cx, cy, ground + 0.8))
                && crate::nav::distance_to_route(route, cx, cy) > 2.6;
            if free {
                let along = Vec3::new(dx, dy, 0.0);
                let across = Vec3::new(-dy, dx, 0.0);
                let centre = Vec3::new(cx, cy, ground + 0.75);
                let half = [2.2, 0.9, 0.75];
                let axes = [along, across, Vec3::Z];
                for (f, axis) in axes.iter().enumerate() {
                    for sign in [-1.0, 1.0] {
                        let (u, v) = ((f + 1) % 3, (f + 2) % 3);
                        let (nu, nv) = (
                            (2.0 * half[u] / MAP_SPACING_M).ceil() as i32,
                            (2.0 * half[v] / MAP_SPACING_M).ceil() as i32,
                        );
                        for i in 0..=nu {
                            for j in 0..=nv {
                                let pu = -half[u] + 2.0 * half[u] * f64::from(i) / f64::from(nu);
                                let pv = -half[v] + 2.0 * half[v] * f64::from(j) / f64::from(nv);
                                points.push(
                                    centre + *axis * (sign * half[f]) + axes[u] * pu + axes[v] * pv,
                                );
                                normals.push(*axis * sign);
                            }
                        }
                    }
                }
            }
            k += 1;
            next += 45.0 + 30.0 * unit_hash(k, 0xD15);
        }
        walked += length;
    }
    (points, normals)
}

/// `--wall-error SIGMA_M[,REST_M]`: how far the localizer takes each wall of
/// the map to be off along its normal, and a match for everything else.
pub(crate) fn wall_error() -> Option<(f64, f64)> {
    static ERROR: std::sync::OnceLock<Option<(f64, f64)>> = std::sync::OnceLock::new();
    *ERROR.get_or_init(|| {
        let value = crate::flags::args()
            .skip_while(|a| a != "--wall-error")
            .nth(1)?;
        parse_wall_error(&value)
    })
}

fn parse_wall_error(value: &str) -> Option<(f64, f64)> {
    let (walls, rest) = value.split_once(',').unwrap_or((value, "0.03"));
    let [walls, rest] = [walls, rest].map(|v| v.parse().ok().filter(|v: &f64| *v > 0.0));
    Some((walls?, rest?))
}

/// `m` with how far walls off by [`wall_error`] may have put it.
pub(crate) fn with_wall_error(
    map: &PointCloudMap,
    points: &[Vec3],
    mut m: PointCloudMatch,
) -> PointCloudMatch {
    if let Some((sigma_m, _)) = wall_error() {
        m.map_error = map.offset_error(points, &m, |_| sigma_m, &match_config());
    }
    m
}

/// The side of its building a wall is on, the eighth of the compass it faces;
/// `None` for roofs and ground. The walls of a side are off together.
pub(crate) fn wall_side(normal: Vec3) -> Option<u8> {
    (normal.z.abs() < 0.3).then(|| {
        (normal.y.atan2(normal.x) / std::f64::consts::FRAC_PI_4)
            .round()
            .rem_euclid(8.0) as u8
    })
}

/// Numbers for [`PointCloudMap::with_surfaces`]: one per side of a building.
#[derive(Default)]
pub(crate) struct WallNumbers(std::collections::HashMap<(u32, u8), u32>);

impl WallNumbers {
    /// The number of the wall `triangle` is part of, 0 for a roof or ground.
    pub(crate) fn of(&mut self, triangle: &rne_gnss::MeshTriangle) -> u32 {
        wall_side(triangle.normal).map_or(0, |side| {
            let next = self.0.len() as u32 + 1;
            *self.0.entry((triangle.object, side)).or_insert(next)
        })
    }
}

/// The prior map: the mesh's surfaces and the open terrain within
/// `corridor_m` of the route, up to `MAP_MAX_HEIGHT_M` above the ground,
/// sampled every `MAP_SPACING_M`, with exact normals, as edited by `edit`,
/// and the `extra` points with their normals (a surveyed point cloud).
/// Prints its size.
pub(crate) fn build_map(
    city: &PlateauCity,
    route: &[(f64, f64)],
    corridor_m: f64,
    edit: MapEdit,
    extra: &[(Vec3, Vec3)],
) -> Map3d {
    let started = std::time::Instant::now();
    let within = |s: f64, range: (f64, f64)| (range.0..=range.1).contains(&s);
    // Where a sample goes in the map, if anywhere.
    let place = |p: Vec3, facade: bool| {
        let (d, s) = crate::nav::station_on_route(route, p.x, p.y);
        if d > corridor_m || edit.gap.is_some_and(|g| within(s, g)) {
            return None;
        }
        match edit.shift {
            Some((range, (dx, dy))) if facade && within(s, range) => {
                Some(Vec3::new(p.x + dx, p.y + dy, p.z))
            }
            _ => Some(p),
        }
    };
    let (mut points, mut normals, mut walls) = (Vec::new(), Vec::new(), Vec::new());
    let mut numbers = WallNumbers::default();
    for triangle in city.mesh.triangles() {
        let vegetation =
            city.scenery.is_some() && triangle.material == rne_gnss::SurfaceMaterial::ABSORBER;
        if edit.aged && !Aging::keeps(triangle.object, vegetation) {
            continue;
        }
        let [a, b, c] = triangle.vertices;
        let normal = triangle.normal;
        let wall = numbers.of(triangle);
        let longest = (b - a).length().max((c - b).length()).max((a - c).length());
        let k = (longest / MAP_SPACING_M).ceil().max(1.0) as usize;
        for i in 0..=k {
            for j in 0..=(k - i) {
                let (u, v) = (i as f64 / k as f64, j as f64 / k as f64);
                let p = a + (b - a) * u + (c - a) * v;
                let height = p.z - city.ground_m(p.x, p.y);
                if height <= MAP_MAX_HEIGHT_M {
                    if let Some(q) = place(p, height > 0.5) {
                        points.push(if edit.aged { Aging::surveyed(q) } else { q });
                        normals.push(normal);
                        walls.push(wall);
                    }
                }
            }
        }
    }
    // The open ground, with normals from the terrain's slope.
    if let Some((lo, hi)) = city.mesh.bounds() {
        let mut y = lo.y;
        while y <= hi.y {
            let mut x = lo.x;
            while x <= hi.x {
                let z = city.ground_m(x, y);
                if place(Vec3::new(x, y, z), false).is_some()
                    && !city.mesh.contains(Vec3::new(x, y, z + 0.3))
                {
                    {
                        let e = 0.5;
                        let gx = (city.ground_m(x + e, y) - city.ground_m(x - e, y)) / (2.0 * e);
                        let gy = (city.ground_m(x, y + e) - city.ground_m(x, y - e)) / (2.0 * e);
                        let p = Vec3::new(x, y, z);
                        points.push(if edit.aged { Aging::surveyed(p) } else { p });
                        normals.push(Vec3::new(-gx, -gy, 1.0));
                    }
                }
                x += MAP_SPACING_M;
            }
            y += MAP_SPACING_M;
        }
    }
    if edit.aged {
        let (cars, car_normals) = phantom_cars(city, route);
        for (p, n) in cars.into_iter().zip(car_normals) {
            if place(p, true).is_some() {
                points.push(Aging::surveyed(p));
                normals.push(n);
            }
        }
    }
    for &(p, n) in extra {
        if place(p, false).is_some() {
            points.push(if edit.aged { Aging::surveyed(p) } else { p });
            normals.push(n);
        }
    }
    if let Some(warp) = Warp::from_flag() {
        warp.describe(route);
        for p in &mut points {
            *p = warp.moved(*p);
        }
    }
    // The ground and the surveyed points are no wall's.
    walls.resize(points.len(), 0);
    let map = PointCloudMap::new(&points, &normals, 1.0)
        .and_then(|m| m.with_surfaces(walls))
        .expect("point-cloud map");
    println!(
        "  3D LiDAR map: {} points ({:.1} s)",
        map.len(),
        started.elapsed().as_secs_f64()
    );
    Map3d { cloud: map, points }
}

/// lidar_localization_ros2 on the map (`--lidarloc`), tracking as its node
/// does: NDT_OMP at 1 m on the whole map, one thread so that runs repeat
/// exactly, the scans already reduced by [`downsample`]; the node's
/// measurement gate; the map-distance prefilter at 1 m for the people, cars
/// and rain the map lacks; and local re-acquisition on an occupancy grid of
/// the map after the odometry carried the pose through an outage.
pub(crate) fn lidarloc(map: &Map3d) -> Result<Tracker, String> {
    let mut loc = LidarLoc::new(&LidarLocConfig {
        registration_method: "NDT_OMP".into(),
        ndt_num_threads: 1,
        filter_scan: false,
        inlier_ratio_min_points: 50,
        map_distance_filter_m: 1.0,
        ..LidarLocConfig::default()
    })
    .map_err(|e| e.to_string())?;
    // The guards the node's quickstart turns on with an odometry seed: a
    // scan may not move the pose more than 0.5 m from the seed, nor 0.3 m
    // in all over 2 s. Without them NDT slides along a tunnel, whose walls
    // pin nothing along it, and the estimate it seeds slides with it.
    loc.set_tracking(&Tracking {
        scan_period_sec: LIDAR3D_PERIOD_S,
        enable_seed_correction_guard: true,
        enable_seed_correction_window_guard: true,
        seed_correction_window_guard_sec: 2.0,
        // Solution remapping, by NDT's Hessian (along a tunnel) and by the
        // map's surfaces under the scan (bare ground): without it NDT and
        // the point-to-plane fit slid along the tunnel together.
        enable_degeneracy_remapping: true,
        degeneracy_remapping_min_horizontal_constraint: 0.02,
        ..Tracking::default()
    })
    .map_err(|e| e.to_string())?;
    loc.set_reacquisition(&Reacquisition {
        // Two seconds of rejected scans, then a try every second.
        min_rejections: 10,
        attempt_interval_scans: 5,
        // Street level: kerbs and parked cars are obstacles, not the
        // buildings' upper floors.
        scan_min_z_m: -1.0,
        scan_max_z_m: 3.0,
        occupancy_max_obstacle_height_m: 4.0,
        ..Reacquisition::default()
    })
    .map_err(|e| e.to_string())?;
    loc.set_map(&map.points).map_err(|e| e.to_string())?;
    Ok(Tracker {
        loc,
        started: false,
    })
}

/// lidar_localization_ros2's tracking, started at the localizer's estimate
/// on the first scan.
pub(crate) struct Tracker {
    loc: LidarLoc,
    started: bool,
}

/// Seconds between 3D LiDAR scans.
pub(crate) const LIDAR3D_PERIOD_S: f64 = 0.2;

/// One scan through lidar_localization_ros2's tracking, seeded with the
/// localizer's estimate (the odometry bridge). An accepted scan is a match
/// at the node's pose, with the fit and the covariance of the map's
/// point-to-plane fit started there ([`PointCloudMap::match_scan`]), so that
/// the hybrid weighs and gates it as it does its own matches. A scan the
/// node's gate rejects, or whose point-to-plane fit settles more than
/// [`LIDARLOC_AGREEMENT_M`] away, is none.
///
/// Not the NDT score Hessian's covariance: on bare ground NDT's cells pin
/// the scan to their lattice, and the Hessian claims 2 cm where nothing
/// pins the position at all.
pub(crate) fn lidarloc_match(
    tracker: &mut Tracker,
    map: &PointCloudMap,
    points: &[Vec3],
    pose: Pose2d,
    z_m: f64,
    t: f64,
) -> Option<PointCloudMatch> {
    let seed = Mat4::from_rotation_translation(
        DQuat::from_rotation_z(pose.yaw_rad),
        Vec3::new(pose.x_m, pose.y_m, z_m),
    );
    if !tracker.started {
        tracker.loc.set_initial_pose(&seed, t).ok()?;
        tracker.started = true;
    }
    let update = tracker.loc.localize(points, t, Some(&seed)).ok()?;
    if !update.accepted {
        return None;
    }
    let p = update.pose;
    let at = Pose2d::new(p.w_axis.x, p.w_axis.y, p.x_axis.y.atan2(p.x_axis.x));
    // The map's point-to-plane fit, started at the node's pose, must settle
    // there: where it moves away, NDT has stopped in a minimum of its own
    // (its cells pin a scan of open ground with a wall at the edge of range;
    // it slides along a tunnel, whose walls pin nothing along it), and the
    // scan is not used.
    let refined = map.match_scan(points, at, p.w_axis.z, &match_config())?;
    if (refined.pose.x_m - at.x_m).hypot(refined.pose.y_m - at.y_m) > LIDARLOC_AGREEMENT_M {
        return None;
    }
    Some(PointCloudMatch {
        pose: at,
        z_m: p.w_axis.z,
        ..refined
    })
}

/// lidar_localization_ros2's global localization while the localizer dead
/// reckons: where in the whole map the scan was taken, with no prior. A pose
/// found, and confirmed by the point-to-plane fit started there, restarts
/// the node's tracking there and is a match.
pub(crate) fn lidarloc_global(
    tracker: &mut Tracker,
    map: &PointCloudMap,
    points: &[Vec3],
    t: f64,
) -> Option<PointCloudMatch> {
    let fix = tracker
        .loc
        .global_localize(
            points,
            &GlobalSearch {
                // The street-level scan of a 3D LiDAR on a robot.
                scan_max_range_m: RANGE_M,
                num_threads: 1,
                ..GlobalSearch::default()
            },
        )
        .ok()?;
    println!(
        "  [{t:.0} s] lidarloc global search: {} ({} candidates, fitness {:.3}, second {:.3}, {:.0} ms)",
        fix.reason, fix.candidates, fix.fitness, fix.second_fitness, fix.total_ms
    );
    let p = fix.pose?;
    let at = Pose2d::new(p.w_axis.x, p.w_axis.y, p.x_axis.y.atan2(p.x_axis.x));
    let refined = map.match_scan(points, at, p.w_axis.z, &match_config())?;
    if (refined.pose.x_m - at.x_m).hypot(refined.pose.y_m - at.y_m) > LIDARLOC_AGREEMENT_M {
        return None;
    }
    let start = Mat4::from_rotation_translation(
        DQuat::from_rotation_z(refined.pose.yaw_rad),
        Vec3::new(refined.pose.x_m, refined.pose.y_m, refined.z_m),
    );
    tracker.loc.set_initial_pose(&start, t).ok()?;
    tracker.started = true;
    Some(refined)
}

/// How far, meters, the point-to-plane fit may settle from lidar_localization_ros2's
/// pose for the scan to be used.
const LIDARLOC_AGREEMENT_M: f64 = 0.3;

/// The scan reduced for matching.
pub(crate) fn downsample(points: &[Vec3]) -> Vec<Vec3> {
    voxel_downsample(points, SCAN_VOXEL_M)
}

/// `--weather-filter [auto]`: when the localizer drops the scan's
/// isolated points ([`weather_filter`]) before matching.
pub(crate) fn weather_filtering() -> WhenToApply {
    static FILTER: std::sync::OnceLock<WhenToApply> = std::sync::OnceLock::new();
    *FILTER.get_or_init(|| when_to_apply("--weather-filter"))
}

/// Whether anything asks [`FogDetector`]: `--weather-filter auto` or
/// `--match-spread auto`.
pub(crate) fn detects_fog() -> bool {
    weather_filtering() == WhenToApply::InFog || match_spread() == WhenToApply::InFog
}

/// How close, meters, a point on an upward beam must be for
/// [`fog_share`] to count it.
const FOG_ECHO_REACH_M: f64 = 6.0;

/// The share of the scan's upward beams (above the horizon) that came back
/// within [`FOG_ECHO_REACH_M`] at a point [`weather_filter`] drops, from the
/// scan and what the filter kept of it. Upward beams find little near the
/// sensor that stands alone: walls, trees and people return neighbouring
/// beams too. Fog returns most of those that find nothing nearer than its
/// reach as echoes a few metres out, at random ranges (Bijelic et al. 2018;
/// Heinzler et al. 2019 tell fog from rain by such echoes). Measured over
/// whole runs at 100 m visibility, per scan: a median of 0.29-0.52 in fog,
/// 0.03-0.05 in a crowd in rain, 0.01-0.03 in clear air and snow.
pub(crate) fn fog_share(points: &[Vec3], kept: &[Vec3]) -> f64 {
    let up_near = |p: &&Vec3| p.z > 0.0 && p.length() < FOG_ECHO_REACH_M;
    let dropped = points.iter().filter(up_near).count() - kept.iter().filter(up_near).count();
    dropped as f64 / (RINGS / 2 * AZIMUTHS) as f64
}

/// The time constant, seconds, over which [`FogDetector`] averages
/// [`fog_share`]: rain's and passers-by's bursts are shorter.
const FOG_AVERAGING_S: f64 = 5.0;

/// The averaged [`fog_share`] above which [`FogDetector`] finds fog, and
/// below which it finds it gone again. Per scan, fog's 1st percentile is
/// 0.10 and rain's maximum 0.21; averaged, they part.
const FOG_ON_SHARE: f64 = 0.12;
const FOG_OFF_SHARE: f64 = 0.08;

/// The scan's farthest return, meters: how far the LiDAR sees through the
/// air. Clear air, rain and snow leave it at 50-60 m in Nishi-Shinjuku and
/// the park; fog shortens it with the visibility (measured, averaged over
/// [`FOG_AVERAGING_S`]: 36-44 m at 200 m visibility, 23-32 m at 100 m,
/// 45-59 m at 400 m).
pub(crate) fn farthest_m(points: &[Vec3]) -> f64 {
    points.iter().map(|p| p.length()).fold(0.0, f64::max)
}

/// The averaged [`farthest_m`] below which [`FogDetector`] takes fog as
/// dense enough to act on, and above which it takes it as thin again: on
/// at 200 m visibility and below, off at 400 m and in clear air.
const DENSE_FOG_ON_REACH_M: f64 = 47.0;
const DENSE_FOG_OFF_REACH_M: f64 = 50.0;

/// Tells dense fog from the scans, for `--weather-filter auto` and
/// `--match-spread auto`: exponential averages, with hysteresis, of
/// [`fog_share`] (whether the fog's echoes are there) and of
/// [`farthest_m`] (whether the fog is dense enough to shorten the reach).
/// The echoes alone come back at every visibility tried, even 400 m, where
/// neither flag helps.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FogDetector {
    level: f64,
    reach_m: f64,
    foggy: bool,
    dense: bool,
}

impl Default for FogDetector {
    fn default() -> Self {
        Self {
            level: 0.0,
            reach_m: RANGE_M,
            foggy: false,
            dense: false,
        }
    }
}

impl FogDetector {
    /// Takes a scan's [`fog_share`] and [`farthest_m`] `dt_s` after the
    /// last one; returns whether the air is foggy, and the fog dense, now.
    pub(crate) fn update(&mut self, share: f64, farthest_m: f64, dt_s: f64) -> bool {
        let gain = 1.0 - (-dt_s / FOG_AVERAGING_S).exp();
        self.level += gain * (share - self.level);
        self.reach_m += gain * (farthest_m - self.reach_m);
        if self.level >= FOG_ON_SHARE {
            self.foggy = true;
        } else if self.level <= FOG_OFF_SHARE {
            self.foggy = false;
        }
        if self.reach_m <= DENSE_FOG_ON_REACH_M {
            self.dense = true;
        } else if self.reach_m >= DENSE_FOG_OFF_REACH_M {
            self.dense = false;
        }
        self.foggy && self.dense
    }
}

/// The search radius of [`weather_filter`] in multiples of the arc between
/// neighbouring azimuths at the point's range (Charron et al.'s β).
const DROR_RADIUS_MULTIPLIER: f64 = 3.0;

/// The smallest search radius of [`weather_filter`], meters.
const DROR_MIN_RADIUS_M: f64 = 0.04;

/// How many neighbours within the search radius keep a point.
const DROR_MIN_NEIGHBOURS: usize = 3;

/// How many azimuths and rings either side [`weather_filter`] looks:
/// beyond them, neighbours lie further than its search radius.
const DROR_AZIMUTH_REACH: i64 = 3;
const DROR_RING_REACH: i64 = 1;

/// Dynamic radius outlier removal (Charron, Phillips, Waslander, "De-noising
/// of Lidar Point Clouds Corrupted by Snowfall", CRV 2018): a point is kept
/// when at least [`DROR_MIN_NEIGHBOURS`] other points lie within a radius
/// that grows with its horizontal range (the azimuth step's arc there
/// times [`DROR_RADIUS_MULTIPLIER`]). Surfaces return neighbouring beams at
/// neighbouring ranges and keep their points; fog's echoes and flakes come
/// back at random ranges and lose theirs. `points` are a scan from
/// [`scan`], in the sensor frame: their ring and azimuth follow from their
/// direction, so the neighbours are looked for among the nearby beams only.
pub(crate) fn weather_filter(points: &[Vec3]) -> Vec<Vec3> {
    let step = std::f64::consts::TAU / AZIMUTHS as f64;
    let index = |p: &Vec3| {
        let horizontal = p.x.hypot(p.y);
        let ring = ((p.z.atan2(horizontal).to_degrees() + 15.0) / 2.0).round() as i64;
        let azimuth = (p.y.atan2(p.x) / step).round() as i64;
        (ring, azimuth.rem_euclid(AZIMUTHS as i64))
    };
    let mut grid: Vec<Option<Vec3>> = vec![None; RINGS * AZIMUTHS];
    let cell = |ring: i64, azimuth: i64| {
        (0..RINGS as i64)
            .contains(&ring)
            .then(|| ring as usize * AZIMUTHS + azimuth.rem_euclid(AZIMUTHS as i64) as usize)
    };
    for p in points {
        let (ring, azimuth) = index(p);
        if let Some(c) = cell(ring, azimuth) {
            grid[c] = Some(*p);
        }
    }
    points
        .iter()
        .filter(|p| {
            let (ring, azimuth) = index(p);
            let radius = (DROR_RADIUS_MULTIPLIER * step * p.x.hypot(p.y)).max(DROR_MIN_RADIUS_M);
            let mut neighbours = 0;
            for dr in -DROR_RING_REACH..=DROR_RING_REACH {
                for da in -DROR_AZIMUTH_REACH..=DROR_AZIMUTH_REACH {
                    if (dr, da) == (0, 0) {
                        continue;
                    }
                    let near = cell(ring + dr, azimuth + da)
                        .and_then(|c| grid[c])
                        .is_some_and(|q| (q - **p).length() <= radius);
                    if near {
                        neighbours += 1;
                        if neighbours >= DROR_MIN_NEIGHBOURS {
                            return true;
                        }
                    }
                }
            }
            false
        })
        .copied()
        .collect()
}

/// Matching tuning: a scan's points beyond a metre from the map are ignored.
pub(crate) fn match_config() -> PointCloudMatchConfig {
    PointCloudMatchConfig {
        max_correspondence_distance_m: 1.0,
        // With `--leafless-map` the leaves find no map, and are not counted.
        min_inlier_fraction: if leafless() {
            LEAFLESS_MIN_FIT_SHARE
        } else {
            0.5
        },
        // Along a tunnel the walls pin nothing along it and the lamps on them
        // barely: keep the start's position along a direction pinned less
        // than 2 % as hard as the other.
        remap_weak_ratio: 0.02,
        ..PointCloudMatchConfig::default()
    }
}

/// Position variance, m², above which a match pins no horizontal direction:
/// on open ground the scan holds only the ground, which fits anywhere.
const UNCONSTRAINED_VARIANCE_M2: f64 = 25.0;

/// The share of the scan that must lie on mapped surfaces (within twice
/// the Huber threshold, 0.2 m) for a match to place the robot.
pub(crate) const MIN_FIT: f64 = 0.6;

/// The share it needs to track a placed robot: the crowd on the scramble
/// crossing holds good matches at 0.6, and a second without one was enough for
/// a wrong RTK fix 0.8 m off to be fused.
pub(crate) const MIN_FIT_TRACKING: f64 = 0.5;

/// With `--leafless-map`, the share of the whole scan that must still lie
/// on mapped surfaces.
const LEAFLESS_MIN_FIT_SHARE: f64 = 0.25;

/// With `--leafless-map`, the share of the scan's points within a metre of
/// a mapped surface that must lie on it (within 0.2 m). Below 1 for more
/// than noise: shrubs on the open ground are within a metre of it, and
/// leaves within a metre of a wall.
const LEAFLESS_MIN_MAPPED_FIT: f64 = 0.5;

/// With `--leafless-map`, the share of the whole scan that must lie on
/// mapped surfaces for a match that agrees with the odometry
/// ([`acceptable_from`]).
const LEAFLESS_TRACKING_MIN_FIT_SHARE: f64 = 0.2;

/// How far a match may move the pose from its odometry seed and still count
/// as tracking it, meters: lidar_localization_ros2's seed guard.
const TRACKING_SHIFT_M: f64 = 0.5;

/// `--leafless-map`: the point cloud's map leaves out what is mostly leaves
/// (they grow, are cut and move in the wind), and a match is judged on the
/// scan's points that found the map, not on the whole scan
/// ([`fits`]).
pub(crate) fn leafless() -> bool {
    static LEAFLESS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *LEAFLESS.get_or_init(|| crate::flags::args().any(|a| a == "--leafless-map"))
}

/// Whether a match lies on the map: `min_fit` of the scan within 0.2 m
/// of a mapped surface; with `--leafless-map`,
/// [`LEAFLESS_MIN_MAPPED_FIT`] of the points within a metre of one (what is
/// mapped is where it was), and at least [`LEAFLESS_MIN_FIT_SHARE`] of the
/// scan.
pub(crate) fn fits(m: &PointCloudMatch, min_fit: f64) -> bool {
    fits_on(m, min_fit, leafless())
}

/// [`fits`], with or without `--leafless-map`.
fn fits_on(m: &PointCloudMatch, min_fit: f64, leafless: bool) -> bool {
    if leafless {
        m.fit_fraction >= LEAFLESS_MIN_FIT_SHARE
            && m.fit_fraction >= LEAFLESS_MIN_MAPPED_FIT * m.inlier_fraction
    } else {
        m.fit_fraction >= min_fit
    }
}

/// Whether a match is good enough to use: it lies on the map ([`fits`];
/// the RMS residual would also count people next to walls), and something
/// in it pins the position in at least one horizontal direction.
pub(crate) fn acceptable(m: &PointCloudMatch, min_fit: f64) -> bool {
    fits(m, min_fit) && pins(m)
}

/// Whether something in a match pins the position in at least one
/// horizontal direction.
fn pins(m: &PointCloudMatch) -> bool {
    let [[xx, xy], [_, yy]] = m.position_covariance_m2;
    let smaller = 0.5 * (xx + yy) - (0.25 * (xx - yy).powi(2) + xy * xy).sqrt();
    smaller < UNCONSTRAINED_VARIANCE_M2
}

/// Whether a match seeded at the odometry's `seed` is good enough to use.
/// It is [`acceptable`]; or, with `--leafless-map`, it agrees with the
/// odometry (within [`TRACKING_SHIFT_M`]), pins the position and has
/// [`LEAFLESS_TRACKING_MIN_FIT_SHARE`] of the scan on mapped surfaces. A
/// match that keeps the pose where the odometry put it needs less evidence
/// than one that moves it: rain and shrubs over the mapped ground lower the
/// share of points that fit, and a wrong fit near the seed costs little.
/// Relocalizing ([`search`]) still asks for [`acceptable`].
pub(crate) fn acceptable_from(m: &PointCloudMatch, seed: Pose2d, min_fit: f64) -> bool {
    acceptable(m, min_fit) || (leafless() && tracks(m, seed))
}

/// `--match-spread [auto]`: a tracking match counts only if matches
/// started around its seed settle with it ([`with_spread`]); always, or
/// with `auto` while [`FogDetector`] finds fog.
pub(crate) fn match_spread() -> WhenToApply {
    static SPREAD: std::sync::OnceLock<WhenToApply> = std::sync::OnceLock::new();
    *SPREAD.get_or_init(|| when_to_apply("--match-spread"))
}

/// When an option that takes `auto` applies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum WhenToApply {
    /// Never (the option is not given).
    Off,
    /// Every scan (the option alone).
    Always,
    /// While [`FogDetector`] finds fog (the option followed by `auto`).
    InFog,
}

/// Whether and when the command line's `flag` (optionally followed by
/// `auto`) applies.
fn when_to_apply(flag: &str) -> WhenToApply {
    let args: Vec<String> = crate::flags::args().collect();
    match args.iter().position(|a| a == flag) {
        None => WhenToApply::Off,
        Some(i) if args.get(i + 1).is_some_and(|a| a == "auto") => WhenToApply::InFog,
        Some(_) => WhenToApply::Always,
    }
}

/// How far, meters, [`with_spread`] moves the extra starts from the seed:
/// the seed guard's reach.
const SPREAD_START_M: f64 = TRACKING_SHIFT_M;

/// The largest standard deviation, meters, of where [`with_spread`]'s
/// matches settle, along any horizontal direction, for the match to count.
const SPREAD_MAX_SIGMA_M: f64 = 0.2;

/// `m`, if the matches started [`SPREAD_START_M`] ahead of, behind and to
/// either side of `seed` settle with it: their positions' standard
/// deviation along any horizontal direction is at most
/// [`SPREAD_MAX_SIGMA_M`]. The covariance from the fit's curvature ignores
/// where the fit would have settled from a slightly different start
/// (Brossard, Bonnabel, Barrau, "A New Approach to 3D ICP Covariance
/// Estimation", RA-L 2020); where the scan pins the position the starts
/// all settle on `m`, where it holds only the ground and a few trunks they
/// stay near where they started. Adding their scatter to the covariance
/// instead was tried: it widened the hybrid's chi-square gate as much as
/// it lowered the match's weight, and the park's runs in fog got worse.
pub(crate) fn with_spread(
    map: &PointCloudMap,
    points: &[Vec3],
    m: PointCloudMatch,
    seed: Pose2d,
    z_m: f64,
) -> Option<PointCloudMatch> {
    let config = match_config();
    let (sin, cos) = seed.yaw_rad.sin_cos();
    let starts = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)].map(|(a, l)| {
        Pose2d::new(
            seed.x_m + SPREAD_START_M * (a * cos - l * sin),
            seed.y_m + SPREAD_START_M * (a * sin + l * cos),
            seed.yaw_rad,
        )
    });
    let mut ends = vec![(m.pose.x_m, m.pose.y_m)];
    ends.extend(
        starts
            .iter()
            .filter_map(|&s| map.match_scan(points, s, z_m, &config))
            .map(|e| (e.pose.x_m, e.pose.y_m)),
    );
    (largest_spread_m2(&ends) <= SPREAD_MAX_SIGMA_M * SPREAD_MAX_SIGMA_M).then_some(m)
}

/// The largest variance, m², of planar positions along any direction.
fn largest_spread_m2(ends: &[(f64, f64)]) -> f64 {
    let n = ends.len() as f64;
    let (mx, my) = ends
        .iter()
        .fold((0.0, 0.0), |(x, y), e| (x + e.0 / n, y + e.1 / n));
    let (xx, xy, yy) = ends.iter().fold((0.0, 0.0, 0.0), |(xx, xy, yy), e| {
        let (dx, dy) = (e.0 - mx, e.1 - my);
        (xx + dx * dx / n, xy + dx * dy / n, yy + dy * dy / n)
    });
    0.5 * (xx + yy) + (0.25 * (xx - yy).powi(2) + xy * xy).sqrt()
}

/// The tracking part of [`acceptable_from`].
fn tracks(m: &PointCloudMatch, seed: Pose2d) -> bool {
    keeps_to(m, seed) && m.fit_fraction >= LEAFLESS_TRACKING_MIN_FIT_SHARE && pins(m)
}

/// Position sigma, meters, added to a match's covariance in dense fog
/// ([`FogDetector`]), for the hybrid. With the reach down to 20-30 m a
/// scan holds the ground and a few trunks; in the park at 50 m visibility
/// matches slid away from the robot at 0.1-0.5 m a scan while claiming
/// centimetres (fit 0.7, sigma 0.03 m), and the hybrid's gate turned away
/// the RTK fixed fixes (sigma 0.14 m) that sat on the robot, until it was
/// 17 m off. Loosened, the matches leave room for those fixes. 0.6 m held
/// the park better still but let Nishi-Shinjuku's towers, with little
/// GNSS to fall back on, drift to 0.56 m.
const DENSE_FOG_MATCH_SIGMA_M: f64 = 0.3;

/// Smallest yaw sigma, radians, of a match in dense fog, for the same
/// reason: the sliding matches turned the heading too.
const DENSE_FOG_MATCH_YAW_SIGMA_RAD: f64 = 0.02;

/// A match loosened for dense fog ([`DENSE_FOG_MATCH_SIGMA_M`],
/// [`DENSE_FOG_MATCH_YAW_SIGMA_RAD`]).
pub(crate) fn loosened_for_dense_fog(mut m: PointCloudMatch) -> PointCloudMatch {
    let variance = DENSE_FOG_MATCH_SIGMA_M * DENSE_FOG_MATCH_SIGMA_M;
    m.position_covariance_m2[0][0] += variance;
    m.position_covariance_m2[1][1] += variance;
    m.yaw_variance_rad2 = m
        .yaw_variance_rad2
        .max(DENSE_FOG_MATCH_YAW_SIGMA_RAD * DENSE_FOG_MATCH_YAW_SIGMA_RAD);
    m
}

/// Whether a match seeded at `seed` stayed within [`TRACKING_SHIFT_M`] of
/// it: lidar_localization_ros2's seed guard. The factor graph, which has
/// no gate of its own, takes only such matches; with `--weather-filter`
/// the scan loses the points that would have kept a sliding match below
/// [`fits`], and some slide metres away with a confident covariance.
pub(crate) fn keeps_to(m: &PointCloudMatch, seed: Pose2d) -> bool {
    (m.pose.x_m - seed.x_m).hypot(m.pose.y_m - seed.y_m) <= TRACKING_SHIFT_M
}

/// A relocalizing match: tries starts on a grid over `±window_m` around
/// `around` and keeps the best acceptable one (most of the scan on mapped
/// surfaces).
pub(crate) fn search(
    map: &PointCloudMap,
    points: &[Vec3],
    around: Pose2d,
    z_m: f64,
    window_m: f64,
) -> Option<PointCloudMatch> {
    let step = (window_m / 3.0).max(0.75);
    let n = (window_m / step).round() as i32;
    let config = match_config();
    let mut best: Option<PointCloudMatch> = None;
    for i in -n..=n {
        for j in -n..=n {
            let seed = Pose2d::new(
                around.x_m + f64::from(i) * step,
                around.y_m + f64::from(j) * step,
                around.yaw_rad,
            );
            let Some(m) = map.match_scan(points, seed, z_m, &config) else {
                continue;
            };
            // A match that slid out of the window is not an answer to this
            // search (it fits some other street).
            let inside =
                (m.pose.x_m - around.x_m).hypot(m.pose.y_m - around.y_m) <= window_m * 1.5 + 1.0;
            if inside
                && acceptable(&m, MIN_FIT)
                && best.is_none_or(|b| m.fit_fraction > b.fit_fraction)
            {
                best = Some(m);
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn matched(fit_fraction: f64, inlier_fraction: f64) -> PointCloudMatch {
        PointCloudMatch {
            pose: Pose2d::new(0.0, 0.0, 0.0),
            z_m: 0.6,
            position_covariance_m2: [[0.01, 0.0], [0.0, 0.01]],
            yaw_variance_rad2: 1.0e-4,
            rmse_m: 0.05,
            inlier_fraction,
            fit_fraction,
            map_error: None,
            converged: true,
        }
    }

    #[test]
    fn a_misplaced_match_keeps_its_heading_and_moves_by_the_warp() {
        let warp = Warp::new(0.15, 6.0, 3);
        let m = PointCloudMatch {
            pose: Pose2d::new(10.0, 20.0, 0.3),
            ..matched(0.5, 0.5)
        };
        let off = warp.misplaced(m);
        let to = warp.moved(Vec3::new(10.0, 20.0, 0.0));
        assert_eq!((off.pose.x_m, off.pose.y_m), (to.x, to.y));
        assert_eq!(off.pose.yaw_rad, 0.3);
        assert!((to.x - 10.0).hypot(to.y - 20.0) > 0.001);
    }

    #[test]
    fn a_warp_has_its_size_and_length() {
        let offset = |w: &Warp, x: f64, y: f64| {
            let p = Vec3::new(x, y, 5.0);
            w.moved(p) - p
        };
        // Over many draws: 0.3 m per axis, alike 5 m on, unlike 120 m on.
        let (mut own, mut near, mut far) = (0.0, 0.0, 0.0);
        for seed in 0..400 {
            let w = Warp::new(0.3, 30.0, seed);
            let here = offset(&w, 100.0, -50.0);
            assert_eq!(here.z, 0.0);
            own += 0.5 * here.dot(here) / 400.0;
            near += 0.5 * here.dot(offset(&w, 105.0, -50.0)) / 400.0;
            far += 0.5 * here.dot(offset(&w, 100.0, 70.0)) / 400.0;
        }
        assert!((own.sqrt() - 0.3).abs() < 0.03, "{own}");
        assert!(near / own > 0.95, "{near} {own}");
        assert!((far / own).abs() < 0.15, "{far} {own}");
    }

    #[test]
    fn a_wall_error_reads_with_and_without_the_rest() {
        assert_eq!(parse_wall_error("0.42"), Some((0.42, 0.03)));
        assert_eq!(parse_wall_error("0.42,0.3"), Some((0.42, 0.3)));
        assert_eq!(parse_wall_error("0"), None);
        assert_eq!(parse_wall_error("0.42,x"), None);
    }

    #[test]
    fn the_weather_filter_keeps_surfaces_and_drops_scattered_echoes() {
        let beam = |ring: usize, k: usize, range: f64| {
            let (sin_el, cos_el) = elevation(ring).sin_cos();
            let (sin_a, cos_a) = (std::f64::consts::TAU * k as f64 / AZIMUTHS as f64).sin_cos();
            Vec3::new(cos_el * cos_a, cos_el * sin_a, sin_el) * range
        };
        let mut rng = DeterministicRng::new(7);
        let mut points = Vec::new();
        // A wall 10 m round on the lower rings, a little noisy.
        for ring in 0..8 {
            for k in 0..AZIMUTHS {
                points.push(beam(ring, k, 10.0 + 0.02 * gaussian(&mut rng)));
            }
        }
        // Fog's echoes on the upper rings, 1.5-5 m out at random.
        for ring in 8..RINGS {
            for k in 0..AZIMUTHS {
                points.push(beam(ring, k, rng.uniform_f64(1.5, 5.0)));
            }
        }
        let kept = weather_filter(&points);
        let wall = kept.iter().filter(|p| p.z < 0.0).count();
        let fog = kept.len() - wall;
        // Every wall point but those on the top ring's edge, few fog echoes.
        assert!(wall >= 8 * AZIMUTHS - 5, "{wall}");
        assert!(fog < 8 * AZIMUTHS / 10, "{fog}");
    }

    #[test]
    fn the_fog_detector_waits_out_bursts_and_holds_through_dips() {
        let mut fog = FogDetector::default();
        // Rain's bursts: a second at 0.2 among scans at 0.04.
        for k in 0..200 {
            let share = if k % 50 < 5 { 0.2 } else { 0.04 };
            assert!(!fog.update(share, 59.0, LIDAR3D_PERIOD_S), "scan {k}");
        }
        // Dense fog sets in: echoes at 0.3, the reach down to 30 m.
        let found = (0..100).position(|_| fog.update(0.3, 30.0, LIDAR3D_PERIOD_S));
        assert!(found.is_some_and(|k| k < 40), "{found:?}");
        // A street between towers, at 0.1 for five seconds: still fog.
        assert!((0..25).all(|_| fog.update(0.1, 30.0, LIDAR3D_PERIOD_S)));
        // It lifts.
        assert!((0..100).any(|_| !fog.update(0.02, 59.0, LIDAR3D_PERIOD_S)));
    }

    #[test]
    fn dense_fog_loosens_a_match_but_keeps_its_shape() {
        let m = PointCloudMatch {
            pose: Pose2d::new(1.0, 2.0, 0.3),
            z_m: 0.6,
            position_covariance_m2: [[0.001, 0.0005], [0.0005, 0.004]],
            yaw_variance_rad2: 1.0e-5,
            rmse_m: 0.1,
            inlier_fraction: 0.9,
            fit_fraction: 0.7,
            map_error: None,
            converged: true,
        };
        let l = loosened_for_dense_fog(m);
        assert_eq!(l.pose, m.pose);
        assert!((l.position_covariance_m2[0][0] - 0.091).abs() < 1e-12);
        assert!((l.position_covariance_m2[1][1] - 0.094).abs() < 1e-12);
        assert_eq!(l.position_covariance_m2[0][1], 0.0005);
        assert!((l.yaw_variance_rad2 - 4.0e-4).abs() < 1e-12);
    }

    #[test]
    fn thin_fog_is_left_alone() {
        // 400 m visibility: the echoes are there, the reach barely shorter.
        let mut fog = FogDetector::default();
        assert!((0..500).all(|_| !fog.update(0.3, 56.0, LIDAR3D_PERIOD_S)));
        // It thickens to 200 m.
        assert!((0..100).any(|_| fog.update(0.3, 42.0, LIDAR3D_PERIOD_S)));
    }

    #[test]
    fn matches_that_settle_where_they_start_do_not_count() {
        // A wall along y at x = 5 and the ground: across the wall the
        // starts settle together, along it each stays where it started.
        let mut cloud = Vec::new();
        let mut normals = Vec::new();
        for i in -40..=40 {
            for k in 0..=20 {
                cloud.push(Vec3::new(5.0, 0.25 * f64::from(i), 0.1 * f64::from(k)));
                normals.push(Vec3::new(-1.0, 0.0, 0.0));
            }
            for j in -40..=19 {
                cloud.push(Vec3::new(0.25 * f64::from(j), 0.25 * f64::from(i), 0.0));
                normals.push(Vec3::new(0.0, 0.0, 1.0));
            }
        }
        let wall = PointCloudMap::new(&cloud, &normals, 1.0).expect("map");
        // And a second wall across y at y = 6: a corner pins both.
        for j in -40..=19 {
            for k in 0..=20 {
                cloud.push(Vec3::new(0.25 * f64::from(j), 6.0, 0.1 * f64::from(k)));
                normals.push(Vec3::new(0.0, -1.0, 0.0));
            }
        }
        let corner = PointCloudMap::new(&cloud, &normals, 1.0).expect("map");
        let mut scan = Vec::new();
        for k in 0..AZIMUTHS {
            let a = std::f64::consts::TAU * k as f64 / AZIMUTHS as f64;
            for ring in 0..RINGS {
                let (sin_el, cos_el) = elevation(ring).sin_cos();
                let dir = Vec3::new(cos_el * a.cos(), cos_el * a.sin(), sin_el);
                let mut range = f64::INFINITY;
                if dir.x > 1.0e-6 {
                    range = range.min(5.0 / dir.x);
                }
                if dir.y > 1.0e-6 {
                    range = range.min(6.0 / dir.y);
                }
                if dir.z < -1.0e-6 {
                    range = range.min(SENSOR_HEIGHT_M / -dir.z);
                }
                if range <= 20.0 {
                    scan.push(dir * range);
                }
            }
        }
        let seed = Pose2d::new(0.0, 0.0, 0.0);
        let z = SENSOR_HEIGHT_M;
        let on_corner = corner
            .match_scan(&scan, seed, z, &match_config())
            .expect("corner");
        assert!(with_spread(&corner, &scan, on_corner, seed, z).is_some());
        let only_wall: Vec<Vec3> = scan
            .iter()
            .copied()
            .filter(|p| p.y < 5.0 || p.z < -0.3)
            .collect();
        let on_wall = wall
            .match_scan(&only_wall, seed, z, &match_config())
            .expect("wall");
        assert!(with_spread(&wall, &only_wall, on_wall, seed, z).is_none());
    }

    #[test]
    fn a_leafless_map_judges_the_fit_on_what_found_it() {
        // Buildings are a third of the scan and fit; the leaves find no map.
        let buildings = matched(0.3, 0.35);
        assert!(!fits_on(&buildings, MIN_FIT, false));
        assert!(fits_on(&buildings, MIN_FIT, true));
        // Shrubs over the mapped ground: within a metre of it, not on it.
        assert!(fits_on(&matched(0.33, 0.58), MIN_FIT, true));
        // Grown leaves a little off the map count against the fit.
        assert!(!fits_on(&matched(0.3, 0.9), MIN_FIT, true));
        // Too little of the scan on the map at all.
        assert!(!fits_on(&matched(0.1, 0.12), MIN_FIT, true));
        assert!(fits_on(&matched(0.7, 0.9), MIN_FIT, false));
    }

    #[test]
    fn a_match_that_keeps_to_the_odometry_needs_less_of_the_scan() {
        // Rain over shrubs: a quarter of the scan fits, under half of what
        // found the map.
        let rain = matched(0.25, 0.6);
        assert!(!fits_on(&rain, MIN_FIT, true));
        assert!(tracks(&rain, Pose2d::new(0.1, -0.2, 0.0)));
        // The same match a metre from where the odometry seeded it.
        assert!(!tracks(&rain, Pose2d::new(1.0, 0.0, 0.0)));
        // Too little of the scan on the map at all.
        assert!(!tracks(&matched(0.15, 0.6), Pose2d::new(0.0, 0.0, 0.0)));
        // Open ground pins nothing.
        let mut open = matched(0.5, 0.6);
        open.position_covariance_m2 = [[100.0, 0.0], [0.0, 100.0]];
        assert!(!tracks(&open, Pose2d::new(0.0, 0.0, 0.0)));
    }
}
