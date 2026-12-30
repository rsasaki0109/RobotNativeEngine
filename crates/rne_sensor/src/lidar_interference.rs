//! Optional `LiDAR` scan windows and spoofing, applied to a sampled scan.
//!
//! Nothing here runs unless it is asked for: a scan with neither a
//! [`LidarScanWindow`] nor an enabled [`LidarSpoofer`] is the scan the sensor model
//! produced, bit for bit. Both can be attached, changed or removed between any two
//! scans.
//!
//! * A **scan window** narrows what a sensor reports, in azimuth, elevation and range.
//!   It is a gate: the scan inside it is exactly the part of the full scan that lies
//!   there, and a surface nearer than the window still hides what is behind it.
//! * A **spoofer** is a transmitter in the simulated world that answers the sensor's
//!   pulses, for testing how perception, SLAM and navigation cope with false, missing
//!   or displaced returns. It is an effect model on simulated points. It describes no
//!   signal, waveform or hardware.
//!
//! [`crate::sample_sensors`] and [`crate::sample_lidar_at_entity_keyed`] honour both as
//! components. Other samplers, such as [`crate::sample_livox_mid360`], are followed by
//! [`apply_lidar_interference`], which also reports which points were spoofed.
//!
//! # Timestamp, latency, noise and failure behavior
//!
//! * **Timestamps.** A spoofed return carries the emission time of the ray it answers.
//! * **Latency.** None is added. A change applies from the next scan sampled.
//! * **Noise.** Success and range jitter are drawn from a keyed stream of their own, so
//!   the same [`SensorNoiseKey`] repeats them and they leave the sensor's draws alone.
//! * **Failure.** A spoofer whose line of sight cannot be evaluated has no effect.

use crate::components::{LidarScanWindow, LidarSpoofMode, LidarSpoofer};
use crate::lidar::{LidarRay, LidarRaycaster, LidarSpec, LidarSweep};
use crate::noise::gaussian_pair;
use crate::SensorNoiseKey;
use rne_core::{mix64, KeyedRandom};
use rne_data::PointCloud;
use rne_ecs::{Entity, World};
use rne_math::Vec3;
use rne_physics::{PhysicsWorldId, RaycastQuery};
use rne_world::{world_transform_of, Transform3};
use std::collections::HashMap;
use std::f64::consts::TAU;

const SPOOF_RANDOM_DOMAIN_V1: u64 = 0x5350_4F4F_465F_5631;
/// Slots of one ray for one spoofer: success, then two for the range jitter.
const SPOOF_SLOTS_PER_RAY: u64 = 4;
/// Slots reserved for one spoofer; far above the rays of any scan.
const SPOOFER_SLOT_STRIDE: u64 = 1 << 40;
/// Slack at the edges of a scan window, so a ray on its limit is inside.
const WINDOW_ANGLE_TOLERANCE_RAD: f64 = 1.0e-9;
/// A surface this close in front of a spoofer is taken for its own housing.
const SPOOFER_HOUSING_M: f64 = 0.1;

/// A spoofer at its place in the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LidarSpoofSource {
    /// Position of the transmitter in the world, in meters.
    pub position_m: Vec3,
    /// What it does.
    pub spoofer: LidarSpoofer,
    /// The transmitter's own body, which does not block its line of sight.
    pub entity: Option<Entity>,
}

/// What acts on a scan besides the scene. The default is nothing.
#[derive(Clone, Copy, Debug, Default)]
pub struct LidarInterference<'a> {
    /// The part of the scan the sensor reports; `None` for all of it.
    pub window: Option<LidarScanWindow>,
    /// The spoofers, applied in order.
    pub spoofers: &'a [LidarSpoofSource],
}

/// A scan after [`apply_lidar_interference`].
#[derive(Clone, Debug, PartialEq)]
pub struct LidarInterferedCloud {
    /// The scan as the sensor reports it.
    pub cloud: PointCloud,
    /// For each point, whether a spoofer made or moved it: ground truth for
    /// evaluating a detector. Removed returns leave no point to mark.
    pub spoofed: Vec<bool>,
}

impl LidarScanWindow {
    /// Returns whether a ray at this azimuth and elevation is inside the window.
    pub fn admits_direction(&self, azimuth_rad: f64, elevation_rad: f64) -> bool {
        let slack = WINDOW_ANGLE_TOLERANCE_RAD;
        if !(elevation_rad >= self.min_elevation_rad - slack
            && elevation_rad <= self.max_elevation_rad + slack)
        {
            return false;
        }
        let width = self.max_azimuth_rad - self.min_azimuth_rad;
        width >= TAU - slack
            || (azimuth_rad - self.min_azimuth_rad + slack).rem_euclid(TAU)
                <= width.rem_euclid(TAU) + 2.0 * slack
    }

    /// Returns whether a return at `range_m` is inside the window.
    pub fn admits_range(&self, range_m: f64) -> bool {
        range_m >= self.min_range_m && self.max_range_m.is_none_or(|max| range_m <= max)
    }

    fn admits_point(&self, point_m: Vec3, origin_m: Vec3, pose: &Transform3) -> bool {
        let offset = point_m - origin_m;
        let range_m = offset.length();
        let local = pose.rotation.inverse() * offset;
        let elevation_rad = local.y.atan2(local.x.hypot(local.z));
        self.admits_range(range_m) && self.admits_direction(local.z.atan2(local.x), elevation_rad)
    }
}

/// Every spoofer in the world, in stable entity order.
pub fn lidar_spoof_sources(world: &World) -> Vec<LidarSpoofSource> {
    let mut found: Vec<(Entity, LidarSpoofer)> = world
        .iter_entities()
        .filter_map(|entity| Some((entity.id(), *entity.get::<LidarSpoofer>()?)))
        .collect();
    found.sort_unstable_by_key(|(entity, _)| entity.index());
    found
        .into_iter()
        .map(|(entity, spoofer)| LidarSpoofSource {
            position_m: world_transform_of(world, entity).translation,
            spoofer,
            entity: Some(entity),
        })
        .collect()
}

/// Applies spoofers, then the scan window, to a scan sampled with the same arguments.
///
/// `rays` are the rays the scan was cast along: [`LidarSpec::grid_rays`] for a grid scan,
/// [`crate::LivoxMid360Pattern::frame_rays`] for a Mid-360 frame. They let a spoofer
/// answer a ray that hit nothing. A Mid-360's rig occlusion does not shade spoofers.
///
/// Returns already in the cloud are matched to rays by `ray_indices` and
/// `channel_indices`, which every sampler of this crate fills in.
#[allow(clippy::too_many_arguments)]
pub fn apply_lidar_interference<R: LidarRaycaster + ?Sized>(
    backend: &R,
    physics_world: PhysicsWorldId,
    sweep: &LidarSweep,
    spec: &LidarSpec,
    rays: &[LidarRay],
    interference: &LidarInterference<'_>,
    noise_key: SensorNoiseKey,
    cloud: PointCloud,
) -> LidarInterferedCloud {
    let middle_m = origin_and_pose(sweep, spec, spec.rotation_period_s / 2.0).0;
    let active: Vec<(usize, ActiveSpoofer)> = interference
        .spoofers
        .iter()
        .enumerate()
        .filter(|(_, source)| reaches_sensor(backend, physics_world, spec, middle_m, source))
        .map(|(index, source)| (index, ActiveSpoofer::new(source, middle_m)))
        .collect();

    let mut out = LidarInterferedCloud {
        spoofed: vec![false; cloud.points_m.len()],
        cloud,
    };
    if !active.is_empty() {
        out = spoof(sweep, spec, rays, &active, noise_key, &out.cloud);
    }
    if let Some(window) = &interference.window {
        out = gate(sweep, spec, window, &out);
    }
    out
}

/// One return of a ray while spoofers act on it.
#[derive(Clone, Copy)]
struct Echo {
    range_m: f64,
    point_m: Vec3,
    intensity: f32,
    return_index: u8,
    spoofed: bool,
}

/// A spoofer the sensor can see, with the panel of its phantom.
struct ActiveSpoofer {
    position_m: Vec3,
    spoofer: LidarSpoofer,
    /// From the sensor to the transmitter.
    toward: Vec3,
    /// The same without its vertical part; zero for a transmitter straight above or below.
    bearing: Vec3,
}

impl ActiveSpoofer {
    fn new(source: &LidarSpoofSource, sensor_m: Vec3) -> Self {
        let toward = (source.position_m - sensor_m).normalize_or_zero();
        Self {
            position_m: source.position_m,
            spoofer: source.spoofer,
            toward,
            bearing: Vec3::new(toward.x, 0.0, toward.z).normalize_or_zero(),
        }
    }

    /// Range at which a ray meets the phantom panel.
    fn phantom_range_m(
        &self,
        origin_m: Vec3,
        direction: Vec3,
        [offset_m, width_m, height_m]: [f64; 3],
    ) -> Option<f64> {
        let facing = direction.dot(self.bearing);
        if facing <= 1.0e-6 {
            return None;
        }
        let center_m = self.position_m + self.toward * offset_m;
        let range_m = (center_m - origin_m).dot(self.bearing) / facing;
        let across = origin_m + direction * range_m - center_m;
        let side = Vec3::Y.cross(self.bearing);
        (range_m > 0.0
            && across.dot(side).abs() <= width_m / 2.0
            && across.y.abs() <= height_m / 2.0)
            .then_some(range_m)
    }

    /// Whether the transmitter's light reaches the detector in this direction.
    fn covers(&self, origin_m: Vec3, direction: Vec3) -> bool {
        let toward = (self.position_m - origin_m).normalize_or_zero();
        toward != Vec3::ZERO
            && direction.dot(toward).clamp(-1.0, 1.0).acos() <= self.spoofer.half_angle_rad
    }
}

/// Whether a spoofer is on, in range and in plain sight of the sensor.
fn reaches_sensor<R: LidarRaycaster + ?Sized>(
    backend: &R,
    physics_world: PhysicsWorldId,
    spec: &LidarSpec,
    sensor_m: Vec3,
    source: &LidarSpoofSource,
) -> bool {
    let offset = source.position_m - sensor_m;
    let distance_m = offset.length();
    let direction = offset.normalize_or_zero();
    if !source.spoofer.enabled
        || direction == Vec3::ZERO
        || !distance_m.is_finite()
        || distance_m > source.spoofer.max_distance_m
    {
        return false;
    }
    let query = RaycastQuery {
        origin_m: sensor_m,
        direction,
        max_distance_m: distance_m,
    };
    backend
        .lidar_raycast_at(physics_world, query, spec.rotation_period_s / 2.0)
        .is_ok_and(|hits| {
            hits.iter().all(|hit| {
                Some(hit.entity) == source.entity
                    || hit.distance_m >= distance_m - SPOOFER_HOUSING_M
            })
        })
}

/// The sensor's origin and pose when a ray leaves, as the samplers place them.
fn origin_and_pose(sweep: &LidarSweep, spec: &LidarSpec, time_s: f64) -> (Vec3, Transform3) {
    let fraction = if spec.rotation_period_s > 0.0 && time_s.is_finite() {
        time_s / spec.rotation_period_s
    } else {
        0.0
    };
    let pose = sweep.pose_at(fraction);
    let origin_m = pose.translation + Vec3::new(0.0, spec.height_offset_m, 0.0);
    (origin_m, pose)
}

fn spoof(
    sweep: &LidarSweep,
    spec: &LidarSpec,
    rays: &[LidarRay],
    active: &[(usize, ActiveSpoofer)],
    noise_key: SensorNoiseKey,
    cloud: &PointCloud,
) -> LidarInterferedCloud {
    let random = KeyedRandom::new(
        noise_key.root_seed,
        SPOOF_RANDOM_DOMAIN_V1 ^ mix64(noise_key.sensor_seed),
    );
    let mut returns: HashMap<(u32, u16), Vec<usize>> = HashMap::new();
    for (index, key) in cloud
        .ray_indices
        .iter()
        .zip(&cloud.channel_indices)
        .enumerate()
    {
        returns.entry((*key.0, *key.1)).or_default().push(index);
    }

    let mut out = LidarInterferedCloud {
        cloud: PointCloud::new(),
        spoofed: Vec::with_capacity(cloud.points_m.len()),
    };
    for (ordinal, ray) in rays.iter().enumerate() {
        let timestamp_s = if spec.rotation_period_s > 0.0 {
            ray.time_s
        } else {
            0.0
        };
        let (origin_m, pose) = origin_and_pose(sweep, spec, timestamp_s);
        let (sin_el, cos_el) = ray.elevation_rad.sin_cos();
        let (sin_az, cos_az) = ray.azimuth_rad.sin_cos();
        let direction = pose.rotation * Vec3::new(cos_el * cos_az, sin_el, cos_el * sin_az);
        let mut echoes: Vec<Echo> = returns
            .remove(&(ray.column, ray.channel))
            .unwrap_or_default()
            .into_iter()
            .map(|index| Echo {
                range_m: (cloud.points_m[index] - origin_m).length(),
                point_m: cloud.points_m[index],
                intensity: cloud.intensities[index],
                return_index: cloud.return_indices[index],
                spoofed: false,
            })
            .collect();
        for (index, spoofer) in active {
            if !spoofer.covers(origin_m, direction) {
                continue;
            }
            let slot = *index as u64 * SPOOFER_SLOT_STRIDE + ordinal as u64 * SPOOF_SLOTS_PER_RAY;
            let draw =
                random.sample_unit_f64(noise_key.stable_sensor_id, noise_key.sample_index, slot);
            if draw >= spoofer.spoofer.success_probability {
                continue;
            }
            let jitter_m = spoofer.spoofer.range_jitter_stddev_m.max(0.0)
                * gaussian_pair(&random, noise_key, slot + 1).0;
            answer(spoofer, spec, origin_m, direction, jitter_m, &mut echoes);
        }
        for echo in echoes {
            out.cloud.push_return(
                echo.point_m,
                echo.intensity,
                ray.column,
                echo.return_index,
                ray.channel,
                timestamp_s,
            );
            out.spoofed.push(echo.spoofed);
        }
    }
    debug_assert!(
        returns.is_empty(),
        "the cloud was not cast along these rays"
    );
    out
}

/// What one spoofer does to the returns of one ray.
fn answer(
    active: &ActiveSpoofer,
    spec: &LidarSpec,
    origin_m: Vec3,
    direction: Vec3,
    jitter_m: f64,
    echoes: &mut Vec<Echo>,
) {
    let measurable = |range_m: f64| range_m >= spec.min_range_m && range_m <= spec.max_range_m;
    match active.spoofer.mode {
        LidarSpoofMode::Phantom {
            offset_m,
            width_m,
            height_m,
        } => {
            let Some(range_m) = active
                .phantom_range_m(origin_m, direction, [offset_m, width_m, height_m])
                .map(|range_m| range_m + jitter_m)
                .filter(|range_m| measurable(*range_m))
            else {
                return;
            };
            // The spoofed pulse outshines the scene: it takes the place of the last
            // return the sensor has room for.
            echoes.truncate(usize::from(spec.max_returns).saturating_sub(1));
            echoes.push(Echo {
                range_m,
                point_m: origin_m + direction * range_m,
                intensity: active.spoofer.intensity.clamp(0.0, 1.0) as f32,
                return_index: 0,
                spoofed: true,
            });
        }
        LidarSpoofMode::Remove => echoes.clear(),
        LidarSpoofMode::Shift { offset_m } => {
            for echo in echoes.iter_mut() {
                let along = (echo.point_m - origin_m).normalize_or_zero();
                echo.range_m += offset_m + jitter_m;
                echo.point_m = origin_m + along * echo.range_m;
                echo.spoofed = true;
            }
            echoes.retain(|echo| measurable(echo.range_m));
        }
    }
    echoes.sort_by(|left, right| left.range_m.total_cmp(&right.range_m));
    for (index, echo) in echoes.iter_mut().enumerate() {
        echo.return_index = (index + 1) as u8;
    }
}

fn gate(
    sweep: &LidarSweep,
    spec: &LidarSpec,
    window: &LidarScanWindow,
    scan: &LidarInterferedCloud,
) -> LidarInterferedCloud {
    let cloud = &scan.cloud;
    let mut out = LidarInterferedCloud {
        cloud: PointCloud::new(),
        spoofed: Vec::new(),
    };
    for (index, point_m) in cloud.points_m.iter().enumerate() {
        let timestamp_s = cloud.timestamps_s[index];
        let (origin_m, pose) = origin_and_pose(sweep, spec, timestamp_s);
        if window.admits_point(*point_m, origin_m, &pose) {
            out.cloud.push_return(
                *point_m,
                cloud.intensities[index],
                cloud.ray_indices[index],
                cloud.return_indices[index],
                cloud.channel_indices[index],
                timestamp_s,
            );
            out.spoofed.push(scan.spoofed[index]);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{sample_lidar_pattern_swept, LivoxMid360Pattern};
    use rne_physics::{PhysicsError, RaycastHit};
    use std::f64::consts::{FRAC_PI_2, PI};

    /// Walls: `(x, entity)` planes facing the sensor, endless in y and z.
    struct Walls(Vec<(f64, Entity)>);

    impl LidarRaycaster for Walls {
        fn lidar_raycast(
            &self,
            _: PhysicsWorldId,
            query: RaycastQuery,
        ) -> Result<Vec<RaycastHit>, PhysicsError> {
            let mut hits: Vec<RaycastHit> = self
                .0
                .iter()
                .filter_map(|(x, entity)| {
                    let distance_m = (x - query.origin_m.x) / query.direction.x;
                    (distance_m > 0.0 && distance_m <= query.max_distance_m).then(|| RaycastHit {
                        entity: *entity,
                        distance_m,
                        point_m: query.origin_m + query.direction * distance_m,
                        normal: -Vec3::X,
                    })
                })
                .collect();
            hits.sort_by(|a, b| a.distance_m.total_cmp(&b.distance_m));
            Ok(hits)
        }
    }

    const KEY: SensorNoiseKey = SensorNoiseKey::new(7, 0, 1, 3);

    fn spec() -> LidarSpec {
        LidarSpec {
            ray_count: 361,
            channel_count: 5,
            min_elevation_rad: -0.2,
            max_elevation_rad: 0.2,
            max_range_m: 50.0,
            height_offset_m: 0.0,
            ..LidarSpec::default()
        }
    }

    /// A sensor at the origin turned by nothing, and a wall at x = 20.
    fn scan(
        spec: &LidarSpec,
        walls: &Walls,
        window: Option<LidarScanWindow>,
        spoofers: &[LidarSpoofSource],
        key: SensorNoiseKey,
    ) -> LidarInterferedCloud {
        let world = World::new();
        let sweep = LidarSweep::stationary(Transform3::default());
        let rays = spec.grid_rays();
        let id = PhysicsWorldId::DEFAULT;
        let cloud = sample_lidar_pattern_swept(walls, id, &world, &sweep, spec, &rays, key);
        let interference = LidarInterference { window, spoofers };
        apply_lidar_interference(walls, id, &sweep, spec, &rays, &interference, key, cloud)
    }

    fn wall_at(x: f64) -> Walls {
        Walls(vec![(x, World::new().spawn_empty().id())])
    }

    fn source(mode: LidarSpoofMode) -> LidarSpoofSource {
        LidarSpoofSource {
            position_m: Vec3::new(10.0, 0.0, 0.0),
            spoofer: LidarSpoofer {
                mode,
                ..LidarSpoofer::default()
            },
            entity: None,
        }
    }

    const PHANTOM: LidarSpoofMode = LidarSpoofMode::Phantom {
        offset_m: -4.0,
        width_m: 2.0,
        height_m: 1.5,
    };

    #[test]
    fn nothing_attached_changes_nothing() {
        let (spec, walls) = (spec(), wall_at(20.0));
        let plain = scan(&spec, &walls, None, &[], KEY);
        let mut off = source(LidarSpoofMode::Remove);
        off.spoofer.enabled = false;
        let whole = Some(LidarScanWindow::default());
        assert!(plain.cloud.points_m.len() > 500);
        assert_eq!(scan(&spec, &walls, whole, &[off], KEY), plain);
    }

    #[test]
    fn a_window_reports_exactly_its_part_of_the_scan() {
        let (spec, walls) = (spec(), wall_at(20.0));
        let full = scan(&spec, &walls, None, &[], KEY).cloud;
        let window = LidarScanWindow {
            min_azimuth_rad: -0.5,
            max_azimuth_rad: 0.25,
            min_elevation_rad: 0.0,
            max_range_m: Some(21.0),
            ..LidarScanWindow::default()
        };
        let narrow = scan(&spec, &walls, Some(window), &[], KEY).cloud;
        let inside = |p: &Vec3| {
            let azimuth = p.z.atan2(p.x);
            (-0.5..=0.25).contains(&azimuth) && p.y >= -1e-9 && p.length() <= 21.0
        };
        let expected: Vec<Vec3> = full.points_m.iter().copied().filter(inside).collect();
        assert!(expected.len() > 20 && expected.len() < full.points_m.len() / 4);
        assert_eq!(narrow.points_m, expected);
        assert!(narrow.attributes_are_aligned());
    }

    #[test]
    fn a_window_may_span_the_rear_and_ends_on_its_limits() {
        let rear = LidarScanWindow {
            min_azimuth_rad: FRAC_PI_2 + 0.1,
            max_azimuth_rad: -FRAC_PI_2,
            ..LidarScanWindow::default()
        };
        assert!(rear.admits_direction(PI, 0.0) && rear.admits_direction(-PI, 0.0));
        assert!(rear.admits_direction(-FRAC_PI_2, 0.0));
        assert!(!rear.admits_direction(0.0, 0.0) && !rear.admits_direction(FRAC_PI_2, 0.0));
        let whole = LidarScanWindow::default();
        for azimuth in [-PI, -FRAC_PI_2, 0.0, FRAC_PI_2, PI] {
            assert!(whole.admits_direction(azimuth, FRAC_PI_2));
        }
    }

    #[test]
    fn a_surface_nearer_than_the_window_hides_what_is_behind_it() {
        let mut world = World::new();
        let walls = Walls(vec![
            (2.0, world.spawn_empty().id()),
            (20.0, world.spawn_empty().id()),
        ]);
        let window = LidarScanWindow {
            min_range_m: 5.0,
            min_azimuth_rad: -0.5,
            max_azimuth_rad: 0.5,
            ..LidarScanWindow::default()
        };
        let cloud = scan(&spec(), &walls, Some(window), &[], KEY).cloud;
        assert!(cloud.points_m.is_empty());
    }

    #[test]
    fn a_phantom_stands_in_front_of_the_wall_with_its_size() {
        let (spec, walls) = (spec(), wall_at(20.0));
        let plain = scan(&spec, &walls, None, &[], KEY).cloud;
        let out = scan(&spec, &walls, None, &[source(PHANTOM)], KEY);
        let fake: Vec<Vec3> = (0..out.spoofed.len())
            .filter(|i| out.spoofed[*i])
            .map(|i| out.cloud.points_m[i])
            .collect();
        assert!(fake.len() > 20, "{}", fake.len());
        for p in &fake {
            assert!((p.x - 6.0).abs() < 1e-9 && p.z.abs() <= 1.0 && p.y.abs() <= 0.75);
        }
        // One return per ray: each fake point took the place of one on the wall.
        assert_eq!(out.cloud.points_m.len(), plain.points_m.len());
        assert!(out.cloud.attributes_are_aligned());
    }

    #[test]
    fn a_phantom_shows_against_the_open_sky_and_beside_a_second_return() {
        let empty = Walls(Vec::new());
        let sky = scan(&spec(), &empty, None, &[source(PHANTOM)], KEY);
        assert!(!sky.spoofed.is_empty() && sky.spoofed.iter().all(|s| *s));

        let two = LidarSpec {
            max_returns: 2,
            ..spec()
        };
        let out = scan(&two, &wall_at(20.0), None, &[source(PHANTOM)], KEY);
        let first = out.spoofed.iter().position(|s| *s).unwrap();
        assert_eq!(out.cloud.return_indices[first..first + 2], [1, 2]);
        assert!(!out.spoofed[first + 1]);
        assert!((out.cloud.points_m[first + 1].x - 20.0).abs() < 1e-9);
    }

    #[test]
    fn removal_and_shift_act_only_toward_the_transmitter() {
        let (spec, walls) = (spec(), wall_at(20.0));
        let plain = scan(&spec, &walls, None, &[], KEY).cloud;
        let half_angle = LidarSpoofer::default().half_angle_rad;
        let angle = |p: &Vec3| (p.x / p.length()).acos();
        let outside: Vec<Vec3> = plain
            .points_m
            .iter()
            .copied()
            .filter(|p| angle(p) > half_angle)
            .collect();
        let removed = scan(&spec, &walls, None, &[source(LidarSpoofMode::Remove)], KEY);
        assert_eq!(removed.cloud.points_m, outside);
        assert!(outside.len() < plain.points_m.len());

        let mode = LidarSpoofMode::Shift { offset_m: 3.0 };
        let shifted = scan(&spec, &walls, None, &[source(mode)], KEY);
        assert_eq!(shifted.cloud.points_m.len(), plain.points_m.len());
        for (i, p) in plain.points_m.iter().enumerate() {
            let moved = shifted.cloud.points_m[i].length() - p.length();
            let expected = if shifted.spoofed[i] { 3.0 } else { 0.0 };
            assert!((moved - expected).abs() < 1e-9);
            assert_eq!(shifted.spoofed[i], angle(p) <= half_angle);
        }
    }

    #[test]
    fn a_hidden_or_distant_transmitter_does_nothing() {
        let spec = spec();
        let mut world = World::new();
        let body = world.spawn_empty().id();
        let walls = Walls(vec![(8.0, body)]);
        let plain = scan(&spec, &walls, None, &[], KEY);
        let hidden = source(LidarSpoofMode::Remove);
        assert_eq!(scan(&spec, &walls, None, &[hidden], KEY), plain);
        // Unless what stands there is the transmitter itself.
        let own = LidarSpoofSource {
            entity: Some(body),
            ..hidden
        };
        assert_ne!(scan(&spec, &walls, None, &[own], KEY), plain);

        let mut far = source(LidarSpoofMode::Remove);
        far.spoofer.max_distance_m = 9.0;
        let open = wall_at(20.0);
        assert_eq!(
            scan(&spec, &open, None, &[far], KEY),
            scan(&spec, &open, None, &[], KEY)
        );
    }

    #[test]
    fn partial_success_repeats_with_the_key_and_varies_without_it() {
        let (spec, walls) = (spec(), wall_at(20.0));
        let mut weak = source(PHANTOM);
        weak.spoofer.success_probability = 0.5;
        weak.spoofer.range_jitter_stddev_m = 0.05;
        let count = |out: &LidarInterferedCloud| out.spoofed.iter().filter(|s| **s).count();
        let once = scan(&spec, &walls, None, &[weak], KEY);
        assert_eq!(once, scan(&spec, &walls, None, &[weak], KEY));
        let next = SensorNoiseKey::new(7, 0, 1, 4);
        assert_ne!(once, scan(&spec, &walls, None, &[weak], next));
        let all = count(&scan(&spec, &walls, None, &[source(PHANTOM)], KEY));
        assert!(count(&once) > all / 5 && count(&once) < all * 4 / 5);
    }

    #[test]
    fn the_window_gates_spoofed_returns_too() {
        let window = LidarScanWindow {
            min_range_m: 8.0,
            ..LidarScanWindow::default()
        };
        let out = scan(
            &spec(),
            &wall_at(20.0),
            Some(window),
            &[source(PHANTOM)],
            KEY,
        );
        assert!(!out.cloud.points_m.is_empty() && out.spoofed.iter().all(|s| !*s));
    }

    #[test]
    fn a_mid360_frame_on_the_move_can_be_spoofed_and_narrowed() {
        let spec = crate::livox_mid360_spec();
        let walls = wall_at(20.0);
        let world = World::new();
        let end = Transform3::from_translation_rotation(
            Vec3::new(0.3, 0.0, 0.0),
            rne_math::Quat::IDENTITY,
        );
        let sweep = LidarSweep::new(Transform3::default(), end);
        let pattern = LivoxMid360Pattern::new();
        let id = PhysicsWorldId::DEFAULT;
        let cloud =
            crate::sample_livox_mid360(&walls, id, &world, &sweep, &spec, &pattern, 2, None, KEY);
        let spoofers = [source(PHANTOM)];
        let interference = LidarInterference {
            window: Some(LidarScanWindow {
                min_azimuth_rad: -0.1,
                max_azimuth_rad: 0.1,
                ..LidarScanWindow::default()
            }),
            spoofers: &spoofers,
        };
        let rays = pattern.frame_rays(2);
        let out =
            apply_lidar_interference(&walls, id, &sweep, &spec, &rays, &interference, KEY, cloud);
        let mut fake = 0;
        for (i, p) in out.cloud.points_m.iter().enumerate() {
            let x = 0.3 * out.cloud.timestamps_s[i] / spec.rotation_period_s;
            assert!(p.z.atan2(p.x - x).abs() <= 0.1 + 1e-6);
            if out.spoofed[i] {
                fake += 1;
                // The phantom stays put in the world while the sensor moves.
                assert!((p.x - 6.0).abs() < 1e-6, "{p:?}");
            }
        }
        assert!(fake > 20, "{fake}");
    }
}
