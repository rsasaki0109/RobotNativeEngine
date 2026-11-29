//! Example 167: a real storm from open weather data, felt by a drone and a LiDAR.
//!
//! JMA AMeDAS 八重見ヶ原 (Hachijojima airport, station 44262) recorded a
//! rain band with strong southerly wind on 2026-11-28 06:00-08:50 JST
//! (`assets/weather/amedas_44262_20261128_06.json`, 出典：気象庁). Each
//! ten-minute observation drives:
//!
//! * a quadrotor holding station 30 m up (`rne_robot::MultirotorAero`, wind
//!   interpolated between observations): it tilts into the wind and is blown
//!   downwind whenever holding would need more than its tilt and acceleration
//!   limits;
//! * a 32-beam LiDAR in a ring of concrete walls 60 m away
//!   (`rne_sensor::LidarAtmosphere` from the observation): rain occludes and
//!   attenuates the beams.
//!
//! Run: `cargo run --release -p hachijojima_storm --example 167_hachijojima_storm [-- --smoke]`

use rne_core::SimDuration;
use rne_ecs::{spawn_named, Entity, World};
use rne_math::{Seconds, Vec3};
use rne_opendata::{parse_amedas_point_json, WeatherObservation};
use rne_physics::{PhysicsError, PhysicsWorldId, RaycastHit, RaycastQuery};
use rne_robot::{multirotor_flight, MultirotorAero, MultirotorFlight};
use rne_sensor::{
    sample_lidar_pattern_swept, LidarAtmosphere, LidarMaterial, LidarRay, LidarRaycaster,
    LidarSpec, LidarSweep, SensorNoiseKey,
};
use rne_world::Transform3;

const AMEDAS: &str = include_str!("../../assets/weather/amedas_44262_20261128_06.json");
const HOVER_M: Vec3 = Vec3::new(0.0, 30.0, 0.0);
const WALL_RADIUS_M: f64 = 60.0;
const STEP_HZ: f64 = 50.0;

/// A ring of walls around the sensor.
struct Ring {
    entity: Entity,
}

impl LidarRaycaster for Ring {
    fn lidar_raycast(
        &self,
        _: PhysicsWorldId,
        query: RaycastQuery,
    ) -> Result<Vec<RaycastHit>, PhysicsError> {
        // Horizontal distance to the cylinder of radius WALL_RADIUS_M.
        let o = Vec3::new(query.origin_m.x, 0.0, query.origin_m.z);
        let d = Vec3::new(query.direction.x, 0.0, query.direction.z);
        let a = d.length_squared();
        if a < 1e-12 {
            return Ok(Vec::new());
        }
        let b = o.dot(d);
        let c = o.length_squared() - WALL_RADIUS_M * WALL_RADIUS_M;
        let t = (-b + (b * b - a * c).max(0.0).sqrt()) / a;
        if t <= 0.0 || t > query.max_distance_m {
            return Ok(Vec::new());
        }
        let point = query.origin_m + query.direction * t;
        Ok(vec![RaycastHit {
            entity: self.entity,
            point_m: point,
            normal: -Vec3::new(point.x, 0.0, point.z).normalize(),
            distance_m: t,
        }])
    }
}

fn lidar_spec(atmosphere: LidarAtmosphere) -> LidarSpec {
    LidarSpec {
        max_range_m: 120.0,
        min_range_m: 0.5,
        height_offset_m: 0.0,
        range_noise_stddev_m: 0.02,
        minimum_intensity: 0.0,
        atmosphere,
        ..LidarSpec::default()
    }
}

/// 32 rings of 360 azimuths between -10° and +10°.
fn pattern() -> Vec<LidarRay> {
    let mut rays = Vec::new();
    for channel in 0..32u16 {
        let elevation = (-10.0 + 20.0 * f64::from(channel) / 31.0).to_radians();
        for column in 0..360u32 {
            rays.push(LidarRay {
                azimuth_rad: f64::from(column).to_radians(),
                elevation_rad: elevation,
                time_s: 0.0,
                channel,
                column,
            });
        }
    }
    rays
}

/// Returns and mean intensity of one scan.
fn scan(atmosphere: LidarAtmosphere, seed: u64) -> (usize, f64) {
    let mut world = World::new();
    let wall = spawn_named(&mut world, "wall");
    world.entity_mut(wall).insert(LidarMaterial::concrete());
    let cloud = sample_lidar_pattern_swept(
        &Ring { entity: wall },
        PhysicsWorldId::DEFAULT,
        &world,
        &LidarSweep::stationary(Transform3::IDENTITY),
        &lidar_spec(atmosphere),
        &pattern(),
        SensorNoiseKey::new(167, seed, 0, 0),
    );
    // Only returns from the wall (rain backscatter lands in front of it).
    let wall_points: Vec<f32> = cloud
        .points_m
        .iter()
        .zip(&cloud.intensities)
        .filter(|(p, _)| (Vec3::new(p.x, 0.0, p.z).length() - WALL_RADIUS_M).abs() < 1.0)
        .map(|(_, i)| *i)
        .collect();
    let mean =
        wall_points.iter().map(|&i| f64::from(i)).sum::<f64>() / wall_points.len().max(1) as f64;
    (wall_points.len(), mean)
}

/// Station keeping over one ten-minute window.
#[derive(Clone, Copy, Debug, Default)]
struct Window {
    max_offset_m: f64,
    max_tilt_deg: f64,
}

/// Flies the drone through every observation (wind linearly interpolated)
/// and returns per-window statistics.
fn fly(observations: &[WeatherObservation], window_s: f64) -> Vec<Window> {
    let mut world = World::new();
    let aircraft = spawn_named(&mut world, "drone");
    world.entity_mut(aircraft).insert((
        Transform3 {
            translation: HOVER_M,
            ..Transform3::IDENTITY
        },
        MultirotorFlight {
            target_position_m: HOVER_M,
            ..MultirotorFlight::default()
        },
        MultirotorAero::default(),
    ));
    let wind = |o: &WeatherObservation| o.wind_world_m_s().unwrap_or(Vec3::ZERO);
    let dt = SimDuration::from_seconds(Seconds::new(1.0 / STEP_HZ));
    let steps = (window_s * STEP_HZ) as usize;
    let mut windows = Vec::new();
    for (k, observation) in observations.iter().enumerate() {
        let next = observations.get(k + 1).unwrap_or(observation);
        let mut stats = Window::default();
        for step in 0..steps {
            let f = step as f64 / steps as f64;
            let w = wind(observation) * (1.0 - f) + wind(next) * f;
            world.get_mut::<MultirotorAero>(aircraft).unwrap().wind_m_s = w;
            multirotor_flight(&mut world, dt);
            let t = world.get::<Transform3>(aircraft).unwrap();
            stats.max_offset_m = stats.max_offset_m.max((t.translation - HOVER_M).length());
            let up = t.rotation * Vec3::Y;
            stats.max_tilt_deg = stats
                .max_tilt_deg
                .max(up.y.clamp(-1.0, 1.0).acos().to_degrees());
        }
        windows.push(stats);
    }
    windows
}

fn main() {
    let smoke = std::env::args().any(|a| a == "--smoke");
    let observations = parse_amedas_point_json(AMEDAS).expect("bundled AMeDAS file");
    let observations = if smoke {
        &observations[..3]
    } else {
        &observations[..]
    };
    let windows = fly(observations, 600.0);
    let (clear_returns, clear_intensity) = scan(LidarAtmosphere::default(), 0);
    println!(
        "AMeDAS 八重見ヶ原 (Hachijojima airport) 2026-11-28; LiDAR clear-air: {clear_returns} wall returns, mean intensity {clear_intensity:.3}"
    );
    println!(
        "{:<6} {:>6} {:>5} {:>7} | {:>9} {:>8} | {:>8} {:>8}",
        "JST", "wind", "from", "rain", "max tilt", "max off", "returns", "intens."
    );
    for (k, (o, w)) in observations.iter().zip(&windows).enumerate() {
        let (returns, intensity) = scan(o.lidar_atmosphere(), k as u64 + 1);
        println!(
            "{:02}:{:02}  {:>4.1} m/s {:>4.0}° {:>4.0} mm/h | {:>8.1}° {:>6.1} m | {:>7.1}% {:>8.3}",
            o.time_jst.3,
            o.time_jst.4,
            o.wind_speed_m_s.unwrap_or(f64::NAN),
            o.wind_from_rad.map_or(f64::NAN, f64::to_degrees),
            o.rain_rate_mm_h().unwrap_or(0.0),
            w.max_tilt_deg,
            w.max_offset_m,
            100.0 * returns as f64 / clear_returns as f64,
            intensity
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_storm_blows_the_drone_away_and_rain_costs_returns() {
        let observations = parse_amedas_point_json(AMEDAS).unwrap();
        // 06:00 JST, 19.4 m/s: beyond what the drone can hold.
        let first = fly(&observations[..2], 120.0);
        assert!(first[0].max_offset_m > 10.0, "{first:?}");
        // 08:20 JST, 6.1 m/s: held to centimetres after settling.
        let calm = fly(&observations[14..15], 120.0);
        assert!(calm[0].max_tilt_deg < 15.0, "{calm:?}");

        let (clear, clear_intensity) = scan(LidarAtmosphere::default(), 0);
        let worst = observations
            .iter()
            .max_by(|a, b| {
                a.rain_rate_mm_h()
                    .unwrap()
                    .total_cmp(&b.rain_rate_mm_h().unwrap())
            })
            .unwrap();
        let (rainy, rainy_intensity) = scan(worst.lidar_atmosphere(), 1);
        assert!(rainy < clear, "{rainy} vs {clear}");
        assert!(rainy_intensity < clear_intensity);
    }
}
