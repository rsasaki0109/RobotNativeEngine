//! Surface weather from JMA AMeDAS open data.
//!
//! The Japan Meteorological Agency publishes ten-minute observations of
//! about 1,300 AMeDAS stations as JSON (`https://www.jma.go.jp/bosai/amedas/
//! data/point/<code>/<yyyymmdd>_<hh>.json`, three hours per file, the last
//! ten days or so; station list at `.../amedas/const/amedastable.json`),
//! under the JMA website terms (compatible with CC BY 4.0; credit
//! "出典：気象庁"). [`parse_amedas_point_json`] reads such a file into
//! [`WeatherObservation`]s: pressure, temperature, humidity, wind,
//! precipitation and visibility, each only when the station reports it with
//! a normal quality flag.
//!
//! [`WeatherObservation::gnss_weather`] turns an observation into the
//! [`SurfaceWeather`] that `rne_gnss` uses as the true troposphere, and
//! [`WeatherObservation::wind_velocity_enu_m_s`] and
//! [`WeatherObservation::wind_world_m_s`] give the wind for vehicle and drone
//! models (`rne_robot::MultirotorAero`), and
//! [`WeatherObservation::lidar_atmosphere`] the rain, snow and fog that
//! `rne_sensor` LiDARs see.

use rne_gnss::{GnssTime, SurfaceWeather};
use rne_math::Vec3;
use rne_sensor::LidarAtmosphere;
use serde_json::Value;

/// Errors from [`parse_amedas_point_json`].
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum WeatherError {
    /// The text is not JSON of the AMeDAS point layout.
    #[error("not an AMeDAS point file: {0}")]
    Format(String),
}

/// One ten-minute AMeDAS observation. Missing or suspect values are `None`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeatherObservation {
    /// Observation time in Japan Standard Time: year, month, day, hour, minute.
    pub time_jst: (i32, u32, u32, u32, u32),
    /// The same instant in GPS time.
    pub time: GnssTime,
    /// Station pressure in hPa.
    pub pressure_hpa: Option<f64>,
    /// Air temperature in °C.
    pub temperature_c: Option<f64>,
    /// Relative humidity in `[0, 1]`.
    pub relative_humidity: Option<f64>,
    /// Mean wind speed over ten minutes in m/s.
    pub wind_speed_m_s: Option<f64>,
    /// Direction the wind blows from, clockwise from north in radians;
    /// `None` when calm or not reported.
    pub wind_from_rad: Option<f64>,
    /// Precipitation in the last ten minutes, in mm.
    pub precipitation_10min_mm: Option<f64>,
    /// Visibility in meters.
    pub visibility_m: Option<f64>,
}

impl WeatherObservation {
    /// Rain rate in mm/h from the ten-minute precipitation.
    pub fn rain_rate_mm_h(&self) -> Option<f64> {
        self.precipitation_10min_mm.map(|mm| 6.0 * mm)
    }

    /// Wind velocity (where the air moves to) in ENU, m/s; zero when calm.
    pub fn wind_velocity_enu_m_s(&self) -> Option<Vec3> {
        let speed = self.wind_speed_m_s?;
        Some(match self.wind_from_rad {
            Some(from) => Vec3::new(-speed * from.sin(), -speed * from.cos(), 0.0),
            None => Vec3::ZERO,
        })
    }

    /// Wind velocity in RNE world axes (`x` east, `y` up, `z` south), m/s.
    pub fn wind_world_m_s(&self) -> Option<Vec3> {
        self.wind_velocity_enu_m_s()
            .map(|w| Vec3::new(w.x, 0.0, -w.y))
    }

    /// Wind in RNE world axes at `height_m` above the ground, from the
    /// station wind measured at `anemometer_height_m` with the power-law
    /// profile `v(z) = v(z_a)·(z/z_a)^α` (`exponent` α: about
    /// [`WIND_SHEAR_OPEN`] over open land, [`WIND_SHEAR_SUBURBAN`] over towns).
    /// Heights are clamped to at least 1 m.
    pub fn wind_world_at_height_m_s(
        &self,
        height_m: f64,
        anemometer_height_m: f64,
        exponent: f64,
    ) -> Option<Vec3> {
        let scale = (height_m.max(1.0) / anemometer_height_m.max(1.0)).powf(exponent);
        self.wind_world_m_s().map(|w| w * scale)
    }

    /// What a LiDAR beam crosses: the ten-minute precipitation as a rain
    /// rate, or as a snow water-equivalent rate at or below
    /// [`SNOW_BELOW_C`]; and fog from the visibility by Koschmieder's law
    /// (`σ = 3.912 / V`, less the clear-air value at 20 km), when the
    /// station reports visibility. Missing values count as clear.
    pub fn lidar_atmosphere(&self) -> LidarAtmosphere {
        let rate = self.rain_rate_mm_h().unwrap_or(0.0).max(0.0);
        let snowing = self.temperature_c.is_some_and(|t| t <= SNOW_BELOW_C);
        let fog_extinction_per_m = self.visibility_m.filter(|v| *v > 0.0).map_or(0.0, |v| {
            (KOSCHMIEDER / v - KOSCHMIEDER / CLEAR_VISIBILITY_M).max(0.0)
        });
        LidarAtmosphere {
            fog_extinction_per_m,
            rain_rate_mm_h: if snowing { 0.0 } else { rate },
            snow_rate_mm_h: if snowing { rate } else { 0.0 },
            ..LidarAtmosphere::default()
        }
    }

    /// The observation as `rne_gnss` surface weather at a station whose
    /// ellipsoidal height is `station_height_m` (the AMeDAS altitude is
    /// above sea level: add the geoid height). `None` without pressure,
    /// temperature and humidity.
    pub fn gnss_weather(&self, station_height_m: f64) -> Option<SurfaceWeather> {
        Some(SurfaceWeather {
            pressure_hpa: self.pressure_hpa?,
            temperature_k: self.temperature_c? + 273.15,
            relative_humidity: self.relative_humidity?,
            height_m: station_height_m,
        })
    }
}

/// The observation nearest `time`, if any lies within `max_gap_s`.
pub fn nearest_observation(
    observations: &[WeatherObservation],
    time: GnssTime,
    max_gap_s: f64,
) -> Option<&WeatherObservation> {
    observations
        .iter()
        .map(|o| (o, time.seconds_since(o.time).abs()))
        .filter(|(_, gap)| *gap <= max_gap_s)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(o, _)| o)
}

/// Power-law wind-shear exponent over open, flat land.
pub const WIND_SHEAR_OPEN: f64 = 0.14;
/// Power-law wind-shear exponent over towns and suburbs.
pub const WIND_SHEAR_SUBURBAN: f64 = 0.22;
/// Typical AMeDAS anemometer height above ground, in meters (stations
/// differ; JMA lists each one's height).
pub const AMEDAS_ANEMOMETER_HEIGHT_M: f64 = 10.0;

/// Precipitation at or below this air temperature counts as snow, in °C.
pub const SNOW_BELOW_C: f64 = 0.5;
/// Koschmieder constant `−ln(0.02)` for a 2 % contrast threshold.
const KOSCHMIEDER: f64 = 3.912;
/// Visibility treated as clear air, in meters.
const CLEAR_VISIBILITY_M: f64 = 20_000.0;

/// GPS minus UTC in seconds (leap seconds since 2017).
pub const GPS_MINUS_UTC_S: f64 = 18.0;

/// Parses one AMeDAS point file (`{"yyyymmddhhmmss": {"temp": [value,
/// flag], ...}, ...}`) into observations sorted by time. Values whose
/// quality flag is not 0 (normal) are dropped. Times are JST; GPS time is
/// JST − 9 h + [`GPS_MINUS_UTC_S`].
pub fn parse_amedas_point_json(text: &str) -> Result<Vec<WeatherObservation>, WeatherError> {
    let root: Value =
        serde_json::from_str(text).map_err(|e| WeatherError::Format(e.to_string()))?;
    let map = root
        .as_object()
        .ok_or_else(|| WeatherError::Format("top level is not an object".into()))?;
    let mut out = Vec::with_capacity(map.len());
    for (stamp, fields) in map {
        let digits = |range: std::ops::Range<usize>| -> Result<u32, WeatherError> {
            stamp
                .get(range)
                .and_then(|s| s.parse().ok())
                .ok_or_else(|| WeatherError::Format(format!("bad time stamp {stamp:?}")))
        };
        if stamp.len() != 14 {
            return Err(WeatherError::Format(format!("bad time stamp {stamp:?}")));
        }
        let (year, month, day) = (digits(0..4)? as i32, digits(4..6)?, digits(6..8)?);
        let (hour, minute) = (digits(8..10)?, digits(10..12)?);
        let jst = rne_gnss::gnss_time_from_calendar(
            rne_gnss::GnssSystem::Gps,
            year,
            month,
            day,
            hour,
            minute,
            0.0,
        );
        let value = |name: &str| -> Option<f64> {
            let pair = fields.get(name)?.as_array()?;
            let flag = pair.get(1)?.as_i64()?;
            (flag == 0).then(|| pair.first()?.as_f64()).flatten()
        };
        let direction = value("windDirection");
        out.push(WeatherObservation {
            time_jst: (year, month, day, hour, minute),
            time: jst.add_seconds(-9.0 * 3_600.0 + GPS_MINUS_UTC_S),
            pressure_hpa: value("pressure"),
            temperature_c: value("temp"),
            relative_humidity: value("humidity").map(|h| (h / 100.0).clamp(0.0, 1.0)),
            wind_speed_m_s: value("wind"),
            // 16-point compass, 1 = NNE … 16 = N, 0 = calm.
            wind_from_rad: direction
                .filter(|d| *d >= 1.0)
                .map(|d| (d * 22.5).to_radians()),
            precipitation_10min_mm: value("precipitation10m"),
            visibility_m: value("visibility"),
        });
    }
    out.sort_by(|a, b| a.time.seconds_since(b.time).total_cmp(&0.0));
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    const TSUKUBA: &str = include_str!("../../../assets/weather/amedas_40336_20261126_09.json");

    #[test]
    fn parses_the_tsukuba_morning() {
        let obs = parse_amedas_point_json(TSUKUBA).unwrap();
        assert_eq!(obs.len(), 18);
        assert!(obs
            .windows(2)
            .all(|w| w[1].time.seconds_since(w[0].time) == 600.0));
        let first = obs[0];
        assert_eq!(first.time_jst, (2026, 11, 26, 9, 0));
        // 09:00 JST = 00:00 UTC = 00:00:18 GPST, Thursday of week 2446.
        assert_eq!(first.time.week, 2446);
        assert!((first.time.tow_s - (4.0 * 86_400.0 + 18.0)).abs() < 1e-9);
        assert_eq!(first.pressure_hpa, Some(1019.1));
        assert_eq!(first.temperature_c, Some(4.8));
        assert_eq!(first.relative_humidity, Some(0.75));
        // Direction 12 = west: the air moves east.
        let wind = first.wind_velocity_enu_m_s().unwrap();
        assert!((wind.x - 2.4).abs() < 1e-9 && wind.y.abs() < 1e-9, "{wind}");
        assert_eq!(first.rain_rate_mm_h(), Some(0.0));
        let weather = first.gnss_weather(65.0).unwrap();
        assert!((weather.temperature_k - 277.95).abs() < 1e-9);
    }

    #[test]
    fn hachijojima_storm_maps_to_rain_and_wind() {
        let storm = parse_amedas_point_json(include_str!(
            "../../../assets/weather/amedas_44262_20261128_06.json"
        ))
        .unwrap();
        let worst = storm
            .iter()
            .max_by(|a, b| {
                a.rain_rate_mm_h()
                    .unwrap()
                    .total_cmp(&b.rain_rate_mm_h().unwrap())
            })
            .unwrap();
        // 9.5 mm in ten minutes at 07:50 JST.
        assert_eq!(worst.time_jst, (2026, 11, 28, 7, 50));
        let atmosphere = worst.lidar_atmosphere();
        assert!((atmosphere.rain_rate_mm_h - 57.0).abs() < 1e-9);
        assert_eq!(atmosphere.snow_rate_mm_h, 0.0);
        // 19.4 m/s from the south at 06:00 JST: the air moves north, world -z.
        let wind = storm[0].wind_world_m_s().unwrap();
        assert!(wind.z < -19.0 && wind.x.abs() < 1e-9, "{wind}");
        // Twice as high over a town: 2^0.22 ≈ 1.165 times the wind.
        let up = storm[0]
            .wind_world_at_height_m_s(20.0, 10.0, WIND_SHEAR_SUBURBAN)
            .unwrap();
        assert!((up.length() / wind.length() - 2.0_f64.powf(0.22)).abs() < 1e-12);
        let snow = WeatherObservation {
            temperature_c: Some(-1.0),
            visibility_m: Some(1_000.0),
            ..*worst
        };
        let a = snow.lidar_atmosphere();
        assert_eq!((a.rain_rate_mm_h, a.snow_rate_mm_h), (0.0, 57.0));
        assert!((a.fog_extinction_per_m - (3.912e-3 - 3.912 / 20_000.0)).abs() < 1e-12);
    }

    #[test]
    fn suspect_values_and_bad_files_are_handled() {
        let obs = parse_amedas_point_json(
            r#"{"20261126120000":{"temp":[12.2,0],"pressure":[1017.8,5],"windDirection":[0,0],"wind":[0.0,0]}}"#,
        )
        .unwrap();
        assert_eq!(obs[0].temperature_c, Some(12.2));
        assert_eq!(obs[0].pressure_hpa, None);
        assert_eq!(obs[0].wind_velocity_enu_m_s(), Some(Vec3::ZERO));
        assert!(obs[0].gnss_weather(0.0).is_none());
        assert!(parse_amedas_point_json("[]").is_err());
        assert!(parse_amedas_point_json(r#"{"2026":{}}"#).is_err());
        let t = obs[0].time;
        assert!(nearest_observation(&obs, t.add_seconds(300.0), 600.0).is_some());
        assert!(nearest_observation(&obs, t.add_seconds(900.0), 600.0).is_none());
    }
}
