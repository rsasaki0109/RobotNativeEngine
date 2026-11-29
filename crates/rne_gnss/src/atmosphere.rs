//! Broadcast-model atmospheric delays: the GPS Klobuchar ionosphere and the
//! Saastamoinen troposphere with a standard atmosphere.
//!
//! The receiver simulation applies the *true* delays (the models scaled by
//! [`AtmosphereConfig`] truth factors) to the measurements, while the
//! broadcast Klobuchar coefficients are published with the ephemerides; a
//! solver that applies the broadcast models is left with the difference, the
//! way a real single-frequency receiver is.

use crate::time::GnssTime;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// GPS L1 frequency in Hz; ionospheric delays are quoted at L1.
pub const GPS_L1_HZ: f64 = 1_575.42e6;

/// Klobuchar broadcast ionosphere coefficients.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct KlobucharParams {
    /// Amplitude coefficients (s, s/semicircle, ...).
    pub alpha: [f64; 4],
    /// Period coefficients (s, s/semicircle, ...).
    pub beta: [f64; 4],
}

impl Default for KlobucharParams {
    /// A moderate-activity broadcast set.
    fn default() -> Self {
        Self {
            alpha: [0.1118e-7, -0.7451e-8, -0.5961e-7, 0.1192e-6],
            beta: [0.1167e6, -0.2294e6, -0.1311e6, 0.1049e7],
        }
    }
}

impl KlobucharParams {
    /// Klobuchar L1 ionospheric delay in meters (IS-GPS-200 20.3.3.5.2.5).
    pub fn delay_l1_m(
        &self,
        time: GnssTime,
        latitude_rad: f64,
        longitude_rad: f64,
        azimuth_rad: f64,
        elevation_rad: f64,
    ) -> f64 {
        if elevation_rad <= 0.0 {
            return 0.0;
        }
        let el = elevation_rad / PI;
        let psi = 0.0137 / (el + 0.11) - 0.022;
        let mut phi = (latitude_rad / PI + psi * azimuth_rad.cos()).clamp(-0.416, 0.416);
        let lambda = longitude_rad / PI + psi * azimuth_rad.sin() / (phi * PI).cos();
        phi += 0.064 * ((lambda - 1.617) * PI).cos();
        let mut local_s = 43_200.0 * lambda + time.tow_s;
        local_s -= (local_s / 86_400.0).floor() * 86_400.0;
        let obliquity = 1.0 + 16.0 * (0.53 - el).powi(3);
        let poly = |c: &[f64; 4]| c[0] + phi * (c[1] + phi * (c[2] + phi * c[3]));
        let amplitude = poly(&self.alpha).max(0.0);
        let period = poly(&self.beta).max(72_000.0);
        let x = 2.0 * PI * (local_s - 50_400.0) / period;
        let seconds = if x.abs() < 1.57 {
            5.0e-9 + amplitude * (1.0 + x * x * (-0.5 + x * x / 24.0))
        } else {
            5.0e-9
        };
        crate::orbit::SPEED_OF_LIGHT_M_S * obliquity * seconds
    }
}

/// Saastamoinen zenith-mapped tropospheric delay in meters with a standard
/// atmosphere (relative humidity `humidity`).
pub fn saastamoinen_delay_m(
    latitude_rad: f64,
    height_m: f64,
    elevation_rad: f64,
    humidity: f64,
) -> f64 {
    if elevation_rad <= 0.0 || !(-100.0..=1.0e4).contains(&height_m) {
        return 0.0;
    }
    let h = height_m.max(0.0);
    let pressure = 1013.25 * (1.0 - 2.2557e-5 * h).powf(5.2568);
    let temperature = 15.0 - 6.5e-3 * h + 273.16;
    saastamoinen_met_delay_m(
        latitude_rad,
        h,
        elevation_rad,
        pressure,
        temperature,
        humidity,
    )
}

/// Saastamoinen delay from pressure (hPa), temperature (K) and relative
/// humidity at the antenna.
fn saastamoinen_met_delay_m(
    latitude_rad: f64,
    height_m: f64,
    elevation_rad: f64,
    pressure_hpa: f64,
    temperature_k: f64,
    humidity: f64,
) -> f64 {
    let vapour =
        6.108 * humidity * ((17.15 * temperature_k - 4684.0) / (temperature_k - 38.45)).exp();
    let zenith = std::f64::consts::FRAC_PI_2 - elevation_rad;
    let hydrostatic = 0.002_276_8 * pressure_hpa
        / (1.0 - 0.002_66 * (2.0 * latitude_rad).cos() - 0.000_28 * height_m / 1.0e3)
        / zenith.cos();
    let wet = 0.002_277 * (1255.0 / temperature_k + 0.05) * vapour / zenith.cos();
    hydrostatic + wet
}

/// Measured surface weather at a meteorological station, for example a
/// JMA AMeDAS observation (`rne_opendata::weather`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SurfaceWeather {
    /// Station pressure in hPa.
    pub pressure_hpa: f64,
    /// Air temperature in kelvin.
    pub temperature_k: f64,
    /// Relative humidity in `[0, 1]`.
    pub relative_humidity: f64,
    /// Station height in meters, in the receiver's (ellipsoidal) reference.
    pub height_m: f64,
}

impl SurfaceWeather {
    /// Whether the values are physical.
    pub fn is_valid(&self) -> bool {
        (300.0..=1_100.0).contains(&self.pressure_hpa)
            && (180.0..=340.0).contains(&self.temperature_k)
            && (0.0..=1.0).contains(&self.relative_humidity)
            && self.height_m.is_finite()
    }

    /// Saastamoinen delay in meters at `height_m`, with the station's
    /// pressure and temperature carried to that height (6.5 K/km lapse
    /// rate, hydrostatic pressure) and the relative humidity kept.
    pub fn saastamoinen_delay_m(
        &self,
        latitude_rad: f64,
        height_m: f64,
        elevation_rad: f64,
    ) -> f64 {
        if elevation_rad <= 0.0 || !(-100.0..=1.0e4).contains(&height_m) {
            return 0.0;
        }
        const LAPSE_K_M: f64 = 6.5e-3;
        // g·M/(R·L) for dry air.
        const EXPONENT: f64 = 5.2559;
        let dh = height_m - self.height_m;
        let temperature = self.temperature_k - LAPSE_K_M * dh;
        let pressure = self.pressure_hpa * (temperature / self.temperature_k).powf(EXPONENT);
        saastamoinen_met_delay_m(
            latitude_rad,
            height_m.max(0.0),
            elevation_rad,
            pressure,
            temperature,
            self.relative_humidity,
        )
    }
}

/// Truth model of the atmosphere relative to the broadcast models.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AtmosphereConfig {
    /// Broadcast Klobuchar coefficients (published with the navigation data).
    pub klobuchar: KlobucharParams,
    /// True ionosphere = Klobuchar x this factor (Klobuchar removes ~50-70 %).
    pub iono_truth_scale: f64,
    /// True troposphere = Saastamoinen x this factor.
    pub tropo_truth_scale: f64,
    /// Relative humidity used by the Saastamoinen model.
    pub humidity: f64,
    /// Measured weather that sets the true troposphere instead of the
    /// standard atmosphere (still scaled by `tropo_truth_scale`). The
    /// receiver's own correction keeps the standard atmosphere, as a real
    /// receiver's does, so the difference stays in the measurements.
    #[serde(default)]
    pub truth_weather: Option<SurfaceWeather>,
}

impl Default for AtmosphereConfig {
    fn default() -> Self {
        Self {
            klobuchar: KlobucharParams::default(),
            iono_truth_scale: 1.4,
            tropo_truth_scale: 1.03,
            humidity: 0.7,
            truth_weather: None,
        }
    }
}

impl AtmosphereConfig {
    /// Whether the configuration is finite.
    pub fn is_valid(&self) -> bool {
        self.iono_truth_scale.is_finite()
            && self.iono_truth_scale >= 0.0
            && self.tropo_truth_scale.is_finite()
            && self.tropo_truth_scale >= 0.0
            && (0.0..=1.0).contains(&self.humidity)
            && self.truth_weather.is_none_or(|w| w.is_valid())
    }

    /// The true tropospheric delay in meters (before `tropo_truth_scale`):
    /// from [`Self::truth_weather`] when set, else the standard atmosphere.
    pub fn truth_tropo_delay_m(&self, latitude_rad: f64, height_m: f64, elevation_rad: f64) -> f64 {
        match self.truth_weather {
            Some(weather) => weather.saastamoinen_delay_m(latitude_rad, height_m, elevation_rad),
            None => saastamoinen_delay_m(latitude_rad, height_m, elevation_rad, self.humidity),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measured_weather_reproduces_the_standard_atmosphere_and_moves_with_it() {
        let lat = 36.0_f64.to_radians();
        let el = 30.0_f64.to_radians();
        // The standard atmosphere at 100 m, given as weather at 100 m.
        let h: f64 = 100.0;
        let standard = SurfaceWeather {
            pressure_hpa: 1013.25 * (1.0 - 2.2557e-5 * h).powf(5.2568),
            temperature_k: 15.0 - 6.5e-3 * h + 273.16,
            relative_humidity: 0.7,
            height_m: h,
        };
        let a = standard.saastamoinen_delay_m(lat, h, el);
        let b = saastamoinen_delay_m(lat, h, el, 0.7);
        assert!((a - b).abs() < 1e-9, "{a} {b}");
        // Carried 500 m up it still agrees with the standard model to a mm.
        let up = standard.saastamoinen_delay_m(lat, 600.0, el)
            - saastamoinen_delay_m(lat, 600.0, el, 0.7);
        assert!(up.abs() < 2e-3, "{up}");
        // 10 hPa more pressure: about 2.3 mm per hPa at zenith, / sin(el).
        let high = SurfaceWeather {
            pressure_hpa: standard.pressure_hpa + 10.0,
            ..standard
        };
        let d = high.saastamoinen_delay_m(lat, h, el) - a;
        assert!((d - 0.0228 / el.sin()).abs() < 2e-3, "{d}");
        let config = AtmosphereConfig {
            truth_weather: Some(high),
            ..AtmosphereConfig::default()
        };
        assert!(config.is_valid());
        assert!((config.truth_tropo_delay_m(lat, h, el) - a - d).abs() < 1e-12);
        let bad = AtmosphereConfig {
            truth_weather: Some(SurfaceWeather {
                relative_humidity: 2.0,
                ..standard
            }),
            ..AtmosphereConfig::default()
        };
        assert!(!bad.is_valid());
    }

    #[test]
    fn klobuchar_is_metres_and_grows_toward_the_horizon() {
        let params = KlobucharParams::default();
        let noon = GnssTime::new(2400, 2.0 * 86_400.0 + 4.0 * 3_600.0);
        let (lat, lon) = (36.0_f64.to_radians(), 140.0_f64.to_radians());
        let zenith = params.delay_l1_m(noon, lat, lon, 0.0, std::f64::consts::FRAC_PI_2);
        let low = params.delay_l1_m(noon, lat, lon, 0.0, 10.0_f64.to_radians());
        assert!(zenith > 1.0 && zenith < 15.0, "{zenith}");
        assert!(low > 2.0 * zenith);
    }

    #[test]
    fn saastamoinen_zenith_is_about_2_4_m_at_sea_level() {
        let zenith = saastamoinen_delay_m(0.6, 0.0, std::f64::consts::FRAC_PI_2, 0.7);
        assert!((2.3..2.6).contains(&zenith), "{zenith}");
        let low = saastamoinen_delay_m(0.6, 0.0, 10.0_f64.to_radians(), 0.7);
        assert!(low > 5.0 * zenith);
    }
}
