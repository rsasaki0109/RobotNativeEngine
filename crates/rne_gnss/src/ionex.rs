//! Global ionosphere maps (IONEX) as the true ionosphere.
//!
//! The IGS ionosphere analysis centres publish global maps of vertical total
//! electron content (VTEC) every 15 minutes to 2 hours, in IONEX format (for
//! example UPC-IonSAT's rapid `UPC0OPSRAP_<yyyy><ddd>0000_01D_01H_GIM.INX`).
//! [`parse_ionex`] reads the TEC maps; [`IonexMaps::slant_delay_l1_m`] gives
//! the L1 delay along a line of sight through the standard single-layer
//! model at the map's shell height. Set on a receiver with
//! [`crate::GnssReceiver::set_true_ionosphere`], the maps replace the scaled
//! Klobuchar model as the truth, so the error a single-frequency receiver
//! keeps after its broadcast correction is the real one of that day.
//!
//! Interpolation follows the IONEX 1.0 recommendation: bilinear in latitude
//! and longitude, and linear in time between two maps each rotated with the
//! Sun (longitude shifted by 360° per day). IONEX epochs are UTC; they are
//! moved to GPS time with [`IONEX_GPS_MINUS_UTC_S`].

use crate::atmosphere::GPS_L1_HZ;
use crate::geodesy::Geodetic;
use crate::orbit::GnssSystem;
use crate::rinex::gnss_time_from_calendar;
use crate::time::GnssTime;
use serde::{Deserialize, Serialize};

/// GPS minus UTC in seconds used for IONEX epochs (leap seconds since 2017).
pub const IONEX_GPS_MINUS_UTC_S: f64 = 18.0;
/// L1 group delay per TEC unit (1e16 electrons/m²), meters: 40.3e16 / f².
pub fn l1_delay_m_per_tecu() -> f64 {
    40.3e16 / (GPS_L1_HZ * GPS_L1_HZ)
}

/// Errors from [`parse_ionex`].
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum IonexError {
    /// Not an IONEX file.
    #[error("not an IONEX file: {0}")]
    NotIonex(String),
    /// A required header record is missing or malformed.
    #[error("bad or missing header record {0}")]
    Header(&'static str),
    /// A map is malformed.
    #[error("TEC map {0} is malformed")]
    Map(usize),
}

/// Global VTEC maps.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct IonexMaps {
    /// Map epochs in GPS time.
    pub epochs: Vec<GnssTime>,
    /// First latitude, last latitude and step, degrees.
    pub latitudes_deg: (f64, f64, f64),
    /// First longitude, last longitude and step, degrees.
    pub longitudes_deg: (f64, f64, f64),
    /// Shell height above the base radius, meters.
    pub shell_height_m: f64,
    /// Base (Earth) radius, meters.
    pub base_radius_m: f64,
    /// VTEC in TEC units, per map, row-major (latitude rows, longitude columns).
    pub vtec_tecu: Vec<Vec<f64>>,
}

impl IonexMaps {
    fn grid_counts(&self) -> (usize, usize) {
        let (a, b, d) = self.latitudes_deg;
        let (c, e, f) = self.longitudes_deg;
        (
            ((b - a) / d).round() as usize + 1,
            ((e - c) / f).round() as usize + 1,
        )
    }

    /// VTEC of map `index` at a latitude and longitude, bilinear; `None`
    /// outside the grid or where the map has no value.
    fn map_vtec(&self, index: usize, latitude_deg: f64, longitude_deg: f64) -> Option<f64> {
        let (rows, cols) = self.grid_counts();
        let (lat0, _, dlat) = self.latitudes_deg;
        let (lon0, _, dlon) = self.longitudes_deg;
        let lon = (longitude_deg - lon0).rem_euclid(360.0) + lon0;
        let u = (lon - lon0) / dlon;
        let v = (latitude_deg - lat0) / dlat;
        if !(0.0..=(cols - 1) as f64).contains(&u) || !(0.0..=(rows - 1) as f64).contains(&v) {
            return None;
        }
        let (c, r) = (
            (u.floor() as usize).min(cols - 2),
            (v.floor() as usize).min(rows - 2),
        );
        let (fu, fv) = (u - c as f64, v - r as f64);
        let map = self.vtec_tecu.get(index)?;
        let at = |r: usize, c: usize| map.get(r * cols + c).copied().filter(|x| x.is_finite());
        Some(
            at(r, c)? * (1.0 - fu) * (1.0 - fv)
                + at(r, c + 1)? * fu * (1.0 - fv)
                + at(r + 1, c)? * (1.0 - fu) * fv
                + at(r + 1, c + 1)? * fu * fv,
        )
    }

    /// VTEC in TECU at `time` over a latitude and longitude: linear in time
    /// between the two enclosing maps, each rotated with the Sun. `None`
    /// outside the maps' time span.
    pub fn vtec_tecu(&self, time: GnssTime, latitude_deg: f64, longitude_deg: f64) -> Option<f64> {
        let k = self
            .epochs
            .windows(2)
            .position(|w| time.seconds_since(w[0]) >= 0.0 && time.seconds_since(w[1]) <= 0.0)?;
        let (t0, t1) = (self.epochs[k], self.epochs[k + 1]);
        let span = t1.seconds_since(t0);
        let (d0, d1) = (time.seconds_since(t0), time.seconds_since(t1));
        let e0 = self.map_vtec(k, latitude_deg, longitude_deg + d0 * 360.0 / 86_400.0)?;
        let e1 = self.map_vtec(k + 1, latitude_deg, longitude_deg + d1 * 360.0 / 86_400.0)?;
        Some(e0 * (-d1 / span) + e1 * (d0 / span))
    }

    /// L1 ionospheric delay in meters along the line of sight from
    /// `receiver` at `azimuth_rad` / `elevation_rad`: VTEC at the pierce
    /// point times the single-layer mapping `1 / cos z′`, with
    /// `sin z′ = R / (R + H) · cos(elevation)`.
    pub fn slant_delay_l1_m(
        &self,
        time: GnssTime,
        receiver: &Geodetic,
        azimuth_rad: f64,
        elevation_rad: f64,
    ) -> Option<f64> {
        if elevation_rad <= 0.0 {
            return Some(0.0);
        }
        let r = self.base_radius_m;
        let h = self.shell_height_m;
        let sin_z = r / (r + h) * elevation_rad.cos();
        let z_prime = sin_z.asin();
        // Earth-centred angle between the receiver and the pierce point.
        let psi = std::f64::consts::FRAC_PI_2 - elevation_rad - z_prime;
        let lat = receiver.latitude_rad;
        let pierce_lat = (lat.sin() * psi.cos() + lat.cos() * psi.sin() * azimuth_rad.cos()).asin();
        let pierce_lon =
            receiver.longitude_rad + (psi.sin() * azimuth_rad.sin() / pierce_lat.cos()).asin();
        let vtec = self.vtec_tecu(time, pierce_lat.to_degrees(), pierce_lon.to_degrees())?;
        Some(vtec / z_prime.cos() * l1_delay_m_per_tecu())
    }
}

fn header_numbers(line: &str) -> Vec<f64> {
    line.get(..60.min(line.len()))
        .unwrap_or("")
        .split_whitespace()
        .filter_map(|t| t.parse().ok())
        .collect()
}

/// Parses the TEC maps of an IONEX 1.0 file (RMS and height maps are
/// ignored). Missing values (9999) become `NaN`.
pub fn parse_ionex(text: &str) -> Result<IonexMaps, IonexError> {
    let lines: Vec<&str> = text.lines().collect();
    let first = lines.first().copied().unwrap_or_default();
    if !first.get(20..).unwrap_or("").starts_with("IONOSPHERE MAPS")
        && !first.contains("IONOSPHERE MAPS")
    {
        return Err(IonexError::NotIonex(first.trim_end().to_string()));
    }
    let mut exponent = -1.0;
    let (mut lat, mut lon, mut hgt, mut radius) = (None, None, None, None);
    let mut index = 0;
    while index < lines.len() {
        let line = lines[index];
        index += 1;
        let label = line.get(60..).unwrap_or("").trim();
        match label {
            "EXPONENT" => exponent = header_numbers(line).first().copied().unwrap_or(-1.0),
            "LAT1 / LAT2 / DLAT" => lat = Some(header_numbers(line)),
            "LON1 / LON2 / DLON" => lon = Some(header_numbers(line)),
            "HGT1 / HGT2 / DHGT" => hgt = Some(header_numbers(line)),
            "BASE RADIUS" => radius = header_numbers(line).first().copied(),
            "END OF HEADER" => break,
            _ => {}
        }
    }
    let triple = |v: Option<Vec<f64>>, name| match v {
        Some(v) if v.len() >= 3 => Ok((v[0], v[1], v[2])),
        _ => Err(IonexError::Header(name)),
    };
    let latitudes_deg = triple(lat, "LAT1 / LAT2 / DLAT")?;
    let longitudes_deg = triple(lon, "LON1 / LON2 / DLON")?;
    let shell = triple(hgt, "HGT1 / HGT2 / DHGT")?;
    let base_radius_km = radius.ok_or(IonexError::Header("BASE RADIUS"))?;
    let mut maps = IonexMaps {
        epochs: Vec::new(),
        latitudes_deg,
        longitudes_deg,
        shell_height_m: shell.0 * 1e3,
        base_radius_m: base_radius_km * 1e3,
        vtec_tecu: Vec::new(),
    };
    let (rows, cols) = maps.grid_counts();
    let scale = 10.0_f64.powf(exponent);
    while index < lines.len() {
        let label = lines[index].get(60..).unwrap_or("").trim();
        index += 1;
        if label == "START OF RMS MAP" || label == "START OF HEIGHT MAP" {
            break;
        }
        if label != "START OF TEC MAP" {
            continue;
        }
        let map_number = maps.vtec_tecu.len();
        let epoch_line = lines.get(index).copied().unwrap_or("");
        let e = header_numbers(epoch_line);
        if e.len() < 6 {
            return Err(IonexError::Map(map_number));
        }
        index += 1;
        let utc = gnss_time_from_calendar(
            GnssSystem::Gps,
            e[0] as i32,
            e[1] as u32,
            e[2] as u32,
            e[3] as u32,
            e[4] as u32,
            e[5],
        );
        let mut values = Vec::with_capacity(rows * cols);
        while index < lines.len() {
            let line = lines[index];
            let label = line.get(60..).unwrap_or("").trim();
            if label == "END OF TEC MAP" {
                index += 1;
                break;
            }
            if label != "LAT/LON1/LON2/DLON/H" {
                values.extend(line.split_whitespace().map(|t| match t.parse::<f64>() {
                    Ok(v) if v != 9999.0 => v * scale,
                    _ => f64::NAN,
                }));
            }
            index += 1;
        }
        if values.len() != rows * cols {
            return Err(IonexError::Map(map_number));
        }
        maps.epochs.push(utc.add_seconds(IONEX_GPS_MINUS_UTC_S));
        maps.vtec_tecu.push(values);
    }
    if maps.vtec_tecu.is_empty() {
        return Err(IonexError::Map(0));
    }
    Ok(maps)
}

#[cfg(test)]
mod tests {
    use super::*;

    const UPC: &str = include_str!("../../../assets/gnss/upc_gim_20261126_0204.inx");

    #[test]
    fn reads_the_upc_maps() {
        let maps = parse_ionex(UPC).unwrap();
        assert_eq!(maps.epochs.len(), 3);
        assert_eq!(maps.latitudes_deg, (87.5, -87.5, -2.5));
        assert!((maps.shell_height_m - 450e3).abs() < 1e-6);
        assert_eq!(maps.vtec_tecu[0].len(), 71 * 73);
        // The 02:00 map starts at 5.9 TECU (59 x 10^-1).
        assert!((maps.vtec_tecu[0][0] - 5.9).abs() < 1e-9);
        // 0.162 m of L1 delay per TECU.
        assert!((l1_delay_m_per_tecu() - 0.1624).abs() < 1e-3);
    }

    #[test]
    fn tsukuba_noon_has_a_plausible_ionosphere() {
        let maps = parse_ionex(UPC).unwrap();
        // 03:00 UTC is local noon in Japan: a daytime ionosphere of a few
        // tens of TECU at 36° N in late 2026.
        let t = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 26, 3, 0, 18.0);
        let vtec = maps.vtec_tecu(t, 36.0, 140.0).unwrap();
        assert!((5.0..80.0).contains(&vtec), "{vtec}");
        let receiver = Geodetic::from_degrees(36.1, 140.1, 70.0);
        let zenith = maps
            .slant_delay_l1_m(t, &receiver, 0.0, std::f64::consts::FRAC_PI_2)
            .unwrap();
        let low = maps
            .slant_delay_l1_m(t, &receiver, 0.0, 10.0_f64.to_radians())
            .unwrap();
        // Mapping 2.55x at 10°, but toward the north the pierce point is
        // 1,100 km away where the ionosphere is thinner.
        assert!(low > 1.5 * zenith && low < 3.0 * zenith, "{zenith} {low}");
        let south = maps
            .slant_delay_l1_m(t, &receiver, std::f64::consts::PI, 10.0_f64.to_radians())
            .unwrap();
        assert!(south > low, "{south} {low}");
        // Outside the maps' span: no value.
        assert!(maps
            .vtec_tecu(t.add_seconds(7_300.0), 36.0, 140.0)
            .is_none());
        assert!(matches!(parse_ionex("nope"), Err(IonexError::NotIonex(_))));
    }
}
