//! Real broadcast ephemerides from RINEX 3 navigation files.
//!
//! Space agencies publish every satellite's broadcast navigation message as
//! open data: the IGS merges them into daily RINEX 3 "BRDC" files (for
//! example `BRDC00IGS_R_<yyyy><ddd>0000_01D_MN.rnx` from the IGS data centres
//! at BKG, CDDIS or IGN). [`parse_rinex3_navigation`] reads the GPS, Galileo,
//! QZSS and BeiDou Keplerian records of such a file (GLONASS, SBAS and NavIC
//! records are skipped) together with the broadcast Klobuchar coefficients
//! from its header.
//!
//! [`RinexNavigation::constellation_at`] turns the records into the sky of a
//! real date and place: a [`Constellation`] that keeps every healthy record
//! and evaluates the full broadcast model (harmonic corrections, secular
//! node and inclination rates, the BeiDou GEO frame), switching each
//! satellite to the record with the nearest reference time as a real
//! receiver does. Its exported [`crate::NavigationMessage`] carries the same
//! records, so a solver places every satellite where the simulation did.
//! Scenarios can run as long as the file has records (a daily file covers
//! the day).
//!
//! Times are GPS time. Galileo and QZSS records are already in GPS-aligned
//! weeks; BeiDou records (BDT) are moved to GPS time (`GPST = BDT + 14 s`,
//! BDT week 0 = GPS week 1356).

use crate::atmosphere::KlobucharParams;
use crate::ephemeris::{BroadcastEphemeris, Harmonics};
use crate::orbit::{
    Constellation, GnssSystem, SatelliteId, BEIDOU_MU_M3_S2, BEIDOU_ROTATION_RAD_S, EARTH_MU_M3_S2,
    EARTH_ROTATION_RAD_S,
};
use crate::time::GnssTime;
use rne_math::Vec3;
use serde::{Deserialize, Serialize};

/// GPS week of BeiDou time week zero.
pub const BEIDOU_WEEK_OFFSET: u32 = 1356;
/// GPS time minus BeiDou time in seconds.
pub const BEIDOU_TIME_OFFSET_S: f64 = 14.0;
/// Records further than this from the requested epoch are not used, in
/// seconds (the GPS fit interval is 4 h, centred on toe).
pub const DEFAULT_MAX_AGE_S: f64 = 2.0 * 3_600.0;

/// Errors from [`parse_rinex3_navigation`].
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum RinexError {
    /// The file does not start with a RINEX 3 navigation header.
    #[error("not a RINEX 3 navigation file: {0}")]
    NotNavigation(String),
    /// The header has no `END OF HEADER` line.
    #[error("missing END OF HEADER")]
    MissingHeaderEnd,
    /// A record is shorter than its system's layout.
    #[error("record {satellite} at line {line} is truncated")]
    Truncated {
        /// Satellite token of the record.
        satellite: String,
        /// One-based line number of the record's first line.
        line: usize,
    },
    /// A field could not be read as a number.
    #[error("line {line}: cannot read number {text:?}")]
    BadNumber {
        /// One-based line number.
        line: usize,
        /// Field text.
        text: String,
    },
}

/// One Keplerian broadcast record with everything needed to evaluate it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RinexEphemeris {
    /// Satellite.
    pub id: SatelliteId,
    /// Reference time of clock, in GPS time.
    pub toc: GnssTime,
    /// Reference time of ephemeris, in GPS time.
    pub toe: GnssTime,
    /// Clock bias in seconds.
    pub af0_s: f64,
    /// Clock drift in s/s.
    pub af1: f64,
    /// Clock drift rate in s/s².
    pub af2_per_s: f64,
    /// Issue of data (IODE, Galileo IODnav, BeiDou AODE).
    pub iode: u16,
    /// Sine harmonic correction to the orbit radius in meters.
    pub crs_m: f64,
    /// Mean motion difference in rad/s.
    pub delta_n_rad_s: f64,
    /// Mean anomaly at toe in radians.
    pub m0_rad: f64,
    /// Cosine harmonic correction to the argument of latitude in radians.
    pub cuc_rad: f64,
    /// Eccentricity.
    pub eccentricity: f64,
    /// Sine harmonic correction to the argument of latitude in radians.
    pub cus_rad: f64,
    /// Square root of the semi-major axis in √m.
    pub sqrt_a: f64,
    /// Cosine harmonic correction to the inclination in radians.
    pub cic_rad: f64,
    /// Longitude of the ascending node at the weekly epoch in radians.
    pub omega0_rad: f64,
    /// Sine harmonic correction to the inclination in radians.
    pub cis_rad: f64,
    /// Inclination at toe in radians.
    pub i0_rad: f64,
    /// Cosine harmonic correction to the orbit radius in meters.
    pub crc_m: f64,
    /// Argument of perigee in radians.
    pub omega_rad: f64,
    /// Rate of right ascension in rad/s.
    pub omega_dot_rad_s: f64,
    /// Rate of inclination in rad/s.
    pub idot_rad_s: f64,
    /// Broadcast health word as written in the file (see
    /// [`Self::is_healthy`]).
    pub health: u32,
    /// Broadcast group delay in seconds (GPS/QZSS TGD, Galileo BGD E5a/E1,
    /// BeiDou TGD1): single-frequency L1/E1/B1 users subtract it from the
    /// satellite clock.
    pub tgd_s: f64,
}

impl RinexEphemeris {
    /// Whether the satellite flags its primary signal healthy: GPS and
    /// BeiDou any non-zero health; Galileo the E1-B data validity and signal
    /// health bits (0-2); QZSS the L1 C/A bit (the most significant of its
    /// six), since the other bits flag L2C, L5, L1C and L1C/B separately.
    pub fn is_healthy(&self) -> bool {
        match self.id.system {
            GnssSystem::Galileo => self.health & 0b111 == 0,
            GnssSystem::Qzss => self.health & 0b10_0000 == 0,
            _ => self.health == 0,
        }
    }

    /// The record in this crate's [`BroadcastEphemeris`] form (GPS-time toe;
    /// a BeiDou record's node is moved by the 14 s between BDT and GPS time
    /// so that both forms give the same positions).
    pub fn broadcast(&self) -> BroadcastEphemeris {
        let omega0_rad = if self.id.system == GnssSystem::BeiDou {
            self.omega0_rad + BEIDOU_ROTATION_RAD_S * BEIDOU_TIME_OFFSET_S
        } else {
            self.omega0_rad
        };
        BroadcastEphemeris {
            id: self.id,
            toe: self.toe,
            sqrt_a: self.sqrt_a,
            eccentricity: self.eccentricity,
            i0_rad: self.i0_rad,
            omega0_rad,
            omega_rad: self.omega_rad,
            m0_rad: self.m0_rad,
            delta_n_rad_s: self.delta_n_rad_s,
            omega_dot_rad_s: self.omega_dot_rad_s,
            idot_rad_s: self.idot_rad_s,
            af0_s: self.af0_s + self.af1 * self.toe.seconds_since(self.toc),
            af1: self.af1,
            iode: self.iode,
            harmonics: Harmonics {
                cuc_rad: self.cuc_rad,
                cus_rad: self.cus_rad,
                crc_m: self.crc_m,
                crs_m: self.crs_m,
                cic_rad: self.cic_rad,
                cis_rad: self.cis_rad,
            },
        }
    }

    /// Satellite clock offset (polynomial only) at `time`, in seconds.
    pub fn clock_bias_s(&self, time: GnssTime) -> f64 {
        let dt = time.seconds_since(self.toc);
        self.af0_s + dt * (self.af1 + dt * self.af2_per_s)
    }

    /// ECEF satellite position at `time` with the full broadcast model
    /// (IS-GPS-200 Table 20-IV; the BeiDou ICD's GEO transformation for
    /// BeiDou PRN 1-5 and 59-63).
    pub fn position_ecef(&self, time: GnssTime) -> Vec3 {
        let (mu, rotation) = match self.id.system {
            GnssSystem::BeiDou => (BEIDOU_MU_M3_S2, BEIDOU_ROTATION_RAD_S),
            _ => (EARTH_MU_M3_S2, EARTH_ROTATION_RAD_S),
        };
        let a = self.sqrt_a * self.sqrt_a;
        let tk = time.seconds_since(self.toe);
        let n = (mu / (a * a * a)).sqrt() + self.delta_n_rad_s;
        let mean = self.m0_rad + n * tk;
        let e = self.eccentricity;
        let mut eccentric = mean;
        for _ in 0..12 {
            let step = (eccentric - e * eccentric.sin() - mean) / (1.0 - e * eccentric.cos());
            eccentric -= step;
            if step.abs() < 1.0e-14 {
                break;
            }
        }
        let true_anomaly = ((1.0 - e * e).sqrt() * eccentric.sin()).atan2(eccentric.cos() - e);
        let phi = true_anomaly + self.omega_rad;
        let (sin2, cos2) = (2.0 * phi).sin_cos();
        let u = phi + self.cus_rad * sin2 + self.cuc_rad * cos2;
        let r = a * (1.0 - e * eccentric.cos()) + self.crs_m * sin2 + self.crc_m * cos2;
        let inclination =
            self.i0_rad + self.idot_rad_s * tk + self.cis_rad * sin2 + self.cic_rad * cos2;
        let (x, y) = (r * u.cos(), r * u.sin());
        let (sin_i, cos_i) = inclination.sin_cos();
        if self.id.is_beidou_geo() {
            // Toe is a BeiDou time of week in the ICD formula.
            let toe_bdt_s = self.toe.add_seconds(-BEIDOU_TIME_OFFSET_S).tow_s;
            let node = self.omega0_rad + self.omega_dot_rad_s * tk - rotation * toe_bdt_s;
            let (sin_node, cos_node) = node.sin_cos();
            let g = Vec3::new(
                x * cos_node - y * cos_i * sin_node,
                x * sin_node + y * cos_i * cos_node,
                y * sin_i,
            );
            let (sin5, cos5) = (-5.0_f64).to_radians().sin_cos();
            let (gx, gy, gz) = (g.x, g.y * cos5 + g.z * sin5, -g.y * sin5 + g.z * cos5);
            let (sin_r, cos_r) = (rotation * tk).sin_cos();
            return Vec3::new(gx * cos_r + gy * sin_r, -gx * sin_r + gy * cos_r, gz);
        }
        let toe_s = match self.id.system {
            GnssSystem::BeiDou => self.toe.add_seconds(-BEIDOU_TIME_OFFSET_S).tow_s,
            _ => self.toe.tow_s,
        };
        let node = self.omega0_rad + (self.omega_dot_rad_s - rotation) * tk - rotation * toe_s;
        let (sin_node, cos_node) = node.sin_cos();
        Vec3::new(
            x * cos_node - y * cos_i * sin_node,
            x * sin_node + y * cos_i * cos_node,
            y * sin_i,
        )
    }
}

/// The contents of a RINEX 3 navigation file.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RinexNavigation {
    /// RINEX format version.
    pub version: f64,
    /// GPS Klobuchar coefficients (`GPSA`/`GPSB`), if present.
    pub gps_klobuchar: Option<KlobucharParams>,
    /// Current GPS-UTC leap seconds, if present.
    pub leap_seconds: Option<i32>,
    /// Records in file order.
    pub ephemerides: Vec<RinexEphemeris>,
}

impl RinexNavigation {
    /// The healthy record of `id` whose toe is nearest `time`, if one lies
    /// within `max_age_s`. Ties go to the earlier record in the file.
    pub fn nearest(
        &self,
        id: SatelliteId,
        time: GnssTime,
        max_age_s: f64,
    ) -> Option<&RinexEphemeris> {
        let mut best: Option<(&RinexEphemeris, f64)> = None;
        for record in self
            .ephemerides
            .iter()
            .filter(|r| r.id == id && r.is_healthy())
        {
            let age = time.seconds_since(record.toe).abs();
            if age <= max_age_s && best.is_none_or(|(_, b)| age < b) {
                best = Some((record, age));
            }
        }
        best.map(|(r, _)| r)
    }

    /// Satellites with at least one record, sorted.
    pub fn satellites(&self) -> Vec<SatelliteId> {
        let mut ids: Vec<SatelliteId> = self.ephemerides.iter().map(|r| r.id).collect();
        ids.sort();
        ids.dedup();
        ids
    }

    /// The real constellation of `systems` at `epoch`: every healthy
    /// satellite with a record within [`DEFAULT_MAX_AGE_S`] of `epoch`,
    /// driven by all of its healthy records (see
    /// [`Constellation::from_broadcast`]). Each [`crate::Satellite::orbit`] is the
    /// two-body orbit through the broadcast state at `epoch` (for sky plots
    /// and similar); the receiver uses the records. Set the receiver's
    /// `ReceiverConfig::epoch` to `epoch`.
    pub fn constellation_at(&self, epoch: GnssTime, systems: &[GnssSystem]) -> Constellation {
        let records: Vec<BroadcastEphemeris> = self
            .ephemerides
            .iter()
            .filter(|r| systems.contains(&r.id.system) && r.is_healthy())
            .map(RinexEphemeris::broadcast)
            .collect();
        Constellation::from_broadcast(&records, epoch, DEFAULT_MAX_AGE_S)
    }
}

/// GPS time of a calendar date and time given in a system's own time scale
/// (GPS, Galileo and QZSS: GPS time; BeiDou: BDT, moved to GPS time).
pub fn gnss_time_from_calendar(
    system: GnssSystem,
    year: i32,
    month: u32,
    day: u32,
    hour: u32,
    minute: u32,
    second: f64,
) -> GnssTime {
    let days = days_from_civil(year, month, day) - days_from_civil(1980, 1, 6);
    let seconds = days as f64 * 86_400.0 + f64::from(hour * 3_600 + minute * 60) + second;
    let offset = if system == GnssSystem::BeiDou {
        BEIDOU_TIME_OFFSET_S
    } else {
        0.0
    };
    GnssTime::new(0, 0.0).add_seconds(seconds + offset)
}

/// Days since 1970-01-01 of a proleptic Gregorian date.
fn days_from_civil(year: i32, month: u32, day: u32) -> i64 {
    let y = i64::from(year) - i64::from(month <= 2);
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let m = i64::from(month);
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + i64::from(day) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// Parses a RINEX 3 navigation file (`N` type, any satellite system).
///
/// GPS (`G`), Galileo (`E`), QZSS (`J`) and BeiDou (`C`) records are read;
/// GLONASS, SBAS and NavIC records are skipped. Fields use the fixed
/// 19-character layout of RINEX 3 (`D` or `E` exponents).
pub fn parse_rinex3_navigation(text: &str) -> Result<RinexNavigation, RinexError> {
    let lines: Vec<&str> = text.lines().collect();
    let first = lines.first().copied().unwrap_or_default();
    let version: f64 = first
        .get(0..9)
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(0.0);
    if !(3.0..4.0).contains(&version) || first.get(20..21) != Some("N") {
        return Err(RinexError::NotNavigation(first.trim_end().to_string()));
    }
    let mut navigation = RinexNavigation {
        version,
        ..RinexNavigation::default()
    };
    let mut alpha = None;
    let mut beta = None;
    let mut body = None;
    for (index, line) in lines.iter().enumerate() {
        let label = line.get(60..).unwrap_or("").trim();
        match label {
            "END OF HEADER" => {
                body = Some(index + 1);
                break;
            }
            "IONOSPHERIC CORR" => {
                let values = header_values(line, index)?;
                match line.get(0..4) {
                    Some("GPSA") => alpha = Some(values),
                    Some("GPSB") => beta = Some(values),
                    _ => {}
                }
            }
            "LEAP SECONDS" => {
                navigation.leap_seconds = line.get(0..6).and_then(|s| s.trim().parse().ok());
            }
            _ => {}
        }
    }
    let body = body.ok_or(RinexError::MissingHeaderEnd)?;
    if let (Some(alpha), Some(beta)) = (alpha, beta) {
        navigation.gps_klobuchar = Some(KlobucharParams { alpha, beta });
    }

    let mut index = body;
    while index < lines.len() {
        let line = lines[index];
        if line.trim().is_empty() {
            index += 1;
            continue;
        }
        let system = match line.as_bytes()[0] {
            b'G' => Some(GnssSystem::Gps),
            b'E' => Some(GnssSystem::Galileo),
            b'J' => Some(GnssSystem::Qzss),
            b'C' => Some(GnssSystem::BeiDou),
            _ => None,
        };
        let record_lines = match line.as_bytes()[0] {
            b'R' | b'S' => 4,
            _ => 8,
        };
        let Some(system) = system else {
            index += record_lines;
            continue;
        };
        let token = line.get(0..3).unwrap_or(line).to_string();
        if index + record_lines > lines.len() {
            return Err(RinexError::Truncated {
                satellite: token,
                line: index + 1,
            });
        }
        navigation.ephemerides.push(parse_record(
            system,
            &lines[index..index + record_lines],
            index,
        )?);
        index += record_lines;
    }
    Ok(navigation)
}

fn header_values(line: &str, index: usize) -> Result<[f64; 4], RinexError> {
    let mut out = [0.0; 4];
    for (k, value) in out.iter_mut().enumerate() {
        let start = 5 + 12 * k;
        *value = number(line.get(start..start + 12).unwrap_or(""), index)?;
    }
    Ok(out)
}

fn number(field: &str, index: usize) -> Result<f64, RinexError> {
    let text = field.trim();
    if text.is_empty() {
        return Ok(0.0);
    }
    text.replace(['D', 'd'], "E")
        .parse()
        .map_err(|_| RinexError::BadNumber {
            line: index + 1,
            text: text.to_string(),
        })
}

fn parse_record(
    system: GnssSystem,
    lines: &[&str],
    start: usize,
) -> Result<RinexEphemeris, RinexError> {
    let first = lines[0];
    let token = first.get(0..3).unwrap_or(first).to_string();
    let truncated = || RinexError::Truncated {
        satellite: token.clone(),
        line: start + 1,
    };
    let prn: u8 = first
        .get(1..3)
        .and_then(|s| s.trim().parse().ok())
        .ok_or_else(truncated)?;
    let int = |range: std::ops::Range<usize>| -> Result<u32, RinexError> {
        first
            .get(range)
            .and_then(|s| s.trim().parse().ok())
            .ok_or_else(truncated)
    };
    let (year, month, day) = (int(4..8)? as i32, int(9..11)?, int(12..14)?);
    let (hour, minute, second) = (int(15..17)?, int(18..20)?, int(21..23)?);
    let toc = gnss_time_from_calendar(system, year, month, day, hour, minute, f64::from(second));
    // Field k of line l: line 0 holds three after the epoch, the rest four.
    let field = |l: usize, k: usize| -> Result<f64, RinexError> {
        let start_col = if l == 0 { 23 + 19 * k } else { 4 + 19 * k };
        let line = lines[l];
        if line.len() < start_col {
            return Ok(0.0);
        }
        number(
            line.get(start_col..(start_col + 19).min(line.len()))
                .unwrap_or(""),
            start + l,
        )
    };
    let toe_sow = field(3, 0)?;
    let week = field(5, 2)?;
    let toe = if system == GnssSystem::BeiDou {
        GnssTime::new(week as u32 + BEIDOU_WEEK_OFFSET, toe_sow).add_seconds(BEIDOU_TIME_OFFSET_S)
    } else {
        GnssTime::new(week as u32, toe_sow)
    };
    let health = field(6, 1)? as u32;
    let tgd_s = field(6, 2)?;
    Ok(RinexEphemeris {
        id: SatelliteId { system, prn },
        toc,
        toe,
        af0_s: field(0, 0)?,
        af1: field(0, 1)?,
        af2_per_s: field(0, 2)?,
        iode: field(1, 0)? as u16,
        crs_m: field(1, 1)?,
        delta_n_rad_s: field(1, 2)?,
        m0_rad: field(1, 3)?,
        cuc_rad: field(2, 0)?,
        eccentricity: field(2, 1)?,
        cus_rad: field(2, 2)?,
        sqrt_a: field(2, 3)?,
        cic_rad: field(3, 1)?,
        omega0_rad: field(3, 2)?,
        cis_rad: field(3, 3)?,
        i0_rad: field(4, 0)?,
        crc_m: field(4, 1)?,
        omega_rad: field(4, 2)?,
        omega_dot_rad_s: field(4, 3)?,
        idot_rad_s: field(5, 0)?,
        health,
        tgd_s,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geodesy::{EnuFrame, Geodetic};

    const FIXTURE: &str = include_str!("../../../assets/gnss/brdc_20261126_0204.rnx");

    fn nav() -> RinexNavigation {
        parse_rinex3_navigation(FIXTURE).expect("fixture parses")
    }

    fn eccentric_galileo(id: SatelliteId) -> bool {
        id.system == GnssSystem::Galileo && matches!(id.prn, 14 | 18)
    }

    fn epoch() -> GnssTime {
        gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 26, 3, 0, 0.0)
    }

    #[test]
    fn calendar_matches_gps_week_and_beidou_offset() {
        // 2026-11-26 is a Thursday of GPS week 2446.
        let t = epoch();
        assert_eq!(t.week, 2446);
        assert!((t.tow_s - (4.0 * 86_400.0 + 3.0 * 3_600.0)).abs() < 1e-9);
        let b = gnss_time_from_calendar(GnssSystem::BeiDou, 2026, 11, 26, 3, 0, 0.0);
        assert!((b.seconds_since(t) - 14.0).abs() < 1e-9);
    }

    #[test]
    fn parses_header_and_all_four_systems() {
        let nav = nav();
        assert_eq!(nav.leap_seconds, Some(18));
        let k = nav.gps_klobuchar.expect("GPSA/GPSB");
        assert!((k.alpha[0] - 1.5832e-8).abs() < 1e-13);
        assert!((k.beta[3] - 7.8643e5).abs() < 1.0);
        for system in [
            GnssSystem::Gps,
            GnssSystem::Galileo,
            GnssSystem::Qzss,
            GnssSystem::BeiDou,
        ] {
            let count = nav
                .satellites()
                .iter()
                .filter(|id| id.system == system)
                .count();
            assert!(count >= 5, "{system:?}: {count}");
        }
        let g01 = nav.ephemerides[0];
        assert_eq!(g01.id.to_string(), "G01");
        assert!((g01.sqrt_a - 5.153_732_971_19e3).abs() < 1e-6);
        assert!((g01.toe.tow_s - 352_800.0).abs() < 1e-9);
        assert_eq!(g01.toe.week, 2446);
        assert!((g01.af0_s - 1.196_297_816_93e-4).abs() < 1e-15);
    }

    #[test]
    fn rejects_non_navigation_text() {
        assert!(matches!(
            parse_rinex3_navigation("     3.04           O: OBSERVATION DATA"),
            Err(RinexError::NotNavigation(_))
        ));
        let header_only = &FIXTURE[..FIXTURE.find("END OF HEADER").unwrap()];
        assert_eq!(
            parse_rinex3_navigation(header_only),
            Err(RinexError::MissingHeaderEnd)
        );
    }

    #[test]
    fn consecutive_records_agree_at_their_midpoint() {
        // Two independent uploads must place the satellite at the same spot:
        // a check on the parser and the propagation together.
        let nav = nav();
        let mut checked = 0;
        for id in nav.satellites() {
            let records: Vec<_> = nav
                .ephemerides
                .iter()
                .filter(|r| r.id == id && r.is_healthy())
                .collect();
            for pair in records.windows(2) {
                let gap = pair[1].toe.seconds_since(pair[0].toe);
                if !(3_000.0..=7_300.0).contains(&gap) {
                    continue;
                }
                let mid = pair[0].toe.add_seconds(0.5 * gap);
                let d = (pair[0].position_ecef(mid) - pair[1].position_ecef(mid)).length();
                // E14 and E18 were left in eccentric orbits by their launch
                // and carry coarser ephemerides.
                let tolerance_m = if eccentric_galileo(id) { 100.0 } else { 10.0 };
                assert!(d < tolerance_m, "{id}: {d} m");
                checked += 1;
            }
        }
        assert!(checked > 80, "{checked}");
    }

    #[test]
    fn orbits_have_the_real_radii() {
        let nav = nav();
        let t = epoch();
        for record in &nav.ephemerides {
            let r = record.position_ecef(t).length();
            // Radius within the orbit's own perigee and apogee, and the
            // semi-major axis the system's class of orbit has.
            let a = record.sqrt_a * record.sqrt_a;
            let e = record.eccentricity;
            assert!(
                r > a * (1.0 - e) - 1.0e3 && r < a * (1.0 + e) + 1.0e3,
                "{}: {r}",
                record.id
            );
            let expected = match record.id.system {
                GnssSystem::Gps => 26_560e3,
                GnssSystem::Galileo if eccentric_galileo(record.id) => 27_977e3,
                GnssSystem::Galileo => 29_600e3,
                GnssSystem::BeiDou if record.sqrt_a < 6_000.0 => 27_906e3,
                _ => 42_164e3,
            };
            assert!(
                (a - expected).abs() < 0.01 * expected,
                "{}: a = {a}",
                record.id
            );
        }
    }

    #[test]
    fn fitted_constellation_follows_the_broadcast_orbits() {
        let nav = nav();
        let t = epoch();
        let constellation = nav.constellation_at(t, &[GnssSystem::Gps]);
        assert!(constellation.len() >= 28, "{}", constellation.len());
        for satellite in constellation.satellites() {
            let record = nav.nearest(satellite.id, t, DEFAULT_MAX_AGE_S).unwrap();
            for (dt, tolerance_m) in [(0.0, 1.0), (1_800.0, 3_000.0), (3_600.0, 10_000.0)] {
                let d = (satellite.orbit.position_ecef(dt)
                    - record.position_ecef(t.add_seconds(dt)))
                .length();
                assert!(d < tolerance_m, "{} at {dt} s: {d} m", satellite.id);
            }
        }
    }

    #[test]
    fn broadcast_form_reproduces_every_record() {
        let nav = nav();
        for record in &nav.ephemerides {
            let b = record.broadcast();
            for dt in [-3_600.0, 0.0, 1_800.0, 7_200.0] {
                let t = record.toe.add_seconds(dt);
                let d = (b.position_ecef(t) - record.position_ecef(t)).length();
                assert!(d < 1e-3, "{} at {dt}: {d} m", record.id);
            }
            assert!((b.af0_s - record.clock_bias_s(record.toe)).abs() < 1e-15);
        }
    }

    #[test]
    fn constellation_follows_the_records_for_hours_and_switches_uploads() {
        let nav = nav();
        let epoch = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 26, 2, 0, 0.0);
        let sky = nav.constellation_at(epoch, &[GnssSystem::Gps, GnssSystem::BeiDou]);
        assert!(sky.is_broadcast());
        for (index, satellite) in sky.satellites().iter().enumerate() {
            for t in [0.0, 1_700.0, 4_000.0, 7_200.0] {
                let time = epoch.add_seconds(t);
                let record = nav
                    .ephemerides
                    .iter()
                    .filter(|r| r.id == satellite.id && r.is_healthy())
                    .min_by(|a, b| {
                        time.seconds_since(a.toe)
                            .abs()
                            .total_cmp(&time.seconds_since(b.toe).abs())
                    })
                    .unwrap();
                let d = (sky.position_ecef(index, epoch, t) - record.position_ecef(time)).length();
                assert!(d < 1e-3, "{} at {t}: {d} m", satellite.id);
            }
            // The two-body view agrees at the epoch.
            let d = (sky.position_ecef(index, epoch, 0.0) - satellite.orbit.position_ecef(0.0))
                .length();
            assert!(d < 1.0, "{}: {d}", satellite.id);
        }
        // The exported navigation message is the real records.
        let message = sky.broadcast_ephemerides(epoch, 3_600.0);
        assert_eq!(message.len(), sky.len());
        assert!(message.iter().all(|r| !r.harmonics.is_zero()));
    }

    #[test]
    fn real_sky_over_tsukuba_has_qzss_near_zenith() {
        // QZSS is designed to dwell high over Japan; its IGSO satellites must
        // show up at high elevation from Tsukuba in the real sky.
        let nav = nav();
        let t = epoch();
        let frame = EnuFrame::new(Geodetic::from_degrees(36.0827, 140.0763, 30.0));
        let receiver = frame.enu_to_ecef(Vec3::ZERO);
        let constellation = nav.constellation_at(t, &[GnssSystem::Qzss]);
        let best = constellation
            .satellites()
            .iter()
            .map(|s| {
                let d =
                    frame.ecef_vector_to_enu((s.orbit.position_ecef(0.0) - receiver).normalize());
                d.z.asin().to_degrees()
            })
            .fold(f64::MIN, f64::max);
        assert!(best > 50.0, "highest QZSS elevation {best}");
    }
}
