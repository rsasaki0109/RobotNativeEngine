//! Real receiver observations from RINEX 3 observation files.
//!
//! IGS and national networks (GEONET, through GSI) publish what real
//! reference receivers measured, epoch by epoch: pseudoranges, carrier
//! phases, Doppler and C/N0 (for example `TSKB00JPN_R_..._30S_MO.crx.gz`
//! at the IGS data centres; Hatanaka-compressed files are expanded with
//! `crx2rnx` or Python's `hatanaka` package first). [`parse_rinex3_observation`]
//! reads GPS, Galileo, QZSS and BeiDou observations so they can be set
//! against the simulation: the same sky (`rinex::RinexNavigation`) at the
//! same place shows how well the receiver model reproduces a real one.

use crate::orbit::{GnssSystem, SatelliteId};
use crate::rinex::gnss_time_from_calendar;
use crate::time::GnssTime;
use rne_math::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Errors from [`parse_rinex3_observation`].
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum RinexObsError {
    /// Not a RINEX 3 observation file.
    #[error("not a RINEX 3 observation file: {0}")]
    NotObservation(String),
    /// The header has no `END OF HEADER` line.
    #[error("missing END OF HEADER")]
    MissingHeaderEnd,
    /// An epoch line could not be read.
    #[error("line {0}: bad epoch line")]
    BadEpoch(usize),
}

/// One satellite at one epoch: values in the order of the system's
/// observation types (`None` when blank).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SatelliteRecord {
    /// Satellite.
    pub id: SatelliteId,
    /// Observation values.
    pub values: Vec<Option<f64>>,
    /// Loss-of-lock indicators, in the same order (0 when blank; bit 0
    /// set: lost lock since the previous epoch, a cycle slip is possible).
    #[serde(default)]
    pub lli: Vec<u8>,
}

/// One observation epoch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ObservationEpoch {
    /// Receiver time tag in GPS time.
    pub time: GnssTime,
    /// Epoch flag (0 = OK).
    pub flag: u8,
    /// Satellites of supported systems, in file order.
    pub satellites: Vec<SatelliteRecord>,
}

/// The contents of a RINEX 3 observation file.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RinexObservations {
    /// RINEX version.
    pub version: f64,
    /// Marker (station) name.
    pub marker: String,
    /// Approximate antenna position (ECEF meters) from the header.
    pub approx_position_ecef_m: Vec3,
    /// Antenna height above the marker (`ANTENNA: DELTA H/E/N`), meters.
    pub antenna_height_m: f64,
    /// Receiver type.
    pub receiver: String,
    /// Antenna type.
    pub antenna: String,
    /// Observation codes per system (`C1C`, `S1C`, ...).
    pub types: BTreeMap<GnssSystem, Vec<String>>,
    /// Epochs in file order.
    pub epochs: Vec<ObservationEpoch>,
}

impl RinexObservations {
    /// The value of observation `code` for `record`, if present.
    pub fn value(&self, record: &SatelliteRecord, code: &str) -> Option<f64> {
        let index = self.index(record, code)?;
        record.values.get(index).copied().flatten()
    }

    /// The loss-of-lock indicator of an observation (0 when blank or
    /// absent).
    pub fn lli(&self, record: &SatelliteRecord, code: &str) -> u8 {
        self.index(record, code)
            .and_then(|i| record.lli.get(i).copied())
            .unwrap_or(0)
    }

    fn index(&self, record: &SatelliteRecord, code: &str) -> Option<usize> {
        self.types
            .get(&record.id.system)?
            .iter()
            .position(|c| c == code)
    }
}

fn system_of(c: u8) -> Option<GnssSystem> {
    match c {
        b'G' => Some(GnssSystem::Gps),
        b'E' => Some(GnssSystem::Galileo),
        b'J' => Some(GnssSystem::Qzss),
        b'C' => Some(GnssSystem::BeiDou),
        _ => None,
    }
}

/// Parses a RINEX 3 observation file (uncompressed, not Hatanaka). GPS,
/// Galileo, QZSS and BeiDou records are kept; GLONASS, SBAS and NavIC are
/// skipped. Epoch times are taken as GPS time (the usual `GPS` time system).
pub fn parse_rinex3_observation(text: &str) -> Result<RinexObservations, RinexObsError> {
    let lines: Vec<&str> = text.lines().collect();
    let first = lines.first().copied().unwrap_or_default();
    let version: f64 = first
        .get(0..9)
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(0.0);
    if !(3.0..4.0).contains(&version) || first.get(20..21) != Some("O") {
        return Err(RinexObsError::NotObservation(first.trim_end().to_string()));
    }
    let mut obs = RinexObservations {
        version,
        ..RinexObservations::default()
    };
    let mut body = None;
    let mut current: Option<(u8, usize)> = None; // system byte, remaining count
    let mut raw_types: BTreeMap<u8, Vec<String>> = BTreeMap::new();
    for (index, line) in lines.iter().enumerate() {
        let label = line.get(60..).unwrap_or("").trim();
        let data = line.get(..60.min(line.len())).unwrap_or("");
        match label {
            "END OF HEADER" => {
                body = Some(index + 1);
                break;
            }
            "MARKER NAME" => obs.marker = data.trim().to_string(),
            "REC # / TYPE / VERS" => {
                obs.receiver = data.get(20..40).unwrap_or("").trim().to_string()
            }
            "ANT # / TYPE" => obs.antenna = data.get(20..40).unwrap_or("").trim().to_string(),
            "APPROX POSITION XYZ" => {
                let v: Vec<f64> = data
                    .split_whitespace()
                    .filter_map(|t| t.parse().ok())
                    .collect();
                if v.len() == 3 {
                    obs.approx_position_ecef_m = Vec3::new(v[0], v[1], v[2]);
                }
            }
            "ANTENNA: DELTA H/E/N" => {
                obs.antenna_height_m = data
                    .split_whitespace()
                    .next()
                    .and_then(|t| t.parse().ok())
                    .unwrap_or(0.0);
            }
            "SYS / # / OBS TYPES" => {
                let (system, codes) = if data.as_bytes().first().is_some_and(|b| *b != b' ') {
                    let system = data.as_bytes()[0];
                    let count: usize = data
                        .get(3..6)
                        .and_then(|t| t.trim().parse().ok())
                        .unwrap_or(0);
                    current = Some((system, count));
                    (system, data.get(7..).unwrap_or(""))
                } else {
                    match current {
                        Some((system, _)) => (system, data.get(7..).unwrap_or("")),
                        None => continue,
                    }
                };
                let entry = raw_types.entry(system).or_default();
                entry.extend(codes.split_whitespace().map(str::to_string));
            }
            _ => {}
        }
    }
    let body = body.ok_or(RinexObsError::MissingHeaderEnd)?;
    for (system, codes) in raw_types {
        if let Some(s) = system_of(system) {
            obs.types.insert(s, codes);
        }
    }

    let mut index = body;
    while index < lines.len() {
        let line = lines[index];
        if !line.starts_with('>') {
            index += 1;
            continue;
        }
        let int =
            |r: std::ops::Range<usize>| line.get(r).and_then(|t| t.trim().parse::<u32>().ok());
        let (Some(year), Some(month), Some(day), Some(hour), Some(minute)) =
            (int(2..6), int(7..9), int(10..12), int(13..15), int(16..18))
        else {
            return Err(RinexObsError::BadEpoch(index + 1));
        };
        let second: f64 = line
            .get(18..29)
            .and_then(|t| t.trim().parse().ok())
            .ok_or(RinexObsError::BadEpoch(index + 1))?;
        let flag = int(31..32).unwrap_or(0) as u8;
        let count = int(32..35).ok_or(RinexObsError::BadEpoch(index + 1))? as usize;
        let time = gnss_time_from_calendar(
            GnssSystem::Gps,
            year as i32,
            month,
            day,
            hour,
            minute,
            second,
        );
        let mut satellites = Vec::new();
        for record in lines.iter().skip(index + 1).take(count) {
            let Some(system) = record.as_bytes().first().copied().and_then(system_of) else {
                continue;
            };
            let Some(prn) = record.get(1..3).and_then(|t| t.trim().parse().ok()) else {
                continue;
            };
            let n = obs.types.get(&system).map_or(0, Vec::len);
            let values = (0..n)
                .map(|k| {
                    let start = 3 + 16 * k;
                    record
                        .get(start..(start + 14).min(record.len()))
                        .and_then(|t| t.trim().parse().ok())
                })
                .collect();
            let lli = (0..n)
                .map(|k| {
                    let at = 3 + 16 * k + 14;
                    record
                        .get(at..at + 1)
                        .and_then(|t| t.trim().parse().ok())
                        .unwrap_or(0)
                })
                .collect();
            satellites.push(SatelliteRecord {
                id: SatelliteId { system, prn },
                values,
                lli,
            });
        }
        obs.epochs.push(ObservationEpoch {
            time,
            flag,
            satellites,
        });
        index += 1 + count;
    }
    Ok(obs)
}

#[cfg(test)]
mod tests {
    use super::*;

    const TSKB: &str = include_str!("../../../assets/gnss/tskb_20261126_0204_5min.rnx");

    #[test]
    fn reads_the_tsukuba_igs_station() {
        let obs = parse_rinex3_observation(TSKB).unwrap();
        assert_eq!(obs.marker, "TSKB00JPN");
        // Antenna type and radome, as in the IGS antenna tables.
        assert_eq!(obs.antenna, "AOAD/M_T        DOME");
        assert!((obs.approx_position_ecef_m.x + 3_957_199.24).abs() < 1e-6);
        assert_eq!(obs.epochs.len(), 25);
        let first = &obs.epochs[0];
        assert_eq!(first.time.week, 2446);
        assert!((first.time.tow_s - (4.0 * 86_400.0 + 2.0 * 3_600.0)).abs() < 1e-9);
        // GLONASS is skipped; GPS, Galileo and QZSS remain.
        assert!(first
            .satellites
            .iter()
            .all(|s| s.id.system != GnssSystem::BeiDou));
        let gps: Vec<_> = first
            .satellites
            .iter()
            .filter(|s| s.id.system == GnssSystem::Gps)
            .collect();
        assert!(gps.len() >= 8, "{}", gps.len());
        for s in gps {
            let range = obs.value(s, "C1C").unwrap();
            let cn0 = obs.value(s, "S1C").unwrap();
            assert!((1.9e7..2.7e7).contains(&range), "{range}");
            assert!((20.0..60.0).contains(&cn0), "{cn0}");
        }
    }

    #[test]
    fn reads_loss_of_lock_indicators() {
        let header = |content: &str, label: &str| format!("{content:<60}{label}\n");
        let text = [
            header(
                "     3.04           OBSERVATION DATA    M",
                "RINEX VERSION / TYPE",
            ),
            header("G    2 C1C L1C", "SYS / # / OBS TYPES"),
            header("", "END OF HEADER"),
            "> 2018 12 19  6  7 55.0020000  0  1\n".to_string(),
            "G05  20000000.000   105000000.12315\n".to_string(),
        ]
        .concat();
        let obs = parse_rinex3_observation(&text).unwrap();
        let record = &obs.epochs[0].satellites[0];
        assert_eq!(obs.value(record, "C1C"), Some(20_000_000.0));
        assert_eq!(obs.lli(record, "C1C"), 0);
        assert_eq!(obs.lli(record, "L1C"), 1);
        assert_eq!(obs.lli(record, "L2C"), 0);
    }

    #[test]
    fn rejects_other_files() {
        assert!(matches!(
            parse_rinex3_observation("     3.04           N: GNSS NAV DATA"),
            Err(RinexObsError::NotObservation(_))
        ));
    }
}
