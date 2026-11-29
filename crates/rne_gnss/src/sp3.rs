//! Precise orbits and clocks (SP3) as the true satellite motion.
//!
//! The IGS combines its analysis centres' orbit and clock solutions into
//! precise products (for example the rapid `IGS0OPSRAP_<yyyy><ddd>0000_01D_15M_ORB.SP3`,
//! a few centimetres in orbit, available about a day later). Broadcast
//! ephemerides are a prediction uploaded to the satellites and are off the
//! precise ones by around a metre. [`parse_sp3`] reads an SP3-c/d file;
//! [`crate::Constellation::with_precise_truth`] makes the receiver measure
//! against the precise orbits and clocks while it still corrects with the
//! broadcast ones, so the broadcast error a real receiver suffers appears
//! in the simulation as it really was, instead of the statistical
//! `ReceiverConfig::satellite_error_std_m`.
//!
//! Positions are interpolated with a degree-8 Lagrange polynomial over the
//! nine nearest samples (centimetre-level for 15-minute GNSS orbits) and
//! clocks linearly. SP3 positions are the satellites' centres of mass while
//! broadcast ones refer to the antenna phase centre (about a metre apart for
//! GPS); this module does not apply the antenna offset. SP3 epochs are taken
//! as GPS time (`GPS` time system).

use crate::orbit::{GnssSystem, SatelliteId};
use crate::rinex::gnss_time_from_calendar;
use crate::time::GnssTime;
use rne_math::Vec3;
use std::collections::BTreeMap;

/// Errors from [`parse_sp3`].
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum Sp3Error {
    /// Not an SP3-c/d position file.
    #[error("not an SP3 position file: {0}")]
    NotSp3(String),
    /// An epoch or position line could not be read.
    #[error("line {0} is malformed")]
    Line(usize),
}

/// One satellite sample: ECEF position in meters and clock in seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sp3Sample {
    /// Position (centre of mass), ECEF meters.
    pub position_ecef_m: Vec3,
    /// Clock offset in seconds, if given.
    pub clock_s: Option<f64>,
}

/// Precise orbits and clocks.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PreciseOrbits {
    /// Sample epochs in GPS time, ascending.
    pub epochs: Vec<GnssTime>,
    /// Per satellite, one optional sample per epoch.
    pub satellites: BTreeMap<SatelliteId, Vec<Option<Sp3Sample>>>,
}

impl PreciseOrbits {
    fn window(&self, time: GnssTime, points: usize) -> Option<std::ops::Range<usize>> {
        let n = self.epochs.len();
        if n < points {
            return None;
        }
        let after = self
            .epochs
            .iter()
            .position(|e| e.seconds_since(time) > 0.0)
            .unwrap_or(n);
        if after == 0 || (after == n && time.seconds_since(self.epochs[n - 1]) > 0.0) {
            return None;
        }
        let start = after.saturating_sub(points / 2).min(n - points);
        Some(start..start + points)
    }

    /// Interpolated ECEF position of `id` at `time`; `None` outside the
    /// samples or where one of the nine samples is missing.
    pub fn position_ecef(&self, id: SatelliteId, time: GnssTime) -> Option<Vec3> {
        let samples = self.satellites.get(&id)?;
        let range = self.window(time, 9)?;
        let mut sum = Vec3::ZERO;
        for i in range.clone() {
            let p = samples[i]?.position_ecef_m;
            let mut weight = 1.0;
            for j in range.clone() {
                if j != i {
                    let tj = time.seconds_since(self.epochs[j]);
                    let tij = self.epochs[i].seconds_since(self.epochs[j]);
                    weight *= tj / tij;
                }
            }
            sum += p * weight;
        }
        Some(sum)
    }

    /// Linearly interpolated clock offset of `id` at `time`, seconds.
    pub fn clock_s(&self, id: SatelliteId, time: GnssTime) -> Option<f64> {
        let samples = self.satellites.get(&id)?;
        let range = self.window(time, 2)?;
        let (i, j) = (range.start, range.start + 1);
        let (ci, cj) = (samples[i]?.clock_s?, samples[j]?.clock_s?);
        let f = time.seconds_since(self.epochs[i]) / self.epochs[j].seconds_since(self.epochs[i]);
        Some(ci + (cj - ci) * f)
    }
}

/// Parses an SP3-c or SP3-d position file (velocity records are skipped).
/// GPS, Galileo, QZSS and BeiDou satellites are kept; bad values
/// (`0.000000` positions, `999999.999999` clocks) are dropped.
pub fn parse_sp3(text: &str) -> Result<PreciseOrbits, Sp3Error> {
    let lines: Vec<&str> = text.lines().collect();
    let first = lines.first().copied().unwrap_or_default();
    if !(first.starts_with("#c") || first.starts_with("#d")) {
        return Err(Sp3Error::NotSp3(first.trim_end().to_string()));
    }
    let mut orbits = PreciseOrbits::default();
    for (index, line) in lines.iter().enumerate() {
        if let Some(rest) = line.strip_prefix('*') {
            let v: Vec<f64> = rest
                .split_whitespace()
                .filter_map(|t| t.parse().ok())
                .collect();
            if v.len() < 6 {
                return Err(Sp3Error::Line(index + 1));
            }
            orbits.epochs.push(gnss_time_from_calendar(
                GnssSystem::Gps,
                v[0] as i32,
                v[1] as u32,
                v[2] as u32,
                v[3] as u32,
                v[4] as u32,
                v[5],
            ));
            for samples in orbits.satellites.values_mut() {
                samples.push(None);
            }
            continue;
        }
        let Some(rest) = line.strip_prefix('P') else {
            continue;
        };
        let system = match rest.as_bytes().first() {
            Some(b'G') => GnssSystem::Gps,
            Some(b'E') => GnssSystem::Galileo,
            Some(b'J') => GnssSystem::Qzss,
            Some(b'C') => GnssSystem::BeiDou,
            _ => continue,
        };
        let prn: u8 = rest
            .get(1..3)
            .and_then(|t| t.trim().parse().ok())
            .ok_or(Sp3Error::Line(index + 1))?;
        let number =
            |r: std::ops::Range<usize>| line.get(r).and_then(|t| t.trim().parse::<f64>().ok());
        let (Some(x), Some(y), Some(z)) = (number(4..18), number(18..32), number(32..46)) else {
            return Err(Sp3Error::Line(index + 1));
        };
        if orbits.epochs.is_empty() {
            return Err(Sp3Error::Line(index + 1));
        }
        let n = orbits.epochs.len();
        let id = SatelliteId { system, prn };
        let samples = orbits.satellites.entry(id).or_insert_with(|| vec![None; n]);
        if x == 0.0 && y == 0.0 && z == 0.0 {
            continue;
        }
        let clock_s = number(46..60)
            .filter(|c| c.abs() < 999_999.0)
            .map(|c| c * 1e-6);
        samples[n - 1] = Some(Sp3Sample {
            position_ecef_m: Vec3::new(x, y, z) * 1e3,
            clock_s,
        });
    }
    Ok(orbits)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rinex::parse_rinex3_navigation;

    const SP3: &str = include_str!("../../../assets/gnss/igs_rapid_orb_20261126_0045_0515.sp3");
    const NAV: &str = include_str!("../../../assets/gnss/brdc_20261126_0204.rnx");

    #[test]
    fn interpolation_reproduces_held_out_samples() {
        let orbits = parse_sp3(SP3).unwrap();
        assert_eq!(orbits.epochs.len(), 19);
        assert!(orbits.satellites.len() >= 30);
        // Drop every other sample and predict the dropped ones.
        let thinned = PreciseOrbits {
            epochs: orbits.epochs.iter().step_by(2).copied().collect(),
            satellites: orbits
                .satellites
                .iter()
                .map(|(id, s)| (*id, s.iter().step_by(2).copied().collect()))
                .collect(),
        };
        let id = SatelliteId {
            system: GnssSystem::Gps,
            prn: 1,
        };
        for k in [7, 9, 11] {
            let truth = orbits.satellites[&id][k].unwrap().position_ecef_m;
            let p = thinned.position_ecef(id, orbits.epochs[k]).unwrap();
            // 30-minute spacing: under a metre; the error falls as h⁹, to
            // millimetres at the files' own 15 minutes.
            assert!((p - truth).length() < 1.0, "{}", (p - truth).length());
        }
    }

    #[test]
    fn broadcast_ephemerides_are_about_a_metre_off_the_precise_orbits() {
        let orbits = parse_sp3(SP3).unwrap();
        let nav = parse_rinex3_navigation(NAV).unwrap();
        let t = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 26, 3, 0, 0.0);
        let mut errors = Vec::new();
        for id in orbits.satellites.keys() {
            let (Some(p), Some(record)) =
                (orbits.position_ecef(*id, t), nav.nearest(*id, t, 7_200.0))
            else {
                continue;
            };
            errors.push((record.position_ecef(t) - p).length());
            let clock = orbits.clock_s(*id, t).unwrap();
            // Broadcast and precise clocks agree to tens of nanoseconds.
            assert!((record.clock_bias_s(t) - clock).abs() < 1e-7, "{id}");
        }
        errors.sort_by(f64::total_cmp);
        let median = errors[errors.len() / 2];
        // Centre of mass vs antenna phase centre plus prediction error.
        assert!((0.2..3.0).contains(&median), "{median}");
        assert!(matches!(parse_sp3("x"), Err(Sp3Error::NotSp3(_))));
    }

    #[test]
    fn a_constellation_can_take_the_precise_truth() {
        let orbits = std::sync::Arc::new(parse_sp3(SP3).unwrap());
        let nav = parse_rinex3_navigation(NAV).unwrap();
        let epoch = gnss_time_from_calendar(GnssSystem::Gps, 2026, 11, 26, 2, 0, 0.0);
        let broadcast = nav.constellation_at(epoch, &[GnssSystem::Gps]);
        let precise = broadcast.clone().with_precise_truth(orbits.clone());
        for (i, s) in precise.satellites().iter().enumerate() {
            let p = precise.position_ecef(i, epoch, 1_800.0);
            let expected = orbits
                .position_ecef(s.id, epoch.add_seconds(1_800.0))
                .unwrap();
            assert!((p - expected).length() < 1e-6);
            assert_eq!(
                precise.satellite_clock_s(i, epoch, 1_800.0),
                orbits.clock_s(s.id, epoch.add_seconds(1_800.0)).unwrap()
            );
        }
        // What a receiver is told stays the broadcast message.
        assert_eq!(
            precise.broadcast_ephemerides(epoch, 0.0),
            broadcast.broadcast_ephemerides(epoch, 0.0)
        );
    }
}
