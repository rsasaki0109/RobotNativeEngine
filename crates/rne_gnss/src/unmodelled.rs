//! Signals that reach the antenna by paths the city model does not have.
//!
//! A ray tracer finds the reflections and diffractions its model's surfaces
//! make. A real street has more: surfaces beyond the traced reach, details a
//! LOD2 model leaves out (signs, balconies, glass setbacks), diffuse
//! scattering, and buildings whose modelled outline is larger than the real
//! one. A receiver driven through Nishi-Shinjuku (the UrbanNav Tokyo
//! dataset, measured against the PLATEAU model of the same streets) still
//! tracked about a quarter of the satellites the model called blocked, most
//! of them weak and tens of metres late. [`UnmodelledPathConfig`] adds such a
//! path to a satellite the trace found no path for, with the probability,
//! strength and delay measured there.
//!
//! Whether a satellite has one, and its delay and loss, are drawn per
//! satellite and per cell of the antenna's horizontal position: they hold
//! while the antenna stays in a cell (a stopped robot keeps its sky) and
//! change from one cell to the next.

use crate::orbit::SatelliteId;
use crate::raytrace::{PathKind, PropagationPath};
use rne_core::DeterministicRng;
use rne_math::Vec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

/// Paths the ray tracer does not find, added to satellites it found none for.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct UnmodelledPathConfig {
    /// Probability that a blocked satellite has a path, by elevation:
    /// `(elevation_deg, probability)` points, interpolated linearly and held
    /// beyond the ends. All zero turns the model off.
    pub presence_by_elevation: [(f64, f64); 4],
    /// Share of the paths that arrive almost on time (a building smaller than
    /// its model), the rest being late.
    pub near_share: f64,
    /// The near paths' delay is uniform in `0..near_max_delay_m`, meters.
    pub near_max_delay_m: f64,
    /// The near paths' loss against a direct signal: mean and standard
    /// deviation, dB.
    pub near_loss_db: (f64, f64),
    /// The late paths' delay is log-normal: its median, meters.
    pub late_delay_median_m: f64,
    /// ... and the standard deviation of its logarithm.
    pub late_delay_log_sigma: f64,
    /// Late delays are clamped to this, meters.
    pub late_delay_max_m: f64,
    /// The late paths' loss against a direct signal: mean and standard
    /// deviation, dB.
    pub late_loss_db: (f64, f64),
    /// Side of the cells of the antenna's horizontal position over which a
    /// draw holds, meters.
    pub cell_m: f64,
    /// Seed of the draws (with the satellite and the cell).
    pub seed: u64,
}

impl Default for UnmodelledPathConfig {
    /// Off.
    fn default() -> Self {
        Self {
            presence_by_elevation: [(0.0, 0.0); 4],
            ..Self::urbannav_shinjuku()
        }
    }
}

impl UnmodelledPathConfig {
    /// As measured along the UrbanNav Tokyo Shinjuku drive (a u-blox F9P,
    /// 19 December 2018) against the PLATEAU LOD2 model with diffraction
    /// and two bounces traced to 90 m: of the satellites the model called
    /// blocked, 9 % were tracked at 5-15° elevation, 19 % at 15-30° and
    /// about 52 % above 30°; a fifth of those within 3 m of on time (median
    /// 31 dB-Hz), the rest a median 34 m late (log-normal, σ 1.09; median
    /// 26 dB-Hz, about 18 dB below a direct signal). The receiver tracked
    /// down to about 15 dB-Hz; a simulated receiver with a higher tracking
    /// threshold keeps fewer of them. The cell size (10 m) is a choice, not
    /// a measurement.
    pub fn urbannav_shinjuku() -> Self {
        Self {
            presence_by_elevation: [(10.0, 0.09), (22.5, 0.19), (37.5, 0.52), (60.0, 0.53)],
            near_share: 0.2,
            near_max_delay_m: 3.0,
            near_loss_db: (13.0, 5.0),
            late_delay_median_m: 34.4,
            late_delay_log_sigma: 1.09,
            late_delay_max_m: 300.0,
            late_loss_db: (18.0, 6.0),
            cell_m: 10.0,
            seed: 0x0B5E_55ED,
        }
    }

    /// Whether the model adds any path.
    pub fn is_enabled(&self) -> bool {
        self.presence_by_elevation.iter().any(|(_, p)| *p > 0.0)
    }

    /// Whether the configuration is usable.
    pub fn is_valid(&self) -> bool {
        valid_points(&self.presence_by_elevation)
            && (0.0..=1.0).contains(&self.near_share)
            && self.near_max_delay_m >= 0.0
            && self.late_delay_median_m > 0.0
            && self.late_delay_log_sigma >= 0.0
            && self.late_delay_max_m >= 0.0
            && self.near_loss_db.0.is_finite()
            && self.near_loss_db.1 >= 0.0
            && self.late_loss_db.0.is_finite()
            && self.late_loss_db.1 >= 0.0
            && self.cell_m > 0.0
    }

    /// The probability of a path at this elevation.
    pub fn presence(&self, elevation_rad: f64) -> f64 {
        interpolate(&self.presence_by_elevation, elevation_rad)
    }

    /// The path a satellite the trace found none for reaches `antenna_m`
    /// by, if any: a [`PathKind::Scattered`] path arriving from the
    /// satellite's direction `direction` (unit, ENU).
    pub fn path(
        &self,
        id: SatelliteId,
        antenna_m: Vec3,
        direction: Vec3,
        elevation_rad: f64,
    ) -> Option<PropagationPath> {
        if !self.is_enabled() {
            return None;
        }
        let mut rng = cell_rng(self.seed, self.cell_m, id, antenna_m);
        if rng.uniform_f64(0.0, 1.0) >= self.presence(elevation_rad) {
            return None;
        }
        let near = rng.uniform_f64(0.0, 1.0) < self.near_share;
        let uniform = rng.uniform_f64(0.0, 1.0);
        let normal = gaussian(&mut rng);
        let loss_normal = gaussian(&mut rng);
        let (delay_m, (loss_mean, loss_std)) = if near {
            (uniform * self.near_max_delay_m, self.near_loss_db)
        } else {
            (
                (self.late_delay_median_m * (self.late_delay_log_sigma * normal).exp())
                    .min(self.late_delay_max_m),
                self.late_loss_db,
            )
        };
        Some(PropagationPath {
            kind: PathKind::Scattered,
            excess_delay_m: delay_m,
            arrival_direction: direction,
            reflection_loss_db: (loss_mean + loss_std * loss_normal).max(0.0),
            foliage_loss_db: 0.0,
            unmodelled_loss_db: 0.0,
            points_m: Vec::new(),
            sources: Vec::new(),
        })
    }
}

/// `(elevation_deg, value)` points interpolated linearly at an elevation,
/// held beyond the ends.
fn interpolate(points: &[(f64, f64)], elevation_rad: f64) -> f64 {
    let e = elevation_rad.to_degrees();
    if e <= points[0].0 {
        return points[0].1;
    }
    for w in points.windows(2) {
        if e <= w[1].0 {
            let f = (e - w[0].0) / (w[1].0 - w[0].0).max(1.0e-9);
            return w[0].1 + f * (w[1].1 - w[0].1);
        }
    }
    points[points.len() - 1].1
}

fn valid_points(points: &[(f64, f64)]) -> bool {
    points
        .iter()
        .all(|(e, p)| e.is_finite() && (0.0..=1.0).contains(p))
        && points.windows(2).all(|w| w[0].0 <= w[1].0)
}

/// The generator of one satellite's draws in one cell of the antenna's
/// horizontal position.
fn cell_rng(seed: u64, cell_m: f64, id: SatelliteId, antenna_m: Vec3) -> DeterministicRng {
    let cell = (
        (antenna_m.x / cell_m).floor() as i64,
        (antenna_m.y / cell_m).floor() as i64,
    );
    let key = (((id.system as u64) << 8) | u64::from(id.prn)).wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ (cell.0 as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F)
        ^ (cell.1 as u64).wrapping_mul(0x1656_67B1_9E37_79F9);
    DeterministicRng::new(seed ^ key)
}

/// Attenuation by what the scene does not model, on the paths the trace
/// did find.
///
/// The same Shinjuku drive (see [`UnmodelledPathConfig`]) lost about 7 %
/// of the satellites the model had in line of sight (a quarter to two
/// fifths of those between 15° and 30°, where elevated roads, footbridges,
/// vehicles and street trees stand) and received a third of the rest some
/// 10 dB weaker than the model; and it tracked only three in five of the
/// satellites the model reached by a reflection or diffraction, where the
/// model, with the receiver's antenna, tracked nine in ten: a LOD2 facade
/// is a flat mirror, a real one has windows, recesses and signs. For each
/// satellite and cell this draws whether the signal is lost (a large loss
/// on every path), and otherwise its extra attenuation.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct UnmodelledLossConfig {
    /// Probability that a satellite in line of sight is lost to an
    /// obstruction, by elevation: `(elevation_deg, probability)` points.
    pub direct_lost_by_elevation: [(f64, f64); 5],
    /// Probability that a satellite in line of sight that is not lost is
    /// attenuated.
    pub direct_attenuated: f64,
    /// That attenuation: mean and standard deviation, dB (clamped at zero).
    pub direct_attenuation_db: (f64, f64),
    /// Probability that a satellite out of line of sight whose traced paths
    /// would reach the antenna is lost (its paths do not exist), by
    /// elevation.
    pub indirect_lost_by_elevation: [(f64, f64); 5],
    /// Extra loss of the traced indirect paths otherwise: mean and standard
    /// deviation, dB (clamped at zero).
    pub indirect_loss_db: (f64, f64),
    /// Loss on every path of a lost satellite, dB.
    pub lost_loss_db: f64,
    /// Side of the cells of the antenna's horizontal position over which a
    /// draw holds, meters.
    pub cell_m: f64,
    /// Seed of the draws (with the satellite and the cell).
    pub seed: u64,
}

impl Default for UnmodelledLossConfig {
    /// Off.
    fn default() -> Self {
        Self {
            direct_lost_by_elevation: [(0.0, 0.0); 5],
            direct_attenuated: 0.0,
            indirect_lost_by_elevation: [(0.0, 0.0); 5],
            indirect_loss_db: (0.0, 0.0),
            ..Self::urbannav_shinjuku()
        }
    }
}

impl UnmodelledLossConfig {
    /// As measured along the UrbanNav Tokyo Shinjuku drive against the
    /// PLATEAU LOD2 model (traced as [`UnmodelledPathConfig`] says) with the
    /// receiver's antenna pattern: fitted so that the simulated C/N0 above
    /// 15-46 dB-Hz matches the measured one, satellite-epoch by
    /// satellite-epoch, in each elevation band. In line of sight: lost
    /// 26 % at 10-20°, 40 % at 20-30°, 4-8 % at 30-60° and 2 % above; a
    /// third of the rest 10 ± 6 dB weaker. Reflected or diffracted: lost
    /// half the time at 10-20°, a sixth to a quarter at 20-60° and 4 %
    /// above; the rest 1 ± 3 dB weaker. Points are the bands' centres.
    pub fn urbannav_shinjuku() -> Self {
        Self {
            direct_lost_by_elevation: [
                (15.0, 0.26),
                (25.0, 0.40),
                (37.5, 0.04),
                (52.5, 0.08),
                (75.0, 0.02),
            ],
            direct_attenuated: 0.3,
            direct_attenuation_db: (10.0, 6.0),
            indirect_lost_by_elevation: [
                (15.0, 0.50),
                (25.0, 0.16),
                (37.5, 0.22),
                (52.5, 0.26),
                (75.0, 0.04),
            ],
            indirect_loss_db: (1.0, 3.0),
            lost_loss_db: 40.0,
            cell_m: 10.0,
            seed: 0x0B57_1055,
        }
    }

    /// Whether the model attenuates anything.
    pub fn is_enabled(&self) -> bool {
        self.direct_lost_by_elevation.iter().any(|(_, p)| *p > 0.0)
            || self.direct_attenuated > 0.0
            || self
                .indirect_lost_by_elevation
                .iter()
                .any(|(_, p)| *p > 0.0)
            || self.indirect_loss_db != (0.0, 0.0)
    }

    /// Whether the configuration is usable.
    pub fn is_valid(&self) -> bool {
        valid_points(&self.direct_lost_by_elevation)
            && valid_points(&self.indirect_lost_by_elevation)
            && (0.0..=1.0).contains(&self.direct_attenuated)
            && self.direct_attenuation_db.0.is_finite()
            && self.direct_attenuation_db.1 >= 0.0
            && self.indirect_loss_db.0.is_finite()
            && self.indirect_loss_db.1 >= 0.0
            && self.lost_loss_db >= 0.0
            && self.cell_m > 0.0
    }

    /// The unmodelled attenuation of satellite `id` at `antenna_m`, dB, for
    /// a satellite in line of sight or not: added to every traced path.
    pub fn loss_db(
        &self,
        id: SatelliteId,
        antenna_m: Vec3,
        elevation_rad: f64,
        line_of_sight: bool,
    ) -> f64 {
        if !self.is_enabled() {
            return 0.0;
        }
        let mut rng = cell_rng(self.seed, self.cell_m, id, antenna_m);
        let lost = rng.uniform_f64(0.0, 1.0);
        let attenuated = rng.uniform_f64(0.0, 1.0);
        let normal = gaussian(&mut rng);
        if line_of_sight {
            if lost < interpolate(&self.direct_lost_by_elevation, elevation_rad) {
                return self.lost_loss_db;
            }
            if attenuated < self.direct_attenuated {
                let (mean, std) = self.direct_attenuation_db;
                return (mean + std * normal).max(0.0);
            }
            0.0
        } else {
            if lost < interpolate(&self.indirect_lost_by_elevation, elevation_rad) {
                return self.lost_loss_db;
            }
            let (mean, std) = self.indirect_loss_db;
            (mean + std * normal).max(0.0)
        }
    }
}

fn gaussian(rng: &mut DeterministicRng) -> f64 {
    let u1 = rng.uniform_f64(1.0e-12, 1.0);
    let u2 = rng.uniform_f64(0.0, 1.0);
    (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::orbit::GnssSystem;

    fn sat(prn: u8) -> SatelliteId {
        SatelliteId {
            system: GnssSystem::Gps,
            prn,
        }
    }

    #[test]
    fn off_by_default() {
        let config = UnmodelledPathConfig::default();
        assert!(config.is_valid());
        assert!(!config.is_enabled());
        assert!(config
            .path(sat(1), Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 1.0)
            .is_none());
    }

    #[test]
    fn losses_follow_the_measured_shares() {
        assert!(!UnmodelledLossConfig::default().is_enabled());
        assert_eq!(
            UnmodelledLossConfig::default().loss_db(sat(1), Vec3::ZERO, 0.5, true),
            0.0
        );
        let config = UnmodelledLossConfig::urbannav_shinjuku();
        assert!(config.is_valid() && config.is_enabled());
        let n = 4000;
        let share = |el_deg: f64, los: bool| {
            (0..n)
                .filter(|i| {
                    let at = Vec3::new(f64::from(*i) * 10.0, 0.0, 0.0);
                    config.loss_db(sat(9), at, el_deg.to_radians(), los) >= config.lost_loss_db
                })
                .count() as f64
                / f64::from(n)
        };
        assert!((share(25.0, true) - 0.40).abs() < 0.03);
        assert!((share(80.0, true) - 0.02).abs() < 0.015);
        assert!((share(15.0, false) - 0.50).abs() < 0.03);
        // A stopped antenna keeps its draw.
        let a = config.loss_db(sat(4), Vec3::new(1.0, 1.0, 0.0), 0.5, true);
        let b = config.loss_db(sat(4), Vec3::new(8.0, 2.0, 0.0), 0.5, true);
        assert_eq!(a, b);
    }

    #[test]
    fn matches_the_measured_shares_and_holds_within_a_cell() {
        let config = UnmodelledPathConfig::urbannav_shinjuku();
        assert!(config.is_valid());
        let up = Vec3::new(0.0, 0.0, 1.0);
        let (mut low, mut high, mut late) = (0, 0, Vec::new());
        let n = 4000;
        for i in 0..n {
            let at = Vec3::new(f64::from(i) * 10.0, 0.0, 0.0);
            low += usize::from(config.path(sat(3), at, up, 12_f64.to_radians()).is_some());
            if let Some(p) = config.path(sat(5), at, up, 50_f64.to_radians()) {
                high += 1;
                if p.excess_delay_m > config.near_max_delay_m {
                    late.push(p.excess_delay_m);
                }
            }
        }
        let share = |k: usize| k as f64 / f64::from(n);
        assert!((share(low) - 0.1).abs() < 0.03, "{}", share(low));
        assert!((share(high) - 0.53).abs() < 0.04, "{}", share(high));
        late.sort_by(f64::total_cmp);
        let median = late[late.len() / 2];
        assert!((median - 34.4).abs() < 6.0, "{median}");
        // Within a cell the draw holds; a stopped antenna keeps it.
        let a = config.path(sat(7), Vec3::new(1.0, 1.0, 0.0), up, 0.8);
        let b = config.path(sat(7), Vec3::new(9.0, 9.0, 0.0), up, 0.8);
        assert_eq!(a, b);
    }
}
