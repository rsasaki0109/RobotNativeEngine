//! Where, and which way, a prior map is off, learnt from earlier passes.
//!
//! A map that is off as a whole (a city model and a point cloud shifted
//! alike by a few decimetres) puts every match off by the same amount at the
//! same place, so no single scan can tell. The wheels can: they carry the
//! position of the few places where RTK fixes to where the matches are, and
//! what is left between the two is the map's offset. [`MapOffsets::learn`]
//! does that for whole passes at once, as a Gaussian process:
//!
//! - a match shows `position + offset(place)`, an RTK fix `position`;
//! - the offset is the map's shift, alike over [`MapOffsetsConfig::shift_length_m`],
//!   and what the walls a scan hits add to it, alike over the shorter
//!   [`MapOffsetsConfig::wall_length_m`];
//! - a part of a match's error is the pass's own (parked cars, another lane)
//!   and does not come back: alike along one pass over
//!   [`MapOffsetsConfig::pass_length_m`], it is told apart from the map's;
//! - the position is the odometry's plus an error that grows with the
//!   distance, so it is known near the fixes and less so between them.
//!
//! An RTK fix can be metres wrong (its ambiguities fixed wrongly). A match is
//! only as far off as the map, so a fix further than
//! [`MapOffsetsConfig::fix_gate_m`] from the matches around it is left out, and
//! what remains is weighted down the further it stands from the rest
//! (Student's t).

use thiserror::Error;

/// What a [`PassSample`] measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PassMeasurement {
    /// A match against the map, with the variance its walls' errors give it
    /// per axis, m² ([`crate::PointCloudMap::offset_error`]).
    Match {
        /// Variance along x and y, m².
        wall_variance_m2: [f64; 2],
    },
    /// An RTK fixed position.
    Fix,
}

/// One measured position of a pass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PassSample {
    /// Distance driven since the pass began, m.
    pub travelled_m: f64,
    /// Dead reckoned position at that moment, m, in any frame that is turned
    /// like the map: where it has its origin does not matter.
    pub odometry_m: [f64; 2],
    /// The measured position in the map frame, m.
    pub measured_m: [f64; 2],
    /// What measured it.
    pub by: PassMeasurement,
}

/// Settings of [`MapOffsets::learn`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapOffsetsConfig {
    /// Standard deviation of the map's shift per axis, m.
    pub shift_sigma_m: f64,
    /// Length of the shift's Gaussian correlation, m.
    pub shift_length_m: f64,
    /// Length of the Gaussian correlation of the walls' part, m.
    pub wall_length_m: f64,
    /// Standard deviation per axis of the part of a match's error that is the
    /// pass's own and not there the next time, m.
    pub pass_sigma_m: f64,
    /// Length of that part's Gaussian correlation along the way, m.
    pub pass_length_m: f64,
    /// Noise of a match per axis, m.
    pub match_sigma_m: f64,
    /// Noise of an RTK fix per axis, m, before its weight.
    pub fix_sigma_m: f64,
    /// A fix further than this from where the nearest match (carried over by
    /// the odometry) has the robot is wrong, m.
    pub fix_gate_m: f64,
    /// Growth of the odometry's error variance per axis, m² per meter.
    pub odometry_variance_m2_per_m: f64,
    /// Standard deviation of the odometry's scale left after calibration.
    pub odometry_scale_sigma: f64,
    /// The learnt variance is multiplied by this: wrong fixes come in runs
    /// (one wrong set of ambiguities), and count as independent here.
    pub variance_factor: f64,
    /// Standard deviation per axis added to every answer, m.
    pub floor_sigma_m: f64,
}

impl Default for MapOffsetsConfig {
    fn default() -> Self {
        Self {
            shift_sigma_m: 0.27,
            shift_length_m: 30.0,
            wall_length_m: 12.0,
            pass_sigma_m: 0.15,
            pass_length_m: 10.0,
            match_sigma_m: 0.04,
            fix_sigma_m: 0.12,
            fix_gate_m: 1.0,
            odometry_variance_m2_per_m: 0.001,
            odometry_scale_sigma: 0.002,
            variance_factor: 2.0,
            floor_sigma_m: 0.05,
        }
    }
}

/// Why nothing was learnt.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Error)]
pub enum MapOffsetsError {
    /// Without a match nothing shows the map, without a fix nothing shows
    /// where it should be.
    #[error("needs at least one match and one RTK fix that agrees with it")]
    TooFewSamples,
    /// A sample or a setting is not finite, or a noise is not positive.
    #[error("samples or settings are not finite and positive")]
    Degenerate,
}

/// The offset of a map at one place ([`MapOffsets::at`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapOffset {
    /// What a match there reads too much, m: subtract it.
    pub offset_m: [f64; 2],
    /// Variance of what is left after that, per axis, m².
    pub variance_m2: [f64; 2],
}

/// Times the samples are weighted anew.
const ROUNDS: usize = 8;
/// Degrees of freedom of the samples' Student's t.
const FREEDOM: f64 = 4.0;

/// One axis of the solved Gaussian process.
#[derive(Clone, Debug)]
struct Axis {
    /// Standard deviation of each sample's walls' part (0 for a fix), m.
    wall_sigma_m: Vec<f64>,
    /// Cholesky factor of the samples' covariance.
    factor: Vec<Vec<f64>>,
    weights: Vec<f64>,
}

/// A map's offsets, learnt from passes over it.
#[derive(Clone, Debug)]
pub struct MapOffsets {
    config: MapOffsetsConfig,
    /// Place of each match, `None` for a fix.
    places: Vec<Option<[f64; 2]>>,
    axes: [Axis; 2],
}

impl MapOffsets {
    /// Learns from `passes`, each in the order driven. The cost grows with the
    /// cube of the number of samples: one every 2 m is plenty.
    pub fn learn(
        passes: &[Vec<PassSample>],
        config: MapOffsetsConfig,
    ) -> Result<Self, MapOffsetsError> {
        let kept: Vec<Vec<PassSample>> = passes
            .iter()
            .map(|pass| aligned(pass, config.fix_gate_m))
            .collect();
        let samples: Vec<(usize, &PassSample)> = kept
            .iter()
            .enumerate()
            .flat_map(|(pass, samples)| samples.iter().map(move |s| (pass, s)))
            .collect();
        if !samples.iter().any(|(_, s)| s.by == PassMeasurement::Fix) {
            return Err(MapOffsetsError::TooFewSamples);
        }
        let places = samples
            .iter()
            .map(|(_, s)| (s.by != PassMeasurement::Fix).then_some(s.measured_m))
            .collect();
        let mut learnt = Self {
            config,
            places,
            axes: [0, 1].map(|axis| Axis {
                wall_sigma_m: samples
                    .iter()
                    .map(|(_, s)| match s.by {
                        PassMeasurement::Match { wall_variance_m2 } => {
                            wall_variance_m2[axis].max(0.0).sqrt()
                        }
                        PassMeasurement::Fix => 0.0,
                    })
                    .collect(),
                factor: Vec::new(),
                weights: Vec::new(),
            }),
        };
        for axis in 0..2 {
            learnt.solve(axis, &samples, &kept)?;
        }
        Ok(learnt)
    }

    fn solve(
        &mut self,
        axis: usize,
        samples: &[(usize, &PassSample)],
        passes: &[Vec<PassSample>],
    ) -> Result<(), MapOffsetsError> {
        let c = self.config;
        let from_start =
            |pass: usize, s: &PassSample| s.odometry_m[axis] - passes[pass][0].odometry_m[axis];
        let base: Vec<Vec<f64>> = samples
            .iter()
            .enumerate()
            .map(|(i, &(pass, s))| {
                samples[..=i]
                    .iter()
                    .enumerate()
                    .map(|(j, &(other, o))| {
                        let wall = &self.axes[axis].wall_sigma_m;
                        let map = match (self.places[i], self.places[j]) {
                            (Some(a), Some(b)) => {
                                let apart = (s.travelled_m - o.travelled_m) / c.pass_length_m;
                                let own = c.pass_sigma_m.powi(2) * (-0.5 * apart * apart).exp();
                                self.alike(a, b, wall[i] * wall[j])
                                    + if pass == other { own } else { 0.0 }
                            }
                            _ => 0.0,
                        };
                        // The odometry begins at a match, off by the map's
                        // offset there (1 m is ample), and walks from there.
                        let odometry = if pass == other {
                            1.0 + c.odometry_variance_m2_per_m * s.travelled_m.min(o.travelled_m)
                                + c.odometry_scale_sigma.powi(2)
                                    * from_start(pass, s)
                                    * from_start(other, o)
                        } else {
                            0.0
                        };
                        map + odometry
                    })
                    .collect()
            })
            .collect();
        let shown: Vec<f64> = samples
            .iter()
            .map(|(_, s)| s.measured_m[axis] - s.odometry_m[axis])
            .collect();
        let own: Vec<f64> = self
            .places
            .iter()
            .map(|p| p.map_or(c.fix_sigma_m, |_| c.match_sigma_m).powi(2))
            .collect();
        // To begin with, a fix is as far off as the match beside it says.
        let mut noise: Vec<f64> = samples
            .iter()
            .zip(&own)
            .map(|(&(pass, s), &own)| match s.by {
                PassMeasurement::Fix => weighted(own, beside(&passes[pass], s)[axis]),
                PassMeasurement::Match { .. } => own,
            })
            .collect();
        for round in 1..=ROUNDS {
            let factor = cholesky(&base, &noise).ok_or(MapOffsetsError::Degenerate)?;
            let weights = backward(&factor, forward(&factor, &shown));
            if round < ROUNDS {
                for (i, noise) in noise.iter_mut().enumerate() {
                    *noise = weighted(own[i], *noise * weights[i]);
                }
            }
            self.axes[axis].factor = factor;
            self.axes[axis].weights = weights;
        }
        Ok(())
    }

    /// Covariance of the offsets at two places, whose walls' parts have the
    /// product `walls_m2` of standard deviations.
    fn alike(&self, a: [f64; 2], b: [f64; 2], walls_m2: f64) -> f64 {
        let c = &self.config;
        let square = (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2);
        let over = |length: f64| (-0.5 * square / (length * length)).exp();
        c.shift_sigma_m.powi(2) * over(c.shift_length_m) + walls_m2 * over(c.wall_length_m)
    }

    /// The offset of a match at `place_m` whose walls' errors give it
    /// `wall_variance_m2`. Far from every pass it is zero, with the variance the map
    /// has unlearnt.
    pub fn at(&self, place_m: [f64; 2], wall_variance_m2: [f64; 2]) -> MapOffset {
        let c = &self.config;
        let solved = [0, 1].map(|axis| {
            let own = &self.axes[axis];
            let variance = wall_variance_m2[axis].max(0.0);
            let to: Vec<f64> = self
                .places
                .iter()
                .zip(&own.wall_sigma_m)
                .map(|(p, wall)| p.map_or(0.0, |p| self.alike(place_m, p, variance.sqrt() * wall)))
                .collect();
            let offset: f64 = to.iter().zip(&own.weights).map(|(k, w)| k * w).sum();
            let known: f64 = forward(&own.factor, &to).iter().map(|v| v * v).sum();
            let unlearnt = c.shift_sigma_m.powi(2) + variance;
            let left = (c.variance_factor * (unlearnt - known).max(0.0)).min(unlearnt);
            let own = c.pass_sigma_m.powi(2) + c.floor_sigma_m.powi(2);
            (offset, left + own)
        });
        MapOffset {
            offset_m: solved.map(|s| s.0),
            variance_m2: solved.map(|s| s.1),
        }
    }
}

/// How far `fix` is from where the match nearest along the way, carried over by
/// the odometry, has the robot.
fn beside(pass: &[PassSample], fix: &PassSample) -> [f64; 2] {
    let nearest = pass
        .iter()
        .filter(|s| s.by != PassMeasurement::Fix)
        .min_by(|a, b| {
            let away = |s: &PassSample| (s.travelled_m - fix.travelled_m).abs();
            away(a).total_cmp(&away(b))
        });
    nearest.map_or([f64::INFINITY; 2], |m| {
        let shown = |s: &PassSample, k: usize| s.measured_m[k] - s.odometry_m[k];
        [0, 1].map(|k| shown(fix, k) - shown(m, k))
    })
}

/// `pass` with its odometry begun at its first match, without the fixes
/// further than `gate_m` from the matches.
fn aligned(pass: &[PassSample], gate_m: f64) -> Vec<PassSample> {
    let Some(first) = pass.iter().find(|s| s.by != PassMeasurement::Fix) else {
        return Vec::new();
    };
    let by = [0, 1].map(|k| first.measured_m[k] - first.odometry_m[k]);
    let right = |s: &&PassSample| {
        let [x, y] = beside(pass, s);
        s.by != PassMeasurement::Fix || x.hypot(y) <= gate_m
    };
    pass.iter()
        .filter(right)
        .map(|s| PassSample {
            odometry_m: [0, 1].map(|k| s.odometry_m[k] + by[k]),
            ..*s
        })
        .collect()
}

/// The noise variance of a sample `residual` off, whose `own` it would be if
/// it stood with the rest.
fn weighted(own: f64, residual: f64) -> f64 {
    own * (FREEDOM + residual * residual / own) / (FREEDOM + 1.0)
}

/// The lower factor of `base` (its lower triangle) with `noise` on the
/// diagonal; `None` if that is not positive definite.
fn cholesky(base: &[Vec<f64>], noise: &[f64]) -> Option<Vec<Vec<f64>>> {
    let mut factor: Vec<Vec<f64>> = Vec::with_capacity(base.len());
    for (i, row) in base.iter().enumerate() {
        let mut out: Vec<f64> = Vec::with_capacity(i + 1);
        for (j, value) in row[..i].iter().enumerate() {
            let left = value - dot(&out, &factor[j][..j]);
            out.push(left / factor[j][j]);
        }
        let square = row[i] + noise[i] - dot(&out, &out);
        if !(square.is_finite() && square > 0.0) {
            return None;
        }
        out.push(square.sqrt());
        factor.push(out);
    }
    Some(factor)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Solves `factor * x = right`.
fn forward(factor: &[Vec<f64>], right: &[f64]) -> Vec<f64> {
    let mut x: Vec<f64> = Vec::with_capacity(right.len());
    for (row, r) in factor.iter().zip(right) {
        let left = r - dot(&x, &row[..x.len()]);
        x.push(left / row[x.len()]);
    }
    x
}

/// Solves `factorᵀ * x = right`.
fn backward(factor: &[Vec<f64>], mut right: Vec<f64>) -> Vec<f64> {
    for i in (0..right.len()).rev() {
        right[i] /= factor[i][i];
        let x = right[i];
        for (r, f) in right[..i].iter_mut().zip(&factor[i]) {
            *r -= f * x;
        }
    }
    right
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The map's shift at `x` along a straight street.
    fn shift(x: f64) -> [f64; 2] {
        [0.3 * (x / 45.0).sin(), 0.25 * (x / 60.0).cos()]
    }

    /// A pass of 300 m with wheels 0.1 % long, a match every 2 m, and a fix
    /// every 10 m except between 100 and 160 m; `wrong` ones are off.
    fn pass(wrong: impl Fn(f64) -> [f64; 2]) -> Vec<PassSample> {
        let mut samples = Vec::new();
        for k in 0..150 {
            let x = f64::from(k) * 2.0;
            let sample = |measured_m, by| PassSample {
                travelled_m: x,
                // Its frame begins nowhere near the map's.
                odometry_m: [1.001 * x - 140.0, 60.0],
                measured_m,
                by,
            };
            let [dx, dy] = shift(x);
            samples.push(sample(
                [x + dx, dy],
                PassMeasurement::Match {
                    wall_variance_m2: [0.0; 2],
                },
            ));
            if k % 5 == 0 && !(100.0..160.0).contains(&x) {
                let [ex, ey] = wrong(x);
                samples.push(sample([x + ex, ey], PassMeasurement::Fix));
            }
        }
        samples
    }

    /// The worst error left at the matches between `from` and `to`, m.
    fn left(learnt: &MapOffsets, from: i32, to: i32) -> f64 {
        (from..to)
            .map(|x| {
                let x = f64::from(x);
                let [dx, dy] = shift(x);
                let o = learnt.at([x + dx, dy], [0.0; 2]).offset_m;
                (o[0] - dx).hypot(o[1] - dy)
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_pass_shows_where_the_map_is_off() {
        let c = MapOffsetsConfig::default();
        let learnt = MapOffsets::learn(&[pass(|_| [0.0; 2])], c).expect("learnt");
        assert!(left(&learnt, 0, 290) < 0.08, "{}", left(&learnt, 0, 290));
        // Surer beside the fixes than in the stretch without, and as unsure
        // as without learning where nobody has been.
        let sure = |x: f64| learnt.at([x, 0.0], [0.0; 2]).variance_m2[1];
        assert!(sure(40.0) < sure(130.0));
        let away = learnt.at([150.0, 400.0], [0.04, 0.0]);
        assert!(away.offset_m[0].hypot(away.offset_m[1]) < 1.0e-6);
        let unlearnt =
            c.shift_sigma_m.powi(2) + 0.04 + c.pass_sigma_m.powi(2) + c.floor_sigma_m.powi(2);
        assert!((away.variance_m2[0] - unlearnt).abs() < 1.0e-6);
    }

    #[test]
    fn wrong_fixes_are_outvoted() {
        // Of five fixes one is 0.7 m off and one 9 m.
        let wrong = |x: f64| match x % 50.0 {
            20.0 => [0.0, 0.7],
            30.0 => [9.0, 0.0],
            _ => [0.0; 2],
        };
        let learnt =
            MapOffsets::learn(&[pass(wrong)], MapOffsetsConfig::default()).expect("learnt");
        assert!(left(&learnt, 0, 290) < 0.12, "{}", left(&learnt, 0, 290));
    }

    #[test]
    fn what_a_pass_has_to_itself_is_not_learnt() {
        // A pass whose matches are 0.3 m off for 15 m beside a parked lorry, and
        // two without it.
        let mut with = pass(|_| [0.0; 2]);
        for s in &mut with {
            if s.by != PassMeasurement::Fix && (40.0..55.0).contains(&s.travelled_m) {
                s.measured_m[1] += 0.3;
            }
        }
        let clean = || pass(|_| [0.0; 2]);
        let at_lorry = |passes: &[Vec<PassSample>]| {
            let learnt = MapOffsets::learn(passes, MapOffsetsConfig::default()).expect("learnt");
            let [dx, dy] = shift(47.0);
            (learnt.at([47.0 + dx, dy], [0.0; 2]).offset_m[1] - dy).abs()
        };
        let (one, three) = (
            at_lorry(&[with.clone()]),
            at_lorry(&[with, clean(), clean()]),
        );
        assert!(one < 0.25, "{one}");
        assert!(three < 0.6 * one, "{three} {one}");
    }

    #[test]
    fn nothing_is_learnt_without_fixes_or_from_broken_samples() {
        let mut samples = pass(|_| [0.0; 2]);
        samples.retain(|s| s.by != PassMeasurement::Fix);
        let learn = |s: Vec<PassSample>| {
            MapOffsets::learn(&[s], MapOffsetsConfig::default())
                .map(|_| ())
                .expect_err("nothing to learn")
        };
        assert_eq!(learn(samples), MapOffsetsError::TooFewSamples);
        assert_eq!(learn(Vec::new()), MapOffsetsError::TooFewSamples);
        // Every fix disagrees with the matches.
        assert_eq!(learn(pass(|_| [5.0, 0.0])), MapOffsetsError::TooFewSamples);
        let mut samples = pass(|_| [0.0; 2]);
        samples[3].travelled_m = f64::NAN;
        samples[3].odometry_m[0] = f64::NAN;
        assert_eq!(learn(samples), MapOffsetsError::Degenerate);
    }
}
