//! How far off a fused position may be when its measurements err the same way
//! for a while.
//!
//! A Kalman filter counts every measurement as fresh evidence. A reflection
//! that puts one RTK solution off puts the next one off too, and a map that is
//! off is off for the whole street, so the filter grows certain of their error.
//! Making it trust them less costs accuracy where they are right.
//! [`PositionClaim`] leaves the estimate alone: it follows the error of what
//! the filter does, gain by gain, with errors that last, and says how far off
//! the result may be.

use serde::{Deserialize, Serialize};

/// East and north of: the estimate, GNSS, the map, a match's own part.
const DIM: usize = 8;
const GNSS: usize = 2;
const MAP: usize = 4;
const OWN: usize = 6;

type Matrix2 = [[f64; 2]; 2];
type Matrix = [[f64; DIM]; DIM];

/// Errors of the measurements that last, for [`PositionClaim`]. Each fades with
/// `exp(-d / length)`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LastingErrors {
    /// Error of a GNSS solution per axis, m; a solution that claims more has
    /// that much.
    pub gnss_sigma_m: f64,
    /// How long it lasts, s.
    pub gnss_time_s: f64,
    /// Shift of the map per axis, m.
    pub map_sigma_m: f64,
    /// Over what distance it lasts, m.
    pub map_length_m: f64,
    /// Error of a match per axis that is neither the map's shift nor its
    /// walls', m.
    pub match_sigma_m: f64,
    /// Over what distance that and the walls' part last, m.
    pub match_length_m: f64,
    /// The share of the estimate's error a match begun at it keeps, 0 to 1.
    pub match_kept: f64,
}

impl Default for LastingErrors {
    /// As measured on recorded runs of a city robot with a 3D LiDAR.
    fn default() -> Self {
        Self {
            gnss_sigma_m: 0.3,
            gnss_time_s: 5.0,
            map_sigma_m: 0.3,
            map_length_m: 75.0,
            match_sigma_m: 0.18,
            match_length_m: 12.0,
            match_kept: 0.3,
        }
    }
}

/// What a position was fused from.
#[derive(Clone, Copy, Debug)]
pub(crate) enum FusedPosition {
    /// A GNSS solution with the variance it claims, m².
    Gnss { variance_m2: f64 },
    /// A scan match.
    Match {
        /// Its noise, m².
        noise_m2: Matrix2,
        /// The variance walls that are off give it, east and north, m².
        walls_m2: [f64; 2],
        /// Whether it was begun at the estimate, not searched for.
        tracked: bool,
    },
}

/// The covariance of a fused position's error under [`LastingErrors`].
#[derive(Clone, Debug)]
pub(crate) struct PositionClaim {
    errors: LastingErrors,
    /// Of the estimate's error and the lasting errors; the match's own are in
    /// units of their standard deviation, which changes with the walls in view.
    covariance: Matrix,
}

impl PositionClaim {
    pub(crate) fn new(errors: LastingErrors, position_m2: Matrix2) -> Self {
        let mut covariance = [[0.0; DIM]; DIM];
        for (i, row) in position_m2.iter().enumerate() {
            covariance[i][..2].copy_from_slice(row);
            covariance[GNSS + i][GNSS + i] = errors.gnss_sigma_m.powi(2);
            covariance[MAP + i][MAP + i] = errors.map_sigma_m.powi(2);
            covariance[OWN + i][OWN + i] = 1.0;
        }
        Self { errors, covariance }
    }

    /// The position's covariance, m².
    pub(crate) fn position_m2(&self) -> Matrix2 {
        let [[a, b, ..], [c, d, ..], ..] = self.covariance;
        [[a, b], [c, d]]
    }

    /// `dt_s` and `travelled_m` pass, over which the filter's own position
    /// covariance changed by `growth_m2`.
    pub(crate) fn predict(&mut self, dt_s: f64, travelled_m: f64, growth_m2: Matrix2) {
        let e = self.errors;
        for (first, passed, sigma) in [
            (GNSS, dt_s / e.gnss_time_s, e.gnss_sigma_m),
            (MAP, travelled_m / e.map_length_m, e.map_sigma_m),
            (OWN, travelled_m / e.match_length_m, 1.0),
        ] {
            let left = (-passed).exp();
            for j in first..first + 2 {
                for k in 0..DIM {
                    self.covariance[j][k] *= left;
                    self.covariance[k][j] *= left;
                }
                self.covariance[j][j] += (1.0 - left * left) * sigma * sigma;
            }
        }
        let growth = grown(growth_m2);
        for (row, add) in self.covariance.iter_mut().zip(growth) {
            row[0] += add[0];
            row[1] += add[1];
        }
    }

    /// The filter moved its position by `gain` times a measurement's
    /// innovation (the identity: it was put there).
    pub(crate) fn fused(&mut self, gain: Matrix2, by: FusedPosition) {
        let e = self.errors;
        // What of the measurement's error is lasting, where, and how large.
        let (first, scale, more, noise, kept) = match by {
            FusedPosition::Gnss { variance_m2 } => {
                let sigma = variance_m2.max(0.0).sqrt().max(e.gnss_sigma_m);
                let scale = if e.gnss_sigma_m > 0.0 {
                    sigma / e.gnss_sigma_m
                } else {
                    0.0
                };
                (GNSS, [scale; 2], [0.0; 2], [[0.0; 2]; 2], 0.0)
            }
            FusedPosition::Match {
                noise_m2,
                walls_m2,
                tracked,
            } => {
                let own = walls_m2.map(|w| (w.max(0.0) + e.match_sigma_m.powi(2)).sqrt());
                let kept = if tracked { e.match_kept } else { 0.0 };
                (MAP, [1.0; 2], own, noise_m2, kept)
            }
        };
        let mut step = [[0.0; DIM]; DIM];
        for (i, row) in step.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        for i in 0..2 {
            for j in 0..2 {
                step[i][j] -= gain[i][j] * (1.0 - kept);
                step[i][first + j] += gain[i][j] * scale[j];
                step[i][OWN + j] += gain[i][j] * more[j];
            }
        }
        let moved = |a: &Matrix, b: &Matrix| -> Matrix {
            std::array::from_fn(|i| {
                std::array::from_fn(|j| (0..DIM).map(|k| a[i][k] * b[k][j]).sum())
            })
        };
        let turned: Matrix = std::array::from_fn(|i| std::array::from_fn(|j| step[j][i]));
        let mut covariance = moved(&moved(&step, &self.covariance), &turned);
        for i in 0..2 {
            for j in 0..2 {
                for k in 0..2 {
                    for l in 0..2 {
                        covariance[i][j] += gain[i][k] * noise[k][l] * gain[j][l];
                    }
                }
            }
        }
        // Rounding must not tilt it over hours.
        self.covariance = std::array::from_fn(|i| {
            std::array::from_fn(|j| 0.5 * (covariance[i][j] + covariance[j][i]))
        });
    }
}

/// The gain with which a filter of position covariance `position_m2` takes a
/// position measured with covariance `measured_m2`.
pub(crate) fn position_gain(position_m2: Matrix2, measured_m2: Matrix2) -> Matrix2 {
    let sum: Matrix2 =
        std::array::from_fn(|i| std::array::from_fn(|j| position_m2[i][j] + measured_m2[i][j]));
    let det = sum[0][0] * sum[1][1] - sum[0][1] * sum[1][0];
    let inverse = [
        [sum[1][1] / det, -sum[0][1] / det],
        [-sum[1][0] / det, sum[0][0] / det],
    ];
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            position_m2[i][0] * inverse[0][j] + position_m2[i][1] * inverse[1][j]
        })
    })
}

/// The part of a symmetric change that grows.
fn grown(change: Matrix2) -> Matrix2 {
    let [[a, b], [_, d]] = change;
    let (mean, half) = (0.5 * (a + d), 0.5 * (a - d));
    let spread = half.hypot(b);
    let [high, low] = [mean + spread, mean - spread].map(|v| v.max(0.0));
    if spread <= f64::MIN_POSITIVE {
        return [[high, 0.0], [0.0, high]];
    }
    let (middle, by) = (0.5 * (high + low), 0.5 * (high - low) / spread);
    [[middle + by * half, by * b], [by * b, middle - by * half]]
}

#[cfg(test)]
mod tests {
    use super::*;

    const START: Matrix2 = [[0.01, 0.0], [0.0, 0.01]];

    fn sigma(claim: &PositionClaim) -> f64 {
        claim.position_m2()[0][0].sqrt()
    }

    /// Takes `count` solutions `every_s` apart as a filter would that thinks
    /// each good to 0.2 m; that filter's sigma and the claimed one.
    fn after_fixes(count: usize, every_s: f64) -> (f64, f64) {
        let mut claim = PositionClaim::new(LastingErrors::default(), START);
        let (mut own, measured) = (START, [[0.04, 0.0], [0.0, 0.04]]);
        for _ in 0..count {
            let gain = position_gain(own, measured);
            own[0][0] *= 1.0 - gain[0][0];
            own[1][1] *= 1.0 - gain[1][1];
            claim.predict(every_s, 0.0, [[0.0; 2]; 2]);
            claim.fused(gain, FusedPosition::Gnss { variance_m2: 0.02 });
        }
        (own[0][0].sqrt(), sigma(&claim))
    }

    #[test]
    fn fixes_that_err_together_do_not_make_it_certain() {
        let (own, claimed) = after_fixes(50, 0.2);
        assert!(own < 0.03, "{own}");
        assert!((0.15..0.3).contains(&claimed), "{claimed}");
        // A minute apart each errs its own way.
        let (_, apart) = after_fixes(50, 60.0);
        assert!(apart < 0.4 * claimed, "{apart}");
    }

    #[test]
    fn being_put_on_a_solution_gives_its_error() {
        let mut claim = PositionClaim::new(LastingErrors::default(), [[400.0, 0.0], [0.0, 400.0]]);
        let there = [[1.0, 0.0], [0.0, 1.0]];
        claim.fused(there, FusedPosition::Gnss { variance_m2: 4.0 });
        assert!((sigma(&claim) - 2.0).abs() < 1.0e-9);
    }

    #[test]
    fn matches_do_not_beat_the_maps_shift() {
        let mut claim = PositionClaim::new(LastingErrors::default(), START);
        for _ in 0..500 {
            claim.predict(0.2, 0.2, [[2.0e-4, 0.0], [0.0, 2.0e-4]]);
            let by = FusedPosition::Match {
                noise_m2: [[4.0e-4, 0.0], [0.0, 4.0e-4]],
                walls_m2: [0.0; 2],
                tracked: true,
            };
            claim.fused([[0.02, 0.0], [0.0, 0.02]], by);
        }
        assert!((0.3..0.5).contains(&sigma(&claim)), "{}", sigma(&claim));
    }

    #[test]
    fn only_what_grows_is_added() {
        let near = |a: Matrix2, b: Matrix2| {
            a.iter()
                .flatten()
                .zip(b.iter().flatten())
                .all(|(a, b)| (a - b).abs() < 1.0e-12)
        };
        assert!(near(
            grown([[2.0, 0.5], [0.5, 1.0]]),
            [[2.0, 0.5], [0.5, 1.0]]
        ));
        assert!(near(
            grown([[2.0, 0.0], [0.0, -1.0]]),
            [[2.0, 0.0], [0.0, 0.0]]
        ));
        assert!(near(grown([[-1.0, 0.0], [0.0, -1.0]]), [[0.0; 2]; 2]));
    }
}
