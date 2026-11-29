//! Look-alike places in a prior map, found before the robot gets lost there.
//!
//! A planar LiDAR sees a city street as a few lines of facade. Where two
//! stretches of street have the same widths, gaps and corners, a scan taken
//! at one fits the map just as well at the other, and a robot that dead
//! reckoned into the wrong one relocalizes there with a perfect score.
//! [`AliasingAnalyzer`] looks for such places offline: it predicts the scan
//! at a pose from the map alone, scores it at every pose within a search
//! radius (headings near the true one, as a gyro keeps them) and reports the
//! best rival that is a *separate* peak. Rivals reached along a ridge of
//! equally good poses (a featureless corridor, where every shift along the
//! street fits) are degeneracy, which degeneracy-aware fusion handles, and
//! are not reported.

use crate::likelihood::{LikelihoodConfig, LikelihoodField};
use rne_math::Vec3;
use rne_nav::{GridError, OccupancyGrid, Pose2d};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

/// Search settings for [`AliasingAnalyzer`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AliasingConfig {
    /// Beams in the predicted planar scan (over a full turn).
    pub beams: usize,
    /// LiDAR range in meters.
    pub max_range_m: f64,
    /// How far from the pose rivals are searched, meters (how far the robot
    /// may dead reckon before it relocalizes).
    pub search_radius_m: f64,
    /// Rivals closer than this are the same place, meters.
    pub min_separation_m: f64,
    /// Coarse search step, meters.
    pub position_step_m: f64,
    /// Headings searched on either side of the true one, radians.
    pub yaw_window_rad: f64,
    /// Heading step, radians.
    pub yaw_step_rad: f64,
    /// Rivals scoring below this fraction of the true pose's score are not
    /// reported.
    pub min_ratio: f64,
    /// A rival is a separate peak when the scores on the straight path to it
    /// dip at least this far below its own score (a ridge stays level).
    pub min_prominence: f64,
    /// The likelihood field the scans are scored in.
    pub likelihood: LikelihoodConfig,
}

impl Default for AliasingConfig {
    fn default() -> Self {
        Self {
            beams: 180,
            max_range_m: 30.0,
            search_radius_m: 25.0,
            min_separation_m: 3.0,
            position_step_m: 0.25,
            yaw_window_rad: 0.15,
            yaw_step_rad: 0.05,
            min_ratio: 0.8,
            min_prominence: 0.03,
            likelihood: LikelihoodConfig::default(),
        }
    }
}

/// The best separate rival of a pose.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LookAlike {
    /// The pose the scan was predicted at.
    pub pose: Pose2d,
    /// The predicted scan's mean likelihood at `pose`.
    pub score: f64,
    /// The best rival pose that is a separate peak.
    pub rival: Pose2d,
    /// Its mean likelihood.
    pub rival_score: f64,
}

impl LookAlike {
    /// `rival_score / score`: near 1 the rival fits as well as the truth.
    pub fn ratio(&self) -> f64 {
        if self.score > 0.0 {
            self.rival_score / self.score
        } else {
            0.0
        }
    }

    /// Distance between the pose and its rival, meters.
    pub fn separation_m(&self) -> f64 {
        (self.rival.x_m - self.pose.x_m).hypot(self.rival.y_m - self.pose.y_m)
    }
}

/// Predicts planar scans from a prior map and finds the poses they also fit.
#[derive(Debug)]
pub struct AliasingAnalyzer {
    grid: OccupancyGrid,
    field: LikelihoodField,
    config: AliasingConfig,
}

impl AliasingAnalyzer {
    /// Builds the analyzer's likelihood field from the prior map.
    pub fn new(grid: &OccupancyGrid, config: AliasingConfig) -> Result<Self, GridError> {
        let finite_positive = |v: f64| v.is_finite() && v > 0.0;
        if config.beams == 0
            || !finite_positive(config.max_range_m)
            || !finite_positive(config.position_step_m)
            || !finite_positive(config.yaw_step_rad)
            || !config.search_radius_m.is_finite()
            || !config.min_separation_m.is_finite()
            || !config.yaw_window_rad.is_finite()
            || !config.min_ratio.is_finite()
            || !config.min_prominence.is_finite()
        {
            return Err(GridError::NonFinite);
        }
        Ok(Self {
            grid: grid.clone(),
            field: LikelihoodField::from_occupancy(grid, &config.likelihood)?,
            config,
        })
    }

    /// The search settings.
    pub fn config(&self) -> &AliasingConfig {
        &self.config
    }

    /// The scan the map predicts at `pose`: the first occupied cell along
    /// each beam, in the base frame (beams that leave the map or reach no
    /// wall are left out).
    pub fn expected_scan(&self, pose: Pose2d) -> Vec<Vec3> {
        let step = 0.5 * self.grid.resolution_m();
        (0..self.config.beams)
            .filter_map(|beam| {
                let angle = TAU * beam as f64 / self.config.beams as f64;
                let (dx, dy) = ((pose.yaw_rad + angle).cos(), (pose.yaw_rad + angle).sin());
                let mut r = step;
                while r <= self.config.max_range_m {
                    let world = Vec3::new(pose.x_m + r * dx, pose.y_m + r * dy, 0.0);
                    match self.grid.world_to_grid(world) {
                        Some(coord) if self.grid.is_occupied(coord) => {
                            return Some(Vec3::new(r * angle.cos(), r * angle.sin(), 0.0));
                        }
                        Some(_) => {}
                        None => return None,
                    }
                    r += step;
                }
                None
            })
            .collect()
    }

    /// Mean likelihood of base-frame `points` with the base at `pose`.
    pub fn score(&self, points: &[Vec3], pose: Pose2d) -> f64 {
        if points.is_empty() {
            return 0.0;
        }
        let (s, c) = pose.yaw_rad.sin_cos();
        points
            .iter()
            .map(|p| {
                self.field.score(Vec3::new(
                    pose.x_m + c * p.x - s * p.y,
                    pose.y_m + s * p.x + c * p.y,
                    0.0,
                ))
            })
            .sum::<f64>()
            / points.len() as f64
    }

    /// The best rival of `pose` that is a separate peak, or `None` when the
    /// map predicts no scan there or no separate peak in the search radius
    /// scores at least [`AliasingConfig::min_ratio`] of the truth.
    pub fn look_alike(&self, pose: Pose2d) -> Option<LookAlike> {
        let points = self.expected_scan(pose);
        if points.is_empty() {
            return None;
        }
        let own = self.score(&points, pose);
        let cfg = &self.config;
        let steps = (cfg.search_radius_m / cfg.position_step_m).ceil() as i64;
        let yaw_steps = (cfg.yaw_window_rad / cfg.yaw_step_rad).floor() as i64;
        // Best heading per coarse position, best first.
        let mut candidates = Vec::new();
        for iy in -steps..=steps {
            for ix in -steps..=steps {
                let (dx, dy) = (
                    ix as f64 * cfg.position_step_m,
                    iy as f64 * cfg.position_step_m,
                );
                let distance = dx.hypot(dy);
                if distance < cfg.min_separation_m || distance > cfg.search_radius_m {
                    continue;
                }
                let best = (-yaw_steps..=yaw_steps)
                    .map(|k| {
                        let candidate = Pose2d::new(
                            pose.x_m + dx,
                            pose.y_m + dy,
                            pose.yaw_rad + k as f64 * cfg.yaw_step_rad,
                        );
                        (self.score(&points, candidate), candidate)
                    })
                    .max_by(|a, b| a.0.total_cmp(&b.0));
                if let Some(best) = best {
                    candidates.push(best);
                }
            }
        }
        candidates.sort_by(|a, b| b.0.total_cmp(&a.0));
        // The best candidate that is a separate peak (the path from the
        // truth dips below it), checked best first.
        let (rival_score, rival) = candidates
            .iter()
            .take_while(|(score, _)| *score >= cfg.min_ratio * own)
            .map(|candidate| self.refine(&points, *candidate))
            .find(|(score, candidate)| {
                // Refinement can climb back to the truth.
                (candidate.x_m - pose.x_m).hypot(candidate.y_m - pose.y_m) >= cfg.min_separation_m
                    && self.valley(&points, pose, *candidate) < score - cfg.min_prominence
            })?;
        Some(LookAlike {
            pose,
            score: own,
            rival,
            rival_score,
        })
    }

    /// The lowest score on the straight path from `from` to `to` (the best
    /// heading in the window at each step).
    fn valley(&self, points: &[Vec3], from: Pose2d, to: Pose2d) -> f64 {
        let cfg = &self.config;
        let distance = (to.x_m - from.x_m).hypot(to.y_m - from.y_m);
        let n = (distance / cfg.position_step_m).ceil().max(1.0) as usize;
        let yaw_steps = (cfg.yaw_window_rad / cfg.yaw_step_rad).floor() as i64;
        (1..n)
            .map(|k| {
                let f = k as f64 / n as f64;
                let (x, y) = (
                    from.x_m + f * (to.x_m - from.x_m),
                    from.y_m + f * (to.y_m - from.y_m),
                );
                (-yaw_steps..=yaw_steps)
                    .map(|j| {
                        self.score(
                            points,
                            Pose2d::new(x, y, from.yaw_rad + j as f64 * cfg.yaw_step_rad),
                        )
                    })
                    .fold(0.0, f64::max)
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// Hill-climbs a coarse candidate on a finer grid.
    fn refine(&self, points: &[Vec3], (mut score, mut pose): (f64, Pose2d)) -> (f64, Pose2d) {
        let mut step = 0.5 * self.config.position_step_m;
        let mut yaw_step = 0.5 * self.config.yaw_step_rad;
        for _ in 0..3 {
            loop {
                let mut improved = false;
                for (dx, dy, dyaw) in [
                    (step, 0.0, 0.0),
                    (-step, 0.0, 0.0),
                    (0.0, step, 0.0),
                    (0.0, -step, 0.0),
                    (0.0, 0.0, yaw_step),
                    (0.0, 0.0, -yaw_step),
                ] {
                    let candidate = Pose2d::new(pose.x_m + dx, pose.y_m + dy, pose.yaw_rad + dyaw);
                    let s = self.score(points, candidate);
                    if s > score {
                        (score, pose) = (s, candidate);
                        improved = true;
                    }
                }
                if !improved {
                    break;
                }
            }
            step *= 0.5;
            yaw_step *= 0.5;
        }
        (score, pose)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall(grid: &mut OccupancyGrid, (x0, y0): (f64, f64), (x1, y1): (f64, f64)) {
        let n = ((x1 - x0).hypot(y1 - y0) / 0.05).ceil() as usize;
        for k in 0..=n {
            let f = k as f64 / n.max(1) as f64;
            let p = Vec3::new(x0 + f * (x1 - x0), y0 + f * (y1 - y0), 0.0);
            if let Some(c) = grid.world_to_grid(p) {
                grid.mark_occupied(c);
            }
        }
    }

    fn street() -> OccupancyGrid {
        // A 100 m street, 10 m wide, between y = -5 and y = 5.
        let mut grid =
            OccupancyGrid::new(1200, 300, 0.1, Pose2d::new(-10.0, -15.0, 0.0)).expect("grid");
        wall(&mut grid, (-5.0, -5.0), (105.0, -5.0));
        wall(&mut grid, (-5.0, 5.0), (105.0, 5.0));
        wall(&mut grid, (-5.0, -5.0), (-5.0, 5.0));
        wall(&mut grid, (105.0, -5.0), (105.0, 5.0));
        grid
    }

    #[test]
    fn a_featureless_street_is_a_ridge_not_a_look_alike() {
        let analyzer = AliasingAnalyzer::new(&street(), AliasingConfig::default()).unwrap();
        // Mid street, 30 m from either end: every shift along it fits, but
        // that is one ridge of poses, not a second place.
        let pose = Pose2d::new(50.0, 0.0, 0.0);
        let points = analyzer.expected_scan(pose);
        assert!(points.len() > 100, "{}", points.len());
        assert!(analyzer.score(&points, pose) > 0.9);
        assert_eq!(analyzer.look_alike(pose), None);
    }

    #[test]
    fn two_identical_side_streets_are_look_alikes() {
        // The same street with side streets 16 m apart on the north side:
        // halfway between corners the scan fits 16 m on as well as here,
        // with a dip in between (the side streets go out of step).
        let mut grid = street();
        for x in [30.0, 46.0, 62.0] {
            // A 4 m gap in the north facade.
            let mut clear = |x0: f64| {
                for k in 0..40 {
                    let p = Vec3::new(x0 + k as f64 * 0.1, 5.0, 0.0);
                    if let Some(c) = grid.world_to_grid(p) {
                        grid.reset(c);
                    }
                }
            };
            clear(x);
            wall(&mut grid, (x, 5.0), (x, 15.0));
            wall(&mut grid, (x + 4.0, 5.0), (x + 4.0, 15.0));
        }
        let analyzer = AliasingAnalyzer::new(
            &grid,
            AliasingConfig {
                max_range_m: 12.0,
                ..AliasingConfig::default()
            },
        )
        .unwrap();
        let pose = Pose2d::new(48.0, 0.0, 0.0);
        let found = analyzer.look_alike(pose).expect("a look-alike");
        assert!(found.ratio() > 0.95, "{found:?}");
        assert!(
            (found.separation_m() - 16.0).abs() < 1.0,
            "{:.2}",
            found.separation_m()
        );
    }

    #[test]
    fn a_unique_corner_has_no_good_rival() {
        let analyzer = AliasingAnalyzer::new(&street(), AliasingConfig::default()).unwrap();
        // Near the street's west end, the end wall is in view.
        let pose = Pose2d::new(2.0, 0.0, 0.0);
        if let Some(found) = analyzer.look_alike(pose) {
            assert!(found.ratio() < 0.9, "{found:?}");
        }
    }
}
