//! Occupancy likelihood field for scan matching.

use rne_math::Vec3;
use rne_nav::{obstacle_distances, GridCoord, GridError, OccupancyGrid, Pose2d};
use serde::{Deserialize, Serialize};
use std::f64::consts::SQRT_2;

/// Configuration for building a likelihood field.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct LikelihoodConfig {
    /// Probability at or above which a cell is treated as an obstacle.
    pub occupied_probability: f64,
    /// Gaussian width in meters; larger values give smoother basins.
    pub sigma_m: f64,
    /// Distance in meters beyond which the likelihood is zero.
    pub max_distance_m: f64,
    /// Treat only obstacle cells next to a cell observed free
    /// (8-neighbourhood) as obstacles. A map sliced through solid models (buildings) is filled
    /// in; without this a scan point that lands inside a building scores as
    /// well as one on its facade, and a scan shifted into the buildings
    /// fits a wrong place perfectly.
    #[serde(default)]
    pub surface_only: bool,
    /// Cells with an occupancy probability at or above this and below
    /// [`Self::occupied_probability`] are mapped obstacles whose position is
    /// known only to [`Self::uncertain_position_sigma_m`] (1-sigma): from a
    /// source less precise than the rest of the map, such as features
    /// traced from aerial imagery. Unused while that sigma is zero.
    #[serde(default = "default_uncertain_probability")]
    pub uncertain_probability: f64,
    /// Position uncertainty of the uncertain obstacles, m. Their part of
    /// the field is the obstacle's Gaussian widened by it, to
    /// `σ_u = √(σ² + this²)`, with the same peak of 1 and reaching
    /// [`Self::max_distance_m`] plus twice this, so a scan point near
    /// such an obstacle scores without pulling the pose onto where the
    /// map put it. (Lowering the peak by `σ / σ_u`, as a Gaussian position
    /// would, made scans along such features score too low to be
    /// accepted.) Zero (the default) treats them as free space, as before.
    #[serde(default)]
    pub uncertain_position_sigma_m: f64,
}

fn default_uncertain_probability() -> f64 {
    0.52
}

impl Default for LikelihoodConfig {
    fn default() -> Self {
        Self {
            occupied_probability: 0.6,
            sigma_m: 0.2,
            max_distance_m: 1.0,
            surface_only: false,
            uncertain_probability: default_uncertain_probability(),
            uncertain_position_sigma_m: 0.0,
        }
    }
}

/// A precomputed obstacle-distance likelihood over a grid.
///
/// The field stores `exp(-d² / (2σ²))` at every cell, where `d` is the distance
/// to the nearest obstacle cell, clipped to [`LikelihoodConfig::max_distance_m`].
/// Scan endpoints that land on an obstacle score near `1.0`.
#[derive(Clone, Debug, PartialEq)]
pub struct LikelihoodField {
    width: usize,
    height: usize,
    resolution_m: f64,
    origin: Pose2d,
    values: Vec<f64>,
}

impl LikelihoodField {
    /// Builds a likelihood field from an occupancy grid.
    ///
    /// The grid should hold obstacles' surfaces, as a map made with a LiDAR
    /// does. In a grid with their insides filled in (rasterized from a city
    /// or CAD model), a pose that puts the endpoints inside an obstacle scores
    /// as well as the right one, so matches slide toward the walls.
    pub fn from_occupancy(
        grid: &OccupancyGrid,
        config: &LikelihoodConfig,
    ) -> Result<Self, GridError> {
        if !config.sigma_m.is_finite()
            || config.sigma_m <= 0.0
            || !config.max_distance_m.is_finite()
            || config.max_distance_m <= 0.0
            || !config.occupied_probability.is_finite()
            || !config.uncertain_probability.is_finite()
            || !config.uncertain_position_sigma_m.is_finite()
            || config.uncertain_position_sigma_m < 0.0
        {
            return Err(GridError::NonFinite);
        }
        let width = grid.width();
        let height = grid.height();
        let resolution = grid.resolution_m();

        let probability = |i: usize| {
            grid.probability(GridCoord {
                x: (i % width) as isize,
                y: (i / width) as isize,
            })
            .unwrap_or(0.5)
        };
        let uncertain_sigma = config.uncertain_position_sigma_m;
        let (mut obstacles, mut uncertain): (Vec<bool>, Vec<bool>) = (0..width * height)
            .map(|i| {
                let p = probability(i);
                (
                    p >= config.occupied_probability,
                    uncertain_sigma > 0.0
                        && p >= config.uncertain_probability
                        && p < config.occupied_probability,
                )
            })
            .unzip();
        if config.surface_only {
            // Observed free at least once (unknown cells, at 0.5, are not:
            // a map that stops inside a building has no facade there).
            let free = |x: isize, y: isize| {
                grid.probability(GridCoord { x, y })
                    .is_some_and(|p| p < 0.5 && p < config.occupied_probability)
            };
            let surface = |i: usize| {
                let (x, y) = ((i % width) as isize, (i / width) as isize);
                (-1..=1).any(|dy| (-1..=1).any(|dx| free(x + dx, y + dy)))
            };
            obstacles = (0..width * height)
                .map(|i| obstacles[i] && surface(i))
                .collect();
            uncertain = (0..width * height)
                .map(|i| uncertain[i] && surface(i))
                .collect();
        }
        let gaussian = |distances: Vec<f64>, sigma: f64, reach: f64, peak: f64| {
            distances.into_iter().map(move |cells| {
                let distance_m = cells * resolution;
                if distance_m >= reach {
                    0.0
                } else {
                    peak * (-(distance_m * distance_m) / (2.0 * sigma * sigma)).exp()
                }
            })
        };
        let certain = gaussian(
            if config.surface_only {
                chamfer_distance(&obstacles, width, height)
            } else {
                let reach_cells = config.max_distance_m / resolution;
                obstacle_distances(grid, config.occupied_probability, reach_cells)
            },
            config.sigma_m,
            config.max_distance_m,
            1.0,
        );
        let values = if uncertain.iter().any(|u| *u) {
            let widened = config.sigma_m.hypot(uncertain_sigma);
            certain
                .zip(gaussian(
                    chamfer_distance(&uncertain, width, height),
                    widened,
                    config.max_distance_m + 2.0 * uncertain_sigma,
                    1.0,
                ))
                .map(|(a, b)| a.max(b))
                .collect()
        } else {
            certain.collect()
        };

        Ok(Self {
            width,
            height,
            resolution_m: resolution,
            origin: grid.origin(),
            values,
        })
    }

    /// Width in cells.
    pub fn width(&self) -> usize {
        self.width
    }

    /// Height in cells.
    pub fn height(&self) -> usize {
        self.height
    }

    /// Cell size in meters.
    pub fn resolution_m(&self) -> f64 {
        self.resolution_m
    }

    /// Likelihood at a world point in `[0, 1]`; zero when outside the field.
    pub fn score(&self, point_m: Vec3) -> f64 {
        match self.world_to_grid(point_m) {
            Some(coord) => self.values[coord.y as usize * self.width + coord.x as usize],
            None => 0.0,
        }
    }

    /// Likelihood at a world point, bilinearly interpolated between cell
    /// centres (smooth enough for finite differences); zero outside.
    pub fn score_interpolated(&self, point_m: Vec3) -> f64 {
        let local = self.origin.inverse_transform_point(point_m);
        let gx = local.x / self.resolution_m - 0.5;
        let gy = local.y / self.resolution_m - 0.5;
        let (x0, y0) = (gx.floor(), gy.floor());
        let (fx, fy) = (gx - x0, gy - y0);
        let value = |x: f64, y: f64| {
            if x < 0.0 || y < 0.0 || x >= self.width as f64 || y >= self.height as f64 {
                0.0
            } else {
                self.values[y as usize * self.width + x as usize]
            }
        };
        (1.0 - fy) * ((1.0 - fx) * value(x0, y0) + fx * value(x0 + 1.0, y0))
            + fy * ((1.0 - fx) * value(x0, y0 + 1.0) + fx * value(x0 + 1.0, y0 + 1.0))
    }

    /// Projects a world point onto integer cell coordinates, if inside.
    pub fn world_to_grid(&self, point_m: Vec3) -> Option<GridCoord> {
        let local = self.origin.inverse_transform_point(point_m);
        let coord = GridCoord {
            x: (local.x / self.resolution_m).floor() as isize,
            y: (local.y / self.resolution_m).floor() as isize,
        };
        (coord.x >= 0
            && coord.y >= 0
            && (coord.x as usize) < self.width
            && (coord.y as usize) < self.height)
            .then_some(coord)
    }

    /// Returns a coarser field by max-pooling `factor` by `factor` blocks.
    ///
    /// The origin is unchanged; the resolution scales by `factor`. A `factor`
    /// of one returns a clone. This is the coarse level of a multi-resolution
    /// scan match: it widens the basin at each pose candidate.
    pub fn downsample(&self, factor: usize) -> Self {
        let factor = factor.max(1);
        if factor == 1 {
            return self.clone();
        }
        let width = self.width.div_ceil(factor);
        let height = self.height.div_ceil(factor);
        let mut values = vec![0.0_f64; width * height];
        for block_y in 0..height {
            for block_x in 0..width {
                let mut best = 0.0_f64;
                for dy in 0..factor {
                    for dx in 0..factor {
                        let x = block_x * factor + dx;
                        let y = block_y * factor + dy;
                        if x < self.width && y < self.height {
                            best = best.max(self.values[y * self.width + x]);
                        }
                    }
                }
                values[block_y * width + block_x] = best;
            }
        }
        Self {
            width,
            height,
            resolution_m: self.resolution_m * factor as f64,
            origin: self.origin,
            values,
        }
    }
}

fn chamfer_distance(obstacles: &[bool], width: usize, height: usize) -> Vec<f64> {
    let mut distance = vec![f64::INFINITY; obstacles.len()];
    for (cell, is_obstacle) in distance.iter_mut().zip(obstacles) {
        if *is_obstacle {
            *cell = 0.0;
        }
    }
    for y in 0..height {
        for x in 0..width {
            let index = y * width + x;
            if distance[index] == 0.0 {
                continue;
            }
            let mut best = distance[index];
            if x > 0 {
                best = best.min(distance[index - 1] + 1.0);
            }
            if y > 0 {
                best = best.min(distance[index - width] + 1.0);
                if x > 0 {
                    best = best.min(distance[index - width - 1] + SQRT_2);
                }
                if x + 1 < width {
                    best = best.min(distance[index - width + 1] + SQRT_2);
                }
            }
            distance[index] = best;
        }
    }
    for y in (0..height).rev() {
        for x in (0..width).rev() {
            let index = y * width + x;
            if distance[index] == 0.0 {
                continue;
            }
            let mut best = distance[index];
            if x + 1 < width {
                best = best.min(distance[index + 1] + 1.0);
            }
            if y + 1 < height {
                best = best.min(distance[index + width] + 1.0);
                if x + 1 < width {
                    best = best.min(distance[index + width + 1] + SQRT_2);
                }
                if x > 0 {
                    best = best.min(distance[index + width - 1] + SQRT_2);
                }
            }
            distance[index] = best;
        }
    }
    distance
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn obstacle_cells_score_near_one() {
        let mut grid = OccupancyGrid::new(20, 20, 0.1, Pose2d::IDENTITY).unwrap();
        let obstacle = GridCoord { x: 10, y: 10 };
        grid.mark_occupied(obstacle);
        let field = LikelihoodField::from_occupancy(&grid, &LikelihoodConfig::default()).unwrap();
        let center = grid.grid_to_world(obstacle);
        assert_relative_eq!(field.score(center), 1.0, epsilon = 1e-9);
        let far = grid.grid_to_world(GridCoord { x: 0, y: 0 });
        assert_relative_eq!(field.score(far), 0.0, epsilon = 1e-9);
    }

    #[test]
    fn downsample_scales_resolution_and_keeps_peak() {
        let mut grid = OccupancyGrid::new(20, 20, 0.1, Pose2d::IDENTITY).unwrap();
        let obstacle = GridCoord { x: 5, y: 5 };
        grid.mark_occupied(obstacle);
        let field = LikelihoodField::from_occupancy(&grid, &LikelihoodConfig::default()).unwrap();
        let coarse = field.downsample(2);
        assert_eq!(coarse.width(), 10);
        assert_eq!(coarse.height(), 10);
        assert_relative_eq!(coarse.resolution_m(), 0.2, epsilon = 1e-12);
        // The obstacle peak survives the max-pool at the coarse cell center.
        let center = grid.grid_to_world(obstacle);
        assert!(coarse.score(center) > 0.5, "score={}", coarse.score(center));
    }

    #[test]
    fn uncertain_obstacles_score_wider() {
        // A wall mapped for certain at x = 1.0 m and a hedge mapped less
        // surely (probability 0.55) at x = 4.0 m, on a free street.
        let mut grid = OccupancyGrid::new(80, 20, 0.1, Pose2d::IDENTITY).unwrap();
        for y in 0..20 {
            for x in 0..80 {
                let coord = GridCoord { x, y };
                match x {
                    10 => _ = grid.mark_occupied(coord),
                    40 => _ = grid.apply_occupied(coord, 0.2),
                    _ => _ = grid.mark_free(coord),
                }
            }
        }
        let at = |x: f64| Vec3::new(x + 0.05, 1.05, 0.0);
        let config = LikelihoodConfig::default();
        let off = LikelihoodField::from_occupancy(&grid, &config).unwrap();
        assert_relative_eq!(off.score(at(1.0)), 1.0, epsilon = 1e-9);
        // Without a position sigma the hedge is not an obstacle.
        assert_eq!(off.score(at(4.0)), 0.0);
        let field = LikelihoodField::from_occupancy(
            &grid,
            &LikelihoodConfig {
                uncertain_position_sigma_m: 1.0,
                ..config
            },
        )
        .unwrap();
        // The wall is as before.
        assert_relative_eq!(field.score(at(1.0)), 1.0, epsilon = 1e-9);
        assert_relative_eq!(field.score(at(1.2)), off.score(at(1.2)), epsilon = 1e-9);
        // The hedge peaks at 1 too and still scores 1.5 m off it, where a
        // certain obstacle's field has long ended.
        let widened = 0.2_f64.hypot(1.0);
        assert_relative_eq!(field.score(at(4.0)), 1.0, epsilon = 1e-9);
        let expected = (-(1.5_f64 * 1.5) / (2.0 * widened * widened)).exp();
        assert_relative_eq!(field.score(at(5.5)), expected, epsilon = 1e-9);
        assert_eq!(field.score(at(7.9)), 0.0);
    }

    #[test]
    fn surface_only_scores_the_facade_not_the_inside_of_a_building() {
        // A free street with a solid 3 x 3 m building in the middle.
        let mut grid = OccupancyGrid::new(100, 100, 0.1, Pose2d::IDENTITY).unwrap();
        for y in 0..100 {
            for x in 0..100 {
                let coord = GridCoord { x, y };
                if (35..65).contains(&x) && (35..65).contains(&y) {
                    grid.mark_occupied(coord);
                } else {
                    grid.mark_free(coord);
                }
            }
        }
        let inside = grid.grid_to_world(GridCoord { x: 50, y: 50 });
        let facade = grid.grid_to_world(GridCoord { x: 35, y: 50 });
        let filled = LikelihoodField::from_occupancy(&grid, &LikelihoodConfig::default()).unwrap();
        assert_relative_eq!(filled.score(inside), 1.0, epsilon = 1e-9);
        let surface = LikelihoodField::from_occupancy(
            &grid,
            &LikelihoodConfig {
                surface_only: true,
                ..LikelihoodConfig::default()
            },
        )
        .unwrap();
        assert_relative_eq!(surface.score(facade), 1.0, epsilon = 1e-9);
        assert_relative_eq!(surface.score(inside), 0.0, epsilon = 1e-9);
    }
}
