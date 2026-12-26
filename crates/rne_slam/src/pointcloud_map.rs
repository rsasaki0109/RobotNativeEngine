//! Localization of a level 3D LiDAR scan in a prior point-cloud map.
//!
//! [`PointCloudMap`] holds map points with their surface normals (for
//! example sampled from a city model's triangles, whose normals are exact)
//! behind a voxel index. [`PointCloudMap::match_scan`] aligns a scan taken
//! by a LiDAR held level (a gimballed or gravity-compensated sensor, or one
//! whose roll and pitch are corrected beforehand) by point-to-plane
//! Gauss–Newton over four degrees of freedom — position and yaw — with each
//! residual weighted by a Huber kernel, so returns off things that are not
//! in the map (people, vehicles, rain) lose their pull.
//!
//! The match reports its planar covariance from the inverse of the
//! Gauss–Newton information: a scan along a street whose facades are flat
//! constrains the position across the street but hardly along it, and the
//! covariance says so. Unlike a planar slice, a 3D scan also sees the
//! facades above the people on the sidewalk, setbacks, eaves and the
//! changing heights of the buildings along the street.

use crate::point_to_plane::VoxelPointIndex;
use rne_math::Vec3;
use rne_nav::Pose2d;
use serde::{Deserialize, Serialize};

/// Errors raised when building a [`PointCloudMap`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum PointCloudMapError {
    /// There were no points.
    #[error("the point-cloud map is empty")]
    Empty,
    /// Points and normals differ in number.
    #[error("the map has a different number of points and normals")]
    NormalLengthMismatch,
    /// A point, normal or the voxel size was not finite or a normal was zero.
    #[error("the map has a non-finite point, a zero normal or a bad voxel size")]
    NonFinite,
}

/// Tuning of [`PointCloudMap::match_scan`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PointCloudMatchConfig {
    /// Gauss–Newton iterations at most.
    pub max_iterations: usize,
    /// Scan points farther than this from their nearest map point are not
    /// used, meters.
    pub max_correspondence_distance_m: f64,
    /// Huber kernel threshold on the point-to-plane residual, meters.
    pub huber_m: f64,
    /// Fewest used points for a match.
    pub min_inliers: usize,
    /// Least share of the scan's points that must be used for a match.
    pub min_inlier_fraction: f64,
    /// The iteration stops once the step is below this, meters (and
    /// radians).
    pub step_tolerance: f64,
    /// Noise of one point-to-plane residual for the covariance, meters.
    /// Neighbouring points of a scan are not independent (the map and the
    /// surfaces have errors that span many of them), so this is larger than
    /// the range noise.
    pub point_sigma_m: f64,
    /// Floor on each planar position variance, m².
    pub min_position_variance_m2: f64,
    /// Cap on each planar position variance (a direction the scan does not
    /// constrain), m².
    pub max_position_variance_m2: f64,
    /// Floor on the yaw variance, rad².
    pub min_yaw_variance_rad2: f64,
    /// Solution remapping: where the scan constrains the weaker horizontal
    /// direction less than this share of the stronger one (the eigenvalues of
    /// the planar position information), the match keeps the start's position
    /// along it and reports `max_position_variance_m2` there. Along a tunnel
    /// or a corridor the walls pin the position across it and the few
    /// fittings on them barely along it; the fit still moves along it, and
    /// scan after scan those moves add up. Zero (off) by default.
    #[serde(default)]
    pub remap_weak_ratio: f64,
}

impl Default for PointCloudMatchConfig {
    fn default() -> Self {
        Self {
            max_iterations: 20,
            max_correspondence_distance_m: 1.0,
            huber_m: 0.1,
            min_inliers: 50,
            min_inlier_fraction: 0.3,
            step_tolerance: 1.0e-4,
            point_sigma_m: 0.1,
            min_position_variance_m2: 4.0e-4,
            max_position_variance_m2: 100.0,
            min_yaw_variance_rad2: 1.0e-5,
            remap_weak_ratio: 0.0,
        }
    }
}

/// The unit horizontal direction the planar block of the information `h`
/// constrains least, when its eigenvalue is below `ratio` of the larger one.
fn weak_horizontal_direction(h: &[[f64; 4]; 4], ratio: f64) -> Option<(f64, f64)> {
    let (a, b, d) = (h[0][0], h[0][1], h[1][1]);
    let mean = 0.5 * (a + d);
    let spread = (0.25 * (a - d) * (a - d) + b * b).sqrt();
    let (small, large) = (mean - spread, mean + spread);
    if large.is_nan() || large <= 0.0 || small >= ratio * large {
        return None;
    }
    // Eigenvector of the smaller eigenvalue.
    let (x, y) = if b.abs() > 1.0e-12 * large {
        (b, small - a)
    } else if a <= d {
        (1.0, 0.0)
    } else {
        (0.0, 1.0)
    };
    let norm = x.hypot(y);
    Some((x / norm, y / norm))
}

/// A scan's pose in the map.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PointCloudMatch {
    /// Planar pose of the sensor.
    pub pose: Pose2d,
    /// Height of the sensor, meters.
    pub z_m: f64,
    /// Planar position covariance, m².
    pub position_covariance_m2: [[f64; 2]; 2],
    /// Yaw variance, rad².
    pub yaw_variance_rad2: f64,
    /// Root-mean-square point-to-plane residual of the used points, meters.
    pub rmse_m: f64,
    /// Share of the scan's points that were used.
    pub inlier_fraction: f64,
    /// Share of the scan's points within twice the Huber threshold of a
    /// map surface: unlike the RMS residual, people and rain next to
    /// mapped surfaces do not lower it, so it judges the fit robustly.
    pub fit_fraction: f64,
    /// Whether the iteration converged.
    pub converged: bool,
    /// How far the map's own error may have put this match off
    /// ([`PointCloudMap::offset_error`]), when the caller worked it out:
    /// [`crate::HybridLocalizer`] allows for it. `None` from
    /// [`PointCloudMap::match_scan`].
    #[serde(default)]
    pub map_error: Option<MapOffsetError>,
}

/// How far a match may be off because the map's surfaces are
/// ([`PointCloudMap::offset_error`]).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MapOffsetError {
    /// Planar position covariance, m².
    pub position_covariance_m2: [[f64; 2]; 2],
    /// Yaw variance, rad².
    pub yaw_variance_rad2: f64,
}

/// Map points with normals, indexed for nearest-neighbour queries.
#[derive(Clone, Debug)]
pub struct PointCloudMap {
    index: VoxelPointIndex,
    normals: Vec<Vec3>,
    /// The surface each point belongs to; empty without [`Self::with_surfaces`].
    surfaces: Vec<u32>,
}

impl PointCloudMap {
    /// Builds a map from points and their unit (or any non-zero) normals.
    pub fn new(
        points: &[Vec3],
        normals: &[Vec3],
        voxel_size_m: f64,
    ) -> Result<Self, PointCloudMapError> {
        if points.is_empty() {
            return Err(PointCloudMapError::Empty);
        }
        if points.len() != normals.len() {
            return Err(PointCloudMapError::NormalLengthMismatch);
        }
        if !(voxel_size_m.is_finite() && voxel_size_m > 0.0)
            || points.iter().any(|p| !p.is_finite())
            || normals
                .iter()
                .any(|n| !n.is_finite() || n.length() < 1.0e-12)
        {
            return Err(PointCloudMapError::NonFinite);
        }
        Ok(Self {
            index: VoxelPointIndex::new(points, voxel_size_m),
            normals: normals.iter().map(|n| *n / n.length()).collect(),
            surfaces: Vec::new(),
        })
    }

    /// Names the surface each point belongs to, for [`Self::offset_error`]:
    /// points with the same number are off together (a wall of a city
    /// model), those with 0 are taken as exact (a survey's own returns).
    pub fn with_surfaces(mut self, surfaces: Vec<u32>) -> Result<Self, PointCloudMapError> {
        if surfaces.len() != self.normals.len() {
            return Err(PointCloudMapError::NormalLengthMismatch);
        }
        self.surfaces = surfaces;
        Ok(self)
    }

    /// How far `matched` may be off if every numbered surface of the map
    /// stands off its place along its normal, each by its own draw of
    /// standard deviation `sigma_m(surface)`: the draws carried through the match's
    /// normal equations to first order. A scan held by one wall takes that
    /// wall's error whole, one held by many averages theirs, and one held by
    /// exact points hardly feels the walls. Zero without
    /// [`Self::with_surfaces`]; `None` when the scan does not pin the pose.
    pub fn offset_error(
        &self,
        points_sensor: &[Vec3],
        matched: &PointCloudMatch,
        sigma_m: impl Fn(u32) -> f64,
        config: &PointCloudMatchConfig,
    ) -> Option<MapOffsetError> {
        let state = [
            matched.pose.x_m,
            matched.pose.y_m,
            matched.z_m,
            matched.pose.yaw_rad,
        ];
        // Per surface, the pull of a metre's offset on the pose.
        let mut pulls: std::collections::BTreeMap<u32, [f64; 4]> =
            std::collections::BTreeMap::new();
        let mut h = [[0.0; 4]; 4];
        for p in points_sensor {
            let Some((nearest, jacobian, _, weight)) = self.correspond(*p, state, config) else {
                continue;
            };
            for row in 0..4 {
                for col in 0..4 {
                    h[row][col] += weight * jacobian[row] * jacobian[col];
                }
            }
            if let Some(&surface) = self.surfaces.get(nearest).filter(|s| **s != 0) {
                let pull = pulls.entry(surface).or_default();
                for (sum, j) in pull.iter_mut().zip(jacobian) {
                    *sum += weight * j;
                }
            }
        }
        let scale = (0..4).map(|i| h[i][i]).fold(0.0, f64::max);
        for (i, row) in h.iter_mut().enumerate() {
            row[i] += 1.0e-6 * scale + 1.0e-9;
        }
        let (mut xx, mut xy, mut yy, mut yaw) = (0.0, 0.0, 0.0, 0.0);
        for (surface, pull) in pulls {
            let variance = sigma_m(surface).powi(2);
            let moved = solve4(h, pull)?;
            xx += variance * moved[0] * moved[0];
            xy += variance * moved[0] * moved[1];
            yy += variance * moved[1] * moved[1];
            yaw += variance * moved[3] * moved[3];
        }
        Some(MapOffsetError {
            position_covariance_m2: clamp_covariance(
                [[xx, xy], [xy, yy]],
                0.0,
                config.max_position_variance_m2,
            ),
            yaw_variance_rad2: yaw,
        })
    }

    /// How well a scan lies on the map at a pose, without moving it: the mean
    /// over its points of `exp(-r² / 2 width_m²)`, `r` being the distance to
    /// the nearest map point's surface. Points a few widths off count for
    /// nothing, so its peak is where most of the scan agrees, whatever stands
    /// beside the mapped surfaces.
    pub fn agreement(&self, points_sensor: &[Vec3], pose: Pose2d, z_m: f64, width_m: f64) -> f64 {
        let state = [pose.x_m, pose.y_m, z_m, pose.yaw_rad];
        let config = PointCloudMatchConfig::default();
        let sum: f64 = points_sensor
            .iter()
            .filter_map(|p| self.correspond(*p, state, &config))
            .map(|(_, _, r, _)| (-0.5 * (r / width_m).powi(2)).exp())
            .sum();
        sum / points_sensor.len().max(1) as f64
    }

    /// A scan point's nearest map point within reach, the residual's
    /// Jacobian over (x, y, z, yaw), the residual and its Huber weight.
    fn correspond(
        &self,
        p: Vec3,
        state: [f64; 4],
        config: &PointCloudMatchConfig,
    ) -> Option<(usize, [f64; 4], f64, f64)> {
        let (sin, cos) = state[3].sin_cos();
        // The rotated point relative to the sensor, and in the world.
        let rotated = Vec3::new(cos * p.x - sin * p.y, sin * p.x + cos * p.y, p.z);
        let world = rotated + Vec3::new(state[0], state[1], state[2]);
        let (nearest, distance) = self.index.nearest(world)?;
        if distance > config.max_correspondence_distance_m {
            return None;
        }
        let n = self.normals[nearest];
        let residual = n.dot(world - self.index.point(nearest));
        let weight = if residual.abs() <= config.huber_m {
            1.0
        } else {
            config.huber_m / residual.abs()
        };
        // d residual / d (x, y, z, yaw).
        let jacobian = [n.x, n.y, n.z, n.x * -rotated.y + n.y * rotated.x];
        Some((nearest, jacobian, residual, weight))
    }

    /// Number of map points.
    pub fn len(&self) -> usize {
        self.index.len()
    }

    /// Whether the map has no points (never, once built).
    pub fn is_empty(&self) -> bool {
        self.index.is_empty()
    }

    /// Aligns a scan, given in the level sensor frame (x forward, z up),
    /// starting from the sensor's planar pose `initial` at height `z_m`.
    /// Returns `None` when too few points find the map.
    pub fn match_scan(
        &self,
        points_sensor: &[Vec3],
        initial: Pose2d,
        z_m: f64,
        config: &PointCloudMatchConfig,
    ) -> Option<PointCloudMatch> {
        if points_sensor.is_empty() || !initial.x_m.is_finite() || !z_m.is_finite() {
            return None;
        }
        // State: x, y, z, yaw of the sensor.
        let mut state = [initial.x_m, initial.y_m, z_m, initial.yaw_rad];
        let mut converged = false;
        let mut last = None;
        for _ in 0..config.max_iterations {
            let normal = self.normal_equations(points_sensor, state, config)?;
            let (h, b, inliers, rmse, fits) = normal;
            last = Some((h, inliers, rmse, fits));
            // Levenberg damping relative to the information's scale keeps a
            // direction the scan does not constrain where it started.
            let scale = (0..4).map(|i| h[i][i]).fold(0.0, f64::max);
            let mut damped = h;
            for (i, row) in damped.iter_mut().enumerate() {
                row[i] += 1.0e-6 * scale + 1.0e-9;
            }
            let delta = solve4(damped, b)?;
            for (s, d) in state.iter_mut().zip(delta) {
                *s += d;
            }
            if delta.iter().all(|d| d.abs() <= config.step_tolerance) {
                converged = true;
                break;
            }
        }
        let (h, inliers, rmse, fits) = last?;
        let fraction = inliers as f64 / points_sensor.len() as f64;
        if inliers < config.min_inliers || fraction < config.min_inlier_fraction {
            return None;
        }
        let weak = (config.remap_weak_ratio > 0.0)
            .then(|| weak_horizontal_direction(&h, config.remap_weak_ratio))
            .flatten();
        if let Some((wx, wy)) = weak {
            let along = (state[0] - initial.x_m) * wx + (state[1] - initial.y_m) * wy;
            state[0] -= along * wx;
            state[1] -= along * wy;
        }
        // Covariance from the inverse information, in the world frame.
        let sigma2 = config.point_sigma_m * config.point_sigma_m;
        let mut damped = h;
        for (i, row) in damped.iter_mut().enumerate() {
            row[i] += 1.0e-9;
        }
        let columns = [0, 1, 2, 3].map(|k| {
            let mut e = [0.0; 4];
            e[k] = 1.0;
            solve4(damped, e)
        });
        let [Some(c0), Some(c1), _, Some(c3)] = columns else {
            return None;
        };
        let (lo, hi) = (
            config.min_position_variance_m2,
            config.max_position_variance_m2,
        );
        let mut position_covariance_m2 = clamp_covariance(
            [
                [sigma2 * c0[0], sigma2 * c1[0]],
                [sigma2 * c0[1], sigma2 * c1[1]],
            ],
            lo,
            hi,
        );
        if let Some((wx, wy)) = weak {
            // Raise the variance along the dropped direction to the cap.
            let c = position_covariance_m2;
            let along = wx * (c[0][0] * wx + c[0][1] * wy) + wy * (c[1][0] * wx + c[1][1] * wy);
            let extra = (hi - along).max(0.0);
            position_covariance_m2 = [
                [c[0][0] + extra * wx * wx, c[0][1] + extra * wx * wy],
                [c[1][0] + extra * wx * wy, c[1][1] + extra * wy * wy],
            ];
        }
        Some(PointCloudMatch {
            pose: Pose2d::new(state[0], state[1], rne_nav::wrap_angle(state[3])),
            z_m: state[2],
            position_covariance_m2,
            yaw_variance_rad2: (sigma2 * c3[3]).max(config.min_yaw_variance_rad2),
            rmse_m: rmse,
            inlier_fraction: fraction,
            fit_fraction: fits as f64 / points_sensor.len() as f64,
            map_error: None,
            converged,
        })
    }

    /// Huber-weighted Gauss–Newton normal equations at `state`: information,
    /// right-hand side, inliers, residual RMS and the points that fit.
    #[allow(clippy::type_complexity)]
    fn normal_equations(
        &self,
        points_sensor: &[Vec3],
        state: [f64; 4],
        config: &PointCloudMatchConfig,
    ) -> Option<([[f64; 4]; 4], [f64; 4], usize, f64, usize)> {
        let mut h = [[0.0; 4]; 4];
        let mut b = [0.0; 4];
        let (mut inliers, mut squared, mut fits) = (0_usize, 0.0, 0_usize);
        for p in points_sensor {
            let Some((_, jacobian, residual, weight)) = self.correspond(*p, state, config) else {
                continue;
            };
            for row in 0..4 {
                for col in 0..4 {
                    h[row][col] += weight * jacobian[row] * jacobian[col];
                }
                b[row] -= weight * jacobian[row] * residual;
            }
            inliers += 1;
            squared += residual * residual;
            if residual.abs() <= 2.0 * config.huber_m {
                fits += 1;
            }
        }
        (inliers > 0).then(|| (h, b, inliers, (squared / inliers as f64).sqrt(), fits))
    }
}

/// Clamps a symmetric 2x2 covariance's eigenvalues to `[lo, hi]`.
fn clamp_covariance(c: [[f64; 2]; 2], lo: f64, hi: f64) -> [[f64; 2]; 2] {
    let [[a, b0], [b1, d]] = c;
    let b = 0.5 * (b0 + b1);
    let mean = 0.5 * (a + d);
    let spread = (0.25 * (a - d) * (a - d) + b * b).sqrt();
    let (l1, l2) = ((mean + spread).clamp(lo, hi), (mean - spread).clamp(lo, hi));
    let angle = 0.5 * (2.0 * b).atan2(a - d);
    let (s, c) = angle.sin_cos();
    [
        [l1 * c * c + l2 * s * s, (l1 - l2) * s * c],
        [(l1 - l2) * s * c, l1 * s * s + l2 * c * c],
    ]
}

/// Solves a 4x4 linear system by Gaussian elimination with partial pivoting.
fn solve4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let pivot = (col..4).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1.0e-15 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        let (pivot_row, pivot_b) = (a[col], b[col]);
        for (row, rhs) in a.iter_mut().zip(b.iter_mut()).skip(col + 1) {
            let f = row[col] / pivot_row[col];
            for (value, p) in row.iter_mut().zip(pivot_row).skip(col) {
                *value -= f * p;
            }
            *rhs -= f * pivot_b;
        }
    }
    let mut x = [0.0; 4];
    for row in (0..4).rev() {
        let sum: f64 = (row + 1..4).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - sum) / a[row][row];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A street 12 m wide along x with flat facades 15 m tall, a ground, and
    /// (optionally) a building that stands 2 m out into the street beyond
    /// x = 10 m on the north side.
    fn street(corner: bool) -> (Vec<Vec3>, Vec<Vec3>) {
        let (mut points, mut normals) = (Vec::new(), Vec::new());
        let step = 0.25;
        let mut x = -40.0;
        while x <= 40.0 {
            let mut z = 0.0;
            while z <= 15.0 {
                for (y, ny) in [(6.0, -1.0), (-6.0, 1.0)] {
                    // The corner: the north facade steps out 2 m beyond x = 10.
                    let y = if corner && y > 0.0 && x > 10.0 {
                        4.0
                    } else {
                        y
                    };
                    points.push(Vec3::new(x, y, z));
                    normals.push(Vec3::new(0.0, ny, 0.0));
                }
                z += step;
            }
            let mut y = -6.0;
            while y <= 6.0 {
                points.push(Vec3::new(x, y, 0.0));
                normals.push(Vec3::Z);
                y += step;
            }
            x += step;
        }
        if corner {
            let mut z = 0.0;
            while z <= 15.0 {
                let mut y = 4.0;
                while y <= 6.0 {
                    points.push(Vec3::new(10.0, y, z));
                    normals.push(Vec3::new(-1.0, 0.0, 0.0));
                    y += step;
                }
                z += step;
            }
        }
        (points, normals)
    }

    /// A scan of the same street from `(x, y, z)` with yaw 0: rings at
    /// -15..15 degrees, rays every 2 degrees, hitting the planes analytically.
    fn scan(corner: bool, x0: f64, y0: f64, z0: f64) -> Vec<Vec3> {
        let mut out = Vec::new();
        for ring in 0..16 {
            let el = (-15.0 + 2.0 * f64::from(ring)).to_radians();
            for k in 0..180 {
                let az = (2.0 * f64::from(k)).to_radians();
                let d = Vec3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin());
                let mut best = f64::INFINITY;
                // Facades.
                for y in [6.0, -6.0, 4.0] {
                    if d.y.abs() > 1e-9 {
                        let t = (y - y0) / d.y;
                        let px = x0 + t * d.x;
                        let on = if y == 4.0 {
                            corner && px > 10.0
                        } else if y == 6.0 {
                            !(corner && px > 10.0)
                        } else {
                            true
                        };
                        if t > 0.0 && on && (0.0..=15.0).contains(&(z0 + t * d.z)) {
                            best = best.min(t);
                        }
                    }
                }
                if corner && d.x.abs() > 1e-9 {
                    let t = (10.0 - x0) / d.x;
                    let py = y0 + t * d.y;
                    if t > 0.0
                        && (4.0..=6.0).contains(&py)
                        && (0.0..=15.0).contains(&(z0 + t * d.z))
                    {
                        best = best.min(t);
                    }
                }
                if d.z < 0.0 {
                    best = best.min(-z0 / d.z);
                }
                if best < 40.0 {
                    out.push(d * best);
                }
            }
        }
        out
    }

    #[test]
    fn agreement_peaks_at_the_truth_beside_clutter() {
        let (points, normals) = street(true);
        let map = PointCloudMap::new(&points, &normals, 1.0).unwrap();
        let mut seen = scan(true, 0.0, 0.0, 1.0);
        // A fence half a metre before the south wall, on the south side only.
        let fence: Vec<Vec3> = seen
            .iter()
            .filter(|p| p.y < -5.9)
            .map(|p| *p + Vec3::new(0.0, 0.5, 0.0))
            .collect();
        seen.extend(fence);
        let at = |y: f64| map.agreement(&seen, Pose2d::new(0.0, y, 0.0), 1.0, 0.1);
        assert!(at(0.0) > at(0.1) && at(0.0) > at(-0.1) && at(0.0) > at(-0.5));
    }

    #[test]
    fn walls_off_their_place_move_a_match_by_the_error_foretold() {
        let (points, normals) = street(true);
        // The south wall, the two north ones and the one across; the ground
        // is exact.
        let surfaces: Vec<u32> = points
            .iter()
            .zip(&normals)
            .map(|(p, n)| match (n.x < -0.5, n.y) {
                (true, _) => 4,
                (_, y) if y > 0.5 => 1,
                (_, y) if y < -0.5 => 2 + u32::from(p.x > 10.0),
                _ => 0,
            })
            .collect();
        let config = PointCloudMatchConfig {
            huber_m: 1.0,
            ..PointCloudMatchConfig::default()
        };
        let seen = scan(true, 0.0, 0.0, 1.0);
        let start = Pose2d::new(0.0, 0.0, 0.0);
        let matched_with = |offsets: [f64; 5]| {
            let moved: Vec<Vec3> = points
                .iter()
                .zip(&normals)
                .zip(&surfaces)
                .map(|((p, n), s)| *p + *n * offsets[*s as usize])
                .collect();
            let map = PointCloudMap::new(&moved, &normals, 1.0).unwrap();
            map.match_scan(&seen, start, 1.0, &config).unwrap()
        };
        let still = matched_with([0.0; 5]);
        // Each wall alone, 0.1 m off: the sum of the squares is foretold.
        let (mut xx, mut yy) = (0.0, 0.0);
        for wall in 1..5 {
            let mut offsets = [0.0; 5];
            offsets[wall] = 0.1;
            let m = matched_with(offsets);
            xx += (m.pose.x_m - still.pose.x_m).powi(2);
            yy += (m.pose.y_m - still.pose.y_m).powi(2);
        }
        let map = PointCloudMap::new(&points, &normals, 1.0).unwrap();
        let exact = map.offset_error(&seen, &still, |_| 0.1, &config).unwrap();
        assert_eq!(exact.position_covariance_m2, [[0.0; 2]; 2]);
        let map = map.with_surfaces(surfaces).unwrap();
        let told = map.offset_error(&seen, &still, |_| 0.1, &config).unwrap();
        let [[a, _], [_, d]] = told.position_covariance_m2;
        assert!((a.sqrt() / xx.sqrt() - 1.0).abs() < 0.2, "{a} {xx}");
        assert!((d.sqrt() / yy.sqrt() - 1.0).abs() < 0.2, "{d} {yy}");
        assert!(map.with_surfaces(vec![0]).is_err());
    }

    #[test]
    fn a_scan_is_found_from_a_nearby_start() {
        let (points, normals) = street(true);
        let map = PointCloudMap::new(&points, &normals, 1.0).unwrap();
        let points = scan(true, 2.0, -1.0, 0.6);
        let m = map
            .match_scan(
                &points,
                Pose2d::new(2.4, -0.7, 0.03),
                0.7,
                &PointCloudMatchConfig::default(),
            )
            .unwrap();
        assert!(m.converged);
        assert!((m.pose.x_m - 2.0).abs() < 0.05, "{m:?}");
        assert!((m.pose.y_m + 1.0).abs() < 0.05, "{m:?}");
        assert!(m.pose.yaw_rad.abs() < 0.005, "{m:?}");
        assert!((m.z_m - 0.6).abs() < 0.05, "{m:?}");
        assert!(m.inlier_fraction > 0.9 && m.fit_fraction > 0.9, "{m:?}");
    }

    #[test]
    fn a_featureless_street_is_loose_along_it_and_tight_across_it() {
        let config = PointCloudMatchConfig::default();
        let (points, normals) = street(false);
        let map = PointCloudMap::new(&points, &normals, 1.0).unwrap();
        let m = map
            .match_scan(
                &scan(false, 0.0, 0.0, 0.6),
                Pose2d::new(0.0, 0.2, 0.0),
                0.6,
                &config,
            )
            .unwrap();
        let [[xx, _], [_, yy]] = m.position_covariance_m2;
        assert!(xx >= 0.99 * config.max_position_variance_m2, "{m:?}");
        assert!(yy < 1.0e-3, "{m:?}");
        // The corner pins it along the street too.
        let (points, normals) = street(true);
        let map = PointCloudMap::new(&points, &normals, 1.0).unwrap();
        let m = map
            .match_scan(
                &scan(true, 0.0, 0.0, 0.6),
                Pose2d::new(0.2, 0.2, 0.0),
                0.6,
                &config,
            )
            .unwrap();
        let [[xx, _], [_, yy]] = m.position_covariance_m2;
        assert!(xx < 1.0e-2 && yy < 1.0e-3, "{m:?}");
        assert!((m.pose.x_m).abs() < 0.05, "{m:?}");
    }

    #[test]
    fn remapping_keeps_the_start_along_a_weakly_pinned_street() {
        // The corner pins the street along it, weakly next to the facades;
        // with remapping the match keeps the start's position along it.
        let (points, normals) = street(true);
        let map = PointCloudMap::new(&points, &normals, 1.0).unwrap();
        let config = PointCloudMatchConfig {
            remap_weak_ratio: 0.9,
            ..PointCloudMatchConfig::default()
        };
        let m = map
            .match_scan(
                &scan(true, 0.0, 0.0, 0.6),
                Pose2d::new(0.2, 0.2, 0.0),
                0.6,
                &config,
            )
            .unwrap();
        let [[xx, _], [_, yy]] = m.position_covariance_m2;
        assert!((m.pose.x_m - 0.2).abs() < 1.0e-6, "{m:?}");
        assert!(m.pose.y_m.abs() < 0.05, "{m:?}");
        assert!(xx >= 0.99 * config.max_position_variance_m2, "{m:?}");
        assert!(yy < 1.0e-3, "{m:?}");
        // The weak direction is reported only below the ratio.
        assert!(
            weak_horizontal_direction(
                &[
                    [1.0, 0.0, 0.0, 0.0],
                    [0.0, 100.0, 0.0, 0.0],
                    [0.0; 4],
                    [0.0; 4]
                ],
                0.05
            ) == Some((1.0, 0.0))
        );
        assert!(weak_horizontal_direction(
            &[
                [50.0, 0.0, 0.0, 0.0],
                [0.0, 100.0, 0.0, 0.0],
                [0.0; 4],
                [0.0; 4]
            ],
            0.05
        )
        .is_none());
    }

    #[test]
    fn people_in_the_scan_do_not_pull_the_match() {
        let (points, normals) = street(true);
        let map = PointCloudMap::new(&points, &normals, 1.0).unwrap();
        let mut points = scan(true, 2.0, -1.0, 0.6);
        // A crowd standing 1.5-3 m around the sensor, 1.7 m tall.
        for k in 0..12 {
            let a = f64::from(k) * 0.5;
            for z in 0..17 {
                points.push(Vec3::new(
                    (1.5 + 0.1 * f64::from(k)) * a.cos(),
                    (1.5 + 0.1 * f64::from(k)) * a.sin(),
                    -0.6 + 0.1 * f64::from(z),
                ));
            }
        }
        let m = map
            .match_scan(
                &points,
                Pose2d::new(2.3, -0.8, 0.0),
                0.6,
                &PointCloudMatchConfig::default(),
            )
            .unwrap();
        assert!((m.pose.x_m - 2.0).abs() < 0.05, "{m:?}");
        assert!((m.pose.y_m + 1.0).abs() < 0.05, "{m:?}");
    }

    #[test]
    fn bad_maps_are_refused() {
        assert_eq!(
            PointCloudMap::new(&[], &[], 1.0).unwrap_err(),
            PointCloudMapError::Empty
        );
        assert_eq!(
            PointCloudMap::new(&[Vec3::ZERO], &[], 1.0).unwrap_err(),
            PointCloudMapError::NormalLengthMismatch
        );
        assert_eq!(
            PointCloudMap::new(&[Vec3::ZERO], &[Vec3::ZERO], 1.0).unwrap_err(),
            PointCloudMapError::NonFinite
        );
    }
}
