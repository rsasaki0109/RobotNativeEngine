//! How well a robot could localize along a route, for exploration that keeps
//! a camera-based estimator tracking (`docs/PLAN_ACTIVE_SLAM.md` P4).
//!
//! A camera loses track where it sees nothing to match: a bare wall, an
//! empty hall. [`Localizability`] scores a pose for that; the caller
//! supplies it (a texture map the camera has built, a localizer's
//! covariance). [`blind_length_m`] walks a route with the heading a
//! forward-facing camera would have and sums the stretches that score
//! below [`LocalizabilityConfig::min_score`]; [`crate::Explorer`] charges
//! those metres against a frontier's utility.

use rne_math::Vec3;
use rne_nav::Pose2d;

/// How well the robot could localize at a pose: 0 for not at all, 1 or more
/// for well. The scale is the implementer's; only
/// [`LocalizabilityConfig::min_score`] gives it meaning.
pub trait Localizability {
    /// The score at `pose`, in the grid's (map) frame.
    fn at(&self, pose: Pose2d) -> f64;
}

/// Settings for localizability-aware exploration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LocalizabilityConfig {
    /// Poses scoring below this count as blind.
    pub min_score: f64,
    /// Metres of driving one blind metre is worth in a frontier's utility
    /// (with [`crate::ScorePolicy::NearestFrontier`], a blind metre then
    /// counts as `1 + blind_weight` metres of path).
    pub blind_weight: f64,
    /// Spacing of the poses scored along a route.
    pub step_m: f64,
}

impl Default for LocalizabilityConfig {
    fn default() -> Self {
        Self {
            min_score: 0.5,
            blind_weight: 3.0,
            step_m: 0.25,
        }
    }
}

/// Length of `route` (world points from the robot to the goal) on which a
/// camera looking along the direction of travel scores below the minimum,
/// plus one step if the `goal` pose itself does.
pub fn blind_length_m(
    route: &[Vec3],
    goal: Pose2d,
    model: &dyn Localizability,
    config: &LocalizabilityConfig,
) -> f64 {
    let step = config.step_m.max(1.0e-3);
    let mut blind = 0.0;
    for pair in route.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let (dx, dy) = (b.x - a.x, b.y - a.y);
        let length = dx.hypot(dy);
        if length <= 0.0 {
            continue;
        }
        let yaw = dy.atan2(dx);
        let samples = (length / step).ceil().max(1.0) as usize;
        let each = length / samples as f64;
        for i in 0..samples {
            let t = (i as f64 + 0.5) / samples as f64;
            let pose = Pose2d::new(a.x + t * dx, a.y + t * dy, yaw);
            if model.at(pose) < config.min_score {
                blind += each;
            }
        }
    }
    if model.at(goal) < config.min_score {
        blind += step;
    }
    blind
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Blind wherever x > 2.
    struct BareEast;
    impl Localizability for BareEast {
        fn at(&self, pose: Pose2d) -> f64 {
            if pose.x_m > 2.0 {
                0.0
            } else {
                1.0
            }
        }
    }

    #[test]
    fn counts_the_blind_stretch_of_a_route() {
        let route = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
            Vec3::new(4.0, 1.0, 0.0),
        ];
        let config = LocalizabilityConfig::default();
        let blind = blind_length_m(&route, Pose2d::new(4.0, 1.0, 0.0), &BareEast, &config);
        // 2 m along x, the 1 m north leg, and one step for the goal.
        assert!((blind - 3.25).abs() < 1.0e-9, "{blind}");
        let seen = blind_length_m(&route[..1], Pose2d::new(0.0, 0.0, 0.0), &BareEast, &config);
        assert_eq!(seen, 0.0);
    }
}
