//! Finding its place where there are no walls: the ground a frame shows is laid on the ground mapped
//! before, whose slopes, banks and rocks tell where it is.

use crate::sight::solve;
use rne_math::Vec3;
use rne_nav::Pose2d;

/// Fewest points on known ground from which a frame is laid on the map.
const LEAST_POINTS: usize = 150;
/// Points further away tell little, in metres.
const NEAR_M: f64 = 4.0;
/// Standard deviation of a height measured below the LiDAR, and what each metre away adds.
const SIGMA_M: [f64; 2] = [0.01, 0.015];
/// A point further off the known ground than this belongs to something else, and what each unit of
/// the ground's rise there adds, in metres.
const OFF_M: [f64; 2] = [0.05, 0.05];
/// Steeper ground, as the side of a tree, looks different from every place.
const STEEPEST: f64 = 1.5;
/// How strongly the lean is held to the IMU's, the place and the heading to the odometry's from one
/// frame to the next, against one point below the LiDAR.
const HOLD: [f64; 3] = [20.0, 25.0, 30.0];
const ROUNDS: usize = 2;

/// The known ground at a place: its height, and its rise along x and y.
#[derive(Clone, Copy, Debug)]
pub struct Known {
    /// Height, in metres.
    pub height_m: f64,
    /// Rise over run along x and y.
    pub rise: [f64; 2],
}

/// How a frame has to move to lie on the map.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shift {
    /// Up at the robot, in metres, and up per metre along x and y.
    pub plane: [f64; 3],
    /// Along x and y, in metres.
    pub way_m: [f64; 2],
    /// To the left about the robot, in radians.
    pub turn_rad: f64,
}

impl Shift {
    /// It lies on it already.
    pub const NONE: Self = Self {
        plane: [0.0; 3],
        way_m: [0.0; 2],
        turn_rad: 0.0,
    };

    /// `point` of the frame on the map, seen from `here`.
    pub fn apply(&self, here: Pose2d, point: Vec3) -> Vec3 {
        let (x, y) = (point.x - here.x_m, point.y - here.y_m);
        let (sin, cos) = self.turn_rad.sin_cos();
        let [up, along, across] = self.plane;
        Vec3::new(
            here.x_m + self.way_m[0] + cos * x - sin * y,
            here.y_m + self.way_m[1] + sin * x + cos * y,
            point.z + up + along * x + across * y,
        )
    }

    /// The same as a motion of the map's plane.
    pub fn on_plane(&self, here: Pose2d) -> Pose2d {
        let origin = self.apply(here, Vec3::ZERO);
        Pose2d::new(origin.x, origin.y, self.turn_rad)
    }
}

/// How to move `points`, seen from `here`, so that they lie on the ground that `known` tells: least
/// squares over the rise at each. `None` where too little is known.
pub fn lay(points: &[Vec3], here: Pose2d, known: &impl Fn(Vec3) -> Option<Known>) -> Option<Shift> {
    let mut shift = Shift::NONE;
    for _ in 0..ROUNDS {
        let (mut a, mut b, mut n) = ([[0.0; 6]; 6], [0.0; 6], 0);
        for point in points {
            let at = shift.apply(here, *point);
            let (x, y) = (at.x - here.x_m, at.y - here.y_m);
            let range_m = x.hypot(y);
            if range_m > NEAR_M {
                continue;
            }
            let Some(ground) = known(at) else {
                continue;
            };
            let [rise_x, rise_y] = ground.rise;
            let rise = rise_x.hypot(rise_y);
            let off = ground.height_m - at.z;
            if rise > STEEPEST || off.abs() > OFF_M[0] + OFF_M[1] * rise {
                continue;
            }
            let row = [1.0, x, y, -rise_x, -rise_y, rise_x * y - rise_y * x];
            let sigma = SIGMA_M[0] + SIGMA_M[1] * range_m;
            let weight = (SIGMA_M[0] / sigma).powi(2) / (1.0 + rise * rise);
            for (a, (b, left)) in a.iter_mut().zip(b.iter_mut().zip(row)) {
                for (a, right) in a.iter_mut().zip(row) {
                    *a += weight * left * right;
                }
                *b += weight * left * off;
            }
            n += 1;
        }
        if n < LEAST_POINTS {
            return None;
        }
        let done = [
            shift.plane[1],
            shift.plane[2],
            shift.way_m[0],
            shift.way_m[1],
            shift.turn_rad,
        ];
        let holds = [HOLD[0], HOLD[0], HOLD[1], HOLD[1], HOLD[2]];
        for (i, (hold, done)) in holds.into_iter().zip(done).enumerate() {
            a[i + 1][i + 1] += hold;
            b[i + 1] -= hold * done;
        }
        let [up, along, across, x, y, turn] = solve(a, b)?;
        shift.plane = [
            shift.plane[0] + up,
            shift.plane[1] + along,
            shift.plane[2] + across,
        ];
        shift.way_m = [shift.way_m[0] + x, shift.way_m[1] + y];
        shift.turn_rad += turn;
    }
    Some(shift)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rolling ground.
    fn ground(at: Vec3) -> Option<Known> {
        let (sin_x, cos_x) = (1.3 * at.x).sin_cos();
        let (sin_y, cos_y) = (0.9 * at.y + 0.4).sin_cos();
        Some(Known {
            height_m: 0.2 * sin_x * cos_y,
            rise: [0.26 * cos_x * cos_y, -0.18 * sin_x * sin_y],
        })
    }

    /// What is seen from `here` of it by a robot that takes itself to be off by `slip`.
    fn seen(here: Pose2d, slip: Shift) -> Vec<Vec3> {
        (0..2500)
            .map(|i| {
                let [x, y] = [i % 50, i / 50].map(|k| f64::from(k) * 0.1 - 2.45);
                let at = Vec3::new(here.x_m + x, here.y_m + y, 0.0);
                let height_m = ground(at).unwrap().height_m;
                slip.apply(here, Vec3::new(at.x, at.y, height_m))
            })
            .collect()
    }

    #[test]
    fn the_rolling_of_the_ground_tells_the_place() {
        let here = Pose2d::new(0.7, -0.3, 0.4);
        let slip = Shift {
            plane: [0.02, 0.0, 0.0],
            way_m: [0.03, -0.02],
            turn_rad: 0.01,
        };
        let found = lay(&seen(here, slip), here, &ground).unwrap();
        for i in 0..2 {
            let left_m = found.way_m[i] + slip.way_m[i];
            assert!(left_m.abs() < 0.005, "{found:?}");
        }
        assert!((found.turn_rad + slip.turn_rad).abs() < 0.002, "{found:?}");
        assert!((found.plane[0] + slip.plane[0]).abs() < 0.005, "{found:?}");
    }

    #[test]
    fn level_ground_tells_the_height_alone() {
        let here = Pose2d::new(0.0, 0.0, 0.0);
        let flat = |_| {
            Some(Known {
                height_m: 0.0,
                rise: [0.0; 2],
            })
        };
        let points: Vec<_> = seen(here, Shift::NONE)
            .into_iter()
            .map(|at| Vec3::new(at.x, at.y, 0.03))
            .collect();
        let found = lay(&points, here, &flat).unwrap();
        assert!((found.plane[0] + 0.03).abs() < 1.0e-6);
        assert_eq!((found.way_m, found.turn_rad), ([0.0; 2], 0.0));
        assert_eq!(lay(&points[..20], here, &flat), None);
    }
}
