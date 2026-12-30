//! Finding its place where there are no walls: the ground a frame shows is laid on the ground mapped
//! before, whose slopes, banks and rocks tell where it is.

use crate::sight::solve;
use rne_math::Vec3;
use rne_nav::Pose2d;
use std::collections::BTreeMap;

/// Fewest points on known ground from which a frame is laid on the map.
const LEAST_POINTS: usize = 150;
/// Points further away tell little, in metres.
const NEAR_M: f64 = 4.0;
/// Standard deviation of a height measured below the LiDAR, and what each metre away adds.
const SIGMA_M: [f64; 2] = [0.01, 0.015];
/// A point further off the known ground than this belongs to something else, and what each unit of
/// the ground's rise there adds, in metres: beside a step a little aside is much higher.
const OFF_M: [f64; 2] = [0.05, 0.2];
/// Steeper ground, as the side of a tree, looks different from every place. The side of a step too
/// high for it is not: that tells it that it does not get on.
const STEEPEST: f64 = 3.0;
/// How strongly the lean is held to the IMU's, the place and the heading to the odometry's from one
/// frame to the next, against one point below the LiDAR. Held up by a step its feet slip, and the
/// odometry goes on: then the ground has to outweigh it.
const HOLD: [f64; 3] = [20.0, 8.0, 30.0];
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

/// A search around a place: how far to each side, in metres, and in radians, and in what steps.
type Around = ([f64; 2], [f64; 2]);
/// After a fall it searches this far around the place of the fall, and then closer around so many
/// of the best places that lie apart. How it turned the gyro knows well.
const SEARCH: Around = ([3.0, 0.0], [0.12, 0.05]);
/// At first it goes by one in so many of the points.
const FEW: usize = 3;
const PLACES: usize = 12;
const APART_M: f64 = 0.25;
const CLOSER: Around = ([0.1, 0.02], [0.05, 0.02]);
const CLOSEST: Around = ([0.04, 0.01], [0.02, 0.01]);
/// The gyro knows how it turned: 0.02 radians off that count as so far off, in metres, and twice as
/// many four times as much. So does its place, for each time as far as it may be off.
const TURNED_M: f64 = 0.0005;
/// It searches so many times as far as its place may be off, at most.
const REACH: f64 = 3.0;
/// It goes by one point for each such square of ground, in metres.
const SEARCH_CELL_M: f64 = 0.05;
/// Heights in it further apart than this are of a side of something, in metres.
const EVEN_M: f64 = 0.09;
/// And this far apart they are of the side of a thing that stands there, which tells more than
/// ground does, and from further away.
const SIDE_M: f64 = 0.15;
const SIDE_NEAR_M: f64 = 6.0;
/// So many of the squares are enough, of the ground and of sides.
const SEARCH_POINTS: usize = 600;
const SIDE_POINTS: usize = 200;
/// A side where the map has even ground counts as so far off, in metres.
const NO_SIDE_M: f64 = 0.06;
/// A point counts as no further off than this, in metres, and one on ground not known as so far off.
pub const MOST_OFF_M: f64 = 0.1;
/// It has often turned towards ground it never saw.
const NOT_KNOWN_M: f64 = 0.012;
/// How far off its lean may be when it stands up, in radians.
const MOST_LEAN: f64 = 0.04;
/// The fewest points that must be on known ground.
const LEAST_KNOWN: usize = 40;

/// Where [`find`] found the robot.
#[derive(Clone, Copy, Debug)]
pub struct Found {
    /// Its place on the map.
    pub pose: Pose2d,
    /// How much higher the ground is there than it seemed: at the robot, in metres, and per metre
    /// ahead of it and to its left, by which its lean is off.
    pub plane: [f64; 3],
    /// The share of what it saw that is on known ground there.
    pub known: f64,
    /// How far off what it saw is there on average, in metres, and how far where it took itself to be.
    pub off_m: [f64; 2],
}

/// Where a robot that takes itself to be at `near`, and may be off by `off_m`, is, from what it has
/// seen all around: the place near there where `points`, in its own level frame, fit best on the
/// ground of the given height, and on what stands there with steep sides. The further from `near`,
/// the better they must fit.
pub fn find(
    points: &[Vec3],
    (near, off_m): (Pose2d, f64),
    height_m: &impl Fn(Vec3) -> Option<f64>,
    is_side: &impl Fn(Vec3) -> Option<bool>,
) -> Option<Found> {
    let [points, sides] = squares(points);
    if points.len() < LEAST_POINTS {
        return None;
    }
    let mut offs = Vec::with_capacity(points.len());
    // How badly the points fit at a place, and how much higher the ground is there.
    let mut fit = |at: Pose2d, every: usize| {
        offs.clear();
        let points = points.iter().step_by(every);
        let sides = sides.iter().step_by(every);
        let count = points.len();
        offs.extend(points.filter_map(|point| {
            let on_map = at.transform_point(Vec3::new(point.x, point.y, 0.0));
            height_m(on_map).map(|height_m| (*point, height_m - point.z))
        }));
        if offs.len() * every < LEAST_KNOWN {
            return None;
        }
        let plane = plane_through(&mut offs);
        let not_known = (count - offs.len()) as f64 * NOT_KNOWN_M;
        let off = |(point, off): &(Vec3, f64)| (off - on(plane, *point)).abs().min(MOST_OFF_M);
        let side = |point: &Vec3| {
            let on_map = at.transform_point(Vec3::new(point.x, point.y, 0.0));
            is_side(on_map).map_or(NOT_KNOWN_M, |is| if is { 0.0 } else { NO_SIDE_M })
        };
        let sum = not_known + offs.iter().map(off).sum::<f64>();
        let known = offs.len() as f64 / count as f64;
        let all = (count + sides.len()) as f64;
        let turned = ((at.yaw_rad - near.yaw_rad) / 0.02).powi(2) * TURNED_M;
        let slid_m2 = (at.x_m - near.x_m).powi(2) + (at.y_m - near.y_m).powi(2);
        let slid = slid_m2 / (off_m * off_m) * TURNED_M;
        Some((
            turned + slid + (sum + sides.map(side).sum::<f64>()) / all,
            at,
            plane,
            known,
        ))
    };
    let mut around = |middle: Pose2d, (reach, step): Around, every: usize| {
        let mut fits = Vec::new();
        let [ways, turns] = std::array::from_fn(|i| (reach[i] / step[i]).round() as i32);
        for turn in -turns..=turns {
            for x in -ways..=ways {
                for y in -ways..=ways {
                    let at = Pose2d::new(
                        middle.x_m + f64::from(x) * step[0],
                        middle.y_m + f64::from(y) * step[0],
                        middle.yaw_rad + f64::from(turn) * step[1],
                    );
                    fits.extend(fit(at, every));
                }
            }
        }
        fits.sort_by(|a, b| a.0.total_cmp(&b.0));
        fits
    };
    let mut search = SEARCH;
    search.0[0] = search.0[0].min(REACH * off_m).max(4.0 * search.1[0]);
    let mut places: Vec<Pose2d> = Vec::new();
    for (_, at, ..) in around(near, search, FEW) {
        let is_other = |place: &Pose2d| (place.x_m - at.x_m).hypot(place.y_m - at.y_m) > APART_M;
        if places.len() < PLACES && places.iter().all(is_other) {
            places.push(at);
        }
    }
    let mut close = |place: Pose2d| {
        let (_, closer, ..) = around(place, CLOSER, 1).into_iter().next()?;
        around(closer, CLOSEST, 1).into_iter().next()
    };
    let here_m = close(near).map_or(MOST_OFF_M, |(off_m, ..)| off_m);
    let (off_m, pose, plane, known) = places
        .into_iter()
        .filter_map(close)
        .min_by(|a, b| a.0.total_cmp(&b.0))?;
    Some(Found {
        pose,
        plane,
        known,
        off_m: [off_m, here_m],
    })
}

/// What `points` show, one point for each [`SEARCH_CELL_M`] of the ground, however many fell there:
/// even ground, and the sides of trees, rocks and hedges.
fn squares(points: &[Vec3]) -> [Vec<Vec3>; 2] {
    let mut cells = BTreeMap::<[i32; 2], (Vec3, f64, [f64; 2])>::new();
    for point in points {
        if point.x.hypot(point.y) > SIDE_NEAR_M {
            continue;
        }
        let cell = [point.x, point.y].map(|way_m| (way_m / SEARCH_CELL_M).floor() as i32);
        let (sum, count, [low, high]) =
            cells
                .entry(cell)
                .or_insert((Vec3::ZERO, 0.0, [f64::INFINITY, f64::NEG_INFINITY]));
        *sum += *point;
        *count += 1.0;
        *low = low.min(point.z);
        *high = high.max(point.z);
    }
    let [mut even, mut sides] = [Vec::new(), Vec::new()];
    for (sum, count, [low, high]) in cells.into_values() {
        let at = sum / count;
        if high - low > SIDE_M {
            sides.push(at);
        } else if count >= 2.0 && high - low < EVEN_M && at.x.hypot(at.y) < NEAR_M {
            even.push(at);
        }
    }
    [(even, SEARCH_POINTS), (sides, SIDE_POINTS)].map(|(points, most)| {
        let every = points.len().div_ceil(most).max(1);
        points.into_iter().step_by(every).collect()
    })
}

/// Height of a plane at a point.
fn on([up, ahead, left]: [f64; 3], point: Vec3) -> f64 {
    up + ahead * point.x + left * point.y
}

/// The plane through most of the heights given at points.
fn plane_through(offs: &mut [(Vec3, f64)]) -> [f64; 3] {
    let half = offs.len() / 2;
    let middle = offs.select_nth_unstable_by(half, |a, b| a.1.total_cmp(&b.1));
    let mut plane = [middle.1 .1, 0.0, 0.0];
    for near_m in [2.0 * MOST_OFF_M, MOST_OFF_M] {
        let (mut a, mut b) = ([[0.0; 3]; 3], [0.0; 3]);
        for (point, off) in offs.iter() {
            let left = off - on(plane, *point);
            if left.abs() > near_m {
                continue;
            }
            let row = [1.0, point.x, point.y];
            for (a, (b, one)) in a.iter_mut().zip(b.iter_mut().zip(row)) {
                for (a, other) in a.iter_mut().zip(row) {
                    *a += one * other;
                }
                *b += one * left;
            }
        }
        let Some(more) = solve(a, b) else {
            break;
        };
        plane = std::array::from_fn(|i| plane[i] + more[i]);
    }
    for lean in &mut plane[1..] {
        *lean = lean.clamp(-MOST_LEAN, MOST_LEAN);
    }
    plane
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rolling ground, alike in no two places.
    fn ground(at: Vec3) -> Option<Known> {
        let (sin_x, cos_x) = (1.3 * at.x).sin_cos();
        let (sin_y, cos_y) = (0.9 * at.y + 0.4).sin_cos();
        let (sin, cos) = (0.5 * at.x + 0.3).sin_cos();
        Some(Known {
            height_m: 0.2 * sin_x * cos_y + 0.1 * sin,
            rise: [0.26 * cos_x * cos_y + 0.05 * cos, -0.18 * sin_x * sin_y],
        })
    }

    /// What is seen from `here` of it by a robot that takes itself to be off by `slip`.
    fn seen(here: Pose2d, slip: Shift) -> Vec<Vec3> {
        // Two points to a square.
        (0..5000)
            .map(|i| {
                let [x, y] = [i / 2 % 50, i / 100].map(|k| f64::from(k) * 0.1 - 2.45);
                let x = x + 0.01 * f64::from(i % 2);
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
        let (mut points, there) = (seen(here, slip), seen(here, Shift::NONE));
        let off_m = |points: &[Vec3]| {
            let off = points.iter().zip(&there).map(|(a, b)| (*a - *b).length());
            off.fold(0.0, f64::max)
        };
        assert!(off_m(&points) > 0.04);
        // A frame moves only a part of the way: it is held to the odometry.
        for _ in 0..60 {
            let found = lay(&points, here, &ground).unwrap();
            for point in &mut points {
                *point = found.apply(here, *point);
            }
        }
        assert!(off_m(&points) < 0.005, "{}", off_m(&points));
    }

    #[test]
    fn finds_itself_on_the_ground_after_a_slide() {
        let true_pose = Pose2d::new(0.7, -0.3, 0.4);
        // In the robot's own frame, which is 30 cm lower than it takes it to be, and leans.
        let points: Vec<_> = seen(true_pose, Shift::NONE)
            .into_iter()
            .map(|at| {
                let own = true_pose.inverse_transform_point(Vec3::new(at.x, at.y, 0.0));
                Vec3::new(own.x, own.y, at.z - 0.3 - 0.03 * own.x)
            })
            .collect();
        let near = Pose2d::new(-0.4, 0.6, 0.45);
        let height = |at| ground(at).map(|known| known.height_m);
        let no_side = |_| Some(false);
        let Found {
            pose: found, plane, ..
        } = find(&points, (near, 1.0), &height, &no_side).unwrap();
        let off_m = (found.x_m - true_pose.x_m).hypot(found.y_m - true_pose.y_m);
        assert!(off_m < 0.06, "{found:?}");
        assert!(
            (found.yaw_rad - true_pose.yaw_rad).abs() < 0.03,
            "{found:?}"
        );
        assert!(
            (plane[0] - 0.3).abs() < 0.01 && (plane[1] - 0.03).abs() < 0.005,
            "{plane:?}"
        );
        // Surer of its place, it does not go so far.
        let sure = find(&points, (near, 0.02), &height, &no_side).unwrap().pose;
        let went_m = (sure.x_m - near.x_m).hypot(sure.y_m - near.y_m);
        assert!(went_m < 0.6, "{sure:?}");
        assert!(find(&points[..20], (near, 1.0), &height, &no_side).is_none());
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
