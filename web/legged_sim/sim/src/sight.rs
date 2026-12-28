//! What the built-in gait knows, from the robot's own sensors: the body's speed and lean by the
//! legs' and the IMU's odometry, and the ground near the feet, on which it chooses its footholds:
//! the LiDAR's points, laid together by that odometry.
//!
//! Unlike navigation's map it holds only the last few steps' way, so the odometry's drift
//! matters little, and it works where there are no walls to match.

use crate::odometry::Odometry;
use crate::own::{Frame, ImuSample};
use rne_locomotion::{BaseState, Quadruped};
use rne_math::{Quat, Vec3};

/// Cells of the map, in metres, and how many along each side; it moves along with the body.
pub const CELL_M: f64 = 0.04;
const CELLS: i64 = 96;
/// It takes points this near (m), where a wrong lean matters little, and this far above or below the feet (m).
const RANGE_M: f64 = 1.8;
const BAND_M: f64 = 0.6;
/// Longest ray that can end there, in metres.
pub const REACH_M: f64 = 2.2;
/// Standard deviation of a height, in metres, and what each metre away adds.
const SIGMA_M: [f64; 2] = [0.01, 0.01];
/// How fast a height gets uncertain, in m²/s: the odometry drifts.
const DRIFT_M2_S: f64 = 2.0e-5;
/// Points later than this many seconds do not count any more.
const MEMORY_S: f64 = 20.0;
/// The points of so long are laid on the map together, if so many of them meet it.
const FRAME_S: f64 = 0.05;
const LEAST_POINTS: usize = 40;
/// A point further (m) from the map than this does not count for that, and how much more on a rise
/// of one meter per meter: on a riser a small way makes a large difference.
const OFF_M: [f64; 2] = [0.04, 0.05];

/// A cell whose points are further than this above each other, in metres, has a wall in it.
const WALL_M: f64 = 0.2;

#[derive(Clone, Copy, Debug)]
struct Cell {
    /// Which cell of the endless grid it holds.
    at: [i64; 2],
    height_m: f64,
    variance_m2: f64,
    /// Its lowest and its highest point.
    span_m: [f64; 2],
    time_s: f64,
}

/// The map.
pub struct Sight {
    odometry: Odometry,
    /// Points since `laid_s`, in the odometry's frame.
    gathered: Vec<Vec3>,
    laid_s: f64,
    /// From a place in the odometry's frame to the same in the map's.
    shift_m: Vec3,
    cells: Vec<Cell>,
    time_s: f64,
}

impl Sight {
    /// A robot standing with joint angles `q`, that has seen nothing.
    pub fn new(go2: &Quadruped, q: [f64; 12]) -> Self {
        let nothing = Cell {
            at: [i64::MAX; 2],
            height_m: 0.0,
            variance_m2: 0.0,
            span_m: [0.0; 2],
            time_s: 0.0,
        };
        Self {
            odometry: Odometry::new(go2, q),
            cells: vec![nothing; (CELLS * CELLS) as usize],
            gathered: Vec::new(),
            laid_s: 0.0,
            shift_m: Vec3::ZERO,
            time_s: 0.0,
        }
    }

    /// The body leans like that, before the first readings come.
    pub fn lean(&mut self, attitude: Quat) {
        self.odometry.attitude = attitude;
    }

    /// The body as the odometry has it.
    pub fn state(&self) -> BaseState {
        self.odometry.state()
    }

    /// Takes in one physics step's sensor readings, the LiDAR's returns in the body's frame.
    pub fn step(
        &mut self,
        go2: &Quadruped,
        frame: &Frame,
        imu: &ImuSample,
        returns: &[Vec3],
        dt_s: f64,
    ) {
        self.odometry.step(go2, frame, imu);
        self.time_s += dt_s;
        let floor_m = go2.legs()[0].stand_foot_m.z;
        for point in returns {
            if point.x.hypot(point.y) > RANGE_M {
                continue;
            }
            let level = self.odometry.attitude * *point;
            if (level.z - floor_m).abs() < BAND_M {
                self.gathered.push(self.odometry.position_m + level);
            }
        }
        if self.time_s - self.laid_s >= FRAME_S {
            self.laid_s = self.time_s;
            self.take_frame();
        }
    }

    /// Lays the last points on the map: a foot that slips takes the odometry along, and over a few
    /// steps its height drifts by centimeters.
    fn take_frame(&mut self) {
        let mut points = std::mem::take(&mut self.gathered);
        for point in &mut points {
            *point += self.shift_m;
        }
        if let Some([up, x, y]) = self.fit(&points) {
            let moved = Vec3::new(x, y, up);
            for point in &mut points {
                *point += moved;
            }
            self.shift_m += moved;
        }
        let here = self.odometry.position_m + self.shift_m;
        for point in points {
            let sigma = SIGMA_M[0] + SIGMA_M[1] * (point.x - here.x).hypot(point.y - here.y);
            self.put(point, sigma);
        }
    }

    /// How far to move `points` up, along x and along y, so that they lie on the map: least squares
    /// over the ground's rise at each. Not how to lean them: the IMU knows the lean better, and
    /// the map would lean a little more with every frame.
    fn fit(&self, points: &[Vec3]) -> Option<[f64; 3]> {
        let (mut a, mut b, mut n) = ([[0.0; 3]; 3], [0.0; 3], 0);
        let height = |at: [i64; 2]| self.cell(at).map(|cell| cell.height_m);
        for point in points {
            let at @ [i, j] = cell_of(*point);
            let Some(known) = height(at) else {
                continue;
            };
            // Seen from another height a wall shows other points, which say nothing of the height.
            let around = [[i, j], [i + 1, j], [i - 1, j], [i, j + 1], [i, j - 1]];
            if around.into_iter().any(|at| self.is_wall(at)) {
                continue;
            }
            let rise = |ahead: Option<f64>, behind: Option<f64>| match (ahead, behind) {
                (Some(ahead), Some(behind)) => (ahead - behind) / (2.0 * CELL_M),
                _ => 0.0,
            };
            let rise_x = rise(height([i + 1, j]), height([i - 1, j]));
            let rise_y = rise(height([i, j + 1]), height([i, j - 1]));
            let middle = [i, j].map(|cell| (cell as f64 + 0.5) * CELL_M);
            let off =
                known + rise_x * (point.x - middle[0]) + rise_y * (point.y - middle[1]) - point.z;
            if off.abs() > OFF_M[0] + OFF_M[1] * rise_x.hypot(rise_y) {
                continue;
            }
            let row = [1.0, -rise_x, -rise_y];
            let weight = 1.0 / (1.0 + rise_x * rise_x + rise_y * rise_y);
            for (a, (b, left)) in a.iter_mut().zip(b.iter_mut().zip(row)) {
                for (a, right) in a.iter_mut().zip(row) {
                    *a += weight * left * right;
                }
                *b += weight * left * off;
            }
            n += 1;
        }
        // Holds what the points do not tell where the odometry has it.
        a[1][1] += HOLD;
        a[2][2] += HOLD;
        (n >= LEAST_POINTS).then(|| solve(a, b)).flatten()
    }

    /// Whether the cell at a place of the grid has points too far above each other for a step.
    fn is_wall(&self, at: [i64; 2]) -> bool {
        self.cell(at)
            .is_some_and(|cell| cell.span_m[1] - cell.span_m[0] > WALL_M)
    }

    /// The cell at a place of the grid, if it was seen.
    fn cell(&self, at: [i64; 2]) -> Option<&Cell> {
        let cell = &self.cells[index(at)];
        (cell.at == at && self.time_s - cell.time_s <= MEMORY_S).then_some(cell)
    }

    fn put(&mut self, point: Vec3, sigma_m: f64) {
        let at = cell_of(point);
        let time_s = self.time_s;
        let cell = &mut self.cells[index(at)];
        let new = Cell {
            at,
            height_m: point.z,
            variance_m2: sigma_m * sigma_m,
            span_m: [point.z; 2],
            time_s,
        };
        if cell.at != at || time_s - cell.time_s > MEMORY_S {
            *cell = new;
            return;
        }
        let variance = cell.variance_m2 + (time_s - cell.time_s) * DRIFT_M2_S;
        let gain = variance / (variance + new.variance_m2);
        cell.height_m += (new.height_m - cell.height_m) * gain;
        cell.variance_m2 = variance * (1.0 - gain);
        cell.span_m = [cell.span_m[0].min(point.z), cell.span_m[1].max(point.z)];
        cell.time_s = time_s;
    }

    /// Height of the ground at a place ahead and to the left of the body, above the body, both in
    /// metres and level, where it has been seen.
    pub fn height_m(&self, ahead_m: f64, left_m: f64) -> Option<f64> {
        let ahead = self.odometry.attitude * Vec3::X;
        let long = ahead.x.hypot(ahead.y).max(1.0e-9);
        let (cos, sin) = (ahead.x / long, ahead.y / long);
        let from = self.odometry.position_m + self.shift_m;
        let x = from.x + cos * ahead_m - sin * left_m;
        let y = from.y + sin * ahead_m + cos * left_m;
        // Between the middles of the four cells around it, as far as they are known.
        let [u, v] = [x, y].map(|along| along / CELL_M - 0.5);
        let (i, j) = (u.floor(), v.floor());
        let (mut sum, mut weights) = (0.0, 0.0);
        for (di, dj) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
            let at = [(i + di) as i64, (j + dj) as i64];
            // No foot goes on a wall or on someone's.
            if let Some(cell) = self.cell(at).filter(|_| !self.is_wall(at)) {
                let weight = (1.0 - (u - i - di).abs()) * (1.0 - (v - j - dj).abs()) + 1.0e-6;
                sum += weight * cell.height_m;
                weights += weight;
            }
        }
        (weights > 0.2).then(|| sum / weights - from.z)
    }
}

fn cell_of(point: Vec3) -> [i64; 2] {
    [point.x, point.y].map(|along| (along / CELL_M).floor() as i64)
}

/// How strongly [`Sight::fit`] holds on to the odometry, in points.
const HOLD: f64 = 20.0;

/// Solves a symmetric positive definite system.
pub(crate) fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for i in 0..N {
        if a[i][i] < 1.0e-9 {
            return None;
        }
        for row in i + 1..N {
            let share = a[row][i] / a[i][i];
            let above = a[i];
            for (value, above) in a[row].iter_mut().zip(above).skip(i) {
                *value -= share * above;
            }
            b[row] -= share * b[i];
        }
    }
    for i in (0..N).rev() {
        let known: f64 = (i + 1..N).map(|k| a[i][k] * b[k]).sum();
        b[i] = (b[i] - known) / a[i][i];
    }
    Some(b)
}

fn index([i, j]: [i64; 2]) -> usize {
    (i.rem_euclid(CELLS) * CELLS + j.rem_euclid(CELLS)) as usize
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::own::Sensors;
    use crate::sim::DT_S;

    fn standing() -> (Quadruped, Frame, ImuSample, Sight) {
        let go2 = Quadruped::go2().unwrap();
        let q = std::array::from_fn(|i| {
            let leg = &go2.legs()[i / 3];
            go2.stand_pose_rad()[leg.joints[i % 3]]
        });
        let level = BaseState {
            position_m: Vec3::ZERO,
            rotation: rne_math::Quat::IDENTITY,
            linear_velocity_m_s: Vec3::ZERO,
            angular_velocity_rad_s: Vec3::ZERO,
        };
        let mut sensors = Sensors::new(1, &level);
        sensors.sample(&level, DT_S);
        let still = [q, [0.0; 12], [0.0; 12]];
        let frame = Frame::new(&mut sensors, [0.0; 3], 0, still, [40.0; 4]);
        let mut imu = sensors.take_samples().remove(0);
        imu.gyro_rad_s = Vec3::ZERO;
        imu.accel_m_s2 = Vec3::new(0.0, 0.0, 9.81);
        let sight = Sight::new(&go2, q);
        (go2, frame, imu, sight)
    }

    /// Points on level ground with a step of 10 cm from x = 0.6, seen from a body moved by `off`.
    fn stairs(floor_m: f64, off: Vec3) -> Vec<Vec3> {
        let grid = |i: i32| f64::from(i) * 0.03;
        (0..40)
            .flat_map(|i| (-15..15).map(move |j| (0.2 + grid(i), grid(j))))
            .map(|(x, y)| Vec3::new(x, y, floor_m + 0.1 * f64::from(u8::from(x > 0.6))) - off)
            .collect()
    }

    #[test]
    fn sees_a_step_and_keeps_its_place_when_the_odometry_slips() {
        let (go2, frame, imu, mut sight) = standing();
        let floor_m = -sight.odometry.position_m.z;
        assert_eq!(sight.height_m(0.4, 0.0), None);
        let frames = (FRAME_S / DT_S).ceil() as usize + 1;
        let show = |sight: &mut Sight, off: Vec3, times: usize| {
            for _ in 0..times {
                sight.step(&go2, &frame, &imu, &stairs(floor_m, off), DT_S);
                for _ in 1..frames {
                    sight.step(&go2, &frame, &imu, &[], DT_S);
                }
            }
        };
        show(&mut sight, Vec3::ZERO, 5);
        let near = |found: Option<f64>, height_m: f64| {
            assert!(
                (found.unwrap() - height_m).abs() < 0.01,
                "{found:?} for {height_m}"
            );
        };
        near(sight.height_m(0.4, 0.1), floor_m);
        near(sight.height_m(0.8, 0.1), floor_m + 0.1);
        assert_eq!(sight.height_m(-1.0, 0.0), None);
        let from = sight.odometry.position_m + sight.shift_m;
        // The body is 2 cm ahead and 1 cm up, and the odometry has not noticed.
        let off = Vec3::new(0.02, 0.0, 0.01);
        show(&mut sight, off, 10);
        let moved = sight.odometry.position_m + sight.shift_m - from;
        assert!((moved - off).length() < 0.008, "{moved:?}");
        near(sight.height_m(0.8, 0.1), floor_m + 0.1 - 0.01);
    }

    #[test]
    fn a_wall_does_not_hide_that_the_body_rises() {
        let (go2, frame, imu, mut sight) = standing();
        let floor_m = -sight.odometry.position_m.z;
        let frames = (FRAME_S / DT_S).ceil() as usize + 1;
        let from = sight.odometry.position_m.z;
        // The odometry does not notice. The floor gets lower below the body, but of the wall beside
        // the way the LiDAR always sees the same.
        let mut up_m = 0.0;
        for look in 0..20 {
            up_m = 0.005 * f64::from(look);
            let wall = (0..900).map(|i| {
                let along = 0.2 + 0.03 * f64::from(i % 30);
                Vec3::new(along, 0.5, floor_m + 0.1 + 0.01 * f64::from(i / 30))
            });
            let floor = (0..60).map(|i| {
                let across = 0.05 * f64::from(i % 6);
                Vec3::new(0.3 + 0.05 * f64::from(i / 6), across, floor_m - up_m)
            });
            let returns: Vec<_> = wall.chain(floor).collect();
            sight.step(&go2, &frame, &imu, &returns, DT_S);
            for _ in 1..frames {
                sight.step(&go2, &frame, &imu, &[], DT_S);
            }
        }
        let risen_m = sight.odometry.position_m.z + sight.shift_m.z - from;
        assert!((risen_m - up_m).abs() < 0.03, "{risen_m} for {up_m}");
    }
}
