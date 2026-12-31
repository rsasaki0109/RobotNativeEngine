//! What the robot sees: the Mid-360 in its head, and a height map of all it
//! has seen.

use g1_parkour::plant::{Plant, CONTROL_HZ};
use rne_math::{Quat, Vec3};
use rne_nav::{ElevationCell, ElevationConfig, ElevationMap, GridCoord, Pose2d};
use rne_sensor::{
    livox_mid360_spec, LidarSpec, LidarSweep, LivoxMid360Pattern, SensorNoiseKey,
    LIVOX_MID360_FRAME_PERIOD_S,
};
use rne_world::Transform3;

/// Side of a cell of the map.
pub const CELL_M: f64 = 0.02;
/// Control steps in one frame of the LiDAR.
const FRAME_STEPS: u64 = (LIVOX_MID360_FRAME_PERIOD_S * CONTROL_HZ) as u64;
/// The LiDAR cannot see the ground closer than 0.9 m. The robot is told that the
/// deck is flat from its heels to this far ahead of them, and nothing else.
const TOLD_M: f64 = 1.2;
/// Points further off than this are too sparse to help.
const RANGE_M: f64 = 4.0;
/// Reach of the sole from its middle, forward and aside.
pub const SOLE_HALF_M: [f64; 2] = [0.085, 0.03];
/// Ground around the sole that has to be there too.
const MARGIN_M: f64 = 0.02;
/// Heights within one cell differ by no more than this on a flat top.
const FLAT_CELL_M: f64 = 0.09;
/// A top is flat if the means of its cells are this close to a plane, and
/// level if the plane leans less than this.
const FLAT_M: f64 = 0.01;
const LEVEL: f64 = 0.10;
/// Share of the cells under a foot that must have been seen or lie between
/// others that have, and share of every row and column of them that must have
/// been seen itself. A row never seen is a gap.
const SEEN: f64 = 0.8;
const SEEN_LINE: f64 = 0.3;
/// A cell with less than this share of the usual number of points counts as
/// not seen.
const FEW: f64 = 0.25;

/// The LiDAR's pose in the torso's frame: `mid360_joint` of the G1's URDF,
/// with the sensor upside down, as Unitree mounts it.
fn mount() -> Transform3 {
    Transform3::from_translation_rotation(
        Vec3::new(0.000_283_5, 0.000_03, 0.406_18),
        Quat::from_rotation_y(0.040_142_57) * Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2),
    )
}

/// Ground that a sole could stand on.
#[derive(Clone, Copy, Debug)]
pub struct Ground {
    pub height_m: f64,
    /// Whether there is room to spare around the sole.
    pub roomy: bool,
}

/// The LiDAR and the map.
#[allow(missing_debug_implementations)]
pub struct Eyes {
    spec: LidarSpec,
    pattern: LivoxMid360Pattern,
    seed: u64,
    steps: u64,
    frame: u64,
    from: Transform3,
    pub map: ElevationMap,
    /// Points of the last frame that went into the map.
    pub last: Vec<Vec3>,
}

impl Eyes {
    /// Eyes for the ground from `start`, the middle of the feet, to `goal_x_m`.
    pub fn new(plant: &Plant, seed: u64, start: Vec3, goal_x_m: f64) -> Self {
        Self::told(plant, seed, start, goal_x_m, TOLD_M)
    }

    /// The same, told that the ground is flat only this far ahead of the heels.
    pub fn told(plant: &Plant, seed: u64, start: Vec3, goal_x_m: f64, told_m: f64) -> Self {
        let (from, to) = (start.x - 0.6, goal_x_m + 0.6);
        let cells = |length: f64| (length / CELL_M).round() as usize;
        let mut map = ElevationMap::new(
            cells(to - from),
            cells(2.4),
            CELL_M,
            Pose2d::new(from, -1.2, 0.0),
            ElevationConfig {
                max_step_m: FLAT_CELL_M,
            },
        )
        .expect("map");
        let told: Vec<Vec3> = (0..cells(told_m))
            .flat_map(|i| (0..cells(1.0)).map(move |j| (i, j)))
            .map(|(i, j)| {
                let at = |k: usize| CELL_M * (k as f64 + 0.5);
                Vec3::new(start.x - 0.2 + at(i), start.y, at(j) - 0.5)
            })
            .collect();
        map.integrate(&told);
        Self {
            spec: livox_mid360_spec(),
            pattern: LivoxMid360Pattern::new(),
            seed,
            steps: 0,
            frame: 0,
            from: pose(plant),
            map,
            last: Vec::new(),
        }
    }

    /// Call after every control step; at the end of a frame its points go
    /// into the map. Says whether they did.
    pub fn look(&mut self, plant: &Plant) -> bool {
        self.steps += 1;
        if !self.steps.is_multiple_of(FRAME_STEPS) {
            return false;
        }
        let to = pose(plant);
        let cloud = plant.sim.sample_livox_mid360(
            &LidarSweep::new(self.from, to),
            &self.spec,
            &self.pattern,
            self.frame,
            None,
            SensorNoiseKey::new(self.seed, self.spec.seed, 1, self.frame),
        );
        self.last = cloud
            .points_m
            .into_iter()
            .filter(|point| (*point - to.translation).length() < RANGE_M)
            .collect();
        self.map.integrate(&self.last);
        self.from = to;
        self.frame += 1;
        true
    }

    fn coord(&self, x: f64, z: f64) -> GridCoord {
        let origin = self.map.origin();
        GridCoord {
            x: ((x - origin.x_m) / CELL_M).floor() as isize,
            y: ((z - origin.y_m) / CELL_M).floor() as isize,
        }
    }

    /// The ground for a sole with its middle at `(x, z)`, if it is all seen,
    /// flat and level.
    pub fn ground(&self, x: f64, z: f64) -> Option<Ground> {
        let height_m = self.flat(x, z, MARGIN_M)?;
        Some(Ground {
            height_m,
            roomy: self.flat(x, z, 2.0 * MARGIN_M).is_some(),
        })
    }

    /// Height of a plane through the cells under a sole grown by `margin_m`.
    fn flat(&self, x: f64, z: f64, margin_m: f64) -> Option<f64> {
        let half = SOLE_HALF_M.map(|half| half + margin_m);
        let (low, high) = (
            self.coord(x - half[0], z - half[1]),
            self.coord(x + half[0], z + half[1]),
        );
        let few = self.few(low, high)?;
        let mut seen = Vec::with_capacity(96);
        let (mut all, mut filled) = (0_usize, 0_usize);
        let mut columns = vec![0_usize; (high.x - low.x + 1) as usize];
        let mut rows = vec![0_usize; (high.y - low.y + 1) as usize];
        for row in low.y..=high.y {
            for column in low.x..=high.x {
                all += 1;
                let coord = GridCoord { x: column, y: row };
                let cell = self.map.cell(coord)?;
                if f64::from(cell.count) <= few {
                    filled += usize::from(self.between(coord));
                    continue;
                }
                if cell.max_y_m - cell.min_y_m > FLAT_CELL_M {
                    return None;
                }
                columns[(column - low.x) as usize] += 1;
                rows[(row - low.y) as usize] += 1;
                let across = [
                    (column - low.x) as f64 - 0.5 * (high.x - low.x) as f64,
                    (row - low.y) as f64 - 0.5 * (high.y - low.y) as f64,
                ];
                seen.push((across, cell.mean_y_m, f64::from(cell.count.min(20))));
            }
        }
        if ((seen.len() + filled) as f64) < SEEN * all as f64 {
            return None;
        }
        let gap = |lines: &[usize], across: usize| {
            lines
                .iter()
                .any(|count| (*count as f64) < SEEN_LINE * across as f64)
        };
        if gap(&columns, rows.len()) || gap(&rows, columns.len()) {
            return None;
        }
        let [height, along, aside] = plane(&seen)?;
        let even = seen.iter().all(|(at, y, count)| {
            // Three standard deviations of the range noise.
            (y - height - along * at[0] - aside * at[1]).abs() < FLAT_M + 0.03 / count.sqrt()
        });
        (even && along.hypot(aside) < LEVEL * CELL_M).then_some(height)
    }

    /// How the piece of ground lies that reaches `half_m` from `(x, z)`: height
    /// of its middle, and how it rises along x and z. None if less than half of
    /// it has been seen.
    pub fn lies(&self, x: f64, z: f64, half_m: [f64; 2]) -> Option<[f64; 3]> {
        let (low, high) = (
            self.coord(x - half_m[0], z - half_m[1]),
            self.coord(x + half_m[0], z + half_m[1]),
        );
        let origin = self.map.origin();
        let mut seen = Vec::with_capacity(96);
        let mut all = 0_usize;
        for row in low.y..=high.y {
            for column in low.x..=high.x {
                all += 1;
                let cell = self.map.cell(GridCoord { x: column, y: row });
                let Some(cell) = cell.filter(|cell| cell.is_known()) else {
                    continue;
                };
                let middle = |k: isize| CELL_M * (k as f64 + 0.5);
                let at = [
                    origin.x_m + middle(column) - x,
                    origin.y_m + middle(row) - z,
                ];
                seen.push((at, cell.mean_y_m, f64::from(cell.count.min(20))));
            }
        }
        if 2 * seen.len() < all {
            return None;
        }
        plane(&seen)
    }

    /// Whether two cells on opposite sides of an unseen one have been seen.
    fn between(&self, at: GridCoord) -> bool {
        let known = |dx: isize, dy: isize| {
            self.map
                .cell(GridCoord {
                    x: at.x + dx,
                    y: at.y + dy,
                })
                .is_some_and(|cell| cell.is_known())
        };
        [(1, 0), (0, 1), (1, 1), (1, -1)]
            .into_iter()
            .any(|(dx, dy)| known(dx, dy) && known(-dx, -dy))
    }

    /// Highest thing seen where a sole at `(x, z)` would be.
    pub fn highest(&self, x: f64, z: f64) -> f64 {
        let half = SOLE_HALF_M.map(|half| half + 0.01);
        let (low, high) = (
            self.coord(x - half[0], z - half[1]),
            self.coord(x + half[0], z + half[1]),
        );
        let few = self.few(low, high).unwrap_or(0.0);
        self.cells(low, high)
            .filter(|cell| f64::from(cell.count) > few)
            .map(|cell| {
                // The very highest point of many is mostly noise.
                let spread = cell.max_y_m - cell.min_y_m;
                if spread > FLAT_CELL_M {
                    cell.max_y_m - 0.02
                } else {
                    cell.mean_y_m + 0.25 * spread
                }
            })
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// Lowest thing seen where a sole at `(x, z)` would be; far below if a good
    /// part of that has not been seen, as behind an edge.
    pub fn lowest(&self, x: f64, z: f64) -> f64 {
        let (low, high) = (
            self.coord(x - SOLE_HALF_M[0], z - SOLE_HALF_M[1]),
            self.coord(x + SOLE_HALF_M[0], z + SOLE_HALF_M[1]),
        );
        let few = self.few(low, high).unwrap_or(0.0);
        let mut seen = 0;
        let lowest = self
            .cells(low, high)
            .filter(|cell| f64::from(cell.count) > few)
            .inspect(|_| seen += 1)
            .map(|cell| cell.mean_y_m)
            .fold(f64::INFINITY, f64::min);
        let all = (high.x - low.x + 1) * (high.y - low.y + 1);
        if 4 * seen < 3 * all {
            f64::NEG_INFINITY
        } else {
            lowest
        }
    }

    /// Height of the top of whatever is at `(x, z)`, if it has been seen.
    pub fn top(&self, x: f64, z: f64) -> Option<f64> {
        let cell = self.map.cell(self.coord(x, z))?;
        let flat = cell.max_y_m - cell.min_y_m < FLAT_CELL_M;
        // At an edge the side counts to the cell too.
        cell.is_known().then_some(if flat {
            cell.mean_y_m
        } else {
            cell.max_y_m - 0.01
        })
    }

    fn cells(&self, low: GridCoord, high: GridCoord) -> impl Iterator<Item = &ElevationCell> {
        (low.y..=high.y)
            .flat_map(move |y| (low.x..=high.x).map(move |x| GridCoord { x, y }))
            .filter_map(|coord| self.map.cell(coord))
    }

    /// Cells with no more points than this count as not seen: noise in the
    /// range smears a few points of a top past its edge.
    fn few(&self, low: GridCoord, high: GridCoord) -> Option<f64> {
        let mut counts: Vec<u32> = self
            .cells(low, high)
            .map(|cell| cell.count)
            .filter(|count| *count > 0)
            .collect();
        counts.sort_unstable();
        Some(f64::from(*counts.get(counts.len() / 2)?) * FEW)
    }
}

fn pose(plant: &Plant) -> Transform3 {
    plant
        .sim
        .named_mount_transform("torso_link", &mount())
        .expect("torso")
}

/// Least squares of `y = a + b u + c v`, each with its weight.
fn plane(seen: &[([f64; 2], f64, f64)]) -> Option<[f64; 3]> {
    let mut m = [[0.0; 4]; 3];
    for (at, y, weight) in seen {
        let row = [1.0, at[0], at[1], *y];
        for i in 0..3 {
            for j in 0..4 {
                m[i][j] += weight * row[i] * row[j];
            }
        }
    }
    for i in 0..3 {
        if m[i][i].abs() < 1.0e-9 {
            return None;
        }
        for k in 0..3 {
            if k != i {
                let factor = m[k][i] / m[i][i];
                let pivot = m[i];
                for (value, pivot) in m[k].iter_mut().zip(pivot) {
                    *value -= factor * pivot;
                }
            }
        }
    }
    Some([0, 1, 2].map(|i| m[i][3] / m[i][i]))
}
