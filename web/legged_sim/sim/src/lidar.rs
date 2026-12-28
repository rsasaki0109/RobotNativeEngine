//! The LiDAR on the robot's back: a Livox Mid-360's scan pattern (`rne_sensor`) cast against the
//! course's height field and the people on it, ray by ray while the body moves.

use crate::people::People;
use crate::sim::DT_S;
use crate::things::Clutter;
use rne_locomotion::{go2_learning::SplitMix64, BaseState};
use rne_math::{Quat, Vec3};
use rne_physics::ColliderShape;
use rne_sensor::{LivoxMid360Pattern, LIVOX_MID360_FIRING_PERIOD_S, LIVOX_MID360_LINE_COUNT};

/// Where it sits on the body, in the body's frame.
pub const MOUNT_M: Vec3 = Vec3::new(0.20, 0.0, 0.147);
/// How far it is tilted forward, in radians, to see the ground before the feet.
pub const TILT_RAD: f64 = 0.44;
/// Only every so many firings are cast: a third of the sensor's 200 000 points a second.
const FIRING_STRIDE: u64 = 3;
/// Its lasers.
const LINES: usize = LIVOX_MID360_LINE_COUNT as usize;
/// The real scan does not repeat; this one does after so long, in seconds.
const PATTERN_S: f64 = 0.5;
/// Noise of a range (one standard deviation), in metres.
const RANGE_NOISE_M: f64 = 0.01;
/// Nearest and furthest returns, in metres.
pub const RANGE_M: [f64; 2] = [0.1, 30.0];
/// Spacing of the samples along a ray near the ground, in metres.
const MARCH_M: f64 = 0.02;
/// Cells along each side of the blocks whose highest point lets a ray pass over them at once.
const BLOCK: usize = 8;

/// The course as rays see it.
struct Relief {
    rows: usize,
    columns: usize,
    cell_m: f64,
    heights_m: Vec<f64>,
    block_columns: usize,
    highest_m: Vec<f64>,
}

impl Relief {
    fn new(terrain: &ColliderShape) -> Option<Self> {
        let ColliderShape::HeightField {
            nrows,
            ncols,
            heights_m,
            scale,
        } = terrain
        else {
            return None;
        };
        let (rows, columns) = (*nrows as usize, *ncols as usize);
        let [block_rows, block_columns] = [rows, columns].map(|n| (n - 1).div_ceil(BLOCK));
        let mut highest_m = vec![f64::NEG_INFINITY; block_rows * block_columns];
        for block_row in 0..block_rows {
            for block_column in 0..block_columns {
                let highest = &mut highest_m[block_row * block_columns + block_column];
                // With the samples on the far edges, which its last cells reach.
                for row in block_row * BLOCK..=((block_row + 1) * BLOCK).min(rows - 1) {
                    for column in
                        block_column * BLOCK..=((block_column + 1) * BLOCK).min(columns - 1)
                    {
                        *highest = highest.max(heights_m[row * columns + column]);
                    }
                }
            }
        }
        Some(Self {
            rows,
            columns,
            cell_m: scale.x / (columns - 1) as f64,
            heights_m: heights_m.to_vec(),
            block_columns,
            highest_m,
        })
    }

    /// Cells from the first column and the first row (which lies at the largest y).
    fn cells(&self, at: Vec3) -> [f64; 2] {
        [
            at.x / self.cell_m + 0.5 * (self.columns - 1) as f64,
            0.5 * (self.rows - 1) as f64 - at.y / self.cell_m,
        ]
    }

    /// Distance along the unit `direction` to the ground; `None` beyond the course or `reach_m`.
    fn cast(&self, from: Vec3, direction: Vec3, reach_m: f64) -> Option<f64> {
        let start = self.cells(from);
        let along = [direction.x / self.cell_m, -direction.y / self.cell_m];
        let size = [self.columns - 1, self.rows - 1].map(|n| n as f64);
        let mut t = 0.0;
        while t < reach_m {
            let at = [start[0] + along[0] * t, start[1] + along[1] * t];
            if !(0..2).all(|i| (0.0..size[i]).contains(&at[i])) {
                return None;
            }
            let block = at.map(|cells| cells as usize / BLOCK);
            // To where the ray leaves this block.
            let mut out = reach_m;
            for i in 0..2 {
                if along[i].abs() > 1.0e-9 {
                    let edge = (block[i] + usize::from(along[i] > 0.0)) * BLOCK;
                    out = out.min((edge as f64 - start[i]) / along[i]);
                }
            }
            let out = out.max(t) + 1.0e-6;
            let lowest = from.z + direction.z * if direction.z < 0.0 { out } else { t };
            if lowest <= self.highest_m[block[1] * self.block_columns + block[0]] {
                while t < out {
                    let above = |t| self.above(from, direction, start, along, t);
                    if above(t) <= 0.0 {
                        // Between this sample and the one before.
                        let (mut over, mut under) = ((t - MARCH_M).max(0.0), t);
                        for _ in 0..5 {
                            let middle = 0.5 * (over + under);
                            if above(middle) > 0.0 {
                                over = middle;
                            } else {
                                under = middle;
                            }
                        }
                        return Some(0.5 * (over + under));
                    }
                    t += MARCH_M;
                }
            } else {
                t = out;
            }
        }
        None
    }

    /// Height of the ray at `t` over the ground.
    fn above(&self, from: Vec3, direction: Vec3, start: [f64; 2], along: [f64; 2], t: f64) -> f64 {
        let limit = [self.columns - 2, self.rows - 2];
        let at: [f64; 2] = std::array::from_fn(|i| (start[i] + along[i] * t).max(0.0));
        let cell: [usize; 2] = std::array::from_fn(|i| (at[i] as usize).min(limit[i]));
        let [u, v] = std::array::from_fn(|i| at[i] - cell[i] as f64);
        let index = cell[1] * self.columns + cell[0];
        let h = &self.heights_m;
        let near = h[index] * (1.0 - u) + h[index + 1] * u;
        let far = h[index + self.columns] * (1.0 - u) + h[index + self.columns + 1] * u;
        from.z + direction.z * t - (near * (1.0 - v) + far * v)
    }
}

/// The sensor.
pub struct Lidar {
    relief: Relief,
    /// The directions of [`PATTERN_S`] of its scan, in the sensor's frame.
    pattern: Vec<[Vec3; LINES]>,
    noise: SplitMix64,
    /// Time since the scan began, and how many firings were cast.
    time_s: f64,
    cast: usize,
}

impl Lidar {
    /// A LiDAR over `terrain`, which must be a height field.
    pub fn new(terrain: &ColliderShape, seed: u64) -> Option<Self> {
        Some(Self {
            relief: Relief::new(terrain)?,
            pattern: scan(),
            noise: SplitMix64(seed ^ 0x4c49_4441_5200_0001),
            time_s: 0.0,
            cast: 0,
        })
    }

    /// Distance along the unit `direction` to the ground or a wall within `reach_m`.
    pub fn cast(&self, from: Vec3, direction: Vec3, reach_m: f64) -> Option<f64> {
        self.relief.cast(from, direction, reach_m)
    }

    /// Casts what it fires during one physics step from a body in `state`, and gives the returns
    /// in the body's frame. Between the points of the `arm` in the body's frame it sees only the arm,
    /// which is left out. Returns from beyond `reach_m` are left out, which saves the work for
    /// who only looks at the ground near the feet.
    pub fn step(
        &mut self,
        state: &BaseState,
        people: &People,
        clutter: &Clutter,
        arm: Option<&[Vec3; 4]>,
        reach_m: f64,
        returns: &mut Vec<Vec3>,
    ) {
        let reach_m = reach_m.min(RANGE_M[1]);
        self.time_s += DT_S;
        let mount = Quat::from_rotation_y(TILT_RAD);
        let from = state.position_m + state.rotation * MOUNT_M;
        let turned = state.rotation * mount;
        let period_s = FIRING_STRIDE as f64 * LIVOX_MID360_FIRING_PERIOD_S;
        while self.cast as f64 * period_s < self.time_s {
            for direction in self.pattern[self.cast % self.pattern.len()] {
                if arm.is_some_and(|arm| is_behind(arm, mount * direction)) {
                    continue;
                }
                let along = turned * direction;
                let person = people.cast(from, along).filter(|range| *range < reach_m);
                let loose = clutter
                    .cast(from, along, person.unwrap_or(reach_m))
                    .or(person);
                let ground = self.relief.cast(from, along, loose.unwrap_or(reach_m));
                if let Some(range) = ground.or(loose) {
                    let range = range + self.noise.normal() * RANGE_NOISE_M;
                    if range >= RANGE_M[0] {
                        returns.push(MOUNT_M + mount * direction * range);
                    }
                }
            }
            self.cast += 1;
        }
    }
}

/// Half the thickness of the arm, in metres.
const ARM_M: f64 = 0.035;

/// Whether the arm through these points of the body's frame is in the way of a ray from the sensor.
fn is_behind(arm: &[Vec3; 4], along: Vec3) -> bool {
    arm.windows(2).any(|ends| {
        // The nearest the ray comes to the line between two of them.
        let (a, link) = (ends[0] - MOUNT_M, ends[1] - ends[0]);
        let across = link - along * link.dot(along);
        let off = a - along * a.dot(along);
        let long = across.length_squared();
        let share = if long > 1.0e-12 {
            (-off.dot(across) / long).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let near = a + link * share;
        near.dot(along) > 0.0 && (off + across * share).length_squared() < ARM_M * ARM_M
    })
}

/// What your own navigation is told of it once.
pub fn about() -> serde_json::Value {
    serde_json::json!({
        "model": "Livox Mid-360",
        "shots_per_s": LINES as f64 / (FIRING_STRIDE as f64 * LIVOX_MID360_FIRING_PERIOD_S),
        "position": MOUNT_M.to_array(),
        "tilt_rad": TILT_RAD,
        "range_m": RANGE_M,
        "range_noise_m": RANGE_NOISE_M,
    })
}

fn scan() -> Vec<[Vec3; LINES]> {
    let pattern = LivoxMid360Pattern::new();
    let firings = (PATTERN_S / LIVOX_MID360_FIRING_PERIOD_S) as u64;
    (0..firings)
        .step_by(FIRING_STRIDE as usize)
        .map(|firing| std::array::from_fn(|line| pattern.direction(firing, line as u16)))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::course::{terrain, Kind, WALL_M};

    #[test]
    fn rays_end_on_the_floor_the_walls_and_the_stairs() {
        let relief = Relief::new(&terrain(Kind::House, 6.0, 1)).unwrap();
        let from = Vec3::new(-8.0, 0.0, 0.5);
        let down = relief.cast(from, Vec3::new(0.0, 0.0, -1.0), 30.0).unwrap();
        assert!((down - 0.5).abs() < 1.0e-3, "{down}");
        let slanted = relief.cast(from, Vec3::new(0.0, 0.6, -0.8), 30.0).unwrap();
        assert!((slanted - 0.625).abs() < 1.0e-3, "{slanted}");
        // The wall behind it, whose face rises over one cell.
        let back = relief.cast(from, Vec3::new(-1.0, 0.0, 0.0), 30.0).unwrap();
        assert!((back - 1.7).abs() < 0.04, "{back}");
        assert!(relief.cast(from, Vec3::new(-0.6, 0.0, 0.8), 30.0).is_none());
        // Up the stairs: the second riser at x = 1.9.
        let stairs = Vec3::new(1.0, 2.5, 0.09);
        let riser = relief.cast(stairs, Vec3::new(1.0, 0.0, 0.0), 30.0).unwrap();
        assert!((riser - 0.9).abs() < 0.04, "{riser}");
        // Skipping blocks misses nothing that plain marching finds.
        let mut noise = SplitMix64(7);
        for _ in 0..2000 {
            let from = Vec3::new(
                noise.uniform() * 18.0 - 9.0,
                noise.uniform() * 7.0 - 3.5,
                WALL_M + 0.1,
            );
            let toward = Vec3::new(noise.normal(), noise.normal(), -noise.uniform()).normalize();
            let (start, along) = (
                relief.cells(from),
                [toward.x / relief.cell_m, -toward.y / relief.cell_m],
            );
            let plain = (0..8000)
                .map(|i| f64::from(i) * 0.002)
                .take_while(|t| {
                    let at = from + toward * *t;
                    at.x.abs() < 9.99 && at.y.abs() < 3.99
                })
                .find(|t| relief.above(from, toward, start, along, *t) <= 0.0);
            if let (Some(plain), Some(cast)) = (plain, relief.cast(from, toward, 30.0)) {
                // A corner thinner than the march may be missed by it, not by the finer one.
                assert!(cast - plain > -0.01, "{cast} for {plain}");
            } else if plain.is_some() {
                panic!("missed {plain:?} from {from:?} toward {toward:?}");
            }
        }
    }
}
