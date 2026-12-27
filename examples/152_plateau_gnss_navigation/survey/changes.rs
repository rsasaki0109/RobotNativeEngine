//! `--street-changes`: the street as it is, not as the map has it.
//!
//! Of the real beams that reach what the map has on UrbanNav's drive, about half
//! go on: a glass front, a recess, a tree that is not there, a sign that went.
//! As many are stopped by something the map lacks. Here a share of the point
//! cloud's things stand a few metres off in the world the LiDAR sees, in blocks,
//! and a share of the walls' panels are set back; the map keeps the survey.

use super::{Voxels, TRUNK_OBJECT, VOXEL_CLEAR_BELOW_M, VOXEL_LEVELS, VOXEL_M};
use crate::lidar3d::unit_hash;
use rne_math::Vec3;

/// The side of what changes as one, m: the voxels' blocks, the walls' panels.
const BLOCK_VOXELS: usize = 5;
const PANEL_M: f64 = 1.5;
/// How far a changed block has moved, m.
const MOVED_M: (f64, f64) = (2.0, 6.0);
/// Share of the changed blocks that stand elsewhere; the rest are gone.
const MOVED_SHARE: f64 = 0.5;
/// How deep a panel is set back: the median, m, and the spread of its logarithm.
const DEPTH_M: (f64, f64) = (2.5, 0.9);
/// The point cloud's low things end here, m above the ground.
const LOW_M: f64 = 2.0;

/// Shares of what has changed since the map, 0 to 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Changes {
    /// Of the walls' panels.
    walls: f64,
    /// Of the leaves.
    leaves: f64,
    /// Of the other things under 2 m.
    low: f64,
    /// Of those above.
    tall: f64,
    seed: u64,
}

impl Changes {
    /// `--street-changes WALLS,LEAVES,LOW,TALL` with `--changes-seed K`.
    pub(crate) fn from_flags() -> Option<Self> {
        let value = |flag: &str| crate::flags::args().skip_while(|a| a != flag).nth(1);
        let shares: Vec<f64> = value("--street-changes")?
            .split(',')
            .filter_map(|v| v.parse().ok())
            .filter(|v| (0.0..=1.0).contains(v))
            .collect();
        let [walls, leaves, low, tall] = shares[..] else {
            panic!("--street-changes WALLS,LEAVES,LOW,TALL: four shares from 0 to 1");
        };
        Some(Self {
            walls,
            leaves,
            low,
            tall,
            seed: value("--changes-seed").map_or(0, |v| v.parse().expect("--changes-seed K")),
        })
    }

    /// Where a tree whose trunk was inferred at `at` has it: a few metres off.
    pub(crate) fn trunk(&self, at: (f64, f64)) -> (f64, f64) {
        let cell = |v: f64| (10.0 * v).round() as i64;
        let [_, far, way] = self.draws(6, (cell(at.0), cell(at.1), 0));
        let (east, north) = moved_by(far, way);
        (at.0 + east, at.1 + north)
    }

    /// Three uniform draws for the place `(i, j, k)`, of its own for each `kind`.
    fn draws(&self, kind: u64, (i, j, k): (i64, i64, i64)) -> [f64; 3] {
        let key = [self.seed, i as u64, j as u64, k as u64]
            .into_iter()
            .fold(kind, |key, v| {
                (key ^ v)
                    .wrapping_mul(0x9E37_79B9_7F4A_7C15)
                    .rotate_left(29)
            });
        [91, 92, 93].map(|salt| unit_hash(key, salt))
    }

    /// The range at which a beam along `dir` that meets the wall of `object` at
    /// `at`, `range` away, ends: there, or behind it where the panel is set back.
    pub(crate) fn behind_wall(
        &self,
        (object, normal): (u32, Vec3),
        (at, dir): (Vec3, Vec3),
        range: f64,
    ) -> f64 {
        if object >= TRUNK_OBJECT || crate::lidar3d::wall_side(normal).is_none() {
            return range;
        }
        let cell = |v: f64| (v / PANEL_M).floor() as i64;
        let [gone, a, b] = self.draws(
            1 + (u64::from(object) << 8),
            (cell(at.x), cell(at.y), cell(at.z)),
        );
        if gone >= self.walls {
            return range;
        }
        let normal_draw = (-2.0 * (1.0 - a).ln()).sqrt() * (std::f64::consts::TAU * b).cos();
        let depth = DEPTH_M.0 * (DEPTH_M.1 * normal_draw).exp();
        range + depth / normal.dot(dir).abs().max(0.05)
    }
}

/// East and north, m, from two uniform draws: how far in [`MOVED_M`], and where to.
fn moved_by(far: f64, way: f64) -> (f64, f64) {
    let far = MOVED_M.0 + far * (MOVED_M.1 - MOVED_M.0);
    let way = std::f64::consts::TAU * way;
    (far * way.cos(), far * way.sin())
}

impl Voxels {
    /// Moves a share of the blocks of voxels sideways, each with its height above
    /// the ground; nothing below [`VOXEL_CLEAR_BELOW_M`] lands where `clear` says
    /// the way is. Returns how many voxels moved.
    pub(super) fn change(
        &mut self,
        changes: Changes,
        ground_m: impl Fn(f64, f64) -> f64,
        clear: impl Fn(f64, f64) -> bool,
    ) -> usize {
        let block = (1_u64 << BLOCK_VOXELS) - 1;
        let low_levels = (LOW_M / VOXEL_M).floor() as usize;
        let mut landed: Vec<(usize, u64, u64)> = Vec::new();
        let mut moved = 0;
        for n in 0..self.bits.len() {
            if self.bits[n] == 0 {
                continue;
            }
            let (i, j) = (n % self.nx, n / self.nx);
            for level in (0..VOXEL_LEVELS).step_by(BLOCK_VOXELS) {
                let here = self.bits[n] & (block << level);
                let leaves = here & self.leaves[n];
                let solid_share = if level < low_levels {
                    changes.low
                } else {
                    changes.tall
                };
                for (kind, part, share) in [
                    (2, here & !leaves, solid_share),
                    (3, leaves, changes.leaves),
                ] {
                    let place = (
                        (i / BLOCK_VOXELS) as i64,
                        (j / BLOCK_VOXELS) as i64,
                        (level / BLOCK_VOXELS) as i64,
                    );
                    let [gone, far, way] = changes.draws(kind, place);
                    if part == 0 || gone >= share {
                        continue;
                    }
                    self.bits[n] &= !part;
                    moved += part.count_ones() as usize;
                    if changes.draws(kind + 2, place)[0] >= MOVED_SHARE {
                        continue;
                    }
                    let (east, north) = moved_by(far, way);
                    let to = |from: usize, by: f64| from as i64 + (by / VOXEL_M).round() as i64;
                    let (ti, tj) = (to(i, east), to(j, north));
                    if (0..self.nx as i64).contains(&ti) && (0..self.ny as i64).contains(&tj) {
                        let into = tj as usize * self.nx + ti as usize;
                        landed.push((into, part, if kind == 3 { part } else { 0 }));
                    }
                }
            }
        }
        let clear_levels = ((VOXEL_CLEAR_BELOW_M - self.base_m) / VOXEL_M).ceil() as u32;
        for (n, mut part, leaves) in landed {
            let x = self.x0 + ((n % self.nx) as f64 + 0.5) * VOXEL_M;
            let y = self.y0 + ((n / self.nx) as f64 + 0.5) * VOXEL_M;
            if clear(x, y) {
                part &= !((1_u64 << clear_levels) - 1);
            }
            self.leaves[n] = (self.leaves[n] & (self.bits[n] | !part)) | (leaves & part);
            self.bits[n] |= part;
            self.ground[n] = ground_m(x, y) as f32;
        }
        self.occupied = self.bits.iter().map(|b| b.count_ones() as usize).sum();
        moved
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block_of_voxels() -> Voxels {
        let (nx, ny) = (100, 100);
        let mut bits = vec![0; nx * ny];
        for j in 45..55 {
            for i in 45..55 {
                bits[j * nx + i] = 0b11_1111_1111;
            }
        }
        Voxels {
            x0: 0.0,
            y0: 0.0,
            base_m: 0.15,
            nx,
            ny,
            leaves: vec![0; nx * ny],
            ground: vec![0.0; nx * ny],
            occupied: 1000,
            bits,
            cleared: 0,
            eroded: 0,
            moved: (0, 0),
            vehicles: 0,
            crowns: Vec::new(),
        }
    }

    fn changes(share: f64) -> Changes {
        Changes {
            walls: share,
            leaves: share,
            low: share,
            tall: share,
            seed: 3,
        }
    }

    #[test]
    fn all_of_a_thing_moves_metres_away_and_never_onto_the_way() {
        let mut v = block_of_voxels();
        assert_eq!(v.change(changes(0.0), |_, _| 1.0, |_, _| false), 0);
        assert_eq!(v.occupied, 1000);
        // The way runs east past x = 18 m.
        let moved = v.change(changes(1.0), |_, _| 1.0, |x, _| x > 18.0);
        assert_eq!(moved, 1000);
        assert!(v.occupied > 0 && v.occupied < 1000);
        for n in (0..v.bits.len()).filter(|n| v.bits[*n] != 0) {
            let x = ((n % 100) as f64 + 0.5) * VOXEL_M;
            assert!(x <= 18.0 || v.bits[n] & 0xFF == 0, "{x}");
            assert_eq!(v.ground[n], 1.0);
        }
    }

    #[test]
    fn a_panel_set_back_is_so_from_everywhere() {
        let wall = (7, Vec3::new(0.0, -1.0, 0.0));
        let at = Vec3::new(3.0, 10.0, 2.0);
        let depth = |dir: Vec3| {
            let range = changes(1.0).behind_wall(wall, (at, dir), 10.0);
            (range - 10.0) * dir.y
        };
        let straight = depth(Vec3::new(0.0, 1.0, 0.0));
        assert!(straight > 0.1);
        assert!((straight - depth(Vec3::new(0.6, 0.8, 0.0))).abs() < 1.0e-9);
        let same = changes(0.0).behind_wall(wall, (at, Vec3::new(0.0, 1.0, 0.0)), 10.0);
        assert_eq!(same, 10.0);
    }
}
