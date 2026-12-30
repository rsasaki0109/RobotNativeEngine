//! The courses: height fields with the start on flat ground at one end and the finish at the other.
//!
//! Positions are in the Z-up locomotion frame of `rne_locomotion`: x along the course, y to the
//! left, z up. The height field itself is RNE's Y-up one, whose rows run along -y.

use rne_locomotion::go2_learning::SplitMix64;
use rne_math::Vec3;
use rne_physics::{ColliderShape, FractalTerrain};
use serde::{Deserialize, Serialize};

/// Extent of every course along x and y, in metres, centred on the origin.
pub const SIZE_M: [f64; 2] = [20.0, 8.0];
/// Distance between height samples, in metres. A riser slopes over one cell.
pub const CELL_M: f64 = 0.04;
/// Where the robot starts, facing +x.
pub const START_X_M: f64 = -8.0;
/// The finish line.
pub const FINISH_X_M: f64 = 7.0;
/// Depth of a stair's tread, in metres.
const TREAD_M: f64 = 0.4;
/// Stairs up, and as many down.
const STAIRS: f64 = 5.0;

/// What lies between the start and the finish.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    /// Level ground.
    #[default]
    Flat,
    /// Fractal bumps; the level is their amplitude in cm.
    Rough,
    /// A ramp up, a flat top and a ramp down; the level is their angle in degrees.
    Slope,
    /// Four platforms across the course; the level is their height in cm.
    Blocks,
    /// Five stairs up, a landing and five down; the level is one riser in cm.
    Stairs,
    /// Rooms on two floors, joined by five stairs and by a ramp; the level is one riser in cm.
    House,
    /// A field without walls: a bank and a gully across it, each with one gentle way over, rocks and
    /// trees. The level is the steepness of the gentle ways in degrees.
    Field,
}

impl Kind {
    /// Every kind, in the order the page lists them.
    pub const ALL: [Self; 7] = [
        Self::Flat,
        Self::Rough,
        Self::Slope,
        Self::Blocks,
        Self::Stairs,
        Self::House,
        Self::Field,
    ];

    /// The lowest, the usual and the highest level.
    pub fn levels(self) -> [f64; 3] {
        match self {
            Self::Flat => [0.0, 0.0, 0.0],
            Self::Rough => [2.0, 6.0, 14.0],
            Self::Slope => [4.0, 8.0, 20.0],
            Self::Blocks => [2.0, 4.0, 12.0],
            Self::Stairs => [2.0, 4.0, 12.0],
            Self::House => [2.0, 6.0, 12.0],
            Self::Field => [8.0, 14.0, 20.0],
        }
    }

    /// Where the walk ends on a course the robot has to find its way through.
    pub fn goal_m(self) -> Option<[f64; 2]> {
        match self {
            Self::House => Some(HOUSE_GOAL_M),
            Self::Field => Some(FIELD_GOAL_M),
            _ => None,
        }
    }
}

/// The height field of `kind` at `level` (clamped to [`Kind::levels`]). `seed` shapes the bumps.
pub fn terrain(kind: Kind, level: f64, seed: u64) -> ColliderShape {
    let blocks = (kind == Kind::House).then(|| blocks(seed, false));
    shape(kind, level, seed, &blocks.unwrap_or_default())
}

/// [`Kind::House`] with low tables where the boxes are otherwise, and these tables.
pub fn house_with_tables(level: f64, seed: u64) -> (ColliderShape, Vec<Block>) {
    let tables = blocks(seed, true);
    (shape(Kind::House, level, seed, &tables), tables)
}

fn clamped(kind: Kind, level: f64) -> f64 {
    let [lowest, usual, highest] = kind.levels();
    if level.is_finite() { level } else { usual }.clamp(lowest, highest)
}

fn shape(kind: Kind, level: f64, seed: u64, blocks: &[Block]) -> ColliderShape {
    let level = clamped(kind, level);
    let columns = (SIZE_M[0] / CELL_M).round() as usize + 1;
    let rows = (SIZE_M[1] / CELL_M).round() as usize + 1;
    let bumps_m = match kind {
        Kind::Rough => Some(level * 0.01),
        Kind::Field => Some(FIELD_BUMPS_M),
        _ => None,
    };
    let bumps = bumps_m.map(|amplitude_m| {
        FractalTerrain {
            size_x_m: SIZE_M[0],
            size_z_m: SIZE_M[1],
            columns: columns as u32,
            rows: rows as u32,
            frequency_per_m: 0.5,
            amplitude_m,
            ..FractalTerrain::default()
        }
        .heights_m(seed)
        .expect("the bumps are valid")
    });
    let field = (kind == Kind::Field).then(|| Field::new(level, seed));
    let mut heights = vec![0.0; rows * columns];
    for column in 0..columns {
        let x = column as f64 * CELL_M - 0.5 * SIZE_M[0];
        let across = profile(kind, level, x);
        for row in 0..rows {
            let index = row * columns + column;
            let y = 0.5 * SIZE_M[1] - row as f64 * CELL_M;
            heights[index] = match &bumps {
                _ if kind == Kind::House => house(level * 0.01, blocks, x, y),
                Some(bumps) if field.is_some() => field
                    .as_ref()
                    .map_or(0.0, |field| field.height_m(x, y, bumps[index])),
                // Level ground at both ends.
                Some(bumps) => {
                    bumps[index] * ((x + 7.0).min(FINISH_X_M - 0.5 - x) / 1.5).clamp(0.0, 1.0)
                }
                None => across,
            };
        }
    }
    ColliderShape::HeightField {
        nrows: rows as u32,
        ncols: columns as u32,
        heights_m: heights.into(),
        scale: Vec3::new(SIZE_M[0], 1.0, SIZE_M[1]),
    }
}

/// Height of the walls of [`Kind::House`] above the lower floor, in metres.
pub const WALL_M: f64 = 1.8;
/// Where the walk through [`Kind::House`] ends: in the far room upstairs.
pub const HOUSE_GOAL_M: [f64; 2] = [8.3, 2.4];
/// Walls, as the least and the greatest x and y.
const WALLS: [[f64; 4]; 10] = [
    // Around it all.
    [-10.0, 10.0, 3.7, 4.0],
    [-10.0, 10.0, -4.0, -3.7],
    [-10.0, -9.7, -4.0, 4.0],
    [9.7, 10.0, -4.0, 4.0],
    // Between the first room and the hall, with a doorway.
    [-5.1, -4.9, -4.0, 0.9],
    [-5.1, -4.9, 2.2, 4.0],
    // Between the stairs and the ramp.
    [0.0, 3.5, -1.4, 0.9],
    // Between the two rooms upstairs, with a doorway.
    [6.2, 6.4, -4.0, -0.7],
    [6.2, 6.4, 0.7, 4.0],
    // A column in the hall.
    [-1.9, -1.6, -1.5, -1.2],
];
/// Things in the way that are lower than the walls: x and y of the middle, half the extents,
/// and the height above their floor.
const BOXES: [[f64; 5]; 4] = [
    [-6.4, -0.2, 0.25, 0.45, 0.25],
    [-3.0, 1.0, 0.40, 0.25, 0.30],
    [-3.2, -2.3, 0.30, 0.30, 0.20],
    [5.0, -1.8, 0.30, 0.40, 0.25],
];
/// How far `seed` moves each of them along x and y, at most.
const BOX_MOVE_M: f64 = 0.35;

/// Heights of the tables, in metres; `seed` says which stands where.
const TABLES_M: [f64; 4] = [0.25, 0.30, 0.35, 0.40];

/// A box or a table in the house.
#[derive(Clone, Copy, Debug)]
pub struct Block {
    /// Its middle, along x and y.
    pub at_m: [f64; 2],
    /// Half of what it takes along x and y.
    pub half_m: [f64; 2],
    /// Its height above the floor it stands on.
    pub height_m: f64,
}

fn blocks(seed: u64, tables: bool) -> Vec<Block> {
    let mut moves = SplitMix64(seed ^ 0x484f_5553_4500_0001);
    let mut heights = TABLES_M;
    let mut chance = SplitMix64(seed ^ 0x5441_424c_4500_0001);
    for i in (1..heights.len()).rev() {
        heights.swap(i, (chance.uniform() * (i + 1) as f64) as usize % (i + 1));
    }
    let mut moved = |middle: f64| middle + (2.0 * moves.uniform() - 1.0) * BOX_MOVE_M;
    let each = BOXES.into_iter().zip(heights);
    each.map(|([x, y, half_x, half_y, box_m], table_m)| Block {
        at_m: [moved(x), moved(y)],
        half_m: [half_x, half_y],
        height_m: if tables { table_m } else { box_m },
    })
    .collect()
}

/// Height at (`x`, `y`) of [`Kind::House`] with stairs of `riser` metres.
fn house(riser: f64, blocks: &[Block], x: f64, y: f64) -> f64 {
    let within = |[x0, x1, y0, y1]: [f64; 4]| (x0..=x1).contains(&x) && (y0..=y1).contains(&y);
    if WALLS.into_iter().any(within) {
        return WALL_M;
    }
    let up = riser * STAIRS;
    let floor = if y > 0.0 {
        // Stairs from x = 1.5, the last riser at the edge of the upper floor.
        ((x - 1.5) / TREAD_M).floor().clamp(-1.0, STAIRS - 1.0) * riser + riser
    } else {
        (x / 3.5).clamp(0.0, 1.0) * up
    };
    for block in blocks {
        let off = |i: usize, v: f64| (v - block.at_m[i]).abs() <= block.half_m[i];
        if off(0, x) && off(1, y) {
            return floor + block.height_m;
        }
    }
    // A sill in the first doorway.
    if within([-5.1, -4.9, -4.0, 4.0]) {
        return 0.04;
    }
    floor
}

/// Where the walk through [`Kind::Field`] ends: beyond the bank and the gully.
pub const FIELD_GOAL_M: [f64; 2] = [7.5, 0.0];
/// Bumps all over the field, in metres.
const FIELD_BUMPS_M: f64 = 0.05;
/// A hedge around the field: how thick, and how high above the ground.
const HEDGE_M: [f64; 2] = [0.3, 0.6];
/// The middles of the bank and of the gully, along x; how wide the bank's top and the gully's
/// floor are, and how long the gentle way up or down is.
const BANK_X_M: f64 = -3.0;
const GULLY_X_M: f64 = 3.2;
const FLAT_M: f64 = 0.8;
const GENTLE_M: f64 = 2.0;
/// Steepness of their sides everywhere else (rise over run).
const STEEP: f64 = 1.0;
/// Half the width of the gentle way, and over how much more its sides turn steep.
const WAY_M: [f64; 2] = [0.9, 0.6];
const ROCKS: usize = 10;
const TREES: usize = 5;
/// Radius and height of the trees, which are bare trunks.
const TREE_M: [f64; 2] = [0.12, 2.0];

/// What `seed` makes of [`Kind::Field`].
struct Field {
    /// Height of the bank, and depth of the gully.
    rise_m: f64,
    /// Where across the field the ways over the bank and through the gully are.
    ways_y_m: [f64; 2],
    /// Middle, radius and height of each rock.
    rocks: Vec<[f64; 4]>,
    trees: Vec<[f64; 2]>,
}

impl Field {
    fn new(level: f64, seed: u64) -> Self {
        let mut chance = SplitMix64(seed ^ 0x4649_454c_4400_0001);
        let mut within = |least: f64, most: f64| least + (most - least) * chance.uniform();
        // On opposite sides, so that the way winds.
        let side = if within(-1.0, 1.0) < 0.0 { -1.0 } else { 1.0 };
        let ways_y_m = [side * within(1.0, 2.4), -side * within(1.0, 2.4)];
        let mut things: Vec<[f64; 4]> = Vec::new();
        while things.len() < ROCKS + TREES {
            let rock = things.len() < ROCKS;
            let (radius, height) = if rock {
                (within(0.2, 0.45), within(0.2, 0.5))
            } else {
                (TREE_M[0], TREE_M[1])
            };
            let (x, y) = (within(-7.0, 8.0), within(-3.4, 3.4));
            // Room at both ends and on the ways, and to pass between any two.
            let ends = [[START_X_M, 0.0], FIELD_GOAL_M];
            let clear = ends
                .iter()
                .all(|end| (x - end[0]).hypot(y - end[1]) > 1.2 + radius)
                && [BANK_X_M, GULLY_X_M]
                    .iter()
                    .zip(ways_y_m)
                    .all(|(way_x, way_y)| {
                        (x - way_x).abs() > 0.5 * FLAT_M + GENTLE_M + 0.6
                            || (y - way_y).abs() > 1.3 + radius
                    })
                && things.iter().all(|[other_x, other_y, other, _]| {
                    (x - other_x).hypot(y - other_y) > radius + other + 0.9
                });
            if clear {
                things.push([x, y, radius, height]);
            }
        }
        let trees = things.split_off(ROCKS).into_iter().map(|[x, y, ..]| [x, y]);
        Self {
            rise_m: GENTLE_M * level.to_radians().tan(),
            ways_y_m,
            trees: trees.collect(),
            rocks: things,
        }
    }

    /// Height at (`x`, `y`), with `bump` metres of the bumps there.
    fn height_m(&self, x: f64, y: f64, bump: f64) -> f64 {
        // How much of the bank or the gully there is, from 0 to 1.
        let part = |middle: f64, way_y: f64| {
            let beside = (((y - way_y).abs() - WAY_M[0]) / WAY_M[1]).clamp(0.0, 1.0);
            let steep_m = self.rise_m / STEEP;
            let side_m = GENTLE_M + (steep_m - GENTLE_M) * beside;
            (1.0 - ((x - middle).abs() - 0.5 * FLAT_M) / side_m).clamp(0.0, 1.0)
        };
        let [over, through] = self.ways_y_m;
        let shape = part(BANK_X_M, over) - part(GULLY_X_M, through);
        // Level where the robot stands at the start.
        let from_start = (x - START_X_M).hypot(y);
        let mut height = self.rise_m * shape + bump * ((from_start - 0.7) / 1.5).clamp(0.0, 1.0);
        for [rock_x, rock_y, radius, rock] in &self.rocks {
            let off = (x - rock_x).hypot(y - rock_y) / radius;
            if off < 1.0 {
                height += rock * (1.0 - off * off).sqrt();
            }
        }
        if self
            .trees
            .iter()
            .any(|[tree_x, tree_y]| (x - tree_x).hypot(y - tree_y) < TREE_M[0])
        {
            height += TREE_M[1];
        }
        let edge = (0.5 * SIZE_M[0] - x.abs()).min(0.5 * SIZE_M[1] - y.abs());
        if edge <= HEDGE_M[0] {
            height += HEDGE_M[1];
        }
        height
    }
}

/// Height at `x` of the courses that are the same all the way across.
fn profile(kind: Kind, level: f64, x: f64) -> f64 {
    match kind {
        Kind::Flat | Kind::Rough | Kind::House | Kind::Field => 0.0,
        Kind::Slope => (4.0f64).min(5.0 - x.abs()).max(0.0) * level.to_radians().tan(),
        Kind::Blocks => {
            // Tops 1.6 m long every 2.8 m, from x = -5.4 to 4.6.
            let along = x + 5.4;
            let on = (0.0..10.0).contains(&along) && along.rem_euclid(2.8) < 1.6;
            f64::from(u8::from(on)) * level * 0.01
        }
        Kind::Stairs => {
            let from_landing = x.abs() - 1.0;
            let down = (from_landing / TREAD_M).ceil().max(0.0);
            (STAIRS - down).max(0.0) * level * 0.01
        }
    }
}
