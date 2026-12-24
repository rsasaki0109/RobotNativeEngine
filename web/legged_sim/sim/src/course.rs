//! The courses: height fields with the start on flat ground at one end and the finish at the other.
//!
//! Positions are in the Z-up locomotion frame of `rne_locomotion`: x along the course, y to the
//! left, z up. The height field itself is RNE's Y-up one, whose rows run along -y.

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
}

impl Kind {
    /// Every kind, in the order the page lists them.
    pub const ALL: [Self; 5] = [
        Self::Flat,
        Self::Rough,
        Self::Slope,
        Self::Blocks,
        Self::Stairs,
    ];

    /// The lowest, the usual and the highest level.
    pub fn levels(self) -> [f64; 3] {
        match self {
            Self::Flat => [0.0, 0.0, 0.0],
            Self::Rough => [2.0, 6.0, 14.0],
            Self::Slope => [4.0, 8.0, 20.0],
            Self::Blocks => [2.0, 4.0, 12.0],
            Self::Stairs => [2.0, 4.0, 12.0],
        }
    }
}

/// The height field of `kind` at `level` (clamped to [`Kind::levels`]). `seed` shapes the bumps.
pub fn terrain(kind: Kind, level: f64, seed: u64) -> ColliderShape {
    let [lowest, usual, highest] = kind.levels();
    let level = if level.is_finite() { level } else { usual }.clamp(lowest, highest);
    let columns = (SIZE_M[0] / CELL_M).round() as usize + 1;
    let rows = (SIZE_M[1] / CELL_M).round() as usize + 1;
    let bumps = (kind == Kind::Rough).then(|| {
        FractalTerrain {
            size_x_m: SIZE_M[0],
            size_z_m: SIZE_M[1],
            columns: columns as u32,
            rows: rows as u32,
            frequency_per_m: 0.5,
            amplitude_m: level * 0.01,
            ..FractalTerrain::default()
        }
        .heights_m(seed)
        .expect("the bumps are valid")
    });
    let mut heights = vec![0.0; rows * columns];
    for column in 0..columns {
        let x = column as f64 * CELL_M - 0.5 * SIZE_M[0];
        let across = profile(kind, level, x);
        for row in 0..rows {
            let index = row * columns + column;
            heights[index] = match &bumps {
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

/// Height at `x` of the courses that are the same all the way across.
fn profile(kind: Kind, level: f64, x: f64) -> f64 {
    match kind {
        Kind::Flat | Kind::Rough => 0.0,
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
