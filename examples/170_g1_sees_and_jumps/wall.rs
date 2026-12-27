//! Finding a wall on the map and where to vault over it.

use crate::leap::{middle, pair};
use crate::trial::HALF_STANCE_M;
use g1_parkour::vault::{Carry, VaultGoal};
use g1_parkour::walk::Foothold;
use g1_stepping_stones::eyes::{Eyes, CELL_M};
use rne_math::Vec3;

/// Walls the robot can vault: how high over the floor, and how thick. On the
/// map one looks up to a cell thicker at either face.
pub const HIGH_M: [f64; 2] = [0.345, 0.465];
pub const THICK_M: [f64; 2] = [0.09, 0.23];
/// The feet before the hands, which come down on the middle of the top, and
/// the feet behind them.
pub const BEFORE_M: f64 = 0.58;
pub const BEHIND_M: f64 = 0.62;
/// How fast the hands carry the body over.
pub const CARRY: Carry = Carry {
    speed_m_s: 1.396,
    raise_s: 0.237,
    ankle_rad: -0.789,
    landing_m: 0.551,
};
/// The hands to the left and right of the middle.
pub const HANDS_M: f64 = 0.27;
/// How far ahead and aside it looks for a wall.
const AHEAD_M: f64 = 2.2;
const ASIDE_M: f64 = 0.3;
/// The floor in the shadow of the wall is taken to go on as it is seen no
/// further behind it than this.
const SHADOW_M: f64 = 1.1;

/// A wall across the way, and the place in front of it.
#[derive(Clone, Copy, Debug)]
pub struct Wall {
    pub near_x_m: f64,
    pub far_x_m: f64,
    pub top_m: f64,
    pub from: [Foothold; 2],
}

impl Wall {
    /// How high it is over the floor, and how thick.
    pub fn size(&self) -> (f64, f64) {
        (
            self.top_m - middle(&self.from).y,
            self.far_x_m - self.near_x_m,
        )
    }

    /// Hands on its top, and feet behind it.
    pub fn goal(&self) -> VaultGoal {
        let from = middle(&self.from);
        let (high, _) = self.size();
        let hand_x = 0.5 * (self.near_x_m + self.far_x_m);
        VaultGoal {
            hands: [-HANDS_M, HANDS_M].map(|z| Vec3::new(hand_x, self.top_m, from.z + z)),
            to: self.from.map(|foot| Foothold {
                sole: Vec3::new(hand_x + BEHIND_M, foot.sole.y, foot.sole.z),
                ..foot
            }),
            clear_x_m: self.far_x_m + 0.03,
            carry: Some(CARRY),
            style: crate::skill::vault_style(high),
        }
    }
}

/// How far on from `at` the way is free of anything that stands up.
pub fn free_to(eyes: &Eyes, at: Vec3) -> f64 {
    let count = (AHEAD_M / CELL_M) as i32;
    let ahead = (0..count).map(|k| at.x + CELL_M * f64::from(k));
    let mut ahead = ahead.filter(|x| {
        [-HALF_STANCE_M, 0.0, HALF_STANCE_M]
            .iter()
            .all(|z| eyes.top(*x, at.z + z).is_some_and(|top| top > at.y + 0.25))
    });
    ahead.next().unwrap_or(f64::INFINITY)
}

/// The nearest wall on from about `at`, the middle of the feet, that can be
/// vaulted.
pub fn choose(eyes: &Eyes, at: Vec3) -> Option<Wall> {
    let count = (ASIDE_M / 0.04).round() as i32;
    (-count..=count)
        .filter_map(|j| {
            let aside = 0.04 * f64::from(j);
            Some((aside.abs(), across(eyes, at, at.z + aside)?))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, wall)| wall)
}

/// The wall across the lane at `z`.
fn across(eyes: &Eyes, at: Vec3, z: f64) -> Option<Wall> {
    let lanes = [
        -HANDS_M - 0.04,
        -HANDS_M + 0.04,
        -HALF_STANCE_M,
        HALF_STANCE_M,
    ];
    let lanes = [&lanes[..], &[HANDS_M - 0.04, HANDS_M + 0.04]].concat();
    let floor = at.y;
    // Its top at `x`, if there is one in every lane.
    let top = |x: f64| -> Option<f64> {
        let heights = lanes.iter().map(|lane| eyes.top(x, z + lane));
        let heights: Vec<f64> = heights.collect::<Option<_>>()?;
        let low = heights.iter().copied().fold(f64::INFINITY, f64::min);
        let high = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        (low > floor + 0.2 && high - low < 0.05).then_some(0.5 * (low + high))
    };
    let origin = eyes.map.origin().x_m;
    let first = ((at.x - origin) / CELL_M).floor() as i32;
    let x = |column: i32| origin + CELL_M * f64::from(column);
    let columns: Vec<(i32, f64)> = (first..first + (AHEAD_M / CELL_M) as i32)
        .filter_map(|column| Some((column, top(x(column) + 0.5 * CELL_M)?)))
        .collect();
    let (near, _) = *columns.first()?;
    let run: Vec<f64> = columns
        .iter()
        .zip(near..)
        .take_while(|((column, _), expected)| column == expected)
        .map(|((_, top), _)| *top)
        .collect();
    // The near face lies in the first cell, and noise smears it toward the eyes.
    let (near_x_m, far_x_m) = (x(near + 1), x(near + run.len() as i32));
    let mut tops = run;
    tops.sort_by(f64::total_cmp);
    let top_m = tops[tops.len() / 2];
    let from = pair(eyes, 0.5 * (near_x_m + far_x_m) - BEFORE_M, z)?;
    let wall = Wall {
        near_x_m,
        far_x_m,
        top_m,
        from,
    };
    let (high, thick) = wall.size();
    let within = |value: f64, range: [f64; 2]| (range[0]..=range[1]).contains(&value);
    let level = (middle(&from).y - floor).abs() < 0.03;
    // The first floor seen behind the wall, out of its shadow.
    let behind = (0..(SHADOW_M / CELL_M) as i32)
        .find_map(|k| pair(eyes, far_x_m + 0.2 + CELL_M * f64::from(k), z))?;
    let goes_on = (middle(&behind).y - middle(&from).y).abs() < 0.03;
    (within(high, HIGH_M) && within(thick, THICK_M) && level && goes_on).then_some(wall)
}
