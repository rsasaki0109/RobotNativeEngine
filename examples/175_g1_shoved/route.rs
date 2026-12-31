//! Picking places for the feet: the cheapest way over good ones a few steps
//! ahead, and the best one near where balance wants the next foot.

use crate::rough::Sight;
use rne_math::Vec3;
use std::collections::BTreeMap;

/// Places are this far apart.
const CELL_M: f64 = 0.02;
/// Steps looked ahead, and ways kept after each.
const AHEAD: usize = 6;
const KEPT: usize = 40;
/// How far a step goes ahead of the other foot and beside it, in cells, and
/// how far it best goes.
const LONG: [i64; 2] = [2, 17];
const WIDE: [i64; 2] = [8, 18];
pub(crate) const STRIDE_M: f64 = 0.22;
const WIDE_M: f64 = 0.24;
/// Highest step up or down.
const HIGH_M: f64 = 0.13;
/// Worth of a meter gained.
const GAIN: f64 = 4.0;
/// Feet up to this far from the line cost nothing.
const BESIDE_M: f64 = 0.2;
/// How far a step may stray from the one meant before for a price of one, and
/// the most that is asked for that.
const STRAY_M: f64 = 0.05;
const STRAY_MOST: f64 = 6.0;
/// Toes this far ahead of the middle of a sole catch on what is this much
/// higher.
const TOES_M: f64 = 0.06;
const CATCHES_M: f64 = 0.015;
/// Deeper than this is all the same.
const DEEP_M: f64 = 0.5;
/// How far around the wanted place to look, in cells.
const AROUND: [i64; 2] = [10, 7];
/// What a meter squared off that place costs when picking, and going
/// elsewhere than meant a moment ago.
const OFF: f64 = 100.0;
const CHANGES: f64 = 0.02;

type Cell = [i64; 2];

/// What is asked for a place that is not good.
struct Prices {
    /// On an edge, not level or not seen; and more for each meter that it is
    /// deep beside it.
    edge: f64,
    deep: f64,
    /// Little room around the sole.
    tight: f64,
    /// Something higher right before the toes.
    catches: f64,
}

const PLANNED: Prices = Prices {
    edge: 12.0,
    deep: 50.0,
    tight: 1.5,
    catches: 1.5,
};
const PICKED: Prices = Prices {
    edge: 1.0,
    deep: 5.0,
    tight: 0.1,
    catches: 0.1,
};

struct Way {
    price: f64,
    cells: Vec<Cell>,
    height_m: f64,
}

fn cell(at: Vec3) -> Cell {
    [at.x, at.z].map(|v| (v / CELL_M).round() as i64)
}

fn middle(cell: Cell) -> [f64; 2] {
    cell.map(|v| CELL_M * v as f64)
}

/// What a place costs for a foot whose fellow stands at `from_m`.
fn judge(sight: &dyn Sight, at: Cell, from_m: f64, prices: &Prices) -> f64 {
    let [x, z] = middle(at);
    let place = sight.place(x, z);
    if !place.stands || (place.highest_m - from_m).abs() > HIGH_M {
        let deep_m = place.highest_m.max(from_m) - place.lowest_m;
        return prices.edge + prices.deep * deep_m.min(DEEP_M);
    }
    let ahead_m = sight.place(x + TOES_M, z).highest_m;
    let catches = ahead_m > place.highest_m + CATCHES_M;
    (if place.roomy { 0.0 } else { prices.tight }) + if catches { prices.catches } else { 0.0 }
}

/// The best place near `wish` that is within reach. It stays the one `meant`
/// a moment ago unless another is clearly better.
pub(crate) fn pick(
    sight: &dyn Sight,
    wish: Vec3,
    stand_m: f64,
    meant: Option<Vec3>,
    reaches: impl Fn(Vec3) -> bool,
) -> Vec3 {
    let [column, row] = cell(wish);
    let mut best = (f64::INFINITY, wish);
    for i in -AROUND[0]..=AROUND[0] {
        for j in -AROUND[1]..=AROUND[1] {
            let at = [column + i, row + j];
            let [x, z] = middle(at);
            let to = Vec3::new(x, 0.0, z);
            if !reaches(to) {
                continue;
            }
            let changes = meant.is_some_and(|meant| cell(meant) != at);
            let price = OFF * (to - wish).length_squared()
                + judge(sight, at, stand_m, &PICKED)
                + if changes { CHANGES } else { 0.0 };
            if price < best.0 {
                best = (price, to);
            }
        }
    }
    best.1
}

/// The next steps from standing on `stand`, the first to that `side` (-1 or
/// 1), near those `meant` before if these are still good.
pub(crate) fn plan(sight: &dyn Sight, stand: Vec3, side: f64, meant: &[Vec3]) -> Vec<Vec3> {
    let mut ways = vec![Way {
        price: 0.0,
        cells: vec![cell(stand)],
        height_m: stand.y,
    }];
    let mut side = side as i64;
    for depth in 0..AHEAD {
        // Each place reached: for what price, from which way, and its height.
        let mut next: BTreeMap<Cell, (f64, usize, f64)> = BTreeMap::new();
        // Coarser further on.
        let every = if depth == 0 { 1 } else { 2 };
        for (index, way) in ways.iter().enumerate() {
            let from = way.cells[depth];
            for ahead in (LONG[0]..=LONG[1]).step_by(every) {
                for aside in (WIDE[0]..=WIDE[1]).step_by(every) {
                    let to = [from[0] + ahead, from[1] + side * aside];
                    let [x, z] = middle(to);
                    let height_m = sight.place(x, z).highest_m;
                    let up = height_m - way.height_m;
                    // What has not been seen is infinitely low.
                    if up.abs() > HIGH_M {
                        continue;
                    }
                    let strays = meant.get(depth).map_or(0.0, |meant| {
                        let by = Vec3::new(x - meant.x, 0.0, z - meant.z).length();
                        (by / STRAY_M).powi(2).min(STRAY_MOST)
                    });
                    let price = way.price
                        + judge(sight, to, way.height_m, &PLANNED)
                        + ((CELL_M * ahead as f64 - STRIDE_M) / 0.08).powi(2)
                        + ((CELL_M * aside as f64 - WIDE_M) / 0.05).powi(2)
                        + (up / 0.08).powi(2)
                        + ((z.abs() - BESIDE_M).max(0.0) / 0.1).powi(2)
                        + strays;
                    let best = next.entry(to).or_insert((f64::INFINITY, 0, 0.0));
                    if price < best.0 {
                        *best = (price, index, height_m);
                    }
                }
            }
        }
        let mut found: Vec<_> = next.into_iter().collect();
        let worth = |(to, (price, ..)): &(Cell, (f64, usize, f64))| price - GAIN * middle(*to)[0];
        found.sort_by(|a, b| worth(a).total_cmp(&worth(b)));
        found.truncate(KEPT);
        if found.is_empty() {
            break;
        }
        ways = found
            .into_iter()
            .map(|(to, (price, index, height_m))| {
                let mut cells = ways[index].cells.clone();
                cells.push(to);
                Way {
                    price,
                    cells,
                    height_m,
                }
            })
            .collect();
        side = -side;
    }
    ways[0].cells[1..]
        .iter()
        .map(|cell| {
            let [x, z] = middle(*cell);
            Vec3::new(x, sight.place(x, z).highest_m, z)
        })
        .collect()
}
