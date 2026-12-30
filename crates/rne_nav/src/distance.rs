//! Distances to the nearest obstacle of an occupancy grid.

use crate::grid::{least_log_odds, OccupancyGrid};
use std::f64::consts::SQRT_2;

/// The distance in cells from every cell to the nearest one that is occupied with at least
/// `occupied_probability`, by a two-pass chamfer transform. Distances over `reach_cells` may
/// be infinite: only the part of the grid around its obstacles is computed.
pub fn obstacle_distances(
    grid: &OccupancyGrid,
    occupied_probability: f64,
    reach_cells: f64,
) -> Vec<f64> {
    let (width, height) = (grid.width(), grid.height());
    let mut distance = vec![f64::INFINITY; width * height];
    let Some(least) = least_log_odds(|p| p >= occupied_probability) else {
        return distance;
    };
    // The box around the obstacles: columns from `x0` to `x1` and rows from `y0` to `y1`.
    let (mut x0, mut x1, mut y0, mut y1) = (width, 0, height, 0);
    let rows = grid.log_odds().chunks_exact(width);
    for (y, (row, out)) in rows.zip(distance.chunks_exact_mut(width)).enumerate() {
        let Some(first) = row.iter().position(|&l| l >= least) else {
            continue;
        };
        let mut last = first;
        for (x, (&l, d)) in row.iter().zip(out).enumerate().skip(first) {
            if l >= least {
                *d = 0.0;
                last = x;
            }
        }
        (x0, x1) = (x0.min(first), x1.max(last + 1));
        (y0, y1) = (y0.min(y), y + 1);
    }
    if y0 >= y1 {
        return distance;
    }
    // A shortest way from an obstacle never leaves the box around it and where it ends.
    let grow = if reach_cells < (width + height) as f64 {
        reach_cells.max(0.0).ceil() as usize + 1
    } else {
        width + height
    };
    let (x0, x1) = (x0.saturating_sub(grow), (x1 + grow).min(width));
    let (y0, y1) = (y0.saturating_sub(grow), (y1 + grow).min(height));

    let none = vec![f64::INFINITY; x1 - x0];
    for y in y0..y1 {
        let (before, from) = distance.split_at_mut(y * width);
        let above = if y > y0 {
            &before[(y - 1) * width + x0..][..x1 - x0]
        } else {
            &none[..]
        };
        relax(&mut from[x0..x1], above, false);
    }
    for y in (y0..y1).rev() {
        let (to, after) = distance.split_at_mut((y + 1) * width);
        let below = if y + 1 < y1 {
            &after[x0..x1]
        } else {
            &none[..]
        };
        relax(&mut to[y * width + x0..][..x1 - x0], below, true);
    }
    distance
}

/// Shortens the distances of a row by way of the row done before it, `next`, and then of the cells
/// done before in the row itself, from its end if `reverse`.
fn relax(row: &mut [f64], next: &[f64], reverse: bool) {
    let n = row.len();
    let next = &next[..n];
    if n > 1 {
        row[0] = row[0].min(next[0] + 1.0).min(next[1] + SQRT_2);
        row[n - 1] = (row[n - 1].min(next[n - 1] + 1.0)).min(next[n - 2] + SQRT_2);
        for (cell, near) in row[1..n - 1].iter_mut().zip(next.windows(3)) {
            let diagonal = near[0].min(near[2]) + SQRT_2;
            *cell = cell.min(near[1] + 1.0).min(diagonal);
        }
    } else {
        row[0] = row[0].min(next[0] + 1.0);
    }
    let mut last = f64::INFINITY;
    let along = |cell: &mut f64| {
        last = cell.min(last + 1.0);
        *cell = last;
    };
    if reverse {
        row.iter_mut().rev().for_each(along);
    } else {
        row.iter_mut().for_each(along);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GridCoord, Pose2d};

    /// The transform over the whole grid, cell by cell.
    fn plainly(lethal: &[bool], width: usize, height: usize) -> Vec<f64> {
        let mut d: Vec<f64> = (lethal.iter())
            .map(|&l| if l { 0.0 } else { f64::INFINITY })
            .collect();
        let at = |d: &[f64], x: isize, y: isize| {
            if x < 0 || y < 0 || x >= width as isize || y >= height as isize {
                f64::INFINITY
            } else {
                d[y as usize * width + x as usize]
            }
        };
        for sign in [1, -1] {
            for i in 0..d.len() {
                let i = if sign > 0 { i } else { d.len() - 1 - i };
                let (x, y) = ((i % width) as isize, (i / width) as isize);
                d[i] = (d[i].min(at(&d, x - sign, y) + 1.0))
                    .min(at(&d, x, y - sign) + 1.0)
                    .min(at(&d, x - 1, y - sign) + SQRT_2)
                    .min(at(&d, x + 1, y - sign) + SQRT_2);
            }
        }
        d
    }

    #[test]
    fn distances_are_those_of_the_whole_grid_to_the_last_bit() {
        let mut random = 7_u32;
        let mut next = |n: usize| {
            random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (random >> 8) as usize % n
        };
        for round in 0..200 {
            let (width, height) = (1 + next(60), 1 + next(60));
            let mut grid = OccupancyGrid::new(width, height, 0.05, Pose2d::IDENTITY).unwrap();
            for _ in 0..next(12) {
                let (x, y) = (next(width) as isize, next(height) as isize);
                grid.apply_occupied(GridCoord { x, y }, 4.0);
            }
            let lethal: Vec<bool> = (0..width * height)
                .map(|i| {
                    let (x, y) = ((i % width) as isize, (i / width) as isize);
                    grid.probability(GridCoord { x, y }).unwrap() >= 0.65
                })
                .collect();
            let reach = [0.0, 3.5, 12.0, f64::INFINITY][round % 4];
            let all = plainly(&lethal, width, height);
            for (i, (&d, &right)) in (obstacle_distances(&grid, 0.65, reach).iter())
                .zip(&all)
                .enumerate()
            {
                let far = d.is_infinite() && right > reach;
                assert!(
                    d == right || far,
                    "round {round}, cell {i}: {d}, not {right}"
                );
            }
        }
    }
}
