//! `--standing-only`: what the point cloud shows that was only passing.
//!
//! An airborne survey freezes whoever crossed the street as the plane flew
//! over: Shibuya's scramble crossing stands full of people 1.7 m tall, and the
//! roads full of cars. But the plane passes over every place several times,
//! minutes to hours apart. Where a solid thing stands, no pass ever sees the
//! ground; where people wait, some pass does.

use std::collections::HashMap;

/// One laser return, near the route.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Return {
    /// East and north, m.
    pub(crate) at: (f64, f64),
    /// Height above the ground, m.
    pub(crate) height_m: f64,
    /// Whether the pulse had more than one return (leaves).
    pub(crate) several: bool,
    /// When the plane saw it, s; NaN if the file does not say.
    pub(crate) time_s: f64,
}

/// The cell what stands is judged in, m.
const CELL_M: f64 = 0.3;
/// Returns up to this high saw the ground, m.
const GROUND_BELOW_M: f64 = 0.25;
/// What is judged is this high, m: lower is a kerb, higher no vehicle.
const JUDGED_M: (f64, f64) = (0.4, 4.2);
/// Two passes of the plane are at least this far apart, s (the scanner
/// looks at a place twice within seconds, ahead and behind).
const PASS_GAP_S: f64 = 60.0;
/// A solid thing's cell has at least so many returns,
const SOLID_MIN_RETURNS: u32 = 4;
/// and at most this share of them from the ground.
const SOLID_MAX_GROUND: f64 = 0.1;
/// Seen this high on two passes, it is a pole, a sign or a tree, m.
const TALL_M: (f64, f64) = (2.2, 9.0);
/// A thin thing (a railing) has its top as high on three passes, m.
const SAME_TOP_M: f64 = 0.12;

/// What the passes saw of a cell.
#[derive(Clone, Default)]
struct Cell {
    returns: u32,
    ground: u32,
    standing: u32,
    leafy: u32,
    /// Bit per pass: looked there, saw something standing, saw it tall.
    looked: u64,
    stood: u64,
    tall: u64,
    /// The highest standing return of each pass that saw one.
    tops: Vec<(u32, f64)>,
}

impl Cell {
    fn solid(&self) -> bool {
        self.standing > 0
            && self.returns >= SOLID_MIN_RETURNS
            && f64::from(self.ground) <= SOLID_MAX_GROUND * f64::from(self.returns)
            && self.stood.count_ones() >= 2
    }

    /// Whether it stands there by itself, whatever is next to it.
    fn stands(&self) -> bool {
        let mut tops: Vec<f64> = self.tops.iter().map(|t| t.1).collect();
        tops.sort_by(f64::total_cmp);
        self.looked.count_ones() < 2
            || self.tall.count_ones() >= 2
            || 2 * self.leafy > self.standing
            || tops.windows(3).any(|t| t[2] - t[0] < SAME_TOP_M)
            || self.solid()
    }
}

/// The pass each return belongs to: times over [`PASS_GAP_S`] apart are
/// others.
fn passes(returns: &[Return]) -> Vec<u32> {
    let mut times: Vec<f64> = returns
        .iter()
        .map(|r| r.time_s)
        .filter(|t| t.is_finite())
        .collect();
    times.sort_by(f64::total_cmp);
    let starts: Vec<f64> = times
        .windows(2)
        .filter(|t| t[1] - t[0] > PASS_GAP_S)
        .map(|t| t[1])
        .collect();
    returns
        .iter()
        .map(|r| starts.partition_point(|s| *s <= r.time_s).min(63) as u32)
        .collect()
}

/// Whether each return is of something that was only passing. Where only one
/// pass looked, nothing is.
pub(crate) fn passing(returns: &[Return]) -> Vec<bool> {
    let key = |r: &Return| {
        (
            (r.at.0 / CELL_M).floor() as i64,
            (r.at.1 / CELL_M).floor() as i64,
        )
    };
    let judged = |r: &Return| r.height_m > JUDGED_M.0 && r.height_m < JUDGED_M.1;
    let mut cells: HashMap<(i64, i64), Cell> = HashMap::new();
    for (r, pass) in returns.iter().zip(passes(returns)) {
        let cell = cells.entry(key(r)).or_default();
        let bit = 1_u64 << pass;
        cell.returns += 1;
        cell.looked |= bit;
        cell.ground += u32::from(r.height_m <= GROUND_BELOW_M);
        if r.height_m > TALL_M.0 && r.height_m < TALL_M.1 {
            cell.tall |= bit;
        }
        if judged(r) {
            cell.standing += 1;
            cell.leafy += u32::from(r.several);
            cell.stood |= bit;
            match cell.tops.iter_mut().find(|t| t.0 == pass) {
                Some(top) => top.1 = top.1.max(r.height_m),
                None => cell.tops.push((pass, r.height_m)),
            }
        }
    }
    let solid = |(i, j): (i64, i64)| cells.get(&(i, j)).is_some_and(Cell::solid);
    // The edge of a solid thing shares its cell with the ground beside it.
    let edge = |(i, j): (i64, i64)| (-1..=1).any(|di| (-1..=1).any(|dj| solid((i + di, j + dj))));
    let gone: HashMap<(i64, i64), bool> = cells
        .iter()
        .map(|(&k, c)| (k, !c.stands() && !edge(k)))
        .collect();
    returns.iter().map(|r| judged(r) && gone[&key(r)]).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 6 m x 6 m street seen on four passes, 20 minutes apart, a return
    /// every 0.15 m; `height` says how high it is at a place on a pass.
    fn seen(height: impl Fn(f64, f64, usize) -> f64) -> Vec<Return> {
        let mut out = Vec::new();
        for pass in 0..4 {
            for k in 0..1600 {
                let at = (
                    (f64::from(k % 40) + 0.5) * 0.15,
                    (f64::from(k / 40) + 0.5) * 0.15,
                );
                out.push(Return {
                    at,
                    height_m: height(at.0, at.1, pass),
                    several: false,
                    time_s: 1200.0 * pass as f64 + f64::from(k) * 1.0e-3,
                });
            }
        }
        out
    }

    fn share_gone(returns: &[Return]) -> f64 {
        let gone = passing(returns);
        let standing = returns.iter().filter(|r| r.height_m > 0.4).count();
        gone.iter().filter(|g| **g).count() as f64 / standing as f64
    }

    #[test]
    fn a_crowd_that_changes_goes_and_a_planter_stays() {
        let person = |x: f64, y: f64, pass: usize| {
            let shift = [0.0, 0.7, 1.1, 0.4][pass];
            (x + shift).rem_euclid(1.3) < 0.45 && (y + 0.6 * shift).rem_euclid(1.3) < 0.45
        };
        let crowd = seen(|x, y, pass| {
            if person(x, y, pass) {
                1.5 + 0.13 * pass as f64
            } else {
                0.0
            }
        });
        assert!(share_gone(&crowd) > 0.95, "{}", share_gone(&crowd));
        let planter = seen(|x, y, _| {
            let inside = (1.0..3.0).contains(&x) && (1.0..2.0).contains(&y);
            f64::from(u8::from(inside)) * 0.8
        });
        assert_eq!(share_gone(&planter), 0.0);
    }

    #[test]
    fn a_car_seen_on_one_pass_goes_and_a_railing_stays() {
        let car = seen(|x, _, pass| if pass == 2 && x < 4.0 { 1.4 } else { 0.0 });
        assert_eq!(share_gone(&car), 1.0);
        let railing = seen(|x, _, _| if (1.2..1.35).contains(&x) { 0.9 } else { 0.0 });
        assert_eq!(share_gone(&railing), 0.0);
    }

    #[test]
    fn one_pass_alone_judges_nothing() {
        let mut car = seen(|x, _, _| if x < 4.0 { 1.4 } else { 0.0 });
        car.truncate(1600);
        assert_eq!(share_gone(&car), 0.0);
        for r in &mut car {
            r.time_s = f64::NAN;
        }
        assert_eq!(share_gone(&car), 0.0);
    }
}
