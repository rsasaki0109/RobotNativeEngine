//! Choosing a jump on the map: where to take off and where to land.

use crate::skill::{FAR_M, UP_M};
use crate::trial::HALF_STANCE_M;
use g1_parkour::walk::Foothold;
use g1_stepping_stones::eyes::Eyes;
use rne_math::Vec3;

pub(crate) const GRID_M: f64 = 0.02;
/// How far it walks to a place to take off, back, on and aside.
const RUN_M: [f64; 3] = [-0.2, 1.4, 0.4];
/// The feet of a pair stand this level with each other.
const LEVEL_M: f64 = 0.012;
/// Room behind and ahead of the feet where they land.
const ROOM_M: f64 = 0.05;
/// The easiest jump, and by how much more a jump costs a price of one.
const EASY_M: f64 = 0.62;
const PRICE_M: f64 = 0.12;

/// A jump from one pair of footholds to another.
#[derive(Clone, Copy, Debug)]
pub struct Leap {
    pub from: [Foothold; 2],
    pub to: [Foothold; 2],
}

impl Leap {
    /// How far and how high it goes.
    pub fn size(&self) -> (f64, f64) {
        let off = middle(&self.to) - middle(&self.from);
        (off.x, off.y)
    }
}

pub fn middle(feet: &[Foothold; 2]) -> Vec3 {
    (feet[0].sole + feet[1].sole) * 0.5
}

/// Both feet side by side around `(x, z)`, where the map has room for them.
pub fn pair(eyes: &Eyes, x: f64, z: f64) -> Option<[Foothold; 2]> {
    let mut feet = [None; 2];
    for (foot, side) in feet.iter_mut().zip([-HALF_STANCE_M, HALF_STANCE_M]) {
        let ground = eyes.ground(x, z + side).filter(|ground| ground.roomy)?;
        *foot = Some(Foothold {
            sole: Vec3::new(x, ground.height_m, z + side),
            yaw: 0.0,
        });
    }
    let feet = [feet[0]?, feet[1]?];
    ((feet[0].sole.y - feet[1].sole.y).abs() < LEVEL_M).then_some(feet)
}

fn steps(length: f64) -> i32 {
    (length / GRID_M).round() as i32
}

/// The best jump on from about `at`, the middle of the feet, that lands
/// further than what is in reach of a step.
pub fn choose(eyes: &Eyes, at: Vec3) -> Option<Leap> {
    let mut best: Option<(f64, Leap)> = None;
    for j in -steps(RUN_M[2])..=steps(RUN_M[2]) {
        let z = at.z + GRID_M * f64::from(j);
        // Pairs along this lane, once for all.
        let last = steps(RUN_M[1] + FAR_M[1]);
        let lane: Vec<Option<[Foothold; 2]>> = (steps(RUN_M[0])..=last)
            .map(|i| pair(eyes, at.x + GRID_M * f64::from(i), z))
            .collect();
        let room = steps(ROOM_M) as usize;
        let run = steps(RUN_M[1] - RUN_M[0]) as usize;
        for (i, from) in lane.iter().enumerate().take(run) {
            let Some(from) = from else {
                // What lies past a gap cannot be walked to.
                if i as i32 + steps(RUN_M[0]) > 2 {
                    break;
                }
                continue;
            };
            if (middle(from).y - at.y).abs() > 0.03 {
                continue;
            }
            for k in i + steps(FAR_M[0]) as usize..=i + steps(FAR_M[1]) as usize {
                let Some(Some(to)) = lane.get(k) else {
                    continue;
                };
                let roomy = [k.checked_sub(room), Some(k + room)]
                    .into_iter()
                    .all(|k| k.is_some_and(|k| matches!(lane.get(k), Some(Some(_)))));
                let leap = Leap {
                    from: *from,
                    to: *to,
                };
                let (far, up) = leap.size();
                // Over water, or up or down more than a step.
                let gap = lane[i..k].iter().any(Option::is_none) || up.abs() > 0.1;
                let gap = gap && !walled(eyes, &leap);
                if !roomy || !gap || !(UP_M[0]..UP_M[1]).contains(&up) {
                    continue;
                }
                let walk = (middle(from) - at).length();
                let cost =
                    ((far - EASY_M).max(0.0) / PRICE_M).powi(2) + 1.5 * walk - 2.0 * middle(to).x;
                if best.is_none_or(|(least, _)| cost < least) {
                    best = Some((cost, leap));
                }
            }
        }
    }
    best.map(|(_, leap)| leap)
}

/// Whether something stands up between where a jump begins and where it ends.
fn walled(eyes: &Eyes, leap: &Leap) -> bool {
    let (far, up) = leap.size();
    (0..2).any(|foot| {
        let from = leap.from[foot].sole;
        (1..steps(far)).any(|k| {
            let x = from.x + GRID_M * f64::from(k);
            eyes.highest(x, from.z) > from.y + up.max(0.0) + 0.12
        })
    })
}

/// Pairs to stand on in turn from `at` to `to`, short enough for a step each.
pub fn way(eyes: &Eyes, at: Vec3, to: [Foothold; 2]) -> Option<Vec<[Foothold; 2]>> {
    /// Longest steps on and aside.
    const STEP_M: [f64; 2] = [0.24, 0.10];
    let off = middle(&to) - at;
    let count = (off.x.abs() / STEP_M[0])
        .max(off.z.abs() / STEP_M[1])
        .ceil()
        .max(1.0) as usize;
    (1..=count)
        .map(|k| {
            if k == count {
                return Some(to);
            }
            // On or back first, since it may stand too near an edge.
            let reach = STEP_M[0] * k as f64;
            let x = at.x + off.x.clamp(-reach, reach);
            pair(eyes, x, at.z + off.z * (k as f64 / count as f64))
        })
        .collect()
}
