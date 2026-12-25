//! Choosing where to step: the cheapest few steps ahead over the ground seen
//! so far.

use crate::eyes::{Eyes, Ground, SOLE_HALF_M};
use g1_parkour::walk::{heel_rise, heel_share, smooth, step_clock, Foothold};
use rne_math::Vec3;

/// Spacing of the places looked at.
const GRID_M: f64 = 0.02;
/// Steps planned ahead.
pub const AHEAD: usize = 6;
/// The best step ahead of the standing foot, for one in a hurry.
pub const STRIDE_M: f64 = 0.28;
/// How far a step goes ahead of the standing foot, at least and at most;
/// beside it, least, best and most; and how high it may go up or down.
const LONG_M: [f64; 2] = [0.02, 0.38];
const WIDE_M: [f64; 3] = [0.18, 0.24, 0.36];
const HIGH_M: f64 = 0.11;
/// Worth of a meter gained, in the cost of steps.
const GAIN: f64 = 12.0;
/// Lift of a swinging foot, least and most.
pub const LIFT_M: [f64; 2] = [0.07, 0.20];
/// Room between the sole and what it passes over.
const CLEAR_M: f64 = 0.025;
/// In the first and last of this share of its way, a foot is over its own
/// places, and what is less than this higher than they are is noise.
const ENDS: f64 = 0.12;
const LOW_M: f64 = 0.03;
/// How far a step may stray from the one meant before for a price of one, and
/// the most that is asked for straying.
const STRAY_M: f64 = 0.05;
const STRAY_MOST: f64 = 6.0;
/// The feet may stop this far short of the goal.
const SHORT_M: f64 = 0.10;

/// Places to step to: a grid around the robot.
struct Places {
    origin: [f64; 2],
    size: [usize; 2],
    ground: Vec<Option<Ground>>,
    /// Highest thing seen where the sole would be.
    highest: Vec<f64>,
}

impl Places {
    fn at(&self, index: usize) -> [f64; 2] {
        [
            self.origin[0] + GRID_M * (index % self.size[0]) as f64,
            self.origin[1] + GRID_M * (index / self.size[0]) as f64,
        ]
    }

    fn highest(&self, x: f64, z: f64) -> f64 {
        let column = ((x - self.origin[0]) / GRID_M).round();
        let row = ((z - self.origin[1]) / GRID_M).round();
        if column < 0.0 || row < 0.0 || column >= self.size[0] as f64 || row >= self.size[1] as f64
        {
            return f64::NEG_INFINITY;
        }
        self.highest[row as usize * self.size[0] + column as usize]
    }

    fn sole(&self, index: usize) -> Vec3 {
        let [x, z] = self.at(index);
        Vec3::new(x, self.ground[index].expect("ground").height_m, z)
    }
}

/// Whether a foot here has arrived.
pub fn at_goal(x_m: f64, goal_x_m: f64) -> bool {
    x_m > goal_x_m - SHORT_M
}

/// The next steps from standing on `stance`, the last put down being `foot`,
/// with the other foot first. They stay near the steps `meant` so far if
/// those are still good, and go about `stride_m` each. Empty if there is nowhere to go.
pub fn plan(
    eyes: &Eyes,
    foot: usize,
    stance: [Vec3; 2],
    meant: &[(usize, Foothold)],
    goal_x_m: f64,
    stride_m: f64,
) -> Vec<(usize, Foothold)> {
    let from = stance[foot];
    let size = [(2.7 / GRID_M) as usize, (1.7 / GRID_M) as usize];
    let origin = [stance[0].x.min(stance[1].x) - 0.1, -0.84];
    let mut places = Places {
        origin,
        size,
        ground: Vec::new(),
        highest: Vec::new(),
    };
    places.highest = (0..size[0] * size[1])
        .map(|index| {
            let [x, z] = places.at(index);
            eyes.highest(x, z)
        })
        .collect();
    places.ground = (0..size[0] * size[1])
        .map(|index| {
            let [x, z] = places.at(index);
            (x <= goal_x_m).then(|| eyes.ground(x, z)).flatten()
        })
        .collect();

    // Cheapest way to stand at each place after each number of steps.
    let mut layers: Vec<Vec<(f64, usize)>> = Vec::new();
    let mut best: Option<(f64, usize, usize)> = None;
    for depth in 0..AHEAD {
        let side = if (foot + depth).is_multiple_of(2) {
            1.0
        } else {
            -1.0
        };
        let mut layer = vec![(f64::INFINITY, usize::MAX); places.ground.len()];
        // Where each way so far stands, and the other foot behind.
        let starts: Vec<(f64, usize, Vec3, Vec3)> = if depth == 0 {
            vec![(0.0, usize::MAX, from, stance[1 - foot])]
        } else {
            layers[depth - 1]
                .iter()
                .enumerate()
                .filter(|(_, (cost, _))| cost.is_finite())
                .map(|(index, (cost, before))| {
                    let behind = match before {
                        &usize::MAX => from,
                        before => places.sole(*before),
                    };
                    (*cost, index, places.sole(index), behind)
                })
                .collect()
        };
        let meant = meant.get(depth).map(|(_, to)| to.sole);
        for (cost, index, stand, behind) in starts {
            reach(&places, stand, side, [goal_x_m, stride_m], |to, price| {
                if cost + price >= layer[to].0 {
                    return;
                }
                let sole = places.sole(to);
                let Some((lift, _)) = clear_swing(|x, z| places.highest(x, z), behind, sole) else {
                    return;
                };
                let stray = meant.map_or(0.0, |meant| {
                    ((sole - meant).length() / STRAY_M).powi(2).min(STRAY_MOST)
                });
                let price = price + ((lift - LIFT_M[0]) / 0.03).powi(2) + stray;
                if cost + price < layer[to].0 {
                    layer[to] = (cost + price, index);
                }
            });
        }
        let mut arrived: Option<(f64, usize, usize)> = None;
        for (index, (cost, before)) in layer.iter().enumerate() {
            if !cost.is_finite() {
                continue;
            }
            let [x, _] = places.at(index);
            let value = cost - GAIN * x;
            let behind = if *before == usize::MAX {
                from.x
            } else {
                places.at(*before)[0]
            };
            if at_goal(x, goal_x_m) && at_goal(behind, goal_x_m) {
                if arrived.is_none_or(|b| value < b.0) {
                    arrived = Some((value, depth, index));
                }
            } else if best.is_none_or(|b| depth > b.1 || value < b.0) {
                // Going on beats stopping on the way.
                best = Some((value, depth, index));
            }
        }
        if arrived.is_some() {
            best = arrived;
            layers.push(layer);
            break;
        }
        layers.push(layer);
    }
    let Some((_, mut depth, mut index)) = best else {
        return Vec::new();
    };
    let mut steps = Vec::new();
    loop {
        let [x, z] = places.at(index);
        let ground = places.ground[index].expect("ground");
        steps.push((
            (foot + 1 + depth) % 2,
            Foothold {
                sole: Vec3::new(x, ground.height_m, z),
                yaw: 0.0,
            },
        ));
        if depth == 0 {
            break;
        }
        index = layers[depth][index].1;
        depth -= 1;
    }
    steps.reverse();
    steps
}

/// Calls `found` with every place in reach of a step to `side` from `stand`
/// and its price.
fn reach(
    places: &Places,
    stand: Vec3,
    side: f64,
    [goal_x_m, stride_m]: [f64; 2],
    mut found: impl FnMut(usize, f64),
) {
    let closing = at_goal(stand.x, goal_x_m);
    let long = if closing {
        [-0.06, 0.0, 0.10]
    } else {
        [LONG_M[0], stride_m, LONG_M[1]]
    };
    let column = |x: f64| ((x - places.origin[0]) / GRID_M).round() as isize;
    let row = |z: f64| ((z - places.origin[1]) / GRID_M).round() as isize;
    let (near, far) = (stand.z + side * WIDE_M[0], stand.z + side * WIDE_M[2]);
    for z in row(near.min(far)).max(0)..=row(near.max(far)).min(places.size[1] as isize - 1) {
        for x in column(stand.x + long[0]).max(0)
            ..=column(stand.x + long[2]).min(places.size[0] as isize - 1)
        {
            let index = z as usize * places.size[0] + x as usize;
            let Some(ground) = places.ground[index] else {
                continue;
            };
            let up = ground.height_m - stand.y;
            if up.abs() > HIGH_M {
                continue;
            }
            let at = places.at(index);
            let (dx, dz) = (at[0] - stand.x, (at[1] - stand.z) * side);
            let price = ((dx - long[1]) / 0.08).powi(2)
                + ((dz - WIDE_M[1]) / 0.05).powi(2)
                + (up / 0.08).powi(2)
                + if ground.roomy { 0.0 } else { 1.5 };
            found(index, price);
        }
    }
}

/// How the swinging foot clears what has been seen on its way, toes and all:
/// how high it rises, and the share of the swing it waits before going ahead.
pub fn clearing(eyes: &Eyes, from: Vec3, to: Vec3) -> (f64, f64) {
    let highest = |x: f64, z: f64| eyes.highest(x, z);
    clear_swing(highest, from, to).unwrap_or((LIFT_M[1], WAITS[2]))
}

/// Shares of the swing to wait.
const WAITS: [f64; 3] = [0.0, 0.12, 0.24];

/// A moment of a swing: the share gone of the way, of a step up and of a step
/// down, the share of the hump, and the toes' dip in meters for a radian.
struct Passing {
    gone: f64,
    up: f64,
    down: f64,
    hump: f64,
    toes_m: f64,
}

/// Moments of a swing for each wait.
static WAYS: std::sync::LazyLock<Vec<Vec<Passing>>> = std::sync::LazyLock::new(|| {
    let passing = |u: f64, wait: f64| Passing {
        gone: smooth((u - wait) / (1.0 - wait)),
        up: smooth(step_clock(u, 1.0)),
        down: smooth(step_clock(u, -1.0)),
        hump: 64.0 * (u * (1.0 - u)).powi(3),
        toes_m: SOLE_HALF_M[0] * heel_share(u).0,
    };
    WAITS
        .iter()
        .map(|wait| {
            (4..=17)
                .map(|k| passing(0.05 * f64::from(k), *wait))
                .collect()
        })
        .collect()
});

fn clear_swing(highest: impl Fn(f64, f64) -> f64, from: Vec3, to: Vec3) -> Option<(f64, f64)> {
    let mut best: Option<(f64, f64)> = None;
    for (way, wait) in WAYS.iter().zip(WAITS) {
        if let Some(lift) = clear_lift(way, &highest, from, to) {
            // Waiting has its price too.
            if best.is_none_or(|best| lift + 0.02 < best.0) {
                best = Some((lift, wait));
            }
            if lift <= LIFT_M[0] {
                break;
            }
        }
    }
    best
}

fn clear_lift(
    way: &[Passing],
    highest: impl Fn(f64, f64) -> f64,
    from: Vec3,
    to: Vec3,
) -> Option<f64> {
    let mut lift = LIFT_M[0];
    for at in way {
        let place = from.lerp(to, at.gone);
        let ground = highest(place.x, place.z);
        if at.gone < 0.02 || ground == f64::NEG_INFINITY {
            continue;
        }
        // Over its own places, what is about as low as they are is no obstacle.
        let own = if at.gone < 0.5 { from.y } else { to.y };
        if !(ENDS..1.0 - ENDS).contains(&at.gone) && ground < own + LOW_M {
            continue;
        }
        let share = if to.y > from.y { at.up } else { at.down };
        let height = from.y + (to.y - from.y) * share;
        // The higher the foot, the lower its toes: twice is near enough.
        for _ in 0..2 {
            let clear = ground + CLEAR_M + at.toes_m * heel_rise(lift) - height;
            lift = lift.max(clear / at.hump);
        }
        if lift > LIFT_M[1] {
            return None;
        }
    }
    Some(lift)
}
