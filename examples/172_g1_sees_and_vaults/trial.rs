//! One vault on its own, over a wall so high and so thick.

use g1_parkour::plant::{Plant, CONTROL_HZ};
use g1_parkour::stage::Look;
use g1_parkour::vault::{bumping, Carry, Vault, VaultGoal, VaultStyle, HANDS};
use g1_parkour::walk::{soles, standing_on, Foothold, Step, WalkPlan, Walker, FEET, HEIGHT_M};
use g1_sees_and_jumps::trial::{pair, plant_on};
use g1_sees_and_jumps::wall::{BEFORE_M, BEHIND_M, HANDS_M};
use g1_stepping_stones::field::Stone;
use rne_math::Vec3;

/// Height of the floor before and behind the wall.
const FLOOR_M: f64 = 0.8;
const TICK_S: f64 = 1.0 / CONTROL_HZ;

/// How a vault went.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Outcome {
    /// Small for a good one.
    pub(crate) cost: f64,
    pub(crate) stood: bool,
    /// Worse foot's distance from its place.
    pub(crate) miss_m: f64,
    /// How long only the hands touched anything.
    pub(crate) hands_s: f64,
    /// How long a foot was on the wall, and another link on anything.
    pub(crate) dragged_s: f64,
    pub(crate) bumped_s: f64,
}

/// How high and thick the wall is, and how far short of its place the robot
/// stands.
pub(crate) type Task = [f64; 3];

/// Worst of what a vault went through.
#[derive(Clone, Copy, Debug)]
struct Worst {
    lean_rad: f64,
    twist_rad: f64,
    furthest_m: f64,
    lowest_m: f64,
    tipping_m: f64,
}

fn blocks(high_m: f64, thick_m: f64) -> [Stone; 2] {
    let block = |name: &str, x: [f64; 2], top: f64, high: f64, wide: f64| Stone {
        name: name.into(),
        top: Vec3::new(0.5 * (x[0] + x[1]), top, 0.0),
        size: Vec3::new(x[1] - x[0], high, wide),
        yaw_rad: 0.0,
        lean_rad: [0.0; 2],
        look: Look::Deck,
    };
    [
        block("deck", [-2.0, 2.5], FLOOR_M, FLOOR_M, 1.7),
        block("wall", [0.0, thick_m], FLOOR_M + high_m, high_m, 0.9),
    ]
}

/// Vaults a wall after two steps that bring the robot to it.
pub(crate) fn judge(style: VaultStyle, carry: Carry, [high_m, thick_m, short_m]: Task) -> Outcome {
    let start = 0.5 * thick_m - BEFORE_M - short_m;
    let (before, from) = (pair(start - 0.24, FLOOR_M), pair(start, FLOOR_M));
    let to = pair(0.5 * thick_m + BEHIND_M, FLOOR_M);
    let mut plant = plant_on(&blocks(high_m, thick_m), before);
    let mut walker = Walker::new(&plant.bodies[0]);
    walker.over_edges = true;
    walk_up(&mut plant, &mut walker, before, from);
    let goal = VaultGoal {
        hands: [-HANDS_M, HANDS_M].map(|z| Vec3::new(0.5 * thick_m, FLOOR_M + high_m, z)),
        to,
        clear_x_m: thick_m + 0.03,
        carry: Some(carry),
        style,
    };
    let mut vault = Vault::new(&plant.bodies[0], &plant.state(0), from, goal);
    let mut out = Outcome::default();
    let mut worst = Worst {
        lean_rad: 0.0,
        twist_rad: 0.0,
        furthest_m: -1.0,
        lowest_m: 1.0,
        tipping_m: 0.0,
    };
    for k in 0_u32.. {
        let t = f64::from(k) / CONTROL_HZ;
        let state = plant.state(0);
        let up = state.motions[walker.torso].world_transform.rotation * Vec3::Z;
        let ahead = state.motions[0].world_transform.rotation * Vec3::X;
        let height = state.com.y - FLOOR_M;
        worst = Worst {
            lean_rad: worst.lean_rad.max(up.angle_between(Vec3::Y)),
            twist_rad: worst.twist_rad.max(ahead.z.atan2(ahead.x).abs()),
            furthest_m: worst.furthest_m.max(state.com.x),
            lowest_m: worst.lowest_m.min(height),
            tipping_m: worst.tipping_m.max(vault.tipping_m(&state, t)),
        };
        let at = soles(&plant.bodies[0], &state);
        let done = vault.done(t);
        let short = done && at[0].x.min(at[1].x) < thick_m;
        if height < 0.33 || up.y < -0.2 || out.bumped_s > 0.15 || short || t > 6.0 {
            let came = (worst.furthest_m + 0.5).clamp(0.0, 1.2);
            out.cost = 60.0 - 20.0 * came - 4.0 * t.min(2.5);
            return out;
        }
        if done {
            let off = [0, 1].map(|foot| (at[foot] - to[foot].sole).length());
            out.stood = stands(&mut plant, &mut walker, at);
            out.miss_m = off[0].max(off[1]);
            out.cost = 15.0 * (off[0] + off[1])
                + 5.0 * state.com_velocity.length()
                + price(&out, &worst)
                + if out.stood { 0.0 } else { 20.0 };
            return out;
        }
        let touching = plant.touching(&FEET);
        if vault.airborne() && touching && at[0].y.max(at[1].y) > FLOOR_M + 0.15 {
            out.dragged_s += TICK_S;
        }
        let (torque, _) = vault.control(&walker, &plant.bodies[0], touching, &state, t);
        plant.step(&[torque]);
        if bumping(&plant).is_some() {
            out.bumped_s += TICK_S;
        }
        if vault.airborne() && !touching && plant.touching(&HANDS) {
            out.hands_s += TICK_S;
        }
    }
    unreachable!("a vault ends")
}

/// Whether the robot then goes on standing on its feet at `at`.
fn stands(plant: &mut Plant, walker: &mut Walker, at: [Vec3; 2]) -> bool {
    let meant = at.map(|sole| Foothold {
        sole: Vec3::new(sole.x, FLOOR_M, sole.z),
        yaw: 0.0,
    });
    let feet = standing_on(&plant.bodies[0], &plant.state(0), meant);
    let plan = WalkPlan::new(feet, HEIGHT_M, Vec::new(), 0.3);
    for k in 0..(1.5 * CONTROL_HZ) as usize {
        let state = plant.state(0);
        let (torque, _) = walker.control(&plant.bodies[0], &state, &plan, k as f64 / CONTROL_HZ);
        plant.step(&[torque]);
    }
    let state = plant.state(0);
    state.com.y - FLOOR_M > 0.55 && state.com_velocity.length() < 0.1
}

/// What counts against a vault that ended on its feet.
fn price(out: &Outcome, worst: &Worst) -> f64 {
    4.0 * (worst.lean_rad - 1.2).max(0.0)
        + 40.0 * (0.45 - worst.lowest_m).max(0.0)
        + 40.0 * (worst.tipping_m - 0.03).max(0.0)
        + 8.0 * worst.twist_rad
        + 100.0 * (out.bumped_s + out.dragged_s)
        + 20.0 * (0.20 - out.hands_s).max(0.0)
}

fn walk_up(plant: &mut Plant, walker: &mut Walker, before: [Foothold; 2], from: [Foothold; 2]) {
    let feet = standing_on(&plant.bodies[0], &plant.state(0), before);
    let steps = [0, 1].map(|foot| Step {
        foot,
        to: from[foot],
        double_s: 0.14,
        swing_s: 0.46,
        lift_m: 0.07,
        wait: 0.0,
    });
    let plan = WalkPlan::new(feet, HEIGHT_M, steps.to_vec(), 0.3);
    for k in 0..(plan.duration_s() * CONTROL_HZ) as usize {
        let state = plant.state(0);
        let (torque, _) = walker.control(&plant.bodies[0], &state, &plan, k as f64 / CONTROL_HZ);
        plant.step(&[torque]);
    }
}
