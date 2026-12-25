//! Finds what to change in all the ways to vault, so that walls of any size
//! are vaulted.

use crate::course::{HIGH_M, THICK_M};
use crate::trial::{judge, Task};
use g1_parkour::vault::{Carry, VaultStyle};
use g1_sees_and_jumps::skill::vault_style;
use g1_sees_and_jumps::trial::every;
use g1_sees_and_jumps::wall::CARRY;
use rne_core::DeterministicRng;

/// The numbers of a style, and of a [`Carry`].
const N: usize = VaultStyle::COUNT + 4;
/// Spread of each number, and its range.
const START: [(f64, f64, f64); VaultStyle::COUNT] = [
    (0.02, 0.0, 0.14),
    (0.1, 0.0, 0.8),
    (0.02, 0.40, 0.54),
    (0.2, 0.3, 1.6),
    (0.02, 0.54, 0.70),
    (0.4, 0.5, 2.6),
    (0.4, 0.8, 3.0),
    (0.2, 0.0, 1.7),
    (1.0, -4.0, 6.0),
    (0.12, 1.7, 2.6),
    (0.25, 0.1, 1.4),
    (1.5, -5.0, 5.0),
    (0.08, -0.25, 0.25),
    (0.15, -2.4, -1.2),
    (0.02, 0.06, 0.3),
    (0.2, -2.5, -1.2),
    (0.2, 1.2, 2.8),
    (0.08, 0.0, 0.5),
    (0.04, -0.12, 0.15),
    (0.03, 0.0, 0.25),
    (0.2, -0.2, 1.2),
    (0.4, -2.0, 1.2),
];
const CARRYING: [(f64, f64, f64); 4] = [
    (0.1, 0.8, 2.0),
    (0.04, 0.1, 0.5),
    (0.1, -0.87, -0.1),
    (0.03, 0.45, 0.65),
];
const CROWD: usize = 28;
const ELITE: usize = 6;
/// Walls that every candidate tries, and that the better half goes on to.
const WALLS: [usize; 2] = [5, 10];

/// The style for a wall, and how to carry, both changed by `by`.
fn changed(by: &[f64; N], high_m: f64) -> (VaultStyle, Carry) {
    let style = vault_style(high_m).to_array();
    let style = std::array::from_fn(|i| (style[i] + by[i]).clamp(START[i].1, START[i].2));
    let last = |i: usize, value: f64| {
        (value + by[VaultStyle::COUNT + i]).clamp(CARRYING[i].1, CARRYING[i].2)
    };
    let carry = Carry {
        speed_m_s: last(0, CARRY.speed_m_s),
        raise_s: last(1, CARRY.raise_s),
        ankle_rad: last(2, CARRY.ankle_rad),
        landing_m: last(3, CARRY.landing_m),
    };
    (VaultStyle::from_array(style), carry)
}

/// Cross-entropy search from what is in use now.
pub(crate) fn run(rounds: usize) {
    let mut dice = DeterministicRng::new(171);
    let first: [f64; N] = std::array::from_fn(|i| {
        let spread = START.iter().chain(&CARRYING).nth(i).expect("a number").0;
        0.3 * spread
    });
    let (mut mean, mut spread) = ([0.0; N], first);
    for round in 0..rounds {
        // The middle and the change of nothing are always among them.
        let crowd: Vec<[f64; N]> = (0..CROWD)
            .map(|k| {
                std::array::from_fn(|i| {
                    let bell: f64 = (0..3).map(|_| dice.uniform_f64(-1.0, 1.0)).sum();
                    match k {
                        0 => mean[i],
                        1 => 0.0,
                        _ => mean[i] + spread[i] * bell,
                    }
                })
            })
            .collect();
        // Heights and thicknesses spread evenly over their ranges.
        let mut thick: Vec<usize> = (0..WALLS[1]).collect();
        for k in (1..thick.len()).rev() {
            thick.swap(k, dice.uniform_usize(k + 1));
        }
        let mut even = |range: [f64; 2], k: usize| {
            let share = (k as f64 + dice.uniform_f64(0.0, 1.0)) / WALLS[1] as f64;
            range[0] + (range[1] - range[0]) * share
        };
        let walls: Vec<Task> = (0..WALLS[1])
            .map(|k| {
                let high = even(HIGH_M, (3 * k) % WALLS[1]);
                [
                    high,
                    even(THICK_M, thick[k]),
                    even([-0.01, 0.01], thick[WALLS[1] - 1 - k]),
                ]
            })
            .collect();
        let costs = |who: &[usize], walls: &[Task]| -> Vec<(f64, usize)> {
            let all = every(who.len() * walls.len(), |k| {
                let wall = walls[k % walls.len()];
                let (style, carry) = changed(&crowd[who[k / walls.len()]], wall[0]);
                let out = judge(style, carry, wall);
                (out.cost, usize::from(out.stood))
            });
            all.chunks(walls.len())
                .map(|one| {
                    one.iter()
                        .fold((0.0, 0), |sum, o| (sum.0 + o.0, sum.1 + o.1))
                })
                .collect()
        };
        let everyone: Vec<usize> = (0..CROWD).collect();
        let mut ranked: Vec<_> = costs(&everyone, &walls[..WALLS[0]])
            .into_iter()
            .zip(everyone)
            .collect();
        ranked.sort_by(|a, b| a.0 .0.total_cmp(&b.0 .0));
        ranked.truncate(CROWD / 2);
        let who: Vec<usize> = ranked.iter().map(|one| one.1).collect();
        let more = costs(&who, &walls[WALLS[0]..]);
        for (one, more) in ranked.iter_mut().zip(more) {
            one.0 = (one.0 .0 + more.0, one.0 .1 + more.1);
        }
        ranked.sort_by(|a, b| a.0 .0.total_cmp(&b.0 .0));
        for i in 0..N {
            let elite = ranked[..ELITE].iter().map(|one| crowd[one.1][i]);
            let middle = elite.clone().sum::<f64>() / ELITE as f64;
            let width = (elite.map(|v| (v - middle).powi(2)).sum::<f64>() / ELITE as f64).sqrt();
            mean[i] = 0.3 * mean[i] + 0.7 * middle;
            spread[i] = 0.4 * spread[i] + 0.6 * width.max(0.1 * first[i]);
        }
        let stood: Vec<usize> = ranked[..ELITE].iter().map(|one| one.0 .1).collect();
        let now = ranked.iter().find(|one| one.1 == 0).map(|one| one.0 .1);
        println!(
            "round {round}: the best stood {stood:?} of {} times, the middle one {now:?}; best cost {:.1}",
            WALLS[1],
            ranked[0].0 .0 / WALLS[1] as f64,
        );
        println!("MEAN {mean:.4?}");
    }
}
