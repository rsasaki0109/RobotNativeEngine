//! Finds how to vault walls of other heights, going from one to the next.

use crate::trial::{judge, Outcome, Task};
use g1_parkour::vault::VaultStyle;
use g1_sees_and_jumps::trial::every;
use rne_core::DeterministicRng;

const N: usize = VaultStyle::COUNT;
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

/// Searches near `from` for a wall `high_m` high; `wide` scales the spread.
pub(crate) fn node(high_m: f64, from: [f64; N], wide: f64, rounds: usize) -> [f64; N] {
    const CROWD: usize = 36;
    const HALF: usize = 14;
    const ELITE: usize = 7;
    let mut dice = DeterministicRng::new((high_m * 1000.0) as u64);
    let mut mean = from;
    let first = START.map(|s| wide * s.0);
    let mut spread = first;
    let mut best = (f64::INFINITY, from);
    // The middle one first; then thin and near, thick and far.
    let tasks: [Task; 3] = [
        [high_m, 0.16, 0.0],
        [high_m - 0.008, 0.12, 0.012],
        [high_m + 0.008, 0.20, -0.012],
    ];
    for round in 0..rounds {
        let crowd: Vec<[f64; N]> = (0..CROWD)
            .map(|k| {
                std::array::from_fn(|i| {
                    if k == 0 {
                        return mean[i];
                    }
                    if k == 1 && best.0.is_finite() {
                        return best.1[i];
                    }
                    let bell: f64 = (0..3).map(|_| dice.uniform_f64(-1.0, 1.0)).sum();
                    (mean[i] + spread[i] * bell).clamp(START[i].1, START[i].2)
                })
            })
            .collect();
        let one = every(CROWD, |k| judge(VaultStyle::from_array(crowd[k]), tasks[0]));
        let mut order: Vec<usize> = (0..CROWD).collect();
        order.sort_by(|a, b| one[*a].cost.total_cmp(&one[*b].cost));
        order.truncate(HALF);
        let more = every(2 * HALF, |k| {
            judge(
                VaultStyle::from_array(crowd[order[k / 2]]),
                tasks[1 + k % 2],
            )
        });
        let mut judged: Vec<(f64, usize, [Outcome; 3])> = order
            .iter()
            .enumerate()
            .map(|(at, k)| {
                let all = [one[*k], more[2 * at], more[2 * at + 1]];
                (all.iter().map(|o| o.cost).sum::<f64>() / 3.0, *k, all)
            })
            .collect();
        judged.sort_by(|a, b| a.0.total_cmp(&b.0));
        let top = &judged[0];
        if top.0 < best.0 {
            best = (top.0, crowd[top.1]);
        }
        for i in 0..N {
            let elite = judged[..ELITE].iter().map(|c| crowd[c.1][i]);
            let middle = elite.clone().sum::<f64>() / ELITE as f64;
            let width = (elite.map(|v| (v - middle).powi(2)).sum::<f64>() / ELITE as f64).sqrt();
            mean[i] = middle;
            spread[i] = 0.4 * spread[i] + 0.6 * width.max(0.1 * first[i]);
        }
        let stood = one.iter().filter(|o| o.stood).count();
        println!("{high_m:.2} round {round}: {stood}/{CROWD} stood, best {:.1} = {:.1?} hands {:.2} dragged {:.2} bumped {:.2}", top.0, top.2.map(|o| o.cost), top.2[0].hands_s, top.2[0].dragged_s, top.2[0].bumped_s);
        if best.0 < 4.5 {
            break;
        }
    }
    println!("NODE {high_m:.2} {:.2} {:.4?}", best.0, best.1);
    best.1
}

/// Goes from `base`, for a wall of 42 cm, to walls lower and higher.
pub(crate) fn chain(base: [f64; N], rounds: usize) {
    let middle = node(0.42, base, 0.25, rounds);
    let faster = |from: [f64; N], step_m: f64| {
        let mut guess = from;
        // A higher wall takes a faster start.
        guess[6] = (from[6].powi(2) + 1.4 * 9.81 * step_m).sqrt();
        guess
    };
    for step_m in [-0.03, 0.03] {
        let mut last = middle;
        for k in 1..=if step_m < 0.0 { 3 } else { 2 } {
            last = node(
                0.42 + step_m * f64::from(k),
                faster(last, step_m),
                0.35,
                rounds,
            );
        }
    }
}
