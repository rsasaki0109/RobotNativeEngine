//! Finds how to make the vault, as [`crate::search`] does the jumps.

use crate::course::{Course, Move};
use crate::search::Random;
use crate::standing_plant;
use g1_parkour::plant::CONTROL_HZ;
use g1_parkour::vault::{bumping, Vault, VaultGoal, VaultStyle, HANDS};
use g1_parkour::walk::{soles, standing_on, Foothold, Step, WalkPlan, Walker, FEET, HEIGHT_M};
use rne_math::Vec3;

const N: usize = VaultStyle::COUNT;

/// Spread of each number in [`VaultStyle`], and its range.
const START: [(f64, f64, f64); N] = [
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

/// Cost of one simulated vault, and what happened.
fn judge(course: &Course, from: [Foothold; 2], goal: VaultGoal) -> (f64, String) {
    // Two steps bring it to the start, as they do on the course.
    let before = from.map(|foot| Foothold {
        sole: foot.sole - Vec3::X * 0.24,
        ..foot
    });
    let mut plant = standing_plant(course, before);
    let mut walker = Walker::new(&plant.bodies[0]);
    let feet = standing_on(&plant.bodies[0], &plant.state(0), before);
    let steps = [0, 1].map(|foot| Step {
        foot,
        to: from[foot],
        double_s: 0.14,
        swing_s: 0.46,
        lift_m: 0.07,
        wait: 0.0,
    });
    let plan = WalkPlan::new(feet, HEIGHT_M, steps.to_vec(), 0.4);
    for k in 0..(plan.duration_s() * CONTROL_HZ) as usize {
        let state = plant.state(0);
        let (torque, _) = walker.control(&plant.bodies[0], &state, &plan, k as f64 / CONTROL_HZ);
        plant.step(&[torque]);
    }
    let mut vault = Vault::new(&plant.bodies[0], &plant.state(0), from, goal);
    let ground = from[0].sole.y;
    let (mut lean, mut tipping, mut bumped, mut on_hands) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    let mut furthest = 0.0_f64;
    let mut brushed = 0.0_f64;
    let mut twist = 0.0_f64;
    // How long the soles drag over the block.
    let mut dragged = 0.0_f64;
    let mut back = 0.0_f64;
    let mut cross = 0.0_f64;
    let mut lowest = 1.0_f64;
    let mut highest = 0.0_f64;
    let mut what = "";
    for step in 0.. {
        let t = step as f64 / CONTROL_HZ;
        let state = plant.state(0);
        let up = state.motions[walker.torso].world_transform.rotation * Vec3::Z;
        lean = lean.max(up.angle_between(Vec3::Y));
        back = back.max((state.motions[walker.torso].world_transform.rotation * Vec3::X).y);
        let at = soles(&plant.bodies[0], &state);
        let side = state.motions[0].world_transform.rotation * Vec3::Y;
        cross = cross.max(0.14 - (at[0] - at[1]).dot(side));
        tipping = tipping.max(vault.tipping_m(&state, t));
        furthest = furthest.max(state.com.x - from[0].sole.x);
        lowest = lowest.min(state.com.y - ground);
        let ahead = state.motions[0].world_transform.rotation * Vec3::X;
        twist = twist.max(ahead.z.atan2(ahead.x).abs());
        highest = highest.max(state.com.y - ground);
        let short = vault.done(t) && soles(&plant.bodies[0], &state)[0].x < goal.hands[0].x;
        if state.com.y - ground < 0.33 || up.y < -0.2 || bumped > 0.05 || short {
            return (
                100.0 - 40.0 * furthest.min(1.2) - 5.0 * t.min(2.5)
                    + 30.0 * (highest - 0.76).max(0.0),
                format!(
                    "fell at {t:.2} x {furthest:.2} bumped {bumped:.2} {what} hands {on_hands:.2}"
                ),
            );
        }
        if vault.done(t) {
            let after = soles(&plant.bodies[0], &state);
            let miss: f64 = (0..2)
                .map(|foot| (after[foot] - goal.to[foot].sole).length())
                .sum();
            let speed = state.com_velocity.length();
            let mut off = state.com - (after[0] + after[1]) * 0.5;
            off.y = 0.0;
            let cost = 4.0 * (lean - 1.2).max(0.0)
                + 40.0 * (0.45 - lowest).max(0.0)
                + 30.0 * (highest - 0.76).max(0.0)
                + 15.0 * miss
                + 40.0 * (tipping - 0.03).max(0.0)
                + 100.0 * bumped
                + 8.0 * twist
                + 150.0 * dragged
                + 50.0 * cross
                + 10.0 * (back - 0.1).max(0.0)
                + 60.0 * (off.length() - 0.02).max(0.0)
                + 10.0 * brushed
                + 20.0 * (0.20 - on_hands).max(0.0)
                + 5.0 * speed;
            return (
                cost,
                format!("dragged {dragged:.2} cross {cross:.2} back {back:.2} twist {twist:.2} off {:.3} low {lowest:.2} high {highest:.2} lean {lean:.2} miss {miss:.3} tip {tipping:.3} bumped {bumped:.3} {what} brushed {brushed:.2} hands {on_hands:.2} v {speed:.2}", off.length()),
            );
        }
        let touching = plant.touching(&FEET);
        if vault.airborne() && touching && at[0].y.max(at[1].y) > ground + 0.25 {
            dragged += 1.0 / CONTROL_HZ;
        }
        let (torque, _) = vault.control(&walker, &plant.bodies[0], touching, &state, t);
        plant.step(&[torque]);
        if let Some(link) = bumping(&plant) {
            bumped += 1.0 / CONTROL_HZ;
            what = link;
        }
        if plant.touching(&HANDS) {
            if vault.airborne() && !touching {
                on_hands += 1.0 / CONTROL_HZ;
            } else if !vault.airborne() && t < 1.0 {
                brushed += 1.0 / CONTROL_HZ;
            }
        }
    }
    unreachable!("the vault ends or times out")
}

/// Searches for the style of the course's vault.
pub(crate) fn run(course: &Course, rounds: usize) {
    let mut from = course.start;
    let mut found = None;
    for step in &course.moves {
        match step {
            Move::Walk { paces, .. } if found.is_none() => {
                for pace in paces {
                    from[pace.foot] = pace.to;
                }
            }
            Move::Vault {
                hands,
                to,
                clear_x_m,
                style,
                ..
            } => found = Some((*hands, *to, *clear_x_m, *style)),
            _ => {}
        }
    }
    let (hands, to, clear_x_m, style) = found.expect("the course has a vault");
    const CROWD: usize = 48;
    const ELITE: usize = 10;
    let mut mean = style.to_array();
    let mut spread = START.map(|s| 0.3 * s.0);
    let mut random = Random(1);
    let mut best = (f64::INFINITY, mean, String::new());
    for round in 0..rounds {
        let crowd: Vec<[f64; N]> = (0..CROWD)
            .map(|k| {
                std::array::from_fn(|i| {
                    let step = if k == 0 { 0.0 } else { random.normal() };
                    (mean[i] + spread[i] * step).clamp(START[i].1, START[i].2)
                })
            })
            .collect();
        let next = std::sync::atomic::AtomicUsize::new(0);
        let workers = std::thread::available_parallelism().map_or(1, |n| n.get());
        let mut judged: Vec<(f64, [f64; N], String)> = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..workers)
                .map(|_| {
                    scope.spawn(|| {
                        let mut done = Vec::new();
                        while let Some(v) =
                            crowd.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed))
                        {
                            // The mean over starts a little short and a
                            // little long says more than a lucky hit.
                            let mut trials = Vec::new();
                            for off in [0.0, -0.01, 0.01] {
                                let from = from.map(|foot| Foothold {
                                    sole: foot.sole + Vec3::X * off,
                                    ..foot
                                });
                                let style = VaultStyle::from_array(*v);
                                let goal = VaultGoal {
                                    hands,
                                    to,
                                    clear_x_m,
                                    carry: None,
                                    style,
                                };
                                trials.push(judge(course, from, goal));
                                if trials[0].0 > 40.0 {
                                    break;
                                }
                            }
                            let missed = 10.0 * (3 - trials.len()) as f64;
                            let cost = trials.iter().map(|trial| trial.0).sum::<f64>()
                                / trials.len() as f64
                                + missed;
                            let notes: Vec<String> =
                                trials.into_iter().map(|trial| trial.1).collect();
                            let note = notes.join("\n      ");
                            done.push((cost, *v, note));
                        }
                        done
                    })
                })
                .collect();
            handles
                .into_iter()
                .flat_map(|handle| handle.join().expect("worker"))
                .collect()
        });
        judged.sort_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| a.1.partial_cmp(&b.1).expect("finite"))
        });
        if judged[0].0 < best.0 {
            best = judged[0].clone();
        }
        for i in 0..N {
            let elite = judged[..ELITE].iter().map(|c| c.1[i]);
            let middle = elite.clone().sum::<f64>() / ELITE as f64;
            let width = (elite.map(|v| (v - middle).powi(2)).sum::<f64>() / ELITE as f64).sqrt();
            mean[i] = middle;
            spread[i] = 0.3 * spread[i] + 0.7 * width.max(0.1 * START[i].0);
        }
        let stood = judged.iter().filter(|c| c.0 < 20.0).count();
        println!(
            "round {round}: {stood}/{CROWD} stood; best {:.2} {}",
            judged[0].0, judged[0].2
        );
        println!("   {:.3?}", judged[0].1);
    }
    println!("{:.3} {}\n{:.3?}", best.0, best.2, best.1);
}
