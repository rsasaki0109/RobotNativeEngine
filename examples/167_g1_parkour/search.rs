//! Finds how to make a jump: cross-entropy search over [`Style`], each
//! candidate judged by simulating the whole jump.

use crate::course::{Course, Move};
use crate::standing_plant;
use g1_parkour::jump::{Jump, JumpGoal, Style};
use g1_parkour::plant::CONTROL_HZ;
use g1_parkour::walk::{soles, standing_on, Foothold, Walker, FEET};
use rne_math::Vec3;

/// Spread of each number in [`Style`], and its range.
const START: [(f64, f64, f64); Style::COUNT] = [
    (0.02, 0.42, 0.52),
    (0.015, 0.56, 0.69),
    (0.12, 0.4, 1.2),
    (0.1, -0.3, 0.7),
    (1.0, -1.0, 8.0),
    (0.15, -2.3, -0.8),
    (0.2, 0.8, 2.3),
    (0.08, 0.2, 0.75),
    (0.04, -0.12, 0.12),
    (0.03, 0.0, 0.25),
    (0.3, -2.6, 0.2),
    (0.4, -2.0, 1.2),
    (0.2, 0.7, 2.0),
    (0.03, 0.28, 0.48),
    (0.12, 0.2, 1.1),
];

/// Splitmix64, so that a search repeats exactly.
pub(crate) struct Random(pub(crate) u64);

impl Random {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    pub(crate) fn normal(&mut self) -> f64 {
        (-2.0 * (1.0 - self.unit()).ln()).sqrt() * (std::f64::consts::TAU * self.unit()).cos()
    }
}

/// Cost of one simulated jump from `from`, and what happened.
fn judge(course: &Course, style: Style, from: [Foothold; 2], to: [Foothold; 2]) -> (f64, String) {
    let mut plant = standing_plant(course, from);
    let state = plant.state(0);
    let feet = standing_on(&plant.bodies[0], &state, from);
    let ground = from[0].sole.y.min(to[0].sole.y);
    let walker = Walker::new(&plant.bodies[0]);
    let mut jump = Jump::new(
        &state,
        feet,
        JumpGoal {
            to,
            clear_x_m: None,
            style,
        },
    );
    let mut most_lean: f64 = 0.0;
    let mut lowest: f64 = 1.0;
    let mut tipping: f64 = 0.0;
    let mut squeezed = 0.0;
    let mut steps = 0;
    loop {
        let t = steps as f64 / CONTROL_HZ;
        let state = plant.state(0);
        let up = state.motions[walker.torso].world_transform.rotation * Vec3::Z;
        most_lean = most_lean.max(up.angle_between(Vec3::Y));
        let height = state.com.y - ground;
        lowest = lowest.min(height);
        tipping = tipping.max(jump.tipping_m(&state, t));
        if height < 0.33 || up.y < -0.2 {
            return (100.0 - 10.0 * t, format!("fell at {t:.2}"));
        }
        if jump.done(t) {
            let after = soles(&plant.bodies[0], &state);
            let miss = (after[0] - to[0].sole).length() + (after[1] - to[1].sole).length();
            let cost = 4.0 * (most_lean - 0.9).max(0.0)
                + 20.0 * miss
                + 5.0 * (0.42 - lowest).max(0.0) * 10.0
                + 40.0 * (tipping - 0.03).max(0.0)
                + 3.0 * squeezed
                + 5.0 * state.com_velocity.length();
            return (
                cost,
                format!(
                    "lean {most_lean:.2} low {lowest:.2} miss {miss:.3} tip {tipping:.3} sat {squeezed:.2} v {:.2}",
                    state.com_velocity.length()
                ),
            );
        }
        let (torque, trace) =
            jump.control(&walker, &plant.bodies[0], plant.touching(&FEET), &state, t);
        if trace.saturated {
            squeezed += 1.0 / CONTROL_HZ;
        }
        plant.step(&[torque]);
        steps += 1;
    }
}

/// Searches for the style of the course's `number`-th jump, from 1.
pub(crate) fn run(course: &Course, number: usize, rounds: usize) {
    let mut from = course.start;
    let mut jumps = 0;
    let mut found = None;
    for step in &course.moves {
        match step {
            Move::Walk { paces, .. } => {
                for pace in paces {
                    from[pace.foot] = pace.to;
                }
            }
            Move::Jump { to, style, .. } => {
                jumps += 1;
                if jumps == number {
                    found = Some((*to, *style));
                    break;
                }
                from = *to;
            }
            Move::Vault { .. } | Move::Press { .. } => {}
        }
    }
    let (to, now) = found.expect("the course has that jump");
    const CROWD: usize = 40;
    const ELITE: usize = 8;
    let mut mean = now.to_array();
    let mut spread = START.map(|s| s.0);
    let mut random = Random(1);
    let mut best = (f64::INFINITY, mean, String::new());
    for round in 0..rounds {
        let crowd: Vec<[f64; Style::COUNT]> = (0..CROWD)
            .map(|k| {
                std::array::from_fn(|i| {
                    let step = if k == 0 { 0.0 } else { random.normal() };
                    (mean[i] + spread[i] * step).clamp(START[i].1, START[i].2)
                })
            })
            .collect();
        let workers = std::thread::available_parallelism().map_or(1, |n| n.get());
        let mut judged: Vec<(f64, [f64; Style::COUNT], String)> = std::thread::scope(|scope| {
            let crowd = &crowd;
            let handles: Vec<_> = (0..workers)
                .map(|worker| {
                    scope.spawn(move || {
                        crowd
                            .iter()
                            .skip(worker)
                            .step_by(workers)
                            .map(|v| {
                                // The worse of a push a little weak and a
                                // little strong.
                                let (cost, note) = [0.96, 1.04]
                                    .map(|slip| {
                                        let mut style = Style::from_array(*v);
                                        style.drive *= slip;
                                        judge(course, style, from, to)
                                    })
                                    .into_iter()
                                    .max_by(|a, b| a.0.total_cmp(&b.0))
                                    .expect("two trials");
                                (cost, *v, note)
                            })
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            handles
                .into_iter()
                .flat_map(|handle| handle.join().expect("worker"))
                .collect()
        });
        judged.sort_by(|a, b| a.0.total_cmp(&b.0));
        if judged[0].0 < best.0 {
            best = judged[0].clone();
        }
        for i in 0..Style::COUNT {
            let elite = judged[..ELITE].iter().map(|c| c.1[i]);
            let middle = elite.clone().sum::<f64>() / ELITE as f64;
            let width = (elite.map(|v| (v - middle).powi(2)).sum::<f64>() / ELITE as f64).sqrt();
            mean[i] = middle;
            spread[i] = 0.3 * spread[i] + 0.7 * width.max(0.1 * START[i].0);
        }
        let stood = judged.iter().filter(|c| c.0 < 50.0).count();
        println!(
            "round {round}: {stood}/{CROWD} stood; best {:.2} {}",
            judged[0].0, judged[0].2
        );
        println!("   {:.3?}", judged[0].1);
    }
    println!("{:.3} {}\n{:.3?}", best.0, best.2, best.1);
}
