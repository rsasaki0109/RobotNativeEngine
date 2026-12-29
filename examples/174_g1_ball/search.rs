//! Finds how to get off the ball: cross-entropy search over [`Way`], each
//! candidate judged by simulating it.

use crate::ball::RADIUS_M;
use crate::course::Course;
use crate::gait::STEP_S;
use crate::off::{Off, Way, FOUND};
use crate::rider::Rider;
use g1_parkour::vault::bumping;
use g1_parkour::walk::soles;
use g1_sees_and_jumps::trial::every;
use rne_core::DeterministicRng;
use rne_math::Vec3;

/// Spread of each number in [`Way`], and its range.
const START: [(f64, f64, f64); Way::COUNT] = [
    (0.15, 0.0, 0.9),
    (0.02, -0.1, 0.1),
    (0.03, 0.05, 0.25),
    (0.04, 0.0, 0.2),
    (0.04, 0.06, 0.3),
    (0.4, 0.0, 2.0),
    (0.3, 0.0, 1.5),
    (0.12, -0.3, 0.9),
    (0.15, -0.6, 0.6),
    (2.0, -2.0, 12.0),
    (0.25, -2.3, -0.3),
    (0.3, 0.3, 2.4),
    (0.2, -0.8, 0.4),
    (0.1, 0.1, 0.8),
    (0.04, 0.0, 0.2),
    (0.05, -0.2, 0.25),
    (0.04, 0.5, 0.72),
    (0.04, 0.0, 0.3),
    (0.3, -2.6, 0.2),
    (0.4, -2.0, 1.2),
];

/// How much later than the first it leaves, and how hard it is shoved before.
const CASES: [(f64, Vec3); 6] = [
    (0.0, Vec3::ZERO),
    (STEP_S, Vec3::new(0.0, 0.0, 25.0)),
    (0.08, Vec3::new(25.0, 0.0, -15.0)),
    (0.24, Vec3::new(-25.0, 0.0, 0.0)),
    (0.2, Vec3::new(20.0, 0.0, 15.0)),
    (0.0, Vec3::new(20.0, 0.0, -30.0)),
];

/// Cost of getting off in a way, a little later or sooner in its steps and after
/// a shove to the side, and what happened.
fn judge(way: Way, late_s: f64, shove_n: Vec3) -> (f64, String) {
    const GOES_S: f64 = 2.0;
    let mut rider = Rider::new(&[], 1.0, None);
    let mut course = Course::spot(GOES_S);
    rider.leaves = Some((course.leave(GOES_S, way.rides_m_s) + late_s, way));
    let (mut left_s, mut touched) = (None, false);
    let (mut lowest, mut leaned) = (1.0_f64, 0.0_f64);
    let (mut hits, mut far) = (0.0, 0.0_f64);
    loop {
        let t = rider.seconds();
        if (GOES_S + 0.5..GOES_S + 0.65).contains(&t) {
            rider.shove(shove_n);
        }
        let (state, ball, _) = rider.step(&course);
        let body = &rider.plant.bodies[0];
        let up = state.motions[body.link_index("torso_link")]
            .world_transform
            .rotation
            * Vec3::Z;
        let since = left_s.map_or(0.0, |at: f64| t - at);
        if left_s.is_some() {
            far = far.max((state.com.x - ball.middle.x).min(0.8));
        }
        if state.com.y < 0.33 || up.y < 0.0 || t > 8.0 && left_s.is_none() {
            let cost =
                100.0 - 15.0 * since.min(2.0) - 40.0 * far + 20.0 * hits + 10.0 * leaned.min(1.5);
            return (
                cost,
                format!(
                    "fell after {since:.2} s, {far:.2} ahead, lean {leaned:.2}, hits {hits:.3}"
                ),
            );
        }
        if let Some(Off::Air { jump, .. }) = &rider.off {
            left_s.get_or_insert(t);
            touched |= rider.off.as_ref().is_some_and(|off| off.touched(&ball));
            lowest = lowest.min(state.com.y);
            leaned = leaned.max(up.angle_between(Vec3::Y));
            let near = soles(body, &state).map(|sole| (sole - ball.middle).length() - RADIUS_M);
            if since > 0.1 && near[0].min(near[1]) < 0.02 || bumping(&rider.plant).is_some() {
                hits += 0.002;
            }
            if jump.done(t) && since > 1.6 {
                let still = state.com_velocity.length();
                let feet = soles(body, &state);
                let askew = (feet[0].x - feet[1].x).abs();
                let cost = 20.0 * still
                    + 10.0 * askew
                    + 30.0 * (0.42 - lowest).max(0.0)
                    + 6.0 * (leaned - 0.6).max(0.0)
                    + 20.0 * hits
                    + if touched { 10.0 } else { 0.0 }
                    + 10.0 * (ball.velocity.x + 0.3).max(0.0)
                    + since;
                return (
                    cost,
                    format!("stood after {since:.2} s: low {lowest:.2} lean {leaned:.2} touched {touched} askew {askew:.2} v {still:.2}, ball {:.2} m off at {:.2} m/s", (ball.middle - state.com).x, ball.velocity.x),
                );
            }
        }
    }
}

/// Searches, and tells the best way of each round.
pub(crate) fn run(rounds: usize) {
    const CROWD: usize = 48;
    const ELITE: usize = 8;
    let mut mean = FOUND;
    let mut spread = START.map(|s| 0.5 * s.0);
    let mut dice = DeterministicRng::new(1);
    let mut normal = move || {
        let far = (-2.0 * dice.uniform_f64(1.0e-12, 1.0).ln()).sqrt();
        far * dice.uniform_f64(0.0, std::f64::consts::TAU).cos()
    };
    let mut best = (f64::INFINITY, mean);
    for round in 0..rounds {
        let crowd: Vec<[f64; Way::COUNT]> = (0..CROWD)
            .map(|k| {
                std::array::from_fn(|i| {
                    let step = if k == 0 { 0.0 } else { normal() };
                    (mean[i] + spread[i] * step).clamp(START[i].1, START[i].2)
                })
            })
            .collect();
        let judged = every(CROWD, |k| {
            let way = Way::from_array(crowd[k]);
            // Every case counts, whether the others go well or not.
            let cases = CASES.map(|(late_s, shove_n)| judge(way, late_s, shove_n));
            let sum: f64 = cases.iter().map(|case| case.0).sum();
            let stood = cases.iter().filter(|case| case.0 < 50.0).count();
            let worst = cases.into_iter().max_by(|a, b| a.0.total_cmp(&b.0));
            let worst = worst.expect("a case").1;
            (
                sum / CASES.len() as f64,
                format!("{stood} stood, worst: {worst}"),
            )
        });
        let mut order: Vec<usize> = (0..CROWD).collect();
        order.sort_by(|a, b| judged[*a].0.total_cmp(&judged[*b].0));
        let top = order[0];
        if judged[top].0 < best.0 {
            best = (judged[top].0, crowd[top]);
        }
        for i in 0..Way::COUNT {
            let elite = order[..ELITE].iter().map(|k| crowd[*k][i]);
            let middle = elite.clone().sum::<f64>() / ELITE as f64;
            let width = (elite.map(|v| (v - middle).powi(2)).sum::<f64>() / ELITE as f64).sqrt();
            mean[i] = middle;
            spread[i] = 0.3 * spread[i] + 0.7 * width.max(0.1 * START[i].0);
        }
        let stood = judged.iter().filter(|c| c.1.starts_with("6")).count();
        println!(
            "round {round}: {stood}/{CROWD} stood; best {:.2} {}",
            judged[top].0, judged[top].1
        );
        println!("   {:.3?}", crowd[top]);
    }
    println!("{:.3}\n{:.3?}", best.0, best.1);
}
