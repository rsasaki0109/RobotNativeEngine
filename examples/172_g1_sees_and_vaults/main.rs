//! Unitree G1 vaults over walls that it sees with its LiDAR, with both hands
//! on top, on a course that also has gaps to step over and to jump.
//!
//! ```text
//! cargo run --release -p g1_sees_and_vaults --example 172_g1_sees_and_vaults
//! ```
//!
//! Every `--seed` lays another course: the order of walls, jumps and steps,
//! how high and thick the walls are and how wide the gaps. The robot is told
//! where it is, where the goal is, and that the deck is flat for its first
//! meter; all else comes from the Mid-360 in its head. It walks as far as
//! steps lead, stops before what they do not cross, and jumps or vaults as the
//! map says. How to vault a wall is worked out from its height, between ways
//! found for a few heights beforehand.
//!
//! `--seeds COUNT` runs that many courses, from `--seed`, and counts how they
//! end. `--vaults COUNT` tries that many walls of random size on their own, and
//! `--search` looks for the ways to vault. `--film` writes frames to
//! `target/g1-sees-and-vaults/film` and `--gif` the demo GIF.

mod course;
mod search;
mod trial;

use course::{Course, Row, DECK_M, START_X_M};
use g1_sees_and_jumps::runner::{End, Report, Runner};
use g1_sees_and_jumps::skill::vault_style;
use g1_sees_and_jumps::trial::every;
use g1_sees_and_jumps::wall::CARRY;
use g1_stepping_stones::film;
use rne_core::DeterministicRng;
use rne_math::Vec3;
use std::path::PathBuf;
use std::process::ExitCode;
use trial::{Outcome, Task};

/// The course shown if none is asked for.
const SHOWN: u64 = 24;

fn flag(name: &str) -> bool {
    std::env::args().any(|argument| argument == name)
}

fn number(name: &str) -> Option<u64> {
    std::env::args()
        .skip_while(|argument| argument != name)
        .nth(1)
        .and_then(|value| value.parse().ok())
}

/// Vaults over walls of random size, with the feet a little off their place.
fn random_vaults(seed: u64, count: usize) -> Vec<(Task, Outcome)> {
    let mut dice = DeterministicRng::new(seed);
    let mut between = |range: [f64; 2]| dice.uniform_f64(range[0], range[1]);
    let walls: Vec<Task> = (0..count)
        .map(|_| [course::HIGH_M, course::THICK_M, [-0.01, 0.01]].map(&mut between))
        .collect();
    let outcomes = every(count, |k| {
        trial::judge(vault_style(walls[k][0]), CARRY, walls[k])
    });
    walls.into_iter().zip(outcomes).collect()
}

fn at_start(seed: u64, course: &Course, filmed: bool) -> Runner {
    let start = Vec3::new(START_X_M, DECK_M, 0.0);
    Runner::new(seed, course.blocks.clone(), start, course.goal_x_m, filmed)
}

fn tell(seed: u64, course: &Course, report: &Report) {
    let vaults: Vec<String> = report
        .vaults
        .iter()
        .map(|wall| {
            let [high, thick, off] = wall.map(|value| 100.0 * value);
            format!("{high:.0} cm high and {thick:.0} thick, {off:.1} off")
        })
        .collect();
    println!(
        "course {seed} {:?}: {:?} at x = {:.2} of {:.2} m after {:.1} s and {} steps; {} of {} jumps; {} of {} walls: {}; {:.2} s on the hands alone; {:.0}% of a motor's torque; {}",
        course.rows,
        report.end,
        report.reached_x_m,
        course.goal_x_m,
        report.seconds,
        report.steps,
        report.jumps.len(),
        course.count(Row::Jump),
        report.vaults.len(),
        course.count(Row::Wall),
        vaults.join(", "),
        report.on_hands_s,
        100.0 * report.torque_share,
        report
            .bumped
            .map_or("nothing bumped".into(), |link| format!("{link} bumped")),
    );
}

fn tell_vaults(seed: u64, count: usize) {
    let vaults = random_vaults(seed, count);
    for ([high, thick, short], outcome) in &vaults {
        if !outcome.stood || flag("--all") {
            println!(
                "wall {high:.3} high, {thick:.3} thick, feet {short:+.3} short: {outcome:.3?}"
            );
        }
    }
    let stood: Vec<&Outcome> = vaults.iter().map(|(_, o)| o).filter(|o| o.stood).collect();
    println!(
        "{count} walls: over {} and stood, {:.1} cm off on average and {:.1} at most; {} times a foot touched the wall and {} times another link",
        stood.len(),
        100.0 * stood.iter().map(|o| o.miss_m).sum::<f64>() / stood.len().max(1) as f64,
        100.0 * stood.iter().map(|o| o.miss_m).fold(0.0, f64::max),
        stood.iter().filter(|o| o.dragged_s > 0.0).count(),
        stood.iter().filter(|o| o.bumped_s > 0.0).count(),
    );
}

fn tell_courses(seed: u64, count: usize) {
    let reports = every(count, |k| {
        let seed = seed + k as u64;
        let course = Course::new(seed);
        let report = at_start(seed, &course, false).run();
        tell(seed, &course, &report);
        report
    });
    let ended = |end: End| reports.iter().filter(|report| report.end == end).count();
    println!(
        "{count} courses: {} crossed, {} stopped where it saw no way on, {} fell walking, {} jumping, {} vaulting; {} jumps and {} vaults landed",
        ended(End::Arrived),
        ended(End::Stopped),
        ended(End::FellWalking),
        ended(End::FellJumping),
        ended(End::FellVaulting),
        reports.iter().map(|report| report.jumps.len()).sum::<usize>(),
        reports.iter().map(|report| report.vaults.len()).sum::<usize>(),
    );
}

fn main() -> ExitCode {
    let seed = number("--seed").unwrap_or(SHOWN);
    if flag("--search") {
        search::run(number("--search").unwrap_or(10) as usize);
        return ExitCode::SUCCESS;
    }
    if let Some(count) = number("--vaults") {
        tell_vaults(seed, count as usize);
        return ExitCode::SUCCESS;
    }
    if let Some(count) = number("--seeds") {
        tell_courses(seed, count as usize);
        return ExitCode::SUCCESS;
    }
    let (gif, film) = (flag("--gif"), flag("--film"));
    let course = Course::new(seed);
    let mut runner = at_start(seed, &course, gif || film);
    let report = runner.run();
    tell(seed, &course, &report);
    if gif || film {
        let blocks = film::field_items(&course.blocks);
        let mut moments = std::mem::take(&mut runner.film.moments);
        for moment in &mut moments {
            moment.items.extend(blocks.iter().cloned());
        }
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let to = gif.then(|| root.join("docs/media/g1-sees-and-vaults.gif"));
        let frames = root.join("target/g1-sees-and-vaults/film");
        let still = number("--still").map(|still| still as usize);
        g1_parkour::stage::render_film(&[], &moments, &frames, to, still).expect("render");
    }
    if report.end == End::Arrived {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crosses_a_course_it_has_only_seen_and_repeats_itself() {
        let course = Course::new(SHOWN);
        let reports = every(2, |_| at_start(SHOWN, &course, false).run());
        assert_eq!(reports[0], reports[1]);
        let report = &reports[0];
        assert_eq!(report.end, End::Arrived, "{report:?}");
        assert_eq!(report.vaults.len(), course.count(Row::Wall), "{report:?}");
        assert_eq!(report.jumps.len(), course.count(Row::Jump), "{report:?}");
        assert!(report.on_hands_s > 0.2, "{report:?}");
        assert!(report.torque_share <= 1.0 + 1.0e-9, "{report:?}");
        assert_eq!(report.bumped, None, "{report:?}");
        // What it took the walls to be is what they are.
        let walls = course.blocks.iter().filter(|b| b.name.starts_with("wall"));
        for (wall, [high, thick, _]) in walls.zip(&report.vaults) {
            assert!((wall.size.y - high).abs() < 0.01, "{wall:?}: {high}");
            assert!((wall.size.x - thick).abs() < 0.04, "{wall:?}: {thick}");
        }
    }

    #[test]
    fn most_walls_of_any_size_in_its_range_are_vaulted() {
        let vaults = random_vaults(2001, 16);
        let stood = vaults.iter().filter(|(_, outcome)| outcome.stood);
        assert!(stood.clone().count() >= 11, "{vaults:?}");
        for (wall, outcome) in stood {
            assert!(outcome.hands_s > 0.1, "{wall:?}: {outcome:?}");
        }
    }

    #[test]
    fn every_course_has_walls_and_jumps_and_room_before_them() {
        for seed in 0..100 {
            let course = Course::new(seed);
            assert_eq!(course.count(Row::Wall), 2, "{seed}");
            assert_eq!(course.count(Row::Jump), 2, "{seed}");
            for pair in course.blocks.windows(2) {
                if !pair[1].name.starts_with("wall") {
                    continue;
                }
                let ends = pair
                    .iter()
                    .map(|b| [b.top.x - 0.5 * b.size.x, b.top.x + 0.5 * b.size.x]);
                let ends: Vec<_> = ends.collect();
                assert!(ends[1][0] - ends[0][0] > 0.84, "{seed}");
                assert!(ends[0][1] - ends[1][1] > 0.75, "{seed}");
            }
        }
    }
}
