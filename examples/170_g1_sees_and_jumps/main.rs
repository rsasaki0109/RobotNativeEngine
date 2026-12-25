//! Unitree G1 crosses platforms over water that it sees with its LiDAR,
//! stepping over the narrow gaps and jumping the wide ones.
//!
//! ```text
//! cargo run --release -p g1_sees_and_jumps --example 170_g1_sees_and_jumps
//! ```
//!
//! Every `--seed` lays other platforms: how wide the gaps are, how far up or
//! down they go, and which platforms lean and are no use. As in example 169
//! the robot is told where it is, where the goal is, and that the deck is flat
//! for its first meter; all else comes from the Mid-360 in its head. It walks
//! as far as steps lead. Where they do not, it finds on its map a place to
//! take off and one to land, and works out from how far and how high they are
//! apart how to jump.
//!
//! `--seeds COUNT` runs that many courses, from `--seed`, and counts how they
//! end. `--jumps COUNT` tries that many jumps of random size on their own.
//! `--film` writes frames to `target/g1-sees-and-jumps/film` and `--gif` the
//! demo GIF.

mod course;
mod leap;
mod runner;
mod skill;
mod trial;

use g1_stepping_stones::film;
use rne_core::DeterministicRng;
use runner::{End, Report, Runner};
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use trial::Outcome;

/// The course shown if none is asked for.
const SHOWN: u64 = 4;

fn flag(name: &str) -> bool {
    std::env::args().any(|argument| argument == name)
}

fn number(name: &str) -> Option<u64> {
    std::env::args()
        .skip_while(|argument| argument != name)
        .nth(1)
        .and_then(|value| value.parse().ok())
}

/// Does `work` for every number below `count`, a few at a time, and gives the
/// results in order.
fn every<T: Send>(count: usize, work: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let next = AtomicUsize::new(0);
    let done = Mutex::new(Vec::new());
    let threads = std::thread::available_parallelism().map_or(1, usize::from);
    std::thread::scope(|scope| {
        for _ in 0..threads.min(count) {
            scope.spawn(|| loop {
                let index = next.fetch_add(1, Ordering::Relaxed);
                if index >= count {
                    break;
                }
                let result = work(index);
                done.lock().expect("results").push((index, result));
            });
        }
    });
    let mut done = done.into_inner().expect("results");
    done.sort_by_key(|(index, _)| *index);
    done.into_iter().map(|(_, result)| result).collect()
}

/// Jumps of random size, with a push a little off and feet a little off their
/// place.
fn random_jumps(seed: u64, count: usize) -> Vec<([f64; 4], Outcome)> {
    let mut dice = DeterministicRng::new(seed);
    let mut between = |range: [f64; 2]| dice.uniform_f64(range[0], range[1]);
    let jumps: Vec<[f64; 4]> = (0..count)
        .map(|_| [skill::FAR_M, skill::UP_M, [0.97, 1.03], [-0.01, 0.01]].map(&mut between))
        .collect();
    let outcomes = every(count, |index| trial::judge(jumps[index]));
    jumps.into_iter().zip(outcomes).collect()
}

fn tell(seed: u64, wide: usize, report: &Report) {
    let jumps: Vec<String> = report
        .jumps
        .iter()
        .map(|[far, up, off]| {
            let (far, up, off) = (100.0 * far, 100.0 * up, 100.0 * off);
            format!("{far:.0} cm on and {up:+.0} up, {off:.1} off")
        })
        .collect();
    println!(
        "course {seed}: {:?} at x = {:.2} m after {:.1} s and {} steps; {wide} gaps to jump: {}; heights seen within {:.1} cm; {:.0}% of a motor's torque; {}",
        report.end,
        report.reached_x_m,
        report.seconds,
        report.steps,
        jumps.join(", "),
        100.0 * report.height_error_m,
        100.0 * report.torque_share,
        report
            .bumped
            .map_or("nothing bumped".into(), |link| format!("{link} bumped")),
    );
}

fn main() -> std::process::ExitCode {
    let seed = number("--seed").unwrap_or(SHOWN);
    if let Some(count) = number("--jumps") {
        let jumps = random_jumps(seed, count as usize);
        let stood = jumps.iter().filter(|(_, outcome)| outcome.stood).count();
        let miss = |jump: &([f64; 4], Outcome)| 100.0 * jump.1.miss_m;
        println!(
            "{count} jumps: {stood} landed and stood, {:.1} cm off on average and {:.1} at most, the trunk leaning {:.2} rad at most",
            jumps.iter().map(miss).sum::<f64>() / count as f64,
            jumps.iter().map(miss).fold(0.0, f64::max),
            jumps.iter().map(|jump| jump.1.lean_rad).fold(0.0, f64::max),
        );
        return std::process::ExitCode::SUCCESS;
    }
    if let Some(count) = number("--seeds") {
        let reports = every(count as usize, |k| {
            Runner::new(seed + k as u64, false).run()
        });
        for (seed, report) in (seed..).zip(&reports) {
            tell(seed, course::Course::new(seed).jumps, report);
        }
        let ended = |end: End| reports.iter().filter(|report| report.end == end).count();
        println!(
            "{count} courses: {} crossed, {} stopped where it saw no way on, {} fell walking, {} jumping; {} jumps landed",
            ended(End::Arrived),
            ended(End::Stopped),
            ended(End::FellWalking),
            ended(End::FellJumping),
            reports.iter().map(|report| report.jumps.len()).sum::<usize>(),
        );
        return std::process::ExitCode::SUCCESS;
    }
    let (gif, film) = (flag("--gif"), flag("--film"));
    let mut runner = Runner::new(seed, gif || film);
    let report = runner.run();
    tell(seed, runner.course.jumps, &report);
    if gif || film {
        let blocks = film::field_items(&runner.course.blocks);
        let mut moments = std::mem::take(&mut runner.film.moments);
        for moment in &mut moments {
            moment.items.extend(blocks.iter().cloned());
        }
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let to = gif.then(|| root.join("docs/media/g1-sees-and-jumps.gif"));
        let frames = root.join("target/g1-sees-and-jumps/film");
        let still = number("--still").map(|still| still as usize);
        g1_parkour::stage::render_film(&[], &moments, &frames, to, still).expect("render");
    }
    if report.end == End::Arrived {
        std::process::ExitCode::SUCCESS
    } else {
        std::process::ExitCode::FAILURE
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::course::Course;
    use g1_parkour::stage::Look;

    #[test]
    fn crosses_courses_it_has_only_seen_and_repeats_itself() {
        let seeds = [SHOWN, SHOWN, 2];
        let reports = every(3, |k| Runner::new(seeds[k], false).run());
        assert_eq!(reports[0], reports[1]);
        for (seed, report) in seeds.into_iter().zip(&reports) {
            assert_eq!(report.end, End::Arrived, "{seed}: {report:?}");
            assert_eq!(report.jumps.len(), Course::new(seed).jumps, "{seed}");
            assert!(report.jumps.iter().all(|[_, _, off]| *off < 0.08));
            assert!(report.height_error_m < 0.005, "{seed}: {report:?}");
            // Never on a leaning platform, nor past what the motors give.
            assert!(report.worst_lean_rad == 0.0, "{seed}: {report:?}");
            assert!(report.torque_share <= 1.0 + 1.0e-9, "{seed}: {report:?}");
            assert_eq!(report.bumped, None, "{seed}: {report:?}");
        }
    }

    #[test]
    fn jumps_of_any_size_in_its_range_land() {
        for (jump, outcome) in random_jumps(7, 12) {
            assert!(outcome.stood, "{jump:?}: {outcome:?}");
            assert!(outcome.miss_m < 0.10, "{jump:?}: {outcome:?}");
            assert!(outcome.lean_rad < 1.0, "{jump:?}: {outcome:?}");
        }
    }

    #[test]
    fn every_course_has_gaps_of_both_kinds_and_can_be_crossed() {
        for seed in 0..100 {
            let course = Course::new(seed);
            assert!((1..=6).contains(&course.jumps), "{seed}");
            let good: Vec<_> = course
                .blocks
                .iter()
                .filter(|block| block.look != Look::Gate)
                .collect();
            assert!(good.len() > course.jumps + 1, "{seed}");
            for pair in good.windows(2) {
                let ends = [
                    pair[0].top.x + 0.5 * pair[0].size.x,
                    pair[1].top.x - 0.5 * pair[1].size.x,
                ];
                let (gap, up) = (ends[1] - ends[0], pair[1].top.y - pair[0].top.y);
                assert!((0.049..0.521).contains(&gap), "{seed}: {gap}");
                assert!((-0.251..0.171).contains(&up), "{seed}: {up}");
            }
        }
    }
}
