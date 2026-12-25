//! Unitree G1 crosses stepping stones that it has to find with its LiDAR.
//!
//! ```text
//! cargo run --release -p g1_stepping_stones --example 169_g1_stepping_stones
//! ```
//!
//! The stones are laid anew for every `--seed`: some to step on, and among
//! them leaning ones and ones too small for a foot. The robot is told where
//! it is, where the goal is, and that the deck under it is flat for its first
//! meter. All else it sees: the Livox Mid-360 in its head, noise and all,
//! fills a height map with cells of 2 cm, and at every step the next six
//! footholds are chosen on it anew. The walk itself is whole-body torque
//! control, as in example 167.
//!
//! `--seeds COUNT` runs that many fields, from `--seed`, and counts how they
//! end. `--film` writes frames to `target/g1-stepping-stones/film` and
//! `--gif` the demo GIF, with the robot's map drawn over the stones.

mod runner;

use g1_stepping_stones::film;
use runner::{End, Report, Runner};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;

/// The field shown if none is asked for.
const SHOWN: u64 = 1;

fn flag(name: &str) -> bool {
    std::env::args().any(|argument| argument == name)
}

fn number(name: &str) -> Option<u64> {
    std::env::args()
        .skip_while(|argument| argument != name)
        .nth(1)
        .and_then(|value| value.parse().ok())
}

/// Runs `count` fields from `first` on, a few at a time, and gives their
/// reports in order.
fn survey(first: u64, count: u64) -> Vec<(u64, Report)> {
    let next = AtomicU64::new(first);
    let done = Mutex::new(Vec::new());
    let threads = std::thread::available_parallelism().map_or(1, usize::from);
    std::thread::scope(|scope| {
        for _ in 0..threads.min(count as usize) {
            scope.spawn(|| loop {
                let seed = next.fetch_add(1, Ordering::Relaxed);
                if seed >= first + count {
                    break;
                }
                let report = Runner::new(seed, false).run();
                done.lock().expect("reports").push((seed, report));
            });
        }
    });
    let mut reports = done.into_inner().expect("reports");
    reports.sort_by_key(|(seed, _)| *seed);
    reports
}

fn tell(seed: u64, report: &Report) {
    println!(
        "field {seed}: {:?} at x = {:.2} m after {} steps, {:.1} s; heights seen within {:.1} cm, feet down within {:.1} cm of their places and at most {:.1} cm over an edge; {:.0}% of a motor's torque; {}",
        report.end,
        report.reached_x_m,
        report.steps,
        report.seconds,
        100.0 * report.height_error_m,
        100.0 * report.landing_error_m,
        100.0 * report.overhang_m,
        100.0 * report.torque_share,
        report
            .bumped
            .map_or("nothing bumped".into(), |link| format!("{link} bumped")),
    );
}

fn main() -> std::process::ExitCode {
    let seed = number("--seed").unwrap_or(SHOWN);
    if let Some(count) = number("--seeds") {
        let reports = survey(seed, count);
        for (seed, report) in &reports {
            tell(*seed, report);
        }
        let ended = |end: End| reports.iter().filter(|(_, r)| r.end == end).count();
        println!(
            "{count} fields: {} crossed, {} stopped where it saw no way on, {} fell",
            ended(End::Arrived),
            ended(End::Stopped),
            ended(End::Fell),
        );
        return std::process::ExitCode::SUCCESS;
    }
    let (gif, film) = (flag("--gif"), flag("--film"));
    let mut runner = Runner::new(seed, gif || film);
    let report = runner.run();
    tell(seed, &report);
    if gif || film {
        let stones = film::field_items(&runner.field.stones);
        let mut moments = std::mem::take(&mut runner.film.moments);
        for moment in &mut moments {
            moment.items.extend(stones.iter().cloned());
        }
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let to = gif.then(|| root.join("docs/media/g1-stepping-stones.gif"));
        let frames = root.join("target/g1-stepping-stones/film");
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

    use g1_parkour::stage::Look;
    use g1_stepping_stones::field::Field;

    #[test]
    fn crosses_fields_it_has_only_seen_and_repeats_itself() {
        let (reports, again) = std::thread::scope(|scope| {
            let again = scope.spawn(|| Runner::new(SHOWN, false).run());
            (survey(SHOWN, 3), again.join().expect("a run"))
        });
        assert_eq!(reports[0].1, again);
        for (seed, report) in reports {
            assert_eq!(report.end, End::Arrived, "{seed}: {report:?}");
            assert!(report.steps >= 14, "{seed}: {report:?}");
            // The map is right about where it steps, and it steps there.
            assert!(report.height_error_m < 0.005, "{seed}: {report:?}");
            assert!(report.landing_error_m < 0.02, "{seed}: {report:?}");
            assert!(report.overhang_m < 0.025, "{seed}: {report:?}");
            // Never on a leaning stone, and never past what the motors give.
            assert!(report.worst_lean_rad == 0.0, "{seed}: {report:?}");
            assert!(report.torque_share <= 1.0 + 1.0e-9, "{seed}: {report:?}");
            assert_eq!(report.bumped, None, "{seed}: {report:?}");
        }
    }

    #[test]
    fn every_field_is_its_own_and_has_a_way() {
        let tops = |seed: u64| -> Vec<_> {
            let field = Field::new(seed);
            field.stones.iter().map(|stone| stone.top).collect()
        };
        assert_eq!(tops(7), tops(7));
        assert_ne!(tops(7), tops(8));
        for seed in 0..50 {
            let field = Field::new(seed);
            let of = |look: Look| {
                let stones = field.stones.iter().filter(move |stone| stone.look == look);
                stones.collect::<Vec<_>>()
            };
            assert!(of(Look::Post).len() >= 9, "{seed}");
            assert!(of(Look::Gate).len() + of(Look::Island).len() >= 5, "{seed}");
            for pair in of(Look::Post).windows(2) {
                let step = pair[1].top - pair[0].top;
                assert!((0.26..0.35).contains(&step.x), "{seed}: {step}");
                assert!(
                    step.z.abs() < 0.33 && step.y.abs() < 0.061,
                    "{seed}: {step}"
                );
            }
        }
    }
}
