//! The Unitree G1 walks over bumps, up a ramp and down another without being
//! told of them. It feels the ground with its soles.
//!
//! ```text
//! cargo run --release -p g1_rough_ground --example 176_g1_rough_ground -- --smoke
//! cargo run --release -p g1_rough_ground --example 176_g1_rough_ground -- --sweep
//! cargo run --release -p g1_rough_ground --example 176_g1_rough_ground -- --gif
//! ```
//!
//! `--smoke` sends two robots over the same ground: one that takes it for a
//! floor, which falls, and one that feels it. `--sweep` counts who gets over
//! other grounds, rougher and steeper. `--film` writes frames of the smoke
//! run to `target/g1-rough-ground` and `--gif` the demo GIF.

mod ground;
mod walk_over;

use g1_parkour::stage::render_film;
use ground::{Ground, Kind};
use std::path::{Path, PathBuf};
use walk_over::{root, run, Report, GOAL_M};

/// The ground of the film.
const FILMED: Kind = Kind {
    seed: 101,
    bumps_m: 0.02,
    slope: 0.10,
};

/// How much of the walk that ends in a fall is filmed.
const LEADS_S: f64 = 7.0;

fn check(blind: &Report, feels: &Report) {
    assert!(blind.fell, "{blind:?}");
    assert!(!feels.fell, "{feels:?}");
    assert!((feels.reached_m - GOAL_M).abs() < 0.4, "{feels:?}");
    assert!(feels.torque_share <= 1.0 + 1.0e-9, "{feels:?}");
    assert!(feels.trunk_tilt_deg < 30.0, "{feels:?}");
}

/// Runs jobs `0..count` on all processors.
fn all<T: Send>(count: usize, job: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let next = std::sync::atomic::AtomicUsize::new(0);
    let done = std::sync::Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..std::thread::available_parallelism().map_or(1, usize::from) {
            scope.spawn(|| loop {
                let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if k >= count {
                    break;
                }
                let result = job(k);
                done.lock().expect("results").push((k, result));
            });
        }
    });
    let mut done = done.into_inner().expect("results");
    done.sort_by_key(|(k, _)| *k);
    done.into_iter().map(|(_, result)| result).collect()
}

/// Counts who gets to the end of grounds from seeds that nothing was tuned on.
fn sweep() {
    const SEEDS: usize = 8;
    const FIRST: u64 = 101;
    /// Whether the robot feels the ground, its bumps and its ramps.
    const ROWS: [(bool, f64, f64); 7] = [
        (false, 0.01, 0.0),
        (false, 0.02, 0.10),
        (true, 0.02, 0.10),
        (true, 0.03, 0.0),
        (true, 0.03, 0.15),
        (true, 0.04, 0.0),
        (true, 0.02, 0.20),
    ];
    let done = all(ROWS.len() * SEEDS, |job| {
        let (feels, bumps_m, slope) = ROWS[job / SEEDS];
        let seed = FIRST + (job % SEEDS) as u64;
        run(
            &Ground::new(Kind {
                seed,
                bumps_m,
                slope,
            }),
            feels,
            false,
        )
        .0
    });
    for ((feels, bumps_m, slope), runs) in ROWS.iter().zip(done.chunks(SEEDS)) {
        let over = runs.iter().filter(|run| !run.fell).count();
        let reached: Vec<String> = runs
            .iter()
            .map(|run| format!("{:.1}", run.reached_m))
            .collect();
        println!(
            "bumps {:.0} cm, ramps {:.0} %, feels the ground: {feels}: {over} of {SEEDS}, as far as {} m",
            100.0 * bumps_m,
            100.0 * slope,
            reached.join(" ")
        );
    }
}

/// Encodes the GIF anew with more colors, and some kept for the white robot
/// and its footprints.
fn encode(frames: &Path, to: &Path) -> std::io::Result<()> {
    let status = std::process::Command::new("python3")
        .arg(root().join("tools/encode_gif.py"))
        .args([frames, to])
        .args(["--fps", "12.5", "--colors", "112", "--keep"])
        .args(["e030b0", "70dcdc", "c8c8cc", "a0a0a6", "787880"])
        .status()?;
    if status.success() {
        Ok(())
    } else {
        Err(std::io::Error::other("encode_gif.py failed"))
    }
}

fn flag(name: &str) -> bool {
    std::env::args().any(|argument| argument == name)
}

fn main() {
    if flag("--sweep") {
        return sweep();
    }
    let (gif, film) = (flag("--gif"), flag("--film"));
    let filmed = gif || film;
    let ground = Ground::new(FILMED);
    let runs = all(2, |k| run(&ground, k == 1, filmed));
    let [(blind, first), (feels, second)] = runs.try_into().expect("two runs");
    println!("takes it for a floor: {blind:.3?}");
    println!("feels the ground: {feels:.3?}");
    check(&blind, &feels);
    if filmed {
        // Of the robot that falls, only the end.
        let from = first.len().saturating_sub((LEADS_S * 25.0) as usize);
        let mut moments = first[from..].to_vec();
        moments.extend(second);
        let laid = ground.drawn();
        for moment in &mut moments {
            moment.items.extend(laid.iter().cloned());
        }
        let to = gif.then(|| root().join("docs/media/showcase-g1-rough-ground.gif"));
        let still: Option<usize> = std::env::args()
            .skip_while(|argument| argument != "--still")
            .nth(1)
            .and_then(|value| value.parse().ok());
        let frames: PathBuf = root().join("target/g1-rough-ground");
        render_film(&[], &moments, &frames, to.clone(), still).expect("render");
        if let (Some(to), None) = (to, still) {
            encode(&frames, &to).expect("encode");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_robot_that_feels_the_ground_gets_over_what_fells_one_that_does_not() {
        let ground = Ground::new(FILMED);
        let runs = all(3, |k| run(&ground, k == 2, false).0);
        assert_eq!(runs[0], runs[1]);
        check(&runs[0], &runs[2]);
    }
}
