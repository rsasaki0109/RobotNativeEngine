//! The Unitree G1 walks over slabs that rock and over ice, and finds out with
//! its feet how loose and how slippery the ground is.
//!
//! ```text
//! cargo run --release -p g1_loose_ground --example 179_g1_loose_ground -- --smoke
//! cargo run --release -p g1_loose_ground --example 179_g1_loose_ground -- --sweep
//! cargo run --release -p g1_loose_ground --example 179_g1_loose_ground -- --gif
//! ```
//!
//! `--smoke` sends two robots over the same ground. The walk of example 176
//! counts on a grip that is not there and falls. The other notices when a foot
//! that stands slides, tells the friction from how its body slows down
//! meanwhile, and from then on asks no more of the ground and takes smaller
//! steps. It also takes shorter ones once a slab has rocked under it.
//! `--sweep` counts who gets over other grounds. `--film` writes frames of the
//! smoke run to `target/g1-loose-ground` and `--gif` the demo GIF.

use g1_loose_ground::paving::{Kind, Paving};
use g1_parkour::stage::render_film;
use g1_rough_ground::walk_over::{root, run, Knows, Report, GOAL_M};
use std::path::{Path, PathBuf};

/// The ground of the smoke run and the film.
const SHOWN: Kind = Kind {
    seed: 101,
    loose: 1.0,
    rocks_m: 0.02,
    slick: 1.0,
    grip: 0.1,
    apart: true,
};
/// How much of the walk that ends in a fall is filmed.
const LEADS_S: f64 = 7.0;

fn check(falls: &Report, walks: &Report) {
    assert!(falls.fell, "{falls:?}");
    assert!(!walks.fell, "{walks:?}");
    assert!((walks.reached_m - GOAL_M).abs() < 0.4, "{walks:?}");
    assert!(walks.torque_share <= 1.0 + 1.0e-9, "{walks:?}");
    assert!(walks.trunk_tilt_deg < 30.0, "{walks:?}");
    assert!(walks.least_grip < 1.2 * SHOWN.grip, "{walks:?}");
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
    const SEEDS: usize = 16;
    const FIRST: u64 = 101;
    /// Shares and depth of loose slabs, share and grip of slick ones, and
    /// whether each kind has its own half.
    const ROWS: [(f64, f64, f64, f64, bool); 8] = [
        (1.0, 0.02, 0.0, 0.1, false),
        (1.0, 0.03, 0.0, 0.1, false),
        (0.0, 0.01, 1.0, 0.3, false),
        (0.0, 0.01, 1.0, 0.1, false),
        (0.0, 0.01, 0.5, 0.1, false),
        (1.0, 0.02, 1.0, 0.1, true),
        (0.5, 0.02, 0.5, 0.3, false),
        (0.5, 0.02, 0.5, 0.1, false),
    ];
    for (loose, rocks_m, slick, grip, apart) in ROWS {
        for knows in [Knows::Feels, Knows::Learns] {
            let runs = all(SEEDS, |k| {
                let kind = Kind {
                    seed: FIRST + k as u64,
                    loose,
                    rocks_m,
                    slick,
                    grip,
                    apart,
                };
                run(&Paving::new(kind), knows, false).0
            });
            let over = runs.iter().filter(|run| !run.fell).count();
            let reached: Vec<String> = runs
                .iter()
                .map(|run| format!("{:.1}", run.reached_m))
                .collect();
            println!(
                "{:.0} % loose by {:.0} cm, {:.0} % slick at {grip}{}, {knows:?}: {over} of \
                 {SEEDS}, as far as {} m",
                100.0 * loose,
                100.0 * rocks_m,
                100.0 * slick,
                if apart { ", apart" } else { "" },
                reached.join(" ")
            );
        }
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
    let ground = Paving::new(SHOWN);
    let both = [Knows::Feels, Knows::Learns];
    let runs = all(2, |k| run(&ground, both[k], filmed));
    let [(falls, first), (walks, second)] = runs.try_into().expect("two runs");
    println!("{:?}: {falls:.3?}", both[0]);
    println!("{:?}: {walks:.3?}", both[1]);
    check(&falls, &walks);
    if filmed {
        // Of the robot that falls, only the end.
        let from = first.len().saturating_sub((LEADS_S * 25.0) as usize);
        let mut moments = first[from..].to_vec();
        moments.extend(second);
        let to = gif.then(|| root().join("docs/media/showcase-g1-loose-ground.gif"));
        let still: Option<usize> = std::env::args()
            .skip_while(|argument| argument != "--still")
            .nth(1)
            .and_then(|value| value.parse().ok());
        let frames: PathBuf = root().join("target/g1-loose-ground");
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
    fn a_robot_that_learns_its_footing_gets_over_what_fells_one_that_does_not() {
        let ground = Paving::new(SHOWN);
        let who = [Knows::Learns, Knows::Feels, Knows::Learns];
        let runs = all(3, |k| run(&ground, who[k], false).0);
        assert_eq!(runs[0], runs[2]);
        check(&runs[1], &runs[0]);
    }
}
