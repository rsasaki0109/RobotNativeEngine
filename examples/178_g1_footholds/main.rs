//! The Unitree G1 walks over uneven slabs and stairs that it has not been told
//! of, and picks for itself where to put its feet.
//!
//! ```text
//! cargo run --release -p g1_footholds --example 178_g1_footholds -- --smoke
//! cargo run --release -p g1_footholds --example 178_g1_footholds -- --sweep
//! cargo run --release -p g1_footholds --example 178_g1_footholds -- --gif
//! ```
//!
//! Both robots of `--smoke` see the same ground with the LiDAR in their heads.
//! One steps where its stride and balance take it and fits its feet to the
//! ground there, as in example 176; it falls. The other plans six steps ahead
//! over places with no edge under the sole, and at each moment puts the foot on
//! the best place near where balance wants it. `--sweep` counts who gets over
//! other grounds. `--film` writes frames of the smoke run to
//! `target/g1-footholds` and `--gif` the demo GIF.

mod blocks;

use blocks::{Blocks, Kind};
use g1_parkour::stage::render_film;
use g1_rough_ground::walk_over::{root, run, Knows, Report, GOAL_M};
use std::path::{Path, PathBuf};

/// The ground of the smoke run and the film.
const SHOWN: Kind = Kind {
    seed: 101,
    uneven_m: 0.06,
    stair_m: 0.07,
    sunk: 0.0,
};
/// How much of the walk that ends in a fall is filmed.
const LEADS_S: f64 = 7.0;

fn check(falls: &Report, walks: &Report) {
    assert!(falls.fell, "{falls:?}");
    assert!(!walks.fell, "{walks:?}");
    assert!((walks.reached_m - GOAL_M).abs() < 0.4, "{walks:?}");
    assert!(walks.torque_share <= 1.0 + 1.0e-9, "{walks:?}");
    assert!(walks.trunk_tilt_deg < 30.0, "{walks:?}");
    assert!(20 * walks.edge_steps < 3 * walks.steps, "{walks:?}");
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
    /// How uneven, how high the stairs, and the share of sunk slabs.
    const ROWS: [(f64, f64, f64); 6] = [
        (0.03, 0.04, 0.0),
        (0.06, 0.0, 0.0),
        (0.0, 0.07, 0.0),
        (0.06, 0.07, 0.0),
        (0.06, 0.07, 0.1),
        (0.08, 0.09, 0.0),
    ];
    for (uneven_m, stair_m, sunk) in ROWS {
        for knows in [Knows::Sees, Knows::Picks] {
            let runs = all(SEEDS, |k| {
                let seed = FIRST + k as u64;
                let kind = Kind {
                    seed,
                    uneven_m,
                    stair_m,
                    sunk,
                };
                run(&Blocks::new(kind), knows, false).0
            });
            let over = runs.iter().filter(|run| !run.fell).count();
            let count = |of: fn(&Report) -> usize| runs.iter().map(of).sum::<usize>();
            let reached: Vec<String> = runs
                .iter()
                .map(|run| format!("{:.1}", run.reached_m))
                .collect();
            println!(
                "uneven {:.0} cm, stairs {:.0} cm, sunk {:.0} %, {knows:?}: {over} of {SEEDS}, \
                 {} of {} steps on an edge, as far as {} m",
                100.0 * uneven_m,
                100.0 * stair_m,
                100.0 * sunk,
                count(|run| run.edge_steps),
                count(|run| run.steps),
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
    let ground = Blocks::new(SHOWN);
    let both = [Knows::Sees, Knows::Picks];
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
        let laid = ground.drawn();
        for moment in &mut moments {
            moment.items.extend(laid.iter().cloned());
        }
        let to = gif.then(|| root().join("docs/media/showcase-g1-footholds.gif"));
        let still: Option<usize> = std::env::args()
            .skip_while(|argument| argument != "--still")
            .nth(1)
            .and_then(|value| value.parse().ok());
        let frames: PathBuf = root().join("target/g1-footholds");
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
    fn a_robot_that_picks_its_footholds_gets_over_what_fells_one_that_does_not() {
        let ground = Blocks::new(SHOWN);
        let who = [Knows::Picks, Knows::Sees, Knows::Picks];
        let runs = all(3, |k| run(&ground, who[k], false).0);
        assert_eq!(runs[0], runs[2]);
        check(&runs[1], &runs[0]);
    }
}
