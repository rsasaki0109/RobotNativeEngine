//! The Unitree G1 walks without being told how it moves: it works that out from
//! an inertial sensor in its pelvis, the angles of its joints and switches under
//! its soles. The first two have the errors of real ones.
//!
//! ```text
//! cargo run --release -p g1_own_senses --example 180_g1_own_senses -- --smoke
//! cargo run --release -p g1_own_senses --example 180_g1_own_senses -- --sweep
//! cargo run --release -p g1_own_senses --example 180_g1_own_senses -- --gif
//! ```
//!
//! `--smoke` sends two robots over the slabs that rock and the ice of example
//! 179. Both go by the feet that touch the ground. The first takes every one of
//! them to stand still, is wrong about its speed once one is moved, and falls. The
//! other notices that a foot tells another speed than the inertial sensor, and
//! goes by that sensor until the foot stands again. `--sweep` counts who gets
//! over other grounds, against a robot that is told how it moves. `--film`
//! writes frames of the smoke run to `target/g1-own-senses` and `--gif` the demo
//! GIF; white footprints are where the robot takes its own to be.

use g1_loose_ground::paving::{self, Paving};
use g1_parkour::stage::render_film;
use g1_rough_ground::ground::{self, Ground};
use g1_rough_ground::walk_over::{self, root, run_as, Itself, Knows, Report};
use std::path::{Path, PathBuf};

/// The ground of the smoke run and the film.
const SHOWN: paving::Kind = paving::Kind {
    seed: 304,
    loose: 1.0,
    rocks_m: 0.02,
    slick: 1.0,
    grip: 0.1,
    apart: true,
};
/// How much of the walk that ends in a fall is filmed.
const LEADS_S: f64 = 7.0;

/// Beyond this it is past the slabs.
const OVER_M: f64 = 10.6;

fn gets_over(run: &Report) -> bool {
    !run.fell && run.reached_m > OVER_M
}

fn check(falls: &Report, walks: &Report) {
    assert!(falls.fell, "{falls:?}");
    assert!(gets_over(walks), "{walks:?}");
    assert!(walks.torque_share <= 1.0 + 1.0e-9, "{walks:?}");
    assert!(walks.trunk_tilt_deg < 30.0, "{walks:?}");
    assert!(walks.least_grip < 1.5 * SHOWN.grip, "{walks:?}");
    assert!(walks.lost.speed_m_s > 0.0, "{walks:?}");
    assert!(walks.lost.tilt_deg < 2.0, "{walks:?}");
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

/// The grounds of the sweep, by what they are like.
fn grounds(seed: u64) -> Vec<(&'static str, Box<dyn walk_over::Ground + Send + Sync>)> {
    let bumps = |bumps_m, slope| -> Box<dyn walk_over::Ground + Send + Sync> {
        Box::new(Ground::new(ground::Kind {
            seed,
            bumps_m,
            slope,
        }))
    };
    let slabs = |loose, slick, grip, apart| -> Box<dyn walk_over::Ground + Send + Sync> {
        Box::new(Paving::new(paving::Kind {
            seed,
            loose,
            rocks_m: 0.02,
            slick,
            grip,
            apart,
        }))
    };
    vec![
        ("level and firm", slabs(0.0, 0.0, 0.1, false)),
        ("bumps of 2 cm, ramps of 10 %", bumps(0.02, 0.10)),
        ("bumps of 3 cm, ramps of 15 %", bumps(0.03, 0.15)),
        ("friction 0.3", slabs(0.0, 1.0, 0.3, false)),
        ("friction 0.1", slabs(0.0, 1.0, 0.1, false)),
        ("loose by 2 cm", slabs(1.0, 0.0, 0.1, false)),
        ("loose, then friction 0.1", slabs(1.0, 1.0, 0.1, true)),
    ]
}

/// Counts who gets to the end of grounds from seeds that nothing was tuned on.
fn sweep() {
    const SEEDS: usize = 16;
    const FIRST: u64 = 401;
    const WHO: [Itself; 3] = [Itself::Told, Itself::Trusts, Itself::Doubts];
    for (kind, (name, _)) in grounds(FIRST).iter().enumerate() {
        let runs = all(WHO.len() * SEEDS, |job| {
            let (_, ground) = grounds(FIRST + (job % SEEDS) as u64).swap_remove(kind);
            run_as(&*ground, Knows::Learns, WHO[job / SEEDS], false).0
        });
        for (itself, runs) in WHO.iter().zip(runs.chunks(SEEDS)) {
            let over: Vec<&Report> = runs.iter().filter(|run| gets_over(run)).collect();
            let most = |of: fn(&Report) -> f64| over.iter().map(|run| of(run)).fold(0.0, f64::max);
            println!(
                "{name}, {itself:?}: {} of {SEEDS}; those were off by {:.2} m, {:.2} m/s, \
                 {:.1} deg at most",
                over.len(),
                most(|run| run.lost.place_m),
                most(|run| run.lost.speed_m_s),
                most(|run| run.lost.tilt_deg),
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
    let both = [Itself::Trusts, Itself::Doubts];
    let runs = all(2, |k| run_as(&ground, Knows::Learns, both[k], filmed));
    let [(falls, first), (walks, second)] = runs.try_into().expect("two runs");
    println!("{:?}: {falls:.3?}", both[0]);
    println!("{:?}: {walks:.3?}", both[1]);
    check(&falls, &walks);
    if filmed {
        // Of the robot that falls, only the end.
        let from = first.len().saturating_sub((LEADS_S * 25.0) as usize);
        let mut moments = first[from..].to_vec();
        moments.extend(second);
        let to = gif.then(|| root().join("docs/media/showcase-g1-own-senses.gif"));
        let still: Option<usize> = std::env::args()
            .skip_while(|argument| argument != "--still")
            .nth(1)
            .and_then(|value| value.parse().ok());
        let frames: PathBuf = root().join("target/g1-own-senses");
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
    fn a_robot_that_doubts_its_feet_gets_over_what_fells_one_that_does_not() {
        let ground = Paving::new(SHOWN);
        let who = [Itself::Doubts, Itself::Trusts, Itself::Doubts];
        let runs = all(3, |k| run_as(&ground, Knows::Learns, who[k], false).0);
        assert_eq!(runs[0], runs[2]);
        check(&runs[1], &runs[0]);
    }
}
