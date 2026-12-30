//! The Unitree G1 walks while balls of 3 kg are thrown at its chest, and puts
//! its feet elsewhere, and sooner, to stay up.
//!
//! ```text
//! cargo run --release -p g1_shoved --example 175_g1_shoved -- --smoke
//! cargo run --release -p g1_shoved --example 175_g1_shoved -- --sweep
//! cargo run --release -p g1_shoved --example 175_g1_shoved -- --gif
//! ```
//!
//! `--smoke` throws one ball at a robot that keeps to its steps, which falls,
//! and five at one that does not. `--sweep` throws from eight sides at several
//! speeds and moments and counts who stays up. `--film` writes frames of the
//! smoke run to `target/g1-shoved` and `--gif` the demo GIF.

mod strider;
mod walk_on;

use g1_parkour::stage::render_film;
use std::path::{Path, PathBuf};
use walk_on::{floor, root, run, Report, Throw, SETTLE_S};

/// How far the robot goes in the film.
const COURSE_M: f64 = 8.0;
/// Before the hit, how much of a walk is filmed.
const LEADS_S: f64 = 1.6;

/// The balls of the film: when, which way they fly, and how fast. Picked from
/// 40 orders tried, of which the robot took 15 to the end.
const THROWS: [Throw; 5] = [
    throw(4.17, 90.0, 4.0),
    throw(6.64, 315.0, 4.0),
    throw(9.20, 180.0, 3.5),
    throw(11.65, 0.0, 3.5),
    throw(14.09, 270.0, 4.5),
];

const fn throw(at_s: f64, toward_deg: f64, speed_m_s: f64) -> Throw {
    Throw {
        at_s,
        toward_rad: toward_deg * std::f64::consts::PI / 180.0,
        speed_m_s,
    }
}

fn check(kept: &Report, moved: &Report) {
    assert!(kept.fell, "{kept:?}");
    assert!(!moved.fell, "{moved:?}");
    assert!(
        moved.shoves_ns.iter().all(|shove| *shove > 5.0),
        "{moved:?}"
    );
    assert!(moved.torque_share <= 1.0 + 1.0e-9, "{moved:?}");
    assert!(moved.least_apart_m > 0.10, "{moved:?}");
    assert!(moved.off_end_m < 0.10, "{moved:?}");
}

/// Throws one ball at a time from eight sides at four moments of two steps, and
/// prints how many of the four the robot takes at each speed.
fn sweep() {
    const MOMENTS: usize = 4;
    /// Whether the robot moves its steps, and how fast the ball is.
    const ROWS: [(bool, f64); 5] = [
        (false, 3.0),
        (true, 3.0),
        (true, 4.0),
        (true, 5.0),
        (true, 6.0),
    ];
    let jobs = ROWS.len() * 8 * MOMENTS;
    let next = std::sync::atomic::AtomicUsize::new(0);
    let done = std::sync::Mutex::new(vec![(false, 0.0); jobs]);
    std::thread::scope(|scope| {
        for _ in 0..std::thread::available_parallelism().map_or(1, usize::from) {
            scope.spawn(|| loop {
                let job = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if job >= jobs {
                    break;
                }
                let (reacts, speed_m_s) = ROWS[job / (8 * MOMENTS)];
                let (side, moment) = (job / MOMENTS % 8, job % MOMENTS);
                let at_s = SETTLE_S + 2.8 + 1.12 * moment as f64 / MOMENTS as f64;
                let ball = throw(at_s, 45.0 * side as f64, speed_m_s);
                let (report, _) = run(9.0, &[ball], reacts, Some(at_s + 3.0), false);
                done.lock().expect("results")[job] = (!report.fell, report.shoves_ns[0]);
            });
        }
    });
    let done = done.into_inner().expect("results");
    println!("which way the ball flies, from the robot's: 0 ahead, 90 to its left");
    println!("stays up, of {MOMENTS}, and the mean shove in N s");
    for ((reacts, speed_m_s), row) in ROWS.iter().zip(done.chunks(8 * MOMENTS)) {
        println!("ball at {speed_m_s} m/s, feet put elsewhere: {reacts}");
        for (side, runs) in row.chunks(MOMENTS).enumerate() {
            let up = runs.iter().filter(|(up, _)| *up).count();
            let mean = runs.iter().map(|(_, shove)| shove).sum::<f64>() / MOMENTS as f64;
            print!("  {} deg {up} ({mean:.1})", 45 * side);
        }
        println!();
    }
}

/// Encodes the GIF anew with more colors, and some kept for the white robot,
/// the balls and the small footprints.
fn encode(frames: &Path, to: &Path) -> std::io::Result<()> {
    let status = std::process::Command::new("python3")
        .arg(root().join("tools/encode_gif.py"))
        .args([frames, to])
        .args(["--fps", "12.5", "--colors", "112", "--keep"])
        .args([
            "e030b0", "70dcdc", "68b0b0", "c8c8cc", "a0a0a6", "787880", "d8a030", "ff8c1a",
        ])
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
    let ((kept, first), (moved, second)) = std::thread::scope(|scope| {
        let kept = scope.spawn(|| run(COURSE_M, &THROWS[..1], false, None, filmed));
        let moved = run(COURSE_M, &THROWS, true, None, filmed);
        (kept.join().expect("a run"), moved)
    });
    println!("keeps to its steps: {kept:.3?}");
    println!("puts its feet elsewhere: {moved:.3?}");
    check(&kept, &moved);
    if filmed {
        // The same ball twice: first the robot that falls, then the other.
        let from = ((THROWS[0].at_s - LEADS_S) * 25.0) as usize;
        let mut moments = first[from.min(first.len())..].to_vec();
        moments.extend_from_slice(&second[from.min(second.len())..]);
        let to = gif.then(|| root().join("docs/media/showcase-g1-shoved.gif"));
        let still: Option<usize> = std::env::args()
            .skip_while(|argument| argument != "--still")
            .nth(1)
            .and_then(|value| value.parse().ok());
        let frames: PathBuf = root().join("target/g1-shoved");
        render_film(&[floor()], &moments, &frames, to.clone(), still).expect("render");
        if let (Some(to), None) = (to, still) {
            encode(&frames, &to).expect("encode");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_robot_that_moves_its_steps_takes_a_ball_that_fells_one_that_does_not() {
        let ball = [throw(3.0, 90.0, 4.0)];
        let [kept, moved, again] = std::thread::scope(|scope| {
            [false, true, true]
                .map(|reacts| scope.spawn(move || run(1.8, &ball, reacts, None, false).0))
                .map(|walk| walk.join().expect("a run"))
        });
        check(&kept, &moved);
        assert_eq!(moved, again);
    }
}
