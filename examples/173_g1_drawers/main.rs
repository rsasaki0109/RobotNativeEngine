//! A Unitree G1 moves a roll of tape from the middle drawer of a unit to the
//! top one with both hands, by contact alone.
//!
//! The left hand hooks its fingers behind a drawer's bar, pulls, and holds it
//! while the right one takes the roll out by its wall between thumb and
//! fingers. The right hand waits with the roll beside the drawers while the
//! left one pushes the drawer shut and opens the one above, puts the roll in,
//! and the left one shuts that too. The drawers slide freely and the roll is
//! held by friction only: nothing is welded, and nothing but the robot's
//! motors, inside their torque limits, moves anything.
//!
//! It works by sight. The color and depth camera in its head is simulated with
//! what makes a real one, a RealSense D435, hard to use: the clear plastic of
//! the drawers mostly gives no depth or that of what is behind it, edges and
//! dark things have holes, one of its two eyes does not see past near things,
//! the depths err in patches, and every room has other light. The robot looks
//! for the dark bars and the pink roll; it knows their shapes and how high the
//! drawers sit, but not where the unit and the roll stand. The unit stands up
//! to 0.25 rad askew on the table. From afar the robot takes it to stand square
//! to the table's edge, and from nearer it sees by the bars which way it faces.
//! Lamps and a window mirror in the plastic and the table top, in `glare.rs`,
//! and blind the camera where they are bright. The robot looks again after each
//! part, takes a drawer whose bar its hand hides to be where the hand is, and
//! repeats what did not work. Halfway, with the drawers shut, it looks where it
//! stands: its feet may have turned a little. The simulator's own places only
//! keep the score.
//!
//! It starts a good meter away, somewhere and not quite facing the table. It
//! looks for the bars, walks up with its arms down, stops short of the table to
//! bring its hands up and look again, and walks the rest to where the bars are
//! within its reach. The walk is example 167's; a foot in the air is sent
//! elsewhere when the body sways too far for the ankles to bring it back.
//!
//! Boards 2 to 10 mm thick lie in the way, though not where it stands to work,
//! and three times something shoves its chest with 20 N for 0.15 s. It is told
//! of neither. It feels its feet land from the torques of its legs' motors in
//! `touch.rs`: one that meets a board early stands there, and one that finds no
//! floor in time goes on down.
//!
//! A motion begins while the last one still comes to rest, in `motion.rs`, and
//! one hand moves while the other does. It takes about 30 s.
//!
//! It stands on its own feet. The posture that brings the hands to their places
//! also keeps both soles down, the knees bent and the center of mass over the
//! feet; for low places the knees bend more. The legs carry it with torques
//! from a whole-body controller that knows what the soles can bear, and the
//! waist turns the head to what it looks for. The feet and legs give a little,
//! and the arms make up for how far that takes the chest, by the robot's own
//! estimate, from where it was meant to be.
//!
//! Nothing tells it where its pelvis is, how it leans or how fast it moves. It
//! works that out from an inertial sensor with noise and biases, from its joint
//! angles, whose zeros are a little off, and from the feet that should be
//! standing: a Kalman filter in `estimate.rs`. Only the motors of the waist and
//! the arms, springs inside the simulation, know their own angles exactly.
//!
//! ```text
//! cargo run --release -p g1_drawers --example 173_g1_drawers
//! ```
//!
//! `--seed 5` picks another room, `--seeds 20` tries that many and counts,
//! `--film` draws 1280 x 720 frames to `target/g1-drawers/film`, and `--gif`
//! renders `docs/media/g1-drawers.gif`.

mod arm;
mod camera;
mod estimate;
mod film;
mod glare;
mod motion;
mod room;
mod senses;
mod sight;
mod stance;
mod task;
mod touch;

use arm::Arm;
use film::Recorder;
use room::Room;
use sight::Eyes;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use task::{End, Errand, Outcome};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let number = |name: &str| {
        let place = args.iter().position(|arg| arg == name)?;
        args.get(place + 1)?.parse::<u64>().ok()
    };
    let has = |name: &str| args.iter().any(|arg| arg == name);
    let seed = number("--seed").unwrap_or(0);
    if let Some(count) = number("--seeds") {
        let outcomes = attempts(seed, count);
        for (seed, outcome) in &outcomes {
            println!("{}", report(*seed, outcome));
        }
        let done = outcomes.iter().filter(|(_, o)| o.end == End::Done).count();
        println!("{count} rooms: {done} done");
        return;
    }
    let mut recorder = Recorder::default();
    let filmed = has("--film") || has("--gif");
    let outcome = attempt(seed, &mut |arm| {
        if filmed {
            recorder.record(arm);
        }
    });
    println!("{}", report(seed, &outcome));
    let target = root().join("target/g1-drawers");
    if has("--film") {
        let frames = target.join("film");
        recorder
            .render(&frames, (1280, 720), 1)
            .expect("render the film");
        println!("wrote {}", frames.display());
    }
    if has("--gif") {
        let frames = target.join("gif");
        recorder
            .render(&frames, (512, 288), 3)
            .expect("render the GIF's frames");
        encode(&frames, &root().join("docs/media/g1-drawers.gif"));
    }
}

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn encode(frames: &Path, gif: &Path) {
    let status = std::process::Command::new("python3")
        .arg(root().join("tools/encode_gif.py"))
        .args([frames, gif])
        .args(["--fps", "10", "--colors", "64"])
        .status()
        .expect("run encode_gif.py");
    assert!(status.success(), "encode_gif.py failed");
}

fn report(seed: u64, outcome: &Outcome) -> String {
    format!(
        "room {seed}: {:?} after {:.1} s, {:.1} m in {} walks within {:.1} cm of plan, {} tries again; the hand's path within {:.1} cm of \
         reach, the arm on the body for {} steps, \
         a foot slid {:.1} cm; {} looks, off by {:.1} mm at most; its own pelvis was off by {:.1} cm, {:.2} deg and {:.1} cm/s",
        outcome.end,
        outcome.seconds,
        outcome.walked_m,
        outcome.walks,
        outcome.off_m * 100.0,
        outcome.again,
        outcome.missed_m * 100.0,
        outcome.touched,
        outcome.slipped_m * 100.0,
        outcome.looks,
        outcome.misjudged_m * 1000.0,
        outcome.lost.place_m * 100.0,
        outcome.lost.tilt_rad.to_degrees(),
        outcome.lost.speed_m_s * 100.0
    )
}

/// One room, from start to end.
fn attempt(seed: u64, watch: &mut dyn FnMut(&Arm)) -> Outcome {
    static NUMBER: AtomicU64 = AtomicU64::new(0);
    let number = NUMBER.fetch_add(1, Ordering::Relaxed);
    let name = format!("g1-drawers-{}-{number}", std::process::id());
    let dir = std::env::temp_dir().join(name);
    let room = Room::new(seed);
    let scene = room.write(&dir).expect("write the room");
    let mut arm = Arm::load(&scene, &room, seed);
    std::fs::remove_dir_all(&dir).expect("remove the room's files");
    Errand::new(&mut arm, Eyes::new(seed), watch).run()
}

/// Rooms of this and the following seeds, on a few threads.
fn attempts(first: u64, count: u64) -> Vec<(u64, Outcome)> {
    let next = AtomicU64::new(first);
    let mut outcomes: Vec<(u64, Outcome)> = std::thread::scope(|scope| {
        let workers: Vec<_> = (0..count.min(4))
            .map(|_| {
                scope.spawn(|| {
                    let seeds = std::iter::from_fn(|| {
                        let seed = next.fetch_add(1, Ordering::Relaxed);
                        (seed < first + count).then_some(seed)
                    });
                    seeds
                        .map(|seed| (seed, attempt(seed, &mut |_| {})))
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        workers
            .into_iter()
            .flat_map(|worker| worker.join().expect("a room"))
            .collect()
    });
    outcomes.sort_by_key(|(seed, _)| *seed);
    outcomes
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Three rooms, and the first of them once more: a room takes a minute.
    #[test]
    fn the_roll_goes_to_the_top_drawer_and_the_same_way_every_time() {
        let play = |seed| {
            let mut palm = None;
            let outcome = attempt(seed, &mut |arm| palm = Some(arm.palm().to_array()));
            (outcome, palm)
        };
        let [first, second, third, again] = std::thread::scope(|scope| {
            [100, 101, 102, 100]
                .map(|seed| scope.spawn(move || play(seed)))
                .map(|room| room.join().expect("a room"))
        });
        assert_eq!(format!("{first:?}"), format!("{again:?}"));
        for (outcome, _) in [first, second, third] {
            assert_eq!(outcome.end, End::Done, "{outcome:?}");
            assert_eq!(outcome.touched, 0, "{outcome:?}");
            assert!(outcome.walked_m > 0.8, "{outcome:?}");
            assert!(outcome.slipped_m < 0.04, "{outcome:?}");
        }
    }
}
