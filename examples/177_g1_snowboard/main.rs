//! The Unitree G1 rides a snowboard: down a slope in turns, over a kicker, and
//! over a second one with a back flip.
//!
//! ```text
//! cargo run --release -p g1_snowboard --example 177_g1_snowboard -- --smoke
//! cargo run --release -p g1_snowboard --example 177_g1_snowboard -- --sweep
//! cargo run --release -p g1_snowboard --example 177_g1_snowboard -- --gif
//! ```
//!
//! Its feet are fixed to a board. What moves both is weight, a simple model of
//! snow under the board, the drag of the air, and the robot's motors. `--smoke`
//! makes one run; `--sweep` counts how many runs end well that are pushed a
//! little at the start. `--film` writes frames to `target/g1-snowboard` and
//! `--gif` the demo GIF.

mod course;
mod film;
mod fly;
mod pose;
mod ride;
mod rider;
mod snow;

use course::Course;
use film::{Cut, Film};
use g1_parkour::plant::{State, CONTROL_HZ};
use g1_parkour::stage::Moment;
use g1_parkour::walk::GRAVITY_M_S2;
use rider::Rider;
use rne_math::Vec3;
use snow::Board;
use std::collections::VecDeque;
use std::path::{Path, PathBuf};

/// Where a run is over.
const FINISH_M: f64 = 328.0;

const GIF: &str = "docs/media/showcase-g1-snowboard.gif";
/// The part of the run that the GIF shows.
const GIF_S: (f64, f64) = (16.0, 33.0);
/// Jumps are watched from so far before the lip.
const RUN_UP_M: f64 = 18.0;

/// One time in the air.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Jump {
    /// From the lip to where the board touches the snow.
    far_m: f64,
    air_s: f64,
    /// Of the center of mass, over the lip that it left.
    rise_m: f64,
    /// How far the trunk turns over backwards until it stands on the snow
    /// again.
    over_deg: f64,
}

/// What came of a run.
#[derive(Clone, Debug, Default, PartialEq)]
struct Report {
    fell: bool,
    reached_m: f64,
    lasted_s: f64,
    fastest_m_s: f64,
    /// Turns that it ended, and how far it leaned in them.
    turns: usize,
    lean_deg: f64,
    jumps: Vec<Jump>,
    /// Hardest landing: speed that the center of mass loses in a fiftieth of a
    /// second, in times of gravity.
    hardest_g: f64,
    torque_share: f64,
}

/// Lying in the snow, or no longer over the board.
fn fallen(state: &State, board: &Board, course: &Course) -> bool {
    let apart = (state.com - board.at).length();
    let down = (board.turned * Vec3::Y).y < 0.0;
    state.com.y < course.height(state.com.x) + 0.3
        || !apart.is_finite()
        || apart > 1.2
        || down && board.at.y < course.height(board.at.x) + 0.1
}

/// Watches jumps: the lip, how high and how long, and how far around.
#[derive(Default)]
struct Watch {
    jumps: Vec<Jump>,
    touched: bool,
    up: Option<Vec3>,
}

impl Watch {
    fn see(&mut self, state: &State, board: &Board, course: &Course, trunk: Vec3, load: f64) {
        let before = self.up.replace(trunk).unwrap_or(trunk);
        // It starts to swing before the lip.
        let lips: Vec<f64> = course.lips_m.iter().map(|lip| lip - RUN_UP_M).collect();
        let passed = lips.iter().filter(|lip| **lip <= board.at.x).count();
        if passed > self.jumps.len() {
            self.jumps.push(Jump::default());
            self.touched = false;
        }
        let Some(jump) = self.jumps.last_mut() else {
            return;
        };
        let lip = course.lips_m[passed - 1];
        // About the axis across the slope, so that leaning aside is no turn.
        let turn = (before.x * trunk.y - before.y * trunk.x)
            .atan2(before.x * trunk.x + before.y * trunk.y);
        if !self.touched || board.at.x < lip + 25.0 {
            jump.over_deg += turn.to_degrees();
        }
        // The tail leaves the snow half a board after its middle.
        self.touched |= load > 0.0 && board.at.x > lip + 1.0;
        if !self.touched && board.at.x > lip {
            jump.far_m = board.at.x - lip;
            jump.air_s += 1.0 / CONTROL_HZ;
            jump.rise_m = jump.rise_m.max(state.com.y - course.height(lip - 1.0e-6));
        }
    }
}

/// One run down the course, pushed aside for its first meters or not.
fn run(pushed_n: f64, filmed: bool) -> (Report, Vec<Moment>) {
    let course = Course::whole();
    let mut rider = Rider::new(&course);
    let torso = rider.plant.bodies[0].link_index("torso_link");
    let mut report = Report::default();
    let mut watch = Watch::default();
    let mut film = Film::new(filmed);
    let mut speeds = VecDeque::new();
    for step in 0..(40.0 * CONTROL_HZ) as usize {
        let board = rider.board();
        if board.at.x > FINISH_M {
            break;
        }
        let push = (4.0..6.0).contains(&board.at.x);
        let state = rider.step(&course, if push { pushed_n } else { 0.0 });
        if fallen(&state, &board, &course) {
            report.fell = true;
            break;
        }
        let load = snow::hold(&board, &course).load;
        let trunk = state.motions[torso].world_transform.rotation * Vec3::Z;
        watch.see(&state, &board, &course, trunk, load);
        film.see(&course, &rider, &state, &board, load);
        report.reached_m = board.at.x;
        report.lasted_s = step as f64 / CONTROL_HZ;
        report.fastest_m_s = report.fastest_m_s.max(board.velocity.length());
        speeds.push_back(state.com_velocity);
        if speeds.len() > 10 {
            let lost = state.com_velocity - speeds.pop_front().expect("ten");
            let g = lost.length() / (10.0 / CONTROL_HZ) / GRAVITY_M_S2;
            report.hardest_g = report.hardest_g.max(g);
        }
        if board.at.x < course.lips_m[0] {
            let over = state.com - board.at;
            let lean = over.z.abs().atan2(over.y).to_degrees();
            report.lean_deg = report.lean_deg.max(lean);
        }
    }
    report.turns = rider.turned;
    report.jumps = watch.jumps;
    report.torque_share = rider.torque_share;
    (report, film.recorder.moments)
}

/// What a good run is.
fn check(report: &Report) {
    assert!(!report.fell, "{report:?}");
    assert!(report.reached_m > FINISH_M - 0.1, "{report:?}");
    assert!(report.turns >= 2, "{report:?}");
    let [straight, flip] = report.jumps[..] else {
        panic!("two jumps: {report:?}");
    };
    assert!(
        straight.air_s > 0.4 && straight.over_deg.abs() < 60.0,
        "{report:?}"
    );
    assert!(flip.air_s > 1.0, "{report:?}");
    assert!((flip.over_deg - 360.0).abs() < 60.0, "{report:?}");
    assert!(report.torque_share <= 1.0 + 1.0e-9, "{report:?}");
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

/// Counts the good runs among some that are pushed at the start, by 2 to
/// 20 N to either side: others than those it was tuned with, all odd.
fn sweep() {
    const RUNS: usize = 20;
    let pushed = |k: usize| 2.0 * (k as f64 - 10.0 + f64::from(u8::from(k >= 10)));
    let runs = all(RUNS, |k| run(pushed(k), false).0);
    for (k, run) in runs.iter().enumerate() {
        println!("{:+} N: {run:.2?}", pushed(k));
    }
    let good = runs.iter().filter(|run| !run.fell).count();
    println!("{good} of {RUNS} to the end");
}

/// Encodes the GIF anew with more colors, and some kept for the board and the
/// flags.
fn encode(frames: &Path, to: &Path) -> std::io::Result<()> {
    let status = std::process::Command::new("python3")
        .arg(root().join("tools/encode_gif.py"))
        .args([frames, to])
        .args(["--fps", "12.5", "--colors", "128", "--keep"])
        .args(["d64038", "2c62c8", "5a88c8"])
        .status()?;
    if status.success() {
        Ok(())
    } else {
        Err(std::io::Error::other("encode_gif.py failed"))
    }
}

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn flag(name: &str) -> bool {
    std::env::args().any(|argument| argument == name)
}

fn main() {
    if flag("--sweep") {
        return sweep();
    }
    let (gif, filmed) = (flag("--gif"), flag("--film"));
    let (report, moments) = run(0.0, gif || filmed);
    println!("{report:.3?}");
    check(&report);
    if gif || filmed {
        let still = std::env::args()
            .skip_while(|argument| argument != "--still")
            .nth(1)
            .and_then(|value| value.parse().ok());
        let cut = Cut {
            small: gif,
            from_s: if gif { GIF_S.0 } else { 0.0 },
            to_s: if gif { GIF_S.1 } else { f64::INFINITY },
            still,
        };
        let frames = root().join("target/g1-snowboard");
        film::render(&moments, &frames, &cut).expect("render");
        if gif && still.is_none() {
            encode(&frames, &root().join(GIF)).expect("encode");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_rides_turns_jumps_and_lands_a_flip_the_same_way_each_time() {
        let runs = all(2, |_| run(0.0, false).0);
        assert_eq!(runs[0], runs[1]);
        check(&runs[0]);
    }
}
