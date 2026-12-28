//! Unitree G1 rides a freely rolling ball through gates and stops in a circle.
//!
//! ```text
//! cargo run --release -p g1_ball --example 174_g1_ball
//! ```
//!
//! Nothing is learned and nothing holds the ball: every 10 ms a planner looks
//! 1.2 s ahead for how the ball is to roll and where the next foot is to land
//! on it, and a whole-body controller finds the torques for that at 500 Hz. The
//! way winds from one side to the other through three gates. On it the robot is
//! shoved, which it is not told.
//!
//! `--trials COUNT` rides that many ways of random shape and speed with random
//! shoves, from `--seed`, and counts how they end. `--stand` shoves it on the
//! spot from every side. `--film` writes frames to
//! `target/g1-ball/film` and `--gif` the demo GIF.
//!
//! The ball is rigid. That a real one is flat where it is stood on, and does
//! not pivot freely on the floor for that, is a moment on it (`ball::Patch`).

mod ball;
mod course;
mod film;
mod gait;
mod legs;
mod plan;
mod pose;
mod rider;

use course::Course;
use g1_parkour::plant::CONTROL_HZ;
use g1_parkour::walk::FEET;
use g1_sees_and_jumps::trial::every;
use rider::Rider;
use rne_core::DeterministicRng;
use rne_math::{Quat, Transform3, Vec3};
use std::path::PathBuf;
use std::process::ExitCode;

/// When it begins to step, and when to ride.
const STEPS_FROM_S: f64 = 1.0;
const RIDES_FROM_S: f64 = 2.5;
/// How long it goes on when it has arrived.
const HOLDS_S: f64 = 5.0;
/// How long a shove lasts.
const SHOVE_S: f64 = 0.15;
/// Lower than this over the ball's middle, the body has fallen.
const FALLEN_M: f64 = 0.70;
/// Posts of the gates.
const POST_M: Vec3 = Vec3::new(0.05, 1.0, 0.05);

/// A push on the chest at a time.
#[derive(Clone, Copy, Debug)]
struct Shove {
    at_s: f64,
    force_n: Vec3,
}

/// How a ride went.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Report {
    seconds: f64,
    fell: bool,
    /// Whether a link other than a foot touched something.
    bumped: bool,
    /// Farthest that the ball was from where it should have been, and how far
    /// it was from the circle's middle at the end.
    astray_m: f64,
    off_m: f64,
    /// Least room between the legs; below zero if they went through each other.
    legs_room_m: f64,
}

/// Rides a course; `film` records it.
fn ride(course: &Course, shoves: &[Shove], mut film: Option<&mut film::Recorder>) -> Report {
    let post = |(k, foot): (usize, Vec3)| {
        let middle = foot + Vec3::Y * (0.5 * POST_M.y);
        (format!("post-{k}"), middle, POST_M)
    };
    let posts: Vec<_> = course.posts().into_iter().enumerate().map(post).collect();
    let mut rider = Rider::new(&posts, STEPS_FROM_S);
    let others: Vec<String> = {
        let joints = rider.plant.bodies[0].joints.iter();
        joints
            .filter(|name| !FEET.contains(&name.as_str()))
            .cloned()
            .collect()
    };
    let others: Vec<&str> = others.iter().map(String::as_str).collect();
    let mut report = Report {
        legs_room_m: f64::INFINITY,
        ..Report::default()
    };
    let end = ((course.end_s + HOLDS_S) * CONTROL_HZ) as u64;
    for _ in 0..end {
        let t = rider.seconds();
        let shove = shoves
            .iter()
            .find(|s| (s.at_s..s.at_s + SHOVE_S).contains(&t));
        if let Some(shove) = shove {
            rider.shove(shove.force_n);
        }
        let shown = shoves.iter().find(|s| (s.at_s..s.at_s + 0.4).contains(&t));
        if let Some(film) = film.as_deref_mut() {
            let pose = rider.plant.sim.named_transform(ball::NAME).expect("ball");
            let pose = Transform3::from_translation_rotation(pose.translation, pose.rotation);
            let shown = shown.map(|shove| (rider.chest(), shove.force_n));
            film.record(&rider.plant, pose, shown);
        }
        let (state, ball, _) = rider.step(course);
        report.seconds = t;
        report.bumped |= rider.plant.touching(&others);
        report.fell = state.com.y - ball.middle.y < FALLEN_M;
        if report.fell {
            break;
        }
        let goal = course.at(t);
        report.off_m = ((ball.middle - goal.ball) * Vec3::new(1.0, 0.0, 1.0)).length();
        report.astray_m = report.astray_m.max(report.off_m);
        let room = legs::room(&rider.plant.bodies[0], &state);
        report.legs_room_m = report.legs_room_m.min(room);
    }
    report
}

/// The course and the shoves that are shown.
fn shown() -> (Course, Vec<Shove>) {
    let course = Course::new(RIDES_FROM_S, 4.2, 0.43, 0.4);
    let shove = |at_s: f64, force_n: Vec3| Shove { at_s, force_n };
    let shoves = vec![
        shove(course.begin_s + 5.0, Vec3::Z * -25.0),
        shove(course.end_s + 0.6, Vec3::Z * 40.0),
    ];
    (course, shoves)
}

/// A way of random shape and speed, with a shove on the way.
fn random(seed: u64) -> (Course, Vec<Shove>) {
    let mut dice = DeterministicRng::new(seed);
    let aside = dice.uniform_f64(0.2, 0.43) * dice.uniform_f64(-1.0, 1.0).signum();
    let course = Course::new(RIDES_FROM_S, 4.2, aside, dice.uniform_f64(0.25, 0.4));
    let at_s = dice.uniform_f64(course.begin_s, course.end_s);
    let toward = Quat::from_rotation_y(dice.uniform_f64(0.0, std::f64::consts::TAU)) * Vec3::X;
    let force_n = toward * dice.uniform_f64(10.0, 40.0);
    (course, vec![Shove { at_s, force_n }])
}

fn tell(name: &str, course: &Course, report: &Report) {
    let end = match (report.fell, report.bumped) {
        (true, _) => "fell",
        (_, true) => "bumped into a gate",
        _ => "arrived",
    };
    println!(
        "{name}: {end} after {:.1} of {:.1} s; at most {:.0} mm off the way, {:.0} at the end; legs {:.0} mm apart at least",
        report.seconds,
        course.end_s + HOLDS_S,
        1000.0 * report.astray_m,
        1000.0 * report.off_m,
        1000.0 * report.legs_room_m,
    );
}

fn trials(seed: u64, count: usize) -> Vec<Report> {
    every(count, |k| {
        let (course, shoves) = random(seed + k as u64);
        let report = ride(&course, &shoves, None);
        let name = format!("ride {} {:.1?}", seed + k as u64, shoves[0]);
        tell(&name, &course, &report);
        report
    })
}

/// Shoves a robot that steps on the spot, from every side at several moments of
/// its steps, and tells how often it stays on the ball.
fn stand_shoves(newtons: &[f64]) {
    const SIDES: [(&str, Vec3); 4] = [
        ("from behind", Vec3::X),
        ("from the front", Vec3::NEG_X),
        ("from its left", Vec3::Z),
        ("from its right", Vec3::NEG_Z),
    ];
    const MOMENTS: usize = 8;
    let count = newtons.len() * SIDES.len() * MOMENTS;
    let reports = every(count, |k| {
        let force_n = SIDES[k / MOMENTS % SIDES.len()].1 * newtons[k / MOMENTS / SIDES.len()];
        // Two steps, in parts.
        let at_s = 3.0 + 2.0 * gait::STEP_S * (k % MOMENTS) as f64 / MOMENTS as f64;
        ride(&Course::spot(3.0), &[Shove { at_s, force_n }], None)
    });
    for (k, reports) in reports.chunks(MOMENTS).enumerate() {
        let stood = reports.iter().filter(|report| !report.fell);
        let room = stood.clone().map(|report| report.legs_room_m);
        println!(
            "{:.0} N {}: stood {} of {MOMENTS}, at most {:.0} mm off, legs {:.0} mm apart at least",
            newtons[k / SIDES.len()],
            SIDES[k % SIDES.len()].0,
            stood.clone().count(),
            1000.0 * stood.map(|report| report.astray_m).fold(0.0, f64::max),
            1000.0 * room.fold(f64::INFINITY, f64::min),
        );
    }
}

fn flag(name: &str) -> bool {
    std::env::args().any(|argument| argument == name)
}

fn number(name: &str) -> Option<u64> {
    std::env::args()
        .skip_while(|argument| argument != name)
        .nth(1)
        .and_then(|value| value.parse().ok())
}

fn main() -> ExitCode {
    if let Some(count) = number("--trials") {
        let reports = trials(number("--seed").unwrap_or(1), count as usize);
        let good = |report: &&Report| !report.fell && !report.bumped;
        let good = reports.iter().filter(good).count();
        println!("{good} of {count} rides arrived");
        return ExitCode::SUCCESS;
    }
    if flag("--stand") {
        stand_shoves(&[30.0, 40.0, 50.0, 60.0]);
        return ExitCode::SUCCESS;
    }
    let (course, shoves) = shown();
    let (gif, filmed) = (flag("--gif"), flag("--film"));
    let mut film = (gif || filmed).then(film::Recorder::default);
    let report = ride(&course, &shoves, film.as_mut());
    tell("the course", &course, &report);
    if let Some(film) = film {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let to = gif.then(|| root.join("docs/media/g1-ball.gif"));
        film.render(&course, &root.join("target/g1-ball/film"), to)
            .expect("render");
    }
    if report.fell || report.bumped {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rides_through_the_gates_into_the_circle_and_repeats_itself() {
        let (course, shoves) = shown();
        let reports = every(2, |_| ride(&course, &shoves, None));
        assert_eq!(reports[0], reports[1]);
        let report = &reports[0];
        assert!(!report.fell && !report.bumped, "{report:?}");
        assert!(report.off_m < 0.05, "{report:?}");
        assert!(report.legs_room_m > 0.0, "{report:?}");
    }
}
