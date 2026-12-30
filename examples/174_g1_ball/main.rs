//! Unitree G1 rides a freely rolling ball through gates into a circle, and gets
//! off it.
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
//! `--carry` has it take a box from a table first, roll back, turn around on the
//! spot, carry the box along, and set it down on a table in front of the circle.
//! Only the squeeze of its hands holds the box. It knows where the box is
//! and how it is turned, but not what it weighs. `--trials COUNT` rides that many ways of random shape and speed with
//! random shoves, and boxes with `--carry`, from `--seed`, and counts how they
//! end. `--stand` shoves it on the spot from every side. `--search ROUNDS` looks
//! for a better way to get off the ball. `--film` writes frames
//! to `target/g1-ball/film`, or `target/g1-ball-box/film`, and `--gif` the demo
//! GIF.
//!
//! The ball is rigid. That a real one is flat where it is stood on, and does
//! not pivot freely on the floor for that, is a moment on it (`ball::Patch`).

mod ball;
mod course;
mod film;
mod gait;
mod legs;
mod load;
mod off;
mod plan;
mod pose;
mod rider;
mod search;

use course::Course;
use g1_parkour::vault::bumping;
use g1_sees_and_jumps::trial::every;
use load::Load;
use off::{Off, Way, FOUND};
use rider::Rider;
use rne_core::DeterministicRng;
use rne_math::{Quat, Transform3, Vec3};
use std::path::PathBuf;
use std::process::ExitCode;

/// When it begins to step, and when to ride.
const STEPS_FROM_S: f64 = 1.0;
const RIDES_FROM_S: f64 = 2.5;
/// How long it goes on when it has arrived.
const HOLDS_S: f64 = 6.0;
/// When it has set down a box, it rolls back once the ball is so near to where it
/// should be, or after so long, and stays there for a while.
const SETTLED_M: f64 = 0.03;
const SETTLES_S: f64 = 3.0;
const STAYS_S: f64 = 1.0;
/// How long it stands on the floor in the end, and lower than this it has fallen
/// there.
const STANDS_S: f64 = 3.0;
const DOWN_M: f64 = 0.33;
/// How near over its place the box must be for that, and how often the robot
/// moves aside for it at most.
const OVER_M: f64 = 0.015;
const LOOKS: usize = 6;
/// How long before it leaves a table it must know that it will: the planner looks
/// ahead by less.
const LOOKS_S: f64 = 1.5;
/// How long it takes the box and leaves with it, and how long it sets it down.
const TAKES_S: f64 = 5.0;
const PUTS_S: f64 = 7.5;
/// How long a shove lasts.
const SHOVE_S: f64 = 0.15;
/// Lower than this over the ball's middle, the body has fallen.
const FALLEN_M: f64 = 0.55;
/// Posts of the gates.
const POST_M: Vec3 = Vec3::new(0.05, 1.0, 0.05);

/// A push on the chest at a time.
#[derive(Clone, Copy, Debug)]
struct Shove {
    at_s: f64,
    force_n: Vec3,
}

/// A table's top, over which the box is carried: its size, how far beyond the
/// ball's middle it begins, and how far beyond that the box's middle is.
const TABLE_M: Vec3 = Vec3::new(0.40, 0.03, 0.50);
const TABLE_FROM_M: f64 = 0.17;
const BOX_ON_M: f64 = 0.11;
/// Lowest and highest tables.
const LOW_M: f64 = 1.20;
const HIGH_M: f64 = 1.33;
/// How far ahead the ball is to go to where the box should be.
const FETCH_M: f64 = 0.5;

/// A box to carry: its mass, how far it stands from the usual place on the first
/// table and how it is turned there, and how high the two tables are.
#[derive(Clone, Copy, Debug)]
struct Parcel {
    mass_kg: f64,
    astray: Vec3,
    yaw: f64,
    tables_m: [f64; 2],
}

/// Where a box stands that a robot on a ball there has right before it.
fn before(ball: Vec3, ahead: Vec3, table_m: f64) -> Vec3 {
    let on = Vec3::Y * (table_m + 0.5 * load::SIZE_M.y);
    ball + ahead * (TABLE_FROM_M + BOX_ON_M) + on
}

impl Parcel {
    /// Where its middle is before it is fetched.
    fn middle(&self) -> Vec3 {
        before(Vec3::X * FETCH_M, Vec3::X, self.tables_m[0]) + self.astray
    }

    /// The course on which it is fetched first.
    fn fetched(&self, course: Course) -> Course {
        let ahead = Quat::from_rotation_y(self.yaw) * Vec3::X;
        let ball = self.middle() - before(Vec3::ZERO, ahead, self.tables_m[0]);
        course.fetching(ball, self.yaw)
    }
}

/// How a ride went.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Report {
    seconds: f64,
    /// How long the ride is, if it does not fall.
    lasts_s: f64,
    fell: bool,
    /// Whether the ball touched a post, or the robot anything with a link other
    /// than its hands and feet, or the ball after it got off.
    bumped: bool,
    /// Whether it stood on the floor in the end, and how far from the ball.
    on_floor: bool,
    from_ball_m: f64,
    /// How far the box is from where it was to stand; infinitely if it does not.
    box_off_m: f64,
    /// What the box seemed to weigh.
    felt_kg: f64,
    /// Farthest that the ball was from where it should have been, and how far
    /// it was from it before it got off.
    astray_m: f64,
    off_m: f64,
    /// Least room between the legs; below zero if they went through each other.
    legs_room_m: f64,
}

/// What stands around: posts, and the table for a box, by name, middle, and
/// size.
fn things(course: &Course, parcel: Option<Parcel>) -> Vec<(String, Vec3, Vec3)> {
    let post = |(k, foot): (usize, Vec3)| {
        let middle = foot + Vec3::Y * (0.5 * POST_M.y);
        (format!("post-{k}"), middle, POST_M)
    };
    let mut things: Vec<_> = course.posts().into_iter().enumerate().map(post).collect();
    let tables_m = parcel.iter().flat_map(|parcel| parcel.tables_m);
    let places = [(Vec3::X * FETCH_M, Vec3::X), (course.end(), course.ahead())];
    for (k, (table_m, (ball, ahead))) in tables_m.zip(places).enumerate() {
        let from = ball + ahead * TABLE_FROM_M;
        let middle = Vec3::Y * (table_m - 0.5 * TABLE_M.y);
        let middle = from + ahead * (0.5 * TABLE_M.x) + middle;
        things.push((format!("table-{k}"), middle, TABLE_M));
        let leg = Vec3::new(0.04, table_m - TABLE_M.y, 0.04);
        for z in [-0.2, 0.2] {
            let middle = ahead * (TABLE_M.x - 0.05) + Vec3::new(0.0, 0.5 * leg.y, z);
            things.push((format!("leg-{k}{z}"), from + middle, leg));
        }
    }
    things
}

/// Whether the ball is at a post.
fn at_post(posts: &[Vec3], middle: Vec3) -> bool {
    let half = 0.5 * POST_M.x;
    posts.iter().any(|post| {
        let off = middle - *post;
        let beyond = Vec3::new(off.x.abs() - half, 0.0, off.z.abs() - half);
        beyond.max(Vec3::ZERO).length() < ball::RADIUS_M + 0.001
    })
}

/// Has the robot get off the ball from a time on, if it is to, and says when the
/// ride ends as far as is known.
fn go(course: &mut Course, rider: &mut Rider, from_s: f64) -> f64 {
    if !course.gets_off {
        return from_s;
    }
    let way = Way::from_array(FOUND);
    rider.leaves = Some((course.leave(from_s, way.rides_m_s), way));
    f64::INFINITY
}

/// Rides a course, with a box if it has a mass, which it sets down at the end;
/// `film` records it.
fn ride(
    course: &Course,
    shoves: &[Shove],
    parcel: Option<Parcel>,
    mut film: Option<&mut film::Recorder>,
) -> Report {
    let mut course = course.clone();
    let things = things(&course, parcel);
    let mut rider = Rider::new(
        &things,
        STEPS_FROM_S,
        parcel.map(|parcel| (parcel.mass_kg, parcel.middle(), parcel.yaw)),
    );
    if let Some((grip, parcel)) = rider.grip.as_mut().zip(parcel) {
        grip.closes_from_s = course.there_s() + 0.4;
        grip.place = before(course.end(), course.ahead(), parcel.tables_m[1]);
    }
    let posts = course.posts();
    let mut report = Report {
        legs_room_m: f64::INFINITY,
        lasts_s: f64::INFINITY,
        ..Report::default()
    };
    if parcel.is_none() {
        let from_s = course.end_s + HOLDS_S;
        report.lasts_s = go(&mut course, &mut rider, from_s);
    }
    while rider.seconds() < report.lasts_s {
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
            let load = rider
                .grip
                .map(|grip| Load::see(&rider.plant, grip.entity, grip.kg));
            let mut aim = Vec3::new(pose.translation.x, 1.06, 0.6 * pose.translation.z);
            if matches!(rider.off, Some(Off::Air { .. })) {
                aim = rider.chest() * Vec3::new(1.0, 0.0, 0.6) + Vec3::Y * 0.75;
            }
            film.record(&rider.plant, pose, load, shown, aim);
        }
        if let Some(grip) = &mut rider.grip {
            if !grip.risen(t) {
                course.stay(t + LOOKS_S);
            }
            // It looks where the box is until that is over its place.
            let moved_s = course
                .aside
                .last()
                .map_or(0.0, |(from, _)| from + course::ASIDE_S);
            if t > (course.end_s + 1.0).max(moved_s) && grip.lowers_from_s.is_infinite() {
                let load = Load::see(&rider.plant, grip.entity, grip.kg);
                let way = (grip.place - load.middle) * Vec3::new(1.0, 0.0, 1.0);
                grip.at_last = course.aside.len() >= LOOKS;
                let over_m = if grip.at_last { load::TIPS_M } else { OVER_M };
                if way.length() < over_m {
                    grip.lowers_from_s = t;
                } else {
                    course.aside.push((t, way.clamp_length_max(0.15)));
                }
            }
        }
        let (state, ball, _) = rider.step(&course);
        report.seconds = t;
        let room = legs::room(&rider.plant.bodies[0], &state);
        report.legs_room_m = report.legs_room_m.min(room);
        if let Some(off @ Off::Air { jump, .. }) = &rider.off {
            if jump.airborne() {
                report.lasts_s = t + STANDS_S;
            }
            report.bumped |= bumping(&rider.plant).is_some() || off.touched(&ball);
            report.fell = state.com.y < DOWN_M;
            report.on_floor = !report.fell && !jump.airborne();
            report.from_ball_m = (state.com - ball.middle).length();
            if report.fell {
                break;
            }
            continue;
        }
        report.bumped |= at_post(&posts, ball.middle) || bumping(&rider.plant).is_some();
        report.fell = state.com.y - ball.middle.y < FALLEN_M;
        if report.fell {
            break;
        }
        if !course.leaving(t) {
            let off = ball.middle - course.at(t).ball;
            report.off_m = (off * Vec3::new(1.0, 0.0, 1.0)).length();
            report.astray_m = report.astray_m.max(report.off_m);
        }
        let upright_s = rider.grip.and_then(|grip| grip.upright_s());
        if let Some(late_s) = upright_s.map(|at| t - at).filter(|late_s| *late_s > 0.0) {
            // It cannot catch itself well while it crouches or rolls back.
            let settled = report.off_m < SETTLED_M || late_s > SETTLES_S;
            if settled && course.backs_from_s.is_infinite() {
                course.backs_from_s = t;
                let from_s = t + course::BACKS_S + STAYS_S;
                report.lasts_s = go(&mut course, &mut rider, from_s);
            }
        }
    }
    if let Some(grip) = rider.grip {
        let load = Load::see(&rider.plant, grip.entity, grip.kg);
        let off = load.middle - grip.place;
        let stands = grip.let_go_s.is_some() && off.y.abs() < 0.01;
        let off = off * Vec3::new(1.0, 0.0, 1.0);
        report.felt_kg = grip.kg;
        report.box_off_m = if stands { off.length() } else { f64::INFINITY };
    }
    report
}

/// The box that is shown.
const SHOWN: Parcel = Parcel {
    mass_kg: 2.0,
    astray: Vec3::new(0.03, 0.0, 0.08),
    yaw: 0.35,
    tables_m: [1.30, 1.22],
};

/// The course and the shoves that are shown.
fn shown(carries: bool) -> (Course, Vec<Shove>) {
    let mut course = Course::new(RIDES_FROM_S, 4.2, 0.43, 0.4);
    if carries {
        course = SHOWN.fetched(course);
    }
    let shove = |at_s: f64, force_n: Vec3| Shove { at_s, force_n };
    let mut shoves = vec![shove(course.begin_s + 5.0, Vec3::Z * -25.0)];
    if carries {
        // While the hands close, and while the box comes down.
        shoves.push(shove(course.there_s() + 0.6, Vec3::Z * 30.0));
        shoves.push(shove(course.end_s + 3.2, Vec3::Z * -40.0));
    } else {
        shoves.push(shove(course.end_s + 0.6, Vec3::Z * 40.0));
    }
    (course, shoves)
}

/// A way of random shape and speed, with a shove on the way, and, if one is to be
/// carried, a random box and a shove each while it is taken and set down.
fn random(seed: u64, carries: bool) -> (Course, Vec<Shove>, Option<Parcel>) {
    let mut dice = DeterministicRng::new(seed);
    let aside = dice.uniform_f64(0.2, 0.43) * dice.uniform_f64(-1.0, 1.0).signum();
    let course = Course::new(RIDES_FROM_S, 4.2, aside, dice.uniform_f64(0.25, 0.4));
    let parcel = carries.then(|| Parcel {
        mass_kg: dice.uniform_f64(0.5, 3.0),
        astray: Vec3::new(
            dice.uniform_f64(-0.03, 0.03),
            0.0,
            dice.uniform_f64(-0.10, 0.10),
        ),
        yaw: dice.uniform_f64(-0.44, 0.44),
        tables_m: [LOW_M; 2].map(|low| dice.uniform_f64(low, HIGH_M)),
    });
    let course = match parcel {
        Some(parcel) => parcel.fetched(course),
        None => course,
    };
    let mut shove = |from_s: f64, until_s: f64| {
        let at_s = dice.uniform_f64(from_s, until_s);
        let toward = dice.uniform_f64(0.0, std::f64::consts::TAU);
        let most_n = if carries { 30.0 } else { 40.0 };
        let force_n = Quat::from_rotation_y(toward) * Vec3::X * dice.uniform_f64(10.0, most_n);
        Shove { at_s, force_n }
    };
    let mut shoves = vec![shove(course.begin_s, course.end_s)];
    if !carries {
        // Until it gets off the ball.
        shoves.push(shove(course.end_s, course.end_s + HOLDS_S + 1.0));
    }
    if carries {
        let there_s = course.there_s();
        shoves.push(shove(there_s - 0.5, there_s + TAKES_S));
        shoves.push(shove(course.end_s, course.end_s + PUTS_S));
    }
    (course, shoves, parcel)
}

fn tell(name: &str, parcel: Option<Parcel>, report: &Report) {
    let end = match (report.fell, report.bumped) {
        (true, _) => "fell",
        (_, true) => "bumped into something",
        _ if report.on_floor => "arrived and got off",
        _ => "arrived",
    };
    println!(
        "{name}: {end} after {:.1} of {:.1} s; at most {:.0} mm off the way, {:.0} at the end; legs {:.0} mm apart at least",
        report.seconds,
        report.lasts_s,
        1000.0 * report.astray_m,
        1000.0 * report.off_m,
        1000.0 * report.legs_room_m,
    );
    if let Some(parcel) = parcel {
        let stands = if report.box_off_m.is_finite() {
            format!("stands {:.0} mm off", 1000.0 * report.box_off_m)
        } else {
            "does not stand on the table".into()
        };
        println!(
            "    its box of {:.2} kg, felt as {:.2} kg, {:.0} degrees askew, on tables of {:.2} and {:.2} m, {stands}",
            parcel.mass_kg,
            report.felt_kg,
            parcel.yaw.to_degrees(),
            parcel.tables_m[0],
            parcel.tables_m[1]
        );
    }
}

fn trials(seed: u64, count: usize, carries: bool) -> Vec<Report> {
    every(count, |k| {
        let (course, shoves, parcel) = random(seed + k as u64, carries);
        let report = ride(&course, &shoves, parcel, None);
        let name = format!("ride {} {:.1?}", seed + k as u64, shoves);
        tell(&name, parcel, &report);
        report
    })
}

/// Where a shove comes from, and which way it goes if the robot faces along +x.
const SIDES: [(&str, Vec3); 4] = [
    ("from behind", Vec3::X),
    ("from the front", Vec3::NEG_X),
    ("from its left", Vec3::Z),
    ("from its right", Vec3::NEG_Z),
];

/// Shoves a robot from every side while it goes up to the box, takes it, and
/// leaves with it, and while it sets it down and leaves, and tells how often the
/// box stands where it should in the end.
fn table_shoves(newton: f64) {
    const MOMENTS: usize = 6;
    // A short way, as nothing happens on it.
    let mut course = SHOWN.fetched(Course::new(RIDES_FROM_S, 1.5, 0.0, 0.4));
    course.gets_off = false;
    let phases = [
        ("taking it", course.there_s() - 0.5, 0.5 + TAKES_S),
        ("setting it down", course.end_s, PUTS_S),
    ];
    let count = phases.len() * SIDES.len() * MOMENTS;
    let reports = every(count, |k| {
        let (_, from_s, seconds) = phases[k / MOMENTS / SIDES.len()];
        let at_s = from_s + seconds * (k % MOMENTS) as f64 / MOMENTS as f64;
        let facing = Quat::from_rotation_y(course.at(at_s).yaw);
        let force_n = facing * SIDES[k / MOMENTS % SIDES.len()].1 * newton;
        let report = ride(&course, &[Shove { at_s, force_n }], Some(SHOWN), None);
        (at_s, report)
    });
    for (k, reports) in reports.chunks(MOMENTS).enumerate() {
        let (phase, side) = (phases[k / SIDES.len()].0, SIDES[k % SIDES.len()].0);
        let good = |report: &Report| !report.fell && !report.bumped && report.box_off_m < 0.1;
        let (good, bad): (Vec<_>, Vec<_>) = reports.iter().partition(|(_, report)| good(report));
        let off = good.iter().map(|(_, report)| report.box_off_m);
        println!(
            "{newton:.0} N {side} while {phase}: {} of {MOMENTS}, at most {:.0} mm off",
            good.len(),
            1000.0 * off.fold(0.0, f64::max),
        );
        for (at_s, report) in bad {
            println!(
                "    not at {at_s:.1} s: {:.1} s, fell {}, bumped {}, box {:.0} mm off",
                report.seconds,
                report.fell,
                report.bumped,
                1000.0 * report.box_off_m,
            );
        }
    }
}

/// Shoves a robot that steps on the spot, from every side at several moments of
/// its steps, and tells how often it stays on the ball.
fn stand_shoves(newtons: &[f64]) {
    const MOMENTS: usize = 8;
    let count = newtons.len() * SIDES.len() * MOMENTS;
    let reports = every(count, |k| {
        let force_n = SIDES[k / MOMENTS % SIDES.len()].1 * newtons[k / MOMENTS / SIDES.len()];
        // Two steps, in parts.
        let at_s = 3.0 + 2.0 * gait::STEP_S * (k % MOMENTS) as f64 / MOMENTS as f64;
        ride(&Course::spot(3.0), &[Shove { at_s, force_n }], None, None)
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
    let carries = flag("--carry");
    if let Some(count) = number("--trials") {
        let reports = trials(number("--seed").unwrap_or(1), count as usize, carries);
        let good =
            |report: &&Report| report.on_floor && !report.bumped && report.box_off_m.is_finite();
        let good = reports.iter().filter(good).count();
        println!("{good} of {count} rides arrived");
        return ExitCode::SUCCESS;
    }
    if flag("--stand") {
        stand_shoves(&[30.0, 40.0, 50.0, 60.0]);
        return ExitCode::SUCCESS;
    }
    if let Some(newton) = number("--handle") {
        table_shoves(newton as f64);
        return ExitCode::SUCCESS;
    }
    if let Some(rounds) = number("--search") {
        search::run(rounds as usize);
        return ExitCode::SUCCESS;
    }
    let (course, shoves) = shown(carries);
    let (gif, filmed) = (flag("--gif"), flag("--film"));
    let mut film = (gif || filmed).then(film::Recorder::default);
    let parcel = carries.then_some(SHOWN);
    let report = ride(&course, &shoves, parcel, film.as_mut());
    tell("the course", parcel, &report);
    if let Some(film) = film {
        let name = if carries { "g1-ball-box" } else { "g1-ball" };
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let to = gif.then(|| root.join(format!("docs/media/{name}.gif")));
        film.render(
            &course,
            &things(&course, parcel),
            &root.join("target").join(name).join("film"),
            to,
        )
        .expect("render");
    }
    if !report.on_floor || report.bumped || report.box_off_m.is_infinite() {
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
        let (course, shoves) = shown(false);
        let reports = every(2, |_| ride(&course, &shoves, None, None));
        assert_eq!(reports[0], reports[1]);
        let report = &reports[0];
        assert!(!report.fell && !report.bumped, "{report:?}");
        assert!(report.on_floor && report.from_ball_m > 0.6, "{report:?}");
        assert!(report.off_m < 0.05, "{report:?}");
        assert!(report.legs_room_m > 0.0, "{report:?}");
    }

    #[test]
    fn carries_a_box_along_and_sets_it_down() {
        let (course, shoves) = shown(true);
        let report = ride(&course, &shoves, Some(SHOWN), None);
        assert!(!report.fell && !report.bumped, "{report:?}");
        assert!(report.on_floor && report.from_ball_m > 0.6, "{report:?}");
        assert!(report.box_off_m < 0.05, "{report:?}");
    }
}
