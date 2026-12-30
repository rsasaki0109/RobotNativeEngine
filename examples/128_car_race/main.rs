//! Four open-wheel cars race three laps of a circuit, and knock into each other
//! when a driver misjudges the gap.
//!
//! Each car follows the minimum-curvature racing line with pure pursuit at the
//! speed its own grip and power allow, and passes a slower car by moving onto
//! an offset line beside it. The grid is in reverse order of pace, so the
//! faster cars have to overtake. Each car is a rigid body on four tyres that
//! grip only by slipping, so one that asks for too much runs wide, and one
//! that is knocked slides. Drivers see the others a quarter of a second late;
//! nothing keeps two cars from touching but how they drive.
//!
//! ```text
//! cargo run --release -p car_race --example 128_car_race -- --smoke
//! cargo run --release -p car_race --example 128_car_race
//! ```

mod chassis;
mod crash;
mod render;
mod track;

use chassis::{Ask, Chassis, HALF_LENGTH_M, HALF_WIDTH_M, WHEELBASE_M, WHEEL_RADIUS_M};
use crash::{collide, touch, touch_wall, walls, Hit, Wall};
use rne_math::Vec3;
use rne_robot::pure_pursuit_steering;
use rne_world::Transform3;
use std::collections::VecDeque;
use std::path::PathBuf;
use track::{grip_m_s2, RacingLine, Track, WIDTH_M};

/// How often the drivers look and act.
const SIM_HZ: f64 = 200.0;
const LAPS: usize = 3;
/// Steps of the drivers for each frame of film: 12.5 in a second.
const FILM_STEPS: usize = 16;
/// Steps of physics for each look of the drivers.
const SUBSTEPS: usize = 5;
/// Friction coefficient of the slicks on this asphalt, downforce folded in.
const FRICTION: f64 = 1.7;
/// No faster than this back to the track over the grass.
const OFF_TRACK_M_S: f64 = 15.0;
/// Seconds after the start before anyone starts a pass: the grid launches
/// nose to tail and every car is "closing" on the one ahead.
const START_SETTLE_S: f64 = 4.0;
/// A driver sees the others this late, and takes them to have kept going.
const SEES_LATE_S: f64 = 0.25;
/// Over this time it sees whether they speed up or brake.
const WATCHES_S: f64 = 0.1;
/// Acceleration asked for each m/s that the speed is off.
const PEDAL_PER_S: f64 = 6.0;
/// What a car leaves to the track's edge.
const EDGE_M: f64 = 0.3;
/// A car this far ahead of another is clear of it.
const CLEAR_M: f64 = 8.0;
/// Driving up behind another car, a driver leaves this much, and this long.
const GAP_M: f64 = 0.8;
const HEADWAY_S: f64 = 0.065;
/// How fast a driver moves over to another line.
const ACROSS_M_S: f64 = 1.4;
/// How far off the racing line a passing car drives.
const PASSING_OFFSET_M: f64 = 3.6;

/// One driver and car: how much of the grip it uses, how hard it accelerates,
/// and its livery.
#[derive(Clone, Copy)]
pub(crate) struct Entry {
    pub name: &'static str,
    grip_use: f64,
    accel_m_s2: f64,
    pub livery: [f32; 4],
    pub accent: [f32; 4],
}

/// Slowest first: the grid order.
const ENTRIES: [Entry; 4] = [
    Entry {
        name: "yellow",
        grip_use: 0.76,
        accel_m_s2: 6.5,
        livery: [0.98, 0.78, 0.08, 1.0],
        accent: [0.10, 0.10, 0.12, 1.0],
    },
    Entry {
        name: "green",
        grip_use: 0.81,
        accel_m_s2: 7.3,
        livery: [0.05, 0.45, 0.30, 1.0],
        accent: [0.85, 0.85, 0.80, 1.0],
    },
    Entry {
        name: "blue",
        grip_use: 0.845,
        accel_m_s2: 8.1,
        livery: [0.10, 0.22, 0.62, 1.0],
        accent: [0.95, 0.30, 0.12, 1.0],
    },
    Entry {
        name: "red",
        grip_use: 0.875,
        accel_m_s2: 9.0,
        livery: [0.82, 0.06, 0.08, 1.0],
        accent: [0.95, 0.95, 0.95, 1.0],
    },
];

/// A car in the race.
struct Car {
    chassis: Chassis,
    entry: Entry,
    speed_profile: Vec<f64>,
    /// Speed profiles of the passing lines to the left and right of the
    /// racing line, from their own curvature.
    passing_profiles: [Vec<f64>; 2],
    /// Nearest centre-line sample, carried from step to step.
    index: usize,
    /// Distance raced, in meters: laps times lap length plus progress.
    progress_m: f64,
    /// Current and wanted offset from the racing line.
    shift_m: f64,
    shift_target_m: f64,
    /// The car being passed while a pass is on, and when the pass began.
    passing: Option<(usize, f64)>,
    /// Whether a car alongside leaves this one no room on the track.
    squeezed: bool,
    /// No new pass before this time, after one was given up.
    cooldown_until_s: f64,
    lap_times_s: Vec<f64>,
    finished: bool,
    /// How long it has hardly moved, and until when it backs out.
    stuck_s: f64,
    backing_until_s: f64,
    wheel_angle_rad: f64,
}

/// Two cars that met, or a car and a barrier.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Knock {
    pub(crate) time_s: f64,
    pub(crate) car: usize,
    pub(crate) other: Option<usize>,
    /// The hardest hit while they stayed together.
    pub(crate) closing_m_s: f64,
    pub(crate) impulse_n_s: f64,
    last_s: f64,
}

/// A car as others see it: where it is, how fast, and how far it has raced.
type State = (Transform3, f64, f64);

/// One sampled moment of the race, for rendering.
pub(crate) struct Moment {
    pub time_s: f64,
    pub cars: Vec<CarPose>,
}

#[derive(Clone, Copy)]
pub(crate) struct CarPose {
    pub transform: Transform3,
    pub steering_rad: f64,
    pub speed_m_s: f64,
    pub wheel_angle_rad: f64,
    pub braking: bool,
}

struct Report {
    finishing_order: Vec<&'static str>,
    /// Completed passes: time, passing car, passed car (grid slots).
    passes: Vec<(f64, usize, usize)>,
    lap_times: Vec<(&'static str, Vec<f64>)>,
    overtakes: usize,
    knocks: Vec<Knock>,
    max_overlap_m: f64,
    max_lateral_g: f64,
    max_off_line_m: f64,
    max_track_excursion_m: f64,
    sliding_share: f64,
    moments: Vec<Moment>,
}

fn main() {
    let smoke = std::env::args().any(|argument| argument == "--smoke");
    let track = Track::build();
    let line = RacingLine::minimum_curvature(&track, HALF_WIDTH_M + EDGE_M);
    let report = race(&track, &line, !smoke);
    print_report(&report, &track);
    check(&report);
    if smoke {
        println!("smoke ok");
        return;
    }
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let gif = root.join("docs/media/car-race.gif");
    render::render_race(
        &track,
        &line,
        &report.moments,
        (&report.passes, &report.knocks),
        &ENTRIES,
        &root.join("target/rne-car-race-frames"),
        &gif,
    )
    .expect("render the race");
    println!("wrote {}", gif.display());
}

/// The racing line moved `sign * PASSING_OFFSET_M` sideways, kept on the track.
fn passing_line(track: &Track, line: &RacingLine, sign: f64) -> RacingLine {
    let limit = 0.5 * WIDTH_M - HALF_WIDTH_M - EDGE_M;
    let offsets = line
        .offset
        .iter()
        .map(|offset| (offset + sign * PASSING_OFFSET_M).clamp(-limit, limit))
        .collect();
    RacingLine::from_offsets(track, offsets)
}

fn spawn_grid(track: &Track, line: &RacingLine) -> Vec<Car> {
    let n = track.len();
    ENTRIES
        .iter()
        .enumerate()
        .map(|(slot, entry)| {
            // Staggered two-wide grid behind the line, pole on the left.
            let back = 10 + 9 * slot;
            let index = (n - back) % n;
            let side = if slot % 2 == 0 { 2.6 } else { -2.6 };
            let (x, z) = track.at(index, side);
            let (ax, az) = track.at(index + 5, side);
            let grip = grip_m_s2(FRICTION) * entry.grip_use;
            let profile = |racing: &RacingLine| {
                racing.speed_profile(grip, entry.accel_m_s2, 16.0 * entry.grip_use, 78.0)
            };
            // Off the racing line, with less grip in hand.
            let passing_profile = |racing: &RacingLine| {
                racing.speed_profile(0.9 * grip, entry.accel_m_s2, 14.0 * entry.grip_use, 78.0)
            };
            Car {
                chassis: Chassis::parked(Vec3::new(x, 0.0, z), Vec3::new(ax - x, 0.0, az - z)),
                entry: *entry,
                speed_profile: profile(line),
                passing_profiles: [
                    passing_profile(&passing_line(track, line, 1.0)),
                    passing_profile(&passing_line(track, line, -1.0)),
                ],
                index,
                progress_m: -(back as f64),
                shift_m: side - line.offset[index],
                shift_target_m: 0.0,
                passing: None,
                squeezed: false,
                cooldown_until_s: 0.0,
                lap_times_s: Vec::new(),
                finished: false,
                stuck_s: 0.0,
                backing_until_s: 0.0,
                wheel_angle_rad: 0.0,
            }
        })
        .collect()
}

/// What the race measures as it goes.
#[derive(Default)]
struct Measured {
    knocks: Vec<Knock>,
    passes: Vec<(f64, usize, usize)>,
    max_overlap_m: f64,
    max_lateral_g: f64,
    max_off_line_m: f64,
    max_excursion_m: f64,
    sliding: usize,
    samples: usize,
}

impl Measured {
    /// A hit belongs to the last knock of the same two if it follows shortly.
    fn hit(&mut self, time_s: f64, car: usize, other: Option<usize>, hit: Hit) {
        let same = |knock: &&mut Knock| {
            knock.car == car && knock.other == other && time_s - knock.last_s < 0.5
        };
        if let Some(knock) = self.knocks.iter_mut().rev().find(same) {
            knock.last_s = time_s;
            knock.closing_m_s = knock.closing_m_s.max(hit.closing_m_s);
            knock.impulse_n_s = knock.impulse_n_s.max(hit.impulse_n_s);
            return;
        }
        self.knocks.push(Knock {
            time_s,
            car,
            other,
            closing_m_s: hit.closing_m_s,
            impulse_n_s: hit.impulse_n_s,
            last_s: time_s,
        });
    }

    /// A car has passed another once it is clear ahead of it.
    fn order(&mut self, cars: &[Car], time_s: f64) {
        for (a, car) in cars.iter().enumerate() {
            for (b, other) in cars.iter().enumerate() {
                if car.finished || other.finished || car.progress_m < other.progress_m + CLEAR_M {
                    continue;
                }
                let last = self
                    .passes
                    .iter()
                    .rev()
                    .find(|(_, x, y)| (*x, *y) == (a, b) || (*x, *y) == (b, a));
                // At the start the lower slot is ahead.
                let was_ahead = last.map_or(a < b, |(_, passer, _)| *passer == a);
                if !was_ahead {
                    self.passes.push((time_s, a, b));
                }
            }
        }
    }

    fn sample(&mut self, cars: &[Car]) {
        for car in cars {
            self.max_lateral_g = self.max_lateral_g.max(car.chassis.sideways_g());
            self.sliding += usize::from(car.chassis.slip > 1.0);
            self.samples += 1;
        }
    }
}

fn race(track: &Track, line: &RacingLine, record: bool) -> Report {
    let mut cars = spawn_grid(track, line);
    let walls = walls(track);
    let dt_s = 1.0 / SIM_HZ;
    let mut moments = Vec::new();
    let mut measured = Measured::default();
    let mut history: VecDeque<Vec<State>> = VecDeque::new();
    let mut step = 0_usize;
    while cars.iter().any(|car| !car.finished) {
        assert!(step < (240.0 * SIM_HZ) as usize, "the race never finished");
        let time_s = step as f64 * dt_s;
        for car in &mut cars {
            advance_progress(car, track, line, time_s, &mut measured);
        }
        let now: Vec<State> = cars.iter().map(state).collect();
        history.push_back(now.clone());
        let seen = expected(&history, dt_s);
        if history.len() >= ((SEES_LATE_S + WATCHES_S) * SIM_HZ) as usize {
            history.pop_front();
        }
        let asks: Vec<Ask> = cars
            .iter_mut()
            .enumerate()
            .map(|(i, car)| {
                let mut view = seen.clone();
                view[i] = now[i];
                plan_pass(car, i, &view, track, line, time_s);
                drive(car, i, &view, track, line, time_s)
            })
            .collect();
        for substep in 0..SUBSTEPS {
            let small_s = dt_s / SUBSTEPS as f64;
            for (car, ask) in cars.iter_mut().zip(&asks) {
                car.chassis.advance(track, car.index, *ask, small_s);
                car.wheel_angle_rad += car.chassis.speed_m_s() * small_s / WHEEL_RADIUS_M;
            }
            let at_s = time_s + substep as f64 * small_s;
            meet(&mut cars, &walls, at_s, &mut measured);
        }
        measured.sample(&cars);
        measured.order(&cars, time_s);
        if record && step.is_multiple_of(FILM_STEPS) {
            moments.push(snapshot(&cars, &asks, time_s));
        }
        step += 1;
    }
    report(&cars, measured, moments)
}

/// Knocks apart the cars that touch, and cars off the barriers.
fn meet(cars: &mut [Car], walls: &[Wall], time_s: f64, measured: &mut Measured) {
    for a in 0..cars.len() {
        for wall in walls {
            let car = &mut cars[a].chassis;
            let hit = touch_wall(car, wall).and_then(|at| collide(car, None, &at));
            if let Some(hit) = hit {
                measured.hit(time_s, a, None, hit);
            }
        }
        let (first, rest) = cars.split_at_mut(a + 1);
        for (offset, other) in rest.iter_mut().enumerate() {
            let (car, other) = (&mut first[a].chassis, &mut other.chassis);
            if let Some(at) = touch(car, other) {
                measured.max_overlap_m = measured.max_overlap_m.max(at.depth_m);
                if let Some(hit) = collide(car, Some(other), &at) {
                    measured.hit(time_s, a, Some(a + 1 + offset), hit);
                }
            }
        }
    }
}

fn state(car: &Car) -> State {
    let transform =
        Transform3::from_translation_rotation(car.chassis.position, car.chassis.rotation);
    (transform, car.chassis.speed_m_s(), car.progress_m)
}

/// Where cars seen a while ago are by now if they kept going, and kept
/// speeding up or braking as they did.
fn expected(history: &VecDeque<Vec<State>>, dt_s: f64) -> Vec<State> {
    let last = history.len() - 1;
    let late = last.min((SEES_LATE_S * SIM_HZ) as usize);
    let late_s = late as f64 * dt_s;
    let watched_s = (last - late) as f64 * dt_s;
    history[0]
        .iter()
        .zip(&history[last - late])
        .map(|(before, seen)| {
            let (mut transform, speed, progress) = *seen;
            let gains = if watched_s > 0.0 {
                (speed - before.1) / watched_s
            } else {
                0.0
            };
            let by_now = (speed + gains * late_s).max(0.0);
            let went = 0.5 * (speed + by_now) * late_s;
            transform.translation += transform.rotation * Vec3::X * went;
            (transform, by_now, progress + went)
        })
        .collect()
}

/// Finds a car on the track, and counts its laps.
fn advance_progress(
    car: &mut Car,
    track: &Track,
    line: &RacingLine,
    time_s: f64,
    measured: &mut Measured,
) {
    let n = track.len() as f64;
    let position = car.chassis.position;
    let (index, lateral) = track.project(position.x, position.z, car.index, 40);
    let mut advanced = (index as f64 - car.index as f64).rem_euclid(n);
    if advanced > n / 2.0 {
        advanced -= n;
    }
    car.index = index;
    car.progress_m += advanced;
    let past_edge = lateral.abs() + HALF_WIDTH_M - 0.5 * WIDTH_M;
    measured.max_excursion_m = measured.max_excursion_m.max(past_edge);
    let off_line = (lateral - line.offset[index] - car.shift_m).abs();
    measured.max_off_line_m = measured.max_off_line_m.max(off_line);
    if !car.finished && car.progress_m >= track.length_m * (car.lap_times_s.len() + 1) as f64 {
        let previous: f64 = car.lap_times_s.iter().sum();
        car.lap_times_s.push(time_s - previous);
        car.finished = car.lap_times_s.len() >= LAPS;
    }
}

fn report(cars: &[Car], measured: Measured, moments: Vec<Moment>) -> Report {
    let mut finishing: Vec<&Car> = cars.iter().collect();
    finishing.sort_by(|a, b| {
        let ta: f64 = a.lap_times_s.iter().sum();
        let tb: f64 = b.lap_times_s.iter().sum();
        ta.total_cmp(&tb)
    });
    // Net passes: pairs that finished in the opposite order to the grid.
    let finish_rank: Vec<usize> = cars
        .iter()
        .map(|car| {
            finishing
                .iter()
                .position(|other| other.entry.name == car.entry.name)
                .expect("finished")
        })
        .collect();
    let overtakes = (0..cars.len())
        .flat_map(|a| (a + 1..cars.len()).map(move |b| (a, b)))
        .filter(|(a, b)| finish_rank[*a] > finish_rank[*b])
        .count();
    Report {
        passes: measured.passes,
        finishing_order: finishing.iter().map(|car| car.entry.name).collect(),
        lap_times: cars
            .iter()
            .map(|car| (car.entry.name, car.lap_times_s.clone()))
            .collect(),
        overtakes,
        knocks: measured.knocks,
        max_overlap_m: measured.max_overlap_m,
        max_lateral_g: measured.max_lateral_g,
        max_off_line_m: measured.max_off_line_m,
        max_track_excursion_m: measured.max_excursion_m,
        sliding_share: measured.sliding as f64 / measured.samples.max(1) as f64,
        moments,
    }
}

/// What the driver does with hands and feet: holds the line at the speed it
/// wants without asking the front tyres for more than they have, and backs out
/// after getting stuck.
fn drive(
    car: &mut Car,
    me: usize,
    states: &[State],
    track: &Track,
    line: &RacingLine,
    time_s: f64,
) -> Ask {
    let (steering, target_speed, tow) = command(car, me, states, track, line, car.index);
    let speed = car.chassis.speed_m_s();
    if speed.abs() < 1.0 && time_s > START_SETTLE_S && time_s > car.backing_until_s {
        car.stuck_s += 1.0 / SIM_HZ;
        if car.stuck_s > 1.0 {
            car.backing_until_s = time_s + 1.6;
        }
    } else {
        car.stuck_s = 0.0;
    }
    if time_s < car.backing_until_s {
        return Ask {
            steer_rad: -steering,
            pull_m_s2: 4.0,
            reverse: true,
        };
    }
    let most = car.entry.accel_m_s2 * (1.0 + 0.4 * tow);
    Ask {
        steer_rad: car.chassis.steer_within_grip(steering),
        pull_m_s2: (PEDAL_PER_S * (target_speed - speed)).clamp(-16.0, most),
        reverse: false,
    }
}

/// Steering and speed for one car this step, and how deep it is in a tow.
fn command(
    car: &Car,
    me: usize,
    states: &[State],
    track: &Track,
    line: &RacingLine,
    index: usize,
) -> (f64, f64, f64) {
    let n = track.len();
    let (transform, speed, _) = states[me];
    let lookahead = (0.45 * speed).clamp(7.0, 30.0) as usize;
    let ahead = (index + lookahead) % n;
    // The passing offset rides on the racing line, which itself runs
    // to the edges; the sum is clamped to the track, or a car passing
    // on the outside of a corner aims past the kerb.
    let edge = 0.5 * WIDTH_M - HALF_WIDTH_M - EDGE_M;
    let position = transform.translation;
    let (_, lateral) = track.project(position.x, position.z, index, 40);
    let target_offset = crash::behind_barrier(track, index, lateral)
        .unwrap_or((line.offset[ahead] + car.shift_m).clamp(-edge, edge));
    let squeezed = car.squeezed;
    let (tx, tz) = track.at(ahead, target_offset);
    let steering = pure_pursuit_steering(
        &transform,
        Vec3::new(tx, 0.0, tz),
        WHEELBASE_M,
        lookahead as f64,
    );
    // Blend toward the passing line's own profile as the car moves
    // across to it.
    let across = (car.shift_m.abs() / PASSING_OFFSET_M).min(1.0);
    let side = usize::from(car.shift_m < 0.0);
    let mut target_speed =
        car.speed_profile[index] * (1.0 - across) + car.passing_profiles[side][index] * across;
    // The tow: close behind another car in the same lane, drag drops,
    // so the car accelerates harder and, where the next 80 m does not
    // brake, can run a little past its own profile.
    let tow = slipstream(car, me, states, track);
    if flat_out_ahead(&car.speed_profile, index, 80) {
        target_speed += 4.0 * tow;
    }
    target_speed = target_speed.min(follow_speed(car, me, states, track, speed));
    if squeezed {
        // No room beside the car ahead: lift and drop in behind it.
        target_speed = target_speed.min((speed - 3.0).max(8.0));
    }
    if lateral.abs() > 0.5 * WIDTH_M + HALF_WIDTH_M {
        target_speed = target_speed.min(OFF_TRACK_M_S);
    }
    target_speed = target_speed.max(0.0);
    if car.finished {
        target_speed = target_speed.min(25.0);
    }
    (steering, target_speed, tow)
}

/// Every car's pose at `time_s`, for rendering.
fn snapshot(cars: &[Car], asks: &[Ask], time_s: f64) -> Moment {
    Moment {
        time_s,
        cars: cars
            .iter()
            .zip(asks)
            .map(|(car, ask)| CarPose {
                transform: state(car).0,
                steering_rad: car.chassis.steer_rad,
                speed_m_s: car.chassis.speed_m_s(),
                wheel_angle_rad: car.wheel_angle_rad,
                braking: ask.pull_m_s2 < -2.0,
            })
            .collect(),
    }
}

/// Arc distance from `from` forward to `to` around the lap, in meters.
fn gap_ahead(from_m: f64, to_m: f64) -> f64 {
    to_m - from_m
}

/// Starts, holds and ends a pass. A car that is closing on the car ahead by
/// more than 1 m/s, or is held up within 15 m of a car slower than its own
/// speed profile allows, moves onto a line beside it, on the side with more room
/// over the next stretch, and stays there until it is 8 m clear, or gives up
/// when the other car pulls away or six seconds bring no gain. The car being
/// passed keeps the racing line.
fn plan_pass(
    car: &mut Car,
    me: usize,
    states: &[State],
    track: &Track,
    line: &RacingLine,
    time_s: f64,
) {
    let (_, my_speed, my_progress) = states[me];
    let n = track.len();
    let limit = 0.5 * WIDTH_M - HALF_WIDTH_M - EDGE_M;
    match car.passing {
        Some((other, began_s)) => {
            let ahead_of_me = states[other].2 - my_progress;
            // Done once 8 m clear; abandoned if the other car pulls away or
            // six seconds bring no gain.
            let done = ahead_of_me < -CLEAR_M;
            let lost = ahead_of_me > 30.0 || (time_s - began_s > 6.0 && ahead_of_me > 0.0);
            if lost {
                car.cooldown_until_s = time_s + 3.0;
            }
            if done || lost {
                car.passing = None;
                car.shift_target_m = 0.0;
            }
        }
        None if time_s > START_SETTLE_S.max(car.cooldown_until_s) => {
            let closing = states
                .iter()
                .enumerate()
                .find(|(other, (_, speed, progress))| {
                    let gap = gap_ahead(my_progress, *progress);
                    // Closing, or held up: close behind a car slower than this
                    // car could be going here.
                    let closing = my_speed > speed + 1.0;
                    let held_up = gap < 15.0 && car.speed_profile[car.index] > speed + 1.5;
                    let towing = gap < 20.0;
                    *other != me
                        && (0.0..30.0).contains(&gap)
                        && (closing || held_up || towing)
                        && flat_out_ahead(&car.speed_profile, car.index, 120)
                });
            if let Some((other, (transform, _, _))) = closing {
                let (_, their_lateral) = track.project(
                    transform.translation.x,
                    transform.translation.z,
                    car.index,
                    60,
                );
                let room = |sign: f64| {
                    (0..80)
                        .map(|k| {
                            let i = (car.index + k) % n;
                            limit - (line.offset[i] + sign * PASSING_OFFSET_M).abs()
                        })
                        .fold(f64::INFINITY, f64::min)
                };
                // Away from where the other car is, unless that side has no room.
                let away = if their_lateral < line.offset[car.index] {
                    1.0
                } else {
                    -1.0
                };
                let sign = if room(away) >= room(-away) - 1.0 {
                    away
                } else {
                    -away
                };
                car.passing = Some((other, time_s));
                car.shift_target_m = sign * PASSING_OFFSET_M;
            }
        }
        None => {}
    }
    // Back onto the racing line before braking for the next corner: passes
    // are made on the straights, unless the pass is already alongside, in
    // which case it keeps its line through the corner.
    let alongside = car
        .passing
        .is_some_and(|(other, _)| states[other].2 - my_progress < 1.0);
    if car.shift_target_m != 0.0 && !alongside && !flat_out_ahead(&car.speed_profile, car.index, 70)
    {
        car.passing = None;
        car.shift_target_m = 0.0;
        car.cooldown_until_s = time_s + 3.0;
    }
    // The car behind is responsible: leave a car's width to any car alongside
    // and ahead, in shift space so the move is rate limited like any other.
    // The car ahead keeps its line.
    let base = line.offset[car.index % n];
    let mut goal = car.shift_target_m;
    car.squeezed = false;
    for (other, (transform, _, progress)) in states.iter().enumerate() {
        let ahead = progress - my_progress;
        if other == me || !(0.0..=2.0 * HALF_LENGTH_M + 1.0).contains(&ahead) {
            continue;
        }
        let (_, lateral) = track.project(
            transform.translation.x,
            transform.translation.z,
            car.index,
            60,
        );
        let theirs = lateral - base;
        let side = if car.shift_m >= theirs { 1.0 } else { -1.0 };
        let keep = theirs + side * SIDE_BY_SIDE_M;
        if (side > 0.0 && goal < keep) || (side < 0.0 && goal > keep) {
            goal = keep;
        }
    }
    if goal > limit - base || goal < -limit - base {
        // No room: give the pass up and fall in behind.
        car.squeezed = true;
        if car.passing.is_some() {
            car.cooldown_until_s = time_s + 3.0;
        }
        car.passing = None;
        car.shift_target_m = 0.0;
        goal = goal.clamp(-limit - base, limit - base);
    }
    // Move across at a steady rate.
    let rate = ACROSS_M_S / SIM_HZ;
    car.shift_m += (goal - car.shift_m).clamp(-rate, rate);
    car.shift_m = car.shift_m.clamp(-limit - base, limit - base);
}

/// Whether the profile holds up (never drops more than 0.5 m/s below its
/// current value) over the next `meters`: no braking zone ahead.
fn flat_out_ahead(profile: &[f64], index: usize, meters: usize) -> bool {
    let n = profile.len();
    (0..meters).all(|k| profile[(index + k) % n] >= profile[index] - 0.5)
}

/// A car's width and a margin between two cars side by side.
const SIDE_BY_SIDE_M: f64 = 2.0 * HALF_WIDTH_M + 0.3;

/// How deep in another car's tow this car is: 1 right behind it, falling to 0
/// at 30 m, and 0 unless the two are in the same lane.
fn slipstream(car: &Car, me: usize, states: &[State], track: &Track) -> f64 {
    let (my_transform, _, my_progress) = states[me];
    let (_, my_lateral) = track.project(
        my_transform.translation.x,
        my_transform.translation.z,
        car.index,
        40,
    );
    states
        .iter()
        .enumerate()
        .filter(|(other, _)| *other != me)
        .filter_map(|(_, (transform, _, progress))| {
            let gap = gap_ahead(my_progress, *progress);
            if !(0.0..30.0).contains(&gap) {
                return None;
            }
            let (_, lateral) = track.project(
                transform.translation.x,
                transform.translation.z,
                car.index,
                60,
            );
            ((lateral - my_lateral).abs() < 1.5).then_some(1.0 - gap / 30.0)
        })
        .fold(0.0, f64::max)
}

/// The speed that keeps a car from running into one directly ahead in its
/// lane: no faster than that car once within two seconds of it.
fn follow_speed(car: &Car, me: usize, states: &[State], track: &Track, my_speed: f64) -> f64 {
    let (my_transform, _, my_progress) = states[me];
    let (_, my_lateral) = track.project(
        my_transform.translation.x,
        my_transform.translation.z,
        car.index,
        40,
    );
    let mut limit = f64::INFINITY;
    for (other, (transform, speed, progress)) in states.iter().enumerate() {
        if other == me {
            continue;
        }
        let gap = gap_ahead(my_progress, *progress) - 2.0 * HALF_LENGTH_M;
        if !(-2.0 * HALF_LENGTH_M..2.0 * my_speed.max(10.0)).contains(&gap) {
            continue;
        }
        let (_, lateral) = track.project(
            transform.translation.x,
            transform.translation.z,
            car.index,
            60,
        );
        if (lateral - my_lateral).abs() < 2.0 * HALF_WIDTH_M + 0.2 {
            // Behind: close the gap no faster than a meter per second for
            // each meter left. Overlapping: drop back, rather than sit alongside a
            // car that has nowhere to go.
            limit = if gap < 0.0 {
                limit.min(speed - 2.0)
            } else {
                limit.min(speed + gap - GAP_M - HEADWAY_S * my_speed)
            };
        }
    }
    limit
}

fn print_report(report: &Report, track: &Track) {
    println!("lap length {:.0} m", track.length_m);
    for (name, laps) in &report.lap_times {
        println!(
            "{name:>7}: {}",
            laps.iter()
                .map(|t| format!("{t:.2} s"))
                .collect::<Vec<_>>()
                .join("  ")
        );
    }
    println!("finish: {}", report.finishing_order.join(" > "));
    for (time_s, passer, passed) in &report.passes {
        println!(
            "  {time_s:6.1} s  {} passes {}",
            ENTRIES[*passer].name, ENTRIES[*passed].name
        );
    }
    println!(
        "overtakes {}, peak lateral {:.2} g, a tyre past its best slip in {:.1} % of car-steps",
        report.overtakes,
        report.max_lateral_g,
        100.0 * report.sliding_share
    );
    println!(
        "worst line error {:.2} m, worst excursion past the track edge {:.2} m",
        report.max_off_line_m, report.max_track_excursion_m
    );
    for knock in &report.knocks {
        println!(
            "  {:6.2} s  {} meets {} at {:.2} m/s, {:.0} N s, for {:.2} s",
            knock.time_s,
            ENTRIES[knock.car].name,
            knock.other.map_or("a barrier", |other| ENTRIES[other].name),
            knock.closing_m_s,
            knock.impulse_n_s,
            knock.last_s - knock.time_s
        );
    }
    println!("deepest overlap {:.3} m", report.max_overlap_m);
}

fn check(report: &Report) {
    // A knock settles within a hand's breadth; nobody drives through another.
    assert!(
        report.max_overlap_m < 0.12,
        "two cars overlapped by {:.3} m",
        report.max_overlap_m
    );
    assert!(
        report.knocks.iter().any(|knock| knock.other.is_some()),
        "no two cars met"
    );
    // The grid is in reverse order of pace.
    assert!(report.overtakes >= 3, "only {} passes", report.overtakes);
}
