//! Six cars race on a road that loops, corkscrews and banks above a city,
//! dodging blocks that slide across it.
//!
//! Nothing holds the cars to the road but their speed and their wings. Each
//! car is a point mass on the road's surface: gravity, drag, downforce, tyre
//! forces inside a friction circle, and the road's push, which can only push.
//! If the push reached zero the car would fall off, and the run fails.
//!
//! Drivers know the road and its speed limits, predict where each block will
//! be when they reach it, and pick a clear lane around blocks and rivals.
//!
//! - `--smoke`: the headless race with its checks.
//! - `--survey`: prints the road's shape and clearances.
//! - `--gif`: renders `docs/media/loop-race.gif`.
//! - `--film`: renders the long cut as 1280 x 720 frames, 24 a second, in
//!   `target/loop-race`.

mod course;
mod render;

use course::{Course, WIDTH_M};
use rne_math::Vec3;

const GRAVITY: Vec3 = Vec3::new(0.0, -9.81, 0.0);
const HZ: f64 = 240.0;
const RECORD_HZ: f64 = 24.0;
const LAPS: usize = 2;
const CAR_HALF_WIDTH_M: f64 = 1.0;
const CAR_HALF_LENGTH_M: f64 = 2.4;
/// Farthest a car's middle goes from the road's middle.
const MAX_OFFSET_M: f64 = 0.5 * WIDTH_M - CAR_HALF_WIDTH_M - 0.7;
/// Over crests, speed is held down to keep this much load.
const MIN_LOAD_M_S2: f64 = 7.0;
/// Downforce and drag accelerations per speed squared.
const DOWNFORCE_PER_M: f64 = 0.0036;
const DRAG_PER_M: f64 = 0.0011;
/// Extra push on the boost strips.
const BOOST_M_S2: f64 = 14.0;
const SIDEWAYS_LIMIT_M_S2: f64 = 16.0;

/// One entry in the race.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Entry {
    pub(crate) name: &'static str,
    pub(crate) power_w_per_kg: f64,
    pub(crate) grip: f64,
    pub(crate) top_speed_m_s: f64,
    /// Tyres are kept below this load, as acceleration.
    pub(crate) max_load_m_s2: f64,
    pub(crate) livery: [f32; 3],
}

/// The grid, slowest first.
pub(crate) const ENTRIES: [Entry; 6] = [
    entry("violet", 640.0, 1.45, 64.0, 58.0, [0.55, 0.20, 1.0]),
    entry("lime", 690.0, 1.50, 67.0, 63.0, [0.55, 1.0, 0.10]),
    entry("amber", 740.0, 1.55, 70.0, 68.0, [1.0, 0.55, 0.05]),
    entry("rose", 790.0, 1.60, 73.0, 73.0, [1.0, 0.12, 0.40]),
    entry("cyan", 840.0, 1.65, 76.0, 78.0, [0.05, 0.85, 1.0]),
    entry("azure", 900.0, 1.70, 79.0, 83.0, [0.06, 0.22, 1.0]),
];

const fn entry(
    name: &'static str,
    power_w_per_kg: f64,
    grip: f64,
    top_speed_m_s: f64,
    max_load_m_s2: f64,
    livery: [f32; 3],
) -> Entry {
    Entry {
        name,
        power_w_per_kg,
        grip,
        top_speed_m_s,
        max_load_m_s2,
        livery,
    }
}

/// A block sliding from side to side across the road.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Slider {
    pub(crate) at_m: f64,
    pub(crate) period_s: f64,
    pub(crate) phase: f64,
}

pub(crate) const SLIDER_HALF: Vec3 = Vec3::new(0.6, 1.1, 1.7);
const SLIDER_REACH_M: f64 = 0.5 * WIDTH_M - 1.7;

impl Slider {
    pub(crate) fn offset_m(&self, time_s: f64) -> f64 {
        SLIDER_REACH_M * (std::f64::consts::TAU * (time_s / self.period_s + self.phase)).sin()
    }
}

/// Blocks on the straighter road between the stunts, and boost strips.
pub(crate) struct Furniture {
    pub(crate) sliders: Vec<Slider>,
    /// `(from, to)` along the course.
    pub(crate) boosts: Vec<(f64, f64)>,
}

impl Furniture {
    fn place(course: &Course) -> Self {
        let section = |name: &str| {
            course
                .sections
                .iter()
                .find(|section| section.name == name)
                .expect("section")
        };
        let after = |name: &str, meters: f64| section(name).to_m + meters;
        let places = [
            after("second loop", 130.0),
            after("loop", 25.0),
            section("corkscrew").from_m - 40.0,
            after("corkscrew", 22.0),
            after("second loop", 24.0),
            after("drop bank", 60.0),
            after("drop bank", 130.0),
            after("drop bank", 200.0),
        ];
        let sliders = places
            .iter()
            .enumerate()
            .map(|(i, at_m)| Slider {
                at_m: *at_m,
                period_s: 4.6 + 0.35 * (i % 3) as f64,
                phase: 0.37 * i as f64,
            })
            .collect();
        let boosts = ["loop", "corkscrew", "second loop", "high bank"]
            .iter()
            .map(|name| {
                let from = section(name).from_m;
                (from - 30.0, from - 6.0)
            })
            .collect();
        Self { sliders, boosts }
    }

    fn boost(&self, s_m: f64) -> f64 {
        if self
            .boosts
            .iter()
            .any(|(from, to)| (*from..*to).contains(&s_m))
        {
            BOOST_M_S2
        } else {
            0.0
        }
    }
}

struct Car {
    entry: Entry,
    /// Highest speed at each road sample, with room to brake for the next.
    limit_m_s: Vec<f64>,
    s_m: f64,
    lap: usize,
    offset_m: f64,
    /// Rates of `s_m` and `offset_m`.
    s_rate: f64,
    offset_rate: f64,
    lane_m: f64,
    /// Speed the traffic ahead allows.
    allowed_m_s: f64,
    finish_s: Option<f64>,
}

impl Car {
    fn total_m(&self, course: &Course) -> f64 {
        self.lap as f64 * course.length_m() + self.s_m
    }

    /// Advances the car on the road; returns whether it braked.
    fn step(
        &mut self,
        course: &Course,
        furniture: &Furniture,
        time_s: f64,
        report: &mut Report,
    ) -> bool {
        let dt = 1.0 / HZ;
        let sample = course.at(self.s_m);
        let surface = sample.surface(self.offset_m);
        let speed = self.s_rate * surface.stretch;
        let need = demand(
            course,
            self.s_m,
            self.offset_m,
            self.s_rate,
            self.offset_rate,
        );
        let grip = self.entry.grip * need.load.max(0.0);

        // Sideways first: hold the lane, with what the tyres have.
        let wanted_rate = lane_rate(self.lane_m, self.offset_m);
        let correction = (6.0 * (wanted_rate - self.offset_rate))
            .clamp(-SIDEWAYS_LIMIT_M_S2, SIDEWAYS_LIMIT_M_S2);
        let sideways = (need.sideways + correction).clamp(-0.95 * grip, 0.95 * grip);
        let left = (grip * grip - sideways * sideways).sqrt();

        // Then along: toward the speed limit, a little ahead.
        let ahead = ((self.s_m + 0.12 * self.s_rate) / course::STEP_M) as usize;
        let limit = self.limit_m_s[ahead % self.limit_m_s.len()];
        let target = limit.min(self.allowed_m_s);
        let engine = self.entry.power_w_per_kg / speed.max(8.0);
        let resist = DRAG_PER_M * speed * speed - GRAVITY.dot(surface.along);
        let drive = (5.0 * (target - self.s_rate) + resist).clamp(-left, left.min(engine));
        let boost = if self.s_rate < target {
            furniture.boost(self.s_m)
        } else {
            0.0
        };
        let along = drive + boost - resist;

        let curve = surface.bend * (self.s_rate * self.s_rate)
            + surface.turn * (2.0 * self.s_rate * self.offset_rate);
        let s_accel = (along - curve.dot(surface.along)) / surface.stretch;
        let offset_accel = sideways + GRAVITY.dot(sample.right) - curve.dot(sample.right);
        self.s_rate = (self.s_rate + s_accel * dt).max(0.0);
        self.offset_rate += offset_accel * dt;
        self.s_m += self.s_rate * dt;
        self.offset_m += self.offset_rate * dt;

        report.min_load_m_s2 = report.min_load_m_s2.min(need.load);
        report.max_load_m_s2 = report.max_load_m_s2.max(need.load);
        report.top_speed_m_s = report.top_speed_m_s.max(speed);
        report.max_offset_m = report.max_offset_m.max(self.offset_m.abs());
        if surface.up.y < -0.5 {
            report.inverted_s += dt;
        }
        if self.s_m >= course.length_m() {
            self.s_m -= course.length_m();
            self.lap += 1;
            if self.lap == LAPS {
                self.finish_s = Some(time_s);
            }
        }
        drive < resist - 3.0
    }
}

/// A car as drawn.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CarPose {
    pub(crate) s_m: f64,
    pub(crate) offset_m: f64,
    pub(crate) speed_m_s: f64,
    /// Angle of travel off the road's direction, positive to the right.
    pub(crate) slip_rad: f64,
    pub(crate) braking: bool,
}

pub(crate) struct Moment {
    pub(crate) time_s: f64,
    pub(crate) cars: Vec<CarPose>,
}

/// Forces that do not depend on the driver, resolved on the road.
struct Demand {
    /// Load the road pushes back with, and the tyre force sideways needed to
    /// hold the lane, both as accelerations.
    load: f64,
    sideways: f64,
}

fn demand(course: &Course, s_m: f64, offset_m: f64, s_rate: f64, offset_rate: f64) -> Demand {
    let sample = course.at(s_m);
    let surface = sample.surface(offset_m);
    let curve = surface.bend * (s_rate * s_rate) + surface.turn * (2.0 * s_rate * offset_rate);
    let speed = s_rate * surface.stretch;
    let needed = curve - GRAVITY;
    Demand {
        load: needed.dot(surface.up) + DOWNFORCE_PER_M * speed * speed,
        sideways: needed.dot(sample.right),
    }
}

/// The fastest profile that respects tyre load, grip and braking distance.
fn speed_limits(course: &Course, entry: &Entry) -> Vec<f64> {
    let n = course.samples.len();
    let mut limit: Vec<f64> = (0..n)
        .map(|i| {
            let s = i as f64 * course::STEP_M;
            let mut speed = entry.top_speed_m_s;
            while speed > 8.0 {
                let fits = [-1.0, 0.0, 1.0].iter().all(|side| {
                    let need = demand(course, s, side * MAX_OFFSET_M, speed, 0.0);
                    need.load < entry.max_load_m_s2
                        && need.load > MIN_LOAD_M_S2
                        && need.sideways.abs() < 0.65 * entry.grip * need.load
                });
                if fits {
                    break;
                }
                speed -= 0.25;
            }
            speed
        })
        .collect();
    for i in (0..2 * n).rev() {
        let next = limit[(i + 1) % n];
        let reachable = (next * next + 2.0 * 10.0 * course::STEP_M).sqrt();
        limit[i % n] = limit[i % n].min(reachable);
    }
    limit
}

/// How far ahead drivers think, and how finely.
const HORIZON_S: f64 = 2.2;
const THINK_STEP_S: f64 = 0.05;

/// Drives each lane at full speed, eased and slow in the driver's head, with
/// the blocks and rivals moving, and picks the best lane and speed.
fn choose_lane(
    course: &Course,
    furniture: &Furniture,
    cars: &[Car],
    me: usize,
    time_s: f64,
) -> (f64, f64) {
    let car = &cars[me];
    let blocks: Vec<(f64, &Slider)> = furniture
        .sliders
        .iter()
        .map(|slider| (course.ahead(car.s_m, slider.at_m), slider))
        .filter(|(distance, _)| (-6.0..HORIZON_S * 90.0).contains(distance))
        .collect();
    let rivals: Vec<(f64, &Car)> = cars
        .iter()
        .enumerate()
        .filter(|(other, _)| *other != me)
        .map(|(_, other)| (course.ahead(car.s_m, other.s_m), other))
        .filter(|(gap, _)| gap.abs() < 80.0)
        .collect();
    let mut best = (f64::INFINITY, car.lane_m, f64::INFINITY);
    for pace in [1.0, 0.85, 0.7, 0.5, 0.3] {
        for step in -6_i32..=6 {
            let lane = MAX_OFFSET_M * f64::from(step) / 6.0;
            let mut cost = 0.3 * (lane - car.lane_m).abs() + 0.05 * lane.abs();
            let allowed = if pace < 1.0 {
                pace * car.s_rate.max(12.0)
            } else {
                f64::INFINITY
            };
            let (mut gone, mut speed) = (0.0, car.s_rate);
            let (mut offset, mut rate) = (car.offset_m, car.offset_rate);
            let mut t = 0.0;
            while t < HORIZON_S {
                t += THINK_STEP_S;
                let sample = ((car.s_m + gone) / course::STEP_M) as usize;
                let limit = car.limit_m_s[sample % car.limit_m_s.len()].min(allowed);
                let pull = (car.entry.power_w_per_kg / speed.max(8.0)).min(14.0) * 0.8;
                speed = limit.clamp(speed - 13.0 * THINK_STEP_S, speed + pull * THINK_STEP_S);
                gone += speed * THINK_STEP_S;
                let correction = 6.0 * (lane_rate(lane, offset) - rate);
                rate += correction.clamp(-12.0, 12.0) * THINK_STEP_S;
                offset += rate * THINK_STEP_S;
                // Trouble further off weighs less: there is time to replan.
                let weight = 1.0 - 0.6 * t / HORIZON_S;
                for (distance, slider) in &blocks {
                    let along = (distance - gone).abs() - CAR_HALF_LENGTH_M - SLIDER_HALF.x;
                    if along < 0.05 * speed + 0.5 {
                        let there = slider.offset_m(time_s + t);
                        let room = (offset - there).abs() - SLIDER_HALF.z - CAR_HALF_WIDTH_M;
                        cost += weight * 200.0 * (1.0 - room / 1.2).max(0.0);
                    }
                }
                for (gap, rival) in &rivals {
                    let along = (gap + rival.s_rate * t - gone).abs() - 2.0 * CAR_HALF_LENGTH_M;
                    if along < 2.5 {
                        let drift = lane_rate(rival.lane_m, rival.offset_m) * t;
                        let to_lane = rival.lane_m - rival.offset_m;
                        let there =
                            rival.offset_m + drift.clamp(to_lane.min(0.0), to_lane.max(0.0));
                        let room = (offset - there).abs() - 2.0 * CAR_HALF_WIDTH_M;
                        let near = (1.0 - along.max(0.0) / 2.5).max(0.2);
                        cost += weight * 25.0 * near * (1.0 - room / 1.2).max(0.0);
                    }
                }
            }
            // Ground given up by slowing down.
            cost += 0.6 * (car.s_rate * HORIZON_S - gone).max(0.0);
            if cost < best.0 {
                best = (cost, lane, allowed);
            }
        }
    }
    (best.1, best.2)
}

/// How fast a driver moves toward a lane.
fn lane_rate(lane_m: f64, offset_m: f64) -> f64 {
    (2.2 * (lane_m - offset_m)).clamp(-7.0, 7.0)
}

#[derive(Default)]
struct Report {
    finish: Vec<(&'static str, f64)>,
    passes: Vec<(f64, usize, usize)>,
    min_load_m_s2: f64,
    max_load_m_s2: f64,
    top_speed_m_s: f64,
    /// Smallest gaps between bodies: car to block, car to car.
    block_gap_m: f64,
    car_gap_m: f64,
    max_offset_m: f64,
    inverted_s: f64,
    blocks_met: usize,
}

fn race(course: &Course, furniture: &Furniture, record: bool) -> (Report, Vec<Moment>) {
    let mut cars: Vec<Car> = ENTRIES
        .iter()
        .enumerate()
        .map(|(i, entry)| Car {
            entry: *entry,
            limit_m_s: speed_limits(course, entry),
            s_m: 58.0 - 9.0 * i as f64,
            lap: 0,
            offset_m: if i % 2 == 0 { -2.4 } else { 2.4 },
            s_rate: 0.0,
            offset_rate: 0.0,
            lane_m: if i % 2 == 0 { -2.4 } else { 2.4 },
            allowed_m_s: f64::INFINITY,
            finish_s: None,
        })
        .collect();
    let mut report = Report {
        min_load_m_s2: f64::INFINITY,
        block_gap_m: f64::INFINITY,
        car_gap_m: f64::INFINITY,
        ..Report::default()
    };
    let mut moments = Vec::new();
    let every = (HZ / RECORD_HZ) as usize;
    let mut step = 0_usize;
    while cars.iter().any(|car| car.finish_s.is_none()) {
        let time_s = step as f64 / HZ;
        assert!(time_s < 200.0, "the race did not finish");
        let before: Vec<f64> = cars.iter().map(|car| car.total_m(course)).collect();
        if step.is_multiple_of(12) {
            let choices: Vec<(f64, f64)> = (0..cars.len())
                .map(|me| choose_lane(course, furniture, &cars, me, time_s))
                .collect();
            for (car, (lane, allowed)) in cars.iter_mut().zip(&choices) {
                car.lane_m = *lane;
                car.allowed_m_s = *allowed;
            }
        }
        let mut braking = vec![false; cars.len()];
        for (car, braking) in cars.iter_mut().zip(&mut braking) {
            *braking = car.step(course, furniture, time_s, &mut report);
        }
        measure(course, furniture, &cars, time_s, &before, &mut report);
        if record && step.is_multiple_of(every) {
            moments.push(Moment {
                time_s,
                cars: cars
                    .iter()
                    .zip(&braking)
                    .map(|(car, braking)| CarPose {
                        s_m: car.s_m,
                        offset_m: car.offset_m,
                        speed_m_s: car.s_rate,
                        slip_rad: car.offset_rate.atan2(car.s_rate.max(3.0)),
                        braking: *braking,
                    })
                    .collect(),
            });
        }
        step += 1;
    }
    report.finish = cars
        .iter()
        .map(|car| (car.entry.name, car.finish_s.expect("finished")))
        .collect();
    report.finish.sort_by(|a, b| a.1.total_cmp(&b.1));
    (report, moments)
}

/// Gaps between bodies, passes, and blocks met during one step.
fn measure(
    course: &Course,
    furniture: &Furniture,
    cars: &[Car],
    time_s: f64,
    before: &[f64],
    report: &mut Report,
) {
    for (index, car) in cars.iter().enumerate() {
        for slider in &furniture.sliders {
            let along = course.ahead(car.s_m, slider.at_m);
            let past = -along;
            if (0.0..car.s_rate / HZ).contains(&past) {
                report.blocks_met += 1;
            }
            let gap_along = along.abs() - CAR_HALF_LENGTH_M - SLIDER_HALF.x;
            let gap_across =
                (car.offset_m - slider.offset_m(time_s)).abs() - CAR_HALF_WIDTH_M - SLIDER_HALF.z;
            let gap = gap_along.max(gap_across);
            report.block_gap_m = report.block_gap_m.min(gap);
        }
        for (other_index, other) in cars.iter().enumerate().skip(index + 1) {
            let gap_along = course.ahead(car.s_m, other.s_m).abs() - 2.0 * CAR_HALF_LENGTH_M;
            let gap_across = (car.offset_m - other.offset_m).abs() - 2.0 * CAR_HALF_WIDTH_M;
            report.car_gap_m = report.car_gap_m.min(gap_along.max(gap_across));
            if car.finish_s.is_some() || other.finish_s.is_some() {
                continue;
            }
            let was = before[index] - before[other_index];
            let now = car.total_m(course) - other.total_m(course);
            if was < 0.0 && now >= 0.0 {
                report.passes.push((time_s, index, other_index));
            } else if was > 0.0 && now <= 0.0 {
                report.passes.push((time_s, other_index, index));
            }
        }
    }
}

fn print_report(course: &Course, report: &Report) {
    println!("lap {:.0} m, {LAPS} laps", course.length_m());
    for (name, time_s) in &report.finish {
        println!("{name:>7}: {time_s:.2} s");
    }
    println!(
        "{} passes, top speed {:.0} km/h, {:.1} car-seconds upside down",
        report.passes.len(),
        report.top_speed_m_s * 3.6,
        report.inverted_s
    );
    println!(
        "tyre load {:.1} to {:.1} g, farthest off the middle {:.2} m",
        report.min_load_m_s2 / 9.81,
        report.max_load_m_s2 / 9.81,
        report.max_offset_m
    );
    println!(
        "{} blocks passed, closest {:.2} m; closest two cars {:.2} m",
        report.blocks_met, report.block_gap_m, report.car_gap_m
    );
}

fn check(report: &Report) {
    assert!(
        report.min_load_m_s2 > 1.0,
        "a car all but left the road: {:.2} m/s^2",
        report.min_load_m_s2
    );
    assert!(report.inverted_s > 6.0, "nobody drove upside down");
    assert!(report.max_offset_m < 0.5 * WIDTH_M - CAR_HALF_WIDTH_M);
    assert!(report.block_gap_m > 0.2, "a car hit a sliding block");
    assert!(report.car_gap_m > 0.2, "two cars touched");
    assert!(report.passes.len() >= 4, "too few passes");
    assert!(report.max_load_m_s2 < 1.15 * ENTRIES[5].max_load_m_s2);
}

/// Prints the road's shape and how close it comes to itself.
fn survey(course: &Course) {
    let n = course.samples.len();
    let mut closest = (f64::INFINITY, 0, 0);
    for i in (0..n).step_by(4) {
        for j in (i + 60..n).step_by(4) {
            if (j - i).min(n - (j - i)) < 60 {
                continue;
            }
            let gap = (course.samples[i].position - course.samples[j].position).length();
            if gap < closest.0 {
                closest = (gap, i, j);
            }
        }
    }
    println!("{n} samples; closest pass of the road to itself {closest:?}");
    let heights = course.samples.iter().map(|sample| sample.position.y);
    println!(
        "height {:.1} to {:.1} m",
        heights.clone().fold(f64::INFINITY, f64::min),
        heights.fold(f64::NEG_INFINITY, f64::max)
    );
    for section in &course.sections {
        let part = &course.samples[(section.from_m * 2.0) as usize..(section.to_m * 2.0) as usize];
        let pitch = part.iter().map(|s| s.pitch).fold(0.0, f64::max);
        let twist = part.iter().map(|s| s.twist.abs()).fold(0.0, f64::max);
        println!("{section:?}: pitch {pitch:.4} twist {twist:.4} rad/m");
    }
    let limit = speed_limits(course, &ENTRIES[5]);
    for i in (0..n).step_by(30) {
        let s = &course.samples[i];
        println!(
            "{:5.0} m  ({:6.1} {:6.1} {:6.1})  up {:5.2}  limit {:.0} m/s",
            i as f64 * course::STEP_M,
            s.position.x,
            s.position.y,
            s.position.z,
            s.normal.y,
            limit[i]
        );
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let arguments: Vec<String> = std::env::args().collect();
    let has = |flag: &str| arguments.iter().any(|argument| argument == flag);
    let course = Course::build();
    if has("--survey") {
        survey(&course);
        return Ok(());
    }
    let furniture = Furniture::place(&course);
    let film = has("--film");
    let draw = film || has("--gif");
    let (report, moments) = race(&course, &furniture, draw);
    print_report(&course, &report);
    check(&report);
    if draw {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        render::render_race(
            &course,
            &furniture,
            &moments,
            &root.join("target/loop-race"),
            (!film).then(|| root.join("docs/media/loop-race.gif")),
        )?;
    }
    Ok(())
}
