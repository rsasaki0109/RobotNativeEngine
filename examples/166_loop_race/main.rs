//! Six cars race on a road that loops, corkscrews and banks above a city,
//! dodging blocks that slide across it.
//!
//! Nothing holds the cars to the road but their speed and their wings. Each
//! car is a rigid body on four sprung wheels with slipping tyres (`car.rs`),
//! moved by its engine, its brakes and its steering alone.
//!
//! Drivers know the road and its speed limits, predict where each block will
//! be when they reach it, and pick a clear lane around blocks and rivals.
//!
//! - `--smoke`: the headless race with its checks.
//! - `--survey`: prints the road's shape and clearances.
//! - `--gif`: renders `docs/media/loop-race.gif`.
//! - `--film`: renders the long cut as 1280 x 720 frames, 24 a second, in
//!   `target/loop-race`.

mod car;
mod course;
mod render;

use car::{Chassis, Intent, Wheel, DOWNFORCE_PER_M, DRAG_PER_M, PHYSICS_HZ};
use course::{Course, WIDTH_M};
use rne_math::{Quat, Vec3};

const GRAVITY: Vec3 = Vec3::new(0.0, -9.81, 0.0);
const RECORD_HZ: f64 = 24.0;
/// How often a driver looks at the lanes.
const THINK_HZ: f64 = 20.0;
const LAPS: usize = 2;
const CAR_HALF_WIDTH_M: f64 = 1.0;
const CAR_HALF_LENGTH_M: f64 = 2.4;
/// Farthest a car's middle goes from the road's middle.
const MAX_OFFSET_M: f64 = 0.5 * WIDTH_M - CAR_HALF_WIDTH_M - 0.7;
/// Over crests, speed is held down to keep this much load.
const MIN_LOAD_M_S2: f64 = 7.0;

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

/// Blocks on the straighter road between the stunts.
pub(crate) struct Furniture {
    pub(crate) sliders: Vec<Slider>,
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
        Self { sliders }
    }
}

struct Car {
    entry: Entry,
    chassis: Chassis,
    /// Highest speed at each road sample, with room to brake for the next.
    limit_m_s: Vec<f64>,
    /// Grip left there for changing lanes.
    spare_m_s2: Vec<f64>,
    /// Lowest speed there that still carries it over what follows.
    floor_m_s: Vec<f64>,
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

    /// Drives one physics step; returns whether it braked.
    fn step(&mut self, course: &Course, time_s: f64, report: &mut Report) -> bool {
        // A little ahead of the car.
        let ahead = ((self.s_m + 0.12 * self.s_rate) / course::STEP_M) as usize;
        let ahead = ahead % self.limit_m_s.len();
        let allowed = self.allowed_m_s.max(self.floor_m_s[ahead]);
        let spare = spare_grip(course, &self.entry, self.s_m, self.offset_m, self.s_rate)
            .min(self.spare_m_s2[ahead]);
        let intent = Intent {
            sideways_m_s: lane_rate(self.lane_m, self.offset_m, spare, self.s_rate),
            speed_m_s: self.limit_m_s[ahead].min(allowed),
        };
        let place = self.chassis.place(course, self.s_m);
        let braking = self.chassis.step(course, &self.entry, &place, intent);

        let place = self.chassis.place(course, self.s_m);
        self.s_m = place.located.s_m;
        self.offset_m = place.located.offset_m;
        self.s_rate = place.s_rate;
        self.offset_rate = place.offset_rate;
        report.note(&self.chassis, &place, time_s);
        if self.s_m >= course.length_m() {
            self.s_m -= course.length_m();
            self.lap += 1;
            if self.lap == LAPS {
                self.finish_s = Some(time_s);
            }
        }
        braking
    }
}

/// A car as drawn.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CarPose {
    pub(crate) s_m: f64,
    pub(crate) offset_m: f64,
    pub(crate) speed_m_s: f64,
    /// Center of mass and attitude.
    pub(crate) position: Vec3,
    pub(crate) rotation: Quat,
    pub(crate) wheels: [Wheel; 4],
    pub(crate) steer_rad: f64,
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

/// The slowest a car may go at each road sample and still have, at most of its
/// power, the speed that keeps it on the road further on.
fn speed_floors(course: &Course, entry: &Entry) -> Vec<f64> {
    let n = course.samples.len();
    let mut floor: Vec<f64> = (0..n)
        .map(|i| {
            let s = i as f64 * course::STEP_M;
            let mut speed = 0.0;
            while speed < entry.top_speed_m_s {
                let fits = [-1.0, 0.0, 1.0].iter().all(|side| {
                    let need = demand(course, s, side * MAX_OFFSET_M, speed, 0.0);
                    need.load > MIN_LOAD_M_S2 && need.sideways.abs() < 0.5 * entry.grip * need.load
                });
                if fits {
                    break;
                }
                speed += 0.25;
            }
            speed
        })
        .collect();
    for i in (0..2 * n).rev() {
        let next = floor[(i + 1) % n];
        let push = 0.8 * (entry.power_w_per_kg / next.max(20.0)).min(14.0)
            + GRAVITY.dot(course.samples[i % n].forward)
            - DRAG_PER_M * next * next;
        let needed = (next * next - 2.0 * push * course::STEP_M).max(0.0).sqrt();
        floor[i % n] = floor[i % n].max(needed);
    }
    floor
}

/// What the tyres have left for changing lanes.
fn spare_grip(course: &Course, entry: &Entry, s_m: f64, offset_m: f64, speed_m_s: f64) -> f64 {
    let need = demand(course, s_m, offset_m, speed_m_s, 0.0);
    (0.8 * entry.grip * need.load - need.sideways.abs()).clamp(1.0, car::SIDEWAYS_LIMIT_M_S2)
}

/// The least of it over the road just ahead of each sample, at the speed limit
/// and in traffic: a lane change begun there ends there.
fn spare_grips(course: &Course, entry: &Entry, limit_m_s: &[f64]) -> Vec<f64> {
    const AHEAD_M: f64 = 45.0;
    let here: Vec<f64> = limit_m_s
        .iter()
        .enumerate()
        .map(|(i, limit)| {
            let s = i as f64 * course::STEP_M;
            [-1.0, 0.0, 1.0]
                .into_iter()
                .flat_map(|side| [0.7, 1.0].map(|share| (side * MAX_OFFSET_M, share * limit)))
                .map(|(offset, speed)| spare_grip(course, entry, s, offset, speed))
                .fold(f64::INFINITY, f64::min)
        })
        .collect();
    let window = (AHEAD_M / course::STEP_M) as usize;
    (0..here.len())
        .map(|i| {
            let ahead = here.iter().cycle().skip(i).take(window);
            ahead.copied().fold(f64::INFINITY, f64::min)
        })
        .collect()
}

/// How far ahead drivers think, and how finely.
const HORIZON_S: f64 = 2.8;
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
            let mut cost = 0.8 * (lane - car.lane_m).abs() + 0.05 * lane.abs();
            let allowed = if pace < 1.0 {
                pace * car.s_rate.max(20.0)
            } else {
                f64::INFINITY
            };
            let (mut gone, mut speed) = (0.0, car.s_rate);
            let (mut offset, mut rate) = (car.offset_m, car.offset_rate);
            let mut t = 0.0;
            while t < HORIZON_S {
                t += THINK_STEP_S;
                let sample = ((car.s_m + gone) / course::STEP_M) as usize;
                let sample = sample % car.limit_m_s.len();
                let limit = car.limit_m_s[sample].min(allowed.max(car.floor_m_s[sample]));
                let pull = (car.entry.power_w_per_kg / speed.max(8.0)).min(14.0) * 0.8;
                speed = limit.clamp(speed - 13.0 * THINK_STEP_S, speed + pull * THINK_STEP_S);
                gone += speed * THINK_STEP_S;
                let spare = 0.9 * car.spare_m_s2[sample];
                let correction = 6.0 * (lane_rate(lane, offset, spare, speed) - rate);
                rate += correction.clamp(-spare, spare) * THINK_STEP_S;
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
                        let drift = lane_rate(rival.lane_m, rival.offset_m, 12.0, rival.s_rate) * t;
                        let to_lane = rival.lane_m - rival.offset_m;
                        let there =
                            rival.offset_m + drift.clamp(to_lane.min(0.0), to_lane.max(0.0));
                        let room = (offset - there).abs() - 2.0 * CAR_HALF_WIDTH_M;
                        let near = (1.0 - along.max(0.0) / 2.5).max(0.2);
                        cost += weight * 80.0 * near * (1.0 - room / 1.2).max(0.0);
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

/// How fast a driver moves toward a lane with this much grip to spare.
fn lane_rate(lane_m: f64, offset_m: f64, spare_m_s2: f64, speed_m_s: f64) -> f64 {
    let gap = lane_m - offset_m;
    // No faster than half the spare grip can stop, nor far off the road's way.
    let most = (spare_m_s2 * gap.abs())
        .sqrt()
        .min(0.16 * speed_m_s)
        .min(7.0);
    (2.2 * gap).clamp(-most, most)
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
    /// Car-seconds with a wheel off the road, and with all four.
    wheel_up_s: f64,
    airborne_s: f64,
    /// Farthest a car pointed off its way, and how long a loaded tyre slid
    /// past the slip at which it grips most.
    max_drift_rad: f64,
    sliding_s: f64,
    max_pressed_m: f64,
    blocks_met: usize,
}

impl Report {
    fn note(&mut self, chassis: &Chassis, place: &car::Place, time_s: f64) {
        let dt = 1.0 / PHYSICS_HZ;
        let load = chassis.load_m_s2();
        // Off the grid, before the tyres have settled, says nothing.
        if time_s > 1.0 {
            self.min_load_m_s2 = self.min_load_m_s2.min(load);
            self.max_drift_rad = self.max_drift_rad.max(chassis.drift_rad().abs());
            let slides = |wheel: &Wheel| wheel.slip > 1.0 && wheel.load_n > 1000.0;
            if chassis.wheels.iter().any(slides) {
                self.sliding_s += dt;
            }
        }
        self.max_load_m_s2 = self.max_load_m_s2.max(load);
        self.top_speed_m_s = self.top_speed_m_s.max(chassis.velocity.length());
        self.max_offset_m = self.max_offset_m.max(place.located.offset_m.abs());
        let up = chassis.wheels.iter().filter(|wheel| wheel.load_n == 0.0);
        let up = up.count();
        self.wheel_up_s += if up > 0 { dt } else { 0.0 };
        self.airborne_s += if up == 4 { dt } else { 0.0 };
        let pressed = chassis.wheels.iter().map(|wheel| wheel.pressed_m);
        self.max_pressed_m = pressed.fold(self.max_pressed_m, f64::max);
        if place.located.sample.normal.y < -0.5 {
            self.inverted_s += dt;
        }
    }
}

fn race(course: &Course, furniture: &Furniture, record: bool) -> (Report, Vec<Moment>) {
    let mut cars: Vec<Car> = ENTRIES
        .iter()
        .enumerate()
        .map(|(i, entry)| {
            let (s_m, lane_m) = (58.0 - 9.0 * i as f64, if i % 2 == 0 { -2.4 } else { 2.4 });
            let limit_m_s = speed_limits(course, entry);
            Car {
                entry: *entry,
                chassis: Chassis::parked(course, s_m, lane_m),
                spare_m_s2: spare_grips(course, entry, &limit_m_s),
                limit_m_s,
                floor_m_s: speed_floors(course, entry),
                s_m,
                lap: 0,
                offset_m: lane_m,
                s_rate: 0.0,
                offset_rate: 0.0,
                lane_m,
                allowed_m_s: f64::INFINITY,
                finish_s: None,
            }
        })
        .collect();
    let mut report = Report {
        min_load_m_s2: f64::INFINITY,
        block_gap_m: f64::INFINITY,
        car_gap_m: f64::INFINITY,
        ..Report::default()
    };
    let mut moments = Vec::new();
    let every = (PHYSICS_HZ / RECORD_HZ) as usize;
    let think = (PHYSICS_HZ / THINK_HZ) as usize;
    let mut step = 0_usize;
    while cars.iter().any(|car| car.finish_s.is_none()) {
        let time_s = step as f64 / PHYSICS_HZ;
        assert!(time_s < 200.0, "the race did not finish");
        for car in &cars {
            assert!(
                car.offset_m.abs() < 0.5 * WIDTH_M,
                "{} went off the road at {:.0} m",
                car.entry.name,
                car.s_m
            );
        }
        let before: Vec<f64> = cars.iter().map(|car| car.total_m(course)).collect();
        if step.is_multiple_of(think) {
            // From the front backward, each seeing what those ahead chose.
            let mut order: Vec<usize> = (0..cars.len()).collect();
            order.sort_by(|a, b| before[*b].total_cmp(&before[*a]));
            for me in order {
                let (lane, allowed) = choose_lane(course, furniture, &cars, me, time_s);
                cars[me].lane_m = lane;
                cars[me].allowed_m_s = allowed;
            }
        }
        let mut braking = vec![false; cars.len()];
        for (car, braking) in cars.iter_mut().zip(&mut braking) {
            *braking = car.step(course, time_s, &mut report);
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
                        position: car.chassis.position,
                        rotation: car.chassis.rotation,
                        wheels: car.chassis.wheels,
                        steer_rad: car.chassis.steer_rad,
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
            if (0.0..car.s_rate / PHYSICS_HZ).contains(&past) {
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
        "a wheel off the road for {:.2} s, a car for {:.2} s; springs pressed up to {:.0} mm, a tyre sliding for {:.2} s, cars up to {:.1} deg off their way",
        report.wheel_up_s,
        report.airborne_s,
        1000.0 * report.max_pressed_m,
        report.sliding_s,
        report.max_drift_rad.to_degrees()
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
    assert!(report.airborne_s == 0.0, "a car flew off the road");
    assert!(report.max_drift_rad < 0.2, "a car spun");
    assert!(report.max_pressed_m < 0.1, "a car's floor met the road");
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
    let floor = speed_floors(course, &ENTRIES[5]);
    for i in (0..n).step_by(30) {
        let s = &course.samples[i];
        println!(
            "{:5.0} m  ({:6.1} {:6.1} {:6.1})  up {:5.2}  limit {:.0} floor {:.0} m/s",
            i as f64 * course::STEP_M,
            s.position.x,
            s.position.y,
            s.position.z,
            s.normal.y,
            limit[i],
            floor[i]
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
