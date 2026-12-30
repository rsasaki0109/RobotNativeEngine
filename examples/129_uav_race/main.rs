//! Four racing drones fly three laps of a gate course at night in a city,
//! around balls that swing across it and bars that turn in it, and crash.
//!
//! Each drone is a rigid body with four rotors that push along its up axis
//! and through the air that slows it (see `quad`). Its pilot flies it as a [`MultirotorFlight`]: a position loop
//! that asks for a bounded velocity, and a velocity loop that asks for a
//! bounded acceleration. It turns with the bends ahead and flies the speed
//! its own profile allows at that point of the lap. The four fly the same course in four
//! lanes, one per corner of the gate opening. A pilot leaves its lane to go
//! around a hazard or a rival, which it sees a little late (see `hazards`),
//! and comes back for the gate.
//!
//! Drones, balls, bars, gates and the ground knock each other (see `crash`).
//! A drone that is still whole rights itself and flies on; one that breaks a
//! prop falls and is out, as is one that misses a gate.
//!
//! ```text
//! cargo run --release -p uav_race --example 129_uav_race -- --smoke
//! cargo run --release -p uav_race --example 129_uav_race             # docs/media GIF
//! cargo run --release -p uav_race --example 129_uav_race -- --film   # 1280x720 frames
//! ```

mod course;
mod crash;
mod hazards;
mod quad;
mod render;

use course::{Course, GATES, GATE_OPENING_M};
use crash::{collide, touch, Fixed, Shape, Touch, CONCRETE, PADDING};
use hazards::{Hazard, Outlook, SEES_AFTER_S};
use quad::Quad;
use rne_math::Vec3;
use rne_robot::MultirotorFlight;
use std::collections::VecDeque;
use std::path::PathBuf;

/// How often the pilots' sticks are read, and steps of physics in between.
const SIM_HZ: f64 = 200.0;
const SUBSTEPS: usize = 10;
/// Rate at which the race is recorded for the GIF, and for a film.
const GIF_HZ: f64 = 12.0;
const FILM_HZ: f64 = 25.0;
const LAPS: usize = 3;
/// Share of what a drone can do that its speed profile plans turns with.
const LATERAL: f64 = 0.75;
/// Share that it plans speeding up and slowing down with.
const PUSH: f64 = 0.95;
/// Radius of a drone, props included.
pub(crate) const DRONE_RADIUS_M: f64 = 0.273;
/// No part of a drone is farther from its middle than this.
const REACH_M: f64 = 0.35;
/// An impulse on a rotor that breaks its prop.
const BREAKS_N_S: f64 = 0.8;
/// An impulse on the frame that breaks that.
const WRECKS_N_S: f64 = 6.0;
/// Share of an overlap taken out in each step of physics.
const PUSH_OUT: f64 = 0.1;
/// A pilot that has not come through a gate for so long is out.
const LOST_AFTER_S: f64 = 8.0;
/// Each drone's lane: its offset (left, up) from the course line.
const LANES: [(f64, f64); 4] = [(0.4, 0.4), (-0.4, 0.4), (0.4, -0.4), (-0.4, -0.4)];

/// One drone: its performance and its colours.
#[derive(Clone, Copy)]
pub(crate) struct Pilot {
    pub(crate) name: &'static str,
    accel_m_s2: f64,
    tilt_rad: f64,
    pub(crate) frame: [f32; 4],
    pub(crate) led: [f32; 3],
}

/// Slowest first: the start order.
pub(crate) const PILOTS: [Pilot; 4] = [
    Pilot {
        name: "cyan",
        accel_m_s2: 15.0,
        tilt_rad: 0.98,
        frame: [0.10, 0.70, 0.85, 1.0],
        led: [0.1, 0.9, 1.0],
    },
    Pilot {
        name: "magenta",
        accel_m_s2: 17.0,
        tilt_rad: 1.03,
        frame: [0.85, 0.15, 0.65, 1.0],
        led: [1.0, 0.15, 0.8],
    },
    Pilot {
        name: "lime",
        accel_m_s2: 19.0,
        tilt_rad: 1.08,
        frame: [0.45, 0.85, 0.15, 1.0],
        led: [0.5, 1.0, 0.1],
    },
    Pilot {
        name: "orange",
        accel_m_s2: 21.0,
        tilt_rad: 1.13,
        frame: [0.95, 0.45, 0.08, 1.0],
        led: [1.0, 0.5, 0.05],
    },
];

struct Drone {
    pilot: Pilot,
    quad: Quad,
    flight: MultirotorFlight,
    lane: (f64, f64),
    /// The offset being flown: the lane, or a way around something.
    flown: (f64, f64),
    /// Share of the profile's speed being flown.
    pace: f64,
    profile: Vec<f64>,
    index: usize,
    progress_m: f64,
    previous_position: Vec3,
    /// Gates crossed so far, in course order, and when the last one was.
    gates_passed: usize,
    gate_s: f64,
    min_clearance_m: f64,
    lap_times_s: Vec<f64>,
    finished: bool,
    /// Whether its frame is broken.
    wrecked: bool,
    /// When and how it went out of the race.
    out: Option<(f64, &'static str)>,
    /// When this drone may leave its pad.
    start_s: f64,
}

impl Drone {
    fn racing(&self) -> bool {
        self.quad.armed && !self.finished
    }

    fn retire(&mut self, time_s: f64, why: &'static str) {
        self.quad.armed = false;
        self.out = Some((time_s, why));
    }
}

/// One recorded moment, for rendering.
pub(crate) struct Moment {
    pub(crate) time_s: f64,
    pub(crate) drones: Vec<Quad>,
    pub(crate) hazards: Vec<Hazard>,
}

/// What a drone ran into.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Other {
    Drone(usize),
    Hazard(usize),
    Fixture,
    Ground,
}

/// A drone running into something.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Contact {
    pub(crate) time_s: f64,
    pub(crate) drone: usize,
    pub(crate) other: Other,
    pub(crate) closing_m_s: f64,
    /// When they last touched.
    until_s: f64,
}

/// What the pilots saw at one time.
struct Sight {
    drones: Vec<(Vec3, Vec3)>,
    hazards: Vec<Hazard>,
}

struct Race<'a> {
    course: &'a Course,
    fixtures: Vec<Shape>,
    hazards: Vec<Hazard>,
    drones: Vec<Drone>,
    time_s: f64,
    sights: VecDeque<Sight>,
    contacts: Vec<Contact>,
    /// Passes on the course: time, passing drone, passed drone.
    passes: Vec<(f64, usize, usize)>,
    /// Which of each pair is ahead on the course, once both have left.
    ahead: Vec<Vec<Option<bool>>>,
    /// How many times a drone flew past a hazard.
    hazards_passed: usize,
    top_speed_m_s: f64,
    deepest_m: f64,
    moments: Vec<Moment>,
}

fn main() {
    let flag = |name: &str| std::env::args().any(|argument| argument == name);
    let (smoke, film) = (flag("--smoke"), flag("--film"));
    let record_hz = if film { FILM_HZ } else { GIF_HZ };
    let course = Course::build();
    let race = Race::run(&course, (!smoke).then_some(record_hz));
    race.print();
    race.check();
    if smoke {
        println!("smoke ok");
        return;
    }
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let gif = (!film).then(|| root.join("docs/media/uav-race.gif"));
    render::render_race(
        &course,
        &race.moments,
        &race.passes,
        &race.contacts,
        &root.join("target/rne-uav-race-frames"),
        gif.as_deref(),
        record_hz,
    )
    .expect("render the race");
}

fn flight(pilot: &Pilot) -> MultirotorFlight {
    MultirotorFlight {
        // What stops it is the air.
        max_horizontal_speed_m_s: 60.0,
        max_climb_speed_m_s: 12.0,
        max_acceleration_m_s2: pilot.accel_m_s2,
        max_yaw_rate_rad_s: 6.0,
        max_tilt_rad: pilot.tilt_rad,
        position_gain_s_inv: 6.0,
        velocity_gain_s_inv: 12.0,
        // What turning the body and spinning up its rotors take together.
        attitude_response_s: 0.12,
        ..MultirotorFlight::default()
    }
}

/// Yaw that points the body's +x along `direction`.
fn heading_yaw(direction: Vec3) -> f64 {
    (-direction.z).atan2(direction.x)
}

fn line_up(course: &Course) -> Vec<Drone> {
    let n = course.len();
    // Start pads 14 m before the first gate, one per lane, on the ground:
    // from 7 m the drones were still climbing into their lanes at the gate.
    let start = (course.gate_index[0] + n - 140) % n;
    let mut drones: Vec<Drone> = PILOTS
        .iter()
        .zip(LANES)
        .map(|(pilot, lane)| {
            // A staggered grid under the lanes: two lanes share each side and
            // differ only in height, so the upper lane's pad sits 1.5 m behind
            // the lower lane's. Pads at the lanes' own offsets put two drones
            // on one pad; pads in a row across had drones crossing each
            // other's climb.
            let behind = if lane.1 > 0.0 { 15 } else { 0 };
            let beside = course.at(start + n - behind, (lane.0, 0.0));
            let pad = Vec3::new(beside.x, quad::FEET_M, beside.z);
            let flight = flight(pilot);
            let air = |speed: f64| -quad::cruise_air_m_s2(speed).x;
            let lateral = |to: Vec3| LATERAL * flight.most_acceleration_m_s2(to);
            Drone {
                pilot: *pilot,
                quad: Quad::at(pad, heading_yaw(course.tangent[start])),
                flight,
                lane,
                flown: lane,
                pace: 1.0,
                profile: course.speed_profile(lateral, PUSH * pilot.accel_m_s2, air),
                index: start,
                progress_m: -(course.gate_index[0] as f64 - start as f64).rem_euclid(n as f64)
                    * 0.1,
                previous_position: pad,
                gates_passed: 0,
                gate_s: 0.0,
                min_clearance_m: f64::INFINITY,
                lap_times_s: Vec::new(),
                finished: false,
                wrecked: false,
                out: None,
                start_s: 0.0,
            }
        })
        .collect();
    // A pursuit start: the slowest drone leaves first, and each faster one
    // waits 80 % of the time its profile says it would gain over the race, so
    // the faster drones have to catch and pass on the course.
    let race_time =
        |drone: &Drone| LAPS as f64 * drone.profile.iter().map(|v| 0.1 / v.max(1.0)).sum::<f64>();
    let slowest = drones.iter().map(race_time).fold(0.0, f64::max);
    for drone in &mut drones {
        drone.start_s = 0.8 * (slowest - race_time(drone));
        drone.gate_s = drone.start_s;
    }
    drones
}

impl<'a> Race<'a> {
    fn run(course: &'a Course, record_hz: Option<f64>) -> Self {
        let hazards = hazards::place(course);
        let drones = line_up(course);
        let mut race = Self {
            course,
            fixtures: hazards::fixtures(course, &hazards),
            hazards,
            time_s: 0.0,
            sights: VecDeque::new(),
            contacts: Vec::new(),
            passes: Vec::new(),
            ahead: vec![vec![None; drones.len()]; drones.len()],
            drones,
            hazards_passed: 0,
            top_speed_m_s: 0.0,
            deepest_m: 0.0,
            moments: Vec::new(),
        };
        let record_every = record_hz.map(|hz| (SIM_HZ / hz).round() as usize);
        let mut step = 0_usize;
        // The last to finish or crash has two more seconds.
        let mut over_s = f64::INFINITY;
        while race.time_s < over_s {
            assert!(race.time_s < 300.0, "the race never finished");
            race.step(step);
            if over_s.is_infinite() && race.drones.iter().all(|d| d.finished || d.out.is_some()) {
                over_s = race.time_s + 2.0;
            }
            if record_every.is_some_and(|every| step.is_multiple_of(every)) {
                race.moments.push(Moment {
                    time_s: race.time_s,
                    drones: race.drones.iter().map(|drone| drone.quad).collect(),
                    hazards: race.hazards.clone(),
                });
            }
            step += 1;
        }
        race
    }

    fn step(&mut self, step: usize) {
        self.sights.push_back(Sight {
            drones: self
                .drones
                .iter()
                .map(|drone| (drone.quad.position, drone.quad.velocity))
                .collect(),
            hazards: self.hazards.clone(),
        });
        if self.sights.len() > (SEES_AFTER_S * SIM_HZ).round() as usize + 1 {
            self.sights.pop_front();
        }
        let wanted: Vec<(Vec3, f64)> = (0..self.drones.len())
            .map(|me| {
                self.keep_score(me);
                self.fly(me, step.is_multiple_of(10))
            })
            .collect();
        let before: Vec<Vec3> = self.drones.iter().map(|d| d.quad.position).collect();
        let dt_s = 1.0 / (SIM_HZ * SUBSTEPS as f64);
        for _ in 0..SUBSTEPS {
            for (drone, (push, yaw)) in self.drones.iter_mut().zip(&wanted) {
                drone.quad.advance(*push, *yaw, dt_s);
            }
            for hazard in &mut self.hazards {
                hazard.advance(dt_s);
            }
            self.crashes();
            self.time_s += dt_s;
        }
        self.count_passes(&before);
    }

    /// Follows a drone along the course, through its gates and laps.
    fn keep_score(&mut self, me: usize) {
        let (course, time_s) = (self.course, self.time_s);
        let drone = &mut self.drones[me];
        if drone.out.is_some() {
            return;
        }
        drone.quad.armed = time_s >= drone.start_s;
        let position = drone.quad.position;
        let n = course.len();
        let index = course.project(position, drone.index, 300);
        let advanced = ((index + n - drone.index) % n) as f64;
        let advanced = if advanced > n as f64 / 2.0 {
            advanced - n as f64
        } else {
            advanced
        };
        drone.index = index;
        drone.progress_m += advanced * 0.1;
        check_gates(drone, course, time_s);
        drone.previous_position = position;
        if drone.out.is_none() && drone.quad.armed {
            if drone.wrecked {
                drone.retire(time_s, "broke its frame");
            } else if drone.quad.broken.contains(&true) {
                drone.retire(time_s, "broke a prop");
            } else if time_s - drone.gate_s > LOST_AFTER_S {
                drone.retire(time_s, "lost its way");
            }
        }
    }

    /// The acceleration and heading a pilot asks for. Every so often it
    /// `looks` for the best way to fly.
    fn fly(&mut self, me: usize, looks: bool) -> (Vec3, f64) {
        let course = self.course;
        let drone = &mut self.drones[me];
        let quad = &drone.quad;
        let index = drone.index;
        drone.flight.velocity_m_s = quad.velocity;
        drone.flight.commanded_acceleration_m_s2 = quad.acceleration_m_s2();
        if looks && quad.armed {
            let seen = &self.sights[0];
            let mut rivals = seen.drones.clone();
            rivals.remove(me);
            (drone.flown, drone.pace) = Outlook {
                course,
                hazards: &seen.hazards,
                profile: &drone.profile,
                index,
                position: quad.position,
                flight: drone.flight,
                lane: drone.lane,
                flown: drone.flown,
                rivals: &rivals,
            }
            .choose();
        }
        let speed = drone.pace * drone.profile[index];
        let position = quad.position;
        let mut flight = drone.flight;
        flight.target_position_m =
            hazards::aim(course, &flight, position, index, drone.flown, speed);
        let yaw = heading_yaw(course.tangent[(index + 10) % course.len()]);
        // The body itself lags.
        flight.attitude_response_s = 0.0;
        (flight.next_acceleration_m_s2(position, 0.0), yaw)
    }

    /// Lets everything that touches knock each other.
    fn crashes(&mut self) {
        for me in 0..self.drones.len() {
            self.hit_ground(me);
            let mine = self.drones[me].quad.shapes();
            for other in me + 1..self.drones.len() {
                let apart = self.drones[me].quad.position - self.drones[other].quad.position;
                if apart.length() > 2.0 * REACH_M {
                    continue;
                }
                let theirs = self.drones[other].quad.shapes();
                for (i, a) in mine.iter().enumerate() {
                    for (j, b) in theirs.iter().enumerate() {
                        let Some(at) = touch(a, b) else { continue };
                        let (left, right) = self.drones.split_at_mut(other);
                        let (one, two) = (&mut left[me].quad, &mut right[0].quad);
                        let sweep = one.sweep_m_s(i, at.point) - two.sweep_m_s(j, at.point);
                        let hit = collide(one, two, &at, PADDING, sweep);
                        one.position -= at.normal * (0.5 * PUSH_OUT * at.depth_m);
                        two.position += at.normal * (0.5 * PUSH_OUT * at.depth_m);
                        self.note(me, i, Other::Drone(other), &at, hit);
                        self.note(other, j, Other::Drone(me), &at, hit);
                    }
                }
            }
            let middle = self.drones[me].quad.position;
            for which in 0..self.hazards.len() {
                for part in self.hazards[which].shapes() {
                    if !part.near(middle, REACH_M) {
                        continue;
                    }
                    for (i, shape) in mine.iter().enumerate() {
                        let Some(at) = touch(shape, &part) else {
                            continue;
                        };
                        let quad = &mut self.drones[me].quad;
                        let sweep = quad.sweep_m_s(i, at.point);
                        let hit = collide(quad, &mut self.hazards[which], &at, PADDING, sweep);
                        quad.position -= at.normal * (PUSH_OUT * at.depth_m);
                        self.note(me, i, Other::Hazard(which), &at, hit);
                    }
                }
            }
            for which in 0..self.fixtures.len() {
                if !self.fixtures[which].near(middle, REACH_M) {
                    continue;
                }
                for (i, shape) in mine.iter().enumerate() {
                    let Some(at) = touch(shape, &self.fixtures[which]) else {
                        continue;
                    };
                    let quad = &mut self.drones[me].quad;
                    let sweep = quad.sweep_m_s(i, at.point);
                    let hit = collide(quad, &mut Fixed, &at, PADDING, sweep);
                    quad.position -= at.normal * (PUSH_OUT * at.depth_m);
                    self.note(me, i, Other::Fixture, &at, hit);
                }
            }
        }
    }

    fn hit_ground(&mut self, me: usize) {
        if self.drones[me].quad.position.y > 0.5 {
            return;
        }
        for (rotor, point) in self.drones[me].quad.low_points() {
            if point.y >= 0.0 {
                continue;
            }
            let at = Touch {
                point,
                normal: -Vec3::Y,
                depth_m: -point.y,
            };
            let quad = &mut self.drones[me].quad;
            let shape = rotor.unwrap_or(quad::ROTORS.len());
            let sweep = quad.sweep_m_s(shape, point);
            let hit = collide(quad, &mut Fixed, &at, CONCRETE, sweep);
            quad.position.y += PUSH_OUT * at.depth_m;
            self.note(me, shape, Other::Ground, &at, hit);
        }
    }

    /// Writes down that a drone's part touched something, and breaks a prop.
    fn note(&mut self, me: usize, part: usize, other: Other, at: &Touch, hit: Option<crash::Hit>) {
        self.deepest_m = self.deepest_m.max(at.depth_m);
        let Some(hit) = hit else { return };
        let drone = &mut self.drones[me];
        if let Some(broken) = drone.quad.broken.get_mut(part) {
            *broken |= hit.impulse_n_s > BREAKS_N_S;
        } else {
            drone.wrecked |= hit.impulse_n_s > WRECKS_N_S;
        }
        // Leaving the pad is no crash, nor is what a wreck does on the ground.
        if other == Other::Ground && (drone.gates_passed == 0 || drone.out.is_some()) {
            return;
        }
        let last = self
            .contacts
            .iter_mut()
            .rev()
            .find(|c| c.drone == me && c.other == other && self.time_s - c.until_s < 0.5);
        if let Some(last) = last {
            last.until_s = self.time_s;
            last.closing_m_s = last.closing_m_s.max(hit.closing_m_s);
        } else {
            self.contacts.push(Contact {
                time_s: self.time_s,
                drone: me,
                other,
                closing_m_s: hit.closing_m_s,
                until_s: self.time_s,
            });
        }
    }

    /// Notes who passed whom, and who flew past a hazard.
    fn count_passes(&mut self, before: &[Vec3]) {
        for (a, one) in self.drones.iter().enumerate() {
            if !one.racing() {
                continue;
            }
            self.top_speed_m_s = self.top_speed_m_s.max(one.quad.velocity.length());
            for hazard in &self.hazards {
                let way = self.course.tangent[one.index];
                let along = |position: Vec3| (position - hazard.middle()).dot(way);
                let near = (one.quad.position - hazard.middle()).length() < 5.0;
                if near && along(before[a]) < 0.0 && along(one.quad.position) >= 0.0 {
                    self.hazards_passed += 1;
                }
            }
            for (b, two) in self.drones.iter().enumerate() {
                if a == b || !two.racing() {
                    continue;
                }
                // A metre either way settles who is ahead; level is no change.
                let lead = one.progress_m - two.progress_m;
                let now = if lead > 1.0 {
                    Some(true)
                } else if lead < -1.0 {
                    Some(false)
                } else {
                    self.ahead[a][b]
                };
                if self.ahead[a][b] == Some(false) && now == Some(true) {
                    self.passes.push((self.time_s, a, b));
                }
                self.ahead[a][b] = now;
            }
        }
    }

    /// Those who finished, first across the line first: start offset included.
    fn finishers(&self) -> Vec<&Drone> {
        let total = |drone: &Drone| drone.start_s + drone.lap_times_s.iter().sum::<f64>();
        let mut order: Vec<&Drone> = self.drones.iter().filter(|d| d.finished).collect();
        order.sort_by(|a, b| total(a).total_cmp(&total(b)));
        order
    }

    fn print(&self) {
        println!(
            "lap length {:.0} m, {} gates",
            self.course.length_m(),
            GATES.len()
        );
        for drone in &self.drones {
            let laps: Vec<String> = drone
                .lap_times_s
                .iter()
                .map(|t| format!("{t:.2} s"))
                .collect();
            let end = drone.out.map_or(String::new(), |(time_s, why)| {
                format!("  out at {time_s:.2} s: {why}")
            });
            println!(
                "{:>8}: {}{end}; tightest gate {:.2} m",
                drone.pilot.name,
                laps.join("  "),
                drone.min_clearance_m
            );
        }
        let order: Vec<&str> = self.finishers().iter().map(|d| d.pilot.name).collect();
        println!("finish: {}", order.join(" > "));
        for (time_s, a, b) in &self.passes {
            println!(
                "  {time_s:6.2} s  {} passes {}",
                PILOTS[*a].name, PILOTS[*b].name
            );
        }
        for contact in &self.contacts {
            let other = match contact.other {
                Other::Drone(other) if other < contact.drone => continue,
                Other::Drone(other) => PILOTS[other].name,
                Other::Hazard(which) => match self.hazards[which] {
                    Hazard::Ball { .. } => "a ball",
                    Hazard::Bar { .. } => "a bar",
                },
                Other::Fixture => "a gate or a post",
                Other::Ground => "the ground",
            };
            println!(
                "  {:6.2} s  {} hits {other} at {:.1} m/s",
                contact.time_s, PILOTS[contact.drone].name, contact.closing_m_s
            );
        }
        println!(
            "balls and bars passed {} times, top speed {:.1} m/s, overlap up to {:.0} mm",
            self.hazards_passed,
            self.top_speed_m_s,
            1000.0 * self.deepest_m
        );
    }

    fn check(&self) {
        for drone in &self.drones {
            assert!(
                drone.out.is_some() || drone.gates_passed > LAPS * GATES.len(),
                "a gate was skipped"
            );
        }
        assert!(self.finishers().len() >= 2, "most drones crashed");
        assert!(self.passes.len() >= 2, "only {} passes", self.passes.len());
        // A drone that was knocked by another one and finished all the same.
        let recovered = self.contacts.iter().any(|contact| {
            matches!(contact.other, Other::Drone(_)) && self.drones[contact.drone].finished
        });
        assert!(recovered, "no drone recovered from a knock");
        assert!(
            self.deepest_m < 0.03,
            "bodies overlap by {:.3} m",
            self.deepest_m
        );
    }
}

/// Checks whether the drone crossed the plane of the gate it is flying
/// toward this step, and if so where: inside the opening, or past it.
fn check_gates(drone: &mut Drone, course: &Course, time_s: f64) {
    let gate = drone.gates_passed % GATES.len();
    let centre = course.gate(gate);
    let aside = course.gate_aside(gate);
    let normal = aside.cross(Vec3::Y);
    let position = drone.quad.position;
    let before = (drone.previous_position - centre).dot(normal);
    let after = (position - centre).dot(normal);
    if before < 0.0 && after >= 0.0 && (position - centre).length() < 6.0 {
        let t = before / (before - after);
        let offset = drone.previous_position + (position - drone.previous_position) * t - centre;
        let room = 0.5 * GATE_OPENING_M - offset.dot(aside).abs().max(offset.y.abs());
        if room < 0.0 {
            drone.retire(time_s, "missed a gate");
            return;
        }
        drone.min_clearance_m = drone.min_clearance_m.min(room - DRONE_RADIUS_M);
        // A lap runs from the first gate to the first gate.
        if gate == 0 && drone.gates_passed > 0 && !drone.finished {
            let previous: f64 = drone.lap_times_s.iter().sum::<f64>() + drone.start_s;
            drone.lap_times_s.push(time_s - previous);
            if drone.lap_times_s.len() == LAPS {
                drone.finished = true;
                // It cools down on the course.
                for speed in &mut drone.profile {
                    *speed *= 0.5;
                }
            }
        }
        drone.gates_passed += 1;
        drone.gate_s = time_s;
    }
}
