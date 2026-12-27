//! What moves on the course, and how a pilot flies around it.
//!
//! Balls swing across the path on crane cables, and bars turn in it. A pilot
//! sees where each one is and how it moves, flies every candidate offset
//! from the course line in its head for the next second or so, at full and
//! at reduced speed, and takes the clearest one that still goes through the
//! gates.

use crate::course::{Course, GATE_OPENING_M, STEP_M};
use crate::DRONE_RADIUS_M;
use rne_math::Vec3;
use rne_robot::MultirotorFlight;

const GRAVITY_M_S2: f64 = 9.81;
/// How far ahead pilots look, and in what steps.
const HORIZON_S: f64 = 1.2;
const LOOK_STEP_S: f64 = 0.03;
/// Pilots start to care when a hazard comes this close to their props.
const WANTED_ROOM_M: f64 = 0.9;

pub(crate) const CABLE_RADIUS_M: f64 = 0.02;
pub(crate) const MAST_RADIUS_M: f64 = 0.07;

fn to_segment(point: Vec3, a: Vec3, b: Vec3) -> f64 {
    let along = b - a;
    let t = (point - a).dot(along) / along.length_squared().max(1.0e-12);
    (point - a - along * t.clamp(0.0, 1.0)).length()
}

/// Something that moves in the drones' way.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Hazard {
    /// A ball on a cable, swinging across the course.
    Ball {
        pivot: Vec3,
        across: Vec3,
        cable_m: f64,
        radius_m: f64,
        swing_rad: f64,
        phase_rad: f64,
    },
    /// A bar turning about the direction of flight.
    Bar {
        hub: Vec3,
        across: Vec3,
        half_m: f64,
        radius_m: f64,
        rate_rad_s: f64,
        phase_rad: f64,
    },
}

impl Hazard {
    /// The capsule it fills at `time_s`: two ends and a radius.
    pub(crate) fn capsule(&self, time_s: f64) -> (Vec3, Vec3, f64) {
        match *self {
            Self::Ball {
                pivot,
                across,
                cable_m,
                radius_m,
                swing_rad,
                phase_rad,
            } => {
                // Small swings of a pendulum.
                let rate = (GRAVITY_M_S2 / cable_m).sqrt();
                let angle = swing_rad * (rate * time_s + phase_rad).sin();
                let ball = pivot + (across * angle.sin() - Vec3::Y * angle.cos()) * cable_m;
                (ball, ball, radius_m)
            }
            Self::Bar {
                hub,
                across,
                half_m,
                radius_m,
                rate_rad_s,
                phase_rad,
            } => {
                let angle = rate_rad_s * time_s + phase_rad;
                let arm = (across * angle.cos() + Vec3::Y * angle.sin()) * half_m;
                (hub - arm, hub + arm, radius_m)
            }
        }
    }

    /// Distance from `point` to its surface at `time_s`, counting the cable a
    /// ball hangs on and the mast a bar turns on.
    pub(crate) fn distance_m(&self, point: Vec3, time_s: f64) -> f64 {
        let (a, b, radius) = self.capsule(time_s);
        let held = match *self {
            Self::Ball { pivot, .. } => to_segment(point, a, pivot) - CABLE_RADIUS_M,
            Self::Bar { hub, .. } => {
                to_segment(point, hub, Vec3::new(hub.x, 0.0, hub.z)) - MAST_RADIUS_M
            }
        };
        (to_segment(point, a, b) - radius).min(held)
    }

    fn middle(&self) -> Vec3 {
        match *self {
            Self::Ball { pivot, cable_m, .. } => pivot - Vec3::Y * cable_m,
            Self::Bar { hub, .. } => hub,
        }
    }
}

/// Halfway between gates, a ball or a bar.
pub(crate) fn place(course: &Course) -> Vec<Hazard> {
    let n = course.len();
    let between = |gate: usize| {
        let from = course.gate_index[gate];
        let to = course.gate_index[(gate + 1) % course.gate_index.len()];
        (from + (to + n - from) % n / 2) % n
    };
    let ball = |gate: usize, phase_rad: f64| {
        let index = between(gate);
        let cable_m = 5.5;
        Hazard::Ball {
            pivot: course.points[index] + Vec3::Y * cable_m,
            across: course.left[index],
            cable_m,
            radius_m: 0.55,
            swing_rad: 0.42,
            phase_rad,
        }
    };
    let bar = |gate: usize, rate_rad_s: f64, phase_rad: f64| {
        let index = between(gate);
        Hazard::Bar {
            hub: course.points[index],
            across: course.left[index],
            half_m: 1.8,
            radius_m: 0.1,
            rate_rad_s,
            phase_rad,
        }
    };
    vec![
        ball(0, 0.0),
        bar(1, 1.5, 0.4),
        ball(3, 1.9),
        bar(4, -1.8, 1.0),
        ball(5, 3.6),
    ]
}

/// What a pilot knows when choosing where to fly.
pub(crate) struct Outlook<'a> {
    pub(crate) course: &'a Course,
    pub(crate) hazards: &'a [Hazard],
    pub(crate) profile: &'a [f64],
    pub(crate) index: usize,
    pub(crate) position: Vec3,
    pub(crate) flight: MultirotorFlight,
    pub(crate) time_s: f64,
    /// The offset the drone would fly on an empty course, and the one it
    /// flies now.
    pub(crate) lane: (f64, f64),
    pub(crate) flown: (f64, f64),
    /// The other drones: position and velocity.
    pub(crate) rivals: &'a [(Vec3, Vec3)],
}

/// Where the position loop aims: the point ahead whose distance, times the
/// loop's gain, asks for `speed_m_s`.
pub(crate) fn lookahead(flight: &MultirotorFlight, speed_m_s: f64) -> usize {
    ((speed_m_s / flight.position_gain_s_inv) / STEP_M)
        .round()
        .max(10.0) as usize
}

impl Outlook<'_> {
    /// The offset (left, up) from the course line to fly next, and the share
    /// of the profile's speed to fly it at.
    pub(crate) fn choose(&self) -> ((f64, f64), f64) {
        let near: Vec<&Hazard> = self
            .hazards
            .iter()
            .filter(|hazard| (hazard.middle() - self.position).length() < 34.0)
            .collect();
        let mut best = (f64::INFINITY, self.lane, 1.0);
        for pace in [1.0, 0.8, 0.6] {
            for left in -5_i32..=5 {
                for up in -4_i32..=4 {
                    let offset = (
                        self.lane.0 + 0.4 * f64::from(left),
                        self.lane.1 + 0.4 * f64::from(up),
                    );
                    let away = (offset.0 - self.lane.0).hypot(offset.1 - self.lane.1);
                    let change = (offset.0 - self.flown.0).hypot(offset.1 - self.flown.1);
                    let start = 0.6 * away + 0.4 * change + 12.0 * (1.0 - pace);
                    let cost = self.fly(offset, pace, &near, start, best.0);
                    if cost < best.0 {
                        best = (cost, offset, pace);
                    }
                }
            }
        }
        (best.1, best.2)
    }

    /// Flies one candidate with the drone's own limits and adds up what it
    /// comes close to, giving up once it costs more than `limit`.
    fn fly(&self, offset: (f64, f64), pace: f64, near: &[&Hazard], start: f64, limit: f64) -> f64 {
        let course = self.course;
        let n = course.len();
        let level_m_s2 = GRAVITY_M_S2 * self.flight.max_tilt_rad.tan();
        let mut cost = start;
        let mut position = self.position;
        let mut velocity = self.flight.velocity_m_s;
        let mut along_m = self.index as f64 * STEP_M;
        let mut t = 0.0;
        while t < HORIZON_S && cost < limit {
            t += LOOK_STEP_S;
            let index = (along_m / STEP_M) as usize;
            let ahead = lookahead(&self.flight, pace * self.profile[index % n]);
            let aim = course.at(index + ahead, offset);
            let wanted = (aim - position) * self.flight.position_gain_s_inv;
            let wanted = wanted.clamp_length_max(self.flight.max_horizontal_speed_m_s);
            let push = (wanted - velocity) * self.flight.velocity_gain_s_inv;
            let push = push.clamp_length_max(self.flight.max_acceleration_m_s2.min(level_m_s2));
            velocity += push * LOOK_STEP_S;
            position += velocity * LOOK_STEP_S;
            along_m += velocity.dot(course.tangent[index % n]).max(0.0) * LOOK_STEP_S;
            let after = (along_m / STEP_M) as usize;

            for hazard in near {
                let room = hazard.distance_m(position, self.time_s + t) - DRONE_RADIUS_M;
                cost += 8.0 * (1.0 - room / WANTED_ROOM_M).max(0.0).powi(2);
                if room < 0.25 {
                    cost += 40.0;
                }
            }
            for (rival, rival_velocity) in self.rivals {
                // A second is too far ahead to trust a straight line.
                if t < 0.5 {
                    let room = (position - *rival - *rival_velocity * t).length();
                    cost += 15.0 * (1.0 - (room - 2.0 * DRONE_RADIUS_M) / 0.45).max(0.0);
                }
            }
            let gate = course
                .gate_index
                .iter()
                .any(|gate| (index..after).any(|sample| sample % n == *gate));
            if gate {
                let from_line = position - course.points[after % n];
                let aside = from_line.dot(course.left[after % n]).abs();
                let above = from_line.dot(course.up[after % n]).abs();
                let room = 0.5 * GATE_OPENING_M - DRONE_RADIUS_M - aside.max(above);
                cost += 400.0 * (0.4 - room).max(0.0);
            }
            cost += 30.0 * (0.9 - position.y).max(0.0);
        }
        cost
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ball_swings_across_the_line_and_a_bar_keeps_its_length() {
        for hazard in place(&Course::build()) {
            let mut reach = 0.0_f64;
            for step in 0..200 {
                let (a, b, _) = hazard.capsule(f64::from(step) * 0.05);
                match hazard {
                    Hazard::Ball { across, .. } => {
                        reach = reach.max((a - hazard.middle()).dot(across).abs());
                    }
                    Hazard::Bar { half_m, .. } => {
                        reach = (b - a).length() / half_m;
                    }
                }
            }
            assert!(reach > 1.9, "{hazard:?} reaches {reach}");
        }
    }
}
