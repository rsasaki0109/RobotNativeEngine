//! What moves on the course, and how a pilot flies around it.
//!
//! Balls swing across the path on crane cables, and bars turn in it. A pilot
//! sees a little late where each one was and how it moved, flies every candidate offset
//! from the course line in its head for the next second or so, at full and
//! at reduced speed, and takes the clearest one that still goes through the
//! gates.

use crate::course::{Course, GATES, GATE_BAR_M, GATE_OPENING_M, STEP_M};
use crate::crash::{Knocked, Shape};
use crate::quad::{air_m_s2, GRAVITY_M_S2};
use crate::DRONE_RADIUS_M;
use rne_math::Vec3;
use rne_robot::MultirotorFlight;

/// How late pilots see what moves, from the camera to their thumbs.
pub(crate) const SEES_AFTER_S: f64 = 0.2;
/// How far ahead pilots look, and in what steps.
const HORIZON_S: f64 = 1.2;
const LOOK_STEP_S: f64 = 0.03;
/// Pilots start to care when a hazard comes this close to their props, and a
/// rival, and they do nearly anything to keep this far from a hazard.
const WANTED_ROOM_M: f64 = 0.4;
const RIVAL_ROOM_M: f64 = 0.2;
const TIGHT_ROOM_M: f64 = 0.15;

pub(crate) const CABLE_RADIUS_M: f64 = 0.02;
pub(crate) const MAST_RADIUS_M: f64 = 0.07;
/// How far from the middle a gantry's posts stand.
pub(crate) const GANTRY_M: f64 = 4.6;
const SWING_RAD: f64 = 0.42;
const BALL_KG: f64 = 3.0;
const BAR_KG: f64 = 3.0;

fn to_segment(point: Vec3, a: Vec3, b: Vec3) -> f64 {
    let along = b - a;
    let t = (point - a).dot(along) / along.length_squared().max(1.0e-12);
    (point - a - along * t.clamp(0.0, 1.0)).length()
}

/// Something that moves in the drones' way, as it is now.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Hazard {
    /// A foam ball on a cable, swinging across the course.
    Ball {
        pivot: Vec3,
        cable_m: f64,
        radius_m: f64,
        /// Which way the cable leads, and how fast the ball swings.
        hang: Vec3,
        velocity_m_s: Vec3,
    },
    /// A padded bar that a motor turns about the direction of flight.
    Bar {
        hub: Vec3,
        across: Vec3,
        half_m: f64,
        radius_m: f64,
        angle_rad: f64,
        rate_rad_s: f64,
        motor_rad_s: f64,
    },
}

impl Hazard {
    /// The capsule it fills `ahead_s` from now if nothing hits it: two ends
    /// and a radius.
    pub(crate) fn capsule(&self, ahead_s: f64) -> (Vec3, Vec3, f64) {
        match *self {
            Self::Ball {
                pivot,
                cable_m,
                radius_m,
                hang,
                velocity_m_s,
            } => {
                // Small swings of a pendulum.
                let rate = (GRAVITY_M_S2 / cable_m).sqrt();
                let (sin, cos) = (rate * ahead_s).sin_cos();
                let level = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
                let aside = level(hang) * (cable_m * cos) + level(velocity_m_s) * (sin / rate);
                let aside = aside.clamp_length_max(0.95 * cable_m);
                let down = (cable_m.powi(2) - aside.length_squared()).sqrt();
                let ball = pivot + aside - Vec3::Y * down;
                (ball, ball, radius_m)
            }
            Self::Bar {
                hub,
                across,
                half_m,
                radius_m,
                angle_rad,
                rate_rad_s,
                ..
            } => {
                let angle = angle_rad + rate_rad_s * ahead_s;
                let arm = (across * angle.cos() + Vec3::Y * angle.sin()) * half_m;
                (hub - arm, hub + arm, radius_m)
            }
        }
    }

    /// Moves it by one step.
    pub(crate) fn advance(&mut self, dt_s: f64) {
        match self {
            Self::Ball {
                cable_m,
                hang,
                velocity_m_s,
                ..
            } => {
                *velocity_m_s -= Vec3::Y * (GRAVITY_M_S2 * dt_s);
                *velocity_m_s -= *hang * velocity_m_s.dot(*hang);
                *hang = (*hang + *velocity_m_s * (dt_s / *cable_m)).normalize();
            }
            Self::Bar {
                angle_rad,
                rate_rad_s,
                motor_rad_s,
                ..
            } => {
                *rate_rad_s += ((*motor_rad_s - *rate_rad_s) * 4.0).clamp(-5.0, 5.0) * dt_s;
                *angle_rad += *rate_rad_s * dt_s;
            }
        }
    }

    /// The parts of it that can be hit: a ball and its cable, or a bar.
    pub(crate) fn shapes(&self) -> Vec<Shape> {
        let (from, to, skin_m) = self.capsule(0.0);
        let mut shapes = vec![Shape::Rod { from, to, skin_m }];
        if let Self::Ball { pivot, .. } = *self {
            shapes.push(Shape::Rod {
                from: pivot,
                to: from,
                skin_m: CABLE_RADIUS_M,
            });
        }
        shapes
    }

    /// Distance from `point` to its surface `ahead_s` from now, counting the cable a
    /// ball hangs on and the mast a bar turns on.
    pub(crate) fn distance_m(&self, point: Vec3, ahead_s: f64) -> f64 {
        let (a, b, radius) = self.capsule(ahead_s);
        let held = match *self {
            Self::Ball { pivot, .. } => to_segment(point, a, pivot) - CABLE_RADIUS_M,
            Self::Bar { hub, .. } => {
                to_segment(point, hub, Vec3::new(hub.x, 0.0, hub.z)) - MAST_RADIUS_M
            }
        };
        (to_segment(point, a, b) - radius).min(held)
    }

    pub(crate) fn middle(&self) -> Vec3 {
        match *self {
            Self::Ball { pivot, cable_m, .. } => pivot - Vec3::Y * cable_m,
            Self::Bar { hub, .. } => hub,
        }
    }

    /// How far a point on the cable swings for each meter the ball does.
    fn share(&self, point: Vec3) -> f64 {
        match *self {
            Self::Ball {
                pivot,
                cable_m,
                hang,
                radius_m,
                ..
            } => {
                let along = (point - pivot).dot(hang);
                if along > cable_m - radius_m {
                    1.0
                } else {
                    (along / cable_m).max(0.0)
                }
            }
            Self::Bar { .. } => 1.0,
        }
    }

    /// What an impulse does: how the ball's velocity, or the bar's turning
    /// in its first component, changes.
    fn change(&self, point: Vec3, impulse_n_s: Vec3) -> Vec3 {
        match *self {
            Self::Ball { hang, .. } => {
                (impulse_n_s - hang * impulse_n_s.dot(hang)) * (self.share(point) / BALL_KG)
            }
            Self::Bar {
                hub,
                across,
                half_m,
                ..
            } => {
                let twist = (point - hub).cross(impulse_n_s).dot(across.cross(Vec3::Y));
                Vec3::X * (twist * 3.0 / (BAR_KG * half_m.powi(2)))
            }
        }
    }
}

impl Knocked for Hazard {
    fn velocity_at(&self, point: Vec3) -> Vec3 {
        match *self {
            Self::Ball { velocity_m_s, .. } => velocity_m_s * self.share(point),
            Self::Bar {
                hub,
                across,
                rate_rad_s,
                ..
            } => (across.cross(Vec3::Y) * rate_rad_s).cross(point - hub),
        }
    }

    fn give(&self, point: Vec3, impulse_n_s: Vec3) -> Vec3 {
        let change = self.change(point, impulse_n_s);
        match *self {
            Self::Ball { .. } => change * self.share(point),
            Self::Bar { hub, across, .. } => (across.cross(Vec3::Y) * change.x).cross(point - hub),
        }
    }

    fn knock(&mut self, point: Vec3, impulse_n_s: Vec3) {
        let change = self.change(point, impulse_n_s);
        match self {
            Self::Ball { velocity_m_s, .. } => *velocity_m_s += change,
            Self::Bar { rate_rad_s, .. } => *rate_rad_s += change.x,
        }
    }
}

/// What stands on the field and gives way to nothing: the gates' frames and
/// posts, the gantries the balls hang from and the masts the bars turn on.
pub(crate) fn fixtures(course: &Course, hazards: &[Hazard]) -> Vec<Shape> {
    let rod = |from: Vec3, to: Vec3, skin_m: f64| Shape::Rod { from, to, skin_m };
    let ground = |point: Vec3| Vec3::new(point.x, 0.0, point.z);
    let mut shapes = Vec::new();
    for gate in 0..GATES.len() {
        let (centre, aside) = (course.gate(gate), course.gate_aside(gate));
        let half = 0.5 * GATE_OPENING_M + GATE_BAR_M;
        let corner = |side: f64, up: f64| centre + aside * (side * half) + Vec3::Y * (up * half);
        for (a, b) in [
            (corner(-1.0, -1.0), corner(1.0, -1.0)),
            (corner(-1.0, 1.0), corner(1.0, 1.0)),
            (corner(-1.0, -1.0), corner(-1.0, 1.0)),
            (corner(1.0, -1.0), corner(1.0, 1.0)),
        ] {
            shapes.push(rod(a, b, GATE_BAR_M));
        }
        shapes.push(rod(ground(centre), centre - Vec3::Y * half, 0.06));
    }
    for hazard in hazards {
        match *hazard {
            Hazard::Ball { pivot, .. } => {
                let across = course.left[course.project(hazard.middle(), 0, course.len() / 2)];
                let ends = [-GANTRY_M, GANTRY_M].map(|side| pivot + across * side);
                shapes.push(rod(ends[0], ends[1], 0.15));
                shapes.extend(ends.map(|end| rod(ground(end), end, 0.13)));
            }
            Hazard::Bar { hub, .. } => shapes.push(rod(ground(hub), hub, MAST_RADIUS_M)),
        }
    }
    shapes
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
        let (sin, cos) = phase_rad.sin_cos();
        let (angle, rate) = (SWING_RAD * sin, (GRAVITY_M_S2 / cable_m).sqrt());
        let across = course.left[index];
        Hazard::Ball {
            pivot: course.points[index] + Vec3::Y * cable_m,
            cable_m,
            radius_m: 0.55,
            hang: across * angle.sin() - Vec3::Y * angle.cos(),
            velocity_m_s: (across * angle.cos() + Vec3::Y * angle.sin())
                * (SWING_RAD * rate * cos * cable_m),
        }
    };
    let bar = |gate: usize, rate_rad_s: f64, phase_rad: f64| {
        let index = between(gate);
        Hazard::Bar {
            hub: course.points[index],
            across: course.left[index],
            half_m: 1.8,
            radius_m: 0.1,
            angle_rad: phase_rad,
            rate_rad_s,
            motor_rad_s: rate_rad_s,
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
    /// The offset the drone would fly on an empty course, and the one it
    /// flies now.
    pub(crate) lane: (f64, f64),
    pub(crate) flown: (f64, f64),
    /// The other drones: position and velocity, seen as late as the hazards.
    pub(crate) rivals: &'a [(Vec3, Vec3)],
}

/// How a pilot holds its way: acceleration per meter beside it, per meter per
/// second across it, and per meter per second too slow.
const HOLD_S2: f64 = 16.0;
const STEADY_S: f64 = 7.0;
const SPEED_S: f64 = 5.0;

/// How the air slows a flying drone whose thrust makes for the acceleration
/// its flight carries.
fn air(flight: &MultirotorFlight) -> Vec3 {
    let thrust = flight.commanded_acceleration_m_s2 + Vec3::Y * GRAVITY_M_S2;
    air_m_s2(flight.velocity_m_s, thrust.normalize_or(Vec3::Y), 1.0)
}

/// The target that makes a drone's position loop fly along the course at an
/// offset: it turns with the bend it will be in once the body has leaned,
/// and leans on for what the air takes.
pub(crate) fn aim(
    course: &Course,
    flight: &MultirotorFlight,
    position: Vec3,
    index: usize,
    offset: (f64, f64),
    speed_m_s: f64,
) -> Vec3 {
    let velocity = flight.velocity_m_s;
    let along = velocity.dot(course.tangent[index % course.len()]);
    let lead = (along.max(0.0) * flight.attitude_response_s / STEP_M).round() as usize;
    let way = course.tangent[(index + lead) % course.len()];
    let beside = course.at(index, offset) - position;
    let across = velocity - way * velocity.dot(way);
    let push = course.bend(index + lead) * along.powi(2)
        + (beside - way * beside.dot(way)) * HOLD_S2
        - across * STEADY_S
        + way * ((speed_m_s - along) * SPEED_S)
        - air(flight);
    position + (velocity + push / flight.velocity_gain_s_inv) / flight.position_gain_s_inv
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
        let mut cost = start;
        let mut position = self.position;
        let mut flight = self.flight;
        let mut along_m = self.index as f64 * STEP_M;
        let mut t = 0.0;
        while t < HORIZON_S && cost < limit {
            t += LOOK_STEP_S;
            let index = (along_m / STEP_M) as usize;
            let speed = pace * self.profile[index % n];
            flight.target_position_m = aim(course, &flight, position, index, offset, speed);
            let push = flight.next_acceleration_m_s2(position, LOOK_STEP_S);
            flight.commanded_acceleration_m_s2 = push;
            flight.velocity_m_s += (push + air(&flight)) * LOOK_STEP_S;
            position += flight.velocity_m_s * LOOK_STEP_S;
            along_m += flight.velocity_m_s.dot(course.tangent[index % n]).max(0.0) * LOOK_STEP_S;
            let after = (along_m / STEP_M) as usize;

            for hazard in near {
                let room = hazard.distance_m(position, SEES_AFTER_S + t) - DRONE_RADIUS_M;
                cost += 8.0 * (1.0 - room / WANTED_ROOM_M).max(0.0).powi(2);
                if room < TIGHT_ROOM_M {
                    cost += 40.0;
                }
            }
            for (rival, rival_velocity) in self.rivals {
                // A second is too far ahead to trust a straight line.
                if t < 0.5 {
                    let room = (position - *rival - *rival_velocity * (SEES_AFTER_S + t)).length();
                    cost += 15.0 * (1.0 - (room - 2.0 * DRONE_RADIUS_M) / RIVAL_ROOM_M).max(0.0);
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
    fn hazards_move_as_foreseen_until_something_hits_them() {
        for hazard in place(&Course::build()) {
            let mut moving = hazard;
            for _ in 0..1000 {
                moving.advance(0.001);
            }
            let (seen, foreseen) = (moving.capsule(0.0), hazard.capsule(1.0));
            assert!(
                (seen.1 - foreseen.1).length() < 0.15,
                "{hazard:?}: {seen:?} {foreseen:?}"
            );
            let at = seen.1;
            let before = moving.velocity_at(at);
            let push = Vec3::new(1.0, 2.0, -1.0);
            let give = moving.give(at, push);
            moving.knock(at, push);
            assert!((moving.velocity_at(at) - before - give).length() < 1.0e-9);
            assert!(give.length() > 0.1, "{hazard:?} does not give way");
        }
    }
}
