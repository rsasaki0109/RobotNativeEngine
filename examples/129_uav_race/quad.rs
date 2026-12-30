//! A racing quad as a rigid body: four rotors that push along its up axis and
//! drag it round, and the flight controller that sets them.

use crate::crash::{Knocked, Shape};
use rne_math::{Quat, Vec3};

pub(crate) const GRAVITY_M_S2: f64 = 9.81;
pub(crate) const MASS_KG: f64 = 0.65;
/// About the body's forward, up and right axes.
const INERTIA_KG_M2: Vec3 = Vec3::new(0.0035, 0.006, 0.0035);
/// Rotors: forward and right of the middle by this much, a little above it.
const ARM_M: f64 = 0.13;
pub(crate) const ROTORS: [(f64, f64); 4] = [
    (ARM_M, ARM_M),
    (ARM_M, -ARM_M),
    (-ARM_M, ARM_M),
    (-ARM_M, -ARM_M),
];
pub(crate) const ROTOR_UP_M: f64 = 0.037;
pub(crate) const ROTOR_RADIUS_M: f64 = 0.089;
/// Half the height of a rotor that something can hit.
const ROTOR_SKIN_M: f64 = 0.015;
/// How far below its middle a quad stands on the ground.
pub(crate) const FEET_M: f64 = 0.03;
/// What one rotor can push at most and pushes at least while armed.
const MOST_N: f64 = 12.0;
const IDLE_N: f64 = 0.16;
/// How much more than asked for a rotor may push so that the quad can turn.
const TURN_LIFT_N: f64 = 0.8;
/// How fast a motor follows its command.
const MOTOR_LAG_S: f64 = 0.02;
/// Torque that turning a rotor takes, per newton that it pushes.
const DRAG_M: f64 = 0.014;
/// Turning speed of a flying quad's rotors.
const SPIN_RAD_S: f64 = 1500.0;
/// The controller: body rate per attitude error, and angular acceleration per
/// rate error.
const TURN_GAIN: f64 = 16.0;
const RATE_GAIN: f64 = 45.0;
const MOST_RATE_RAD_S: f64 = 16.0;
const MOST_YAW_RATE_RAD_S: f64 = 6.0;

const AIR_KG_M3: f64 = 1.2;
/// Drag area seen from ahead or beside, and from above.
const EDGE_M2: f64 = 0.012;
const TOP_M2: f64 = 0.035;
/// How much four turning rotors slow the air that blows across them.
const ROTORS_S: f64 = 0.25;

/// How the air slows a quad down that moves at a velocity with its up axis
/// some way, `turning` being the share of its rotors that turn.
pub(crate) fn air_m_s2(velocity: Vec3, up: Vec3, turning: f64) -> Vec3 {
    let through = up * velocity.dot(up);
    let across = velocity - through;
    let shape = (across * EDGE_M2 + through * TOP_M2) * (0.5 * AIR_KG_M3 * velocity.length());
    -(shape / MASS_KG + across * (ROTORS_S * turning))
}

/// What the air does to a quad in steady level flight along x, leaning
/// against it.
pub(crate) fn cruise_air_m_s2(speed_m_s: f64) -> Vec3 {
    let mut air = Vec3::ZERO;
    for _ in 0..12 {
        let up = (Vec3::Y * GRAVITY_M_S2 - air).normalize();
        air = air_m_s2(Vec3::X * speed_m_s, up, 1.0);
    }
    air
}

/// Which way a rotor turns about the up axis.
pub(crate) fn spin(rotor: usize) -> f64 {
    if rotor.is_multiple_of(3) {
        1.0
    } else {
        -1.0
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Quad {
    pub(crate) position: Vec3,
    pub(crate) rotation: Quat,
    pub(crate) velocity: Vec3,
    /// In world axes.
    pub(crate) omega: Vec3,
    pub(crate) push_n: [f64; 4],
    pub(crate) broken: [bool; 4],
    pub(crate) armed: bool,
}

impl Quad {
    pub(crate) fn at(position: Vec3, yaw_rad: f64) -> Self {
        Self {
            position,
            rotation: Quat::from_rotation_y(yaw_rad),
            velocity: Vec3::ZERO,
            omega: Vec3::ZERO,
            push_n: [0.0; 4],
            broken: [false; 4],
            armed: false,
        }
    }

    pub(crate) fn up(&self) -> Vec3 {
        self.rotation * Vec3::Y
    }

    /// How the air slows it down now.
    fn air_m_s2(&self) -> Vec3 {
        let turning = self
            .push_n
            .iter()
            .filter(|push| **push > 0.5 * IDLE_N)
            .count();
        air_m_s2(self.velocity, self.up(), 0.25 * turning as f64)
    }

    /// What its rotors and gravity accelerate it with now, without the air.
    pub(crate) fn acceleration_m_s2(&self) -> Vec3 {
        self.up() * (self.push_n.iter().sum::<f64>() / MASS_KG) - Vec3::Y * GRAVITY_M_S2
    }

    /// What the four rotors are to push for an acceleration, the air's share
    /// left out, and a heading.
    ///
    /// The thrust can only point along the up axis, so the body turns to it.
    /// Turning goes before pushing when the rotors cannot do both.
    fn commands(&self, wanted_m_s2: Vec3, yaw_rad: f64) -> [f64; 4] {
        if !self.armed {
            return [0.0; 4];
        }
        let up = self.up();
        let thrust = (wanted_m_s2 + Vec3::Y * GRAVITY_M_S2) * MASS_KG;
        // Where next to no thrust points means nothing: it stays as it is.
        let holds = (1.0 - thrust.length() / (0.6 * MASS_KG * GRAVITY_M_S2)).max(0.0);
        let to = (thrust + up * (holds * MASS_KG * GRAVITY_M_S2))
            .try_normalize()
            .unwrap_or(up);
        let lean = Quat::from_rotation_arc(up, to);
        let aim = Quat::from_rotation_arc(Vec3::Y, to) * Quat::from_rotation_y(yaw_rad);
        let round = (aim * (lean * self.rotation).inverse()).to_scaled_axis();
        let rate = (lean.to_scaled_axis() * TURN_GAIN).clamp_length_max(MOST_RATE_RAD_S)
            + up * (4.0 * round.dot(to)).clamp(-MOST_YAW_RATE_RAD_S, MOST_YAW_RATE_RAD_S);
        let twist = self.rotation.inverse() * (rate - self.omega) * RATE_GAIN * INERTIA_KG_M2;
        let turn: [f64; 4] = std::array::from_fn(|i| {
            let (x, z) = ROTORS[i];
            let yaw = (spin(i) * twist.y / DRAG_M).clamp(-0.25 * MOST_N, 0.25 * MOST_N);
            0.25 * ((x * twist.z - z * twist.x) / (ARM_M * ARM_M) - yaw)
        });
        let low = turn.iter().copied().fold(f64::INFINITY, f64::min);
        let high = turn.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        // Turning may raise the push by a little only.
        let each = (0.25 * thrust.dot(up)).clamp(IDLE_N, MOST_N);
        let share = ((MOST_N - IDLE_N) / (high - low).max(1.0e-9))
            .min((each + TURN_LIFT_N - IDLE_N) / (-low).max(1.0e-9))
            .min(1.0);
        let each = each.min(MOST_N - high * share).max(IDLE_N - low * share);
        turn.map(|push| each + push * share)
    }

    /// One step under gravity, its rotors and the air.
    pub(crate) fn advance(&mut self, wanted_m_s2: Vec3, yaw_rad: f64, dt_s: f64) {
        let commands = self.commands(wanted_m_s2, yaw_rad);
        let mut twist = Vec3::ZERO;
        for (i, (x, z)) in ROTORS.into_iter().enumerate() {
            self.push_n[i] += (commands[i] - self.push_n[i]) * (dt_s / MOTOR_LAG_S);
            if self.broken[i] {
                self.push_n[i] = 0.0;
            }
            let push = self.push_n[i];
            twist += Vec3::new(-z * push, -spin(i) * DRAG_M * push, x * push);
        }
        self.velocity += (self.acceleration_m_s2() + self.air_m_s2()) * dt_s;
        self.position += self.velocity * dt_s;
        let own = self.rotation.inverse() * self.omega;
        let own = own + (twist - own.cross(own * INERTIA_KG_M2)) / INERTIA_KG_M2 * dt_s;
        self.omega = self.rotation * own;
        self.rotation = (Quat::from_scaled_axis(self.omega * dt_s) * self.rotation).normalize();
    }

    /// Its four rotors, then its frame with the battery on top.
    pub(crate) fn shapes(&self) -> [Shape; 5] {
        let normal = self.up();
        std::array::from_fn(|i| {
            let (at, radius_m, skin_m) = ROTORS
                .get(i)
                .map_or((Vec3::new(0.0, 0.045, 0.0), 0.04, 0.05), |(x, z)| {
                    (Vec3::new(*x, ROTOR_UP_M, *z), ROTOR_RADIUS_M, ROTOR_SKIN_M)
                });
            Shape::Disc {
                center: self.position + self.rotation * at,
                normal,
                radius_m,
                skin_m,
            }
        })
    }

    /// How fast a rotor's blades sweep past a point.
    pub(crate) fn sweep_m_s(&self, shape: usize, point: Vec3) -> Vec3 {
        let turning = self.armed && self.broken.get(shape) == Some(&false);
        let Some((x, z)) = ROTORS.get(shape).filter(|_| turning) else {
            return Vec3::ZERO;
        };
        let hub = self.position + self.rotation * Vec3::new(*x, ROTOR_UP_M, *z);
        self.up().cross(point - hub) * (spin(shape) * SPIN_RAD_S)
    }

    /// The points that can touch the ground: the feet and the
    /// rims of its rotors, each with that rotor's number, and the battery.
    pub(crate) fn low_points(&self) -> Vec<(Option<usize>, Vec3)> {
        let up = self.up();
        let down = (up * up.y - Vec3::Y).try_normalize().unwrap_or(Vec3::ZERO);
        let at = |x: f64, y: f64, z: f64| self.position + self.rotation * Vec3::new(x, y, z);
        let mut points = Vec::with_capacity(12);
        for (i, (x, z)) in ROTORS.into_iter().enumerate() {
            points.push((Some(i), at(x, -FEET_M, z)));
            points.push((Some(i), at(x, ROTOR_UP_M, z) + down * ROTOR_RADIUS_M));
        }
        for (x, z) in [
            (0.05, 0.025),
            (0.05, -0.025),
            (-0.06, 0.025),
            (-0.06, -0.025),
        ] {
            points.push((None, at(x, 0.103, z)));
        }
        points
    }

    fn turn_by(&self, twist: Vec3) -> Vec3 {
        self.rotation * (self.rotation.inverse() * twist / INERTIA_KG_M2)
    }

    /// Kinetic energy.
    #[cfg(test)]
    pub(crate) fn energy_j(&self) -> f64 {
        let own = self.rotation.inverse() * self.omega;
        0.5 * MASS_KG * self.velocity.length_squared() + 0.5 * (own * own).dot(INERTIA_KG_M2)
    }
}

impl Knocked for Quad {
    fn velocity_at(&self, point: Vec3) -> Vec3 {
        self.velocity + self.omega.cross(point - self.position)
    }

    fn give(&self, point: Vec3, impulse_n_s: Vec3) -> Vec3 {
        let arm = point - self.position;
        impulse_n_s / MASS_KG + self.turn_by(arm.cross(impulse_n_s)).cross(arm)
    }

    fn knock(&mut self, point: Vec3, impulse_n_s: Vec3) {
        self.velocity += impulse_n_s / MASS_KG;
        self.omega += self.turn_by((point - self.position).cross(impulse_n_s));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tumbling_quad_rights_itself_and_hovers() {
        let mut quad = Quad::at(Vec3::Y * 30.0, 0.4);
        quad.armed = true;
        quad.rotation = Quat::from_rotation_x(3.0);
        quad.omega = Vec3::new(9.0, -4.0, 6.0);
        for step in 0..8000 {
            quad.advance(-quad.velocity * 4.0, 0.4, 0.0005);
            assert!(step < 1000 || quad.up().y > 0.5, "still over at {step}");
        }
        assert!(quad.up().y > 0.999, "{quad:?}");
        assert!(quad.velocity.length() < 0.05, "{quad:?}");
        let heading = quad.rotation * Vec3::X;
        assert!((heading.x - 0.4_f64.cos()).abs() < 0.01, "{heading}");
    }

    #[test]
    fn a_quad_leans_into_the_air_and_falls_no_faster_than_it_lets_it() {
        // Level at 20 m/s it takes a lean that carries the air's push.
        let mut quad = Quad::at(Vec3::Y * 30.0, 0.0);
        quad.armed = true;
        quad.velocity = Vec3::X * 20.0;
        for _ in 0..4000 {
            let hold = (Vec3::X * 20.0 - quad.velocity) * 4.0;
            let up = quad.up();
            quad.advance(hold - air_m_s2(quad.velocity, up, 1.0), 0.0, 0.0005);
        }
        let lean = quad.up().x.atan2(quad.up().y);
        assert!((quad.velocity.x - 20.0).abs() < 0.1, "{}", quad.velocity);
        let air = cruise_air_m_s2(20.0);
        let expected = (-air.x).atan2(GRAVITY_M_S2 - air.y);
        assert!((lean - expected).abs() < 0.02, "{lean} for {expected}");
        assert!((0.6..1.0).contains(&lean), "{lean}");

        let mut falling = Quad::at(Vec3::Y * 1000.0, 0.0);
        for _ in 0..20_000 {
            falling.advance(Vec3::ZERO, 0.0, 0.0005);
        }
        let steady = (2.0 * MASS_KG * GRAVITY_M_S2 / (AIR_KG_M3 * TOP_M2)).sqrt();
        assert!(
            (falling.velocity.y + steady).abs() < 0.1,
            "{}",
            falling.velocity
        );
    }

    #[test]
    fn without_a_rotor_it_cannot_hold_itself_level() {
        let mut quad = Quad::at(Vec3::Y * 30.0, 0.0);
        quad.armed = true;
        quad.broken[0] = true;
        let mut upright = f64::INFINITY;
        for _ in 0..2000 {
            quad.advance(Vec3::ZERO, 0.0, 0.0005);
            upright = upright.min(quad.up().y);
        }
        assert!(upright < 0.7, "{upright}");
    }
}
