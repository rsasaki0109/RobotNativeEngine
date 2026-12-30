//! A car as a rigid body on a flat road: four tyres that grip only by slipping,
//! whichever way the car points and moves.
//!
//! It turns about its up axis and moves in the ground plane. Braking and
//! cornering shift its weight between the wheels, but it does not lift one.

use crate::track::{Track, WIDTH_M};
use crate::FRICTION;
use rne_math::{Quat, Vec3};

const GRAVITY_M_S2: f64 = 9.81;
const MASS_KG: f64 = 800.0;
const YAW_INERTIA_KG_M2: f64 = 1_000.0;
/// The center of mass, before the rear and behind the front axle.
const FRONT_AXLE_M: f64 = 1.6;
const REAR_AXLE_M: f64 = 1.8;
pub(crate) const WHEELBASE_M: f64 = FRONT_AXLE_M + REAR_AXLE_M;
pub(crate) const WHEEL_RADIUS_M: f64 = 0.36;
const TRACK_HALF_M: f64 = 0.97;
const MASS_HEIGHT_M: f64 = 0.3;
/// The box that others touch, from wing to wing and over the wheels.
pub(crate) const HALF_LENGTH_M: f64 = 2.78;
pub(crate) const HALF_WIDTH_M: f64 = 1.2;
const MIDDLE_AHEAD_M: f64 = 0.065;
/// Tangent of the slip angle at which a front and a rear tyre grip most. The
/// front lets go first, so that the car runs wide instead of spinning.
const PEAK_SLIP: [f64; 2] = [0.10, 0.075];
/// Shape of the tyre's force over slip: `sin(C atan(B slip))`, one at its peak.
const TYRE_C: f64 = 1.5;
const TYRE_B: f64 = 1.732_050_8;
/// Kerbs reach this far from the middle of the track; beyond is grass, with
/// this share of the grip, and this much drag on a wheel's load.
const KERB_M: f64 = 0.5 * WIDTH_M + 1.3;
const GRASS_GRIP: f64 = 0.35;
const GRASS_DRAG: f64 = 0.12;
/// How fast the feet change what the car pulls with, as acceleration.
const PEDAL_M_S3: f64 = 200.0;
const STEER_LIMIT_RAD: f64 = 0.45;
const STEER_RATE_RAD_S: f64 = 2.5;

/// What the driver does with hands and feet.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Ask {
    /// To the left.
    pub(crate) steer_rad: f64,
    /// From the engine, or from the brakes if negative.
    pub(crate) pull_m_s2: f64,
    /// The engine pulls backwards.
    pub(crate) reverse: bool,
}

#[derive(Clone, Debug)]
pub(crate) struct Chassis {
    pub(crate) position: Vec3,
    pub(crate) rotation: Quat,
    pub(crate) velocity: Vec3,
    /// About the up axis, to the left.
    pub(crate) turning_rad_s: f64,
    /// To the left.
    pub(crate) steer_rad: f64,
    /// What the engine or the brakes ask of the tyres.
    pull_m_s2: f64,
    /// What the tyres gave in the last step, ahead and to the left.
    gave_m_s2: [f64; 2],
    /// The most that a tyre slipped in the last step, over its best slip.
    pub(crate) slip: f64,
}

/// How a tyre's force grows with slip, one at its best slip.
fn tyre(slip: f64) -> f64 {
    (TYRE_C * (TYRE_B * slip).atan()).sin()
}

impl Chassis {
    pub(crate) fn parked(position: Vec3, heading: Vec3) -> Self {
        Self {
            position,
            rotation: Quat::from_rotation_y((-heading.z).atan2(heading.x)),
            velocity: Vec3::ZERO,
            turning_rad_s: 0.0,
            steer_rad: 0.0,
            pull_m_s2: 0.0,
            gave_m_s2: [0.0; 2],
            slip: 0.0,
        }
    }

    pub(crate) fn ahead(&self) -> Vec3 {
        self.rotation * Vec3::X
    }

    pub(crate) fn left(&self) -> Vec3 {
        self.rotation * -Vec3::Z
    }

    /// What the tyres push it sideways with, in g.
    pub(crate) fn sideways_g(&self) -> f64 {
        self.gave_m_s2[1].abs() / GRAVITY_M_S2
    }

    /// Speed the way it points.
    pub(crate) fn speed_m_s(&self) -> f64 {
        self.velocity.dot(self.ahead())
    }

    pub(crate) fn middle(&self) -> Vec3 {
        self.position + self.ahead() * MIDDLE_AHEAD_M
    }

    /// How far its box reaches from its middle.
    pub(crate) fn reach_m(&self, way: Vec3) -> f64 {
        HALF_LENGTH_M * self.ahead().dot(way).abs() + HALF_WIDTH_M * self.left().dot(way).abs()
    }

    pub(crate) fn corners(&self) -> [Vec3; 4] {
        [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)].map(|(ahead, left)| {
            self.middle()
                + self.ahead() * (ahead * HALF_LENGTH_M)
                + self.left() * (left * HALF_WIDTH_M)
        })
    }

    pub(crate) fn holds(&self, point: Vec3) -> bool {
        let off = point - self.middle();
        off.dot(self.ahead()).abs() <= HALF_LENGTH_M && off.dot(self.left()).abs() <= HALF_WIDTH_M
    }

    pub(crate) fn velocity_at(&self, point: Vec3) -> Vec3 {
        self.velocity + (Vec3::Y * self.turning_rad_s).cross(point - self.position)
    }

    /// How much an impulse along `way` at a point speeds that point up.
    pub(crate) fn give(&self, point: Vec3, way: Vec3) -> f64 {
        let arm = (point - self.position).cross(way).y;
        1.0 / MASS_KG + arm * arm / YAW_INERTIA_KG_M2
    }

    pub(crate) fn knock(&mut self, point: Vec3, impulse_n_s: Vec3) {
        self.velocity += impulse_n_s / MASS_KG;
        self.turning_rad_s += (point - self.position).cross(impulse_n_s).y / YAW_INERTIA_KG_M2;
    }

    /// The steering angle nearest to the wanted one at which the front tyres
    /// still grip; in a slide this turns the wheels into it.
    pub(crate) fn steer_within_grip(&self, wanted_rad: f64) -> f64 {
        let moving = self.velocity_at(self.position + self.ahead() * FRONT_AXLE_M);
        let ahead = moving.dot(self.ahead());
        if ahead < 5.0 {
            return wanted_rad;
        }
        let drift = moving.dot(self.left()).atan2(ahead);
        wanted_rad.clamp(drift - PEAK_SLIP[0], drift + PEAK_SLIP[0])
    }

    /// Moves the car by one step. The driver asks for a steering angle and an
    /// acceleration, and gets what the tyres can give.
    pub(crate) fn advance(&mut self, track: &Track, near: usize, ask: Ask, dt_s: f64) {
        let most = STEER_RATE_RAD_S * dt_s;
        let steer = ask.steer_rad.clamp(-STEER_LIMIT_RAD, STEER_LIMIT_RAD);
        self.steer_rad += (steer - self.steer_rad).clamp(-most, most);
        let most = PEDAL_M_S3 * dt_s;
        self.pull_m_s2 += (ask.pull_m_s2 - self.pull_m_s2).clamp(-most, most);

        let (mut force, mut twist) = (Vec3::ZERO, 0.0);
        self.slip = 0.0;
        for front in [true, false] {
            let (at_m, other_m) = if front {
                (FRONT_AXLE_M, REAR_AXLE_M)
            } else {
                (-REAR_AXLE_M, FRONT_AXLE_M)
            };
            let sign = if front { -1.0 } else { 1.0 };
            for side in [1.0, -1.0] {
                // The weight goes to the back under power and outwards in a turn.
                let share = 0.5 * other_m / WHEELBASE_M;
                let back = 0.5 * sign * self.gave_m_s2[0] * MASS_HEIGHT_M / WHEELBASE_M;
                let out = -side * share * self.gave_m_s2[1] * MASS_HEIGHT_M / TRACK_HALF_M;
                let load = MASS_KG * (share * GRAVITY_M_S2 + back + out).max(0.0);
                let arm = self.ahead() * at_m + self.left() * (side * TRACK_HALF_M);
                let spot = self.position + arm;
                let (_, beside) = track.project(spot.x, spot.z, near, 12);
                let grass = beside.abs() > KERB_M;
                let steer = if front { self.steer_rad } else { 0.0 };
                let along = self.rotation * (Quat::from_rotation_y(steer) * Vec3::X);
                let across = Vec3::Y.cross(along);
                let moving = self.velocity_at(spot);
                let (rolls, slides) = (moving.dot(along), moving.dot(across));
                let grip = FRICTION * load * if grass { GRASS_GRIP } else { 1.0 };
                let slip = slides / rolls.abs().max(2.0) / PEAK_SLIP[usize::from(!front)];
                let sideways = -grip * tyre(slip);
                // The engine drives the rear wheels, the brakes hold all four;
                // they get what cornering leaves of the grip.
                let left = (grip * grip - sideways * sideways).max(0.0).sqrt();
                let asked = if self.pull_m_s2 < 0.0 {
                    // Brakes only ever slow the wheel's rolling.
                    self.pull_m_s2 * load / GRAVITY_M_S2 * (rolls / 0.5).clamp(-1.0, 1.0)
                } else if front {
                    0.0
                } else {
                    0.5 * MASS_KG * self.pull_m_s2 * if ask.reverse { -1.0 } else { 1.0 }
                };
                let drag = if grass {
                    GRASS_DRAG * load * (rolls / 0.5).clamp(-1.0, 1.0)
                } else {
                    0.0
                };
                let push = across * sideways + along * (asked.clamp(-left, left) - drag);
                force += push;
                twist += arm.cross(push).y;
                self.slip = self.slip.max(slip.abs());
            }
        }
        let gave = force / MASS_KG;
        // The body leans after the tyres push.
        let follows = (dt_s / 0.05).min(1.0);
        self.gave_m_s2[0] += (gave.dot(self.ahead()) - self.gave_m_s2[0]) * follows;
        self.gave_m_s2[1] += (gave.dot(self.left()) - self.gave_m_s2[1]) * follows;
        self.velocity += gave * dt_s;
        self.turning_rad_s += twist / YAW_INERTIA_KG_M2 * dt_s;
        self.position += self.velocity * dt_s;
        self.rotation =
            (Quat::from_rotation_y(self.turning_rad_s * dt_s) * self.rotation).normalize();
    }

    /// Kinetic energy.
    #[cfg(test)]
    pub(crate) fn energy_j(&self) -> f64 {
        0.5 * MASS_KG * self.velocity.length_squared()
            + 0.5 * YAW_INERTIA_KG_M2 * self.turning_rad_s.powi(2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT_S: f64 = 0.001;

    fn on_the_straight(track: &Track) -> Chassis {
        let (x, z) = track.at(0, 0.0);
        let (ax, az) = track.at(2, 0.0);
        Chassis::parked(Vec3::new(x, 0.0, z), Vec3::new(ax - x, 0.0, az - z))
    }

    #[test]
    fn a_car_brakes_as_hard_as_its_tyres_grip_and_stops() {
        let track = Track::build();
        let mut car = on_the_straight(&track);
        car.velocity = car.ahead() * 30.0;
        let from = car.position;
        for _ in 0..4000 {
            let (near, _) = track.project(car.position.x, car.position.z, 0, 80);
            car.advance(
                &track,
                near,
                Ask {
                    pull_m_s2: -100.0,
                    ..Ask::default()
                },
                DT_S,
            );
        }
        assert!(car.velocity.length() < 0.05, "{}", car.velocity);
        let shortest = 30.0_f64.powi(2) / (2.0 * FRICTION * GRAVITY_M_S2);
        let took = (car.position - from).length();
        assert!((shortest..shortest + 4.0).contains(&took), "{took}");
    }

    #[test]
    fn a_car_that_slides_sideways_loses_speed_by_friction() {
        let track = Track::build();
        let mut car = on_the_straight(&track);
        car.velocity = car.ahead() * 20.0;
        car.rotation = Quat::from_rotation_y(1.5) * car.rotation;
        let mut before = car.energy_j();
        for _ in 0..500 {
            let (near, _) = track.project(car.position.x, car.position.z, 0, 80);
            car.advance(&track, near, Ask::default(), DT_S);
            assert!(car.energy_j() <= before + 1.0e-6);
            before = car.energy_j();
        }
        let slowed = 20.0 - car.velocity.length();
        assert!(
            (3.0..0.5 * FRICTION * GRAVITY_M_S2 + 0.1).contains(&slowed),
            "{slowed}"
        );
    }
}
