//! One car: a rigid body on four sprung wheels, and the driver's hands and
//! feet that hold it on a lane.
//!
//! The road only pushes, along its normal, where a wheel presses on it, and
//! the tyres only grip by slipping: along with the wheel's spin and across
//! with the slip angle, sharing one friction limit that shrinks with load.
//! Nothing ties the car to the road, so it can slide off its edge or drop
//! from a loop.

use crate::course::{Course, Located, WIDTH_M};
use crate::crash::Rigid;
use crate::{demand, Entry, GRAVITY};
use rne_math::{Quat, Vec3};

pub(crate) const PHYSICS_HZ: f64 = 960.0;
const DT_S: f64 = 1.0 / PHYSICS_HZ;
const MASS_KG: f64 = 800.0;
/// About the car's own forward, up and right axes.
const INERTIA_KG_M2: Vec3 = Vec3::new(260.0, 1150.0, 1050.0);
/// The center of mass stands this high at rest, midway between the axles.
pub(crate) const MASS_HEIGHT_M: f64 = 0.32;
pub(crate) const AXLE_M: f64 = 1.35;
pub(crate) const TRACK_HALF_M: f64 = 0.82;
pub(crate) const WHEEL_RADIUS_M: f64 = 0.35;
/// The box that meets other cars, from the wheels' outer faces and the nose to
/// the tail, and its middle from the center of mass.
const HULL_HALF_M: Vec3 = Vec3::new(2.3, 0.3, 0.97);
const HULL_MIDDLE_M: Vec3 = Vec3::new(0.0, 0.10, 0.0);
const WHEEL_INERTIA_KG_M2: f64 = 1.3;
/// Each corner's spring and damper, and the stop it meets when pressed far.
const SPRING_N_M: f64 = 170.0e3;
const DAMPER_N_S_M: f64 = 6.0e3;
const STOP_AT_M: f64 = 0.07;
const STOP_N_M: f64 = 1.2e6;
/// Slip ratio and tangent of the slip angle at which a tyre grips most.
const PEAK_SLIP: [f64; 2] = [0.10, 0.12];
/// Shape of the tyre's force over slip: `sin(C atan(B slip))`, one at its peak.
const TYRE_C: f64 = 1.5;
const TYRE_B: f64 = 1.732_050_8;
/// Grip lost with each doubling of the load over a quarter of the weight.
const LOAD_LOSS: f64 = 0.05;
/// Downforce and drag as accelerations per speed squared.
pub(crate) const DOWNFORCE_PER_M: f64 = 0.0036;
pub(crate) const DRAG_PER_M: f64 = 0.0011;
/// The driver asks no more than this share of the tyres.
const GRIP_USED: f64 = 0.9;
/// How fast the feet change what the car pulls with, as acceleration.
const PEDAL_M_S3: f64 = 120.0;
const STEER_LIMIT_RAD: f64 = 0.4;
/// Correction toward the lane, as acceleration.
pub(crate) const SIDEWAYS_LIMIT_M_S2: f64 = 16.0;

/// One wheel as measured in a step.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Wheel {
    /// Spin forward, in rad/s, and the angle turned.
    pub(crate) spin_rad_s: f64,
    pub(crate) turned_rad: f64,
    /// How far its spring is pressed.
    pub(crate) pressed_m: f64,
    pub(crate) load_n: f64,
    /// Share of the grip the tyre gives, and its slip over the peak's.
    pub(crate) slip: f64,
}

/// A car's motion in the world.
#[derive(Clone, Debug)]
pub(crate) struct Chassis {
    pub(crate) body: Rigid,
    /// Front left, front right, rear left, rear right.
    pub(crate) wheels: [Wheel; 4],
    pub(crate) steer_rad: f64,
    /// Force asked of the engine or the brakes.
    pull_n: f64,
}

/// What the driver wants in this step.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Intent {
    /// Rate across the road.
    pub(crate) sideways_m_s: f64,
    /// Course speed.
    pub(crate) speed_m_s: f64,
}

/// Where a car is on the course.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Place {
    pub(crate) located: Located,
    /// Rates along the course and across it.
    pub(crate) s_rate: f64,
    pub(crate) offset_rate: f64,
}

/// How the tyres' force grows with slip, one at the peak's slip.
fn tyre(slip: f64) -> f64 {
    (TYRE_C * (TYRE_B * slip).atan()).sin()
}

/// The slip that gives a share of the grip.
fn slip_for(share: f64) -> f64 {
    let slip = (share.abs().min(0.97).asin() / TYRE_C).tan() / TYRE_B;
    slip.copysign(share)
}

/// Friction at a load.
fn friction(grip: f64, load_n: f64) -> f64 {
    let quarter = 0.25 * MASS_KG * 9.81;
    grip * (1.0 - LOAD_LOSS * (load_n / quarter).max(0.5).log2())
}

fn mount(index: usize) -> Vec3 {
    let ahead = if index < 2 { AXLE_M } else { -AXLE_M };
    let side = if index.is_multiple_of(2) { -1.0 } else { 1.0 };
    // High in the body; at rest the road is `RIDE_M` below.
    Vec3::new(ahead, 0.3, side * TRACK_HALF_M)
}

/// From a mount to the road with the spring just touching: at rest the
/// springs hold the weight.
fn ride_m() -> f64 {
    0.3 + MASS_HEIGHT_M + 0.25 * MASS_KG * 9.81 / SPRING_N_M
}

impl Chassis {
    /// At rest on the course.
    pub(crate) fn parked(course: &Course, s_m: f64, offset_m: f64) -> Self {
        let sample = course.at(s_m);
        let surface = sample.surface(offset_m);
        Self {
            body: Rigid {
                position: sample.point(offset_m) + surface.up * MASS_HEIGHT_M,
                rotation: Quat::from_mat3(&rne_math::Mat3::from_cols(
                    surface.along,
                    surface.up,
                    surface.along.cross(surface.up),
                )),
                velocity: Vec3::ZERO,
                omega: Vec3::ZERO,
                mass_kg: MASS_KG,
                inertia_kg_m2: INERTIA_KG_M2,
                half_m: HULL_HALF_M,
                middle_m: HULL_MIDDLE_M,
            },
            wheels: [Wheel::default(); 4],
            steer_rad: 0.0,
            pull_n: 0.0,
        }
    }

    pub(crate) fn place(&self, course: &Course, near_m: f64) -> Place {
        let located = course.locate(self.body.position, near_m);
        let surface = located.sample.surface(located.offset_m);
        Place {
            located,
            s_rate: self.body.velocity.dot(surface.along) / surface.stretch,
            offset_rate: self.body.velocity.dot(located.sample.right),
        }
    }

    /// Total load of the road on the tyres.
    pub(crate) fn load_n(&self) -> f64 {
        self.wheels.iter().map(|wheel| wheel.load_n).sum()
    }

    /// Load as acceleration.
    pub(crate) fn load_m_s2(&self) -> f64 {
        self.load_n() / MASS_KG
    }

    /// Angle between where the car points and where it goes.
    pub(crate) fn drift_rad(&self) -> f64 {
        let across = self.body.velocity.dot(self.body.rotation * Vec3::Z);
        across.atan2(
            self.body
                .velocity
                .dot(self.body.rotation * Vec3::X)
                .max(3.0),
        )
    }

    /// Drives one physics step; returns whether the brakes are on.
    pub(crate) fn step(
        &mut self,
        course: &Course,
        entry: &Entry,
        place: &Place,
        intent: Intent,
    ) -> bool {
        let steer = self.steer(course, entry, place, intent);
        // The hands turn the wheel no faster than this.
        self.steer_rad += (steer - self.steer_rad).clamp(-6.0 * DT_S, 6.0 * DT_S);
        let most = MASS_KG * PEDAL_M_S3 * DT_S;
        let wanted = self.pedals(course, entry, place, intent);
        self.pull_n += (wanted - self.pull_n).clamp(-most, most);
        self.advance(course, entry, place.located.s_m, self.pull_n);
        self.pull_n < -0.2 * 9.81 * MASS_KG
    }

    /// The tyres' force sideways that holds the lane.
    fn sideways_n(&self, course: &Course, entry: &Entry, place: &Place, intent: Intent) -> f64 {
        let Located { s_m, offset_m, .. } = place.located;
        let need = demand(course, s_m, offset_m, place.s_rate, place.offset_rate);
        let correction = (6.0 * (intent.sideways_m_s - place.offset_rate))
            .clamp(-SIDEWAYS_LIMIT_M_S2, SIDEWAYS_LIMIT_M_S2);
        let most = GRIP_USED * friction(entry.grip, 0.25 * self.load_n()) * self.load_n();
        (MASS_KG * (need.sideways + correction)).clamp(-most, most)
    }

    /// The steering angle, positive to the right: the front tyres' slip that
    /// gives the force across, and the turn that keeps the rear tyres at the
    /// slip their share needs.
    fn steer(&self, course: &Course, entry: &Entry, place: &Place, intent: Intent) -> f64 {
        let force = self.sideways_n(course, entry, place, intent);
        let (ahead, up) = (self.body.rotation * Vec3::X, self.body.rotation * Vec3::Y);
        let right = self.body.rotation * Vec3::Z;
        let axle = |first: usize| {
            let load = self.wheels[first].load_n + self.wheels[first + 1].load_n;
            friction(entry.grip, 0.5 * load) * load.max(500.0)
        };
        // Which way the road moves under an axle, off the car's own way.
        let drift = |x: f64| {
            let at = ahead * x - up * MASS_HEIGHT_M;
            let moving = self.body.velocity + self.body.omega.cross(at);
            moving.dot(right).atan2(moving.dot(ahead).max(3.0))
        };
        let road_turn = -place.located.sample.yaw * place.s_rate;
        let turning = -self.body.omega.dot(up);
        let rear_slip = PEAK_SLIP[1] * slip_for(0.5 * force / axle(2));
        let spin_up = 90.0 * (drift(-AXLE_M) + rear_slip) + 18.0 * (road_turn - turning);
        let front = 0.5 * force + INERTIA_KG_M2.y * spin_up / (2.0 * AXLE_M);
        let slip = PEAK_SLIP[1] * slip_for(front / axle(0));
        (drift(AXLE_M) + slip).clamp(-STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    }

    /// Force the driver asks of the engine or the brakes, along the car.
    fn pedals(&self, course: &Course, entry: &Entry, place: &Place, intent: Intent) -> f64 {
        let surface = place.located.sample.surface(place.located.offset_m);
        let speed = place.s_rate * surface.stretch;
        let load = self.load_n();
        let grip = GRIP_USED * friction(entry.grip, 0.25 * load) * load;
        let sideways = self.sideways_n(course, entry, place, intent);
        let left = (grip * grip - sideways * sideways).max(0.0).sqrt();
        let engine = MASS_KG * entry.power_w_per_kg / speed.max(8.0);
        let resist = DRAG_PER_M * speed * speed - GRAVITY.dot(surface.along);
        let wanted = MASS_KG * (5.0 * (intent.speed_m_s - place.s_rate) + resist);
        wanted.clamp(-left, left.min(engine))
    }

    /// Moves the car by one step under gravity, air, springs and tyres.
    fn advance(&mut self, course: &Course, entry: &Entry, near_m: f64, pull_n: f64) {
        let (ahead, up) = (self.body.rotation * Vec3::X, self.body.rotation * Vec3::Y);
        let speed = self.body.velocity.length();
        let mut force = GRAVITY * MASS_KG
            - self.body.velocity * (DRAG_PER_M * speed * MASS_KG)
            - up * (DOWNFORCE_PER_M * speed * speed * MASS_KG);
        let mut torque = Vec3::ZERO;
        let total = self.load_n().max(1.0);
        for index in 0..4 {
            let mut wheel = self.wheels[index];
            // All four wheels drive and brake, by the load they carried.
            let share = wheel.load_n / total;
            let arm = self.body.rotation * mount(index);
            let from = self.body.position + arm;
            let road = course.locate(from, near_m + arm.dot(ahead));
            let surface = road.sample.surface(road.offset_m);
            let facing = up.dot(surface.up);
            let height = road.height_m * road.sample.normal.dot(surface.up);
            let pressed = ride_m() - height / facing.max(0.3);
            let on_road = road.offset_m.abs() < 0.5 * WIDTH_M && facing > 0.3 && height > 0.0;
            let (mut grip_n, mut stiff) = (0.0, 0.0);
            wheel.load_n = 0.0;
            wheel.slip = 0.0;
            wheel.pressed_m = pressed.max(-0.06);
            if on_road && pressed > 0.0 {
                let at = arm - up * (ride_m() - pressed);
                let moving = self.body.velocity + self.body.omega.cross(at);
                let stop = STOP_N_M * (pressed - STOP_AT_M).max(0.0);
                let load =
                    (SPRING_N_M * pressed + stop - DAMPER_N_S_M * moving.dot(surface.up)).max(0.0);
                let steer = if index < 2 { self.steer_rad } else { 0.0 };
                let faces = self.body.rotation * (Quat::from_rotation_y(-steer) * Vec3::X);
                let along = (faces - surface.up * faces.dot(surface.up)).normalize();
                let across = along.cross(surface.up);
                let (rolls, slides) = (moving.dot(along), moving.dot(across));
                let pace = rolls.abs().max(2.0);
                let slip = [
                    (wheel.spin_rad_s * WHEEL_RADIUS_M - rolls) / pace / PEAK_SLIP[0],
                    slides / pace / PEAK_SLIP[1],
                ];
                let size = slip[0].hypot(slip[1]).max(1.0e-9);
                let most = friction(entry.grip, load) * load;
                let gives = most * tyre(size) / size;
                grip_n = gives * slip[0];
                stiff = gives * WHEEL_RADIUS_M / pace / PEAK_SLIP[0];
                let push = surface.up * load + along * grip_n - across * (gives * slip[1]);
                force += push;
                torque += at.cross(push);
                wheel.load_n = load;
                wheel.slip = size;
            }
            // The tyre holds a rolling wheel's spin so stiffly that the step
            // takes that part implicitly.
            let drive = pull_n * share * WHEEL_RADIUS_M;
            let spin_up = (drive - grip_n * WHEEL_RADIUS_M) / WHEEL_INERTIA_KG_M2;
            let held = 1.0 + DT_S * stiff * WHEEL_RADIUS_M / WHEEL_INERTIA_KG_M2;
            wheel.spin_rad_s += spin_up * DT_S / held;
            wheel.turned_rad = (wheel.turned_rad + wheel.spin_rad_s * DT_S) % std::f64::consts::TAU;
            self.wheels[index] = wheel;
        }
        self.body.advance(force, torque, DT_S);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_slip_for_a_share_of_the_grip_gives_that_share() {
        for share in [-0.9, -0.3, 0.0, 0.5, 0.95] {
            assert!((tyre(slip_for(share)) - share).abs() < 1.0e-9, "{share}");
        }
        assert!((tyre(1.0) - 1.0).abs() < 1.0e-6);
        assert!(tyre(4.0) < 0.95, "a sliding tyre grips less");
    }

    /// Without speed nothing holds a car to the top of a loop.
    #[test]
    fn a_car_at_rest_drops_from_the_top_of_the_loop() {
        let course = Course::build();
        let section = course.sections[0];
        let top = 0.5 * (section.from_m + section.to_m);
        assert!(course.at(top).normal.y < -0.9);
        let mut car = Chassis::parked(&course, top, 0.0);
        let from = car.body.position.y;
        for _ in 0..PHYSICS_HZ as usize {
            car.advance(&course, &crate::ENTRIES[0], top, 0.0);
        }
        // Free fall from the push of the springs it was parked on.
        let fell = from - car.body.position.y;
        assert!((4.9..7.0).contains(&fell), "{fell}");
    }

    #[test]
    fn a_parked_car_stays_put_with_its_weight_on_four_wheels() {
        let course = Course::build();
        let mut car = Chassis::parked(&course, 40.0, 2.0);
        let from = car.body.position;
        for _ in 0..PHYSICS_HZ as usize {
            car.advance(&course, &crate::ENTRIES[0], 40.0, 0.0);
        }
        assert!((car.load_m_s2() - 9.81).abs() < 0.05, "{}", car.load_m_s2());
        assert!((car.body.position - from).length() < 0.01);
    }
}
