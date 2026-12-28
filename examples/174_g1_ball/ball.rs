//! The ball: how it rolls, and how the feet on it make it roll.

use g1_parkour::plant::Plant;
use rne_ecs::Entity;
use rne_math::{Mat3, Vec3};
use rne_physics::RigidBody;

/// A 65 cm exercise ball.
pub(crate) const RADIUS_M: f64 = 0.325;
pub(crate) const MASS_KG: f64 = 1.5;
/// Of a solid ball, as the simulation has it.
const INERTIA_KG_M2: f64 = 0.4 * MASS_KG * RADIUS_M * RADIUS_M;
pub(crate) const NAME: &str = "ball";

/// The ball as it rolls now.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Ball {
    pub(crate) middle: Vec3,
    pub(crate) velocity: Vec3,
    pub(crate) spin: Vec3,
}

/// `skew(a) * b = a x b`.
fn skew(a: Vec3) -> Mat3 {
    Mat3::from_cols(a.cross(Vec3::X), a.cross(Vec3::Y), a.cross(Vec3::Z))
}

impl Ball {
    pub(crate) fn see(plant: &Plant, entity: Entity) -> Self {
        let body = plant.sim.world().get::<RigidBody>(entity).expect("ball");
        let pose = plant.sim.named_transform(NAME).expect("ball");
        Self {
            middle: pose.translation,
            velocity: body.linear_velocity_m_s,
            spin: body.angular_velocity_rad_s,
        }
    }

    /// Velocity of the ball's skin at a place on it.
    pub(crate) fn skin_velocity(&self, at: Vec3) -> Vec3 {
        self.velocity + self.spin.cross(at - self.middle)
    }

    /// Acceleration of the skin at a place, while the ball rolls on evenly.
    pub(crate) fn skin_drift(&self, at: Vec3) -> Vec3 {
        self.spin.cross(self.spin.cross(at - self.middle))
    }

    /// Where it touches the floor.
    fn foot(&self) -> Vec3 {
        self.middle - Vec3::Y * RADIUS_M
    }

    /// How fast the ball begins to spin for its moment about where it touches
    /// the floor: it rolls there without slipping, and does not pivot.
    fn easing() -> Mat3 {
        let roll = 1.0 / (INERTIA_KG_M2 + MASS_KG * RADIUS_M * RADIUS_M);
        Mat3::from_diagonal(Vec3::new(roll, 0.0, roll))
    }

    /// What a force on the robot at place `from` does to the skin at `at`.
    pub(crate) fn mobility(&self, at: Vec3, from: Vec3) -> Mat3 {
        skew(at - self.foot()) * Self::easing() * skew(from - self.foot())
    }

    /// What a force on the robot at place `from` does to the ball's middle.
    pub(crate) fn push(&self, from: Vec3) -> Mat3 {
        self.mobility(self.middle, from)
    }
}

/// The floor's hold on the ball against pivoting. A ball that a robot stands on
/// is flat below, and rubs there over a patch; the simulated one touches the
/// floor in a point. The patch gives way like a spring, and slips when that is
/// too much for it.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Patch {
    wound_rad: f64,
}

impl Patch {
    const STIFFNESS_NM_RAD: f64 = 400.0;
    const DAMPING_NM_S: f64 = 5.0;
    /// Two thirds of friction 0.6 times the robot's weight times the radius,
    /// 7.5 cm, of the patch of a ball that is pressed in by a centimeter.
    pub(crate) const MOST_NM: f64 = 10.0;

    /// Moment on the ball about the vertical after another `seconds`.
    pub(crate) fn hold(&mut self, spin_rad_s: f64, seconds: f64) -> f64 {
        let limit = Self::MOST_NM / Self::STIFFNESS_NM_RAD;
        self.wound_rad = (self.wound_rad + spin_rad_s * seconds).clamp(-limit, limit);
        let moment = -Self::STIFFNESS_NM_RAD * self.wound_rad - Self::DAMPING_NM_S * spin_rad_s;
        moment.clamp(-Self::MOST_NM, Self::MOST_NM)
    }
}
