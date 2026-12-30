//! The rubber finger pads' static friction.
//!
//! The solver's Coulomb friction only drives the sliding speed towards zero, so under a steady
//! load, or the shaking of a long drive, a held object creeps through the fingers a fraction of
//! a millimetre at a time. A real pad does not: it shears a little and pulls back. So the finger
//! colliders have no solver friction, and this is the friction instead: a spring and damper
//! between the hand and what both fingers squeeze, along the pads, and against its turning
//! there or rolling between them. Past [`SHEAR_M`] the pad's grip point slides along, which
//! limits the pull to about 10 N for a 100 g cube: an object that catches on something still
//! comes out, and one that is not squeezed is not held at all. Nor do the pads hold more than
//! their friction on it: what is heavy or smooth slides through fingers that squeeze too little.
//!
//! The pads also feel: how hard what they hold pulls along them, and whether it slides, as
//! tactile fingertips do. [`Feel`] squeezes by that: no harder than needed, which is what keeps a
//! paper cup whole and a full bottle in the hand.

use crate::physics::Physics;
use crate::robot::{Robot, MIN_GRIP_N, STALL_N};
use rapier3d::prelude::*;

/// The spring's natural frequency with the held object on it, rad/s (critically damped).
const FREQUENCY: f32 = 80.0;
/// How far a pad shears, and lets what it holds turn, before it slides.
const SHEAR_M: f32 = 0.015;
const TWIST_RAD: f32 = 0.4;
/// The radius of the patch a pad touches with, for the turning its friction holds.
const PATCH_M: f32 = 0.012;

/// [`Feel`] takes the friction for this at first, and squeezes this much more than it needs.
const GRIP_GUESS: f32 = 0.5;
const GRIP_SPARE: f32 = 1.5;
/// A slide of more than this in one step, in metres, lowers its guess to this share, down to the
/// least.
const SLIDES_M: f32 = 2.0e-5;
const GRIP_LOWER: f32 = 0.98;
const LEAST_GRIP: f32 = 0.15;
/// It eases off by this share a second.
const EASE_PER_S: f32 = 1.0;
/// And tightens by no more than this, N/s: a jerk of the arm is over before that crushes anything.
const TIGHTEN_N_PER_S: f32 = 40.0;
/// The first touch, N.
pub const TOUCH_N: f32 = 5.0;

/// How hard to squeeze, by what the pads feel.
#[derive(Clone, Copy, Debug)]
pub struct Feel {
    grip: f32,
    force: f32,
}

impl Default for Feel {
    fn default() -> Self {
        Self {
            grip: GRIP_GUESS,
            force: TOUCH_N,
        }
    }
}

impl Feel {
    /// The force each finger should squeeze with after a step of `dt` seconds, N.
    /// Until it is to be `lifted`, what the pads feel is the hand settling on something that still
    /// stands, and no reason to squeeze.
    pub fn update(&mut self, pads: &Pads, lifted: bool, dt: f32) -> f32 {
        if !lifted {
            return self.force;
        }
        if pads.slid_m > SLIDES_M {
            self.grip = (self.grip * GRIP_LOWER).max(LEAST_GRIP);
        }
        let needed = GRIP_SPARE * pads.pull_n / (2.0 * self.grip);
        let eased = self.force * (1.0 - EASE_PER_S * dt);
        let most = self.force + TIGHTEN_N_PER_S * dt;
        self.force = (needed.max(eased).min(most)).clamp(TOUCH_N.max(MIN_GRIP_N), STALL_N);
        self.force
    }
}

/// What the pads hold, and where in the hand they gripped it.
#[derive(Default)]
pub struct Pads {
    grip: Option<(RigidBodyHandle, Isometry<Real>)>,
    /// What the pads feel: how hard what they hold pulls along them, N, and how far it slid in
    /// the last step.
    pub pull_n: f32,
    pub slid_m: f32,
    /// How much of its weight they carry, N; less than none when they press it down on something.
    pub lift_n: f32,
}

impl Pads {
    /// Applies the pads' forces for the next step; `items` is what can be held, each with the
    /// friction between it and the pads.
    pub fn update(
        &mut self,
        physics: &mut Physics,
        robot: &Robot,
        items: impl Iterator<Item = (RigidBodyHandle, f32)>,
    ) {
        let hand = robot.links[4];
        if let Some((item, _)) = self.grip {
            physics.bodies[item].reset_forces(false);
            physics.bodies[item].reset_torques(false);
            physics.bodies[hand].reset_forces(false);
            physics.bodies[hand].reset_torques(false);
        }
        let held = robot
            .gripper_closed()
            .then(|| items.into_iter().find(|&(i, _)| robot.squeezes(physics, i)))
            .flatten();
        (self.pull_n, self.slid_m, self.lift_n) = (0.0, 0.0, 0.0);
        let Some((item, friction)) = held else {
            self.grip = None;
            return;
        };
        let at = *physics.bodies[hand].position();
        let now = at.inv_mul(physics.bodies[item].position());
        let mut grip = match self.grip {
            Some((body, grip)) if body == item => grip,
            _ => now,
        };

        // Along the pads: the hand's x and z. The fingers hold it across them, along y.
        let mass = physics.bodies[item].mass();
        let most_n = 2.0 * friction * robot.grip_force();
        let most_shear = SHEAR_M.min(most_n / (mass * FREQUENCY * FREQUENCY));
        let mut shear = now.translation.vector - grip.translation.vector;
        shear.y = 0.0;
        let slid = shear.norm();
        if slid > most_shear {
            grip.translation.vector += shear * (1.0 - most_shear / slid);
            shear *= most_shear / slid;
            self.slid_m = slid - most_shear;
        }
        // Turning about the axis across the pads, and rolling between them about those along them.
        // A bottle turns about its length far more easily than end over end.
        let root = physics.bodies[item]
            .mass_properties()
            .effective_world_inv_inertia_sqrt;
        let inertia = [Vector::x(), Vector::y(), Vector::z()]
            .map(|axis| 1.0 / (root * (at.rotation * axis)).norm_squared().max(1.0));
        let half_gap = robot.gripper_gap(physics) / 2.0;
        let turn = (now.rotation * grip.rotation.inverse()).scaled_axis();
        let mut twist = Vector::zeros();
        for (k, arm) in [half_gap, PATCH_M, half_gap].into_iter().enumerate() {
            let most = TWIST_RAD.min(most_n * arm / (inertia[k] * FREQUENCY * FREQUENCY));
            twist[k] = turn[k].clamp(-most, most);
        }
        // What is more than that slides.
        grip.rotation = Rotation::new(-twist) * now.rotation;

        let body = &physics.bodies[item];
        let centre = *body.center_of_mass();
        let mut speed = at.rotation.inverse_transform_vector(
            &(body.linvel() - physics.bodies[hand].velocity_at_point(&centre)),
        );
        speed.y = 0.0;
        let spin = at
            .rotation
            .inverse_transform_vector(&(body.angvel() - physics.bodies[hand].angvel()));
        self.pull_n = shear.norm() * FREQUENCY * FREQUENCY * mass;
        let force =
            at.rotation * (-(shear * FREQUENCY * FREQUENCY + speed * (2.0 * FREQUENCY)) * mass);
        self.lift_n = force.z;
        let hold = -(twist * FREQUENCY * FREQUENCY + spin * (2.0 * FREQUENCY));
        let torque = at.rotation * hold.component_mul(&Vector::from(inertia));
        let body = &mut physics.bodies[item];
        body.add_force(force, true);
        body.add_torque(torque, true);
        let body = &mut physics.bodies[hand];
        body.add_force_at_point(-force, centre, true);
        body.add_torque(-torque, true);
        self.grip = Some((item, grip));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn squeezes_harder_for_what_is_heavy_or_slides_and_eases_off() {
        let pads = |pull_n, slid_m| Pads {
            pull_n,
            slid_m,
            ..Pads::default()
        };
        let after = |pads: Pads, lifted, steps| {
            let mut feel = Feel::default();
            (0..steps).fold(0.0, |_, _| feel.update(&pads, lifted, 0.005))
        };
        // Standing on something, it only touches.
        assert_eq!(after(pads(8.0, 0.0), false, 200), TOUCH_N);
        let light = after(pads(0.2, 0.0), true, 200);
        assert_eq!(light, TOUCH_N);
        let heavy = after(pads(5.0, 0.0), true, 200);
        assert!((heavy - GRIP_SPARE * 5.0 / (2.0 * GRIP_GUESS)).abs() < 0.01);
        let sliding = after(pads(5.0, 1.0e-3), true, 30);
        assert!(sliding > heavy && sliding < STALL_N, "{sliding}");
        // Not all at once, for a jerk.
        assert!(after(pads(40.0, 0.0), true, 1) < TOUCH_N + 0.3);
    }
}
