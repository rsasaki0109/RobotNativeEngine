//! The rubber finger pads' static friction.
//!
//! The solver's Coulomb friction only drives the sliding speed towards zero, so under a steady
//! load, or the shaking of a long drive, a held object creeps through the fingers a fraction of
//! a millimetre at a time. A real pad does not: it shears a little and pulls back. So the finger
//! colliders have no solver friction, and this is the friction instead: a spring and damper
//! between the hand and what both fingers squeeze, along the pads only. Past [`SHEAR_M`] the
//! pad's grip point slides along, which limits the pull to about 10 N for a 100 g cube: an
//! object that catches on something still comes out, and one that is not squeezed is not held
//! at all. The limit goes with the object's mass, not with how hard the fingers squeeze.

use crate::physics::Physics;
use crate::robot::Robot;
use rapier3d::prelude::*;

/// The spring's natural frequency with the held object on it, rad/s (critically damped).
const FREQUENCY: f32 = 80.0;
/// How far a pad shears, and twists about the closing direction, before it slides.
const SHEAR_M: f32 = 0.015;
const TWIST_RAD: f32 = 0.4;

/// What the pads hold, and where in the hand they gripped it.
#[derive(Default)]
pub struct Pads {
    grip: Option<(RigidBodyHandle, Isometry<Real>)>,
}

impl Pads {
    /// Applies the pads' forces for the next step; `items` is what can be held.
    pub fn update(
        &mut self,
        physics: &mut Physics,
        robot: &Robot,
        items: impl Iterator<Item = RigidBodyHandle>,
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
            .then(|| items.into_iter().find(|&i| robot.squeezes(physics, i)))
            .flatten();
        let Some(item) = held else {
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
        let mut shear = now.translation.vector - grip.translation.vector;
        shear.y = 0.0;
        let slid = shear.norm();
        if slid > SHEAR_M {
            grip.translation.vector += shear * (1.0 - SHEAR_M / slid);
            shear *= SHEAR_M / slid;
        }
        let turn = now.rotation * grip.rotation.inverse();
        let mut twist = turn.scaled_axis().y;
        if twist.abs() > TWIST_RAD {
            let over = twist - TWIST_RAD.copysign(twist);
            grip.rotation = Rotation::new(Vector::y() * over) * grip.rotation;
            twist -= over;
        }

        let body = &physics.bodies[item];
        let centre = *body.center_of_mass();
        let mut speed = at.rotation.inverse_transform_vector(
            &(body.linvel() - physics.bodies[hand].velocity_at_point(&centre)),
        );
        speed.y = 0.0;
        let spin = at
            .rotation
            .inverse_transform_vector(&(body.angvel() - physics.bodies[hand].angvel()))
            .y;
        let mass = body.mass();
        let inertia = body
            .mass_properties()
            .local_mprops
            .principal_inertia()
            .max();
        let force =
            at.rotation * (-(shear * FREQUENCY * FREQUENCY + speed * (2.0 * FREQUENCY)) * mass);
        let torque = at.rotation
            * (Vector::y() * (-(twist * FREQUENCY * FREQUENCY + spin * 2.0 * FREQUENCY) * inertia));
        let body = &mut physics.bodies[item];
        body.add_force(force, true);
        body.add_torque(torque, true);
        let body = &mut physics.bodies[hand];
        body.add_force_at_point(-force, centre, true);
        body.add_torque(-torque, true);
        self.grip = Some((item, grip));
    }
}
