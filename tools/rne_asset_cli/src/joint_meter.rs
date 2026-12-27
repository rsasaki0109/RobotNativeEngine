//! Measures joints for controllers.
//!
//! `Joint::position` and `Joint::velocity` hold what was commanded, which is
//! not what a feedback controller needs to see.

use crate::{EpisodeSetup, RunnerBackend};
use rne_ecs::{Entity, World};
use rne_math::{Quat, Vec3};
use rne_physics::{PrismaticJointDesc, RevoluteJointDesc};
use rne_robot::{Joint, JointKind};
use rne_world::world_transform_of;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

/// Position (rad or m) and velocity (rad/s or m/s) of every joint that moves.
///
/// Angles keep counting past a full turn, so one meter must see every step of
/// an episode, and a new episode needs a new meter.
#[derive(Default)]
pub(crate) struct JointMeter {
    states: BTreeMap<Entity, (f64, f64)>,
}

impl JointMeter {
    /// Measures the joints as they are now, `dt_s` after the last time.
    pub(crate) fn measure(&mut self, setup: &EpisodeSetup, dt_s: f64) {
        let world = &setup.world;
        for entity in world.iter_entities().map(|entity| entity.id()) {
            let Some(joint) = world.get::<Joint>(entity) else {
                continue;
            };
            let last = self.states.get(&entity).copied();
            let solved = match &setup.backend {
                RunnerBackend::Rapier(backend) => {
                    backend.multibody_joint_state(setup.physics_world, joint.child_link)
                }
                RunnerBackend::Analytic(_) => None,
            };
            let measured = solved
                .map(|(position, velocity)| (position, Some(velocity)))
                .or_else(|| joint_coordinate(world, joint).map(|position| (position, None)));
            let Some((mut position, velocity)) = measured else {
                continue;
            };
            if joint.kind != JointKind::Prismatic {
                // Measured angles lie within one turn; continue from the last one.
                let last = last.map_or(0.0, |(position, _)| position);
                position += TAU * ((last - position) / TAU).round();
            }
            let velocity =
                velocity.unwrap_or_else(|| last.map_or(0.0, |(last, _)| (position - last) / dt_s));
            self.states.insert(entity, (position, velocity));
        }
    }

    /// The joint's position and velocity, or `None` when it cannot be measured.
    pub(crate) fn state(&self, joint: Entity) -> Option<(f64, f64)> {
        self.states.get(&joint).copied()
    }
}

/// Where a joint is, from the poses of the two links it connects. Angles lie
/// within half a turn of zero.
pub(crate) fn joint_coordinate(world: &World, joint: &Joint) -> Option<f64> {
    let parent = world_transform_of(world, joint.parent_link);
    let child = world_transform_of(world, joint.child_link);
    if let Some(desc) = world.get::<RevoluteJointDesc>(joint.child_link) {
        let relative: Quat =
            desc.relative_rotation.inverse() * parent.rotation.inverse() * child.rotation;
        let sine = Vec3::new(relative.x, relative.y, relative.z).dot(desc.axis);
        let angle = 2.0 * sine.atan2(relative.w);
        // Quaternions cover rotations twice; take the short way round.
        return Some(angle - TAU * (angle / TAU).round());
    }
    let desc = world.get::<PrismaticJointDesc>(joint.child_link)?;
    let offset =
        parent.rotation.inverse() * (child.translation - parent.translation) - desc.anchor_parent_m;
    Some(offset.dot(desc.relative_rotation * desc.axis))
}
