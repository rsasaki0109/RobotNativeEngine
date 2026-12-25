//! Steps a run manifest the way `rne-asset run` does, one step at a time.

use crate::{
    apply_replay_action, build_episode_setup, interpolate_joint_positions, manifest_action,
    EpisodeSetup,
};
use anyhow::{ensure, Context as _, Result};
use rne_assets::{load_run_manifest, RunControllerKind, RunManifest};
use rne_core::{SimDuration, SimTime};
use rne_log::ReplayAction;
use rne_math::{Hertz, Quat, Vec3};
use rne_physics::{PrismaticJointDesc, RevoluteJointDesc};
use rne_robot::{
    apply_actuator_commands, differential_drive_kinematics, sync_all_joint_motors_from_actuators,
    ActuatorCommandBuffer, Joint,
};
use rne_world::world_transform_of;
use std::path::{Path, PathBuf};

/// A run in progress.
pub(super) struct RunStepper {
    pub(super) setup: EpisodeSetup,
    pub(super) manifest: RunManifest,
    pub(super) scene: PathBuf,
    action: ReplayAction,
    commands: ActuatorCommandBuffer,
    dt: SimDuration,
    sim_time: SimTime,
}

impl RunStepper {
    pub(super) fn new(path: &Path) -> Result<Self> {
        let manifest = load_run_manifest(path)
            .with_context(|| format!("load run manifest {}", path.display()))?;
        ensure!(
            manifest.scenario.is_none() && manifest.controller.kind != RunControllerKind::Plugin,
            "only runs with a built-in controller are supported here; use `rne-asset run` for \
             plugin and scenario runs"
        );
        let scene = manifest.resolve_scene_path(path);
        let setup = build_episode_setup(&scene, manifest.seed, manifest.physics.backend)?;
        let (action, _) = manifest_action(&manifest);
        Ok(Self {
            setup,
            scene,
            action,
            commands: ActuatorCommandBuffer::new(),
            dt: SimDuration::from_hertz(Hertz::new(manifest.clock.hz)),
            sim_time: SimTime::ZERO,
            manifest,
        })
    }

    pub(super) fn time_s(&self) -> f64 {
        self.sim_time.as_seconds().value()
    }

    /// Applies the controller's action and advances the physics one step.
    pub(super) fn step(&mut self) -> Result<ReplayAction> {
        let action = if self.manifest.controller.kind == RunControllerKind::JointTrajectory {
            interpolate_joint_positions(&self.manifest.controller.joint_trajectories, self.time_s())
        } else {
            self.action.clone()
        };
        let setup = &mut self.setup;
        apply_replay_action(
            &setup.world,
            &mut self.commands,
            &setup.drives,
            &action,
            self.sim_time,
        )?;
        apply_actuator_commands(&mut setup.world, &mut self.commands);
        sync_all_joint_motors_from_actuators(&mut setup.world);
        differential_drive_kinematics(&mut setup.world, &setup.drives, self.dt);
        setup
            .backend
            .step(&mut setup.world, setup.physics_world, self.dt)
            .map_err(|error| anyhow::anyhow!("physics step: {error}"))?;
        setup.sync_sensor_mounts();
        self.sim_time = self.sim_time + self.dt;
        Ok(action)
    }

    /// How far each commanded joint's bodies are from the commanded position.
    ///
    /// `Joint::position` echoes position commands, so the physical coordinate
    /// comes from the poses of the two links the joint connects.
    pub(super) fn tracking_errors(&self, action: &ReplayAction) -> Vec<(String, f64)> {
        let ReplayAction::JointPositions { samples } = action else {
            return Vec::new();
        };
        let mut errors = Vec::new();
        for sample in samples {
            let joints = crate::named_joint_entities(&self.setup.world, &sample.joint);
            for entity in joints.unwrap_or_default() {
                if let Some(error) = self.position_error(entity, sample.position_rad) {
                    errors.push((sample.joint.clone(), error));
                }
            }
        }
        errors
    }

    fn position_error(&self, joint: rne_ecs::Entity, target: f64) -> Option<f64> {
        let world = &self.setup.world;
        let joint = world.get::<Joint>(joint)?;
        let parent = world_transform_of(world, joint.parent_link);
        let child = world_transform_of(world, joint.child_link);
        if let Some(desc) = world.get::<RevoluteJointDesc>(joint.child_link) {
            let relative = desc.relative_rotation.inverse()
                * parent.rotation.inverse()
                * child.rotation
                * Quat::from_axis_angle(desc.axis, -target);
            let sine = Vec3::new(relative.x, relative.y, relative.z).dot(desc.axis);
            let error = 2.0 * sine.atan2(relative.w);
            // Quaternions cover rotations twice; take the short way round.
            let wrapped = error - std::f64::consts::TAU * (error / std::f64::consts::TAU).round();
            return Some(wrapped.abs());
        }
        let desc = world.get::<PrismaticJointDesc>(joint.child_link)?;
        let offset = parent.rotation.inverse() * (child.translation - parent.translation)
            - desc.anchor_parent_m;
        Some((offset.dot(desc.relative_rotation * desc.axis) - target).abs())
    }
}
