//! Steps a run manifest the way `rne-asset run` does, or a recording from
//! `rne_ai::SceneSim`, one step at a time.

use crate::{
    apply_replay_action, build_episode_setup, interpolate_joint_positions, manifest_action,
    robot_named_joint_entity, EpisodeSetup,
};
use anyhow::{ensure, Context as _, Result};
use rne_ai::SceneRecording;
use rne_assets::{load_run_manifest, RunControllerKind, RunManifest, RunPhysicsBackend};
use rne_core::{SimDuration, SimTime};
use rne_log::ReplayAction;
use rne_math::{Hertz, Quat, Vec3};
use rne_physics::{PrismaticJointDesc, RevoluteJointDesc};
use rne_robot::{
    apply_actuator_commands, differential_drive_kinematics, sync_all_joint_motors_from_actuators,
    ActuatorCommandBuffer, Joint, Robot,
};
use rne_world::world_transform_of;
use std::path::{Path, PathBuf};

/// Something that moves a scene, step by step.
pub(super) trait Motion {
    fn setup(&self) -> &EpisodeSetup;
    fn time_s(&self) -> f64;
    /// Advances one step, or returns false when the motion is over.
    fn advance(&mut self) -> Result<bool>;
}

/// Applies the commands given so far and advances physics and sensors one step.
fn step_setup(
    setup: &mut EpisodeSetup,
    commands: &mut ActuatorCommandBuffer,
    dt: SimDuration,
) -> Result<()> {
    apply_actuator_commands(&mut setup.world, commands);
    sync_all_joint_motors_from_actuators(&mut setup.world);
    differential_drive_kinematics(&mut setup.world, &setup.drives, dt);
    setup
        .backend
        .step(&mut setup.world, setup.physics_world, dt)
        .map_err(|error| anyhow::anyhow!("physics step: {error}"))?;
    setup.sync_sensor_mounts();
    Ok(())
}

/// A recording being simulated again.
pub(super) struct RecordingStepper {
    setup: EpisodeSetup,
    pub(super) recording: SceneRecording,
    commands: ActuatorCommandBuffer,
    next_command: usize,
    step: u64,
    dt: SimDuration,
    sim_time: SimTime,
}

impl RecordingStepper {
    pub(super) fn new(path: &Path) -> Result<Self> {
        let recording = SceneRecording::read_json(path)?;
        Ok(Self {
            setup: build_episode_setup(
                &recording.scene,
                Some(recording.seed),
                RunPhysicsBackend::Rapier,
            )?,
            commands: ActuatorCommandBuffer::new(),
            next_command: 0,
            step: 0,
            dt: SimDuration::from_hertz(Hertz::new(recording.step_hz)),
            sim_time: SimTime::ZERO,
            recording,
        })
    }

    /// Largest distance between where a robot is now and where the recorded
    /// episode left it, in metres.
    pub(super) fn end_error_m(&self) -> f64 {
        let world = &self.setup.world;
        let position = |name: &str| {
            let robots = &self.setup.controller_robots;
            let (_, robot) = robots.iter().find(|(robot, _)| robot == name)?;
            let base = world.get::<Robot>(*robot)?.base_link;
            Some(world_transform_of(world, base).translation)
        };
        self.recording
            .end_positions_m
            .iter()
            .map(|(name, end)| {
                position(name).map_or(f64::INFINITY, |now| now.distance(Vec3::from(*end)))
            })
            .fold(0.0, f64::max)
    }
}

impl Motion for RecordingStepper {
    fn setup(&self) -> &EpisodeSetup {
        &self.setup
    }

    fn time_s(&self) -> f64 {
        self.sim_time.as_seconds().value()
    }

    fn advance(&mut self) -> Result<bool> {
        if self.step >= self.recording.steps {
            return Ok(false);
        }
        while let Some(next) = self.recording.commands.get(self.next_command) {
            if next.step > self.step {
                break;
            }
            let joint = robot_named_joint_entity(&self.setup.world, &next.robot, &next.joint)?;
            self.commands
                .push(next.command.for_joint(joint), self.sim_time);
            self.next_command += 1;
        }
        step_setup(&mut self.setup, &mut self.commands, self.dt)?;
        self.step += 1;
        self.sim_time = self.sim_time + self.dt;
        Ok(true)
    }
}

/// A run in progress.
pub(super) struct RunStepper {
    pub(super) setup: EpisodeSetup,
    pub(super) manifest: RunManifest,
    pub(super) scene: PathBuf,
    action: ReplayAction,
    commands: ActuatorCommandBuffer,
    dt: SimDuration,
    sim_time: SimTime,
    step: u64,
}

impl Motion for RunStepper {
    fn setup(&self) -> &EpisodeSetup {
        &self.setup
    }

    fn time_s(&self) -> f64 {
        self.sim_time.as_seconds().value()
    }

    fn advance(&mut self) -> Result<bool> {
        if self.step >= self.manifest.clock.steps {
            return Ok(false);
        }
        self.step()?;
        Ok(true)
    }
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
            step: 0,
            manifest,
        })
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
        step_setup(setup, &mut self.commands, self.dt)?;
        self.step += 1;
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
