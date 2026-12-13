//! Headless differential drive simulation.

use crate::action::DiffDriveAction;
use crate::lidar::{
    lidar_mounts_from_spawned, lidar_stream_for_index, sync_lidar_mounts, LidarMount,
};
use crate::mobility_observation::{
    diff_drive_actor_observation, DiffDriveActorObservationError, DiffDriveActorObservationFrame,
    DiffDriveActorStreams,
};
use crate::observation::DiffDriveObservation;
use bevy_ecs::prelude::{Component, Mut};
use rne_assets::{load_and_spawn_scene, load_scene_bundle, mesh_package_roots, AssetError};
use rne_core::{SimDuration, SimTime};
use rne_data::DataBus;
use rne_data::{
    Frame, FramePayload, ImuSample, InMemoryDataBus, JointState, PointCloud, PoseSample, StreamId,
    WheelEncoderSample,
};
use rne_ecs::{spawn_named, Entity, World};
use rne_log::SimulationLog;
use rne_math::{yaw_rad, Hertz, Quat, Vec3};
use rne_physics::{
    Collider, ColliderShape, ContactEvent, JointMotor, PhysicsBackend, PhysicsError,
    PhysicsWorldDesc, RigidBody, RigidBodyType,
};
use rne_physics_rapier::{step_physics, RapierBackend};
use rne_robot::{
    apply_actuator_commands, differential_drive_kinematics, spawn_diff_drive_robot,
    sync_joint_motors_from_actuators, Actuator, ActuatorCommand, ActuatorCommandBuffer,
    ActuatorTarget, ControlMode, DiffDriveComponent, DiffDriveConfig, DiffDriveDriveMode,
    DiffDriveSpawned, Joint, Link,
};
use rne_sensor::{
    sample_sensors, sample_wheel_encoder, ImuSpec, ImuState, LidarSpec, Sensor, SensorKind,
    SensorSampleContext, SensorState, WheelEncoderSpec,
};
use rne_world::{world_transform_of, Transform3, WorldEntity, WorldRandom, WorldRandomSnapshot};
use serde::{Deserialize, Serialize};
use std::any::type_name;
use std::path::{Path, PathBuf};

const IMU_STREAM_BASE: u32 = 100;
const LOCALIZATION_STREAM_BASE: u64 = 300;
const WHEEL_ENCODER_STREAM_BASE: u64 = 400;
/// Bumped to 2 when the IMU error-model state joined the payload.
const DIFF_DRIVE_SIM_SNAPSHOT_VERSION: u32 = 2;

/// Error restoring or creating a differential-drive simulation snapshot.
#[derive(Clone, Debug, PartialEq)]
pub enum DiffDriveSimSnapshotError {
    /// Snapshot was requested while deferred commands are still pending.
    PendingCommands {
        /// Number of pending commands that were not captured.
        pending: usize,
    },
    /// Snapshot payload schema is not supported by this engine.
    UnsupportedSchemaVersion {
        /// Expected snapshot schema version.
        expected: u32,
        /// Actual snapshot schema version.
        actual: u32,
    },
    /// Snapshot references an entity that is not alive in this simulation world.
    MissingEntity {
        /// Missing entity index.
        entity_index: u32,
    },
    /// Snapshot references a component missing from an entity.
    MissingComponent {
        /// Entity index missing the component.
        entity_index: u32,
        /// Component type name.
        component: &'static str,
    },
    /// Physics backend failed while rebuilding from restored ECS state.
    Physics(PhysicsError),
}

/// Local transform snapshot for one entity.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveTransformSnapshot {
    /// Entity index in the simulation world.
    pub entity_index: u32,
    /// Local transform component value.
    pub transform: Transform3,
}

/// Rigid-body velocity snapshot for one entity.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveRigidBodySnapshot {
    /// Entity index in the simulation world.
    pub entity_index: u32,
    /// Linear velocity in meters per second.
    pub linear_velocity_m_s: Vec3,
    /// Angular velocity in radians per second.
    pub angular_velocity_rad_s: Vec3,
}

/// IMU error-model state snapshot for one entity.
///
/// The IMU carries time-correlated bias processes and the previous body velocity, so a
/// restored simulation must resume them or its measurements diverge from the original
/// run.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveImuStateSnapshot {
    /// Entity index in the simulation world.
    pub entity_index: u32,
    /// IMU error-model state component value.
    pub state: ImuState,
}

/// Actuator runtime state snapshot for one entity.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveActuatorSnapshot {
    /// Entity index in the simulation world.
    pub entity_index: u32,
    /// Current actuator control mode.
    pub mode: ControlMode,
    /// Current actuator command target.
    pub target: ActuatorTarget,
}

/// Joint motor runtime state snapshot for one entity.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveJointMotorSnapshot {
    /// Entity index in the simulation world.
    pub entity_index: u32,
    /// Physics joint motor command state.
    pub motor: JointMotor,
}

/// Sensor sampling state snapshot for one entity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct DiffDriveSensorStateSnapshot {
    /// Entity index in the simulation world.
    pub entity_index: u32,
    /// Last published sequence number.
    pub last_sequence: u64,
    /// Simulation ticks of the last sample.
    pub last_sample_ticks: u64,
    /// Total emitted frames.
    pub frame_count: u64,
}

/// Latest typed `DataBus` frame snapshot for one stream.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveFrameSnapshot<T> {
    /// Stream identifier.
    pub stream_id: StreamId,
    /// Source entity index.
    pub entity_index: u32,
    /// Monotonic sequence number within the stream.
    pub sequence: u64,
    /// Simulation time ticks.
    pub sim_ticks: u64,
    /// Capture time ticks.
    pub capture_ticks: u64,
    /// Available time ticks.
    pub available_ticks: u64,
    /// Typed payload.
    pub payload: T,
}

impl<T: FramePayload> DiffDriveFrameSnapshot<T> {
    fn from_frame(frame: Frame<T>) -> Self {
        Self {
            stream_id: frame.stream_id,
            entity_index: frame.entity.index(),
            sequence: frame.sequence,
            sim_ticks: frame.sim_time.ticks(),
            capture_ticks: frame.capture_time.ticks(),
            available_ticks: frame.available_time.ticks(),
            payload: frame.payload,
        }
    }

    fn to_frame(&self) -> Frame<T> {
        Frame {
            stream_id: self.stream_id,
            entity: Entity::from_raw(self.entity_index),
            sequence: self.sequence,
            sim_time: SimTime::from_ticks(self.sim_ticks),
            capture_time: SimTime::from_ticks(self.capture_ticks),
            available_time: SimTime::from_ticks(self.available_ticks),
            payload: self.payload.clone(),
        }
    }
}

/// Completed-tick snapshot of a [`DiffDriveSim`].
///
/// This is intended for restoring a simulation with the same scene topology and
/// stable entity indices. It captures ECS motion state, actuator and motor
/// targets, sensor sequence state, latest `DataBus` sensor frames, world random
/// state, simulation time, and command sequence. It does not capture arbitrary
/// user-added resources.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveSimSnapshot {
    /// Snapshot payload schema version.
    pub schema_version: u32,
    /// Current simulation time in nanosecond ticks.
    pub sim_ticks: u64,
    /// Number of completed simulation steps.
    pub step_count: u64,
    /// Next actuator command sequence number.
    pub command_sequence: u64,
    /// World-level deterministic random state.
    pub world_random: WorldRandomSnapshot,
    /// Local transform components.
    pub transforms: Vec<DiffDriveTransformSnapshot>,
    /// Rigid-body velocity components.
    pub rigid_bodies: Vec<DiffDriveRigidBodySnapshot>,
    /// Actuator command target state.
    pub actuators: Vec<DiffDriveActuatorSnapshot>,
    /// Physics joint motor state.
    pub joint_motors: Vec<DiffDriveJointMotorSnapshot>,
    /// Sensor runtime sequence state.
    pub sensor_states: Vec<DiffDriveSensorStateSnapshot>,
    /// IMU error-model state.
    pub imu_states: Vec<DiffDriveImuStateSnapshot>,
    /// Latest IMU frames by stream.
    pub imu_frames: Vec<DiffDriveFrameSnapshot<ImuSample>>,
    /// Latest `LiDAR` frames by stream.
    pub lidar_frames: Vec<DiffDriveFrameSnapshot<PointCloud>>,
    /// Latest wheel encoder frames by stream.
    pub wheel_encoder_frames: Vec<DiffDriveFrameSnapshot<WheelEncoderSample>>,
}

/// Headless differential drive environment.
pub struct DiffDriveSim {
    scene_path: Option<PathBuf>,
    world_seed: u64,
    world: World,
    backend: RapierBackend,
    physics_world: rne_physics::PhysicsWorldId,
    robots: Vec<DiffDriveSpawned>,
    command_buffer: ActuatorCommandBuffer,
    data_bus: InMemoryDataBus,
    lidar_mounts: Vec<LidarMount>,
    actor_streams: Vec<DiffDriveActorStreams>,
    sim_time: SimTime,
    dt: SimDuration,
    step_count: u64,
    drive_mode: DiffDriveDriveMode,
    mesh_package_roots: Vec<PathBuf>,
}

impl DiffDriveSim {
    /// Creates a new diff drive simulation with a flat ground plane.
    pub fn new() -> Self {
        Self::with_initial_translation(Vec3::new(0.0, 0.25, 0.0))
    }

    /// Creates a simulation with a custom initial robot translation.
    pub fn with_initial_translation(initial_translation_m: Vec3) -> Self {
        let mut world = World::new();
        spawn_ground(&mut world);
        let robot = spawn_diff_drive_robot(
            &mut world,
            &DiffDriveConfig {
                initial_translation_m,
                drive_mode: DiffDriveDriveMode::JointDriven,
                ..DiffDriveConfig::default()
            },
        );
        Self::from_spawned_world(
            world,
            vec![robot],
            None,
            0,
            DiffDriveDriveMode::JointDriven,
            Vec::new(),
            Vec::new(),
        )
    }

    /// Creates a simulation with multiple diff-drive robots on a shared ground plane.
    pub fn with_robot_configs(configs: &[DiffDriveConfig]) -> Self {
        assert!(
            !configs.is_empty(),
            "with_robot_configs requires at least one robot"
        );
        let mut world = World::new();
        spawn_ground(&mut world);
        let robots = configs
            .iter()
            .map(|config| spawn_diff_drive_robot(&mut world, config))
            .collect();
        let drive_mode = configs[0].drive_mode;
        Self::from_spawned_world(world, robots, None, 0, drive_mode, Vec::new(), Vec::new())
    }

    /// Loads a `.rne.scene.toml` file and its referenced robot assets.
    pub fn from_scene_path(scene_path: &Path) -> Result<Self, AssetError> {
        let mut world = World::new();
        let spawned = load_and_spawn_scene(&mut world, scene_path)?;
        let world_seed = world
            .get::<WorldEntity>(spawned.world)
            .map(|world_entity| world_entity.seed)
            .unwrap_or(0);
        let (_, first_robot) = spawned.robots.first().ok_or_else(|| AssetError::Invalid {
            path: scene_path.display().to_string(),
            message: "no robots".into(),
        })?;

        let mut robots = Vec::new();
        for (_, spawned_robot) in &spawned.robots {
            robots.push(build_diff_drive_spawned(
                &mut world,
                spawned_robot.robot,
                scene_path,
            )?);
        }

        let drive_mode = infer_drive_mode(&world, first_robot.robot);

        let bundle = load_scene_bundle(scene_path)?;
        let mesh_roots = mesh_package_roots(&bundle);

        let lidar_mounts = lidar_mounts_from_spawned(&spawned.lidar_mounts);

        Ok(Self::from_spawned_world(
            world,
            robots,
            Some(scene_path.to_path_buf()),
            world_seed,
            drive_mode,
            mesh_roots,
            lidar_mounts,
        ))
    }

    /// Returns the wheel actuation model used by this simulation.
    pub fn drive_mode(&self) -> DiffDriveDriveMode {
        self.drive_mode
    }

    /// Returns contact events produced by the last physics step.
    pub fn last_contacts(&self) -> &[ContactEvent] {
        self.backend.contacts(self.physics_world).unwrap_or(&[])
    }

    /// Returns the world seed from a loaded scene, or zero for built-in scenes.
    pub fn world_seed(&self) -> u64 {
        self.world_seed
    }

    /// Returns the fixed simulation timestep.
    pub fn fixed_delta(&self) -> SimDuration {
        self.dt
    }

    /// Returns the current simulation time.
    pub fn sim_time(&self) -> SimTime {
        self.sim_time
    }

    /// Returns the world-level deterministic random state.
    pub fn world_random_snapshot(&self) -> WorldRandomSnapshot {
        self.world
            .get_resource::<WorldRandom>()
            .map(WorldRandom::snapshot)
            .unwrap_or(WorldRandomSnapshot {
                seed: self.world_seed,
                main_rng_state: self.world_seed,
            })
    }

    /// Restores the world-level deterministic random state.
    pub fn restore_world_random_snapshot(&mut self, snapshot: WorldRandomSnapshot) {
        self.world_seed = snapshot.seed;
        if let Some(mut world_random) = self.world.get_resource_mut::<WorldRandom>() {
            world_random.restore(snapshot);
        } else {
            self.world
                .insert_resource(WorldRandom::from_snapshot(snapshot));
        }
    }

    /// Returns the loaded scene path when the simulation was created from assets.
    pub fn scene_path(&self) -> Option<&Path> {
        self.scene_path.as_deref()
    }

    /// Captures a completed-tick simulation snapshot.
    ///
    /// # Errors
    ///
    /// Returns [`DiffDriveSimSnapshotError::PendingCommands`] if commands have
    /// been queued but not yet applied. Capture snapshots after a completed
    /// simulation tick, before queuing the next action.
    pub fn snapshot(&self) -> Result<DiffDriveSimSnapshot, DiffDriveSimSnapshotError> {
        if !self.command_buffer.is_empty() {
            return Err(DiffDriveSimSnapshotError::PendingCommands {
                pending: self.command_buffer.len(),
            });
        }

        let mut snapshot = DiffDriveSimSnapshot {
            schema_version: DIFF_DRIVE_SIM_SNAPSHOT_VERSION,
            sim_ticks: self.sim_time.ticks(),
            step_count: self.step_count,
            command_sequence: self.command_buffer.next_sequence(),
            world_random: self.world_random_snapshot(),
            transforms: Vec::new(),
            rigid_bodies: Vec::new(),
            actuators: Vec::new(),
            joint_motors: Vec::new(),
            sensor_states: Vec::new(),
            imu_states: Vec::new(),
            imu_frames: Vec::new(),
            lidar_frames: Vec::new(),
            wheel_encoder_frames: Vec::new(),
        };

        for entity in sorted_world_entities(&self.world) {
            let entity_index = entity.index();
            if let Some(transform) = self.world.get::<Transform3>(entity) {
                snapshot.transforms.push(DiffDriveTransformSnapshot {
                    entity_index,
                    transform: *transform,
                });
            }
            if let Some(body) = self.world.get::<RigidBody>(entity) {
                snapshot.rigid_bodies.push(DiffDriveRigidBodySnapshot {
                    entity_index,
                    linear_velocity_m_s: body.linear_velocity_m_s,
                    angular_velocity_rad_s: body.angular_velocity_rad_s,
                });
            }
            if let Some(actuator) = self.world.get::<Actuator>(entity) {
                snapshot.actuators.push(DiffDriveActuatorSnapshot {
                    entity_index,
                    mode: actuator.mode,
                    target: actuator.target,
                });
            }
            if let Some(motor) = self.world.get::<JointMotor>(entity) {
                snapshot.joint_motors.push(DiffDriveJointMotorSnapshot {
                    entity_index,
                    motor: *motor,
                });
            }
            if let Some(state) = self.world.get::<ImuState>(entity) {
                snapshot.imu_states.push(DiffDriveImuStateSnapshot {
                    entity_index,
                    state: *state,
                });
            }
            if let Some(state) = self.world.get::<SensorState>(entity) {
                snapshot.sensor_states.push(DiffDriveSensorStateSnapshot {
                    entity_index,
                    last_sequence: state.last_sequence,
                    last_sample_ticks: state.last_sample_ticks,
                    frame_count: state.frame_count,
                });
            }
            if let Some(sensor) = self.world.get::<Sensor>(entity) {
                match sensor.kind {
                    SensorKind::Imu(_) => {
                        if let Some(frame) = self.data_bus.latest::<ImuSample>(sensor.stream_id) {
                            snapshot
                                .imu_frames
                                .push(DiffDriveFrameSnapshot::from_frame(frame));
                        }
                    }
                    SensorKind::Lidar(_) => {
                        if let Some(frame) = self.data_bus.latest::<PointCloud>(sensor.stream_id) {
                            snapshot
                                .lidar_frames
                                .push(DiffDriveFrameSnapshot::from_frame(frame));
                        }
                    }
                    SensorKind::WheelEncoder(_) => {
                        if let Some(frame) =
                            self.data_bus.latest::<WheelEncoderSample>(sensor.stream_id)
                        {
                            snapshot
                                .wheel_encoder_frames
                                .push(DiffDriveFrameSnapshot::from_frame(frame));
                        }
                    }
                    SensorKind::Camera(_) => {}
                }
            }
        }

        Ok(snapshot)
    }

    /// Restores this simulation from a completed-tick snapshot.
    ///
    /// # Errors
    ///
    /// Returns an error if the snapshot schema is unsupported, if it references
    /// missing entities/components, or if the physics backend cannot be rebuilt.
    pub fn restore_snapshot(
        &mut self,
        snapshot: &DiffDriveSimSnapshot,
    ) -> Result<(), DiffDriveSimSnapshotError> {
        if snapshot.schema_version != DIFF_DRIVE_SIM_SNAPSHOT_VERSION {
            return Err(DiffDriveSimSnapshotError::UnsupportedSchemaVersion {
                expected: DIFF_DRIVE_SIM_SNAPSHOT_VERSION,
                actual: snapshot.schema_version,
            });
        }

        for item in &snapshot.transforms {
            *component_mut::<Transform3>(&mut self.world, item.entity_index)? = item.transform;
        }
        for item in &snapshot.rigid_bodies {
            let mut body = component_mut::<RigidBody>(&mut self.world, item.entity_index)?;
            body.linear_velocity_m_s = item.linear_velocity_m_s;
            body.angular_velocity_rad_s = item.angular_velocity_rad_s;
        }
        for item in &snapshot.actuators {
            let mut actuator = component_mut::<Actuator>(&mut self.world, item.entity_index)?;
            actuator.mode = item.mode;
            actuator.target = item.target;
        }
        for item in &snapshot.joint_motors {
            *component_mut::<JointMotor>(&mut self.world, item.entity_index)? = item.motor;
        }
        for item in &snapshot.sensor_states {
            let mut state = component_mut::<SensorState>(&mut self.world, item.entity_index)?;
            state.last_sequence = item.last_sequence;
            state.last_sample_ticks = item.last_sample_ticks;
            state.frame_count = item.frame_count;
        }
        for item in &snapshot.imu_states {
            // The IMU error state is inserted lazily on the first sample, so a restore
            // into a world that has not sampled yet must add it rather than expect it.
            let entity = Entity::from_raw(item.entity_index);
            if !self
                .world
                .iter_entities()
                .any(|entity_ref| entity_ref.id() == entity)
            {
                return Err(DiffDriveSimSnapshotError::MissingEntity {
                    entity_index: item.entity_index,
                });
            }
            self.world.entity_mut(entity).insert(item.state);
        }

        self.sim_time = SimTime::from_ticks(snapshot.sim_ticks);
        self.step_count = snapshot.step_count;
        self.restore_world_random_snapshot(snapshot.world_random);
        self.command_buffer.restore_empty(snapshot.command_sequence);
        self.data_bus = InMemoryDataBus::new();
        for frame in &snapshot.imu_frames {
            self.data_bus.publish(frame.to_frame());
        }
        for frame in &snapshot.lidar_frames {
            self.data_bus.publish(frame.to_frame());
        }
        for frame in &snapshot.wheel_encoder_frames {
            self.data_bus.publish(frame.to_frame());
        }
        self.restore_kinematic_wheel_coordinates(&snapshot.wheel_encoder_frames);
        self.rebuild_physics_from_ecs()?;
        self.publish_localization_frames();
        Ok(())
    }

    /// Reloads the simulation from its scene asset when one was used to create it.
    pub fn reload_scene(&mut self) -> Result<(), AssetError> {
        let Some(scene_path) = self.scene_path.clone() else {
            return Ok(());
        };
        *self = Self::from_scene_path(&scene_path)?;
        Ok(())
    }

    /// Provides read access to the ECS world (for rendering or inspection).
    pub fn world(&self) -> &World {
        &self.world
    }

    /// Provides mutable access to the ECS world (for spawning agents or inspecting).
    pub fn world_mut(&mut self) -> &mut World {
        &mut self.world
    }

    /// Provides read access to the primary diff-drive robot handles.
    pub fn robot(&self) -> &DiffDriveSpawned {
        &self.robots[0]
    }

    /// Returns every diff-drive robot spawned in this simulation.
    pub fn robots(&self) -> &[DiffDriveSpawned] {
        &self.robots
    }

    /// Returns package roots used to resolve URDF mesh assets for the loaded scene.
    pub fn mesh_package_roots(&self) -> &[PathBuf] {
        &self.mesh_package_roots
    }

    /// Provides read access to the simulation `DataBus` (sensor frames).
    pub fn data_bus(&self) -> &InMemoryDataBus {
        &self.data_bus
    }

    /// Returns the controller-visible stream contract for one robot.
    pub fn actor_streams(&self, robot: Entity) -> Option<DiffDriveActorStreams> {
        self.robots
            .iter()
            .position(|candidate| candidate.robot == robot)
            .and_then(|index| self.actor_streams.get(index).copied())
    }

    /// Builds a strict controller observation from available `DataBus` frames only.
    ///
    /// The returned frame retains input timestamps and cannot access ECS transforms,
    /// actuator targets, or physics state. The optional goal is `TaskSpec` data.
    pub fn observe_actor_with_goal(
        &self,
        robot: Entity,
        goal_x_m: Option<f64>,
    ) -> Result<DiffDriveActorObservationFrame, DiffDriveActorObservationError> {
        let streams = self.actor_streams(robot).ok_or(
            DiffDriveActorObservationError::MissingAvailableFrame {
                payload: "robot stream contract",
                stream_id: u64::from(robot.index()),
            },
        )?;
        diff_drive_actor_observation(&self.data_bus, streams, self.sim_time, goal_x_m)
    }

    /// Returns tracked `LiDAR` mounts loaded from scene robot assets.
    pub fn lidar_mounts(&self) -> &[LidarMount] {
        &self.lidar_mounts
    }

    /// Returns the latest point cloud from the primary robot's `LiDAR` sensor.
    pub fn latest_lidar_cloud(&self) -> Option<PointCloud> {
        let mount = self.lidar_mounts.first()?;
        let sensor = self.world.get::<Sensor>(mount.lidar)?;
        self.data_bus
            .latest::<PointCloud>(sensor.stream_id)
            .map(|frame| frame.payload.clone())
    }

    /// Returns the world-space transform of the primary `LiDAR` mount.
    pub fn primary_lidar_world_transform(&self) -> Option<Transform3> {
        let mount = self.lidar_mounts.first()?;
        Some(world_transform_of(&self.world, mount.lidar))
    }

    /// Returns the `LiDAR` specification for the primary robot sensor.
    pub fn primary_lidar_spec(&self) -> Option<LidarSpec> {
        let mount = self.lidar_mounts.first()?;
        let sensor = self.world.get::<Sensor>(mount.lidar)?;
        match sensor.kind {
            SensorKind::Lidar(spec) => Some(spec),
            _ => None,
        }
    }

    /// Returns wheel joint positions and velocities for ROS `/joint_states`.
    pub fn joint_state(&self) -> JointState {
        let robot = self.robot();
        let left = sample_wheel_encoder(
            &self.world,
            &WheelEncoderSpec {
                actuator: robot.left_actuator,
            },
        );
        let right = sample_wheel_encoder(
            &self.world,
            &WheelEncoderSpec {
                actuator: robot.right_actuator,
            },
        );
        JointState {
            names: vec!["left_wheel_joint".into(), "right_wheel_joint".into()],
            positions_rad: vec![left.position_rad, right.position_rad],
            velocities_rad_s: vec![left.velocity_rad_s, right.velocity_rad_s],
        }
    }

    /// Spawns an additional diff-drive robot into the live simulation world.
    pub fn spawn_robot(&mut self, config: DiffDriveConfig) -> DiffDriveSpawned {
        let spawned = spawn_diff_drive_robot(&mut self.world, &config);
        attach_imu(
            &mut self.world,
            spawned.base_link,
            imu_stream_for_index(self.robots.len()),
        );
        self.backend
            .sync_from_ecs(&mut self.world, self.physics_world)
            .expect("sync spawned robot into physics");
        self.robots.push(spawned);
        spawned
    }

    fn from_spawned_world(
        mut world: World,
        robots: Vec<DiffDriveSpawned>,
        scene_path: Option<PathBuf>,
        world_seed: u64,
        drive_mode: DiffDriveDriveMode,
        mesh_package_roots: Vec<PathBuf>,
        mut lidar_mounts: Vec<LidarMount>,
    ) -> Self {
        ensure_lidar_mounts(&mut world, &robots, &mut lidar_mounts);
        for (index, robot) in robots.iter().enumerate() {
            attach_imu(&mut world, robot.base_link, imu_stream_for_index(index));
            attach_wheel_encoders(&mut world, robot, index);
        }
        let actor_streams = robots
            .iter()
            .enumerate()
            .map(|(index, robot)| {
                actor_streams_for_robot(&world, &lidar_mounts, robot, index)
                    .expect("diff-drive actor sensor streams")
            })
            .collect();

        let mut backend = RapierBackend::new();
        let physics_world = backend
            .create_world(PhysicsWorldDesc::default())
            .expect("physics world");
        backend.sync_from_ecs(&mut world, physics_world).unwrap();

        let mut sim = Self {
            scene_path,
            world_seed,
            world,
            backend,
            physics_world,
            robots,
            command_buffer: ActuatorCommandBuffer::new(),
            data_bus: InMemoryDataBus::new(),
            lidar_mounts,
            actor_streams,
            sim_time: SimTime::ZERO,
            dt: SimDuration::from_hertz(Hertz::new(60.0)),
            step_count: 0,
            drive_mode,
            mesh_package_roots,
        };
        sim.capture_sensor_frames();
        sim.publish_localization_frames();
        sim
    }

    /// Resets the simulation to its initial state.
    pub fn reset(&mut self) -> DiffDriveObservation {
        if let Some(scene_path) = self.scene_path.clone() {
            *self = Self::from_scene_path(&scene_path).expect("reload scene");
        } else {
            let initial = self
                .world
                .get::<Transform3>(self.robots[0].base_link)
                .map(|tf| tf.translation)
                .unwrap_or_else(|| Vec3::new(0.0, 0.25, 0.0));
            *self = Self::with_initial_translation(initial);
        }
        self.observe()
    }

    /// Applies wheel velocities to the primary robot and advances one simulation step.
    pub fn step(
        &mut self,
        left_velocity_rad_s: f64,
        right_velocity_rad_s: f64,
    ) -> DiffDriveObservation {
        self.step_with_recording(left_velocity_rad_s, right_velocity_rad_s, false, &mut ())
    }

    /// Applies a diff-drive action to the primary robot and advances one simulation step.
    pub fn step_action(&mut self, action: DiffDriveAction) -> DiffDriveObservation {
        self.step_robot_action(self.robots[0].robot, action, None)
    }

    /// Applies a diff-drive action to one robot and advances one simulation step.
    pub fn step_robot_action(
        &mut self,
        robot: Entity,
        action: DiffDriveAction,
        goal_x_m: Option<f64>,
    ) -> DiffDriveObservation {
        self.queue_robot_action(robot, action);
        self.advance_one_tick(false, &mut ());
        self.observe_robot_with_goal(robot, goal_x_m)
    }

    /// Applies actions for multiple robots, then advances the simulation once.
    pub fn step_robots_actions(
        &mut self,
        actions: &[(Entity, DiffDriveAction)],
    ) -> Vec<(Entity, DiffDriveObservation)> {
        for (robot, action) in actions {
            self.queue_robot_action(*robot, *action);
        }
        self.advance_one_tick(false, &mut ());

        actions
            .iter()
            .map(|(robot, _)| (*robot, self.observe_robot(*robot)))
            .collect()
    }

    /// Applies wheel velocities, optionally recording actuator commands to a log.
    pub fn step_with_recording(
        &mut self,
        left_velocity_rad_s: f64,
        right_velocity_rad_s: f64,
        record_log: bool,
        log: &mut impl StepLogTarget,
    ) -> DiffDriveObservation {
        self.queue_robot_action(
            self.robots[0].robot,
            DiffDriveAction {
                left_velocity_rad_s,
                right_velocity_rad_s,
            },
        );
        self.advance_one_tick(record_log, log);
        self.observe()
    }

    /// Returns the number of completed simulation steps.
    pub fn step_count(&self) -> u64 {
        self.step_count
    }

    /// Builds a privileged diagnostic observation from the primary robot state.
    ///
    /// Controllers should use [`Self::observe_actor_with_goal`] instead; this legacy
    /// diagnostic path includes live ECS pose and peer truth.
    pub fn observe(&self) -> DiffDriveObservation {
        self.observe_robot(self.robots[0].robot)
    }

    /// Builds a privileged diagnostic observation for one robot in this world.
    ///
    /// Controllers should use [`Self::observe_actor_with_goal`] instead.
    pub fn observe_robot(&self, robot: Entity) -> DiffDriveObservation {
        self.observe_robot_with_goal(robot, None)
    }

    /// Builds a privileged diagnostic observation with optional goal-relative features.
    ///
    /// This legacy helper reads live ECS pose and exact peer transforms. It must not be
    /// used as a policy input; use [`Self::observe_actor_with_goal`] for that boundary.
    pub fn observe_robot_with_goal(
        &self,
        robot: Entity,
        goal_x_m: Option<f64>,
    ) -> DiffDriveObservation {
        let spawned = self
            .robots
            .iter()
            .find(|spawned| spawned.robot == robot)
            .unwrap_or(&self.robots[0]);
        let base_link = spawned.base_link;
        let transform = self
            .world
            .get::<Transform3>(base_link)
            .copied()
            .unwrap_or_default();
        let robot_index = self
            .robots
            .iter()
            .position(|candidate| candidate.robot == spawned.robot)
            .unwrap_or(0);
        let (left_encoder_stream, right_encoder_stream) =
            wheel_encoder_streams_for_index(robot_index);
        let left_wheel_velocity_rad_s =
            measured_wheel_velocity(&self.data_bus, left_encoder_stream, self.sim_time);
        let right_wheel_velocity_rad_s =
            measured_wheel_velocity(&self.data_bus, right_encoder_stream, self.sim_time);
        let imu = imu_ay_for_base(&self.world, &self.data_bus, base_link);
        let lidar_points =
            lidar_point_count_for_robot(&self.world, &self.data_bus, spawned, &self.lidar_mounts);
        let peer = crate::multi_robot::nearest_peer_observation(self, robot);

        DiffDriveObservation {
            base_x_m: transform.translation.x,
            base_y_m: transform.translation.y,
            base_z_m: transform.translation.z,
            base_yaw_rad: yaw_rad(transform.rotation),
            left_wheel_velocity_rad_s,
            right_wheel_velocity_rad_s,
            imu_ay_m_s2: imu,
            lidar_points,
            goal_delta_x_m: goal_x_m.map(|goal| goal - transform.translation.x),
            peer_delta_x_m: peer.map(|peer| peer.delta_x_m),
            peer_delta_z_m: peer.map(|peer| peer.delta_z_m),
            peer_separation_m: peer.map(|peer| peer.separation_m),
        }
    }

    pub(crate) fn queue_robot_action(&mut self, robot: Entity, action: DiffDriveAction) {
        let spawned = self
            .robots
            .iter()
            .find(|spawned| spawned.robot == robot)
            .unwrap_or(&self.robots[0]);
        self.command_buffer.push(
            ActuatorCommand::WheelVelocity {
                wheel: spawned.left_actuator,
                velocity_rad_s: action.left_velocity_rad_s,
            },
            self.sim_time,
        );
        self.command_buffer.push(
            ActuatorCommand::WheelVelocity {
                wheel: spawned.right_actuator,
                velocity_rad_s: action.right_velocity_rad_s,
            },
            self.sim_time,
        );
    }

    pub(crate) fn advance_one_tick(&mut self, record_log: bool, log: &mut impl StepLogTarget) {
        let entries: Vec<_> = if record_log {
            self.command_buffer.pending().cloned().collect()
        } else {
            Vec::new()
        };

        apply_actuator_commands(&mut self.world, &mut self.command_buffer);

        if record_log {
            for entry in entries {
                log.record_actuator_command(&entry);
            }
        }

        let drives = collect_drives(&mut self.world);
        match self.drive_mode {
            DiffDriveDriveMode::Kinematic => {
                differential_drive_kinematics(&mut self.world, &drives, self.dt);
            }
            DiffDriveDriveMode::JointDriven => {
                sync_joint_motors_from_actuators(&mut self.world, &drives);
            }
        }
        step_physics(
            &mut self.backend,
            &mut self.world,
            self.physics_world,
            self.dt,
        )
        .unwrap();

        self.sim_time = self.sim_time + self.dt;
        self.step_count += 1;
        self.capture_sensor_frames();
        self.publish_localization_frames();
    }

    fn capture_sensor_frames(&mut self) {
        sync_lidar_mounts(&mut self.world, &self.lidar_mounts);
        sample_sensors(
            &mut SensorSampleContext {
                world: &mut self.world,
                sim_time: self.sim_time,
                physics: &self.backend,
                physics_world: self.physics_world,
                render: None,
                scene: None,
            },
            &mut self.data_bus,
        );
    }

    fn publish_localization_frames(&mut self) {
        for (index, robot) in self.robots.iter().enumerate() {
            let transform = self
                .world
                .get::<Transform3>(robot.base_link)
                .copied()
                .unwrap_or_default();
            self.data_bus.publish(Frame::new(
                localization_stream_for_index(index),
                robot.base_link,
                self.step_count + 1,
                self.sim_time,
                PoseSample {
                    position_m: transform.translation,
                    yaw_rad: yaw_rad(transform.rotation),
                },
            ));
        }
    }

    fn rebuild_physics_from_ecs(&mut self) -> Result<(), PhysicsError> {
        let mut backend = RapierBackend::new();
        let physics_world = backend.create_world(PhysicsWorldDesc::default())?;
        backend.sync_from_ecs(&mut self.world, physics_world)?;
        self.backend = backend;
        self.physics_world = physics_world;
        Ok(())
    }

    fn restore_kinematic_wheel_coordinates(
        &mut self,
        frames: &[DiffDriveFrameSnapshot<WheelEncoderSample>],
    ) {
        for (index, robot) in self.robots.iter().enumerate() {
            let (left_stream, right_stream) = wheel_encoder_streams_for_index(index);
            for (actuator_entity, stream_id) in [
                (robot.left_actuator, left_stream),
                (robot.right_actuator, right_stream),
            ] {
                let Some(sample) = frames
                    .iter()
                    .find(|frame| frame.stream_id == stream_id)
                    .map(|frame| frame.payload)
                else {
                    continue;
                };
                let Some(joint_entity) = self
                    .world
                    .get::<Actuator>(actuator_entity)
                    .and_then(|actuator| actuator.joint)
                else {
                    continue;
                };
                if let Some(mut joint) = self.world.get_mut::<Joint>(joint_entity) {
                    joint.position = sample.position_rad;
                    joint.velocity = sample.velocity_rad_s;
                }
            }
        }
    }
}

impl From<PhysicsError> for DiffDriveSimSnapshotError {
    fn from(error: PhysicsError) -> Self {
        Self::Physics(error)
    }
}

fn sorted_world_entities(world: &World) -> Vec<Entity> {
    let mut entities: Vec<Entity> = world.iter_entities().map(|entity| entity.id()).collect();
    entities.sort_unstable();
    entities
}

fn component_mut<T: Component>(
    world: &mut World,
    entity_index: u32,
) -> Result<Mut<'_, T>, DiffDriveSimSnapshotError> {
    let entity = Entity::from_raw(entity_index);
    if !world
        .iter_entities()
        .any(|entity_ref| entity_ref.id() == entity)
    {
        return Err(DiffDriveSimSnapshotError::MissingEntity { entity_index });
    }
    world
        .get_mut::<T>(entity)
        .ok_or(DiffDriveSimSnapshotError::MissingComponent {
            entity_index,
            component: type_name::<T>(),
        })
}

impl Default for DiffDriveSim {
    fn default() -> Self {
        Self::new()
    }
}

/// Target for optional actuator command recording during a step.
pub trait StepLogTarget {
    /// Records one actuator command entry.
    fn record_actuator_command(&mut self, entry: &rne_robot::ActuatorCommandEntry);
}

impl StepLogTarget for () {
    fn record_actuator_command(&mut self, _entry: &rne_robot::ActuatorCommandEntry) {}
}

impl StepLogTarget for SimulationLog {
    fn record_actuator_command(&mut self, entry: &rne_robot::ActuatorCommandEntry) {
        SimulationLog::record_actuator_command(self, entry);
    }
}

fn imu_stream_for_index(index: usize) -> StreamId {
    StreamId::new(IMU_STREAM_BASE as u64 + index as u64)
}

fn localization_stream_for_index(index: usize) -> StreamId {
    StreamId::new(LOCALIZATION_STREAM_BASE + index as u64)
}

fn wheel_encoder_streams_for_index(index: usize) -> (StreamId, StreamId) {
    let base = WHEEL_ENCODER_STREAM_BASE + index as u64 * 2;
    (StreamId::new(base), StreamId::new(base + 1))
}

fn actor_streams_for_robot(
    world: &World,
    lidar_mounts: &[LidarMount],
    robot: &DiffDriveSpawned,
    index: usize,
) -> Option<DiffDriveActorStreams> {
    let lidar = lidar_mounts
        .iter()
        .find(|mount| mount.base_link == robot.base_link)
        .and_then(|mount| world.get::<Sensor>(mount.lidar))?
        .stream_id;
    let (left_wheel_encoder, right_wheel_encoder) = wheel_encoder_streams_for_index(index);
    Some(DiffDriveActorStreams {
        localization: localization_stream_for_index(index),
        left_wheel_encoder,
        right_wheel_encoder,
        imu: imu_stream_for_index(index),
        lidar,
    })
}

fn collect_drives(world: &mut World) -> Vec<rne_robot::DifferentialDrive> {
    let mut query = world.query::<&DiffDriveComponent>();
    query.iter(world).map(|component| component.0).collect()
}

fn imu_ay_for_base(world: &World, data_bus: &InMemoryDataBus, base_link: Entity) -> f64 {
    let Some(sensor) = world.get::<Sensor>(base_link) else {
        return 0.0;
    };
    let SensorKind::Imu(_) = sensor.kind else {
        return 0.0;
    };
    data_bus
        .latest::<rne_data::ImuSample>(sensor.stream_id)
        .map(|frame| frame.payload.linear_acceleration_m_s2.y)
        .unwrap_or(0.0)
}

fn measured_wheel_velocity(
    data_bus: &InMemoryDataBus,
    stream_id: StreamId,
    controller_time: SimTime,
) -> f64 {
    data_bus
        .latest_available::<WheelEncoderSample>(stream_id, controller_time)
        .map(|frame| frame.payload.velocity_rad_s)
        .unwrap_or(0.0)
}

fn lidar_point_count_for_robot(
    world: &World,
    data_bus: &InMemoryDataBus,
    spawned: &DiffDriveSpawned,
    lidar_mounts: &[LidarMount],
) -> usize {
    let Some(mount) = lidar_mounts
        .iter()
        .find(|mount| mount.base_link == spawned.base_link)
    else {
        return 0;
    };
    let Some(sensor) = world.get::<Sensor>(mount.lidar) else {
        return 0;
    };
    data_bus
        .latest::<rne_data::PointCloud>(sensor.stream_id)
        .map(|frame| frame.payload.points_m.len())
        .unwrap_or(0)
}

fn spawn_ground(world: &mut World) {
    let ground = spawn_named(world, "ground");
    world.entity_mut(ground).insert((
        RigidBody {
            body_type: RigidBodyType::Fixed,
            ..RigidBody::default()
        },
        Collider {
            shape: ColliderShape::Cuboid {
                half_extents_m: Vec3::new(20.0, 0.5, 20.0),
            },
            ..Collider::default()
        },
        Transform3::from_translation_rotation(Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY),
    ));
}

fn attach_imu(world: &mut World, base_link: rne_ecs::Entity, stream_id: StreamId) {
    world.entity_mut(base_link).insert((
        Sensor {
            kind: SensorKind::Imu(ImuSpec::default()),
            update_rate_hz: 60.0,
            latency_ticks: 0,
            frame_id: 10,
            enabled: true,
            stream_id,
        },
        SensorState::default(),
    ));
}

fn attach_wheel_encoders(world: &mut World, robot: &DiffDriveSpawned, index: usize) {
    let (left_stream, right_stream) = wheel_encoder_streams_for_index(index);
    for (name, actuator, stream_id) in [
        ("left_wheel_encoder", robot.left_actuator, left_stream),
        ("right_wheel_encoder", robot.right_actuator, right_stream),
    ] {
        let sensor_entity = spawn_named(world, format!("{name}_{index}"));
        world.entity_mut(sensor_entity).insert((
            Sensor {
                kind: SensorKind::WheelEncoder(WheelEncoderSpec { actuator }),
                update_rate_hz: 60.0,
                latency_ticks: 0,
                frame_id: 0,
                enabled: true,
                stream_id,
            },
            SensorState::default(),
        ));
    }
}

fn ensure_lidar_mounts(
    world: &mut World,
    robots: &[DiffDriveSpawned],
    lidar_mounts: &mut Vec<LidarMount>,
) {
    for (index, robot) in robots.iter().enumerate() {
        if lidar_mounts
            .iter()
            .any(|mount| mount.base_link == robot.base_link)
        {
            continue;
        }
        let lidar = spawn_named(world, format!("actor_lidar_{index}"));
        world.entity_mut(lidar).insert((
            Sensor {
                kind: SensorKind::Lidar(LidarSpec {
                    ray_count: 64,
                    max_range_m: 10.0,
                    ..LidarSpec::default()
                }),
                update_rate_hz: 10.0,
                latency_ticks: 0,
                frame_id: 0,
                enabled: true,
                stream_id: lidar_stream_for_index(index),
            },
            SensorState::default(),
            Transform3::default(),
        ));
        lidar_mounts.push(LidarMount {
            base_link: robot.base_link,
            lidar,
            offset_m: Vec3::new(0.0, 0.2, 0.0),
        });
    }
}

fn find_robot_link(world: &mut World, robot: Entity, link_name: &str) -> Option<Entity> {
    let mut query = world.query::<(Entity, &Link)>();
    query
        .iter(world)
        .find(|(_, link)| link.robot == robot && link.name == link_name)
        .map(|(entity, _)| entity)
}

fn build_diff_drive_spawned(
    world: &mut World,
    robot: Entity,
    scene_path: &Path,
) -> Result<DiffDriveSpawned, AssetError> {
    let drive = world
        .get::<DiffDriveComponent>(robot)
        .ok_or_else(|| AssetError::Invalid {
            path: scene_path.display().to_string(),
            message: format!("robot {robot:?} is not a diff drive"),
        })?
        .0;
    let left_wheel =
        find_robot_link(world, drive.robot, "left_wheel").ok_or_else(|| AssetError::Invalid {
            path: scene_path.display().to_string(),
            message: "missing left_wheel link".into(),
        })?;
    let right_wheel =
        find_robot_link(world, drive.robot, "right_wheel").ok_or_else(|| AssetError::Invalid {
            path: scene_path.display().to_string(),
            message: "missing right_wheel link".into(),
        })?;

    Ok(DiffDriveSpawned {
        robot: drive.robot,
        base_link: drive.base_link,
        left_wheel,
        right_wheel,
        left_actuator: drive.left_actuator,
        right_actuator: drive.right_actuator,
        drive,
    })
}

fn infer_drive_mode(world: &World, robot: Entity) -> DiffDriveDriveMode {
    let Some(drive) = world.get::<DiffDriveComponent>(robot) else {
        return DiffDriveDriveMode::Kinematic;
    };
    match world
        .get::<RigidBody>(drive.0.base_link)
        .map(|body| body.body_type)
    {
        Some(RigidBodyType::Dynamic) => DiffDriveDriveMode::JointDriven,
        _ => DiffDriveDriveMode::Kinematic,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn diff_drive_moves_forward_under_equal_wheel_speeds() {
        let mut sim = DiffDriveSim::new();
        let mut final_x = 0.0;

        for _ in 0..300 {
            let obs = sim.step(6.0, 6.0);
            final_x = obs.base_x_m;
        }

        assert!(final_x > 0.5, "expected forward motion, got x={final_x}");
    }

    #[test]
    fn observation_includes_yaw_and_wheel_velocities() {
        let mut sim = DiffDriveSim::new();
        let obs = sim.step(4.0, 2.0);

        assert!(obs.left_wheel_velocity_rad_s.abs() > 0.0);
        assert!(obs.right_wheel_velocity_rad_s.abs() > 0.0);
        assert!(obs.base_yaw_rad.abs() < 0.5);
    }

    #[test]
    fn observation_wheel_velocity_is_a_measurement_not_a_later_command_target() {
        let mut sim = DiffDriveSim::new();
        let measured = sim.step(4.0, 2.0);
        let left_measured_rad_s = measured.left_wheel_velocity_rad_s;
        let right_measured_rad_s = measured.right_wheel_velocity_rad_s;
        let left_actuator = sim.robot().left_actuator;
        let right_actuator = sim.robot().right_actuator;

        sim.world_mut()
            .get_mut::<Actuator>(left_actuator)
            .unwrap()
            .target
            .velocity_rad_s = -9.0;
        sim.world_mut()
            .get_mut::<Actuator>(right_actuator)
            .unwrap()
            .target
            .velocity_rad_s = 9.0;

        let observed_again = sim.observe();
        assert_eq!(
            observed_again.left_wheel_velocity_rad_s,
            left_measured_rad_s
        );
        assert_eq!(
            observed_again.right_wheel_velocity_rad_s,
            right_measured_rad_s
        );
    }

    #[test]
    fn observation_cannot_consume_encoder_frame_before_availability() {
        let mut sim = DiffDriveSim::new();
        let measured = sim.step(4.0, 2.0);
        let controller_time = sim.sim_time();
        let (left_stream, _) = wheel_encoder_streams_for_index(0);
        sim.data_bus.publish(
            Frame::new(
                left_stream,
                Entity::PLACEHOLDER,
                999,
                controller_time,
                WheelEncoderSample {
                    position_rad: 99.0,
                    velocity_rad_s: 99.0,
                },
            )
            .with_latency(SimDuration::from_ticks(sim.fixed_delta().ticks() * 10)),
        );

        let observed_again = sim.observe();
        assert_eq!(
            observed_again.left_wheel_velocity_rad_s,
            measured.left_wheel_velocity_rad_s
        );
        assert_ne!(observed_again.left_wheel_velocity_rad_s, 99.0);
    }

    #[test]
    fn strict_actor_frame_retains_sensor_age_and_ignores_live_ecs_pose() {
        let mut sim = DiffDriveSim::new();
        sim.step(4.0, 2.0);
        let robot = sim.robot().robot;
        let base_link = sim.robot().base_link;
        let before = sim
            .observe_actor_with_goal(robot, Some(3.0))
            .expect("strict actor observation");

        sim.world_mut()
            .get_mut::<Transform3>(base_link)
            .unwrap()
            .translation
            .x = 99.0;

        let after = sim
            .observe_actor_with_goal(robot, Some(3.0))
            .expect("strict actor observation after truth mutation");
        assert_eq!(after, before);
        assert_eq!(before.localization.capture_ticks, sim.sim_time().ticks());
        assert_eq!(before.localization.age_ticks, 0);
        assert!(before.lidar.age_ticks <= sim.fixed_delta().ticks());
    }

    #[test]
    fn identical_rollouts_have_identical_actor_input_digests() {
        let mut left = DiffDriveSim::new();
        let mut right = DiffDriveSim::new();
        let commands = [(4.0, 4.0), (5.0, 3.0), (0.0, 0.0), (-2.0, -2.0)];

        for (left_rad_s, right_rad_s) in commands {
            left.step(left_rad_s, right_rad_s);
            right.step(left_rad_s, right_rad_s);
            let left_frame = left
                .observe_actor_with_goal(left.robot().robot, Some(3.0))
                .expect("left actor frame");
            let right_frame = right
                .observe_actor_with_goal(right.robot().robot, Some(3.0))
                .expect("right actor frame");
            assert_eq!(
                crate::stable_diff_drive_actor_observation_digest(&left_frame),
                crate::stable_diff_drive_actor_observation_digest(&right_frame)
            );
        }
    }

    #[test]
    fn multi_robot_single_tick_applies_distinct_commands() {
        let mut sim = DiffDriveSim::with_robot_configs(&[
            DiffDriveConfig {
                model_name: "robot_a".into(),
                initial_translation_m: Vec3::new(0.0, 0.25, -1.0),
                drive_mode: DiffDriveDriveMode::JointDriven,
                ..DiffDriveConfig::default()
            },
            DiffDriveConfig {
                model_name: "robot_b".into(),
                initial_translation_m: Vec3::new(0.0, 0.25, 1.0),
                drive_mode: DiffDriveDriveMode::JointDriven,
                ..DiffDriveConfig::default()
            },
        ]);
        let robot_a = sim.robots()[0].robot;
        let robot_b = sim.robots()[1].robot;

        sim.step_robots_actions(&[
            (robot_a, DiffDriveAction::forward(6.0)),
            (robot_b, DiffDriveAction::forward(2.0)),
        ]);

        let obs_a = sim.observe_robot(robot_a);
        let obs_b = sim.observe_robot(robot_b);
        assert!(obs_a.left_wheel_velocity_rad_s > obs_b.left_wheel_velocity_rad_s);
    }

    #[test]
    fn goal_relative_observation_is_populated() {
        let sim = DiffDriveSim::new();
        let obs = sim.observe_robot_with_goal(sim.robot().robot, Some(2.0));
        assert_eq!(obs.goal_delta_x_m, Some(2.0));
    }

    #[test]
    fn scene_asset_loads_and_moves_forward() {
        let scene_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../rne_assets/tests/fixtures/episode_diff_drive.rne.scene.toml");
        let mut sim = DiffDriveSim::from_scene_path(&scene_path).expect("load scene");
        assert_eq!(sim.world_seed(), 42);
        assert_eq!(sim.world_random_snapshot().seed, 42);

        let mut final_x = 0.0;
        for _ in 0..180 {
            let obs = sim.step(6.0, 6.0);
            final_x = obs.base_x_m;
        }

        assert!(final_x > 1.5, "expected forward motion, got x={final_x}");
    }

    /// Drives at a fixed wall 0.5 m ahead and returns the furthest base x reached.
    fn furthest_x_toward_wall(fixture: &str) -> f64 {
        let scene_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../rne_assets/tests/fixtures")
            .join(fixture);
        let mut sim = DiffDriveSim::from_scene_path(&scene_path).expect("load scene");
        (0..240)
            .map(|_| sim.step(6.0, 6.0).base_x_m)
            .fold(f64::NEG_INFINITY, f64::max)
    }

    #[test]
    fn joint_driven_robot_stops_at_fixed_obstacle() {
        // Wall face at x = 0.45 m; the base reaches 0.07 m ahead of its centre.
        let furthest_x_m = furthest_x_toward_wall("diff_drive_wall_joint_driven.rne.scene.toml");
        assert!(
            (0.3..0.4).contains(&furthest_x_m),
            "joint-driven robot should stop at the wall, got x={furthest_x_m}"
        );
    }

    #[test]
    fn kinematic_robot_passes_through_fixed_obstacle() {
        // Documented on `DiffDriveDriveMode::Kinematic`: the analytic base ignores colliders.
        let furthest_x_m = furthest_x_toward_wall("diff_drive_wall_kinematic.rne.scene.toml");
        assert!(
            furthest_x_m > 0.6,
            "kinematic robot is expected to pass the wall, got x={furthest_x_m}"
        );
    }

    #[test]
    fn initial_yaw_turns_the_robot_before_it_moves() {
        let directory =
            std::env::temp_dir().join(format!("rne-initial-yaw-{}", std::process::id()));
        std::fs::create_dir_all(&directory).expect("temp dir");
        for mode in ["kinematic", "joint_driven"] {
            std::fs::write(
                directory.join(format!("{mode}.rne.robot.toml")),
                format!(
                    "kind = \"diff_drive\"\nmodel_name = \"yawed\"\n[diff_drive]\n\
                     wheel_radius_m = 0.035\ntrack_width_m = 0.15\n\
                     base_half_extents_m = [0.07, 0.04, 0.06]\n\
                     initial_translation_m = [1.0, 0.08, 2.0]\n\
                     initial_yaw_rad = {}\ndrive_mode = \"{mode}\"\n",
                    std::f64::consts::FRAC_PI_2
                ),
            )
            .expect("robot asset");
            let scene_path = directory.join(format!("{mode}.rne.scene.toml"));
            std::fs::write(
                &scene_path,
                format!(
                    "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 3\n[ground]\n\
                     enabled = true\n[[robots]]\npath = \"{mode}.rne.robot.toml\"\n"
                ),
            )
            .expect("scene asset");
            let mut sim = DiffDriveSim::from_scene_path(&scene_path).expect("load scene");
            let start = sim.reset();
            assert!(
                (start.base_yaw_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-6,
                "{mode}: start yaw {}",
                start.base_yaw_rad
            );
            let mut obs = start;
            for _ in 0..120 {
                obs = sim.step(6.0, 6.0);
            }
            // Facing -Z, forward motion decreases z and leaves x unchanged.
            assert!(
                obs.base_z_m < start.base_z_m - 0.3,
                "{mode}: z {}",
                obs.base_z_m
            );
            assert!(
                (obs.base_x_m - start.base_x_m).abs() < 0.05,
                "{mode}: x {}",
                obs.base_x_m
            );
        }
        std::fs::remove_dir_all(&directory).ok();
    }

    #[test]
    fn world_random_snapshot_restores_main_stream_position() {
        let scene_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../rne_assets/tests/fixtures/episode_diff_drive.rne.scene.toml");
        let mut sim = DiffDriveSim::from_scene_path(&scene_path).expect("load scene");
        sim.world_mut().resource_mut::<WorldRandom>().next_u64();
        let snapshot = sim.world_random_snapshot();
        let expected = sim.world_mut().resource_mut::<WorldRandom>().next_u64();

        sim.world_mut().resource_mut::<WorldRandom>().next_u64();
        sim.restore_world_random_snapshot(snapshot);

        assert_eq!(sim.world_seed(), 42);
        assert_eq!(
            sim.world_mut().resource_mut::<WorldRandom>().next_u64(),
            expected
        );
    }

    #[test]
    fn snapshot_rejects_pending_commands() {
        let mut sim = DiffDriveSim::new();

        sim.queue_robot_action(sim.robot().robot, DiffDriveAction::forward(1.0));

        assert_eq!(
            sim.snapshot(),
            Err(DiffDriveSimSnapshotError::PendingCommands { pending: 2 })
        );
    }

    #[test]
    fn snapshot_restores_kinematic_state_and_sensor_frame() {
        let mut sim = DiffDriveSim::with_robot_configs(&[DiffDriveConfig {
            drive_mode: DiffDriveDriveMode::Kinematic,
            ..DiffDriveConfig::default()
        }]);
        sim.step(3.0, 3.0);
        let snapshot = sim.snapshot().unwrap();
        let observation_at_snapshot = sim.observe();
        let expected_next = sim.step(1.0, 2.0);
        let expected_after_next = sim.snapshot().unwrap();

        sim.step(-2.0, 5.0);
        sim.step(4.0, -1.0);

        sim.restore_snapshot(&snapshot).unwrap();
        assert_eq!(sim.observe(), observation_at_snapshot);
        let restored_next = sim.step(1.0, 2.0);
        let restored_after_next = sim.snapshot().unwrap();

        assert_eq!(restored_next, expected_next);
        assert_eq!(restored_after_next, expected_after_next);
    }

    #[test]
    fn reload_scene_from_fixture() {
        let scene_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../rne_assets/tests/fixtures/episode_diff_drive.rne.scene.toml");
        let mut sim = DiffDriveSim::from_scene_path(&scene_path).expect("load scene");
        assert_eq!(sim.world_seed(), 42);
        sim.reload_scene().expect("reload scene");
        assert_eq!(sim.world_seed(), 42);
    }

    #[test]
    fn lidar_scene_produces_point_cloud_hits() {
        let scene_text = r#"
[ground]
enabled = true

[[robots]]
path = "robot.rne.robot.toml"

[[obstacles]]
name = "front_wall"
translation_m = [0.0, 1.0, 8.0]
half_extents_m = [8.0, 1.0, 0.25]
"#;
        let robot_text = r#"
kind = "diff_drive"
model_name = "diff_drive"

[diff_drive]

[lidar]
"#;
        let dir = std::env::temp_dir().join(format!("rne_ai_lidar_sim_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("robot.rne.robot.toml"), robot_text).unwrap();
        let scene_path = dir.join("scene.rne.scene.toml");
        std::fs::write(&scene_path, scene_text).unwrap();

        let mut sim = DiffDriveSim::from_scene_path(&scene_path).expect("load scene");
        for _ in 0..120 {
            sim.step(6.0, 6.0);
        }
        let obs = sim.observe();
        assert!(
            obs.lidar_points >= 8,
            "expected lidar hits from scene asset, got {}",
            obs.lidar_points
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn multi_robot_scene_loads_all_robots() {
        let scene_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/scenes/multi_robot_collision.rne.scene.toml");
        let sim = DiffDriveSim::from_scene_path(&scene_path).expect("load scene");
        assert_eq!(sim.robots().len(), 2);
        assert_eq!(sim.drive_mode(), DiffDriveDriveMode::JointDriven);
    }
}
