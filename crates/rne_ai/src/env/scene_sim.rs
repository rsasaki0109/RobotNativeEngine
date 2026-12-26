//! Steps any scene file by joint name, as `rne-asset run` does.

use super::{RecordedJointCommand, SceneRecording, SCENE_RECORDING_VERSION};
use crate::lidar::{lidar_mounts_from_spawned, sync_lidar_mounts, LidarMount};
use rne_assets::{
    load_scene_bundle, spawn_scene_bundle, AssetError, SceneAssetBundle, SpawnSceneOptions,
};
use rne_core::{SimDuration, SimTime};
use rne_ecs::{Entity, Name, Parent, World};
use rne_math::{Hertz, Transform3, Vec3};
use rne_physics::{PhysicsBackend, PhysicsError, PhysicsWorldDesc, PhysicsWorldId, RigidBody};
use rne_physics_rapier::{step_physics, RapierBackend};
use rne_robot::{
    apply_actuator_commands, differential_drive_kinematics, sync_all_joint_motors_from_actuators,
    Actuator, ActuatorCommand, ActuatorCommandBuffer, DiffDriveComponent, DifferentialDrive, Joint,
    JointKind, Link, Robot,
};
use rne_sensor::{sample_lidar_at_entity, LidarSpec, Sensor, SensorKind};
use rne_world::world_transform_of;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;
use std::path::{Path, PathBuf};
use thiserror::Error;

/// What a joint's motor does from now on. Units are metres and newtons for a
/// sliding joint.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SceneJointCommand {
    /// Move to a position and hold it, in radians.
    Position(f64),
    /// Turn at a velocity, in radians per second.
    Velocity(f64),
    /// Push with an effort, in newton-metres.
    Effort(f64),
}

impl SceneJointCommand {
    /// The command for the actuator of a joint entity.
    pub const fn for_joint(self, joint: Entity) -> ActuatorCommand {
        match self {
            Self::Position(position_rad) => ActuatorCommand::JointPosition {
                joint,
                position_rad,
            },
            Self::Velocity(velocity_rad_s) => ActuatorCommand::JointVelocity {
                joint,
                velocity_rad_s,
            },
            Self::Effort(effort_nm) => ActuatorCommand::JointEffort { joint, effort_nm },
        }
    }
}

/// Allowed motion of a scene joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SceneJointLimits {
    /// Lowest position in radians or metres; negative infinity for a joint without one.
    pub lower: f64,
    /// Highest position in radians or metres; infinity for a joint without one.
    pub upper: f64,
    /// Highest speed in radians or metres per second.
    pub max_velocity: f64,
    /// Highest effort in newton-metres or newtons.
    pub max_effort: f64,
}

/// Failure to load, command or read a [`SceneSim`].
#[derive(Debug, Error)]
pub enum SceneSimError {
    /// The scene could not be loaded.
    #[error(transparent)]
    Asset(#[from] AssetError),
    /// The physics backend failed.
    #[error("physics: {0}")]
    Physics(#[from] PhysicsError),
    /// Nothing in the scene has this name.
    #[error("the scene has no {kind} named `{name}`; it has {known}")]
    UnknownName {
        /// What was looked for, such as `joint`.
        kind: &'static str,
        /// The name asked for.
        name: String,
        /// The names that exist.
        known: String,
    },
    /// A number was not usable, such as a command that is not finite.
    #[error("{0}")]
    InvalidValue(String),
    /// A recording could not be made, written or read.
    #[error("recording: {0}")]
    Recording(String),
}

/// A `.rne.scene.toml` scene with any number of robots, stepped by joint name.
///
/// Robots, objects, environment meshes and `LiDAR`s come from the scene's files,
/// and a step does what one step of `rne-asset run` does, so both give the same
/// motion for the same commands. Two robots with a joint or link of the same name
/// are told apart as `model_name/joint_name`.
#[derive(Debug)]
pub struct SceneSim {
    scene_path: PathBuf,
    bundle: SceneAssetBundle,
    backend: RapierBackend,
    physics_world: PhysicsWorldId,
    dt: SimDuration,
    world: World,
    sim_time: SimTime,
    commands: ActuatorCommandBuffer,
    drives: Vec<DifferentialDrive>,
    lidar_mounts: Vec<LidarMount>,
    robot_names: Vec<String>,
    joints: Vec<SceneJoint>,
    joint_names: Vec<String>,
    /// Links and scene objects by name, and robots by their base link.
    bodies: BTreeMap<String, Entity>,
    step_hz: f64,
    steps: u64,
    /// Commands since [`Self::reset_and_record`].
    recorded: Option<Vec<RecordedJointCommand>>,
}

#[derive(Clone, Copy, Debug)]
struct SceneJoint {
    entity: Entity,
    child_link: Entity,
    kind: JointKind,
    limits: SceneJointLimits,
    /// Measured position, not wrapped to one turn.
    position: f64,
    velocity: f64,
}

impl SceneSim {
    /// Loads a scene, to be stepped `step_hz` times per simulated second. The rate is
    /// rounded to a whole number. `seed` replaces the scene file's own.
    pub fn from_scene_path(
        scene_path: &Path,
        seed: Option<u64>,
        step_hz: f64,
    ) -> Result<Self, SceneSimError> {
        if !(1.0..=1.0e6).contains(&step_hz) {
            return Err(SceneSimError::InvalidValue(format!(
                "the step rate must be between 1 Hz and 1 MHz, not {step_hz}"
            )));
        }
        let mut bundle = load_scene_bundle(scene_path)?;
        if let Some(seed) = seed {
            bundle.scene.world.seed = seed;
        }
        let mut backend = RapierBackend::new();
        let physics_world = backend.create_world(PhysicsWorldDesc::default())?;
        let mut sim = Self {
            scene_path: scene_path.to_path_buf(),
            bundle,
            backend,
            physics_world,
            dt: SimDuration::from_hertz(Hertz::new(step_hz)),
            world: World::new(),
            sim_time: SimTime::ZERO,
            commands: ActuatorCommandBuffer::new(),
            drives: Vec::new(),
            lidar_mounts: Vec::new(),
            robot_names: Vec::new(),
            joints: Vec::new(),
            joint_names: Vec::new(),
            bodies: BTreeMap::new(),
            step_hz: step_hz.round(),
            steps: 0,
            recorded: None,
        };
        sim.spawn()?;
        Ok(sim)
    }

    /// Puts everything back where it started, at time zero and without commands.
    ///
    /// Stepping afterwards repeats a newly loaded scene exactly. `seed` replaces
    /// the current one.
    pub fn reset(&mut self, seed: Option<u64>) -> Result<(), SceneSimError> {
        if let Some(seed) = seed {
            self.bundle.scene.world.seed = seed;
        }
        self.recorded = None;
        self.backend.reset_world(self.physics_world)?;
        self.spawn()
    }

    /// Like [`Self::reset`], and keeps every command for [`Self::recording`] until
    /// the next reset.
    pub fn reset_and_record(&mut self, seed: Option<u64>) -> Result<(), SceneSimError> {
        self.reset(seed)?;
        self.recorded = Some(Vec::new());
        Ok(())
    }

    /// What happened since [`Self::reset_and_record`], without markers.
    pub fn recording(&self) -> Result<SceneRecording, SceneSimError> {
        let commands = self.recorded.clone().ok_or_else(|| {
            SceneSimError::Recording("nothing is being recorded; reset with recording first".into())
        })?;
        let scene = std::path::absolute(&self.scene_path)
            .map_err(|error| SceneSimError::Recording(error.to_string()))?;
        let end_positions_m = self
            .robot_names
            .iter()
            .map(|name| Ok((name.clone(), self.body_pose(name)?.translation.to_array())))
            .collect::<Result<_, SceneSimError>>()?;
        Ok(SceneRecording {
            version: SCENE_RECORDING_VERSION,
            scene,
            seed: self.bundle.scene.world.seed,
            step_hz: self.step_hz,
            steps: self.steps,
            commands,
            markers_m: Vec::new(),
            end_positions_m,
        })
    }

    fn spawn(&mut self) -> Result<(), SceneSimError> {
        let mut world = World::new();
        let spawned =
            spawn_scene_bundle(&mut world, &self.bundle, None, SpawnSceneOptions::default())?;
        let robots: Vec<(String, Entity)> = spawned
            .robots
            .iter()
            .map(|(name, robot)| (name.clone(), robot.robot))
            .collect();
        let unique: BTreeSet<&String> = robots.iter().map(|(name, _)| name).collect();
        if unique.len() != robots.len() {
            return Err(AssetError::Invalid {
                path: self.scene_path.display().to_string(),
                message: "robots must have different model_name values".into(),
            }
            .into());
        }
        // The scene's names, not the URDFs', which two robots can share.
        for (name, robot) in &robots {
            if let Some(mut robot) = world.get_mut::<Robot>(*robot) {
                robot.model_name.clone_from(name);
            }
        }
        self.drives = robots
            .iter()
            .filter_map(|(_, robot)| Some(world.get::<DiffDriveComponent>(*robot)?.0))
            .collect();
        self.lidar_mounts = lidar_mounts_from_spawned(&spawned.lidar_mounts);
        (self.joint_names, self.joints) = scene_joints(&world, &robots).into_iter().unzip();
        self.bodies = scene_bodies(&world, &robots);
        for (name, robot) in &spawned.robots {
            self.bodies.entry(name.clone()).or_insert(robot.base_link);
        }
        self.robot_names = robots.into_iter().map(|(name, _)| name).collect();
        self.sim_time = SimTime::ZERO;
        self.steps = 0;
        self.commands = ActuatorCommandBuffer::new();
        self.world = world;
        self.backend
            .sync_from_ecs(&mut self.world, self.physics_world)?;
        self.measure_joints();
        Ok(())
    }

    /// Sets what joints' motors do until their next command.
    ///
    /// Values beyond a joint's limits are cut to them. After an error, no joint has
    /// a new command.
    pub fn command_joints<'a>(
        &mut self,
        commands: impl IntoIterator<Item = (&'a str, SceneJointCommand)>,
    ) -> Result<(), SceneSimError> {
        let commands = commands
            .into_iter()
            .map(|(name, command)| self.checked_command(name, command))
            .collect::<Result<Vec<_>, _>>()?;
        for (joint, command) in commands {
            self.commands.push(command.for_joint(joint), self.sim_time);
            if let (Some(recorded), Some(robot), Some(name)) = (
                &mut self.recorded,
                self.world
                    .get::<Joint>(joint)
                    .and_then(|joint| self.world.get::<Robot>(joint.robot)),
                self.world.get::<Name>(joint),
            ) {
                recorded.push(RecordedJointCommand {
                    step: self.steps,
                    robot: robot.model_name.clone(),
                    joint: name.0.clone(),
                    command,
                });
            }
        }
        Ok(())
    }

    fn checked_command(
        &self,
        name: &str,
        command: SceneJointCommand,
    ) -> Result<(Entity, SceneJointCommand), SceneSimError> {
        let SceneJoint { entity, limits, .. } = self.joints[self.joint_index(name)?];
        let (SceneJointCommand::Position(value)
        | SceneJointCommand::Velocity(value)
        | SceneJointCommand::Effort(value)) = command;
        if !value.is_finite() {
            return Err(SceneSimError::InvalidValue(format!(
                "the command for joint `{name}` is {value}"
            )));
        }
        let command = match command {
            SceneJointCommand::Position(value) => {
                SceneJointCommand::Position(value.clamp(limits.lower, limits.upper))
            }
            SceneJointCommand::Velocity(value) => {
                SceneJointCommand::Velocity(value.clamp(-limits.max_velocity, limits.max_velocity))
            }
            SceneJointCommand::Effort(value) => {
                SceneJointCommand::Effort(value.clamp(-limits.max_effort, limits.max_effort))
            }
        };
        Ok((entity, command))
    }

    /// Advances the simulation by one time step.
    pub fn step(&mut self) -> Result<(), SceneSimError> {
        apply_actuator_commands(&mut self.world, &mut self.commands);
        sync_all_joint_motors_from_actuators(&mut self.world);
        differential_drive_kinematics(&mut self.world, &self.drives, self.dt);
        step_physics(
            &mut self.backend,
            &mut self.world,
            self.physics_world,
            self.dt,
        )?;
        sync_lidar_mounts(&mut self.world, &self.lidar_mounts);
        self.sim_time = self.sim_time + self.dt;
        self.steps += 1;
        self.measure_joints();
        Ok(())
    }

    fn measure_joints(&mut self) {
        for joint in &mut self.joints {
            let measured = self
                .backend
                .multibody_joint_position(self.physics_world, joint.child_link)
                .zip(
                    self.backend
                        .multibody_joint_velocity(self.physics_world, joint.child_link),
                );
            if let Some((position, velocity)) = measured {
                // The backend gives angles within one turn; continue from the last one.
                joint.position = if joint.kind == JointKind::Prismatic {
                    position
                } else {
                    position + TAU * ((joint.position - position) / TAU).round()
                };
                joint.velocity = velocity;
            } else if let Some(state) = self.world.get::<Joint>(joint.entity) {
                joint.position = state.position;
                joint.velocity = state.velocity;
            }
        }
    }

    /// Simulated time since the scene was loaded or reset.
    pub fn sim_time(&self) -> SimTime {
        self.sim_time
    }

    /// Length of one step.
    pub fn fixed_delta(&self) -> SimDuration {
        self.dt
    }

    /// The simulated world, for reading what this type does not offer.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// Robots' `model_name`s, in the scene file's order.
    pub fn robot_names(&self) -> &[String] {
        &self.robot_names
    }

    /// Names of the joints that move, sorted. Lists of joint values follow this order.
    pub fn joint_names(&self) -> &[String] {
        &self.joint_names
    }

    /// Limits of every joint in [`Self::joint_names`].
    pub fn joint_limits(&self) -> impl ExactSizeIterator<Item = SceneJointLimits> + '_ {
        self.joints.iter().map(|joint| joint.limits)
    }

    /// Position of every joint in [`Self::joint_names`], in radians or metres.
    ///
    /// These are measured, and an angle keeps counting past a full turn. Joints of
    /// a robot without `multibody = true` report their command instead.
    pub fn joint_positions(&self) -> impl ExactSizeIterator<Item = f64> + '_ {
        self.joints.iter().map(|joint| joint.position)
    }

    /// Velocity of every joint in [`Self::joint_names`], in radians or metres per
    /// second. The same exception as for [`Self::joint_positions`] holds.
    pub fn joint_velocities(&self) -> impl ExactSizeIterator<Item = f64> + '_ {
        self.joints.iter().map(|joint| joint.velocity)
    }

    /// Names that [`Self::body_pose`] knows, sorted: links, scene objects, and
    /// robots, which stand for their base links.
    pub fn body_names(&self) -> impl Iterator<Item = &str> {
        self.bodies.keys().map(String::as_str)
    }

    /// Where a link, object or robot is in the world.
    pub fn body_pose(&self, name: &str) -> Result<Transform3, SceneSimError> {
        let pose = world_transform_of(&self.world, self.body(name)?);
        Ok(Transform3 {
            translation: pose.translation,
            rotation: pose.rotation,
            scale: pose.scale,
        })
    }

    /// Linear (m/s) and angular (rad/s) velocity of a link, object or robot.
    pub fn body_velocity(&self, name: &str) -> Result<(Vec3, Vec3), SceneSimError> {
        let entity = self.body(name)?;
        let body = self.world.get::<RigidBody>(entity).ok_or_else(|| {
            SceneSimError::InvalidValue(format!("`{name}` has no rigid body, so no velocity"))
        })?;
        Ok((body.linear_velocity_m_s, body.angular_velocity_rad_s))
    }

    /// Whether two bodies pushed against each other in the last step.
    pub fn in_contact(&self, first: &str, second: &str) -> Result<bool, SceneSimError> {
        let (first, second) = (self.body(first)?, self.body(second)?);
        Ok(self
            .backend
            .contacts(self.physics_world)?
            .iter()
            .any(|contact| {
                let pair = [contact.entity_a, contact.entity_b].map(|part| self.body_of(part));
                contact.impulse > 0.0 && (pair == [first, second] || pair == [second, first])
            }))
    }

    /// The link that holds an extra collision part, or the entity itself.
    fn body_of(&self, part: Entity) -> Entity {
        let mut current = part;
        while self.world.get::<RigidBody>(current).is_none() {
            match self.world.get::<Parent>(current) {
                Some(parent) => current = parent.0,
                None => return part,
            }
        }
        current
    }

    /// What a robot's `LiDAR` sees now: one range in metres per ray, or infinity
    /// where nothing is in range.
    ///
    /// Rays are ordered by azimuth and, within one azimuth, from the lowest channel
    /// to the highest, so a robot's list always has the same length.
    pub fn lidar_ranges_m(&self, robot: &str) -> Result<Vec<f64>, SceneSimError> {
        let (lidar, spec) = self.lidar(robot)?;
        let origin_m =
            world_transform_of(&self.world, lidar).translation + Vec3::Y * spec.height_offset_m;
        let channels = usize::from(spec.channel_count.max(1));
        let mut ranges_m = vec![f64::INFINITY; spec.ray_count as usize * channels];
        let cloud = self.scan(lidar, &spec);
        for ((point_m, ray), channel) in cloud
            .points_m
            .iter()
            .zip(&cloud.ray_indices)
            .zip(&cloud.channel_indices)
        {
            let range_m = &mut ranges_m[*ray as usize * channels + usize::from(*channel)];
            *range_m = range_m.min(point_m.distance(origin_m));
        }
        Ok(ranges_m)
    }

    /// The points a robot's `LiDAR` hits now, in world coordinates.
    pub fn lidar_points_m(&self, robot: &str) -> Result<Vec<Vec3>, SceneSimError> {
        let (lidar, spec) = self.lidar(robot)?;
        Ok(self.scan(lidar, &spec).points_m)
    }

    fn scan(&self, lidar: Entity, spec: &LidarSpec) -> rne_data::PointCloud {
        sample_lidar_at_entity(&self.backend, self.physics_world, &self.world, lidar, spec)
    }

    fn lidar(&self, robot: &str) -> Result<(Entity, LidarSpec), SceneSimError> {
        let mut known = Vec::new();
        for mount in &self.lidar_mounts {
            let owner = self
                .world
                .get::<Link>(mount.base_link)
                .map(|link| link.robot);
            let Some(name) = self.robot_names.iter().find(|name| {
                let base = self.bodies.get(*name);
                let base = base.and_then(|base| self.world.get::<Link>(*base));
                base.map(|link| link.robot) == owner
            }) else {
                continue;
            };
            if name == robot {
                if let Some(Sensor {
                    kind: SensorKind::Lidar(spec),
                    ..
                }) = self.world.get::<Sensor>(mount.lidar)
                {
                    return Ok((mount.lidar, *spec));
                }
            }
            known.push(name.as_str());
        }
        Err(unknown("LiDAR on a robot", robot, known.into_iter()))
    }

    fn joint_index(&self, name: &str) -> Result<usize, SceneSimError> {
        self.joint_names
            .binary_search_by(|known| known.as_str().cmp(name))
            .map_err(|_| unknown("joint", name, self.joint_names.iter().map(String::as_str)))
    }

    fn body(&self, name: &str) -> Result<Entity, SceneSimError> {
        self.bodies
            .get(name)
            .copied()
            .ok_or_else(|| unknown("body", name, self.body_names()))
    }
}

fn unknown<'a>(
    kind: &'static str,
    name: &str,
    known: impl Iterator<Item = &'a str>,
) -> SceneSimError {
    let known: Vec<&str> = known.collect();
    SceneSimError::UnknownName {
        kind,
        name: name.to_owned(),
        known: if known.is_empty() {
            "none".into()
        } else {
            known.join(", ")
        },
    }
}

/// Names items plainly where that is clear, and as `robot/item` where two robots
/// share the name.
fn scene_names<T>(items: Vec<(String, String, T)>) -> BTreeMap<String, T> {
    let mut count: BTreeMap<String, usize> = BTreeMap::new();
    for (_, name, _) in &items {
        *count.entry(name.clone()).or_default() += 1;
    }
    items
        .into_iter()
        .map(|(robot, name, item)| {
            let shared = count[&name] > 1;
            (
                if shared {
                    format!("{robot}/{name}")
                } else {
                    name
                },
                item,
            )
        })
        .collect()
}

fn scene_joints(world: &World, robots: &[(String, Entity)]) -> BTreeMap<String, SceneJoint> {
    let actuated: BTreeSet<Entity> = world
        .iter_entities()
        .filter_map(|entity| entity.get::<Actuator>()?.joint)
        .collect();
    let joints = world
        .iter_entities()
        .filter_map(|entity| {
            let joint = entity.get::<Joint>()?;
            let (robot, _) = robots.iter().find(|(_, robot)| *robot == joint.robot)?;
            if joint.kind == JointKind::Fixed || !actuated.contains(&entity.id()) {
                return None;
            }
            // A turning joint has no end, whatever its file says.
            let bounded =
                joint.kind != JointKind::Continuous && joint.limits.lower <= joint.limits.upper;
            let limits = SceneJointLimits {
                lower: if bounded {
                    joint.limits.lower
                } else {
                    f64::NEG_INFINITY
                },
                upper: if bounded {
                    joint.limits.upper
                } else {
                    f64::INFINITY
                },
                max_velocity: joint.limits.max_velocity.max(0.0),
                max_effort: joint.limits.max_effort.max(0.0),
            };
            Some((
                robot.clone(),
                entity.get::<Name>()?.0.clone(),
                SceneJoint {
                    entity: entity.id(),
                    child_link: joint.child_link,
                    kind: joint.kind,
                    limits,
                    position: joint.position,
                    velocity: joint.velocity,
                },
            ))
        })
        .collect();
    scene_names(joints)
}

fn scene_bodies(world: &World, robots: &[(String, Entity)]) -> BTreeMap<String, Entity> {
    let links = world
        .iter_entities()
        .filter_map(|entity| {
            let link = entity.get::<Link>()?;
            let (robot, _) = robots.iter().find(|(_, robot)| *robot == link.robot)?;
            Some((robot.clone(), link.name.clone(), entity.id()))
        })
        .collect();
    let mut bodies = scene_names(links);
    for entity in world.iter_entities() {
        let is_object = entity.get::<Link>().is_none() && entity.get::<RigidBody>().is_some();
        if let (true, Some(name)) = (is_object, entity.get::<Name>()) {
            bodies.entry(name.0.clone()).or_insert(entity.id());
        }
    }
    bodies
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two copies of an arm-like robot in one scene, one of them under a `LiDAR`.
    fn write_scene(directory: &Path) -> PathBuf {
        let files = [
            (
                "swing.urdf",
                r#"<robot name="swing"><link name="base"/>
                <link name="arm"><inertial><origin xyz="0.2 0 0"/><mass value="1"/>
                  <inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
                  <collision><origin xyz="0.2 0 0"/><geometry><box size="0.4 0.05 0.05"/></geometry></collision></link>
                <joint name="swing" type="revolute"><parent link="base"/><child link="arm"/>
                  <axis xyz="0 0 1"/><limit lower="-1" upper="2" effort="50" velocity="4"/></joint>
                </robot>"#
                    .to_owned(),
            ),
            ("a.rne.robot.toml", robot("a", 0.0, "\n[lidar]\nmount_offset_m = [0.0, 0.0, 0.1]\nray_count = 5\nchannel_count = 2\nmax_elevation_rad = 0.05\nmax_range_m = 5.0\n")),
            ("b.rne.robot.toml", robot("b", 3.0, "")),
            (
                "main.rne.scene.toml",
                "[world]\nseed = 1\n[ground]\nenabled = true\n\
                 [[robots]]\npath = \"a.rne.robot.toml\"\n[[robots]]\npath = \"b.rne.robot.toml\"\n\
                 [[objects]]\nname = \"wall\"\ntranslation_m = [2.05, 1.0, 0.0]\n\
                 collision = { shape = \"box\", size_m = [0.1, 2.0, 1.0] }\n\
                 visual = { shape = \"box\", size_m = [0.1, 2.0, 1.0] }\n"
                    .to_owned(),
            ),
        ];
        for (name, text) in files {
            std::fs::write(directory.join(name), text).unwrap();
        }
        directory.join("main.rne.scene.toml")
    }

    fn robot(name: &str, x_m: f64, extra: &str) -> String {
        format!(
            "kind = \"urdf\"\nmodel_name = \"{name}\"\n[urdf]\npath = \"swing.urdf\"\n\
             base_body_type = \"fixed\"\ninitial_translation_m = [{x_m:?}, 1.0, 0.0]\n\
             initial_rotation_rpy = [-1.5707963267948966, 0.0, 0.0]\narticulation = true\n\
             multibody = true\nuse_joint_origin_rpy = true\n\
             use_declared_inertial_masses = true\n{extra}"
        )
    }

    fn load(directory: &Path) -> SceneSim {
        SceneSim::from_scene_path(&write_scene(directory), Some(7), 240.0).unwrap()
    }

    fn run(sim: &mut SceneSim, steps: usize) {
        for _ in 0..steps {
            sim.step().unwrap();
        }
    }

    #[test]
    fn robots_sharing_joint_names_are_commanded_apart_and_measured() {
        let dir = tempfile::tempdir().unwrap();
        let mut sim = load(dir.path());
        assert_eq!(sim.joint_names(), ["a/swing", "b/swing"]);
        assert_eq!(sim.robot_names(), ["a", "b"]);
        // Past the upper limit of 2 rad, so it stops there.
        sim.command_joints([("a/swing", SceneJointCommand::Position(9.0))])
            .unwrap();
        run(&mut sim, 480);
        let positions: Vec<f64> = sim.joint_positions().collect();
        assert!((positions[0] - 2.0).abs() < 0.05, "{positions:?}");
        assert!(positions[1].abs() < 0.05, "{positions:?}");

        sim.command_joints([("b/swing", SceneJointCommand::Velocity(0.5))])
            .unwrap();
        run(&mut sim, 240);
        let velocity = sim.joint_velocities().nth(1).unwrap();
        assert!((velocity - 0.5).abs() < 0.05, "{velocity}");
    }

    #[test]
    fn reset_repeats_a_new_scene_exactly() {
        let dir = tempfile::tempdir().unwrap();
        let mut sim = load(dir.path());
        let episode = |sim: &mut SceneSim| {
            sim.command_joints([("a/swing", SceneJointCommand::Position(1.0))])
                .unwrap();
            run(sim, 60);
            let joints: Vec<f64> = sim
                .joint_positions()
                .chain(sim.joint_velocities())
                .collect();
            (joints, sim.body_pose("a/arm").unwrap(), sim.sim_time())
        };
        let first = episode(&mut sim);
        sim.reset(None).unwrap();
        assert_eq!(sim.sim_time(), SimTime::ZERO);
        assert_eq!(sim.joint_positions().next(), Some(0.0));
        assert_eq!(episode(&mut sim), first);
        assert_eq!(episode(&mut load(dir.path())), first);
    }

    #[test]
    fn recording_repeats_the_episode_after_a_round_trip() {
        let dir = tempfile::tempdir().unwrap();
        let mut sim = load(dir.path());
        assert!(sim.recording().is_err());
        sim.reset_and_record(Some(3)).unwrap();
        for step in 0..50 {
            sim.command_joints([
                (
                    "a/swing",
                    SceneJointCommand::Position(f64::from(step) * 0.1),
                ),
                ("b/swing", SceneJointCommand::Effort(0.1 / 3.0)),
            ])
            .unwrap();
            run(&mut sim, 2);
        }
        let path = dir.path().join("out/episode.rne-recording");
        sim.recording().unwrap().write_json(&path).unwrap();
        let recording = SceneRecording::read_json(&path).unwrap();
        assert_eq!(recording, sim.recording().unwrap());
        assert_eq!((recording.steps, recording.seed), (100, 3));
        // The position limit of 2 rad is already applied.
        let last = &recording.commands[98];
        assert_eq!(
            (last.step, &*last.robot, &*last.joint, last.command),
            (98, "a", "swing", SceneJointCommand::Position(2.0))
        );
        sim.reset(None).unwrap();
        assert!(sim.recording().is_err());
    }

    #[test]
    fn lidar_ranges_have_a_fixed_length_and_miss_as_infinity() {
        let dir = tempfile::tempdir().unwrap();
        let sim = load(dir.path());
        let ranges_m = sim.lidar_ranges_m("a").unwrap();
        // Five azimuths a quarter turn apart, two channels each; the wall is 2 m along +X.
        assert_eq!(ranges_m.len(), 10);
        let ahead: Vec<_> = ranges_m.iter().filter(|range| range.is_finite()).collect();
        assert!((ahead[0] - 2.0).abs() < 1e-3, "{ranges_m:?}");
        assert_eq!(sim.lidar_points_m("a").unwrap().len(), ahead.len());
        let error = sim.lidar_ranges_m("b").unwrap_err().to_string();
        assert!(
            error.contains("LiDAR") && error.contains("it has a"),
            "{error}"
        );
    }

    #[test]
    fn wrong_names_and_values_are_explained() {
        let dir = tempfile::tempdir().unwrap();
        let mut sim = load(dir.path());
        let error = sim
            .command_joints([("swing", SceneJointCommand::Position(0.0))])
            .unwrap_err()
            .to_string();
        assert!(error.contains("a/swing, b/swing"), "{error}");
        assert!(sim
            .command_joints([("a/swing", SceneJointCommand::Effort(f64::NAN))])
            .is_err());
        assert!(SceneSim::from_scene_path(&write_scene(dir.path()), None, 0.0).is_err());
        assert!(sim.body_pose("wall").is_ok());
        assert!(sim.body_pose("nothing").is_err());
        assert!(!sim.in_contact("a/arm", "wall").unwrap());
    }

    #[test]
    fn diff_drive_robots_are_driven_by_their_wheels_too() {
        let scene = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/scenes/mesh_diff_drive.rne.scene.toml");
        let mut sim = SceneSim::from_scene_path(&scene, None, 60.0).unwrap();
        let robot = sim.robot_names()[0].clone();
        let start_m = sim.body_pose(&robot).unwrap().translation;
        for joint in sim.joint_names().to_vec() {
            sim.command_joints([(joint.as_str(), SceneJointCommand::Velocity(5.0))])
                .unwrap();
        }
        run(&mut sim, 60);
        let moved_m = sim.body_pose(&robot).unwrap().translation - start_m;
        assert!((moved_m.x - 0.5).abs() < 0.02, "{moved_m}");
    }
}
