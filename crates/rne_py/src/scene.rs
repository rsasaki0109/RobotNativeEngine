//! Python access to any scene file.

use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use rne_ai::{SceneJointCommand, SceneSim, SceneSimError, SCENE_RECORDING_EXTENSION};
use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;

/// Position in metres and rotation as an (x, y, z, w) quaternion.
type Pose = ((f64, f64, f64), (f64, f64, f64, f64));

type Vector = (f64, f64, f64);

fn to_py(error: SceneSimError) -> PyErr {
    match error {
        SceneSimError::Physics(_) => PyRuntimeError::new_err(error.to_string()),
        _ => PyValueError::new_err(error.to_string()),
    }
}

/// Your own robots and environment: any `.rne.scene.toml`, such as the one
/// `rne-asset new` writes.
///
/// Joints are commanded and read by name. Units are metres, radians and seconds,
/// or metres and newtons for a sliding joint, and +Y is up. The same commands
/// always give the same motion. `hz` is the number of physics steps per second.
/// Other Python threads run while a scene steps, resets or scans, so threads can
/// simulate several scenes at once, each its own.
#[pyclass(name = "SceneSim")]
pub(crate) struct PySceneSim {
    inner: SceneSim,
}

#[pymethods]
impl PySceneSim {
    #[new]
    #[pyo3(signature = (scene_path, hz=240.0, seed=None))]
    fn new(scene_path: PathBuf, hz: f64, seed: Option<u64>) -> PyResult<Self> {
        SceneSim::from_scene_path(&scene_path, seed, hz)
            .map(|inner| Self { inner })
            .map_err(to_py)
    }

    /// Puts everything back where it started. `seed` replaces the current one.
    /// `record` keeps every command until the next reset, for `save_recording`.
    #[pyo3(signature = (seed=None, record=false))]
    fn reset(&mut self, py: Python<'_>, seed: Option<u64>, record: bool) -> PyResult<()> {
        py.detach(|| {
            if record {
                self.inner.reset_and_record(seed)
            } else {
                self.inner.reset(seed)
            }
        })
        .map_err(to_py)
    }

    /// Saves what happened since `reset(record=True)`, which
    /// `rne-asset preview` simulates again and draws. The file name must end in
    /// `.rne-recording`. `markers` are (x, y, z) points to mark, such as a goal.
    #[pyo3(signature = (path, markers=None))]
    fn save_recording(&self, path: PathBuf, markers: Option<Vec<[f64; 3]>>) -> PyResult<()> {
        if path
            .extension()
            .is_none_or(|end| end != SCENE_RECORDING_EXTENSION)
        {
            return Err(PyValueError::new_err(format!(
                "the file name must end in .{SCENE_RECORDING_EXTENSION}: {}",
                path.display()
            )));
        }
        let markers = markers.unwrap_or_default();
        if markers.iter().flatten().any(|value| !value.is_finite()) {
            return Err(PyValueError::new_err("markers must be finite"));
        }
        let mut recording = self.inner.recording().map_err(to_py)?;
        recording.markers_m = markers;
        recording.write_json(&path).map_err(to_py)
    }

    /// Commands joints by name, then advances `steps` physics steps.
    ///
    /// Each argument is a dict from joint name to value. A joint keeps its last
    /// command until it gets another one, and values beyond its limits are cut.
    #[pyo3(signature = (positions=None, velocities=None, efforts=None, steps=1))]
    fn step(
        &mut self,
        py: Python<'_>,
        positions: Option<BTreeMap<String, f64>>,
        velocities: Option<BTreeMap<String, f64>>,
        efforts: Option<BTreeMap<String, f64>>,
        steps: u32,
    ) -> PyResult<()> {
        type ToCommand = fn(f64) -> SceneJointCommand;
        let groups: [(_, ToCommand); 3] = [
            (positions, SceneJointCommand::Position),
            (velocities, SceneJointCommand::Velocity),
            (efforts, SceneJointCommand::Effort),
        ];
        let commands: Vec<(String, SceneJointCommand)> = groups
            .into_iter()
            .flat_map(|(values, command)| {
                let values = values.unwrap_or_default().into_iter();
                values.map(move |(joint, value)| (joint, command(value)))
            })
            .collect();
        let mut seen = BTreeSet::new();
        if let Some((joint, _)) = commands.iter().find(|(joint, _)| !seen.insert(joint)) {
            return Err(PyValueError::new_err(format!(
                "joint `{joint}` has more than one command; give a position, a velocity or an effort"
            )));
        }
        let commands = commands.iter().map(|(name, command)| (&**name, *command));
        self.inner.command_joints(commands).map_err(to_py)?;
        py.detach(|| (0..steps).try_for_each(|_| self.inner.step()))
            .map_err(to_py)
    }

    /// Simulated seconds since the scene was loaded or reset.
    #[getter]
    fn time_s(&self) -> f64 {
        self.inner.sim_time().as_seconds().value()
    }

    /// Seconds in one physics step.
    #[getter]
    fn fixed_delta_s(&self) -> f64 {
        self.inner.fixed_delta().as_seconds().value()
    }

    /// `model_name` of every robot, in the scene file's order.
    #[getter]
    fn robot_names(&self) -> Vec<String> {
        self.inner.robot_names().to_vec()
    }

    /// Names of the joints that move, sorted. Lists of joint values follow this
    /// order. Joints two robots share are named `model_name/joint_name`.
    #[getter]
    fn joint_names(&self) -> Vec<String> {
        self.inner.joint_names().to_vec()
    }

    /// Lowest and highest position of each joint, infinite where it has no end.
    #[getter]
    fn joint_position_limits(&self) -> Vec<(f64, f64)> {
        let limits = self.inner.joint_limits();
        limits.map(|limits| (limits.lower, limits.upper)).collect()
    }

    /// Highest speed of each joint.
    #[getter]
    fn joint_velocity_limits(&self) -> Vec<f64> {
        let limits = self.inner.joint_limits();
        limits.map(|limits| limits.max_velocity).collect()
    }

    /// Highest effort of each joint, in newton-metres or newtons.
    #[getter]
    fn joint_effort_limits(&self) -> Vec<f64> {
        let limits = self.inner.joint_limits();
        limits.map(|limits| limits.max_effort).collect()
    }

    /// Measured position of each joint. Angles keep counting past a full turn.
    #[getter]
    fn joint_positions(&self) -> Vec<f64> {
        self.inner.joint_positions().collect()
    }

    /// Measured velocity of each joint.
    #[getter]
    fn joint_velocities(&self) -> Vec<f64> {
        self.inner.joint_velocities().collect()
    }

    /// Names the `body` methods know: robots, their links, and scene objects.
    #[getter]
    fn body_names(&self) -> Vec<String> {
        self.inner.body_names().map(str::to_owned).collect()
    }

    /// Position (x, y, z) and rotation quaternion (x, y, z, w) in the world.
    fn body_pose(&self, name: &str) -> PyResult<Pose> {
        let pose = self.inner.body_pose(name).map_err(to_py)?;
        let (position, rotation) = (pose.translation, pose.rotation);
        Ok((
            (position.x, position.y, position.z),
            (rotation.x, rotation.y, rotation.z, rotation.w),
        ))
    }

    /// Linear (m/s) and angular (rad/s) velocity in the world.
    fn body_velocity(&self, name: &str) -> PyResult<(Vector, Vector)> {
        let (linear, angular) = self.inner.body_velocity(name).map_err(to_py)?;
        Ok((
            (linear.x, linear.y, linear.z),
            (angular.x, angular.y, angular.z),
        ))
    }

    /// Whether two bodies pushed against each other in the last physics step.
    fn in_contact(&self, first: &str, second: &str) -> PyResult<bool> {
        self.inner.in_contact(first, second).map_err(to_py)
    }

    /// Scans with a robot's LiDAR now: metres per ray, infinity where it hits
    /// nothing. The list always has the same length. The default is the scene's
    /// first robot.
    #[pyo3(signature = (robot=None))]
    fn lidar_ranges_m(&self, py: Python<'_>, robot: Option<&str>) -> PyResult<Vec<f64>> {
        let robot = self.robot_or_first(robot);
        py.detach(|| self.inner.lidar_ranges_m(robot))
            .map_err(to_py)
    }

    /// Scans with a robot's LiDAR now and returns the hit points in the world.
    /// The default is the scene's first robot.
    #[pyo3(signature = (robot=None))]
    fn lidar_points_m(&self, py: Python<'_>, robot: Option<&str>) -> PyResult<Vec<Vector>> {
        let robot = self.robot_or_first(robot);
        let points = py
            .detach(|| self.inner.lidar_points_m(robot))
            .map_err(to_py)?;
        Ok(points.iter().map(|p| (p.x, p.y, p.z)).collect())
    }
}

impl PySceneSim {
    fn robot_or_first<'a>(&'a self, robot: Option<&'a str>) -> &'a str {
        let first = self.inner.robot_names().first().map(String::as_str);
        robot.or(first).unwrap_or_default()
    }
}
