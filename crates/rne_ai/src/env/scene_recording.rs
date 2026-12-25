//! What a [`SceneSim`](super::SceneSim) was told to do, to be simulated again.

use super::{SceneJointCommand, SceneSimError};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// Ending of a recording's file name.
pub const SCENE_RECORDING_EXTENSION: &str = "rne-recording";
/// Version of the recording files this engine writes and reads.
pub const SCENE_RECORDING_VERSION: u32 = 1;

/// The commands of one episode of a [`SceneSim`](super::SceneSim).
///
/// Simulating the same scene with them gives the same motion again, which
/// `rne-asset preview` does to draw it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SceneRecording {
    /// [`SCENE_RECORDING_VERSION`].
    pub version: u32,
    /// Absolute path of the scene file.
    pub scene: PathBuf,
    /// World seed.
    pub seed: u64,
    /// Steps per simulated second.
    pub step_hz: f64,
    /// Number of steps in the episode.
    pub steps: u64,
    /// Commands in the order they were given.
    pub commands: Vec<RecordedJointCommand>,
    /// Points to mark in a drawing, such as a goal, in the world in metres.
    pub markers_m: Vec<[f64; 3]>,
    /// Where each robot's base link ended up, in metres, to notice when simulating
    /// again went differently.
    pub end_positions_m: Vec<(String, [f64; 3])>,
}

/// One command in a [`SceneRecording`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RecordedJointCommand {
    /// Number of steps taken before the command.
    pub step: u64,
    /// `model_name` of the robot.
    pub robot: String,
    /// Joint name within the robot.
    pub joint: String,
    /// The command, already cut to the joint's limits.
    pub command: SceneJointCommand,
}

impl SceneRecording {
    /// Writes the recording as JSON.
    pub fn write_json(&self, path: &Path) -> Result<(), SceneSimError> {
        let failed = |error: &dyn std::fmt::Display| {
            SceneSimError::Recording(format!("write {}: {error}", path.display()))
        };
        let text = serde_json::to_string(self).map_err(|error| failed(&error))?;
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|error| failed(&error))?;
        }
        std::fs::write(path, text).map_err(|error| failed(&error))
    }

    /// Reads a recording and checks that it can be simulated.
    pub fn read_json(path: &Path) -> Result<Self, SceneSimError> {
        let failed = |error: &dyn std::fmt::Display| {
            SceneSimError::Recording(format!("read {}: {error}", path.display()))
        };
        let text = std::fs::read_to_string(path).map_err(|error| failed(&error))?;
        let recording: Self = serde_json::from_str(&text).map_err(|error| failed(&error))?;
        if recording.version != SCENE_RECORDING_VERSION {
            return Err(failed(&format!(
                "version {} is not supported, only {SCENE_RECORDING_VERSION}",
                recording.version
            )));
        }
        if !recording.step_hz.is_finite() || recording.step_hz < 1.0 {
            return Err(failed(&"step_hz must be at least 1"));
        }
        if !recording.commands.is_sorted_by_key(|command| command.step) {
            return Err(failed(&"the commands must be in the order of their steps"));
        }
        Ok(recording)
    }
}
