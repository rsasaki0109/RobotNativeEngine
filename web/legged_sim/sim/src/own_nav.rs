//! Your own navigation in place of the built-in one: what it is told (the LiDAR's points and the
//! robot's sensors, never the truth) and what it answers (a speed for the built-in gait).
//!
//! Everything is in the map's frame, which is the odometry's too: level, with its origin on the
//! ground below the body when the program took over, and x along its heading then.

use crate::nav::{self, State};
use crate::odometry::Odometry;
use crate::own::{Array, Frame, ImuSample};
use crate::sim::DT_S;
use rne_locomotion::Quadruped;
use rne_math::{Quat, Vec3};
use rne_nav::Pose2d;
use serde::{Deserialize, Serialize};

/// Longest path and reason taken.
const MOST_PATH_POINTS: usize = 2000;
const MOST_REASON_CHARS: usize = 200;

/// What the program is asked to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Task {
    /// Nothing: you drive it, or it stands.
    Idle,
    /// To walk to the goal.
    Goto,
}

/// What the program is told each time, besides the arrays' bytes and the IMU samples.
#[derive(Clone, Debug, Serialize)]
pub struct Info {
    /// See [`Task`].
    pub task: Task,
    /// Grows with each task given.
    pub task_id: u32,
    /// Where to go, in the map's frame.
    pub goal: Option<[f64; 2]>,
    /// The places to go to after that one, if it is on a round.
    pub later: Vec<[f64; 2]>,
    /// How fast to go, in m/s.
    pub speed: f64,
    /// The command the gait follows now: forward, left (m/s) and turning left (rad/s).
    pub command: [f64; 3],
    /// How often the robot got up or was set on its feet. When it grows, the odometry goes on from where it
    /// fell, but the robot lay somewhere up to a metre from there, and its heading is a little off.
    pub resets: u32,
    /// The arrays, in the order of their bytes.
    pub arrays: [Array; 5],
}

/// The program's answer, which holds until the next.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(default)]
pub struct Reply {
    /// Speed for the gait: forward and left in m/s, turning left in rad/s. Without it, it stands.
    pub command: Option<[f64; 3]>,
    /// How the task goes; `driving` if absent.
    pub status: Option<Progress>,
    /// Why it failed.
    pub reason: Option<String>,
    /// Its estimate of x, y and heading at the frame's moment, to draw and measure.
    pub pose: Option<[f64; 3]>,
    /// Its path, to draw.
    pub path: Option<Vec<[f64; 2]>>,
}

/// See [`Reply::status`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Progress {
    /// On its way.
    Driving,
    /// It is there.
    Done,
    /// It gives up.
    Failed,
}

/// Your own navigation's side of a run.
pub struct OwnNav {
    odometry: Odometry,
    task_id: u32,
    goal: Option<[f64; 2]>,
    later: Vec<[f64; 2]>,
    speed_m_s: f64,
    state: State,
    reason: Option<String>,
    command: [f64; 3],
    pose: Option<Pose2d>,
    path: Vec<Pose2d>,
    /// Gathered since the last frame, one entry (or row) for each physics step.
    imu: Vec<ImuSample>,
    odometry_rows: Vec<f64>,
    q: Vec<f32>,
    dq: Vec<f32>,
    foot_force: Vec<f32>,
    /// Rows of x, y and z in the body's frame, and the step it was measured in.
    returns: Vec<f32>,
    /// The same points in the odometry's frame.
    gathered: Vec<Vec3>,
    /// Of the last frame sent: its points, its odometry and its task.
    asked: (Vec<Vec3>, Pose2d, u32),
    /// Those points in the map's frame, by the program's own estimate.
    shown: Vec<Vec3>,
    /// What the LiDAR has seen so far, laid down by that estimate; see [`nav::Nav::picture`].
    picture: Vec<u8>,
}

impl OwnNav {
    /// For a robot standing with joint angles `q`.
    pub fn new(go2: &Quadruped, q: [f64; 12]) -> Self {
        let odometry = Odometry::new(go2, q);
        let at = odometry.pose();
        Self {
            odometry,
            task_id: 0,
            goal: None,
            later: Vec::new(),
            speed_m_s: 0.0,
            state: State::Idle,
            reason: None,
            command: [0.0; 3],
            pose: None,
            path: Vec::new(),
            imu: Vec::new(),
            odometry_rows: Vec::new(),
            q: Vec::new(),
            dq: Vec::new(),
            foot_force: Vec::new(),
            returns: Vec::new(),
            gathered: Vec::new(),
            asked: (Vec::new(), at, 0),
            shown: Vec::new(),
            picture: vec![0; nav::CELLS[0] * nav::CELLS[1]],
        }
    }

    /// Gives it a goal, or none.
    pub fn set_goal(&mut self, goal: Option<[f64; 2]>, speed_m_s: f64) {
        self.task_id += 1;
        self.goal = goal;
        self.later.clear();
        self.speed_m_s = speed_m_s;
        self.state = if goal.is_some() {
            State::Walking
        } else {
            State::Idle
        };
        self.reason = None;
        self.command = [0.0; 3];
        self.path.clear();
    }

    /// Says where it goes after the goal.
    pub fn set_later(&mut self, places: Vec<[f64; 2]>) {
        self.later = places;
    }

    /// See [`Odometry::tumble`].
    pub fn tumble(&mut self, imu: &ImuSample) {
        self.odometry.tumble(imu);
    }

    /// It stands again after a fall.
    pub fn stand_again(&mut self, attitude: Quat) {
        self.odometry.stand(attitude);
        self.imu.clear();
        self.odometry_rows.clear();
        self.gathered.clear();
        for values in [
            &mut self.q,
            &mut self.dq,
            &mut self.foot_force,
            &mut self.returns,
        ] {
            values.clear();
        }
    }

    /// Takes in one physics step's sensor readings, the LiDAR's returns in the body's frame.
    pub fn step(&mut self, go2: &Quadruped, frame: &Frame, imu: &ImuSample, returns: &[Vec3]) {
        self.odometry.step(go2, frame, imu);
        let (at, turned) = (self.odometry.position_m, self.odometry.attitude);
        let row = self.imu.len() as f32;
        self.imu.push(*imu);
        self.odometry_rows
            .extend([at.x, at.y, at.z, turned.x, turned.y, turned.z, turned.w]);
        let narrow = |value: &f64| *value as f32;
        self.q.extend(frame.q.iter().map(narrow));
        self.dq.extend(frame.dq.iter().map(narrow));
        self.foot_force.extend(frame.foot_force.iter().map(narrow));
        for point in returns {
            self.returns
                .extend([point.x as f32, point.y as f32, point.z as f32, row]);
            self.gathered.push(at + turned * *point);
        }
    }

    /// What the program is told now, the bytes of its arrays, and the IMU samples; `None` before
    /// anything was measured since the last time.
    pub fn frame(
        &mut self,
        command: [f64; 3],
        resets: u32,
    ) -> Option<(Info, Vec<u8>, Vec<ImuSample>)> {
        let steps = self.imu.len();
        if steps == 0 {
            return None;
        }
        let array = |name, dtype, shape| Array { name, dtype, shape };
        let info = Info {
            task: if self.state == State::Walking {
                Task::Goto
            } else {
                Task::Idle
            },
            task_id: self.task_id,
            goal: self.goal,
            later: self.later.clone(),
            speed: self.speed_m_s,
            command,
            resets,
            arrays: [
                array("odometry", "<f8", [steps, 7]),
                array("q", "<f4", [steps, 12]),
                array("dq", "<f4", [steps, 12]),
                array("foot_force", "<f4", [steps, 4]),
                array("points", "<f4", [self.returns.len() / 4, 4]),
            ],
        };
        let mut bytes = Vec::new();
        bytes.extend(self.odometry_rows.drain(..).flat_map(f64::to_le_bytes));
        for values in [
            &mut self.q,
            &mut self.dq,
            &mut self.foot_force,
            &mut self.returns,
        ] {
            bytes.extend(values.drain(..).flat_map(f32::to_le_bytes));
        }
        self.asked = (
            std::mem::take(&mut self.gathered),
            self.odometry.pose(),
            self.task_id,
        );
        Some((info, bytes, std::mem::take(&mut self.imu)))
    }

    /// Takes the answer to the last frame, or says what is wrong with it.
    pub fn reply(&mut self, reply: Reply) -> Result<(), String> {
        let path = reply.path.unwrap_or_default();
        let numbers = reply.command.iter().chain(&reply.pose).flatten();
        if !numbers.chain(path.iter().flatten()).all(|v| v.is_finite()) {
            return Err("the answer has a number that is not finite".to_owned());
        }
        if path.len() > MOST_PATH_POINTS {
            return Err(format!("the path has more than {MOST_PATH_POINTS} points"));
        }
        self.pose = reply.pose.map(|[x, y, yaw]| Pose2d::new(x, y, yaw));
        self.lay_down();
        // One that was given a new goal meanwhile has not answered to it.
        if self.asked.2 != self.task_id || self.state != State::Walking {
            return Ok(());
        }
        self.path = path
            .into_iter()
            .map(|[x, y]| Pose2d::new(x, y, 0.0))
            .collect();
        self.command = reply.command.unwrap_or_default();
        self.state = match reply.status.unwrap_or(Progress::Driving) {
            Progress::Driving => return Ok(()),
            Progress::Done => State::Arrived,
            Progress::Failed => State::Failed,
        };
        self.reason = reply
            .reason
            .map(|reason| reason.chars().take(MOST_REASON_CHARS).collect());
        self.command = [0.0; 3];
        self.path.clear();
        Ok(())
    }

    /// Puts the last frame's points where the program's estimate says they are.
    fn lay_down(&mut self) {
        let (points, odometry, _) = &self.asked;
        let to_map = self.pose.unwrap_or(*odometry).compose(odometry.inverse());
        self.shown = points
            .iter()
            .map(|point| {
                let flat = to_map.transform_point(Vec3::new(point.x, point.y, 0.0));
                Vec3::new(flat.x, flat.y, point.z)
            })
            .collect();
        for point in &self.shown {
            if let Some(index) = nav::index(*point) {
                self.picture[index] = nav::height_byte(point.z);
            }
        }
    }

    /// The command for the gait.
    pub fn command(&self) -> [f64; 3] {
        self.command
    }

    /// How the task goes.
    pub fn state(&self) -> State {
        self.state
    }

    /// Why it failed, if it did and said so.
    pub fn reason(&self) -> Option<&str> {
        self.reason.as_deref()
    }

    /// The goal.
    pub fn goal(&self) -> Option<[f64; 2]> {
        self.goal
    }

    /// Its last estimate of where the body is, moved on by the odometry since.
    pub fn pose(&self) -> Option<Pose2d> {
        let since = self.asked.1.inverse().compose(self.odometry.pose());
        self.pose.map(|pose| pose.compose(since))
    }

    /// Its path.
    pub fn path(&self) -> &[Pose2d] {
        &self.path
    }

    /// The LiDAR's points of the last frame.
    pub fn points(&self) -> &[Vec3] {
        &self.shown
    }

    /// As [`nav::Nav::picture`], without what is too high: only the program knows that.
    pub fn picture(&self) -> &[u8] {
        &self.picture
    }
}

/// What the program is told once, besides [`crate::own::about`]'s.
pub fn about() -> serde_json::Value {
    serde_json::json!({
        "frame_period_s": nav::FRAME_S,
        "steps": (nav::FRAME_S / DT_S).round() as usize,
        "max_command": crate::sim::MAX_COMMAND,
        "max_step_m": nav::MAX_STEP_M,
    })
}
