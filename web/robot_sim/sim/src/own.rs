//! Your own program in place of the built-in navigation, the built-in pick and place, or both:
//! what it is told after each LiDAR scan, and what it answers (protocol: web/bridge/README.md). It
//! gets what the robot itself knows (sensors, joints, odometry, and the built-in SLAM's map and
//! pose for those who only want to plan), never the truth. It names the kinds of task it takes; the
//! rest stay with the built-in ones. Poses of the robot and places are in the map frame, where the
//! robot started; the hand's are in the base's, with z above the floor.

use crate::arm::{self, forward, top_down, within_limits};
use crate::autonomy::{NavState, Task, MAX_SPEED, MAX_TURN, RESOLUTION_M};
use crate::manip::{Job, Stage};
use crate::robot::{ARM_RATE, BASE_Z, FOOTPRINT_R, HALF_SIZE, LIDAR_AT, MAX_GAP_M};
use crate::robot::{MIN_GRIP_N, STALL_N};
use crate::sensors::{self, Depth, DEPTH_H, DEPTH_MAX_M, DEPTH_W, WRIST_H, WRIST_W};
use crate::sim::{Sim, ACCEL, ANG_ACCEL};
use rne_nav::{GridCoord, Pose2d};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

/// The map is sent at most this often, when it has changed.
const MAP_EVERY_S: f64 = 0.5;
/// Longest path taken for drawing.
const MAX_PATH: usize = 2000;
/// Longest reason or note taken, characters.
const MAX_TEXT: usize = 200;
/// The kinds of task there are; a program that names none takes the first two.
pub const TASKS: [&str; 6] = ["goto", "explore", "pick", "place", "fetch", "tidy"];

/// What the outside program is asked to do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OwnTask {
    Idle,
    /// Go to a map-frame point.
    GoTo([f64; 2]),
    Explore,
    /// Pick something up, put down what is held, or both; places are map-frame points.
    Job(Job),
    /// Bring all of some kinds of thing, a bit each, to around a map-frame point.
    Tidy {
        at: [f64; 2],
        wanted: u32,
    },
}

impl OwnTask {
    fn kind(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::GoTo(_) => "goto",
            Self::Explore => "explore",
            Self::Job(job) => job.kind(),
            Self::Tidy { .. } => "tidy",
        }
    }

    /// Whether it is one for the arm.
    pub(crate) fn handles(self) -> bool {
        matches!(self, Self::Job(_) | Self::Tidy { .. })
    }

    fn item(self) -> Option<usize> {
        match self {
            Self::Job(job) => job.item(),
            _ => None,
        }
    }

    fn place(self) -> Option<[f64; 2]> {
        match self {
            Self::Job(job) => job.place(),
            Self::Tidy { at, .. } => Some(at),
            _ => None,
        }
    }
}

/// Where it asks the built-in navigation to take the base.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum DriveTo {
    /// Map-frame x, y and the yaw to end up at.
    Pose([f64; 3]),
    Point([f64; 2]),
    Named(Named),
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Named {
    Explore,
}

/// Where it wants the hand, pointing down: the point between the fingers in the base's frame, z
/// above the floor.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum Hand {
    /// With the fingers across a cube turned by the fourth number.
    Turned([f32; 4]),
    /// With the wrist's roll as it is.
    At([f32; 3]),
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Grip {
    Open,
    Close,
}

/// A job's kind, item and place, how it goes, and how often it had to try again.
pub(crate) type JobState = (&'static str, Option<usize>, Option<[f64; 2]>, Stage, u32);

/// The outside program, while it is connected.
pub struct Own {
    /// The kinds of task it takes, of [`TASKS`].
    takes: Vec<&'static str>,
    pub task: OwnTask,
    /// Counts the tasks given, so that the same goal twice is seen as two.
    task_id: u32,
    pub state: NavState,
    pub command: (f64, f64),
    /// Map-frame points, for drawing.
    pub path: Vec<[f64; 2]>,
    /// Its own estimate of the robot's pose, if it gives one.
    pub pose: Option<Pose2d>,
    sent_map: Option<(u64, f64)>,
    sent_depth: u64,
    /// Where it has the built-in navigation going, and what it says it is doing.
    drive_to: Option<DriveTo>,
    note: String,
    /// Whether the last `hand` or `arm` it asked for could be reached.
    reachable: bool,
}

impl Own {
    fn new(takes: Vec<&'static str>) -> Self {
        Self {
            takes,
            drive_to: None,
            note: String::new(),
            reachable: true,
            task: OwnTask::Idle,
            task_id: 0,
            state: NavState::Idle,
            command: (0.0, 0.0),
            path: Vec::new(),
            pose: None,
            sent_map: None,
            sent_depth: 0,
        }
    }

    pub(crate) fn set_task(&mut self, task: OwnTask) {
        self.task = task;
        self.command = (0.0, 0.0);
        self.path.clear();
        self.drive_to = None;
        self.note.clear();
        self.reachable = true;
        self.state = if task == OwnTask::Idle {
            NavState::Idle
        } else {
            self.task_id += 1;
            NavState::Driving
        };
    }

    fn driving(&self) -> bool {
        self.state == NavState::Driving
    }

    pub(crate) fn takes(&self, kind: &str) -> bool {
        self.takes.contains(&kind)
    }

    /// Whether it takes any task for the arm, and so gets the hand camera and the colours.
    fn handles(&self) -> bool {
        TASKS[2..].iter().any(|kind| self.takes(kind))
    }

    /// Whether the base is on its way with the built-in navigation.
    pub(crate) fn has_driver(&self) -> bool {
        self.driving() && self.drive_to.is_some()
    }

    /// The job it is on or has just done, and how that goes: its kind, item and place.
    pub(crate) fn job(&self) -> Option<JobState> {
        let task = Some(self.task).filter(|task| task.handles())?;
        let stage = match &self.state {
            NavState::Reached => Stage::Done,
            NavState::Failed { reason } => Stage::Failed {
                reason: reason.clone(),
            },
            _ => Stage::Own {
                note: self.note.clone(),
            },
        };
        Some((task.kind(), task.item(), task.place(), stage, 0))
    }
}

/// An answer to a frame. The page has checked the types; the numbers are checked here.
#[derive(Debug, Deserialize)]
pub struct Reply {
    /// Forward speed (m/s) and turn rate (rad/s).
    pub command: Option<[f64; 2]>,
    /// `driving` (the default), `done` or `failed`.
    pub status: Option<String>,
    pub reason: Option<String>,
    /// Where it means to go, map-frame points.
    pub path: Option<Vec<[f64; 2]>>,
    /// Its own estimate: map-frame x, y, yaw.
    pub pose: Option<[f64; 3]>,
    /// Drives with the built-in navigation instead of `command`, as long as it is given.
    pub drive_to: Option<DriveTo>,
    /// Where to move the arm: its joints (radians), or the hand. It goes on there by itself.
    pub arm: Option<[f32; 5]>,
    pub hand: Option<Hand>,
    /// The hand's pitch below the horizontal when `hand` places it, radians: down if not given.
    pub pitch: Option<f32>,
    /// In place of the yaw: the direction about z the fingers close along, for what they can take
    /// one way only, radians.
    pub closing: Option<f32>,
    pub gripper: Option<Grip>,
    /// How hard each finger squeezes from now on, N.
    pub grip_force_n: Option<f32>,
    /// What it is doing, for the page to show.
    pub note: Option<String>,
}

/// How the last drive to a goal, or exploration, went: by the truth, whoever drove.
#[derive(Clone, Debug, Serialize)]
pub struct Trial {
    /// Whether the outside navigation drove.
    pub own: bool,
    /// `driving`, `done`, `failed` or `stopped`.
    pub outcome: &'static str,
    pub time_s: f64,
    pub distance_m: f64,
    pub bumps: usize,
    pub person_bumps: usize,
    /// How far the robot really is from the goal; none when exploring.
    pub error_m: Option<f64>,
    #[serde(skip)]
    goal: Option<[f64; 2]>,
    #[serde(skip)]
    from: (f64, f64, usize, usize),
}

impl Sim {
    /// Hands the kinds of task in `takes` to an outside program, or with `None` all back to the
    /// built-in ones.
    pub fn use_own(&mut self, takes: Option<&[&str]>) -> Result<(), String> {
        let takes = match takes {
            Some(names) => Some(
                (names.iter())
                    .map(|name| {
                        (TASKS.into_iter().find(|kind| kind == name)).ok_or_else(|| {
                            format!("there is no task {name:?}, only {}", TASKS.join(", "))
                        })
                    })
                    .collect::<Result<Vec<_>, _>>()?,
            ),
            None => None,
        };
        if self.own.is_some() || takes.is_some() {
            self.set_task(Task::Idle);
        }
        self.own = takes.map(Own::new);
        Ok(())
    }

    /// Whether an outside program takes tasks of this kind.
    pub(crate) fn own_takes(&self, kind: &str) -> bool {
        self.own.as_ref().is_some_and(|own| own.takes(kind))
    }

    /// Explores until no frontier is left, with whichever navigation is in use.
    pub fn explore(&mut self) {
        if self.own_takes("explore") {
            self.set_task(Task::Idle);
            self.start_own(OwnTask::Explore);
        } else {
            self.set_task(Task::Explore);
        }
        self.start_trial(None);
    }

    pub(crate) fn start_own(&mut self, task: OwnTask) {
        if let Some(own) = &mut self.own {
            own.set_task(task);
            self.autonomous = true;
            if task.handles() && !self.robot.gripper_closed() {
                self.squeeze_fully();
            }
        }
    }

    pub(crate) fn start_trial(&mut self, goal: Option<[f64; 2]>) {
        self.trial = Some(Trial {
            own: (self.own.as_ref()).is_some_and(|own| own.task != OwnTask::Idle),
            outcome: "driving",
            time_s: 0.0,
            distance_m: 0.0,
            bumps: 0,
            person_bumps: 0,
            error_m: None,
            goal,
            from: (
                self.time_s(),
                self.distance_m,
                self.bumps,
                self.person_bumps,
            ),
        });
        self.update_trial();
    }

    /// Ends a drive that is still going on, because something else is asked for.
    pub(crate) fn stop_trial(&mut self) {
        self.update_trial();
        if let Some(t) = &mut self.trial {
            if t.outcome == "driving" {
                t.outcome = "stopped";
            }
        }
    }

    /// Brings the score of the current drive up to date, until it ends.
    pub(crate) fn update_trial(&mut self) {
        let (time_s, distance_m, truth) = (self.time_s(), self.distance_m, self.truth());
        let (bumps, person_bumps) = (self.bumps, self.person_bumps);
        let outcome = match self.nav_state() {
            NavState::Reached | NavState::Explored => "done",
            NavState::Failed { .. } => "failed",
            _ => "driving",
        };
        if let Some(t) = &mut self.trial {
            if t.outcome == "driving" {
                t.time_s = time_s - t.from.0;
                t.distance_m = distance_m - t.from.1;
                t.bumps = bumps - t.from.2;
                t.person_bumps = person_bumps - t.from.3;
                t.error_m = t.goal.map(|g| (truth.x_m - g[0]).hypot(truth.y_m - g[1]));
                t.outcome = outcome;
            }
        }
    }

    /// The state of the navigation in use.
    pub(crate) fn nav_state(&self) -> &NavState {
        match &self.own {
            Some(own) if own.task != OwnTask::Idle => &own.state,
            _ => &self.autonomy.state,
        }
    }

    /// What the start message says about the robot and its sensors.
    pub fn own_info(&self) -> Value {
        let camera = sensors::camera_from_base().translation.vector;
        json!({
            "sim": "robot_sim",
            "frame_period_s": 0.1,
            "base": {
                "footprint_radius_m": FOOTPRINT_R,
                "half_size_m": HALF_SIZE,
                "max_speed_m_s": MAX_SPEED,
                "max_turn_rad_s": MAX_TURN,
                "max_accel_m_s2": ACCEL,
                "max_turn_accel_rad_s2": ANG_ACCEL,
            },
            "scan": {
                "beams": sensors::LIDAR_BEAMS,
                "angle_min_rad": -std::f64::consts::PI,
                "angle_increment_rad": std::f64::consts::TAU / sensors::LIDAR_BEAMS as f64,
                "range_min_m": sensors::LIDAR_MIN_M,
                "range_max_m": sensors::LIDAR_MAX_M,
                "to_base": [LIDAR_AT[0], LIDAR_AT[1], 0.0],
                "height_m": LIDAR_AT[2] + BASE_Z,
            },
            "depth": {
                "width": DEPTH_W,
                "height": DEPTH_H,
                "range_max_m": DEPTH_MAX_M,
                "camera_in_base": [camera.x, camera.y, camera.z + BASE_Z],
            },
            "map": { "resolution_m": RESOLUTION_M },
            "arm": {
                "joints": ["turret", "shoulder", "elbow", "wrist", "roll"],
                "limits_rad": arm::LIMITS,
                "max_joint_rad_s": ARM_RATE,
                "shoulder_in_base": above_floor(arm::shoulder()),
                "upper_arm_m": arm::UPPER_M,
                "forearm_m": arm::FORE_M,
                "hand_m": arm::HAND_M,
                "carry_hand": above_floor(arm::CARRY_AT),
                "poses": {
                    "stow": arm::STOW,
                    "ready": arm::READY,
                    "carry": arm::carry(),
                    "scan": arm::SCAN,
                },
            },
            "gripper": { "max_gap_m": MAX_GAP_M, "force_n": [MIN_GRIP_N, STALL_N] },
            "hand_camera": {
                "width": WRIST_W,
                "height": WRIST_H,
                "range_max_m": DEPTH_MAX_M,
            },
            "items": (self.perception.kinds.iter()).map(|kind| json!({
                "name": kind.name,
                "rgb": rgb(kind.rgb),
                "size_m": kind.size_m,
            })).collect::<Vec<_>>(),
        })
    }

    /// The frame for the outside navigation at this moment, just after a scan: its JSON part and
    /// the arrays that part describes, one after the other.
    pub fn own_frame(&mut self) -> Option<(String, Vec<u8>)> {
        let own = self.own.as_ref()?;
        let time_s = self.time_s();
        let map_due = own
            .sent_map
            .is_none_or(|(_, at)| time_s - at >= MAP_EVERY_S);
        let (sent_version, sent_depth) = (own.sent_map.map(|m| m.0), own.sent_depth);
        let task = if own.driving() {
            own.task
        } else {
            OwnTask::Idle
        };
        let goal = match task {
            OwnTask::GoTo(goal) => Some(goal),
            _ => None,
        };
        let (item, place) = (task.item(), task.place());
        let handles = own.handles();
        let mut info = json!({
            "task": task.kind(),
            "task_id": own.task_id,
            "goal": goal,
            "odometry": pose(self.odom.pose),
            "slam_pose": pose(self.autonomy.estimate),
            "command": [self.sent.0, self.sent.1],
            "drive": self.own_drive(own),
        });
        if handles {
            let joints = self.robot.arm_angles(&self.physics);
            info["item"] = json!(item.map(|k| &self.perception.kinds[k].name));
            info["place"] = json!(place);
            if let OwnTask::Tidy { wanted, .. } = task {
                let names = self.perception.kinds.iter().enumerate();
                info["items"] = (names.filter(|(k, _)| wanted >> k & 1 == 1))
                    .map(|(_, kind)| kind.name.as_str())
                    .collect();
            }
            info["arm"] = json!({
                "joints": joints,
                "goal": self.robot.arm_goal(),
                "hand": above_floor(forward(&joints).grasp),
                "reachable": own.reachable,
            });
            info["gripper"] = json!({
                "closing": self.robot.gripper_closed(),
                "gap_m": self.robot.gripper_gap(&self.physics),
                "force_n": self.robot.grip_force(),
                "pull_n": self.pads.pull_n,
                "slid_m": self.own_slid_m,
            });
        }
        let mut arrays = Vec::new();
        let mut bytes = Vec::new();
        for r in &self.scan_ranges {
            bytes.extend_from_slice(&r.to_le_bytes());
        }
        arrays.push(json!({"name": "scan", "dtype": "<f4", "shape": [self.scan_ranges.len()]}));
        if let Some(depth) = self
            .depth
            .as_ref()
            .filter(|_| self.depth_count != sent_depth)
        {
            push_points(&mut bytes, depth);
            arrays.push(json!({"name": "depth", "dtype": "<f4", "shape": [DEPTH_H, DEPTH_W, 3]}));
            if handles {
                push_colors(&mut bytes, depth);
                arrays.push(
                    json!({"name": "depth_rgb", "dtype": "|u1", "shape": [DEPTH_H, DEPTH_W, 3]}),
                );
                bytes.extend_from_slice(&depth.labels);
                arrays.push(
                    json!({"name": "depth_label", "dtype": "|u1", "shape": [DEPTH_H, DEPTH_W]}),
                );
                if let Some(hand) = &self.wrist {
                    push_points(&mut bytes, hand);
                    push_colors(&mut bytes, hand);
                    arrays.push(
                        json!({"name": "hand", "dtype": "<f4", "shape": [WRIST_H, WRIST_W, 3]}),
                    );
                    arrays.push(
                        json!({"name": "hand_rgb", "dtype": "|u1", "shape": [WRIST_H, WRIST_W, 3]}),
                    );
                    bytes.extend_from_slice(&hand.labels);
                    arrays.push(
                        json!({"name": "hand_label", "dtype": "|u1", "shape": [WRIST_H, WRIST_W]}),
                    );
                }
            }
        }
        let mut sent_map = None;
        if map_due {
            let grid = self.autonomy.merged_grid();
            let (w, h) = (grid.width(), grid.height());
            let origin = pose(grid.origin());
            let start = bytes.len();
            for i in 0..w * h {
                let c = GridCoord {
                    x: (i % w) as isize,
                    y: (i / w) as isize,
                };
                bytes.push(if grid.is_occupied(c) {
                    100
                } else if grid.is_free(c) {
                    0
                } else {
                    -1i8 as u8
                });
            }
            let now = self.autonomy.map_version;
            if sent_version == Some(now) {
                bytes.truncate(start);
            } else {
                arrays.push(json!({"name": "map", "dtype": "|i1", "shape": [h, w]}));
                info["map_origin"] = json!(origin);
                sent_map = Some((now, time_s));
            }
        }
        info["arrays"] = json!(arrays);
        let depth_count = self.depth_count;
        let own = self.own.as_mut()?;
        own.sent_depth = depth_count;
        if sent_map.is_some() {
            own.sent_map = sent_map;
        }
        Some((info.to_string(), bytes))
    }

    /// Takes the answer to a frame. An answer to a task that is over changes nothing but the pose.
    pub fn own_reply(&mut self, reply: Reply) -> Result<(), String> {
        let finite = |v: &[f64]| v.iter().all(|x| x.is_finite());
        let Some(own) = &mut self.own else {
            return Ok(());
        };
        if let Some(p) = reply.pose {
            if !finite(&p) {
                return Err("pose is not three finite numbers (x y yaw)".into());
            }
        }
        own.pose = reply.pose.map(|p| Pose2d::new(p[0], p[1], p[2]));
        if !own.driving() {
            return Ok(());
        }
        let command = reply.command.unwrap_or([0.0, 0.0]);
        if !finite(&command) {
            return Err("command is not two finite numbers (m/s, rad/s)".into());
        }
        own.command = (
            command[0].clamp(-MAX_SPEED, MAX_SPEED),
            command[1].clamp(-MAX_TURN, MAX_TURN),
        );
        if let Some(note) = reply.note {
            own.note = note.chars().take(MAX_TEXT).collect();
        }
        if let Some(path) = reply.path {
            if path.len() > MAX_PATH || !path.iter().all(|p| finite(p)) {
                return Err(format!("path is not at most {MAX_PATH} finite points"));
            }
            own.path = path;
        }
        own.state = match reply.status.as_deref() {
            None | Some("driving") => NavState::Driving,
            Some("done") if own.task == OwnTask::Explore => NavState::Explored,
            Some("done") => NavState::Reached,
            Some("failed") => NavState::Failed {
                reason: reply
                    .reason
                    .unwrap_or_default()
                    .chars()
                    .take(MAX_TEXT)
                    .collect(),
            },
            Some(other) => {
                return Err(format!("status is {other:?}, not driving, done or failed"));
            }
        };
        if !own.driving() {
            own.command = (0.0, 0.0);
        }
        let handles = own.handles();
        self.own_drive_to(reply.drive_to)?;
        let force = reply.grip_force_n;
        if reply.arm.is_some() || reply.hand.is_some() || reply.gripper.is_some() || force.is_some()
        {
            if !handles {
                return Err(format!(
                    "it moves the arm, but takes no task for it ({})",
                    TASKS[2..].join(", ")
                ));
            }
            let hand = match (reply.hand, reply.pitch, reply.closing) {
                (_, Some(_), Some(_)) => {
                    return Err("pitch and closing are both given: give one of them".into())
                }
                (hand, pitch, closing) => hand.map(|h| h.joints(self, pitch, closing)),
            };
            self.own_arm(reply.arm, hand, reply.gripper)?;
            if let Some(n) = force {
                self.robot.set_grip_force(Some(n));
            }
        }
        self.update_trial();
        Ok(())
    }

    /// How the drive it left to the built-in navigation goes.
    fn own_drive(&self, own: &Own) -> Value {
        if own.drive_to.is_none() {
            return Value::Null;
        }
        match &self.autonomy.state {
            NavState::Reached | NavState::Explored => json!({"state": "done"}),
            NavState::Failed { reason } => json!({"state": "failed", "reason": reason}),
            _ => json!({"state": "driving"}),
        }
    }

    /// Has the built-in navigation drive to `to`, or no longer. The same place again changes
    /// nothing: a drive there that failed starts over only after an answer without it.
    fn own_drive_to(&mut self, to: Option<DriveTo>) -> Result<(), String> {
        let Some(own) = &mut self.own else {
            return Ok(());
        };
        let to = to.filter(|_| own.driving());
        if to == own.drive_to {
            return Ok(());
        }
        let task = match to {
            None => Task::Idle,
            Some(DriveTo::Named(Named::Explore)) => Task::Explore,
            Some(DriveTo::Pose([x, y, yaw])) => Task::GoTo {
                goal: Pose2d::new(x, y, yaw),
                face: true,
            },
            Some(DriveTo::Point([x, y])) => Task::GoTo {
                goal: Pose2d::new(x, y, 0.0),
                face: false,
            },
        };
        if let Task::GoTo { goal, .. } = &task {
            if !pose(*goal).iter().all(|v| v.is_finite()) {
                return Err("drive_to is not finite numbers (x y, or x y yaw)".into());
            }
        }
        own.drive_to = to;
        self.autonomy.set_task(task);
        Ok(())
    }

    fn own_arm(
        &mut self,
        joints: Option<[f32; 5]>,
        hand: Option<Option<[f32; 5]>>,
        gripper: Option<Grip>,
    ) -> Result<(), String> {
        if joints.is_some() && hand.is_some() {
            return Err("arm and hand are both given: one of them moves the arm".into());
        }
        let goal = match (joints, hand) {
            (Some(q), _) => Some(Some(q).filter(within_limits)),
            (_, hand) => hand,
        };
        if let Some(q) = goal {
            if let Some(own) = &mut self.own {
                own.reachable = q.is_some();
            }
            if let Some(q) = q {
                self.robot.set_arm_goal(q);
            }
        }
        if let Some(grip) = gripper {
            self.robot.set_gripper(grip == Grip::Close);
            self.feel = None;
            // Whatever the built-in pick and place had in the hand is this program's business now.
            self.perception.held = None;
        }
        Ok(())
    }
}

impl Hand {
    /// The joint angles that put the hand there, if the arm reaches.
    fn joints(self, sim: &Sim, pitch: Option<f32>, closing: Option<f32>) -> Option<[f32; 5]> {
        let (Self::Turned([x, y, z, _]) | Self::At([x, y, z])) = self;
        let at = [x, y, z - BASE_Z];
        match (self, pitch, closing) {
            (_, Some(pitch), _) => arm::hand_out(at, pitch),
            (_, _, Some(closing)) => arm::closing_along(at, closing),
            (Self::Turned([.., yaw]), ..) => top_down(at, yaw),
            (Self::At(_), ..) => top_down(at, sim.keep_roll([x, y])),
        }
    }
}

fn pose(p: Pose2d) -> [f64; 3] {
    [p.x_m, p.y_m, p.yaw_rad]
}

/// A base-frame point with its height above the floor instead of the chassis.
fn above_floor(p: [f32; 3]) -> [f32; 3] {
    [p[0], p[1], p[2] + BASE_Z]
}

fn rgb(color: u32) -> [u8; 3] {
    let [_, r, g, b] = color.to_be_bytes();
    [r, g, b]
}

/// An image's points, z above the floor; NaN for no return.
fn push_points(bytes: &mut Vec<u8>, image: &Depth) {
    for (p, &hit) in image.base_points.iter().zip(&image.hit) {
        for v in above_floor(*p) {
            bytes.extend_from_slice(&if hit { v } else { f32::NAN }.to_le_bytes());
        }
    }
}

fn push_colors(bytes: &mut Vec<u8>, image: &Depth) {
    for &c in &image.colors {
        bytes.extend_from_slice(&rgb(c));
    }
}
