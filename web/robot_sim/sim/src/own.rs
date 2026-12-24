//! Your own navigation in place of the built-in one: what a program outside the simulator is told
//! after each LiDAR scan, and what it answers (protocol: web/bridge/README.md). It gets what the
//! robot itself knows (sensors, odometry, and the built-in SLAM's map and pose for those who only
//! want to plan), never the truth. Everything is in the map frame, where the robot started.

use crate::autonomy::{NavState, MAX_SPEED, MAX_TURN, RESOLUTION_M};
use crate::robot::{BASE_Z, FOOTPRINT_R, HALF_SIZE, LIDAR_AT};
use crate::sensors::{self, DEPTH_H, DEPTH_MAX_M, DEPTH_W};
use crate::sim::{Sim, ACCEL, ANG_ACCEL};
use rne_nav::{GridCoord, Pose2d};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

/// The map is sent at most this often, when it has changed.
const MAP_EVERY_S: f64 = 0.5;
/// Longest path taken for drawing.
const MAX_PATH: usize = 2000;

/// What the outside navigation is asked to do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OwnTask {
    Idle,
    /// Go to a map-frame point.
    GoTo([f64; 2]),
    Explore,
}

/// The outside navigation, while it is connected.
pub struct Own {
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
}

impl Own {
    fn new() -> Self {
        Self {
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
    /// Hands goals and exploration to an outside navigation, or back to the built-in one.
    pub fn use_own(&mut self, on: bool) {
        if self.own.is_some() || on {
            self.set_task(crate::autonomy::Task::Idle);
        }
        self.own = on.then(Own::new);
    }

    /// Explores until no frontier is left, with whichever navigation is in use.
    pub fn explore(&mut self) {
        if self.own.is_some() {
            self.set_task(crate::autonomy::Task::Idle);
            self.start_own(OwnTask::Explore);
        } else {
            self.set_task(crate::autonomy::Task::Explore);
        }
        self.start_trial(None);
    }

    pub(crate) fn start_own(&mut self, task: OwnTask) {
        if let Some(own) = &mut self.own {
            own.set_task(task);
            self.autonomous = true;
        }
    }

    pub(crate) fn start_trial(&mut self, goal: Option<[f64; 2]>) {
        self.trial = Some(Trial {
            own: self.own.is_some(),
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
        let (task, goal) = match own.task {
            _ if !own.driving() => ("idle", None),
            OwnTask::Idle => ("idle", None),
            OwnTask::GoTo(goal) => ("goto", Some(goal)),
            OwnTask::Explore => ("explore", None),
        };
        let mut info = json!({
            "task": task,
            "task_id": own.task_id,
            "goal": goal,
            "odometry": pose(self.odom.pose),
            "slam_pose": pose(self.autonomy.estimate),
            "command": [self.sent.0, self.sent.1],
        });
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
            for (p, &hit) in depth.base_points.iter().zip(&depth.hit) {
                for v in [p[0], p[1], p[2] + BASE_Z] {
                    bytes.extend_from_slice(&if hit { v } else { f32::NAN }.to_le_bytes());
                }
            }
            arrays.push(json!({"name": "depth", "dtype": "<f4", "shape": [DEPTH_H, DEPTH_W, 3]}));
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
                reason: reply.reason.unwrap_or_default().chars().take(200).collect(),
            },
            Some(other) => {
                return Err(format!("status is {other:?}, not driving, done or failed"));
            }
        };
        if !own.driving() {
            own.command = (0.0, 0.0);
        }
        self.update_trial();
        Ok(())
    }
}

fn pose(p: Pose2d) -> [f64; 3] {
    [p.x_m, p.y_m, p.yaw_rad]
}
