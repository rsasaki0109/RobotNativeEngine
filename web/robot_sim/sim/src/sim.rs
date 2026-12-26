//! One simulation: the apartment or the office, the robot, its sensors and its autonomy, stepped together.
//!
//! Physics runs at 200 Hz; the base controller at 20 Hz; the LiDAR at 10 Hz; the depth camera
//! at 5 Hz. The robot drives either from the page's manual command or from its autonomy, which
//! knows only what its sensors told it. Ground truth is kept beside it for scoring. A job
//! (see [`crate::manip`]) drives the base and the arm together to fetch things.

use crate::arm::{forward, top_down};
use crate::autonomy::{Autonomy, NavState, Task, MAX_SPEED, MAX_TURN};
use crate::look::Lamps;
use crate::manip::{Manip, Stage, EMPTY_GAP_M};
use crate::own::{Own, OwnTask, Trial};
use crate::pads::{Feel, Pads};
use crate::people::{People, MAX_PEOPLE};
use crate::perception::{Kind, Perception, Sighting};
use crate::physics::{Physics, ENV, PERSON, STEP_HZ};
use crate::robot::Robot;
use crate::sensors::{self, planar, Noise, Odometry};
use crate::things::Things;
use crate::tidy::{Tidy, TidyView};
use crate::world::{self, Place, World};
use rapier3d::prelude::*;
use rne_nav::{GridCoord, Pose2d, COST_LETHAL};
use serde::Serialize;

const CONTROL_EVERY: u64 = 10;
const LIDAR_EVERY: u64 = 20;
const DEPTH_EVERY: u64 = 40;
/// Squeezed too hard for this long, a thing is crushed.
const CRUSH_S: f64 = 0.1;
/// The base's speeds ramp at these rates, whoever drives.
pub(crate) const ACCEL: f64 = 1.0;
pub(crate) const ANG_ACCEL: f64 = 3.0;

/// Options from the page.
#[derive(Clone, Debug, serde::Deserialize)]
#[serde(default)]
pub struct Options {
    pub seed: u64,
    pub place: Place,
    /// What there is to pick up.
    pub things: Things,
    /// The robot's start in the world: x, y, yaw; the place's own when not given.
    pub start: Option<[f64; 3]>,
    /// How many people walk around, up to [`MAX_PEOPLE`].
    pub people: usize,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            seed: 1,
            place: Place::default(),
            things: Things::default(),
            start: None,
            people: 0,
        }
    }
}

pub struct Sim {
    pub physics: Physics,
    pub world: World,
    pub robot: Robot,
    pub people: People,
    pub(crate) pads: Pads,
    /// Squeezes by what the pads feel, while something not known is grasped.
    pub(crate) feel: Option<Feel>,
    /// How much of what is held the pads carried before it was put down, N.
    pub(crate) weight_n: f32,
    /// How long what is held has been squeezed harder than it bears, seconds.
    crushing_s: f64,
    pub autonomy: Autonomy,
    /// The outside program, while one is connected.
    pub own: Option<Own>,
    /// How far what it holds has slid along the pads, for the outside program.
    pub(crate) own_slid_m: f32,
    /// How the last drive went.
    pub(crate) trial: Option<Trial>,
    pub(crate) odom: Odometry,
    /// The light the cameras see by.
    pub(crate) lamps: Lamps,
    pub(crate) noise: Noise,
    /// The map frame's pose in the world: where the robot started.
    pub start: Pose2d,
    pub steps: u64,
    /// Manual command (m/s, rad/s) and the ramped command actually sent.
    manual: (f64, f64),
    pub(crate) sent: (f64, f64),
    pub autonomous: bool,
    pub lidar_points: Vec<f32>,
    /// The last scan's ranges in metres; infinite for no return.
    pub(crate) scan_ranges: Vec<f32>,
    pub depth: Option<sensors::Depth>,
    /// Depth images taken so far.
    pub(crate) depth_count: u64,
    /// The last hand-camera image.
    pub wrist: Option<sensors::Depth>,
    pub perception: Perception,
    pub manip: Option<Manip>,
    /// Tidying up, of which `manip` is the fetch in hand.
    pub tidy: Option<Tidy>,
    floor: RigidBodyHandle,
    touching: bool,
    pub bumps: usize,
    touching_person: bool,
    /// Contacts with people, each counted once until it ends.
    pub person_bumps: usize,
    pub distance_m: f64,
    last_truth: Pose2d,
}

impl Sim {
    pub fn new(options: Options) -> Self {
        let mut physics = Physics::new();
        let world = world::build(&mut physics, options.place, options.things, options.seed);
        let floor = physics
            .bodies
            .iter()
            .find(|(_, b)| b.is_fixed())
            .map(|(h, _)| h)
            .expect("floor");
        let [x, y, yaw] = options.start.unwrap_or(world.start);
        let robot = Robot::build(&mut physics, x as f32, y as f32, yaw as f32);
        let count = options.people.min(MAX_PEOPLE);
        let people = People::new(&mut physics, world.routes, count, options.seed, [x, y]);
        physics.update_queries();
        let start = Pose2d::new(x, y, yaw);
        // The map is a square centred on the start that holds the whole place whichever way
        // the robot faces.
        let [width, depth] = world.size_m.map(f64::from);
        let reach = [(0.0, 0.0), (width, 0.0), (0.0, depth), (width, depth)]
            .iter()
            .map(|(cx, cy)| (cx - x).hypot(cy - y))
            .fold(0.0, f64::max);
        let size = ((2.0 * (reach + 1.0)) / 2.0).ceil() * 2.0;
        let mut noise = Noise::new(options.seed);
        let odom = Odometry::new(&mut noise);
        let kinds = world
            .items
            .iter()
            .map(|i| Kind {
                name: i.name.clone(),
                rgb: i.rgb,
                model: i.model.clone(),
                size_m: i.size_m,
            })
            .collect();
        Self {
            physics,
            world,
            robot,
            people,
            pads: Pads::default(),
            feel: None,
            weight_n: 0.0,
            crushing_s: 0.0,
            autonomy: Autonomy::new(size),
            own: None,
            own_slid_m: 0.0,
            trial: None,
            odom,
            lamps: Lamps::new(options.seed),
            noise,
            start,
            steps: 0,
            manual: (0.0, 0.0),
            sent: (0.0, 0.0),
            autonomous: false,
            lidar_points: Vec::new(),
            scan_ranges: Vec::new(),
            depth: None,
            depth_count: 0,
            wrist: None,
            perception: Perception::new(kinds),
            manip: None,
            tidy: None,
            floor,
            touching: false,
            bumps: 0,
            touching_person: false,
            person_bumps: 0,
            distance_m: 0.0,
            last_truth: start,
        }
    }

    pub fn time_s(&self) -> f64 {
        self.steps as f64 / STEP_HZ
    }

    /// Physics steps until just after the next LiDAR scan.
    pub fn steps_to_scan(&self) -> u32 {
        (LIDAR_EVERY - self.steps % LIDAR_EVERY) as u32
    }

    /// Advances one physics step.
    pub fn step(&mut self) {
        let dt = 1.0 / STEP_HZ;
        if self.steps.is_multiple_of(CONTROL_EVERY) {
            let period = CONTROL_EVERY as f64 * dt;
            self.job_tick(period);
            let own = self.own.as_ref().filter(|o| o.task != OwnTask::Idle);
            let target = if let Some(own) = own.filter(|o| !o.has_driver()) {
                own.command
            } else if self.autonomous {
                self.autonomy.control(period)
            } else {
                self.manual
            };
            self.sent = (
                ramp(self.sent.0, target.0, ACCEL * period),
                ramp(self.sent.1, target.1, ANG_ACCEL * period),
            );
            self.robot
                .drive(&mut self.physics, self.sent.0 as f32, self.sent.1 as f32);
        }
        self.robot.update(&mut self.physics, dt as f32);
        self.robot.brake(&mut self.physics, self.sent == (0.0, 0.0));
        self.pads.update(
            &mut self.physics,
            &self.robot,
            self.world.items.iter().map(|i| (i.body, i.grip)),
        );
        if let Some(feel) = &mut self.feel {
            let lifted = (self.manip.as_ref()).is_none_or(|m| m.stage != Stage::Grasping);
            let force = feel.update(&self.pads, lifted, dt as f32);
            self.robot.set_grip_force(Some(force));
        }
        self.own_slid_m += self.pads.slid_m;
        self.crush(dt);
        let at = self.truth();
        self.people.step(&mut self.physics, [at.x_m, at.y_m]);
        self.physics.step();
        self.steps += 1;
        self.odom
            .step(&self.physics, &self.robot, &mut self.noise, dt);
        if self.steps.is_multiple_of(LIDAR_EVERY) {
            let time_s = self.time_s();
            let scan = sensors::lidar(&self.physics, &self.robot, &mut self.noise, time_s);
            self.autonomy.on_scan(&scan.scan, self.odom.pose);
            self.lidar_points = scan.world_points;
            self.scan_ranges = (scan.scan.ranges_m.iter())
                .map(|&r| {
                    if r > scan.scan.range_max_m + 1.0 {
                        f32::INFINITY
                    } else {
                        r as f32
                    }
                })
                .collect();
        } else if self.steps.is_multiple_of(CONTROL_EVERY) {
            self.autonomy.on_odometry(self.odom.pose);
        }
        if self.steps.is_multiple_of(DEPTH_EVERY) {
            let mut depth =
                sensors::depth(&self.physics, &self.robot, &self.lamps, &mut self.noise);
            self.look(&mut depth);
            self.autonomy.on_depth(&depth);
            for (at, top_m) in self.perception.tops() {
                self.autonomy.take_off(at, top_m);
            }
            self.autonomy.drive_around(self.perception.on_floor());
            self.depth = Some(depth);
            self.depth_count += 1;
            let own_arm = (self.own.as_ref()).is_some_and(|o| o.task.handles());
            // An outside program's hand camera sees as far as the base's, and onto the map; so does
            // the built-in one's held high to search, over table tops.
            let far = own_arm || self.scanning();
            let take = if far {
                sensors::wrist_far
            } else {
                sensors::wrist
            };
            let mut wrist = take(&self.physics, &self.robot, &self.lamps, &mut self.noise);
            self.look(&mut wrist);
            if far || self.manip.is_some() {
                // Hand down over the front of the base, it sees the edges of tables from above
                // as the base comes up to them, which the base camera cannot.
                self.autonomy.on_depth(&wrist);
            }
            self.wrist = Some(wrist);
        }
        if self.steps.is_multiple_of(CONTROL_EVERY) {
            let truth = self.truth();
            self.distance_m +=
                (truth.x_m - self.last_truth.x_m).hypot(truth.y_m - self.last_truth.y_m);
            self.last_truth = truth;
            let touching = self.bumping();
            if touching && !self.touching {
                self.bumps += 1;
                if std::env::var("RNE_DEBUG_BUMPS").is_ok() {
                    for &b in &self.robot.bodies() {
                        for c in self.physics.contacts_of(b) {
                            let other = self.physics.colliders[c].parent().unwrap();
                            if other != self.floor {
                                eprintln!(
                                    "bump t={:.1} robot body {:?} touches body {:?} at {:?}",
                                    self.time_s(),
                                    b,
                                    other,
                                    self.physics.colliders[c].position().translation
                                );
                            }
                        }
                    }
                }
            }
            self.touching = touching;
            let touching = (self.robot.bodies().iter()).any(|&b| self.physics.touches(b, PERSON));
            self.person_bumps += (touching && !self.touching_person) as usize;
            self.touching_person = touching;
            self.update_trial();
        }
    }

    /// Has the robot tell what an image shows.
    pub(crate) fn look(&mut self, image: &mut sensors::Depth) {
        let gap = self.robot.gripper_gap(&self.physics);
        let holding = self.robot.gripper_closed() && gap > EMPTY_GAP_M;
        let hand = holding.then(|| forward(&self.robot.arm_angles(&self.physics)).grasp);
        let time_s = self.time_s();
        (self.perception).look(image, self.autonomy.estimate, time_s, hand);
    }

    /// What is squeezed harder than it bears for a moment is crushed.
    fn crush(&mut self, dt: f64) {
        let force = self.robot.grip_force();
        let mut fragile = (self.world.items.iter_mut())
            .filter(|item| !item.crushed && item.crush_n.is_some_and(|most| force > most));
        let crushing = fragile.find(|item| {
            self.robot.gripper_closed() && self.robot.squeezes(&self.physics, item.body)
        });
        match crushing {
            None => self.crushing_s = 0.0,
            Some(item) => {
                self.crushing_s += dt;
                item.crushed = self.crushing_s >= CRUSH_S;
            }
        }
    }

    /// Whether the robot touches the building or furniture (anything fixed but the floor).
    fn bumping(&self) -> bool {
        self.robot.bodies().iter().any(|&b| {
            self.physics.contacts_of(b).iter().any(|&c| {
                let collider = &self.physics.colliders[c];
                collider.collision_groups().memberships.intersects(ENV)
                    && collider.parent() != Some(self.floor)
            })
        })
    }

    pub fn set_manual(&mut self, v: f64, w: f64) {
        self.manual = (v.clamp(-MAX_SPEED, MAX_SPEED), w.clamp(-MAX_TURN, MAX_TURN));
    }

    /// Hands the base to the autonomy with `task`, or takes it back with `Task::Idle`.
    pub fn set_task(&mut self, task: Task) {
        self.stop_trial();
        self.tidy = None;
        self.manip = None;
        if let Some(own) = &mut self.own {
            own.set_task(OwnTask::Idle);
        }
        self.autonomous = task != Task::Idle;
        self.manual = (0.0, 0.0);
        self.autonomy.set_task(task);
    }

    /// Goes to a world pose with the navigation in use; only the built-in one keeps a yaw.
    pub fn go_to(&mut self, x: f64, y: f64, yaw: Option<f64>) {
        let goal = self
            .start
            .inverse()
            .compose(Pose2d::new(x, y, yaw.unwrap_or(0.0)));
        if self.own_takes("goto") {
            self.set_task(Task::Idle);
            self.start_own(OwnTask::GoTo([goal.x_m, goal.y_m]));
        } else {
            self.set_task(Task::GoTo {
                goal,
                face: yaw.is_some(),
            });
        }
        self.start_trial(Some([x, y]));
    }

    /// A world point in the map frame, through the known start.
    pub fn to_map(&self, x: f64, y: f64) -> [f64; 2] {
        let p = self.start.inverse().compose(Pose2d::new(x, y, 0.0));
        [p.x_m, p.y_m]
    }

    /// The chassis' true planar pose in the world.
    pub fn truth(&self) -> Pose2d {
        planar(&self.robot.base_pose(&self.physics))
    }

    /// The robot's own estimate, in the world (through the known start).
    pub fn estimate_world(&self) -> Pose2d {
        self.start.compose(self.autonomy.estimate)
    }

    pub fn odometry_world(&self) -> Pose2d {
        self.start.compose(self.odom.pose)
    }

    /// Moves the grasp point to `target` in the base frame with the hand pointing down, fingers
    /// across a cube turned `yaw` (base frame); false when out of reach.
    pub fn reach(&mut self, target: [f32; 3], yaw: f32) -> bool {
        match top_down(target, yaw) {
            Some(q) => {
                self.robot.set_arm_goal(q);
                true
            }
            None => false,
        }
    }

    /// Opens or closes the gripper by hand; an open hand holds nothing.
    pub fn set_gripper(&mut self, closed: bool) {
        self.cancel_job();
        self.robot.set_gripper(closed);
        self.squeeze_fully();
        if !closed {
            self.perception.held = None;
        }
    }

    /// From now on the fingers squeeze with all they have, whatever the pads feel.
    pub(crate) fn squeeze_fully(&mut self) {
        self.feel = None;
        self.robot.set_grip_force(None);
    }

    /// The item held between both fingers, if any (ground truth, for the page).
    pub fn held_item(&self) -> Option<&str> {
        self.world.items.iter().find_map(|item| {
            self.robot
                .squeezes(&self.physics, item.body)
                .then_some(item.name.as_str())
        })
    }

    /// What the page shows each frame.
    pub fn status(&self) -> Status {
        let truth = self.truth();
        let estimate = self.estimate_world();
        let odom = self.odometry_world();
        let path = self
            .autonomy
            .path
            .as_ref()
            .map(|p| {
                p.waypoints()
                    .iter()
                    .flat_map(|w| {
                        let q = self.start.compose(*w);
                        [q.x_m as f32, q.y_m as f32]
                    })
                    .collect()
            })
            .unwrap_or_default();
        let own = self.own.as_ref().filter(|o| o.task != OwnTask::Idle);
        let path = match own.filter(|o| !o.path.is_empty() || !o.has_driver()) {
            Some(own) => (own.path.iter())
                .flat_map(|p| {
                    let q = self.start.compose(Pose2d::new(p[0], p[1], 0.0));
                    [q.x_m as f32, q.y_m as f32]
                })
                .collect(),
            None => path,
        };
        let own_pose = self
            .own
            .as_ref()
            .and_then(|o| o.pose)
            .map(|p| self.start.compose(p));
        let goal = match (own.map(|o| o.task), &self.autonomy.task) {
            (Some(OwnTask::GoTo(g)), _) => {
                let g = self.start.compose(Pose2d::new(g[0], g[1], 0.0));
                Some([g.x_m, g.y_m, g.yaw_rad])
            }
            (_, Task::GoTo { goal, .. }) => {
                let g = self.start.compose(*goal);
                Some([g.x_m, g.y_m, g.yaw_rad])
            }
            _ => None,
        };
        let loop_closures = self.autonomy.slam().loop_edge_indices().len();
        Status {
            time_s: self.time_s(),
            truth: pose(truth),
            estimate: pose(estimate),
            odometry: pose(odom),
            slam_error_m: (truth.x_m - estimate.x_m).hypot(truth.y_m - estimate.y_m),
            odometry_error_m: (truth.x_m - odom.x_m).hypot(truth.y_m - odom.y_m),
            autonomous: self.autonomous,
            task: match (own.map(|o| o.task), &self.autonomy.task) {
                (Some(OwnTask::GoTo(_)), _) | (_, Task::GoTo { .. }) => "goto",
                (Some(OwnTask::Explore), _) | (_, Task::Explore) => "explore",
                (_, Task::Idle) => "idle",
                (_, Task::Turn { .. }) => "turn",
            },
            nav: self.nav_state().clone(),
            trial: self.trial.clone(),
            own_pose: own_pose.map(pose),
            own_error_m: own_pose.map(|p| (truth.x_m - p.x_m).hypot(truth.y_m - p.y_m)),
            path,
            goal,
            keyframes: self.autonomy.keyframes,
            loop_closures,
            map_version: self.autonomy.map_version,
            distance_m: self.distance_m,
            bumps: self.bumps,
            person_bumps: self.person_bumps,
            people: self.people.positions(),
            command: [self.sent.0, self.sent.1],
            arm: self.robot.arm_angles(&self.physics),
            arm_goal: self.robot.arm_goal(),
            gripper_closed: self.robot.gripper_closed(),
            gripper_gap_m: self.robot.gripper_gap(&self.physics),
            grip_force_n: self.robot.grip_force(),
            holding: self.held_item().map(str::to_string),
            crushed: (self.world.items.iter())
                .filter(|item| item.crushed)
                .map(|item| item.name.clone())
                .collect(),
            job: (self.manip.as_ref())
                .map(|m| {
                    let (kind, stage) = (m.job.kind(), m.stage.clone());
                    (kind, m.item(), m.place(), stage, m.attempts)
                })
                .or_else(|| self.own.as_ref()?.job())
                .map(|(kind, item, place, stage, attempts)| {
                    let tidy = self.tidy.as_ref();
                    let place = tidy.map(|t| t.at).or(place);
                    JobView {
                        kind: if tidy.is_some() { "tidy" } else { kind },
                        item: item.map(|k| self.perception.kinds[k].name.clone()),
                        place: place.map(|at| {
                            let p = self.start.compose(Pose2d::new(at[0], at[1], 0.0));
                            [p.x_m, p.y_m]
                        }),
                        stage: tidy.and_then(|t| t.end.clone()).unwrap_or(stage),
                        attempts,
                        tidy: tidy.map(|t| t.view(&self.perception)),
                    }
                }),
            objects: self
                .perception
                .kinds
                .iter()
                .zip(&self.perception.memory)
                .enumerate()
                .map(|(k, (kind, seen))| ObjectView {
                    name: kind.name.clone(),
                    rgb: kind.rgb,
                    held: self.perception.held == Some(k),
                    sure: self.perception.sure(k),
                    at: seen.map(|s: Sighting| {
                        let p = self.start.compose(Pose2d::new(s.x_m, s.y_m, 0.0));
                        [p.x_m, p.y_m, s.z_m]
                    }),
                })
                .collect(),
        }
    }

    /// The map for drawing: per cell 0 unknown, 1 free, 2 occupied (SLAM), 3 obstacle seen only
    /// by the depth camera, 4 too close to an obstacle for the base; and its geometry.
    pub fn map(&mut self) -> (Vec<u8>, MapInfo) {
        let slam_grid = self.autonomy.slam().grid().clone();
        let merged = self.autonomy.merged_grid().clone();
        let costmap = self.autonomy.costmap().cloned();
        let (w, h) = (merged.width(), merged.height());
        let mut cells = vec![0u8; w * h];
        for y in 0..h {
            for x in 0..w {
                let c = GridCoord {
                    x: x as isize,
                    y: y as isize,
                };
                let i = y * w + x;
                cells[i] = if slam_grid.is_occupied(c) {
                    2
                } else if merged.is_occupied(c) {
                    3
                } else if costmap.as_ref().and_then(|m| m.cost_at(c)) == Some(COST_LETHAL)
                    && merged.is_known(c)
                {
                    4
                } else if merged.is_free(c) {
                    1
                } else {
                    0
                };
            }
        }
        let origin = self.start.compose(merged.origin());
        (
            cells,
            MapInfo {
                width: w,
                height: h,
                resolution_m: merged.resolution_m(),
                origin: [origin.x_m, origin.y_m, origin.yaw_rad],
            },
        )
    }
}

fn ramp(from: f64, to: f64, step: f64) -> f64 {
    from + (to - from).clamp(-step, step)
}

fn pose(p: Pose2d) -> [f64; 3] {
    [p.x_m, p.y_m, p.yaw_rad]
}

#[derive(Debug, Serialize)]
pub struct Status {
    pub time_s: f64,
    pub truth: [f64; 3],
    pub estimate: [f64; 3],
    pub odometry: [f64; 3],
    pub slam_error_m: f64,
    pub odometry_error_m: f64,
    pub autonomous: bool,
    pub task: &'static str,
    pub nav: NavState,
    pub trial: Option<Trial>,
    /// The outside navigation's own estimate, in the world, and how far off it is.
    pub own_pose: Option<[f64; 3]>,
    pub own_error_m: Option<f64>,
    /// World x, y pairs.
    pub path: Vec<f32>,
    pub goal: Option<[f64; 3]>,
    pub keyframes: usize,
    pub loop_closures: usize,
    pub map_version: u64,
    pub distance_m: f64,
    pub bumps: usize,
    pub person_bumps: usize,
    /// World x, y of each person's centre.
    pub people: Vec<[f64; 2]>,
    pub command: [f64; 2],
    pub arm: [f32; 5],
    pub arm_goal: [f32; 5],
    pub gripper_closed: bool,
    pub gripper_gap_m: f32,
    pub grip_force_n: f32,
    pub holding: Option<String>,
    /// What has been squeezed too hard.
    pub crushed: Vec<String>,
    pub job: Option<JobView>,
    /// What the robot remembers of each object: where it last saw it (world x, y, height of the
    /// centre), or that it holds it.
    pub objects: Vec<ObjectView>,
}

#[derive(Debug, Serialize)]
pub struct JobView {
    pub kind: &'static str,
    pub item: Option<String>,
    /// World x, y.
    pub place: Option<[f64; 2]>,
    /// Of the thing in work, when tidying up, until all is done.
    pub stage: Stage,
    pub attempts: u32,
    /// How much of the tidying up is done.
    pub tidy: Option<TidyView>,
}

#[derive(Debug, Serialize)]
pub struct ObjectView {
    pub name: String,
    pub rgb: u32,
    pub held: bool,
    /// How sure the robot is that it is this one, 0 to 1.
    pub sure: f32,
    pub at: Option<[f64; 3]>,
}

#[derive(Debug, Serialize)]
pub struct MapInfo {
    pub width: usize,
    pub height: usize,
    pub resolution_m: f64,
    /// The grid's corner cell origin in the world: x, y, yaw.
    pub origin: [f64; 3],
}
