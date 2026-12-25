//! Navigation from the robot's own sensors: the LiDAR, the legs and the IMU.
//!
//! `rne_slam` matches the walls to correct the odometry, the LiDAR's points build a map of the
//! ground's height, and `rne_nav` plans over it, around what is too high to step on.
//!
//! Everything is in the map's frame: level, with its origin on the ground below the body at the
//! start and x along its heading then. The robot does not know where in the world that is.

use crate::movers::{Mover, Movers};
use crate::odometry::Odometry;
use crate::own::{Frame, ImuSample};
use rne_locomotion::Quadruped;
use rne_math::{Quat, Vec3};
use rne_nav::{
    plan_path, Costmap, CostmapConfig, FrameId, GlobalPlannerConfig, GridCoord, LaserScan2d,
    OccupancyGrid, Path2d, PlanError, Pose2d, COST_LETHAL,
};
use rne_slam::{
    scan_points_2d, LikelihoodConfig, LikelihoodField, ScanMatchConfig, ScanMatchResult,
    ScanMatcher, Slam2d, SlamConfig,
};
use serde::Serialize;
use std::f64::consts::{PI, TAU};

/// Length of a LiDAR frame, after which the map and the command are renewed.
pub const FRAME_S: f64 = 0.1;
/// Cell of all maps, in metres.
pub const CELL_M: f64 = 0.05;
/// Cells of the maps along x and y; the start is in the middle.
pub const CELLS: [usize; 2] = [800, 400];
/// Walls are matched at this height above the ground at the start, where nothing else is.
const WALL_BAND_M: [f64; 2] = [1.0, 1.7];
const BEAMS: usize = 720;
/// The scan matcher gets a frame after this much way, turn or time.
const KEYFRAME_M: f64 = 0.25;
const KEYFRAME_RAD: f64 = 0.2;
const KEYFRAME_S: f64 = 2.0;
/// The height map takes points this near (m), where a wrong lean matters little.
const GROUND_RANGE_M: f64 = 4.0;
/// Standard deviation of a height measured below the LiDAR, and what each metre away adds.
const HEIGHT_SIGMA_M: [f64; 2] = [0.01, 0.015];
/// Variance below which a cell's own does not sink, so that it keeps following, in m².
const LEAST_VARIANCE_M2: f32 = 6.0e-6;
/// Highest step it takes, in metres. The gait falls now and then on stairs of 12 cm, and
/// a ramp is worth the detour.
pub const MAX_STEP_M: f64 = 0.11;
/// The rise within so many cells counts as a step.
const STEP_WAY: usize = 4;
/// Over ground not seen, as below an edge looked down from, the next seen this far on counts.
const SHADOW_WAY: usize = 7;
/// Steps up to this may be noise, and need others beside them to count.
const SURE_STEP_M: f64 = 0.16;
/// A step from which the ground costs extra, and how much, of 253.
const ROUGH_STEP_M: f64 = 0.045;
const ROUGH_COST: u8 = 25;
const UNKNOWN_COST: u8 = 40;
/// The body's middle keeps this far from what it cannot step on, and further if there is room.
const CLEAR_M: f64 = 0.27;
const ROOM_M: f64 = 0.6;
/// Over steps higher than this it goes no faster than so many m/s.
const CAREFUL_STEP_M: f32 = 0.06;
const CAREFUL_M_S: f64 = 0.4;
const PLAN_S: f64 = 1.0;
/// It keeps to its path unless another one is better by so many metres of open ground.
const KEEP_M: f64 = 0.5;
/// How far a goal that is too near to something is moved, at most.
const NUDGE_M: f64 = 0.35;
/// How far it goes back to where there is room, after a fall beside a wall.
const GET_OUT_M: f64 = 0.6;
const LOOKAHEAD_M: f64 = 0.45;
const GOAL_TOLERANCE_M: f64 = 0.15;
const MAX_TURN_RAD_S: f64 = 0.8;
const MAX_LEFT_M_S: f64 = 0.2;
/// It gives up after so long without a way, or without getting nearer.
const NO_WAY_S: f64 = 4.0;
/// Before, it forgets the map beyond this many metres, once, and looks again.
const FORGET_AFTER_S: f64 = 1.5;
const FORGET_BEYOND_M: f64 = 1.2;
const STALL_S: f64 = 15.0;
/// A way longer by this is another one, and gets time of its own, up to so many times.
const DETOUR_M: f64 = 1.0;
const MOST_DETOURS: u32 = 6;
/// What stands so much higher than the ground seen there before is not ground, in metres.
const NEW_M: f64 = 0.25;
/// Height of the body over the ground, about, and how far off it looks for what moves, in metres.
const STANDING_M: f64 = 0.3;
const MOVER_RANGE_M: f64 = 6.0;
/// The points this near to its middle are its own, in metres.
const MOVER_FEET_M: f64 = 0.4;
/// Ground seen in so many frames, and nothing above it, where something was: that is gone.
const GONE_FRAMES: u8 = 5;
const GONE_M: f32 = 0.15;
/// The way keeps this far from the middle of what moves, and rather this far.
const MOVER_CLEAR_M: f64 = 0.55;
const MOVER_ROOM_M: f64 = 1.0;
const MOVER_COST: u8 = 120;
/// It plans around where what moves will be up to this much later, in seconds.
const MOVER_AHEAD_S: f64 = 1.0;
/// It stops for what would come this near within so many seconds.
const KEEP_OFF_M: f64 = 0.7;
const LOOK_AHEAD_S: f64 = 2.0;
/// Rather than so much further around something that moves, it waits for it to go, in metres.
const WORTH_M: f64 = 3.0;
/// On steps higher than this it does not turn round for it either, in metres.
const STEEP_STEP_M: f32 = 0.08;
/// With something moving around, it plans this often.
const PLAN_AMONG_S: f64 = 0.5;
/// With something moving around, it takes so much longer without getting nearer before it is stuck.
const WAIT_S: f64 = 45.0;

/// After a fall it looks around for so long, in seconds, before it searches its place on the map.
const LOOK_AROUND_S: f64 = 0.5;
/// How far around the place of the fall and the gyro's heading it searches, and in what steps; the
/// second time, if the walls fit the map less well than this there, further.
const SEARCH: [ScanMatchConfig; 2] = [search(1.0, 11, 0.8, 33), search(2.0, 21, 0.8, 33)];
const FITS: f64 = 0.7;
/// Leaning further than this (its cosine), it is about to fall, slides, and maps nothing.
const TIPS_COS: f64 = 0.92;
/// Once it stands again it maps the ground anew this near, in metres.
const ANEW_M: f64 = 1.5;
/// Points of the ground that tell how high it stands then.
const LEAST_GROUND: usize = 50;

const fn search(way_m: f64, ways: usize, turn_rad: f64, turns: usize) -> ScanMatchConfig {
    ScanMatchConfig {
        linear_window_m: way_m,
        angular_window_rad: turn_rad,
        levels: 1,
        linear_samples: ways,
        angular_samples: turns,
        min_valid_beams: 10,
        coarse_downsample_factor: 1,
    }
}

/// What navigation is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum State {
    /// It has no goal.
    Idle,
    /// On its way.
    Walking,
    /// It is there.
    Arrived,
    /// Everything that could lead there is too high to step on.
    NoWay,
    /// It got no nearer for too long.
    Stuck,
    /// Your own navigation gave up.
    Failed,
}

/// The ground's height in one cell.
#[derive(Clone, Copy, Debug, Default)]
struct Cell {
    height_m: f32,
    /// Of that height, in m²; 0: not seen yet.
    variance_m2: f32,
    /// Points in it.
    count: u32,
    /// Frames in which only something lower was seen here, since the last other one.
    lower: u8,
}

/// The navigator.
pub struct Nav {
    odometry: Odometry,
    slam: Slam2d,
    /// Odometry at the last frame given to the matcher, and when.
    keyframe: Option<(Pose2d, f64)>,
    /// Points of the frame under way, in the odometry's frame.
    gathered: Vec<Vec3>,
    /// Height of the map above the odometry's frame.
    lift_m: f64,
    cells: Vec<Cell>,
    time_s: f64,
    frame_s: f64,
    goal: Option<Vec3>,
    speed_m_s: f64,
    state: State,
    path: Option<Path2d>,
    /// [`Self::steps`] at the last plan.
    steps: Vec<f32>,
    plan_in_s: f64,
    no_way_s: f64,
    looked_again: bool,
    /// Least way left so far, and when that was.
    least: (f64, f64),
    detours: u32,
    /// How long it has waited for something to go, without getting nearer.
    waited_s: f64,
    movers: Movers,
    command: [f64; 3],
    /// Since when it stands after a fall and does not know where, in seconds.
    lost_s: Option<f64>,
    /// Whether it leaned too far to map anything during this frame.
    tips: bool,
    /// Points of the last whole frame, in the map's frame.
    shown: Vec<Vec3>,
}

impl Nav {
    /// A robot standing with joint angles `q`, with nothing mapped.
    pub fn new(go2: &Quadruped, q: [f64; 12]) -> Self {
        let mut config = SlamConfig {
            max_beams: 360,
            ..SlamConfig::default()
        };
        // The odometry is good from one keyframe to the next. A wider search takes the far face of
        // a wall just passed for the near one.
        config.matcher.linear_window_m = 0.06;
        config.matcher.angular_window_rad = 0.08;
        config.matcher.levels = 7;
        config.likelihood.sigma_m = 0.1;
        Self {
            odometry: Odometry::new(go2, q),
            slam: Slam2d::new(empty_grid(), config),
            keyframe: None,
            gathered: Vec::new(),
            lift_m: 0.0,
            cells: vec![Cell::default(); CELLS[0] * CELLS[1]],
            time_s: 0.0,
            frame_s: 0.0,
            goal: None,
            speed_m_s: 0.0,
            state: State::Idle,
            path: None,
            steps: Vec::new(),
            plan_in_s: 0.0,
            no_way_s: 0.0,
            looked_again: false,
            least: (f64::INFINITY, 0.0),
            detours: 0,
            waited_s: 0.0,
            movers: Movers::default(),
            command: [0.0; 3],
            lost_s: None,
            tips: false,
            shown: Vec::new(),
        }
    }

    /// Sends it to `goal` at `speed_m_s`, or ends the walk.
    pub fn set_goal(&mut self, goal: Option<[f64; 2]>, speed_m_s: f64) {
        self.goal = goal.map(|[x, y]| Vec3::new(x, y, 0.0));
        self.speed_m_s = speed_m_s;
        self.state = if goal.is_some() {
            State::Walking
        } else {
            State::Idle
        };
        self.path = None;
        self.plan_in_s = 0.0;
        self.no_way_s = 0.0;
        self.looked_again = false;
        self.least = (f64::INFINITY, self.time_s);
        self.detours = 0;
        self.waited_s = 0.0;
        self.command = [0.0; 3];
    }

    /// Takes in one physics step's sensor readings, the LiDAR's returns in the body's frame.
    pub fn step(
        &mut self,
        go2: &Quadruped,
        frame: &Frame,
        imu: &ImuSample,
        returns: &[Vec3],
        dt_s: f64,
    ) {
        self.odometry.step(go2, frame, imu);
        let (attitude, at) = (self.odometry.attitude, self.odometry.position_m);
        self.gathered
            .extend(returns.iter().map(|point| at + attitude * *point));
        self.tips |= (attitude * Vec3::Z).z < TIPS_COS;
        self.time_s += dt_s;
        self.frame_s += dt_s;
        if self.frame_s >= FRAME_S - 1.0e-9 {
            self.frame_s = 0.0;
            if let Some(lost_s) = &mut self.lost_s {
                *lost_s += FRAME_S;
                if *lost_s < LOOK_AROUND_S - 1.0e-9 {
                    return;
                }
                self.find_itself();
            }
            if self.tips {
                self.gathered.clear();
                self.tips = false;
            }
            self.take_frame();
            self.steer();
        }
    }

    /// See [`Odometry::tumble`].
    pub fn tumble(&mut self, imu: &ImuSample) {
        self.odometry.tumble(imu);
    }

    /// It stands again after a fall, somewhere near, with the map it had.
    pub fn stand_again(&mut self, attitude: Quat) {
        self.odometry.stand(attitude);
        self.lost_s = Some(0.0);
        self.frame_s = 0.0;
        self.gathered.clear();
        self.tips = false;
        self.movers = Movers::default();
        self.path = None;
    }

    /// Finds its place on the map from the walls it has seen since it stands again.
    fn find_itself(&mut self) {
        self.lost_s = None;
        let Some((last, _)) = self.keyframe else {
            return;
        };
        let odometry = self.odometry.pose();
        let near = self.pose();
        let scan = scan_points_2d(&self.walls(&self.gathered, odometry), 180);
        let field = |sigma_m| {
            let config = LikelihoodConfig {
                sigma_m,
                ..LikelihoodConfig::default()
            };
            LikelihoodField::from_occupancy(self.slam.grid(), &config).ok()
        };
        let (Some(wide), Some(fine)) = (field(0.2), field(0.1)) else {
            return;
        };
        let sensor = Pose2d::new(0.0, 0.0, 0.0);
        let mut best: Option<ScanMatchResult> = None;
        for config in SEARCH {
            if best.is_some_and(|best| best.score > FITS) {
                break;
            }
            let refine = ScanMatchConfig {
                levels: 6,
                ..search(0.2, 5, 0.06, 5)
            };
            let found = ScanMatcher::new(config)
                .match_scan(&wide, &scan, sensor, near)
                .and_then(|at| ScanMatcher::new(refine).match_scan(&fine, &scan, sensor, at.pose));
            if found.is_some_and(|found| best.is_none_or(|best| found.score > best.score)) {
                best = found;
            }
        }
        let Some(best) = best else {
            return;
        };
        // The matcher goes on from its last frame by the odometry.
        self.slam
            .set_pose(best.pose.compose(odometry.inverse()).compose(last));
        let to_map = self.map_from_odometry();
        let feet_m = self.odometry.position_m.z - STANDING_M;
        // Only where it is flat: a little off, they would be laid on the walls.
        let steps = self.steps();
        let mut off_m: Vec<f64> = self
            .gathered
            .iter()
            .filter_map(|point| {
                let at = to_map.transform_point(Vec3::new(point.x, point.y, 0.0));
                let near = (at.x - best.pose.x_m).hypot(at.y - best.pose.y_m) < 2.0;
                let index = index(at).filter(|_| near)?;
                let cell = self.cells[index];
                let is_ground = (point.z - feet_m).abs() < NEW_M
                    && cell.count >= 5
                    && f64::from(steps[index]) < ROUGH_STEP_M;
                is_ground.then(|| f64::from(cell.height_m) - point.z)
            })
            .collect();
        if off_m.len() >= LEAST_GROUND {
            off_m.sort_unstable_by(f64::total_cmp);
            self.lift_m = off_m[off_m.len() / 2];
        }
        self.gathered.clear();
        // What it mapped here while it slid is not where it seemed.
        self.forget(|away_m| away_m < ANEW_M);
    }

    /// The command that follows the path: forward, left (m/s) and turning left (rad/s).
    pub fn command(&self) -> [f64; 3] {
        self.command
    }

    /// See [`State`].
    pub fn state(&self) -> State {
        self.state
    }

    /// Where the body is by its own estimate.
    pub fn pose(&self) -> Pose2d {
        self.map_from_odometry().compose(self.odometry.pose())
    }

    /// The goal.
    pub fn goal(&self) -> Option<[f64; 2]> {
        self.goal.map(|goal| [goal.x, goal.y])
    }

    /// The path, as points.
    pub fn path(&self) -> &[Pose2d] {
        self.path.as_ref().map_or(&[], Path2d::waypoints)
    }

    /// What moves around it.
    pub fn movers(&self) -> &[Mover] {
        self.movers.around()
    }

    /// The LiDAR's last frame.
    pub fn points(&self) -> &[Vec3] {
        &self.shown
    }

    /// Height of the ground, where the LiDAR has seen it.
    pub fn height_m(&self, at: Vec3) -> Option<f64> {
        let cell = self.cells[index(at)?];
        (cell.count > 0).then_some(f64::from(cell.height_m))
    }

    /// A byte for each cell: 0 not seen, 255 too high to step on, else 100 and the height in cm.
    pub fn picture(&self) -> Vec<u8> {
        let blocked = Self::blocked(&self.steps());
        let cells = self.cells.iter().zip(blocked);
        cells
            .map(|(cell, blocked)| match (cell.count, blocked) {
                (0, _) => 0,
                (_, true) => 255,
                _ => height_byte(f64::from(cell.height_m)),
            })
            .collect()
    }

    fn map_from_odometry(&self) -> Pose2d {
        match self.keyframe {
            Some((odometry, _)) => self.slam.pose().compose(odometry.inverse()),
            None => Pose2d::new(0.0, 0.0, 0.0),
        }
    }

    /// Matches the walls and maps the ground with the points of the last [`FRAME_S`].
    fn take_frame(&mut self) {
        let mut points = std::mem::take(&mut self.gathered);
        let odometry = self.odometry.pose();
        let moving = self.take_movers(&mut points);
        let due = self.keyframe.is_none_or(|(last, at_s)| {
            let moved = last.inverse().compose(odometry);
            moved.x_m.hypot(moved.y_m) > KEYFRAME_M
                || moved.yaw_rad.abs() > KEYFRAME_RAD
                || self.time_s - at_s > KEYFRAME_S
        });
        if due {
            let scan = self.walls(&points, odometry);
            if self
                .slam
                .process(&scan, odometry, Pose2d::new(0.0, 0.0, 0.0))
                .is_ok()
            {
                self.keyframe = Some((odometry, self.time_s));
            }
        }
        let to_map = self.map_from_odometry();
        let mut points: Vec<Vec3> = points
            .into_iter()
            .map(|point| {
                let flat = to_map.transform_point(Vec3::new(point.x, point.y, 0.0));
                Vec3::new(flat.x, flat.y, point.z + self.lift_m)
            })
            .collect();
        self.level(&mut points);
        let here = self.pose();
        for point in &points {
            let range_m = (point.x - here.x_m).hypot(point.y - here.y_m);
            if range_m > GROUND_RANGE_M {
                continue;
            }
            if let Some(index) = index(*point) {
                let cell = &mut self.cells[index];
                let sigma = (HEIGHT_SIGMA_M[0] + HEIGHT_SIGMA_M[1] * range_m) as f32;
                let gain = if cell.count == 0 {
                    1.0
                } else {
                    cell.variance_m2 / (cell.variance_m2 + sigma * sigma)
                };
                cell.height_m += (point.z as f32 - cell.height_m) * gain;
                cell.variance_m2 = if cell.count == 0 {
                    sigma * sigma
                } else {
                    (cell.variance_m2 * (1.0 - gain)).max(LEAST_VARIANCE_M2)
                };
                cell.count = cell.count.saturating_add(1);
            }
        }
        self.clear_gone(&points);
        points.extend(moving);
        self.shown = points;
    }

    /// Takes the points of what moves out, and gives them in the map's frame.
    fn take_movers(&mut self, points: &mut Vec<Vec3>) -> Vec<Vec3> {
        let to_map = self.map_from_odometry();
        let here = to_map.compose(self.odometry.pose());
        let feet_m = self.odometry.position_m.z + self.lift_m - STANDING_M;
        // What is above the ground, with its place in `points`.
        let (mut upright, mut of) = (Vec::new(), Vec::new());
        for (i, point) in points.iter().enumerate() {
            let flat = to_map.transform_point(Vec3::new(point.x, point.y, 0.0));
            let at = Vec3::new(flat.x, flat.y, point.z + self.lift_m);
            if (at.x - here.x_m).hypot(at.y - here.y_m) > MOVER_RANGE_M {
                continue;
            }
            let Some(index) = index(at) else {
                continue;
            };
            let known = self.cells[index].count >= 3;
            let ground_m = if known {
                f64::from(self.cells[index].height_m).min(feet_m + NEW_M)
            } else {
                feet_m
            };
            if at.z - ground_m > NEW_M {
                upright.push((at, known && !self.is_low(index, at.z)));
                of.push(i);
            }
        }
        let moves = self.movers.see(&upright, self.time_s, FRAME_S);
        let mut moving = Vec::new();
        let mut keep = vec![true; points.len()];
        for (((at, _), i), moves) in upright.into_iter().zip(of).zip(moves) {
            if moves {
                keep[i] = false;
                moving.push(at);
            }
        }
        // What is low by its feet is not the ground either.
        let of_mover = |point: &Vec3| {
            let at = to_map.transform_point(Vec3::new(point.x, point.y, 0.0));
            let near = |mover: &Mover| (mover.at - at).length() < MOVER_FEET_M;
            self.movers.around().iter().any(near)
        };
        let mut keep = keep.into_iter();
        points.retain(|point| keep.next().unwrap_or(true) && !of_mover(point));
        moving
    }

    /// Whether the map has only what is well below `height_m` at a cell and next to it, where an
    /// error of the position may put it.
    fn is_low(&self, index: usize, height_m: f64) -> bool {
        let columns = CELLS[0];
        let (row, column) = (index / columns, index % columns);
        let low = |index: usize| {
            let cell = self.cells[index];
            cell.count == 0 || height_m - f64::from(cell.height_m) > NEW_M
        };
        (1..CELLS[1] - 1).contains(&row)
            && (1..columns - 1).contains(&column)
            && (row - 1..=row + 1)
                .flat_map(|row| (column - 1..=column + 1).map(move |column| row * columns + column))
                .all(low)
    }

    /// Takes what is no longer there off the map: where it was, only the ground is seen now.
    fn clear_gone(&mut self, points: &[Vec3]) {
        let here = self.pose();
        // The highest point of the frame in each cell that has one below the map there.
        let mut below: Vec<(usize, f32)> = Vec::new();
        for point in points {
            if (point.x - here.x_m).hypot(point.y - here.y_m) > GROUND_RANGE_M {
                continue;
            }
            let Some(index) = index(*point) else {
                continue;
            };
            let cell = &mut self.cells[index];
            if point.z as f32 > cell.height_m - GONE_M {
                cell.lower = 0;
            } else {
                below.push((index, point.z as f32));
            }
        }
        below.sort_unstable_by(|a, b| a.0.cmp(&b.0).then(b.1.total_cmp(&a.1)));
        below.dedup_by_key(|(index, _)| *index);
        for (index, height_m) in below {
            let cell = &mut self.cells[index];
            cell.lower += 1;
            if cell.lower >= GONE_FRAMES {
                *cell = Cell {
                    height_m,
                    variance_m2: (HEIGHT_SIGMA_M[0] as f32).powi(2),
                    count: 2,
                    lower: 0,
                };
            }
        }
    }

    /// The walls as a flat scan around the body.
    fn walls(&self, points: &[Vec3], odometry: Pose2d) -> LaserScan2d {
        let step = TAU / BEAMS as f64;
        let mut ranges_m = vec![f64::NAN; BEAMS];
        for point in points {
            if !(WALL_BAND_M[0]..WALL_BAND_M[1]).contains(&(point.z + self.lift_m)) {
                continue;
            }
            let local = odometry.inverse_transform_point(Vec3::new(point.x, point.y, 0.0));
            let beam = ((local.y.atan2(local.x) + PI) / step).round() as usize % BEAMS;
            // The first wall in this direction; `min` drops the NaN.
            ranges_m[beam] = local.length().min(ranges_m[beam]);
        }
        LaserScan2d {
            time_s: self.time_s,
            frame: FrameId::new("base"),
            angle_min_rad: -PI,
            angle_increment_rad: step,
            range_min_m: 0.1,
            range_max_m: 25.0,
            ranges_m,
        }
    }

    /// Lays a frame on the ground mapped so far: the height adds up errors over the way, and the
    /// attitude is a little off at every step.
    fn level(&mut self, points: &mut [Vec3]) {
        let here = self.pose();
        // Normal equations of a plane through the points' heights over the map.
        let (mut a, mut b, mut n) = ([[0.0_f64; 3]; 3], [0.0_f64; 3], 0);
        for point in points.iter() {
            let (x, y) = (point.x - here.x_m, point.y - here.y_m);
            if x.hypot(y) > 3.0 {
                continue;
            }
            let Some(cell) = index(*point).map(|index| self.cells[index]) else {
                continue;
            };
            let off = f64::from(cell.height_m) - point.z;
            if cell.count < 5 || off.abs() > 0.05 {
                continue;
            }
            let row = [1.0, x, y];
            // Far points tell the lean, and the near ones the height.
            let sigma = HEIGHT_SIGMA_M[0] + HEIGHT_SIGMA_M[1] * x.hypot(y);
            let weight = (HEIGHT_SIGMA_M[0] / sigma).powi(2);
            for i in 0..3 {
                for j in 0..3 {
                    a[i][j] += weight * row[i] * row[j];
                }
                b[i] += weight * row[i] * off;
            }
            n += 1;
        }
        if n < 100 {
            return;
        }
        // Holds the lean near the IMU's where few points tell it.
        a[1][1] += 20.0;
        a[2][2] += 20.0;
        let Some([lift, along, across]) = solve(a, b) else {
            return;
        };
        for point in points.iter_mut() {
            point.z += lift + along * (point.x - here.x_m) + across * (point.y - here.y_m);
        }
        self.lift_m += lift;
    }

    /// The highest step at every cell seen, in metres: 0 where nothing is known.
    ///
    /// The map smears a riser over a few cells, so a low step is the rise within `STEP_WAY`
    /// cells, which a slope steeper than it walks has too. From `SURE_STEP_M` on, only the
    /// cells next to it count.
    pub fn steps(&self) -> Vec<f32> {
        let columns = CELLS[0];
        let mut steps = vec![0.0_f32; self.cells.len()];
        let seen = |index: usize| {
            let cell = self.cells[index];
            (cell.count >= 2).then_some(cell.height_m)
        };
        for row in 0..CELLS[1] - SHADOW_WAY {
            for column in SHADOW_WAY..columns - SHADOW_WAY {
                let index = row * columns + column;
                let Some(here) = seen(index) else {
                    continue;
                };
                // Each pair of cells once: its step counts for both. Diagonal ones are longer.
                for (by, ways) in [
                    (1, [STEP_WAY, SHADOW_WAY]),
                    (columns, [STEP_WAY, SHADOW_WAY]),
                    (columns + 1, [3, 5]),
                    (columns - 1, [3, 5]),
                ] {
                    let mut shadow = true;
                    for way in 1..=ways[1] {
                        if way > ways[0] && !shadow {
                            break;
                        }
                        let other = index + way * by;
                        let Some(there) = seen(other) else {
                            continue;
                        };
                        let step = (there - here).abs();
                        if way <= 2 || shadow || f64::from(step) <= SURE_STEP_M {
                            steps[index] = steps[index].max(step);
                            steps[other] = steps[other].max(step);
                        }
                        shadow = false;
                    }
                }
            }
        }
        steps
    }

    /// Whether each cell is too high to step on, from [`Self::steps`].
    pub fn blocked(steps: &[f32]) -> Vec<bool> {
        let columns = CELLS[0];
        let high = |index: usize| f64::from(steps[index]) > MAX_STEP_M;
        (0..steps.len())
            .map(|index| {
                if !high(index) || f64::from(steps[index]) > SURE_STEP_M {
                    return high(index);
                }
                // One of them alone may be noise.
                let below = index - columns;
                let above = index + columns;
                let around = [below - 1, below, below + 1, index - 1, index + 1]
                    .into_iter()
                    .chain([above - 1, above, above + 1]);
                around.filter(|&other| high(other)).count() >= 4
            })
            .collect()
    }

    /// Forgets the ground at the distances from the robot for which `is_gone` holds, to look at it again.
    fn forget(&mut self, is_gone: impl Fn(f64) -> bool) {
        let here = self.pose();
        let grid = empty_grid();
        for (index, cell) in self.cells.iter_mut().enumerate() {
            let at = grid.grid_to_world(coord(index));
            if is_gone((at.x - here.x_m).hypot(at.y - here.y_m)) {
                *cell = Cell::default();
            }
        }
    }

    /// Plans a way to the goal, around what moves too if `around`.
    fn plan(&mut self, goal: Vec3, around: bool) -> Result<Path2d, PlanError> {
        let steps = self.steps();
        let blocked = Self::blocked(&steps);
        let mut grid = empty_grid();
        for (index, blocked) in blocked.iter().enumerate() {
            let cell = coord(index);
            if *blocked {
                grid.apply_occupied(cell, 5.0);
            } else {
                // Not known is free too, at a cost: a goal may lie where it has not looked yet.
                grid.apply_free(cell, -5.0);
            }
        }
        let config = CostmapConfig {
            inscribed_radius_m: CLEAR_M,
            inflation_radius_m: ROOM_M,
            cost_scaling_factor: 5.0,
            ..CostmapConfig::default()
        };
        let mut costmap =
            Costmap::from_occupancy(&grid, &config).map_err(|_| PlanError::NonFiniteConfig)?;
        for (index, step) in steps.iter().enumerate() {
            let cell = coord(index);
            if costmap.cost_at(cell).unwrap_or(COST_LETHAL) >= rne_nav::COST_INSCRIBED {
                costmap.apply_cost(cell, COST_LETHAL);
            } else if self.cells[index].count == 0 {
                costmap.apply_cost(cell, UNKNOWN_COST);
            } else if f64::from(*step) > ROUGH_STEP_M {
                costmap.apply_cost(cell, ROUGH_COST);
            }
        }
        if around {
            self.keep_off(&mut costmap);
        }
        let here = self.pose();
        let start = nearest_free(&costmap, Vec3::new(here.x_m, here.y_m, 0.0), GET_OUT_M)
            .ok_or(PlanError::StartBlocked)?;
        let goal = nearest_free(&costmap, goal, NUDGE_M).ok_or(PlanError::GoalBlocked)?;
        let config = GlobalPlannerConfig {
            cost_weight: 3.0,
            ..GlobalPlannerConfig::default()
        };
        self.steps = steps;
        let found = plan_path(&costmap, start, goal, &config)?;
        // Another way that is hardly better, a step to the side, only makes it swerve.
        let price = |path: &Path2d| price(path, &costmap, start, config.cost_weight);
        let kept = self.path.take().filter(|path| {
            let ends_there = path
                .goal()
                .is_some_and(|end| (end.x_m - goal.x).hypot(end.y_m - goal.y) < CELL_M);
            ends_there
                && price(path)
                    .is_some_and(|old| price(&found).is_some_and(|new| old < new + KEEP_M))
        });
        Ok(kept.unwrap_or(found))
    }

    /// Closes the ground around what moves, and where it is about to be.
    fn keep_off(&self, costmap: &mut Costmap) {
        let reach = (MOVER_ROOM_M / CELL_M) as isize;
        for mover in self.movers.around() {
            for part in 0..=2 {
                let at = mover.after(MOVER_AHEAD_S * f64::from(part) / 2.0);
                let Some(middle) = costmap.world_to_grid(at) else {
                    continue;
                };
                for y in -reach..=reach {
                    for x in -reach..=reach {
                        let away = CELL_M * (x as f64).hypot(y as f64);
                        let cost = if away < MOVER_CLEAR_M {
                            COST_LETHAL
                        } else if away < MOVER_ROOM_M {
                            MOVER_COST
                        } else {
                            continue;
                        };
                        let cell = GridCoord {
                            x: middle.x + x,
                            y: middle.y + y,
                        };
                        if costmap.contains(cell) {
                            costmap.apply_cost(cell, cost);
                        }
                    }
                }
            }
        }
    }

    /// The highest step of the path under the hind feet, the body and what comes next.
    fn highest_step(&self, path: &Path2d, along_m: f64) -> f32 {
        (-4..=8)
            .filter_map(|k| path.point_at_distance(along_m + f64::from(k) * 0.08))
            .filter_map(index)
            .map(|index| self.steps[index])
            .fold(0.0, f32::max)
    }

    /// Whether it stands on steps on which it had better not turn round.
    fn on_steep_steps(&self) -> bool {
        let here = self.pose();
        self.path.as_ref().is_some_and(|path| {
            path.closest_point(Vec3::new(here.x_m, here.y_m, 0.0))
                .is_some_and(|at| self.highest_step(path, at.arc_length_m) > STEEP_STEP_M)
        })
    }

    /// Whether going along the path from `along_m` at `speed_m_s` would bring it too near to
    /// something that moves.
    fn meets(&self, path: &Path2d, along_m: f64, speed_m_s: f64) -> bool {
        let here = self.pose();
        let here = Vec3::new(here.x_m, here.y_m, 0.0);
        self.movers.around().iter().any(|mover| {
            // One that is too near already must not get nearer.
            let least = KEEP_OFF_M.min((mover.at - here).length() - 0.02);
            (1..=8).any(|part| {
                let ahead_s = LOOK_AHEAD_S * f64::from(part) / 8.0;
                let at = path
                    .point_at_distance(along_m + speed_m_s * ahead_s)
                    .unwrap_or(here);
                let at = Vec3::new(at.x, at.y, 0.0);
                (mover.after(ahead_s) - at).length() < least
            })
        })
    }

    /// Plans anew if it is time, and follows the path.
    fn steer(&mut self) {
        self.command = [0.0; 3];
        let Some(goal) = self.goal.filter(|_| self.state == State::Walking) else {
            return;
        };
        self.plan_in_s -= FRAME_S;
        if self.plan_in_s <= 0.0 {
            let among = !self.movers.around().is_empty();
            self.plan_in_s = if among { PLAN_AMONG_S } else { PLAN_S };
            // Where something stands in the only way, or the way around it is long, it goes there and waits.
            let steep = self.on_steep_steps();
            let kept = self.path.clone();
            let mut found = self.plan(goal, true);
            if among {
                self.path = kept;
                let straight = self.plan(goal, false);
                let far = |path: &Path2d| {
                    straight
                        .as_ref()
                        .is_ok_and(|other| path.length_m() > other.length_m() + WORTH_M)
                };
                if steep || found.as_ref().map_or(true, far) {
                    found = straight;
                }
            }
            match found {
                Ok(path) => {
                    self.no_way_s = 0.0;
                    self.path = Some(path);
                }
                Err(_) => {
                    self.no_way_s += self.plan_in_s;
                    self.path = None;
                }
            }
        }
        if self.no_way_s >= FORGET_AFTER_S && !self.looked_again {
            self.looked_again = true;
            self.no_way_s = 0.0;
            self.forget(|away_m| away_m > FORGET_BEYOND_M);
        }
        if self.no_way_s >= NO_WAY_S {
            self.state = State::NoWay;
        }
        let Some(path) = &self.path else {
            return;
        };
        let here = self.pose();
        let at = Vec3::new(here.x_m, here.y_m, 0.0);
        let Some(closest) = path.closest_point(at) else {
            return;
        };
        let left = path.length_m() - closest.arc_length_m;
        let end = path
            .goal()
            .map_or(at, |pose| Vec3::new(pose.x_m, pose.y_m, 0.0));
        if (end - at).length() < GOAL_TOLERANCE_M {
            self.state = State::Arrived;
            self.path = None;
            return;
        }
        // What moves makes it wait, and go other ways.
        if !self.movers.around().is_empty() && self.waited_s < WAIT_S {
            self.waited_s += FRAME_S;
            self.least.1 += FRAME_S;
        }
        let detour = left > self.least.0 + DETOUR_M && self.detours < MOST_DETOURS;
        self.detours += u32::from(detour);
        if left < self.least.0 - 0.05 || detour {
            self.least = (left, self.time_s);
            self.waited_s = 0.0;
        } else if self.time_s - self.least.1 > STALL_S {
            self.state = State::Stuck;
            self.path = None;
            return;
        }
        let most = if self.highest_step(path, closest.arc_length_m) > CAREFUL_STEP_M {
            CAREFUL_M_S
        } else {
            f64::INFINITY
        };
        let aim = path
            .point_at_distance(closest.arc_length_m + LOOKAHEAD_M)
            .unwrap_or(end);
        let ahead = here.inverse_transform_point(aim);
        let off = ahead.y.atan2(ahead.x);
        let speed = self
            .speed_m_s
            .min(most)
            .min(0.15 + 0.8 * (end - at).length());
        let speed = [1.0, 0.5]
            .map(|share| share * speed)
            .into_iter()
            .find(|speed| !self.meets(path, closest.arc_length_m, *speed));
        let Some(speed) = speed else {
            return;
        };
        // Turns on the spot first if the way leads elsewhere.
        let forward = speed * ((off.cos() - 0.5) * 2.0).max(0.0);
        self.command = [
            forward,
            (speed * off.sin()).clamp(-MAX_LEFT_M_S, MAX_LEFT_M_S) * off.cos().max(0.0),
            (2.0 * off).clamp(-MAX_TURN_RAD_S, MAX_TURN_RAD_S),
        ];
    }
}

/// The world position of cell (0, 0)'s corner, in the map's frame.
fn origin() -> Pose2d {
    let [x, y] = CELLS.map(|cells| -0.5 * cells as f64 * CELL_M);
    Pose2d::new(x, y, 0.0)
}

fn empty_grid() -> OccupancyGrid {
    OccupancyGrid::new(CELLS[0], CELLS[1], CELL_M, origin()).expect("the grid is valid")
}

/// A height in [`Nav::picture`].
pub(crate) fn height_byte(height_m: f64) -> u8 {
    (100.0 + height_m * 100.0).round().clamp(1.0, 254.0) as u8
}

/// The cell of a point of the map.
pub(crate) fn index(at: Vec3) -> Option<usize> {
    let origin = origin();
    let column = (at.x - origin.x_m) / CELL_M;
    let row = (at.y - origin.y_m) / CELL_M;
    let inside = column >= 0.0 && row >= 0.0;
    let (column, row) = (column as usize, row as usize);
    (inside && column < CELLS[0] && row < CELLS[1]).then_some(row * CELLS[0] + column)
}

fn coord(index: usize) -> GridCoord {
    GridCoord {
        x: (index % CELLS[0]) as isize,
        y: (index / CELLS[0]) as isize,
    }
}

/// What the way along `path` from near `at` costs, in metres of open ground; `None` if it is blocked.
fn price(path: &Path2d, costmap: &Costmap, at: Vec3, weight: f64) -> Option<f64> {
    let mut along_m = path.closest_point(at)?.arc_length_m;
    let mut sum = 0.0;
    while along_m < path.length_m() {
        let cell = costmap.world_to_grid(path.point_at_distance(along_m)?)?;
        if costmap.is_lethal(cell) {
            return None;
        }
        let cost = f64::from(costmap.cost_at(cell)?) / f64::from(COST_LETHAL);
        sum += CELL_M * (1.0 + weight * cost);
        along_m += CELL_M;
    }
    Some(sum)
}

/// `at`, or the middle of the nearest cell that is not lethal within so many metres.
fn nearest_free(costmap: &Costmap, at: Vec3, within_m: f64) -> Option<Vec3> {
    let here = costmap.world_to_grid(at)?;
    if !costmap.is_lethal(here) {
        return Some(at);
    }
    let reach = (within_m / CELL_M) as isize;
    let around = (-reach..=reach).flat_map(|y| (-reach..=reach).map(move |x| (x, y)));
    around
        .filter(|(x, y)| x * x + y * y <= reach * reach)
        .map(|(x, y)| (x * x + y * y, here.x + x, here.y + y))
        .filter(|&(_, x, y)| {
            let cell = GridCoord { x, y };
            costmap.contains(cell) && !costmap.is_lethal(cell)
        })
        .min()
        .map(|(_, x, y)| costmap.grid_to_world(GridCoord { x, y }))
}

/// Solves three equations by Cramer's rule.
fn solve(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let determinant = |m: [[f64; 3]; 3]| {
        Vec3::from_array(m[0]).dot(Vec3::from_array(m[1]).cross(Vec3::from_array(m[2])))
    };
    let whole = determinant(a);
    (whole.abs() > 1.0e-9).then(|| {
        std::array::from_fn(|column| {
            let mut replaced = a;
            for row in 0..3 {
                replaced[row][column] = b[row];
            }
            determinant(replaced) / whole
        })
    })
}
