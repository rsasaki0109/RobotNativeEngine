//! Mapping, localization and navigation from the robot's own sensors, with RNE's crates:
//! `rne_slam::Slam2d` on the LiDAR and odometry, a depth-camera obstacle layer for what the
//! LiDAR's plane misses (table tops), `rne_nav` costmaps, A* and the dynamic-window local
//! planner, and `rne_explore` for frontier exploration.
//!
//! Everything here is in the map frame: the odometry frame at the start, which the robot does
//! not know the world position of. The caller converts goals from the world.

use std::collections::HashSet;

use crate::robot::{BASE_Z, FOOTPRINT_R, HALF_SIZE};
use crate::sensors::{lidar_from_base, wrap, Depth, DEPTH_MAX_M, LIDAR_MAX_M};
use rne_explore::{Decision, Explorer, ExplorerConfig, FrontierConfig, ScorePolicy, SensorModel};
use rne_math::Vec3;
use rne_nav::{
    plan_path, Costmap, CostmapConfig, DwaConfig, DwaOutcome, DwaPlanner, GlobalPlannerConfig,
    GridCoord, LaserScan2d, OccupancyGrid, Path2d, Pose2d, VelocityCommand2d,
};
use rne_slam::{scan_points_2d, LikelihoodField, ScanMatcher, Slam2d, SlamConfig};
use serde::Serialize;

pub const RESOLUTION_M: f64 = 0.05;
/// A keyframe goes to SLAM after this much odometry travel or turn, or this long: the base may
/// be nudged while the arm works.
const KEYFRAME_M: f64 = 0.25;
const KEYFRAME_RAD: f64 = 0.25;
const KEYFRAME_S: f64 = 2.0;
/// A scan goes onto the map when more than this share of it is not on it yet, or passes through what is.
const NEWS: f64 = 0.02;
/// Or when it sees across more than so many cells that are not known yet.
const NEW_CELLS: usize = 8;
/// Base speed limits.
pub const MAX_SPEED: f64 = 0.5;
pub const MAX_TURN: f64 = 1.2;
/// Extra clearance kept beyond the footprint, for estimate error.
const MARGIN_M: f64 = 0.06;
/// With no way to a goal at that margin, one at this is taken: hardly wider than the robot.
const TIGHT_MARGIN_M: f64 = 0.01;
/// A way longer than so many times the straight one, and so many metres, goes far round; one through
/// narrower places is taken instead if it is no longer than this share of it.
const FAR_ROUND: [f64; 2] = [1.3, 2.0];
const SHORT_CUT: f64 = 0.6;
/// The path is planned again this often.
const REPLAN_S: f64 = 1.0;
const GOAL_TOLERANCE_M: f64 = 0.12;
const YAW_TOLERANCE: f64 = 0.06;
/// Once at a goal, the base drives to it again only if pushed this far off.
const REARRIVE_M: f64 = 0.25;
/// Goals with a heading (poses for the arm to work from) are reached this closely.
const FACE_TOLERANCE_M: f64 = 0.04;
/// A drive that has got no nearer its goal (by [`PROGRESS_M`] of path) for this long has failed.
/// A path longer by [`DETOUR_M`] is another way there, and starts the count again: up to
/// [`MAX_DETOURS`] times without coming anywhere new (a cell of [`PLACE_M`]) in between.
const STALL_S: f64 = 12.0;
/// Waiting for the way to open again is counted apart, and has failed after this long.
const SHUT_STALL_S: f64 = 30.0;
/// So far from where it got stuck in a narrow way it is through.
const THROUGH_M: f64 = 1.0;
/// It explores where it would see at least so much more, and through narrow ways only a room.
const LEAST_GAIN_M2: f64 = 0.3;
const ROOM_GAIN_M2: f64 = 2.0;
/// Not further than this from where it was for a while, it is stuck.
const STUCK_M: f64 = 0.3;
const PROGRESS_M: f64 = 0.05;
const DETOUR_M: f64 = 1.0;
const MAX_DETOURS: u32 = 4;
const PLACE_M: f64 = 0.5;
/// The last stretch to a goal is driven straight when it is this short and clear.
const DOCK_M: f64 = 0.6;
/// Docking, and a pose to dock into, keep this beyond the footprint: less than the planner's
/// margin, driven slowly and straight.
const DOCK_CLEARANCE_M: f64 = 0.03;
/// Having got no further than this for so long, too close to something to plan from there, it drives
/// clear of it: to a place this near with room around it. How far it has to turn for that counts as
/// so much way per radian.
const STILL_M: f64 = 0.1;
const STILL_S: f64 = 1.5;
const CLEAR_WITHIN_M: f64 = 0.6;
const CLEAR_TURN_M: f64 = 0.15;
/// It is there from this near; and on the way it comes no nearer to anything than by so much.
const CLEAR_THERE_M: f64 = 0.03;
const CLEAR_SLACK_M: f64 = 0.02;
/// Up to a table the base comes closer than it could turn: it lines up this far back, and pulls
/// in and out straight, slowly.
const PULL_IN_M: f64 = 0.12;
const PULL_IN_M_S: f64 = 0.1;
const PULLED_IN_M: f64 = 0.015;
/// Pulling in or out takes no longer than this, or something is in the way.
const PULL_LIMIT_S: f64 = 4.0;
/// At a goal with a heading the base goes on, straight and slowly, until it is no further short of
/// it than this: a few centimetres short, the arm may not clear the edge of a table. No longer than
/// so many seconds, and it turns again only if it has come off the heading by this much.
const SHORT_OF_M: f64 = 0.01;
const CREEP_LIMIT_S: f64 = 3.0;
const CREPT_YAW_TOLERANCE: f64 = 0.12;
/// Depth points between these heights above the floor are obstacles for the base.
const OBSTACLE_MIN_Z: f32 = 0.06;
/// The floor is not seen under what is no higher than this: where it is, that was a speck of noise.
const SPECK_M: f32 = 0.10;
/// About how far a thing on the floor reaches from its middle.
const LYING_R_M: f64 = 0.05;
const OBSTACLE_MAX_Z: f32 = 1.1;
/// A thing to pick up is so far across at most, half of it; what it stands on is seen within this;
/// and it stands out by so much.
const THING_M: f64 = 0.15;
const THING_RIM_M: f64 = 0.30;
const BUMP_M: f64 = 0.025;
/// Log-odds for the depth layer: a hit counts more than a sighting of the floor.
const DEPTH_HIT: f64 = 0.9;
const DEPTH_FLOOR: f64 = -0.4;
/// And for an obstacle the camera sees at least [`SEEN_PAST_M`] past, looking these far
/// ([`BELOW_TOP_M`]) under its top.
const DEPTH_THROUGH: f64 = -0.9;
const SEEN_PAST_M: f32 = 0.15;
const BELOW_TOP_M: [f32; 2] = [0.02, 0.05];
/// Something the depth camera marked where the LiDAR had a return this close stands in the
/// LiDAR's plane; it is gone once the beams around it, looked at from this near, all pass it.
const BESIDE_M: f64 = 0.25;
const GONE_RANGE_M: f64 = 3.5;
/// With no way to the goal for this long, the depth camera's layer is forgotten but for what is
/// this near: someone seen there may have gone since, out of sight from where the robot waits.
/// What does stand there is seen again on the way.
const FORGET_BEYOND_M: f64 = 1.0;
const FORGET_S: f64 = 3.0;
/// From then on it also turns on the spot, for the camera to see what is still there nearby.
/// Someone's two legs are not wider than this, and stand so far in front of what is behind them.
const LEGS_M: f64 = 0.5;
const CLEAR_OF_M: f64 = 0.25;
/// Legs seen in one place in so many scans are those of a table or a chair: nobody stands in front
/// of the robot for so long.
const STOOD_SCANS: u8 = 120;
/// Nearer than this it may be the robot's own arm, down at the floor.
const ARM_M: f64 = 1.0;
/// Once so many cells had legs in them and then did not, there are people about.
const WALKED_CELLS: usize = 20;
/// What the depth camera sees this near to something that moves belongs to that.
const MOVER_M: f64 = 0.4;
/// Of what stands by itself on the map, no more cells than this may have been someone.
const SMALL_CELLS: usize = 20;
/// Off the map again after so many scans that pass it, from this near.
const GONE_SCANS: u8 = 5;
const GONE_MAP_M: f64 = 3.0;
/// When someone in the way makes the way so much longer, the robot waits this near to them for up
/// to so long, before it goes round. Someone who stands in front of a robot mostly walks on.
const ROUND_M: f64 = 1.5;
const HOLD_M: f64 = 1.0;
const HOLD_S: f64 = 20.0;
/// With people about, it looks again for so long before it takes the nearest place to the goal for
/// the best there is.
const SHORT_S: f64 = 10.0;
/// This near to where it waits it stands still.
const HOLD_NEAR_M: f64 = 0.3;
const LOOK_ROUND_RAD_S: f64 = 0.6;
/// A LiDAR return on floor known to be free, and this many cells from anything mapped, is
/// something that has moved there: planned around for as long as it is seen.
const MOVED_CELLS: isize = 2;
/// The depth camera counts as having looked at what it hits this close.
const VIEW_RANGE_M: f32 = 2.5;
/// From further away than this, a look does not tell what small things there are; and the second time
/// around it looks from nearer.
const LOOK_M: f32 = 2.2;
const LOOK_AGAIN_M: f32 = 1.6;
/// Tops of furniture between these heights are looked at too, from at least so much higher.
const TOP_LOW_M: f32 = 0.3;
const TOP_HIGH_M: f32 = 1.0;
const TOP_FROM_M: f32 = 0.15;
/// A table may go on for so many cells from where it has seen it, unless it has seen from so high up
/// that there is none; that is worth so much of what is surely a table.
const OVER_CELLS: isize = 6;
/// So high are tables that the LiDAR sees under; and what is so far below a top is not on it.
const TABLE_M: f32 = 0.73;
const UNDER_TOP_M: f32 = 0.05;
const OVER_WORTH: f64 = 0.5;
/// From nearer than this what stands there is told apart.
const TOP_VIEW_M: f32 = 1.5;
/// So many cells of a top not looked at in a 7 × 7 window, its edge for one, are worth a look.
const UNVIEWED_TOP: usize = 5;
const UNVIEWED_OVER: usize = 12;
/// So many cells of floor not looked at in such a window are.
const UNVIEWED_FLOOR: usize = 30;
/// What a cell of the top of something else than a table, and what four by four cells of floor are
/// worth, of what two by two cells of a table's top are.
const OTHER_TOP_WORTH: f64 = 0.25;
const FLOOR_WORTH: f64 = 0.5;
/// It looks from a grid of so many cells, in so many directions, at what is this far to each side
/// and between so near and so far; and a look costs as much as driving this far.
const VIEW_FROM_CELLS: isize = 5;
const VIEW_TURNS: usize = 24;
const VIEW_HALF_RAD: f64 = 0.45;
const VIEW_NEAR_M: f64 = 0.5;
const VIEW_TOP_M: f64 = 1.3;
const VIEW_FLOOR_M: f64 = 1.6;
const VIEW_COST_M: f64 = 0.5;
/// Something that may be what it searches for is worth so much, seen from so near.
const HINT_WORTH: f64 = 100.0;
const VIEW_HINT_M: f64 = 1.2;

/// Somewhere left to search.
struct Unviewed {
    cell: GridCoord,
    at: Vec3,
    /// It has to be seen from nearer than this.
    far_m: f64,
    worth: f64,
}

/// The height of a table top not seen itself is that of its rim: of at least this many cells
/// seen within this distance.
const RIM_CELLS: usize = 6;
const RIM_M: f64 = 0.8;

/// What the robot is doing on its own.
#[derive(Clone, Debug, PartialEq)]
pub enum Task {
    Idle,
    /// Go to a map-frame pose; the yaw is kept only when `face` is set.
    GoTo {
        goal: Pose2d,
        face: bool,
    },
    Explore,
    /// Turn in place to a map-frame heading.
    Turn {
        yaw: f64,
    },
}

/// Navigation progress for the page.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum NavState {
    Idle,
    Driving,
    Turning,
    Recovering,
    Reached,
    Explored,
    Failed { reason: String },
}

pub struct Autonomy {
    slam: Slam2d,
    slam_config: SlamConfig,
    /// The odometry at the last scan that went onto the map, and at the last one matched with it.
    keyframe_odom: Option<Pose2d>,
    matched_odom: Option<Pose2d>,
    keyframe_s: f64,
    /// Map-frame estimate of the base.
    pub estimate: Pose2d,
    /// The depth camera's obstacle layer, aligned with the SLAM grid.
    obstacles: OccupancyGrid,
    /// Per cell of the same grid, the highest obstacle point the depth camera has seen there
    /// (metres above the floor; 0 for nothing): table tops to put things on.
    heights: Vec<f32>,
    /// Cells of the layer where the LiDAR sees the same thing (see [`BESIDE_M`]).
    in_plane: Vec<bool>,
    /// The last scan, and where it saw something that is not on the map (see [`MOVED_CELLS`]).
    scan: Option<LaserScan2d>,
    moved: Vec<GridCoord>,
    /// Per cell of the SLAM grid, how many scans in a row have passed what is on the map there: from
    /// [`GONE_SCANS`] it is taken for someone who has walked on.
    passed: Vec<u8>,
    /// Per cell, in how many scans there was something like legs there, less those that passed it.
    stood: Vec<u8>,
    /// How many cells legs have left again.
    walked: usize,
    /// Where of [`Self::moved`] it looks like someone's legs.
    legs: Vec<GridCoord>,
    /// Cells the depth camera has looked at (hit within `view_m`), for searching.
    viewed: Vec<bool>,
    /// Those where it has seen the top of something from above.
    topped: Vec<bool>,
    /// And where it has seen from as high up that there is none.
    bare: Vec<bool>,
    /// From how near a look counts.
    view_m: f32,
    /// The SLAM grid with the obstacle layer on top, and its costmap.
    merged: OccupancyGrid,
    /// Things lying on the floor, map frame: too low for the LiDAR, but not to be driven over.
    lying: Vec<[f64; 2]>,
    costmap: Option<Costmap>,
    costmap_dirty: bool,
    pub task: Task,
    pub state: NavState,
    pub path: Option<Path2d>,
    replan_in: f64,
    explorer: Explorer,
    dwa: DwaPlanner,
    command: VelocityCommand2d,
    recovery_s: f64,
    blocked_s: f64,
    progress: Progress,
    /// Why there is no way to the goal at the moment.
    shut: String,
    shut_s: f64,
    /// Waiting for someone to get out of the way: how much way is left after the end of the path,
    /// and for how long it has waited on this drive since it last got on.
    hold: Option<f64>,
    held_s: f64,
    /// How long it has looked again from the nearest place to the goal.
    short_s: f64,
    looking: bool,
    /// The way there is planned and driven at [`TIGHT_MARGIN_M`].
    tight: bool,
    /// Exploring, it got stuck here, in a narrow way: it goes on with the least margin until it is through.
    squeezed_at: Option<Pose2d>,
    /// It explores what only narrow ways lead to: there is nothing else left.
    through_narrow: bool,
    /// Where it is while it explores, and how long it has not got away from there.
    stood_at: Option<Pose2d>,
    stood_s: f64,
    /// The last [`Autonomy::approach`] led out by a way that needs that.
    narrow_way: bool,
    /// The pose the base has pulled in to, from [`PULL_IN_M`] back, or is pulling in to.
    pulled_in: Option<Pose2d>,
    pull_s: f64,
    /// For how long it has gone the last of the way to a goal with a heading ([`SHORT_OF_M`]).
    creep_s: f64,
    /// Where it has hardly moved from, and for how long; and where it drives to to get clear.
    still: Option<(Pose2d, f64)>,
    clear_at: Option<Vec3>,
    /// The goal position has been reached; only the heading is left (until pushed well off).
    arrived: bool,
    /// Replans in a row that found nothing left to explore.
    done_count: usize,
    /// Incremented whenever the map changes, so the page refetches it.
    pub map_version: u64,
    pub keyframes: usize,
}

/// How a drive to a goal is getting on: the least path left so far, and for how long that has
/// not got any less.
#[derive(Default)]
struct Progress {
    least_m: Option<f64>,
    since_s: f64,
    waited_s: f64,
    detours: u32,
    been: HashSet<(i64, i64)>,
}

impl Progress {
    /// Counts `dt` more seconds, of waiting if the way is `shut`; true when the path has not got
    /// shorter for too long. The way goes on for `beyond_m` after the path.
    fn stalled(
        &mut self,
        dt: f64,
        shut: bool,
        path: Option<&Path2d>,
        beyond_m: f64,
        at: Pose2d,
    ) -> bool {
        if shut {
            self.waited_s += dt;
        } else {
            self.since_s += dt;
        }
        let place = |m: f64| (m / PLACE_M).floor() as i64;
        if self.been.insert((place(at.x_m), place(at.y_m))) {
            self.detours = 0;
        }
        if let Some(path) = path {
            let done = path
                .closest_point(Vec3::new(at.x_m, at.y_m, 0.0))
                .map_or(0.0, |c| c.arc_length_m);
            let left = path.length_m() - done + beyond_m;
            let least = self.least_m.unwrap_or(f64::INFINITY);
            // A way that turned out to be shut makes for a longer one.
            let detour = left > least + DETOUR_M && self.detours < MAX_DETOURS;
            if left < least - PROGRESS_M || detour {
                self.detours += detour as u32;
                self.least_m = Some(left);
                self.since_s = 0.0;
                self.waited_s = 0.0;
            }
        }
        self.since_s > STALL_S || self.waited_s > SHUT_STALL_S
    }
}

impl Autonomy {
    /// An empty map `size_m` on a side, centred on the start.
    pub fn new(size_m: f64) -> Self {
        let cells = (size_m / RESOLUTION_M).round() as usize;
        let grid = OccupancyGrid::new(
            cells,
            cells,
            RESOLUTION_M,
            Pose2d::new(-size_m / 2.0, -size_m / 2.0, 0.0),
        )
        .expect("grid");
        // The odometry is good from one keyframe to the next, so the matcher searches close
        // around it, down to a few millimetres, on a sharper field than its default.
        let mut config = SlamConfig {
            max_beams: 360,
            ..SlamConfig::default()
        };
        config.matcher.linear_window_m = 0.15;
        config.matcher.angular_window_rad = 0.08;
        config.matcher.levels = 7;
        config.likelihood.sigma_m = 0.1;
        let slam = Slam2d::new(grid.clone(), config);
        Self {
            slam,
            slam_config: config,
            matched_odom: None,
            keyframe_odom: None,
            keyframe_s: 0.0,
            estimate: Pose2d::new(0.0, 0.0, 0.0),
            obstacles: grid.clone(),
            heights: vec![0.0; cells * cells],
            in_plane: vec![false; cells * cells],
            scan: None,
            moved: Vec::new(),
            passed: vec![0; cells * cells],
            stood: vec![0; cells * cells],
            walked: 0,
            legs: Vec::new(),
            viewed: vec![false; cells * cells],
            topped: vec![false; cells * cells],
            bare: vec![false; cells * cells],
            view_m: LOOK_M,
            merged: grid,
            lying: Vec::new(),
            costmap: None,
            costmap_dirty: true,
            task: Task::Idle,
            state: NavState::Idle,
            path: None,
            replan_in: 0.0,
            explorer: Explorer::new(explorer_config(MARGIN_M, LEAST_GAIN_M2)),
            still: None,
            clear_at: None,
            dwa: DwaPlanner::new(DwaConfig {
                max_linear_m_s: MAX_SPEED,
                min_linear_m_s: 0.0,
                max_angular_rad_s: MAX_TURN,
                max_linear_accel_m_s2: 0.8,
                max_angular_accel_rad_s2: 2.5,
                linear_samples: 6,
                angular_samples: 13,
                simulate_time_s: 1.2,
                simulation_step_s: 0.1,
                goal_tolerance_m: GOAL_TOLERANCE_M,
                heading_lookahead_m: 0.6,
                heading_weight: 1.0,
                clearance_weight: 0.6,
                velocity_weight: 0.6,
                path_weight: 1.4,
                allow_unknown: true,
            }),
            command: VelocityCommand2d::ZERO,
            recovery_s: 0.0,
            blocked_s: 0.0,
            progress: Progress::default(),
            shut: String::new(),
            shut_s: 0.0,
            hold: None,
            held_s: 0.0,
            short_s: 0.0,
            looking: false,
            tight: false,
            squeezed_at: None,
            through_narrow: false,
            stood_at: None,
            stood_s: 0.0,
            narrow_way: false,
            pulled_in: None,
            pull_s: 0.0,
            creep_s: 0.0,
            done_count: 0,
            arrived: false,
            map_version: 0,
            keyframes: 0,
        }
    }

    /// Takes a LiDAR scan with the odometry pose at the time; maps it when the robot has moved
    /// a keyframe's worth. Updates the estimate either way.
    pub fn on_scan(&mut self, scan: &LaserScan2d, odom: Pose2d) {
        let due = self.matched_odom.is_none_or(|last| {
            let d = last.inverse().compose(odom);
            d.x_m.hypot(d.y_m) >= KEYFRAME_M
                || d.yaw_rad.abs() >= KEYFRAME_RAD
                || scan.time_s - self.keyframe_s >= KEYFRAME_S
        });
        if due && self.localize(scan, odom) {
            self.matched_odom = Some(odom);
            self.keyframe_s = scan.time_s;
        } else if due
            && self
                .slam
                .process(&self.standing(scan, odom), odom, lidar_from_base())
                .is_ok()
        {
            self.keyframe_odom = Some(odom);
            self.matched_odom = Some(odom);
            self.keyframe_s = scan.time_s;
            self.keyframes += 1;
            self.costmap_dirty = true;
            self.map_version += 1;
        }
        self.on_odometry(odom);
        self.scan = Some(scan.clone());
        self.clear_gone();
        self.find_moved();
    }

    /// The scan without what moves, which does not belong on the map.
    fn standing(&self, scan: &LaserScan2d, odom: Pose2d) -> LaserScan2d {
        let mut standing = scan.clone();
        if let Some(last) = self.keyframe_odom {
            let at = self.slam.pose().compose(last.inverse().compose(odom));
            for (i, cell) in legs_of(scan, &self.moved_in(scan, at)) {
                if self.walked >= WALKED_CELLS && !self.has_stood(cell) {
                    standing.ranges_m[i] = f64::INFINITY;
                }
            }
        }
        standing
    }

    /// Finds the pose in the map as it is, and says whether the scan shows nothing new there. Then
    /// it does not go onto the map: each one is matched a few millimetres off, and drawn over the
    /// walls again and again the map would wander off with them.
    fn localize(&mut self, scan: &LaserScan2d, odom: Pose2d) -> bool {
        let Some(last) = self.keyframe_odom else {
            return false;
        };
        let since = last.inverse().compose(odom);
        let points = scan_points_2d(scan, self.slam_config.max_beams);
        let grid = self.slam.grid();
        let Ok(field) = LikelihoodField::from_occupancy(grid, &self.slam_config.likelihood) else {
            return false;
        };
        let matcher = ScanMatcher::new(self.slam_config.matcher);
        let predicted = self.slam.pose().compose(since);
        let Some(found) = matcher.match_scan(&field, &points, lidar_from_base(), predicted) else {
            return false;
        };
        let sensor = found.pose.compose(lidar_from_base());
        let (mut hits, mut new, mut through) = (0, 0, 0);
        let mut unknown = HashSet::new();
        for (i, &r) in scan.ranges_m.iter().enumerate() {
            if r > scan.range_max_m {
                continue;
            }
            hits += 1;
            let (s, c) = (scan.angle_min_rad + i as f64 * scan.angle_increment_rad).sin_cos();
            let at =
                |r: f64| grid.world_to_grid(sensor.transform_point(Vec3::new(r * c, r * s, 0.0)));
            let wall = at(r).is_some_and(|cell| {
                (-1..=1).any(|dy| {
                    (-1..=1).any(|dx| {
                        grid.is_occupied(GridCoord {
                            x: cell.x + dx,
                            y: cell.y + dy,
                        })
                    })
                })
            });
            new += usize::from(!wall);
            let mut passes = false;
            for cell in (0..((r - 0.2) / RESOLUTION_M).max(0.0) as usize)
                .filter_map(|k| at(k as f64 * RESOLUTION_M))
            {
                passes |= grid.is_occupied(cell);
                if !grid.is_occupied(cell) && !grid.is_free(cell) {
                    unknown.insert((cell.x, cell.y));
                }
            }
            through += usize::from(passes);
        }
        let most = NEWS * hits as f64;
        if new as f64 > most || through as f64 > most || unknown.len() > NEW_CELLS {
            return false;
        }
        // [`Slam2d`] goes on from its last scan with the odometry since.
        self.slam.set_pose(found.pose.compose(since.inverse()));
        self.keyframes += 1;
        true
    }

    /// Moves the estimate with odometry since the last keyframe.
    pub fn on_odometry(&mut self, odom: Pose2d) {
        if let Some(last) = self.keyframe_odom {
            self.estimate = self.slam.pose().compose(last.inverse().compose(odom));
        }
    }

    /// Takes a depth image: obstacles between the floor and the robot's height mark the layer,
    /// the floor clears it where it is seen. What is labelled as a thing is not mapped: things
    /// get picked up, carried past the camera and dropped, and are lower than an obstacle.
    pub fn on_depth(&mut self, depth: &Depth) {
        let mut changed = self.clear_seen_past(depth);
        self.see_through_tables(depth);
        for ((p, hit), label) in depth.base_points.iter().zip(&depth.hit).zip(&depth.labels) {
            if *hit && *label != 0 {
                continue;
            }
            let height = p[2] + BASE_Z;
            let at = self
                .estimate
                .transform_point(Vec3::new(p[0] as f64, p[1] as f64, 0.0));
            let Some(cell) = self.obstacles.world_to_grid(at) else {
                continue;
            };
            let range = (p[0] * p[0] + p[1] * p[1]).sqrt();
            if *hit && range < self.view_m {
                let i = cell.y as usize * self.obstacles.width() + cell.x as usize;
                self.viewed[i] = true;
                self.topped[i] |=
                    range < TOP_VIEW_M && height > TOP_LOW_M && depth.origin[2] > p[2] + TOP_FROM_M;
            }
            if *hit && height > OBSTACLE_MIN_Z && height < OBSTACLE_MAX_Z {
                if self.is_someones(cell) {
                    continue;
                }
                changed |= self.obstacles.apply_occupied(cell, DEPTH_HIT);
                let i = cell.y as usize * self.obstacles.width() + cell.x as usize;
                self.heights[i] = self.heights[i].max(height);
                self.in_plane[i] = self.in_plane[i] || self.beside(at, GONE_RANGE_M).0;
            } else if *hit && height <= OBSTACLE_MIN_Z && range < DEPTH_MAX_M {
                // Floor seen under a table top does not clear the top.
                let i = cell.y as usize * self.obstacles.width() + cell.x as usize;
                if self.heights[i] > SPECK_M {
                    continue;
                }
                changed |= self.obstacles.apply_free(cell, DEPTH_FLOOR);
                if self.obstacles.probability(cell).unwrap_or(0.0) < 0.5 {
                    self.heights[i] = 0.0;
                    self.in_plane[i] = false;
                }
            }
        }
        if changed {
            self.costmap_dirty = true;
        }
    }

    /// Takes a thing at map point `at`, with its top at `top_m`, off the map again: seen from too
    /// far to be told from furniture, it is a bump on what it stands on.
    pub fn take_off(&mut self, at: [f64; 2], top_m: f64) {
        let map = self.height_map();
        let on = |z: f32| z > OBSTACLE_MIN_Z && f64::from(z) < top_m - BUMP_M;
        let mut around: Vec<f32> = (map.seen_near(at[0], at[1], THING_RIM_M).into_iter())
            .filter(|&z| on(z))
            .collect();
        around.sort_by(f32::total_cmp);
        let support = if around.len() < RIM_CELLS {
            0.0
        } else {
            around[around.len() / 4]
        };
        let (w, h) = (self.obstacles.width(), self.obstacles.height());
        let Some(middle) = (self.obstacles).world_to_grid(Vec3::new(at[0], at[1], 0.0)) else {
            return;
        };
        let r = (THING_M / RESOLUTION_M).ceil() as isize;
        for y in (middle.y - r).max(0)..=(middle.y + r).min(h as isize - 1) {
            for x in (middle.x - r).max(0)..=(middle.x + r).min(w as isize - 1) {
                let cell = GridCoord { x, y };
                let p = self.obstacles.grid_to_world(cell);
                let i = y as usize * w + x as usize;
                let z = f64::from(self.heights[i]);
                let bump = z > f64::from(support) + BUMP_M && z < top_m + BUMP_M;
                if !bump || (p.x - at[0]).hypot(p.y - at[1]) > THING_M {
                    continue;
                }
                self.heights[i] = support;
                self.in_plane[i] = false;
                if support == 0.0 {
                    while self.obstacles.probability(cell).unwrap_or(0.0) >= 0.5 {
                        if !self.obstacles.apply_free(cell, DEPTH_THROUGH) {
                            break;
                        }
                    }
                }
                self.costmap_dirty = true;
            }
        }
    }

    /// Takes back obstacles the camera now sees right through. They were marked from an estimate
    /// that was a little off: without this every edge of a table is left on the map as often as
    /// it was seen, and in the end the base fits nowhere next to it.
    fn clear_seen_past(&mut self, depth: &Depth) -> bool {
        let (w, h) = (
            self.obstacles.width() as isize,
            self.obstacles.height() as isize,
        );
        let Some(here) =
            self.obstacles
                .world_to_grid(Vec3::new(self.estimate.x_m, self.estimate.y_m, 0.0))
        else {
            return false;
        };
        let inverse = self.estimate.inverse();
        let r = (VIEW_RANGE_M as f64 / RESOLUTION_M) as isize;
        let mut changed = false;
        for y in (here.y - r).max(0)..=(here.y + r).min(h - 1) {
            for x in (here.x - r).max(0)..=(here.x + r).min(w - 1) {
                let i = (y * w + x) as usize;
                if self.heights[i] <= 0.0 {
                    continue;
                }
                let cell = GridCoord { x, y };
                let p = inverse.transform_point(self.obstacles.grid_to_world(cell));
                // A look that grazes a table passes just over its top or just under it: both
                // depths below the highest point seen have to be clear.
                let through = BELOW_TOP_M.iter().all(|below| {
                    let z = self.heights[i] - below - BASE_Z;
                    depth.sees_past([p.x as f32, p.y as f32, z], SEEN_PAST_M)
                });
                if !through {
                    continue;
                }
                changed |= self.obstacles.apply_free(cell, DEPTH_THROUGH);
                if self.obstacles.probability(cell).unwrap_or(0.0) < 0.5 {
                    self.heights[i] = 0.0;
                    self.in_plane[i] = false;
                }
            }
        }
        changed
    }

    /// How the last scan passes map point `at`, up to `range_m` away: whether it has a return within
    /// [`BESIDE_M`] of it, and whether all beams that close to it go on beyond.
    fn beside(&self, at: Vec3, range_m: f64) -> (bool, bool) {
        let Some(scan) = &self.scan else {
            return (false, false);
        };
        let p = (self.estimate.compose(lidar_from_base()).inverse()).transform_point(at);
        let d = p.x.hypot(p.y);
        if d <= BESIDE_M || d > range_m {
            return (false, false);
        }
        let n = scan.ranges_m.len() as isize;
        let middle = (p.y.atan2(p.x) - scan.angle_min_rad) / scan.angle_increment_rad;
        let half = ((BESIDE_M / d).asin() / scan.angle_increment_rad) as isize;
        let (mut near, mut past) = (false, true);
        for k in -half..=half {
            let r = scan.ranges_m[(middle.round() as isize + k).rem_euclid(n) as usize];
            near |= (r - d).abs() < BESIDE_M;
            past &= r > d + BESIDE_M;
        }
        (near, past)
    }

    /// Takes people who have walked on off the depth camera's layer. The camera itself clears only
    /// what it sees past at the full height it was seen at, which it cannot for someone tall.
    fn clear_gone(&mut self) {
        let e = self.estimate;
        let Some(here) = (self.obstacles).world_to_grid(Vec3::new(e.x_m, e.y_m, 0.0)) else {
            return;
        };
        let (w, h) = (
            self.obstacles.width() as isize,
            self.obstacles.height() as isize,
        );
        let r = (GONE_RANGE_M / RESOLUTION_M) as isize;
        for y in (here.y - r).max(0)..=(here.y + r).min(h - 1) {
            for x in (here.x - r).max(0)..=(here.x + r).min(w - 1) {
                let i = (y * w + x) as usize;
                let cell = GridCoord { x, y };
                if (1..STOOD_SCANS).contains(&self.stood[i])
                    && self
                        .beside(self.obstacles.grid_to_world(cell), GONE_RANGE_M)
                        .1
                {
                    self.stood[i] -= 1;
                    self.walked += usize::from(self.stood[i] == 0);
                }
                if self.slam.grid().is_occupied(cell) {
                    let at = self.slam.grid().grid_to_world(cell);
                    let (near, past) = self.beside(at, GONE_MAP_M);
                    let before = self.is_gone(cell);
                    self.passed[i] = match (near, past) {
                        (true, _) => 0,
                        (_, true) => self.passed[i].saturating_add(1),
                        _ => self.passed[i],
                    };
                    self.costmap_dirty |= self.is_gone(cell) != before;
                }
                if !self.in_plane[i]
                    || !self
                        .beside(self.obstacles.grid_to_world(cell), GONE_RANGE_M)
                        .1
                {
                    continue;
                }
                self.costmap_dirty |= self.obstacles.apply_free(cell, DEPTH_THROUGH);
                if self.obstacles.probability(cell).unwrap_or(0.0) < 0.5 {
                    self.heights[i] = 0.0;
                    self.in_plane[i] = false;
                }
            }
        }
    }

    /// Forgets the depth camera's layer further than [`FORGET_BEYOND_M`] from the robot, and takes
    /// what stands by itself on the map there for someone who has walked on, until it is seen again.
    pub fn forget_far(&mut self) {
        let here = self.estimate;
        for i in 0..self.heights.len() {
            let cell = coord(i, self.obstacles.width());
            let at = self.obstacles.grid_to_world(cell);
            if (at.x - here.x_m).hypot(at.y - here.y_m) > FORGET_BEYOND_M {
                self.obstacles.reset(cell);
                self.heights[i] = 0.0;
                self.in_plane[i] = false;
            }
        }
        let grid = self.slam.grid();
        let mut done = vec![false; self.passed.len()];
        for first in 0..done.len() {
            if done[first] || !grid.is_occupied(coord(first, grid.width())) {
                continue;
            }
            done[first] = true;
            let mut blob = vec![first];
            let mut k = 0;
            while let Some(&i) = blob.get(k) {
                k += 1;
                let c = coord(i, grid.width());
                for (dx, dy) in (-1..=1).flat_map(|dy| (-1..=1).map(move |dx| (dx, dy))) {
                    let (x, y) = (c.x + dx, c.y + dy);
                    if grid.is_occupied(GridCoord { x, y }) {
                        let j = y as usize * grid.width() + x as usize;
                        if !std::mem::replace(&mut done[j], true) {
                            blob.push(j);
                        }
                    }
                }
            }
            if blob.len() > SMALL_CELLS {
                continue;
            }
            for i in blob {
                let at = grid.grid_to_world(coord(i, grid.width()));
                if (at.x - here.x_m).hypot(at.y - here.y_m) > FORGET_BEYOND_M {
                    self.passed[i] = GONE_SCANS;
                }
            }
        }
        self.costmap_dirty = true;
    }

    /// Finds where the last scan sees something on floor the map has as free.
    fn find_moved(&mut self) {
        let Some(scan) = self.scan.take() else {
            return;
        };
        let moved = self.moved_in(&scan, self.estimate);
        let mut legs: Vec<GridCoord> = (legs_of(&scan, &moved).iter()).map(|&(_, c)| c).collect();
        legs.dedup();
        let width = self.slam.grid().width();
        let here = self.estimate;
        let mut around: Vec<usize> = (legs.iter())
            .filter(|&&c| {
                let at = self.slam.grid().grid_to_world(c);
                (at.x - here.x_m).hypot(at.y - here.y_m) > ARM_M
            })
            .flat_map(|c| (-1..=1).flat_map(move |dy| (-1..=1).map(move |dx| (c.x + dx, c.y + dy))))
            .filter(|&(x, y)| self.slam.grid().contains(GridCoord { x, y }))
            .map(|(x, y)| y as usize * width + x as usize)
            .collect();
        around.sort_unstable();
        around.dedup();
        for i in around {
            self.stood[i] = self.stood[i].saturating_add(1);
        }
        legs.retain(|&cell| self.walked >= WALKED_CELLS && !self.has_stood(cell));
        self.legs = legs;
        // On floor not seen before it may as well be a wall, unless it looks like someone's legs.
        let grid = self.slam.grid();
        let mut moved: Vec<GridCoord> = (moved.into_iter().map(|(_, cell)| cell))
            .filter(|&cell| grid.is_free(cell) || self.legs.contains(&cell))
            .collect();
        moved.dedup();
        self.costmap_dirty |= moved != self.moved;
        self.moved = moved;
        self.scan = Some(scan);
    }

    /// The beams of a scan from `at` that see something the map does not have there, and where.
    fn moved_in(&self, scan: &LaserScan2d, at: Pose2d) -> Vec<(usize, GridCoord)> {
        let sensor = at.compose(lidar_from_base());
        let grid = self.slam.grid();
        let beams = scan.ranges_m.iter().enumerate();
        (beams.filter(|(_, &r)| r <= scan.range_max_m))
            .filter_map(|(i, &r)| {
                let a = scan.angle_min_rad + i as f64 * scan.angle_increment_rad;
                let at = sensor.transform_point(Vec3::new(r * a.cos(), r * a.sin(), 0.0));
                Some((i, grid.world_to_grid(at)?))
            })
            .filter(|&(_, cell)| {
                let n = MOVED_CELLS;
                !grid.is_occupied(cell)
                    && !(-n..=n)
                        .flat_map(|dy| (-n..=n).map(move |dx| (dx, dy)))
                        .any(|(dx, dy)| {
                            let cell = GridCoord {
                                x: cell.x + dx,
                                y: cell.y + dy,
                            };
                            grid.is_occupied(cell) && !self.is_gone(cell)
                        })
            })
            .collect()
    }

    /// Whether `cell` is so near to someone's legs that what the camera sees there is them.
    fn is_someones(&self, cell: GridCoord) -> bool {
        (self.legs.iter()).any(|leg| {
            let (dx, dy) = ((leg.x - cell.x) as f64, (leg.y - cell.y) as f64);
            dx.hypot(dy) * RESOLUTION_M < MOVER_M
        })
    }

    /// Whether what looks like legs at `cell` has been there for too long to be someone's.
    fn has_stood(&self, cell: GridCoord) -> bool {
        self.stood[cell.y as usize * self.slam.grid().width() + cell.x as usize] >= STOOD_SCANS
    }

    /// Whether what the SLAM map has at `cell` has walked on since.
    fn is_gone(&self, cell: GridCoord) -> bool {
        self.passed[cell.y as usize * self.slam.grid().width() + cell.x as usize] >= GONE_SCANS
            && self.walked >= WALKED_CELLS
    }

    /// The SLAM grid with depth obstacles, and what has just moved, on top: what the robot plans on.
    pub fn merged_grid(&mut self) -> &OccupancyGrid {
        self.refresh();
        &self.merged
    }

    /// The height of the furniture at map point `at` as the cameras have seen it: there, or
    /// else, as they often see no more than the rim of a table, around it. `None` when nothing
    /// within [`RIM_M`] has been seen.
    pub fn surface_height(&self, at: Vec3) -> Option<f32> {
        let map = self.height_map();
        let there = map.max_near(at.x, at.y, 0.08);
        if there > 0.0 {
            return Some(there);
        }
        (3..=(RIM_M / RESOLUTION_M) as usize)
            .map(|n| map.seen_near(at.x, at.y, n as f64 * RESOLUTION_M))
            .find(|seen| seen.len() >= RIM_CELLS)
            .map(|mut seen| {
                seen.sort_by(f32::total_cmp);
                // The low side: a wall beside a table stands higher than it.
                seen[seen.len() / 4]
            })
    }

    /// A copy of the heights the depth camera has seen, for checking the arm against.
    pub fn height_map(&self) -> HeightMap {
        HeightMap {
            heights: self.heights.clone(),
            width: self.obstacles.width(),
            height: self.obstacles.height(),
            origin: [self.obstacles.origin().x_m, self.obstacles.origin().y_m],
        }
    }

    /// A pose from which the base can work on map point `target`: facing it, at one of `radii`
    /// from it, on a cell the base fits on, that it can drive to from where it is, and for which
    /// `fits` gives a penalty (metres of driving it is worth; `None` when the arm cannot reach).
    /// The cheapest by driving distance, preferring open space.
    pub fn approach(
        &mut self,
        target: Vec3,
        radii: &[f64],
        fits: impl Fn(Pose2d) -> Option<f64>,
    ) -> Option<Pose2d> {
        self.narrow_way = false;
        let pose = self.approach_as_it_is(target, radii, &fits)?;
        if pose.is_some() || self.tight {
            return pose;
        }
        // Maybe only a narrow way leads there.
        self.set_tight(true);
        let found = self.approach_as_it_is(target, radii, &fits);
        self.set_tight(false);
        let pose = found?;
        self.narrow_way = pose.is_some();
        pose
    }

    /// [`Autonomy::approach`] at the margin in use.
    fn approach_as_it_is(
        &mut self,
        target: Vec3,
        radii: &[f64],
        fits: &impl Fn(Pose2d) -> Option<f64>,
    ) -> Option<Option<Pose2d>> {
        let estimate = self.estimate;
        let costmap = self.costmap()?.clone();
        let (w, h) = (costmap.width(), costmap.height());
        let start = free_near(&costmap, Vec3::new(estimate.x_m, estimate.y_m, 0.0), 0.6)?;
        let start = costmap.world_to_grid(start)?;
        let dist = driving_cells(&costmap, start);
        let mut best: Option<(f64, Pose2d)> = None;
        for &r in radii {
            for k in 0..48 {
                let a = k as f64 * std::f64::consts::TAU / 48.0;
                let at = Vec3::new(target.x + r * a.cos(), target.y + r * a.sin(), 0.0);
                let Some(cell) = costmap.world_to_grid(at) else {
                    continue;
                };
                let pose = Pose2d::new(at.x, at.y, wrap(a + std::f64::consts::PI));
                let mut d = dist[cell.y as usize * w + cell.x as usize];
                let cost = costmap
                    .cost_at(cell)
                    .unwrap_or(rne_nav::COST_NO_INFORMATION);
                if cost >= rne_nav::COST_INSCRIBED {
                    // Closer than the planner keeps, but the base still fits: driven into
                    // straight from the nearest cell the planner reaches.
                    if cost == rne_nav::COST_NO_INFORMATION || !self.stands_at(pose) {
                        continue;
                    }
                    let Some(from) = costmap.world_to_grid(self.lined_up(pose)) else {
                        continue;
                    };
                    let n = 2isize;
                    for dy in -n..=n {
                        for dx in -n..=n {
                            let (x, y) = (from.x + dx, from.y + dy);
                            if x >= 0 && y >= 0 && x < w as isize && y < h as isize {
                                d = d.min(dist[y as usize * w + x as usize].saturating_add(2));
                            }
                        }
                    }
                }
                // At the narrow margin the planner gets to where the base then stops short of the
                // place, having no room to pull in.
                let short = self.tight && cost < rne_nav::COST_INSCRIBED && !self.stands_at(pose);
                if d == u32::MAX || short {
                    continue;
                }
                if !self.within_reach(at, target) {
                    continue;
                }
                let Some(penalty) = fits(pose) else {
                    continue;
                };
                let score = d as f64 * RESOLUTION_M + 3.0 * cost as f64 / 252.0 + penalty;
                if best.is_none_or(|(b, _)| score < b) {
                    best = Some((score, pose));
                }
            }
        }
        Some(best.map(|(_, p)| p))
    }

    /// Where to look next, and what at: the pose from which it sees the most, for the way there, of the
    /// known floor the depth camera has not looked at yet and of the tops of tables that it has only
    /// seen the edge of. Without `floor` only the tops, and from no further away than `most_m`. At
    /// `hints` may be what it searches for, that likely. None if it would see less than `least`.
    pub fn next_view(
        &mut self,
        floor: bool,
        most_m: f64,
        hints: &[([f64; 2], f64)],
        least: f64,
    ) -> Option<(Pose2d, Vec<GridCoord>, Vec<[f64; 2]>)> {
        self.refresh();
        let mut left = self.unviewed(floor);
        for (h, chance) in hints {
            let at = Vec3::new(h[0], h[1], 0.0);
            left.extend(self.merged.world_to_grid(at).map(|cell| Unviewed {
                cell,
                at,
                far_m: VIEW_HINT_M,
                worth: HINT_WORTH * chance,
            }));
        }
        let estimate = self.estimate;
        let costmap = self.costmap()?.clone();
        let start = free_near(&costmap, Vec3::new(estimate.x_m, estimate.y_m, 0.0), 0.6)?;
        let dist = driving_cells(&costmap, costmap.world_to_grid(start)?);
        let w = costmap.width();
        let mut best: Option<(f64, Pose2d, Vec<GridCoord>)> = None;
        for (i, &d) in dist.iter().enumerate() {
            let c = coord(i, w);
            if d == u32::MAX || c.x % VIEW_FROM_CELLS != 0 || c.y % VIEW_FROM_CELLS != 0 {
                continue;
            }
            let away = d as f64 * RESOLUTION_M;
            if away > most_m {
                continue;
            }
            let from = costmap.grid_to_world(c);
            let near: Vec<&Unviewed> = (left.iter())
                .filter(|u| {
                    let r = (u.at.x - from.x).hypot(u.at.y - from.y);
                    r > VIEW_NEAR_M && r < u.far_m
                })
                .collect();
            let over = away + VIEW_COST_M;
            let worth = |all: f64| best.as_ref().is_none_or(|(b, ..)| all / over > *b);
            if near.is_empty() || !worth(near.iter().map(|u| u.worth).sum()) {
                continue;
            }
            let seen: Vec<(f64, &Unviewed)> = (near.into_iter())
                .filter(|u| self.within_reach(from, u.at))
                .map(|u| ((u.at.y - from.y).atan2(u.at.x - from.x), u))
                .collect();
            for k in 0..VIEW_TURNS {
                let yaw = wrap(k as f64 * std::f64::consts::TAU / VIEW_TURNS as f64);
                let there = || (seen.iter()).filter(|(a, _)| wrap(a - yaw).abs() < VIEW_HALF_RAD);
                let score = there().map(|(_, u)| u.worth).sum::<f64>() / over;
                if score > 0.0
                    && score * over >= least
                    && best.as_ref().is_none_or(|(b, ..)| score > *b)
                {
                    let pose = Pose2d::new(from.x, from.y, yaw);
                    best = Some((score, pose, there().map(|(_, u)| u.cell).collect()));
                }
            }
        }
        let (_, pose, cells) = best?;
        let hinted = (hints.iter().map(|(at, _)| *at))
            .filter(|h| {
                let cell = self.merged.world_to_grid(Vec3::new(h[0], h[1], 0.0));
                cell.is_some_and(|c| cells.contains(&c))
            })
            .collect();
        Some((pose, cells, hinted))
    }

    /// The share of `cells` it has still not looked at.
    pub fn still_unviewed(&self, cells: &[GridCoord]) -> f64 {
        let w = self.obstacles.width();
        let left = (cells.iter())
            .filter(|c| {
                let i = c.y as usize * w + c.x as usize;
                let top = (TOP_LOW_M..TOP_HIGH_M).contains(&self.heights[i]);
                !if top {
                    self.topped[i]
                } else {
                    self.viewed[i] && !self.may_be_top(**c)
                }
            })
            .count();
        left as f64 / cells.len().max(1) as f64
    }

    /// Where the camera looks through the height of a table's top from above, there is none. (What it
    /// sees of the floor may be under one.)
    fn see_through_tables(&mut self, depth: &Depth) {
        let from = depth.origin;
        let top = TABLE_M - BASE_Z;
        if from[2] < top + TOP_FROM_M / 2.0 {
            return;
        }
        for (p, hit) in depth.base_points.iter().zip(&depth.hit) {
            if !hit || p[2] > top - UNDER_TOP_M {
                continue;
            }
            let part = (from[2] - top) / (from[2] - p[2]);
            let (x, y) = (
                from[0] + part * (p[0] - from[0]),
                from[1] + part * (p[1] - from[1]),
            );
            let at = (self.estimate).transform_point(Vec3::new(x as f64, y as f64, 0.0));
            if let Some(c) = self.obstacles.world_to_grid(at) {
                self.bare[c.y as usize * self.obstacles.width() + c.x as usize] = true;
            }
        }
    }

    /// Whether a table it has seen may go on over `cell`: the floor seen there from low down can be
    /// what is under it.
    fn may_be_top(&self, cell: GridCoord) -> bool {
        let (w, h) = (
            self.obstacles.width() as isize,
            self.obstacles.height() as isize,
        );
        let i = (cell.y * w + cell.x) as usize;
        if self.heights[i] >= TOP_LOW_M || self.bare[i] || self.topped[i] {
            return false;
        }
        let walls = self.slam.grid();
        let near = |c: isize, n: isize| (c - OVER_CELLS).max(0)..=(c + OVER_CELLS).min(n - 1);
        walls.is_free(cell)
            && near(cell.y, h).any(|y| {
                near(cell.x, w).any(|x| {
                    (TOP_LOW_M..TOP_HIGH_M).contains(&self.heights[(y * w + x) as usize])
                        && walls.is_free(GridCoord { x, y })
                })
            })
    }

    /// Stops searching at `cells`, which it cannot get to see.
    pub fn give_up_on(&mut self, cells: &[GridCoord]) {
        let (w, h) = (
            self.obstacles.width() as isize,
            self.obstacles.height() as isize,
        );
        for c in cells {
            for y in (c.y - 2).max(0)..=(c.y + 2).min(h - 1) {
                for x in (c.x - 2).max(0)..=(c.x + 2).min(w - 1) {
                    self.viewed[(y * w + x) as usize] = true;
                    self.topped[(y * w + x) as usize] = true;
                }
            }
        }
    }

    /// What it has not looked at yet and is worth a look, one cell in some.
    fn unviewed(&self, floor: bool) -> Vec<Unviewed> {
        let grid = &self.merged;
        let (w, h) = (grid.width(), grid.height());
        let open: Vec<bool> = (0..w * h)
            .map(|i| floor && !self.viewed[i] && grid.is_free(coord(i, w)))
            .collect();
        // Walls and the fronts of cupboards, of which it may have seen the lower part only.
        let walls = self.slam.grid();
        let wall = |i: usize| {
            let c = coord(i, w);
            (-1..=1).any(|dy| {
                (-1..=1).any(|dx| {
                    walls.is_occupied(GridCoord {
                        x: c.x + dx,
                        y: c.y + dy,
                    })
                })
            })
        };
        let tops: Vec<bool> = (0..w * h)
            .map(|i| {
                let top = (TOP_LOW_M..TOP_HIGH_M).contains(&self.heights[i]);
                top && !self.topped[i] && !wall(i)
            })
            .collect();
        let over: Vec<bool> = (0..w * h)
            .map(|i| floor && self.may_be_top(coord(i, w)))
            .collect();
        let mut left = Vec::new();
        for y in (3..h.saturating_sub(3)).step_by(2) {
            for x in (3..w.saturating_sub(3)).step_by(2) {
                let top = tops[y * w + x];
                let more = !top && over[y * w + x];
                if !top && !more && (!open[y * w + x] || x % 4 != 3 || y % 4 != 3) {
                    continue;
                }
                let (mut n, mut high, mut seen, mut under) = (0, false, 0, 0);
                for dy in -3..=3isize {
                    for dx in -3..=3isize {
                        let j = (y as isize + dy) as usize * w + (x as isize + dx) as usize;
                        n += if top {
                            tops[j]
                        } else if more {
                            over[j]
                        } else {
                            open[j]
                        } as usize;
                        high |= self.heights[j] >= TOP_HIGH_M;
                        seen += self.topped[j] as usize;
                        under += usize::from(tops[j] && walls.is_free(coord(j, w)));
                    }
                }
                // A wall, or a cupboard, has no top to look at; and beside what it has seen from
                // above it is only the front.
                let worth = if more {
                    f64::from(u8::from(n >= UNVIEWED_OVER)) * OVER_WORTH
                } else if !top {
                    f64::from(u8::from(n >= UNVIEWED_FLOOR)) * FLOOR_WORTH
                } else if n < UNVIEWED_TOP || high || seen >= UNVIEWED_TOP {
                    0.0
                } else if 2 * under >= n {
                    // The LiDAR sees beneath a table, but not beneath a bed or a sofa.
                    1.0
                } else {
                    OTHER_TOP_WORTH
                };
                if worth > 0.0 {
                    let cell = coord(y * w + x, w);
                    left.push(Unviewed {
                        cell,
                        at: grid.grid_to_world(cell),
                        far_m: if top || more {
                            VIEW_TOP_M
                        } else {
                            VIEW_FLOOR_M
                        },
                        worth,
                    });
                }
            }
        }
        left
    }

    /// Forgets what the depth camera has looked at, to search everywhere again.
    pub fn forget_views(&mut self) {
        self.viewed.fill(false);
        self.topped.fill(false);
        self.bare.fill(false);
        self.view_m = LOOK_AGAIN_M;
    }

    /// Whether nothing stands between a base at map point `from` and `to` that the arm would have
    /// to reach over, by the LiDAR's map: going from `from` to `to`, once the line has met an
    /// obstacle it must not come out onto open floor again. Reaching onto a table or desk
    /// passes its edge and ends on it; reaching across a wall comes out on the far side.
    pub fn within_reach(&self, from: Vec3, to: Vec3) -> bool {
        let grid = self.slam.grid();
        let d = (to.x - from.x).hypot(to.y - from.y);
        let steps = (d / (RESOLUTION_M / 2.0)).ceil().max(1.0) as usize;
        let mut met = false;
        let mut free_run = 0;
        let mut last = None;
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let Some(c) = grid.world_to_grid(Vec3::new(
                from.x + t * (to.x - from.x),
                from.y + t * (to.y - from.y),
                0.0,
            )) else {
                continue;
            };
            if last == Some(c) {
                continue;
            }
            last = Some(c);
            if grid.is_occupied(c) {
                met = true;
                free_run = 0;
            } else if met && grid.is_free(c) {
                free_run += 1;
                if free_run >= 2 {
                    return false;
                }
            }
        }
        true
    }

    /// Whether the base, centred at map point `at`, is at least `margin_m` beyond its footprint
    /// from everything on the map (the merged grid; call after a refresh).
    fn base_fits(&self, at: Vec3, margin_m: f64) -> bool {
        let grid = &self.merged;
        let Some(centre) = grid.world_to_grid(at) else {
            return false;
        };
        let r = FOOTPRINT_R as f64 + margin_m;
        let n = (r / RESOLUTION_M).ceil() as isize;
        for dy in -n..=n {
            for dx in -n..=n {
                let c = GridCoord {
                    x: centre.x + dx,
                    y: centre.y + dy,
                };
                if ((dx * dx + dy * dy) as f64).sqrt() * RESOLUTION_M <= r && grid.is_occupied(c) {
                    return false;
                }
            }
        }
        true
    }

    /// Whether the base fits at map point `at` with the clearance the planner keeps.
    pub fn fits_at(&mut self, at: Vec3) -> bool {
        self.costmap()
            .is_some_and(|c| c.world_to_grid(at).is_some_and(|cell| fits(c, cell)))
    }

    /// Whether the base can work from `pose` on the current map.
    pub fn docks_at(&mut self, pose: Pose2d) -> bool {
        self.refresh();
        self.stands_at(pose)
    }

    /// Whether the base can stand at `pose`: with room to turn there, or else pulled in to it.
    fn stands_at(&self, pose: Pose2d) -> bool {
        if self.base_fits(Vec3::new(pose.x_m, pose.y_m, 0.0), DOCK_CLEARANCE_M) {
            return true;
        }
        self.base_fits(pulled_back(pose), DOCK_CLEARANCE_M) && self.base_fits_facing(pose)
    }

    /// Where the base turns to line up with `pose`: there if there is room, else further back.
    fn lined_up(&self, pose: Pose2d) -> Vec3 {
        let at = Vec3::new(pose.x_m, pose.y_m, 0.0);
        if self.base_fits(at, DOCK_CLEARANCE_M) {
            at
        } else {
            pulled_back(pose)
        }
    }

    /// Whether the base's outline at `pose`, which is shorter ahead than its corners reach when
    /// it turns, is clear of everything on the map.
    fn base_fits_facing(&self, pose: Pose2d) -> bool {
        let grid = &self.merged;
        let Some(centre) = grid.world_to_grid(Vec3::new(pose.x_m, pose.y_m, 0.0)) else {
            return false;
        };
        let half = HALF_SIZE.map(|h| h as f64 + DOCK_CLEARANCE_M);
        let n = (half[0].hypot(half[1]) / RESOLUTION_M).ceil() as isize;
        let inverse = pose.inverse();
        (-n..=n).all(|dy| {
            (-n..=n).all(|dx| {
                let c = GridCoord {
                    x: centre.x + dx,
                    y: centre.y + dy,
                };
                let p = inverse.transform_point(grid.grid_to_world(c));
                p.x.abs() > half[0] || p.y.abs() > half[1] || !grid.is_occupied(c)
            })
        })
    }

    pub fn slam(&self) -> &Slam2d {
        &self.slam
    }

    /// The planning costmap, rebuilt when the map has changed.
    pub fn costmap(&mut self) -> Option<&Costmap> {
        self.refresh();
        self.costmap.as_ref()
    }

    fn margin(&self) -> f64 {
        if self.tight {
            TIGHT_MARGIN_M
        } else {
            MARGIN_M
        }
    }

    /// Plans with the least margin from now on, or with the usual one.
    fn set_tight(&mut self, tight: bool) {
        self.costmap_dirty |= self.tight != tight;
        self.tight = tight;
    }

    /// Drives around these places from now on: where things lie on the floor.
    pub fn drive_around(&mut self, lying: Vec<[f64; 2]>) {
        let same = lying.len() == self.lying.len()
            && (lying.iter().zip(&self.lying))
                .all(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]) < RESOLUTION_M / 2.0);
        if !same {
            self.lying = lying;
            self.costmap_dirty = true;
        }
    }

    /// The SLAM grid with everything else on top, and what `moves` as well or not.
    fn plan_grid(&self, moves: bool) -> OccupancyGrid {
        let mut merged = self.slam.grid().clone();
        let width = merged.width();
        for (i, _) in (self.passed.iter().enumerate()).filter(|(_, &n)| n >= GONE_SCANS) {
            if merged.is_occupied(coord(i, width)) && self.is_gone(coord(i, width)) {
                merged.reset(coord(i, width));
                merged.apply_free(coord(i, width), -4.0);
            }
        }
        for (i, &l) in self.obstacles.log_odds().iter().enumerate() {
            if l > 0
                && self.obstacles.probability(coord(i, width)).unwrap_or(0.0) >= 0.7
                && (moves || !self.is_someones(coord(i, width)))
            {
                merged.apply_occupied(coord(i, width), 4.0);
            }
        }
        for &cell in self.moved.iter().filter(|_| moves) {
            merged.apply_occupied(cell, 6.0);
        }
        // People swing their legs and walk on: the least margin is for doorways only.
        for c in self.legs.iter().filter(|_| moves && self.tight) {
            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let (x, y) = (c.x + dx, c.y + dy);
                merged.apply_occupied(GridCoord { x, y }, 6.0);
            }
        }
        for at in &self.lying {
            let n = (LYING_R_M / RESOLUTION_M).ceil() as isize;
            let Some(c) = merged.world_to_grid(Vec3::new(at[0], at[1], 0.0)) else {
                continue;
            };
            for (dx, dy) in (-n..=n).flat_map(|dy| (-n..=n).map(move |dx| (dx, dy))) {
                if dx * dx + dy * dy <= n * n {
                    let cell = GridCoord {
                        x: c.x + dx,
                        y: c.y + dy,
                    };
                    merged.apply_occupied(cell, 6.0);
                }
            }
        }
        merged
    }

    fn refresh(&mut self) {
        if !self.costmap_dirty {
            return;
        }
        self.costmap_dirty = false;
        self.merged = self.plan_grid(true);
        self.costmap = plan_costmap(&self.merged, self.margin());
        self.map_version += 1;
    }

    /// Starts a task.
    pub fn set_task(&mut self, task: Task) {
        self.task = task;
        self.path = None;
        self.replan_in = 0.0;
        self.recovery_s = 0.0;
        self.blocked_s = 0.0;
        self.progress = Progress::default();
        self.shut.clear();
        self.shut_s = 0.0;
        self.hold = None;
        self.held_s = 0.0;
        self.short_s = 0.0;
        self.looking = false;
        self.set_tight(false);
        self.done_count = 0;
        self.arrived = false;
        self.creep_s = 0.0;
        self.still = None;
        self.clear_at = None;
        self.squeezed_at = None;
        self.through_narrow = false;
        self.stood_at = None;
        self.explorer = Explorer::new(explorer_config(MARGIN_M, LEAST_GAIN_M2));
        self.state = if self.task == Task::Idle {
            NavState::Idle
        } else {
            NavState::Driving
        };
    }

    /// With no way to the goal: stands still, or looks round where the corners have room.
    fn wait(&mut self) -> (f64, f64) {
        let corner = (HALF_SIZE[0] as f64).hypot(HALF_SIZE[1] as f64) + TIGHT_MARGIN_M;
        let room = self.scan.as_ref().is_some_and(|scan| {
            let lidar = lidar_from_base();
            scan.ranges_m.iter().enumerate().all(|(i, &r)| {
                let a = scan.angle_min_rad + i as f64 * scan.angle_increment_rad;
                let p = lidar.transform_point(Vec3::new(r * a.cos(), r * a.sin(), 0.0));
                p.x.hypot(p.y) > corner
            })
        });
        let w = if self.looking && room {
            LOOK_ROUND_RAD_S
        } else {
            0.0
        };
        self.command = VelocityCommand2d::new(0.0, w);
        (0.0, w)
    }

    /// The base command for this control step (m/s, rad/s).
    pub fn control(&mut self, dt: f64) -> (f64, f64) {
        let finished = matches!(
            self.state,
            NavState::Reached | NavState::Explored | NavState::Failed { .. }
        );
        if self.task == Task::Idle || finished || self.keyframes == 0 {
            self.command = VelocityCommand2d::ZERO;
            return (0.0, 0.0);
        }
        // Pulled in somewhere: straight back out before anything else.
        if let Some(at) = self.pulled_in {
            let here = matches!(self.task, Task::GoTo { goal, face: true } if goal == at);
            if !here {
                let ahead = at.inverse().compose(self.estimate);
                if ahead.x_m > -PULL_IN_M && self.pull_s < PULL_LIMIT_S {
                    self.pull_s += dt;
                    self.state = NavState::Driving;
                    return self.pull(-PULL_IN_M_S, at.yaw_rad);
                }
                self.pulled_in = None;
            }
        }
        if let Task::Turn { yaw } = self.task {
            let err = wrap(yaw - self.estimate.yaw_rad);
            if err.abs() <= YAW_TOLERANCE {
                self.state = NavState::Reached;
                return (0.0, 0.0);
            }
            self.state = NavState::Turning;
            let w = (1.5 * err).clamp(-0.8, 0.8);
            let w = if w.abs() < 0.15 { 0.15 * w.signum() } else { w };
            self.command = VelocityCommand2d::new(0.0, w);
            return (0.0, w);
        }
        if let (Some(at), true) = (self.pulled_in, self.arrived) {
            let ahead = at.inverse().compose(self.estimate).x_m;
            if ahead < -PULLED_IN_M && self.pull_s < PULL_LIMIT_S {
                self.pull_s += dt;
                self.state = NavState::Driving;
                return self.pull(PULL_IN_M_S.min(-ahead + 0.03), at.yaw_rad);
            }
            self.pull_s = 0.0;
            self.state = NavState::Reached;
            self.command = VelocityCommand2d::ZERO;
            return (0.0, 0.0);
        }
        if let Task::GoTo { .. } = self.task {
            let shut = !self.shut.is_empty();
            let before = self.progress.least_m;
            let beyond = self.hold.unwrap_or(0.0);
            let stalled =
                (self.progress).stalled(dt, shut, self.path.as_ref(), beyond, self.estimate);
            if self.progress.least_m < before {
                self.held_s = 0.0;
            }
            if !self.arrived && stalled {
                let reason = std::mem::take(&mut self.shut);
                return self.give_up(if reason.is_empty() {
                    "no progress towards the goal"
                } else {
                    &reason
                });
            }
        }
        if let Task::Explore = self.task {
            let at = self.estimate;
            let away = |from: &Pose2d| (from.x_m - at.x_m).hypot(from.y_m - at.y_m);
            if self
                .squeezed_at
                .as_ref()
                .is_some_and(|from| away(from) > THROUGH_M)
            {
                self.squeezed_at = None;
            }
            if self
                .stood_at
                .as_ref()
                .is_none_or(|from| away(from) > STUCK_M)
            {
                self.stood_at = Some(at);
                self.stood_s = 0.0;
            }
            self.stood_s += dt;
            if self.stood_s > STALL_S {
                self.stood_at = None;
                self.replan_in = 0.0;
                if self.squeezed_at.replace(at).is_some() {
                    // Not that way either: what it knows by now has to do.
                    self.squeezed_at = None;
                    self.path = None;
                    self.state = NavState::Explored;
                    return (0.0, 0.0);
                }
            }
        }
        if self.recovery_s > 0.0 {
            self.recovery_s -= dt;
            self.state = NavState::Recovering;
            if self.recovery_s <= 0.0 {
                self.replan_in = 0.0;
            }
            self.command = VelocityCommand2d::new(-0.12, 0.0);
            return (-0.12, 0.0);
        }
        self.replan_in -= dt;
        if self.replan_in <= 0.0 || (self.path.is_none() && self.shut.is_empty()) {
            self.replan_in = REPLAN_S;
            let exploring = self.task == Task::Explore && self.through_narrow;
            self.set_tight(exploring || self.squeezed_at.is_some());
            let mut planned = self.replan();
            let narrow = match self.task {
                Task::GoTo { face, .. } => !face || self.narrow_way,
                _ => false,
            };
            if planned.is_err() && narrow {
                self.set_tight(true);
                planned = self.replan();
            } else if narrow && self.path.as_ref().is_some_and(far_round) {
                // Maybe only because the map has a doorway a few centimetres too narrow.
                let round = self.path.take();
                self.set_tight(true);
                let through = self.replan().ok().and(self.path.as_ref());
                let length = |path: &Path2d| path.length_m();
                if through.map_or(f64::MAX, length) > SHORT_CUT * round.as_ref().map_or(0.0, length)
                {
                    self.set_tight(false);
                    self.path = round;
                }
            }
            self.shut.clear();
            if self.hold_back() {
                self.held_s += REPLAN_S;
                self.shut_s = 0.0;
                self.looking = false;
                planned = Ok(());
                if self.path.is_none() {
                    self.shut = "someone is in the way".into();
                    return self.wait();
                }
            }
            if planned.is_ok() {
                self.shut_s = 0.0;
                self.looking = false;
            }
            if let Err(reason) = planned {
                if let Task::GoTo { face: false, .. } = self.task {
                    // Someone may be standing in the way: wait, until it counts as no progress.
                    self.shut_s += REPLAN_S;
                    if self.shut_s >= FORGET_S {
                        self.shut_s = 0.0;
                        self.looking = true;
                        self.forget_far();
                    }
                    self.shut = reason;
                    self.path = None;
                    return self.wait();
                }
                if let Task::Explore = self.task {
                    if reason == "explored" {
                        // Done only when no frontier is left for a few replans in a row: a
                        // frontier can hide behind the robot until it turns.
                        self.done_count += 1;
                        self.path = None;
                        if self.done_count >= 3 && !self.through_narrow {
                            // Maybe the map has a doorway a few centimetres too narrow.
                            self.through_narrow = true;
                            self.done_count = 2;
                            self.explorer =
                                Explorer::new(explorer_config(TIGHT_MARGIN_M, ROOM_GAIN_M2));
                            self.replan_in = 0.0;
                            return (0.0, 0.0);
                        }
                        if self.done_count >= 3 {
                            self.state = NavState::Explored;
                            return (0.0, 0.0);
                        }
                        self.command = VelocityCommand2d::new(0.0, 0.6);
                        return (0.0, 0.6);
                    }
                }
                self.state = NavState::Failed { reason };
                self.path = None;
                return (0.0, 0.0);
            }
        }
        let Some(path) = self.path.clone() else {
            return self.wait();
        };
        // The pose asked for, which the planner may stop short of when it is closer to
        // something than it keeps (the last stretch is docked).
        let goal = match self.task {
            Task::GoTo { goal, face: true } => {
                let at = self.lined_up(goal);
                Pose2d::new(at.x, at.y, goal.yaw_rad)
            }
            Task::GoTo { goal, .. } => goal,
            _ => path.goal().expect("non-empty path"),
        };
        let to_goal = (goal.x_m - self.estimate.x_m).hypot(goal.y_m - self.estimate.y_m);
        // A pose to work from (with a heading) is driven to closely; the arm's reach depends on it.
        let tolerance = match self.task {
            Task::GoTo { face: true, .. } => FACE_TOLERANCE_M,
            _ => GOAL_TOLERANCE_M,
        };
        if to_goal <= tolerance {
            self.arrived = true;
        } else if to_goal > REARRIVE_M {
            self.arrived = false;
        }
        if self.arrived {
            if let Task::GoTo { goal, face: true } = self.task {
                let err = wrap(goal.yaw_rad - self.estimate.yaw_rad);
                let off = if self.creep_s > 0.0 {
                    CREPT_YAW_TOLERANCE
                } else {
                    YAW_TOLERANCE
                };
                if err.abs() > off {
                    self.state = NavState::Turning;
                    let w = (1.5 * err).clamp(-0.6, 0.6);
                    let w = if w.abs() < 0.15 { 0.15 * w.signum() } else { w };
                    self.command = VelocityCommand2d::new(0.0, w);
                    return (0.0, w);
                }
                // Lined up: straight in for the rest.
                if self.pulled_in.is_none() && !self.has_room_to_turn(goal) {
                    self.pulled_in = Some(goal);
                    self.pull_s = 0.0;
                    self.command = VelocityCommand2d::ZERO;
                    return (0.0, 0.0);
                }
                let ahead = goal.inverse().compose(self.estimate).x_m;
                if self.pulled_in.is_none() && ahead < -SHORT_OF_M && self.creep_s < CREEP_LIMIT_S {
                    self.creep_s += dt;
                    self.state = NavState::Driving;
                    return self.pull(PULL_IN_M_S.min(-ahead + 0.03), goal.yaw_rad);
                }
            }
            if let Task::Explore = self.task {
                // On to the next frontier.
                self.path = None;
                self.replan_in = 0.0;
                return (0.0, 0.0);
            }
            self.state = NavState::Reached;
            self.command = VelocityCommand2d::ZERO;
            return (0.0, 0.0);
        }
        self.state = NavState::Driving;
        let at = self.estimate;
        self.still = match self.still {
            Some((from, s)) if (from.x_m - at.x_m).hypot(from.y_m - at.y_m) < STILL_M => {
                Some((from, s + dt))
            }
            _ => Some((at, 0.0)),
        };
        if let Some(command) = self
            .dock(Vec3::new(goal.x_m, goal.y_m, 0.0))
            .or_else(|| self.undock())
        {
            self.command = command;
            return (command.linear_m_s, command.angular_rad_s);
        }
        let estimate = self.estimate;
        let current = self.command;
        let dwa = self.dwa;
        let outcome = match self.costmap() {
            Some(costmap) => dwa.compute_command(costmap, &path, estimate, current),
            None => return (0.0, 0.0),
        };
        let command = match outcome {
            Ok(DwaOutcome::Command(c)) => {
                self.blocked_s = 0.0;
                c
            }
            Ok(DwaOutcome::Reached) if self.hold.is_some() => VelocityCommand2d::ZERO,
            Ok(DwaOutcome::Reached)
                if matches!(self.task, Task::GoTo { face: false, .. })
                    && to_goal > REARRIVE_M
                    && self.walked >= WALKED_CELLS
                    && self.short_s < SHORT_S =>
            {
                // Someone may have been in the way there.
                let before = self.short_s;
                self.short_s += dt;
                if (before / FORGET_S).floor() < (self.short_s / FORGET_S).floor() {
                    self.forget_far();
                }
                self.looking = true;
                return self.wait();
            }
            Ok(DwaOutcome::Reached) => match self.task {
                // The end of the path, which is as near the goal as the planner gets.
                Task::GoTo { face: true, .. } => {
                    return self.give_up("cannot get close enough to the goal");
                }
                Task::GoTo { .. } => {
                    self.state = NavState::Reached;
                    VelocityCommand2d::ZERO
                }
                _ => VelocityCommand2d::ZERO,
            },
            Err(_) => {
                // Nothing admissible: turn towards the path, and back off if it lasts.
                self.blocked_s += dt;
                if self.blocked_s > 2.0 {
                    self.blocked_s = 0.0;
                    self.recovery_s = 1.0;
                }
                let target = path
                    .closest_point(Vec3::new(estimate.x_m, estimate.y_m, 0.0))
                    .and_then(|c| path.point_at_distance(c.arc_length_m + 0.6))
                    .unwrap_or(Vec3::new(goal.x_m, goal.y_m, 0.0));
                let err = wrap(
                    (target.y - estimate.y_m).atan2(target.x - estimate.x_m) - estimate.yaw_rad,
                );
                VelocityCommand2d::new(0.0, (1.5 * err).clamp(-0.8, 0.8))
            }
        };
        self.command = command;
        (command.linear_m_s, command.angular_rad_s)
    }

    fn has_room_to_turn(&self, at: Pose2d) -> bool {
        self.base_fits(Vec3::new(at.x_m, at.y_m, 0.0), DOCK_CLEARANCE_M)
    }

    /// Straight ahead or back at `speed`, keeping to the heading `yaw`.
    fn pull(&mut self, speed: f64, yaw: f64) -> (f64, f64) {
        let w = (1.5 * wrap(yaw - self.estimate.yaw_rad)).clamp(-0.3, 0.3);
        self.command = VelocityCommand2d::new(speed, w);
        (speed, w)
    }

    /// Ends the task as failed.
    fn give_up(&mut self, reason: &str) -> (f64, f64) {
        self.state = NavState::Failed {
            reason: reason.into(),
        };
        self.path = None;
        self.command = VelocityCommand2d::ZERO;
        (0.0, 0.0)
    }

    /// The way out of a spot closer to something than the planner keeps, as after docking:
    /// straight to the nearest place it does plan from. The local planner admits no move there.
    /// Just there the two can take turns, each turning the base back from where the other wants it:
    /// when it gets nowhere, it goes on to where there is room.
    fn undock(&mut self) -> Option<VelocityCommand2d> {
        let e = self.estimate;
        let here = Vec3::new(e.x_m, e.y_m, 0.0);
        if let Some(at) = self.clear_at.take() {
            let (dx, dy) = (at.x - e.x_m, at.y - e.y_m);
            if dx.hypot(dy) > CLEAR_THERE_M
                && self.fits_at(at)
                && keeps_off(&self.near_cells(), here, at)
            {
                self.clear_at = Some(at);
                return Some(straight(e, dx, dy));
            }
        }
        if self.fits_at(here) {
            return None;
        }
        if self.still.is_some_and(|(_, s)| s > STILL_S) {
            self.clear_at = self.place_clear();
            if let Some(at) = self.clear_at {
                return Some(straight(e, at.x - e.x_m, at.y - e.y_m));
            }
        }
        let costmap = self.costmap()?;
        let out = free_near(costmap, here, 0.6).or_else(|| free_near(costmap, here, 1.2))?;
        let (dx, dy) = (out.x - e.x_m, out.y - e.y_m);
        // An unknown cell counts as passable.
        (dx.hypot(dy) > 1e-3).then(|| straight(e, dx, dy))
    }

    /// The nearest place with room around it that is straight ahead or back, or nearly, and away
    /// from everything.
    fn place_clear(&mut self) -> Option<Vec3> {
        let e = self.estimate;
        let here = Vec3::new(e.x_m, e.y_m, 0.0);
        self.refresh();
        let near = self.near_cells();
        let costmap = self.costmap()?;
        let centre = costmap.world_to_grid(here)?;
        let n = (CLEAR_WITHIN_M / RESOLUTION_M).ceil() as isize;
        let mut places: Vec<(f64, Vec3)> = around(centre, n)
            .filter(|&c| around(c, 1).all(|c| fits(costmap, c)))
            .filter_map(|c| {
                let p = costmap.grid_to_world(c);
                let (dx, dy) = (p.x - e.x_m, p.y - e.y_m);
                let turn = wrap(dy.atan2(dx) - e.yaw_rad).abs();
                let turn = turn.min(std::f64::consts::PI - turn);
                let d = dx.hypot(dy);
                (d <= CLEAR_WITHIN_M).then_some((d + CLEAR_TURN_M * turn, p))
            })
            .collect();
        places.sort_by(|a, b| a.0.total_cmp(&b.0));
        (places.into_iter().map(|(_, p)| p)).find(|&p| keeps_off(&near, here, p))
    }

    /// What is on the map around the base, as far as matters for getting clear.
    fn near_cells(&self) -> Vec<Vec3> {
        let grid = &self.merged;
        let here = Vec3::new(self.estimate.x_m, self.estimate.y_m, 0.0);
        let Some(centre) = grid.world_to_grid(here) else {
            return Vec::new();
        };
        let n = ((CLEAR_WITHIN_M + FOOTPRINT_R as f64 + MARGIN_M) / RESOLUTION_M).ceil() as isize;
        (around(centre, n).filter(|&c| grid.is_occupied(c)))
            .map(|c| grid.grid_to_world(c))
            .collect()
    }

    /// The last stretch to a goal, straight at it, when it is near and the line there is clear
    /// of anything the base would touch: the local planner, which keeps away from obstacles, is
    /// slow to settle on a goal close to one (as a pose for the arm next to a table is).
    fn dock(&mut self, goal: Vec3) -> Option<VelocityCommand2d> {
        if !matches!(self.task, Task::GoTo { .. }) {
            return None;
        }
        let e = self.estimate;
        let (dx, dy) = (goal.x - e.x_m, goal.y - e.y_m);
        let d = dx.hypot(dy);
        if d > DOCK_M {
            return None;
        }
        self.refresh();
        let steps = (d / (RESOLUTION_M / 2.0)).ceil() as usize;
        let clear = (0..=steps).all(|i| {
            let t = i as f64 / steps.max(1) as f64;
            self.base_fits(
                Vec3::new(e.x_m + t * dx, e.y_m + t * dy, 0.0),
                DOCK_CLEARANCE_M,
            )
        });
        if !clear {
            return None;
        }
        Some(straight(e, dx, dy))
    }

    /// Plans a path for the current task.
    /// The way to `goal` on `costmap`.
    fn way(&self, costmap: &Costmap, goal: Pose2d, face: bool) -> Result<Path2d, String> {
        let estimate = self.estimate;
        let here = Vec3::new(estimate.x_m, estimate.y_m, 0.0);
        // Docked close to something, the nearest cell the planner keeps to can be a
        // little further off.
        let start = free_near(costmap, here, 0.6)
            .or_else(|| free_near(costmap, here, 1.2))
            .ok_or("the robot is boxed in")?;
        let goal = if face {
            self.lined_up(goal)
        } else {
            Vec3::new(goal.x_m, goal.y_m, 0.0)
        };
        let target =
            reachable_near(costmap, start, goal, 1.2).ok_or("the goal cannot be reached")?;
        let config = GlobalPlannerConfig {
            allow_unknown: true,
            cost_weight: 2.0,
            ..GlobalPlannerConfig::default()
        };
        let path = plan_path(costmap, start, target, &config).map_err(|e| e.to_string())?;
        let mut points: Vec<Vec3> = path
            .waypoints()
            .iter()
            .map(|p| Vec3::new(p.x_m, p.y_m, 0.0))
            .collect();
        points[0] = Vec3::new(estimate.x_m, estimate.y_m, 0.0);
        Ok(Path2d::from_points(&points).prune_collinear(0.01))
    }

    /// When someone stands in the way, and the way round them is much longer or there is none: goes
    /// up to them on the way there would be without them, and waits.
    fn hold_back(&mut self) -> bool {
        self.hold = None;
        let Task::GoTo { goal, face } = self.task else {
            return false;
        };
        if self.legs.is_empty() || self.held_s > HOLD_S {
            return false;
        }
        // Through a doorway with the least margin, if that is much shorter, as when planning.
        let grid = self.plan_grid(false);
        let on = |margin_m: f64| self.way(&plan_costmap(&grid, margin_m)?, goal, face).ok();
        let usual = on(MARGIN_M);
        let narrow = (!face || self.narrow_way) && usual.as_ref().is_none_or(far_round);
        let least = narrow.then(|| on(TIGHT_MARGIN_M)).flatten();
        let Some(way) = (match (usual, least) {
            (Some(a), Some(b)) if b.length_m() > SHORT_CUT * a.length_m() => Some(a),
            (a, b) => b.or(a),
        }) else {
            return false;
        };
        let round = self.path.as_ref().map_or(f64::INFINITY, |p| p.length_m());
        let whole = way.length_m();
        if round < whole + ROUND_M {
            return false;
        }
        let Some(now) = self.costmap() else {
            return false;
        };
        let shut = |m: &f64| {
            way.point_at_distance(*m)
                .and_then(|p| now.world_to_grid(p))
                .is_some_and(|c| now.is_lethal(c))
        };
        let Some(at) = ((1..).map(|k| k as f64 * RESOLUTION_M))
            .take_while(|&m| m < whole)
            .find(shut)
        else {
            return false;
        };
        let to = (at - HOLD_M).max(0.0);
        self.hold = Some(whole - to);
        self.path = (to > HOLD_NEAR_M).then(|| {
            let mut points: Vec<Vec3> = (0..)
                .map(|k| k as f64 * 0.1)
                .take_while(|&m| m < to)
                .filter_map(|m| way.point_at_distance(m))
                .collect();
            points.extend(way.point_at_distance(to));
            Path2d::from_points(&points).prune_collinear(0.01)
        });
        true
    }

    fn replan(&mut self) -> Result<(), String> {
        let estimate = self.estimate;
        match self.task.clone() {
            Task::Idle | Task::Turn { .. } => Ok(()),
            Task::GoTo { goal, face } => {
                let costmap = self.costmap().ok_or("no map yet")?.clone();
                self.path = Some(self.way(&costmap, goal, face)?);
                Ok(())
            }
            Task::Explore => {
                self.refresh();
                let grid = self.merged.clone();
                let decision = self
                    .explorer
                    .decide(&grid, estimate)
                    .map_err(|e| e.to_string())?;
                let candidate = match decision {
                    Decision::Goal(c) | Decision::Revisit(c) => {
                        self.done_count = 0;
                        c
                    }
                    Decision::Done => return Err("explored".into()),
                };
                match self.explorer.path_to(&grid, candidate.goal_cell) {
                    Some(mut points) if points.len() >= 2 => {
                        points[0] = Vec3::new(estimate.x_m, estimate.y_m, 0.0);
                        self.path = Some(Path2d::from_points(&points));
                        Ok(())
                    }
                    _ => {
                        self.explorer.clear_goal();
                        self.path = None;
                        Ok(())
                    }
                }
            }
        }
    }
}

/// Heights of obstacles (metres above the floor) on the map's grid; see
/// [`Autonomy::height_map`].
#[derive(Clone, Debug)]
pub struct HeightMap {
    heights: Vec<f32>,
    width: usize,
    height: usize,
    origin: [f64; 2],
}

impl HeightMap {
    /// The highest obstacle seen within `radius_m` of map point (x, y); 0 for none.
    pub fn max_near(&self, x: f64, y: f64, radius_m: f64) -> f32 {
        let mut best = 0.0f32;
        self.for_near(x, y, radius_m, |h| best = best.max(h));
        best
    }

    /// Sets what is up to `over_m` above `z_m` within `radius_m` of map point `at` to `z_m`, the
    /// measured height of the surface there: the highest of many noisy points is above it.
    pub fn level(&mut self, at: [f64; 2], radius_m: f64, z_m: f32, over_m: f32) {
        let (w, h) = (self.width as isize, self.height as isize);
        let cx = ((at[0] - self.origin[0]) / RESOLUTION_M).floor() as isize;
        let cy = ((at[1] - self.origin[1]) / RESOLUTION_M).floor() as isize;
        let r = (radius_m / RESOLUTION_M).ceil() as isize;
        for y in (cy - r).max(0)..=(cy + r).min(h - 1) {
            for x in (cx - r).max(0)..=(cx + r).min(w - 1) {
                let seen = &mut self.heights[(y * w + x) as usize];
                if (z_m..z_m + over_m).contains(seen) {
                    *seen = z_m;
                }
            }
        }
    }

    /// The heights of the obstacles seen within `radius_m` of map point (x, y).
    fn seen_near(&self, x: f64, y: f64, radius_m: f64) -> Vec<f32> {
        let mut seen = Vec::new();
        self.for_near(x, y, radius_m, |h| {
            if h > 0.0 {
                seen.push(h);
            }
        });
        seen
    }

    fn for_near(&self, x: f64, y: f64, radius_m: f64, mut visit: impl FnMut(f32)) {
        let cx = ((x - self.origin[0]) / RESOLUTION_M).floor() as isize;
        let cy = ((y - self.origin[1]) / RESOLUTION_M).floor() as isize;
        let r = (radius_m / RESOLUTION_M).ceil() as isize;
        let (w, h) = (self.width as isize, self.height as isize);
        for dy in -r..=r {
            for dx in -r..=r {
                let (gx, gy) = (cx + dx, cy + dy);
                if dx * dx + dy * dy <= r * r && gx >= 0 && gy >= 0 && gx < w && gy < h {
                    visit(self.heights[(gy * w + gx) as usize]);
                }
            }
        }
    }
}

/// The command to drive straight from `at` by (`dx`, `dy`), forwards or backwards, whichever
/// needs less turning.
fn straight(at: Pose2d, dx: f64, dy: f64) -> VelocityCommand2d {
    let ahead = wrap(dy.atan2(dx) - at.yaw_rad);
    let (dir, err) = if ahead.abs() <= std::f64::consts::FRAC_PI_2 {
        (1.0, ahead)
    } else {
        (-1.0, wrap(ahead + std::f64::consts::PI))
    };
    let w = (2.0 * err).clamp(-0.8, 0.8);
    let v = if err.abs() > 0.35 {
        0.0
    } else {
        dir * (0.8 * dx.hypot(dy)).clamp(0.05, 0.25) * err.cos()
    };
    VelocityCommand2d::new(v, w)
}

/// The cells up to `n` to each side of `centre`.
fn around(centre: GridCoord, n: isize) -> impl Iterator<Item = GridCoord> {
    (-n..=n).flat_map(move |dy| {
        (-n..=n).map(move |dx| GridCoord {
            x: centre.x + dx,
            y: centre.y + dy,
        })
    })
}

/// Whether the base fits in the middle of `cell` with the clearance the planner keeps.
fn fits(costmap: &Costmap, cell: GridCoord) -> bool {
    (costmap.cost_at(cell)).is_some_and(|v| v < rne_nav::COST_INSCRIBED)
}

/// Whether the straight way `from` one point `to` another comes no nearer to any of `things` than
/// it starts: what is known of a table can be its edge only, with room beyond.
fn keeps_off(things: &[Vec3], from: Vec3, to: Vec3) -> bool {
    let room = |t: f64| {
        let (x, y) = (from.x + t * (to.x - from.x), from.y + t * (to.y - from.y));
        (things.iter().map(|o| (o.x - x).hypot(o.y - y))).fold(1.0, f64::min)
    };
    let least = room(0.0) - CLEAR_SLACK_M;
    (1..=8).all(|k| room(k as f64 / 8.0) >= least)
}

/// The point [`PULL_IN_M`] behind `pose`.
fn pulled_back(pose: Pose2d) -> Vec3 {
    pose.transform_point(Vec3::new(-PULL_IN_M, 0.0, 0.0))
}

fn coord(index: usize, width: usize) -> GridCoord {
    GridCoord {
        x: (index % width) as isize,
        y: (index / width) as isize,
    }
}

/// The free cell nearest `at` within `radius_m`, as a world point; `at` itself when free.
fn free_near(costmap: &Costmap, at: Vec3, radius_m: f64) -> Option<Vec3> {
    let centre = costmap.world_to_grid(at)?;
    let passable = |c: GridCoord| {
        costmap
            .cost_at(c)
            .is_some_and(|v| v < rne_nav::COST_INSCRIBED || v == rne_nav::COST_NO_INFORMATION)
    };
    if passable(centre) {
        return Some(at);
    }
    let r = (radius_m / costmap.resolution_m()).ceil() as isize;
    let mut best: Option<(isize, GridCoord)> = None;
    for dy in -r..=r {
        for dx in -r..=r {
            let d2 = dx * dx + dy * dy;
            if d2 > r * r {
                continue;
            }
            let c = GridCoord {
                x: centre.x + dx,
                y: centre.y + dy,
            };
            if passable(c) && best.is_none_or(|(b, _)| d2 < b) {
                best = Some((d2, c));
            }
        }
    }
    best.map(|(_, c)| costmap.grid_to_world(c))
}

/// The cell nearest `goal` within `radius_m` that the base can drive to from `start`, as a
/// world point: a goal on a table or in a gap too narrow for the base becomes the closest
/// place it can get to.
fn reachable_near(costmap: &Costmap, start: Vec3, goal: Vec3, radius_m: f64) -> Option<Vec3> {
    let (w, h) = (costmap.width(), costmap.height());
    let start = costmap.world_to_grid(start)?;
    let goal_cell = costmap.world_to_grid(goal)?;
    let passable = |c: GridCoord| {
        costmap
            .cost_at(c)
            .is_some_and(|v| v != rne_nav::COST_LETHAL)
    };
    let r2 = (radius_m / costmap.resolution_m()).powi(2);
    let mut seen = vec![false; w * h];
    let mut queue = std::collections::VecDeque::from([start]);
    seen[start.y as usize * w + start.x as usize] = true;
    let mut best: Option<(f64, GridCoord)> = None;
    while let Some(c) = queue.pop_front() {
        let d2 = ((c.x - goal_cell.x).pow(2) + (c.y - goal_cell.y).pow(2)) as f64;
        if d2 <= r2 && best.is_none_or(|(b, _)| d2 < b) {
            best = Some((d2, c));
        }
        for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            let n = GridCoord {
                x: c.x + dx,
                y: c.y + dy,
            };
            if n.x < 0 || n.y < 0 || n.x >= w as isize || n.y >= h as isize {
                continue;
            }
            let i = n.y as usize * w + n.x as usize;
            if !seen[i] && passable(n) {
                seen[i] = true;
                queue.push_back(n);
            }
        }
    }
    best.map(|(d2, c)| {
        if d2 == 0.0 {
            goal
        } else {
            costmap.grid_to_world(c)
        }
    })
}

/// Whether a way is much longer than the straight one.
fn far_round(path: &Path2d) -> bool {
    let (Some(a), Some(b)) = (path.start(), path.goal()) else {
        return false;
    };
    let straight = (a.x_m - b.x_m).hypot(a.y_m - b.y_m);
    path.length_m() > FAR_ROUND[0] * straight + FAR_ROUND[1]
}

/// Those of the beams of `moved` that see something as narrow as two legs, clear of all behind them.
fn legs_of(scan: &LaserScan2d, moved: &[(usize, GridCoord)]) -> Vec<(usize, GridCoord)> {
    let ranges = &scan.ranges_m;
    let n = ranges.len();
    let split = |i: usize, j: usize| (ranges[i] - ranges[j]).abs() > CLEAR_OF_M;
    (moved.iter().copied())
        .filter(|&(i, _)| {
            let most = (LEGS_M / (ranges[i].max(0.1) * scan.angle_increment_rad)) as usize + 1;
            // To the next jump on either side to something further off. One leg may hide some of the
            // other.
            let edge = |step: usize| {
                let mut at = i;
                for k in 1..=most.min(n / 2) {
                    let next = (at + step) % n;
                    if split(next, at) {
                        if ranges[next] > ranges[at] {
                            return Some(k);
                        }
                        if moved.binary_search_by_key(&next, |m| m.0).is_err() {
                            return None;
                        }
                    }
                    at = next;
                }
                None
            };
            matches!((edge(1), edge(n - 1)), (Some(a), Some(b)) if a + b <= most + 1)
        })
        .collect()
}

fn plan_costmap(grid: &OccupancyGrid, margin_m: f64) -> Option<Costmap> {
    let mut costmap = Costmap::from_occupancy(grid, &costmap_config(margin_m)).ok()?;
    // The planner and the local planner pass inscribed cells; the robot's centre there would put
    // its body into an obstacle, so they are lethal here.
    let inscribed: Vec<usize> = (costmap.costs().iter().enumerate())
        .filter(|(_, &v)| v == rne_nav::COST_INSCRIBED)
        .map(|(i, _)| i)
        .collect();
    for i in inscribed {
        costmap.apply_cost(coord(i, costmap.width()), rne_nav::COST_LETHAL);
    }
    Some(costmap)
}

fn costmap_config(margin_m: f64) -> CostmapConfig {
    CostmapConfig {
        inscribed_radius_m: FOOTPRINT_R as f64 + margin_m,
        inflation_radius_m: FOOTPRINT_R as f64 + margin_m + 0.5,
        cost_scaling_factor: 4.0,
        ..CostmapConfig::default()
    }
}

fn explorer_config(margin_m: f64, min_gain_m2: f64) -> ExplorerConfig {
    ExplorerConfig {
        frontier: FrontierConfig {
            min_cluster_cells: 8,
        },
        sensor: SensorModel {
            range_m: LIDAR_MAX_M as f64 * 0.6,
            fov_rad: std::f64::consts::TAU,
            rays: 180,
        },
        costmap: costmap_config(margin_m),
        policy: ScorePolicy::InformationGain {
            distance_weight: 4.0,
        },
        min_gain_m2,
        switch_margin: 0.5,
        hysteresis_radius_m: 1.0,
        escape_radius_m: 0.4,
        viewpoint_standoff_m: 0.0,
    }
}

/// Driving distance in cells from `start` to every cell the base can get to; the others have the most.
fn driving_cells(costmap: &rne_nav::Costmap, start: GridCoord) -> Vec<u32> {
    let (w, h) = (costmap.width(), costmap.height());
    let mut dist = vec![u32::MAX; w * h];
    dist[start.y as usize * w + start.x as usize] = 0;
    let mut queue = std::collections::VecDeque::from([start]);
    while let Some(c) = queue.pop_front() {
        let d = dist[c.y as usize * w + c.x as usize];
        for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            let n = GridCoord {
                x: c.x + dx,
                y: c.y + dy,
            };
            if n.x < 0 || n.y < 0 || n.x >= w as isize || n.y >= h as isize {
                continue;
            }
            let i = n.y as usize * w + n.x as usize;
            let passable = costmap
                .cost_at(n)
                .is_some_and(|v| v < rne_nav::COST_INSCRIBED);
            if dist[i] == u32::MAX && passable {
                dist[i] = d + 1;
                queue.push_back(n);
            }
        }
    }
    dist
}
