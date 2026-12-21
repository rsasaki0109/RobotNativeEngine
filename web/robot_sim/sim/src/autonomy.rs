//! Mapping, localization and navigation from the robot's own sensors, with RNE's crates:
//! `rne_slam::Slam2d` on the LiDAR and odometry, a depth-camera obstacle layer for what the
//! LiDAR's plane misses (table tops), `rne_nav` costmaps, A* and the dynamic-window local
//! planner, and `rne_explore` for frontier exploration.
//!
//! Everything here is in the map frame: the odometry frame at the start, which the robot does
//! not know the world position of. The caller converts goals from the world.

use crate::robot::{BASE_Z, FOOTPRINT_R};
use crate::sensors::{lidar_from_base, wrap, Depth, DEPTH_MAX_M, LIDAR_MAX_M};
use rne_explore::{Decision, Explorer, ExplorerConfig, FrontierConfig, ScorePolicy, SensorModel};
use rne_math::Vec3;
use rne_nav::{
    plan_path, Costmap, CostmapConfig, DwaConfig, DwaOutcome, DwaPlanner, GlobalPlannerConfig,
    GridCoord, LaserScan2d, OccupancyGrid, Path2d, Pose2d, VelocityCommand2d,
};
use rne_slam::{Slam2d, SlamConfig};
use serde::Serialize;

pub const RESOLUTION_M: f64 = 0.05;
/// A keyframe goes to SLAM after this much odometry travel or turn.
const KEYFRAME_M: f64 = 0.25;
const KEYFRAME_RAD: f64 = 0.25;
/// Base speed limits.
pub const MAX_SPEED: f64 = 0.5;
pub const MAX_TURN: f64 = 1.2;
/// Extra clearance kept beyond the footprint, for estimate error.
const MARGIN_M: f64 = 0.06;
/// The path is planned again this often.
const REPLAN_S: f64 = 1.0;
const GOAL_TOLERANCE_M: f64 = 0.12;
const YAW_TOLERANCE: f64 = 0.06;
/// Once at a goal, the base drives to it again only if pushed this far off.
const REARRIVE_M: f64 = 0.25;
/// Goals with a heading (poses for the arm to work from) are reached this closely.
const FACE_TOLERANCE_M: f64 = 0.04;
/// The last stretch to a goal is driven straight when it is this short and clear.
const DOCK_M: f64 = 0.6;
/// Docking, and a pose to dock into, keep this beyond the footprint: less than the planner's
/// margin, driven slowly and straight.
const DOCK_CLEARANCE_M: f64 = 0.03;
/// Depth points between these heights above the floor are obstacles for the base.
const OBSTACLE_MIN_Z: f32 = 0.06;
const OBSTACLE_MAX_Z: f32 = 1.1;
/// Log-odds for the depth layer: a hit counts more than a sighting of the floor.
const DEPTH_HIT: f64 = 0.9;
const DEPTH_FLOOR: f64 = -0.4;
/// The depth camera counts as having looked at what it hits this close.
const VIEW_RANGE_M: f32 = 2.5;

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
    keyframe_odom: Option<Pose2d>,
    /// Map-frame estimate of the base.
    pub estimate: Pose2d,
    /// The depth camera's obstacle layer, aligned with the SLAM grid.
    obstacles: OccupancyGrid,
    /// Per cell of the same grid, the highest obstacle point the depth camera has seen there
    /// (metres above the floor; 0 for nothing): table tops to put things on.
    heights: Vec<f32>,
    /// Cells the depth camera has looked at (hit within [`VIEW_RANGE_M`]), for searching.
    viewed: Vec<bool>,
    /// The SLAM grid with the obstacle layer on top, and its costmap.
    merged: OccupancyGrid,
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
    /// The goal position has been reached; only the heading is left (until pushed well off).
    arrived: bool,
    /// Replans in a row that found nothing left to explore.
    done_count: usize,
    /// Incremented whenever the map changes, so the page refetches it.
    pub map_version: u64,
    pub keyframes: usize,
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
        let slam = Slam2d::new(
            grid.clone(),
            SlamConfig {
                max_beams: 360,
                ..SlamConfig::default()
            },
        );
        Self {
            slam,
            keyframe_odom: None,
            estimate: Pose2d::new(0.0, 0.0, 0.0),
            obstacles: grid.clone(),
            heights: vec![0.0; cells * cells],
            viewed: vec![false; cells * cells],
            merged: grid,
            costmap: None,
            costmap_dirty: true,
            task: Task::Idle,
            state: NavState::Idle,
            path: None,
            replan_in: 0.0,
            explorer: Explorer::new(explorer_config()),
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
            done_count: 0,
            arrived: false,
            map_version: 0,
            keyframes: 0,
        }
    }

    /// Takes a LiDAR scan with the odometry pose at the time; maps it when the robot has moved
    /// a keyframe's worth. Updates the estimate either way.
    pub fn on_scan(&mut self, scan: &LaserScan2d, odom: Pose2d) {
        let due = self.keyframe_odom.is_none_or(|last| {
            let d = last.inverse().compose(odom);
            d.x_m.hypot(d.y_m) >= KEYFRAME_M || d.yaw_rad.abs() >= KEYFRAME_RAD
        });
        if due && self.slam.process(scan, odom, lidar_from_base()).is_ok() {
            self.keyframe_odom = Some(odom);
            self.keyframes += 1;
            self.costmap_dirty = true;
            self.map_version += 1;
        }
        self.on_odometry(odom);
    }

    /// Moves the estimate with odometry since the last keyframe.
    pub fn on_odometry(&mut self, odom: Pose2d) {
        if let Some(last) = self.keyframe_odom {
            self.estimate = self.slam.pose().compose(last.inverse().compose(odom));
        }
    }

    /// Takes a depth image: obstacles between the floor and the robot's height mark the layer,
    /// the floor clears it where it is seen.
    pub fn on_depth(&mut self, depth: &Depth) {
        let mut changed = false;
        for (p, hit) in depth.base_points.iter().zip(&depth.hit) {
            let height = p[2] + BASE_Z;
            let at = self
                .estimate
                .transform_point(Vec3::new(p[0] as f64, p[1] as f64, 0.0));
            let Some(cell) = self.obstacles.world_to_grid(at) else {
                continue;
            };
            let range = (p[0] * p[0] + p[1] * p[1]).sqrt();
            if *hit && range < VIEW_RANGE_M {
                let i = cell.y as usize * self.obstacles.width() + cell.x as usize;
                self.viewed[i] = true;
            }
            if *hit && height > OBSTACLE_MIN_Z && height < OBSTACLE_MAX_Z {
                changed |= self.obstacles.apply_occupied(cell, DEPTH_HIT);
                let i = cell.y as usize * self.obstacles.width() + cell.x as usize;
                self.heights[i] = self.heights[i].max(height);
            } else if *hit && height <= OBSTACLE_MIN_Z && range < DEPTH_MAX_M {
                // Floor seen under a table top does not clear the top.
                let i = cell.y as usize * self.obstacles.width() + cell.x as usize;
                if self.heights[i] > 0.0 {
                    continue;
                }
                changed |= self.obstacles.apply_free(cell, DEPTH_FLOOR);
            }
        }
        if changed {
            self.costmap_dirty = true;
        }
    }

    /// The SLAM grid with depth obstacles on top: what the robot plans on.
    pub fn merged_grid(&mut self) -> &OccupancyGrid {
        self.refresh();
        &self.merged
    }

    /// The height of what is around map point `at` (within `radius_m`) as the depth camera has
    /// seen it: the top of a table, or 0 for the floor.
    pub fn surface_height(&self, at: Vec3, radius_m: f64) -> f32 {
        self.height_map().max_near(at.x, at.y, radius_m)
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
        let estimate = self.estimate;
        let costmap = self.costmap()?.clone();
        let (w, h) = (costmap.width(), costmap.height());
        let start = free_near(&costmap, Vec3::new(estimate.x_m, estimate.y_m, 0.0), 0.6)?;
        let start = costmap.world_to_grid(start)?;
        // Driving distance in cells to every cell the base can get to.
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
        let mut best: Option<(f64, Pose2d)> = None;
        for &r in radii {
            for k in 0..48 {
                let a = k as f64 * std::f64::consts::TAU / 48.0;
                let at = Vec3::new(target.x + r * a.cos(), target.y + r * a.sin(), 0.0);
                let Some(cell) = costmap.world_to_grid(at) else {
                    continue;
                };
                let mut d = dist[cell.y as usize * w + cell.x as usize];
                let cost = costmap
                    .cost_at(cell)
                    .unwrap_or(rne_nav::COST_NO_INFORMATION);
                if cost >= rne_nav::COST_INSCRIBED {
                    // Closer than the planner keeps, but the base still fits: driven into
                    // straight from the nearest cell the planner reaches.
                    if cost == rne_nav::COST_NO_INFORMATION || !self.base_fits(at, DOCK_CLEARANCE_M)
                    {
                        continue;
                    }
                    let n = 2isize;
                    for dy in -n..=n {
                        for dx in -n..=n {
                            let (x, y) = (cell.x + dx, cell.y + dy);
                            if x >= 0 && y >= 0 && x < w as isize && y < h as isize {
                                d = d.min(dist[y as usize * w + x as usize].saturating_add(2));
                            }
                        }
                    }
                }
                if d == u32::MAX {
                    continue;
                }
                let pose = Pose2d::new(at.x, at.y, wrap(a + std::f64::consts::PI));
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
        best.map(|(_, p)| p)
    }

    /// The nearest patch of known floor the depth camera has not looked at yet, as a map
    /// point: somewhere left to search. Patches smaller than `min_cells` unseen cells in a
    /// 7 × 7 window are ignored.
    pub fn unviewed(&mut self, min_cells: usize) -> Option<Vec3> {
        self.refresh();
        let grid = &self.merged;
        let (w, h) = (grid.width(), grid.height());
        let open: Vec<bool> = (0..w * h)
            .map(|i| !self.viewed[i] && grid.is_free(coord(i, w)))
            .collect();
        let here = grid.world_to_grid(Vec3::new(self.estimate.x_m, self.estimate.y_m, 0.0))?;
        let mut best: Option<(isize, GridCoord)> = None;
        for y in 3..h.saturating_sub(3) {
            for x in 3..w.saturating_sub(3) {
                if !open[y * w + x] {
                    continue;
                }
                let c = coord(y * w + x, w);
                let d2 = (c.x - here.x).pow(2) + (c.y - here.y).pow(2);
                if best.is_some_and(|(b, _)| d2 >= b) {
                    continue;
                }
                let mut n = 0;
                for dy in -3..=3isize {
                    for dx in -3..=3isize {
                        let j = (y as isize + dy) as usize * w + (x as isize + dx) as usize;
                        n += open[j] as usize;
                    }
                }
                if n >= min_cells {
                    best = Some((d2, c));
                }
            }
        }
        best.map(|(_, c)| grid.grid_to_world(c))
    }

    /// Stops searching around map point `at`: marks it looked at within `radius_m`.
    pub fn give_up_on(&mut self, at: Vec3, radius_m: f64) {
        let Some(centre) = self.obstacles.world_to_grid(at) else {
            return;
        };
        let r = (radius_m / RESOLUTION_M).ceil() as isize;
        let (w, h) = (
            self.obstacles.width() as isize,
            self.obstacles.height() as isize,
        );
        for dy in -r..=r {
            for dx in -r..=r {
                let (x, y) = (centre.x + dx, centre.y + dy);
                if dx * dx + dy * dy <= r * r && x >= 0 && y >= 0 && x < w && y < h {
                    self.viewed[(y * w + x) as usize] = true;
                }
            }
        }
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

    /// Whether the base fits at map point `at` on the current costmap.
    pub fn fits_at(&mut self, at: Vec3) -> bool {
        self.costmap().is_some_and(|c| {
            c.world_to_grid(at)
                .and_then(|cell| c.cost_at(cell))
                .is_some_and(|v| v < rne_nav::COST_INSCRIBED)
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

    fn refresh(&mut self) {
        if !self.costmap_dirty {
            return;
        }
        self.costmap_dirty = false;
        let mut merged = self.slam.grid().clone();
        let width = merged.width();
        for (i, &l) in self.obstacles.log_odds().iter().enumerate() {
            if l > 0 && self.obstacles.probability(coord(i, width)).unwrap_or(0.0) >= 0.7 {
                merged.apply_occupied(coord(i, width), 4.0);
            }
        }
        self.merged = merged;
        self.costmap = Costmap::from_occupancy(&self.merged, &costmap_config())
            .ok()
            .map(|mut c| {
                // The planner and the local planner pass inscribed cells; the robot's centre there
                // would put its body into an obstacle, so they are lethal here.
                let cw = c.width();
                let inscribed: Vec<usize> = c
                    .costs()
                    .iter()
                    .enumerate()
                    .filter(|(_, &v)| v == rne_nav::COST_INSCRIBED)
                    .map(|(i, _)| i)
                    .collect();
                for i in inscribed {
                    c.apply_cost(coord(i, cw), rne_nav::COST_LETHAL);
                }
                c
            });
        self.map_version += 1;
    }

    /// Starts a task.
    pub fn set_task(&mut self, task: Task) {
        self.task = task;
        self.path = None;
        self.replan_in = 0.0;
        self.recovery_s = 0.0;
        self.blocked_s = 0.0;
        self.done_count = 0;
        self.arrived = false;
        self.explorer = Explorer::new(explorer_config());
        self.state = if self.task == Task::Idle {
            NavState::Idle
        } else {
            NavState::Driving
        };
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
        if self.replan_in <= 0.0 || self.path.is_none() {
            self.replan_in = REPLAN_S;
            if let Err(reason) = self.replan() {
                if let Task::Explore = self.task {
                    if reason == "explored" {
                        // Done only when no frontier is left for a few replans in a row: a
                        // frontier can hide behind the robot until it turns.
                        self.done_count += 1;
                        self.path = None;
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
            return (0.0, 0.0);
        };
        // The pose asked for, which the planner may stop short of when it is closer to
        // something than it keeps (the last stretch is docked).
        let goal = match self.task {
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
                if err.abs() > YAW_TOLERANCE {
                    self.state = NavState::Turning;
                    let w = (1.5 * err).clamp(-0.6, 0.6);
                    let w = if w.abs() < 0.15 { 0.15 * w.signum() } else { w };
                    self.command = VelocityCommand2d::new(0.0, w);
                    return (0.0, w);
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
        if let Some(command) = self.dock(Vec3::new(goal.x_m, goal.y_m, 0.0)) {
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
            Ok(DwaOutcome::Reached) => VelocityCommand2d::ZERO,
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
        // Forwards or backwards, whichever needs less turning.
        let bearing = dy.atan2(dx);
        let ahead = wrap(bearing - e.yaw_rad);
        let (dir, err) = if ahead.abs() <= std::f64::consts::FRAC_PI_2 {
            (1.0, ahead)
        } else {
            (-1.0, wrap(ahead + std::f64::consts::PI))
        };
        let w = (2.0 * err).clamp(-0.8, 0.8);
        let v = if err.abs() > 0.35 {
            0.0
        } else {
            dir * (0.8 * d).clamp(0.05, 0.25) * err.cos()
        };
        Some(VelocityCommand2d::new(v, w))
    }

    /// Plans a path for the current task.
    fn replan(&mut self) -> Result<(), String> {
        let estimate = self.estimate;
        match self.task.clone() {
            Task::Idle | Task::Turn { .. } => Ok(()),
            Task::GoTo { goal, .. } => {
                let costmap = self.costmap().ok_or("no map yet")?.clone();
                let here = Vec3::new(estimate.x_m, estimate.y_m, 0.0);
                // Docked close to something, the nearest cell the planner keeps to can be a
                // little further off.
                let start = free_near(&costmap, here, 0.6)
                    .or_else(|| free_near(&costmap, here, 1.2))
                    .ok_or("the robot is boxed in")?;
                let target =
                    reachable_near(&costmap, start, Vec3::new(goal.x_m, goal.y_m, 0.0), 1.2)
                        .ok_or("the goal cannot be reached")?;
                let config = GlobalPlannerConfig {
                    allow_unknown: true,
                    cost_weight: 2.0,
                    ..GlobalPlannerConfig::default()
                };
                let path =
                    plan_path(&costmap, start, target, &config).map_err(|e| e.to_string())?;
                let mut points: Vec<Vec3> = path
                    .waypoints()
                    .iter()
                    .map(|p| Vec3::new(p.x_m, p.y_m, 0.0))
                    .collect();
                points[0] = Vec3::new(estimate.x_m, estimate.y_m, 0.0);
                self.path = Some(Path2d::from_points(&points).prune_collinear(0.01));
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
        let cx = ((x - self.origin[0]) / RESOLUTION_M).floor() as isize;
        let cy = ((y - self.origin[1]) / RESOLUTION_M).floor() as isize;
        let r = (radius_m / RESOLUTION_M).ceil() as isize;
        let (w, h) = (self.width as isize, self.height as isize);
        let mut best = 0.0f32;
        for dy in -r..=r {
            for dx in -r..=r {
                let (gx, gy) = (cx + dx, cy + dy);
                if dx * dx + dy * dy <= r * r && gx >= 0 && gy >= 0 && gx < w && gy < h {
                    best = best.max(self.heights[(gy * w + gx) as usize]);
                }
            }
        }
        best
    }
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

fn costmap_config() -> CostmapConfig {
    CostmapConfig {
        inscribed_radius_m: FOOTPRINT_R as f64 + MARGIN_M,
        inflation_radius_m: FOOTPRINT_R as f64 + MARGIN_M + 0.5,
        cost_scaling_factor: 4.0,
        ..CostmapConfig::default()
    }
}

fn explorer_config() -> ExplorerConfig {
    ExplorerConfig {
        frontier: FrontierConfig {
            min_cluster_cells: 8,
        },
        sensor: SensorModel {
            range_m: LIDAR_MAX_M as f64 * 0.6,
            fov_rad: std::f64::consts::TAU,
            rays: 180,
        },
        costmap: costmap_config(),
        policy: ScorePolicy::InformationGain {
            distance_weight: 4.0,
        },
        min_gain_m2: 0.3,
        switch_margin: 0.5,
        hysteresis_radius_m: 1.0,
        escape_radius_m: 0.4,
        viewpoint_standoff_m: 0.0,
    }
}
