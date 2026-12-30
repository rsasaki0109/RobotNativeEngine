//! Scoring frontiers and choosing the next goal.

use crate::frontier::{extract_frontiers, FrontierConfig};
use crate::gain::{information_gain, SensorModel};
use crate::localizability::{blind_length_m, Localizability, LocalizabilityConfig};
use crate::reach::ReachMap;
use crate::resistance::effective_resistance_to_end;
use rne_math::Vec3;
use rne_nav::{Costmap, CostmapConfig, GridCoord, GridError, OccupancyGrid, Pose2d};
use std::cmp::Ordering;

/// How a frontier's utility is computed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ScorePolicy {
    /// The closest reachable frontier by path length (Yamauchi 1997). The
    /// baseline: `utility = -path_m`.
    NearestFrontier,
    /// Unknown area seen from the goal against the drive there:
    /// `utility = gain_m2 - distance_weight * path_m`.
    InformationGain {
        /// Square metres of new area one metre of driving must buy.
        distance_weight: f64,
    },
}

impl Default for ScorePolicy {
    fn default() -> Self {
        Self::InformationGain {
            distance_weight: 1.0,
        }
    }
}

/// Viewpoints nearer the robot than this (path length) are not goals.
const MIN_VIEWPOINT_PATH_M: f64 = 0.5;
/// A viewpoint must see this many times [`ExplorerConfig::min_gain_m2`]:
/// slivers along walls are not worth the drive.
const VIEWPOINT_GAIN_FACTOR: f64 = 4.0;

/// Settings of [`Explorer`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExplorerConfig {
    /// Frontier clustering.
    pub frontier: FrontierConfig,
    /// The sensor whose view gives the information gain.
    pub sensor: SensorModel,
    /// Inflation of the costmap that decides which cells the robot can reach.
    pub costmap: CostmapConfig,
    /// Scoring.
    pub policy: ScorePolicy,
    /// Frontiers whose gain is below this (square metres) are ignored; when
    /// none is left, exploration is done.
    pub min_gain_m2: f64,
    /// A new candidate replaces the current goal only if its utility is
    /// higher by more than this.
    pub switch_margin: f64,
    /// A candidate within this distance of the current goal counts as the
    /// current goal (frontiers move as they are explored).
    pub hysteresis_radius_m: f64,
    /// Within this path length of the robot, inscribed cells are traversable
    /// (see [`ReachMap::compute`]), so a robot close to a wall can leave.
    pub escape_radius_m: f64,
    /// With a sensor that sees far (a camera), a frontier the robot cannot
    /// reach can still be seen: its goal is then the best reachable cell up
    /// to this far from its centroid (rings every 0.5 m, 16 bearings),
    /// facing it, at least 0.5 m of driving away and seeing four times
    /// `min_gain_m2`. These goals come once no
    /// frontier the robot can reach is left. `0`: such frontiers are left.
    pub viewpoint_standoff_m: f64,
}

impl Default for ExplorerConfig {
    fn default() -> Self {
        Self {
            frontier: FrontierConfig::default(),
            sensor: SensorModel::default(),
            costmap: CostmapConfig::default(),
            policy: ScorePolicy::default(),
            min_gain_m2: 0.25,
            switch_margin: 0.5,
            hysteresis_radius_m: 1.0,
            escape_radius_m: 0.5,
            viewpoint_standoff_m: 0.0,
        }
    }
}

/// A reachable frontier with its goal and score.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Candidate {
    /// Goal pose: on the frontier, facing away from the robot.
    pub goal: Pose2d,
    /// Grid cell of the goal.
    pub goal_cell: GridCoord,
    /// Path length from the robot in metres.
    pub path_m: f64,
    /// Unknown area visible from the goal, square metres.
    pub gain_m2: f64,
    /// Number of cells of the frontier cluster.
    pub frontier_cells: usize,
    /// Score under the [`ScorePolicy`]; higher is better.
    pub utility: f64,
}

/// What the robot should do next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Decision {
    /// Drive to this candidate's goal.
    Goal(Candidate),
    /// Drive back to a place visited long ago, to close a loop (see
    /// [`Explorer::decide_with_history`]). The candidate's `gain_m2` is zero.
    Revisit(Candidate),
    /// No reachable frontier with enough gain is left.
    Done,
}

/// Chooses exploration goals, keeping the current one unless another is
/// clearly better.
#[derive(Clone, Debug, PartialEq)]
pub struct Explorer {
    config: ExplorerConfig,
    current: Option<Candidate>,
    /// Reachability from the robot at the last decision.
    reach: Option<ReachMap>,
    revisit: Option<RevisitConfig>,
    /// The revisit goal being driven to.
    current_revisit: Option<Candidate>,
    /// Revisit goals reached without a loop closure since the open-loop
    /// distance last fell; not tried again until it does.
    tried: Vec<(f64, f64)>,
    last_open_loop_m: f64,
}

/// When and where [`Explorer::decide_with_history`] sends the robot back to
/// close a loop.
///
/// Odometry and scan-matching error grow with the distance driven since the
/// last loop closure, and a closure is only accepted while the error is still
/// small (a match far from the prediction is rejected as an outlier). So the
/// robot goes back to a place it saw long ago once it has driven
/// `open_loop_m` without a closure, instead of waiting for exploration to
/// bring it back by chance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RevisitConfig {
    /// Distance driven since the last loop closure that triggers a revisit.
    pub open_loop_m: f64,
    /// A visited place qualifies only if it lies at least this far back along
    /// the trajectory (closer places cannot close a loop).
    pub min_loop_m: f64,
    /// Places further than this by path from the robot are not considered.
    pub max_detour_m: f64,
    /// A place within this distance of a revisit tried without a closure is
    /// skipped.
    pub tried_radius_m: f64,
    /// After this many revisits in a row without a loop closure, the robot
    /// stops revisiting until one closes: where the estimator cannot close a
    /// loop (a featureless corridor), going back only costs driving.
    pub max_tries: usize,
    /// With [`Explorer::decide_with_graph`]: how much a loop closure is
    /// worth as a constraint, in metres of odometry (a closure pins two
    /// poses about as well as this much driving would).
    pub loop_closure_m: f64,
}

/// Trajectory length merged into one node when computing effective
/// resistance.
const RESISTANCE_STEP_M: f64 = 0.5;

impl Default for RevisitConfig {
    fn default() -> Self {
        Self {
            open_loop_m: 15.0,
            min_loop_m: 6.0,
            max_detour_m: 15.0,
            tried_radius_m: 1.5,
            max_tries: 3,
            loop_closure_m: 0.5,
        }
    }
}

impl Explorer {
    /// Creates an explorer with no current goal.
    pub fn new(config: ExplorerConfig) -> Self {
        Self {
            config,
            current: None,
            reach: None,
            revisit: None,
            current_revisit: None,
            tried: Vec::new(),
            last_open_loop_m: 0.0,
        }
    }

    /// The settings.
    pub fn config(&self) -> &ExplorerConfig {
        &self.config
    }

    /// The goal chosen by the last [`Explorer::decide`], if any.
    pub fn current(&self) -> Option<&Candidate> {
        self.current.as_ref()
    }

    /// Forgets the current goal (for example once it is reached or its path
    /// is blocked), so the next decision starts afresh. A revisit goal being
    /// cleared counts as tried: it is not chosen again until a loop closes.
    pub fn clear_goal(&mut self) {
        self.current = None;
        if let Some(revisit) = self.current_revisit.take() {
            self.tried.push((revisit.goal.x_m, revisit.goal.y_m));
        }
    }

    /// Enables revisits for [`Explorer::decide_with_history`].
    pub fn with_revisits(mut self, config: RevisitConfig) -> Self {
        self.revisit = Some(config);
        self
    }

    /// Like [`Explorer::decide`], but goes back to close a loop once the
    /// robot has driven [`RevisitConfig::open_loop_m`] since the last
    /// closure.
    ///
    /// `history` is the trajectory so far, oldest first, in the map frame
    /// (for `rne_slam::Slam2d`, the pose graph's nodes); `open_loop_m` is the
    /// distance driven since the last loop closure, which the caller resets
    /// when one is accepted. Without [`Explorer::with_revisits`] this is
    /// [`Explorer::decide`].
    pub fn decide_with_history(
        &mut self,
        grid: &OccupancyGrid,
        robot: Pose2d,
        history: &[Pose2d],
        open_loop_m: f64,
    ) -> Result<Decision, GridError> {
        self.decide_with_graph(grid, robot, history, &[], open_loop_m)
    }

    /// Like [`Explorer::decide_with_history`], with the loop closures
    /// already in the pose graph (`(from, to)` indices into `history`).
    ///
    /// A revisit is then scored by the graph's effective resistance between
    /// the place and the robot instead of the trajectory length between them
    /// (see [`effective_resistance_to_end`]): the D-optimal choice. A place
    /// already tied to the robot by earlier closures has a short effective
    /// loop, however far back along the trajectory it lies, and closing it
    /// again tells the graph little. With no closures the two measures agree.
    pub fn decide_with_graph(
        &mut self,
        grid: &OccupancyGrid,
        robot: Pose2d,
        history: &[Pose2d],
        loops: &[(usize, usize)],
        open_loop_m: f64,
    ) -> Result<Decision, GridError> {
        let (candidates, reach) = self.score(grid, robot)?;
        self.reach = reach;
        if let Some(config) = self.revisit {
            if open_loop_m < self.last_open_loop_m {
                // A loop closed since the last decision.
                self.tried.clear();
                self.current_revisit = None;
            }
            self.last_open_loop_m = open_loop_m;
            if open_loop_m >= config.open_loop_m && self.tried.len() < config.max_tries {
                if let Some(target) = self.revisit_target(grid, history, loops, &config) {
                    self.current_revisit = Some(target);
                    return Ok(Decision::Revisit(target));
                }
            } else {
                self.current_revisit = None;
            }
        }
        Ok(self.choose(candidates))
    }

    /// The visited place to go back to: far enough back (its loop at least
    /// `min_loop_m` long), reachable within the detour, not tried. Among
    /// those, the one that closes the longest loop for its detour: loop
    /// length minus the path there. Correcting drift needs a loop around it,
    /// and going back down the corridor just driven closes a short loop that
    /// corrects little. The loop length is the trajectory length between the
    /// place and the robot, or with `loops`, the graph's effective
    /// resistance between them.
    fn revisit_target(
        &self,
        grid: &OccupancyGrid,
        history: &[Pose2d],
        loops: &[(usize, usize)],
        config: &RevisitConfig,
    ) -> Option<Candidate> {
        if let Some(current) = self.current_revisit {
            let cell = current.goal_cell;
            if let Some(path_m) = self.reach.as_ref().and_then(|r| r.distance_m(cell)) {
                return Some(Candidate { path_m, ..current });
            }
        }
        let reach = self.reach.as_ref()?;
        let behind = if loops.is_empty() {
            // Distance along the trajectory from each pose to its end.
            let mut behind = vec![0.0; history.len()];
            for i in (0..history.len().saturating_sub(1)).rev() {
                let (a, b) = (history[i], history[i + 1]);
                behind[i] = behind[i + 1] + (b.x_m - a.x_m).hypot(b.y_m - a.y_m);
            }
            behind
        } else {
            effective_resistance_to_end(history, loops, config.loop_closure_m, RESISTANCE_STEP_M)
        };
        history
            .iter()
            .zip(&behind)
            .filter(|(_, along)| **along >= config.min_loop_m)
            .filter(|(pose, _)| {
                !self
                    .tried
                    .iter()
                    .any(|(x, y)| (pose.x_m - x).hypot(pose.y_m - y) < config.tried_radius_m)
            })
            .filter_map(|(pose, along)| {
                let cell = grid.world_to_grid(Vec3::new(pose.x_m, pose.y_m, 0.0))?;
                let path_m = reach.distance_m(cell)?;
                (path_m <= config.max_detour_m && path_m > 0.0).then_some((
                    cell,
                    path_m,
                    pose,
                    along - path_m,
                ))
            })
            .max_by(|a, b| a.3.total_cmp(&b.3).then_with(|| b.0.cmp(&a.0)))
            .map(|(cell, path_m, pose, utility)| {
                let centre = grid.grid_to_world(cell);
                Candidate {
                    goal: Pose2d::new(centre.x, centre.y, pose.yaw_rad),
                    goal_cell: cell,
                    path_m,
                    gain_m2: 0.0,
                    frontier_cells: 0,
                    utility,
                }
            })
    }

    /// The path the last [`Explorer::decide`] found to `goal_cell`, as world
    /// cell centres from the robot's cell to the goal. It runs through the
    /// same cells the explorer counted as reachable, so it exists for every
    /// candidate that decision returned.
    pub fn path_to(&self, grid: &OccupancyGrid, goal_cell: GridCoord) -> Option<Vec<Vec3>> {
        let cells = self.reach.as_ref()?.path_to(goal_cell)?;
        Some(cells.into_iter().map(|c| grid.grid_to_world(c)).collect())
    }

    /// Every reachable frontier with enough gain, best first. Ties are broken
    /// by shorter path, then by goal cell.
    pub fn candidates(
        &self,
        grid: &OccupancyGrid,
        robot: Pose2d,
    ) -> Result<Vec<Candidate>, GridError> {
        Ok(self.score(grid, robot)?.0)
    }

    fn score(
        &self,
        grid: &OccupancyGrid,
        robot: Pose2d,
    ) -> Result<(Vec<Candidate>, Option<ReachMap>), GridError> {
        self.score_with(grid, robot, None)
    }

    fn score_with(
        &self,
        grid: &OccupancyGrid,
        robot: Pose2d,
        camera: Option<(&dyn Localizability, &LocalizabilityConfig)>,
    ) -> Result<(Vec<Candidate>, Option<ReachMap>), GridError> {
        let costmap = Costmap::from_occupancy(grid, &self.config.costmap)?;
        let robot_m = Vec3::new(robot.x_m, robot.y_m, 0.0);
        let Some(reach) = ReachMap::compute(&costmap, robot_m, self.config.escape_radius_m) else {
            return Ok((Vec::new(), None));
        };
        let mut candidates = Vec::new();
        // Goals at viewpoints of frontiers the robot cannot reach: only
        // when no frontier it can reach is left.
        let mut seen_from_afar = Vec::new();
        for frontier in extract_frontiers(grid, &self.config.frontier) {
            // The reachable cluster cell nearest the centroid.
            let goal = frontier
                .cells
                .iter()
                .filter_map(|&cell| reach.distance_m(cell).map(|d| (cell, d)))
                .min_by(|a, b| {
                    let da = grid
                        .grid_to_world(a.0)
                        .distance_squared(frontier.centroid_m);
                    let db = grid
                        .grid_to_world(b.0)
                        .distance_squared(frontier.centroid_m);
                    da.total_cmp(&db).then_with(|| a.0.cmp(&b.0))
                });
            let utility_of = |gain_m2: f64, path_m: f64| match self.config.policy {
                ScorePolicy::NearestFrontier => -path_m,
                ScorePolicy::InformationGain { distance_weight } => {
                    gain_m2 - distance_weight * path_m
                }
            };
            // The frontier cell itself, if reachable and worth seeing.
            let on_frontier = goal.and_then(|(cell, path_m)| {
                let position = grid.grid_to_world(cell);
                let (dx, dy) = (position.x - robot.x_m, position.y - robot.y_m);
                let yaw = if dx == 0.0 && dy == 0.0 {
                    robot.yaw_rad
                } else {
                    dy.atan2(dx)
                };
                let pose = Pose2d::new(position.x, position.y, yaw);
                let gain_m2 = information_gain(grid, pose, &self.config.sensor);
                (gain_m2 >= self.config.min_gain_m2).then_some((cell, path_m, pose, gain_m2))
            });
            // A frontier the robot cannot drive to (seen through a doorway,
            // or along a wall) can still be seen from a viewpoint. A
            // viewpoint where the robot already is would be reached at once
            // and reveal no more than it sees now.
            let viewpoint = on_frontier.is_none();
            let best = on_frontier.or_else(|| {
                self.viewpoints(grid, &reach, frontier.centroid_m)
                    .into_iter()
                    .filter(|v| {
                        v.3 >= VIEWPOINT_GAIN_FACTOR * self.config.min_gain_m2
                            && v.1 >= MIN_VIEWPOINT_PATH_M
                    })
                    .max_by(|a, b| utility_of(a.3, a.1).total_cmp(&utility_of(b.3, b.1)))
            });
            let Some((cell, path_m, pose, gain_m2)) = best else {
                continue;
            };
            let mut utility = utility_of(gain_m2, path_m);
            if let Some((model, camera)) = camera {
                let route: Vec<Vec3> = reach
                    .path_to(cell)
                    .unwrap_or_default()
                    .into_iter()
                    .map(|c| grid.grid_to_world(c))
                    .collect();
                let blind_m = blind_length_m(&route, pose, model, camera);
                let metre = match self.config.policy {
                    ScorePolicy::NearestFrontier => 1.0,
                    ScorePolicy::InformationGain { distance_weight } => distance_weight,
                };
                utility -= camera.blind_weight * metre * blind_m;
            }
            let candidate = Candidate {
                goal: pose,
                goal_cell: cell,
                path_m,
                gain_m2,
                frontier_cells: frontier.len(),
                utility,
            };
            if viewpoint {
                seen_from_afar.push(candidate);
            } else {
                candidates.push(candidate);
            }
        }
        if candidates.is_empty() {
            candidates = seen_from_afar;
        }
        candidates.sort_by(compare_candidates);
        Ok((candidates, Some(reach)))
    }

    /// Chooses the next goal for a robot at `robot` on `grid`.
    ///
    /// The best candidate replaces the current goal only when its utility is
    /// higher by more than [`ExplorerConfig::switch_margin`]; otherwise the
    /// candidate nearest the current goal (within
    /// [`ExplorerConfig::hysteresis_radius_m`]) is kept.
    pub fn decide(&mut self, grid: &OccupancyGrid, robot: Pose2d) -> Result<Decision, GridError> {
        let (candidates, reach) = self.score(grid, robot)?;
        self.reach = reach;
        Ok(self.choose(candidates))
    }

    /// Like [`Explorer::decide`], keeping a camera localized: each
    /// frontier's utility is charged [`LocalizabilityConfig::blind_weight`]
    /// metres of driving (in the policy's distance units) for every metre of
    /// its route on which `model` scores below
    /// [`LocalizabilityConfig::min_score`], looking along the direction of
    /// travel (see [`blind_length_m`]). Of two routes into new space, the
    /// one past bare walls loses.
    pub fn decide_localizable(
        &mut self,
        grid: &OccupancyGrid,
        robot: Pose2d,
        model: &dyn Localizability,
        config: &LocalizabilityConfig,
    ) -> Result<Decision, GridError> {
        let (candidates, reach) = self.score_with(grid, robot, Some((model, config)))?;
        self.reach = reach;
        Ok(self.choose(candidates))
    }

    /// Reachable viewpoints of a frontier (see
    /// [`ExplorerConfig::viewpoint_standoff_m`]): cell, path length, pose
    /// facing the centroid, gain.
    fn viewpoints(
        &self,
        grid: &OccupancyGrid,
        reach: &ReachMap,
        centroid_m: Vec3,
    ) -> Vec<(GridCoord, f64, Pose2d, f64)> {
        const RING_M: f64 = 0.5;
        const BEARINGS: u32 = 16;
        let mut out = Vec::new();
        let mut radius = RING_M;
        while radius <= self.config.viewpoint_standoff_m + 1e-9 {
            for k in 0..BEARINGS {
                let bearing = std::f64::consts::TAU * f64::from(k) / f64::from(BEARINGS);
                let at = centroid_m + Vec3::new(bearing.cos(), bearing.sin(), 0.0) * radius;
                let Some(cell) = grid.world_to_grid(at) else {
                    continue;
                };
                let Some(path_m) = reach.distance_m(cell) else {
                    continue;
                };
                let position = grid.grid_to_world(cell);
                let yaw = (centroid_m.y - position.y).atan2(centroid_m.x - position.x);
                let pose = Pose2d::new(position.x, position.y, yaw);
                out.push((
                    cell,
                    path_m,
                    pose,
                    information_gain(grid, pose, &self.config.sensor),
                ));
            }
            radius += RING_M;
        }
        out
    }

    /// The frontier decision over scored candidates, with hysteresis.
    fn choose(&mut self, candidates: Vec<Candidate>) -> Decision {
        let Some(best) = candidates.first().copied() else {
            self.current = None;
            return Decision::Done;
        };
        let kept = self.current.and_then(|current| {
            let at = Vec3::new(current.goal.x_m, current.goal.y_m, 0.0);
            candidates
                .iter()
                .map(|c| (c, Vec3::new(c.goal.x_m, c.goal.y_m, 0.0).distance(at)))
                .filter(|(_, d)| *d <= self.config.hysteresis_radius_m)
                .min_by(|a, b| {
                    a.1.total_cmp(&b.1)
                        .then_with(|| a.0.goal_cell.cmp(&b.0.goal_cell))
                })
                .map(|(c, _)| *c)
        });
        let chosen = match kept {
            Some(kept) if best.utility <= kept.utility + self.config.switch_margin => kept,
            _ => best,
        };
        self.current = Some(chosen);
        Decision::Goal(chosen)
    }
}

fn compare_candidates(a: &Candidate, b: &Candidate) -> Ordering {
    b.utility
        .total_cmp(&a.utility)
        .then_with(|| a.path_m.total_cmp(&b.path_m))
        .then_with(|| a.goal_cell.cmp(&b.goal_cell))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::reach::tests::room_grid;

    fn config(policy: ScorePolicy) -> ExplorerConfig {
        ExplorerConfig {
            frontier: FrontierConfig {
                min_cluster_cells: 1,
            },
            sensor: SensorModel::lidar(6.0),
            costmap: CostmapConfig {
                inscribed_radius_m: 0.0,
                inflation_radius_m: 0.0,
                ..CostmapConfig::default()
            },
            policy,
            min_gain_m2: 0.5,
            switch_margin: 0.5,
            hysteresis_radius_m: 1.0,
            escape_radius_m: 0.0,
            viewpoint_standoff_m: 0.0,
        }
    }

    /// A room with two openings: near the robot, a gap in the bottom wall
    /// onto a dead end of two unknown cells; far from it, a doorway in the
    /// right wall onto a large unknown hall.
    fn two_doors() -> OccupancyGrid {
        room_grid(&[
            "#########################", // y = 11
            "#.........#??????????????", //
            "#.........#??????????????", //
            "#.........#??????????????", //
            "#.........???????????????", // y = 7
            "#.........???????????????", // y = 6
            "#.........#??????????????", //
            "#.........#??????????????", //
            "#.........#??????????????", // y = 3
            "#?#########??????????????", // y = 2
            "#?#######################", // y = 1
            "#########################", // y = 0
        ])
    }

    #[test]
    fn a_frontier_past_a_narrow_door_is_seen_from_a_viewpoint() {
        // The door is one cell wide, so with a 1 m inscribed radius the
        // robot cannot pass it; the space beyond is seen through it.
        let grid = room_grid(&[
            "#########??", //
            "#.......#??", //
            "#.......#??", //
            "#..........", // y = 3
            "#.......#??", //
            "#.......#??", //
            "#########??", // y = 0
        ]);
        let narrow = |standoff_m| ExplorerConfig {
            costmap: CostmapConfig {
                inscribed_radius_m: 1.0,
                inflation_radius_m: 1.0,
                ..CostmapConfig::default()
            },
            viewpoint_standoff_m: standoff_m,
            ..config(ScorePolicy::NearestFrontier)
        };
        let robot = Pose2d::new(3.5, 3.5, 0.0);
        assert_eq!(
            Explorer::new(narrow(0.0)).decide(&grid, robot).unwrap(),
            Decision::Done
        );
        let Decision::Goal(goal) = Explorer::new(narrow(4.0)).decide(&grid, robot).unwrap() else {
            panic!("a viewpoint goal");
        };
        // Inside the room, facing the door.
        assert!(goal.goal.x_m < 8.0, "{goal:?}");
        assert!(goal.goal.yaw_rad.cos() > 0.5, "{goal:?}");
    }

    #[test]
    fn closed_room_is_done() {
        let grid = room_grid(&[
            "#####", //
            "#...#", //
            "#####",
        ]);
        let mut explorer = Explorer::new(config(ScorePolicy::default()));
        assert_eq!(
            explorer.decide(&grid, Pose2d::new(2.5, 1.5, 0.0)).unwrap(),
            Decision::Done
        );
    }

    #[test]
    fn nearest_frontier_takes_the_dead_end_gain_takes_the_hall() {
        let grid = two_doors();
        let robot = Pose2d::new(2.5, 4.5, 0.0);

        let nearest = Explorer::new(config(ScorePolicy::NearestFrontier))
            .candidates(&grid, robot)
            .unwrap();
        assert_eq!(nearest.len(), 2);
        // The dead end below the room is closer.
        assert_eq!(nearest[0].goal_cell, GridCoord { x: 1, y: 3 });

        let gain = Explorer::new(config(ScorePolicy::InformationGain {
            distance_weight: 0.1,
        }))
        .candidates(&grid, robot)
        .unwrap();
        // The hall on the right opens far more unknown space.
        assert_eq!(gain[0].goal_cell.x, 9);
        assert!(gain[0].gain_m2 > gain[1].gain_m2);
    }

    /// Bare (unlocalizable) wherever x > 5.
    struct BareEast;
    impl Localizability for BareEast {
        fn at(&self, pose: Pose2d) -> f64 {
            if pose.x_m > 5.0 {
                0.0
            } else {
                1.0
            }
        }
    }

    #[test]
    fn a_camera_aware_explorer_avoids_the_blind_route() {
        // A corridor open at both ends; the robot a little east of centre,
        // so the nearest frontier is east, past the bare stretch.
        let grid = room_grid(&["#############", " ........... ", "#############"]);
        let robot = Pose2d::new(7.5, 1.5, 0.0);
        let mut plain = Explorer::new(config(ScorePolicy::NearestFrontier));
        let Decision::Goal(east) = plain.decide(&grid, robot).unwrap() else {
            panic!("expected a goal");
        };
        assert!(east.goal.x_m > 7.5, "{east:?}");
        let mut aware = Explorer::new(config(ScorePolicy::NearestFrontier));
        let Decision::Goal(west) = aware
            .decide_localizable(&grid, robot, &BareEast, &LocalizabilityConfig::default())
            .unwrap()
        else {
            panic!("expected a goal");
        };
        assert!(west.goal.x_m < 5.0, "{west:?}");
    }

    #[test]
    fn hysteresis_keeps_the_current_goal() {
        let grid = two_doors();
        let mut explorer = Explorer::new(ExplorerConfig {
            switch_margin: 1.0e6,
            ..config(ScorePolicy::NearestFrontier)
        });
        let Decision::Goal(first) = explorer.decide(&grid, Pose2d::new(2.5, 4.5, 0.0)).unwrap()
        else {
            panic!("expected a goal");
        };
        // From the far side of the room the hall is nearer, but the large
        // margin keeps the first goal.
        let Decision::Goal(second) = explorer.decide(&grid, Pose2d::new(8.5, 9.5, 0.0)).unwrap()
        else {
            panic!("expected a goal");
        };
        assert_eq!(first.goal_cell, second.goal_cell);

        explorer.clear_goal();
        let Decision::Goal(fresh) = explorer.decide(&grid, Pose2d::new(8.5, 9.5, 0.0)).unwrap()
        else {
            panic!("expected a goal");
        };
        assert_ne!(fresh.goal_cell, first.goal_cell);
    }

    /// A trajectory down the room and back up the other side, as the pose
    /// graph would hold it.
    fn history() -> Vec<Pose2d> {
        let mut poses = Vec::new();
        for i in 0..8 {
            poses.push(Pose2d::new(1.5 + i as f64, 8.5, 0.0));
        }
        for i in 0..8 {
            poses.push(Pose2d::new(8.5 - i as f64, 4.5, std::f64::consts::PI));
        }
        poses
    }

    fn revisiting() -> Explorer {
        Explorer::new(config(ScorePolicy::NearestFrontier)).with_revisits(RevisitConfig {
            open_loop_m: 10.0,
            min_loop_m: 6.0,
            max_detour_m: 8.0,
            tried_radius_m: 1.5,
            max_tries: 3,
            loop_closure_m: 0.5,
        })
    }

    #[test]
    fn revisits_only_after_driving_open_loop() {
        let grid = two_doors();
        let robot = Pose2d::new(1.5, 4.5, std::f64::consts::PI);
        let mut explorer = revisiting();
        // Below the open-loop distance: an ordinary frontier goal.
        assert!(matches!(
            explorer
                .decide_with_history(&grid, robot, &history(), 5.0)
                .unwrap(),
            Decision::Goal(_)
        ));
        // Above it: back to a place seen long ago, closing the longest loop
        // for the detour.
        let Decision::Revisit(target) = explorer
            .decide_with_history(&grid, robot, &history(), 12.0)
            .unwrap()
        else {
            panic!("expected a revisit");
        };
        assert_eq!(target.gain_m2, 0.0);
        assert!(target.path_m <= 8.0);
        // The recent half of the trajectory (y = 4.5) cannot close a loop.
        assert_eq!(target.goal_cell.y, 8);
    }

    #[test]
    fn a_closed_loop_leaves_nothing_worth_revisiting() {
        let grid = two_doors();
        let robot = Pose2d::new(5.5, 6.5, 0.0);
        // Without the graph's closures the row's start lies 15 m back.
        assert!(matches!(
            revisiting()
                .decide_with_graph(&grid, robot, &history(), &[], 12.0)
                .unwrap(),
            Decision::Revisit(_)
        ));
        // With the start already closed to the end, every place is tied to
        // the robot by at most about 4.5 m of graph: no loop of 6 m is left
        // to close, so the explorer explores instead.
        let decision = revisiting()
            .decide_with_graph(&grid, robot, &history(), &[(0, 15)], 12.0)
            .unwrap();
        assert!(matches!(decision, Decision::Goal(_)), "{decision:?}");
    }

    #[test]
    fn a_revisit_prefers_the_longest_loop_over_the_nearest_place() {
        let grid = two_doors();
        // Right below the middle of the old row: (5.5, 8.5) is 2 m away, but
        // the row's start (1.5, 8.5) closes a loop 4 m longer for 2.5 m more.
        let robot = Pose2d::new(5.5, 6.5, 0.0);
        let Decision::Revisit(target) = revisiting()
            .decide_with_history(&grid, robot, &history(), 12.0)
            .unwrap()
        else {
            panic!("expected a revisit");
        };
        assert_eq!((target.goal_cell.x, target.goal_cell.y), (1, 8));
    }

    #[test]
    fn a_revisit_without_closure_is_not_repeated_until_a_loop_closes() {
        let grid = two_doors();
        let robot = Pose2d::new(1.5, 4.5, std::f64::consts::PI);
        let mut explorer = revisiting();
        let Decision::Revisit(first) = explorer
            .decide_with_history(&grid, robot, &history(), 12.0)
            .unwrap()
        else {
            panic!("expected a revisit");
        };
        // Reached, but no loop closed: the open-loop distance kept growing.
        explorer.clear_goal();
        match explorer
            .decide_with_history(&grid, robot, &history(), 13.0)
            .unwrap()
        {
            Decision::Revisit(next) => {
                let d = (next.goal.x_m - first.goal.x_m).hypot(next.goal.y_m - first.goal.y_m);
                assert!(d >= 1.5, "went back to the same place");
            }
            Decision::Goal(_) => {}
            Decision::Done => panic!("frontiers are left"),
        }
        // A loop closes (the distance falls): the place may be chosen again.
        explorer.clear_goal();
        explorer
            .decide_with_history(&grid, robot, &history(), 0.0)
            .unwrap();
        let Decision::Revisit(again) = explorer
            .decide_with_history(&grid, robot, &history(), 12.0)
            .unwrap()
        else {
            panic!("expected a revisit");
        };
        assert_eq!(again.goal_cell, first.goal_cell);
    }

    #[test]
    fn revisiting_stops_after_max_tries_without_a_closure() {
        let grid = two_doors();
        let robot = Pose2d::new(1.5, 4.5, std::f64::consts::PI);
        let mut explorer =
            Explorer::new(config(ScorePolicy::NearestFrontier)).with_revisits(RevisitConfig {
                open_loop_m: 10.0,
                tried_radius_m: 0.5,
                max_tries: 2,
                ..RevisitConfig::default()
            });
        let mut open_loop_m = 12.0;
        for _ in 0..2 {
            let decision = explorer
                .decide_with_history(&grid, robot, &history(), open_loop_m)
                .unwrap();
            assert!(matches!(decision, Decision::Revisit(_)), "{decision:?}");
            explorer.clear_goal();
            open_loop_m += 1.0;
        }
        // Two fruitless revisits: back to exploring, until a loop closes.
        let decision = explorer
            .decide_with_history(&grid, robot, &history(), open_loop_m)
            .unwrap();
        assert!(matches!(decision, Decision::Goal(_)), "{decision:?}");
        explorer.clear_goal();
        explorer
            .decide_with_history(&grid, robot, &history(), 0.0)
            .unwrap();
        explorer.clear_goal();
        let decision = explorer
            .decide_with_history(&grid, robot, &history(), 12.0)
            .unwrap();
        assert!(matches!(decision, Decision::Revisit(_)), "{decision:?}");
    }

    #[test]
    fn without_revisits_history_is_ignored() {
        let grid = two_doors();
        let robot = Pose2d::new(1.5, 4.5, std::f64::consts::PI);
        let mut plain = Explorer::new(config(ScorePolicy::NearestFrontier));
        let mut reference = Explorer::new(config(ScorePolicy::NearestFrontier));
        assert_eq!(
            plain
                .decide_with_history(&grid, robot, &history(), 100.0)
                .unwrap(),
            reference.decide(&grid, robot).unwrap()
        );
    }

    #[test]
    fn decisions_are_repeatable() {
        let grid = two_doors();
        let robot = Pose2d::new(4.5, 4.5, 0.3);
        let a = Explorer::new(config(ScorePolicy::default()))
            .candidates(&grid, robot)
            .unwrap();
        let b = Explorer::new(config(ScorePolicy::default()))
            .candidates(&grid, robot)
            .unwrap();
        assert_eq!(a, b);
    }
}
