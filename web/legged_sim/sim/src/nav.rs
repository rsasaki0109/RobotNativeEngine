//! Navigation from the robot's own sensors: the LiDAR, the legs and the IMU.
//!
//! The faces of the walls correct the odometry ([`crate::walls`]), the LiDAR's points build a map of the
//! ground's height, and `rne_nav` plans over it, around what is too high to step on.
//!
//! Everything is in the map's frame: level, with its origin on the ground below the body at the
//! start and x along its heading then. The robot does not know where in the world that is.

use crate::ground::{self, Known};
use crate::lidar::MOUNT_M;
use crate::movers::{Mover, Movers};
use crate::odometry::Odometry;
use crate::own::{Frame, ImuSample};
use crate::walls::Walls;
use rne_locomotion::Quadruped;
use rne_math::{Quat, Vec3};
use rne_nav::{
    integrate_scan, plan_path, Costmap, CostmapConfig, FrameId, GlobalPlannerConfig, GridCoord,
    LaserScan2d, OccupancyGrid, Path2d, PlanError, Pose2d, ScanIntegrationConfig, COST_LETHAL,
};
use rne_slam::{scan_points_2d, LikelihoodConfig, LikelihoodField, ScanMatchConfig, ScanMatcher};
use serde::Serialize;
use std::f32::consts::SQRT_2;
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
/// A cell is level if those beside it are no more than this higher or lower, in metres.
const LEVEL_M: f32 = 0.03;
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
/// Between walls, if there has been no way for so long, in seconds, it goes this near to them, in metres, and no faster
/// than so many m/s: the map blurs them by a cell, which may close a narrow way that it came through.
const TIGHT_AFTER_S: f64 = 1.0;
const TIGHT_M: f64 = 0.22;
const TIGHT_M_S: f64 = 0.25;
/// Over steps higher than this it goes no faster than so many m/s.
const CAREFUL_STEP_M: f32 = 0.06;
const CAREFUL_M_S: f64 = 0.4;
/// Where walls stand in fewer than this share of all directions, it goes by the ground instead.
const WALLED: f64 = 0.25;
/// It takes so many in a row to be elsewhere than where it started, in the open or between walls: as it
/// falls over in a room, it hardly sees the walls either, and the sides of a gully look like some.
const OPEN_LOOKS: u32 = 10;
/// Steepest slope it takes in the open (rise over run), from which slope on it rather goes elsewhere,
/// and what the steepest costs, of 253. The slope is that over so many cells each way.
const STEEPEST: f32 = 0.43;
const GENTLE: f32 = 0.14;
const SLOPE_COST: f32 = 90.0;
const SLOPE_WAY: usize = 4;
/// Rays tell this far off, in metres, how high ground not seen can be at most.
const OVER_RANGE_M: f64 = 2.5;
/// Such ground is a drop if it lies steeper below the ground seen within so many cells, by at
/// least so much, in metres.
const DROP_WAY: usize = 8;
const DROP_M: f32 = 0.1;
/// Between two places seen up to so many cells apart, the ground is taken to be as steep as the way
/// from one to the other: going down, it does not see the ground right ahead of its feet.
const GAP_WAY: usize = 40;
/// In the open it plans this often, and goes no faster than so many m/s where the ground this far
/// ahead of its middle, in metres, is neither seen nor known from both sides.
const PLAN_OPEN_S: f64 = 0.4;
const BLIND_M_S: f64 = 0.2;
const BLIND_M: [f64; 2] = [0.3, 0.8];
/// The most it goes in the open, and on and near a slope there, in m/s.
const OPEN_M_S: f64 = 0.7;
const SLOPE_M_S: f64 = 0.5;
/// Of a rise in the open, so many standard deviations of the heights may be noise.
const DOUBT: f32 = 1.5;
const PLAN_S: f64 = 1.0;
/// The body's middle rather keeps this far from small things it was told of, or this far, in metres, and
/// what that costs, of 253.
const AVOID_M: f64 = 0.38;
const AVOID_ROOM_M: f64 = 0.55;
const AVOID_COST: [u8; 2] = [230, 90];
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
/// If there is still no way after so long, it takes ground in the open that it has not seen to be a drop
/// only where it must be one.
const LAST_WAY_S: f64 = 2.0;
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
/// What is so high above the floor it stands on is a wall or someone, in metres.
const UPRIGHT_M: [f64; 2] = [0.7, 1.3];
/// Half the body's length and width; it keeps so far off anything upright, and looks so far ahead.
const BODY_HALF_M: [f64; 2] = [0.36, 0.17];
const BESIDE_M: f64 = 0.05;
const SOON_S: f64 = 0.5;
/// What came this near at so many m/s may still stand there for so long, close by a wall it cannot be told from.
const MET_M: f64 = 2.0;
const MET_M_S: f64 = 0.1;
const MET_S: f64 = 10.0;
/// It needs room so far behind it to step back from someone, in metres.
const STEP_BACK_M: f64 = 0.25;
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
/// Where there are no walls, it first turns to where it looked before the fall, to so near, in
/// radians: the LiDAR looks ahead, and the ground behind it may be new to it.
const TURNED_BACK_RAD: f64 = 0.2;
/// But if the IMU tells to about this, in metres, where it slid, it walks on at once: it falls
/// easily as it turns on uneven ground, and sees enough on its way.
const SURE_M: f64 = 0.5;
/// Where it knows less than this share of the ground again, it looks all around.
const KNOWS_AGAIN: f64 = 0.4;
/// And less than this tells nothing, unless it is no further than it may have slid.
const KNOWS_LITTLE: f64 = 0.15;
/// It looks for its place no longer than this.
const MOST_LOST_S: f64 = 20.0;
/// In the open, going slower than this it turns on the spot. How fast it goes back there, per metre
/// away and at most.
const ON_THE_SPOT_M_S: f64 = 0.03;
const KEEP_PER_S: f64 = 2.0;
const KEEP_M_S: f64 = 0.2;
/// What stands this near is in the way of its legs as it turns, if it is so much higher or lower
/// than the ground under it and not over its head, in metres.
const TURNS_M: [f64; 2] = [0.15, 0.6];
const TRIPS_M: f64 = 0.12;
const OVERHEAD_M: f64 = 0.6;
/// It is on an edge if it leans more than this, in radians, to where the ground so far away is so
/// much deeper than its feet, in metres. If it is so much higher there, that is not the way down.
const EDGE_RAD: f64 = 0.1;
const EDGE_M: [f64; 2] = [0.7, 2.2];
const DEEP_M: f64 = 0.25;
/// Then it goes there in such steps, and turns only so fast while it is further than this away.
const MAKE_ROOM_M: f64 = 0.15;
const MAKES_ROOM_M: f64 = 0.1;
const MAKES_ROOM_TURN: f64 = 0.3;
/// In the house it makes room no longer than this after a fall, in seconds.
const MAKE_ROOM_S: f64 = 3.0;
/// Then it looks again every so often, until it was right so many times, or has looked so often at
/// ground it knew: it may come back to that only at the end of a round.
const LOOK_BACK_S: f64 = 3.0;
const SURE: u32 = 3;
const MOST_LOOKS: u32 = 8;
/// It was wrong if it fits so far away, in metres, so much better.
const ELSEWHERE_M: f64 = 0.15;
const BETTER: f64 = 0.8;
/// Leaning further than the second of these, in radians, it goes straight down, so fast, until it
/// leans less than the first. To look around after a fall it goes where it leans less than that at once.
const LEANS_RAD: [f64; 2] = [0.2, 0.44];
const DOWN_M_S: f64 = 0.3;
/// A step so high on the map is the side of a thing that stands there, in metres.
const SIDE_STEP_M: f32 = 0.25;
/// How far around the place that the IMU tells after a fall it searches, in metres, and around the
/// heading, in radians, and in what steps. The gyro knows how it turned to a degree or two.
const SEARCH: [[f64; 2]; 2] = [[2.0, 0.2], [0.2, 0.05]];
/// It looks closer at so many of the best places, this far apart, in metres: walls look alike.
const PLACES: usize = 12;
const APART_M: f64 = 0.35;
/// It cannot see through a wall that it knows. If it did there, that counts so many times as much as
/// that what it sees fits its walls.
const SEES_THROUGH: f64 = 6.0;
/// It looks for such a wall no nearer to itself and to what it sees than this, in metres.
const THROUGH_M: f64 = 0.35;
/// What it costs to be as far from there as it may have slid; twice as far costs four times as much.
const SLID: f64 = 0.05;
/// Leaning further than this (its cosine), it is about to fall, slides, and maps nothing.
const TIPS_COS: f64 = 0.92;
/// Once it stands again it maps the ground anew this near, in metres.
const ANEW_M: f64 = 1.5;
/// It goes back to the map from before it fell, which it keeps for that this often, in seconds: it is
/// between once and twice as old, and what it mapped as it slid is not on it.
const KEEP_MAP_S: f64 = 1.0;
/// The variance of the heights there from then on, until it sees them again, in m².
const UNSURE_M2: f32 = 1.0;
/// How high it stands then the map tells this far around it, up to so much higher or lower than it seemed,
/// all in metres: at the height at which it fits in most cells, to so much, and in no fewer than so many.
const LIFT_RANGE_M: f64 = 3.0;
const MOST_LIFT_M: f64 = 0.5;
const LIFT_FITS_M: f64 = 0.02;
const LEAST_GROUND: usize = 50;
/// The ground under its body, around its middle, in metres.
const UNDER_M: f64 = 0.25;

/// The floor around a table is seen this far around a place on it, in metres.
const TABLE_M: f64 = 1.0;
/// What takes no more cells than this is a small thing.
const SMALL_CELLS: usize = 6;
/// Ground so high above the floor is not floor, in metres.
const RAISED_M: f64 = 0.14;
/// To take something from a table, the body's middle is this far before it at least and at most, in
/// metres, tried in so many steps, from so many sides; and what the longest reach costs, in metres of way.
pub const REACH_M: [f64; 2] = [0.43, 0.58];
/// It stands so that a thing on the floor is so far ahead of the body's middle, and so far to one side, in metres:
/// straight ahead the arm would come against the robot's head on its way down there.
pub const FLOOR_AT_M: [f64; 2] = [0.41, 0.14];
const REACHES: u32 = 5;
const STAND_WAYS: u32 = 24;
const REACH_COST: f64 = 1.5;
/// And what it costs if none of the floor there has been seen: there may be more of the table.
const UNSEEN_COST: f64 = 4.0;
/// The body reaches so far ahead of its middle there, with room to sway, and so far to the sides.
const STAND_FRONT_M: f64 = 0.38;
/// Without the room to sway, for the map blurs the table's edge.
const STAND_CLOSE_M: f64 = 0.31;
const STAND_HALF_M: f64 = 0.2;
/// The last bit of the way, straight ahead, in metres: shorter if there is a wall behind it.
const BEHIND_M: [f64; 2] = [0.25, 0.10];
/// And the body reaches so far behind its middle.
const STAND_BACK_M: f64 = 0.33;

/// How to stand before a thing on a table, on the map.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stand {
    /// Where the thing is.
    pub at: [f64; 2],
    /// Which way the body faces.
    pub facing_rad: f64,
    /// How far before the thing its middle is, in metres.
    pub ahead_m: f64,
    /// How far to the left of straight ahead the thing is then, in metres.
    pub left_m: f64,
    /// How far behind that it comes from, straight ahead, in metres.
    pub behind_m: f64,
    /// How far ahead of its middle there is room, in metres.
    pub front_m: f64,
}

impl Stand {
    /// Where the body's middle is `back_m` before it gets there.
    pub fn body(&self, back_m: f64) -> Pose2d {
        let (sin, cos) = self.facing_rad.sin_cos();
        let away_m = self.ahead_m + back_m;
        Pose2d::new(
            self.at[0] - away_m * cos + self.left_m * sin,
            self.at[1] - away_m * sin - self.left_m * cos,
            self.facing_rad,
        )
    }

    /// From where it walks straight ahead.
    pub fn behind(&self) -> [f64; 2] {
        let at = self.body(self.behind_m);
        [at.x_m, at.y_m]
    }
}

/// How much higher than the points the map is in most cells, near `about_m`: `off_m` has the cell of every point
/// and how much higher the map is there. The faces of walls and steps, and what is no longer where it was, are
/// off by all sorts of heights, but the floors, the treads and a ramp by one.
fn most_agree_on(off_m: &[(usize, f64)], about_m: f64) -> Option<f64> {
    const PARTS: f64 = 100.0;
    // Every cell has one vote for each centimetre.
    let mut votes: Vec<(i32, usize)> = off_m
        .iter()
        .filter(|(_, off_m)| (off_m - about_m).abs() < MOST_LIFT_M)
        .map(|(cell, off_m)| ((off_m * PARTS).round() as i32, *cell))
        .collect();
    votes.sort_unstable();
    votes.dedup();
    let within = (LIFT_FITS_M * PARTS) as i32;
    let count = |part: i32| {
        let from = votes.partition_point(|vote| vote.0 < part - within);
        votes.partition_point(|vote| vote.0 <= part + within) - from
    };
    let parts = votes.first()?.0..=votes.last()?.0;
    let (most, part) = parts.map(|part| (count(part), part)).max()?;
    // Else it is only where most of what is no floor happens to be.
    let beside = count(part - 2 * within - 1).max(count(part + 2 * within + 1));
    if most < LEAST_GROUND || most < 2 * beside {
        return None;
    }
    let middle_m = f64::from(part) / PARTS;
    let (mut sum, mut n) = (0.0, 0);
    for (_, off_m) in off_m {
        if (off_m - middle_m).abs() <= LIFT_FITS_M {
            sum += off_m;
            n += 1;
        }
    }
    (n > 0).then(|| sum / f64::from(n))
}

/// Whether a robot that takes itself to be at `here`, and may have slid `slid_off_m` off, is at the
/// place found. The IMU knows how far it slid: what fits by a corner of the ground is no better,
/// unless it is no further off than that, and there is known ground at `here` to compare it with.
fn is_it(found: &ground::Found, here: Pose2d, slid_off_m: f64) -> bool {
    let away = here.inverse().compose(found.pose);
    let is_near = away.x_m.hypot(away.y_m) <= slid_off_m;
    found.known > KNOWS_LITTLE || is_near && found.off_m[1] < ground::MOST_OFF_M
}

/// How it looks closer at a place.
const REFINE: ScanMatchConfig = ScanMatchConfig {
    linear_window_m: 0.2,
    angular_window_rad: 0.06,
    levels: 6,
    linear_samples: 5,
    angular_samples: 5,
    min_valid_beams: 10,
    coarse_downsample_factor: 1,
};

/// Where a robot that takes itself to be at `near`, and may have slid `slid_off_m` off, is on the
/// `grid` of the walls, from the points of them in its `scan`.
fn find_by_walls(
    grid: &OccupancyGrid,
    scan: &[Vec3],
    near: Pose2d,
    slid_off_m: f64,
) -> Option<Pose2d> {
    let field = |sigma_m| {
        let config = LikelihoodConfig {
            sigma_m,
            ..LikelihoodConfig::default()
        };
        LikelihoodField::from_occupancy(grid, &config).ok()
    };
    let (wide, fine) = (field(0.2)?, field(0.1)?);
    let slid = |at: Pose2d| {
        let away_m = (at.x_m - near.x_m).hypot(at.y_m - near.y_m);
        SLID * (away_m / slid_off_m).powi(2)
    };
    let refine = ScanMatcher::new(REFINE);
    places(&wide, scan, near, slid)
        .into_iter()
        .filter_map(|at| refine.match_scan(&fine, scan, Pose2d::new(0.0, 0.0, 0.0), at))
        .map(|found| {
            let through = sees_through(grid, scan, found.pose);
            let fits = found.score - SEES_THROUGH * through - slid(found.pose);
            (fits, found.pose)
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, at)| at)
}

/// The places around `near` where the points of `scan` fit the `walls` best, less what being there
/// `costs`, some way apart.
fn places(
    walls: &LikelihoodField,
    scan: &[Vec3],
    near: Pose2d,
    costs: impl Fn(Pose2d) -> f64,
) -> Vec<Pose2d> {
    let [reach, step] = SEARCH;
    let [ways, turns] = std::array::from_fn(|i| (reach[i] / step[i]).round() as i32);
    let mut fits = Vec::new();
    for turn in -turns..=turns {
        for x in -ways..=ways {
            for y in -ways..=ways {
                let at = Pose2d::new(
                    near.x_m + f64::from(x) * step[0],
                    near.y_m + f64::from(y) * step[0],
                    near.yaw_rad + f64::from(turn) * step[1],
                );
                let sum: f64 = scan
                    .iter()
                    .map(|point| walls.score(at.transform_point(*point)))
                    .sum();
                fits.push((sum / scan.len().max(1) as f64 - costs(at), at));
            }
        }
    }
    fits.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut places: Vec<Pose2d> = Vec::new();
    for (_, at) in fits {
        let is_apart = |place: &Pose2d| (place.x_m - at.x_m).hypot(place.y_m - at.y_m) > APART_M;
        if places.len() < PLACES && places.iter().all(is_apart) {
            places.push(at);
        }
    }
    places
}

/// The share of the points of `scan` that lie behind a wall of the `grid`, seen from `at`.
fn sees_through(grid: &OccupancyGrid, scan: &[Vec3], at: Pose2d) -> f64 {
    let is_behind = |point: &&Vec3| {
        let range_m = point.length();
        let steps = ((range_m - 2.0 * THROUGH_M) / CELL_M).ceil().max(0.0) as usize;
        (0..steps).any(|step| {
            let share = (THROUGH_M + step as f64 * CELL_M) / range_m;
            grid.world_to_grid(at.transform_point(**point * share))
                .is_some_and(|cell| grid.is_occupied(cell))
        })
    };
    scan.iter().filter(is_behind).count() as f64 / scan.len().max(1) as f64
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
    /// The lowest ray that passed over it before it was seen, in metres; 0: none.
    over_m: f32,
    /// Whether it was seen before it was forgotten.
    was_seen: bool,
}

/// What it knew before a fall. Where it found itself may be wrong, so it looks again as it walks on.
#[derive(Clone, Debug)]
struct Before {
    cells: Vec<Cell>,
    /// What it has seen since it last looked, in the odometry's frame.
    seen: Vec<Vec3>,
    seen_s: f64,
    looks: u32,
    /// How often that was ground it knew.
    told: u32,
    /// How often it was where it took itself to be, since it last was not.
    agreed: u32,
}

/// The navigator.
pub struct Nav {
    odometry: Odometry,
    /// Its pose on the map at the last keyframe.
    placed: Pose2d,
    walls: Walls,
    /// The walls once more, as a grid to search its place on after a fall.
    grid: OccupancyGrid,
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
    /// Small things it rather does not walk over, on the map, and how far off each may be, in metres.
    avoided: Vec<([f64; 2], f64)>,
    /// [`Self::steps`] at the last plan.
    steps: Vec<f32>,
    /// [`Self::slopes`] at the last plan, in the open.
    slopes: Vec<f32>,
    plan_in_s: f64,
    no_way_s: f64,
    looked_again: bool,
    /// Whether it takes only what must be a drop to be one, see [`LAST_WAY_S`].
    last_way: bool,
    /// Least way left so far, and when that was.
    least: (f64, f64),
    detours: u32,
    /// How long it has waited for something to go, without getting nearer.
    waited_s: f64,
    movers: Movers,
    command: [f64; 3],
    /// Since when it stands after a fall and does not know where, in seconds.
    lost_s: Option<f64>,
    /// The odometry's heading when it last knew where it was.
    faced_rad: f64,
    /// How far it has turned to look all around since a fall, if it had to.
    round_rad: Option<f64>,
    /// Where it stands while it turns on the spot in the open, in the odometry's frame.
    turns_at: Option<Vec3>,
    /// In the house, how much longer it may make room after a fall before it goes on, in seconds.
    room_s: f64,
    /// In the house, its map as it was a while ago and before that, and when, in seconds.
    kept: [Option<(Vec<Cell>, f64)>; 2],
    /// Whether it fell in the house and has not mapped the ground near it anew since.
    fell: bool,
    /// In the open, until it is sure of its place again after a fall.
    before: Option<Before>,
    /// Whether it is on its way down from ground too steep.
    goes_down: bool,
    /// Whether it leaned too far to map anything during this frame.
    tips: bool,
    /// Whether there are too few walls around to go by.
    open: bool,
    /// In how many frames in a row there were too few.
    few_walls: u32,
    /// Whether there were few when it started, and how many looks in a row said otherwise since.
    started_open: bool,
    looks_elsewhere: u32,
    /// Points of the last whole frame, in the map's frame.
    shown: Vec<Vec3>,
    /// Points of the last frame as high as legs and bodies, and higher than any thing on a low table.
    upright: Vec<Vec3>,
    /// When something last moved near it.
    met_s: f64,
}

impl Nav {
    /// A robot standing with joint angles `q`, with nothing mapped.
    pub fn new(go2: &Quadruped, q: [f64; 12]) -> Self {
        Self {
            odometry: Odometry::new(go2, q),
            placed: origin(),
            walls: Walls::default(),
            grid: empty_grid(),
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
            avoided: Vec::new(),
            steps: Vec::new(),
            slopes: Vec::new(),
            plan_in_s: 0.0,
            no_way_s: 0.0,
            looked_again: false,
            last_way: false,
            least: (f64::INFINITY, 0.0),
            detours: 0,
            waited_s: 0.0,
            movers: Movers::default(),
            command: [0.0; 3],
            lost_s: None,
            faced_rad: 0.0,
            round_rad: None,
            turns_at: None,
            room_s: 0.0,
            kept: [None, None],
            fell: false,
            before: None,
            goes_down: false,
            tips: false,
            open: false,
            few_walls: 0,
            started_open: false,
            looks_elsewhere: 0,
            shown: Vec::new(),
            upright: Vec::new(),
            met_s: f64::NEG_INFINITY,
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
        self.last_way = false;
        self.least = (f64::INFINITY, self.time_s);
        self.detours = 0;
        self.waited_s = 0.0;
        self.command = [0.0; 3];
    }

    /// Until told otherwise it rather goes around these places on the map; the things may be so far off, in metres.
    pub fn set_avoided(&mut self, places: Vec<([f64; 2], f64)>) {
        self.avoided = places;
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
                if !self.open {
                    self.find_itself();
                } else if !self.find_itself_on_ground() {
                    self.keep_place();
                    return;
                }
            }
            if self.tips {
                self.gathered.clear();
                self.tips = false;
            }
            self.look_back();
            self.keep_map();
            self.take_frame();
            self.steer();
            if let Some(down) = self.way_down().filter(|_| self.state == State::Walking) {
                self.command = down;
            }
            self.keep_place();
        }
    }

    /// See [`Odometry::tumble`].
    pub fn tumble(&mut self, imu: &ImuSample) {
        self.odometry.tumble(imu);
    }

    /// See [`Odometry::throw`].
    pub fn throw(&mut self, from: Quat, to: Quat) {
        self.odometry.throw(from, to);
    }

    /// It stands again after a fall, somewhere near, with the map it had.
    pub fn stand_again(&mut self, attitude: Quat) {
        self.odometry.stand(attitude);
        if let Some(before) = self.before.take().filter(|before| before.looks == 0) {
            self.cells = before.cells;
        }
        self.lost_s = Some(0.0);
        self.round_rad = None;
        self.frame_s = 0.0;
        self.gathered.clear();
        self.tips = false;
        self.movers = Movers::default();
        self.path = None;
    }

    /// Finds its place on the map from the walls it has seen since it stands again.
    fn find_itself(&mut self) {
        self.lost_s = None;
        self.room_s = MAKE_ROOM_S;
        self.fell = true;
        self.looked_again = false;
        let Some((last, _)) = self.keyframe else {
            return;
        };
        let odometry = self.odometry.pose();
        let near = self.pose();
        let scan = scan_points_2d(&self.scan(&self.gathered, odometry), 180);
        let slid_off_m = self.odometry.slid_off_m();
        let Some(best) = find_by_walls(&self.grid, &scan, near, slid_off_m) else {
            return;
        };
        // The matcher goes on from its last frame by the odometry.
        self.placed = best.compose(odometry.inverse()).compose(last);
        let to_map = self.map_from_odometry();
        // Not walls: a point anywhere on them says something else.
        let steps = self.steps();
        let off_m: Vec<(usize, f64)> = self
            .gathered
            .iter()
            .filter_map(|point| {
                let at = to_map.transform_point(Vec3::new(point.x, point.y, 0.0));
                let near = (at.x - best.x_m).hypot(at.y - best.y_m) < LIFT_RANGE_M;
                let index = index(at).filter(|_| near)?;
                let cell = self.cells[index];
                let is_ground = cell.count >= 5 && f64::from(steps[index]) <= MAX_STEP_M;
                is_ground.then(|| (index, f64::from(cell.height_m) - point.z))
            })
            .collect();
        // Where it sees no floor that it knows, it stands on what was mapped there before.
        let on_floor = || {
            let feet_m = self.odometry.position_m.z - STANDING_M;
            let mut floor_m = Vec::new();
            self.for_cells([best.x_m, best.y_m], UNDER_M, |_, height_m| {
                floor_m.push(height_m);
            });
            floor_m.sort_unstable_by(f64::total_cmp);
            let middle_m = floor_m.get(floor_m.len() / 2)?;
            Some(middle_m - feet_m).filter(|lift_m| (lift_m - self.lift_m).abs() < MOST_LIFT_M)
        };
        if let Some(lift_m) = most_agree_on(&off_m, self.lift_m).or_else(on_floor) {
            self.lift_m = lift_m;
        }
        self.gathered.clear();
        // What it mapped here while it slid is not where it seemed: the next look counts, not that.
        // But it does not see the floor beside it, and would walk into a low box that it forgot.
        let [_, before] = std::mem::take(&mut self.kept);
        if let Some((before, _)) = before {
            self.restore_near(&before, ANEW_M);
        } else {
            self.doubt_near(ANEW_M);
        }
    }

    fn keep_map(&mut self) {
        let is_due = |(_, at_s): &(Vec<Cell>, f64)| self.time_s - at_s >= KEEP_MAP_S - 1.0e-9;
        if !self.open && self.kept[0].as_ref().is_none_or(is_due) {
            self.kept.swap(0, 1);
            let mut cells = self.kept[0].take().map_or_else(Vec::new, |kept| kept.0);
            cells.clone_from(&self.cells);
            self.kept[0] = Some((cells, self.time_s));
        }
    }

    /// Puts what it knew `before` this near, in metres, back on the map.
    fn restore_near(&mut self, before: &[Cell], near_m: f64) {
        let here = self.pose();
        let grid = empty_grid();
        for (index, cell) in self.cells.iter_mut().enumerate() {
            let at = grid.grid_to_world(coord(index));
            if (at.x - here.x_m).hypot(at.y - here.y_m) < near_m {
                *cell = before[index];
            }
        }
    }

    /// The next look at the ground this near, in metres, counts for all, and what it has there until then for a little.
    fn doubt_near(&mut self, near_m: f64) {
        let here = self.pose();
        let grid = empty_grid();
        for (index, cell) in self.cells.iter_mut().enumerate() {
            let at = grid.grid_to_world(coord(index));
            if cell.count > 0 && (at.x - here.x_m).hypot(at.y - here.y_m) < near_m {
                (cell.variance_m2, cell.count) = (UNSURE_M2, 2);
            }
        }
    }

    /// Forgets what it has not seen again since [`Nav::doubt_near`].
    fn forget_doubted(&mut self) {
        for cell in &mut self.cells {
            if cell.variance_m2 >= UNSURE_M2 {
                *cell = Cell {
                    was_seen: true,
                    ..Cell::default()
                };
            }
        }
    }

    /// Where there are no walls, the way straight down, without a turn, from ground steeper than it
    /// walks on: there it got by mistake, as after a fall. It feels that by its lean.
    fn way_down(&mut self) -> Option<[f64; 3]> {
        let up = self.odometry.attitude * Vec3::Z;
        let lean_rad = up.x.hypot(up.y).atan2(up.z);
        let turns_there = self.lost_s.is_some();
        let most_rad = LEANS_RAD[usize::from(!self.goes_down && !turns_there)];
        self.goes_down = self.open && lean_rad > most_rad;
        if !self.goes_down {
            return None;
        }
        let heading = Quat::from_rotation_z(-self.odometry.pose().yaw_rad);
        let down = Vec3::new(up.x, up.y, 0.0).normalize();
        // At the foot of a bank it may lean against it.
        if most_that_way(&self.ground_around(), down, |height_m| height_m > DEEP_M) {
            return None;
        }
        let down = heading * down * DOWN_M_S;
        Some([down.x, down.y, 0.0])
    }

    /// Turning on the spot it drifts, and beside a thing or on a bank it would trip or step over the
    /// edge. In the open it first makes room, and then goes back to where it began to turn. In the house
    /// it makes room after a fall only, before it goes on: its ways keep away from things otherwise.
    fn keep_place(&mut self) {
        let [ahead, left, turn] = self.command;
        if !self.open && self.room_s > 0.0 && self.state == State::Walking {
            self.room_s -= FRAME_S;
            if let Some(way) = self.way_to_room() {
                let way = Quat::from_rotation_z(-self.odometry.pose().yaw_rad) * way * KEEP_M_S;
                self.command = [way.x, way.y, 0.0];
            }
            return;
        }
        if !self.open || turn == 0.0 || ahead.hypot(left) > ON_THE_SPOT_M_S {
            self.turns_at = None;
            return;
        }
        let at = self.odometry.pose();
        let here = Vec3::new(at.x_m, at.y_m, 0.0);
        if let Some(way) = self.way_to_room() {
            self.turns_at = Some(here + way * MAKE_ROOM_M);
        }
        let back = *self.turns_at.get_or_insert(here) - here;
        if back.length() > MAKES_ROOM_M {
            self.command[2] *= MAKES_ROOM_TURN;
        }
        let back = (back * KEEP_PER_S).clamp_length_max(KEEP_M_S);
        let back = Quat::from_rotation_z(-at.yaw_rad) * back;
        (self.command[0], self.command[1]) = (back.x, back.y);
    }

    /// The ground around it, up to `EDGE_M` away, from its feet, along the odometry's axes: what it
    /// has seen since it stands after a fall, or its map.
    fn ground_around(&self) -> Vec<Vec3> {
        let at = self.odometry.position_m;
        let feet = Vec3::new(at.x, at.y, at.z - STANDING_M);
        let is_near = |to: &Vec3| to.x.hypot(to.y) < EDGE_M[1];
        if self.lost_s.is_some() {
            let around = self.gathered.iter().map(|point| *point - feet);
            return around.filter(is_near).collect();
        }
        let to_odometry = self.map_from_odometry().inverse();
        let here = self.pose();
        let grid = empty_grid();
        let reach = (EDGE_M[1] / CELL_M) as isize;
        let Some(middle) = grid.world_to_grid(Vec3::new(here.x_m, here.y_m, 0.0)) else {
            return Vec::new();
        };
        (-reach..=reach)
            .flat_map(|y| (-reach..=reach).map(move |x| (x, y)))
            .filter_map(|(x, y)| {
                let at = grid.grid_to_world(GridCoord {
                    x: middle.x + x,
                    y: middle.y + y,
                });
                let cell = self.cells[index(at)?];
                let at = to_odometry.transform_point(at);
                let height_m = f64::from(cell.height_m) - self.lift_m;
                (cell.count > 0).then(|| Vec3::new(at.x, at.y, height_m) - feet)
            })
            .filter(is_near)
            .collect()
    }

    /// Which way, in the odometry's frame, it has more room to turn, if it has too little here.
    fn way_to_room(&self) -> Option<Vec3> {
        let around = self.ground_around();
        let up = self.odometry.attitude * Vec3::Z;
        let down = Vec3::new(up.x, up.y, 0.0);
        // On the edge of a bank it leans to where the ground lies deep; at its foot it does not.
        if down.length().atan2(up.z) > EDGE_RAD {
            let down = down.normalize();
            if most_that_way(&around, down, |height_m| height_m < -DEEP_M) {
                return Some(-down);
            }
        }
        let mut away = Vec3::ZERO;
        let (mut near, mut stands) = (0, 0);
        for to in &around {
            let flat = Vec3::new(to.x, to.y, 0.0);
            let way_m = flat.length();
            if (TURNS_M[0]..TURNS_M[1]).contains(&way_m) {
                near += 1;
                // Above or below the ground it stands on.
                let off_m = to.z + up.dot(flat) / up.z;
                if off_m.abs() > TRIPS_M && off_m < OVERHEAD_M {
                    stands += 1;
                    away -= flat * ((TURNS_M[1] - way_m) / way_m);
                }
            }
        }
        let is_sure = stands >= 3 && 20 * stands > near && away.length() > 0.0;
        is_sure.then(|| away.normalize())
    }

    /// The same where there are no walls, by the shape of the ground. If it may have slid far, it
    /// turns to where it looked before the fall, as far as the gyro knows, and, where it knows
    /// little of the ground again, about once. Whether it is done.
    fn find_itself_on_ground(&mut self) -> bool {
        let odometry = self.odometry.pose();
        let turned_rad = crate::sim::wrap(odometry.yaw_rad - self.faced_rad);
        let in_time = self.lost_s.is_some_and(|lost_s| lost_s < MOST_LOST_S);
        let is_sure = self.odometry.slid_off_m() < SURE_M;
        self.command = [0.0; 3];
        if let Some(down) = self.way_down().filter(|_| in_time) {
            self.command = down;
            return false;
        }
        if let Some(round_rad) = &mut self.round_rad {
            *round_rad += turned_rad.max(0.0);
            self.faced_rad = odometry.yaw_rad;
            if *round_rad < TAU && in_time {
                self.command[2] = MAX_TURN_RAD_S;
                return false;
            }
        } else if !is_sure && turned_rad.abs() > TURNED_BACK_RAD && in_time {
            self.command[2] = (-2.0 * turned_rad).clamp(-MAX_TURN_RAD_S, MAX_TURN_RAD_S);
            return false;
        }
        let found = self.search(&self.gathered);
        let knows_again = found.is_some_and(|found| found.known > KNOWS_AGAIN);
        if !is_sure && !knows_again && self.round_rad.is_none() && in_time {
            self.round_rad = Some(0.0);
            return false;
        }
        self.lost_s = None;
        self.gathered.clear();
        self.before = Some(Before {
            cells: self.cells.clone(),
            seen: Vec::new(),
            seen_s: 0.0,
            looks: 0,
            told: 0,
            agreed: 0,
        });
        let slid_off_m = self.odometry.slid_off_m();
        if let Some(found) = found.filter(|found| is_it(found, self.pose(), slid_off_m)) {
            self.take_place(found);
        }
        true
    }

    /// Whether it is where it took itself to be since a fall: as it walks on it sees more of the
    /// ground it knew before. What it mapped from a wrong place it forgets.
    fn look_back(&mut self) {
        let Some(before) = &mut self.before else {
            return;
        };
        if self.tips || !self.open {
            return;
        }
        before.seen.extend(self.gathered.iter().step_by(2));
        before.seen_s += FRAME_S;
        if before.seen_s < LOOK_BACK_S - 1.0e-9 {
            return;
        }
        let Some(mut before) = self.before.take() else {
            return;
        };
        std::mem::swap(&mut self.cells, &mut before.cells);
        let found = self.search(&before.seen);
        let mut is_wrong = false;
        if let Some(found) = found.filter(|found| found.known > KNOWS_AGAIN) {
            before.told += 1;
            let away = self.pose().inverse().compose(found.pose);
            let away_m = away.x_m.hypot(away.y_m);
            let [off_m, here_m] = found.off_m;
            is_wrong = away_m > ELSEWHERE_M && off_m < BETTER * here_m;
            if is_wrong {
                self.take_place(found);
                self.path = None;
                self.plan_in_s = 0.0;
                before.agreed = 0;
            } else if away_m < ELSEWHERE_M {
                before.agreed += 1;
            }
        }
        if is_wrong {
            before.cells.clone_from(&self.cells);
        } else {
            std::mem::swap(&mut self.cells, &mut before.cells);
        }
        before.seen.clear();
        before.seen_s = 0.0;
        before.looks += 1;
        if before.agreed >= SURE {
            self.odometry.is_found();
        } else if before.told < MOST_LOOKS {
            self.before = Some(before);
        }
    }

    /// Where on the map it has seen `points`, of the odometry's frame.
    fn search(&self, points: &[Vec3]) -> Option<ground::Found> {
        let odometry = self.odometry.pose();
        let points: Vec<Vec3> = points
            .iter()
            .map(|point| {
                let own = odometry.inverse_transform_point(Vec3::new(point.x, point.y, 0.0));
                Vec3::new(own.x, own.y, point.z)
            })
            .collect();
        let height = |at| match self.known(at) {
            Some(ground) => Some(ground.height_m),
            None => {
                let cell = self.cells[index(at)?];
                (cell.count >= 5).then_some(f64::from(cell.height_m))
            }
        };
        let steps = self.steps();
        let is_side = |at| {
            let middle = index(at)?;
            (self.cells[middle].count >= 2).then(|| {
                [1, CELLS[0]].into_iter().any(|by| {
                    let around = [middle.saturating_sub(by), middle, middle + by];
                    around
                        .into_iter()
                        .any(|cell| steps.get(cell).is_some_and(|step| *step > SIDE_STEP_M))
                })
            })
        };
        let near = (self.pose(), self.odometry.slid_off_m());
        ground::find(&points, near, &height, &is_side)
    }

    /// Goes on from where it found itself.
    fn take_place(&mut self, found: ground::Found) {
        let ground::Found { pose, plane, .. } = found;
        self.placed = pose;
        self.keyframe = Some((self.odometry.pose(), self.time_s));
        self.odometry.lean(plane[1], plane[2]);
        self.lift_m = plane[0];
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

    /// How high above the floor around it the ground is `near_m` around a place: the top of a table, but not a small thing.
    pub fn raised_m(&self, at: [f64; 2], near_m: f64) -> Option<f64> {
        let floor = self.floor_around_m(at)?;
        let mut raised = Vec::new();
        self.for_cells(at, near_m, |_, height_m| {
            if height_m - floor > RAISED_M {
                raised.push(height_m - floor);
            }
        });
        // Most are of its top: some are of its sides, or of what stands on it.
        raised.sort_by(f64::total_cmp);
        (raised.len() > SMALL_CELLS).then(|| raised[raised.len() / 2])
    }

    /// The height of the lowest ground around a place, but for the odd cell.
    fn floor_around_m(&self, at: [f64; 2]) -> Option<f64> {
        let mut heights = Vec::new();
        self.for_cells(at, TABLE_M, |_, height_m| heights.push(height_m));
        heights.sort_by(f64::total_cmp);
        heights.get(heights.len() / 20).copied()
    }

    fn for_cells(&self, [x, y]: [f64; 2], within_m: f64, mut see: impl FnMut(Vec3, f64)) {
        let most = (within_m / CELL_M).ceil() as i32;
        for row in -most..=most {
            for column in -most..=most {
                let [by_x, by_y] = [column, row].map(|k| f64::from(k) * CELL_M);
                let away_m = by_x.hypot(by_y);
                let height_m = self.sure_height_m(Vec3::new(x + by_x, y + by_y, 0.0));
                if let Some(height_m) = height_m.filter(|_| away_m <= within_m) {
                    see(Vec3::new(by_x, by_y, 0.0), height_m);
                }
            }
        }
    }

    fn sure_height_m(&self, at: Vec3) -> Option<f64> {
        let cell = self.cells[index(at)?];
        (cell.count >= 2).then_some(f64::from(cell.height_m))
    }

    /// Where to stand so that the arm reaches what stands on a table at `at`, with room for the body there and on the
    /// last bit of the way, which is straight ahead: the nearest that needs no long reach.
    pub fn stand_by(&self, at: [f64; 2]) -> Option<Stand> {
        let floor = self.floor_around_m(at)?;
        let [far, near] = BEHIND_M;
        [
            (far, STAND_FRONT_M),
            (near, STAND_FRONT_M),
            (near, STAND_CLOSE_M),
        ]
        .into_iter()
        .find_map(|(behind_m, front_m)| self.stand_from(at, behind_m, front_m, floor))
    }

    /// The direction to the nearest ground that is no floor, up to `near_m` away.
    pub fn way_to_raised_rad(&self, at: [f64; 2], near_m: f64) -> Option<f64> {
        let floor = self.floor_around_m(at)?;
        let mut sum = Vec3::ZERO;
        self.for_cells(at, near_m, |off, height_m| {
            if height_m - floor > RAISED_M {
                // The nearest count most.
                sum += off / off.length().max(CELL_M).powi(5);
            }
        });
        (sum.length() > 0.0).then(|| sum.y.atan2(sum.x))
    }

    /// Where to stand so that the arm reaches what lies at `at` on the floor against something high, which is from there in
    /// the direction `facing_rad`: as nearly facing that as there is room.
    pub fn stand_facing(&self, at: [f64; 2], facing_rad: f64) -> Option<Stand> {
        const TURNS: [i32; 7] = [0, 1, -1, 2, -2, 3, -3];
        const TURN_RAD: f64 = 0.1;
        let floor = self.floor_around_m(at)?;
        let stand = |(behind_m, turn, side): (f64, i32, f64)| Stand {
            at,
            facing_rad: facing_rad + TURN_RAD * f64::from(turn),
            ahead_m: FLOOR_AT_M[0],
            left_m: side * FLOOR_AT_M[1],
            behind_m,
            front_m: STAND_CLOSE_M,
        };
        (BEHIND_M.into_iter())
            .flat_map(|behind_m| TURNS.map(|turn| (behind_m, turn)))
            .flat_map(|(behind_m, turn)| [1.0, -1.0].map(|side| (behind_m, turn, side)))
            .map(stand)
            .find(|stand| self.room(stand, floor).is_some())
    }

    fn stand_from(&self, at: [f64; 2], behind_m: f64, front_m: f64, floor: f64) -> Option<Stand> {
        let here = self.pose();
        let mut best: Option<(f64, Stand)> = None;
        for turn in 0..STAND_WAYS {
            let facing_rad = f64::from(turn) * TAU / f64::from(STAND_WAYS);
            for reach in 0..=REACHES {
                let share = f64::from(reach) / f64::from(REACHES);
                let ahead_m = REACH_M[0] + (REACH_M[1] - REACH_M[0]) * share;
                let stand = Stand {
                    at,
                    facing_rad,
                    ahead_m,
                    left_m: 0.0,
                    behind_m,
                    front_m,
                };
                let Some(unseen) = self.room(&stand, floor) else {
                    continue;
                };
                let behind = stand.body(behind_m);
                let way_m = (behind.x_m - here.x_m).hypot(behind.y_m - here.y_m);
                let cost = way_m + REACH_COST * share + UNSEEN_COST * unseen;
                if best.is_none_or(|(least, _)| cost < least) {
                    best = Some((cost, stand));
                }
            }
        }
        best.map(|(_, stand)| stand)
    }

    /// Whether, as far as the map tells, there is room for the body at `stand` and on the last bit of the way there.
    pub fn has_room(&self, stand: &Stand) -> bool {
        self.floor_around_m(stand.at)
            .is_some_and(|floor| self.room(stand, floor).is_some())
    }

    /// The share of the floor it needs that has not been seen; `None` if some of it is no floor.
    fn room(&self, stand: &Stand, floor: f64) -> Option<f64> {
        const ALONG: u32 = 16;
        const ACROSS: [f64; 5] = [-1.0, -0.5, 0.0, 0.5, 1.0];
        let middle = stand.body(0.0);
        let all_along_m = stand.front_m + stand.behind_m + STAND_BACK_M;
        let mut unseen = 0;
        for along in 0..=ALONG {
            let along = stand.front_m - all_along_m * f64::from(along) / f64::from(ALONG);
            for side in ACROSS {
                let at = Vec3::new(along, side * STAND_HALF_M, 0.0);
                match self.sure_height_m(middle.transform_point(at)) {
                    Some(height_m) if (height_m - floor).abs() < MAX_STEP_M => {}
                    Some(_) => return None,
                    None => unseen += 1,
                }
            }
        }
        Some(f64::from(unseen) / f64::from((ALONG + 1) * ACROSS.len() as u32))
    }

    /// A byte for each cell: 0 not seen, 255 too high to step on or too steep, else 100 and the height in cm.
    pub fn picture(&self) -> Vec<u8> {
        let steps = self.steps();
        let mut blocked = Self::blocked(&steps);
        if self.open {
            for (blocked, slope) in blocked.iter_mut().zip(self.slopes(&steps)) {
                *blocked |= slope > STEEPEST;
            }
        }
        let cells = self.cells.iter().zip(blocked);
        cells
            .map(|(cell, blocked)| match (cell.count, blocked) {
                (_, true) => 255,
                (0, _) => 0,
                _ => height_byte(f64::from(cell.height_m)),
            })
            .collect()
    }

    fn map_from_odometry(&self) -> Pose2d {
        match self.keyframe {
            Some((odometry, _)) => self.placed.compose(odometry.inverse()),
            None => Pose2d::new(0.0, 0.0, 0.0),
        }
    }

    /// Matches the walls and maps the ground with the points of the last [`FRAME_S`].
    fn take_frame(&mut self) {
        let mut points = std::mem::take(&mut self.gathered);
        let odometry = self.odometry.pose();
        self.faced_rad = odometry.yaw_rad;
        let moving = self.take_movers(&mut points);
        let due = self.keyframe.is_none_or(|(last, at_s)| {
            let moved = last.inverse().compose(odometry);
            moved.x_m.hypot(moved.y_m) > KEYFRAME_M
                || moved.yaw_rad.abs() > KEYFRAME_RAD
                || self.time_s - at_s > KEYFRAME_S
        });
        if due {
            let scan = self.scan(&points, odometry);
            // While it leans too far there are no points at all.
            if !points.is_empty() {
                self.few_walls = if is_open(&scan) {
                    self.few_walls + 1
                } else {
                    0
                };
                if self.keyframe.is_none() {
                    self.started_open = self.few_walls > 0;
                }
                self.looks_elsewhere = if (self.few_walls > 0) == self.started_open {
                    0
                } else {
                    self.looks_elsewhere + 1
                };
                self.open = self.started_open != (self.looks_elsewhere >= OPEN_LOOKS);
            }
            let here = self.map_from_odometry().compose(odometry);
            if self.open {
                self.placed = here;
                self.keyframe = Some((odometry, self.time_s));
            } else if self.few_walls == 0 {
                let seen = self.on_walls(&points, odometry);
                self.placed = self.walls.place(&seen, here).unwrap_or(here);
                self.walls.add(&seen, self.placed);
                let config = ScanIntegrationConfig::default();
                // It fails for numbers that are not finite only, and then there is nothing to add.
                let _ = integrate_scan(&mut self.grid, &scan, self.placed, &config);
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
        if self.open {
            self.lay_on_ground(&mut points);
        } else {
            self.level(&mut points);
        }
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
        if self.open {
            self.look_over(&points);
        }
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
        self.upright.clear();
        for (i, point) in points.iter().enumerate() {
            let flat = to_map.transform_point(Vec3::new(point.x, point.y, 0.0));
            let at = Vec3::new(flat.x, flat.y, point.z + self.lift_m);
            if (at.x - here.x_m).hypot(at.y - here.y_m) > MOVER_RANGE_M {
                continue;
            }
            if (UPRIGHT_M[0]..UPRIGHT_M[1]).contains(&(at.z - feet_m)) {
                self.upright.push(at);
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
        let path = self.path.as_ref();
        let in_way = |at: Vec3| {
            path.and_then(|path| path.point_at_distance(path.closest_point(at)?.arc_length_m))
                .is_some_and(|on| (Vec3::new(on.x, on.y, 0.0) - at).length() < MOVER_ROOM_M)
        };
        let moves = self.movers.see(&upright, in_way, self.time_s, FRAME_S);
        let here = Vec3::new(here.x_m, here.y_m, 0.0);
        if self
            .movers
            .around()
            .iter()
            .any(|mover| (mover.at - here).length() < MET_M && mover.velocity.length() > MET_M_S)
        {
            self.met_s = self.time_s;
        }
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
                    ..Cell::default()
                };
            }
        }
    }

    /// Those of the points that are on walls, from the body.
    fn on_walls(&self, points: &[Vec3], odometry: Pose2d) -> Vec<Vec3> {
        points
            .iter()
            .filter(|point| (WALL_BAND_M[0]..WALL_BAND_M[1]).contains(&(point.z + self.lift_m)))
            .map(|point| odometry.inverse_transform_point(Vec3::new(point.x, point.y, 0.0)))
            .collect()
    }

    /// The walls as a flat scan around the body.
    fn scan(&self, points: &[Vec3], odometry: Pose2d) -> LaserScan2d {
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
            let Some(index) = index(*point) else {
                continue;
            };
            let cell = self.cells[index];
            let off = f64::from(cell.height_m) - point.z;
            // The points on the side of a wall or a table are not as high as their cell: standing before one they would
            // take the height along with them, and the map after it.
            if cell.count < 5 || off.abs() > 0.05 || !self.is_level(index) {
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

    /// Whether what is mapped beside a cell is as high, as far as it is.
    fn is_level(&self, index: usize) -> bool {
        let columns = CELLS[0];
        let (row, column) = (index / columns, index % columns);
        let height_m = self.cells[index].height_m;
        (1..CELLS[1] - 1).contains(&row)
            && (1..columns - 1).contains(&column)
            && [index - 1, index + 1, index - columns, index + columns]
                .into_iter()
                .map(|beside| self.cells[beside])
                .all(|cell| cell.count == 0 || (cell.height_m - height_m).abs() < LEVEL_M)
    }

    /// Finds how far the odometry is off by the slopes of the ground, and lays a frame on it.
    fn lay_on_ground(&mut self, points: &mut [Vec3]) {
        let here = self.pose();
        let Some(shift) = ground::lay(points, here, &|at| self.known(at)) else {
            return;
        };
        for point in points.iter_mut() {
            *point = shift.apply(here, *point);
        }
        self.placed = shift.on_plane(here).compose(self.placed);
        self.lift_m += shift.plane[0];
    }

    /// The ground mapped at a place, where it is sure.
    fn known(&self, at: Vec3) -> Option<Known> {
        const WAY: usize = 2;
        let columns = CELLS[0];
        let index = index(at)?;
        let (row, column) = (index / columns, index % columns);
        if !(WAY..CELLS[1] - WAY).contains(&row) || !(WAY..columns - WAY).contains(&column) {
            return None;
        }
        let height = |index: usize| {
            let cell = self.cells[index];
            (cell.count >= 5).then_some(f64::from(cell.height_m))
        };
        let rise = |by: usize| {
            let step_m = height(index + WAY * by)? - height(index - WAY * by)?;
            Some(step_m / (2 * WAY) as f64 / CELL_M)
        };
        let rise = [rise(1)?, rise(columns)?];
        let origin = origin();
        let middle = |cell: usize| (cell as f64 + 0.5) * CELL_M;
        let off = [
            at.x - origin.x_m - middle(column),
            at.y - origin.y_m - middle(row),
        ];
        Some(Known {
            height_m: height(index)? + rise[0] * off[0] + rise[1] * off[1],
            rise,
        })
    }

    /// Takes down how low the rays to `points` passed over ground not seen yet.
    fn look_over(&mut self, points: &[Vec3]) {
        let pose = self.pose();
        let mount = self.odometry.attitude * MOUNT_M;
        let turn = Quat::from_rotation_z(pose.yaw_rad - self.odometry.pose().yaw_rad);
        let from =
            turn * mount + Vec3::new(pose.x_m, pose.y_m, self.odometry.position_m.z + self.lift_m);
        for point in points {
            let ray = *point - from;
            let way_m = ray.x.hypot(ray.y);
            if ray.z >= 0.0 || way_m < CELL_M {
                continue;
            }
            let step = ray * (CELL_M / way_m);
            let cells = (way_m.min(OVER_RANGE_M) / CELL_M) as usize;
            for k in 1..cells {
                let at = from + step * k as f64;
                let Some(cell) = index(at).map(|index| &mut self.cells[index]) else {
                    break;
                };
                if cell.count == 0 && (cell.over_m == 0.0 || (at.z as f32) < cell.over_m) {
                    cell.over_m = at.z as f32;
                }
            }
        }
    }

    /// How steep the ground is at every cell in the open (rise over run), 0 where that is not known;
    /// ground not seen counts where it can only be a drop.
    fn slopes(&self, steps: &[f32]) -> Vec<f32> {
        let columns = CELLS[0];
        let mut slopes = vec![0.0_f32; self.cells.len()];
        let seen = |index: usize| {
            let cell = self.cells[index];
            (cell.count >= 2).then_some(cell.height_m)
        };
        let cell_m = CELL_M as f32;
        // Unless it lies deeper than the feet, it may be the floor below a side that they stand at.
        let feet_m = self.odometry.position_m.z + self.lift_m - STANDING_M;
        let lies_deep_m = feet_m as f32 - DROP_M;
        for row in DROP_WAY..CELLS[1] - DROP_WAY {
            for column in DROP_WAY..columns - DROP_WAY {
                let index = row * columns + column;
                let cell = self.cells[index];
                if cell.count >= 2 {
                    let rise = |by: usize| match (
                        seen(index + SLOPE_WAY * by),
                        seen(index - SLOPE_WAY * by),
                    ) {
                        (Some(ahead), Some(behind)) => {
                            let doubt_m =
                                self.doubt_m(index + SLOPE_WAY * by, index - SLOPE_WAY * by);
                            ((ahead - behind).abs() - doubt_m).max(0.0)
                                / ((2 * SLOPE_WAY) as f32 * cell_m)
                        }
                        _ => 0.0,
                    };
                    slopes[index] = rise(1).hypot(rise(columns));
                } else if cell.count == 0
                    && cell.over_m != 0.0
                    && (!self.last_way || cell.over_m < lies_deep_m)
                {
                    for (by, length) in [
                        (1, 1.0),
                        (columns, 1.0),
                        (columns + 1, SQRT_2),
                        (columns - 1, SQRT_2),
                    ] {
                        for back in [true, false] {
                            let beside = (1..=DROP_WAY).find_map(|way| {
                                let other = if back {
                                    index - way * by
                                } else {
                                    index + way * by
                                };
                                seen(other).map(|height_m| (way, height_m))
                            });
                            let Some((way, height_m)) = beside else {
                                continue;
                            };
                            let drop_m = height_m - cell.over_m;
                            if drop_m > DROP_M {
                                let way_m = way as f32 * length * cell_m;
                                slopes[index] = slopes[index].max(drop_m / way_m);
                            }
                        }
                    }
                }
            }
        }
        // Across what is not seen. Behind a rock it says nothing of the ground.
        let end = |index: usize| seen(index).filter(|_| f64::from(steps[index]) <= MAX_STEP_M);
        for (by, length) in [
            (1, 1.0),
            (columns, 1.0),
            (columns + 1, SQRT_2),
            (columns - 1, SQRT_2),
        ] {
            for row in 1..CELLS[1] - 1 {
                for column in 1..columns - 1 {
                    let from = row * columns + column;
                    let Some(from_m) = end(from).filter(|_| self.cells[from + by].count == 0)
                    else {
                        continue;
                    };
                    let room = match by {
                        1 => columns - 1 - column,
                        _ if by == columns => CELLS[1] - 1 - row,
                        _ if by > columns => (columns - 1 - column).min(CELLS[1] - 1 - row),
                        _ => column.min(CELLS[1] - 1 - row),
                    };
                    let most = room.min(GAP_WAY);
                    let Some(gap) = (2..=most).find(|k| self.cells[from + k * by].count > 0) else {
                        continue;
                    };
                    let Some(to_m) = end(from + gap * by) else {
                        continue;
                    };
                    let step_m = (to_m - from_m).abs();
                    let slope = step_m / (gap as f32 * length * cell_m);
                    // Low steps are none of its business, but then the ground there is known.
                    let slope = if step_m > DROP_M { slope } else { 0.0 };
                    // Where it once saw the ground there was no hole to miss.
                    if (1..gap).any(|k| self.cells[from + k * by].was_seen) {
                        continue;
                    }
                    for k in 1..gap {
                        // Where rays passed as low as the lower end, the rise is elsewhere.
                        let over_m = self.cells[from + k * by].over_m;
                        let is_low = over_m != 0.0 && over_m < from_m.min(to_m) + DROP_M;
                        if self.last_way && is_low {
                            continue;
                        }
                        let between = &mut slopes[from + k * by];
                        *between = between.max(slope.max(f32::MIN_POSITIVE));
                    }
                }
            }
        }
        slopes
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
                        let step = ((there - here).abs() - self.doubt_m(index, other)).max(0.0);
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

    /// How much of the rise between two cells may be noise, in metres. Between walls it is not asked.
    fn doubt_m(&self, one: usize, other: usize) -> f32 {
        if !self.open {
            return 0.0;
        }
        DOUBT * (self.cells[one].variance_m2 + self.cells[other].variance_m2).sqrt()
    }

    /// Whether each cell is too high to step on, from [`Self::steps`].
    pub fn blocked(steps: &[f32]) -> Vec<bool> {
        let columns = CELLS[0];
        let high = |index: usize| f64::from(steps[index]) > MAX_STEP_M;
        let inside = columns + 1..steps.len() - columns - 1;
        (0..steps.len())
            .map(|index| {
                let is_sure = f64::from(steps[index]) > SURE_STEP_M;
                if !high(index) || is_sure || !inside.contains(&index) {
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
                *cell = Cell {
                    was_seen: cell.was_seen || cell.count > 0,
                    ..Cell::default()
                };
            }
        }
    }

    /// Plans a way to the goal, around what moves too if `around`.
    fn plan(&mut self, goal: Vec3, around: bool) -> Result<Path2d, PlanError> {
        let has_none = if self.open {
            self.looked_again && self.no_way_s >= LAST_WAY_S
        } else {
            self.no_way_s >= TIGHT_AFTER_S
        };
        let tries_last = self.last_way || has_none;
        self.last_way = false;
        let found = self.plan_on_map(goal, around);
        if found.is_ok() || !tries_last {
            return found;
        }
        self.last_way = true;
        self.plan_on_map(goal, around)
    }

    /// The same on the map as it takes it now.
    fn plan_on_map(&mut self, goal: Vec3, around: bool) -> Result<Path2d, PlanError> {
        let steps = self.steps();
        let mut blocked = Self::blocked(&steps);
        let slopes = if self.open {
            self.slopes(&steps)
        } else {
            Vec::new()
        };
        for (blocked, slope) in blocked.iter_mut().zip(&slopes) {
            *blocked |= *slope > STEEPEST;
        }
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
            inscribed_radius_m: if self.last_way && !self.open {
                TIGHT_M
            } else {
                CLEAR_M
            },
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
            if let Some(slope) = slopes.get(index).filter(|slope| **slope > GENTLE) {
                let cost = SLOPE_COST * (slope - GENTLE) / (STEEPEST - GENTLE);
                if f32::from(costmap.cost_at(cell).unwrap_or(COST_LETHAL)) < cost {
                    costmap.apply_cost(cell, cost as u8);
                }
            }
        }
        if around {
            self.keep_off(&mut costmap);
        }
        for ([x, y], off_m) in &self.avoided {
            let at = Vec3::new(*x, *y, 0.0);
            raise_around(&mut costmap, at, AVOID_ROOM_M + off_m, |away_m| {
                if away_m < AVOID_M + off_m {
                    AVOID_COST[0]
                } else {
                    AVOID_COST[1]
                }
            });
        }
        let here = self.pose();
        let here = Vec3::new(here.x_m, here.y_m, 0.0);
        // Rather not behind a wall that it stands beside: nowhere on the way there does it go up so much.
        let is_clear = |to: Vec3| {
            let parts = ((to - here).length() / (0.5 * CELL_M)).ceil().max(1.0);
            let mut heights_m = (0..=parts as usize).filter_map(|part| {
                let cell = self.cells[index(here + (to - here) * (part as f64 / parts))?];
                (cell.count > 0).then_some(f64::from(cell.height_m))
            });
            let mut last_m = f64::INFINITY;
            heights_m
                .all(|height_m| height_m - std::mem::replace(&mut last_m, height_m) < MAX_STEP_M)
        };
        let start = nearest_free(&costmap, here, GET_OUT_M, is_clear)
            .or_else(|| nearest_free(&costmap, here, GET_OUT_M, |_| true))
            .ok_or(PlanError::StartBlocked)?;
        let goal = nearest_free(&costmap, goal, NUDGE_M, |_| true).ok_or(PlanError::GoalBlocked)?;
        let config = GlobalPlannerConfig {
            cost_weight: 3.0,
            ..GlobalPlannerConfig::default()
        };
        self.steps = steps;
        self.slopes = slopes;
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
        highest(&self.steps, path, along_m)
    }

    /// The steepest slope there, in the open.
    fn steepest(&self, path: &Path2d, along_m: f64) -> f32 {
        highest(&self.slopes, path, along_m)
    }

    /// Whether nothing tells how the ground is a little further along the path.
    fn is_blind(&self, path: &Path2d, along_m: f64) -> bool {
        let parts = ((BLIND_M[1] - BLIND_M[0]) / CELL_M) as usize;
        self.open
            && (0..=parts)
                .filter_map(|k| path.point_at_distance(along_m + BLIND_M[0] + k as f64 * CELL_M))
                .filter_map(index)
                .any(|index| {
                    let is_known = self.slopes.get(index).is_some_and(|slope| *slope > 0.0);
                    self.cells[index].count == 0 && !is_known
                })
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
        self.gets_near(self.movers.around().iter(), |here, ahead_s| {
            let at = path.point_at_distance(along_m + speed_m_s * ahead_s);
            at.map_or(here, |at| Vec3::new(at.x, at.y, 0.0))
        })
    }

    /// Whether walking on at so many m/s ahead and to the left would bring it too near to something that moves, or to
    /// someone who has stopped.
    pub fn walks_into(&self, [ahead_m_s, left_m_s]: [f64; 2]) -> bool {
        let (sin, cos) = self.pose().yaw_rad.sin_cos();
        let speed = Vec3::new(
            cos * ahead_m_s - sin * left_m_s,
            sin * ahead_m_s + cos * left_m_s,
            0.0,
        );
        self.comes_against([ahead_m_s, left_m_s])
            || self.gets_near(self.movers.and_standing(), |here, ahead_s| {
                here + speed * ahead_s
            })
    }

    /// Whether the body, walking ahead, would soon come against something upright before it or its sides: someone it has
    /// just met may stand there by a wall and not be told from it. With nobody met, it walks close by walls.
    pub fn comes_against(&self, command_m_s: [f64; 2]) -> bool {
        if self.time_s - self.met_s > MET_S {
            return false;
        }
        let from_body = self.pose().inverse();
        self.upright.iter().any(|point| {
            let at = from_body.transform_point(Vec3::new(point.x, point.y, 0.0));
            let at = [at.x, at.y];
            let within = |moved_s: f64| {
                (0..2).all(|i| (at[i] - command_m_s[i] * moved_s).abs() < BODY_HALF_M[i] + BESIDE_M)
            };
            command_m_s[0] > 0.0 && at[0] > 0.0 && (within(0.5 * SOON_S) || within(SOON_S))
        })
    }

    /// How far away the nearest of them is, in metres.
    pub fn nearest_mover_m(&self) -> f64 {
        let here = self.pose();
        let here = Vec3::new(here.x_m, here.y_m, 0.0);
        let away = |mover: &Mover| (mover.at - here).length();
        self.movers
            .and_standing()
            .map(away)
            .fold(f64::INFINITY, f64::min)
    }

    /// Whether it may step back at `speed_m_s`: nobody is there, and as far as the map tells there is room.
    pub fn may_step_back(&self, speed_m_s: f64) -> bool {
        let here = self.pose();
        let (sin, cos) = here.yaw_rad.sin_cos();
        let ahead_m = REACH_M[0];
        let stand = Stand {
            at: [here.x_m + ahead_m * cos, here.y_m + ahead_m * sin],
            facing_rad: here.yaw_rad,
            ahead_m,
            left_m: 0.0,
            behind_m: STEP_BACK_M,
            front_m: 0.0,
        };
        let floor = self.height_m(Vec3::new(here.x_m, here.y_m, 0.0));
        floor.is_some_and(|floor| self.room(&stand, floor).is_some())
            && !self.walks_into([-speed_m_s, 0.0])
    }

    /// Whether it gets too near to one of `movers`, being at `after` in so many seconds.
    fn gets_near<'a>(
        &self,
        mut movers: impl Iterator<Item = &'a Mover>,
        after: impl Fn(Vec3, f64) -> Vec3,
    ) -> bool {
        let here = self.pose();
        let here = Vec3::new(here.x_m, here.y_m, 0.0);
        movers.any(|mover| {
            // One that is too near already must not get nearer.
            let least = KEEP_OFF_M.min((mover.at - here).length() - 0.02);
            (1..=8).any(|part| {
                let ahead_s = LOOK_AHEAD_S * f64::from(part) / 8.0;
                (mover.after(ahead_s) - after(here, ahead_s)).length() < least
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
            self.plan_in_s = match (self.open, among) {
                (true, _) => PLAN_OPEN_S,
                (_, true) => PLAN_AMONG_S,
                _ => PLAN_S,
            };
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
            // Where it slid, the ground around it may be mapped where it is not.
            let anew = self.open || std::mem::take(&mut self.fell);
            let near_m = if anew { ANEW_M } else { 0.0 };
            self.forget(|away_m| away_m > FORGET_BEYOND_M || away_m < near_m);
            self.forget_doubted();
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
        let most = if !self.open {
            most.min(if self.last_way {
                TIGHT_M_S
            } else {
                f64::INFINITY
            })
        } else if self.is_blind(path, closest.arc_length_m) {
            BLIND_M_S
        } else if self.steepest(path, closest.arc_length_m) > GENTLE {
            most.min(SLOPE_M_S)
        } else {
            most.min(OPEN_M_S)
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

/// The highest of a map's `values` under the hind feet, the body and what comes next on `path`.
fn highest(values: &[f32], path: &Path2d, along_m: f64) -> f32 {
    (-4..=8)
        .filter_map(|k| path.point_at_distance(along_m + f64::from(k) * 0.08))
        .filter_map(index)
        .filter_map(|index| values.get(index))
        .copied()
        .fold(0.0, f32::max)
}

/// Whether there are too few walls around to go by.
fn is_open(walls: &LaserScan2d) -> bool {
    let seen = walls.ranges_m.iter().filter(|range| range.is_finite());
    (seen.count() as f64) < WALLED * BEAMS as f64
}

/// The world position of cell (0, 0)'s corner, in the map's frame.
fn origin() -> Pose2d {
    let [x, y] = CELLS.map(|cells| -0.5 * cells as f64 * CELL_M);
    Pose2d::new(x, y, 0.0)
}

/// Whether most of the ground `around` that lies that `way`, `EDGE_M` away, is so high.
fn most_that_way(around: &[Vec3], way: Vec3, is_so: impl Fn(f64) -> bool) -> bool {
    let (mut all, mut so) = (0, 0);
    for to in around {
        let way_m = to.x.hypot(to.y);
        if way_m > EDGE_M[0] && to.x * way.x + to.y * way.y > 0.85 * way_m {
            all += 1;
            so += u32::from(is_so(to.z));
        }
    }
    all >= 5 && 2 * so > all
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

/// Makes the ground less than `within_m` from `at` cost at least `cost` of the distance.
fn raise_around(costmap: &mut Costmap, at: Vec3, within_m: f64, cost: impl Fn(f64) -> u8) {
    let Some(middle) = costmap.world_to_grid(at) else {
        return;
    };
    let reach = (within_m / CELL_M) as isize;
    for y in -reach..=reach {
        for x in -reach..=reach {
            let away_m = CELL_M * (x as f64).hypot(y as f64);
            let cell = GridCoord {
                x: middle.x + x,
                y: middle.y + y,
            };
            let least = cost(away_m);
            if away_m < within_m && costmap.cost_at(cell).is_some_and(|is| is < least) {
                costmap.apply_cost(cell, least);
            }
        }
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
fn nearest_free(
    costmap: &Costmap,
    at: Vec3,
    within_m: f64,
    is_fit: impl Fn(Vec3) -> bool,
) -> Option<Vec3> {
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
            let is_free = costmap.contains(cell) && !costmap.is_lethal(cell);
            is_free && is_fit(costmap.grid_to_world(cell))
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_floor_tells_how_high_it_stands_and_walls_do_not() {
        // Points anywhere on walls say anything, evenly, and more of them something else than the floor.
        let walls = (0..3000).map(|i| (i % 300, f64::from(i as u32 * 7 % 1000) * 0.001 - 0.7));
        let walls: Vec<_> = walls.collect();
        assert_eq!(most_agree_on(&walls, 0.0), None);
        let floor = |cells: usize| (300..300 + cells).map(|i| (i, 0.21 + (i % 3) as f64 * 0.01));
        let seen: Vec<_> = walls.iter().copied().chain(floor(200)).collect();
        let lift_m = most_agree_on(&seen, 0.0).unwrap();
        assert!((lift_m - 0.22).abs() < 0.01, "{lift_m}");
        // Neither a few cells of it do, however many points are in them, nor one far too high.
        let few: Vec<_> = (0..500).map(|i| (i % 10, 0.1)).collect();
        assert_eq!(most_agree_on(&few, 0.0), None);
        assert_eq!(most_agree_on(&floor(200).collect::<Vec<_>>(), -0.4), None);
        assert_eq!(most_agree_on(&[], 0.0), None);
    }

    #[test]
    fn a_corner_of_the_ground_tells_only_what_the_imu_allows() {
        let found = |known, here_m| ground::Found {
            pose: Pose2d::new(0.4, 0.0, 0.0),
            plane: [0.0; 3],
            known,
            off_m: [0.012, here_m],
        };
        let here = Pose2d::new(0.0, 0.0, 0.0);
        assert!(is_it(&found(0.08, 0.014), here, 0.5));
        // It cannot have slid so far, or knows no ground where it takes itself to be.
        assert!(!is_it(&found(0.08, 0.014), here, 0.3));
        assert!(!is_it(&found(0.08, ground::MOST_OFF_M), here, 0.5));
        // More of the ground tells by itself.
        assert!(is_it(&found(0.2, 0.014), here, 0.3));
    }

    #[test]
    fn the_ground_lies_deep_only_where_the_bank_ends() {
        // From the edge of a bank along x, half a metre high.
        let at = |k: i32| f64::from(k) * 0.1;
        let around: Vec<Vec3> = (-20..=20)
            .flat_map(|x| (-20..=20).map(move |y| (at(x), at(y))))
            .map(|(x, y)| Vec3::new(x, y, if x > 0.5 { -0.5 } else { 0.0 }))
            .collect();
        let is_deep = |way| most_that_way(&around, way, |height_m| height_m < -DEEP_M);
        assert!(is_deep(Vec3::X));
        assert!(!is_deep(-Vec3::X) && !is_deep(Vec3::Y));
        // Next to nothing seen tells nothing.
        assert!(!most_that_way(&around[..3], -Vec3::X, |_| true));
    }

    #[test]
    fn it_turns_back_after_a_fall_only_if_it_may_have_slid_far() {
        let go2 = Quadruped::go2().unwrap();
        let imu = |ahead_m_s2| ImuSample {
            time_s: 0.0,
            accel_m_s2: Vec3::new(ahead_m_s2, 0.0, 9.81),
            gyro_rad_s: Vec3::ZERO,
        };
        let turns_back = |tumbles_s: f64| {
            let mut nav = Nav::new(
                &go2,
                std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
            );
            nav.open = true;
            // It bumps along, faster and faster by the IMU, and lies still all at once.
            for step in 0..(500.0 * tumbles_s) as usize {
                nav.tumble(&imu(if step / 50 % 2 == 0 { 6.0 } else { 0.0 }));
            }
            for _ in 0..500 {
                nav.tumble(&imu(0.0));
            }
            nav.stand_again(Quat::IDENTITY);
            nav.faced_rad = 1.0;
            assert_eq!(nav.odometry.slid_off_m() < SURE_M, tumbles_s < 1.0);
            let is_done = nav.find_itself_on_ground();
            assert_eq!(is_done, nav.command == [0.0; 3]);
            !is_done && nav.command[2] > 0.0
        };
        assert!(!turns_back(0.2) && turns_back(3.0));
    }

    #[test]
    fn it_does_not_walk_into_someone_but_past_and_away() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        assert!(!nav.walks_into([0.3, 0.0]));
        let someone: Vec<_> = (0..30)
            .map(|i| {
                let (sin, cos) = (f64::from(i) * 0.7).sin_cos();
                let up = 0.3 + 0.04 * f64::from(i);
                (Vec3::new(1.0 + 0.15 * cos, 0.15 * sin, up), false)
            })
            .collect();
        nav.movers.see(&someone, |_| false, 1.0, 0.1);
        assert!(nav.walks_into([0.3, 0.0]));
        assert!(!nav.walks_into([0.0, 0.1]) && !nav.walks_into([-0.2, 0.0]));
    }

    #[test]
    fn it_does_not_walk_against_someone_by_a_wall_it_cannot_tell_from_it() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        // Where it met nobody, that is a wall.
        nav.upright = vec![Vec3::new(0.55, -0.15, 0.9)];
        assert!(!nav.walks_into([0.35, 0.0]));
        nav.met_s = nav.time_s - 5.0;
        assert!(nav.movers().is_empty() && nav.walks_into([0.35, 0.0]));
        // As slow as at the end of the way it gets nearer, and away it goes at any time.
        assert!(!nav.walks_into([0.1, 0.0]) && !nav.walks_into([-0.35, 0.0]));
        // Close by a wall at its side it walks on.
        nav.upright = vec![Vec3::new(0.3, -0.25, 0.9)];
        assert!(!nav.walks_into([0.35, 0.0]));
        // With a wall behind it, it may take its small steps at a table.
        nav.upright = vec![Vec3::new(-0.4, 0.2, 0.9)];
        assert!(!nav.walks_into([0.0, 0.12]) && !nav.walks_into([-0.2, 0.0]));
        assert!(!nav.walks_into([0.35, 0.0]));
    }

    #[test]
    fn it_steps_back_from_someone_who_does_not_get_past_it() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        let box_behind: Vec<usize> = (0..4)
            .map(|i| index(Vec3::new(-0.55, 0.05 * f64::from(i), 0.0)).unwrap())
            .collect();
        for cell in &mut nav.cells {
            (cell.height_m, cell.count) = (0.0, 9);
        }
        let go_on = crate::fetch::Go::Walk([0.3, 0.0, 0.1]);
        // Someone comes from ahead to 1 m from it and stands there, for longer than it takes to be a part of the house.
        let walks = |nav: &mut Nav| {
            let mut errand = crate::fetch::Fetch::new([2.0, 0.0], [0.0, 0.0], 0.0);
            let mut all = Vec::new();
            nav.movers = Movers::default();
            for frame in 0..150 {
                let time_s = 0.1 * f64::from(frame);
                let x = (2.2 - 0.6 * time_s).max(1.0);
                let someone: Vec<_> = (0..30)
                    .map(|i| {
                        let (sin, cos) = (f64::from(i) * 0.7).sin_cos();
                        let up = 0.3 + 0.04 * f64::from(i);
                        (Vec3::new(x + 0.15 * cos, 0.15 * sin, up), false)
                    })
                    .collect();
                nav.movers.see(&someone, |_| false, time_s, 0.1);
                let mut go = go_on;
                for step in 0..50 {
                    go = errand.let_pass(go_on, nav, time_s + 0.002 * f64::from(step));
                }
                let crate::fetch::Go::Walk(speeds) = go else {
                    panic!("{go:?}");
                };
                all.push(speeds);
            }
            all
        };
        let all = walks(&mut nav);
        // It stands and waits first, then steps back, and never goes on.
        assert!(all[10..38].iter().all(|go| *go == [0.0, 0.0, 0.1]));
        assert!(all[70..].iter().all(|go| go[0] < 0.0), "{all:?}");
        // With something behind it, it stays.
        for cell in box_behind {
            nav.cells[cell].height_m = 0.3;
        }
        let all = walks(&mut nav);
        assert!(all[30..].iter().all(|go| go[0] == 0.0), "{all:?}");
    }

    #[test]
    fn the_floor_of_a_gully_is_a_drop_only_until_there_is_no_other_way() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        nav.open = true;
        let feet_m = (nav.odometry.position_m.z - STANDING_M) as f32;
        let cell = |x: f64| index(Vec3::new(x, 0.0, 0.0)).unwrap();
        // Half a metre above it a side ends; rays passed low over the floor beside that, not seen.
        nav.cells[cell(0.5)].height_m = feet_m + 0.5;
        nav.cells[cell(0.5)].count = 5;
        nav.cells[cell(0.3)].over_m = feet_m + 0.02;
        // And beyond another edge, on the level of the feet, they passed far below.
        nav.cells[cell(-0.5)].height_m = feet_m;
        nav.cells[cell(-0.5)].count = 5;
        nav.cells[cell(-0.7)].over_m = feet_m - 0.5;
        let closed = |nav: &Nav| {
            let slopes = nav.slopes(&nav.steps());
            [0.3, -0.7].map(|x| slopes[cell(x)] > STEEPEST)
        };
        assert_eq!(closed(&nav), [true, true]);
        nav.last_way = true;
        assert_eq!(closed(&nav), [false, true]);
    }

    #[test]
    fn beside_a_box_it_got_up_at_it_makes_room_and_does_not_forget_the_box() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        nav.state = State::Walking;
        let feet_m = (nav.odometry.position_m.z - STANDING_M) as f32;
        let sure_m2 = LEAST_VARIANCE_M2;
        // Flat ground, and a box 25 cm high from 35 cm ahead on.
        let boxed: Vec<usize> = (-20..=20)
            .flat_map(|x| (-20..=20).map(move |y| (0.05 * f64::from(x), 0.05 * f64::from(y))))
            .filter_map(|(x, y)| {
                let index = index(Vec3::new(x, y, 0.0)).unwrap();
                let is_box = x > 0.33 && y.abs() < 0.32;
                let height_m = feet_m + if is_box { 0.25 } else { 0.0 };
                (nav.cells[index].height_m, nav.cells[index].count) = (height_m, 9);
                nav.cells[index].variance_m2 = sure_m2;
                is_box.then_some(index)
            })
            .collect();
        let turns = [0.0, 0.0, 0.8];
        let command = |nav: &mut Nav| {
            nav.command = turns;
            nav.keep_place();
            nav.command
        };
        assert_eq!(command(&mut nav), turns);
        nav.room_s = MAKE_ROOM_S;
        let [ahead, left, turn] = command(&mut nav);
        assert!(ahead < -0.9 * KEEP_M_S && left.abs() < 0.05 && turn == 0.0);
        // It does not do so for ever.
        for _ in 0..(MAKE_ROOM_S / FRAME_S) as usize {
            command(&mut nav);
        }
        assert_eq!(command(&mut nav), turns);

        // The box stays in its way until it finds none, or sees it again, at once where it is.
        nav.doubt_near(ANEW_M);
        assert!(boxed.iter().all(|index| nav.cells[*index].count >= 2));
        assert!(boxed.iter().any(|i| nav.steps()[*i] > MAX_STEP_M as f32));
        let seen = Vec3::new(0.5, 0.0, f64::from(feet_m));
        nav.gathered = vec![seen; 3];
        nav.take_frame();
        let again = index(seen).unwrap();
        assert!((nav.cells[again].height_m - feet_m).abs() < 0.01);
        nav.forget_doubted();
        let kept = boxed.iter().filter(|index| nav.cells[**index].count > 0);
        assert_eq!(kept.copied().collect::<Vec<_>>(), [again]);
    }

    #[test]
    fn of_two_places_alike_it_is_not_at_the_one_from_which_it_would_see_through_a_wall() {
        // A corridor with a wall across at 3 m, and one behind that at 4.5 m.
        let mut grid = empty_grid();
        let mut wall = |x: f64, y: f64| {
            let cell = grid.world_to_grid(Vec3::new(x, y, 0.0)).unwrap();
            grid.apply_occupied(cell, 5.0);
        };
        for step in 0..=160 {
            let along = -2.0 + 0.05 * f64::from(step) + 0.01;
            wall(along, 1.0);
            wall(along, -1.0);
        }
        for step in 0..=40 {
            let across = -1.0 + 0.05 * f64::from(step) + 0.01;
            wall(3.0, across);
            wall(4.5, across);
        }
        let truth = Pose2d::new(0.0, 0.2, 0.0);
        let mut scan = Vec::new();
        for step in -80..=80 {
            let angle = 0.02 * f64::from(step);
            let (sin, cos) = angle.sin_cos();
            let side = if sin > 0.0 { 0.8 } else { -1.2 };
            let range_m = (3.0 / cos).min(if sin == 0.0 {
                f64::INFINITY
            } else {
                side / sin
            });
            scan.push(Vec3::new(range_m * cos, range_m * sin, 0.0));
        }
        // It fell nearer to the place 1.5 m on, where the second wall across looks like the first.
        for near_m in [0.3, 0.9, 1.4] {
            let near = Pose2d::new(near_m, 0.1, 0.03);
            let found = find_by_walls(&grid, &scan, near, 1.0).unwrap();
            let off_m = (found.x_m - truth.x_m).hypot(found.y_m - truth.y_m);
            assert!(off_m < 0.1, "from {near_m}: {found:?}");
        }
        // Where it looks along a wall, that wall's own cells may be in the way.
        let through = sees_through(&grid, &scan, truth);
        assert!(through < 0.03, "{through}");
        assert!(sees_through(&grid, &scan, Pose2d::new(1.5, 0.2, 0.0)) > 0.1);
    }

    #[test]
    fn after_a_fall_the_ground_near_it_is_as_it_was_before() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        let [near, far] = [0.5, 3.0].map(|x| index(Vec3::new(x, 0.0, 0.0)).unwrap());
        let mut kept_m = Vec::new();
        for second in 0..4 {
            nav.time_s = f64::from(second) * KEEP_MAP_S;
            for cell in [near, far] {
                (nav.cells[cell].height_m, nav.cells[cell].count) = (second as f32, 9);
            }
            nav.keep_map();
            // Not more often than that.
            nav.time_s += 0.5 * KEEP_MAP_S;
            nav.keep_map();
            kept_m.push(
                nav.kept
                    .each_ref()
                    .map(|kept| kept.as_ref().map(|(cells, _)| cells[near].height_m)),
            );
        }
        let expected = [
            [Some(0.0), None],
            [Some(1.0), Some(0.0)],
            [Some(2.0), Some(1.0)],
            [Some(3.0), Some(2.0)],
        ];
        assert_eq!(kept_m, expected);
        let [_, before] = std::mem::take(&mut nav.kept);
        nav.restore_near(&before.unwrap().0, ANEW_M);
        assert_eq!([near, far].map(|cell| nav.cells[cell].height_m), [2.0, 3.0]);
    }

    #[test]
    fn a_way_does_not_start_behind_the_wall_it_stands_beside() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        let feet_m = (nav.odometry.position_m.z - STANDING_M) as f32;
        // A long thin wall close to its left, and a box to its right: behind the wall there is room nearer than past the box.
        for column in -60_i32..=60 {
            for row in -60_i32..=60 {
                let is_wall = row == 2;
                let is_box = (-8..-4).contains(&row) && column.abs() <= 1;
                let at = [column, row].map(|cell| CELL_M * (f64::from(cell) + 0.5));
                let cell = &mut nav.cells[index(Vec3::new(at[0], at[1], 0.0)).unwrap()];
                let height_m = if is_wall || is_box { 1.0 } else { 0.0 };
                (cell.height_m, cell.count) = (feet_m + height_m, 9);
            }
        }
        let path = nav.plan_on_map(Vec3::new(2.0, -1.0, 0.0), false).unwrap();
        let start = path.point_at_distance(0.0).unwrap();
        assert!(start.y < 0.1, "{start:?}");
    }

    #[test]
    fn stands_facing_what_a_thing_lies_against() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        // A box of 25 cm from 2 m on.
        for column in -60_i32..=60 {
            for row in -60_i32..=60 {
                let at = [column, row].map(|cell| CELL_M * (f64::from(cell) + 0.5));
                let is_box = (2.0..2.8).contains(&at[0]) && at[1].abs() < 0.8;
                let cell = &mut nav.cells[index(Vec3::new(at[0], at[1], 0.0)).unwrap()];
                (cell.height_m, cell.count) = (if is_box { 0.25 } else { 0.0 }, 9);
            }
        }
        let way = nav.way_to_raised_rad([1.95, 0.1], 0.2).unwrap();
        assert!(way.abs() < 0.2, "{way}");
        assert!(nav.way_to_raised_rad([1.0, 0.1], 0.2).is_none());
        let stand = nav.stand_facing([1.95, 0.1], way).unwrap();
        assert!(
            (stand.facing_rad - way).abs() < 1.0e-9 && nav.has_room(&stand),
            "{stand:?}"
        );
        // Not from over the box.
        assert!(nav.stand_facing([1.95, 0.1], PI).is_none());
    }

    #[test]
    fn the_side_of_a_wall_does_not_take_the_height_along() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        // A wall 0.6 m ahead, mapped at half its height.
        let middle = |cell: i32| CELL_M * (f64::from(cell) + 0.5);
        for column in -20_i32..=12 {
            for row in -20_i32..=20 {
                let at = Vec3::new(middle(column), middle(row), 0.0);
                let cell = &mut nav.cells[index(at).unwrap()];
                (cell.height_m, cell.count) = (if column == 12 { 0.5 } else { 0.0 }, 9);
            }
        }
        // Many points on it, lower than that, and some on the floor, which seems so much too low.
        let frame = |low_m: f64| -> Vec<Vec3> {
            let on = |column: i32, row: i32, z: f64| Vec3::new(middle(column), middle(row), z);
            let wall = (0..600).map(|i| on(12, i % 41 - 20, 0.5 - 0.0001 * f64::from(i % 400)));
            let floor = (0..200).map(|i| on(i % 20 - 15, i / 20 - 5, -low_m));
            wall.chain(floor).collect()
        };
        for _ in 0..50 {
            nav.level(&mut frame(0.0));
        }
        assert!(nav.lift_m.abs() < 1.0e-6, "{}", nav.lift_m);
        nav.level(&mut frame(0.02));
        assert!((nav.lift_m - 0.02).abs() < 0.002, "{}", nav.lift_m);
    }

    #[test]
    fn a_narrow_way_is_taken_only_if_there_is_no_other() {
        let go2 = Quadruped::go2().unwrap();
        // Two long walls with so many cells free between them.
        let nav = |free: i32| {
            let mut nav = Nav::new(
                &go2,
                std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
            );
            let feet_m = (nav.odometry.position_m.z - STANDING_M) as f32;
            for column in -60_i32..=60 {
                for row in -60_i32..=60 {
                    let is_wall = !(-free / 2..free - free / 2).contains(&row);
                    let at = [column, row].map(|cell| CELL_M * (f64::from(cell) + 0.5));
                    let cell = &mut nav.cells[index(Vec3::new(at[0], at[1], 0.0)).unwrap()];
                    let height_m = if is_wall { 1.0 } else { 0.0 };
                    (cell.height_m, cell.count) = (feet_m + height_m, 9);
                }
            }
            nav
        };
        let goal = Vec3::new(2.0, 0.0, 0.0);
        let finds = |nav: &mut Nav| nav.plan(goal, false).is_ok();
        assert!(finds(&mut nav(16)));
        let mut narrow = nav(13);
        assert!(!finds(&mut narrow));
        narrow.no_way_s = TIGHT_AFTER_S;
        assert!(finds(&mut narrow) && narrow.last_way);
        // It goes on so.
        narrow.no_way_s = 0.0;
        assert!(finds(&mut narrow));
        // The body does not fit through this one.
        let mut closed = nav(6);
        closed.no_way_s = TIGHT_AFTER_S;
        assert!(!finds(&mut closed));
    }

    #[test]
    fn out_in_the_open_a_few_looks_at_walls_do_not_make_it_a_room() {
        let go2 = Quadruped::go2().unwrap();
        let mut nav = Nav::new(
            &go2,
            std::array::from_fn(|joint| [0.0, 0.8, -1.6][joint % 3]),
        );
        let around = |height_m: f64| -> Vec<Vec3> {
            (0..720)
                .map(|k| 0.5_f64.to_radians() * f64::from(k))
                .map(|to_rad| Vec3::new(2.0 * to_rad.cos(), 2.0 * to_rad.sin(), height_m))
                .collect()
        };
        let mut look = |height_m| {
            nav.time_s += 2.0 * KEYFRAME_S;
            nav.gathered = around(height_m);
            nav.take_frame();
            nav.open
        };
        let wall_m = 0.5 * (WALL_BAND_M[0] + WALL_BAND_M[1]);
        assert!(look(0.0));
        for _ in 1..OPEN_LOOKS {
            assert!(look(wall_m));
        }
        assert!(!look(wall_m));
        assert!(look(0.0));
    }
}
