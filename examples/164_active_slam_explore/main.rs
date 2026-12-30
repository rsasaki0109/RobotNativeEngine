//! Active SLAM: a robot with no map and no goals explores a building by
//! itself, choosing where to go with `rne_explore`.
//!
//! The robot has a 4 m 2D LiDAR (sampled from the Rapier scene) and wheel
//! odometry that drifts (2 % scale, a yaw bias). It runs `Slam2d` on
//! keyframes and steers on the SLAM estimate. About once a second
//! `rne_explore::Explorer` picks a frontier of the SLAM map and gives the path
//! to it through mapped space, and the robot follows it. Exploration ends
//! when no reachable frontier is left.
//!
//! Every drive runs twice, with the two policies of `rne_explore`:
//!
//! - nearest frontier (Yamauchi 1997), the baseline;
//! - information gain: unknown area visible from the goal against the path
//!   length to it.
//!
//! The worlds (`worlds.rs`): example 127's warehouse (the default), and
//! office, loop and maze buildings generated from a seed. Ground truth is
//! used only to score: the area mapped against the true free floor, the SLAM
//! trajectory against the true one, and collisions against the true
//! footprints. `docs/PLAN_ACTIVE_SLAM.md` P1.
//!
//! ```text
//! # the warehouse from four starts, gated; writes docs/media/active-slam-explore.gif
//! cargo run --release -p active_slam_explore --example 164_active_slam_explore
//! # one start, gated, and a replay-hash check (CI)
//! cargo run --release -p active_slam_explore --example 164_active_slam_explore -- --smoke
//! # a generated world; writes docs/media/active-slam-explore-<world>-<seed>.gif
//! cargo run --release -p active_slam_explore --example 164_active_slam_explore -- --world maze --seed 3
//! # both policies on seeds 0..N of every generated kind
//! cargo run --release -p active_slam_explore --example 164_active_slam_explore -- --bench 10
//! ```
//!
//! `--distance-weight W` sets the information-gain policy's weight (default 4).
//! P2 options: `--rebuild-map` rebuilds the SLAM map after each loop closure
//! and raises the closure acceptance score to 0.75; `--loop-min-score S` sets
//! that score directly; `--revisit` lets the explorer drive back to close
//! loops. Reports count loop closures that disagree with ground truth by more
//! than 0.25 m as bad.
//! `--dopt` scores revisits by the pose graph's effective resistance (the
//! D-optimal choice) instead of the trajectory length.
//! P4 options (`camera.rs`): `--bare F` makes a fraction `F` of the world's
//! 4 m tiles bare and reports when a forward camera loses track;
//! `--camera-aware` charges each frontier the metres of its route where the
//! camera, by what it has seen so far, would not track.
//! `--visloc SERVER DIR` (with `--world replicacad --camera-map`): the robot
//! steers on visloc-rs visual SLAM instead of the LiDAR SLAM estimate; only
//! the information gain policy runs (`visual.rs`). It reports how much of
//! the apartment's surface the camera saw in 3D. With `--nbv3d` too, once
//! the floor is explored the robot drives to 3D next-best views for up to
//! `--nbv-time S` seconds (default 120; `--nbv-weight W`, frontier voxels a
//! metre of driving must buy, default 15); `--nbv-random` drives to random
//! reachable views instead, the baseline (`voxels.rs`).

mod apartment;
mod camera;
mod drjohnson;
mod render;
mod visual;
mod voxels;
mod worlds;

use rne_core::SimDuration;
use rne_data::PointCloud;
use rne_explore::{
    extract_frontiers, Decision, Explorer, ExplorerConfig, FrontierConfig, LocalizabilityConfig,
    RevisitConfig, ScorePolicy, SensorModel,
};
use rne_math::{Hertz, Quat, Vec3};
use rne_nav::{CostmapConfig, GridCoord, LaserScan2d, OccupancyGrid, Path2d, Pose2d};
use rne_physics::{PhysicsBackend, PhysicsWorldDesc, PhysicsWorldId};
use rne_physics_rapier::{step_physics, RapierBackend};
use rne_sensor::{sample_lidar, LidarSpec};
use rne_slam::{Slam2d, SlamConfig, SubmapLoopConfig};
use rne_world::Transform3;
use std::path::PathBuf;
use worlds::{Kind, Scene};

const SCAN_HZ: f64 = 10.0;
const LIDAR_RANGE_M: f64 = 4.0;
const LIDAR_HEIGHT_M: f64 = 0.5;
const ROBOT_RADIUS_M: f64 = 0.25;
const MAX_SPEED_M_S: f64 = 0.6;
const MAX_TURN_RAD_S: f64 = 1.0;
const LOOKAHEAD_M: f64 = 0.5;
/// Clearance kept from mapped obstacles beyond the robot's radius.
const SAFETY_MARGIN_M: f64 = 0.3;
/// [`SAFETY_MARGIN_M`] with `--camera-map` (see [`costmap_config`]).
const CAMERA_MAP_SAFETY_MARGIN_M: f64 = 0.15;
/// How far from a frontier a camera goal may be (`--camera-map`).
const VIEWPOINT_STANDOFF_M: f64 = 2.0;
/// After a bump the robot backs off for this long.
const BACKOFF_S: f64 = 1.0;
const BACKOFF_M_S: f64 = 0.2;
const GOAL_TOLERANCE_M: f64 = 0.3;
/// A keyframe is taken after this much odometry travel or turn.
const KEYFRAME_M: f64 = 0.3;
const KEYFRAME_RAD: f64 = 0.3;
/// The explorer is asked again this often while a goal is being driven to.
const REPLAN_S: f64 = 1.0;
/// Exploration gives up after this long.
const MAX_TIME_S: f64 = 1500.0;
/// After this many goals in a row that cannot be planned to, give up.
const MAX_PLAN_FAILURES: usize = 20;
const RESOLUTION_M: f64 = 0.05;
/// A picture is taken this often (simulation steps).
const FRAME_EVERY_STEPS: usize = 15;

/// One exploration run, scored against ground truth.
pub(crate) struct Run {
    pub(crate) name: &'static str,
    pub(crate) time_s: f64,
    pub(crate) distance_m: f64,
    pub(crate) coverage: f64,
    /// Time and distance at which 90 % of the free area was mapped.
    pub(crate) time_to_90_s: Option<f64>,
    pub(crate) distance_to_90_m: Option<f64>,
    pub(crate) goals: usize,
    pub(crate) plan_failures: usize,
    pub(crate) collisions: usize,
    pub(crate) loop_closures: usize,
    /// Loop closures whose measured relative pose is off the true one by more
    /// than [`BAD_CLOSURE_M`].
    pub(crate) bad_closures: usize,
    /// Revisit goals chosen, and the distance driven towards them.
    pub(crate) revisits: usize,
    pub(crate) revisit_m: f64,
    /// Mean keyframe position error of SLAM against truth, meters.
    pub(crate) trajectory_error_m: f64,
    /// Final odometry position error against truth, meters.
    pub(crate) odometry_error_m: f64,
    /// With `--bare`: times the camera lost track, and the time it was lost.
    pub(crate) camera: Option<(usize, f64)>,
    pub(crate) done: bool,
    /// A stable hash of the final state, for the replay check.
    pub(crate) hash: u64,
    pub(crate) frames: Vec<render::Snapshot>,
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let value = |flag: &str| {
        args.iter()
            .position(|a| a == flag)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let smoke = args.iter().any(|a| a == "--smoke");
    if let Some(seeds) = value("--bench") {
        bench(seeds.parse().expect("--bench takes a seed count"));
        return;
    }
    let kind = value("--world").map_or(Kind::Warehouse, |w| {
        Kind::parse(&w).expect("--world is warehouse, office, loop, maze, drjohnson or replicacad")
    });
    let seed: u64 = value("--seed").map_or(0, |s| s.parse().expect("--seed takes a number"));
    let scene = worlds::generate(kind, seed);
    let policies = policies();
    let starts = if smoke {
        &scene.starts[..1]
    } else {
        &scene.starts[..]
    };
    let mut runs: Vec<Vec<Run>> = Vec::new();
    for (index, start) in starts.iter().enumerate() {
        // Only the first start is drawn.
        let render = !smoke && index == 0 && visloc_args().is_none();
        let pair: Vec<Run> = policies
            .iter()
            // Visual SLAM runs are slow: only the information gain policy.
            .filter(|(name, _)| visloc_args().is_none() || *name == "INFORMATION GAIN")
            .map(|(name, policy)| explore(name, *policy, &scene, *start, render))
            .collect();
        println!(
            "{} start {index}: ({:.1}, {:.1}) facing {:.0} deg",
            scene.name,
            start.x_m,
            start.y_m,
            start.yaw_rad.to_degrees()
        );
        report(&pair.iter().collect::<Vec<_>>());
        runs.push(pair);
    }
    if runs.len() > 1 {
        summary(&runs);
    }
    // The gates hold for the warehouse; on generated worlds the runs are
    // reported, not gated (see `--bench`).
    if kind == Kind::Warehouse {
        for run in runs.iter().flatten() {
            check(run);
        }
    }
    if smoke {
        // Replay: the same run gives the same hash.
        let again = explore(policies[1].0, policies[1].1, &scene, scene.starts[0], false);
        assert_eq!(again.hash, runs[0][1].hash, "replay diverged");
        println!("replay hash {:016x}", again.hash);
        println!("smoke ok");
        return;
    }
    if visloc_args().is_some() {
        return;
    }
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let gif = if kind == Kind::Warehouse {
        root.join("docs/media/active-slam-explore.gif")
    } else {
        root.join(format!("docs/media/active-slam-explore-{}.gif", scene.name))
    };
    render::render_gif(
        &runs[0].iter().collect::<Vec<_>>(),
        &scene,
        scene.starts[0],
        &root.join("target/rne-active-slam-frames"),
        &gif,
    )
    .expect("render the GIF");
    println!("wrote {}", gif.display());
}

/// `--visloc SERVER DIR`: the visloc-rs stream server and the output directory.
fn visloc_args() -> Option<(String, String)> {
    let mut args = std::env::args().skip_while(|a| a != "--visloc").skip(1);
    let server = args.next()?;
    let dir = args.next().expect("--visloc SERVER DIR");
    Some((server, dir))
}

/// Whether a command-line flag is present.
fn flag(name: &str) -> bool {
    std::env::args().any(|a| a == name)
}

fn policies() -> [(&'static str, ScorePolicy); 2] {
    [
        ("NEAREST FRONTIER", ScorePolicy::NearestFrontier),
        ("INFORMATION GAIN", gain_policy()),
    ]
}

/// Both policies on seeds `0..seeds` of every generated kind, from each
/// world's first start; one line per run, then means per kind and policy.
fn bench(seeds: u64) {
    let policies = policies();
    let only = std::env::args()
        .skip_while(|a| a != "--kind")
        .nth(1)
        .map(|k| Kind::parse(&k).expect("--kind is office, loop or maze"));
    for kind in Kind::GENERATED
        .into_iter()
        .filter(|k| only.is_none_or(|o| o == *k))
    {
        let mut runs: Vec<Vec<Run>> = Vec::new();
        for seed in 0..seeds {
            let scene = worlds::generate(kind, seed);
            let pair: Vec<Run> = policies
                .iter()
                .map(|(name, policy)| explore(name, *policy, &scene, scene.starts[0], false))
                .collect();
            println!("{}", scene.name);
            report(&pair.iter().collect::<Vec<_>>());
            runs.push(pair);
        }
        println!("== {} ({} seeds)", kind.label(), seeds);
        summary(&runs);
        // Seeds where information gain drove less / mapped more / had a
        // lower SLAM error than nearest frontier.
        let wins = |f: &dyn Fn(&Run, &Run) -> bool| runs.iter().filter(|p| f(&p[1], &p[0])).count();
        println!(
            "information gain better on: total distance {}/{}  coverage {}/{}  SLAM error {}/{}",
            wins(&|g, n| g.distance_m < n.distance_m),
            runs.len(),
            wins(&|g, n| g.coverage > n.coverage),
            runs.len(),
            wins(&|g, n| g.trajectory_error_m < n.trajectory_error_m),
            runs.len(),
        );
    }
}

/// Means over a set of runs, per policy.
fn summary(runs: &[Vec<Run>]) {
    println!("mean over {} runs:", runs.len());
    for policy in 0..runs[0].len() {
        let column: Vec<&Run> = runs.iter().map(|pair| &pair[policy]).collect();
        let n = column.len() as f64;
        let mean = |f: &dyn Fn(&Run) -> f64| column.iter().map(|r| f(r)).sum::<f64>() / n;
        let reached: Vec<f64> = column.iter().filter_map(|r| r.distance_to_90_m).collect();
        println!(
            "{:<18} time {:>5.0}s  distance {:>5.1}m  mapped {:>5.1}%  90% at {:>5.1}m ({}/{})  SLAM err {:.3}m  done {}/{}  collisions {}  revisit {:.1}m",
            column[0].name,
            mean(&|r| r.time_s),
            mean(&|r| r.distance_m),
            100.0 * mean(&|r| r.coverage),
            reached.iter().sum::<f64>() / reached.len().max(1) as f64,
            reached.len(),
            column.len(),
            mean(&|r| r.trajectory_error_m),
            column.iter().filter(|r| r.done).count(),
            column.len(),
            column.iter().map(|r| r.collisions).sum::<usize>(),
            mean(&|r| r.revisit_m),
        );
    }
}

/// The information-gain policy, with `--distance-weight W` (square metres of
/// new area one metre of driving must buy; default 4).
fn gain_policy() -> ScorePolicy {
    ScorePolicy::InformationGain {
        distance_weight: number_arg("--distance-weight").unwrap_or(4.0),
    }
}

/// The number after `name` on the command line, if given.
fn number_arg(name: &str) -> Option<f64> {
    let args: Vec<String> = std::env::args().collect();
    let i = args.iter().position(|a| a == name)?;
    let value = args.get(i + 1)?;
    Some(
        value
            .parse()
            .unwrap_or_else(|_| panic!("{name} takes a number")),
    )
}

/// The explorer, with revisits when `--revisit` is given.
fn new_explorer(policy: ScorePolicy) -> Explorer {
    let explorer = Explorer::new(explorer_config(policy));
    if flag("--revisit") {
        explorer.with_revisits(RevisitConfig::default())
    } else {
        explorer
    }
}

/// The command for this step: backing off after a bump, else following
/// the path.
fn command(
    backoff_s: &mut f64,
    path: Option<&Path2d>,
    estimate: Pose2d,
    dt: f64,
) -> (f64, f64, bool) {
    if *backoff_s > 0.0 {
        *backoff_s -= dt;
        (-BACKOFF_M_S, 0.0, false)
    } else {
        path.map_or((0.0, 0.0, false), |path| follow(path, estimate))
    }
}

/// Feeds `scan` to SLAM when odometry has moved a keyframe's distance or
/// turn since the last one; returns whether it did, and the current estimate
/// (the last keyframe's SLAM pose moved by odometry since).
fn map_keyframe(
    slam: &mut Slam2d,
    scan: &LaserScan2d,
    odom: Pose2d,
    keyframe_odom: &mut Option<Pose2d>,
) -> (bool, Pose2d) {
    let due = keyframe_odom.is_none_or(|last| {
        let delta = last.inverse().compose(odom);
        delta.x_m.hypot(delta.y_m) >= KEYFRAME_M || delta.yaw_rad.abs() >= KEYFRAME_RAD
    });
    if due {
        slam.process(scan, odom, Pose2d::IDENTITY)
            .expect("slam update");
        *keyframe_odom = Some(odom);
    }
    let last = keyframe_odom.expect("first keyframe");
    (due, slam.pose().compose(last.inverse().compose(odom)))
}

/// Loop-closure acceptance score used with `--rebuild-map`.
const REBUILD_LOOP_MIN_SCORE: f64 = 0.75;
/// A loop closure whose relative pose is off the truth by more than this is
/// counted as wrong.
const BAD_CLOSURE_M: f64 = 0.25;

/// Loop-closure edges whose measurement disagrees with the true relative pose
/// of their two keyframes by more than [`BAD_CLOSURE_M`].
fn bad_loop_closures(graph: &rne_slam::PoseGraph, truth: &[Pose2d]) -> usize {
    graph
        .edges()
        .iter()
        .filter(|edge| edge.loop_closure)
        .filter(|edge| {
            let (Some(a), Some(b)) = (truth.get(edge.from), truth.get(edge.to)) else {
                return false;
            };
            let expected = a.inverse().compose(*b);
            (expected.x_m - edge.measurement.x_m).hypot(expected.y_m - edge.measurement.y_m)
                > BAD_CLOSURE_M
        })
        .count()
}

/// Mean position distance between paired poses.
fn mean_position_error(estimates: &[Pose2d], truth: &[Pose2d]) -> f64 {
    estimates
        .iter()
        .zip(truth)
        .map(|(a, b)| (a.x_m - b.x_m).hypot(a.y_m - b.y_m))
        .sum::<f64>()
        / estimates.len().max(1) as f64
}

fn explorer_config(policy: ScorePolicy) -> ExplorerConfig {
    ExplorerConfig {
        frontier: FrontierConfig {
            min_cluster_cells: 8,
        },
        sensor: if flag("--camera-map") {
            SensorModel::camera(camera::RANGE_M, camera::FOV_RAD)
        } else {
            SensorModel {
                range_m: LIDAR_RANGE_M,
                fov_rad: std::f64::consts::TAU,
                rays: 180,
            }
        },
        costmap: costmap_config(),
        policy,
        min_gain_m2: 0.3,
        switch_margin: 0.5,
        hysteresis_radius_m: 1.0,
        escape_radius_m: 0.3,
        // A camera sees a frontier from a distance: no need to drive onto it.
        viewpoint_standoff_m: if flag("--camera-map") && !flag("--no-viewpoints") {
            VIEWPOINT_STANDOFF_M
        } else {
            0.0
        },
    }
}

fn costmap_config() -> CostmapConfig {
    // The margin over the robot's radius absorbs the SLAM estimate's error
    // (a few centimetres, up to about 0.3 m). The camera-map runs are in
    // furnished interiors (`--world drjohnson`, `replicacad`) whose doorways
    // and gaps between furniture a 0.55 m clearance closes, and their SLAM
    // error stays at a few centimetres.
    let margin = if flag("--camera-map") {
        CAMERA_MAP_SAFETY_MARGIN_M
    } else {
        SAFETY_MARGIN_M
    };
    CostmapConfig {
        inscribed_radius_m: ROBOT_RADIUS_M + margin,
        inflation_radius_m: ROBOT_RADIUS_M + margin + 0.4,
        ..CostmapConfig::default()
    }
}

/// Explores the warehouse with `policy` until nothing reachable is left.
#[allow(clippy::too_many_lines)] // TODO(cleanup): split the run loop (175/150 lines)
fn explore(
    name: &'static str,
    policy: ScorePolicy,
    scene: &Scene,
    start: Pose2d,
    render: bool,
) -> Run {
    let (_world, backend, physics_world, spec) = scene_lidar(scene);
    let mut slam = new_slam(grid_size_m(scene, start));
    let view = render::View::for_scene(scene);
    let mut explorer = new_explorer(policy);
    let mut loops = LoopBook::default();
    let mut tracker =
        number_arg("--bare").map(|fraction| camera::Tracker::new(scene, fraction, slam.grid()));
    let mut camera_map = flag("--camera-map").then(|| camera::CameraMap::new(slam.grid()));
    let mut route_log = camera::RouteLog::new(start);
    let mut dumper = camera_map.as_ref().and_then(|m| {
        std::env::args()
            .skip_while(|a| a != "--dump")
            .nth(1)
            .map(|dir| {
                camera::Dumper::new(
                    &format!("{dir}/{}", name.to_lowercase().replace(' ', "_")),
                    &m.grid,
                    start,
                )
            })
    });
    let free_samples = free_samples(scene, start);
    let dt = 1.0 / SCAN_HZ;
    // `--visloc SERVER DIR`: steer on visual SLAM instead (visual.rs).
    let mut visual = visloc_args().map(|(server, dir)| {
        assert!(
            visual::supported(scene),
            "--visloc needs --world replicacad"
        );
        visual::VisualSlam::start(
            &server,
            &std::path::Path::new(&dir).join(name.to_lowercase().replace(' ', "_")),
            start,
        )
    });

    // With `--visloc`, the 3D voxel map and the true surface it is scored
    // against; with `--nbv3d` too, next-best-view goals once the floor is
    // explored (voxels.rs).
    let mut voxel_map = visual
        .as_ref()
        .zip(camera_map.as_ref())
        .map(|(_, m)| voxels::VoxelMap::new(&m.grid));
    let mut surface = voxel_map.as_ref().map(|_| {
        let mesh = std::env::var("RNE_MESH_SCENE").expect("--visloc needs RNE_MESH_SCENE");
        let truth = voxels::SurfaceTruth::new(
            &camera_map.as_ref().expect("camera map").grid,
            &apartment::samples(std::path::Path::new(&mesh)),
            &free_samples,
            start,
            visual::camera_geometry(),
        );
        println!(
            "{name}: {} surface voxels observable from the floor",
            truth.observable_count()
        );
        truth
    });
    let nbv3d = (flag("--nbv3d") || flag("--nbv-random")) && voxel_map.is_some();
    if flag("--nbv-random") {
        if let Some(voxels) = voxel_map.as_mut() {
            voxels.randomize(0x9e37_79b9_7f4a_7c15);
        }
    }
    let nbv_weight = number_arg("--nbv-weight").unwrap_or(voxels::DISTANCE_WEIGHT);
    let nbv_time_s = number_arg("--nbv-time").unwrap_or(voxels::PHASE_TIME_S);
    // The floor plan's exploration finished: time and 3D coverage then.
    let mut floor_done: Option<(f64, f64)> = None;
    let mut nbv_goal: Option<Pose2d> = None;
    let mut nbv_views = 0;

    let mut truth = start;
    let mut odom = Pose2d::IDENTITY;
    let mut keyframe_odom: Option<Pose2d> = None;
    let mut keyframe_truth: Vec<Pose2d> = Vec::new();
    let mut path: Option<Path2d> = None;
    let mut since_plan_s = f64::INFINITY;
    let (mut goals, mut plan_failures, mut failures_in_row) = (0, 0, 0);
    let mut collisions = 0;
    let mut distance_m = 0.0;
    let (mut time_to_90_s, mut distance_to_90_m) = (None, None);
    let mut trail = vec![truth];
    let mut frames = Vec::new();
    let mut done = false;
    let mut step = 0usize;
    let mut backoff_s = 0.0;

    while (step as f64) * dt < MAX_TIME_S {
        let time_s = step as f64 * dt;
        // Sense, and map on keyframes.
        let scan = scan_at(&backend, physics_world, truth, &spec);
        let (keyframe, estimate) = map_keyframe(&mut slam, &scan, odom, &mut keyframe_odom);
        let estimate = visual
            .as_ref()
            .map_or(estimate, visual::VisualSlam::estimate);
        if keyframe {
            keyframe_truth.push(start.inverse().compose(truth));
        }
        if let Some(tracker) = tracker.as_mut() {
            tracker.sense(scene, truth, keyframe, slam.grid(), start);
        }
        match (visual.as_ref(), camera_map.as_mut()) {
            // With `--visloc`, the depth camera every step, at the estimate.
            (Some(v), Some(map)) => {
                map.observe_depth(v.depth(), estimate);
                if let Some(voxels) = voxel_map.as_mut() {
                    voxels.observe(v.depth(), estimate);
                }
                if let Some(surface) = surface.as_mut() {
                    surface.see(v.depth(), start.inverse().compose(v.depth().truth));
                }
            }
            (None, Some(map)) if keyframe => {
                map.observe(&scan, slam.pose(), &SlamConfig::default().scan);
            }
            _ => {}
        }
        loops.note_closures(slam.loop_edge_indices().len());

        // Decide.
        since_plan_s += dt;
        let looking = camera_map.as_mut().and_then(|m| m.look_command(estimate));
        if floor_done.is_some() {
            // Next-best-view goals: a new one once the last is reached.
            if floor_done.is_some_and(|(t, _)| time_s - t > nbv_time_s) {
                done = true;
            } else if looking.is_none() && path.is_none() {
                let grid = &camera_map.as_ref().expect("camera map").grid;
                match voxel_map.as_mut().expect("voxel map").best_view(
                    grid,
                    &costmap_config(),
                    explorer.config().escape_radius_m,
                    estimate,
                    visual::camera_geometry(),
                    nbv_weight,
                ) {
                    Some(view) => {
                        println!(
                            "{name}: {time_s:.0}s 3D surface seen {:.1}%; view {} at ({:.1}, {:.1}) facing {:.0} deg: {} frontier voxels",
                            100.0 * surface.as_ref().map_or(0.0, voxels::SurfaceTruth::coverage),
                            nbv_views + 1,
                            view.pose.x_m,
                            view.pose.y_m,
                            view.pose.yaw_rad.to_degrees(),
                            view.gain_voxels
                        );
                        nbv_views += 1;
                        goals += 1;
                        // Not chosen again, even if a bump cuts the drive short.
                        voxel_map.as_mut().expect("voxel map").tried(view.pose);
                        nbv_goal = Some(view.pose);
                        path = Some(Path2d::from_points(&view.path));
                    }
                    None => done = true,
                }
            }
        } else if looking.is_none() && (path.is_none() || since_plan_s >= REPLAN_S) {
            since_plan_s = 0.0;
            match choose_goal(
                &mut explorer,
                &slam,
                estimate,
                path.as_ref(),
                loops.open_loop_m,
                tracker.as_ref(),
                camera_map.as_ref().map(|m| &m.grid),
            ) {
                Choice::Done if nbv3d => {
                    let seen = surface.as_ref().map_or(0.0, voxels::SurfaceTruth::coverage);
                    println!(
                        "{name}: floor explored at {time_s:.0}s, 3D surface seen {:.1}%; next-best views follow",
                        100.0 * seen
                    );
                    floor_done = Some((time_s, seen));
                    path = None;
                }
                Choice::Done => done = true,
                Choice::Path {
                    path: planned,
                    new_goal,
                    revisit,
                } => {
                    goals += usize::from(new_goal);
                    loops.revisits += usize::from(new_goal && revisit);
                    loops.on_revisit = revisit;
                    path = Some(planned);
                    failures_in_row = 0;
                }
                Choice::NoPath => {
                    plan_failures += 1;
                    failures_in_row += 1;
                    path = None;
                }
            }
        }
        if done || failures_in_row >= MAX_PLAN_FAILURES {
            break;
        }

        // Act.
        let (linear, angular, reached) = looking.map_or_else(
            || command(&mut backoff_s, path.as_ref(), estimate, dt),
            |(linear, angular)| (linear, angular, false),
        );
        if reached {
            explorer.clear_goal();
            path = None;
            if let Some(map) = camera_map.as_mut() {
                match nbv_goal.take() {
                    Some(view) => map.look_to(view.yaw_rad),
                    None => map.look_around(estimate),
                }
            }
        }
        if let Some(v) = visual.as_mut() {
            // The base follows the command with bounded acceleration, for
            // the IMU; a bump stops it.
            let (next, bumped) = v.drive(truth, linear, angular, dt, |x, y| {
                scene.collides(x, y, ROBOT_RADIUS_M)
            });
            if bumped {
                collisions += 1;
                if backoff_s <= 0.0 {
                    backoff_s = BACKOFF_S;
                    explorer.clear_goal();
                    path = None;
                }
            }
            let step_m = (next.x_m - truth.x_m).hypot(next.y_m - truth.y_m);
            distance_m += step_m;
            loops.drive(step_m);
            truth = next;
        } else {
            let next = integrate(truth, linear, angular, dt);
            if scene.collides(next.x_m, next.y_m, ROBOT_RADIUS_M) {
                collisions += 1;
                // A bump: turning in place is still allowed; back off, and
                // choose a goal afresh from wherever that leaves the robot.
                truth.yaw_rad = next.yaw_rad;
                if backoff_s <= 0.0 {
                    backoff_s = BACKOFF_S;
                    explorer.clear_goal();
                    path = None;
                }
            } else {
                let step_m = (next.x_m - truth.x_m).hypot(next.y_m - truth.y_m);
                distance_m += step_m;
                loops.drive(step_m);
                truth = next;
            }
        }
        odom = odom.compose(drifting_increment(trail[trail.len() - 1], truth));
        trail.push(truth);
        route_log.record(truth);

        let coverage = coverage(
            camera_map.as_ref().map_or(slam.grid(), |m| &m.grid),
            &free_samples,
        );
        if coverage >= 0.9 && time_to_90_s.is_none() {
            time_to_90_s = Some(time_s);
            distance_to_90_m = Some(distance_m);
        }
        if let (Some(d), Some(m), true) =
            (dumper.as_mut(), camera_map.as_ref(), step.is_multiple_of(2))
        {
            d.record(
                time_s,
                &m.grid,
                truth,
                explorer.current().map(|c| c.goal),
                path.as_ref(),
                coverage,
                looking.is_some(),
            );
        }
        if render && step.is_multiple_of(FRAME_EVERY_STEPS) {
            frames.push(snapshot(
                &view,
                start,
                &slam,
                &scan,
                truth,
                estimate,
                &trail,
                path.as_ref(),
                explorer.current().map(|c| c.goal),
                time_s,
                distance_m,
                coverage,
            ));
        }
        step += 1;
    }

    let time_s = step as f64 * dt;
    let coverage = coverage(
        camera_map.as_ref().map_or(slam.grid(), |m| &m.grid),
        &free_samples,
    );
    let estimate = slam.pose();
    if render {
        let scan = scan_at(&backend, physics_world, truth, &spec);
        frames.push(snapshot(
            &view, start, &slam, &scan, truth, estimate, &trail, None, None, time_s, distance_m,
            coverage,
        ));
    }
    if let Some(d) = dumper.as_ref() {
        d.finish();
    }
    if let Some(surface) = surface.as_ref() {
        let known = voxel_map.as_ref().map_or(0, voxels::VoxelMap::known);
        let floor = floor_done.map_or(String::new(), |(t, seen)| {
            format!(
                "; {:.1}% when the floor was explored at {t:.0}s, then {nbv_views} next-best views",
                100.0 * seen
            )
        });
        println!(
            "{name}: 3D surface seen {:.1}% of the observable{floor}; {known} voxels known",
            100.0 * surface.coverage()
        );
    }
    if let Some(v) = visual {
        let (mean, max) = v.error();
        println!(
            "{name}: visual SLAM estimate error mean {mean:.3} m, max {max:.3} m, {} mapper corrections",
            v.corrections
        );
        v.finish();
    }
    if let Some(out) = std::env::args().skip_while(|a| a != "--route-out").nth(1) {
        route_log.write(std::path::Path::new(&format!(
            "{out}.{}",
            name.to_lowercase().replace(' ', "_")
        )));
    }
    let trajectory_error_m = mean_position_error(slam.graph().nodes(), &keyframe_truth);
    let bad_closures = bad_loop_closures(slam.graph(), &keyframe_truth);
    log_submap_rejections(&slam);
    let truth_map = start.inverse().compose(truth);
    let hash = state_hash(slam.grid(), slam.graph().nodes(), truth);
    Run {
        name,
        time_s,
        distance_m,
        coverage,
        time_to_90_s,
        distance_to_90_m,
        goals,
        plan_failures,
        collisions,
        loop_closures: slam.loop_edge_indices().len(),
        bad_closures,
        revisits: loops.revisits,
        revisit_m: loops.revisit_m,
        trajectory_error_m,
        odometry_error_m: (odom.x_m - truth_map.x_m).hypot(odom.y_m - truth_map.y_m),
        camera: tracker.as_ref().map(|t| t.result(dt)),
        done,
        hash,
        frames,
    }
}

/// The scene in a Rapier world, and the robot's 4 m LiDAR. The ECS world
/// is returned so it outlives the physics bodies synced from it.
fn scene_lidar(scene: &Scene) -> (rne_ecs::World, RapierBackend, PhysicsWorldId, LidarSpec) {
    let mut world = rne_ecs::World::new();
    let mut backend = RapierBackend::new();
    let physics_world = backend
        .create_world(PhysicsWorldDesc::default())
        .expect("physics world");
    scene.spawn(&mut world);
    backend
        .sync_from_ecs(&mut world, physics_world)
        .expect("sync");
    step_physics(
        &mut backend,
        &mut world,
        physics_world,
        SimDuration::from_hertz(Hertz::new(SCAN_HZ)),
    )
    .expect("step");
    let spec = LidarSpec {
        ray_count: 360,
        min_angle_rad: -std::f64::consts::PI,
        max_angle_rad: std::f64::consts::PI,
        max_range_m: LIDAR_RANGE_M,
        height_offset_m: 0.0,
        ..LidarSpec::default()
    };
    (world, backend, physics_world, spec)
}

/// `Slam2d` on an empty grid, rebuilding its map after loop closures with
/// `--rebuild-map`. The map frame is the robot's odometry frame:
/// it starts at the origin and does not know where in the warehouse it is.
/// Side of the square SLAM grid, centred on the start: twice the farthest
/// corner of the scene from it, plus a margin, in steps of 4 m.
fn grid_size_m(scene: &Scene, start: Pose2d) -> f64 {
    let (min_x, max_x, min_z, max_z) = scene.interior;
    let reach = [
        (min_x, min_z),
        (min_x, max_z),
        (max_x, min_z),
        (max_x, max_z),
    ]
    .iter()
    .map(|(x, z)| (x - start.x_m).hypot(z - start.y_m))
    .fold(0.0, f64::max);
    (2.0 * (reach + 2.0) / 4.0).ceil() * 4.0
}

fn new_slam(grid_m: f64) -> Slam2d {
    let template = OccupancyGrid::new(
        (grid_m / RESOLUTION_M) as usize,
        (grid_m / RESOLUTION_M) as usize,
        RESOLUTION_M,
        Pose2d::new(-0.5 * grid_m, -0.5 * grid_m, 0.0),
    )
    .expect("grid");
    let rebuild = flag("--rebuild-map");
    // Rebuilding spreads a wrong loop closure over the whole map, so it pairs
    // with a stricter acceptance score (P2: 0.55 accepted wrong closures even
    // in the warehouse; 0.75 accepted none there).
    let default_score = if rebuild {
        REBUILD_LOOP_MIN_SCORE
    } else {
        SlamConfig::default().loop_min_score
    };
    let mut slam = Slam2d::new(
        template,
        SlamConfig {
            max_beams: 360,
            loop_min_score: number_arg("--loop-min-score").unwrap_or(default_score),
            ..SlamConfig::default()
        },
    );
    if rebuild {
        slam.rebuild_map_on_loop_closure();
    }
    if flag("--submap-loops") {
        slam.close_loops_against_submaps(SubmapLoopConfig::default());
    }
    slam
}

/// Prints why submap loop closures were rejected, with `--submap-loops`.
fn log_submap_rejections(slam: &Slam2d) {
    if flag("--submap-loops") {
        let [score, degenerate, large, unconfirmed] = slam.submap_loop_rejections();
        eprintln!(
            "  submap closures rejected: {score} low score, {degenerate} degenerate, \
             {large} too large, {unconfirmed} unconfirmed"
        );
    }
}

/// Loop-closure bookkeeping for revisits: the distance driven since the last
/// closure, and what revisiting cost.
#[derive(Default)]
struct LoopBook {
    closures: usize,
    open_loop_m: f64,
    on_revisit: bool,
    revisits: usize,
    revisit_m: f64,
}

impl LoopBook {
    /// Resets the open-loop distance when SLAM has accepted a new closure.
    fn note_closures(&mut self, closures: usize) {
        if closures > self.closures {
            self.closures = closures;
            self.open_loop_m = 0.0;
        }
    }

    fn drive(&mut self, step_m: f64) {
        self.open_loop_m += step_m;
        if self.on_revisit {
            self.revisit_m += step_m;
        }
    }
}

/// The outcome of asking the explorer where to go.
enum Choice {
    Done,
    /// Drive this path; `new_goal` when the goal differs from the current
    /// path's, `revisit` when it goes back to close a loop.
    Path {
        path: Path2d,
        new_goal: bool,
        revisit: bool,
    },
    /// The chosen goal has no path (the explorer's goal is cleared).
    NoPath,
}

fn choose_goal(
    explorer: &mut Explorer,
    slam: &Slam2d,
    estimate: Pose2d,
    current: Option<&Path2d>,
    open_loop_m: f64,
    tracker: Option<&camera::Tracker>,
    explored: Option<&OccupancyGrid>,
) -> Choice {
    // With `--camera-map`, the frontiers are those of what the camera has
    // seen; otherwise of the SLAM map.
    let grid = explored.unwrap_or(slam.grid());
    // With `--camera-aware`, routes past walls the camera cannot track on
    // cost more.
    let camera = tracker
        .filter(|_| flag("--camera-aware"))
        .map(|t| t.model(grid));
    // With `--dopt`, revisits are scored on the pose graph's loop closures
    // (effective resistance) instead of the trajectory length.
    let loops: Vec<(usize, usize)> = if flag("--dopt") {
        slam.graph()
            .edges()
            .iter()
            .filter(|edge| edge.loop_closure)
            .map(|edge| (edge.from, edge.to))
            .collect()
    } else {
        Vec::new()
    };
    let decision = match camera.as_ref() {
        Some(model) => explorer.decide_localizable(
            grid,
            estimate,
            model,
            &LocalizabilityConfig {
                min_score: 1.0,
                ..LocalizabilityConfig::default()
            },
        ),
        None => {
            explorer.decide_with_graph(grid, estimate, slam.graph().nodes(), &loops, open_loop_m)
        }
    }
    .expect("decide");
    let (candidate, revisit) = match decision {
        Decision::Goal(candidate) => (candidate, false),
        Decision::Revisit(candidate) => (candidate, true),
        Decision::Done => return Choice::Done,
    };
    let new_goal = !current.and_then(Path2d::goal).is_some_and(|goal| {
        (goal.x_m - candidate.goal.x_m).hypot(goal.y_m - candidate.goal.y_m) < 1e-9
    });
    // The explorer's own reachability gives the path, so the goal it chose is
    // always one the robot can drive to.
    match explorer.path_to(grid, candidate.goal_cell) {
        Some(mut points) => {
            points[0] = Vec3::new(estimate.x_m, estimate.y_m, 0.0);
            Choice::Path {
                path: Path2d::from_points(&points),
                new_goal,
                revisit,
            }
        }
        None => {
            explorer.clear_goal();
            Choice::NoPath
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn snapshot(
    view: &render::View,
    start: Pose2d,
    slam: &Slam2d,
    scan: &LaserScan2d,
    truth: Pose2d,
    estimate: Pose2d,
    trail: &[Pose2d],
    path: Option<&Path2d>,
    goal: Option<Pose2d>,
    time_s: f64,
    distance_m: f64,
    coverage: f64,
) -> render::Snapshot {
    let grid = slam.grid();
    let frontier_cells = extract_frontiers(
        grid,
        &FrontierConfig {
            min_cluster_cells: 8,
        },
    )
    .into_iter()
    .flat_map(|frontier| frontier.cells)
    .map(|cell| grid.grid_to_world(cell))
    .map(|p| (p.x, p.y))
    .collect();
    render::Snapshot {
        cells: grid_values(grid, start, view),
        frontier_m: frontier_cells,
        scan_m: scan_points(scan, truth),
        truth,
        estimate,
        trail: trail.to_vec(),
        path_m: path
            .map(|p| p.waypoints().iter().map(|w| (w.x_m, w.y_m)).collect())
            .unwrap_or_default(),
        goal,
        time_s,
        distance_m,
        coverage,
    }
}

/// The part of the map the picture shows, as `-1` / `0` / `100`, row-major.
fn grid_values(grid: &OccupancyGrid, start: Pose2d, view: &render::View) -> render::MapCells {
    let (min_x, max_x, min_z, max_z) = view.bounds;
    let corners = [
        (min_x, min_z),
        (max_x, min_z),
        (max_x, max_z),
        (min_x, max_z),
    ]
    .map(|(x, z)| {
        let local = grid
            .origin()
            .inverse_transform_point(start.inverse().transform_point(Vec3::new(x, z, 0.0)));
        (local.x / grid.resolution_m(), local.y / grid.resolution_m())
    });
    let clamp_x = |v: f64| v.clamp(0.0, grid.width() as f64) as usize;
    let clamp_y = |v: f64| v.clamp(0.0, grid.height() as f64) as usize;
    let x0 = clamp_x(
        corners
            .iter()
            .map(|c| c.0)
            .fold(f64::INFINITY, f64::min)
            .floor(),
    );
    let x1 = clamp_x(
        corners
            .iter()
            .map(|c| c.0)
            .fold(f64::NEG_INFINITY, f64::max)
            .ceil(),
    );
    let y0 = clamp_y(
        corners
            .iter()
            .map(|c| c.1)
            .fold(f64::INFINITY, f64::min)
            .floor(),
    );
    let y1 = clamp_y(
        corners
            .iter()
            .map(|c| c.1)
            .fold(f64::NEG_INFINITY, f64::max)
            .ceil(),
    );
    let mut values = Vec::with_capacity((x1 - x0) * (y1 - y0));
    for y in y0..y1 {
        for x in x0..x1 {
            values.push(grid.cell_value(GridCoord {
                x: x as isize,
                y: y as isize,
            }));
        }
    }
    let resolution = grid.resolution_m();
    render::MapCells {
        width: x1 - x0,
        height: y1 - y0,
        resolution_m: resolution,
        origin: grid.origin().compose(Pose2d::new(
            x0 as f64 * resolution,
            y0 as f64 * resolution,
            0.0,
        )),
        values,
    }
}

/// A heading-first follower: turn in place toward the path when facing away
/// from it, otherwise drive and steer toward the lookahead point.
fn follow(path: &Path2d, pose: Pose2d) -> (f64, f64, bool) {
    let Some(goal) = path.goal() else {
        return (0.0, 0.0, true);
    };
    let position = Vec3::new(pose.x_m, pose.y_m, 0.0);
    let to_goal = (goal.x_m - pose.x_m).hypot(goal.y_m - pose.y_m);
    if to_goal <= GOAL_TOLERANCE_M {
        return (0.0, 0.0, true);
    }
    let arc = path.closest_point(position).map_or(0.0, |c| c.arc_length_m);
    let target = path
        .point_at_distance(arc + LOOKAHEAD_M)
        .unwrap_or(Vec3::new(goal.x_m, goal.y_m, 0.0));
    let heading_error = wrap((target.y - pose.y_m).atan2(target.x - pose.x_m) - pose.yaw_rad);
    let angular = (2.0 * heading_error).clamp(-MAX_TURN_RAD_S, MAX_TURN_RAD_S);
    if heading_error.abs() > 0.8 {
        return (0.0, angular, false);
    }
    let slow = (to_goal / 0.6).clamp(0.3, 1.0);
    (MAX_SPEED_M_S * heading_error.cos() * slow, angular, false)
}

fn integrate(pose: Pose2d, linear: f64, angular: f64, dt: f64) -> Pose2d {
    let yaw = pose.yaw_rad + 0.5 * angular * dt;
    Pose2d::new(
        pose.x_m + linear * dt * yaw.cos(),
        pose.y_m + linear * dt * yaw.sin(),
        wrap(pose.yaw_rad + angular * dt),
    )
}

fn wrap(angle: f64) -> f64 {
    (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// The odometry increment between two true poses, with a 2 % scale error and
/// a yaw bias, as in example 127.
fn drifting_increment(from: Pose2d, to: Pose2d) -> Pose2d {
    let delta = from.inverse().compose(to);
    let travelled = delta.x_m.hypot(delta.y_m);
    Pose2d::new(
        delta.x_m * 1.02,
        delta.y_m * 1.02,
        delta.yaw_rad * 1.03 + 0.004 * travelled,
    )
}

/// Points of the scene's free floor every 10 cm, in the map frame.
fn free_samples(scene: &Scene, start: Pose2d) -> Vec<Vec3> {
    if scene.name == "drjohnson" || scene.name == "replicacad" {
        return reachable_samples(scene, start);
    }
    let (min_x, max_x, min_z, max_z) = scene.interior;
    let step = 0.1;
    let mut samples = Vec::new();
    let mut z = min_z + 0.5 * step;
    while z < max_z {
        let mut x = min_x + 0.5 * step;
        while x < max_x {
            if !scene.collides(x, z, 0.0) {
                samples.push(start.inverse().transform_point(Vec3::new(x, z, 0.0)));
            }
            x += step;
        }
        z += step;
    }
    samples
}

/// Floor samples every 0.1 m reachable from the start without crossing a
/// footprint (checked at each sample and between neighbours): for a scene
/// whose footprints only outline its floor, as `drjohnson`'s do.
fn reachable_samples(scene: &Scene, start: Pose2d) -> Vec<Vec3> {
    let step = 0.1;
    let mut seen = std::collections::HashSet::new();
    let mut queue = std::collections::VecDeque::from([(0_i64, 0_i64)]);
    seen.insert((0_i64, 0_i64));
    let mut samples = Vec::new();
    while let Some((i, j)) = queue.pop_front() {
        let (x, z) = (start.x_m + i as f64 * step, start.y_m + j as f64 * step);
        samples.push(start.inverse().transform_point(Vec3::new(x, z, 0.0)));
        for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            let (ni, nj) = (i + di, j + dj);
            let (nx, nz) = (start.x_m + ni as f64 * step, start.y_m + nj as f64 * step);
            let (mx, mz) = (0.5 * (x + nx), 0.5 * (z + nz));
            if !seen.contains(&(ni, nj))
                && !scene.collides(nx, nz, 0.02)
                && !scene.collides(mx, mz, 0.02)
            {
                seen.insert((ni, nj));
                queue.push_back((ni, nj));
            }
        }
    }
    samples
}

/// Share of the true free floor the map knows (free or occupied).
fn coverage(grid: &OccupancyGrid, samples: &[Vec3]) -> f64 {
    let known = samples
        .iter()
        .filter(|p| grid.world_to_grid(**p).is_some_and(|c| grid.is_known(c)))
        .count();
    known as f64 / samples.len().max(1) as f64
}

fn state_hash(grid: &OccupancyGrid, nodes: &[Pose2d], truth: Pose2d) -> u64 {
    // FNV-1a over the map's log-odds, the SLAM nodes and the final pose.
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    let mut eat = |bytes: &[u8]| {
        for byte in bytes {
            hash ^= u64::from(*byte);
            hash = hash.wrapping_mul(0x0100_0000_01b3);
        }
    };
    for value in grid.log_odds() {
        eat(&value.to_le_bytes());
    }
    for node in nodes.iter().chain(std::iter::once(&truth)) {
        eat(&node.x_m.to_le_bytes());
        eat(&node.y_m.to_le_bytes());
        eat(&node.yaw_rad.to_le_bytes());
    }
    hash
}

fn base_transform(pose: Pose2d) -> Transform3 {
    // The SLAM plane is (x, z) with yaw turning x toward z, which is a
    // rotation of -yaw about +y.
    Transform3::from_translation_rotation(
        Vec3::new(pose.x_m, LIDAR_HEIGHT_M, pose.y_m),
        Quat::from_rotation_y(-pose.yaw_rad),
    )
}

fn scan_at(
    backend: &RapierBackend,
    physics_world: PhysicsWorldId,
    pose: Pose2d,
    spec: &LidarSpec,
) -> LaserScan2d {
    let base = base_transform(pose);
    let cloud = sample_lidar(backend, physics_world, &base, spec);
    cloud_to_scan(&cloud, &base, spec)
}

/// Bins a world-frame point cloud into a planar scan in the base frame.
///
/// A beam with no return gets a range past the maximum, so the map clears
/// free space along it. A bin left empty only because its neighbours took
/// the returns (binning, not open space) is left infinite instead, which the
/// map skips: clearing it would carve free space through a wall.
fn cloud_to_scan(cloud: &PointCloud, base_world: &Transform3, spec: &LidarSpec) -> LaserScan2d {
    let count = spec.ray_count.max(1) as usize;
    let increment = (spec.max_angle_rad - spec.min_angle_rad) / count as f64;
    let no_return = 2.0 * spec.max_range_m;
    let mut ranges = vec![no_return; count];
    let inverse = rne_math::Transform3 {
        translation: base_world.translation,
        rotation: base_world.rotation,
        scale: base_world.scale,
    }
    .inverse();
    for point in &cloud.points_m {
        let local = inverse.transform_point(*point);
        let range = local.x.hypot(local.z);
        if range < spec.min_range_m || range > spec.max_range_m {
            continue;
        }
        let angle = local.z.atan2(local.x);
        let index = (((angle - spec.min_angle_rad) / increment).round() as isize)
            .rem_euclid(count as isize) as usize;
        ranges[index] = ranges[index].min(range);
    }
    let hit = |i: usize| ranges[i] <= spec.max_range_m;
    let gaps: Vec<usize> = (0..count)
        .filter(|&i| !hit(i) && (hit((i + count - 1) % count) || hit((i + 1) % count)))
        .collect();
    for i in gaps {
        ranges[i] = f64::INFINITY;
    }
    LaserScan2d {
        time_s: 0.0,
        frame: rne_nav::FrameId::new("lidar"),
        angle_min_rad: spec.min_angle_rad,
        angle_increment_rad: increment,
        range_min_m: spec.min_range_m,
        range_max_m: spec.max_range_m,
        ranges_m: ranges,
    }
}

/// The scan's returns in the world, at the true pose.
fn scan_points(scan: &LaserScan2d, pose: Pose2d) -> Vec<(f64, f64)> {
    scan.ranges_m
        .iter()
        .enumerate()
        .filter(|(_, range)| **range <= scan.range_max_m)
        .map(|(beam, range)| {
            let angle = scan.angle_min_rad + scan.angle_increment_rad * beam as f64;
            let p = pose.transform_point(Vec3::new(range * angle.cos(), range * angle.sin(), 0.0));
            (p.x, p.y)
        })
        .collect()
}

fn report(runs: &[&Run]) {
    println!(
        "{:<18} {:>6} {:>8} {:>7} {:>9} {:>9} {:>5} {:>6} {:>5} {:>9} {:>8} {:>8} {:>9}",
        "policy",
        "time",
        "distance",
        "mapped",
        "90% time",
        "90% dist",
        "goals",
        "nopath",
        "coll",
        "loops/bad",
        "SLAM err",
        "odom err",
        "revisits"
    );
    let camera = runs.iter().any(|r| r.camera.is_some());
    for run in runs {
        println!(
            "{:<18} {:>5.0}s {:>7.1}m {:>6.1}% {:>9} {:>9} {:>5} {:>6} {:>5} {:>9} {:>7.3}m {:>7.2}m {:>3}/{:>4.1}m{}",
            run.name,
            run.time_s,
            run.distance_m,
            100.0 * run.coverage,
            run.time_to_90_s
                .map_or("-".to_string(), |t| format!("{t:.0}s")),
            run.distance_to_90_m
                .map_or("-".to_string(), |d| format!("{d:.1}m")),
            run.goals,
            run.plan_failures,
            run.collisions,
            format!("{}/{}", run.loop_closures, run.bad_closures),
            run.trajectory_error_m,
            run.odometry_error_m,
            run.revisits,
            run.revisit_m,
            if run.done { "" } else { "  (not done)" },
        );
        if let (true, Some((losses, lost_s))) = (camera, run.camera) {
            println!(
                "{:<18} camera lost track {losses} times, {lost_s:.0} s in all",
                ""
            );
        }
    }
}

/// The gates every run must pass, baseline included. Not every corner of
/// the floor can be seen: the 0.75 m strip between the north pallets and the
/// wall is narrower than the robot plus its clearance, and the LiDAR at
/// 0.5 m cannot see over the pallets. Over eight starts the lowest
/// coverage measured was 93.0 % (nearest frontier), so the gate is 92 %.
fn check(run: &Run) {
    assert!(run.done, "{}: exploration did not finish", run.name);
    assert!(
        run.coverage >= 0.92,
        "{}: mapped only {:.1}% of the floor",
        run.name,
        100.0 * run.coverage
    );
    assert_eq!(run.collisions, 0, "{}: collided", run.name);
    assert!(
        run.trajectory_error_m < 0.3,
        "{}: SLAM trajectory error {:.3} m",
        run.name,
        run.trajectory_error_m
    );
}
