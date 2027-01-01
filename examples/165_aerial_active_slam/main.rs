//! Aerial active SLAM: a drone explores the `ReplicaCAD` apartment in 3D
//! with a stereo camera and an IMU, then finds somewhere flat and lands
//! (`docs/PLAN_ACTIVE_SLAM.md`, "Flying").
//!
//! The mission: take off from a pad to 1 m, turn once round, then fly to
//! next-best views in 3D until none sees enough of the unknown (or the time
//! is up), then pick the nearest landing site the map shows and land on it.
//! Everything the drone decides comes from its own map ([`map3d`]: a voxel
//! map from its depth camera at its estimated pose) and its estimate (the
//! truth, or visloc-rs visual-inertial SLAM with `--visloc`, [`rig`]).
//! Ground truth only scores the run ([`world`]): the share of the surface
//! the camera could see that it did see, collisions, and whether the drone
//! came down on a flat spot.
//!
//! ```text
//! RNE_MESH_SCENE=stage.glb cargo run --release -p aerial_active_slam --example 165_aerial_active_slam -- \
//!   [--visloc ../visloc-rs/target/release/examples/basalt_vio_stream_server] [--out DIR] \
//!   [--time 240] [--nbv-weight W] [--city target/plateau/tokyo23 [--movers] [--drones N [--meet [--meet-drift 0.45] [--simulate SEED]]]] [--revisit-after M]
//! ```
//!
//! The stage is `ReplicaCAD`'s (as for example 164's `--world replicacad`;
//! not committed), or with `--city DIR` a PLATEAU block of Shibuya
//! ([`city`]; tiles from `scripts/fetch_plateau_tokyo.py --textures
//! --texture-size 1024`), flown at city scale ([`scale::CITY`]). `--time S` bounds the exploration (default 240 s);
//! `--nbv-weight W` picks views by the frontier voxels they promise less W
//! for every metre there (the apartment's default, with 15); the city's
//! default is the voxels over the metres there plus 12
//! ([`scale::ViewScore`]). `--revisit-after M` flies back to an earlier view every
//! M metres for visloc-rs to close a loop (330 over the city, off in the
//! apartment). `--movers` puts cars and people on the city's roads
//! ([`movers`]). `--drones N` flies N drones over the city on one shared
//! map, each from its own pad; with `--meet` (and `--visloc`) a revisit
//! flies to another drone's view and matches the camera to that drone's
//! frame, so each estimate becomes a pose-graph prior for the other's
//! server (`meet`); a drone that has drifted `--meet-drift D` metres
//! (0.45) since its last meeting also flies to another drone's view
//! nearby. `--simulate SEED` flies such a fleet in minutes, without a GPU
//! and without visloc-rs, on a stand-in for its estimates and matches
//! ([`simulated`]): for comparing planners over many flights
//! (`tools/aerial_simulate.py`). `--drag K` slows the drones by K times their
//! airspeed (1/s; about 0.25 for a small quadrotor), and with it `--wind W`
//! blows a steady wind of W m/s towards +x and `--gust G` gusts of G m/s
//! (standard deviation) round it ([`air`]); without them the air does
//! nothing. The run goes to `DIR` (default
//! `target/aerial_active_slam`) as a `EuRoC` tree that
//! `tools/visual_active_slam_tsdf.py` takes (each drone's in `DIR/droneN`).

mod air;
mod avoid;
mod city;
mod map3d;
mod movers;
mod rig;
mod scale;
mod simulated;
mod views;
mod world;

use air::{Air, Gusts};
use avoid::Mover;
use map3d::{CameraModel, Landing, View, VoxelMap};
use rig::{PeerMatch, Rig, Snapshot, Source};
use rne_math::{Quat, Vec3};
use rne_world::Transform3;
use scale::{scale, ViewScore};
use simulated::{Simulation, Worth};
use std::collections::BTreeMap;
use std::path::PathBuf;
use world::{Coverage, Stage};

/// The take-off pad (example 164's start) and heading.
const PAD: (f64, f64) = (-2.2, -4.0);
const PAD_YAW_RAD: f64 = 0.0;
/// Control period.
const CONTROL_S: f64 = 0.1;
const ARRIVE_RAD: f64 = 0.15;
const HOLD_S: f64 = 0.5;
/// How straight down (cosine from the vertical) a contact while descending
/// must be to count as a touchdown.
const TOUCHDOWN_COS: f64 = 0.7;
/// A landing is flat if the ground under the legs is within this (m).
const FLAT_M: f64 = 0.05;
/// Time after `--time` for the flight to the landing site and the descent.
const LANDING_TIME_S: f64 = 120.0;
/// An image with less of it textured than this shows the VIO next to
/// nothing (a dark wall, a plain roof): it then drifts by metres within
/// seconds. About one image in fifty of a flight over the city is.
const BLANK_SHARE: f64 = 0.05;
/// A drone hovering to close a loop that has seen nothing for this long
/// leaves. (One exploring moves on by itself before it drifts.)
const BLANK_S: f64 = 0.5;

impl Phase {
    fn name(&self) -> &'static str {
        match self {
            Phase::TakeOff => "taking off",
            Phase::LookAround { .. } => "looking around",
            Phase::Explore { .. } => "exploring",
            Phase::Revisit { .. } => "revisiting for a loop",
            Phase::Approach { .. } => "flying to the landing site",
            Phase::Descend { .. } => "descending",
            Phase::Landed => "landed",
        }
    }
}

enum Phase {
    TakeOff,
    LookAround {
        turns: u32,
    },
    Explore {
        view: Option<(View, f64)>,
        held_s: f64,
    },
    /// Back to an earlier view (`anchor`) to close a loop: `since` the
    /// start, `held_s` there, and the fixes counted on setting off. To
    /// another drone's view (`peer`) only a meeting that corrects this drone
    /// counts: its own loops close every few seconds and would turn it back
    /// before it got there.
    Revisit {
        anchor: Anchor,
        path: Vec<Vec3>,
        since: f64,
        held_s: f64,
        peer: bool,
        corrections: usize,
    },
    /// To the point over the landing site, turning there to `yaw_rad`,
    /// where the camera has the most to track on the way down.
    Approach {
        site: Vec3,
        path: Vec<Vec3>,
        yaw_rad: f64,
    },
    Descend {
        site: Vec3,
    },
    Landed,
}

/// A view the drone flies past without stopping, on its way to the next. It
/// faced it when it chose the next, and turns away from then on.
struct Passing {
    position: Vec3,
    /// How near it has come.
    nearest_m: f64,
    /// The waypoints of the path to the next view from here on.
    ahead: usize,
}

impl Passing {
    /// Whether the drone, now at `at`, is past the view: it reached it, or
    /// cut the corner and gets no nearer. Then only the `path` from there
    /// on is left: it may lead back the same way, and the drone would take
    /// that for the way there and fly to and fro.
    fn passed(&mut self, at: Vec3, path: &mut Vec<Vec3>) -> bool {
        let off_m = (self.position - at).length();
        if off_m > scale().arrive_m && off_m <= self.nearest_m + PASSING_SLACK_M {
            self.nearest_m = off_m.min(self.nearest_m);
            return false;
        }
        path.drain(..path.len().saturating_sub(self.ahead));
        true
    }

    /// Which way the `path` leads on from the view.
    fn onward(&self, path: &[Vec3]) -> Vec3 {
        let next = &path[path.len().saturating_sub(self.ahead)..];
        carrot(next, self.position, scale().lookahead_m).1
    }
}

/// A drone this much farther (m) from the view it flies past than it was is
/// past it.
const PASSING_SLACK_M: f64 = 0.05;

/// A place the drone held a view from (on the estimate), to come back to.
#[derive(Clone, Copy)]
struct Anchor {
    position: Vec3,
    yaw_rad: f64,
    time_s: f64,
}

/// An anchor this old at least is worth coming back to (a loop with a
/// newer one is one the tracker never lost).
const ANCHOR_AGE_S: f64 = 40.0;

/// Meetings (`--meet`): a drone tries to match its camera to another's
/// frame this often (s), to frames whose estimated camera was within
/// `MEET_RANGE_M` and faced within `MEET_ANGLE_RAD` of its own (a revisit
/// flies to such a frame's pose: across a street, a frame a few metres off
/// already sees other walls).
const MEET_EVERY_S: f64 = 2.0;
/// With meetings, each server weighs a prior as if its noise were this
/// much of its own (visloc-rs's `--prior-sigma-scale`), and still drops it
/// past three of its own: the graph takes the VIO between keyframes to
/// 0.01 m (tight, so it drops false loops), which over the 500 or so
/// keyframes of 200 m allows 0.22 m of drift where the VIO drifts a metre;
/// at its own 0.2 m a prior corrected half of that, at a quarter of it most.
const MEET_PRIOR_SCALE: f64 = 0.25;
const MEET_RANGE_M: f64 = 3.0;
/// The times a frame is tried: the first is where it comes into range,
/// often too far off to match, and a revisit then hovers at its view.
const MEET_TRIES: usize = 5;
const MEET_ANGLE_RAD: f64 = 0.3;
/// A drone keeps a frame for the others every this many metres or radians
/// of turn on its estimate.
const SNAPSHOT_SPACING_M: f64 = 4.0;
const SNAPSHOT_TURN_RAD: f64 = 0.35;
/// A match placing the drone further than this from its estimate is
/// taken for a false one (m).
const MEET_GATE_M: f64 = 4.0;
/// The same for a match no frame next to it could check. In 17 full flights
/// 55 such matches were true and within 0.93 m of the estimate; the one bad
/// one lay 3.8 m off and took the drone's estimate along.
const MEET_UNCHECKED_GATE_M: f64 = 1.5;
/// A meeting is checked against the other drone's frame next to the one
/// matched (kept within `MEET_CHECK_M` and facing within
/// `MEET_CHECK_RAD` of it): the two matches, each placing this drone by
/// one of the other's frames, must agree within `MEET_AGREE_M`, or the
/// meeting is taken for a bad match (few, badly spread points) and dropped.
/// But not by a match of fewer points than its own ([`Check::Outvoted`]): in
/// a full flight a true one of 83 was dropped for a neighbour's of 39, 0.4 m
/// off.
/// The other's two frames are a few metres apart on its odometry, which
/// over that stretch is good to centimetres.
const MEET_CHECK_M: f64 = 8.0;
const MEET_CHECK_RAD: f64 = 0.6;
const MEET_AGREE_M: f64 = 0.3;
/// The nearest frames tried for that check, until one matches: with one,
/// the check missed most bad matches because that frame did not match.
const MEET_CHECK_FRAMES: usize = 2;
/// A revisit that found nothing at its view rules out, for that drone, the
/// views this close to it (m) and facing within this of it (rad): the frames
/// kept next to it show the same wall.
const FAILED_NEAR_M: f64 = 3.0;
const FAILED_ANGLE_RAD: f64 = 0.6;
/// The points that must agree for a match (visloc-rs's `--match-inliers`),
/// and for one a match is checked against. Kept images of plain facades
/// have too few corners for 30 even seen again from the same place; matches
/// of 20 to 30 were off by 0.3 m at most, and images of other places never
/// agreed on 10. A check against that few would drop good matches.
const MEET_INLIERS: usize = 20;
const MEET_CHECK_INLIERS: usize = 30;
/// The weakest corners a match uses, as a share of the strongest one's
/// response, and how far off its points may be (m; the depth images end at
/// 65). By the server's own 0.01 and 40 m, a view of dark paving under a
/// skyline keeps too few points to match, seen again from the same place.
const MEET_QUALITY: f64 = 0.003;
const MEET_DEPTH_M: f64 = 64.0;
/// How far off a match is by itself (m, degrees), and how far a drone's
/// estimate is taken to drift per metre flown since its last fix: the
/// noise each drone's server is told.
const MATCH_SIGMA_M: f64 = 0.15;
const MATCH_SIGMA_DEG: f64 = 2.0;
const DRIFT_PER_M: f64 = 0.004;
/// A drone's own loops do not bound its drift (they close to frames a few
/// seconds old), only a meeting does. So a drone that has drifted this far
/// since its last meeting (m, at `DRIFT_PER_M`) flies to another drone's
/// frame within half that distance flown, and asks again after a quarter.
const MEET_DRIFT_M: f64 = 0.45;

/// The earlier view to fly back to from `at` and the way there: among anchors
/// at least [`ANCHOR_AGE_S`] old, the earliest with a way of `reach_m` or
/// less (the estimate had drifted least there, and a loop to it takes the
/// drift since away), else the one with the shortest way. None the drone
/// would not get to before it gives up, and none where one of `others` is or
/// is going ([`Drone::keep_off`]): it would have to stay off.
fn pick_anchor(
    map: &VoxelMap,
    anchors: &[Anchor],
    others: &[Vec3],
    at: Vec3,
    time_s: f64,
    reach_m: f64,
) -> Option<(Anchor, Vec<Vec3>)> {
    let in_time_m = scale().speed_m_s * scale().view_timeout_s;
    let old: Vec<Anchor> = anchors
        .iter()
        .filter(|a| {
            time_s - a.time_s >= ANCHOR_AGE_S
                && (a.position - at).length() <= in_time_m
                && !taken(a.position, others)
        })
        .copied()
        .collect();
    let goals: Vec<Vec3> = old.iter().map(|a| a.position).collect();
    let key = |(anchor, path): &(Anchor, Vec<Vec3>)| {
        let way_m = length_m(path);
        if way_m <= reach_m {
            (0, anchor.time_s)
        } else {
            (1, way_m)
        }
    };
    old.into_iter()
        .zip(map.paths_to(at, &goals, 2.0 * scale().voxel_m))
        .filter_map(|(anchor, path)| Some((anchor, path?)))
        .filter(|(_, path)| length_m(path) <= in_time_m)
        .min_by(|a, b| {
            let (ka, kb) = (key(a), key(b));
            ka.0.cmp(&kb.0).then(ka.1.total_cmp(&kb.1))
        })
}

/// How much of the stretch of `after_m` to the next routine revisit counts as
/// flown already (m) when a drone finds no other's view in reach: all but
/// the quarter of `meet_after_m` it flies between asking for a meeting.
fn flown_before_asking_again_m(after_m: f64, meet_after_m: f64) -> f64 {
    (after_m - 0.25 * meet_after_m).max(0.0)
}

/// Whether a revisit along `path` gets there before the exploring ends at
/// `end_s`. One that does not would only put the landing off: a match that
/// late hardly makes the map truer.
fn back_in_time(path: &[Vec3], time_s: f64, end_s: f64) -> bool {
    time_s + length_m(path) / scale().speed_m_s <= end_s
}

/// The length of `path` (m).
fn length_m(path: &[Vec3]) -> f64 {
    path.windows(2).map(|w| (w[1] - w[0]).length()).sum()
}

/// `anchors` without those next to one in `failed` ([`FAILED_NEAR_M`],
/// [`FAILED_ANGLE_RAD`]).
fn worth_going_back_to(anchors: &[Anchor], failed: &[Anchor]) -> Vec<Anchor> {
    let ruled_out = |a: &Anchor| {
        failed.iter().any(|f| {
            (a.position - f.position).length() <= FAILED_NEAR_M
                && map3d::wrap(a.yaw_rad - f.yaw_rad).abs() <= FAILED_ANGLE_RAD
        })
    };
    anchors.iter().filter(|a| !ruled_out(a)).copied().collect()
}

/// A path from `at` to the earlier view at `goal`.
fn way_back(map: &VoxelMap, at: Vec3, goal: Vec3) -> Option<Vec<Vec3>> {
    map.path_to(at, goal, 2.0 * scale().voxel_m)
}

/// Whether giving way to one of `others` would keep a drone from arriving at
/// `goal`.
fn taken(goal: Vec3, others: &[Vec3]) -> bool {
    let room_m = scale().keep_apart_m + scale().arrive_m;
    others.iter().any(|o| (*o - goal).length() < room_m)
}

/// The height to steer for on the way down to a site at height `site_m`, from
/// `at_m` on the estimate: a little below where the drone should stand, and
/// once it is there and has not touched, always that much farther down.
fn descend_to_m(at_m: f64, site_m: f64) -> f64 {
    at_m.min(site_m + scale().rest_height_m) - scale().descend_below_m
}

/// How fast a drone may come down to land, `above_m` over the site.
fn descent_m_s(above_m: f64) -> f64 {
    if above_m > scale().slow_above_site_m {
        scale().descent_m_s
    } else {
        scale().climb_m_s
    }
}

/// The air to fly through: `--drag K` (1/s), `--wind W` and `--gust G` (m/s).
fn air_from_args() -> Air {
    let number = |name: &str| number_arg(name).unwrap_or(0.0);
    let air = Air {
        drag_s_inv: number("--drag"),
        wind_m_s: number("--wind"),
        gust_m_s: number("--gust"),
    };
    assert!(
        air.drag_s_inv > 0.0 || (air.wind_m_s == 0.0 && air.gust_m_s == 0.0),
        "wind only acts through drag: --wind and --gust need --drag"
    );
    air
}

/// The server's options for `--meet`.
fn meet_options() -> Vec<String> {
    vec![
        "--prior-sigma-scale".into(),
        MEET_PRIOR_SCALE.to_string(),
        "--match-inliers".into(),
        MEET_INLIERS.to_string(),
        "--match-quality".into(),
        MEET_QUALITY.to_string(),
        "--match-depth".into(),
        MEET_DEPTH_M.to_string(),
    ]
}

/// Metres since its last meeting after which a drone goes to meet
/// another: `--meet-drift D` (m) at [`DRIFT_PER_M`].
fn meet_after_m() -> f64 {
    (number_arg("--meet-drift").unwrap_or(MEET_DRIFT_M) - MATCH_SIGMA_M).max(0.05) / DRIFT_PER_M
}

fn number_arg(name: &str) -> Option<f64> {
    let args: Vec<String> = std::env::args().collect();
    let i = args.iter().position(|a| a == name)?;
    Some(
        args.get(i + 1)?
            .parse()
            .unwrap_or_else(|_| panic!("{name} takes a number")),
    )
}

fn string_arg(name: &str) -> Option<String> {
    std::env::args().skip_while(|a| a != name).nth(1)
}

/// The leg of `path` nearest `at` (the one from waypoint `i` on), and how far
/// along it, 0 to 1.
fn nearest_leg(path: &[Vec3], at: Vec3) -> (usize, f64) {
    let mut best = (f64::INFINITY, 0, 0.0);
    for i in 0..path.len().saturating_sub(1) {
        let (a, b) = (path[i], path[i + 1]);
        let ab = b - a;
        let t = ((at - a).dot(ab) / ab.length_squared().max(1e-9)).clamp(0.0, 1.0);
        let d = (a + ab * t - at).length();
        if d < best.0 {
            best = (d, i, t);
        }
    }
    (best.1, best.2)
}

/// Whether what is left of `path` from `at` on is still free. What lies
/// behind the drone no longer matters.
fn way_clear(map: &VoxelMap, path: &[Vec3], at: Vec3) -> bool {
    map.path_clear(path, nearest_leg(path, at).0 + 1)
}

/// The point `lookahead` along `path` past the point nearest `at`, and the
/// direction of the path there.
fn carrot(path: &[Vec3], at: Vec3, lookahead: f64) -> (Vec3, Vec3) {
    let (mut i, t) = nearest_leg(path, at);
    let mut point = path[i] + (path[(i + 1).min(path.len() - 1)] - path[i]) * t;
    let mut left = lookahead;
    loop {
        let next = path[(i + 1).min(path.len() - 1)];
        let seg = (next - point).length();
        if seg >= left || i + 1 >= path.len() - 1 {
            let dir = (next - point).normalize_or_zero();
            let target = if seg >= left {
                point + dir * left
            } else {
                next
            };
            let heading = if dir.length() > 0.0 {
                dir
            } else {
                (path[path.len() - 1] - path[0]).normalize_or_zero()
            };
            return (target, heading);
        }
        left -= seg;
        point = next;
        i += 1;
    }
}

/// How far the drone flies at full speed while it turns from `from` to `to`.
fn turn_m(from: f64, to: f64) -> f64 {
    scale().speed_m_s * map3d::wrap(to - from).abs() / scale().yaw_rate_rad_s
}

/// What is left of `path` from `at` on, and then `next`, which starts where
/// it ends.
fn joined(path: &[Vec3], at: Vec3, next: &[Vec3]) -> Vec<Vec3> {
    let (leg, _) = nearest_leg(path, at);
    let mut all = vec![at];
    all.extend(path.iter().skip(leg + 1));
    all.extend(next.iter().skip(1));
    all
}

/// RNE's yaw (`Quat::from_rotation_y`) facing horizontal direction `d`.
fn yaw_of(d: Vec3) -> f64 {
    (-d.z).atan2(d.x)
}

impl Phase {
    /// Where the drone is heading for, if anywhere.
    fn goal(&self) -> Option<Vec3> {
        match self {
            Phase::Explore {
                view: Some((v, _)), ..
            } => Some(v.position),
            Phase::Revisit { anchor, .. } => Some(anchor.position),
            Phase::Approach { site, .. } | Phase::Descend { site } => Some(*site),
            _ => None,
        }
    }
}

impl From<Landing> for Phase {
    fn from(landing: Landing) -> Self {
        Phase::Approach {
            site: landing.site,
            path: landing.path,
            yaw_rad: landing.yaw_rad,
        }
    }
}

/// How good the next view must be for a meeting to wait: the scale's limit,
/// which is for the scale's own score, so none with `--nbv-weight`.
fn meeting_waits_score() -> f64 {
    if number_arg("--nbv-weight").is_some() {
        f64::INFINITY
    } else {
        scale().meeting_waits_score
    }
}

/// What every drone shares: the stage, the one map they all build and plan
/// on, and the score.
struct Mission<'a> {
    stage: &'a Stage,
    camera: CameraModel,
    map: VoxelMap,
    coverage: Coverage,
    max_time_s: f64,
    view_score: ViewScore,
    revisit_after_m: f64,
    /// With `meet`, metres flown since the last meeting after which a drone
    /// goes to meet another ([`MEET_DRIFT_M`]).
    meet_after_m: f64,
    /// Views chosen by any drone.
    views: usize,
    /// More than one drone: their lines say which.
    fleet: bool,
    /// Drones match their cameras to each other's frames (`--meet`).
    meet: bool,
    /// With `meet`, the other drones' untried frames as anchors, for the
    /// drone stepping (without those where its revisits failed).
    shared: Vec<Anchor>,
}

/// One drone: its rig (body, cameras, visloc-rs server) and where it is in
/// the mission.
struct Drone {
    id: usize,
    rig: Rig,
    hover: Vec3,
    phase: Phase,
    target: Vec3,
    yaw: f64,
    /// Body radius for this step (the legs' while descending).
    radius: f64,
    views: usize,
    explored: Option<(f64, f64)>,
    distance_m: f64,
    last: Vec3,
    since_check_s: f64,
    // Active loop closure: views held (to come back to), metres flown on
    // the estimate, and where the last revisit set off. Every correction
    // is not a sign the drift is bounded (most close loops over a few
    // seconds), so the drone goes back every `revisit_after_m` regardless.
    anchors: Vec<Anchor>,
    /// Views it came back to and found nothing at.
    failed: Vec<Anchor>,
    flown_est_m: f64,
    last_est: Vec3,
    fix_at_m: f64,
    revisits: usize,
    // Meetings: frames kept for the others (with how far the estimate was
    // taken to be off then), metres flown on the estimate when it was last
    // fixed (a loop, a meeting), the last try, and the tries at the others' frames.
    snapshots: Vec<(Snapshot, f64)>,
    fixed_at_m: f64,
    corrections_seen: usize,
    met_at_s: f64,
    tried: BTreeMap<(usize, i64), usize>,
    meetings: usize,
    /// The meetings that corrected where this drone is (the others corrected
    /// only the drone it met, or where this one was long before).
    placed: usize,
    /// Metres flown on the estimate when each of `snapshots` was kept.
    kept_at_m: Vec<f64>,
    match_errors: Vec<f64>,
    // Metres flown on the estimate at the last pose of its own a meeting
    // placed (another drone may match a frame it kept long ago), and at the
    // last time it set off (or failed to) to meet.
    met_at_m: f64,
    meet_try_at_m: f64,
    /// How long the image has been blank ([`BLANK_SHARE`]).
    blank_s: f64,
    /// The view it is flying past on its way to the next, if any.
    passing: Option<Passing>,
    /// Whether it asked for the next view already on the way to this one.
    asked_ahead: bool,
    /// Whether it is giving way to another drone, and for how long it has
    /// in all.
    giving_way: bool,
    gave_way_s: f64,
    /// How fast it may climb or sink now.
    climb_m_s: f64,
}

impl Drone {
    fn new(
        id: usize,
        stage: &Stage,
        pad: Vec3,
        dir: &std::path::Path,
        source: Source,
        air: Gusts,
    ) -> Self {
        let rig = Rig::new(id, stage, pad, PAD_YAW_RAD, dir, source, air);
        let hover = pad + Vec3::new(0.0, scale().takeoff_m, 0.0);
        let last = rig.truth().translation;
        let last_est = rig.estimate().translation;
        Self {
            id,
            rig,
            hover,
            phase: Phase::TakeOff,
            target: hover,
            yaw: PAD_YAW_RAD,
            radius: scale().drone_radius_m,
            views: 0,
            explored: None,
            distance_m: 0.0,
            last,
            since_check_s: 0.0,
            anchors: Vec::new(),
            failed: Vec::new(),
            flown_est_m: 0.0,
            last_est,
            fix_at_m: 0.0,
            revisits: 0,
            snapshots: Vec::new(),
            kept_at_m: Vec::new(),
            fixed_at_m: 0.0,
            corrections_seen: 0,
            met_at_s: 0.0,
            tried: BTreeMap::new(),
            meetings: 0,
            placed: 0,
            match_errors: Vec::new(),
            met_at_m: 0.0,
            meet_try_at_m: 0.0,
            blank_s: 0.0,
            passing: None,
            asked_ahead: false,
            giving_way: false,
            gave_way_s: 0.0,
            climb_m_s: scale().climb_m_s,
        }
    }

    /// Whether the drone, `to_goal` metres from the view it came back to,
    /// has nothing there for the VIO to hold on to.
    fn blinded(&self, to_goal: f64) -> bool {
        self.blank_s >= BLANK_S && to_goal <= scale().face_goal_m
    }

    /// How far the estimate is taken to be off: a match's own error and
    /// the drift since the last fix.
    fn drift_m(&self) -> f64 {
        MATCH_SIGMA_M + DRIFT_PER_M * (self.flown_est_m - self.fixed_at_m).max(0.0)
    }

    /// Another drone's match placed the frame this drone kept at `t`: a
    /// correction of where it is now only if it has not drifted much since.
    fn placed_at(&mut self, t: i64) {
        let kept = self.snapshots.iter().position(|(s, _)| s.t == t);
        let Some(&at_m) = kept.and_then(|k| self.kept_at_m.get(k)) else {
            return;
        };
        self.met_at_m = self.met_at_m.max(at_m);
        if places_it_now(self.flown_est_m - at_m) {
            self.placed += 1;
        }
    }

    /// The best view for this drone from `at`, with its score.
    fn next_view(
        &self,
        m: &mut Mission,
        at: Vec3,
        time_s: f64,
        others: &[Vec3],
    ) -> Option<(f64, View)> {
        let within_s = m.max_time_s - time_s;
        m.map
            .best_view(&m.camera, at, within_s, m.view_score, self.id, others)
    }

    /// Sets off to `view`.
    fn go_to(&mut self, m: &mut Mission, view: &View, time_s: f64) {
        m.map.promise(&m.camera, self.id, view);
        self.views += 1;
        m.views += 1;
        println!(
            "{}{time_s:5.1}s 3D surface seen {:4.1}%; view {} at ({:.1}, {:.1}, {:.1}) facing {:.0} deg: {} frontier voxels, {} textured rays",
            self.tag(m),
            100.0 * m.coverage.fraction(),
            m.views,
            view.position.x,
            view.position.y,
            view.position.z,
            view.yaw_rad.to_degrees(),
            view.gain_voxels,
            view.textured_rays
        );
        self.since_check_s = 0.0;
        self.asked_ahead = false;
    }

    /// The next view from `view`, which the drone is about to reach, if it
    /// goes on exploring there: then it flies past `view` without stopping
    /// and turns to the next at once. None if it is due to go back or to land.
    fn view_after(
        &mut self,
        m: &mut Mission,
        view: &View,
        at: Vec3,
        time_s: f64,
        others: &[Vec3],
    ) -> Option<View> {
        self.asked_ahead = true;
        let flown_m = self.flown_est_m + (view.position - at).length();
        if time_s > m.max_time_s || flown_m - self.fix_at_m > m.revisit_after_m {
            return None;
        }
        let meeting_due = m.meet
            && flown_m - self.met_at_m > m.meet_after_m
            && flown_m - self.meet_try_at_m > 0.25 * m.meet_after_m;
        let there_s = time_s + (view.position - at).length() / scale().speed_m_s;
        let (score, mut next) = self.next_view(m, view.position, there_s, others)?;
        if meeting_due && score < meeting_waits_score() {
            return None;
        }
        self.passing = Some(Passing {
            position: view.position,
            nearest_m: f64::INFINITY,
            ahead: next.path.len(),
        });
        next.path = joined(&view.path, at, &next.path);
        Some(next)
    }

    /// Where to look on the way to a view `to_goal` metres off: ahead, then
    /// at what the view is for.
    fn look(to_goal: f64, heading: Vec3, view_yaw: f64) -> f64 {
        if heading.x.hypot(heading.z) <= 0.3 {
            return view_yaw;
        }
        let ahead = yaw_of(heading);
        let turn_m = if scale().fly_past {
            turn_m(ahead, view_yaw)
        } else {
            0.0
        };
        if to_goal > scale().face_goal_m + turn_m {
            ahead
        } else {
            view_yaw
        }
    }

    /// The fixes that end a revisit: meetings that corrected this drone, and
    /// to its own view also the loops its server closed.
    fn fixes(&self, peer: bool) -> usize {
        if peer {
            self.placed
        } else {
            self.rig.corrections + self.placed
        }
    }

    /// Whether the drone is up and flying a mission (frames worth keeping
    /// and matching).
    fn cruising(&self) -> bool {
        matches!(
            self.phase,
            Phase::Explore { .. } | Phase::Revisit { .. } | Phase::Approach { .. }
        )
    }

    /// Keeps the newest frame with depth for the others, every
    /// [`SNAPSHOT_SPACING_M`] or [`SNAPSHOT_TURN_RAD`].
    fn keep_snapshot(&mut self) {
        let Some(snapshot) = self.rig.take_snapshot() else {
            return;
        };
        // Nothing could be matched to a blank image.
        if !self.cruising() || self.blank_s > 0.0 {
            return;
        }
        let far = self.snapshots.last().is_none_or(|(last, _)| {
            let moved = (snapshot.estimate.translation - last.estimate.translation).length();
            let turned = snapshot
                .estimate
                .rotation
                .angle_between(last.estimate.rotation);
            moved >= SNAPSHOT_SPACING_M || turned >= SNAPSHOT_TURN_RAD
        });
        if far {
            let drift = self.drift_m();
            self.snapshots.push((snapshot, drift));
            self.kept_at_m.push(self.flown_est_m);
        }
    }

    /// The prefix of this drone's lines.
    fn tag(&self, m: &Mission) -> String {
        if m.fleet {
            format!("drone {}: ", self.id + 1)
        } else {
            String::new()
        }
    }

    fn landed(&self) -> bool {
        matches!(self.phase, Phase::Landed)
    }

    /// Where the others keep away from: this drone (on its estimate) and
    /// where it is going.
    fn keep_off(&self) -> impl Iterator<Item = Vec3> + '_ {
        std::iter::once(self.rig.estimate().translation).chain(self.phase.goal())
    }

    /// Where this drone is and how it moves, as it tells the others.
    fn mover(&self) -> Mover {
        Mover {
            at: self.rig.estimate().translation,
            velocity: self.rig.velocity(),
        }
    }

    /// Steers clear of the `fleet` (the other drones) if the way to the
    /// target comes too close to one, and once past it plans the way again
    /// from where that led. A drone taking off or coming down holds its
    /// line; the others go round it.
    fn keep_apart(&mut self, m: &Mission, fleet: &[Mover]) {
        if matches!(
            self.phase,
            Phase::TakeOff | Phase::Descend { .. } | Phase::Landed
        ) {
            self.giving_way = false;
            return;
        }
        let me = self.mover();
        let clear = |a: Vec3, b: Vec3| m.map.line_clear(a, b);
        if let Some(target) = avoid::give_way(me, self.target, self.climb_m_s, fleet, clear) {
            self.target = target;
            self.giving_way = true;
            self.gave_way_s += CONTROL_S;
            return;
        }
        if !std::mem::take(&mut self.giving_way) {
            return;
        }
        let path = match &mut self.phase {
            Phase::Explore {
                view: Some((view, _)),
                ..
            } => &mut view.path,
            Phase::Revisit { path, .. } | Phase::Approach { path, .. } => path,
            _ => return,
        };
        if let Some(again) = m.map.path_to(me.at, path[path.len() - 1], scale().voxel_m) {
            *path = again;
            self.passing = None;
            self.target = carrot(path, me.at, scale().lookahead_m).0;
        }
    }

    /// Puts the frames since the last step in the map and the score.
    fn see(&mut self, m: &mut Mission) {
        let mut blank = None;
        for frame in self.rig.take_frames() {
            m.map.observe(frame.origin_est, &frame.points_est);
            m.map.observe_free(frame.origin_est, &frame.misses_est);
            m.map.see_texture(&frame.points_est, &frame.textured);
            m.coverage.see(&frame.points_true);
            blank = Some(frame.textured_share < BLANK_SHARE);
        }
        match blank {
            Some(true) => self.blank_s += CONTROL_S,
            Some(false) => self.blank_s = 0.0,
            None => {}
        }
    }

    /// One control period: decide on the map, fly, handle a bump. `others`
    /// are the other drones' [`Drone::keep_off`] points, `fleet` where they
    /// say they are and move, `seen` their true poses (for the cameras).
    fn step(&mut self, m: &mut Mission, others: &[Vec3], fleet: &[Mover], seen: &[(Vec3, Quat)]) {
        let time_s = self.rig.time_s();
        if time_s >= m.max_time_s + LANDING_TIME_S {
            // Keep the run (the server's trajectories, the report) rather
            // than lose it to a panic; the report says it did not land.
            println!(
                "{}{time_s:.1}s did not land: {}",
                self.tag(m),
                self.phase.name()
            );
            m.map.release(self.id);
            self.phase = Phase::Landed;
            self.explored.get_or_insert((time_s, m.coverage.fraction()));
            return;
        }
        self.see(m);
        let est = self.rig.estimate();
        let at = est.translation;
        let est_yaw = self.rig.estimate_yaw();
        self.flown_est_m += (at - self.last_est).length();
        self.last_est = at;
        self.since_check_s += CONTROL_S;
        self.radius = scale().drone_radius_m;
        let phase = std::mem::replace(&mut self.phase, Phase::Landed);
        self.phase = self.decide(m, phase, at, est_yaw, time_s, others);
        self.climb_m_s = match self.phase {
            Phase::Approach { site, .. } | Phase::Descend { site } if self.target.y < at.y => {
                descent_m_s(at.y - site.y)
            }
            _ => scale().climb_m_s,
        };
        self.keep_apart(m, fleet);
        self.rig.limit_climb(self.climb_m_s);
        self.rig
            .fly(m.stage, self.target, self.yaw, CONTROL_S, self.radius, seen);
        if let Some(direction) = self.rig.take_bump() {
            self.bumped(m, direction, others);
        }
        let now = self.rig.truth().translation;
        self.distance_m += (now - self.last).length();
        self.last = now;
        if self.rig.corrections != self.corrections_seen {
            // A loop closed: the drift since is what counts.
            self.corrections_seen = self.rig.corrections;
            self.fixed_at_m = self.flown_est_m;
        }
        if m.meet {
            self.keep_snapshot();
        }
    }

    #[allow(clippy::too_many_lines)]
    fn decide(
        &mut self,
        m: &mut Mission,
        phase: Phase,
        at: Vec3,
        est_yaw: f64,
        time_s: f64,
        others: &[Vec3],
    ) -> Phase {
        let tag = self.tag(m);
        match phase {
            Phase::TakeOff => {
                self.target = self.hover;
                if (at - self.hover).length() < scale().arrive_m {
                    Phase::LookAround { turns: 0 }
                } else {
                    Phase::TakeOff
                }
            }
            Phase::LookAround { turns } => {
                self.yaw =
                    map3d::wrap(PAD_YAW_RAD + std::f64::consts::FRAC_PI_2 * f64::from(turns + 1));
                if map3d::wrap(self.yaw - est_yaw).abs() < ARRIVE_RAD {
                    self.anchors.push(Anchor {
                        position: at,
                        yaw_rad: self.yaw,
                        time_s,
                    });
                    if turns + 1 == 4 {
                        Phase::Explore {
                            view: None,
                            held_s: 0.0,
                        }
                    } else {
                        Phase::LookAround { turns: turns + 1 }
                    }
                } else {
                    Phase::LookAround { turns }
                }
            }
            Phase::Explore { view: None, .. }
                if m.meet
                    && time_s <= m.max_time_s
                    && self.flown_est_m - self.met_at_m > m.meet_after_m
                    && self.flown_est_m - self.meet_try_at_m > 0.25 * m.meet_after_m =>
            {
                // Drifted far since the last meeting. While the views here
                // are good, the meeting waits, until the routine revisit is
                // due: a drone called away does not come back to them.
                let good = if self.flown_est_m - self.fix_at_m <= m.revisit_after_m {
                    self.next_view(m, at, time_s, others)
                        .filter(|(score, _)| *score >= meeting_waits_score())
                } else {
                    None
                };
                if let Some((_, view)) = good {
                    println!("{tag}{time_s:5.1}s a meeting is due, but waits for the views here");
                    self.go_to(m, &view, time_s);
                    return Phase::Explore {
                        view: Some((view, time_s)),
                        held_s: 0.0,
                    };
                }
                // Another drone's frame close by, or (none) explore on and
                // ask again.
                self.meet_try_at_m = self.flown_est_m;
                let reach_m = 0.5 * m.meet_after_m;
                let near: Vec<Anchor> = m
                    .shared
                    .iter()
                    .filter(|a| (a.position - at).length() <= reach_m)
                    .copied()
                    .collect();
                match pick_anchor(&m.map, &near, others, at, time_s, reach_m)
                    .filter(|(_, path)| back_in_time(path, time_s, m.max_time_s))
                {
                    Some((anchor, path)) => {
                        self.revisits += 1;
                        // The routine revisit waits its full stretch again.
                        self.fix_at_m = self.flown_est_m;
                        println!(
                            "{tag}{time_s:5.1}s {:.0} m since the last meeting: revisit {}, to another drone's view at ({:.1}, {:.1}, {:.1}) from {:.0}s",
                            self.flown_est_m - self.met_at_m,
                            self.revisits,
                            anchor.position.x,
                            anchor.position.y,
                            anchor.position.z,
                            anchor.time_s
                        );
                        Phase::Revisit {
                            anchor,
                            path,
                            since: time_s,
                            held_s: 0.0,
                            peer: true,
                            corrections: self.fixes(true),
                        }
                    }
                    None => Phase::Explore {
                        view: None,
                        held_s: 0.0,
                    },
                }
            }
            Phase::Explore { view: None, .. }
                if time_s <= m.max_time_s
                    && self.flown_est_m - self.fix_at_m > m.revisit_after_m =>
            {
                // Far enough on dead reckoning: go back to an earlier view
                // for visloc-rs to recognise, or (none reachable) wait for
                // another stretch before asking again.
                // With `--meet`, to another drone's view: matching to it
                // ties the two estimates together (`meet`). A loop to an own
                // one hardly makes the estimate truer, so with none of
                // theirs in reach, explore on and ask again soon.
                let reach_m = (0.7 * m.revisit_after_m).min(scale().revisit_reach_m);
                let theirs = pick_anchor(&m.map, &m.shared, others, at, time_s, reach_m);
                let peer = theirs.is_some();
                let whose = if peer { "another drone's" } else { "the" };
                self.fix_at_m = self.flown_est_m;
                if m.meet && !peer {
                    self.fix_at_m -= flown_before_asking_again_m(m.revisit_after_m, m.meet_after_m);
                }
                match theirs
                    .or_else(|| {
                        if m.meet {
                            return None;
                        }
                        let own = worth_going_back_to(&self.anchors, &self.failed);
                        pick_anchor(&m.map, &own, others, at, time_s, reach_m)
                    })
                    .filter(|(_, path)| back_in_time(path, time_s, m.max_time_s))
                {
                    Some((anchor, path)) => {
                        self.revisits += 1;
                        println!(
                            "{tag}{time_s:5.1}s {:.0} m since the last revisit: revisit {}, back to {whose} view at ({:.1}, {:.1}, {:.1}) from {:.0}s, {:.0} m away",
                            m.revisit_after_m,
                            self.revisits,
                            anchor.position.x,
                            anchor.position.y,
                            anchor.position.z,
                            anchor.time_s,
                            length_m(&path)
                        );
                        Phase::Revisit {
                            anchor,
                            path,
                            since: time_s,
                            held_s: 0.0,
                            peer,
                            corrections: self.fixes(peer),
                        }
                    }
                    None => Phase::Explore {
                        view: None,
                        held_s: 0.0,
                    },
                }
            }
            Phase::Revisit {
                anchor,
                path,
                since,
                held_s,
                peer,
                corrections,
            } => {
                let to_goal = (anchor.position - at).length();
                let (carrot_at, heading) = carrot(&path, at, scale().lookahead_m);
                self.target = carrot_at;
                self.yaw = if to_goal > scale().face_goal_m && heading.x.hypot(heading.z) > 0.3 {
                    yaw_of(heading)
                } else {
                    anchor.yaw_rad
                };
                let arrived = to_goal < scale().arrive_m
                    && map3d::wrap(anchor.yaw_rad - est_yaw).abs() < ARRIVE_RAD;
                let closed = self.fixes(peer) != corrections;
                let blinded = self.blinded(to_goal);
                let blocked = self.since_check_s >= 1.0 && {
                    self.since_check_s = 0.0;
                    !way_clear(&m.map, &path, at)
                };
                // Something the map had taken for free stands in the way:
                // another way to the same view, if there is one.
                let (path, blocked) = if blocked {
                    match way_back(&m.map, at, anchor.position) {
                        Some(around) => (around, false),
                        None => (path, true),
                    }
                } else {
                    (path, false)
                };
                let held = held_s >= scale().revisit_hold_s;
                if !closed && (blinded || held) {
                    self.failed.push(anchor);
                }
                if closed || blocked || blinded || held || time_s - since > scale().view_timeout_s {
                    println!(
                        "{tag}{time_s:5.1}s revisit {} {}",
                        self.revisits,
                        if closed && peer {
                            "met another drone"
                        } else if closed {
                            "closed a loop"
                        } else if blinded {
                            "left: nothing to track there"
                        } else if blocked {
                            "left: no way there any more"
                        } else {
                            "ended without a correction"
                        }
                    );
                    Phase::Explore {
                        view: None,
                        held_s: 0.0,
                    }
                } else {
                    Phase::Revisit {
                        anchor,
                        path,
                        since,
                        held_s: if arrived { held_s + CONTROL_S } else { held_s },
                        peer,
                        corrections,
                    }
                }
            }
            Phase::Explore { view, held_s } => {
                let view = view.or_else(|| {
                    if time_s > m.max_time_s {
                        return None;
                    }
                    let (_, chosen) = self.next_view(m, at, time_s, others)?;
                    self.go_to(m, &chosen, time_s);
                    Some((chosen, time_s))
                });
                match view {
                    None => {
                        m.map.release(self.id);
                        self.explored = Some((time_s, m.coverage.fraction()));
                        println!(
                            "{tag}{time_s:5.1}s explored: 3D surface seen {:.1}% after {} views",
                            100.0 * m.coverage.fraction(),
                            self.views
                        );
                        match m.map.landing_site(&m.camera, at, others) {
                            Some(landing) => {
                                println!(
                                    "{tag}{time_s:5.1}s landing site at ({:.2}, {:.2}, {:.2}) facing {:.0} deg: {} textured rays",
                                    landing.site.x,
                                    landing.site.y,
                                    landing.site.z,
                                    landing.yaw_rad.to_degrees(),
                                    landing.textured_rays
                                );
                                landing.into()
                            }
                            None => {
                                println!("{tag}{time_s:5.1}s no landing site: landing below");
                                Phase::Descend {
                                    site: Vec3::new(at.x, 0.0, at.z),
                                }
                            }
                        }
                    }
                    Some((mut v, since)) => {
                        let passed = |p: &mut Passing| p.passed(at, &mut v.path);
                        if self.passing.as_mut().is_some_and(passed) {
                            self.passing = None;
                        }
                        let to_goal = (v.position - at).length();
                        let (carrot_at, heading) = carrot(&v.path, at, scale().lookahead_m);
                        self.target = carrot_at;
                        let ahead = self.passing.as_ref();
                        let ahead = ahead.map_or(heading, |p| p.onward(&v.path));
                        self.yaw = Self::look(to_goal, ahead, v.yaw_rad);
                        let facing = map3d::wrap(v.yaw_rad - est_yaw).abs() < ARRIVE_RAD;
                        if scale().fly_past
                            && facing
                            && self.passing.is_none()
                            && !self.asked_ahead
                            && to_goal < scale().lookahead_m + scale().arrive_m / 2.0
                        {
                            if let Some(next) = self.view_after(m, &v, at, time_s, others) {
                                if self.blank_s == 0.0 {
                                    self.anchors.push(Anchor {
                                        position: v.position,
                                        yaw_rad: v.yaw_rad,
                                        time_s,
                                    });
                                }
                                self.go_to(m, &next, time_s);
                                return Phase::Explore {
                                    view: Some((next, time_s)),
                                    held_s: 0.0,
                                };
                            }
                        }
                        let arrived = to_goal < scale().arrive_m && facing;
                        let blocked = self.since_check_s >= 1.0 && {
                            self.since_check_s = 0.0;
                            !way_clear(&m.map, &v.path, at)
                        };
                        let timed_out = time_s - since > scale().view_timeout_s;
                        let done = arrived && held_s + CONTROL_S >= HOLD_S;
                        if done && self.blank_s == 0.0 {
                            self.anchors.push(Anchor {
                                position: at,
                                yaw_rad: v.yaw_rad,
                                time_s,
                            });
                        }
                        if blocked || timed_out || done {
                            self.passing = None;
                            Phase::Explore {
                                view: None,
                                held_s: 0.0,
                            }
                        } else {
                            Phase::Explore {
                                view: Some((v, since)),
                                held_s: if arrived { held_s + CONTROL_S } else { 0.0 },
                            }
                        }
                    }
                }
            }
            Phase::Approach {
                site,
                path,
                yaw_rad,
            } => {
                let to_goal = (path[path.len() - 1] - at).length();
                let (carrot_at, heading) = carrot(&path, at, scale().lookahead_m);
                self.target = carrot_at;
                if to_goal <= scale().face_goal_m {
                    self.yaw = yaw_rad;
                } else if heading.x.hypot(heading.z) > 0.3 {
                    self.yaw = yaw_of(heading);
                }
                if to_goal < scale().arrive_m && map3d::wrap(yaw_rad - est_yaw).abs() < ARRIVE_RAD {
                    Phase::Descend { site }
                } else {
                    Phase::Approach {
                        site,
                        path,
                        yaw_rad,
                    }
                }
            }
            Phase::Descend { site } => {
                self.radius = scale().legs_radius_m;
                self.target = Vec3::new(site.x, descend_to_m(at.y, site.y), site.z);
                // Only the ground ends it: the estimated height can be off
                // by more than the legs are long.
                if self.rig.in_contact() && self.rig.velocity().length() < 0.05 {
                    Phase::Landed
                } else {
                    Phase::Descend { site }
                }
            }
            Phase::Landed => Phase::Landed,
        }
    }

    /// The body met something moving in `direction`.
    fn bumped(&mut self, m: &mut Mission, direction: Vec3, others: &[Vec3]) {
        if matches!(self.phase, Phase::Descend { .. }) && direction.y < -TOUCHDOWN_COS {
            // The legs met the ground on the way down: a touchdown, as a
            // flight controller's landing detector would call it, even
            // if the estimate puts the drone a few centimetres higher.
            self.rig.touched_down();
            self.phase = Phase::Landed;
            return;
        }
        // Something the map did not show: mark it where the body touched
        // it (on the estimate) and plan again from here.
        let at = self.rig.estimate().translation;
        m.map.mark_bump(
            at + direction * (self.radius + scale().bump_radius_m),
            scale().bump_radius_m,
        );
        let phase = std::mem::replace(&mut self.phase, Phase::Landed);
        self.phase = match phase {
            Phase::Explore { .. } | Phase::Revisit { .. } => Phase::Explore {
                view: None,
                held_s: 0.0,
            },
            Phase::Approach { .. } => match m.map.landing_site(&m.camera, at, others) {
                Some(landing) => landing.into(),
                None => Phase::Descend {
                    site: Vec3::new(at.x, 0.0, at.z),
                },
            },
            other => other,
        };
    }

    /// The drone's lines of the report; its rig's run is written out.
    fn report(self, m: &Mission, estimated: bool) {
        let tag = self.tag(m);
        let truth = self.rig.truth().translation;
        // A body at rest is up to half a cell of the collision grid higher.
        let standing_m = scale().rest_height_m + 0.5 * scale().fine_m;
        let landing = match m.stage.support(truth, scale().legs_radius_m) {
            _ if self.rig.time_s() >= m.max_time_s + LANDING_TIME_S => {
                "NOT landed (out of time)".to_string()
            }
            Some((_, hi)) if truth.y - hi > standing_m => {
                format!("NOT down: {:.2} m over the ground", truth.y - hi)
            }
            Some((lo, hi)) if hi - lo < FLAT_M => {
                if hi < 0.1 {
                    "on the floor, flat".to_string()
                } else {
                    format!("on a surface {hi:.2} m up, flat")
                }
            }
            Some((lo, hi)) => format!(
                "NOT flat: support from {lo:.2} to {hi:.2} m, body at {:.2} m",
                truth.y
            ),
            None => "outside the map".to_string(),
        };
        for (i, c) in self.rig.contacts.iter().enumerate().take(12) {
            println!(
                "{tag}collision {} at ({:.2}, {:.2}, {:.2})",
                i + 1,
                c.x,
                c.y,
                c.z
            );
        }
        println!(
            "{tag}ended at {:.0}s at ({:.2}, {:.2}, {:.2}) {landing}; flew {:.1} m, {} views, {} collisions",
            self.rig.time_s(),
            truth.x,
            truth.y,
            truth.z,
            self.distance_m,
            self.views,
            self.rig.collisions,
        );
        if m.fleet {
            println!("{tag}gave way to the others for {:.1} s", self.gave_way_s);
        }
        let (mean, max) = self.rig.error();
        println!(
            "{tag}estimate error mean {mean:.3} m, max {max:.3} m{}",
            if estimated {
                format!(
                    ", {} mapper corrections, {} revisits{}",
                    self.rig.corrections,
                    self.revisits,
                    if m.meet {
                        let n = self.match_errors.len().max(1) as f64;
                        format!(
                            ", {} meetings (match error against the truth mean {:.2} m)",
                            self.meetings,
                            self.match_errors.iter().sum::<f64>() / n
                        )
                    } else {
                        String::new()
                    }
                )
            } else {
                " (ground-truth poses)".to_string()
            }
        );
        if let Some(error_m) = self.rig.solved_error_m() {
            println!("{tag}a joint solve should leave {error_m:.3} m on average");
        }
        self.rig.finish();
    }
}

/// Whether placing a frame a drone kept `since_m` metres ago places the drone
/// too: what it has drifted since is no more than a match's own error.
fn places_it_now(since_m: f64) -> bool {
    DRIFT_PER_M * since_m <= MATCH_SIGMA_M
}

/// The other drones' frames drone `i` has not tried yet, as anchors
/// for its revisits (`--meet`), without those where one failed.
fn shared_frames(drones: &[Drone], i: usize) -> Vec<Anchor> {
    let untried: Vec<Anchor> = drones
        .iter()
        .enumerate()
        .filter(|&(j, _)| j != i)
        .flat_map(|(j, d)| d.snapshots.iter().map(move |(s, _)| (j, s)))
        .filter(|(j, s)| !drones[i].tried.contains_key(&(*j, s.t)))
        .map(|(_, s)| {
            let x = s.estimate.rotation * Vec3::X;
            Anchor {
                position: s.estimate.translation,
                yaw_rad: (-x.z).atan2(x.x),
                time_s: s.t as f64 * 1e-9,
            }
        })
        .collect();
    worth_going_back_to(&untried, &drones[i].failed)
}

/// The kept frames next to `snapshot` to check its match against: within
/// [`MEET_CHECK_M`] and [`MEET_CHECK_RAD`] of it, nearest first, at most
/// [`MEET_CHECK_FRAMES`].
fn frames_next_to(
    kept: &[(Snapshot, f64)],
    snapshot: &Snapshot,
    camera: &CameraModel,
) -> Vec<Snapshot> {
    let (c0, r0) = camera.pose_of(snapshot.estimate);
    let forward = r0 * Vec3::new(0.0, 0.0, 1.0);
    let mut near: Vec<(&Snapshot, f64)> = kept
        .iter()
        .filter(|(s, _)| s.t != snapshot.t)
        .filter_map(|(s, _)| {
            let (c, r) = camera.pose_of(s.estimate);
            let gap = (c - c0).length();
            let angle = (r * Vec3::new(0.0, 0.0, 1.0)).angle_between(forward);
            (gap <= MEET_CHECK_M && angle <= MEET_CHECK_RAD).then_some((s, gap))
        })
        .collect();
    near.sort_by(|a, b| a.1.total_cmp(&b.1));
    near.into_iter()
        .take(MEET_CHECK_FRAMES)
        .map(|(s, _)| s.clone())
        .collect()
}

/// What a match to the frame next to the one matched says of the match.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Check {
    /// It puts the drone where the match does, this far apart (m).
    Agrees(f64),
    /// It puts the drone elsewhere, this far off (m).
    Refutes(f64),
    /// It puts the drone elsewhere, but on fewer points: nothing is known.
    Outvoted(f64),
    /// No frame next to it matched.
    Nothing,
}

impl Check {
    /// Of a match of `inliers` points, by the neighbour's: how far apart the
    /// two put the drone (m), and its points.
    fn of(inliers: usize, neighbour: Option<(f64, usize)>) -> Self {
        match neighbour {
            None => Self::Nothing,
            Some((apart, _)) if apart <= MEET_AGREE_M => Self::Agrees(apart),
            Some((apart, theirs)) if theirs < inliers => Self::Outvoted(apart),
            Some((apart, _)) => Self::Refutes(apart),
        }
    }
}

/// How far from `placed` (by the match being checked) the first of `near`
/// that `matcher` matches puts the drone estimated at `estimate`, and the
/// points it matched on: None if none matches.
fn placed_apart(
    near: &[Snapshot],
    camera: &CameraModel,
    estimate: Transform3,
    placed: Vec3,
    mut matcher: impl FnMut(&Snapshot, (Vec3, Quat)) -> Option<PeerMatch>,
) -> Option<(f64, usize)> {
    let (centre, rotation) = camera.pose_of(estimate);
    near.iter().find_map(|next| {
        let (c, r) = camera.pose_of(next.estimate);
        let guess = (
            r.inverse() * (centre - c),
            (r.inverse() * rotation).normalize(),
        );
        let found = matcher(next, guess)?;
        let again = camera.body_of(c + r * found.translation, r * found.rotation);
        Some(((again.translation - placed).length(), found.inliers))
    })
}

/// The other drones' kept frame for drone `i` (its camera at `centre`,
/// turned by `rotation`) to try next: which drone's, the frame, how far
/// that drone had drifted (m), and the tries so far.
fn frame_to_meet(
    drones: &[Drone],
    i: usize,
    camera: &CameraModel,
    centre: Vec3,
    rotation: Quat,
) -> Option<(usize, Snapshot, f64, usize)> {
    let forward = rotation * Vec3::new(0.0, 0.0, 1.0);
    drones
        .iter()
        .enumerate()
        .filter(|&(j, _)| j != i)
        .flat_map(|(j, d)| d.snapshots.iter().map(move |s| (j, s)))
        .filter_map(|(j, (s, drift))| {
            let tries = drones[i].tried.get(&(j, s.t)).copied().unwrap_or(0);
            let (c, r) = camera.pose_of(s.estimate);
            let gap = (c - centre).length();
            let angle = (r * Vec3::new(0.0, 0.0, 1.0)).angle_between(forward);
            (tries < MEET_TRIES && gap <= MEET_RANGE_M && angle <= MEET_ANGLE_RAD)
                .then_some((j, s, *drift, tries, gap))
        })
        // One not tried yet first, then the nearest.
        .min_by(|a, b| a.3.cmp(&b.3).then(a.4.total_cmp(&b.4)))
        .map(|(j, s, drift, tries, _)| (j, s.clone(), drift, tries))
}

/// How far (m) from the drone's estimate a match may place it: less if no
/// other frame `checked` it.
fn gate_m(checked: bool) -> f64 {
    if checked {
        MEET_GATE_M
    } else {
        MEET_UNCHECKED_GATE_M
    }
}

/// Drone `i` looks for a frame another drone kept from about where its
/// estimate is, facing about the same way, and matches its newest camera
/// image to it. A match places each drone by the other's estimate: drone
/// `i` now by the other's when it kept the frame, the other then by drone
/// `i`'s now. Each server takes that as a prior on its pose graph, with
/// the noise of the match and of the other's estimate, so a drone that has
/// drifted less moves the other more than it is moved.
fn meet(drones: &mut [Drone], i: usize, m: &Mission) {
    let time_s = drones[i].rig.time_s();
    if !drones[i].cruising() || time_s - drones[i].met_at_s < MEET_EVERY_S {
        return;
    }
    let est = drones[i].rig.estimate();
    let (centre, rotation) = m.camera.pose_of(est);
    let Some((j, snapshot, their_drift, tries)) =
        frame_to_meet(drones, i, &m.camera, centre, rotation)
    else {
        return;
    };
    drones[i].met_at_s = time_s;
    drones[i].tried.insert((j, snapshot.t), tries + 1);
    // Drone i's camera by the other's estimate, and the other's by i's.
    let (c, r) = m.camera.pose_of(snapshot.estimate);
    let guess = (
        r.inverse() * (centre - c),
        (r.inverse() * rotation).normalize(),
    );
    let Some(found) = drones[i].rig.match_peer(&snapshot, guess) else {
        return;
    };
    // Matched: not again, whether the match is taken or dropped.
    drones[i].tried.insert((j, snapshot.t), MEET_TRIES);
    let placed_i = m
        .camera
        .body_of(c + r * found.translation, r * found.rotation);
    let back = found.rotation.inverse();
    let placed_j = m.camera.body_of(
        centre + rotation * (back * -found.translation),
        rotation * back,
    );
    let off = (placed_i.translation - est.translation).length();
    let tag = drones[i].tag(m);
    let near = frames_next_to(&drones[j].snapshots, &snapshot, &m.camera);
    let neighbour = placed_apart(&near, &m.camera, est, placed_i.translation, |s, guess| {
        drones[i]
            .rig
            .match_peer(s, guess)
            .filter(|found| found.inliers >= MEET_CHECK_INLIERS)
    });
    let check = Check::of(found.inliers, neighbour);
    match check {
        Check::Agrees(apart) => println!(
            "{tag}{time_s:5.1}s match checked: {apart:.2} m from the match to the frame next to it"
        ),
        Check::Outvoted(apart) => println!(
            "{tag}{time_s:5.1}s match not checked: {apart:.2} m from a weaker match to the frame next to it"
        ),
        Check::Nothing => {
            println!("{tag}{time_s:5.1}s match not checked: no frame next to it matched");
        }
        Check::Refutes(apart) => {
            println!(
                "{tag}{time_s:5.1}s match to drone {}'s frame dropped: {} inliers, {apart:.2} m from the match to the frame next to it",
                j + 1,
                found.inliers
            );
            return;
        }
    }
    let believed = off <= gate_m(matches!(check, Check::Agrees(_)));
    drones[i].rig.log_match(j, snapshot.t, &found, believed);
    if !believed {
        println!(
            "{tag}{time_s:5.1}s match to drone {}'s frame dropped: {} inliers, {off:.1} m from the estimate",
            j + 1,
            found.inliers
        );
        return;
    }
    let my_drift = drones[i].drift_m();
    let sigma_i = MATCH_SIGMA_M.hypot(their_drift);
    let sigma_j = MATCH_SIGMA_M.hypot(my_drift);
    let took_i = drones[i]
        .rig
        .add_prior(found.t, placed_i, sigma_i, MATCH_SIGMA_DEG);
    // The other drone's frame is placed by this drone's estimate only if
    // this one has drifted less than that frame had.
    let send_j = my_drift < their_drift;
    let took_j = !send_j
        || drones[j]
            .rig
            .add_prior(snapshot.t, placed_j, sigma_j, MATCH_SIGMA_DEG);
    // How far the match put drone i from where it was (the truth, for the
    // report only).
    let error = (placed_i.translation - drones[i].rig.truth().translation).length();
    drones[i].match_errors.push(error);
    drones[i].meetings += 1;
    drones[j].meetings += 1;
    if took_i {
        drones[i].placed += 1;
        drones[i].met_at_m = drones[i].flown_est_m;
    }
    if send_j && took_j {
        drones[j].placed_at(snapshot.t);
    }
    if sigma_i < my_drift {
        // Fixed by a drone that had drifted less: its drift, combined.
        let fused = 1.0 / (my_drift.powi(-2) + sigma_i.powi(-2)).sqrt();
        drones[i].fixed_at_m =
            drones[i].flown_est_m - ((fused - MATCH_SIGMA_M) / DRIFT_PER_M).max(0.0);
    }
    println!(
        "{tag}{time_s:5.1}s met drone {}'s frame from {:.0}s: {} inliers, {off:.2} m from the estimate (sigma {sigma_i:.2} m here, {}{}); the match is {error:.2} m off the truth",
        j + 1,
        snapshot.t as f64 * 1e-9,
        found.inliers,
        if send_j {
            format!("{sigma_j:.2} m there")
        } else {
            "none there".to_string()
        },
        if took_i && took_j { "" } else { ", not taken" }
    );
}

/// The least true distance between two of the drones (m).
fn least_gap(drones: &[Drone]) -> f64 {
    let at: Vec<Vec3> = drones.iter().map(|d| d.rig.truth().translation).collect();
    at.iter()
        .enumerate()
        .flat_map(|(i, a)| at[i + 1..].iter().map(|b| (*a - *b).length()))
        .fold(f64::INFINITY, f64::min)
}

/// Prints what the fleet saw, how near its drones came to each other, and what
/// its map holds.
fn print_seen(m: &Mission, drones: &[Drone], closest_m: f64) {
    let explored_s = drones
        .iter()
        .map(|d| d.explored.map_or(d.rig.time_s(), |e| e.0))
        .fold(0.0, f64::max);
    let explored_seen = drones
        .iter()
        .filter_map(|d| d.explored.map(|e| e.1))
        .fold(0.0, f64::max);
    let coverage = &m.coverage;
    println!(
        "3D surface seen {:.1}% of the observable ({} voxels) when explored at {explored_s:.0}s after {} views; {:.1}% at the end",
        100.0 * explored_seen,
        coverage.observable_count(),
        m.views,
        100.0 * coverage.fraction()
    );
    if m.fleet {
        println!(
            "{} drones came no closer than {closest_m:.1} m to each other",
            drones.len()
        );
    }
    let map = &m.map;
    let occupied = map.occupied().count();
    let ghosts = m.stage.off_surface(map.occupied());
    // Traffic leaves its marks low over the street; a drifted estimate
    // doubles walls at any height.
    let low = ghosts
        .iter()
        .filter(|&&v| m.stage.height_over_surface(v).is_some_and(|h| h <= 3.0))
        .count();
    println!(
        "map knows {} voxels and holds {occupied} occupied, {} ({:.1}%) more than a voxel from any surface, {low} of them within 3 m over it",
        map.known(),
        ghosts.len(),
        100.0 * ghosts.len() as f64 / occupied.max(1) as f64
    );
}

fn main() {
    let server = string_arg("--visloc");
    let dir =
        PathBuf::from(string_arg("--out").unwrap_or_else(|| "target/aerial_active_slam".into()));
    // The clock starts with the rest on the pad, the time to fly after it.
    let max_time_s = rig::REST_S + number_arg("--time").unwrap_or(240.0);
    let count = number_arg("--drones").map_or(1, |n| n.max(1.0) as usize);
    let flag = |name: &str| std::env::args().any(|a| a == name);
    let seed = number_arg("--simulate").map(|n| n as u64);
    let air = air_from_args();
    assert!(
        seed.is_none() || (server.is_none() && count > 1 && flag("--meet") && !flag("--movers")),
        "--simulate is for --drones N --meet, without --visloc and --movers"
    );

    let city = string_arg("--city").map(PathBuf::from);
    if city.is_some() {
        scale::set(scale::CITY);
    }
    // The stage, and the ground under the take-off pads.
    let (mut stage, grounds) = match &city {
        Some(dir) => city::load(dir, flag("--movers"), count),
        None => {
            assert!(count == 1, "the apartment has room for one drone");
            (Stage::apartment(), vec![Vec3::new(PAD.0, 0.0, PAD.1)])
        }
    };
    stage.drone_look = (count > 1).then(|| movers::DroneLook::new(scale().drone_radius_m));
    if views::from_args(&mut stage) {
        return;
    }
    let camera = rig::camera_model();
    let pads: Vec<Vec3> = grounds
        .iter()
        .map(|g| *g + Vec3::new(0.0, scale().rest_height_m, 0.0))
        .collect();
    let hover = pads[0] + Vec3::new(0.0, scale().takeoff_m, 0.0);
    let coverage = Coverage::new(&stage, &camera, hover);
    println!(
        "{} surface voxels observable from the flying space",
        coverage.observable_count()
    );
    let mut map = VoxelMap::new(stage.lattice);
    // The space over each pad is taken to be clear before the camera, which
    // looks ahead and down, has seen it.
    let (radius, bottom, top) = scale().pad_clear_m;
    for (pad, ground) in pads.iter().zip(&grounds) {
        map.assume_free(*pad, radius, ground.y + bottom, ground.y + top);
    }
    map.worth = seed.map(Worth::new);
    let simulation = seed.map(|seed| Simulation::new(seed, &stage.render));
    let mut mission = Mission {
        stage: &stage,
        camera,
        map,
        coverage,
        max_time_s,
        view_score: number_arg("--nbv-weight").map_or(scale().view_score, ViewScore::PerMetre),
        revisit_after_m: number_arg("--revisit-after").unwrap_or(scale().revisit_after_m),
        meet_after_m: meet_after_m(),
        views: 0,
        fleet: count > 1,
        meet: count > 1 && (server.is_some() || seed.is_some()) && flag("--meet"),
        shared: Vec::new(),
    };
    let extra = if mission.meet {
        meet_options()
    } else {
        Vec::new()
    };
    let source = match (&simulation, &server) {
        (Some(simulation), _) => Source::Simulated(simulation),
        (None, Some(path)) => Source::Visloc(path, &extra),
        (None, None) => Source::Truth,
    };
    // One drone flies into `DIR`, more each into `DIR/droneN`.
    let mut drones: Vec<Drone> = pads
        .iter()
        .enumerate()
        .map(|(id, pad)| {
            let dir = if count > 1 {
                dir.join(format!("drone{}", id + 1))
            } else {
                dir.clone()
            };
            let gusts = Gusts::new(air, 1009 * seed.unwrap_or(0) + 17 + id as u64);
            Drone::new(id, &stage, *pad, &dir, source, gusts)
        })
        .collect();

    // The drones take turns, one control period each, so they keep time.
    let mut closest_m = f64::INFINITY;
    while drones.iter().any(|d| !d.landed()) {
        for i in 0..drones.len() {
            if drones[i].landed() {
                continue;
            }
            let others: Vec<Vec3> = drones
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != i)
                .flat_map(|(_, d)| d.keep_off().collect::<Vec<_>>())
                .collect();
            let fleet: Vec<Mover> = drones
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != i)
                .map(|(_, d)| d.mover())
                .collect();
            let seen: Vec<(Vec3, Quat)> = drones
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != i)
                .map(|(_, d)| {
                    let pose = d.rig.truth();
                    (pose.translation, pose.rotation)
                })
                .collect();
            mission.shared = if mission.meet {
                shared_frames(&drones, i)
            } else {
                Vec::new()
            };
            drones[i].step(&mut mission, &others, &fleet, &seen);
            if mission.meet {
                meet(&mut drones, i, &mission);
            }
        }
        closest_m = closest_m.min(least_gap(&drones));
    }

    for drone in &mut drones {
        drone.see(&mut mission);
    }
    print_seen(&mission, &drones, closest_m);
    for drone in drones {
        drone.report(&mission, server.is_some() || seed.is_some());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map3d::Lattice;

    fn kept(t: i64, x: f64, yaw: f64) -> (Snapshot, f64) {
        let snapshot = Snapshot {
            t,
            cam0: "cam0.png".into(),
            depth: "depth.png".into(),
            truth: Transform3::IDENTITY,
            estimate: Transform3::from_translation_rotation(
                Vec3::new(x, 20.0, 0.0),
                Quat::from_rotation_y(yaw),
            ),
        };
        (snapshot, 0.0)
    }

    #[test]
    fn the_descent_goes_on_past_where_the_ground_should_be() {
        let (site_m, below_m) = (2.0, scale().descend_below_m);
        let stand_m = site_m + scale().rest_height_m;
        // Above it, down to just under the site however high.
        for at_m in [stand_m + 5.0, stand_m] {
            assert!((descend_to_m(at_m, site_m) - (stand_m - below_m)).abs() < 1e-9);
        }
        // The estimate says it is in the ground, and nothing touched.
        let at_m = stand_m - 1.6;
        assert!((descend_to_m(at_m, site_m) - (at_m - below_m)).abs() < 1e-9);
    }

    #[test]
    fn only_the_way_ahead_has_to_be_clear() {
        let lattice = Lattice::new(Vec3::ZERO, Vec3::new(12.0, 1.0, 1.0));
        let y = lattice.centre(0).y;
        let at = |x: f64| Vec3::new(x, y, y);
        let path: Vec<Vec3> = (0..12).map(|i| at(f64::from(i) + 0.5)).collect();
        let mut map = VoxelMap::new(lattice);
        // A wall across the path at 6 m.
        map.observe(at(0.5), &[at(6.5)]);
        assert!(!way_clear(&map, &path, at(2.5)));
        assert!(way_clear(&map, &path, at(8.5)));
    }

    #[test]
    fn the_way_there_counts_and_not_the_straight_line() {
        // Two rooms side by side, joined at the far end of the wall.
        let lattice = Lattice::new(Vec3::ZERO, Vec3::new(8.0, 3.0, 6.0));
        let mut map = VoxelMap::new(lattice);
        map.assume_free(Vec3::new(4.0, 1.5, 3.0), 20.0, 0.0, 3.0);
        let eye = Vec3::new(1.0, 1.5, 1.5);
        let step = 0.5 * scale().voxel_m;
        let (along, up) = ((6.0 / step) as i32, (3.0 / step) as i32);
        for (i, j) in (0..along).flat_map(|i| (0..up).map(move |j| (i, j))) {
            // Straight on, so that no ray clears another's hit.
            let hit = Vec3::new(f64::from(i) * step, f64::from(j) * step, 3.0);
            for _ in 0..4 {
                map.observe(hit - Vec3::new(0.0, 0.0, 0.5), &[hit]);
            }
        }
        let anchor = |x: f64, z: f64, time_s: f64| Anchor {
            position: Vec3::new(x, 1.5, z),
            yaw_rad: 0.0,
            time_s,
        };
        // The older view is nearer in a straight line, behind the wall.
        let (behind, here) = (anchor(1.0, 4.5, 1.0), anchor(4.5, 1.5, 2.0));
        let pick = |anchors: &[Anchor], reach_m: f64| {
            pick_anchor(&map, anchors, &[], eye, 100.0, reach_m).map(|(a, path)| {
                let way_m = length_m(&path);
                (a.time_s, way_m)
            })
        };
        let (_, around_m) = pick(&[behind], 4.0).expect("a way around the wall");
        assert!(around_m > 8.0, "{around_m}");
        assert_eq!(pick(&[behind, here], 4.0).map(|p| p.0), Some(2.0));
        assert_eq!(pick(&[behind, here], 20.0).map(|p| p.0), Some(1.0));
        // With neither in reach, the shorter way.
        assert_eq!(pick(&[behind, here], 1.0).map(|p| p.0), Some(2.0));
    }

    #[test]
    fn a_way_back_along_the_way_there_starts_past_the_view() {
        let at = |x: f64| Vec3::new(x, 20.0, 0.0);
        // Past the view at 6 m, then back to 0 m.
        let next = [at(6.0), at(3.0), at(0.0)];
        let mut path = joined(&[at(0.0), at(3.0), at(6.0)], at(2.5), &next);
        assert_eq!(path, [at(2.5), at(3.0), at(6.0), at(3.0), at(0.0)]);
        let mut passing = Passing {
            position: at(6.0),
            nearest_m: f64::INFINITY,
            ahead: next.len(),
        };
        // On its way to the view it already looks along the way after it.
        assert!(passing.onward(&path).x < 0.0);
        assert!(!passing.passed(at(2.5), &mut path));
        assert!(!passing.passed(at(4.0), &mut path));
        assert_eq!(path.len(), 5);
        // It turns back short of the view.
        assert!(passing.passed(at(3.5), &mut path));
        assert_eq!(path, next);
        assert!(carrot(&path, at(3.5), 1.0).0.x < 3.5);
    }

    #[test]
    fn a_bigger_turn_starts_earlier() {
        let half = std::f64::consts::PI;
        assert!(turn_m(0.0, 0.0).abs() < 1e-9);
        assert!(turn_m(0.0, 1.0) > turn_m(0.0, 0.5));
        // The short way round.
        assert!((turn_m(0.9 * half, -0.9 * half) - turn_m(0.0, 0.2 * half)).abs() < 1e-9);
    }

    #[test]
    fn a_revisit_that_ends_after_the_exploring_is_not_begun() {
        let way = [Vec3::ZERO, Vec3::new(10.0 * scale().speed_m_s, 0.0, 0.0)];
        assert!(back_in_time(&way, 230.0, 240.5));
        assert!(!back_in_time(&way, 231.0, 240.5));
    }

    #[test]
    fn a_drone_slows_down_before_it_touches_the_ground() {
        let slow_m = scale::CITY.slow_above_site_m;
        // Room to brake from the one speed to the other, twice over.
        let (fast, slow) = (scale::CITY.descent_m_s, scale::CITY.climb_m_s);
        let brake_m = (fast * fast - slow * slow) / (2.0 * scale::CITY.acceleration_m_s2);
        assert!(slow_m > 2.0 * brake_m, "{slow_m} m for {brake_m} m");
        let above_m = scale().slow_above_site_m;
        assert!((descent_m_s(above_m + 0.1) - scale().descent_m_s).abs() < 1e-9);
        assert!((descent_m_s(above_m - 0.1) - scale().climb_m_s).abs() < 1e-9);
    }

    #[test]
    fn a_goal_another_drone_holds_is_taken() {
        let goal = Vec3::new(1.0, 2.0, 3.0);
        let room_m = scale().keep_apart_m + scale().arrive_m;
        let at = |part: f64| goal + Vec3::new(part * room_m, 0.0, 0.0);
        assert!(!taken(goal, &[]));
        assert!(!taken(goal, &[at(1.1), at(-2.0)]));
        assert!(taken(goal, &[at(-2.0), at(0.9)]));
    }

    #[test]
    fn with_no_other_view_in_reach_a_drone_asks_again_soon() {
        let (after_m, meet_after_m) = (330.0, 112.0);
        let left_m = after_m - flown_before_asking_again_m(after_m, meet_after_m);
        assert!((left_m - 28.0).abs() < 1e-9);
        // Never later than a whole stretch.
        assert!(flown_before_asking_again_m(20.0, meet_after_m).abs() < 1e-9);
    }

    #[test]
    fn a_view_where_a_revisit_failed_is_not_offered_again() {
        let anchor = |x: f64, yaw_rad: f64| Anchor {
            position: Vec3::new(x, 8.0, 0.0),
            yaw_rad,
            time_s: 14.0,
        };
        let anchors = [
            anchor(0.0, 3.1),
            anchor(1.0, -3.0),
            anchor(0.0, 1.5),
            anchor(5.0, 3.1),
        ];
        assert_eq!(worth_going_back_to(&anchors, &[]).len(), 4);
        // Itself and the one next to it facing the same way (across the
        // half turn) are out; one facing elsewhere and one farther off stay.
        let left = worth_going_back_to(&anchors, &anchors[..1]);
        let left: Vec<(f64, f64)> = left.iter().map(|a| (a.position.x, a.yaw_rad)).collect();
        assert_eq!(left, [(0.0, 1.5), (5.0, 3.1)]);
    }

    #[test]
    fn placing_an_old_frame_does_not_place_the_drone() {
        // Two drones that pass each other, some metres after the frame.
        assert!(places_it_now(0.0) && places_it_now(20.0));
        // A frame from a minute before.
        assert!(!places_it_now(130.0));
    }

    #[test]
    fn a_match_is_checked_against_the_nearest_frames_facing_the_same_way() {
        let camera = rig::camera_model();
        let frames = [
            kept(1, 0.0, 0.0),
            kept(2, 6.0, 0.0),
            kept(3, 1.0, 1.5),
            kept(4, 3.0, 0.2),
            kept(5, 20.0, 0.0),
            kept(6, -4.0, 0.0),
        ];
        let near = frames_next_to(&frames, &frames[0].0, &camera);
        // Not itself, not the one turned away or far off, and only two.
        assert_eq!(near.iter().map(|s| s.t).collect::<Vec<_>>(), [4, 6]);
    }

    #[test]
    fn a_match_nothing_checked_is_believed_only_near_the_estimate() {
        // Met in full flights: a true match after much drift (checked), the
        // farthest true one nothing checked, and a bad one.
        assert!(1.61 <= gate_m(true));
        assert!(0.93 <= gate_m(false));
        assert!(3.82 > gate_m(false));
    }

    #[test]
    fn a_weaker_match_does_not_refute_a_stronger_one() {
        // The true match of 83 points dropped in a full flight.
        assert_eq!(Check::of(83, Some((0.48, 39))), Check::Outvoted(0.48));
        assert_eq!(Check::of(39, Some((0.48, 83))), Check::Refutes(0.48));
        assert_eq!(Check::of(50, Some((0.48, 50))), Check::Refutes(0.48));
        assert_eq!(Check::of(83, Some((0.1, 39))), Check::Agrees(0.1));
        assert_eq!(Check::of(83, None), Check::Nothing);
    }

    #[test]
    fn a_bad_match_disagrees_with_the_frame_next_to_it() {
        let camera = rig::camera_model();
        let near = [kept(2, 3.0, 0.2).0, kept(3, -4.0, 0.0).0];
        let truth = Transform3::from_translation_rotation(
            Vec3::new(1.0, 21.0, 2.0),
            Quat::from_rotation_y(0.1),
        );
        // The estimate is off; the matcher finds the true pose, but only
        // against the second frame.
        let estimate =
            Transform3::from_translation_rotation(Vec3::new(2.0, 21.0, 2.5), truth.rotation);
        let mut asked = Vec::new();
        let mut apart = |placed: Vec3, matching: i64| {
            placed_apart(&near, &camera, estimate, placed, |s, _| {
                asked.push(s.t);
                let (c, r) = camera.pose_of(s.estimate);
                let (centre, rotation) = camera.pose_of(truth);
                (s.t == matching).then(|| PeerMatch {
                    t: 9,
                    translation: r.inverse() * (centre - c),
                    rotation: r.inverse() * rotation,
                    inliers: 40,
                })
            })
        };
        let (good, points) = apart(truth.translation, 3).expect("the second frame matches");
        assert!(good < 1e-6 && points == 40, "{good} {points}");
        let (bad, _) = apart(truth.translation + Vec3::new(0.5, 0.0, 0.0), 3).expect("matches");
        assert!((bad - 0.5).abs() < 1e-6 && bad > MEET_AGREE_M, "{bad}");
        assert_eq!(apart(truth.translation, 7), None);
        assert_eq!(asked, [2, 3, 2, 3, 2, 3]);
    }
}
