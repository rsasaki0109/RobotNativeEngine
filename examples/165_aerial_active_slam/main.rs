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
//!   [--time 240] [--nbv-weight 15] [--city target/plateau/tokyo23 [--movers] [--drones N]] [--revisit-after M]
//! ```
//!
//! The stage is `ReplicaCAD`'s (as for example 164's `--world replicacad`;
//! not committed), or with `--city DIR` a PLATEAU block of Shibuya
//! ([`city`]; tiles from `scripts/fetch_plateau_tokyo.py --textures
//! --texture-size 1024`), flown at city scale ([`scale::CITY`]). `--time S` bounds the exploration (default 240 s);
//! `--nbv-weight W` is the frontier voxels a metre of flight must buy
//! (default 15). `--revisit-after M` flies back to an earlier view every
//! M metres for visloc-rs to close a loop (150 over the city, off in the
//! apartment). `--movers` puts cars and people on the city's roads
//! ([`movers`]). `--drones N` flies N drones over the city on one shared
//! map, each from its own pad. The run goes to `DIR` (default `target/aerial_active_slam`)
//! as a `EuRoC` tree that `tools/visual_active_slam_tsdf.py` takes (each
//! drone's in `DIR/droneN`).

mod city;
mod map3d;
mod movers;
mod rig;
mod scale;
mod world;

use map3d::{View, VoxelMap};
use rig::Rig;
use rne_math::{Quat, Vec3};
use scale::scale;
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
/// Time after `--time` for the flight to the landing site and the descent.
const LANDING_TIME_S: f64 = 120.0;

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
    /// start, `held_s` there, and the corrections count on setting off.
    Revisit {
        anchor: Anchor,
        path: Vec<Vec3>,
        since: f64,
        held_s: f64,
        corrections: usize,
    },
    Approach {
        site: Vec3,
        path: Vec<Vec3>,
    },
    Descend {
        site: Vec3,
    },
    Landed,
}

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

/// The earlier view to fly back to from `at`: among anchors at least
/// [`ANCHOR_AGE_S`] old, the earliest within `reach_m` (the estimate had
/// drifted least there, and a loop to it takes the drift since away), else
/// the nearest; the first of three the map has a path to.
fn pick_anchor(
    map: &VoxelMap,
    anchors: &[Anchor],
    at: Vec3,
    time_s: f64,
    reach_m: f64,
) -> Option<(Anchor, Vec<Vec3>)> {
    let mut old: Vec<Anchor> = anchors
        .iter()
        .filter(|a| time_s - a.time_s >= ANCHOR_AGE_S)
        .copied()
        .collect();
    old.sort_by(|a, b| {
        let key = |x: &Anchor| {
            let d = (x.position - at).length();
            if d <= reach_m {
                (0, x.time_s)
            } else {
                (1, d)
            }
        };
        let (ka, kb) = (key(a), key(b));
        ka.0.cmp(&kb.0).then(ka.1.total_cmp(&kb.1))
    });
    old.into_iter().take(3).find_map(|a| {
        map.path_to(at, a.position, 2.0 * scale().voxel_m)
            .map(|path| (a, path))
    })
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

/// The point `lookahead` along `path` past the point nearest `at`, and the
/// direction of the path there.
fn carrot(path: &[Vec3], at: Vec3, lookahead: f64) -> (Vec3, Vec3) {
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
    let (_, mut i, t) = best;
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

/// What every drone shares: the stage, the one map they all build and plan
/// on, and the score.
struct Mission<'a> {
    stage: &'a Stage,
    camera: map3d::CameraModel,
    map: VoxelMap,
    coverage: Coverage,
    max_time_s: f64,
    weight: f64,
    revisit_after_m: f64,
    /// Views chosen by any drone.
    views: usize,
    /// More than one drone: their lines say which.
    fleet: bool,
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
    flown_est_m: f64,
    last_est: Vec3,
    fix_at_m: f64,
    revisits: usize,
}

impl Drone {
    fn new(
        id: usize,
        stage: &Stage,
        pad: Vec3,
        dir: &std::path::Path,
        server: Option<&str>,
    ) -> Self {
        let rig = Rig::new(stage, pad, PAD_YAW_RAD, dir, server);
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
            flown_est_m: 0.0,
            last_est,
            fix_at_m: 0.0,
            revisits: 0,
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

    /// Puts the frames since the last step in the map and the score.
    fn see(&mut self, m: &mut Mission) {
        for frame in self.rig.take_frames() {
            m.map.observe(frame.origin_est, &frame.points_est);
            m.map.observe_free(frame.origin_est, &frame.misses_est);
            m.map.see_texture(&frame.points_est, &frame.textured);
            m.coverage.see(&frame.points_true);
        }
    }

    /// One control period: decide on the map, fly, handle a bump. `others`
    /// are the other drones' [`Drone::keep_off`] points, `seen` their true
    /// poses (for the cameras).
    fn step(&mut self, m: &mut Mission, others: &[Vec3], seen: &[(Vec3, Quat)]) {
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
        self.rig
            .fly(m.stage, self.target, self.yaw, CONTROL_S, self.radius, seen);
        if let Some(direction) = self.rig.take_bump() {
            self.bumped(m, direction, others);
        }
        let now = self.rig.truth().translation;
        self.distance_m += (now - self.last).length();
        self.last = now;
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
                if time_s <= m.max_time_s
                    && self.flown_est_m - self.fix_at_m > m.revisit_after_m =>
            {
                // Far enough on dead reckoning: go back to an earlier view
                // for visloc-rs to recognise, or (none reachable) wait for
                // another stretch before asking again.
                self.fix_at_m = self.flown_est_m;
                match pick_anchor(&m.map, &self.anchors, at, time_s, 0.7 * m.revisit_after_m) {
                    Some((anchor, path)) => {
                        self.revisits += 1;
                        println!(
                            "{tag}{time_s:5.1}s {:.0} m since the last revisit: revisit {}, back to the view at ({:.1}, {:.1}, {:.1}) from {:.0}s",
                            m.revisit_after_m,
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
                            corrections: self.rig.corrections,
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
                let closed = self.rig.corrections != corrections;
                let blocked = self.since_check_s >= 1.0 && {
                    self.since_check_s = 0.0;
                    !m.map.path_clear(&path, 1)
                };
                if closed
                    || blocked
                    || held_s >= scale().revisit_hold_s
                    || time_s - since > scale().view_timeout_s
                {
                    println!(
                        "{tag}{time_s:5.1}s revisit {} {}",
                        self.revisits,
                        if closed {
                            "closed a loop"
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
                        corrections,
                    }
                }
            }
            Phase::Explore { view, held_s } => {
                let view = view.or_else(|| {
                    if time_s > m.max_time_s {
                        return None;
                    }
                    let chosen = m
                        .map
                        .best_view(&m.camera, at, 0.0, m.weight, self.id, others)?;
                    self.views += 1;
                    m.views += 1;
                    println!(
                        "{tag}{time_s:5.1}s 3D surface seen {:4.1}%; view {} at ({:.1}, {:.1}, {:.1}) facing {:.0} deg: {} frontier voxels, {} textured rays",
                        100.0 * m.coverage.fraction(),
                        m.views,
                        chosen.position.x,
                        chosen.position.y,
                        chosen.position.z,
                        chosen.yaw_rad.to_degrees(),
                        chosen.gain_voxels,
                        chosen.textured_rays
                    );
                    self.since_check_s = 0.0;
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
                        match m.map.landing_site(at, others) {
                            Some((site, path)) => {
                                println!(
                                    "{tag}{time_s:5.1}s landing site at ({:.2}, {:.2}, {:.2})",
                                    site.x, site.y, site.z
                                );
                                Phase::Approach { site, path }
                            }
                            None => {
                                println!("{tag}{time_s:5.1}s no landing site: landing below");
                                Phase::Descend {
                                    site: Vec3::new(at.x, 0.0, at.z),
                                }
                            }
                        }
                    }
                    Some((v, since)) => {
                        let to_goal = (v.position - at).length();
                        let (carrot_at, heading) = carrot(&v.path, at, scale().lookahead_m);
                        self.target = carrot_at;
                        self.yaw =
                            if to_goal > scale().face_goal_m && heading.x.hypot(heading.z) > 0.3 {
                                yaw_of(heading)
                            } else {
                                v.yaw_rad
                            };
                        let arrived = to_goal < scale().arrive_m
                            && map3d::wrap(v.yaw_rad - est_yaw).abs() < ARRIVE_RAD;
                        let blocked = self.since_check_s >= 1.0 && {
                            self.since_check_s = 0.0;
                            !m.map.path_clear(&v.path, 1)
                        };
                        let timed_out = time_s - since > scale().view_timeout_s;
                        let done = arrived && held_s + CONTROL_S >= HOLD_S;
                        if done {
                            self.anchors.push(Anchor {
                                position: at,
                                yaw_rad: v.yaw_rad,
                                time_s,
                            });
                        }
                        if blocked || timed_out || done {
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
            Phase::Approach { site, path } => {
                let end = path[path.len() - 1];
                let (carrot_at, heading) = carrot(&path, at, scale().lookahead_m);
                self.target = carrot_at;
                if heading.x.hypot(heading.z) > 0.3 && (end - at).length() > scale().face_goal_m {
                    self.yaw = yaw_of(heading);
                }
                if (end - at).length() < scale().arrive_m {
                    Phase::Descend { site }
                } else {
                    Phase::Approach { site, path }
                }
            }
            Phase::Descend { site } => {
                self.radius = scale().legs_radius_m;
                self.target =
                    site + Vec3::new(0.0, scale().rest_height_m - scale().descend_below_m, 0.0);
                if at.y - (site.y + scale().rest_height_m) < 0.03
                    && self.rig.velocity().length() < 0.05
                {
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
            Phase::Approach { .. } => match m.map.landing_site(at, others) {
                Some((site, path)) => Phase::Approach { site, path },
                None => Phase::Descend {
                    site: Vec3::new(at.x, 0.0, at.z),
                },
            },
            other => other,
        };
    }

    /// The drone's lines of the report; its rig's run is written out.
    fn report(self, m: &Mission, server: bool) {
        let tag = self.tag(m);
        let truth = self.rig.truth().translation;
        let landing = match m.stage.support(truth, 0.12) {
            _ if self.rig.time_s() >= m.max_time_s + LANDING_TIME_S => {
                "NOT landed (out of time)".to_string()
            }
            Some((lo, hi)) if hi - lo < 0.05 && (truth.y - hi) < 0.25 => {
                if hi < 0.1 {
                    "on the floor, flat".to_string()
                } else {
                    format!("on a surface {hi:.2} m up, flat")
                }
            }
            Some((lo, hi)) => format!(
                "NOT flat: support {lo:.2}-{hi:.2} m, body at {:.2} m",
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
        let (mean, max) = self.rig.error();
        println!(
            "{tag}estimate error mean {mean:.3} m, max {max:.3} m{}",
            if server {
                format!(
                    ", {} mapper corrections, {} revisits",
                    self.rig.corrections, self.revisits
                )
            } else {
                " (ground-truth poses)".to_string()
            }
        );
        self.rig.finish();
    }
}

fn main() {
    let server = string_arg("--visloc");
    let dir =
        PathBuf::from(string_arg("--out").unwrap_or_else(|| "target/aerial_active_slam".into()));
    let max_time_s = number_arg("--time").unwrap_or(240.0);
    let weight = number_arg("--nbv-weight").unwrap_or(15.0);
    let count = number_arg("--drones").map_or(1, |n| n.max(1.0) as usize);

    let city = string_arg("--city").map(PathBuf::from);
    if city.is_some() {
        scale::set(scale::CITY);
    }
    // The stage, and the ground under the take-off pads.
    let (mut stage, grounds) = match &city {
        Some(dir) => city::load(dir, std::env::args().any(|a| a == "--movers"), count),
        None => {
            assert!(count == 1, "the apartment has room for one drone");
            (Stage::apartment(), vec![Vec3::new(PAD.0, 0.0, PAD.1)])
        }
    };
    if count > 1 {
        stage.drone_look = Some(movers::DroneLook::new(scale().drone_radius_m));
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
    let mut mission = Mission {
        stage: &stage,
        camera,
        map,
        coverage,
        max_time_s,
        weight,
        revisit_after_m: number_arg("--revisit-after").unwrap_or(scale().revisit_after_m),
        views: 0,
        fleet: count > 1,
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
            Drone::new(id, &stage, *pad, &dir, server.as_deref())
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
            let seen: Vec<(Vec3, Quat)> = drones
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != i)
                .map(|(_, d)| {
                    let pose = d.rig.truth();
                    (pose.translation, pose.rotation)
                })
                .collect();
            drones[i].step(&mut mission, &others, &seen);
        }
        for (i, a) in drones.iter().enumerate() {
            for b in &drones[i + 1..] {
                let gap = (a.rig.truth().translation - b.rig.truth().translation).length();
                closest_m = closest_m.min(gap);
            }
        }
    }

    for drone in &mut drones {
        drone.see(&mut mission);
    }
    let explored_s = drones
        .iter()
        .map(|d| d.explored.map_or(d.rig.time_s(), |e| e.0))
        .fold(0.0, f64::max);
    let explored_seen = drones
        .iter()
        .filter_map(|d| d.explored.map(|e| e.1))
        .fold(0.0, f64::max);
    let coverage = &mission.coverage;
    println!(
        "3D surface seen {:.1}% of the observable ({} voxels) when explored at {explored_s:.0}s after {} views; {:.1}% at the end",
        100.0 * explored_seen,
        coverage.observable_count(),
        mission.views,
        100.0 * coverage.fraction()
    );
    if count > 1 {
        println!("{count} drones came no closer than {closest_m:.1} m to each other");
    }
    let map = &mission.map;
    let occupied = map.occupied().count();
    let ghosts = stage.off_surface(map.occupied());
    // Traffic leaves its marks low over the street; a drifted estimate
    // doubles walls at any height.
    let low = ghosts
        .iter()
        .filter(|&&v| stage.height_over_surface(v).is_some_and(|h| h <= 3.0))
        .count();
    println!(
        "map knows {} voxels and holds {occupied} occupied, {} ({:.1}%) more than a voxel from any surface, {low} of them within 3 m over it",
        map.known(),
        ghosts.len(),
        100.0 * ghosts.len() as f64 / occupied.max(1) as f64
    );
    for drone in drones {
        drone.report(&mission, server.is_some());
    }
}
