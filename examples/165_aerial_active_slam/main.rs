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
//!   [--time 240] [--nbv-weight 15] [--city target/plateau/tokyo23 [--movers]] [--revisit-after M]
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
//! ([`movers`]). The run goes to `DIR` (default `target/aerial_active_slam`)
//! as a `EuRoC` tree that `tools/visual_active_slam_tsdf.py` takes.

mod city;
mod map3d;
mod movers;
mod rig;
mod scale;
mod world;

use map3d::{View, VoxelMap};
use rig::Rig;
use rne_math::Vec3;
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

#[allow(clippy::too_many_lines)]
fn main() {
    let server = string_arg("--visloc");
    let dir =
        PathBuf::from(string_arg("--out").unwrap_or_else(|| "target/aerial_active_slam".into()));
    let max_time_s = number_arg("--time").unwrap_or(240.0);
    let weight = number_arg("--nbv-weight").unwrap_or(15.0);

    let city = string_arg("--city").map(PathBuf::from);
    if city.is_some() {
        scale::set(scale::CITY);
    }
    // The stage, and the ground under the take-off pad.
    let (stage, ground) = match &city {
        Some(dir) => city::load(dir, std::env::args().any(|a| a == "--movers")),
        None => (Stage::apartment(), Vec3::new(PAD.0, 0.0, PAD.1)),
    };
    let camera = rig::camera_model();
    let pad = ground + Vec3::new(0.0, scale().rest_height_m, 0.0);
    let hover = pad + Vec3::new(0.0, scale().takeoff_m, 0.0);
    let mut coverage = Coverage::new(&stage, &camera, hover);
    println!(
        "{} surface voxels observable from the flying space",
        coverage.observable_count()
    );
    let mut map = VoxelMap::new(stage.lattice);
    // The space over the pad is taken to be clear before the camera, which
    // looks ahead and down, has seen it.
    let (radius, bottom, top) = scale().pad_clear_m;
    map.assume_free(pad, radius, ground.y + bottom, ground.y + top);
    let mut rig = Rig::new(&stage, pad, PAD_YAW_RAD, &dir, server.as_deref());

    let mut phase = Phase::TakeOff;
    let mut target = hover;
    let mut yaw = PAD_YAW_RAD;
    let mut views = 0;
    let mut explored: Option<(f64, f64)> = None;
    let mut distance_m = 0.0;
    let mut last = rig.truth().translation;
    let mut since_check_s = 0.0;
    // Active loop closure: views held (to come back to), metres flown on
    // the estimate, and where the last revisit set off. Every correction
    // is not a sign the drift is bounded (most close loops over a few
    // seconds), so the drone goes back every `revisit_after_m` regardless.
    let revisit_after_m = number_arg("--revisit-after").unwrap_or(scale().revisit_after_m);
    let mut anchors: Vec<Anchor> = Vec::new();
    let mut flown_est_m = 0.0;
    let mut last_est = rig.estimate().translation;
    let mut fix_at_m = 0.0;
    let mut revisits = 0;
    while !matches!(phase, Phase::Landed) {
        let time_s = rig.time_s();
        if time_s >= max_time_s + LANDING_TIME_S {
            // Keep the run (the server's trajectories, the report) rather
            // than lose it to a panic; the report says it did not land.
            println!("{time_s:.1}s did not land: {}", phase.name());
            break;
        }
        for frame in rig.take_frames() {
            map.observe(frame.origin_est, &frame.points_est);
            map.observe_free(frame.origin_est, &frame.misses_est);
            map.see_texture(&frame.points_est, &frame.textured);
            coverage.see(&frame.points_true);
        }
        let est = rig.estimate();
        let at = est.translation;
        let est_yaw = rig.estimate_yaw();
        flown_est_m += (at - last_est).length();
        last_est = at;
        since_check_s += CONTROL_S;
        let mut radius = scale().drone_radius_m;
        phase = match phase {
            Phase::TakeOff => {
                target = hover;
                if (at - hover).length() < scale().arrive_m {
                    Phase::LookAround { turns: 0 }
                } else {
                    Phase::TakeOff
                }
            }
            Phase::LookAround { turns } => {
                yaw = map3d::wrap(PAD_YAW_RAD + std::f64::consts::FRAC_PI_2 * f64::from(turns + 1));
                if map3d::wrap(yaw - est_yaw).abs() < ARRIVE_RAD {
                    anchors.push(Anchor {
                        position: at,
                        yaw_rad: yaw,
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
                if time_s <= max_time_s && flown_est_m - fix_at_m > revisit_after_m =>
            {
                // Far enough on dead reckoning: go back to an earlier view
                // for visloc-rs to recognise, or (none reachable) wait for
                // another stretch before asking again.
                fix_at_m = flown_est_m;
                match pick_anchor(&map, &anchors, at, time_s, 0.7 * revisit_after_m) {
                    Some((anchor, path)) => {
                        revisits += 1;
                        println!(
                            "{time_s:5.1}s {revisit_after_m:.0} m since the last revisit: revisit {revisits}, back to the view at ({:.1}, {:.1}, {:.1}) from {:.0}s",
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
                            corrections: rig.corrections,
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
                target = carrot_at;
                yaw = if to_goal > scale().face_goal_m && heading.x.hypot(heading.z) > 0.3 {
                    yaw_of(heading)
                } else {
                    anchor.yaw_rad
                };
                let arrived = to_goal < scale().arrive_m
                    && map3d::wrap(anchor.yaw_rad - est_yaw).abs() < ARRIVE_RAD;
                let closed = rig.corrections != corrections;
                let blocked = since_check_s >= 1.0 && {
                    since_check_s = 0.0;
                    !map.path_clear(&path, 1)
                };
                if closed
                    || blocked
                    || held_s >= scale().revisit_hold_s
                    || time_s - since > scale().view_timeout_s
                {
                    println!(
                        "{time_s:5.1}s revisit {revisits} {}",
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
                    if time_s > max_time_s {
                        return None;
                    }
                    let chosen = map.best_view(&camera, at, 0.0, weight)?;
                    views += 1;
                    println!(
                        "{time_s:5.1}s 3D surface seen {:4.1}%; view {views} at ({:.1}, {:.1}, {:.1}) facing {:.0} deg: {} frontier voxels, {} textured rays",
                        100.0 * coverage.fraction(),
                        chosen.position.x,
                        chosen.position.y,
                        chosen.position.z,
                        chosen.yaw_rad.to_degrees(),
                        chosen.gain_voxels,
                        chosen.textured_rays
                    );
                    since_check_s = 0.0;
                    Some((chosen, time_s))
                });
                match view {
                    None => {
                        explored = Some((time_s, coverage.fraction()));
                        println!(
                            "{time_s:5.1}s explored: 3D surface seen {:.1}% after {views} views",
                            100.0 * coverage.fraction()
                        );
                        match map.landing_site(at) {
                            Some((site, path)) => {
                                println!(
                                    "{time_s:5.1}s landing site at ({:.2}, {:.2}, {:.2})",
                                    site.x, site.y, site.z
                                );
                                Phase::Approach { site, path }
                            }
                            None => {
                                println!("{time_s:5.1}s no landing site: landing below");
                                Phase::Descend {
                                    site: Vec3::new(at.x, 0.0, at.z),
                                }
                            }
                        }
                    }
                    Some((v, since)) => {
                        let to_goal = (v.position - at).length();
                        let (carrot_at, heading) = carrot(&v.path, at, scale().lookahead_m);
                        target = carrot_at;
                        yaw = if to_goal > scale().face_goal_m && heading.x.hypot(heading.z) > 0.3 {
                            yaw_of(heading)
                        } else {
                            v.yaw_rad
                        };
                        let arrived = to_goal < scale().arrive_m
                            && map3d::wrap(v.yaw_rad - est_yaw).abs() < ARRIVE_RAD;
                        let blocked = since_check_s >= 1.0 && {
                            since_check_s = 0.0;
                            !map.path_clear(&v.path, 1)
                        };
                        let timed_out = time_s - since > scale().view_timeout_s;
                        let done = arrived && held_s + CONTROL_S >= HOLD_S;
                        if done {
                            anchors.push(Anchor {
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
                target = carrot_at;
                if heading.x.hypot(heading.z) > 0.3 && (end - at).length() > scale().face_goal_m {
                    yaw = yaw_of(heading);
                }
                if (end - at).length() < scale().arrive_m {
                    Phase::Descend { site }
                } else {
                    Phase::Approach { site, path }
                }
            }
            Phase::Descend { site } => {
                radius = scale().legs_radius_m;
                target =
                    site + Vec3::new(0.0, scale().rest_height_m - scale().descend_below_m, 0.0);
                if at.y - (site.y + scale().rest_height_m) < 0.03 && rig.velocity().length() < 0.05
                {
                    Phase::Landed
                } else {
                    Phase::Descend { site }
                }
            }
            Phase::Landed => Phase::Landed,
        };
        rig.fly(&stage, target, yaw, CONTROL_S, radius);
        if let Some(direction) = rig.take_bump() {
            if matches!(phase, Phase::Descend { .. }) && direction.y < -TOUCHDOWN_COS {
                // The legs met the ground on the way down: a touchdown, as a
                // flight controller's landing detector would call it, even
                // if the estimate puts the drone a few centimetres higher.
                rig.touched_down();
                phase = Phase::Landed;
            } else {
                // Something the map did not show: mark it where the body
                // touched it (on the estimate) and plan again from here.
                let at = rig.estimate().translation;
                map.mark_bump(
                    at + direction * (radius + scale().bump_radius_m),
                    scale().bump_radius_m,
                );
                phase = match phase {
                    Phase::Explore { .. } | Phase::Revisit { .. } => Phase::Explore {
                        view: None,
                        held_s: 0.0,
                    },
                    Phase::Approach { .. } => match map.landing_site(at) {
                        Some((site, path)) => Phase::Approach { site, path },
                        None => Phase::Descend {
                            site: Vec3::new(at.x, 0.0, at.z),
                        },
                    },
                    other => other,
                };
            }
        }
        let now = rig.truth().translation;
        distance_m += (now - last).length();
        last = now;
    }

    for frame in rig.take_frames() {
        coverage.see(&frame.points_true);
    }
    let truth = rig.truth().translation;
    let landing = match stage.support(truth, 0.12) {
        _ if !matches!(phase, Phase::Landed) => "NOT landed (out of time)".to_string(),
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
    for (i, c) in rig.contacts.iter().enumerate().take(12) {
        println!(
            "collision {} at ({:.2}, {:.2}, {:.2})",
            i + 1,
            c.x,
            c.y,
            c.z
        );
    }
    let (mean, max) = rig.error();
    let (explored_s, explored_seen) = explored.unwrap_or((rig.time_s(), coverage.fraction()));
    println!(
        "3D surface seen {:.1}% of the observable ({} voxels) when explored at {explored_s:.0}s after {views} views; {:.1}% at the end",
        100.0 * explored_seen,
        coverage.observable_count(),
        100.0 * coverage.fraction()
    );
    println!(
        "ended at {:.0}s at ({:.2}, {:.2}, {:.2}) {landing}; flew {distance_m:.1} m, {} collisions, map knows {} voxels",
        rig.time_s(),
        truth.x,
        truth.y,
        truth.z,
        rig.collisions,
        map.known()
    );
    let occupied = map.occupied().count();
    let ghosts = stage.off_surface(map.occupied());
    // Traffic leaves its marks low over the street; a drifted estimate
    // doubles walls at any height.
    let low = ghosts
        .iter()
        .filter(|&&v| stage.height_over_surface(v).is_some_and(|h| h <= 3.0))
        .count();
    println!(
        "map holds {occupied} occupied voxels, {} ({:.1}%) more than a voxel from any surface, {low} of them within 3 m over it",
        ghosts.len(),
        100.0 * ghosts.len() as f64 / occupied.max(1) as f64
    );
    println!(
        "estimate error mean {mean:.3} m, max {max:.3} m{}",
        if server.is_some() {
            format!(
                ", {} mapper corrections, {revisits} revisits",
                rig.corrections
            )
        } else {
            " (ground-truth poses)".to_string()
        }
    );
    rig.finish();
}
