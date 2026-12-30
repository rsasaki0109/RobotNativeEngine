//! Walkers crossing the robot's route, as splat actors.
//!
//! `RNE_WALKERS=DIR` loads `DIR/walker_<i>_phase_<k>.ply` (visloc-rs
//! `ros2/visloc-ros2/gs/walker_splat_plys.py`: x forward, z up, feet at z = 0)
//! for `RNE_WALKER_COUNT` walkers (default 4), scaled by `RNE_WALKER_SCALE`
//! (default 1). Each walks back and forth along its own line across the
//! route, cycling its gait phases with the distance walked. A
//! `DIR/walkers.json` may give the metres per cycle (`stride_m`, one number or
//! one per model). Models with `walker_<i>_stand_<k>.ply` too (textured people
//! with captured motion: `rocketbox_splat_plys.py`, same place) play those
//! frames, `stand_hz` a second, where a scene has them stand.
//!
//! `RNE_WALKER_NEAR=N` is for many detailed models: only the `N` walkers
//! nearest in front of the camera are drawn in full (up to 34,000 Gaussians),
//! the others with 7,000 each, so that they fit in one GPU buffer.
//!
//! With `RNE_WALKER_MODE=ahead` they keep instead to the robot: walker `i`
//! stays `AHEAD_M[i]` in front of it and crosses its view from side to side,
//! as people walking just ahead of a robot do, so they hide much of what the
//! camera sees. Each faces the way it actually moves (the robot's way plus
//! its crossing, turned smoothly) and steps with the distance it covers.
//!
//! With `RNE_WALKER_MODE=crowd` they walk on their own instead: each appears
//! 2-9 m ahead of the robot and walks straight on at its own speed (1.0-1.4
//! m/s), across the robot's way, towards it or ahead of it the same way,
//! facing where it goes; once it is behind the robot or 10 m away it appears
//! ahead again. Seeded, so an episode repeats exactly. `RNE_CROWD_RANGE_M`
//! (10) scales those distances. Indoors, `RNE_CROWD_AREA="x0,z0,x1,z1"` (RNE
//! world) keeps them on that open floor instead, for the whole episode: each
//! walks from one random point of it to the next, turning smoothly, so none
//! walks through the furniture around it and none appears or vanishes.
//!
//! With `RNE_WALKER_MODE=route` they walk the episode's route loop for the
//! whole episode, as people on a pavement: each its own way round (with the
//! robot or towards it), at its own pace (0.8-1.3 m/s) and a little to one
//! side of the route, turning smoothly at its corners.
//!
//! With `RNE_WALKER_MODE=still` they stand at the start of their lines,
//! facing along them, for the whole episode: people waiting or at a desk
//! while a map is built, who are gone when the robot localizes in it.

use std::fs;
use std::path::{Path, PathBuf};

use rne_math::{Quat, Transform3, Vec3};
use rne_render_3dgs::{load_splat_actor, SplatActorAsset};
use serde::Deserialize;

/// Lines (RNE world x, z) the walkers pace, crossing the rounded-rectangle route.
const LINES: &[([f64; 2], [f64; 2])] = &[
    ([-3.6, -3.8], [-0.2, -3.8]),
    ([-2.0, -5.6], [-2.0, -2.2]),
    ([-3.4, -2.6], [-0.4, -5.2]),
    ([-0.6, -2.5], [-3.2, -5.0]),
    ([-3.6, -4.4], [-0.2, -4.4]),
    ([-1.4, -5.6], [-1.4, -2.2]),
];
const SPEEDS: &[f64] = &[0.8, 0.6, 0.7, 0.9, 0.75, 0.65];
/// Metres per gait cycle where `walkers.json` does not say.
const STRIDE: f64 = 1.4;
/// `ahead` mode: distance in front of the robot, sideways amplitude and
/// period of each walker's crossing, in metres and seconds.
const AHEAD_M: &[f64] = &[0.8, 1.2, 1.6, 2.0, 1.0, 1.4];
const SWAY_M: &[f64] = &[0.6, 0.8, 1.0, 1.2, 0.7, 0.9];
const SWAY_PERIOD_S: &[f64] = &[5.0, 6.0, 7.0, 8.0, 5.5, 6.5];

pub(crate) struct Walkers {
    /// Per walker: its gait phases, then its standing frames (`stands`).
    pub(crate) phases: Vec<Vec<SplatActorAsset>>,
    /// Per walker: how many of `phases` are standing frames; 0 for models
    /// without any, which stand in a gait phase.
    pub(crate) stands: Vec<usize>,
    /// Per walker: metres travelled per gait cycle.
    pub(crate) strides: Vec<f64>,
    /// `RNE_WALKER_NEAR`: how many walkers are drawn in full, and the coarse
    /// frames of the others (as `phases`; empty when all are drawn in full).
    near: usize,
    coarse: Vec<Vec<SplatActorAsset>>,
    /// Standing frames shown per second.
    stand_hz: f64,
    pub(crate) scale: f64,
    /// `RNE_WALKER_MODE=ahead`: keep in front of the robot.
    pub(crate) ahead: bool,
    /// `RNE_WALKER_MODE=still`: stand at the start of their lines.
    pub(crate) still: bool,
    /// `RNE_WALKER_MODE=crowd`: walk on their own around the robot.
    pub(crate) crowd: bool,
    crowd_state: Vec<Option<CrowdWalker>>,
    /// `crowd` mode: how far away a walker appears again (m, before
    /// `scale`); where it appears scales with it.
    crowd_range_m: f64,
    /// `crowd` mode: the open floor (x0, z0, x1, z1) walkers stay on.
    crowd_area: Option<[f64; 4]>,
    /// `RNE_WALKER_MODE=route`: walk the route loop (see [`Self::set_route`]).
    pub(crate) route_mode: bool,
    route: Vec<[f64; 2]>,
    striders: Vec<Option<Strider>>,
    /// `ahead` mode, per walker: last position (x, z), heading (unit x, z)
    /// and distance covered.
    track: Vec<Option<AheadTrack>>,
}

#[derive(Clone, Copy)]
struct AheadTrack {
    x: f64,
    z: f64,
    heading: (f64, f64),
    walked: f64,
}

/// `crowd` mode: one walker's straight walk, from where it appeared.
#[derive(Clone, Copy)]
struct CrowdWalker {
    x: f64,
    z: f64,
    dir: (f64, f64),
    speed: f64,
    walked: f64,
    t_s: f64,
    spawns: u64,
}

/// A walker that stays for the whole episode, steering from one target to the
/// next (`crowd` on an area, and `route`).
#[derive(Clone, Copy)]
struct Strider {
    x: f64,
    z: f64,
    heading: (f64, f64),
    speed: f64,
    walked: f64,
    t_s: f64,
    target: (f64, f64),
    /// Targets reached so far (seeds the next random one).
    reached: u64,
    /// `route`: the route vertex aimed at, the way round (+1 / -1) and the
    /// sideways offset from the route (m, outwards positive).
    vertex: usize,
    way: i64,
    offset: f64,
}

/// Steering: the most a strider turns per second, and how close counts as
/// having reached its target.
const STRIDER_TURN_RAD_S: f64 = 2.5;
const STRIDER_REACHED_M: f64 = 0.35;

/// A small deterministic generator for the `crowd` walks (`splitmix64`).
fn unit_random(seed: u64) -> f64 {
    let mut z = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    (z >> 11) as f64 / (1u64 << 53) as f64
}

/// `ahead` mode: share of the newest motion direction in a walker's heading
/// per camera frame (the rest is the previous heading), so it turns smoothly.
const HEADING_BLEND: f64 = 0.25;

/// At most this many walkers with `RNE_WALKER_SCENE` (models are reused).
const MAX_SCENE_WALKERS: usize = 64;

impl Walkers {
    /// From the environment, or `None` without `RNE_WALKERS`.
    pub(crate) fn from_env() -> Option<Self> {
        let dir = PathBuf::from(std::env::var_os("RNE_WALKERS")?);
        let count: usize = std::env::var("RNE_WALKER_COUNT")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(4)
            // Scenes may have more people than lines; they reuse the models.
            .min(if std::env::var_os("RNE_WALKER_SCENE").is_some() {
                MAX_SCENE_WALKERS
            } else {
                LINES.len()
            });
        let scale: f64 = std::env::var("RNE_WALKER_SCALE")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(1.0);
        let models = (0..)
            .take_while(|k| dir.join(format!("walker_{k}_phase_0.ply")).exists())
            .count()
            .max(1);
        let near: usize = std::env::var("RNE_WALKER_NEAR")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(0)
            .min(count);
        // Walkers of one model share its Gaussians.
        let loaded = (0..models.min(count))
            .map(|i| {
                let mut frames = load_frames(&dir, i, "phase");
                let gait = frames.len();
                frames.extend(load_frames(&dir, i, "stand"));
                let mut coarse = Vec::new();
                if near > 0 {
                    coarse = frames.iter().map(|f| f.resampled(COARSE_SPLATS)).collect();
                    for frame in &mut frames {
                        *frame = frame.resampled(FULL_SPLATS);
                    }
                }
                (frames, gait, coarse)
            })
            .collect::<Vec<_>>();
        let phases = (0..count)
            .map(|i| loaded[i % models].0.clone())
            .collect::<Vec<_>>();
        let coarse = if near > 0 {
            (0..count).map(|i| loaded[i % models].2.clone()).collect()
        } else {
            Vec::new()
        };
        let stands = (0..count)
            .map(|i| loaded[i % models].0.len() - loaded[i % models].1)
            .collect();
        let manifest = fs::read_to_string(dir.join("walkers.json"))
            .ok()
            .and_then(|text| serde_json::from_str::<Manifest>(&text).ok())
            .unwrap_or_default();
        let strides = (0..count).map(|i| manifest.stride(i % models)).collect();
        println!(
            "walkers: {count} x {} phases, scale {scale}",
            phases.first().map_or(0, Vec::len)
        );
        let mode = std::env::var("RNE_WALKER_MODE").unwrap_or_default();
        Some(Self {
            track: vec![None; count],
            phases,
            stands,
            strides,
            near,
            coarse,
            stand_hz: manifest.stand_hz.unwrap_or(STAND_HZ),
            scale,
            ahead: mode == "ahead",
            still: mode == "still",
            crowd: mode == "crowd",
            crowd_state: vec![None; count],
            crowd_range_m: std::env::var("RNE_CROWD_RANGE_M")
                .ok()
                .and_then(|v| v.parse().ok())
                .filter(|v: &f64| *v > 1.0)
                .unwrap_or(10.0),
            route_mode: mode == "route",
            route: Vec::new(),
            striders: vec![None; count],
            crowd_area: std::env::var("RNE_CROWD_AREA").ok().and_then(|text| {
                let v: Vec<f64> = text
                    .split(',')
                    .filter_map(|f| f.trim().parse().ok())
                    .collect();
                (v.len() == 4 && v[2] > v[0] && v[3] > v[1]).then(|| [v[0], v[1], v[2], v[3]])
            }),
        })
    }

    /// The actors to load: one per walker, then one per walker drawn in full
    /// if not all are.
    pub(crate) fn actors(&self) -> Vec<SplatActorAsset> {
        let own = if self.near > 0 {
            &self.coarse
        } else {
            &self.phases
        };
        let full = (0..self.near).map(|i| self.phases[i][0].clone());
        own.iter().map(|p| p[0].clone()).chain(full).collect()
    }

    /// Which actor shows each of `shown` (walker, pose, frame) to a camera at
    /// `eye` (x, z) looking along `ahead`, and with which Gaussians.
    pub(crate) fn draw(
        &self,
        shown: &[(usize, Transform3, usize)],
        eye: (f64, f64),
        ahead: (f64, f64),
    ) -> Vec<(usize, Transform3, SplatActorAsset)> {
        if self.near == 0 {
            return shown
                .iter()
                .map(|&(i, pose, frame)| (i, pose, self.phases[i][frame].clone()))
                .collect();
        }
        let mut order: Vec<(f64, usize)> = shown
            .iter()
            .enumerate()
            .map(|(k, (_, pose, _))| {
                let (dx, dz) = (pose.translation.x - eye.0, pose.translation.z - eye.1);
                let away = dx.hypot(dz);
                // Whoever is behind the camera cannot be seen.
                let behind = dx * ahead.0 + dz * ahead.1 < -0.5 * self.scale;
                (if behind { f64::INFINITY } else { away }, k)
            })
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        order
            .iter()
            .enumerate()
            .map(|(rank, &(_, k))| {
                let (i, pose, frame) = shown[k];
                if rank < self.near {
                    let full = self.phases.len() + rank;
                    (full, pose, self.phases[i][frame].clone())
                } else {
                    (i, pose, self.coarse[i][frame].clone())
                }
            })
            .collect()
    }

    /// Walker `i` at time `t_s`: its pose (RNE world, y up) and gait phase.
    /// A `still` walker stays where it is at `t_s = 0`.
    pub(crate) fn state(&self, i: usize, t_s: f64) -> (Transform3, usize) {
        let t_s = if self.still { 0.0 } else { t_s };
        let (a, b) = LINES[i];
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let length = dx.hypot(dz);
        // Speeds are in metres per second; the scene's unit is `scale` metres.
        let walked = SPEEDS[i] * self.scale * t_s;
        let leg = (walked / length).floor() as i64;
        let along = walked - leg as f64 * length;
        let forward = leg % 2 == 0;
        let s = if forward { along } else { length - along };
        let (x, z) = (a[0] + dx * s / length, a[1] + dz * s / length);
        let (hx, hz) = if forward { (dx, dz) } else { (-dx, -dz) };
        let yaw = (-hz).atan2(hx);
        let z_up_to_y_up = Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2);
        let pose = Transform3 {
            translation: Vec3::new(x, 0.0, z),
            rotation: (Quat::from_rotation_y(yaw) * z_up_to_y_up).normalize(),
            scale: Vec3::splat(self.scale),
        };
        let phases = self.gait_phases(i);
        let phase =
            ((walked / (self.strides[i] * self.scale)) * phases as f64).floor() as usize % phases;
        (pose, phase)
    }

    /// `ahead` mode: walker `i` at time `t_s` in front of a robot at
    /// (`base_x`, `base_z`) heading `base_yaw` (its forward is the base's +x).
    /// It faces the way it moved since the last call, turned smoothly, and
    /// its gait follows the distance it covered. Call once per frame, in
    /// time order.
    pub(crate) fn state_ahead(
        &mut self,
        i: usize,
        t_s: f64,
        base_x: f64,
        base_z: f64,
        base_yaw: f64,
    ) -> (Transform3, usize) {
        let s = self.scale;
        let (forward, side) = (
            (base_yaw.cos(), -base_yaw.sin()),
            (base_yaw.sin(), base_yaw.cos()),
        );
        let omega = std::f64::consts::TAU / SWAY_PERIOD_S[i];
        let angle = omega * t_s + 1.3 * i as f64;
        let sway = SWAY_M[i] * s * angle.sin();
        let (x, z) = (
            base_x + forward.0 * AHEAD_M[i] * s + side.0 * sway,
            base_z + forward.1 * AHEAD_M[i] * s + side.1 * sway,
        );
        let track = match self.track[i] {
            None => AheadTrack {
                x,
                z,
                heading: forward,
                walked: 0.0,
            },
            Some(last) => {
                let (dx, dz) = (x - last.x, z - last.z);
                let step = dx.hypot(dz);
                let heading = if step > 1e-6 {
                    let (hx, hz) = (
                        (1.0 - HEADING_BLEND) * last.heading.0 + HEADING_BLEND * dx / step,
                        (1.0 - HEADING_BLEND) * last.heading.1 + HEADING_BLEND * dz / step,
                    );
                    let norm = hx.hypot(hz);
                    if norm > 1e-9 {
                        (hx / norm, hz / norm)
                    } else {
                        last.heading
                    }
                } else {
                    last.heading
                };
                AheadTrack {
                    x,
                    z,
                    heading,
                    walked: last.walked + step,
                }
            }
        };
        self.track[i] = Some(track);
        let yaw = (-track.heading.1).atan2(track.heading.0);
        let z_up_to_y_up = Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2);
        let pose = Transform3 {
            translation: Vec3::new(x, 0.0, z),
            rotation: (Quat::from_rotation_y(yaw) * z_up_to_y_up).normalize(),
            scale: Vec3::splat(s),
        };
        let phases = self.gait_phases(i);
        let phase =
            ((track.walked / (self.strides[i] * s)) * phases as f64).floor() as usize % phases;
        (pose, phase)
    }

    /// `crowd` mode: walker `i` at time `t_s`, for a robot at (`base_x`,
    /// `base_z`) heading `base_yaw`. Call once per frame, in time order.
    pub(crate) fn state_crowd(
        &mut self,
        i: usize,
        t_s: f64,
        base_x: f64,
        base_z: f64,
        base_yaw: f64,
    ) -> (Transform3, usize) {
        let s = self.scale;
        let forward = (base_yaw.cos(), -base_yaw.sin());
        let side = (base_yaw.sin(), base_yaw.cos());
        let mut walker = match self.crowd_state[i] {
            Some(mut w) => {
                let dt = (t_s - w.t_s).max(0.0);
                w.x += w.dir.0 * w.speed * dt;
                w.z += w.dir.1 * w.speed * dt;
                w.walked += w.speed * dt;
                w.t_s = t_s;
                w
            }
            None => CrowdWalker {
                x: 0.0,
                z: 0.0,
                dir: forward,
                speed: 0.0,
                walked: 0.0,
                t_s,
                spawns: 0,
            },
        };
        if let Some(area) = self.crowd_area {
            return self.state_strider(i, t_s, Some(area));
        }
        let (rx, rz) = (walker.x - base_x, walker.z - base_z);
        let along = rx * forward.0 + rz * forward.1;
        let k = self.crowd_range_m / 10.0;
        if self.crowd_state[i].is_none() || along < -s * k || rx.hypot(rz) > 10.0 * s * k {
            // Appear ahead again: across the robot's way, towards it, or
            // ahead of it the same way, at the walker's own pace.
            let seed = (i as u64 + 1) * 1_000_003 + walker.spawns * 7919;
            let r = |n: u64| unit_random(seed + n);
            let kind = (i as u64 + walker.spawns) % 3;
            let ahead_m = s * k * (2.0 + 7.0 * r(1));
            let lateral = s * k.max(0.5) * (0.6 + 0.8 * r(2)) * if r(3) < 0.5 { -1.0 } else { 1.0 };
            let (start_side, dir) = match kind {
                0 => (
                    3.0 * s * k.max(0.5) * lateral.signum(),
                    (-side.0 * lateral.signum(), -side.1 * lateral.signum()),
                ),
                1 => (lateral, (-forward.0, -forward.1)),
                _ => (lateral, forward),
            };
            let ahead_m = if kind == 2 {
                s * k.max(0.5) * (1.5 + 2.0 * r(1))
            } else {
                ahead_m
            };
            let jitter = (r(4) - 0.5) * 0.4;
            let (c, sn) = (jitter.cos(), jitter.sin());
            walker = CrowdWalker {
                x: base_x + forward.0 * ahead_m + side.0 * start_side,
                z: base_z + forward.1 * ahead_m + side.1 * start_side,
                dir: (dir.0 * c - dir.1 * sn, dir.0 * sn + dir.1 * c),
                speed: s * (1.0 + 0.4 * r(5)),
                walked: walker.walked,
                t_s,
                spawns: walker.spawns + 1,
            };
        }
        self.crowd_pose(i, walker)
    }

    /// Records walker `i`'s crowd walk and returns its pose and gait phase.
    fn crowd_pose(&mut self, i: usize, walker: CrowdWalker) -> (Transform3, usize) {
        let s = self.scale;
        self.crowd_state[i] = Some(walker);
        let yaw = (-walker.dir.1).atan2(walker.dir.0);
        let z_up_to_y_up = Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2);
        let pose = Transform3 {
            translation: Vec3::new(walker.x, 0.0, walker.z),
            rotation: (Quat::from_rotation_y(yaw) * z_up_to_y_up).normalize(),
            scale: Vec3::splat(s),
        };
        let phases = self.gait_phases(i);
        let phase =
            ((walker.walked / (self.strides[i] * s)) * phases as f64).floor() as usize % phases;
        (pose, phase)
    }

    /// The route loop for `RNE_WALKER_MODE=route` (RNE world x, z).
    pub(crate) fn set_route(&mut self, route: &[[f64; 2]]) {
        self.route = route.to_vec();
    }

    /// `route` mode: walker `i` at time `t_s`, walking the route loop.
    pub(crate) fn state_route(&mut self, i: usize, t_s: f64) -> (Transform3, usize) {
        self.state_strider(i, t_s, None)
    }

    /// The route vertex `k`, moved `offset` metres outwards (away from the
    /// loop's centre).
    fn route_point(&self, k: usize, offset: f64) -> (f64, f64) {
        let n = self.route.len() as f64;
        let (cx, cz) = self
            .route
            .iter()
            .fold((0.0, 0.0), |(x, z), p| (x + p[0] / n, z + p[1] / n));
        let p = self.route[k % self.route.len()];
        let (ox, oz) = (p[0] - cx, p[1] - cz);
        let norm = ox.hypot(oz).max(1e-9);
        (p[0] + ox / norm * offset, p[1] + oz / norm * offset)
    }

    /// A walker that stays all episode: on `area` (random targets) or, with
    /// `None`, on the route loop (its vertices, offset).
    fn state_strider(&mut self, i: usize, t_s: f64, area: Option<[f64; 4]>) -> (Transform3, usize) {
        let s = self.scale;
        let seed = (i as u64 + 1) * 1_000_003;
        let r = |n: u64| unit_random(seed + n);
        let random_target = |reached: u64, [x0, z0, x1, z1]: [f64; 4]| {
            let q = |n: u64| unit_random(seed + 101 + reached * 13 + n);
            // Inside a margin, so turning towards it stays on the floor.
            let m = 0.4_f64.min(0.25 * (x1 - x0)).min(0.25 * (z1 - z0));
            (
                x0 + m + (x1 - x0 - 2.0 * m) * q(0),
                z0 + m + (z1 - z0 - 2.0 * m) * q(1),
            )
        };
        let mut w = match self.striders[i] {
            Some(w) => w,
            None => {
                let (x, z, target, vertex, way, offset) = match area {
                    Some(a) => {
                        let start = random_target(1_000_000, a);
                        (start.0, start.1, random_target(0, a), 0, 1, 0.0)
                    }
                    None => {
                        let n = self.route.len();
                        let vertex = (i * 3 + 1) % n.max(1);
                        let way: i64 = if i.is_multiple_of(2) { 1 } else { -1 };
                        let offset = s * (-0.3 + 1.2 * r(1));
                        let from = self.route_point(
                            (vertex as i64 - way).rem_euclid(n as i64) as usize,
                            offset,
                        );
                        let to = self.route_point(vertex, offset);
                        let f = 0.2 + 0.6 * r(2);
                        (
                            from.0 + (to.0 - from.0) * f,
                            from.1 + (to.1 - from.1) * f,
                            to,
                            vertex,
                            way,
                            offset,
                        )
                    }
                };
                let (dx, dz) = (target.0 - x, target.1 - z);
                let norm = dx.hypot(dz).max(1e-9);
                Strider {
                    x,
                    z,
                    heading: (dx / norm, dz / norm),
                    speed: s * (0.8 + 0.5 * r(3)),
                    walked: 0.0,
                    t_s,
                    target,
                    reached: 0,
                    vertex,
                    way,
                    offset,
                }
            }
        };
        let dt = (t_s - w.t_s).max(0.0);
        w.t_s = t_s;
        if dt > 0.0 {
            // Turn towards the target at a bounded rate, then step.
            let (dx, dz) = (w.target.0 - w.x, w.target.1 - w.z);
            let want = dz.atan2(dx);
            let have = w.heading.1.atan2(w.heading.0);
            let mut turn = want - have;
            while turn > std::f64::consts::PI {
                turn -= std::f64::consts::TAU;
            }
            while turn < -std::f64::consts::PI {
                turn += std::f64::consts::TAU;
            }
            let limit = STRIDER_TURN_RAD_S * dt;
            let angle = have + turn.clamp(-limit, limit);
            w.heading = (angle.cos(), angle.sin());
            // Slow down while turning hard, as people do.
            let pace = w.speed * (0.5 + 0.5 * turn.cos().max(0.0));
            w.x += w.heading.0 * pace * dt;
            w.z += w.heading.1 * pace * dt;
            if let Some([x0, z0, x1, z1]) = area {
                w.x = w.x.clamp(x0, x1);
                w.z = w.z.clamp(z0, z1);
            }
            w.walked += pace * dt;
            if (w.target.0 - w.x).hypot(w.target.1 - w.z) < STRIDER_REACHED_M * s {
                w.reached += 1;
                w.target = match area {
                    Some(a) => random_target(w.reached, a),
                    None => {
                        let n = self.route.len() as i64;
                        w.vertex = (w.vertex as i64 + w.way).rem_euclid(n) as usize;
                        self.route_point(w.vertex, w.offset)
                    }
                };
            }
        }
        self.striders[i] = Some(w);
        let yaw = (-w.heading.1).atan2(w.heading.0);
        let z_up_to_y_up = Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2);
        let pose = Transform3 {
            translation: Vec3::new(w.x, 0.0, w.z),
            rotation: (Quat::from_rotation_y(yaw) * z_up_to_y_up).normalize(),
            scale: Vec3::splat(s),
        };
        let phases = self.gait_phases(i);
        let phase = ((w.walked / (self.strides[i] * s)) * phases as f64).floor() as usize % phases;
        (pose, phase)
    }

    /// How many gait phases walker `i` has.
    pub(crate) fn gait_phases(&self, i: usize) -> usize {
        self.phases[i].len() - self.stands[i]
    }

    /// The frame of standing walker `i` at `t_s`, if its model has any: played
    /// back and forth, from a different moment for each walker.
    pub(crate) fn standing_frame(&self, i: usize, t_s: f64) -> Option<usize> {
        let n = self.stands[i];
        if n == 0 {
            return None;
        }
        let turn = (2 * n - 2).max(1);
        let k = ((t_s * self.stand_hz) as usize + i * 7) % turn;
        Some(self.gait_phases(i) + if k < n { k } else { turn - k })
    }
}

/// `RNE_WALKER_NEAR`: Gaussians of a walker drawn in full, and of the others.
const FULL_SPLATS: usize = 34_000;
const COARSE_SPLATS: usize = 7_000;

/// Standing frames per second where `walkers.json` does not say.
const STAND_HZ: f64 = 8.0;

/// What `walkers.json`, beside the models, says of their motion.
#[derive(Debug, Default, Deserialize)]
struct Manifest {
    /// Metres per gait cycle: one for all models, or one each.
    stride_m: Option<Strides>,
    stand_hz: Option<f64>,
}

#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum Strides {
    All(f64),
    Each(Vec<f64>),
}

impl Manifest {
    fn stride(&self, model: usize) -> f64 {
        match &self.stride_m {
            Some(Strides::All(m)) => Some(*m),
            Some(Strides::Each(m)) => m.get(model).copied(),
            None => None,
        }
        .filter(|m| *m > 0.0)
        .unwrap_or(STRIDE)
    }
}

/// Model `i`'s frames of one `kind`, "phase" (gait) or "stand".
fn load_frames(dir: &Path, i: usize, kind: &str) -> Vec<SplatActorAsset> {
    (0..)
        .map(|k| dir.join(format!("walker_{i}_{kind}_{k}.ply")))
        .take_while(|p| p.exists())
        .map(|p| load_splat_actor(&p).expect("walker phase"))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn walkers(count: usize, phases: usize, scale: f64) -> Walkers {
        Walkers {
            phases: vec![vec![SplatActorAsset::new(Vec::new()); phases]; count],
            stands: vec![0; count],
            strides: vec![STRIDE; count],
            stand_hz: STAND_HZ,
            near: 0,
            coarse: Vec::new(),
            scale,
            ahead: false,
            still: false,
            track: vec![None; count],
            crowd: false,
            crowd_state: vec![None; count],
            crowd_range_m: 10.0,
            crowd_area: None,
            route_mode: false,
            route: Vec::new(),
            striders: vec![None; count],
        }
    }

    #[test]
    fn the_nearest_walkers_in_view_are_drawn_in_full() {
        let mut w = walkers(4, 12, 1.0);
        let at = |x: f64| Transform3 {
            translation: Vec3::new(x, 0.0, 0.0),
            ..Transform3::IDENTITY
        };
        let shown = [
            (0, at(5.0), 0),
            (1, at(-1.0), 0),
            (2, at(2.0), 0),
            (3, at(3.0), 0),
        ];
        let actors = |w: &Walkers| -> Vec<usize> {
            let drawn = w.draw(&shown, (0.0, 0.0), (1.0, 0.0));
            drawn.iter().map(|d| d.0).collect()
        };
        assert_eq!(actors(&w), [0, 1, 2, 3]);
        w.near = 2;
        w.coarse = w.phases.clone();
        assert_eq!(w.actors().len(), 6);
        let drawn = w.draw(&shown, (0.0, 0.0), (1.0, 0.0));
        assert_eq!((drawn[0].0, drawn[0].1.translation.x), (4, 2.0));
        assert_eq!((drawn[1].0, drawn[1].1.translation.x), (5, 3.0));
        // The one behind the camera comes last.
        assert_eq!(actors(&w)[2..], [0, 1]);
    }

    #[test]
    fn standing_frames_follow_the_gait_and_play_back_and_forth() {
        let mut w = walkers(2, 16, 1.0);
        assert_eq!(w.standing_frame(0, 1.0), None);
        w.stands = vec![4; 2];
        assert_eq!(w.gait_phases(0), 12);
        let shown: Vec<_> = (0..7)
            .map(|k| {
                w.standing_frame(0, (f64::from(k) + 0.5) / STAND_HZ)
                    .unwrap()
            })
            .collect();
        assert_eq!(shown, [12, 13, 14, 15, 14, 13, 12]);
        assert_ne!(w.standing_frame(1, 0.0), w.standing_frame(0, 0.0));
    }

    #[test]
    fn the_stride_is_one_for_all_or_one_per_model() {
        let read = |text: &str| serde_json::from_str::<Manifest>(text).unwrap();
        assert_eq!(read(r#"{"stride_m": 1.3, "phases": 12}"#).stride(5), 1.3);
        let each = read(r#"{"stride_m": [1.5, 1.6]}"#);
        assert_eq!((each.stride(1), each.stride(2)), (1.6, STRIDE));
        assert_eq!(Manifest::default().stride(0), STRIDE);
    }

    #[test]
    fn a_still_walker_stands_at_the_start_of_its_line() {
        let mut w = walkers(2, 12, 1.0);
        w.still = true;
        for i in 0..2 {
            let (first, phase) = w.state(i, 0.0);
            assert_eq!(phase, 0);
            let (a, _) = LINES[i];
            assert!((first.translation.x - a[0]).abs() < 1e-12);
            assert!((first.translation.z - a[1]).abs() < 1e-12);
            for t in [1.0, 7.5, 40.0] {
                let (later, phase) = w.state(i, t);
                assert_eq!(phase, 0);
                assert_eq!(later.translation, first.translation);
            }
        }
    }

    #[test]
    fn ahead_walkers_stay_in_front_of_the_robot_and_cross_its_view() {
        for (yaw, bx, bz) in [(0.0, -2.0, -4.0), (1.0, -1.0, -3.0), (-2.5, 0.5, 0.2)] {
            let mut w = walkers(4, 12, 1.0);
            let (forward, side) = (
                (f64::cos(yaw), -f64::sin(yaw)),
                (f64::sin(yaw), f64::cos(yaw)),
            );
            for i in 0..4 {
                let mut lateral = Vec::new();
                for k in 0..80 {
                    let t = f64::from(k) * 0.1;
                    let p = w.state_ahead(i, t, bx, bz, yaw).0.translation;
                    let (dx, dz) = (p.x - bx, p.z - bz);
                    let ahead = dx * forward.0 + dz * forward.1;
                    assert!((ahead - AHEAD_M[i]).abs() < 1e-9);
                    lateral.push(dx * side.0 + dz * side.1);
                }
                // It crosses: both sides within a period.
                let max = lateral.iter().copied().fold(f64::MIN, f64::max);
                let min = lateral.iter().copied().fold(f64::MAX, f64::min);
                assert!(max > 0.5 * SWAY_M[i] && min < -0.5 * SWAY_M[i]);
            }
        }
    }

    #[test]
    fn ahead_walkers_face_the_way_they_move_and_step_with_it() {
        // The robot drives +x at 0.4 m/s; each walker keeps ahead and sways.
        let mut w = walkers(4, 12, 1.0);
        for i in 0..4 {
            let mut last: Option<Vec3> = None;
            let mut phases = std::collections::BTreeSet::new();
            for k in 0..200 {
                let t = f64::from(k) * 0.05;
                let (pose, phase) = w.state_ahead(i, t, 0.4 * t, 0.0, 0.0);
                phases.insert(phase);
                // Forward (+x) after the rotation that stands it up and
                // yaws it: never facing backwards against the robot's way,
                // and turning at most 30 deg between frames.
                let facing = pose.rotation * Vec3::new(1.0, 0.0, 0.0);
                assert!(facing.x > -0.05, "walker {i} faces back at {t}");
                if let Some(previous) = last {
                    let turn = f64::acos(
                        (facing.x * previous.x + facing.z * previous.z).clamp(-1.0, 1.0)
                            / (facing.x.hypot(facing.z) * previous.x.hypot(previous.z)).max(1e-9),
                    );
                    assert!(turn < 30f64.to_radians(), "walker {i} snaps {turn} at {t}");
                }
                last = Some(facing);
            }
            assert!(phases.len() > 6, "walker {i} steps through its gait");
        }
    }

    #[test]
    fn crowd_walkers_walk_on_their_own_and_keep_coming_ahead() {
        // The robot drives +x at 0.4 m/s for 60 s.
        let mut w = walkers(4, 12, 1.0);
        let run = |w: &mut Walkers| {
            let mut out = Vec::new();
            for k in 0..1200 {
                let t = f64::from(k) * 0.05;
                for i in 0..4 {
                    out.push(w.state_crowd(i, t, 0.4 * t, 0.0, 0.0).0.translation);
                }
            }
            out
        };
        let first = run(&mut w);
        // Deterministic.
        let mut again = walkers(4, 12, 1.0);
        assert_eq!(first, run(&mut again));
        for i in 0..4 {
            let mut ahead_frames = 0;
            let mut speeds = Vec::new();
            for k in 1..1200 {
                let (p, q) = (first[(k - 1) * 4 + i], first[k * 4 + i]);
                let robot = 0.4 * f64::from(k as u32) * 0.05;
                if p.x > robot + 1.0 && (p.x - robot).hypot(p.z) < 10.0 {
                    ahead_frames += 1;
                }
                let step = (q.x - p.x).hypot(q.z - p.z) / 0.05;
                if step < 5.0 {
                    speeds.push(step); // not a respawn jump
                }
            }
            // Its own pace, not the robot's, and in front most of the time.
            let mean = speeds.iter().sum::<f64>() / speeds.len() as f64;
            assert!(
                (0.9..=1.5).contains(&mean),
                "walker {i} walks at {mean} m/s"
            );
            assert!(
                ahead_frames > 600,
                "walker {i} ahead in {ahead_frames} frames"
            );
        }
    }

    #[test]
    fn crowd_walkers_on_an_area_stay_on_it_and_never_jump() {
        let mut w = walkers(4, 12, 1.0);
        w.crowd = true;
        w.crowd_area = Some([-3.6, -5.6, -0.2, -2.2]);
        let mut last = vec![None; 4];
        for k in 0..1600 {
            let t = f64::from(k) * 0.05;
            for (i, previous) in last.iter_mut().enumerate() {
                let p = w.state_crowd(i, t, -2.0, -4.0, 0.0).0.translation;
                assert!(
                    (-3.8..=0.0).contains(&p.x) && (-5.8..=-2.0).contains(&p.z),
                    "{p:?}"
                );
                if let Some(q) = *previous {
                    let q: Vec3 = q;
                    assert!(
                        (p.x - q.x).hypot(p.z - q.z) < 0.1,
                        "walker {i} jumps at {t}"
                    );
                }
                *previous = Some(p);
            }
        }
    }

    #[test]
    fn route_walkers_walk_the_loop_both_ways_without_jumping() {
        let mut w = walkers(4, 12, 1.0);
        w.route_mode = true;
        w.set_route(&[[-2.2, -1.9], [8.6, -1.9], [8.6, -6.1], [-2.2, -6.1]]);
        let mut last = vec![None; 4];
        let mut covered = [0.0_f64; 4];
        for k in 0..1600 {
            let t = f64::from(k) * 0.05;
            for (i, previous) in last.iter_mut().enumerate() {
                let p = w.state_route(i, t).0.translation;
                // Near the loop (within 1.6 m of its edges' box).
                assert!(
                    (-3.8..=10.2).contains(&p.x) && (-7.7..=-0.3).contains(&p.z),
                    "{p:?}"
                );
                if let Some(q) = *previous {
                    let q: Vec3 = q;
                    let step = (p.x - q.x).hypot(p.z - q.z);
                    assert!(step < 0.1, "walker {i} jumps at {t}");
                    covered[i] += step;
                }
                *previous = Some(p);
            }
        }
        // 80 s at 0.8-1.3 m/s: well round the 30 m loop, the whole time.
        for (i, d) in covered.iter().enumerate() {
            assert!(*d > 40.0, "walker {i} covered {d} m");
        }
    }

    #[test]
    fn a_walker_paces_its_line_and_turns_back_at_the_ends() {
        let w = walkers(1, 12, 1.0);
        let (a, b) = LINES[0];
        let length = (b[0] - a[0]).hypot(b[1] - a[1]);
        let start = w.state(0, 0.0).0.translation;
        assert!((start.x - a[0]).abs() < 1e-9 && (start.z - a[1]).abs() < 1e-9);
        assert!(start.y.abs() < 1e-12);
        // At the far end after length / speed, and back at the start after twice that.
        let end = w.state(0, length / SPEEDS[0]).0.translation;
        assert!((end.x - b[0]).abs() < 1e-9 && (end.z - b[1]).abs() < 1e-9);
        let back = w.state(0, 2.0 * length / SPEEDS[0]).0.translation;
        assert!((back.x - a[0]).abs() < 1e-9 && (back.z - a[1]).abs() < 1e-9);
    }

    #[test]
    fn the_gait_cycles_once_per_stride_and_scales_with_the_walker() {
        let w = walkers(1, 12, 1.0);
        assert_eq!(w.state(0, 0.0).1, 0);
        // Half a stride: half the phases.
        assert_eq!(w.state(0, 0.5 * STRIDE / SPEEDS[0] + 1e-9).1, 6);
        // A walker twice as large walks twice as far, in the same phase.
        let big = walkers(1, 12, 2.0);
        let t = 0.3 * STRIDE / SPEEDS[0];
        assert_eq!(big.state(0, t).1, w.state(0, t).1);
        let (p1, p2) = (w.state(0, t).0.translation, big.state(0, t).0.translation);
        let (a, _) = LINES[0];
        assert!(((p2.x - a[0]) - 2.0 * (p1.x - a[0])).abs() < 1e-9);
    }
}
