//! Walkers with something to do: `RNE_WALKER_SCENE=FILE` (TOML).
//!
//! Each walker has a role, and stays for the whole episode:
//!
//! - `visitor`: walks to the scene's points of interest in its own order,
//!   stands at each facing it for a few seconds, then moves on;
//! - `commuter`: walks between two portals (an entrance and an exit), pausing
//!   briefly at each, as people passing through;
//! - `follower` (with `leader = N`): walks beside walker N; where N stops it
//!   stops beside it, and at points marked `chat` the two face each other.
//!
//! Walkers detour round the scene's obstacle boxes, slow down and step aside
//! for the robot when it is close ahead of them, and slow down behind each
//! other. Paths are straight between targets, turned smoothly. Seeded, so an
//! episode repeats exactly.
//!
//! ```toml
//! area = [-4.2, -5.8, 0.2, -1.8]          # optional: keep walkers inside
//! [[poi]]
//! name = "fireplace"
//! stand = [-3.5, -3.1]                     # where to stand (RNE world x, z)
//! face = [-5.0, -3.1]                      # what to look at
//! dwell_s = [4.0, 8.0]
//! chat = false                             # pairs face each other here
//! [[portal]]
//! name = "doorway"
//! at = [0.3, -3.7]
//! [[obstacle]]
//! name = "truck"
//! box = [0.3, -5.4, 6.8, -3.0]            # x0, z0, x1, z1
//! [[walker]]
//! role = "visitor"
//! [[walker]]
//! role = "commuter"
//! portals = ["doorway", "door"]
//! [[walker]]
//! role = "follower"
//! leader = 0
//! ```

use std::error::Error;
use std::path::Path;

use rne_math::{Quat, Transform3, Vec3};
use serde::Deserialize;

/// Walking pace range (m/s), turn rate (rad/s), arrival radius (m).
const PACE_M_S: (f64, f64) = (0.9, 1.3);
const TURN_RAD_S: f64 = 2.5;
const ARRIVED_M: f64 = 0.3;
/// Obstacle detour clearance (m).
const CLEARANCE_M: f64 = 0.7;
/// The robot: how close ahead makes a walker yield, and how far it steps aside.
const YIELD_M: f64 = 1.8;
/// Followers walk this far to their leader's left.
const BESIDE_M: f64 = 0.7;
/// Commuters pause at a portal this long (s).
const PORTAL_PAUSE_S: (f64, f64) = (1.0, 3.0);

#[derive(Debug, Deserialize)]
pub(crate) struct SceneFile {
    #[serde(default)]
    area: Option<[f64; 4]>,
    #[serde(default)]
    poi: Vec<Poi>,
    #[serde(default)]
    portal: Vec<Portal>,
    #[serde(default)]
    obstacle: Vec<Obstacle>,
    walker: Vec<WalkerSpec>,
}

#[derive(Debug, Deserialize, Clone)]
struct Poi {
    #[allow(dead_code)]
    name: String,
    stand: [f64; 2],
    face: [f64; 2],
    dwell_s: [f64; 2],
    #[serde(default)]
    chat: bool,
}

#[derive(Debug, Deserialize, Clone)]
struct Portal {
    name: String,
    at: [f64; 2],
}

#[derive(Debug, Deserialize, Clone)]
struct Obstacle {
    #[allow(dead_code)]
    name: String,
    #[serde(rename = "box")]
    bounds: [f64; 4],
}

#[derive(Debug, Deserialize, Clone)]
struct WalkerSpec {
    role: String,
    #[serde(default)]
    portals: Vec<String>,
    #[serde(default)]
    leader: Option<usize>,
}

#[derive(Clone, Copy, PartialEq)]
enum Role {
    Visitor,
    Commuter([usize; 2]),
    Follower(usize),
}

#[derive(Clone, Copy, PartialEq)]
enum Activity {
    /// Walking the path to the next stop.
    Walking,
    /// Standing until `until`, looking at `face`.
    Standing { until: f64, face: (f64, f64) },
}

#[derive(Clone)]
struct Agent {
    role: Role,
    x: f64,
    z: f64,
    heading: f64,
    pace: f64,
    walked: f64,
    t_s: f64,
    activity: Activity,
    /// Remaining waypoints to the next stop.
    path: Vec<(f64, f64)>,
    /// What waits at the end of the path: a point of interest or a portal.
    stop: Stop,
    /// Stops made so far (seeds the next choice).
    stops: u64,
    seed: u64,
}

#[derive(Clone, Copy, PartialEq)]
enum Stop {
    Poi(usize),
    Portal(usize),
    None,
}

/// A small deterministic generator (`splitmix64`).
fn unit_random(seed: u64) -> f64 {
    let mut z = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    (z >> 11) as f64 / (1u64 << 53) as f64
}

fn wrap(angle: f64) -> f64 {
    let mut a = angle;
    while a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    while a < -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

/// Whether the segment a-b crosses the box (Liang-Barsky).
fn segment_hits_box(a: (f64, f64), b: (f64, f64), bounds: [f64; 4]) -> bool {
    let (dx, dz) = (b.0 - a.0, b.1 - a.1);
    let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
    for (p, q) in [
        (-dx, a.0 - bounds[0]),
        (dx, bounds[2] - a.0),
        (-dz, a.1 - bounds[1]),
        (dz, bounds[3] - a.1),
    ] {
        if p.abs() < 1e-12 {
            if q < 0.0 {
                return false;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                t0 = t0.max(r);
            } else {
                t1 = t1.min(r);
            }
            if t0 > t1 {
                return false;
            }
        }
    }
    true
}

pub(crate) struct SceneWalkers {
    scene: SceneFile,
    agents: Vec<Agent>,
}

impl SceneWalkers {
    /// Reads the scene; `count` walkers at most (the scene's first ones).
    pub(crate) fn load(path: &Path, count: usize) -> Result<Self, Box<dyn Error>> {
        Self::parse(&std::fs::read_to_string(path)?, count)
    }

    /// [`Self::load`] from the TOML text.
    fn parse(text: &str, count: usize) -> Result<Self, Box<dyn Error>> {
        let mut scene: SceneFile = toml::from_str(text)?;
        scene.walker.truncate(count);
        let portal_index = |name: &str| -> Result<usize, Box<dyn Error>> {
            scene
                .portal
                .iter()
                .position(|p| p.name == name)
                .ok_or_else(|| format!("unknown portal {name:?}").into())
        };
        let mut roles = Vec::new();
        for (i, spec) in scene.walker.iter().enumerate() {
            roles.push(match spec.role.as_str() {
                "visitor" if !scene.poi.is_empty() => Role::Visitor,
                "commuter" if spec.portals.len() == 2 => Role::Commuter([
                    portal_index(&spec.portals[0])?,
                    portal_index(&spec.portals[1])?,
                ]),
                "follower" => match spec.leader {
                    Some(l) if l < i => Role::Follower(l),
                    _ => {
                        return Err(format!("walker {i}: a follower needs an earlier leader").into())
                    }
                },
                other => {
                    return Err(
                        format!("walker {i}: bad role {other:?} (or no poi/portals)").into(),
                    )
                }
            });
        }
        let mut walkers = Self {
            scene,
            agents: Vec::new(),
        };
        for (i, role) in roles.into_iter().enumerate() {
            let agent = walkers.spawn(i, role);
            walkers.agents.push(agent);
        }
        Ok(walkers)
    }

    pub(crate) fn len(&self) -> usize {
        self.agents.len()
    }

    /// Where walker `i` starts: visitors part way to a point of interest,
    /// commuters part way between their portals, followers by their leader.
    fn spawn(&self, i: usize, role: Role) -> Agent {
        let seed = (i as u64 + 1) * 2_654_435_761;
        let r = |n: u64| unit_random(seed + n);
        let pace = PACE_M_S.0 + (PACE_M_S.1 - PACE_M_S.0) * r(1);
        let (x, z, stop) = match role {
            Role::Visitor => {
                let k = (i * 2 + 1) % self.scene.poi.len();
                let p = &self.scene.poi[k];
                let back = 1.5 + 2.0 * r(2);
                let angle = std::f64::consts::TAU * r(3);
                let (x, z) = self.clamp(
                    p.stand[0] + back * angle.cos(),
                    p.stand[1] + back * angle.sin(),
                );
                (x, z, Stop::Poi(k))
            }
            Role::Commuter([a, b]) => {
                let (pa, pb) = (self.scene.portal[a].at, self.scene.portal[b].at);
                let f = 0.2 + 0.6 * r(2);
                (
                    pa[0] + (pb[0] - pa[0]) * f,
                    pa[1] + (pb[1] - pa[1]) * f,
                    Stop::Portal(b),
                )
            }
            Role::Follower(l) => {
                let leader = &self.agents[l];
                (
                    leader.x - BESIDE_M * leader.heading.sin(),
                    leader.z + BESIDE_M * leader.heading.cos(),
                    Stop::None,
                )
            }
        };
        let mut agent = Agent {
            role,
            x,
            z,
            heading: 0.0,
            pace,
            walked: 0.0,
            t_s: 0.0,
            activity: Activity::Walking,
            path: Vec::new(),
            stop,
            stops: 0,
            seed,
        };
        if let Some(target) = self.stop_point(stop) {
            agent.path = self.plan((x, z), target);
            agent.heading = (target.1 - z).atan2(target.0 - x);
        }
        agent
    }

    fn clamp(&self, x: f64, z: f64) -> (f64, f64) {
        match self.scene.area {
            Some([x0, z0, x1, z1]) => (x.clamp(x0, x1), z.clamp(z0, z1)),
            None => (x, z),
        }
    }

    fn stop_point(&self, stop: Stop) -> Option<(f64, f64)> {
        match stop {
            Stop::Poi(k) => Some((self.scene.poi[k].stand[0], self.scene.poi[k].stand[1])),
            Stop::Portal(k) => Some((self.scene.portal[k].at[0], self.scene.portal[k].at[1])),
            Stop::None => None,
        }
    }

    /// Waypoints from `from` to `to`, round any obstacle box in the way by
    /// the cheapest one or two of its corners (pushed out by CLEARANCE_M).
    fn plan(&self, from: (f64, f64), to: (f64, f64)) -> Vec<(f64, f64)> {
        let clear = |a: (f64, f64), b: (f64, f64)| {
            self.scene
                .obstacle
                .iter()
                .all(|o| !segment_hits_box(a, b, o.bounds))
        };
        if clear(from, to) {
            return vec![to];
        }
        let corners: Vec<(f64, f64)> = self
            .scene
            .obstacle
            .iter()
            .flat_map(|o| {
                let [x0, z0, x1, z1] = o.bounds;
                let c = CLEARANCE_M;
                [
                    (x0 - c, z0 - c),
                    (x1 + c, z0 - c),
                    (x1 + c, z1 + c),
                    (x0 - c, z1 + c),
                ]
            })
            .collect();
        let dist = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
        let mut best: Option<(f64, Vec<(f64, f64)>)> = None;
        for &c in &corners {
            if clear(from, c) && clear(c, to) {
                let d = dist(from, c) + dist(c, to);
                if best.as_ref().is_none_or(|(bd, _)| d < *bd) {
                    best = Some((d, vec![c, to]));
                }
            }
        }
        if best.is_none() {
            for &c in &corners {
                for &e in &corners {
                    if c != e && clear(from, c) && clear(c, e) && clear(e, to) {
                        let d = dist(from, c) + dist(c, e) + dist(e, to);
                        if best.as_ref().is_none_or(|(bd, _)| d < *bd) {
                            best = Some((d, vec![c, e, to]));
                        }
                    }
                }
            }
        }
        best.map_or_else(|| vec![to], |(_, path)| path)
    }

    /// The stop after `stop` for walker `i`'s role.
    fn next_stop(&self, agent: &Agent) -> Stop {
        match (agent.role, agent.stop) {
            (Role::Visitor, Stop::Poi(k)) => {
                let n = self.scene.poi.len();
                if n == 1 {
                    return Stop::Poi(k);
                }
                // Any other point of interest, seeded.
                let step =
                    1 + (unit_random(agent.seed + 100 + agent.stops) * (n - 1) as f64) as usize;
                Stop::Poi((k + step.min(n - 1)) % n)
            }
            (Role::Commuter([a, b]), Stop::Portal(k)) => Stop::Portal(if k == a { b } else { a }),
            _ => agent.stop,
        }
    }

    /// Walker `i` at `t_s`, for a robot at `(base_x, base_z)`: its pose
    /// (RNE world, y up), gait phase out of `phases`, and whether it stands.
    /// Call for every walker once per frame, in time order.
    pub(crate) fn state(
        &mut self,
        i: usize,
        t_s: f64,
        (base_x, base_z): (f64, f64),
        scale: f64,
        stride: f64,
        phases: usize,
    ) -> (Transform3, usize) {
        let mut agent = self.agents[i].clone();
        let dt = (t_s - agent.t_s).max(0.0);
        agent.t_s = t_s;
        // Where to head, and how fast, this frame.
        let (mut target, mut pace) = (None, agent.pace);
        match agent.role {
            Role::Follower(l) => {
                let leader = &self.agents[l];
                let (lx, lz) = (
                    leader.x - BESIDE_M * leader.heading.sin(),
                    leader.z + BESIDE_M * leader.heading.cos(),
                );
                match leader.activity {
                    Activity::Walking => {
                        agent.activity = Activity::Walking;
                        let gap = (lx - agent.x).hypot(lz - agent.z);
                        target = Some((lx, lz));
                        pace = (leader.pace * (0.8 + 0.6 * gap)).min(1.6);
                    }
                    Activity::Standing { face, .. } => {
                        let chat = matches!(leader.stop, Stop::Poi(k) if self.scene.poi[k].chat);
                        let look = if chat { (leader.x, leader.z) } else { face };
                        if (lx - agent.x).hypot(lz - agent.z) > ARRIVED_M {
                            agent.activity = Activity::Walking;
                            target = Some((lx, lz));
                            pace = leader.pace;
                        } else {
                            agent.activity = Activity::Standing {
                                until: f64::INFINITY,
                                face: look,
                            };
                        }
                    }
                }
            }
            _ => {
                if let Activity::Standing { until, .. } = agent.activity {
                    if t_s >= until {
                        agent.stop = self.next_stop(&agent);
                        if let Some(p) = self.stop_point(agent.stop) {
                            agent.path = self.plan((agent.x, agent.z), p);
                        }
                        agent.activity = Activity::Walking;
                    }
                }
                if agent.activity == Activity::Walking {
                    while let Some(&wp) = agent.path.first() {
                        if (wp.0 - agent.x).hypot(wp.1 - agent.z) < ARRIVED_M
                            && agent.path.len() > 1
                        {
                            agent.path.remove(0);
                        } else {
                            break;
                        }
                    }
                    match agent.path.first() {
                        Some(&wp) if (wp.0 - agent.x).hypot(wp.1 - agent.z) >= ARRIVED_M => {
                            target = Some(wp)
                        }
                        _ => {
                            // Arrived: stand at the point of interest (facing it,
                            // or facing a follower to chat) or pause at the portal.
                            agent.stops += 1;
                            let r = unit_random(agent.seed + 7 * agent.stops);
                            let (dwell, face) = match agent.stop {
                                Stop::Poi(k) => {
                                    let p = &self.scene.poi[k];
                                    let follower =
                                        self.agents.iter().find(|a| a.role == Role::Follower(i));
                                    let face = match (p.chat, follower) {
                                        (true, Some(f)) => (f.x, f.z),
                                        _ => (p.face[0], p.face[1]),
                                    };
                                    (p.dwell_s[0] + (p.dwell_s[1] - p.dwell_s[0]) * r, face)
                                }
                                Stop::Portal(_) => {
                                    let next = self
                                        .stop_point(self.next_stop(&agent))
                                        .unwrap_or((agent.x, agent.z));
                                    (
                                        PORTAL_PAUSE_S.0
                                            + (PORTAL_PAUSE_S.1 - PORTAL_PAUSE_S.0) * r,
                                        next,
                                    )
                                }
                                Stop::None => (1.0, (agent.x + 1.0, agent.z)),
                            };
                            agent.activity = Activity::Standing {
                                until: t_s + dwell,
                                face,
                            };
                        }
                    }
                }
            }
        }
        // The robot: yield when it is close ahead.
        let (rx, rz) = (base_x - agent.x, base_z - agent.z);
        let robot_d = rx.hypot(rz);
        let ahead = (rx * agent.heading.cos() + rz * agent.heading.sin()) / robot_d.max(1e-9);
        let mut desired = target.map(|(tx, tz)| (tz - agent.z).atan2(tx - agent.x));
        if let (Some(d), true) = (desired, robot_d < YIELD_M && ahead > 0.3) {
            // Step aside: bend the course away from the robot's side.
            let side = (rx * (-agent.heading.sin()) + rz * agent.heading.cos()).signum();
            let push = (1.0 - robot_d / YIELD_M).clamp(0.0, 1.0) * 1.2;
            desired = Some(d - side * push);
            pace *= 0.4 + 0.6 * (robot_d / YIELD_M);
        }
        // Others just ahead: slow down behind them.
        for (j, other) in self.agents.iter().enumerate() {
            if j == i || matches!(agent.role, Role::Follower(l) if l == j) {
                continue;
            }
            let (ox, oz) = (other.x - agent.x, other.z - agent.z);
            let d = ox.hypot(oz);
            if d < 0.8 && (ox * agent.heading.cos() + oz * agent.heading.sin()) > 0.0 {
                pace *= (d / 0.8).max(0.2);
            }
        }
        let look = match agent.activity {
            Activity::Standing { face, .. } => Some((face.1 - agent.z).atan2(face.0 - agent.x)),
            Activity::Walking => desired,
        };
        if let Some(want) = look {
            let turn = wrap(want - agent.heading);
            let limit = TURN_RAD_S * dt;
            agent.heading = wrap(agent.heading + turn.clamp(-limit, limit));
            if agent.activity == Activity::Walking {
                let step = pace * (0.5 + 0.5 * turn.cos().max(0.0)) * dt;
                let (nx, nz) = self.clamp(
                    agent.x + agent.heading.cos() * step,
                    agent.z + agent.heading.sin() * step,
                );
                agent.walked += (nx - agent.x).hypot(nz - agent.z);
                agent.x = nx;
                agent.z = nz;
            }
        }
        self.agents[i] = agent.clone();
        let yaw = (-agent.heading.sin()).atan2(agent.heading.cos());
        let z_up_to_y_up = Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2);
        let pose = Transform3 {
            translation: Vec3::new(agent.x, 0.0, agent.z),
            rotation: (Quat::from_rotation_y(yaw) * z_up_to_y_up).normalize(),
            scale: Vec3::splat(scale),
        };
        let phase =
            ((agent.walked / (stride * scale)) * phases as f64).floor() as usize % phases.max(1);
        (pose, phase)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SCENE: &str = r#"
area = [-5.0, -5.0, 5.0, 5.0]
[[poi]]
name = "a"
stand = [-3.0, 0.0]
face = [-4.5, 0.0]
dwell_s = [2.0, 3.0]
[[poi]]
name = "b"
stand = [3.0, 0.0]
face = [4.5, 0.0]
dwell_s = [2.0, 3.0]
chat = true
[[portal]]
name = "n"
at = [0.0, 4.5]
[[portal]]
name = "s"
at = [0.0, -4.5]
[[obstacle]]
name = "block"
box = [-1.0, -1.0, 1.0, 1.0]
[[walker]]
role = "visitor"
[[walker]]
role = "commuter"
portals = ["n", "s"]
[[walker]]
role = "follower"
leader = 0
"#;

    fn scene() -> SceneWalkers {
        SceneWalkers::parse(SCENE, 3).unwrap()
    }

    #[test]
    fn walkers_visit_stand_avoid_the_block_and_never_jump() {
        let mut w = scene();
        let mut last: Vec<Option<(f64, f64)>> = vec![None; 3];
        let mut stood = [0usize; 3];
        let mut visited = [false; 2];
        for k in 0..2400 {
            let t = f64::from(k) * 0.05;
            for i in 0..3 {
                let p = w.state(i, t, (10.0, 10.0), 1.0, 1.4, 12).0.translation;
                assert!(
                    !(p.x.abs() < 0.95 && p.z.abs() < 0.95),
                    "walker {i} inside the block at {t}"
                );
                if let Some(q) = last[i] {
                    assert!(
                        (p.x - q.0).hypot(p.z - q.1) < 0.12,
                        "walker {i} jumps at {t}"
                    );
                }
                last[i] = Some((p.x, p.z));
                if matches!(w.agents[i].activity, Activity::Standing { .. }) {
                    stood[i] += 1;
                }
                if i == 0 && matches!(w.agents[0].activity, Activity::Standing { .. }) {
                    if let Stop::Poi(k) = w.agents[0].stop {
                        visited[k] = true;
                    }
                }
            }
        }
        assert!(
            visited.iter().all(|v| *v),
            "the visitor stands at both points"
        );
        assert!(stood.iter().all(|s| *s > 50), "everyone pauses: {stood:?}");
        // The follower stays near its leader.
        let (a, f) = (&w.agents[0], &w.agents[2]);
        assert!((a.x - f.x).hypot(a.z - f.z) < 2.0);
    }

    #[test]
    fn walkers_yield_to_a_robot_ahead() {
        // A commuter walking south along x = 0 meets a robot standing at (0, 2).
        let mut w = scene();
        let mut closest = f64::MAX;
        for k in 0..400 {
            let t = f64::from(k) * 0.05;
            let p = w.state(1, t, (0.0, 2.0), 1.0, 1.4, 12).0.translation;
            closest = closest.min(p.x.hypot(p.z - 2.0));
        }
        assert!(
            closest > 0.3,
            "the commuter walks through the robot: {closest}"
        );
    }
}
