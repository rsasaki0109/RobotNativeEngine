//! Walkers with something to do: `RNE_WALKER_SCENE=FILE` (TOML).
//!
//! Each walker has a role, and stays for the whole episode:
//!
//! - `visitor`: walks to the scene's points of interest in its own order,
//!   stands at each facing it for a few seconds, then moves on;
//! - `commuter`: walks between two portals (an entrance and an exit), pausing
//!   briefly at each, as people passing through;
//! - `follower` (with `leader = N`): walks beside walker N; where N stops it
//!   stops beside it, and at points marked `chat` the two face each other;
//! - `guest` (with `at` and `face`): stands at `at` all episode, as in a
//!   circle of people talking (`face` its middle), turning now and then
//!   towards the others; also spectators along a parade's route;
//! - `marcher` (with `route`, a closed polyline, and optionally `offset`,
//!   `start_m`, `pace`): marches the route round and round in its place in
//!   the procession (`offset` metres to the left of the route, `start_m`
//!   metres along it at the start), steps aside for the robot and catches up.
//!
//! Walkers detour round the scene's obstacle boxes, slow down and step aside
//! for the robot when it is close ahead of them, and walk round each other:
//! nobody stands or walks through anybody else (`BODY_M` between their
//! middles). A visitor whose way or place is taken stops beside it. Paths are
//! straight between targets, turned smoothly. Seeded, so an episode repeats
//! exactly.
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
/// The phase (of a 12-phase gait cycle) with the feet closest together
/// (0.35 m apart against 0.5-1.0 m in the others, for all six walker models),
/// shown while standing so people do not freeze mid-stride.
const STANDING_PHASE_OF_12: usize = 1;
/// Anyone closer than this to the robot steps back from it.
const ROBOT_CLEAR_M: f64 = 0.5;
/// A guest closer than this to the robot steps back from it.
const GUEST_ROOM_M: f64 = 0.6;
/// Two people's middles never come closer than this (m): shoulder to shoulder
/// in a packed room.
const BODY_M: f64 = 0.4;
/// How far ahead a walker looks for a way between the others (m).
const LOOK_AHEAD_M: f64 = 0.7;
/// The most the crowd moves anybody (m/s), their own step included.
const SHOVE_M_S: f64 = 2.0;
/// A visitor that gets nowhere for this long (s) stops where it is.
const STALLED_S: f64 = 1.5;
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
    /// `guest`: where it stands and what it faces.
    #[serde(default)]
    at: Option<[f64; 2]>,
    #[serde(default)]
    face: Option<[f64; 2]>,
    /// `marcher`: the closed route, its place in it, and its pace.
    #[serde(default)]
    route: Vec<[f64; 2]>,
    #[serde(default)]
    offset: f64,
    #[serde(default)]
    start_m: f64,
    #[serde(default)]
    pace: Option<f64>,
}

#[derive(Clone, Copy, PartialEq)]
enum Role {
    Visitor,
    Commuter([usize; 2]),
    Follower(usize),
    /// Index into `SceneWalkers::guests`.
    Guest(usize),
    /// Index into `SceneWalkers::marches`.
    Marcher(usize),
}

/// A guest's spot and the middle of its circle.
#[derive(Clone, Copy)]
struct GuestSpot {
    at: (f64, f64),
    face: (f64, f64),
}

/// A marcher's route (closed), with its cumulative lengths.
#[derive(Clone)]
struct March {
    points: Vec<(f64, f64)>,
    /// `cumulative[k]`: length from points[0] to points[k]; last is the loop.
    cumulative: Vec<f64>,
    offset: f64,
    start_m: f64,
}

impl March {
    fn new(route: &[[f64; 2]], offset: f64, start_m: f64) -> Self {
        let points: Vec<(f64, f64)> = route.iter().map(|p| (p[0], p[1])).collect();
        let mut cumulative = vec![0.0];
        for k in 0..points.len() {
            let (a, b) = (points[k], points[(k + 1) % points.len()]);
            cumulative.push(cumulative[k] + (b.0 - a.0).hypot(b.1 - a.1));
        }
        Self {
            points,
            cumulative,
            offset,
            start_m,
        }
    }

    /// The point `s` metres along the route itself.
    fn centre(&self, s: f64) -> (f64, f64) {
        let total = *self.cumulative.last().unwrap_or(&0.0);
        if total <= 0.0 {
            return self.points.first().copied().unwrap_or((0.0, 0.0));
        }
        let s = s.rem_euclid(total);
        let k = self
            .cumulative
            .partition_point(|&c| c <= s)
            .saturating_sub(1)
            .min(self.points.len() - 1);
        let (a, b) = (self.points[k], self.points[(k + 1) % self.points.len()]);
        let length = self.cumulative[k + 1] - self.cumulative[k];
        let f = if length > 0.0 {
            (s - self.cumulative[k]) / length
        } else {
            0.0
        };
        (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f)
    }

    /// The place `s` metres along the route, `offset` to its left. The
    /// direction comes from a chord across `s`, so places off the route turn
    /// corners smoothly instead of jumping.
    fn at(&self, s: f64) -> (f64, f64) {
        let (c, back, ahead) = (self.centre(s), self.centre(s - 1.0), self.centre(s + 1.0));
        let (dx, dz) = (ahead.0 - back.0, ahead.1 - back.1);
        let n = dx.hypot(dz).max(1e-9);
        (c.0 - self.offset * dz / n, c.1 + self.offset * dx / n)
    }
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
    /// How long it has wanted to walk but got nowhere (s).
    stalled_s: f64,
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
    guests: Vec<GuestSpot>,
    marches: Vec<March>,
    /// The frame everyone was last moved to.
    moved_to_s: Option<f64>,
}

#[cfg(test)]
impl Agent {
    fn role_march(&self) -> usize {
        match self.role {
            Role::Marcher(m) => m,
            _ => panic!("not a marcher"),
        }
    }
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
        let mut guests = Vec::new();
        let mut marches = Vec::new();
        for (i, spec) in scene.walker.iter().enumerate() {
            roles.push(match spec.role.as_str() {
                "guest" => match (spec.at, spec.face) {
                    (Some(at), Some(face)) => {
                        guests.push(GuestSpot {
                            at: (at[0], at[1]),
                            face: (face[0], face[1]),
                        });
                        Role::Guest(guests.len() - 1)
                    }
                    _ => return Err(format!("walker {i}: a guest needs `at` and `face`").into()),
                },
                "marcher" if spec.route.len() >= 2 => {
                    marches.push(March::new(&spec.route, spec.offset, spec.start_m));
                    Role::Marcher(marches.len() - 1)
                }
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
        let paces: Vec<Option<f64>> = scene.walker.iter().map(|w| w.pace).collect();
        let mut walkers = Self {
            scene,
            agents: Vec::new(),
            guests,
            marches,
            moved_to_s: None,
        };
        for (i, role) in roles.into_iter().enumerate() {
            let mut agent = walkers.spawn(i, role);
            if let Some(pace) = paces[i] {
                agent.pace = pace;
            }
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
            Role::Guest(g) => {
                let spot = self.guests[g];
                (spot.at.0, spot.at.1, Stop::None)
            }
            Role::Marcher(m) => {
                let march = &self.marches[m];
                let (x, z) = march.at(march.start_m);
                (x, z, Stop::None)
            }
        };
        let mut agent = Agent {
            role,
            x,
            z,
            heading: 0.0,
            pace,
            walked: 0.0,
            stalled_s: 0.0,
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
        match role {
            Role::Guest(g) => {
                let face = self.guests[g].face;
                agent.heading = (face.1 - z).atan2(face.0 - x);
                agent.activity = Activity::Standing {
                    until: f64::INFINITY,
                    face,
                };
            }
            Role::Marcher(m) => {
                let march = &self.marches[m];
                let ahead = march.at(march.start_m + 0.5);
                agent.heading = (ahead.1 - z).atan2(ahead.0 - x);
            }
            _ => {}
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

    /// The heading nearest to `want` in which walker `i` at `from` gets
    /// `reach` metres without walking into anybody (`except`: its leader).
    fn way_between(
        &self,
        i: usize,
        from: (f64, f64),
        want: f64,
        reach: f64,
        except: Option<usize>,
    ) -> Option<f64> {
        let free = |heading: f64| {
            let (ux, uz) = (heading.cos(), heading.sin());
            self.agents.iter().enumerate().all(|(j, other)| {
                if j == i || except == Some(j) {
                    return true;
                }
                let (ox, oz) = (other.x - from.0, other.z - from.1);
                let along = ox * ux + oz * uz;
                if along <= 0.0 {
                    return true;
                }
                let s = along.min(reach);
                (ox - ux * s).hypot(oz - uz * s) >= BODY_M
            })
        };
        // Everyone tries their left first, so two who meet pass each other.
        (0..=8)
            .flat_map(|k| [0.2 * f64::from(k), -0.2 * f64::from(k)])
            .map(|offset| want + offset)
            .find(|&heading| free(heading))
    }

    /// Moves people out of each other: `before` is where they were the frame
    /// before, `dt` ago (`None`: the first frame, anywhere goes).
    fn separate(&mut self, before: &[(f64, f64)], robot: (f64, f64), dt: Option<f64>) {
        let n = self.agents.len();
        let mut at: Vec<(f64, f64)> = self.agents.iter().map(|a| (a.x, a.z)).collect();
        // People standing in a circle give way less than those walking by.
        let give: Vec<f64> = self
            .agents
            .iter()
            .map(|a| {
                if matches!(a.role, Role::Guest(_)) {
                    0.3
                } else {
                    1.0
                }
            })
            .collect();
        // The crowd does not push anybody closer to the robot.
        let robot_room: Vec<f64> = at
            .iter()
            .map(|p| match dt {
                Some(_) => ROBOT_CLEAR_M.min((p.0 - robot.0).hypot(p.1 - robot.1)),
                None => ROBOT_CLEAR_M,
            })
            .collect();
        let in_a_box = |p: (f64, f64)| {
            self.scene.obstacle.iter().any(|o| {
                let [x0, z0, x1, z1] = o.bounds;
                p.0 > x0 && p.0 < x1 && p.1 > z0 && p.1 < z1
            })
        };
        for _ in 0..if dt.is_some() { 60 } else { 1000 } {
            let mut moved = false;
            for i in 0..n {
                for j in i + 1..n {
                    let (dx, dz) = (at[j].0 - at[i].0, at[j].1 - at[i].1);
                    let d = dx.hypot(dz);
                    if d >= BODY_M {
                        continue;
                    }
                    let (ux, uz) = if d > 1e-6 {
                        (dx / d, dz / d)
                    } else {
                        // On the very same spot: any direction, but a fixed one.
                        let angle = 2.4 * (i * n + j) as f64;
                        (angle.cos(), angle.sin())
                    };
                    // A little over, or a packed crowd never settles.
                    let push = (BODY_M - d + 1e-4) / (give[i] + give[j]);
                    at[i].0 -= ux * push * give[i];
                    at[i].1 -= uz * push * give[i];
                    at[j].0 += ux * push * give[j];
                    at[j].1 += uz * push * give[j];
                    moved = true;
                }
            }
            for i in 0..n {
                let (dx, dz) = (at[i].0 - robot.0, at[i].1 - robot.1);
                let d = dx.hypot(dz);
                if d < robot_room[i] && d > 1e-6 {
                    let k = robot_room[i] / d;
                    at[i] = (robot.0 + dx * k, robot.1 + dz * k);
                }
                if let Some(dt) = dt {
                    let (dx, dz) = (at[i].0 - before[i].0, at[i].1 - before[i].1);
                    let d = dx.hypot(dz);
                    if d > SHOVE_M_S * dt {
                        let k = SHOVE_M_S * dt / d;
                        at[i] = (before[i].0 + dx * k, before[i].1 + dz * k);
                    }
                }
                at[i] = self.clamp(at[i].0, at[i].1);
                if in_a_box(at[i]) && !in_a_box(before[i]) {
                    at[i] = before[i];
                }
            }
            if !moved {
                break;
            }
        }
        for (agent, p) in self.agents.iter_mut().zip(at) {
            (agent.x, agent.z) = p;
        }
    }

    /// Moves everyone to `t_s`: each takes a step, then nobody is left
    /// standing in anybody else.
    fn advance(&mut self, t_s: f64, robot: (f64, f64)) {
        if self.moved_to_s.is_none() {
            let start: Vec<(f64, f64)> = self.agents.iter().map(|a| (a.x, a.z)).collect();
            self.separate(&start, robot, None);
        }
        let before: Vec<(f64, f64)> = self.agents.iter().map(|a| (a.x, a.z)).collect();
        let dt = (t_s - self.moved_to_s.unwrap_or(0.0)).max(0.0);
        self.moved_to_s = Some(t_s);
        for i in 0..self.agents.len() {
            self.step(i, t_s, robot);
        }
        self.separate(&before, robot, Some(dt));
        for (agent, from) in self.agents.iter_mut().zip(before) {
            let gone = (agent.x - from.0).hypot(agent.z - from.1);
            agent.walked += gone;
            let nowhere = agent.activity == Activity::Walking && gone < 0.15 * dt;
            agent.stalled_s = if nowhere { agent.stalled_s + dt } else { 0.0 };
        }
    }

    /// Whether walker `i` stands, as of the last [`Self::state`].
    pub(crate) fn stands(&self, i: usize) -> bool {
        matches!(self.agents[i].activity, Activity::Standing { .. })
    }

    /// Walker `i` at `t_s`, for a robot at `(base_x, base_z)`: its pose
    /// (RNE world, y up) and gait phase out of `phases`. The first call with a
    /// new `t_s` moves everyone; call in time order.
    pub(crate) fn state(
        &mut self,
        i: usize,
        t_s: f64,
        robot: (f64, f64),
        scale: f64,
        stride: f64,
        phases: usize,
    ) -> (Transform3, usize) {
        if self.moved_to_s != Some(t_s) {
            self.advance(t_s, robot);
        }
        let agent = &self.agents[i];
        let yaw = (-agent.heading.sin()).atan2(agent.heading.cos());
        let z_up_to_y_up = Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2);
        let pose = Transform3 {
            translation: Vec3::new(agent.x, 0.0, agent.z),
            rotation: (Quat::from_rotation_y(yaw) * z_up_to_y_up).normalize(),
            scale: Vec3::splat(scale),
        };
        let phase = if matches!(agent.activity, Activity::Standing { .. }) {
            // Standing: the gait phase with the feet closest together.
            (STANDING_PHASE_OF_12 * phases / 12) % phases.max(1)
        } else {
            ((agent.walked / (stride * scale)) * phases as f64).floor() as usize % phases.max(1)
        };
        (pose, phase)
    }

    /// Walker `i`'s own step to `t_s`, for a robot at `(base_x, base_z)`.
    #[allow(clippy::too_many_lines)]
    fn step(&mut self, i: usize, t_s: f64, (base_x, base_z): (f64, f64)) {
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
            Role::Guest(g) => {
                // Turn now and then: to the middle of the circle, or to
                // either side of it, as people do in a conversation.
                let spot = self.guests[g];
                let period = 3.0 + 3.0 * unit_random(agent.seed + 11);
                let k = (t_s / period).floor() as u64;
                let r = unit_random(agent.seed + 1000 + k);
                let base = (spot.face.1 - spot.at.1).atan2(spot.face.0 - spot.at.0);
                let turn = if r < 0.5 {
                    0.0
                } else if r < 0.75 {
                    0.6
                } else {
                    -0.6
                };
                let look = base + turn;
                let home = (spot.at.0 - agent.x).hypot(spot.at.1 - agent.z);
                let (rx, rz) = (agent.x - base_x, agent.z - base_z);
                let robot_d = rx.hypot(rz);
                if robot_d < GUEST_ROOM_M {
                    // The robot squeezes past: make room.
                    let away = GUEST_ROOM_M + 0.2 - robot_d;
                    agent.activity = Activity::Walking;
                    target = Some((
                        agent.x + rx / robot_d.max(1e-6) * away,
                        agent.z + rz / robot_d.max(1e-6) * away,
                    ));
                    pace = 0.8;
                } else if home > ARRIVED_M {
                    // Stepped aside for the robot: walk back.
                    agent.activity = Activity::Walking;
                    target = Some(spot.at);
                    pace = 0.6;
                } else {
                    agent.activity = Activity::Standing {
                        until: f64::INFINITY,
                        face: (agent.x + look.cos(), agent.z + look.sin()),
                    };
                }
            }
            Role::Marcher(m) => {
                // Head for its place in the procession; hurry when behind.
                let march = &self.marches[m];
                let place = march.at(march.start_m + agent.pace * t_s);
                let lead = march.at(march.start_m + agent.pace * t_s + 0.6);
                let gap = (place.0 - agent.x).hypot(place.1 - agent.z);
                agent.activity = Activity::Walking;
                target = Some(if gap < 0.3 { lead } else { place });
                pace = (agent.pace * (0.7 + 0.8 * gap)).clamp(0.3 * agent.pace, 1.8);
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
                        // A visitor whose place is taken stops beside it.
                        Some(&wp)
                            if (wp.0 - agent.x).hypot(wp.1 - agent.z) >= ARRIVED_M
                                && !(agent.role == Role::Visitor
                                    && agent.stalled_s > STALLED_S) =>
                        {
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
        // The others: walk round them, or wait for a gap.
        if let (Some(want), Some((tx, tz))) = (desired, target) {
            let reach = (tx - agent.x).hypot(tz - agent.z).min(LOOK_AHEAD_M);
            let leader = match agent.role {
                Role::Follower(l) => Some(l),
                _ => None,
            };
            match self.way_between(i, (agent.x, agent.z), want, reach, leader) {
                Some(heading) => desired = Some(heading),
                None => pace = 0.0,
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
                agent.x = nx;
                agent.z = nz;
            }
        }
        // Whatever it is doing, nobody lets the robot run into them: within
        // ROBOT_CLEAR_M they step back from it at a walking pace.
        let (ax, az) = (agent.x - base_x, agent.z - base_z);
        let d = ax.hypot(az);
        if d < ROBOT_CLEAR_M {
            let step = (ROBOT_CLEAR_M - d).min(1.0 * dt);
            let (ux, uz) = if d > 1e-6 {
                (ax / d, az / d)
            } else {
                (-agent.heading.cos(), -agent.heading.sin())
            };
            let (nx, nz) = self.clamp(agent.x + ux * step, agent.z + uz * step);
            agent.x = nx;
            agent.z = nz;
        }
        self.agents[i] = agent;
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

    const PARTY_AND_PARADE: &str = r#"
[[walker]]
role = "guest"
at = [0.0, 0.0]
face = [1.0, 0.0]
[[walker]]
role = "marcher"
route = [[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]]
pace = 1.0
[[walker]]
role = "marcher"
route = [[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]]
pace = 1.0
start_m = 1.4
offset = 0.6
"#;

    #[test]
    fn a_guest_stands_turns_and_makes_room_for_the_robot() {
        let mut w = SceneWalkers::parse(PARTY_AND_PARADE, 3).unwrap();
        let mut headings = std::collections::BTreeSet::new();
        for k in 0..600 {
            let t = f64::from(k) * 0.05;
            let p = w.state(0, t, (10.0, 10.0), 1.0, 1.4, 12).0.translation;
            assert!(p.x.hypot(p.z) < 1e-9, "the guest stays on its spot");
            headings.insert((w.agents[0].heading * 10.0).round() as i64);
        }
        assert!(headings.len() > 2, "the guest turns now and then");
        // The robot comes right up to it: it steps back, then returns.
        let mut from_robot = 0.0_f64;
        for k in 600..700 {
            let t = f64::from(k) * 0.05;
            let p = w.state(0, t, (0.3, 0.0), 1.0, 1.4, 12).0.translation;
            from_robot = (p.x - 0.3).hypot(p.z);
        }
        assert!(from_robot > 0.45, "the guest makes room: {from_robot}");
        for k in 700..900 {
            let t = f64::from(k) * 0.05;
            w.state(0, t, (10.0, 10.0), 1.0, 1.4, 12);
        }
        let a = &w.agents[0];
        assert!(a.x.hypot(a.z) < ARRIVED_M + 0.05, "and goes back");
    }

    #[test]
    fn marchers_keep_their_places_round_the_route() {
        let mut w = SceneWalkers::parse(PARTY_AND_PARADE, 3).unwrap();
        let mut last = [(0.0, 0.0); 2];
        for k in 0..1600 {
            let t = f64::from(k) * 0.05;
            for (n, i) in [1usize, 2].into_iter().enumerate() {
                let p = w.state(i, t, (20.0, 20.0), 1.0, 1.4, 12).0.translation;
                let march = &w.marches[w.agents[i].role_march()];
                let place = march.at(march.start_m + w.agents[i].pace * t);
                assert!(
                    (p.x - place.0).hypot(p.z - place.1) < 0.8,
                    "marcher {i} falls out of place at {t}"
                );
                if k > 0 {
                    assert!((p.x - last[n].0).hypot(p.z - last[n].1) < 0.12);
                }
                last[n] = (p.x, p.z);
            }
        }
        // 80 s at 1 m/s: twice round the 40 m route.
        assert!(w.agents[1].walked > 70.0);
    }

    #[test]
    fn nobody_lets_the_robot_run_into_them() {
        // The robot drives along z = 0 through the guest's spot.
        let mut w = SceneWalkers::parse(PARTY_AND_PARADE, 3).unwrap();
        let mut closest = f64::MAX;
        for k in 0..400 {
            let t = f64::from(k) * 0.05;
            let robot = (-4.0 + 0.4 * t, 0.0);
            let p = w.state(0, t, robot, 1.0, 1.4, 12).0.translation;
            if t > 2.0 {
                closest = closest.min((p.x - robot.0).hypot(p.z - robot.1));
            }
        }
        assert!(closest > 0.35, "the robot runs into the guest: {closest}");
    }

    /// The closest two people ever come, and the furthest anybody moves in a
    /// frame, over 40 s of a scene with a robot driving through its middle.
    fn closest_and_fastest(text: &str, count: usize) -> (f64, f64) {
        let mut w = SceneWalkers::parse(text, count).unwrap();
        let (mut closest, mut fastest) = (f64::MAX, 0.0_f64);
        let mut last: Vec<(f64, f64)> = Vec::new();
        for k in 0..800 {
            let t = f64::from(k) * 0.05;
            let robot = (-1.75 + 1.0 * (0.4 * t).cos(), -3.9 + 1.0 * (0.4 * t).sin());
            let at: Vec<(f64, f64)> = (0..w.len())
                .map(|i| w.state(i, t, robot, 1.0, 1.4, 12).0.translation)
                .map(|p| (p.x, p.z))
                .collect();
            for (i, a) in at.iter().enumerate() {
                for b in &at[..i] {
                    closest = closest.min((a.0 - b.0).hypot(a.1 - b.1));
                }
            }
            for (a, b) in at.iter().zip(&last) {
                fastest = fastest.max((a.0 - b.0).hypot(a.1 - b.1));
            }
            last = at;
        }
        (closest, fastest)
    }

    #[test]
    fn nobody_walks_through_anybody_in_a_packed_room() {
        for (text, count) in [
            (include_str!("scenes/drjohnson_crowd.walkers.toml"), 32),
            (include_str!("scenes/drjohnson_crowd48.walkers.toml"), 48),
            (include_str!("scenes/drjohnson_crowd64.walkers.toml"), 64),
        ] {
            let (closest, fastest) = closest_and_fastest(text, count);
            assert!(closest > 0.35, "{count} people: {closest} m apart");
            assert!(fastest < 0.12, "{count} people: somebody jumps {fastest} m");
        }
    }

    #[test]
    fn visitors_still_get_about_between_standing_people() {
        let text = include_str!("scenes/drjohnson_crowd.walkers.toml");
        let mut w = SceneWalkers::parse(text, 32).unwrap();
        for k in 0..800 {
            w.state(0, f64::from(k) * 0.05, (10.0, 10.0), 1.0, 1.4, 12);
        }
        let walked: Vec<f64> = (w.agents.iter())
            .filter(|a| a.role == Role::Visitor)
            .map(|a| a.walked)
            .collect();
        let mean = walked.iter().sum::<f64>() / walked.len() as f64;
        assert!(mean > 3.0, "visitors walk {mean} m in 40 s");
    }

    #[test]
    fn standing_people_take_the_standing_pose() {
        let mut w = SceneWalkers::parse(PARTY_AND_PARADE, 3).unwrap();
        for k in 0..100 {
            let (_, phase) = w.state(0, f64::from(k) * 0.05, (10.0, 10.0), 1.0, 1.4, 12);
            assert_eq!(phase, STANDING_PHASE_OF_12);
        }
    }
}
