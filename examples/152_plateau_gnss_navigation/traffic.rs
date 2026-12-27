//! Vehicles on the street beside the route: buses, trucks and cars in both
//! directions. They are metal boxes to the GNSS ray tracer (strong
//! reflectors and occluders the city model used for NLOS prediction does not
//! have) and obstacles to the LiDARs.
//!
//! Each lane is a ring along the route: a vehicle leaving one end comes back
//! at the other. Vehicles follow the one ahead with the intelligent driver
//! model (they brake, queue and pull away rather than pass through each
//! other) and stop for the crossing at the route's start while its
//! pedestrians walk, so queues form and stand beside the robot there.

use crate::crowd::{pedestrian_boxes, Crowd, Weather, SIGNAL_CYCLE_S, WALK_PHASE_S};
use crate::plateau::PlateauCity;
use crate::ways::{Line, Ways};
use rne_core::DeterministicRng;
use rne_gnss::{SceneBox, SurfaceMaterial};
use rne_math::Vec3;
use std::sync::Arc;

/// Kinds of vehicles: (length, width, height) in meters.
const BUS: (f64, f64, f64) = (11.0, 2.5, 3.2);
const TRUCK: (f64, f64, f64) = (7.5, 2.3, 3.0);
const CAR: (f64, f64, f64) = (4.5, 1.8, 1.5);
/// Lane centres, meters to the side of the route (left positive).
const LANES_M: [f64; 2] = [5.0, -5.0];
/// Vehicles keep out of this radius around the route's start (the
/// pedestrian crossing there), meters.
const CROSSING_CLEAR_M: f64 = 18.0;
/// The same with the city's ways, where the scramble crossing reaches the
/// sidewalks.
const WAYS_CLEAR_M: f64 = 27.0;
/// Vehicles keep their footprint at least this far from the route the
/// robot walks (a lane beside one leg of the route can cross the next leg
/// at a corner), meters.
const ROUTE_CLEAR_M: f64 = 1.5;
/// The driving simulation's step and horizon, seconds (past the horizon the
/// vehicles stand where they were).
const STEP_S: f64 = 0.25;
const HORIZON_S: f64 = 4_000.0;
/// Intelligent driver model: maximum acceleration and comfortable
/// deceleration (m/s²), standstill gap (m) and time headway (s).
const ACCEL_M_S2: f64 = 1.5;
const DECEL_M_S2: f64 = 2.0;
const STANDSTILL_GAP_M: f64 = 2.0;
const HEADWAY_S: f64 = 1.5;
/// Vehicles stop this far before the way of the robot on a crossing.
const STOP_LINE_M: f64 = 1.5;
/// Vehicles get the red light while the crossing's pedestrians walk, and for
/// this long after (clearing the crossing), seconds.
const ALL_RED_S: f64 = 4.0;

/// A vehicle at one instant: footprint centre, heading and half sizes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct VehicleBox {
    /// The same vehicle keeps its number for the whole run.
    pub id: usize,
    pub center: (f64, f64),
    pub ground_m: f64,
    pub yaw_rad: f64,
    pub half: (f64, f64, f64),
}

impl VehicleBox {
    /// Whether two footprints overlap (separating axes).
    fn overlaps(&self, other: &Self) -> bool {
        let axes = |v: &Self| {
            let (sin, cos) = v.yaw_rad.sin_cos();
            [(cos, sin), (-sin, cos)]
        };
        let reach = |v: &Self, n: (f64, f64)| {
            let [a, b] = axes(v);
            v.half.0 * (a.0 * n.0 + a.1 * n.1).abs() + v.half.1 * (b.0 * n.0 + b.1 * n.1).abs()
        };
        let d = (
            other.center.0 - self.center.0,
            other.center.1 - self.center.1,
        );
        axes(self)
            .into_iter()
            .chain(axes(other))
            .all(|n| (d.0 * n.0 + d.1 * n.1).abs() < reach(self, n) + reach(other, n))
    }
}

#[derive(Clone, Copy, Debug)]
struct Vehicle {
    lane: usize,
    start_m: f64,
    /// The speed it drives at on a free road.
    speed_m_s: f64,
    size: (f64, f64, f64),
}

/// Vehicles driving along the route's street at up to 6-12 m/s,
/// deterministic from the seed. They are left out wherever their footprint would be
/// inside a building (the route's street is not always wide enough for two
/// lanes), within `ROUTE_CLEAR_M` of the route (they do not drive through
/// the robot) and near the crossing at the start.
#[derive(Clone, Debug)]
pub(crate) struct Traffic {
    /// The middle of the street: the robot's route, or the carriageway's
    /// middle where the city's ways are planned.
    line: Line,
    /// The route's start, with the pedestrian crossing.
    start: (f64, f64),
    /// Vehicles are not shown this close to it, meters.
    clear_m: f64,
    ways: Option<Arc<Ways>>,
    vehicles: Vec<Vehicle>,
    /// Each vehicle's distance travelled along its lane (from the lane's
    /// entry, unwrapped) at every step of the simulation.
    travelled_m: Vec<Vec<f64>>,
}

impl Traffic {
    pub(crate) fn new(route: &[(f64, f64)], count: usize, seed: u64) -> Self {
        Self::along(Line::new(route.to_vec()), None, (count, seed))
    }

    /// Vehicles keeping left on the carriageways of a city's ways, stopping
    /// at the crossings the robot takes while people walk.
    pub(crate) fn on_carriageways(ways: &Arc<Ways>, count: usize, seed: u64) -> Self {
        let mut traffic = Self::along(ways.drive.clone(), Some(ways.clone()), (count, seed));
        traffic.start = ways.route[0];
        traffic
    }

    fn along(line: Line, ways: Option<Arc<Ways>>, (count, seed): (usize, u64)) -> Self {
        let total = line.length_m();
        let mut rng = DeterministicRng::new(seed);
        let vehicles: Vec<Vehicle> = (0..count)
            .map(|k| {
                let pick = rng.uniform_f64(0.0, 1.0);
                Vehicle {
                    lane: k % 2,
                    start_m: rng.uniform_f64(0.0, total),
                    speed_m_s: rng.uniform_f64(6.0, 12.0),
                    size: if pick < 0.15 {
                        BUS
                    } else if pick < 0.35 {
                        TRUCK
                    } else {
                        CAR
                    },
                }
            })
            .collect();
        // The stop lines in travel coordinates. Lane 1 drives toward the
        // start, so it reaches the crossing there at the end of its ring.
        // Lane 0 drives away from it: it waits at the far side of the
        // crossing, where it is out of sight (vehicles are not shown within
        // `CROSSING_CLEAR_M` of the start), and its queue backs up from there.
        let clear_m = if ways.is_some() {
            WAYS_CLEAR_M
        } else {
            CROSSING_CLEAR_M
        };
        let mut stops = [clear_m.min(total), (total - clear_m).max(0.0)].map(|line_m| {
            vec![Stop {
                line_m,
                leave_m: None,
            }]
        });
        for (lane, stops) in stops.iter_mut().enumerate() {
            for (from, to) in ways.iter().flat_map(|w| w.crossings(lane)) {
                stops.push(Stop {
                    line_m: from - STOP_LINE_M,
                    leave_m: Some(to),
                });
            }
        }
        let travelled_m = drive(&vehicles, total, &stops);
        Self {
            start: line.points[0],
            line,
            clear_m,
            ways,
            vehicles,
            travelled_m,
        }
    }

    /// How far vehicle `k` has travelled along its lane at `time_s`.
    fn travelled(&self, k: usize, time_s: f64) -> f64 {
        let steps = &self.travelled_m[k];
        let at = (time_s.max(0.0) / STEP_S).min((steps.len() - 1) as f64);
        let i = (at.floor() as usize).min(steps.len() - 2);
        let f = at - i as f64;
        steps[i] + f * (steps[i + 1] - steps[i])
    }

    /// The vehicles on the street at `time_s`.
    pub(crate) fn boxes(&self, time_s: f64, city: &PlateauCity) -> Vec<VehicleBox> {
        let total = self.line.length_m();
        if total <= 0.0 {
            return Vec::new();
        }
        let start = self.start;
        let mut boxes: Vec<VehicleBox> = self
            .vehicles
            .iter()
            .enumerate()
            .filter_map(|(k, v)| {
                // Lane 0 drives along the route, lane 1 against it.
                let travelled = self.travelled(k, time_s).rem_euclid(total);
                let s = if v.lane == 0 {
                    travelled
                } else {
                    total - travelled
                };
                let (x, y, heading) = match &self.ways {
                    Some(ways) => ways.lane(v.lane, s),
                    None => self.line.beside(s, LANES_M[v.lane]),
                };
                let yaw = if v.lane == 0 {
                    heading
                } else {
                    heading + std::f64::consts::PI
                };
                if (x - start.0).hypot(y - start.1) < self.clear_m {
                    return None;
                }
                let ground = city.ground_m(x, y);
                let (sin, cos) = yaw.sin_cos();
                let (hl, hw) = (0.5 * v.size.0, 0.5 * v.size.1);
                // The footprint's outline (every metre along its sides) and
                // centre must all be outside buildings and clear of the route.
                let steps = (2.0 * hl).ceil() as usize;
                let mut points = vec![(0.0, 0.0), (hl, 0.0), (-hl, 0.0)];
                for k in 0..=steps {
                    let a = -hl + 2.0 * hl * k as f64 / steps.max(1) as f64;
                    points.extend([(a, hw), (a, -hw)]);
                }
                let clear = points.iter().all(|(a, b)| {
                    let (px, py) = (x + a * cos - b * sin, y + a * sin + b * cos);
                    !city.mesh.contains(Vec3::new(px, py, ground + 1.0))
                        && self.clear_of_robot((px, py))
                });
                clear.then_some(VehicleBox {
                    id: k,
                    center: (x, y),
                    ground_m: ground,
                    yaw_rad: yaw,
                    half: (hl, hw, 0.5 * v.size.2),
                })
            })
            .collect();
        if self.ways.is_some() {
            // Where the lanes cross at an intersection, one goes first.
            let mut k = 1;
            while k < boxes.len() {
                if boxes[..k].iter().any(|b| b.overlaps(&boxes[k])) {
                    boxes.remove(k);
                } else {
                    k += 1;
                }
            }
        }
        boxes
    }

    /// Whether a point of a vehicle leaves the
    /// robot's way free: `ROUTE_CLEAR_M` from the route, except at a
    /// crossing, where the signal keeps them apart, and on the carriageway
    /// where the city's ways say where that is.
    fn clear_of_robot(&self, q: (f64, f64)) -> bool {
        let Some(ways) = &self.ways else {
            return crate::nav::distance_to_route(&self.line.points, q.0, q.1) >= ROUTE_CLEAR_M;
        };
        ways.drivable(q) && ways.unsignalled_m(q) >= ROUTE_CLEAR_M
    }
}

/// A stop line on a lane, in meters travelled along it.
#[derive(Clone, Copy, Debug)]
struct Stop {
    line_m: f64,
    /// Where the crossing behind it ends: nobody drives onto it without
    /// room to leave it again.
    leave_m: Option<f64>,
}

/// Whether vehicles have the red light at `time_s` (the crossing's walk
/// phase and the all-red after it).
fn red_light(time_s: f64) -> bool {
    time_s.rem_euclid(SIGNAL_CYCLE_S) < WALK_PHASE_S + ALL_RED_S
}

/// Intelligent driver model acceleration for a vehicle at `speed` wanting
/// `desired`, `gap` meters behind a leader moving at `leader_speed`.
fn idm_accel(speed: f64, desired: f64, gap: f64, leader_speed: f64) -> f64 {
    let wanted = STANDSTILL_GAP_M
        + speed * HEADWAY_S
        + speed * (speed - leader_speed) / (2.0 * (ACCEL_M_S2 * DECEL_M_S2).sqrt());
    let free = 1.0 - (speed / desired).powi(4);
    ACCEL_M_S2 * (free - (wanted.max(0.0) / gap.max(0.1)).powi(2))
}

/// Simulates both lanes (rings `total` meters long) over the horizon: each
/// vehicle follows the one ahead in its lane and stops at the crossing on
/// red. Returns each vehicle's travelled distance at every step.
fn drive(vehicles: &[Vehicle], total: f64, stops: &[Vec<Stop>; 2]) -> Vec<Vec<f64>> {
    let steps = (HORIZON_S / STEP_S) as usize + 1;
    let mut out: Vec<Vec<f64>> = vehicles.iter().map(|_| Vec::with_capacity(steps)).collect();
    if total <= 0.0 || vehicles.is_empty() {
        return vehicles.iter().map(|_| vec![0.0, 0.0]).collect();
    }
    // Start spread out: in each lane, in order, at least a car-following
    // gap behind the one ahead.
    let mut position: Vec<f64> = vehicles.iter().map(|v| v.start_m).collect();
    for lane in 0..2 {
        let mut members: Vec<usize> = (0..vehicles.len())
            .filter(|&k| vehicles[k].lane == lane)
            .collect();
        members.sort_by(|&a, &b| position[a].total_cmp(&position[b]));
        for w in 1..members.len() {
            let (back, front) = (members[w - 1], members[w]);
            let least = position[back]
                + 0.5 * (vehicles[back].size.0 + vehicles[front].size.0)
                + STANDSTILL_GAP_M;
            position[front] = position[front].max(least);
        }
    }
    let mut speed: Vec<f64> = vehicles.iter().map(|v| v.speed_m_s).collect();
    for step in 0..steps {
        for (k, p) in position.iter().enumerate() {
            out[k].push(*p);
        }
        let time = step as f64 * STEP_S;
        let red = red_light(time);
        let accel: Vec<f64> = (0..vehicles.len())
            .map(|k| {
                let v = &vehicles[k];
                let here = position[k].rem_euclid(total);
                // The nearest vehicle ahead in the same lane, around the ring.
                let (gap, leader_speed) = (0..vehicles.len())
                    .filter(|&j| j != k && vehicles[j].lane == v.lane)
                    .map(|j| {
                        let ahead = (position[j] - position[k]).rem_euclid(total);
                        (ahead - 0.5 * (v.size.0 + vehicles[j].size.0), speed[j])
                    })
                    .fold((f64::INFINITY, v.speed_m_s), |best, x| {
                        if x.0 < best.0 {
                            x
                        } else {
                            best
                        }
                    });
                let mut a = idm_accel(speed[k], v.speed_m_s, gap, leader_speed);
                // On red, or without room behind the crossing, a stop line is
                // a standing leader for a vehicle that can still stop before
                // it. The vehicle ahead makes room as far as it would still
                // roll if it braked now.
                let room = gap + leader_speed * leader_speed / (2.0 * DECEL_M_S2);
                for stop in &stops[v.lane] {
                    let ahead = (stop.line_m - here).rem_euclid(total);
                    let blocked = stop.leave_m.is_some_and(|leave| {
                        let needs = ahead + (leave - stop.line_m) + STANDSTILL_GAP_M;
                        room < needs + 0.5 * v.size.0
                    });
                    if !red && !blocked {
                        continue;
                    }
                    let to_line = ahead - 0.5 * v.size.0;
                    let braking = speed[k] * speed[k] / (2.0 * DECEL_M_S2);
                    if ahead < 150.0 && to_line + 1.0 >= braking {
                        a = a.min(idm_accel(speed[k], v.speed_m_s, to_line.max(0.0), 0.0));
                    }
                }
                a
            })
            .collect();
        for k in 0..vehicles.len() {
            let v = (speed[k] + accel[k] * STEP_S).max(0.0);
            position[k] += 0.5 * (speed[k] + v) * STEP_S;
            speed[k] = v;
        }
    }
    out
}

/// Everything that moves along the route: the crowd and the traffic.
pub(crate) struct Street {
    crowd: Crowd,
    traffic: Traffic,
}

/// The people and the vehicles at one instant.
#[derive(Clone, Debug, Default)]
pub(crate) struct Movers {
    pub people: Vec<(f64, f64)>,
    pub vehicles: Vec<VehicleBox>,
}

impl Street {
    pub(crate) fn new(
        city: &PlateauCity,
        route: &[(f64, f64)],
        weather: Weather,
        seed: u64,
    ) -> Self {
        let (people, vehicles) = (0xC0_0D ^ seed, 0x7A_F1C ^ seed);
        let (crowd, traffic) = match &city.ways {
            Some(ways) => (
                Crowd::on_sidewalks(ways, weather.pedestrians, people),
                Traffic::on_carriageways(ways, weather.vehicles, vehicles),
            ),
            None => (
                Crowd::new(route, weather.pedestrians, people),
                Traffic::new(route, weather.vehicles, vehicles),
            ),
        };
        let corners = city.ways.as_ref().and_then(|w| w.scramble_corners());
        let (count, scramble) = (weather.scramble, 0x5C_4A ^ seed);
        Self {
            crowd: match corners {
                Some(corners) => crowd.with_scramble_at(corners, count, scramble),
                None => crowd.with_scramble(count, scramble),
            },
            traffic,
        }
    }

    /// Where everyone is at `time_s`, people stepping around the robot.
    pub(crate) fn at(&self, time_s: f64, robot: (f64, f64), city: &PlateauCity) -> Movers {
        Movers {
            people: self.crowd.positions(time_s, robot),
            vehicles: self.traffic.boxes(time_s, city),
        }
    }
}

impl Movers {
    /// Distance from `(x, y)` to the nearest person's body or vehicle,
    /// meters.
    pub(crate) fn nearest_m(&self, (x, y): (f64, f64)) -> f64 {
        let people = self
            .people
            .iter()
            .map(|p| (p.0 - x).hypot(p.1 - y) - crate::crowd::PEDESTRIAN_RADIUS_M);
        let vehicles = self.vehicles.iter().map(|v| {
            let (sin, cos) = v.yaw_rad.sin_cos();
            let (dx, dy) = (x - v.center.0, y - v.center.1);
            let (u, w) = (dx * cos + dy * sin, -dx * sin + dy * cos);
            (u.abs() - v.half.0)
                .max(0.0)
                .hypot((w.abs() - v.half.1).max(0.0))
        });
        people.chain(vehicles).fold(f64::INFINITY, f64::min)
    }

    /// The people (absorbers) and vehicles (metal) for the GNSS ray tracer.
    pub(crate) fn gnss_boxes(&self, city: &PlateauCity) -> Vec<SceneBox> {
        let mut boxes = pedestrian_boxes(&self.people, |x, y| city.ground_m(x, y));
        boxes.extend(vehicle_boxes(&self.vehicles));
        boxes
    }
}

/// Vehicles as GNSS scene boxes (axis-aligned bounds of the rotated body,
/// metal).
pub(crate) fn vehicle_boxes(vehicles: &[VehicleBox]) -> Vec<SceneBox> {
    vehicles
        .iter()
        .map(|v| {
            let (sin, cos) = v.yaw_rad.sin_cos();
            let ex = v.half.0 * cos.abs() + v.half.1 * sin.abs();
            let ey = v.half.0 * sin.abs() + v.half.1 * cos.abs();
            SceneBox::new(
                Vec3::new(v.center.0 - ex, v.center.1 - ey, v.ground_m + 0.3),
                Vec3::new(
                    v.center.0 + ex,
                    v.center.1 + ey,
                    v.ground_m + 2.0 * v.half.2,
                ),
                SurfaceMaterial::METAL,
            )
        })
        .collect()
}

/// Range along a horizontal ray `height_m` above the ground (a planar
/// LiDAR slice) to the nearest vehicle body, if any.
pub(crate) fn vehicle_range_planar(
    vehicles: &[VehicleBox],
    (x, y): (f64, f64),
    (dx, dy): (f64, f64),
    height_m: f64,
) -> Option<f64> {
    vehicles
        .iter()
        .filter_map(|v| {
            vehicle_range(
                std::slice::from_ref(v),
                Vec3::new(x, y, v.ground_m + height_m),
                Vec3::new(dx, dy, 0.0),
            )
        })
        .fold(None, |best: Option<f64>, t| {
            Some(best.map_or(t, |b| b.min(t)))
        })
}

/// Range along a ray to the nearest vehicle body (oriented boxes from 0.2 m
/// above the ground to the roof), if any.
pub(crate) fn vehicle_range(vehicles: &[VehicleBox], origin: Vec3, dir: Vec3) -> Option<f64> {
    vehicles
        .iter()
        .filter_map(|v| {
            let (sin, cos) = v.yaw_rad.sin_cos();
            // Into the vehicle's frame.
            let (ox, oy) = (origin.x - v.center.0, origin.y - v.center.1);
            let o = [
                ox * cos + oy * sin,
                -ox * sin + oy * cos,
                origin.z - v.ground_m,
            ];
            let d = [dir.x * cos + dir.y * sin, -dir.x * sin + dir.y * cos, dir.z];
            let lo = [-v.half.0, -v.half.1, 0.2];
            let hi = [v.half.0, v.half.1, 2.0 * v.half.2];
            let (mut near, mut far) = (0.0_f64, f64::INFINITY);
            for axis in 0..3 {
                if d[axis].abs() < 1.0e-12 {
                    if o[axis] < lo[axis] || o[axis] > hi[axis] {
                        return None;
                    }
                    continue;
                }
                let (t1, t2) = (
                    (lo[axis] - o[axis]) / d[axis],
                    (hi[axis] - o[axis]) / d[axis],
                );
                near = near.max(t1.min(t2));
                far = far.min(t1.max(t2));
            }
            (near <= far && near > 0.0).then_some(near)
        })
        .fold(None, |best: Option<f64>, t| {
            Some(best.map_or(t, |b| b.min(t)))
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Each lane's vehicles in ring order with their positions at `time_s`.
    fn lane(traffic: &Traffic, lane: usize, time_s: f64, total: f64) -> Vec<(usize, f64)> {
        let mut v: Vec<(usize, f64)> = (0..traffic.vehicles.len())
            .filter(|&k| traffic.vehicles[k].lane == lane)
            .map(|k| (k, traffic.travelled(k, time_s).rem_euclid(total)))
            .collect();
        v.sort_by(|a, b| a.1.total_cmp(&b.1));
        v
    }

    #[test]
    fn vehicles_queue_instead_of_passing_through_each_other() {
        let route = [(0.0, 0.0), (600.0, 0.0)];
        let traffic = Traffic::new(&route, 40, 7);
        for step in 0..2_000 {
            let t = f64::from(step) * 0.5;
            for l in 0..2 {
                let members = lane(&traffic, l, t, 600.0);
                for w in 0..members.len() {
                    let (back, front) = (members[w], members[(w + 1) % members.len()]);
                    let ahead = (front.1 - back.1).rem_euclid(600.0);
                    let lengths =
                        0.5 * (traffic.vehicles[back.0].size.0 + traffic.vehicles[front.0].size.0);
                    assert!(
                        ahead - lengths > 0.5,
                        "lane {l} at {t} s: gap {}",
                        ahead - lengths
                    );
                }
            }
        }
    }

    #[test]
    fn traffic_stops_for_the_crossing_on_red() {
        let route = [(0.0, 0.0), (600.0, 0.0)];
        let traffic = Traffic::new(&route, 40, 7);
        // Late in a red phase (cycle 3, 40 s into the walk phase), lane 1
        // has a queue standing behind the stop line 18 m from the start.
        let t = 3.0 * SIGNAL_CYCLE_S + 40.0;
        let stopped: Vec<f64> = (0..traffic.vehicles.len())
            .filter(|&k| traffic.vehicles[k].lane == 1)
            .filter(|&k| (traffic.travelled(k, t + 1.0) - traffic.travelled(k, t)).abs() < 0.05)
            .map(|k| 600.0 - traffic.travelled(k, t).rem_euclid(600.0))
            .collect();
        assert!(stopped.len() >= 3, "{stopped:?}");
        assert!(
            stopped.iter().all(|s| *s >= CROSSING_CLEAR_M - 0.5),
            "{stopped:?}"
        );
        // Nobody crosses the stop line on red: from 5 s into the red phase
        // to its end no lane-1 vehicle enters the last 18 m.
        for step in 0..80 {
            let t = 3.0 * SIGNAL_CYCLE_S + 5.0 + f64::from(step) * 0.5;
            for (k, s) in lane(&traffic, 1, t, 600.0) {
                let to_start = 600.0 - s;
                let front = to_start - 0.5 * traffic.vehicles[k].size.0;
                let was = 600.0
                    - traffic
                        .travelled(k, 3.0 * SIGNAL_CYCLE_S + 5.0)
                        .rem_euclid(600.0);
                assert!(
                    !(front < CROSSING_CLEAR_M - 1.0 && was > CROSSING_CLEAR_M + 5.0),
                    "vehicle {k} ran the red at {t} s"
                );
            }
        }
        // On green the queue drives off.
        let later = t + 30.0;
        let moving = (0..traffic.vehicles.len())
            .filter(|&k| traffic.vehicles[k].lane == 1)
            .filter(|&k| (traffic.travelled(k, later + 1.0) - traffic.travelled(k, later)) > 1.0)
            .count();
        assert!(moving >= stopped.len(), "{moving}");
    }

    #[test]
    fn nobody_waits_on_a_crossing() {
        // A crossing 40 m before the stop line at 300 m, where a queue
        // backs up beyond it on red.
        let vehicles: Vec<Vehicle> = (0..12)
            .map(|k| Vehicle {
                lane: 0,
                start_m: 20.0 * f64::from(k),
                speed_m_s: 10.0,
                size: if k % 3 == 0 { BUS } else { CAR },
            })
            .collect();
        let stops = [
            vec![
                Stop {
                    line_m: 300.0,
                    leave_m: None,
                },
                Stop {
                    line_m: 250.0,
                    leave_m: Some(260.0),
                },
            ],
            Vec::new(),
        ];
        let out = drive(&vehicles, 600.0, &stops);
        let mut waited = 0;
        for step in 0..4_000 {
            for (k, v) in vehicles.iter().enumerate() {
                let here = out[k][step].rem_euclid(600.0);
                let still = out[k][step + 1] - out[k][step] < 1.0e-3;
                let (rear, front) = (here - 0.5 * v.size.0, here + 0.5 * v.size.0);
                assert!(
                    !(still && front > 251.0 && rear < 260.0),
                    "vehicle {k} stands on the crossing at step {step}: {rear}..{front}"
                );
                waited += usize::from(still && front <= 251.0 && front > 240.0);
            }
        }
        assert!(waited > 0);
    }

    #[test]
    fn footprints_overlap_only_when_they_touch() {
        let car = |center, yaw_rad| VehicleBox {
            id: 0,
            center,
            ground_m: 0.0,
            yaw_rad,
            half: (2.25, 0.9, 0.75),
        };
        let a = car((0.0, 0.0), 0.0);
        assert!(!a.overlaps(&car((0.0, 2.0), 0.0)));
        assert!(a.overlaps(&car((0.0, 1.5), 0.0)));
        assert!(a.overlaps(&car((3.0, 0.0), std::f64::consts::FRAC_PI_2)));
        assert!(!a.overlaps(&car((3.3, 0.0), std::f64::consts::FRAC_PI_2)));
    }

    #[test]
    fn a_ray_hits_a_turned_vehicle_on_its_side() {
        let bus = VehicleBox {
            id: 0,
            center: (10.0, 0.0),
            ground_m: 0.0,
            yaw_rad: std::f64::consts::FRAC_PI_2,
            half: (5.5, 1.25, 1.6),
        };
        // Along x at 1 m height: the bus stands across the ray, 2.5 m wide.
        let t = vehicle_range(&[bus], Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        assert!((t - 8.75).abs() < 1e-9, "{t}");
        // Under the body (0.1 m) or over the roof it misses.
        assert!(
            vehicle_range(&[bus], Vec3::new(0.0, 0.0, 0.1), Vec3::new(1.0, 0.0, 0.0)).is_none()
        );
        assert!(
            vehicle_range(&[bus], Vec3::new(0.0, 0.0, 3.5), Vec3::new(1.0, 0.0, 0.0)).is_none()
        );
        // The GNSS box covers the rotated footprint.
        let b = vehicle_boxes(&[bus])[0];
        assert!((b.max_m.x - b.min_m.x - 2.5).abs() < 1e-9);
        assert!((b.max_m.y - b.min_m.y - 11.0).abs() < 1e-9);
    }
}
