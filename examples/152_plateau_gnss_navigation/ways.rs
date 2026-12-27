//! Where everyone goes in a city with road areas: the robot and the people
//! on the sidewalks and over the crossings, the vehicles on the
//! carriageways, and the crossings where the robot waits for the walk
//! signal and the vehicles stop.

use crate::crowd::WALK_PHASE_S;
use crate::nav::{distance_to_route, route_is_free, simplify, PlanGrid};
use crate::plateau::PlateauCity;
use crate::roads::{Point, Streets, Surface};
use rne_math::Vec3;
use std::collections::HashSet;

/// Planning cell, meters: a sidewalk is six of them wide.
const CELL_M: f64 = 0.5;
/// How far around the waypoints the roads are rasterized, meters.
const MARGIN_M: f64 = 200.0;
/// A metre on the carriageway costs as much as this many on a sidewalk, so
/// the robot walks this far around to a crossing.
const CARRIAGEWAY_COST: f64 = 20.0;
/// How far from the curb the robot walks where the pavement is that wide,
/// meters: PLATEAU's roads often end 3 m from the curb while the pavement
/// goes on to the buildings.
const INWARD_M: f64 = 3.5;
/// How far from the way chosen on PLATEAU's roads it may move inward, meters.
const INWARD_REACH_M: f64 = 6.0;
/// Vehicle lanes on either side of the carriageway's middle, meters.
const LANE_M: f64 = 2.2;
/// The second lane from the middle, meters.
const OUTER_LANE_M: f64 = 5.2;
/// How far from a wall anyone walks, meters.
const WALL_M: f64 = 1.2;
/// The robot's pace over a crossing for judging whether the walk phase
/// lasts, m/s.
const CROSSING_PACE_M_S: f64 = 1.0;

/// A line with the distance along it.
#[derive(Clone, Debug)]
pub(crate) struct Line {
    pub(crate) points: Vec<Point>,
    /// Distance along the line at each point, meters.
    pub(crate) at_m: Vec<f64>,
}

impl Line {
    pub(crate) fn new(points: Vec<Point>) -> Self {
        let mut at_m = vec![0.0];
        for pair in points.windows(2) {
            let length = (pair[1].0 - pair[0].0).hypot(pair[1].1 - pair[0].1);
            at_m.push(at_m[at_m.len() - 1] + length);
        }
        Self { points, at_m }
    }

    pub(crate) fn length_m(&self) -> f64 {
        self.at_m[self.at_m.len() - 1]
    }

    /// The point `s_m` along the line and `lateral_m` to its left, and the
    /// heading there.
    pub(crate) fn beside(&self, s_m: f64, lateral_m: f64) -> (f64, f64, f64) {
        let leg = self
            .at_m
            .partition_point(|&c| c <= s_m)
            .clamp(1, self.points.len() - 1);
        let (a, b) = (self.points[leg - 1], self.points[leg]);
        let length = (b.0 - a.0).hypot(b.1 - a.1).max(1.0e-9);
        let f = ((s_m - self.at_m[leg - 1]) / length).clamp(0.0, 1.0);
        let (dx, dy) = ((b.0 - a.0) / length, (b.1 - a.1) / length);
        (
            a.0 + f * (b.0 - a.0) - dy * lateral_m,
            a.1 + f * (b.1 - a.1) + dx * lateral_m,
            dy.atan2(dx),
        )
    }
}

/// A sidewalk people walk: a line and, every metre along it, how far to its
/// left and right there is room (`None` on a crossing).
#[derive(Clone, Debug)]
pub(crate) struct Walk {
    pub(crate) line: Line,
    pub(crate) room: Vec<Option<(f64, f64)>>,
}

/// Where the robot's route crosses the vehicles' way.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Signal {
    /// The stretch of the route on the carriageway, meters along it.
    pub(crate) route_m: (f64, f64),
}

impl Signal {
    /// Whether the robot may step onto the crossing `into_s` into the signal
    /// cycle: people walk, the vehicles have come to a stop, and there is
    /// time to reach the other side (or, on a crossing longer than the
    /// phase, all of it).
    pub(crate) fn walk(&self, into_s: f64) -> bool {
        let needs_s = (self.route_m.1 - self.route_m.0) / CROSSING_PACE_M_S;
        into_s >= 4.0 && into_s <= (WALK_PHASE_S - needs_s).max(8.0)
    }
}

/// How near a crossing's line a lane's middle has to come for its vehicles
/// to be in the way there: half a bus, the robot and some room.
const CROSSING_REACH_M: f64 = 3.0;
/// The room a vehicle needs to wait between two crossings: a bus and a gap.
const WAITING_ROOM_M: f64 = 15.0;

/// Everyone's way through a city.
#[derive(Debug)]
pub(crate) struct Ways {
    streets: Streets,
    scramble: Option<Point>,
    /// The robot's route.
    pub(crate) route: Vec<Point>,
    /// The sidewalks the crowd walks: the robot's, and one that keeps off it
    /// (mostly the other side of the street).
    pub(crate) walks: Vec<Walk>,
    /// The middle of the carriageway along the same streets.
    pub(crate) drive: Line,
    /// How far right of `drive` the oncoming lane is, every metre along it.
    oncoming_m: Vec<f64>,
    pub(crate) signals: Vec<Signal>,
    /// The route without the stretches at the signals.
    unsignalled: Vec<Vec<Point>>,
}

impl Ways {
    /// Plans everyone's way through the waypoints, or `None` in a city
    /// without intersections (the synthetic suburb).
    pub(crate) fn plan(city: &PlateauCity, waypoints: &[Point]) -> Option<Self> {
        if city.junctions.is_empty() {
            return None;
        }
        // Each cell by its centre. A thin or leaky solid slips between those (one
        // in Shinjuku Central Park stood on the route, and the robot stopped
        // before it for good): then again, by nine points a cell.
        let ways = Self::plan_on(city, waypoints, 1);
        let solid = |x: f64, y: f64| {
            let z = city.ground_m(x, y) + crate::nav::LIDAR_HEIGHT_M;
            city.mesh.contains(Vec3::new(x, y, z))
        };
        Some(if route_is_free(&ways.route, solid) {
            ways
        } else {
            Self::plan_on(city, waypoints, 3)
        })
    }

    /// [`Self::plan`] on a grid that looks for walls at `samples`² points a cell.
    fn plan_on(city: &PlateauCity, waypoints: &[Point], samples: usize) -> Self {
        let (mut lo, mut hi) = (waypoints[0], waypoints[0]);
        for w in waypoints {
            lo = (lo.0.min(w.0), lo.1.min(w.1));
            hi = (hi.0.max(w.0), hi.1.max(w.1));
        }
        let bounds = [
            lo.0 - MARGIN_M,
            lo.1 - MARGIN_M,
            hi.0 + MARGIN_M,
            hi.1 + MARGIN_M,
        ];
        let streets = Streets::new(city, bounds);
        let grid = PlanGrid::new(city, waypoints, CELL_M, samples);
        let on_foot = |q: Point, clearance: f64| {
            clearance >= WALL_M + 0.3
                && matches!(
                    streets.surface(q.0, q.1),
                    Surface::Sidewalk | Surface::Crossing | Surface::Off
                )
        };
        let foot_cost = |q: Point, clearance: f64| {
            if clearance < WALL_M {
                return None;
            }
            let ground = match streets.surface(q.0, q.1) {
                // Not along the curb, where the poles stand.
                Surface::Sidewalk => 1.0 + (streets.depth_m(q.0, q.1) - 1.8).max(0.0),
                Surface::Crossing | Surface::Narrow => 1.3,
                Surface::Off => 1.5,
                Surface::Carriageway => CARRIAGEWAY_COST,
            };
            Some(ground + 1.5 * (1.8 - clearance).max(0.0))
        };
        // Which streets and crossings first, on PLATEAU's roads; then where
        // on their pavements.
        let streetwise = through(waypoints, 0.45, |ends| grid.leg(ends, &on_foot, &foot_cost));
        let along = near(&streetwise, INWARD_REACH_M);
        let route = through(waypoints, 0.6, |ends| {
            grid.leg(ends, &on_foot, &|q, clearance| {
                if clearance < WALL_M {
                    return None;
                }
                let ground = match streets.surface(q.0, q.1) {
                    Surface::Sidewalk | Surface::Off => 1.0 + curb_cost(streets.curb_m(q.0, q.1)),
                    Surface::Crossing | Surface::Narrow => 1.3,
                    Surface::Carriageway => CARRIAGEWAY_COST,
                };
                let astray = if along.contains(&key(q)) { 0.0 } else { 6.0 };
                Some(ground + astray + 1.5 * (1.6 - clearance).max(0.0))
            })
        });
        // The crowd's other sidewalk: the same way, but off the robot's.
        let mut taken = near(&streetwise, 4.0);
        taken.extend(near(&route, 4.0));
        let other = through(waypoints, 0.45, |ends| {
            grid.leg(ends, &on_foot, &|q, c| {
                foot_cost(q, c).map(|v| v + if taken.contains(&key(q)) { 6.0 } else { 0.0 })
            })
        });
        // The vehicles: along the middle.
        let drive = through(waypoints, 0.5, |ends| {
            grid.leg(
                ends,
                &|q, _| {
                    streets.surface(q.0, q.1) == Surface::Carriageway
                        && streets.depth_m(q.0, q.1) >= 4.5
                },
                &|q, c| {
                    let depth = streets.depth_m(q.0, q.1);
                    // Under a building over the road, if need be.
                    let off = if depth > 0.0 { 0.0 } else { 40.0 };
                    (c >= 1.0).then(|| 1.0 + 1.5 * (8.0 - depth).max(0.0) + off)
                },
            )
        });
        let drive = Line::new(rounded(&rounded(&drive)));
        let oncoming_m = oncoming(&drive);
        let line = Line::new(route.clone());
        let signals = signals(&streets, &line, &drive);
        let walks = [route.clone(), other]
            .into_iter()
            .map(|points| walk(city, &streets, Line::new(points)))
            .collect();
        Self {
            streets,
            scramble: city.scramble,
            route,
            walks,
            drive,
            oncoming_m,
            unsignalled: unsignalled(&line, &signals),
            signals,
        }
    }

    pub(crate) fn surface(&self, q: Point) -> Surface {
        self.streets.surface(q.0, q.1)
    }

    /// The scramble crossing's corners relative to the route's start, if the
    /// city has one there.
    pub(crate) fn scramble_corners(&self) -> Option<[Point; 4]> {
        let corners = self.streets.scramble_corners?;
        self.scramble
            .map(|c| corners.map(|q| (c.0 + q.0 - self.route[0].0, c.1 + q.1 - self.route[0].1)))
    }

    /// Where a pole stands along a ray from `from` toward a facade `h_m`
    /// away: at the curb of the first sidewalk (`first`) or the last one.
    pub(crate) fn curb(&self, from: Point, dir: Point, h_m: f64, first: bool) -> Option<Point> {
        let steps = (h_m / 0.25) as usize;
        let at = |k: usize| {
            let s = 0.25 * k as f64;
            (from.0 + dir.0 * s, from.1 + dir.1 * s)
        };
        let curb = |q: &Point| {
            self.surface(*q) == Surface::Sidewalk
                && (2.3..2.9).contains(&self.streets.depth_m(q.0, q.1))
        };
        if first {
            (0..=steps).map(at).find(curb)
        } else {
            (0..=steps).rev().map(at).find(curb)
        }
    }

    /// Whether street furniture may stand at a point: off the carriageway
    /// and the crossings, and out of the robot's way.
    pub(crate) fn may_stand(&self, q: Point) -> bool {
        !matches!(self.surface(q), Surface::Carriageway | Surface::Crossing)
            && distance_to_route(&self.route, q.0, q.1) >= 1.1
    }

    /// Whether a vehicle's footprint point is on the carriageway (it may
    /// cut a corner of the sidewalk by a metre when turning).
    pub(crate) fn drivable(&self, q: Point) -> bool {
        self.streets.depth_m(q.0, q.1) > 2.0
    }

    /// The stretches of a vehicles' lane that the robot's crossings take, in
    /// meters travelled along the lane, with those too close together for a
    /// vehicle to wait between them joined.
    pub(crate) fn crossings(&self, lane: usize) -> Vec<(f64, f64)> {
        let route = &self.walks[0].line;
        let taken: Vec<Point> = self
            .signals
            .iter()
            .flat_map(|signal| {
                let (from, to) = signal.route_m;
                (0..=((to - from) / 0.5) as usize).map(move |k| from + 0.5 * k as f64)
            })
            .map(|s| {
                let (x, y, _) = route.beside(s, 0.0);
                (x, y)
            })
            .collect();
        let total = self.drive.length_m();
        let mut out: Vec<(f64, f64)> = Vec::new();
        for k in 0..=(total / 0.5) as usize {
            let travelled = 0.5 * k as f64;
            let s = if lane == 0 {
                travelled
            } else {
                total - travelled
            };
            let (x, y, _) = self.lane(lane, s);
            if !taken
                .iter()
                .any(|q| (q.0 - x).hypot(q.1 - y) < CROSSING_REACH_M)
            {
                continue;
            }
            match out.last_mut() {
                Some(last) if travelled - last.1 < WAITING_ROOM_M => last.1 = travelled,
                _ => out.push((travelled, travelled)),
            }
        }
        out
    }

    /// Distance from a point to the robot's route where no signal keeps the
    /// vehicles off it.
    pub(crate) fn unsignalled_m(&self, q: Point) -> f64 {
        self.unsignalled
            .iter()
            .map(|piece| distance_to_route(piece, q.0, q.1))
            .fold(f64::INFINITY, f64::min)
    }

    /// Where a vehicle `s_m` along the way is, driving along it (lane 0) or
    /// toward it (lane 1), both on the left, and the way's heading there.
    pub(crate) fn lane(&self, lane: usize, s_m: f64) -> (f64, f64, f64) {
        let lateral = if lane == 0 {
            LANE_M
        } else {
            let k = (s_m.max(0.0) as usize).min(self.oncoming_m.len() - 1);
            -self.oncoming_m[k]
        };
        self.drive.beside(s_m, lateral)
    }

    /// What share of the robot's way on pavements keeps 1.5 m from the curb,
    /// percent, for the report.
    pub(crate) fn off_the_curb(&self) -> f64 {
        let line = &self.walks[0].line;
        let curbs: Vec<f64> = (0..line.length_m() as usize)
            .map(|k| line.beside(k as f64, 0.0))
            .filter(|&(x, y, _)| matches!(self.surface((x, y)), Surface::Sidewalk | Surface::Off))
            .map(|(x, y, _)| self.streets.curb_m(x, y))
            .collect();
        let off = curbs.iter().filter(|&&m| m >= 1.5).count();
        100.0 * off as f64 / curbs.len().max(1) as f64
    }

    /// What share of the route is on each surface, for the report.
    pub(crate) fn shares(&self) -> [(&'static str, f64); 5] {
        let line = &self.walks[0].line;
        let n = line.length_m() as usize;
        let mut count = [0_usize; 5];
        for k in 0..n {
            let (x, y, _) = line.beside(k as f64, 0.0);
            count[self.surface((x, y)) as usize] += 1;
        }
        let share = |k: usize| 100.0 * count[k] as f64 / n.max(1) as f64;
        [
            ("sidewalk", share(0)),
            ("crossings", share(1)),
            ("carriageway", share(2)),
            ("roads without sidewalks", share(3)),
            ("pavements and plazas off the road areas", share(4)),
        ]
    }
}

/// Joins the legs between consecutive waypoints into one simplified line.
fn through(
    waypoints: &[Point],
    tolerance_m: f64,
    leg: impl Fn((Point, Point)) -> Vec<Point>,
) -> Vec<Point> {
    let mut out: Vec<Point> = Vec::new();
    for pair in waypoints.windows(2) {
        for p in simplify(&leg((pair[0], pair[1])), tolerance_m) {
            if out.last() != Some(&p) {
                out.push(p);
            }
        }
    }
    out
}

/// What a metre `curb_m` from the curb costs on top: not along it, where the
/// poles stand, and further in where there is room.
fn curb_cost(curb_m: f64) -> f64 {
    2.0 * (1.2 - curb_m).max(0.0) + 0.3 * (INWARD_M - curb_m).max(0.0)
}

/// A point's metre square.
fn key((x, y): Point) -> (i64, i64) {
    (x.floor() as i64, y.floor() as i64)
}

/// The metre squares within `reach_m` of a line.
fn near(points: &[Point], reach_m: f64) -> HashSet<(i64, i64)> {
    let line = Line::new(points.to_vec());
    let reach = reach_m as i64;
    let mut out = HashSet::new();
    for k in 0..=line.length_m() as usize {
        let (x, y, _) = line.beside(k as f64, 0.0);
        let (i, j) = key((x, y));
        for dj in -reach..=reach {
            for di in -reach..=reach {
                if di * di + dj * dj <= reach * reach {
                    out.insert((i + di, j + dj));
                }
            }
        }
    }
    out
}

/// Cuts a line's corners, by a quarter of each side and 6 m at most.
fn rounded(points: &[Point]) -> Vec<Point> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut out = vec![points[0]];
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let length = (b.0 - a.0).hypot(b.1 - a.1).max(1.0e-9);
        let f = (6.0 / length).min(0.25);
        let at = |f: f64| (a.0 + f * (b.0 - a.0), a.1 + f * (b.1 - a.1));
        out.extend([at(f), at(1.0 - f)]);
    }
    out.push(points[points.len() - 1]);
    out
}

/// How far right of the vehicles' way the oncoming lane is, every metre:
/// where the way comes back along the same street, its own other leg drives
/// in the first lane, so the oncoming vehicles take the second.
fn oncoming(drive: &Line) -> Vec<f64> {
    let n = drive.length_m() as usize + 1;
    let at: Vec<(f64, f64, f64)> = (0..n).map(|k| drive.beside(k as f64, 0.0)).collect();
    let doubled: Vec<bool> = (0..n)
        .map(|k| {
            at.iter().enumerate().any(|(j, q)| {
                j.abs_diff(k) > 30
                    && (q.0 - at[k].0).hypot(q.1 - at[k].1) < 5.0
                    && (q.2 - at[k].2).cos() < -0.7
            })
        })
        .collect();
    // Change lanes over 30 m.
    (0..n)
        .map(|k| {
            let around = &doubled[k.saturating_sub(15)..(k + 16).min(n)];
            let share = around.iter().filter(|&&d| d).count() as f64 / around.len() as f64;
            LANE_M + share * (OUTER_LANE_M - LANE_M)
        })
        .collect()
}

/// Where the route crosses the vehicles' way on a carriageway.
fn signals(streets: &Streets, route: &Line, drive: &Line) -> Vec<Signal> {
    let on_road = |s: f64| {
        let (x, y, _) = route.beside(s, 0.0);
        matches!(
            streets.surface(x, y),
            Surface::Crossing | Surface::Carriageway
        )
    };
    let mut out: Vec<Signal> = Vec::new();
    for (i, r) in route.points.windows(2).enumerate() {
        for d in drive.points.windows(2) {
            let Some(f) = meet((r[0], r[1]), (d[0], d[1])) else {
                continue;
            };
            let s = route.at_m[i] + f * (route.at_m[i + 1] - route.at_m[i]);
            if !on_road(s) {
                continue;
            }
            let (mut from, mut to) = (s, s);
            while from > 0.0 && on_road(from) {
                from -= 0.25;
            }
            while to < route.length_m() && on_road(to) {
                to += 0.25;
            }
            out.push(Signal {
                route_m: (from.max(0.0), to.min(route.length_m())),
            });
        }
    }
    out.sort_by(|a, b| a.route_m.0.total_cmp(&b.route_m.0));
    out
}

/// The pieces of a route between its signalled crossings.
fn unsignalled(route: &Line, signals: &[Signal]) -> Vec<Vec<Point>> {
    let mut pieces = Vec::new();
    let mut from = 0.0;
    let ends = signals
        .iter()
        .map(|signal| signal.route_m)
        .chain([(route.length_m(), f64::INFINITY)]);
    for (to, next) in ends {
        if to - from > 0.5 {
            let point = |s: f64| {
                let (x, y, _) = route.beside(s, 0.0);
                (x, y)
            };
            let mut piece = vec![point(from)];
            piece.extend(
                route
                    .points
                    .iter()
                    .zip(&route.at_m)
                    .filter(|(_, at)| (from..to).contains(*at))
                    .map(|(q, _)| *q),
            );
            piece.push(point(to));
            pieces.push(piece);
        }
        from = next.max(from);
    }
    pieces
}

/// Where two segments meet, as a fraction along the first.
fn meet((a, b): (Point, Point), (c, d): (Point, Point)) -> Option<f64> {
    let (r, s) = ((b.0 - a.0, b.1 - a.1), (d.0 - c.0, d.1 - c.1));
    let cross = r.0 * s.1 - r.1 * s.0;
    if cross.abs() < 1.0e-9 {
        return None;
    }
    let q = (c.0 - a.0, c.1 - a.1);
    let f = (q.0 * s.1 - q.1 * s.0) / cross;
    let g = (q.0 * r.1 - q.1 * r.0) / cross;
    ((0.0..=1.0).contains(&f) && (0.0..=1.0).contains(&g)).then_some(f)
}

/// How much room people have on either side of a line.
fn walk(city: &PlateauCity, streets: &Streets, line: Line) -> Walk {
    const REACH_M: f64 = 3.0;
    let open = |x: f64, y: f64| {
        !matches!(
            streets.surface(x, y),
            Surface::Crossing | Surface::Carriageway
        ) && !city
            .mesh
            .contains(Vec3::new(x, y, city.ground_m(x, y) + 1.0))
    };
    let side = |s: f64, sign: f64| {
        let mut room = 0.0;
        while room < REACH_M {
            let (x, y, _) = line.beside(s, sign * (room + 0.25));
            if !open(x, y) {
                break;
            }
            room += 0.25;
        }
        // Shoulders.
        (room - 0.3_f64).max(0.0)
    };
    let raw: Vec<Option<(f64, f64)>> = (0..=line.length_m() as usize)
        .map(|k| {
            let s = k as f64;
            let (x, y, _) = line.beside(s, 0.0);
            open(x, y).then(|| (side(s, 1.0), side(s, -1.0)))
        })
        .collect();
    // The least room within 2 m, so that nobody clips a corner.
    let room = (0..raw.len())
        .map(|k| {
            raw[k]?;
            let around = &raw[k.saturating_sub(2)..(k + 3).min(raw.len())];
            Some(
                around
                    .iter()
                    .flatten()
                    .fold((REACH_M, REACH_M), |a, r| (a.0.min(r.0), a.1.min(r.1))),
            )
        })
        .collect();
    Walk { line, room }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn segments_meet_where_they_cross() {
        let r = ((0.0, 0.0), (10.0, 0.0));
        let f = meet(r, ((4.0, -1.0), (4.0, 3.0))).expect("crossing");
        assert!((f - 0.4).abs() < 1e-12);
        assert!(meet(r, ((4.0, 1.0), (4.0, 3.0))).is_none());
        assert!(meet(r, ((0.0, 1.0), (10.0, 1.0))).is_none());
    }

    #[test]
    fn the_robot_steps_out_only_when_the_walk_phase_lasts() {
        let short = Signal {
            route_m: (100.0, 112.0),
        };
        assert!(!short.walk(1.0));
        assert!(short.walk(10.0));
        assert!(short.walk(WALK_PHASE_S - 13.0));
        assert!(!short.walk(WALK_PHASE_S - 11.0));
        assert!(!short.walk(WALK_PHASE_S + 20.0));
        // A crossing longer than the phase: at its start only.
        let long = Signal {
            route_m: (0.0, 80.0),
        };
        assert!(long.walk(5.0) && !long.walk(12.0));
    }

    #[test]
    fn oncoming_vehicles_take_the_second_lane_where_the_way_comes_back() {
        // Out and back along one street, then round a block.
        let line = Line::new(vec![
            (0.0, 0.0),
            (200.0, 0.0),
            (200.0, 200.0),
            (200.0, 0.0),
            (0.0, 100.0),
        ]);
        let lanes = oncoming(&line);
        assert!((lanes[100] - LANE_M).abs() < 1e-9);
        assert!((lanes[300] - OUTER_LANE_M).abs() < 1e-9);
        assert!((lanes[500] - OUTER_LANE_M).abs() < 1e-9);
    }

    #[test]
    fn the_route_between_the_signals_leaves_the_crossings_out() {
        let route = Line::new(vec![(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)]);
        let pieces = unsignalled(
            &route,
            &[
                Signal {
                    route_m: (0.0, 10.0),
                },
                Signal {
                    route_m: (40.0, 60.0),
                },
            ],
        );
        assert_eq!(
            pieces,
            vec![
                vec![(10.0, 0.0), (40.0, 0.0)],
                vec![(60.0, 0.0), (100.0, 0.0)]
            ]
        );
    }

    #[test]
    fn the_robot_walks_further_in_where_the_pavement_is_wide() {
        assert!(curb_cost(0.5) > curb_cost(1.5) + 1.0);
        assert!(curb_cost(1.5) > curb_cost(3.0));
        assert_eq!(curb_cost(INWARD_M), curb_cost(10.0));
        // Never worth stepping onto the carriageway.
        assert!(1.0 + curb_cost(0.0) < CARRIAGEWAY_COST);
    }

    #[test]
    fn rounding_keeps_the_ends_and_cuts_the_corner() {
        let line = rounded(&[(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]);
        assert_eq!(line[0], (0.0, 0.0));
        assert_eq!(line[line.len() - 1], (100.0, 100.0));
        assert!(line.contains(&(94.0, 0.0)) && line.contains(&(100.0, 6.0)));
        assert!(!line.contains(&(100.0, 0.0)));
    }
}
