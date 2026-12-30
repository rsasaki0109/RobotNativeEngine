//! Where the sidewalks, the carriageways and the crossings are.
//!
//! PLATEAU's LOD1 road areas (`tran`) run from building line to building
//! line, sidewalks included, without saying where the carriageway is. They
//! are rasterized at `CELL_M`; the distance of every raster node from the
//! nearest point outside the roads then places the sidewalks: the outer
//! `SIDEWALK_M` of every road at least `WIDE_ROAD_M` wide. Zebra crossings
//! lie where wide roads enter their intersections. The route planner, the
//! people and the vehicles keep to them, and the render draws them.

use crate::plateau::PlateauCity;
use rne_math::Vec3;
use std::collections::VecDeque;

/// A point or direction in the ENU plane.
pub(crate) type Point = (f64, f64);

/// Raster spacing, meters.
pub(crate) const CELL_M: f64 = 0.5;
/// Sidewalk width, meters.
pub(crate) const SIDEWALK_M: f64 = 3.0;
/// Roads narrower than this (building line to building line) have no
/// raised sidewalks, only painted edge lines, meters.
const WIDE_ROAD_M: f64 = 10.0;
/// Half the side of a scramble crossing's middle, and how far its diagonals
/// may reach to the sidewalk, meters.
const SCRAMBLE_HALF_M: f64 = 14.0;
const SCRAMBLE_REACH_M: f64 = 32.0;

/// The rasterized road areas.
#[derive(Debug)]
pub(crate) struct Streets {
    pub(crate) origin: (f64, f64),
    pub(crate) nx: usize,
    pub(crate) ny: usize,
    pub(crate) road: Vec<bool>,
    /// Distance from the nearest point outside the roads, meters.
    distance: Vec<f32>,
    wide: Vec<bool>,
    /// Distance from the nearest intersection, meters.
    from_junction: Vec<f32>,
    /// Distance from the nearest carriageway or crossing, meters.
    from_curb: Vec<f32>,
    /// Where people cross: the zebra crossings and the scramble crossing.
    crossing: Vec<bool>,
    /// The zebra crossings' bars, end to end.
    pub(crate) bars: Vec<(Point, Point)>,
    /// The scramble crossing's corners relative to its centre, if the city
    /// has one.
    pub(crate) scramble_corners: Option<[Point; 4]>,
}

/// What a point of the city's ground is for someone on foot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Surface {
    /// The sidewalk of a wide road.
    Sidewalk,
    /// A zebra or scramble crossing.
    Crossing,
    /// The carriageway of a wide road, intersections included.
    Carriageway,
    /// A road without sidewalks.
    Narrow,
    /// Outside the roads: plazas, passages and forecourts.
    Off,
}

impl Streets {
    /// Rasterizes the city's roads over a rectangle (ENU x0, y0, x1, y1).
    pub(crate) fn new(city: &PlateauCity, bounds: [f64; 4]) -> Self {
        let [x0, y0, x1, y1] = bounds;
        let nx = ((x1 - x0) / CELL_M) as usize + 1;
        let ny = ((y1 - y0) / CELL_M) as usize + 1;
        let road = rasterize(city.roads.iter(), (x0, y0), nx, ny);
        let junction = rasterize(city.junctions.iter().flatten(), (x0, y0), nx, ny);
        let outside_junctions: Vec<bool> = junction.iter().map(|&j| !j).collect();
        let from_junction = distance_outside(&outside_junctions, nx, ny);
        // Close the slivers between neighbouring road polygons.
        let road = erode(&dilate(&road, nx, ny), nx, ny);
        let distance = distance_outside(&road, nx, ny);
        let half_width = (WIDE_ROAD_M / 2.0) as f32;
        let reach = (WIDE_ROAD_M / CELL_M) as usize;
        let wide: Vec<bool> = max_filter(&distance, nx, ny, reach)
            .iter()
            .map(|&d| d >= half_width)
            .collect();
        let up_the_curb: Vec<bool> = (0..nx * ny)
            .map(|k| !(road[k] && wide[k] && f64::from(distance[k]) >= SIDEWALK_M))
            .collect();
        let from_curb = distance_outside(&up_the_curb, nx, ny);
        let mut streets = Self {
            origin: (x0, y0),
            nx,
            ny,
            road,
            distance,
            wide,
            from_junction,
            from_curb,
            crossing: vec![false; nx * ny],
            bars: Vec::new(),
            scramble_corners: None,
        };
        streets.paint_crossings(city, &junction);
        streets
    }

    /// Whether a point is on the carriageway of a wide road.
    fn on_carriageway(&self, q: Point) -> bool {
        self.nearest(q.0, q.1).is_some_and(|(i, j)| {
            let (road, d, wide, _) = self.at(i, j);
            road && wide && d > SIDEWALK_M + 0.5
        })
    }

    /// Lays a zebra crossing across every wide road where it enters an
    /// intersection: 0.45 m bars along the traffic, 0.45 m apart, from 0.5 m
    /// to 4.5 m outside the intersection, over the carriageway only. The
    /// city's scramble crossing is all crossing, with bars on its diagonals.
    fn paint_crossings(&mut self, city: &PlateauCity, junction: &[bool]) {
        let outside = |q: Point| {
            self.on_carriageway(q)
                && self
                    .nearest(q.0, q.1)
                    .is_some_and(|(i, j)| self.at(i, j).3 > 0.0)
        };
        let mut bars = Vec::new();
        let mut zones: Vec<[Vec3; 3]> = Vec::new();
        for polygon in city.junctions.iter() {
            for (a, b, n) in outline(polygon) {
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let length = dx.hypot(dy);
                let t = (dx / length, dy / length);
                let mut s = 0.225;
                while s < length {
                    let c = (a.0 + t.0 * s, a.1 + t.1 * s);
                    let at = |k: f64| (c.0 + n.0 * k, c.1 + n.1 * k);
                    if outside(at(0.5)) && outside(at(2.5)) && outside(at(4.5)) {
                        bars.push((at(0.5), at(4.5)));
                        // The bar and the gap beside it, to the curb.
                        let corner = |k: f64, side: f64| {
                            let q = at(k);
                            Vec3::new(q.0 + t.0 * side, q.1 + t.1 * side, 0.0)
                        };
                        let q = [
                            corner(0.5, -0.9),
                            corner(4.5, -0.9),
                            corner(4.5, 0.9),
                            corner(0.5, 0.9),
                        ];
                        zones.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
                    }
                    s += 0.9;
                }
            }
        }
        let mut crossing = rasterize(zones.iter(), self.origin, self.nx, self.ny);
        if let Some(center) = city.scramble {
            for j in 0..self.ny {
                for i in 0..self.nx {
                    let q = self.node(i, j);
                    let (dx, dy) = ((q.0 - center.0).abs(), (q.1 - center.1).abs());
                    let diagonal = (dx - dy).abs() < 4.5 && dx.hypot(dy) < SCRAMBLE_REACH_M;
                    if dx.max(dy) <= SCRAMBLE_HALF_M || diagonal {
                        crossing[j * self.nx + i] |= junction[j * self.nx + i];
                    }
                }
            }
            let corners = self.corners_around(city, center);
            self.scramble_corners = Some(corners);
            for corner in corners {
                let length = corner.0.hypot(corner.1);
                let t = (corner.0 / length, corner.1 / length);
                // From the middle, where the diagonals meet, to the curb.
                let mut s = 0.45;
                while s < length {
                    let at = |k: f64| (center.0 + t.0 * s - t.1 * k, center.1 + t.1 * s + t.0 * k);
                    let first = t.0 * t.1 > 0.0;
                    if (first || s > 2.6) && self.on_carriageway(at(0.0)) {
                        bars.push((at(-2.0), at(2.0)));
                    }
                    s += 0.9;
                }
            }
        }
        for (k, c) in crossing.iter_mut().enumerate() {
            *c &= self.road[k];
        }
        self.crossing = crossing;
        self.bars = bars;
    }

    /// The four corners of a scramble crossing at `center`, relative to it:
    /// a step onto the sidewalk along each diagonal, or short of a building
    /// that stands on it.
    fn corners_around(&self, city: &PlateauCity, center: Point) -> [Point; 4] {
        let d = std::f64::consts::FRAC_1_SQRT_2;
        [(d, d), (-d, d), (-d, -d), (d, -d)].map(|t| {
            let at = |s: f64| (center.0 + t.0 * s, center.1 + t.1 * s);
            let built = |s: f64| {
                let (x, y) = at(s);
                city.mesh
                    .contains(Vec3::new(x, y, city.ground_m(x, y) + 1.0))
            };
            let mut s = SCRAMBLE_HALF_M;
            while s < SCRAMBLE_REACH_M && !self.on_sidewalk(at(s).0, at(s).1) && !built(s + 4.0) {
                s += 0.5;
            }
            (t.0 * (s + 1.0), t.1 * (s + 1.0))
        })
    }

    /// What a point is for someone on foot.
    pub(crate) fn surface(&self, x: f64, y: f64) -> Surface {
        let Some((i, j)) = self.nearest(x, y) else {
            return Surface::Off;
        };
        match self.at(i, j) {
            (false, ..) => Surface::Off,
            (_, d, true, _) if d < SIDEWALK_M => Surface::Sidewalk,
            _ if self.crossing[j * self.nx + i] => Surface::Crossing,
            (_, _, true, _) => Surface::Carriageway,
            _ => Surface::Narrow,
        }
    }

    /// How far a point is inside the roads, meters (zero outside).
    pub(crate) fn depth_m(&self, x: f64, y: f64) -> f64 {
        self.nearest(x, y).map_or(0.0, |(i, j)| self.at(i, j).1)
    }

    /// How far a point off the carriageways and crossings is from the
    /// nearest, meters (zero on them).
    pub(crate) fn curb_m(&self, x: f64, y: f64) -> f64 {
        self.nearest(x, y).map_or(f64::INFINITY, |(i, j)| {
            f64::from(self.from_curb[j * self.nx + i])
        })
    }

    /// Whether a node is on a road, its distance from outside the roads,
    /// whether the road is wide and its distance from an intersection.
    pub(crate) fn at(&self, i: usize, j: usize) -> (bool, f64, bool, f64) {
        let k = j * self.nx + i;
        (
            self.road[k],
            f64::from(self.distance[k]),
            self.wide[k],
            f64::from(self.from_junction[k]),
        )
    }

    pub(crate) fn node(&self, i: usize, j: usize) -> (f64, f64) {
        (
            self.origin.0 + i as f64 * CELL_M,
            self.origin.1 + j as f64 * CELL_M,
        )
    }

    pub(crate) fn nearest(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let i = ((x - self.origin.0) / CELL_M).round();
        let j = ((y - self.origin.1) / CELL_M).round();
        (i >= 0.0 && j >= 0.0 && (i as usize) < self.nx && (j as usize) < self.ny)
            .then_some((i as usize, j as usize))
    }

    /// Whether a point is on a raised sidewalk.
    pub(crate) fn on_sidewalk(&self, x: f64, y: f64) -> bool {
        self.nearest(x, y).is_some_and(|(i, j)| {
            let (road, d, wide, _) = self.at(i, j);
            road && wide && d < SIDEWALK_M
        })
    }
}

/// Marks the raster nodes inside the triangles.
fn rasterize<'a>(
    triangles: impl Iterator<Item = &'a [Vec3; 3]>,
    (x0, y0): (f64, f64),
    nx: usize,
    ny: usize,
) -> Vec<bool> {
    let mut inside = vec![false; nx * ny];
    for &[a, b, c] in triangles {
        let lo = |v: f64, o: f64| ((v - o) / CELL_M).floor().max(0.0) as usize;
        let (i0, i1) = (
            lo(a.x.min(b.x).min(c.x), x0),
            (lo(a.x.max(b.x).max(c.x), x0) + 2).min(nx),
        );
        let (j0, j1) = (
            lo(a.y.min(b.y).min(c.y), y0),
            (lo(a.y.max(b.y).max(c.y), y0) + 2).min(ny),
        );
        let edge =
            |p: Vec3, q: Vec3, x: f64, y: f64| (q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x);
        for j in j0..j1 {
            for i in i0..i1 {
                let (x, y) = (x0 + i as f64 * CELL_M, y0 + j as f64 * CELL_M);
                let (u, v, w) = (edge(a, b, x, y), edge(b, c, x, y), edge(c, a, x, y));
                if (u >= 0.0 && v >= 0.0 && w >= 0.0) || (u <= 0.0 && v <= 0.0 && w <= 0.0) {
                    inside[j * nx + i] = true;
                }
            }
        }
    }
    inside
}

/// The outline edges of a polygon's triangles, each with the outward
/// normal (ENU, unit).
fn outline(triangles: &[[Vec3; 3]]) -> Vec<(Point, Point, Point)> {
    let key = |v: Vec3| ((v.x * 1000.0).round() as i64, (v.y * 1000.0).round() as i64);
    let mut count = std::collections::HashMap::new();
    for t in triangles {
        for k in 0..3 {
            let (a, b) = (key(t[k]), key(t[(k + 1) % 3]));
            *count
                .entry(if a < b { (a, b) } else { (b, a) })
                .or_insert(0) += 1;
        }
    }
    let mut edges = Vec::new();
    for t in triangles {
        for k in 0..3 {
            let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
            let (ka, kb) = (key(a), key(b));
            if count[&if ka < kb { (ka, kb) } else { (kb, ka) }] != 1 {
                continue;
            }
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let length = dx.hypot(dy);
            if length < 1.0e-3 {
                continue;
            }
            let mut n = (-dy / length, dx / length);
            if n.0 * (c.x - a.x) + n.1 * (c.y - a.y) > 0.0 {
                n = (-n.0, -n.1);
            }
            edges.push(((a.x, a.y), (b.x, b.y), n));
        }
    }
    edges
}

fn dilate(mask: &[bool], nx: usize, ny: usize) -> Vec<bool> {
    let mut out = mask.to_vec();
    for j in 0..ny {
        for i in 0..nx {
            if mask[j * nx + i] {
                continue;
            }
            out[j * nx + i] = [(-1, 0), (1, 0), (0, -1), (0, 1)].iter().any(|&(di, dj)| {
                let (a, b) = (i as i64 + di, j as i64 + dj);
                a >= 0
                    && b >= 0
                    && (a as usize) < nx
                    && (b as usize) < ny
                    && mask[b as usize * nx + a as usize]
            });
        }
    }
    out
}

fn erode(mask: &[bool], nx: usize, ny: usize) -> Vec<bool> {
    let inverted: Vec<bool> = mask.iter().map(|&m| !m).collect();
    dilate(&inverted, nx, ny).iter().map(|&m| !m).collect()
}

/// Euclidean distance of every road node from the nearest point outside
/// the roads (half a cell nearer than the nearest node outside), meters;
/// zero outside.
fn distance_outside(road: &[bool], nx: usize, ny: usize) -> Vec<f32> {
    const FAR: f32 = 1.0e9;
    let mut grid: Vec<f32> = road.iter().map(|&r| if r { FAR } else { 0.0 }).collect();
    let mut line = vec![0.0_f32; nx.max(ny)];
    let mut out = vec![0.0_f32; nx.max(ny)];
    for j in 0..ny {
        line[..nx].copy_from_slice(&grid[j * nx..(j + 1) * nx]);
        squared_distance_1d(&line[..nx], &mut out[..nx]);
        grid[j * nx..(j + 1) * nx].copy_from_slice(&out[..nx]);
    }
    for i in 0..nx {
        for j in 0..ny {
            line[j] = grid[j * nx + i];
        }
        squared_distance_1d(&line[..ny], &mut out[..ny]);
        for j in 0..ny {
            grid[j * nx + i] = out[j];
        }
    }
    grid.iter()
        .map(|&s| ((s.sqrt() - 0.5) * CELL_M as f32).max(0.0))
        .collect()
}

/// Felzenszwalb and Huttenlocher's lower envelope of parabolas: `out[q]`
/// is the minimum over p of `(q - p)^2 + f[p]`.
fn squared_distance_1d(f: &[f32], out: &mut [f32]) {
    let n = f.len();
    let f: Vec<f64> = f.iter().map(|&v| f64::from(v)).collect();
    let mut v = vec![0_usize; n];
    let mut z = vec![0.0_f64; n + 1];
    let mut k = 0;
    z[0] = f64::NEG_INFINITY;
    z[1] = f64::INFINITY;
    let meet = |q: usize, p: usize| {
        ((f[q] + (q * q) as f64) - (f[p] + (p * p) as f64)) / (2.0 * (q as f64 - p as f64))
    };
    for q in 1..n {
        let mut s = meet(q, v[k]);
        while s <= z[k] {
            k -= 1;
            s = meet(q, v[k]);
        }
        k += 1;
        v[k] = q;
        z[k] = s;
        z[k + 1] = f64::INFINITY;
    }
    k = 0;
    for (q, o) in out.iter_mut().enumerate() {
        while z[k + 1] < q as f64 {
            k += 1;
        }
        let d = q as f64 - v[k] as f64;
        *o = (d * d + f[v[k]]) as f32;
    }
}

/// The maximum over a square of `reach` nodes either side.
fn max_filter(values: &[f32], nx: usize, ny: usize, reach: usize) -> Vec<f32> {
    let run = |get: &dyn Fn(usize) -> f32, n: usize, put: &mut dyn FnMut(usize, f32)| {
        let mut window: VecDeque<usize> = VecDeque::new();
        let mut next = 0;
        for q in 0..n {
            while next < n && next <= q + reach {
                while window.back().is_some_and(|&b| get(b) <= get(next)) {
                    window.pop_back();
                }
                window.push_back(next);
                next += 1;
            }
            while window.front().is_some_and(|&f| f + reach < q) {
                window.pop_front();
            }
            put(q, window.front().map_or(0.0, |&f| get(f)));
        }
    };
    let mut rows = vec![0.0_f32; nx * ny];
    for j in 0..ny {
        run(&|i| values[j * nx + i], nx, &mut |i, v| {
            rows[j * nx + i] = v
        });
    }
    let mut out = vec![0.0_f32; nx * ny];
    for i in 0..nx {
        run(&|j| rows[j * nx + i], ny, &mut |j, v| out[j * nx + i] = v);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_transform_is_euclidean() {
        // A 9 x 9 road with one node outside it at its centre.
        let (nx, ny) = (9, 9);
        let mut road = vec![true; nx * ny];
        road[4 * nx + 4] = false;
        let d = distance_outside(&road, nx, ny);
        let expect = |i: usize, j: usize| {
            let r = ((i as f64 - 4.0).powi(2) + (j as f64 - 4.0).powi(2)).sqrt();
            ((r - 0.5) * CELL_M).max(0.0)
        };
        for j in 0..ny {
            for i in 0..nx {
                assert!((f64::from(d[j * nx + i]) - expect(i, j)).abs() < 1.0e-5);
            }
        }
    }

    #[test]
    fn outline_skips_shared_edges_and_points_outward() {
        // A unit square from two triangles: four outline edges.
        let v = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let square = [
            [v(0.0, 0.0), v(1.0, 0.0), v(1.0, 1.0)],
            [v(0.0, 0.0), v(1.0, 1.0), v(0.0, 1.0)],
        ];
        let edges = outline(&square);
        assert_eq!(edges.len(), 4);
        for (a, b, n) in edges {
            let mid = ((a.0 + b.0) * 0.5, (a.1 + b.1) * 0.5);
            // Outward: away from the centre.
            assert!(n.0 * (mid.0 - 0.5) + n.1 * (mid.1 - 0.5) > 0.0);
        }
    }

    #[test]
    fn max_filter_spreads_a_peak() {
        let (nx, ny) = (7, 5);
        let mut values = vec![0.0; nx * ny];
        values[2 * nx + 3] = 1.0;
        let out = max_filter(&values, nx, ny, 1);
        for j in 0..ny {
            for i in 0..nx {
                let inside = (2..=4).contains(&i) && (1..=3).contains(&j);
                assert_eq!(out[j * nx + i], if inside { 1.0 } else { 0.0 });
            }
        }
    }
}
