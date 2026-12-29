//! The faces of the walls it has seen, to a few millimetres, and where it stands by them.
//!
//! Each piece of a face keeps the place where it was first seen, averaged over its first looks: whatever
//! errors add up on the way, back there it is where it was before.

use crate::sight::solve;
use rne_math::Vec3;
use rne_nav::Pose2d;
use std::collections::BTreeMap;

/// Pieces of a wall are so far apart, in metres.
const APART_M: f64 = 0.1;
/// A point belongs to a piece no further along the wall than this...
const ALONG_M: f64 = 0.15;
/// ...and before or behind it, at the first round and at the last, in metres.
const OFF_M: [f64; 2] = [0.15, 0.05];
/// Cosine between the ways that two pieces of the same face look, at least.
const SAME_WAY: f64 = 0.7;
/// Where a wall runs is told by the points this near, in metres, and by so many at least.
const NEAR_M: f64 = 0.15;
const LEAST_NEAR: usize = 5;
/// A wall's points spread across it no more than this share of how they spread along it.
const FLAT: f64 = 0.1;
/// After so many looks a piece stays where it is.
const LOOKS: f64 = 30.0;
/// So many points are enough to match.
const MOST_POINTS: usize = 400;
/// The fewest points that must be on known walls.
const LEAST_POINTS: usize = 20;
const ROUNDS: usize = 8;
/// How strongly the place and the heading are held to the odometry's, against one point: per square
/// metre, and per square radian.
const HOLD: [f64; 2] = [2.0, 5.0];
/// A point this far off counts half, in metres.
const HALF_M: f64 = 0.02;
/// Where less than this share of the points fits the walls, it may have slipped: then it looks once
/// more, at first counting points this far off half, and takes what fits better.
const FITS: f64 = 0.7;
const SLIPPED_M: f64 = 0.1;
const CELL_M: f64 = 0.25;

type Flat = [f64; 2];

fn minus(a: Flat, b: Flat) -> Flat {
    [a[0] - b[0], a[1] - b[1]]
}

fn dot(a: Flat, b: Flat) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// Things at places, to be found by their place.
#[derive(Default)]
struct Places(BTreeMap<[i32; 2], Vec<usize>>);

impl Places {
    fn cell(at: Flat) -> [i32; 2] {
        at.map(|v| (v / CELL_M).floor() as i32)
    }

    fn add(&mut self, at: Flat, index: usize) {
        self.0.entry(Self::cell(at)).or_default().push(index);
    }

    /// Those less than a cell away, and some more.
    fn near(&self, at: Flat) -> impl Iterator<Item = usize> + '_ {
        let [x, y] = Self::cell(at);
        (-1..=1)
            .flat_map(move |i| (-1..=1).map(move |j| [x + i, y + j]))
            .filter_map(|cell| self.0.get(&cell))
            .flatten()
            .copied()
    }
}

/// A piece of the face of a wall.
struct Piece {
    at: Flat,
    /// The way it faces, of length one.
    faces: Flat,
    looks: f64,
}

/// See the module.
#[derive(Default)]
pub struct Walls {
    pieces: Vec<Piece>,
    places: Places,
}

impl Walls {
    /// The piece of the wall that a point at `at`, seen from `eye`, belongs to, and how far before it the point is.
    fn piece(&self, at: Flat, eye: Flat, off_m: f64) -> Option<(usize, f64)> {
        self.places
            .near(at)
            .filter_map(|index| {
                let piece = &self.pieces[index];
                let way = minus(at, piece.at);
                let off = dot(way, piece.faces);
                let along = (dot(way, way) - off * off).max(0.0);
                let fits = off.abs() < off_m
                    && along < ALONG_M * ALONG_M
                    && dot(minus(eye, at), piece.faces) > 0.0;
                fits.then_some((index, off, along))
            })
            .min_by(|a, b| a.2.total_cmp(&b.2))
            .map(|(index, off, _)| (index, off))
    }

    /// Where it stands if `points`, seen from there, are on the walls; it should be near `guess`.
    /// `None` where it sees too little of the walls that it knows.
    pub fn place(&self, points: &[Vec3], guess: Pose2d) -> Option<Pose2d> {
        let (pose, fits) = self.fit(points, guess, HALF_M)?;
        if fits > FITS {
            return Some(pose);
        }
        let other = self.fit(points, guess, SLIPPED_M);
        let other = other.filter(|(_, other_fits)| *other_fits > fits);
        Some(other.map_or(pose, |(pose, _)| pose))
    }

    /// The same, and the share of the points on known walls that fit them there. A point off by
    /// `first_m` counts half at the first round.
    fn fit(&self, points: &[Vec3], guess: Pose2d, first_m: f64) -> Option<(Pose2d, f64)> {
        let mut pose = guess;
        let stride = points.len().div_ceil(MOST_POINTS).max(1);
        for round in 0..ROUNDS {
            let share = round as f64 / (ROUNDS - 1) as f64;
            let between = |[first, last]: [f64; 2]| first + (last - first) * share;
            let (off_m, half_m) = (between(OFF_M), between([first_m, HALF_M]));
            let (mut a, mut b, mut n) = ([[0.0; 3]; 3], [0.0; 3], 0);
            let eye = [pose.x_m, pose.y_m];
            for point in points.iter().step_by(stride) {
                let at = pose.transform_point(*point);
                let at = [at.x, at.y];
                let Some((index, off)) = self.piece(at, eye, off_m) else {
                    continue;
                };
                let faces = self.pieces[index].faces;
                let way = minus(at, eye);
                let row = [faces[0], faces[1], faces[1] * way[0] - faces[0] * way[1]];
                let weight = 1.0 / (1.0 + (off / half_m).powi(2));
                for i in 0..3 {
                    for j in 0..3 {
                        a[i][j] += weight * row[i] * row[j];
                    }
                    b[i] -= weight * row[i] * off;
                }
                n += 1;
            }
            if n < LEAST_POINTS {
                return None;
            }
            let done = [
                pose.x_m - guess.x_m,
                pose.y_m - guess.y_m,
                pose.yaw_rad - guess.yaw_rad,
            ];
            for (i, hold) in [HOLD[0], HOLD[0], HOLD[1]].into_iter().enumerate() {
                a[i][i] += hold;
                b[i] -= hold * done[i];
            }
            let [x, y, turn] = solve(a, b)?;
            pose = Pose2d::new(pose.x_m + x, pose.y_m + y, pose.yaw_rad + turn);
        }
        let eye = [pose.x_m, pose.y_m];
        let (mut known, mut fits) = (0, 0.0);
        for point in points.iter().step_by(stride) {
            let at = pose.transform_point(*point);
            if let Some((_, off)) = self.piece([at.x, at.y], eye, OFF_M[0]) {
                known += 1;
                fits += 1.0 / (1.0 + (off / HALF_M).powi(2));
            }
        }
        Some((pose, fits / f64::from(known.max(1))))
    }

    /// Takes in `points` seen from `pose`.
    pub fn add(&mut self, points: &[Vec3], pose: Pose2d) {
        let eye = [pose.x_m, pose.y_m];
        let points: Vec<Flat> = points
            .iter()
            .map(|point| pose.transform_point(*point))
            .map(|at| [at.x, at.y])
            .collect();
        let mut places = Places::default();
        for (index, at) in points.iter().enumerate() {
            places.add(*at, index);
        }
        for at in &points {
            if let Some((index, off)) = self.piece(*at, eye, OFF_M[1]) {
                let piece = &mut self.pieces[index];
                if piece.looks < LOOKS {
                    piece.looks += 1.0;
                    let share = off / piece.looks;
                    piece.at[0] += share * piece.faces[0];
                    piece.at[1] += share * piece.faces[1];
                }
                let along = minus(*at, piece.at);
                if dot(along, along) < APART_M * APART_M {
                    continue;
                }
            }
            let Some((middle, faces)) = face(&points, &places, *at, eye) else {
                continue;
            };
            let off = dot(minus(*at, middle), faces);
            let on_it = [at[0] - off * faces[0], at[1] - off * faces[1]];
            let is_known = self.places.near(on_it).any(|index| {
                let piece = &self.pieces[index];
                let way = minus(on_it, piece.at);
                dot(way, way) < APART_M * APART_M && dot(piece.faces, faces) > SAME_WAY
            });
            if !is_known {
                self.places.add(on_it, self.pieces.len());
                self.pieces.push(Piece {
                    at: on_it,
                    faces,
                    looks: LEAST_NEAR as f64,
                });
            }
        }
    }
}

/// The middle of the points around `at`, and the way the wall that they are on faces, if they are on one.
fn face(points: &[Flat], places: &Places, at: Flat, eye: Flat) -> Option<(Flat, Flat)> {
    let near: Vec<Flat> = places
        .near(at)
        .map(|index| points[index])
        .filter(|other| {
            let way = minus(*other, at);
            dot(way, way) < NEAR_M * NEAR_M
        })
        .collect();
    if near.len() < LEAST_NEAR {
        return None;
    }
    let n = near.len() as f64;
    let middle = [0, 1].map(|i| near.iter().map(|at| at[i]).sum::<f64>() / n);
    let (mut xx, mut xy, mut yy) = (0.0, 0.0, 0.0);
    for at in &near {
        let [x, y] = minus(*at, middle);
        xx += x * x / n;
        xy += x * y / n;
        yy += y * y / n;
    }
    let (mean, spread) = (
        0.5 * (xx + yy),
        (0.25 * (xx - yy) * (xx - yy) + xy * xy).sqrt(),
    );
    if spread < 1.0e-9 || (mean - spread) > FLAT * (mean + spread) {
        return None;
    }
    let along = 0.5 * (2.0 * xy).atan2(xx - yy);
    let faces = [-along.sin(), along.cos()];
    let to_eye = dot(minus(eye, middle), faces);
    Some((
        middle,
        if to_eye < 0.0 {
            faces.map(|v| -v)
        } else {
            faces
        },
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rne_locomotion::go2_learning::SplitMix64;
    use std::f64::consts::PI;

    /// What it sees of a room of 8 by 6 metres from `at`, with a thin wall into it, seen from both sides.
    fn seen(at: Pose2d, noise: &mut SplitMix64) -> Vec<Vec3> {
        let eye = [at.x_m, at.y_m];
        let walls: [([f64; 2], [f64; 2]); 6] = [
            ([-4.0, -3.0], [4.0, -3.0]),
            ([4.0, -3.0], [4.0, 3.0]),
            ([4.0, 3.0], [-4.0, 3.0]),
            ([-4.0, 3.0], [-4.0, -3.0]),
            ([0.0, -3.0], [0.0, -0.5]),
            ([0.1, -0.5], [0.1, -3.0]),
        ];
        let nearest = |way: Flat| {
            let hits = walls.iter().filter_map(|(from, to)| {
                let (along, off) = (minus(*to, *from), minus(*from, eye));
                let across = way[0] * along[1] - way[1] * along[0];
                let range = (off[0] * along[1] - off[1] * along[0]) / across;
                let share = (off[0] * way[1] - off[1] * way[0]) / across;
                (range > 0.0 && (0.0..=1.0).contains(&share)).then_some(range)
            });
            hits.fold(f64::INFINITY, f64::min)
        };
        (0..720)
            .map(|i| f64::from(i) * 0.5_f64.to_radians())
            .filter_map(|angle| {
                let way = [(at.yaw_rad + angle).cos(), (at.yaw_rad + angle).sin()];
                let range = nearest(way) + 0.02 * (noise.uniform() - 0.5);
                let point = Vec3::new(range * angle.cos(), range * angle.sin(), 0.0);
                range.is_finite().then_some(point)
            })
            .collect()
    }

    /// The legs' and the gyro's errors on the way do not add up: back where it was it is there again.
    #[test]
    fn it_stays_where_the_walls_say() {
        let mut noise = SplitMix64(3);
        let mut walls = Walls::default();
        let mut believed = Pose2d::new(-2.0, 0.8, 0.0);
        let mut was = believed;
        assert!(walls.place(&seen(was, &mut noise), was).is_none());
        for step in 0..160 {
            let angle = f64::from(step) * PI / 40.0;
            let is = Pose2d::new(
                -2.0 * angle.cos(),
                0.8 + 0.8 * angle.sin(),
                0.6 * angle.sin(),
            );
            let drifts = Pose2d::new(0.01, -0.005, 0.004);
            let guess = believed.compose(was.inverse().compose(is)).compose(drifts);
            let points = seen(is, &mut noise);
            believed = walls.place(&points, guess).unwrap_or(is);
            walls.add(&points, believed);
            let off = is.inverse().compose(believed);
            assert!(off.x_m.hypot(off.y_m) < 0.02, "{step}: {off:?}");
            assert!(off.yaw_rad.abs() < 0.01, "{step}: {off:?}");
            was = is;
        }
        assert!(walls.pieces.len() < 600, "{}", walls.pieces.len());
        // It slipped further than usual.
        let slipped = Pose2d::new(was.x_m + 0.1, was.y_m - 0.08, was.yaw_rad);
        let found = walls.place(&seen(was, &mut noise), slipped).unwrap();
        assert!(
            (found.x_m - was.x_m).hypot(found.y_m - was.y_m) < 0.03,
            "{found:?}"
        );
    }
}
