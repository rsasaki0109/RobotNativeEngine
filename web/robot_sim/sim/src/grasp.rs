//! Grasping what the robot has no model of: its shape measured from the hand camera's points, and
//! the ways to take it, from above or from the side.
//!
//! The points give the surface it stands on, what stands up from that around the place looked at,
//! and the smallest box around the part that the fingers would reach. No colour is used, and
//! nothing about the thing is known beforehand.

use crate::robot::MAX_GAP_M;
use crate::sensors::Depth;

/// What the hand camera measured of one thing standing by itself, base frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shape {
    /// The middle of its upper part, seen from above.
    pub centre: [f32; 2],
    /// Its top, and the surface it stands on.
    pub top: f32,
    pub support: f32,
    /// Its upper part's narrow and long side, and the direction across the narrow one (about z).
    pub width: f32,
    pub length: f32,
    pub across: f32,
}

/// A way to take a thing from above.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grasp {
    /// Where the point between the fingers goes.
    pub at: [f32; 3],
    /// The direction the fingers close along, about z.
    pub closing: f32,
}

/// The points looked at are within this of the place it is thought to be.
const AROUND_M: f32 = 0.30;
/// Its top is looked for this near to there.
const NEAR_M: f32 = 0.06;
/// Heights are counted in bands so high.
const BAND_M: f32 = 0.01;
/// What it stands on is a surface at least so much lower than its top, seen in so many points, and
/// in this share of those of the surface seen most.
const LOWER_M: f32 = 0.014;
const SURFACE_POINTS: usize = 25;
const SURFACE_SHARE: f32 = 0.3;
/// Points this far above the surface are not of it.
const OFF_SURFACE_M: f32 = 0.009;
/// Points of one thing are no further apart, from above.
const CELL_M: f32 = 0.013;
const LEAST_POINTS: usize = 8;
/// The fingertips are this far below the grasp point, and the palm this far above it.
const TIP_M: f32 = 0.02;
const PALM_M: f32 = 0.04;
/// The grasp point at best this far below the top, and the tips this far above the surface.
const DEEP_M: f32 = 0.032;
const TIP_CLEAR_M: f32 = 0.005;
/// Seen in points this far apart, a side is about so much longer than between the outermost.
const EDGE_M: f32 = 0.004;
/// The open hand has to be this much wider than what it takes.
const SPARE_M: f32 = 0.008;
/// The room the open fingers need on either side: from this far off the middle to this far, and
/// this much to each side of the closing direction.
const FINGERS_M: [f32; 2] = [0.042, 0.06];
const FINGER_HALF_M: f32 = 0.024;
/// Further along a long thing, when its middle did not do.
const ALONG_M: f32 = 0.03;

/// What the hand camera, held level, measured of a thing in front of it: base frame, seen along the
/// direction the hand goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Front {
    /// Its near side and its middle: how far away along that direction, and to the left of it.
    pub near: f32,
    pub left: f32,
    /// How wide it is across.
    pub width: f32,
    pub top: f32,
    pub support: f32,
    /// The direction of its long side, about z, if it has one.
    pub long: Option<f32>,
}

/// The support is within this of where the map has it.
const SUPPORT_OFF_M: f32 = 0.04;
/// A side this much longer than the other is the long one.
const LONGER_M: f32 = 0.025;

/// Measures the thing in front of the level hand: near base point `near`, on a surface at about
/// height `support`, looking from `eye` along `toward` (about z). The hand takes it `up` above that
/// surface.
pub fn measure_front(
    image: &Depth,
    near: [f32; 2],
    support: f32,
    eye: [f32; 2],
    toward: f32,
    up: f32,
) -> Option<Front> {
    let points = points_near(image, near);
    let support = surface_below(&points, support + SUPPORT_OFF_M)
        .filter(|z| (z - support).abs() < SUPPORT_OFF_M)
        .unwrap_or(support);
    let thing = standing(points, near, support)?;
    let (s, c) = toward.sin_cos();
    let mut near = f32::MAX;
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    let at_hand = (support + up - FINGER_HALF_M)..(support + up + FINGER_HALF_M);
    for p in thing.iter().filter(|p| at_hand.contains(&p[2])) {
        let (x, y) = (p[0] - eye[0], p[1] - eye[1]);
        near = near.min(c * x + s * y);
        lo = lo.min(c * y - s * x);
        hi = hi.max(c * y - s * x);
    }
    if lo > hi {
        return None;
    }
    let seen: Vec<[f32; 2]> = thing.iter().map(|p| [p[0], p[1]]).collect();
    let (_, [u, v], turn) = smallest_box(&seen);
    let long = ((u - v).abs() > LONGER_M).then(|| {
        if u > v {
            turn
        } else {
            turn + std::f32::consts::FRAC_PI_2
        }
    });
    Some(Front {
        near,
        left: (lo + hi) / 2.0,
        width: hi - lo + EDGE_M,
        top: thing.iter().map(|p| p[2]).fold(f32::MIN, f32::max),
        support,
        long,
    })
}

impl Front {
    /// Whether it fits between the open fingers.
    pub fn fits(&self) -> bool {
        self.width <= MAX_GAP_M - SPARE_M
    }

    /// How far the grasp point goes along the direction of the hand: to its middle, if that is as
    /// deep as it is wide, but not so far that the palm would push it.
    pub fn reach(&self) -> f32 {
        self.near + (self.width / 2.0).min(PALM_M - 0.004)
    }
}

fn points_near(image: &Depth, near: [f32; 2]) -> Vec<[f32; 3]> {
    (image.base_points.iter().zip(&image.hit))
        .filter(|(p, &hit)| hit && (p[0] - near[0]).hypot(p[1] - near[1]) < AROUND_M)
        .map(|(p, _)| *p)
        .collect()
}

/// Of `points`, those of what stands on the surface at `support` around `near`: of all that hang
/// together, seen from above, the most and the closest to there.
fn standing(points: Vec<[f32; 3]>, near: [f32; 2], support: f32) -> Option<Vec<[f32; 3]>> {
    let mut left = points;
    left.retain(|p| p[2] > support + OFF_SURFACE_M);
    let mut best: (f32, Vec<[f32; 3]>) = (0.0, Vec::new());
    while let Some(first) = left.pop() {
        let mut thing = vec![first];
        let mut next = 0;
        while next < thing.len() {
            let p = thing[next];
            next += 1;
            let mut i = 0;
            while i < left.len() {
                if (left[i][0] - p[0]).hypot(left[i][1] - p[1]) < CELL_M {
                    thing.push(left.swap_remove(i));
                } else {
                    i += 1;
                }
            }
        }
        let off = (thing.iter())
            .map(|p| (p[0] - near[0]).hypot(p[1] - near[1]))
            .fold(f32::MAX, f32::min);
        let score = thing.len() as f32 / (1.0 + (off / NEAR_M).powi(2));
        if off < 2.0 * NEAR_M && score > best.0 {
            best = (score, thing);
        }
    }
    (best.1.len() >= LEAST_POINTS).then_some(best.1)
}

/// Measures the thing that stands near base point `near`, if one does.
pub fn measure(image: &Depth, near: [f32; 2]) -> Option<Shape> {
    let points = points_near(image, near);
    let mut close: Vec<f32> = (points.iter())
        .filter(|p| (p[0] - near[0]).hypot(p[1] - near[1]) < NEAR_M)
        .map(|p| p[2])
        .collect();
    close.sort_by(|a, b| b.total_cmp(a));
    let highest = *close.get(2)?;
    let support = surface_below(&points, highest - LOWER_M)?;

    let thing = standing(points, near, support)?;
    let mut heights: Vec<f32> = thing.iter().map(|p| p[2]).collect();
    heights.sort_by(|a, b| b.total_cmp(a));
    let top = heights[2];
    let lowest = grasp_height(top, support) - TIP_M;
    let upper: Vec<[f32; 2]> = (thing.iter())
        .filter(|p| p[2] > lowest)
        .map(|p| [p[0], p[1]])
        .collect();
    let (centre, [u, v], turn) = smallest_box(&upper);
    let [u, v] = [u + EDGE_M, v + EDGE_M];
    let (width, length, across) = if u <= v {
        (u, v, turn)
    } else {
        (v, u, turn + std::f32::consts::FRAC_PI_2)
    };
    Some(Shape {
        centre,
        top,
        support,
        width,
        length,
        across,
    })
}

/// The height of the point between the fingers to take something from `top` down to `support`.
fn grasp_height(top: f32, support: f32) -> f32 {
    (top - DEEP_M).max(support + TIP_M + TIP_CLEAR_M)
}

impl Shape {
    /// The ways to take it from above that the hand has room for, the best first. `image` is the
    /// one it was measured in.
    pub fn grasps(&self, image: &Depth) -> Vec<Grasp> {
        let z = grasp_height(self.top, self.support);
        // Lower than this the palm would press on it.
        debug_assert!(self.top - z < PALM_M);
        let turned = self.across + std::f32::consts::FRAC_PI_2;
        let fits = |width: f32| width <= MAX_GAP_M - SPARE_M;
        let at = |along: f32| {
            let (s, c) = turned.sin_cos();
            [self.centre[0] + along * c, self.centre[1] + along * s, z]
        };
        let mut ways = Vec::new();
        let mut way = |along: f32, closing: f32| {
            ways.push(Grasp {
                at: at(along),
                closing,
            })
        };
        if fits(self.width) {
            way(0.0, self.across);
        }
        if fits(self.length) {
            way(0.0, turned);
        }
        if fits(self.width) && self.length > self.width + 2.0 * ALONG_M {
            way(ALONG_M, self.across);
            way(-ALONG_M, self.across);
        }
        ways.retain(|way| self.leaves_room(image, way));
        ways
    }

    /// Whether nothing stands where the open fingers go down.
    fn leaves_room(&self, image: &Depth, way: &Grasp) -> bool {
        let (s, c) = way.closing.sin_cos();
        let low = way.at[2] - TIP_M - TIP_CLEAR_M / 2.0;
        let in_the_way = (image.base_points.iter().zip(&image.hit))
            .filter(|(p, &hit)| {
                let (x, y) = (p[0] - way.at[0], p[1] - way.at[1]);
                let (along, beside) = ((c * x + s * y).abs(), (c * y - s * x).abs());
                hit && p[2] > low.max(self.support + OFF_SURFACE_M)
                    && (FINGERS_M[0]..FINGERS_M[1]).contains(&along)
                    && beside < FINGER_HALF_M
            })
            .count();
        // One or two may be a pixel on an edge.
        in_the_way < 3
    }
}

/// The highest surface below `below`: where many of the points are at about the same height.
fn surface_below(points: &[[f32; 3]], below: f32) -> Option<f32> {
    let mut heights: Vec<f32> = points.iter().map(|p| p[2]).filter(|&z| z < below).collect();
    heights.sort_by(|a, b| b.total_cmp(a));
    // From each point down one band.
    let count = |i: usize| {
        heights[i..]
            .iter()
            .take_while(|&&z| z > heights[i] - BAND_M)
            .count()
    };
    let counts: Vec<usize> = (0..heights.len()).map(count).collect();
    let most = *counts.iter().max()?;
    let enough = SURFACE_POINTS.max((SURFACE_SHARE * most as f32) as usize);
    let first = counts.iter().position(|&n| n >= enough)?;
    // The fullest band that begins within that one.
    let last = first + counts[first];
    let best = (first..last).max_by_key(|&i| counts[i])?;
    Some(heights[best + counts[best] / 2])
}

/// The middle, the sides and the turn (about z, of the first side) of the smallest box around
/// `points` seen from above.
fn smallest_box(points: &[[f32; 2]]) -> ([f32; 2], [f32; 2], f32) {
    let mut best = (f32::MAX, [0.0; 2], [0.0; 2], 0.0);
    for step in 0..45 {
        let a = (2.0 * step as f32).to_radians();
        let (s, c) = a.sin_cos();
        let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
        for p in points {
            let q = [c * p[0] + s * p[1], c * p[1] - s * p[0]];
            for k in 0..2 {
                lo[k] = lo[k].min(q[k]);
                hi[k] = hi[k].max(q[k]);
            }
        }
        let size = [hi[0] - lo[0], hi[1] - lo[1]];
        // Pixels' width counts, or a thin line would do.
        let area = (size[0] + EDGE_M) * (size[1] + EDGE_M);
        if area < best.0 {
            let m = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
            let centre = [c * m[0] - s * m[1], s * m[0] + c * m[1]];
            best = (area, centre, size, a);
        }
    }
    (best.1, best.2, best.3)
}
