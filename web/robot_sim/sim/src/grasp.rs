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
    /// How long its sides are, seen from above, the longer one first.
    pub sides: [f32; 2],
    /// The rightmost and the leftmost of what is seen of it: how far away, and to the left.
    pub ends: [[f32; 2]; 2],
}

/// The support is within this of where the map has it.
const SUPPORT_OFF_M: f32 = 0.04;
/// A side this much longer than the other is the long one.
const LONGER_M: f32 = 0.025;
/// Of the boxes around what shows of a thing, those up to this much larger than the smallest may be it.
const BOX_AREA: f32 = 1.25;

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
    let hand = support + up;
    let (support, hand) = match surface_below(&points, support + SUPPORT_OFF_M)
        .filter(|z| (z - support).abs() < SUPPORT_OFF_M)
    {
        Some(z) => (z, z + up),
        // The map may not know the surface, and have the floor there: then it is what shows below the
        // hand, or it would count as part of the thing.
        None => {
            let below = surface_below(&points, hand - FINGER_HALF_M);
            (below.filter(|&z| z > support).unwrap_or(support), hand)
        }
    };
    let thing = standing(points, near, support)?;
    let (s, c) = toward.sin_cos();
    let mut near = f32::MAX;
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    let mut ends = [[0.0, f32::MAX], [0.0, f32::MIN]];
    let at_hand = (hand - FINGER_HALF_M)..(hand + FINGER_HALF_M);
    for p in thing.iter().filter(|p| at_hand.contains(&p[2])) {
        let (x, y) = (p[0] - eye[0], p[1] - eye[1]);
        let at = [c * x + s * y, c * y - s * x];
        near = near.min(at[0]);
        lo = lo.min(at[1]);
        hi = hi.max(at[1]);
        if at[1] < ends[0][1] {
            ends[0] = at;
        }
        if at[1] > ends[1][1] {
            ends[1] = at;
        }
    }
    if lo > hi {
        return None;
    }
    let seen: Vec<[f32; 2]> = thing.iter().map(|p| [p[0], p[1]]).collect();
    let ([u, v], turn) = box_along(&seen);
    let along = if u > v {
        turn
    } else {
        turn + std::f32::consts::FRAC_PI_2
    };
    let long = ((u - v).abs() > LONGER_M).then_some(along);
    Some(Front {
        near,
        left: (lo + hi) / 2.0,
        width: hi - lo + EDGE_M,
        top: thing.iter().map(|p| p[2]).fold(f32::MIN, f32::max),
        support,
        long,
        sides: [u.max(v), u.min(v)],
        ends,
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

/// The turns that boxes around something are tried at: after a quarter they repeat.
fn turns() -> impl Iterator<Item = f32> {
    (0..45).map(|step| (2.0 * step as f32).to_radians())
}

/// `p` along the sides of a box turned by `turn`.
fn along_box(p: &[f32; 2], turn: f32) -> [f32; 2] {
    let (s, c) = turn.sin_cos();
    [c * p[0] + s * p[1], c * p[1] - s * p[0]]
}

/// The lowest and the highest corner, along its sides, of the box around `points` turned by `turn`.
fn corners(points: &[[f32; 2]], turn: f32) -> [[f32; 2]; 2] {
    let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
    for p in points {
        let q = along_box(p, turn);
        for k in 0..2 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    }
    [lo, hi]
}

/// How large a box with these corners is. Pixels' width counts, or a thin line would do.
fn area([lo, hi]: [[f32; 2]; 2]) -> f32 {
    (hi[0] - lo[0] + EDGE_M) * (hi[1] - lo[1] + EDGE_M)
}

/// The middle, the sides and the turn (about z, of the first side) of the smallest box around
/// `points` seen from above.
fn smallest_box(points: &[[f32; 2]]) -> ([f32; 2], [f32; 2], f32) {
    let mut best = (f32::MAX, [[0.0; 2]; 2], 0.0);
    for turn in turns() {
        let at = corners(points, turn);
        if area(at) < best.0 {
            best = (area(at), at, turn);
        }
    }
    let (_, [lo, hi], turn) = best;
    let (s, c) = turn.sin_cos();
    let m = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
    let centre = [c * m[0] - s * m[1], s * m[0] + c * m[1]];
    (centre, [hi[0] - lo[0], hi[1] - lo[1]], turn)
}

/// The sides and the turn of the box whose sides `points`, of a thing seen from the side, are along.
/// Two sides of a box and no more make a right-angled triangle from above, and the smallest box
/// around that is as large along its longest side as along the other two.
fn box_along(points: &[[f32; 2]]) -> ([f32; 2], f32) {
    let least = (turns().map(|turn| area(corners(points, turn)))).fold(f32::MAX, f32::min);
    let mut best = (f32::MAX, [0.0; 2], 0.0);
    for turn in turns() {
        let at = corners(points, turn);
        if area(at) >= BOX_AREA * least {
            continue;
        }
        let [lo, hi] = at;
        // How far they are from the nearest side.
        let off = |p: &[f32; 2]| {
            let q = along_box(p, turn);
            (0..2).fold(f32::MAX, |off, k| off.min(q[k] - lo[k]).min(hi[k] - q[k]))
        };
        let off: f32 = points.iter().map(off).sum();
        if off < best.0 {
            best = (off, [hi[0] - lo[0], hi[1] - lo[1]], turn);
        }
    }
    (best.1, best.2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rapier3d::prelude::Isometry;

    /// An image, from above, of a box `size` long, wide and high, turned by `turn` at `at` on a
    /// surface 0.3 m up, with a second one of 4 cm beside it.
    fn image(at: [f32; 2], size: [f32; 3], turn: f32, beside: Option<[f32; 2]>) -> Depth {
        let inside = |p: [f32; 2], at: [f32; 2], half: [f32; 2], turn: f32| {
            let (s, c) = turn.sin_cos();
            let (x, y) = (p[0] - at[0], p[1] - at[1]);
            (c * x + s * y).abs() <= half[0] && (c * y - s * x).abs() <= half[1]
        };
        let mut base_points = vec![];
        for i in -24..24 {
            for j in -24..24 {
                let p = [at[0] + 0.005 * i as f32, at[1] + 0.005 * j as f32];
                let z = if inside(p, at, [size[0] / 2.0, size[1] / 2.0], turn) {
                    size[2]
                } else if beside.is_some_and(|b| inside(p, b, [0.02, 0.02], 0.0)) {
                    0.1
                } else {
                    0.0
                };
                base_points.push([p[0], p[1], 0.3 + z]);
            }
        }
        let n = base_points.len();
        Depth {
            base_points,
            hit: vec![true; n],
            colors: vec![0; n],
            labels: vec![0; n],
            ranges: vec![0.3; n],
            world_points: vec![],
            origin: [at[0], at[1], 0.7],
            camera: Isometry::identity(),
            size: [48, 48],
            tan: [0.5, 0.5],
        }
    }

    #[test]
    fn measures_a_box_and_takes_it_across_its_narrow_side() {
        let image = image([0.5, 0.1], [0.12, 0.05, 0.06], 0.4, None);
        let shape = measure(&image, [0.51, 0.09]).unwrap();
        assert!((shape.centre[0] - 0.5).abs() < 0.006 && (shape.centre[1] - 0.1).abs() < 0.006);
        assert!((shape.width - 0.05).abs() < 0.012, "{}", shape.width);
        assert!((shape.length - 0.12).abs() < 0.012, "{}", shape.length);
        assert!((shape.top - 0.36).abs() < 1e-3 && (shape.support - 0.3).abs() < 1e-3);
        let ways = shape.grasps(&image);
        // Not along it: that is wider than the hand.
        let across = 0.4 + std::f32::consts::FRAC_PI_2;
        assert!(!ways.is_empty());
        for way in &ways {
            assert!((way.closing - across).sin().abs() < 0.1, "{way:?}");
            assert!(way.at[2] > 0.32 && way.at[2] < 0.36);
        }
    }

    #[test]
    fn does_not_put_the_fingers_on_what_stands_beside_it() {
        let size = [0.05, 0.05, 0.08];
        let free = image([0.5, 0.0], size, 0.0, None);
        assert_eq!(measure(&free, [0.5, 0.0]).unwrap().grasps(&free).len(), 2);
        let beside = image([0.5, 0.0], size, 0.0, Some([0.5, 0.06]));
        let ways = measure(&beside, [0.5, 0.0]).unwrap().grasps(&beside);
        assert_eq!(ways.len(), 1, "{ways:?}");
        assert!(ways[0].closing.sin().abs() < 0.1, "{ways:?}");
    }

    #[test]
    fn sees_nothing_to_take_on_an_empty_table() {
        let empty = image([0.5, 0.0], [0.0, 0.0, 0.0], 0.0, Some([9.0, 9.0]));
        assert!(measure(&empty, [0.5, 0.0]).is_none());
    }

    /// An image, from before it, of the two sides that show of a box `size` long, wide and high: its
    /// nearest corner is at `at` on a surface 0.6 m up, and its long side points along `turn`.
    fn image_from_the_side(at: [f32; 2], size: [f32; 3], turn: f32) -> Depth {
        let mut image = image([0.0, 0.0], [0.0; 3], 0.0, None);
        let (s, c) = turn.sin_cos();
        let mut points = vec![];
        for up in 0..(size[2] / 0.004) as usize {
            let z = 0.6 + 0.004 * up as f32;
            for i in 0..=(size[0] / 0.004) as usize {
                let on = 0.004 * i as f32;
                points.push([at[0] + c * on, at[1] + s * on, z]);
            }
            for i in 0..=(size[1] / 0.004) as usize {
                let on = 0.004 * i as f32;
                points.push([at[0] + s * on, at[1] - c * on, z]);
            }
        }
        // The surface before it.
        for i in 0..20 {
            for j in -20..20 {
                points.push([at[0] - 0.005 * i as f32, at[1] + 0.005 * j as f32, 0.6]);
            }
        }
        // It measures how far away each is to a few millimetres.
        for (i, p) in points.iter_mut().enumerate() {
            p[0] += [0.0, 0.002, -0.001, 0.001, -0.002][i * 7 % 5];
        }
        let n = points.len();
        image.base_points = points;
        image.hit = vec![true; n];
        image
    }

    #[test]
    fn sees_where_a_box_points_from_two_of_its_sides() {
        for deg in (10..=80).step_by(5) {
            let turn = (deg as f32).to_radians();
            let image = image_from_the_side([0.6, 0.0], [0.1, 0.05, 0.15], turn);
            let front = measure_front(&image, [0.63, 0.02], 0.6, [0.1, 0.0], 0.0, 0.06).unwrap();
            let off = (front.long.unwrap() - turn).sin().abs().asin().to_degrees();
            assert!(off < 4.0, "at {deg} degrees: {off} off");
            let [length, width] = front.sides;
            assert!((length - 0.1).abs() < 0.01 && (width - 0.05).abs() < 0.01);
        }
    }

    #[test]
    fn finds_the_surface_that_the_map_does_not_have() {
        let image = image_from_the_side([0.6, 0.0], [0.1, 0.05, 0.15], 0.5);
        let measure = |support: f32| {
            measure_front(
                &image,
                [0.63, 0.02],
                support,
                [0.1, 0.0],
                0.0,
                0.66 - support,
            )
            .unwrap()
        };
        let (known, floor) = (measure(0.6), measure(-0.13));
        assert!((floor.support - 0.6).abs() < 0.005, "{}", floor.support);
        assert_eq!((floor.sides, floor.long), (known.sides, known.long));
        assert!((floor.width - known.width).abs() < 0.005);
    }
}
