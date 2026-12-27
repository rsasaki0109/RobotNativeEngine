//! What the robot sees: a color and depth picture from the camera in its head,
//! the bars of the drawers and the roll of tape found in it.

use crate::arm::Arm;
use crate::camera::{focal_px, HeadCamera, Shot, SIZE};
use crate::room::{Room, BAR_HALF_M, BAR_M, HOLE_M, LONG_M, ROLL_M, TABLE_M, TALL_M};
use rne_math::{Quat, Transform3, Vec3};

/// Points that make a line, at least.
const FEWEST: usize = 10;

/// Table seen this near the bottom of the picture may go on below it.
const EDGE_PX: u32 = 4;
/// How near the bars tell which way they face.
const NEAR_M: f64 = 1.2;

/// One look: what was found, in the world's frame.
#[derive(Clone, Debug, Default)]
pub(crate) struct Seen {
    /// The bars, lowest first: how far off, and their middle across if both
    /// ends were in sight.
    pub(crate) bars: [Option<(f64, Option<f64>)>; 3],
    /// Middle of the shut drawers' bars and which way they face away from the
    /// robot, as a heading to the left, from any distance.
    pub(crate) unit: Option<(Vec3, f64)>,
    /// The near edge of the table.
    pub(crate) edge: Option<Line>,
    /// Middle of the roll, when enough of it was in sight.
    pub(crate) roll: Option<Vec3>,
    /// Middle height of what was seen of the roll.
    pub(crate) pink_m: Option<f64>,
    /// The picture, and its pixels that were taken for a bar or the roll.
    pub(crate) shot: Shot,
    pub(crate) marked: Vec<usize>,
}

/// The robot's sight.
#[derive(Debug)]
pub(crate) struct Eyes {
    camera: HeadCamera,
}

impl Eyes {
    pub(crate) fn new(seed: u64) -> Self {
        Self {
            camera: HeadCamera::new(seed),
        }
    }

    /// Takes a picture and looks for the bars and the roll.
    pub(crate) fn look(&mut self, arm: &Arm) -> Seen {
        // It sees from where the camera is, and reckons from where it takes
        // the camera to be.
        let [view, real] = arm.camera();
        let shot = self.camera.shoot(&arm.sim, &real);
        let body = arm.outline();
        let focal = focal_px();
        let (mut dark, mut pink, mut bars) = (Vec::new(), Vec::new(), Vec::new());
        // The lowest that is seen of the table top in each column.
        let mut edge = vec![None; SIZE.0 as usize];
        for (pixel, depth) in shot.depth_m.iter().enumerate() {
            let Some(depth) = *depth else {
                continue;
            };
            let color = &shot.rgba[4 * pixel..4 * pixel + 3];
            let [r, g, b] = [color[0], color[1], color[2]].map(f64::from);
            let is_pink = r > 1.6 * g && b > g;
            let is_dark = r.max(g).max(b) < 110.0;
            let (column, row) = (pixel as u32 % SIZE.0, pixel as u32 / SIZE.0);
            let right = (f64::from(column) + 0.5 - 0.5 * f64::from(SIZE.0)) / focal;
            let up = (0.5 * f64::from(SIZE.1) - f64::from(row) - 0.5) / focal;
            let at = place(&view, Vec3::new(right, up, -1.0) * depth);
            let is_free = !body.iter().any(|part| part.holds(at));
            if !is_pink && !is_dark {
                if (at.y - TABLE_M).abs() < 0.02 && depth < 2.5 && is_free {
                    edge[column as usize] = (row + EDGE_PX < SIZE.1).then_some(at);
                }
                continue;
            }
            // The bars are gray, unlike the wall.
            let is_bar = is_dark && r < 1.3 * b && at.y > TABLE_M && depth < 2.5;
            if is_bar && is_free {
                bars.push((pixel, at));
            }
            let near = (0.15..0.75).contains(&at.x) && at.z > -0.3 && at.y > TABLE_M + 0.005;
            if !near || !is_free {
                continue;
            }
            if is_pink { &mut pink } else { &mut dark }.push((pixel, at));
        }
        let mut seen = Seen {
            shot,
            ..Seen::default()
        };
        seen.find_unit(&bars, &edge.into_iter().flatten().collect::<Vec<_>>());
        seen.find_bars(&dark);
        seen.find_roll(&pink);
        seen
    }
}

/// A line across, seen from above.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Line {
    pub(crate) middle: Vec3,
    /// How far the way across it is turned to the left.
    pub(crate) heading: f64,
    /// From end to end.
    reach_m: f64,
}

/// The line with the most points within `blur` of it.
fn line(points: &[Vec3], blur: f64) -> Option<Line> {
    let count = |heading: f64| on_line(points, heading, blur).len();
    let mut best = (0..=75)
        .map(|k| 0.02 * f64::from(k) - 0.75)
        .max_by_key(|heading| count(*heading))?;
    // Its own points tell its direction better.
    for _ in 0..3 {
        let on = on_line(points, best, blur);
        if on.len() < 30 {
            return None;
        }
        let mean = on.iter().fold(Vec3::ZERO, |sum, at| sum + *at) / on.len() as f64;
        let turned = Quat::from_rotation_y(best);
        let [mut square, mut skew] = [0.0; 2];
        for at in &on {
            let off = turned.inverse() * (*at - mean);
            square += off.z * off.z;
            skew += off.z * off.x;
        }
        best += (skew / square.max(1.0e-9)).atan();
    }
    line_at(points, best, blur)
}

/// The same with a given heading.
fn line_at(points: &[Vec3], heading: f64, blur: f64) -> Option<Line> {
    let on = on_line(points, heading, blur);
    if on.len() < FEWEST {
        return None;
    }
    let turned = Quat::from_rotation_y(heading);
    let local: Vec<Vec3> = on.iter().map(|at| turned.inverse() * *at).collect();
    let [left, right] = [0.02, 0.98].map(|part| quantile(local.iter().map(|at| at.z), part));
    let middle = Vec3::new(
        quantile(local.iter().map(|at| at.x), 0.5),
        0.0,
        0.5 * (left + right),
    );
    Some(Line {
        middle: turned * middle,
        heading,
        reach_m: right - left,
    })
}

/// The points within `blur` of the line of this heading that has the most.
fn on_line(points: &[Vec3], heading: f64, blur: f64) -> Vec<Vec3> {
    let ahead = Quat::from_rotation_y(heading) * Vec3::X;
    let mut off: Vec<(f64, Vec3)> = points.iter().map(|at| (at.dot(ahead), *at)).collect();
    off.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut first, mut best) = (0, 0..0);
    for last in 0..off.len() {
        while off[last].0 - off[first].0 > 2.0 * blur {
            first += 1;
        }
        if last + 1 - first > best.len() {
            best = first..last + 1;
        }
    }
    off[best].iter().map(|(_, at)| *at).collect()
}

fn place(view: &Transform3, point: Vec3) -> Vec3 {
    view.translation + view.rotation * point
}

/// The value that a part of all lie below.
fn quantile(values: impl Iterator<Item = f64>, part: f64) -> f64 {
    let mut values: Vec<f64> = values.collect();
    values.sort_by(f64::total_cmp);
    values[(part * (values.len() - 1) as f64).round() as usize]
}

/// A part of the robot's own body: a line and how thick it is.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Limb {
    pub(crate) ends: [Vec3; 2],
    pub(crate) thick_m: f64,
}

impl Limb {
    fn holds(&self, at: Vec3) -> bool {
        let along = self.ends[1] - self.ends[0];
        let part = (at - self.ends[0]).dot(along) / along.length_squared().max(1.0e-9);
        at.distance(self.ends[0] + along * part.clamp(0.0, 1.0)) < self.thick_m
    }
}

impl Seen {
    /// Where the unit is, by the points on its bars: they lie on one line, seen
    /// from above. From afar the line is too short to tell which way the unit
    /// faces; someone will have put it about squarely on the table, whose
    /// `edge` is longer.
    fn find_unit(&mut self, points: &[(usize, Vec3)], edge: &[Vec3]) {
        let level: Vec<(usize, Vec3)> = points
            .iter()
            .copied()
            .filter(|(_, at)| (0..3).any(|drawer| (at.y - Room::drawer_m(drawer)).abs() < 0.02))
            .collect();
        if level.len() < FEWEST {
            return;
        }
        let about = |axis: fn(&Vec3) -> f64| quantile(level.iter().map(|(_, at)| axis(at)), 0.5);
        let middle = Vec3::new(about(|at| at.x), 0.0, about(|at| at.z));
        let near: Vec<(usize, Vec3)> = level
            .into_iter()
            .filter(|(_, at)| (at.x - middle.x).hypot(at.z - middle.z) < 0.12)
            .collect();
        let places: Vec<Vec3> = near.iter().map(|(_, at)| *at).collect();
        let blur = 0.004 + 0.007 * middle.length_squared();
        self.edge = line(edge, blur).filter(|along| along.reach_m > 0.4);
        let is_near = middle.length() < NEAR_M;
        let Some(bar) = (match self.edge {
            Some(along) if !is_near => line_at(&places, along.heading, blur),
            _ => line(&places, blur),
        }) else {
            return;
        };
        self.marked.extend(near.iter().map(|(pixel, _)| pixel));
        self.unit = Some((bar.middle, bar.heading));
    }

    /// Bars are dark, level with the middle of a drawer, and nearer than
    /// anything else that is dark there; their front is what is seen.
    fn find_bars(&mut self, dark: &[(usize, Vec3)]) {
        for (drawer, bar) in self.bars.iter_mut().enumerate() {
            let level: Vec<_> = dark
                .iter()
                .filter(|(_, at)| (at.y - Room::drawer_m(drawer)).abs() < 0.015)
                .collect();
            if level.len() < 25 {
                continue;
            }
            let near = quantile(level.iter().map(|(_, at)| at.x), 0.15);
            let front: Vec<_> = level
                .into_iter()
                .filter(|(_, at)| (at.x - near).abs() < 0.010)
                .collect();
            let across = |part| quantile(front.iter().map(|(_, at)| at.z), part);
            let (left, right) = (across(0.01), across(0.99));
            if front.len() < 25 || right - left < 0.03 {
                continue;
            }
            let whole = (right - left - LONG_M).abs() < 0.012;
            *bar = Some((
                quantile(front.iter().map(|(_, at)| at.x), 0.5) + BAR_HALF_M,
                whole.then_some(0.5 * (left + right)),
            ));
            self.marked.extend(front.iter().map(|(pixel, _)| pixel));
        }
    }

    /// The roll is pink; its axis is where the points lie best on its two
    /// walls or, on top, between them.
    fn find_roll(&mut self, pink: &[(usize, Vec3)]) {
        // Seen through a drawer's front, some points get the front's depth.
        let is_on_front = |at: Vec3| {
            self.bars.iter().enumerate().any(|(drawer, bar)| {
                bar.is_some_and(|(off, _)| {
                    (at.x - off - BAR_M).abs() < 0.012
                        && (at.y - Room::drawer_m(drawer)).abs() < 0.05
                })
            })
        };
        let pink: Vec<(usize, Vec3)> = pink
            .iter()
            .filter(|(_, at)| !is_on_front(*at))
            .copied()
            .collect();
        if pink.len() < 60 {
            return;
        }
        self.marked.extend(pink.iter().map(|(pixel, _)| pixel));
        self.pink_m = Some(quantile(pink.iter().map(|(_, at)| at.y), 0.5));
        let high = quantile(pink.iter().map(|(_, at)| at.y), 0.95);
        let top: Vec<_> = pink.iter().filter(|(_, at)| at.y > high - 0.008).collect();
        let top_m = quantile(top.iter().map(|(_, at)| at.y), 0.5);
        let miss = |x: f64, z: f64| {
            let each = pink.iter().map(|(_, at)| {
                let out = (at.x - x).hypot(at.z - z);
                let walls = (out - ROLL_M).abs().min((out - HOLE_M).abs());
                let off = if at.y > top_m - 0.004 && (HOLE_M..ROLL_M).contains(&out) {
                    0.0
                } else {
                    walls
                };
                off.min(0.01)
            });
            each.sum::<f64>() / pink.len() as f64
        };
        let start = |axis: fn(&Vec3) -> f64| quantile(pink.iter().map(|(_, at)| axis(at)), 0.5);
        let mut best = (start(|at| at.x), start(|at| at.z));
        let mut least = miss(best.0, best.1);
        for step in [0.008, 0.002, 0.0005] {
            let middle = best;
            for i in -7..=7 {
                for k in -7..=7 {
                    let (x, z) = (
                        middle.0 + step * f64::from(i),
                        middle.1 + step * f64::from(k),
                    );
                    let now = miss(x, z);
                    if now < least {
                        (best, least) = ((x, z), now);
                    }
                }
            }
        }
        if pink.len() >= 200 && least < 0.003 {
            self.roll = Some(Vec3::new(best.0, top_m - 0.5 * TALL_M, best.1));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_is_found_among_other_points() {
        let turned = Quat::from_rotation_y(0.3);
        let on = (0..60).map(|k| turned * Vec3::new(1.0, 0.0, 0.01 * f64::from(k)));
        let beside = (0..40).map(|k| Vec3::new(1.2 + 0.02 * f64::from(k), 0.0, 0.1));
        let points: Vec<Vec3> = on.chain(beside).collect();
        let found = line(&points, 0.005).expect("a line");
        assert!((found.heading - 0.3).abs() < 0.005, "{found:?}");
        let middle = turned * Vec3::new(1.0, 0.0, 0.295);
        assert!(found.middle.distance(middle) < 0.01, "{found:?}");
    }
}
