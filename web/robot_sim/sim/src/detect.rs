//! Telling things apart in a camera image, by what they look like and how large they are.
//!
//! First by shape alone: the floor and other wide level surfaces are taken out, and what is left is
//! split where it is not connected in space. What is small enough to be picked up is then
//! compared with what is known of each kind of thing: its colours, seen in other light, and how
//! high and wide such a thing usually is, whichever way it lies. Nothing says for sure what
//! something is, and from afar, where a thing is a few pixels, it often looks like another.
//! [`crate::perception`] weighs what one image after the other says.

use crate::physics::Rgb;
use crate::robot::BASE_Z;
use crate::sensors::{depth_sigma, Depth};

/// What the robot knows of a kind of thing.
#[derive(Clone, Debug, Default)]
pub struct Model {
    /// Its colours, and about how much of what is seen of it is of each.
    pub colors: Vec<(Rgb, f32)>,
    /// The same seen from right above, if that is another picture.
    pub above: Vec<(Rgb, f32)>,
    /// The ways it may lie.
    pub poses: Vec<Pose>,
}

/// One way a kind of thing may lie: how high it then is, and how far it is across at least and at
/// most, seen from any side, metres.
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub high: [f32; 2],
    pub across: [f32; 2],
}

/// Something that may be a thing: its pixels, and how well each kind explains them.
#[derive(Clone, Debug)]
pub struct Candidate {
    pub pixels: Vec<usize>,
    /// The log-likelihood of each kind, and last of something else.
    pub scores: Vec<f32>,
    /// The middle of its upper part, seen from above, and its top; base frame.
    pub at: [f32; 2],
    pub top: f32,
    /// It goes on beyond the image's edge, or may do so behind something else.
    pub cut: bool,
    /// It is at the end of the camera's reach, where nothing more can be said.
    pub far: bool,
    /// Which way its longer side points, seen from above: the cosine and the sine of twice that angle,
    /// times how much longer it is, from 0 for a round thing to 1; 0 too if that cannot be seen.
    pub longer: [f32; 2],
}

/// A wide level surface is at least so far across, and seen in so many pixels.
const SURFACE_M: f32 = 0.22;
const SURFACE_PIXELS: usize = 6;
/// Pixels this near above the floor are of it, more with the depth's noise.
const ON_FLOOR_M: f32 = 0.012;
/// Nothing the robot picks up is further across.
const LARGEST_M: f32 = 0.24;
/// Colours are compared by the logs of red and blue over green, which the light's brightness does not
/// change, and by brightness: from this much darker than known to this much brighter.
const TINT_SIGMA: f32 = 0.09;
const DARKER: f32 = -0.85;
const BRIGHTER: f32 = 0.18;
const BRIGHT_SIGMA: f32 = 0.12;
/// A pixel is of another colour than the surface around it from this far on.
const UNLIKE: f32 = 9.0;
/// The share of a thing's pixels that are of no colour known of it, and the density a pixel of any
/// colour has.
const STRANGE: f32 = 0.08;
const ANY_COLOR: f32 = 0.05;
/// How much likelier white and grey are, and how grey.
const GREY: f32 = 0.5;
const GREY_SIGMA: f32 = 0.12;
/// More pixels than this say no more.
const PIXELS: f32 = 10.0;
/// How well something else explains any size, and most that a wrong size counts.
const ANY_SIZE: f32 = -1.5;
const WORST_SIZE: f32 = -40.0;
/// Nearer than this to the end of the camera's reach, a thing's outline is not known.
const AT_LIMIT_M: f32 = 0.25;
/// What may be larger is less likely a thing.
pub(crate) const CUT: f32 = 3.0;
/// The share of its outline that something hides, or that has the same colour beyond a step no deeper
/// than this, from which on it may be larger too.
const PART: f32 = 0.2;
const GOES_ON_M: f32 = 0.6;
const ALIKE: f32 = 4.0;
/// Seen from this much higher than its top, the top is what the camera sees.
const ABOVE_M: f32 = 0.1;
/// In fewer pixels than this anything may look long.
const LONGER_PIXELS: usize = 12;
/// Half the depth of a thing, about.
const HALF_THING_M: f32 = 0.025;
/// Looking down at least this steeply (the sine), a camera sees mostly the top.
const STEEP: f32 = 0.8;

/// A colour as the logs of red and blue over green, and of brightness.
type Tint = [f32; 3];

fn tint(rgb: Rgb) -> Tint {
    let [_, r, g, b] = rgb.to_be_bytes().map(|c| f32::from(c) + 4.0);
    let light = 0.3 * r + 0.59 * g + 0.11 * b;
    [(r / g).ln(), (b / g).ln(), light.ln()]
}

/// How unlike a seen colour is to a known one: a squared distance in standard deviations.
fn unlike(seen: Tint, known: Tint) -> f32 {
    // The darker, the noisier.
    let sigma = TINT_SIGMA * (1.0 + 25.0 * (-seen[2]).exp());
    let brighter = seen[2] - known[2];
    let off = (DARKER - brighter).max(brighter - BRIGHTER).max(0.0) / BRIGHT_SIGMA;
    ((seen[0] - known[0]).powi(2) + (seen[1] - known[1]).powi(2)) / sigma.powi(2) + off.powi(2)
}

/// Finds what may be things in an image; and the points of what is too large for one, walls and
/// furniture.
pub fn find(image: &Depth, models: &[Model]) -> (Vec<Candidate>, Vec<[f32; 3]>) {
    let tints: Vec<Tint> = image.colors.iter().map(|&c| tint(c)).collect();
    let surface = surfaces(image, &tints);
    let known: Vec<[Vec<(Tint, f32)>; 2]> = (models.iter())
        .map(|m| {
            [&m.colors, &m.above]
                .map(|colors| (colors.iter().map(|&(c, share)| (tint(c), share))).collect())
        })
        .collect();
    let mut taken = surface.clone();
    let (mut out, mut large) = (Vec::new(), Vec::new());
    for start in 0..image.hit.len() {
        if taken[start] || !image.hit[start] {
            continue;
        }
        let pixels = grow(image, start, &mut taken, |a, b| {
            let [p, q] = [a, b].map(|i| image.base_points[i]);
            let r = image.ranges[a].min(image.ranges[b]);
            distance(p, q) < 0.02 + 3.0 * depth_sigma(r) + 2.5 * r * pixel_rad(image)
        });
        if !too_large(image, &pixels) {
            out.push(candidate(image, pixels, &surface, &tints, &known, models));
            continue;
        }
        // From afar a thing cannot be told apart in space from the wall behind it: then by colour.
        let mut others = vec![true; image.hit.len()];
        for &i in &pixels {
            others[i] = false;
        }
        for &i in &pixels {
            if others[i] {
                continue;
            }
            let part = grow(image, i, &mut others, |a, b| {
                unlike(tints[a], tints[b]) < ALIKE
            });
            if too_large(image, &part) || is_grey(&tints, &part) {
                large.extend(part.iter().map(|&i| image.base_points[i]));
            } else {
                out.push(candidate(image, part, &surface, &tints, &known, models));
            }
        }
    }
    (out, large)
}

fn distance(p: [f32; 3], q: [f32; 3]) -> f32 {
    let d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// The angle a pixel covers.
fn pixel_rad(image: &Depth) -> f32 {
    2.0 * image.tan[0] / image.size[0].max(1) as f32
}

/// The pixels around `i`, itself not among them.
fn around(image: &Depth, i: usize) -> impl Iterator<Item = usize> {
    let [w, h] = image.size.map(|n| n as isize);
    let (row, col) = (i as isize / w, i as isize % w);
    (-1..=1)
        .flat_map(|dr| (-1..=1).map(move |dc| (dr, dc)))
        .filter(|&d| d != (0, 0))
        .map(move |(dr, dc)| (row + dr, col + dc))
        .filter(move |&(r, c)| r >= 0 && c >= 0 && r < h && c < w)
        .map(move |(r, c)| (r * w + c) as usize)
}

/// The pixels reached from `start` over neighbours that `joined` says belong together; marks them
/// as taken.
pub(crate) fn grow(
    image: &Depth,
    start: usize,
    taken: &mut [bool],
    joined: impl Fn(usize, usize) -> bool,
) -> Vec<usize> {
    let mut out = vec![start];
    taken[start] = true;
    let mut next = 0;
    while let Some(&i) = out.get(next) {
        next += 1;
        for j in around(image, i) {
            if !taken[j] && image.hit[j] && joined(i, j) {
                taken[j] = true;
                out.push(j);
            }
        }
    }
    out
}

/// How far a set of pixels reaches along x and y, corner to corner, seen from above.
fn across(image: &Depth, pixels: &[usize]) -> f32 {
    // The widest of a few directions.
    (0..6)
        .map(|k| {
            let (s, c) = (k as f32 * std::f32::consts::PI / 6.0).sin_cos();
            let along = pixels.iter().map(|&i| {
                let p = image.base_points[i];
                c * p[0] + s * p[1]
            });
            let (lo, hi) = along.fold((f32::MAX, f32::MIN), |(lo, hi), v| (lo.min(v), hi.max(v)));
            hi - lo
        })
        .fold(0.0, f32::max)
}

/// Which pixels are of the floor or another wide level surface.
fn surfaces(image: &Depth, tints: &[Tint]) -> Vec<bool> {
    let (w, n) = (image.size[0], image.hit.len());
    let sigma = |i: usize| depth_sigma(image.ranges[i]);
    let on_floor: Vec<bool> = (0..n)
        .map(|i| image.hit[i] && image.base_points[i][2] + BASE_Z < ON_FLOOR_M + 2.0 * sigma(i))
        .collect();
    // Up the image a level surface goes away from the camera, and anything upright goes up.
    let level = |i: usize, j: usize| {
        let [p, q] = [i, j].map(|i| image.base_points[i]);
        let up = (p[2] - q[2]).abs();
        let on = (p[0] - q[0]).hypot(p[1] - q[1]);
        up < (0.4 * on).min(0.015 + 2.0 * sigma(i))
    };
    let flat: Vec<bool> = (0..n)
        .map(|i| {
            let hit = |j: usize| image.hit[j] && level(i, j);
            image.hit[i] && !on_floor[i] && ((i >= w && hit(i - w)) || (i + w < n && hit(i + w)))
        })
        .collect();
    let mut out = vec![false; n];
    let mut keep = |pixels: &[usize]| {
        // What lies on it is lower than the noise from afar, but of another colour.
        let mut mean = [0.0; 3];
        for (k, m) in mean.iter_mut().enumerate() {
            let mut v: Vec<f32> = pixels.iter().map(|&i| tints[i][k]).collect();
            v.sort_by(f32::total_cmp);
            *m = v[v.len() / 2];
        }
        for &i in pixels {
            out[i] = unlike(tints[i], mean) < UNLIKE;
        }
    };
    let floor: Vec<usize> = (0..n).filter(|&i| on_floor[i]).collect();
    if !floor.is_empty() {
        keep(&floor);
    }
    let mut taken: Vec<bool> = flat.iter().map(|f| !f).collect();
    for start in 0..n {
        if taken[start] {
            continue;
        }
        let pixels = grow(image, start, &mut taken, |a, b| {
            let up = image.base_points[a][2] - image.base_points[b][2];
            up.abs() < 0.01 + 1.5 * sigma(a)
        });
        if pixels.len() >= SURFACE_PIXELS && across(image, &pixels) > SURFACE_M {
            keep(&pixels);
        }
    }
    out
}

/// Whether most of the pixels are white or grey, as walls are.
fn is_grey(tints: &[Tint], pixels: &[usize]) -> bool {
    let grey = |i: &&usize| tints[**i][0].hypot(tints[**i][1]) < 2.0 * GREY_SIGMA;
    2 * pixels.iter().filter(grey).count() > pixels.len()
}

/// Whether what is connected in `pixels` is larger than anything to pick up.
fn too_large(image: &Depth, pixels: &[usize]) -> bool {
    let z = pixels.iter().map(|&i| image.base_points[i][2]);
    let (lo, hi) = z.fold((f32::MAX, f32::MIN), |(lo, hi), v| (lo.min(v), hi.max(v)));
    let range = pixels.iter().map(|&i| image.ranges[i]).sum::<f32>() / pixels.len() as f32;
    let blur = 2.0 * range * pixel_rad(image) + 2.0 * depth_sigma(range);
    across(image, pixels).max(hi - lo) > LARGEST_M + blur
}

/// [`Candidate::longer`] of what is seen at `points`.
fn longer<I: ExactSizeIterator<Item = [f32; 3]>>(points: impl Fn() -> I) -> [f32; 2] {
    let n = points().len() as f32;
    let middle = [0, 1].map(|k| points().map(|p| p[k]).sum::<f32>() / n);
    let (mut twice, mut all) = ([0.0f32; 2], 0.0f32);
    for p in points() {
        let (x, y) = (p[0] - middle[0], p[1] - middle[1]);
        twice[0] += x * x - y * y;
        twice[1] += 2.0 * x * y;
        all += x * x + y * y;
    }
    twice.map(|v| v / all.max(1e-9))
}

/// Compares what is connected in `pixels` with the kinds of things.
fn candidate(
    image: &Depth,
    pixels: Vec<usize>,
    surface: &[bool],
    tints: &[Tint],
    known: &[[Vec<(Tint, f32)>; 2]],
    models: &[Model],
) -> Candidate {
    let wide = across(image, &pixels);
    let points = || pixels.iter().map(|&i| image.base_points[i]);
    let top = points().map(|p| p[2]).fold(f32::MIN, f32::max);
    let low = points().map(|p| p[2]).fold(f32::MAX, f32::min);
    let range = pixels.iter().map(|&i| image.ranges[i]).sum::<f32>() / pixels.len() as f32;
    let (sigma, pixel) = (depth_sigma(range), range * pixel_rad(image));
    let [w, h] = image.size;
    let mut cut = false;
    let mut far = false;
    let mut hidden = 0usize;
    let mut goes_on = 0usize;
    let mut edge = 0usize;
    let mut support = f32::MAX;
    let mine: std::collections::HashSet<usize> = pixels.iter().copied().collect();
    for &i in &pixels {
        let (row, col) = (i / w, i % w);
        cut |= row == 0 || col == 0 || row == h - 1 || col == w - 1;
        for j in around(image, i).filter(|j| !mine.contains(j)) {
            edge += 1;
            // It may go on out of the camera's reach.
            if !image.hit[j] && image.ranges[i] > image.ranges[j] - AT_LIMIT_M {
                far = true;
            }
            // What it stands on is nearer too, but lower.
            let before = !surface[j] || image.base_points[j][2] > image.base_points[i][2];
            if image.hit[j] && before && image.ranges[j] < image.ranges[i] - 0.05 - 3.0 * sigma {
                hidden += 1;
            }
            let apart = (image.ranges[j] - image.ranges[i]).abs();
            if image.hit[j] && !surface[j] && apart < GOES_ON_M {
                goes_on += usize::from(unlike(tints[j], tints[i]) < ALIKE);
            }
            let q = image.base_points[j];
            let beside = (q[0] - image.base_points[i][0]).hypot(q[1] - image.base_points[i][1]);
            if surface[j] && q[2] < top && beside < 0.05 + 2.0 * pixel + 2.0 * sigma {
                support = support.min(q[2]);
            }
        }
    }
    let support = if support < f32::MAX { support } else { low };
    let high = top - support;
    // Behind something, or with more like it right beside, it may be a part of something larger.
    cut |= (hidden + goes_on) as f32 > PART * edge as f32;
    let steep = image.origin[2] - top > STEEP * range;
    let enough = (PIXELS / pixels.len() as f32).min(1.0);
    let of_size = |pose: &Pose| {
        let sigma = 0.008 + 1.5 * sigma + 0.4 * pixel;
        // Partly out of view it can only be too large.
        let off = |v: f32, [lo, hi]: [f32; 2]| {
            let short = if cut { 0.0 } else { lo - v };
            short.max(v - hi).max(0.0) / sigma
        };
        -0.5 * (off(high, pose.high).powi(2) + off(wide, pose.across).powi(2))
    };
    let mut scores: Vec<f32> = (models.iter().zip(known))
        .map(|(model, known)| {
            let of_colors = |known: &[(Tint, f32)]| -> f32 {
                (pixels.iter())
                    .map(|&i| {
                        let like: f32 = (known.iter())
                            .map(|&(k, share)| share * (-0.5 * unlike(tints[i], k)).exp())
                            .sum();
                        ((1.0 - STRANGE) * like + STRANGE * ANY_COLOR).ln()
                    })
                    .sum()
            };
            let mut color = of_colors(&known[0]);
            if steep && !known[1].is_empty() {
                color = color.max(of_colors(&known[1]));
            }
            // Lying another way than usual is less likely.
            let size = (model.poses.iter().enumerate())
                .map(|(k, pose)| of_size(pose) - if k > 0 { 2.0 } else { 0.0 })
                .fold(WORST_SIZE, f32::max);
            color * enough + size - if cut { CUT } else { 0.0 }
        })
        .collect();
    // Walls, and much of the furniture, are white or grey.
    let other: f32 = (pixels.iter())
        .map(|&i| {
            let off = (tints[i][0].powi(2) + tints[i][1].powi(2)) / GREY_SIGMA.powi(2);
            (ANY_COLOR + GREY * (-0.5 * off).exp()).ln()
        })
        .sum();
    scores.push(other * enough + ANY_SIZE);
    // The middle: of its top from above, and from the side a little behind what is seen.
    let from_above = image.origin[2] > top + ABOVE_M;
    let mut at = [0.0f32; 2];
    let mut n = 0.0f32;
    for p in points().filter(|p| !from_above || p[2] > top - 0.02) {
        let push = if from_above {
            0.0
        } else {
            HALF_THING_M / p[0].hypot(p[1]).max(1e-3)
        };
        at[0] += p[0] * (1.0 + push);
        at[1] += p[1] * (1.0 + push);
        n += 1.0;
    }
    let longer = if from_above && !cut && pixels.len() >= LONGER_PIXELS {
        longer(points)
    } else {
        [0.0; 2]
    };
    Candidate {
        longer,
        at: at.map(|v| v / n),
        top,
        cut,
        far,
        scores,
        pixels,
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use rapier3d::prelude::*;

    pub(crate) const FLOOR: Rgb = 0x8a6a4a;
    pub(crate) const RED: Rgb = 0xc83c32;
    pub(crate) const GREEN: Rgb = 0x2f8f4a;

    /// Things about 5 cm wide and high, of one colour.
    pub(crate) fn models(colors: &[Rgb]) -> Vec<Model> {
        let size = [0.04, 0.06];
        let poses = vec![Pose {
            high: size,
            across: [0.045, 0.08],
        }];
        (colors.iter())
            .map(|&c| Model {
                colors: vec![(c, 1.0)],
                above: Vec::new(),
                poses: poses.clone(),
            })
            .collect()
    }

    /// The hand camera's image from 0.6 m above the floor at (0.6, 0), looking straight down on
    /// blocks 5 cm high: each its middle, its half width and its colour.
    pub(crate) fn from_above(blocks: &[([f32; 2], f32, Rgb)]) -> Depth {
        let (n, tan) = (48, 0.5f32.tan());
        let origin = [0.6, 0.0, 0.6 - BASE_Z];
        let mut image = Depth {
            base_points: Vec::new(),
            hit: vec![true; n * n],
            colors: Vec::new(),
            labels: vec![0; n * n],
            ranges: Vec::new(),
            world_points: Vec::new(),
            origin,
            camera: Isometry::new(
                vector![origin[0], origin[1], origin[2]],
                vector![0.0, std::f32::consts::FRAC_PI_2, 0.0],
            ),
            size: [n, n],
            tan: [tan; 2],
        };
        for i in 0..n * n {
            let off = |k: usize| tan * (1.0 - 2.0 * (k as f32 + 0.5) / n as f32);
            let (dx, dy) = (off(i / n), off(i % n));
            let at = |down: f32| [origin[0] + dx * down, origin[1] + dy * down];
            let on = blocks.iter().find(|(middle, half, _)| {
                let p = at(0.55);
                (p[0] - middle[0]).abs() < *half && (p[1] - middle[1]).abs() < *half
            });
            let down = if on.is_some() { 0.55 } else { 0.6 };
            let [x, y] = at(down);
            image.base_points.push([x, y, origin[2] - down]);
            image.colors.push(on.map_or(FLOOR, |b| b.2));
            (image.ranges).push(down * (1.0 + dx * dx + dy * dy).sqrt());
        }
        image
    }

    /// The likeliest kind of each thing found; the number of kinds for something else.
    fn likeliest(image: &Depth, models: &[Model]) -> Vec<usize> {
        (find(image, models).0.iter())
            .map(|c| {
                let best = c.scores.iter().copied().fold(f32::MIN, f32::max);
                c.scores.iter().position(|&s| s == best).unwrap()
            })
            .collect()
    }

    #[test]
    fn colour_and_size_tell_things_apart() {
        let kinds = models(&[RED, GREEN]);
        let one = |half, rgb| likeliest(&from_above(&[([0.62, 0.05], half, rgb)]), &kinds);
        assert_eq!(one(0.025, RED), [0]);
        assert_eq!(one(0.025, GREEN), [1]);
        // In the shade.
        assert_eq!(one(0.025, 0x7d251f), [0]);
        // As red, but too wide; and of no known colour.
        assert_eq!(one(0.085, RED), [2]);
        assert_eq!(one(0.025, 0xe8e8e8), [2]);
        assert_eq!(one(0.025, 0x3050c0), [2]);
        assert!(find(&from_above(&[]), &kinds).0.is_empty());
    }

    #[test]
    fn a_top_of_another_colour_is_known_from_above() {
        let mut kinds = models(&[RED, GREEN]);
        let lid = from_above(&[([0.62, 0.05], 0.025, 0xb9bdc2)]);
        assert_eq!(likeliest(&lid, &kinds), [2]);
        kinds[0].above = vec![(0xb9bdc2, 0.85), (RED, 0.15)];
        assert_eq!(likeliest(&lid, &kinds), [0]);
    }

    #[test]
    fn things_are_found_one_by_one_where_they_are() {
        let image = from_above(&[([0.7, 0.1], 0.025, RED), ([0.5, -0.05], 0.025, GREEN)]);
        let (found, large) = find(&image, &models(&[RED, GREEN]));
        assert_eq!((found.len(), large.len()), (2, 0));
        for (one, at) in found.iter().zip([[0.7, 0.1], [0.5, -0.05]]) {
            assert!((one.at[0] - at[0]).hypot(one.at[1] - at[1]) < 0.01);
            assert!((one.top + BASE_Z - 0.05).abs() < 0.002);
            assert!(!one.cut && !one.far);
        }
        // They are as long as they are wide; two of them side by side are not.
        assert!(found.iter().all(|c| c.longer[0].hypot(c.longer[1]) < 0.1));
        let two = [0.1, 0.15].map(|y| ([0.7, y], 0.025, RED));
        let (long, _) = find(&from_above(&two), &models(&[RED]));
        assert_eq!(long.len(), 1);
        assert!(long[0].longer[0] < -0.4 && long[0].longer[1].abs() < 0.1);
        // What the image's edge cuts off may be larger, and is less surely a thing.
        let edge = from_above(&[([0.6, 0.3], 0.025, RED)]);
        let (cut, _) = find(&edge, &models(&[RED]));
        assert!(cut[0].cut);
        let sure = |c: &Candidate| c.scores[0] - c.scores.last().unwrap();
        assert!(sure(&cut[0]) < sure(&found[0]));
    }

    #[test]
    fn what_is_too_large_is_no_thing() {
        let (found, large) = find(
            &from_above(&[([0.6, 0.0], 0.16, RED)]),
            &models(&[RED, GREEN]),
        );
        // A table's top as well as the front of a cupboard: either way nothing to pick up.
        assert!(found.is_empty(), "{found:?} {}", large.len());
    }
}
