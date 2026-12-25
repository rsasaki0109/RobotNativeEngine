//! Finding the things to fetch in camera images.
//!
//! The robot knows what it fetches by colour and size (a catalogue), not where anything is. The
//! base's depth camera reports sightings while it drives; each goes into a memory in the map
//! frame, so the robot can come back to something it saw earlier. Close up, the hand camera
//! looks straight down at one object and fits its top face: the centre and the turn about the
//! vertical that the fingers have to match.
//!
//! Segmentation is by exact colour (each simulated surface has one), standing in for a trained
//! detector. Every position comes from the depth points, with their noise.

use crate::robot::BASE_Z;
use crate::sensors::Depth;
use rne_math::Vec3;
use rne_nav::Pose2d;
use serde::Serialize;

/// Something the robot can fetch.
#[derive(Clone, Debug)]
pub struct Kind {
    pub name: String,
    pub rgb: u32,
    /// The edge of a cube; none for a thing whose shape has to be measured (see
    /// [`crate::grasp`]).
    pub size_m: Option<f32>,
}

/// Where the base camera last saw something, map frame; `z_m` above the floor: of a cube's centre,
/// of any other thing's top.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Sighting {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    /// Pixels behind the estimate so far, capped (a weight for averaging).
    pub weight: f64,
    pub time_s: f64,
}

/// What the hand camera measured of one object, base frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TopFace {
    /// The cube's centre.
    pub centre: [f32; 3],
    /// The turn of its sides about z, in [0, 90°).
    pub yaw: f32,
    pub pixels: usize,
}

/// Sightings older than this weigh only as much as a fresh one.
const WEIGHT_CAP: f64 = 30.0;
/// How much of the way a new sighting takes the height of a thing's top up and down: a top cut off by
/// the image's edge, or by something in front, only ever looks too low.
const TOP_RISES: f64 = 0.6;
const TOP_SINKS: f64 = 0.05;
/// A sighting further than this from the memory replaces it (the object was moved).
const MOVED_M: f64 = 0.25;
/// Top-face points are within this of the highest point.
const TOP_BAND_M: f32 = 0.012;
const MIN_TOP_PIXELS: usize = 6;
/// The top of anything seen lower than this is on the floor: tables are higher.
const FLOOR_TOP_M: f64 = 0.3;
/// Half the depth of a thing of unknown shape, about.
const HALF_THING_M: f32 = 0.025;

pub struct Perception {
    pub kinds: Vec<Kind>,
    pub memory: Vec<Option<Sighting>>,
    /// The object in the hand, which the cameras see but which is not lying anywhere.
    pub held: Option<usize>,
    /// How far down from the grasp point a held thing other than a cube reaches, metres.
    pub held_below_m: f32,
    /// Whether it is held from the side, not from above.
    pub held_level: bool,
}

impl Perception {
    pub fn new(kinds: Vec<Kind>) -> Self {
        let memory = vec![None; kinds.len()];
        Self {
            kinds,
            memory,
            held: None,
            held_below_m: 0.0,
            held_level: false,
        }
    }

    pub fn index(&self, name: &str) -> Option<usize> {
        self.kinds.iter().position(|k| k.name == name)
    }

    /// Takes a base-camera image taken at map pose `estimate`.
    pub fn on_depth(&mut self, depth: &Depth, estimate: Pose2d, time_s: f64) {
        for (k, kind) in self.kinds.iter().enumerate() {
            if self.held == Some(k) {
                continue;
            }
            let seen = match kind.size_m {
                Some(size_m) => sight_cube(depth, kind.rgb, size_m),
                None => sight_thing(depth, kind.rgb),
            };
            let Some((base, n)) = seen else {
                continue;
            };
            let at = estimate.transform_point(Vec3::new(base[0], base[1], 0.0));
            let z = base[2] + BASE_Z as f64;
            let fresh = Sighting {
                x_m: at.x,
                y_m: at.y,
                z_m: z,
                weight: n as f64,
                time_s,
            };
            self.memory[k] = Some(match self.memory[k] {
                Some(old) if (old.x_m - at.x).hypot(old.y_m - at.y) < MOVED_M => {
                    let w = old.weight.min(WEIGHT_CAP);
                    let t = w + n as f64;
                    Sighting {
                        x_m: (old.x_m * w + at.x * n as f64) / t,
                        y_m: (old.y_m * w + at.y * n as f64) / t,
                        z_m: if kind.size_m.is_some() {
                            (old.z_m * w + z * n as f64) / t
                        } else {
                            old.z_m
                                + (z - old.z_m) * if z > old.z_m { TOP_RISES } else { TOP_SINKS }
                        },
                        weight: t,
                        time_s,
                    }
                }
                _ => fresh,
            });
        }
    }

    /// Where things lie on the floor, map frame.
    pub fn on_floor(&self) -> Vec<[f64; 2]> {
        (self.memory.iter().enumerate())
            .filter(|(k, _)| self.held != Some(*k))
            .filter_map(|(_, seen)| *seen)
            .filter(|seen| seen.z_m < FLOOR_TOP_M)
            .map(|seen| [seen.x_m, seen.y_m])
            .collect()
    }

    /// Puts an object in memory where the robot left it.
    pub fn put(&mut self, k: usize, x_m: f64, y_m: f64, z_m: f64, time_s: f64) {
        self.memory[k] = Some(Sighting {
            x_m,
            y_m,
            z_m,
            weight: WEIGHT_CAP,
            time_s,
        });
    }
}

/// Where a cube of colour `rgb` and edge `size_m` is in an image: its centre, base frame, and in how
/// many pixels it was seen.
fn sight_cube(depth: &Depth, rgb: u32, size_m: f32) -> Option<([f64; 3], usize)> {
    // Seen from above, the top face's centre is right above the object's.
    let face = top_face(depth, rgb, size_m).filter(|f| depth.origin[2] > f.centre[2] + size_m);
    if let Some(f) = face {
        return Some((f.centre.map(f64::from), f.pixels));
    }
    let mut sum = [0.0f64; 3];
    let mut n = 0usize;
    for ((p, &hit), &color) in depth.base_points.iter().zip(&depth.hit).zip(&depth.colors) {
        if hit && color == rgb {
            // A pixel is on the near surface; the centre is half a cube further along
            // the ray, seen from above the floor.
            let range = p[0].hypot(p[1]).max(1e-3);
            let push = 0.5 * size_m / range;
            sum[0] += (p[0] * (1.0 + push)) as f64;
            sum[1] += (p[1] * (1.0 + push)) as f64;
            sum[2] += p[2] as f64;
            n += 1;
        }
    }
    (n > 0).then(|| (sum.map(|v| v / n as f64), n))
}

/// Where a thing of colour `rgb` and unknown shape is: the middle of its top, as far as it is in
/// view.
fn sight_thing(depth: &Depth, rgb: u32) -> Option<([f64; 3], usize)> {
    let points: Vec<[f32; 3]> = (depth.base_points.iter())
        .zip(depth.hit.iter().zip(&depth.colors))
        .filter(|(_, (&hit, &color))| hit && color == rgb)
        .map(|(p, _)| *p)
        .collect();
    let top = points.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
    let from_above = depth.origin[2] > top + 0.1;
    let mut sum = [0.0f64; 2];
    let mut n = 0usize;
    for p in points.iter().filter(|p| !from_above || p[2] > top - 0.02) {
        // From the side only its near half is seen.
        let range = p[0].hypot(p[1]).max(1e-3);
        let push = if from_above {
            0.0
        } else {
            HALF_THING_M / range
        };
        sum[0] += (p[0] * (1.0 + push)) as f64;
        sum[1] += (p[1] * (1.0 + push)) as f64;
        n += 1;
    }
    let mean = sum.map(|v| v / n.max(1) as f64);
    (n > 0).then_some(([mean[0], mean[1], top as f64], points.len()))
}

/// Fits the top face of the object of colour `rgb` and edge `size_m` in a hand-camera image.
pub fn top_face(image: &Depth, rgb: u32, size_m: f32) -> Option<TopFace> {
    let points: Vec<[f32; 3]> = image
        .base_points
        .iter()
        .zip(&image.hit)
        .zip(&image.colors)
        .filter(|((_, &hit), &c)| hit && c == rgb)
        .map(|((p, _), _)| *p)
        .collect();
    let top_z = points.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
    let top: Vec<[f32; 3]> = points
        .into_iter()
        .filter(|p| p[2] > top_z - TOP_BAND_M)
        .collect();
    if top.len() < MIN_TOP_PIXELS {
        return None;
    }
    let n = top.len() as f32;
    let cx = top.iter().map(|p| p[0]).sum::<f32>() / n;
    let cy = top.iter().map(|p| p[1]).sum::<f32>() / n;
    let cz = top.iter().map(|p| p[2]).sum::<f32>() / n;
    Some(TopFace {
        centre: [cx, cy, cz - size_m / 2.0],
        yaw: square_yaw(&top, cx, cy),
        pixels: top.len(),
    })
}

/// The turn in [0, 90°) of the smallest box around the points: a square's sides.
fn square_yaw(points: &[[f32; 3]], cx: f32, cy: f32) -> f32 {
    let mut best = (f32::MAX, 0.0);
    for step in 0..90 {
        let a = (step as f32).to_radians();
        let (s, c) = a.sin_cos();
        let mut lo = [f32::MAX; 2];
        let mut hi = [f32::MIN; 2];
        for p in points {
            let (x, y) = (p[0] - cx, p[1] - cy);
            let u = c * x + s * y;
            let v = -s * x + c * y;
            lo = [lo[0].min(u), lo[1].min(v)];
            hi = [hi[0].max(u), hi[1].max(v)];
        }
        let area = (hi[0] - lo[0]) * (hi[1] - lo[1]);
        if area < best.0 {
            best = (area, a);
        }
    }
    best.1
}

/// The height of the surface around base-frame point (x, y) in a hand-camera image: the median
/// of the points within `radius_m`, or `None` when too few are seen.
pub fn surface_z(image: &Depth, x: f32, y: f32, radius_m: f32) -> Option<f32> {
    let mut z: Vec<f32> = image
        .base_points
        .iter()
        .zip(&image.hit)
        .filter(|(p, &hit)| hit && (p[0] - x).hypot(p[1] - y) < radius_m)
        .map(|(p, _)| p[2])
        .collect();
    if z.len() < 5 {
        return None;
    }
    z.sort_by(f32::total_cmp);
    Some(z[z.len() / 2])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(cx: f32, cy: f32, yaw: f32, half: f32) -> Vec<[f32; 3]> {
        let mut out = Vec::new();
        let (s, c) = yaw.sin_cos();
        for i in 0..11 {
            for j in 0..11 {
                let u = -half + 2.0 * half * i as f32 / 10.0;
                let v = -half + 2.0 * half * j as f32 / 10.0;
                out.push([cx + c * u - s * v, cy + s * u + c * v, 0.3]);
            }
        }
        out
    }

    #[test]
    fn square_yaw_finds_the_sides() {
        for deg in [0.0f32, 12.0, 37.0, 61.0, 88.0] {
            let pts = square(0.5, 0.1, deg.to_radians(), 0.025);
            let yaw = square_yaw(&pts, 0.5, 0.1).to_degrees();
            let err = ((yaw - deg + 45.0).rem_euclid(90.0) - 45.0).abs();
            assert!(err <= 2.0, "{deg} -> {yaw}");
        }
    }

    #[test]
    fn the_top_face_gives_the_centre() {
        let rgb = 0xd23c32;
        let pts = square(0.6, -0.05, 0.3, 0.025);
        let n = pts.len();
        let image = Depth {
            base_points: pts,
            hit: vec![true; n],
            colors: vec![rgb; n],
            ranges: vec![0.3; n],
            world_points: Vec::new(),
            origin: [0.6, -0.05, 0.6],
            camera: rapier3d::prelude::Isometry::identity(),
            size: [0, 0],
            tan: [1.0, 1.0],
        };
        let face = top_face(&image, rgb, 0.05).unwrap();
        assert!((face.centre[0] - 0.6).abs() < 1e-4);
        assert!((face.centre[1] + 0.05).abs() < 1e-4);
        assert!((face.centre[2] - 0.275).abs() < 1e-4);
        assert!((face.yaw - 0.3).abs() < 0.03);
        assert!(top_face(&image, 0x123456, 0.05).is_none());
    }
}
