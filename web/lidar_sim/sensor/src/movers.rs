//! People and vehicles that move while the LiDAR scans.
//!
//! Each mover follows a closed path at its own speed, standing on the world's floor. Ten times a
//! second it looks ahead and slows or stops for what it has to give way to: the platform, the
//! mover ahead on the same path, and movers whose shape goes first (a person waits for a car).
//! It never leaves its path, and nothing pushes it.
//!
//! The LiDAR sees a mover's parts where they are when each ray leaves the sensor, so a mover is
//! smeared over a frame's points as a real one is. Walking legs and arms swing with the distance walked.
//! A shape is data (JSON): the page draws the same parts.

use std::collections::BTreeMap;
use std::f64::consts::PI;

use serde::Deserialize;

use crate::mesh::{MeshInput, TriMesh};
use crate::{dot, sub};

/// Seconds a mover looks ahead for a conflict.
const HORIZON_S: f64 = 3.0;
/// Step of that look ahead, in seconds.
const HORIZON_STEP_S: f64 = 0.25;
/// The speeds a mover chooses from, as shares of its own: the fastest without a conflict.
const SPEED_SHARES: [f64; 6] = [1.0, 0.75, 0.5, 0.25, 0.1, 0.0];
/// Braking is this many times the acceleration.
const BRAKING: f64 = 2.5;
/// Free width that is enough between two that pass side by side, as in neighbouring lanes, in
/// metres. Otherwise a mover keeps its shape's `room_m`.
const PASSING_M: f64 = 0.8;
/// Headings (either way) this close count as side by side: the sine of the angle between them.
const PASSING_SIN: f64 = 0.17;

/// The people and vehicles of a run.
#[derive(Clone, Debug, Default, Deserialize)]
pub struct MoversSpec {
    /// The shapes the movers use, by name.
    #[serde(default)]
    pub shapes: BTreeMap<String, ShapeSpec>,
    /// The movers.
    #[serde(default)]
    pub movers: Vec<MoverSpec>,
}

/// One mover.
#[derive(Clone, Debug, Deserialize)]
pub struct MoverSpec {
    /// Its shape's name.
    pub shape: String,
    /// The corners (x, y) of the closed path it follows, in metres.
    pub path: Vec<[f64; 2]>,
    /// Where along the path it starts, in metres from the first corner.
    #[serde(default)]
    pub start_m: f64,
    /// Its speed where nothing is in the way, in m/s.
    pub speed_m_s: f64,
}

/// A kind of mover: its parts in its own frame (x forward, y left, z up from the floor).
#[derive(Clone, Debug, Deserialize)]
pub struct ShapeSpec {
    /// Its footprint is every point within `radius_m` of the segment from x = -`half_length_m`
    /// to x = `half_length_m`.
    #[serde(default)]
    pub half_length_m: f64,
    /// See `half_length_m`.
    pub radius_m: f64,
    /// Corners of a path are rounded over this distance to either side, in metres.
    #[serde(default = "default_smooth")]
    pub smooth_m: f64,
    /// Acceleration, in m/s² (it brakes 2.5 times as hard).
    #[serde(default = "default_accel")]
    pub accel_m_s2: f64,
    /// Room it keeps to what it gives way to, in metres.
    #[serde(default = "default_room")]
    pub room_m: f64,
    /// A mover gives way to movers of higher priority.
    #[serde(default)]
    pub priority: u8,
    /// The rigid parts.
    pub parts: Vec<PartSpec>,
    /// Walking legs, if any.
    #[serde(default)]
    pub gait: Option<GaitSpec>,
}

fn default_smooth() -> f64 {
    0.4
}

fn default_accel() -> f64 {
    1.5
}

fn default_room() -> f64 {
    0.6
}

/// A rigid part and how it reflects the laser.
#[derive(Clone, Debug, Deserialize)]
pub struct PartSpec {
    /// Its geometry.
    #[serde(flatten)]
    pub solid: SolidSpec,
    /// Fraction of the laser's energy reflected, 0 to 1.
    #[serde(default = "default_reflectivity")]
    pub reflectivity: f64,
}

fn default_reflectivity() -> f64 {
    0.4
}

/// The geometry of a part.
#[derive(Clone, Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum SolidSpec {
    /// A block between two rectangles, one above the other: a box, or one that narrows upwards.
    Taper {
        /// Heights of the lower and the upper rectangle.
        z: [f64; 2],
        /// Lower rectangle: from and to x.
        x0: [f64; 2],
        /// Lower rectangle: from and to y.
        y0: [f64; 2],
        /// Upper rectangle: from and to x.
        x1: [f64; 2],
        /// Upper rectangle: from and to y.
        y1: [f64; 2],
    },
    /// A wheel that rolls along x.
    Wheel {
        /// Its middle.
        center: [f64; 3],
        /// Radius, in metres.
        radius: f64,
        /// Width along y, in metres.
        width: f64,
    },
    /// Every point within `radius` of the segment from `a` to `b` (a ball when they are equal).
    Capsule {
        /// One end.
        a: [f64; 3],
        /// The other end.
        b: [f64; 3],
        /// Radius, in metres.
        radius: f64,
    },
    /// A closed surface of triangles.
    Mesh {
        /// Vertex positions, x y z per vertex, in metres.
        positions: Vec<f32>,
        /// Three vertex indices per triangle.
        indices: Vec<u32>,
    },
}

/// Two-link legs that step with the distance walked: each foot stands for half of a stride pair,
/// then swings forward.
#[derive(Clone, Debug, Deserialize)]
pub struct GaitSpec {
    /// One leg each: hip position, and phase (0 to 1) in the stride.
    pub legs: Vec<LegSpec>,
    /// Length of the thigh, in metres.
    pub upper_m: f64,
    /// Length of the shank, in metres.
    pub lower_m: f64,
    /// Radius of the thigh; the shank's is three quarters of it.
    pub radius_m: f64,
    /// Distance one step covers, in metres.
    pub stride_m: f64,
    /// How high a swinging foot lifts, in metres.
    pub lift_m: f64,
    /// How far below the hips a standing foot is, in metres.
    pub drop_m: f64,
    /// Fraction of the laser's energy reflected, 0 to 1.
    #[serde(default = "default_reflectivity")]
    pub reflectivity: f64,
    /// Arms that swing against the legs, if any.
    #[serde(default)]
    pub arms: Option<ArmsSpec>,
}

/// Two-link arms that swing with the steps: fully back when the leg of the same phase is in front.
#[derive(Clone, Debug, Deserialize)]
pub struct ArmsSpec {
    /// One arm each: shoulder position (as `hip`), and phase.
    pub arms: Vec<LegSpec>,
    /// Length of the upper arm, in metres.
    pub upper_m: f64,
    /// Length of the forearm with the hand, in metres.
    pub lower_m: f64,
    /// Radius of the upper arm; the forearm's is four fifths of it.
    pub radius_m: f64,
    /// How far the upper arm swings to either side of hanging, in radians.
    pub swing_rad: f64,
    /// How far the forearm is bent forward from the upper arm, in radians.
    pub bend_rad: f64,
    /// Fraction of the laser's energy reflected, 0 to 1.
    #[serde(default = "default_reflectivity")]
    pub reflectivity: f64,
}

/// A leg of a [`GaitSpec`].
#[derive(Clone, Debug, Deserialize)]
pub struct LegSpec {
    /// The hip's position.
    pub hip: [f64; 3],
    /// Its phase in the stride, 0 to 1.
    pub phase: f64,
}

/// A part ready for rays, in the mover's frame.
#[derive(Clone, Debug)]
enum Solid {
    /// The points on the inner side of every plane (outward unit normal, offset).
    Convex(Vec<([f64; 3], f64)>),
    Capsule {
        a: [f64; 3],
        b: [f64; 3],
        radius: f64,
    },
    Mesh(TriMesh),
}

impl Solid {
    fn new(spec: &SolidSpec) -> Result<Self, String> {
        match *spec {
            SolidSpec::Taper { z, x0, y0, x1, y1 } => {
                let rising = [z, x0, y0, x1, y1].iter().all(|r| r[1] > r[0]);
                if !rising {
                    return Err("a taper's ranges must rise".into());
                }
                let h = z[1] - z[0];
                // The side planes lean by how far the edge moves over the height.
                let side = |axis: usize, sign: f64, low: f64, high: f64| {
                    let lean = sign * (high - low) / h;
                    let len = 1.0_f64.hypot(lean);
                    let mut n = [0.0, 0.0, -lean / len];
                    n[axis] = sign / len;
                    (n, (sign * low - lean * z[0]) / len)
                };
                Ok(Self::Convex(vec![
                    side(0, -1.0, x0[0], x1[0]),
                    side(0, 1.0, x0[1], x1[1]),
                    side(1, -1.0, y0[0], y1[0]),
                    side(1, 1.0, y0[1], y1[1]),
                    ([0.0, 0.0, -1.0], -z[0]),
                    ([0.0, 0.0, 1.0], z[1]),
                ]))
            }
            SolidSpec::Wheel {
                center,
                radius,
                width,
            } => {
                if !(radius > 0.0 && width > 0.0) {
                    return Err("a wheel needs a radius and a width".into());
                }
                let mut planes = vec![
                    ([0.0, 1.0, 0.0], center[1] + width / 2.0),
                    ([0.0, -1.0, 0.0], width / 2.0 - center[1]),
                ];
                for k in 0..16 {
                    let (s, c) = (f64::from(k) * PI / 8.0).sin_cos();
                    planes.push(([c, 0.0, s], radius + c * center[0] + s * center[2]));
                }
                Ok(Self::Convex(planes))
            }
            SolidSpec::Capsule { a, b, radius } => {
                if radius.is_nan() || radius <= 0.0 {
                    return Err("a capsule needs a radius".into());
                }
                Ok(Self::Capsule { a, b, radius })
            }
            SolidSpec::Mesh {
                ref positions,
                ref indices,
            } => {
                let input = MeshInput {
                    positions: positions.clone(),
                    indices: indices.clone(),
                    materials: Vec::new(),
                };
                input.validate(1)?;
                if input.indices.is_empty() {
                    return Err("a mesh needs triangles".into());
                }
                Ok(Self::Mesh(TriMesh::new(&input)))
            }
        }
    }

    /// Distance along the unit ray to the surface and the normal there; none from inside.
    fn hit(&self, o: [f64; 3], d: [f64; 3], max_t: f64) -> Option<(f64, [f64; 3])> {
        match self {
            Self::Convex(planes) => {
                let mut near = 0.0;
                let mut far = max_t;
                let mut normal = None;
                for &(n, offset) in planes {
                    let above = dot(n, o) - offset;
                    let along = dot(n, d);
                    if along.abs() < 1e-12 {
                        if above > 0.0 {
                            return None;
                        }
                        continue;
                    }
                    let t = -above / along;
                    if along < 0.0 {
                        if t > near {
                            near = t;
                            normal = Some(n);
                        }
                    } else {
                        far = far.min(t);
                    }
                    if near > far {
                        return None;
                    }
                }
                normal.map(|n| (near, n))
            }
            Self::Capsule { a, b, radius } => capsule_hit(o, d, max_t, *a, *b, *radius),
            Self::Mesh(mesh) => mesh.nearest(o, d, max_t).map(|(t, n, _, _)| (t, n)),
        }
    }

    /// The farthest a point of the part is from `c`, in metres.
    fn reach(spec: &SolidSpec, c: [f64; 3]) -> f64 {
        let far = |p: [f64; 3]| {
            let v = sub(p, c);
            dot(v, v).sqrt()
        };
        match *spec {
            SolidSpec::Taper { z, x0, y0, x1, y1 } => {
                let mut reach = 0.0_f64;
                for (h, x, y) in [(z[0], x0, y0), (z[1], x1, y1)] {
                    for x in x {
                        for y in y {
                            reach = reach.max(far([x, y, h]));
                        }
                    }
                }
                reach
            }
            // A 16-gon about the circle reaches 2% beyond it.
            SolidSpec::Wheel {
                center,
                radius,
                width,
            } => far(center) + (1.02 * radius).hypot(width / 2.0),
            SolidSpec::Capsule { a, b, radius } => far(a).max(far(b)) + radius,
            SolidSpec::Mesh { ref positions, .. } => positions
                .chunks_exact(3)
                .map(|p| far([p[0], p[1], p[2]].map(f64::from)))
                .fold(0.0, f64::max),
        }
    }
}

/// First hit of the unit ray on a capsule from outside it.
fn capsule_hit(
    o: [f64; 3],
    d: [f64; 3],
    max_t: f64,
    a: [f64; 3],
    b: [f64; 3],
    r: f64,
) -> Option<(f64, [f64; 3])> {
    let ab = sub(b, a);
    let len2 = dot(ab, ab);
    let ao = sub(o, a);
    // The nearest point of the segment to `p` (from a), and the vector from it to p.
    let from_axis = |p: [f64; 3]| {
        let s = if len2 > 0.0 {
            (dot(p, ab) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        [p[0] - s * ab[0], p[1] - s * ab[1], p[2] - s * ab[2]]
    };
    let start = from_axis(ao);
    if dot(start, start) <= r * r {
        return None;
    }
    let mut best: Option<f64> = None;
    let mut take = |t: f64| {
        if t > 0.0 && t <= max_t && best.is_none_or(|b| t < b) {
            best = Some(t);
        }
    };
    if len2 > 0.0 {
        // The side: the cylinder about the axis, between the two ends.
        let da = dot(d, ab);
        let oa = dot(ao, ab);
        let qa = len2 - da * da;
        if qa > 1e-12 * len2 {
            let qb = len2 * dot(ao, d) - oa * da;
            let qc = len2 * dot(ao, ao) - oa * oa - r * r * len2;
            let disc = qb * qb - qa * qc;
            if disc >= 0.0 {
                let t = (-qb - disc.sqrt()) / qa;
                let s = oa + t * da;
                if s >= 0.0 && s <= len2 {
                    take(t);
                }
            }
        }
    }
    for end in [[0.0; 3], ab] {
        let v = sub(ao, end);
        let qb = dot(v, d);
        let disc = qb * qb - dot(v, v) + r * r;
        if disc >= 0.0 {
            take(-qb - disc.sqrt());
        }
    }
    best.map(|t| {
        let n = from_axis([ao[0] + t * d[0], ao[1] + t * d[1], ao[2] + t * d[2]]);
        let len = dot(n, n).sqrt();
        (t, [n[0] / len, n[1] / len, n[2] / len])
    })
}

/// The knee and the foot of a leg of links `upper` and `lower` hanging from the origin whose foot
/// reaches for (x, z), the knee bent forward.
fn leg(upper: f64, lower: f64, x: f64, z: f64) -> ([f64; 3], [f64; 3]) {
    let d = x.hypot(z).min(0.999 * (upper + lower));
    let knee = ((upper * upper + lower * lower - d * d) / (2.0 * upper * lower)).acos();
    let lift = ((upper * upper + d * d - lower * lower) / (2.0 * upper * d)).acos();
    let hip = (-x).atan2(-z) - lift;
    let shank = hip + (PI - knee);
    let k = [-upper * hip.sin(), 0.0, -upper * hip.cos()];
    (
        k,
        [k[0] - lower * shank.sin(), 0.0, k[2] - lower * shank.cos()],
    )
}

/// The elbow and the hand of an arm that hangs from `shoulder`, swung forward by `swing`.
fn arm_links(arms: &ArmsSpec, shoulder: [f64; 3], swing: f64) -> ([f64; 3], [f64; 3]) {
    let link = |from: [f64; 3], length: f64, angle: f64| {
        let (s, c) = angle.sin_cos();
        [from[0] + length * s, from[1], from[2] - length * c]
    };
    let elbow = link(shoulder, arms.upper_m, swing);
    (elbow, link(elbow, arms.lower_m, swing + arms.bend_rad))
}

/// A shape ready for rays.
#[derive(Clone, Debug)]
struct Shape {
    spec: ShapeSpec,
    // Each part with its material (an index into `Movers::reflectivities`).
    parts: Vec<(Solid, usize)>,
    leg_material: usize,
    arm_material: usize,
    // Everything is within this of the point `bound_z` above the origin.
    bound_z: f64,
    bound_radius: f64,
}

/// Where a mover is: the middle of its footprint on the floor.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MoverState {
    /// Position (z: the floor's height), in metres.
    pub p: [f64; 3],
    /// Heading, in radians, continuous along the path.
    pub yaw: f64,
    /// Distance travelled along the path since the first corner, in metres.
    pub travelled: f64,
    /// Speed, in m/s.
    pub speed: f64,
}

/// One mover and its path.
#[derive(Clone, Debug)]
struct Mover {
    shape: usize,
    path: Vec<[f64; 2]>,
    // Distance along the path at each corner, and the whole length last.
    at: Vec<f64>,
    speed: f64,
    target: f64,
    state: MoverState,
    // At the start and the end of the frame being scanned.
    scan: [MoverState; 2],
}

impl Mover {
    fn point(&self, s: f64) -> [f64; 2] {
        let length = self.at[self.path.len()];
        let s = s.rem_euclid(length);
        let i = self
            .at
            .partition_point(|&a| a <= s)
            .clamp(1, self.path.len())
            - 1;
        let a = self.path[i];
        let b = self.path[(i + 1) % self.path.len()];
        let f = (s - self.at[i]) / (self.at[i + 1] - self.at[i]);
        [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])]
    }

    /// Position and heading at `s` along the path, its corners rounded: the middle and the
    /// direction of the chord from `smooth` behind to `smooth` ahead.
    fn pose(&self, s: f64, smooth: f64) -> ([f64; 2], f64) {
        let a = self.point(s - smooth);
        let b = self.point(s + smooth);
        (
            [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0],
            (b[1] - a[1]).atan2(b[0] - a[0]),
        )
    }
}

/// The platform as movers see it: position, heading, speed, turn rate and radius.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Platform {
    pub p: [f64; 3],
    pub yaw: f64,
    pub v: f64,
    pub w: f64,
    pub radius: f64,
}

/// A footprint: the segment from `half` behind to `half` ahead of a point, and a radius.
#[derive(Clone, Copy)]
struct Footprint {
    p: [f64; 2],
    yaw: f64,
    half: f64,
    radius: f64,
}

impl Footprint {
    /// Free distance between two footprints (negative: they overlap).
    fn gap(&self, other: &Self) -> f64 {
        let ends = |f: &Self| {
            let (s, c) = f.yaw.sin_cos();
            [
                [f.p[0] - f.half * c, f.p[1] - f.half * s],
                [f.p[0] + f.half * c, f.p[1] + f.half * s],
            ]
        };
        let to_segment = |p: [f64; 2], [a, b]: [[f64; 2]; 2]| {
            let ab = [b[0] - a[0], b[1] - a[1]];
            let ap = [p[0] - a[0], p[1] - a[1]];
            let len2 = ab[0] * ab[0] + ab[1] * ab[1];
            let s = if len2 > 0.0 {
                ((ap[0] * ab[0] + ap[1] * ab[1]) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (ap[0] - s * ab[0]).hypot(ap[1] - s * ab[1])
        };
        let (a, b) = (ends(self), ends(other));
        let cross = |o: [f64; 2], p: [f64; 2], q: [f64; 2]| {
            (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
        };
        let crossing = cross(a[0], a[1], b[0]) * cross(a[0], a[1], b[1]) < 0.0
            && cross(b[0], b[1], a[0]) * cross(b[0], b[1], a[1]) < 0.0;
        let apart = if crossing {
            0.0
        } else {
            to_segment(a[0], b)
                .min(to_segment(a[1], b))
                .min(to_segment(b[0], a))
                .min(to_segment(b[1], a))
        };
        apart - self.radius - other.radius
    }

    /// Whether the two are in lanes of their own: parallel, or nearly, with `PASSING_M` between.
    fn passes(&self, other: &Self) -> bool {
        if (other.yaw - self.yaw).sin().abs() > PASSING_SIN {
            return false;
        }
        let (s, c) = self.yaw.sin_cos();
        let (os, oc) = other.yaw.sin_cos();
        let aside = |along: f64| {
            let x = other.p[0] + along * oc - self.p[0];
            let y = other.p[1] + along * os - self.p[1];
            y * c - x * s
        };
        let (a, b) = (aside(-other.half), aside(other.half));
        a * b > 0.0 && a.abs().min(b.abs()) >= self.radius + other.radius + PASSING_M
    }
}

/// The movers of a run.
#[derive(Clone, Debug, Default)]
pub(crate) struct Movers {
    shapes: Vec<Shape>,
    movers: Vec<Mover>,
    /// The materials: every distinct reflectivity.
    pub reflectivities: Vec<f64>,
}

/// What a floor query answers: the height of the floor near a height, at (x, y).
pub(crate) type FloorAt<'a> = &'a dyn Fn(f64, f64, Option<f64>) -> Option<f64>;

impl Movers {
    pub fn new(spec: &MoversSpec, floor: FloorAt) -> Result<Self, String> {
        let mut out = Self::default();
        let mut names = Vec::new();
        for (name, shape) in &spec.shapes {
            let built = out.shape(shape).map_err(|e| format!("shape {name}: {e}"))?;
            names.push(name.as_str());
            out.shapes.push(built);
        }
        for (index, m) in spec.movers.iter().enumerate() {
            let shape = names
                .iter()
                .position(|n| *n == m.shape)
                .ok_or_else(|| format!("mover {index}: no shape {}", m.shape))?;
            let mut at = vec![0.0];
            for (k, a) in m.path.iter().enumerate() {
                let b = m.path[(k + 1) % m.path.len()];
                let step = (b[0] - a[0]).hypot(b[1] - a[1]);
                if step.is_nan() || step <= 1e-6 {
                    return Err(format!("mover {index}: corners {k} and the next coincide"));
                }
                at.push(at[k] + step);
            }
            if m.path.len() < 2 || !m.start_m.is_finite() {
                return Err(format!(
                    "mover {index}: needs a path of two corners or more"
                ));
            }
            if m.speed_m_s.is_nan() || m.speed_m_s < 0.0 {
                return Err(format!("mover {index}: needs a speed"));
            }
            let mut mover = Mover {
                shape,
                path: m.path.clone(),
                at,
                speed: m.speed_m_s,
                target: m.speed_m_s,
                state: MoverState::default(),
                scan: [MoverState::default(); 2],
            };
            let (p, yaw) = mover.pose(m.start_m, out.shapes[shape].spec.smooth_m);
            mover.state = MoverState {
                p: [p[0], p[1], floor(p[0], p[1], None).unwrap_or(0.0)],
                yaw,
                travelled: m.start_m,
                speed: m.speed_m_s,
            };
            mover.scan = [mover.state; 2];
            out.movers.push(mover);
        }
        Ok(out)
    }

    fn material(&mut self, reflectivity: f64) -> usize {
        let known = self.reflectivities.iter().position(|r| *r == reflectivity);
        known.unwrap_or_else(|| {
            self.reflectivities.push(reflectivity);
            self.reflectivities.len() - 1
        })
    }

    fn shape(&mut self, spec: &ShapeSpec) -> Result<Shape, String> {
        if !(spec.radius_m > 0.0 && spec.half_length_m >= 0.0 && spec.smooth_m > 0.0) {
            return Err("needs a radius, a half length and a smoothing distance".into());
        }
        let mut parts = Vec::new();
        let mut top = 0.0_f64;
        for part in &spec.parts {
            parts.push((Solid::new(&part.solid)?, self.material(part.reflectivity)));
            top = top.max(match &part.solid {
                SolidSpec::Taper { z, .. } => z[1],
                SolidSpec::Wheel { center, radius, .. } => center[2] + radius,
                SolidSpec::Capsule { a, b, radius } => a[2].max(b[2]) + radius,
                SolidSpec::Mesh { positions, .. } => {
                    f64::from(positions.chunks_exact(3).map(|p| p[2]).fold(0.0, f32::max))
                }
            });
        }
        let bound_z = top / 2.0;
        let middle = [0.0, 0.0, bound_z];
        let mut bound_radius = spec
            .parts
            .iter()
            .map(|p| Solid::reach(&p.solid, middle))
            .fold(0.0, f64::max);
        let (mut leg_material, mut arm_material) = (0, 0);
        if let Some(gait) = &spec.gait {
            if !(gait.upper_m > 0.0
                && gait.lower_m > 0.0
                && gait.radius_m > 0.0
                && gait.stride_m > 0.0)
            {
                return Err("a gait needs link lengths, a radius and a stride".into());
            }
            leg_material = self.material(gait.reflectivity);
            for leg in &gait.legs {
                let hip = sub(leg.hip, middle);
                let length = gait.upper_m + gait.lower_m + gait.radius_m;
                bound_radius = bound_radius.max(dot(hip, hip).sqrt() + length);
            }
            if let Some(arms) = &gait.arms {
                if !(arms.upper_m > 0.0 && arms.lower_m > 0.0 && arms.radius_m > 0.0) {
                    return Err("arms need link lengths and a radius".into());
                }
                arm_material = self.material(arms.reflectivity);
                for arm in &arms.arms {
                    let shoulder = sub(arm.hip, middle);
                    let length = arms.upper_m + arms.lower_m + arms.radius_m;
                    bound_radius = bound_radius.max(dot(shoulder, shoulder).sqrt() + length);
                }
            }
        }
        Ok(Shape {
            spec: spec.clone(),
            parts,
            leg_material,
            arm_material,
            bound_z,
            bound_radius,
        })
    }

    pub fn is_empty(&self) -> bool {
        self.movers.is_empty()
    }

    /// Every mover's state at the end of the frame scanned last.
    pub fn scanned(&self) -> impl Iterator<Item = &MoverState> {
        self.movers.iter().map(|m| &m.scan[1])
    }

    fn footprint(&self, index: usize, s: f64) -> Footprint {
        let m = &self.movers[index];
        let shape = &self.shapes[m.shape].spec;
        let (p, yaw) = m.pose(s, shape.smooth_m);
        Footprint {
            p,
            yaw,
            half: shape.half_length_m,
            radius: shape.radius_m,
        }
    }

    /// Whether mover `index` gives way to mover `other`.
    fn yields_to(&self, index: usize, other: usize) -> bool {
        let (a, b) = (&self.movers[index], &self.movers[other]);
        if a.path == b.path {
            // The one ahead, by the shorter way round the loop.
            let length = a.at[a.path.len()];
            let ahead = (b.state.travelled - a.state.travelled).rem_euclid(length);
            return ahead < length / 2.0 && ahead > 0.0;
        }
        let priority = |m: &Mover| self.shapes[m.shape].spec.priority;
        let (pa, pb) = (priority(a), priority(b));
        pb > pa || (pb == pa && other < index)
    }

    /// Chooses every mover's speed for the next 0.1 s: the fastest without a conflict over the
    /// horizon, everything else keeping its speed. Where even stopping has one (the mover stands
    /// in the way), the speed that keeps the most room.
    pub fn decide(&mut self, platform: &Platform) {
        let steps = (HORIZON_S / HORIZON_STEP_S) as usize;
        // The platform along the arc it is on.
        let mut path = Vec::with_capacity(steps + 1);
        let (mut p, mut yaw) = ([platform.p[0], platform.p[1]], platform.yaw);
        for _ in 0..=steps {
            path.push(Footprint {
                p,
                yaw,
                half: 0.0,
                radius: platform.radius,
            });
            let mid = yaw + 0.5 * platform.w * HORIZON_STEP_S;
            p[0] += platform.v * HORIZON_STEP_S * mid.cos();
            p[1] += platform.v * HORIZON_STEP_S * mid.sin();
            yaw += platform.w * HORIZON_STEP_S;
        }
        // Every mover at its present speed.
        let ahead: Vec<Vec<Footprint>> = (0..self.movers.len())
            .map(|i| {
                let state = &self.movers[i].state;
                (0..=steps)
                    .map(|k| {
                        let dt = k as f64 * HORIZON_STEP_S;
                        self.footprint(i, state.travelled + state.speed * dt)
                    })
                    .collect()
            })
            .collect();
        let targets: Vec<f64> = (0..self.movers.len())
            .map(|i| {
                let m = &self.movers[i];
                let mut others: Vec<&Vec<Footprint>> = Vec::new();
                // Another storey's platform is not in the way.
                if (platform.p[2] - m.state.p[2]).abs() < 2.0 {
                    others.push(&path);
                }
                for (k, f) in ahead.iter().enumerate() {
                    if k != i && self.yields_to(i, k) {
                        others.push(f);
                    }
                }
                let mut best = (f64::NEG_INFINITY, 0.0);
                for share in SPEED_SHARES {
                    let v = share * m.speed;
                    let mut room = f64::INFINITY;
                    for k in 1..=steps {
                        let dt = k as f64 * HORIZON_STEP_S;
                        let own = self.footprint(i, m.state.travelled + v * dt);
                        for other in &others {
                            if !own.passes(&other[k]) {
                                room = room.min(own.gap(&other[k]));
                            }
                        }
                    }
                    if room >= self.shapes[m.shape].spec.room_m {
                        return v;
                    }
                    if room > best.0 + 1e-9 {
                        best = (room, v);
                    }
                }
                best.1
            })
            .collect();
        for (m, target) in self.movers.iter_mut().zip(targets) {
            m.target = target;
        }
    }

    /// Moves every mover on by `dt` seconds.
    pub fn advance(&mut self, dt: f64, floor: FloorAt) {
        for m in &mut self.movers {
            let shape = &self.shapes[m.shape].spec;
            let a = shape.accel_m_s2 * dt;
            let s = m.state;
            let speed = s.speed + (m.target - s.speed).clamp(-BRAKING * a, a);
            let travelled = s.travelled + speed * dt;
            let (p, yaw) = m.pose(travelled, shape.smooth_m);
            // A kerb is climbed over about 0.1 s, as the platform's floor is.
            let z = floor(p[0], p[1], Some(s.p[2])).unwrap_or(s.p[2]);
            let turn = (yaw - s.yaw + PI).rem_euclid(2.0 * PI) - PI;
            m.state = MoverState {
                p: [p[0], p[1], s.p[2] + 0.05 * (z - s.p[2])],
                yaw: s.yaw + turn,
                travelled,
                speed,
            };
        }
    }

    /// The frame scanned next starts where the last one ended.
    pub fn begin_scan(&mut self) {
        for m in &mut self.movers {
            m.scan[0] = m.scan[1];
        }
    }

    /// The frame scanned next ends with the movers where they are now.
    pub fn end_scan(&mut self) {
        for m in &mut self.movers {
            m.scan[1] = m.state;
        }
    }

    /// Whether a disc that moves from `from` to `to` on the floor at `z` runs into a mover: it
    /// overlaps one, and more than before.
    pub fn block(&self, from: [f64; 2], to: [f64; 2], z: f64, radius: f64) -> bool {
        self.movers.iter().any(|m| {
            let shape = &self.shapes[m.shape].spec;
            let own = Footprint {
                p: [m.state.p[0], m.state.p[1]],
                yaw: m.state.yaw,
                half: shape.half_length_m,
                radius: shape.radius_m,
            };
            let gap = |p| {
                own.gap(&Footprint {
                    p,
                    yaw: 0.0,
                    half: 0.0,
                    radius,
                })
            };
            (z - m.state.p[2]).abs() < 2.0 && gap(to) < 0.0 && gap(to) < gap(from)
        })
    }

    /// The nearest mover along the unit ray emitted at `fraction` (0 to 1) of the frame, within
    /// `max_t`: distance, normal and material.
    pub fn nearest(
        &self,
        o: [f64; 3],
        d: [f64; 3],
        max_t: f64,
        fraction: f64,
    ) -> Option<(f64, [f64; 3], usize)> {
        let mut best: Option<(f64, [f64; 3], usize)> = None;
        let mut limit = max_t;
        for m in &self.movers {
            let shape = &self.shapes[m.shape];
            let [a, b] = &m.scan;
            let mix = |x: f64, y: f64| x + fraction * (y - x);
            let p = [
                mix(a.p[0], b.p[0]),
                mix(a.p[1], b.p[1]),
                mix(a.p[2], b.p[2]),
            ];
            let rel = sub(o, p);
            let v = [-rel[0], -rel[1], shape.bound_z - rel[2]];
            let along = dot(v, d);
            let r = shape.bound_radius;
            if along < -r || along - r > limit || dot(v, v) - along * along > r * r {
                continue;
            }
            let (sin, cos) = mix(a.yaw, b.yaw).sin_cos();
            let into = |v: [f64; 3]| [cos * v[0] + sin * v[1], cos * v[1] - sin * v[0], v[2]];
            let (lo, ld) = (into(rel), into(d));
            let mut take = |hit: Option<(f64, [f64; 3])>, material: usize| {
                if let Some((t, n)) = hit {
                    if t < limit {
                        limit = t;
                        let n = [cos * n[0] - sin * n[1], sin * n[0] + cos * n[1], n[2]];
                        best = Some((t, n, material));
                    }
                }
            };
            for (solid, material) in &shape.parts {
                take(solid.hit(lo, ld, max_t), *material);
            }
            if let Some(g) = &shape.spec.gait {
                let (s, speed) = (mix(a.travelled, b.travelled), mix(a.speed, b.speed));
                let stretch = (speed / 0.25).min(1.0);
                for l in &g.legs {
                    let u = (s / (2.0 * g.stride_m) + l.phase).rem_euclid(1.0);
                    let (x, lift) = if u < 0.5 {
                        (g.stride_m * (0.5 - 2.0 * u), 0.0)
                    } else {
                        let v = 2.0 * u - 1.0;
                        (g.stride_m * (v - 0.5), g.lift_m * (PI * v).sin())
                    };
                    let (knee, foot) =
                        leg(g.upper_m, g.lower_m, stretch * x, stretch * lift - g.drop_m);
                    let at = |p: [f64; 3]| [l.hip[0] + p[0], l.hip[1] + p[1], l.hip[2] + p[2]];
                    let (knee, foot) = (at(knee), at(foot));
                    let r = g.radius_m;
                    take(
                        capsule_hit(lo, ld, max_t, l.hip, knee, r),
                        shape.leg_material,
                    );
                    take(
                        capsule_hit(lo, ld, max_t, knee, foot, 0.75 * r),
                        shape.leg_material,
                    );
                }
                if let Some(arms) = &g.arms {
                    for arm in &arms.arms {
                        let u = s / (2.0 * g.stride_m) + arm.phase;
                        let swing = -stretch * arms.swing_rad * (2.0 * PI * u).cos();
                        let (elbow, hand) = arm_links(arms, arm.hip, swing);
                        let r = arms.radius_m;
                        take(
                            capsule_hit(lo, ld, max_t, arm.hip, elbow, r),
                            shape.arm_material,
                        );
                        take(
                            capsule_hit(lo, ld, max_t, elbow, hand, 0.8 * r),
                            shape.arm_material,
                        );
                    }
                }
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit(v: [f64; 3]) -> [f64; 3] {
        let n = dot(v, v).sqrt();
        [v[0] / n, v[1] / n, v[2] / n]
    }

    /// Signed distance-like test: whether `p` is inside the solid.
    fn inside(solid: &Solid, p: [f64; 3]) -> bool {
        match solid {
            Solid::Convex(planes) => planes.iter().all(|(n, offset)| dot(*n, p) <= *offset),
            Solid::Capsule { a, b, radius } => {
                let ab = sub(*b, *a);
                let len2 = dot(ab, ab);
                let s = if len2 > 0.0 {
                    (dot(sub(p, *a), ab) / len2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let c = [a[0] + s * ab[0], a[1] + s * ab[1], a[2] + s * ab[2]];
                dot(sub(p, c), sub(p, c)) <= radius * radius
            }
            Solid::Mesh(_) => unreachable!("meshes are compared with the solid they copy"),
        }
    }

    #[test]
    fn rays_hit_the_parts_where_marching_along_them_does() {
        let specs = [
            SolidSpec::Taper {
                z: [0.3, 1.1],
                x0: [-1.0, 1.2],
                y0: [-0.6, 0.6],
                x1: [-0.7, 0.4],
                y1: [-0.5, 0.45],
            },
            SolidSpec::Wheel {
                center: [0.4, -0.2, 0.5],
                radius: 0.45,
                width: 0.3,
            },
            SolidSpec::Capsule {
                a: [-0.3, 0.1, 0.2],
                b: [0.4, -0.2, 1.3],
                radius: 0.25,
            },
            SolidSpec::Capsule {
                a: [0.1, 0.1, 0.6],
                b: [0.1, 0.1, 0.6],
                radius: 0.4,
            },
        ];
        for (k, spec) in specs.iter().enumerate() {
            let solid = Solid::new(spec).unwrap();
            let reach = Solid::reach(spec, [0.0; 3]);
            let mut hits = 0;
            for i in 0..400 {
                let a = f64::from(i) * 2.399_963;
                let z = f64::from(i) / 200.0 - 1.0;
                let o = [3.0 * a.cos(), 3.0 * a.sin(), 0.7 + 2.0 * z];
                let to = [0.5 * (a * 1.7).sin(), 0.5 * (a * 2.3).cos(), 0.6 + 0.4 * z];
                let d = unit(sub(to, o));
                let at = |t: f64| [o[0] + t * d[0], o[1] + t * d[1], o[2] + t * d[2]];
                let marched = (0..12_000)
                    .map(|j| f64::from(j) * 5e-4)
                    .find(|&t| inside(&solid, at(t)));
                match (solid.hit(o, d, 6.0), marched) {
                    (Some((t, n)), Some(m)) => {
                        assert!((t - m).abs() < 1e-3, "part {k}, ray {i}: {t} or {m}");
                        assert!((dot(n, n) - 1.0).abs() < 1e-9 && dot(n, d) < 0.0);
                        let p = at(t);
                        assert!(dot(p, p).sqrt() <= reach + 1e-9, "beyond its reach");
                        hits += 1;
                    }
                    (None, None) => {}
                    // Grazing rays may slip between two marching steps.
                    (Some((t, _)), None) => assert!(!inside(&solid, at(t + 3e-3)), "ray {i}"),
                    (None, Some(m)) => panic!("part {k}, ray {i}: missed a hit at {m}"),
                }
                assert!(solid.hit(o, d, 0.5).is_none(), "beyond the ray's length");
            }
            assert!(hits > 100, "part {k}: {hits} hits");
        }
        assert!(Solid::new(&SolidSpec::Wheel {
            center: [0.0; 3],
            radius: 0.0,
            width: 0.1
        })
        .is_err());
    }

    #[test]
    fn a_mesh_part_is_hit_as_the_taper_it_copies() {
        let (x, y, z) = ([-1.0, 1.2], [-0.6, 0.6], [0.3, 1.1]);
        let taper = SolidSpec::Taper {
            z,
            x0: x,
            y0: y,
            x1: x,
            y1: y,
        };
        let mut positions = Vec::new();
        for k in 0..8 {
            positions.extend([x[k & 1] as f32, y[(k >> 1) & 1] as f32, z[k >> 2] as f32]);
        }
        let mesh = SolidSpec::Mesh {
            positions,
            indices: [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ]
            .iter()
            .flat_map(|q| [q[0], q[1], q[2], q[0], q[2], q[3]])
            .collect(),
        };
        assert!((Solid::reach(&mesh, [0.0; 3]) - Solid::reach(&taper, [0.0; 3])).abs() < 1e-6);
        let (mesh, taper) = (Solid::new(&mesh).unwrap(), Solid::new(&taper).unwrap());
        let mut hits = 0;
        for i in 0..400 {
            let a = f64::from(i) * 2.399_963;
            let o = [4.0 * a.cos(), 4.0 * a.sin(), f64::from(i % 20) * 0.15];
            let d = unit(sub([(a * 1.7).sin(), 0.7 * (a * 2.3).cos(), 0.8], o));
            match (mesh.hit(o, d, 9.0), taper.hit(o, d, 9.0)) {
                (Some((t, n)), Some((u, m))) => {
                    assert!((t - u).abs() < 1e-5 && dot(n, m) > 0.999, "ray {i}");
                    hits += 1;
                }
                (None, None) => {}
                (a, b) => panic!("ray {i}: {a:?} or {b:?}"),
            }
        }
        assert!(hits > 100, "{hits} hits");
        let bad = |positions, indices| Solid::new(&SolidSpec::Mesh { positions, indices }).is_err();
        assert!(bad(vec![0.0; 9], vec![0, 1, 3]) && bad(vec![], vec![]));
    }

    #[test]
    fn arms_swing_against_the_legs() {
        let arms = ArmsSpec {
            arms: Vec::new(),
            upper_m: 0.3,
            lower_m: 0.3,
            radius_m: 0.05,
            swing_rad: 0.4,
            bend_rad: 0.3,
            reflectivity: 0.4,
        };
        let shoulder = [0.0, 0.2, 1.4];
        let (elbow, hand) = arm_links(&arms, shoulder, 0.0);
        assert!(elbow[0].abs() < 1e-9 && (elbow[2] - 1.1).abs() < 1e-9 && hand[0] > 0.05);
        let (elbow, _) = arm_links(&arms, shoulder, -0.4);
        assert!(elbow[0] < -0.1 && elbow[1] == 0.2);
        // Beside the body only an arm is in the way of the ray.
        let spec = |arms: &str| {
            let json = format!(
                r#"{{"shapes":{{"p":{{"radius_m":0.3,"parts":[],"gait":{{"legs":[],"upper_m":0.4,
                "lower_m":0.4,"radius_m":0.07,"stride_m":0.6,"lift_m":0.1,"drop_m":0.8{arms}}}}}}},
                "movers":[{{"shape":"p","path":[[0,0],[9,0],[9,9]],"start_m":4,"speed_m_s":1}}]}}"#
            );
            Movers::new(&serde_json::from_str(&json).unwrap(), &|_, _, _| Some(0.0)).unwrap()
        };
        let hit = |m: &Movers| m.nearest([4.0, 5.0, 1.25], [0.0, -1.0, 0.0], 9.0, 0.0);
        assert!(hit(&spec("")).is_none());
        let with = r#","arms":{"arms":[{"hip":[0,0.2,1.4],"phase":0}],"upper_m":0.3,"lower_m":0.3,
            "radius_m":0.05,"swing_rad":0.4,"bend_rad":0.3}"#;
        let (t, _, _) = hit(&spec(with)).unwrap();
        assert!((4.75 - 1e-9..4.8).contains(&t), "{t}");
    }

    #[test]
    fn a_leg_reaches_its_foot_with_the_knee_in_front() {
        for (x, z) in [(0.0, -0.8), (0.3, -0.75), (-0.3, -0.7)] {
            let (knee, foot) = leg(0.43, 0.43, x, z);
            assert!((foot[0] - x).abs() < 1e-9 && (foot[2] - z).abs() < 1e-9);
            assert!((dot(knee, knee).sqrt() - 0.43).abs() < 1e-9);
            // In front of the line from the hip to the foot.
            assert!(knee[0] > x * knee[2] / z, "{knee:?}");
        }
    }

    fn shape(half: f64, radius: f64, priority: u8) -> ShapeSpec {
        ShapeSpec {
            half_length_m: half,
            radius_m: radius,
            smooth_m: 0.5,
            accel_m_s2: 1.5,
            room_m: 0.6,
            priority,
            parts: vec![PartSpec {
                solid: SolidSpec::Taper {
                    z: [0.1, 1.5],
                    x0: [-half - radius, half + radius],
                    y0: [-radius, radius],
                    x1: [-half - radius, half + radius],
                    y1: [-radius, radius],
                },
                reflectivity: 0.5,
            }],
            gait: None,
        }
    }

    fn movers(list: &[(&str, Vec<[f64; 2]>, f64, f64)]) -> Movers {
        let spec = MoversSpec {
            shapes: BTreeMap::from([
                ("person".to_string(), shape(0.0, 0.25, 0)),
                ("car".to_string(), shape(1.2, 0.9, 2)),
            ]),
            movers: list
                .iter()
                .map(|(shape, path, start_m, speed_m_s)| MoverSpec {
                    shape: (*shape).to_string(),
                    path: path.clone(),
                    start_m: *start_m,
                    speed_m_s: *speed_m_s,
                })
                .collect(),
        };
        Movers::new(&spec, &|_, _, _| Some(0.0)).unwrap()
    }

    /// Runs `seconds`; the platform goes along x at `v`. Returns the least gap to the platform and
    /// between the first two movers.
    fn drive(movers: &mut Movers, platform: &mut Platform, seconds: f64) -> [f64; 2] {
        let mut least = [f64::INFINITY; 2];
        for _ in 0..(seconds * 10.0) as usize {
            movers.decide(platform);
            for _ in 0..20 {
                movers.advance(0.005, &|_, _, _| Some(0.0));
                platform.p[0] += platform.v * 0.005;
            }
            let own = Footprint {
                p: [platform.p[0], platform.p[1]],
                yaw: 0.0,
                half: 0.0,
                radius: platform.radius,
            };
            let print = |i: usize| movers.footprint(i, movers.movers[i].state.travelled);
            for i in 0..movers.movers.len() {
                least[0] = least[0].min(print(i).gap(&own));
            }
            if movers.movers.len() > 1 {
                least[1] = least[1].min(print(0).gap(&print(1)));
            }
        }
        least
    }

    const LOOP: [[f64; 2]; 4] = [[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]];

    fn platform(x: f64, y: f64, v: f64) -> Platform {
        Platform {
            p: [x, y, 0.0],
            yaw: 0.0,
            v,
            w: 0.0,
            radius: 0.4,
        }
    }

    #[test]
    fn a_car_waits_behind_the_platform_and_goes_on_when_it_has_gone() {
        let mut m = movers(&[("car", LOOP.to_vec(), 5.0, 4.0)]);
        let mut p = platform(20.0, 0.0, 0.0);
        let [gap, _] = drive(&mut m, &mut p, 15.0);
        assert!((0.3..2.0).contains(&gap), "stops {gap} m short");
        assert!(m.movers[0].state.speed < 0.05);
        // It follows at the platform's speed, then goes its own once the way is clear.
        p.v = 1.0;
        let [gap, _] = drive(&mut m, &mut p, 10.0);
        let speed = m.movers[0].state.speed;
        assert!(gap > 0.3 && (0.5..1.6).contains(&speed), "{gap} {speed}");
        p.p[1] = -20.0;
        drive(&mut m, &mut p, 5.0);
        assert!((m.movers[0].state.speed - 4.0).abs() < 1e-9);
    }

    #[test]
    fn a_car_overtakes_in_the_next_lane_but_not_in_its_own_or_too_close() {
        let path = vec![[0.0, 0.0], [400.0, 0.0], [400.0, 60.0], [0.0, 60.0]];
        // 3.5 m between the lanes' centres, as in the tunnel; then half of the platform's lane.
        for (aside, overtakes) in [(3.5, true), (-3.5, true), (1.6, false), (0.0, false)] {
            let mut m = movers(&[("car", path.clone(), 5.0, 5.0)]);
            let mut p = platform(25.0, aside, 3.0);
            let [gap, _] = drive(&mut m, &mut p, 40.0);
            let ahead = m.movers[0].state.p[0] - p.p[0];
            assert_eq!(ahead > 10.0, overtakes, "{aside} m aside: {ahead} m ahead");
            assert!(gap > 0.3, "{aside} m aside: {gap} m");
        }
    }

    #[test]
    fn a_person_waits_for_a_car_and_the_platform_and_then_crosses() {
        // Crosses y = 0 at x = 20 as the car gets there.
        let across = vec![[20.0, -8.0], [20.0, 8.0], [25.0, 8.0], [25.0, -8.0]];
        for start in [2.0, 4.0, 5.0, 6.0, 7.0] {
            let mut m = movers(&[
                ("person", across.clone(), start, 1.3),
                ("car", LOOP.to_vec(), 5.0, 4.0),
            ]);
            let mut p = platform(-5.0, 0.0, 2.0);
            let [platform_gap, car_gap] = drive(&mut m, &mut p, 30.0);
            assert!(
                car_gap > 0.2,
                "start {start}: the car passes at {car_gap} m"
            );
            assert!(platform_gap > 0.2, "start {start}: {platform_gap} m");
            assert!(
                m.movers[0].state.travelled > 9.0,
                "start {start}: it crossed"
            );
        }
    }

    #[test]
    fn walkers_on_one_path_keep_apart_and_specs_are_checked() {
        let mut m = movers(&[
            ("person", LOOP.to_vec(), 0.0, 1.6),
            ("person", LOOP.to_vec(), 4.0, 0.8),
        ]);
        let [_, gap] = drive(&mut m, &mut platform(0.0, -50.0, 0.0), 30.0);
        assert!(gap > 0.3, "{gap}");
        let bad = |json: &str| {
            let spec: MoversSpec = serde_json::from_str(json).unwrap();
            Movers::new(&spec, &|_, _, _| None).unwrap_err()
        };
        let e = bad(r#"{"movers":[{"shape":"ufo","path":[[0,0],[1,0]],"speed_m_s":1}]}"#);
        assert!(e.contains("no shape ufo"), "{e}");
        let shapes = r#"{"shapes":{"a":{"radius_m":0.3,"parts":[]}},"movers":[{"shape":"a","path":PATH,"speed_m_s":1}]}"#;
        let e = bad(&shapes.replace("PATH", "[[0,0],[0,0]]"));
        assert!(e.contains("coincide"), "{e}");
        let e = bad(&shapes.replace("PATH", "[]"));
        assert!(e.contains("two corners"), "{e}");
    }
}
