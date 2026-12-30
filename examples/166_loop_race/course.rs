//! The course: a closed road in the sky that loops, corkscrews and banks.
//!
//! The road is a moving frame `(t, n, b)`: forward, out of the surface, and to
//! the right. It is built by turning that frame at chosen rates per meter, the
//! way a roller coaster is designed, and closed by a smooth curve whose twist
//! is spread along it. The rates are then measured from the frames, so the
//! cars drive the road that is drawn.

use rne_math::{Quat, Vec3};

/// Road width, in meters.
pub(crate) const WIDTH_M: f64 = 14.0;
/// Spacing of the road samples.
pub(crate) const STEP_M: f64 = 0.5;

/// One road sample.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sample {
    pub(crate) position: Vec3,
    pub(crate) forward: Vec3,
    pub(crate) normal: Vec3,
    pub(crate) right: Vec3,
    /// Turning rates of the frame about `(forward, normal, right)`, in rad/m.
    pub(crate) twist: f64,
    pub(crate) yaw: f64,
    pub(crate) pitch: f64,
    /// Changes of `twist` and `yaw` per meter.
    pub(crate) twist_rate: f64,
    pub(crate) yaw_rate: f64,
}

/// The road under a point `offset_m` right of its middle, in world axes.
///
/// With `p(s, d) = c(s) + d b(s)`, a car's acceleration is
/// `s'' p_s + s'^2 p_ss + 2 s' d' b_s + d'' b`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Surface {
    /// Meters travelled there per meter of course, `|p_s|`.
    pub(crate) stretch: f64,
    /// Unit direction of travel and unit surface normal.
    pub(crate) along: Vec3,
    pub(crate) up: Vec3,
    /// `p_ss` and `b_s`.
    pub(crate) bend: Vec3,
    pub(crate) turn: Vec3,
}

impl Sample {
    pub(crate) fn surface(&self, offset_m: f64) -> Surface {
        let world = |v: Vec3| self.forward * v.x + self.normal * v.y + self.right * v.z;
        // Frame derivatives with w = (twist, yaw, pitch):
        // t' = pitch n - yaw b, n' = twist b - pitch t, b' = yaw t - twist n.
        let reach = 1.0 + offset_m * self.yaw;
        let lean = -offset_m * self.twist;
        let stretch = reach.hypot(lean);
        Surface {
            stretch,
            along: world(Vec3::new(reach, lean, 0.0) / stretch),
            up: world(Vec3::new(-lean, reach, 0.0) / stretch),
            bend: world(Vec3::new(
                offset_m * self.yaw_rate - lean * self.pitch,
                reach * self.pitch - offset_m * self.twist_rate,
                lean * self.twist - reach * self.yaw,
            )),
            turn: world(Vec3::new(self.yaw, -self.twist, 0.0)),
        }
    }

    pub(crate) fn point(&self, offset_m: f64) -> Vec3 {
        self.position + self.right * offset_m
    }
}

/// A point in space against the road.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Located {
    pub(crate) s_m: f64,
    pub(crate) offset_m: f64,
    /// Along the road's normal.
    pub(crate) height_m: f64,
    pub(crate) sample: Sample,
}

/// A named stretch of the course.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Section {
    pub(crate) name: &'static str,
    pub(crate) from_m: f64,
    pub(crate) to_m: f64,
}

pub(crate) struct Course {
    pub(crate) samples: Vec<Sample>,
    pub(crate) sections: Vec<Section>,
}

/// The frame being turned while the road is laid.
struct Layer {
    position: Vec3,
    rotation: Quat,
    frames: Vec<(Vec3, Quat)>,
    sections: Vec<Section>,
}

/// Rises from zero over the first `ramp` of the way and falls over the last.
fn ease(u: f64, ramp: f64) -> f64 {
    let edge = (u.min(1.0 - u) / ramp).clamp(0.0, 1.0);
    edge * edge * (3.0 - 2.0 * edge)
}

impl Layer {
    /// Lays `length_m` of road while turning the frame. `rate` gives the
    /// turn per step, in the road's own axes, for its share of the whole.
    fn lay(&mut self, length_m: f64, ramp: f64, turn: impl Fn(Quat) -> Vec3) {
        let steps = (length_m / STEP_M).round().max(1.0) as usize;
        let weight: Vec<f64> = (0..steps)
            .map(|i| ease((i as f64 + 0.5) / steps as f64, ramp))
            .collect();
        let total: f64 = weight.iter().sum();
        for w in weight {
            self.advance(|rotation| turn(rotation) * (w / total));
        }
    }

    /// One step of road, turning the frame by `turn` in its own axes.
    fn advance(&mut self, turn: impl Fn(Quat) -> Vec3) {
        let half = rotation_of(turn(self.rotation) * 0.5);
        let middle = self.rotation * half;
        self.position += middle * Vec3::X * STEP_M;
        self.rotation = (middle * half).normalize();
        self.frames.push((self.position, self.rotation));
    }

    fn length_m(&self) -> f64 {
        (self.frames.len() - 1) as f64 * STEP_M
    }

    fn straight(&mut self, length_m: f64) {
        self.lay(length_m, 0.5, |_| Vec3::ZERO);
    }

    /// Turns in the road's own axes: roll, yaw, pitch, in radians.
    fn bend(&mut self, length_m: f64, roll: f64, yaw: f64, pitch: f64) {
        self.lay(length_m, 0.4, |_| Vec3::new(roll, yaw, pitch));
    }

    /// One whole turn about an axis `slant_rad` off the road's right: a loop
    /// that comes out beside where it went in, or, slanted far, a corkscrew.
    fn helix(&mut self, name: &'static str, length_m: f64, slant_rad: f64, ramp: f64) {
        let from_m = self.length_m();
        let turn = std::f64::consts::TAU;
        self.lay(length_m, ramp, |_| {
            Vec3::new(turn * slant_rad.sin(), 0.0, turn * slant_rad.cos())
        });
        self.sections.push(Section {
            name,
            from_m,
            to_m: self.length_m(),
        });
    }

    /// Turns about the vertical, banked in step with the turn: the bank and
    /// the turning rate rise together, hold, and fall together. Positive
    /// angles turn right.
    fn banked(&mut self, name: &'static str, angle_rad: f64, radius_m: f64, bank_rad: f64) {
        const RAMP: f64 = 0.3;
        let from_m = self.length_m();
        // The eased ends count half, so this length gives the radius asked.
        let steps = (radius_m * angle_rad.abs() / (1.0 - RAMP) / STEP_M).round() as usize;
        let share: Vec<f64> = (0..=steps)
            .map(|i| ease(i as f64 / steps as f64, RAMP))
            .collect();
        let total: f64 = share.iter().sum();
        let bank = angle_rad.signum() * bank_rad;
        for pair in share.windows(2) {
            let middle = 0.5 * (pair[0] + pair[1]);
            let roll = bank * (pair[1] - pair[0]);
            self.advance(|rotation| {
                Vec3::X * roll + rotation.inverse() * (Vec3::Y * (-angle_rad * middle / total))
            });
        }
        self.sections.push(Section {
            name,
            from_m,
            to_m: self.length_m(),
        });
    }

    /// Joins the road back to its start with a smooth curve.
    fn close(&mut self) {
        let (p0, r0) = self.frames[self.frames.len() - 1];
        let (p1, r1) = self.frames[0];
        let reach = (p1 - p0).length() * 1.15;
        let (m0, m1) = (r0 * Vec3::X * reach, r1 * Vec3::X * reach);
        // A quintic with no curvature at either end, sampled finely.
        let at = |u: f64| {
            let (u3, u4, u5) = (u.powi(3), u.powi(4), u.powi(5));
            p0 * (1.0 - 10.0 * u3 + 15.0 * u4 - 6.0 * u5)
                + m0 * (u - 6.0 * u3 + 8.0 * u4 - 3.0 * u5)
                + m1 * (-4.0 * u3 + 7.0 * u4 - 3.0 * u5)
                + p1 * (10.0 * u3 - 15.0 * u4 + 6.0 * u5)
        };
        let fine: Vec<Vec3> = (0..=20_000).map(|i| at(f64::from(i) / 20_000.0)).collect();
        let mut lengths = vec![0.0];
        for pair in fine.windows(2) {
            lengths.push(lengths[lengths.len() - 1] + (pair[1] - pair[0]).length());
        }
        let total = lengths[lengths.len() - 1];
        let steps = (total / STEP_M).round() as usize;
        // Carry the frame along without twisting it, then spread what twist
        // is left over the whole curve.
        let mut points = Vec::with_capacity(steps + 1);
        let mut cursor = 0;
        for k in 0..=steps {
            let s = total * k as f64 / steps as f64;
            while cursor + 2 < lengths.len() && lengths[cursor + 1] < s {
                cursor += 1;
            }
            let t = (s - lengths[cursor]) / (lengths[cursor + 1] - lengths[cursor]);
            points.push(fine[cursor] + (fine[cursor + 1] - fine[cursor]) * t);
        }
        let mut carried = vec![r0];
        for k in 1..=steps {
            let forward = if k == steps {
                r1 * Vec3::X
            } else {
                (points[k + 1] - points[k - 1]).normalize()
            };
            let previous = carried[k - 1];
            let swing = Quat::from_rotation_arc(previous * Vec3::X, forward);
            carried.push((swing * previous).normalize());
        }
        let left_over = carried[steps].inverse() * r1;
        let twist = 2.0 * left_over.x.atan2(left_over.w);
        let twist =
            (twist + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
        for k in 1..steps {
            let u = k as f64 / steps as f64;
            let share = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
            self.frames
                .push((points[k], carried[k] * Quat::from_rotation_x(twist * share)));
        }
    }
}

fn rotation_of(omega: Vec3) -> Quat {
    let angle = omega.length();
    if angle < 1.0e-12 {
        Quat::IDENTITY
    } else {
        Quat::from_axis_angle(omega / angle, angle)
    }
}

impl Course {
    pub(crate) fn build() -> Self {
        let deg = std::f64::consts::PI / 180.0;
        let start = (Vec3::new(0.0, 46.0, 0.0), Quat::IDENTITY);
        let mut road = Layer {
            position: start.0,
            rotation: start.1,
            frames: vec![start],
            sections: Vec::new(),
        };
        road.straight(260.0);
        road.helix("loop", 156.0, 9.5 * deg, 0.36);
        road.straight(40.0);
        road.bend(40.0, 0.0, 0.0, 16.0 * deg);
        road.banked("high bank", 180.0 * deg, 52.0, 62.0 * deg);
        road.bend(64.0, 0.0, 0.0, -16.0 * deg);
        road.straight(50.0);
        road.helix("corkscrew", 190.0, 34.0 * deg, 0.25);
        road.straight(40.0);
        road.helix("second loop", 150.0, -9.5 * deg, 0.36);
        road.straight(60.0);
        road.bend(120.0, 0.0, 0.0, -22.0 * deg);
        road.straight(80.0);
        road.bend(60.0, 0.0, 0.0, 14.0 * deg);
        road.banked("drop bank", 180.0 * deg, 56.0, 62.0 * deg);
        road.bend(50.0, 0.0, 0.0, 8.0 * deg);
        road.close();
        let samples = measure(&road.frames);
        Self {
            samples,
            sections: road.sections,
        }
    }

    pub(crate) fn length_m(&self) -> f64 {
        self.samples.len() as f64 * STEP_M
    }

    /// The road at `s_m` along the course, between samples.
    pub(crate) fn at(&self, s_m: f64) -> Sample {
        let n = self.samples.len();
        let x = s_m.rem_euclid(self.length_m()) / STEP_M;
        let (i, t) = (x as usize % n, x.fract());
        let (a, b) = (&self.samples[i], &self.samples[(i + 1) % n]);
        let mix = |p: f64, q: f64| p + (q - p) * t;
        let forward = a.forward.lerp(b.forward, t).normalize();
        let normal = a.normal.lerp(b.normal, t);
        let right = forward.cross(normal).normalize();
        Sample {
            position: a.position.lerp(b.position, t),
            forward,
            normal: right.cross(forward),
            right,
            twist: mix(a.twist, b.twist),
            yaw: mix(a.yaw, b.yaw),
            pitch: mix(a.pitch, b.pitch),
            twist_rate: mix(a.twist_rate, b.twist_rate),
            yaw_rate: mix(a.yaw_rate, b.yaw_rate),
        }
    }

    /// The place on the road square under or over a point, near `near_m`.
    pub(crate) fn locate(&self, point: Vec3, near_m: f64) -> Located {
        let mut s_m = near_m;
        let mut round = 0;
        loop {
            let sample = self.at(s_m);
            let from = point - sample.position;
            let (offset_m, height_m) = (from.dot(sample.right), from.dot(sample.normal));
            round += 1;
            if round == 4 {
                return Located {
                    s_m,
                    offset_m,
                    height_m,
                    sample,
                };
            }
            let per_meter = 1.0 + offset_m * sample.yaw - height_m * sample.pitch;
            s_m += (from.dot(sample.forward) / per_meter.max(0.2)).clamp(-5.0, 5.0);
        }
    }

    /// Signed distance along the course from `a_m` to `b_m`, the short way.
    pub(crate) fn ahead(&self, a_m: f64, b_m: f64) -> f64 {
        let length = self.length_m();
        (b_m - a_m + 0.5 * length).rem_euclid(length) - 0.5 * length
    }
}

/// Reads the turning rates off the frames, averaged over a few meters.
fn measure(frames: &[(Vec3, Quat)]) -> Vec<Sample> {
    let n = frames.len();
    let raw: Vec<Vec3> = (0..n)
        .map(|i| {
            let turn = (frames[i].1.inverse() * frames[(i + 1) % n].1).normalize();
            let turn = if turn.w < 0.0 { -turn } else { turn };
            Vec3::new(turn.x, turn.y, turn.z) * (2.0 / STEP_M)
        })
        .collect();
    let average = |values: &[Vec3], reach: usize| -> Vec<Vec3> {
        (0..n)
            .map(|i| {
                (0..=2 * reach)
                    .map(|k| values[(i + n + k - reach) % n])
                    .fold(Vec3::ZERO, |sum, v| sum + v)
                    / (2 * reach + 1) as f64
            })
            .collect()
    };
    let rates = average(&average(&raw, 4), 4);
    let slope = |i: usize| (rates[(i + 4) % n] - rates[(i + n - 4) % n]) / (8.0 * STEP_M);
    (0..n)
        .map(|i| Sample {
            position: frames[i].0,
            forward: frames[i].1 * Vec3::X,
            normal: frames[i].1 * Vec3::Y,
            right: frames[i].1 * Vec3::Z,
            twist: rates[i].x,
            yaw: rates[i].y,
            pitch: rates[i].z,
            twist_rate: slope(i).x,
            yaw_rate: slope(i).y,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_road_closes_and_its_rates_match_its_shape() {
        let course = Course::build();
        let n = course.samples.len();
        for i in 0..n {
            let (a, b) = (course.samples[i], course.samples[(i + 1) % n]);
            let step = b.position - a.position;
            assert!(
                (step.length() - STEP_M).abs() < 0.03,
                "gap at {i}: {step:?}"
            );
            assert!(a.normal.dot(b.normal) > 0.995, "the road snaps at {i}");
        }
        // Second difference of the drawn edge against the analytic surface.
        let k = 16;
        for i in (0..n).step_by(7) {
            for offset in [-5.0, 0.0, 5.0] {
                let p = |j: usize| course.samples[j % n].point(offset);
                let h = k as f64 * STEP_M;
                let drawn = (p(i + n + k) + p(i + n - k) - p(i) * 2.0) / (h * h);
                let model = course.samples[i].surface(offset).bend;
                assert!(
                    (drawn - model).length() < 0.008,
                    "{i} {offset}: {drawn:?} {model:?}"
                );
            }
        }
    }
}
