//! Lamps and a window, mirrored in the drawers' plastic and the table top.

use crate::camera::{focal_px, SIZE};
use crate::room::{CLEAR, WHITE};
use rne_core::DeterministicRng;
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{RenderSceneItem, VisualShape};
use rne_render_cpu::CpuRenderOutput;

/// Part of the light that a sheet of plastic and the table's coat send back
/// when it falls on them straight; at a slant it is more.
const SHEET: f64 = 0.08;
const COAT: f64 = 0.04;
/// How much the plastic and the table blur what they mirror, in radians.
const SHEET_BLUR: f64 = 0.01;
const COAT_BLUR: f64 = 0.12;
/// Height of the lamps, and how long and wide they are.
const CEILING_M: f64 = 2.5;
const LAMP_M: [f64; 2] = [1.2, 0.3];
/// From one lamp to the next.
const APART_M: f64 = 1.6;
/// How far off the window is, and its sides.
const WALL_M: f64 = 3.2;
const WINDOW_M: [f64; 2] = [1.4, 2.0];
/// The robot itself, that stands before the window: how wide and how high.
const ROBOT_M: [f64; 2] = [0.2, 1.3];

/// A bright rectangle.
#[derive(Clone, Copy, Debug)]
struct Lamp {
    middle: Vec3,
    /// From its middle to its sides, square to each other.
    sides: [Vec3; 2],
    /// White paper in the room's light is about 1.
    light: f64,
}

/// What a pixel gets on top of a thing's own color.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Glare {
    pub(crate) light: f64,
    /// How far away the mirrored lamp seems.
    pub(crate) depth_m: f64,
}

impl Glare {
    /// This glare on a sheet that lets a part of the light behind it through.
    pub(crate) fn over(self, behind: Self, passes: f64) -> Self {
        let through = behind.light * passes;
        Self {
            light: self.light + through,
            depth_m: if self.light > through {
                self.depth_m
            } else {
                behind.depth_m
            },
        }
    }
}

/// The bright things of a room.
#[derive(Clone, Debug)]
pub(crate) struct Lamps(Vec<Lamp>);

impl Lamps {
    /// Rows of lamps on the ceiling, and a window on any side but the wall's.
    pub(crate) fn new(seed: u64) -> Self {
        let mut dice = DeterministicRng::new(seed ^ 0x61A2_E000);
        let mut about = |middle: f64, by: f64| middle + dice.uniform_f64(-by, by);
        let shift = Vec3::new(about(0.0, 0.7), CEILING_M, about(0.0, 0.7));
        let light = about(20.0, 10.0);
        let mut lamps = Vec::new();
        for row in -1..=3 {
            for column in -1..=1 {
                let at = Vec3::new(f64::from(row), 0.0, f64::from(column));
                lamps.push(Lamp {
                    middle: shift + at * APART_M,
                    sides: [Vec3::Z * 0.5 * LAMP_M[0], Vec3::X * 0.5 * LAMP_M[1]],
                    light,
                });
            }
        }
        // From straight ahead by the right to straight behind.
        let toward = Quat::from_rotation_y(-about(0.5, 0.5) * std::f64::consts::PI) * Vec3::X;
        lamps.push(Lamp {
            middle: toward * WALL_M + Vec3::Y * (0.5 * WINDOW_M[1] + 0.3),
            sides: [
                toward.cross(Vec3::Y) * 0.5 * WINDOW_M[0],
                Vec3::Y * 0.5 * WINDOW_M[1],
            ],
            light: about(8.0, 7.0),
        });
        Self(lamps)
    }

    /// The glare on each pixel of a picture taken from `view`.
    pub(crate) fn glare(
        &self,
        picture: &CpuRenderOutput,
        items: &[RenderSceneItem],
        view: &Transform3,
    ) -> Vec<Glare> {
        let kinds: Vec<Option<[f64; 2]>> = items.iter().map(gloss).collect();
        let focal = focal_px();
        let half = [SIZE.0, SIZE.1].map(|side| 0.5 * f64::from(side));
        let mut out = vec![Glare::default(); picture.item_ids.len()];
        for (pixel, glare) in out.iter_mut().enumerate() {
            let item = picture.item_ids[pixel] as usize;
            let Some([part, blur]) = kinds.get(item).copied().flatten() else {
                continue;
            };
            let (column, row) = (pixel as u32 % SIZE.0, pixel as u32 / SIZE.0);
            let right = (f64::from(column) + 0.5 - half[0]) / focal;
            let up = (half[1] - f64::from(row) - 0.5) / focal;
            let depth = f64::from(picture.depth.depth_m[pixel]);
            let ray = view.rotation * Vec3::new(right, up, -1.0) * depth;
            let at = view.translation + ray;
            let toward = ray.normalize();
            let normal = face(&items[item], at);
            let straight = toward.dot(normal).abs().min(1.0);
            let back = toward - normal * (2.0 * toward.dot(normal));
            let sent = part + (1.0 - part) * (1.0 - straight).powi(5);
            for lamp in &self.0 {
                if let Some((way, share)) = lamp.met(at, back, blur) {
                    if !hides(view.translation, at, back) && sent * share * lamp.light > glare.light
                    {
                        *glare = Glare {
                            light: sent * share * lamp.light,
                            depth_m: depth * (1.0 + way / ray.length()),
                        };
                    }
                }
            }
        }
        out
    }
}

impl Lamp {
    /// How far off a ray meets the lamp, and what part of its light a blurred
    /// mirror sends along it.
    fn met(&self, from: Vec3, toward: Vec3, blur: f64) -> Option<(f64, f64)> {
        let normal = self.sides[0].cross(self.sides[1]).normalize();
        let way = (self.middle - from).dot(normal) / toward.dot(normal);
        if !way.is_finite() || way <= 0.0 {
            return None;
        }
        let off = from + toward * way - self.middle;
        let mut share = 1.0;
        for side in self.sides {
            let (half, soft) = (side.length(), blur * way);
            let at = off.dot(side) / half;
            share *= bell((half - at) / soft) - bell((-half - at) / soft);
        }
        (share > 1.0e-3).then_some((way, share))
    }
}

/// About the part of a bell curve that lies below a value.
fn bell(at: f64) -> f64 {
    1.0 / (1.0 + (-1.7 * at).exp())
}

/// What a thing sends back and how much it blurs it, if it is glossy.
fn gloss(item: &RenderSceneItem) -> Option<[f64; 2]> {
    let is = |color: [f64; 3]| {
        let parts = item.color_rgba.iter().zip(color);
        parts.fold(true, |same, (a, b)| {
            same && (f64::from(*a) - b).abs() < 1.0e-3
        })
    };
    if is(CLEAR) {
        Some([SHEET, SHEET_BLUR])
    } else if is(WHITE) {
        Some([COAT, COAT_BLUR])
    } else {
        None
    }
}

/// Which way the side of a box faces that a place is on.
fn face(item: &RenderSceneItem, at: Vec3) -> Vec3 {
    let VisualShape::Box { size_m } = item.shape else {
        return Vec3::Y;
    };
    let turned = item.transform.rotation;
    let local = (turned.inverse() * (at - item.transform.translation)).to_array();
    let half = (size_m * 0.5).to_array();
    // Of the pairs of sides the one that the place is least inside of.
    let axis = (0..3)
        .max_by(|a, b| {
            let out = |k: usize| local[k].abs() - half[k];
            out(*a).total_cmp(&out(*b))
        })
        .expect("three axes");
    turned * Vec3::AXES[axis] * local[axis].signum()
}

/// Whether the robot, under its own `eye`, stands in the way of a ray.
fn hides(eye: Vec3, from: Vec3, toward: Vec3) -> bool {
    let (to, flat) = (eye - from, toward.x.hypot(toward.z));
    let way = (to.x * toward.x + to.z * toward.z) / (flat * flat).max(1.0e-9);
    let past = from + toward * way;
    way > 0.0 && (past.x - eye.x).hypot(past.z - eye.z) < ROBOT_M[0] && past.y < ROBOT_M[1]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_table_mirrors_the_lamp_above_it_only_where_the_angles_fit() {
        let lamp = Lamp {
            middle: Vec3::new(1.0, 2.0, 0.0),
            sides: [Vec3::Z * 0.6, Vec3::X * 0.15],
            light: 20.0,
        };
        let up = |x: f64| Vec3::new(x, 2.0, 0.0).normalize();
        let (way, share) = lamp.met(Vec3::ZERO, up(1.0), 0.01).expect("the lamp");
        assert!((way - 5.0_f64.sqrt()).abs() < 1.0e-9 && share > 0.95);
        assert!(lamp.met(Vec3::ZERO, up(1.4), 0.01).is_none());
        assert!(lamp.met(Vec3::ZERO, -up(1.0), 0.01).is_none());
        // A dull table spreads the same light wider.
        let (_, middle) = lamp.met(Vec3::ZERO, up(1.0), 0.12).expect("the lamp");
        assert!(middle < 0.6);
        assert!(lamp.met(Vec3::ZERO, up(1.4), 0.12).is_some());
    }

    #[test]
    fn the_robot_hides_what_is_right_behind_it() {
        let (eye, at) = (Vec3::new(0.0, 1.2, 0.0), Vec3::new(0.5, 0.8, 0.0));
        assert!(hides(eye, at, -Vec3::X));
        assert!(!hides(eye, at, Vec3::new(-1.0, 0.0, 1.0).normalize()));
        assert!(!hides(eye, at, Vec3::Y));
    }
}
