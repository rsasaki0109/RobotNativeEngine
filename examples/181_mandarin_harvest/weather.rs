//! Rain and light snow: what falls, and what lies or hangs where it fell.

use crate::form::{Chance, Form};
use crate::tree::FLATNESS;
use rne_math::{Quat, Vec3};
use rne_render::TriangleMesh;
use std::f64::consts::TAU;

/// What comes from the sky.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Weather {
    Dry,
    Rain,
    Snow,
}

/// Where things fall: a room about the tree and the crates, from its corner.
const FROM: Vec3 = Vec3::new(-2.5, 0.0, -1.5);
const ROOM: Vec3 = Vec3::new(5.0, 3.0, 4.2);
/// How many are in a cubic meter.
const DROPS: f64 = 150.0;
const FLAKES: f64 = 700.0;
/// For so long the camera takes light in.
const SHUTTER_S: f64 = 0.008;
/// Nothing falls closer to the camera than this.
const CLEAR_M: f64 = 0.12;

impl Weather {
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Dry => "dry",
            Self::Rain => "rain",
            Self::Snow => "snow",
        }
    }

    pub(crate) fn named(name: &str) -> Option<Self> {
        [Self::Dry, Self::Rain, Self::Snow]
            .into_iter()
            .find(|weather| weather.name() == name)
    }

    /// Everything in the air at an instant, as the camera at `eye` gets it: what
    /// is fast is a streak. A drop that reaches the ground begins again above.
    pub(crate) fn falling(self, seed: u64, time_s: f64, eye: Vec3) -> Option<TriangleMesh> {
        let dense = match self {
            Self::Dry => return None,
            Self::Rain => DROPS,
            Self::Snow => FLAKES,
        };
        let mut chance = Chance::new(seed, 20);
        let mut form = Form::default();
        for _ in 0..(dense * ROOM.x * ROOM.y * ROOM.z) as usize {
            let start = Vec3::new(
                chance.within(0.0, ROOM.x),
                chance.within(0.0, ROOM.y),
                chance.within(0.0, ROOM.z),
            );
            let (a, b) = (chance.within(0.0, 1.0), chance.within(0.0, TAU));
            let speed = if self == Self::Rain {
                Vec3::new(0.7, -6.0 - 2.0 * a, 0.3)
            } else {
                Vec3::new(0.15, -0.8 - 0.4 * a, 0.05)
            };
            let mut at = start + speed * time_s;
            if self == Self::Snow {
                at += Vec3::new((2.1 * time_s + b).sin(), 0.0, (1.7 * time_s + b).cos()) * 0.04;
            }
            let at = FROM
                + Vec3::new(
                    at.x.rem_euclid(ROOM.x),
                    at.y.rem_euclid(ROOM.y),
                    at.z.rem_euclid(ROOM.z),
                );
            let to_eye = eye - at;
            if to_eye.length() < CLEAR_M {
                continue;
            }
            let half = speed * (0.5 * SHUTTER_S);
            if self == Self::Rain {
                // Thinner than it is: most of the light comes past a streak.
                let side = half.cross(to_eye).normalize_or(Vec3::X) * (0.0002 + 0.00015 * a);
                form.face(&[
                    at - half - side,
                    at - half + side,
                    at + half + side,
                    at + half - side,
                ]);
            } else {
                flake(&mut form, at, to_eye, half, 0.0012 + 0.0019 * a * a);
            }
        }
        Some(form.finish())
    }
}

/// A flake as it is seen from the eye, drawn long by its speed.
fn flake(form: &mut Form, at: Vec3, to_eye: Vec3, half: Vec3, radius_m: f64) {
    let side = to_eye.cross(Vec3::Y).normalize_or(Vec3::X);
    let up = side.cross(to_eye).normalize_or(Vec3::Y);
    let corners = if to_eye.length() < 0.8 { 8 } else { 4 };
    let ring: Vec<Vec3> = (0..corners)
        .map(|k| {
            let (sin, cos) = (TAU * f64::from(k) / f64::from(corners)).sin_cos();
            at + (side * cos + up * sin) * radius_m + half * -sin
        })
        .collect();
    form.face(&ring);
}

/// How far the skin of a mandarin of radius one is from its middle, without its
/// dents.
fn skin(way: Vec3) -> f64 {
    1.0 / (way.x * way.x + way.z * way.z + (way.y / FLATNESS).powi(2)).sqrt()
}

/// Water on a fruit of radius one: beads, and a drop that hangs below.
pub(crate) fn beads() -> TriangleMesh {
    let mut chance = Chance::new(5, 21);
    let mut form = Form::default();
    for k in 0..26 {
        let way = if k == 0 {
            Vec3::NEG_Y
        } else {
            chance.direction()
        };
        let size = if k == 0 {
            0.085
        } else {
            chance.within(0.018, 0.055)
        };
        let mut bead = Form::default();
        bead.ball(7, |n| {
            let along = n.dot(way);
            size * if k == 0 {
                1.0
            } else {
                1.0 - 0.45 * along.abs()
            }
        });
        form.take_in(&bead.finish(), way * (skin(way) * 0.965));
    }
    form.finish()
}

/// Snow on the upper side of a fruit of radius one.
pub(crate) fn cap() -> TriangleMesh {
    let mut form = Form::default();
    let (rows, columns) = (9, 33);
    let place = |t: f64, around: f64| {
        let edge = 0.72 + 0.13 * (3.0 * around).sin() + 0.07 * (7.0 * around + 1.0).sin();
        let down = t * edge;
        let way = Vec3::new(
            down.sin() * around.cos(),
            down.cos(),
            down.sin() * around.sin(),
        );
        let lump = 1.0 + 0.2 * (5.0 * around + 6.0 * t).sin() * t;
        way * (skin(way) * 0.97 + 0.085 * lump * (1.0 - t.powi(3)) + 0.01 * (1.0 - t))
    };
    form.net(rows, columns, |row, column| {
        let (t, around) = (
            row as f64 / (rows - 1) as f64,
            TAU * column as f64 / (columns - 1) as f64,
        );
        let (here, d) = (place(t, around), 1.0e-3);
        let (t0, t1) = ((t - d).max(d), t + d);
        let normal = (place(t.max(d), around + d) - place(t.max(d), around - d))
            .cross(place(t1, around) - place(t0, around))
            .normalize_or(Vec3::Y);
        let normal = if normal.dot(here) < 0.0 {
            -normal
        } else {
            normal
        };
        (here, normal, [0.5, 0.5])
    });
    form.finish()
}

/// Beads of water on a leaf, whose upper side `at` gives with its normal.
pub(crate) fn leaf_beads(form: &mut Form, wave: f64, at: impl Fn(f64, f64) -> Vec3, up: Vec3) {
    for k in 0..5 {
        let x = |step: f64| (wave * 7.31 + f64::from(k) * step).fract();
        let (t, s) = (0.15 + 0.7 * x(0.618), 1.3 * x(0.382) - 0.65);
        let size = 0.0007 + 0.0012 * x(0.271);
        let mut bead = Form::default();
        let turn = Quat::from_rotation_arc(Vec3::Y, up);
        bead.ball(5, |n| size * (1.0 - 0.45 * (turn.inverse() * n).y.abs()));
        form.take_in(&bead.finish(), at(t, s) + up * (0.25 * size));
    }
}
