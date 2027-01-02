//! What a plant looks like: a stem along its string, leaves of many leaflets with just
//! the area that the growth model gives them, trusses with flowers and fruits.

use crate::form::{Chance, Form};
use crate::growth::{leaf_below, Fruit, Plant, FLOWERS};
use rne_math::{Quat, Transform3, Vec3};
use rne_render::TriangleMesh;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

/// Stem between two leaves.
pub(crate) const BETWEEN_M: f64 = 0.078;
/// Where stems come out of their cubes, and the wire that their strings hang from.
pub(crate) const FOOT_M: f64 = 0.80;
pub(crate) const WIRE_M: f64 = 3.35;
/// Leaves have these shapes, and droop so far.
const SHAPES: usize = 6;
const DROOPS: usize = 5;

/// A leaf of this length, with the area of its leaflets.
#[derive(Clone, Debug)]
struct Cut {
    mesh: Arc<TriangleMesh>,
    area_m2: f64,
}

/// Shapes to choose from, each fine and coarse.
#[allow(missing_debug_implementations)] // Meshes.
pub(crate) struct Shapes {
    /// By fineness, droop and shape.
    leaves: Vec<Cut>,
    pub(crate) balls: [Arc<TriangleMesh>; 3],
    pub(crate) star: Arc<TriangleMesh>,
    pub(crate) flower: Arc<TriangleMesh>,
}

/// What a part of a plant is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Kind {
    Stem,
    Leaf,
    /// The stalk of a truss.
    Truss,
    Flower,
    /// A fruit, this far on its way to ripeness.
    Fruit(f64),
    Calyx,
}

/// A part of a plant.
#[derive(Clone, Debug)]
pub(crate) struct Part {
    pub(crate) kind: Kind,
    pub(crate) mesh: Arc<TriangleMesh>,
    pub(crate) at: Transform3,
}

/// Where a plant stands.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Spot {
    pub(crate) foot: Vec3,
    /// How far its wire is to the side of its foot, toward its aisle.
    pub(crate) aside: f64,
    /// Which way along the row its stem is laid down, 1 or -1.
    pub(crate) laid: f64,
    pub(crate) seed: u64,
}

fn leaflet(
    form: &mut Form,
    root: Vec3,
    along: Vec3,
    up: Vec3,
    long: f64,
    fine: usize,
    wave: f64,
) -> f64 {
    let side = along.cross(up).normalize_or(Vec3::X);
    let (rows, columns) = [(4, 3), (6, 3), (21, 5)][fine];
    let place = |t: f64, s: f64| {
        let broad = (PI * t.powf(0.72)).sin().max(0.0).powf(0.8);
        // Lobes along the edge.
        let lobe = 1.0 + 0.27 * (TAU * 4.0 * t + 0.6 * wave).sin();
        let half = 0.29 * long * broad * if fine == 2 { lobe } else { 1.0 };
        let high = 0.16 * long * s.abs() * broad - 0.24 * long * t * t
            + 0.022 * long * (wave + 11.0 * t + 2.0 * s).sin() * s.abs();
        root + along * (t * long) + side * (s * half) + up * high
    };
    let mut last: Vec<Vec3> = Vec::new();
    let mut area = 0.0;
    form.net(rows, columns, |row, column| {
        let t = row as f64 / (rows - 1) as f64;
        let s = 2.0 * column as f64 / (columns - 1) as f64 - 1.0;
        let at = place(t, s);
        last.push(at);
        if row > 0 && column > 0 {
            let [a, b, c] = [
                last[last.len() - 2],
                last[last.len() - 1 - columns],
                last[last.len() - 2 - columns],
            ];
            area += 0.5 * ((a - c).cross(b - c).length() + (a - at).cross(b - at).length());
        }
        let d = 0.02;
        let ahead = place((t + d).min(1.0), s) - place((t - d).max(0.0), s);
        let normal = (place(t, s + d) - place(t, s - d))
            .cross(ahead)
            .normalize_or(up);
        let normal = if normal.dot(up) < 0.0 {
            -normal
        } else {
            normal
        };
        (at, normal, [0.02 + 0.96 * (0.5 + 0.5 * s), 0.02 + 0.96 * t])
    });
    area
}

/// A leaf one meter long that starts along x with its upper side along y.
fn leaf(shape: usize, droop: usize, fine: usize) -> Cut {
    let mut chance = Chance::new(shape as u64, 21);
    let mut form = Form::default();
    let bends = 0.35 + 0.42 * droop as f64;
    // Its middle rib, bent down in an arc.
    let mut rib = vec![(Vec3::ZERO, Vec3::X)];
    let parts = 20;
    for k in 0..parts {
        let down = bends * (f64::from(k) + 0.5) / f64::from(parts);
        let sway = 0.10 * (shape as f64 * 2.1 + 3.0 * f64::from(k) / f64::from(parts)).sin();
        let along = Vec3::new(down.cos(), -down.sin(), sway).normalize();
        let at = rib[rib.len() - 1].0 + along / f64::from(parts);
        rib.push((at, along));
    }
    let on = |t: f64| rib[((t * f64::from(parts)).round() as usize).min(rib.len() - 1)];
    let mut area = 0.0;
    for (pair, t) in [0.26, 0.37, 0.48, 0.58, 0.70, 0.84].into_iter().enumerate() {
        // Small leaflets between the large ones.
        let size = [0.10, 0.27, 0.09, 0.30, 0.08, 0.25][pair];
        if fine == 0 && size < 0.15 {
            continue;
        }
        for side in [-1.0, 1.0] {
            let (root, rib_along) = on(t + side * 0.012);
            let up = Vec3::Z.cross(rib_along).normalize_or(Vec3::Y);
            let out = (rib_along * chance.within(0.35, 0.65) + Vec3::Z * side
                - up * chance.within(0.0, 0.35))
            .normalize();
            let up = (up - out * up.dot(out)).normalize();
            let size = size * chance.within(0.85, 1.15);
            area += leaflet(
                &mut form,
                root + out * (0.12 * size),
                out,
                up,
                size,
                fine,
                chance.within(0.0, TAU),
            );
        }
    }
    let (root, along) = on(0.92);
    let up = Vec3::Z.cross(along).normalize_or(Vec3::Y);
    area += leaflet(
        &mut form,
        root,
        along,
        up,
        0.33,
        fine,
        chance.within(0.0, TAU),
    );
    let drawn: Vec<(Vec3, f64)> = rib
        .iter()
        .step_by([5, 4, 2][fine])
        .enumerate()
        .map(|(k, (at, _))| {
            (
                *at,
                0.0105 * (1.0 - 0.065 * (k * [5, 4, 2][fine]) as f64 * 0.7).max(0.25),
            )
        })
        .collect();
    form.tube(&drawn, [3, 4, 6][fine]);
    Cut {
        mesh: Arc::new(form.finish()),
        area_m2: area,
    }
}

/// Five green tips on top of a fruit of radius one.
fn star() -> TriangleMesh {
    let mut form = Form::default();
    for k in 0..5 {
        let turn = Quat::from_rotation_y(TAU * f64::from(k) / 5.0);
        form.net(4, 3, |row, column| {
            let (t, s) = (row as f64 / 3.0, column as f64 - 1.0);
            let half = 0.17 * (1.0 - t) * (0.5 + 2.0 * t).min(1.0);
            let at = Vec3::new(
                0.05 + 0.85 * t,
                1.01 - 0.28 * t * t + 0.25 * t * t,
                s * half,
            );
            (turn * at, Vec3::Y, [0.5, 0.5])
        });
    }
    form.tube(&[(Vec3::Y, 0.09), (Vec3::new(0.05, 1.5, 0.0), 0.08)], 6);
    form.finish()
}

/// A yellow flower of radius one that looks down along -y.
fn flower() -> TriangleMesh {
    let mut form = Form::default();
    for k in 0..5 {
        let turn = Quat::from_rotation_y(TAU * f64::from(k) / 5.0);
        form.net(4, 3, |row, column| {
            let (t, s) = (row as f64 / 3.0, column as f64 - 1.0);
            let half = 0.30 * (PI * (0.15 + 0.85 * t)).sin().max(0.02);
            (
                turn * Vec3::new(t, 0.35 * t, s * half),
                -Vec3::Y,
                [0.5, 0.5],
            )
        });
    }
    form.tube(&[(Vec3::Y * 0.05, 0.16), (-Vec3::Y * 0.55, 0.06)], 6);
    form.finish()
}

impl Shapes {
    pub(crate) fn new() -> Self {
        let mut leaves = Vec::new();
        for fine in 0..3 {
            for droop in 0..DROOPS {
                leaves.extend((0..SHAPES).map(|shape| leaf(shape, droop, fine)));
            }
        }
        let ball = |rows| {
            let mut form = Form::default();
            form.ball(rows, |n| 1.0 - 0.05 * n.y.powi(8));
            Arc::new(form.finish())
        };
        Self {
            leaves,
            balls: [ball(4), ball(8), ball(20)],
            star: Arc::new(star()),
            flower: Arc::new(flower()),
        }
    }

    fn leaf(&self, fine: usize, droop: f64, shape: usize) -> &Cut {
        let droop = ((droop * DROOPS as f64) as usize).min(DROOPS - 1);
        &self.leaves[(fine * DROOPS + droop) * SHAPES + shape % SHAPES]
    }
}

/// Where the stem goes: along the row first, where it has been let down, then up its
/// string. Gives the place at so many meters from the foot.
struct Stem {
    points: Vec<Vec3>,
    long_m: f64,
}

const STEP_M: f64 = 0.03;

impl Stem {
    fn of(spot: &Spot, long_m: f64, wave: f64) -> Self {
        let top = Vec3::new(spot.foot.x + spot.aside, WIRE_M, spot.foot.z);
        let rise = (top - spot.foot).length() - 0.12;
        let laid = (long_m - rise).max(0.0);
        let low = spot.foot + Vec3::new(0.35 * spot.aside, -0.10, spot.laid * laid);
        let high = top + Vec3::Z * (spot.laid * laid);
        let mut points = vec![spot.foot];
        let mut heading = Vec3::Y;
        while (points.len() - 1) as f64 * STEP_M < long_m {
            let at = points[points.len() - 1];
            let to_go = (low.z - at.z) * spot.laid;
            let to = if laid > 0.25 && to_go > 0.12 {
                let over = Vec3::new(low.x, low.y, at.z + spot.laid * 0.25);
                over - at
            } else {
                // Winds about its string a little.
                let up = (at.y - low.y) / (high.y - low.y);
                let string = low.lerp(high, (up + 0.10).min(1.1));
                let turn = 7.0 * at.y + wave;
                string + Vec3::new(turn.cos(), 0.0, turn.sin()) * 0.012 - at
            };
            heading = (heading + 0.45 * to.normalize_or(Vec3::Y)).normalize();
            points.push(at + heading * STEP_M);
        }
        Self { points, long_m }
    }

    fn at(&self, along_m: f64) -> Vec3 {
        let k = (along_m / STEP_M).clamp(0.0, (self.points.len() - 1) as f64 - 1.0e-6);
        let (whole, part) = (k as usize, k.fract());
        self.points[whole].lerp(self.points[whole + 1], part)
    }

    fn radius_m(&self, along_m: f64) -> f64 {
        0.0022 + 0.0045 * (1.0 - (-(self.long_m - along_m) / 0.5).exp())
    }
}

/// Turns x along `along`, and y as near to `up` as it can be.
fn facing(along: Vec3, up: Vec3) -> Quat {
    let along = along.normalize();
    let side = along.cross(up).normalize_or(Vec3::Z);
    Quat::from_mat3(&rne_math::Mat3::from_cols(along, side.cross(along), side))
}

fn placed(translation: Vec3, rotation: Quat, scale: f64) -> Transform3 {
    Transform3 {
        translation,
        rotation,
        scale: Vec3::splat(scale),
    }
}

/// The stem as a line, with how thick it is.
#[allow(dead_code)] // Example 183 keeps clear of it.
pub(crate) fn stem_line(plant: &Plant, spot: &Spot) -> Vec<(Vec3, f64)> {
    let wave = Chance::new(spot.seed, 31).within(0.0, TAU);
    let stem = Stem::of(spot, plant.nodes * BETWEEN_M, wave);
    let thick = |k: usize| stem.radius_m(k as f64 * STEP_M);
    let points = stem.points.iter().enumerate();
    points.map(|(k, at)| (*at, thick(k))).collect()
}

/// Everything there is to see of a plant. `fine` is 0 far away, 1, or 2 near.
pub(crate) fn parts(plant: &Plant, spot: &Spot, shapes: &Shapes, fine: usize) -> Vec<Part> {
    let mut all = body(plant, spot, shapes, fine);
    for truss in trusses(plant, spot) {
        truss.draw(&mut all, shapes, fine);
    }
    all
}

/// Stem and leaves.
pub(crate) fn body(plant: &Plant, spot: &Spot, shapes: &Shapes, fine: usize) -> Vec<Part> {
    let mut chance = Chance::new(spot.seed, 31);
    let (wave, turn) = (chance.within(0.0, TAU), chance.within(0.0, TAU));
    let stem = Stem::of(spot, plant.nodes * BETWEEN_M, wave);
    let mut all = Vec::new();
    let every = [6, 3, 1][fine];
    let mut drawn: Vec<(Vec3, f64)> = stem
        .points
        .iter()
        .enumerate()
        .step_by(every)
        .map(|(k, at)| (*at, stem.radius_m(k as f64 * STEP_M)))
        .collect();
    drawn.push((stem.at(stem.long_m), 0.002));
    let mut form = Form::default();
    form.tube(&drawn, [4, 6, 10][fine]);
    let here = placed(Vec3::ZERO, Quat::IDENTITY, 1.0);
    all.push(Part {
        kind: Kind::Stem,
        mesh: Arc::new(form.finish()),
        at: here,
    });
    for (k, area) in plant.leaves_m2.iter().enumerate() {
        let mut chance = Chance::new(spot.seed ^ ((k as u64 + 1) << 32), 32);
        if *area < 1.0e-6 {
            continue;
        }
        let age = plant.nodes - k as f64;
        let root = stem.at((k as f64 + 0.5) * BETWEEN_M);
        let way = turn + 2.4 * k as f64 + chance.within(-0.3, 0.3);
        // Young leaves stand up, old ones hang.
        let old = ((age - 1.0) / 16.0).clamp(0.0, 1.0);
        let up = 1.25 - 1.05 * old.sqrt() + chance.within(-0.12, 0.12);
        let out = Vec3::new(way.cos(), 0.0, way.sin());
        let along = out * up.cos() + Vec3::Y * up.sin();
        let cut = shapes.leaf(fine, old * chance.within(0.75, 1.0), chance.one_of(SHAPES));
        let turned = facing(along, Vec3::Y) * Quat::from_rotation_x(chance.within(-0.3, 0.3));
        let size = (area / cut.area_m2).sqrt();
        all.push(Part {
            kind: Kind::Leaf,
            mesh: cut.mesh.clone(),
            at: placed(root, turned, size),
        });
    }
    all
}

/// A fruit or a flower on its truss.
#[allow(dead_code)] // Example 183 weighs them.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hung {
    /// How far on its way it is, and whether it still flowers.
    pub(crate) ripe: f64,
    pub(crate) flowers: bool,
    pub(crate) radius_m: f64,
    pub(crate) kg: f64,
    /// The point of the stalk that it hangs from.
    pub(crate) on: usize,
    /// Where its own short stalk ends, and its middle.
    pub(crate) top: Vec3,
    pub(crate) at: Vec3,
    /// Turned about its own stalk.
    turn: f64,
}

/// A truss: a stalk that leaves the stem and hangs with its load, fruits to both sides.
#[allow(dead_code)] // Example 183 counts them.
#[derive(Clone, Debug)]
pub(crate) struct Truss {
    /// Counted from the lowest that the plant ever had.
    pub(crate) number: usize,
    pub(crate) stalk: Vec<Vec3>,
    pub(crate) hung: Vec<Hung>,
}

/// All trusses of a plant that still hang there, from below.
pub(crate) fn trusses(plant: &Plant, spot: &Spot) -> Vec<Truss> {
    let mut chance = Chance::new(spot.seed, 31);
    let wave = chance.within(0.0, TAU);
    let stem = Stem::of(spot, plant.nodes * BETWEEN_M, wave);
    let aisle = if spot.aside < 0.0 { PI } else { 0.0 };
    let mut all = Vec::new();
    for number in plant.picked.. {
        let fruits: Vec<Fruit> = plant
            .fruits
            .iter()
            .filter(|f| f.truss == number)
            .copied()
            .collect();
        if fruits.is_empty() {
            break;
        }
        let mut chance = Chance::new(spot.seed ^ ((number as u64 + 1) << 32), 33);
        let root = stem.at((leaf_below(number) as f64 + 0.25) * BETWEEN_M);
        let way = aisle + chance.within(-0.9, 0.9);
        all.push(Truss::grown(number, root, way, &fruits, &mut chance));
    }
    all
}

/// Parts of a stalk.
const STALK: usize = 24;
/// From the stalk to the fruit.
const PEDICEL_M: f64 = 0.011;

/// How thick a stalk is at this point of it.
pub(crate) fn stalk_radius_m(k: usize) -> f64 {
    0.0021 - 0.0009 * k as f64 / STALK as f64
}

impl Truss {
    fn grown(number: usize, root: Vec3, way: f64, fruits: &[Fruit], chance: &mut Chance) -> Self {
        let open = fruits.iter().map(|f| f.place + 1).max().unwrap_or(1);
        let heavy_g: f64 = fruits.iter().map(Fruit::fresh_g).sum();
        let out = Vec3::new(way.cos(), 0.0, way.sin());
        let side = Vec3::Y.cross(out);
        let grown = (open as f64 / FLOWERS as f64).sqrt();
        let apart = 0.006 + 0.012 * (heavy_g / 60.0).min(1.0);
        let long = 0.05 + 0.04 * grown + apart * open as f64;
        // Rises at first, then hangs: the more the heavier it is.
        let (from, to) = (
            0.45 - 0.5 * (heavy_g / 80.0).min(1.0),
            -FRAC_PI_2 * (0.35 + 0.63 * (heavy_g / 50.0).min(1.0)),
        );
        let parts = STALK as f64;
        let mut stalk = vec![root];
        for k in 0..STALK {
            let t = k as f64 / parts;
            let tilt = from + (to - from) * (1.0 - (-5.0 * t).exp());
            let sway = 0.25 * (3.0 * t + way * 5.0).sin();
            let along = out * (tilt.cos() * sway.cos())
                + side * (tilt.cos() * sway.sin())
                + Vec3::Y * tilt.sin();
            stalk.push(stalk[stalk.len() - 1] + along * (long / parts));
        }
        let hung = fruits.iter().map(|fruit| {
            let t = (0.05 + 0.04 * grown + apart * (fruit.place as f64 + 0.5)) / long;
            let on = ((t * parts) as usize).min(STALK);
            let left = if fruit.place % 2 == 0 { 1.0 } else { -1.0 };
            let r = fruit.radius_m();
            let to = (side * left * chance.within(0.7, 1.0) + out * chance.within(-0.5, 0.6)
                - Vec3::Y * (0.25 + 0.5 * (fruit.fresh_g() / 8.0).min(1.0)))
            .normalize();
            let top = stalk[on] + to * PEDICEL_M;
            let flowers = fruit.flowers();
            Hung {
                ripe: fruit.ripe,
                flowers,
                radius_m: r,
                kg: fruit.fresh_g() / 1000.0,
                on,
                top,
                at: top + to * r,
                turn: if flowers {
                    0.0
                } else {
                    chance.within(0.0, TAU)
                },
            }
        });
        let hung = hung.collect();
        Self {
            number,
            stalk,
            hung,
        }
    }

    /// Adds what there is to see of it.
    pub(crate) fn draw(&self, all: &mut Vec<Part>, shapes: &Shapes, fine: usize) {
        let every = [8, 4, 1][fine];
        let drawn: Vec<(Vec3, f64)> = self
            .stalk
            .iter()
            .enumerate()
            .step_by(every)
            .map(|(k, at)| (*at, stalk_radius_m(k)))
            .collect();
        let mut form = Form::default();
        form.tube(&drawn, [3, 5, 8][fine]);
        for hung in &self.hung {
            if fine > 0 {
                let from = self.stalk[hung.on];
                form.tube(&[(from, 0.0009), (hung.top, 0.0010)], [3, 3, 6][fine]);
            }
            let to = (hung.top - self.stalk[hung.on]).normalize_or(-Vec3::Y);
            let hangs = Quat::from_rotation_arc(-Vec3::Y, to);
            if hung.flowers {
                all.push(Part {
                    kind: Kind::Flower,
                    mesh: shapes.flower.clone(),
                    at: placed(hung.top, hangs, 0.011),
                });
                continue;
            }
            let pose = placed(
                hung.at,
                hangs * Quat::from_rotation_y(hung.turn),
                hung.radius_m,
            );
            all.push(Part {
                kind: Kind::Fruit(hung.ripe),
                mesh: shapes.balls[fine].clone(),
                at: pose,
            });
            if fine > 0 {
                all.push(Part {
                    kind: Kind::Calyx,
                    mesh: shapes.star.clone(),
                    at: pose,
                });
            }
        }
        all.push(Part {
            kind: Kind::Truss,
            mesh: Arc::new(form.finish()),
            at: placed(Vec3::ZERO, Quat::IDENTITY, 1.0),
        });
    }
}
