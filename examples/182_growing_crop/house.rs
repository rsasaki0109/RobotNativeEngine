//! The greenhouse: steel, gutters with their cubes, wires, pipes that a cart rides on,
//! a white floor. Its glass is clear and not drawn, but for the walls, which are milky.

use crate::form::Form;
use crate::paint::{mix, picture, rough};
use crate::plant::{Spot, FOOT_M, WIRE_M};
use crate::scene::{Class, Thing};
use rne_math::Vec3;
use std::f64::consts::TAU;

/// From the middle of a row to the next, and between plants in it.
const ROWS_M: f64 = 1.6;
const PLANTS_M: f64 = 0.25;
/// Rows to each side of the aisle in the middle, and how far they go.
pub(crate) const ROWS: usize = 3;
pub(crate) const FROM_Z: f64 = 1.5;
pub(crate) const TO_Z: f64 = -13.0;
const WIRE_ASIDE_M: f64 = 0.33;
const SIDE_M: f64 = 6.4;
const EAVES_M: f64 = 4.6;
const RIDGE_M: f64 = 5.5;

/// Where every plant stands: so many on a square meter as the growth model counts with.
pub(crate) fn spots(seed: u64) -> Vec<Spot> {
    let long = ((FROM_Z - TO_Z) / PLANTS_M) as usize;
    let mut all = Vec::new();
    for row in 0..2 * ROWS {
        let x = (row as f64 - ROWS as f64 + 0.5) * ROWS_M;
        for k in 0..long {
            let side = if k % 2 == 0 { 1.0 } else { -1.0 };
            all.push(Spot {
                foot: Vec3::new(x, FOOT_M, FROM_Z - (k as f64 + 0.5) * PLANTS_M),
                aside: side * WIRE_ASIDE_M,
                laid: side,
                seed: seed ^ ((all.len() as u64 + 1) << 20),
            });
        }
    }
    all
}

/// Ground that belongs to a plant.
#[cfg(test)]
pub(crate) const GROUND_M2: f64 = ROWS_M * PLANTS_M;

fn bar(form: &mut Form, a: Vec3, b: Vec3, radius: f64) {
    form.tube(&[(a, radius), (b, radius)], 6);
}

/// Posts, girders, and the bars that hold the glass.
fn steel() -> Form {
    let mut form = Form::default();
    let bays = ((FROM_Z + 3.0 - TO_Z) / 4.0) as usize;
    for k in 0..=bays {
        let z = TO_Z + 4.0 * k as f64;
        for x in [-SIDE_M, 0.0, SIDE_M] {
            if x != 0.0 {
                form.block(
                    Vec3::new(x - 0.05, 0.0, z - 0.04),
                    Vec3::new(x + 0.05, EAVES_M, z + 0.04),
                );
            }
        }
        for y in [3.75, 4.35] {
            bar(
                &mut form,
                Vec3::new(-SIDE_M, y, z),
                Vec3::new(SIDE_M, y, z),
                0.024,
            );
        }
        for c in 0..20 {
            let x = -SIDE_M + 2.0 * SIDE_M * f64::from(c) / 20.0;
            let next = x + 2.0 * SIDE_M / 20.0;
            let (a, b) = if c % 2 == 0 {
                (3.75, 4.35)
            } else {
                (4.35, 3.75)
            };
            bar(&mut form, Vec3::new(x, a, z), Vec3::new(next, b, z), 0.010);
        }
    }
    // Two gables wide on each side, as in Dutch houses.
    for gable in 0..4 {
        let wide = SIDE_M / 2.0;
        let low = -SIDE_M + wide * f64::from(gable);
        let long = |x: f64, y: f64| (Vec3::new(x, y, TO_Z), Vec3::new(x, y, FROM_Z + 3.0));
        let (a, b) = long(low, EAVES_M);
        form.block(
            a - Vec3::new(0.07, 0.05, 0.0),
            b + Vec3::new(0.07, 0.03, 0.0),
        );
        let (a, b) = long(low + 0.5 * wide, RIDGE_M);
        bar(&mut form, a, b, 0.022);
        let panes = ((FROM_Z + 3.0 - TO_Z) / 1.1) as usize;
        for k in 0..=panes {
            let z = TO_Z + 1.1 * k as f64;
            let ridge = Vec3::new(low + 0.5 * wide, RIDGE_M, z);
            bar(&mut form, Vec3::new(low, EAVES_M, z), ridge, 0.014);
            bar(&mut form, ridge, Vec3::new(low + wide, EAVES_M, z), 0.014);
        }
    }
    form
}

/// Everything but the plants.
pub(crate) fn house(spots: &[Spot]) -> Vec<Thing> {
    let (ends, far) = ([FROM_Z + 3.0, TO_Z], Vec3::new(SIDE_M, 0.0, 0.0));
    let mut floor = Form::default();
    floor.net(2, 2, |row, column| {
        let (x, z) = (SIDE_M * (2.0 * column as f64 - 1.0), ends[1 - row]);
        (Vec3::new(x, 0.0, z), Vec3::Y, [x / 2.0, z / 2.0])
    });
    let sheet = picture(512, 512, |u, v| {
        let worn = rough(u, v, 6, 5, 3) + 0.4 * rough(u, v, 60, 2, 4);
        mix(
            [226.0, 227.0, 225.0],
            [186.0, 184.0, 176.0],
            0.25 + 1.1 * worn,
        )
    });
    let mut walls = Form::default();
    let wall = |form: &mut Form, a: Vec3, b: Vec3| {
        let up = Vec3::Y * EAVES_M;
        form.face(&[a, b, b + up, a + up]);
    };
    wall(&mut walls, -far + Vec3::Z * TO_Z, far + Vec3::Z * TO_Z);
    for side in [-far, far] {
        wall(&mut walls, side + Vec3::Z * ends[0], side + Vec3::Z * TO_Z);
    }
    let (mut gutters, mut slabs, mut cubes) = (Form::default(), Form::default(), Form::default());
    let (mut pipes, mut wires, mut strings) = (Form::default(), Form::default(), Form::default());
    for row in 0..2 * ROWS {
        let x = (row as f64 - ROWS as f64 + 0.5) * ROWS_M;
        let long = |x: f64, y: f64| [Vec3::new(x, y, FROM_Z), Vec3::new(x, y, TO_Z + 0.3)];
        let [a, b] = long(x, 0.0);
        gutters.block(
            Vec3::new(a.x - 0.13, 0.52, b.z),
            Vec3::new(a.x + 0.13, 0.57, a.z),
        );
        slabs.block(
            Vec3::new(a.x - 0.09, 0.57, b.z),
            Vec3::new(a.x + 0.09, 0.66, a.z),
        );
        for side in [-1.0, 1.0] {
            let [a, b] = long(x + side * WIRE_ASIDE_M, WIRE_M);
            bar(&mut wires, a, b, 0.002);
            let [a, b] = long(x + side * 0.53, 0.11);
            bar(&mut pipes, a, b, 0.0255);
        }
        for k in 0..8 {
            let z = FROM_Z - 0.3 - 2.0 * f64::from(k);
            if z > TO_Z {
                bar(
                    &mut wires,
                    Vec3::new(x, 0.57, z),
                    Vec3::new(x, 3.75, z),
                    0.003,
                );
            }
        }
    }
    for spot in spots {
        let p = spot.foot;
        cubes.block(
            Vec3::new(p.x - 0.045, 0.66, p.z - 0.045),
            Vec3::new(p.x + 0.045, FOOT_M - 0.05, p.z + 0.045),
        );
        let low = p + Vec3::new(0.35 * spot.aside, 0.0, 0.0);
        bar(
            &mut strings,
            low,
            Vec3::new(p.x + spot.aside, WIRE_M, p.z),
            0.0012,
        );
    }
    let _ = TAU;
    vec![
        Thing::new(floor, [1.0; 3], Class::Floor)
            .painted(&sheet)
            .rough(0.7, 0.0),
        Thing::new(walls, [0.80, 0.82, 0.83], Class::House)
            .rough(0.6, 0.0)
            .shines(0.65),
        Thing::new(steel(), [0.60, 0.62, 0.64], Class::House).rough(0.45, 0.3),
        Thing::new(gutters, [0.80, 0.80, 0.80], Class::Gutter).rough(0.4, 0.0),
        Thing::new(slabs, [0.84, 0.85, 0.86], Class::Gutter).rough(0.35, 0.0),
        Thing::new(cubes, [0.30, 0.27, 0.17], Class::Gutter).rough(0.95, 0.0),
        Thing::new(pipes, [0.78, 0.78, 0.76], Class::House).rough(0.35, 0.0),
        Thing::new(wires, [0.35, 0.36, 0.37], Class::House).rough(0.4, 0.8),
        Thing::new(strings, [0.72, 0.74, 0.72], Class::String).rough(0.8, 0.0),
    ]
}
