//! The board, the slope and the trees, as things to draw.

use crate::course::Course;
use crate::rider::STANCE_M;
use crate::snow::{Board, LENGTH_M, SIDECUT_M, WIDTH_M};
use g1_parkour::scene::{Finish, Mesh};
use rne_math::{Quat, Transform3, Vec3};
use rne_render::RenderSceneItem;

/// How far the slope is drawn to each side, and where the trees begin.
const HALF_M: f64 = 150.0;
const TREES_M: f64 = 13.0;
/// The snow is drawn where the board rides in it, a little under where it
/// begins to hold.
const PRESSED_M: f64 = 0.015;
/// A part of the board where the board is.
pub fn placed(part: &RenderSceneItem, board: &Board) -> RenderSceneItem {
    let mut part = part.clone();
    part.transform = Transform3 {
        translation: board.at,
        rotation: board.turned,
        scale: Vec3::ONE,
    };
    part
}

/// The board and its bindings where they are now.
pub fn deck(at: &Board) -> [RenderSceneItem; 2] {
    [board(), straps()].map(|part| placed(&part, at))
}

/// The board with its ends bent up, narrow in the middle like its edges.
pub fn board() -> RenderSceneItem {
    const ENDS_M: f64 = 0.15;
    const PARTS: usize = 40;
    let long = 0.5 * LENGTH_M;
    let across = |part: usize| {
        let x = (long + ENDS_M) * (2.0 * part as f64 / PARTS as f64 - 1.0);
        let past = ((x.abs() - long) / ENDS_M).max(0.0);
        let half = if past > 0.0 {
            let widest = 0.5 * WIDTH_M + long * long / (2.0 * SIDECUT_M);
            widest * (1.0 - 0.97 * past.powi(3)).max(0.0).sqrt()
        } else {
            0.5 * WIDTH_M + x * x / (2.0 * SIDECUT_M)
        };
        (Vec3::new(x, 0.07 * past * past, 0.0), Vec3::Z * half)
    };
    let mut mesh = Mesh::default();
    let up = Vec3::Y * 0.012;
    for part in 0..PARTS {
        let ((a, wide), (b, next)) = (across(part), across(part + 1));
        let normal = (b - a).normalize();
        let normal = Vec3::new(-normal.y, normal.x, 0.0);
        let uv = [[0.0; 2]; 4];
        let top = [a - wide, a + wide, b + next, b - next];
        mesh.quad(top.map(|at| at + up), normal, uv);
        mesh.quad(top, -normal, uv);
        for side in [-1.0, 1.0] {
            let (from, to) = (a + wide * side, b + next * side);
            mesh.quad([from, to, to + up, from + up], Vec3::Z * side, uv);
        }
    }
    mesh.item(Finish::gloss([1.0, 0.16, 0.03]))
}

/// What holds the feet.
pub fn straps() -> RenderSceneItem {
    let mut mesh = Mesh::default();
    for along in [-STANCE_M, STANCE_M] {
        let middle = Vec3::new(along, 0.024, 0.0);
        mesh.cuboid(middle, Quat::IDENTITY, Vec3::new(0.05, 0.012, 0.11));
    }
    mesh.item(Finish::matte([0.03, 0.03, 0.04]))
}

/// Numbers for where trees stand, the same every time.
fn dice(k: usize) -> f64 {
    let mixed = (k as u64 + 1).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    let mixed = (mixed ^ (mixed >> 29)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    (mixed >> 40) as f64 / (1u64 << 24) as f64
}

/// The slope, groomed in the middle, with poles and trees at its sides.
pub fn slope(course: &Course) -> Vec<RenderSceneItem> {
    let mut snow = [(); 3].map(|()| Mesh::default());
    let mut lips = Mesh::default();
    let uv = [[0.0; 2]; 4];
    let mut rows: Vec<f64> = (-24..=480).map(f64::from).collect();
    rows.extend(&course.lips_m);
    rows.sort_by(f64::total_cmp);
    for (row, ends) in rows.windows(2).enumerate() {
        // Just this side of a lip, and just past it.
        let (from, to) = (ends[0] + 1.0e-6, ends[1] - 1.0e-6);
        if to <= from {
            continue;
        }
        for (k, z) in [-HALF_M, -TREES_M, -8.0, -4.0, 0.0, 4.0, 8.0, TREES_M]
            .iter()
            .enumerate()
        {
            let next = [-TREES_M, -8.0, -4.0, 0.0, 4.0, 8.0, TREES_M, HALF_M][k];
            let shade = match k {
                0 | 7 => 2,
                _ => (row / 4 + k) % 2,
            };
            let corner = |x: f64, z: f64| Vec3::new(x, course.height(x) - PRESSED_M, z);
            snow[shade].quad(
                [
                    corner(from, *z),
                    corner(from, next),
                    corner(to, next),
                    corner(to, *z),
                ],
                course.normal(0.5 * (from + to)),
                uv,
            );
        }
    }
    for lip in &course.lips_m {
        let (high, low) = (course.height(lip - 1.0e-6), course.height(lip + 1.0e-6));
        let corner = |y: f64, z: f64| Vec3::new(*lip, y, z);
        lips.quad(
            [
                corner(low, -HALF_M),
                corner(low, HALF_M),
                corner(high, HALF_M),
                corner(high, -HALF_M),
            ],
            Vec3::X,
            uv,
        );
    }
    let [light, dark, wild] = snow;
    let mut items = vec![
        light.item(Finish::matte([0.92, 0.95, 1.0])),
        dark.item(Finish::matte([0.80, 0.87, 0.97])),
        wild.item(Finish::matte([0.94, 0.96, 1.0])),
        lips.item(Finish::matte([0.10, 0.30, 0.85])),
    ];
    let mut poles = [(); 2].map(|()| Mesh::default());
    for k in 0..46 {
        for (side, mesh) in [-1.0, 1.0].into_iter().zip(&mut poles) {
            let x = 10.0 * f64::from(k) - 10.0;
            let at = Vec3::new(x, course.height(x) + 0.6, side * 9.5);
            mesh.cuboid(at, Quat::IDENTITY, Vec3::new(0.03, 0.6, 0.03));
            let flag = at + Vec3::new(-0.2, 0.45, 0.0);
            mesh.cuboid(flag, Quat::IDENTITY, Vec3::new(0.2, 0.13, 0.01));
        }
    }
    for (mesh, colour) in poles
        .into_iter()
        .zip([[0.05, 0.25, 0.9], [0.9, 0.05, 0.08]])
    {
        items.push(mesh.item(Finish::matte(colour)));
    }
    items.extend(forest(course));
    items
}

fn forest(course: &Course) -> [RenderSceneItem; 3] {
    let places: Vec<(Vec3, f64)> = (0..520)
        .map(|k| {
            let x = -20.0 + 480.0 * dice(3 * k);
            let side = if k % 2 == 0 { 1.0 } else { -1.0 };
            let z = side * (TREES_M + 1.5 + 34.0 * dice(3 * k + 1).powf(1.4));
            let tall = 2.6 + 3.6 * dice(3 * k + 2);
            (Vec3::new(x, course.height(x), z), tall)
        })
        .collect();
    trees(&places)
}

/// Snowy firs: where they stand and how tall they are.
pub fn trees(places: &[(Vec3, f64)]) -> [RenderSceneItem; 3] {
    const SIDES: usize = 7;
    let [mut trunks, mut green, mut white] = [(); 3].map(|()| Mesh::default());
    for &(foot, tall) in places {
        let trunk = Vec3::new(0.09, 0.12 * tall, 0.09);
        trunks.cuboid(foot + Vec3::Y * trunk.y, Quat::IDENTITY, trunk);
        for tier in 0..3 {
            let up = f64::from(tier);
            let low = foot + Vec3::Y * tall * (0.16 + 0.24 * up);
            let high = low + Vec3::Y * tall * 0.38;
            let wide = tall * (0.25 - 0.06 * up);
            for part in 0..SIDES {
                let round = |part: usize| {
                    let turn = std::f64::consts::TAU * part as f64 / SIDES as f64;
                    Vec3::new(turn.cos(), 0.0, turn.sin())
                };
                let (a, b) = (round(part), round(part + 1));
                let out = ((a + b) * 0.5 + Vec3::Y * 0.6).normalize();
                // Snow lies on the upper part of each tier.
                let ring = |mesh: &mut Mesh, from: f64, to: f64| {
                    let at =
                        |turn: Vec3, up: f64| low.lerp(high, up) + turn * wide * (1.0 - 0.96 * up);
                    mesh.quad(
                        [at(a, from), at(b, from), at(b, to), at(a, to)],
                        out,
                        [[0.0; 2]; 4],
                    );
                };
                ring(&mut green, 0.0, 0.62);
                ring(&mut white, 0.62, 1.0);
            }
        }
    }
    [
        trunks.item(Finish::matte([0.12, 0.07, 0.04])),
        green.item(Finish::matte([0.03, 0.12, 0.07])),
        white.item(Finish::matte([0.92, 0.95, 1.0])),
    ]
}
