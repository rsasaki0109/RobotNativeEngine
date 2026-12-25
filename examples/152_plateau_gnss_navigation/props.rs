//! What stands along the streets in the 3D render: hedges and trees with
//! leaves, lamp posts and vending machines, drawn where the simulation has
//! plain boxes (`plateau.rs`). Only their looks: the sensors see the boxes,
//! and a tree's crown is made up, since the simulation has only its trunk.

use crate::figures::{gloss, lamp, matt, Batch, Builder, Finish};
use crate::plateau::PlateauCity;
use crate::render::{p, SolidMesh};
use crate::streets::{foliage, hash};
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{RenderScene, RenderSceneItem};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

const TRUNK: [u8; 3] = [92, 78, 64];
const POST: [u8; 3] = [104, 110, 112];
const WALL: [u8; 3] = [168, 166, 160];
const MACHINES: [[u8; 3]; 3] = [[196, 30, 36], [232, 234, 236], [28, 72, 150]];
/// Leaves drawn on a square meter of hedge, and on a tree.
const HEDGE_LEAVES_PER_M2: f64 = 70.0;
const TREE_LEAVES: usize = 1_800;

/// What a box of the simulation's street furniture is drawn as.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Prop {
    Tree,
    LampPost,
    VendingMachine,
    /// Fences and walls, and anything else, keep their box.
    Box,
}

/// Tells the props apart by the sizes `plateau.rs` gives them: the shorter
/// and longer side on the ground and the height above it, meters.
fn kind(short: f64, long: f64, height: f64) -> Prop {
    let near = |a: f64, b: f64| (a - b).abs() < 0.03;
    if near(short, 0.4) && near(long, 0.4) && height > 2.0 {
        Prop::Tree
    } else if near(short, 0.3) && near(long, 0.3) && height > 7.0 {
        Prop::LampPost
    } else if near(short, 0.7) && near(long, 1.0) && height > 1.5 {
        Prop::VendingMachine
    } else {
        Prop::Box
    }
}

/// The street furniture of a city as items to draw; its machines and lamps
/// face the route.
pub(crate) fn prop_items(city: &PlateauCity, route: &[(f64, f64)]) -> Vec<RenderSceneItem> {
    let hedges: HashMap<u32, _> = city.hedges.iter().map(|h| (h.object, h)).collect();
    let mut boxes: BTreeMap<u32, Vec<[Vec3; 3]>> = BTreeMap::new();
    for tri in city
        .mesh
        .triangles()
        .iter()
        .filter(|t| t.object >= 1_000_000)
    {
        boxes.entry(tri.object).or_default().push(tri.vertices);
    }
    let mut leaves = SolidMesh::default();
    let mut batch = Batch::default();
    let mut walls = Builder::default();
    for (object, triangles) in &boxes {
        let (mut lo, mut hi) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        for v in triangles.iter().flatten() {
            (lo, hi) = (lo.min(*v), hi.max(*v));
        }
        let (centre, size) = ((lo + hi) * 0.5, hi - lo);
        let ground = city.ground_m(centre.x, centre.y);
        let seed = i64::from(*object);
        if let Some(h) = hedges.get(object) {
            let frame = Transform3 {
                translation: p(h.center.0, h.center.1, ground),
                rotation: Quat::from_rotation_y(h.yaw),
                scale: Vec3::ONE,
            };
            let half = Vec3::new(0.5 * h.length_m, hi.z - ground, 0.5 * h.width_m);
            hedge(&mut leaves, &frame, half, seed);
            continue;
        }
        let toward = nearest(route, (centre.x, centre.y));
        let face = (toward.1 - centre.y).atan2(toward.0 - centre.x);
        let mut place = |parts: Vec<(Builder, Finish)>, yaw: f64| {
            let at = Transform3 {
                translation: p(centre.x, centre.y, ground),
                rotation: Quat::from_rotation_y(yaw),
                scale: Vec3::ONE,
            };
            for (builder, finish) in parts {
                batch.place(&builder.part(finish), at);
            }
        };
        match kind(size.x.min(size.y), size.x.max(size.y), hi.z - ground) {
            Prop::Tree => {
                place(vec![(trunk(), matt(TRUNK))], 0.0);
                crown(&mut leaves, p(centre.x, centre.y, ground), seed);
            }
            Prop::LampPost => place(lamp_post(), face),
            Prop::VendingMachine => {
                // Its broad side that is nearer to facing the route.
                let across = if size.x > size.y { 0.5 * PI } else { 0.0 };
                let turned = (face - across).cos() < 0.0;
                place(
                    vending_machine(MACHINES[*object as usize % MACHINES.len()]),
                    if turned { across + PI } else { across },
                );
            }
            Prop::Box => {
                for t in triangles {
                    let c = t.map(|v| p(v.x, v.y, v.z));
                    let normal = (c[1] - c[0]).cross(c[2] - c[0]).normalize_or(Vec3::Y);
                    walls.flat(&c, normal);
                }
            }
        }
    }
    batch.place(&walls.part(matt(WALL)), Transform3::IDENTITY);
    let mut scene = RenderScene::new();
    batch.finish(&mut scene);
    if !leaves.positions.is_empty() {
        let mut item = leaves.item([1.0; 4], 0.85, 0.0, [0.0; 3]);
        item.base_color_texture = Some(Arc::new(foliage()));
        scene.items.push(item);
    }
    // Nothing to draw for an empty builder.
    scene
        .items
        .retain(|i| i.mesh.as_ref().is_none_or(|m| !m.indices.is_empty()));
    scene.items
}

fn nearest(route: &[(f64, f64)], (x, y): (f64, f64)) -> (f64, f64) {
    route
        .iter()
        .copied()
        .min_by(|a, b| {
            (a.0 - x)
                .hypot(a.1 - y)
                .total_cmp(&(b.0 - x).hypot(b.1 - y))
        })
        .unwrap_or((x + 1.0, y))
}

/// A leaf (a small rhombus) at `at`, facing roughly along `out`, its colour
/// from a point of the foliage texture: the left half green, the right gold.
fn leaf(mesh: &mut SolidMesh, at: Vec3, out: Vec3, size: f64, gold: bool, draw: [f64; 4]) {
    let tilt = Vec3::new(draw[0] - 0.5, draw[1] - 0.5, draw[2] - 0.5) * 1.3;
    let normal = (out + tilt).normalize_or(Vec3::Y);
    let helper = if normal.y.abs() < 0.9 {
        Vec3::Y
    } else {
        Vec3::X
    };
    let u = normal.cross(helper).normalize();
    let v = normal.cross(u);
    let (s, c) = (TAU * draw[3]).sin_cos();
    let (a, b) = ((u * c + v * s) * size, (v * c - u * s) * size * 0.6);
    let left = if gold { 0.52 } else { 0.02 };
    let colour = [(left + 0.46 * draw[1]) as f32, draw[3] as f32];
    // Light the leaves as the whole they make up, not one by one.
    let lit = (out + normal * 0.5).normalize_or(Vec3::Y);
    mesh.textured([at - a, at - b, at + a], lit, [colour; 3]);
    mesh.textured([at - a, at + a, at + b], lit, [colour; 3]);
}

fn draws(seed: i64, k: usize) -> [f64; 4] {
    [0, 1, 2, 3].map(|c| hash(seed, k as i64, 40 + c))
}

/// A clipped hedge: a leafy box (half length, height, half width).
fn hedge(mesh: &mut SolidMesh, frame: &Transform3, half: Vec3, seed: i64) {
    let (l, h, w) = (half.x, half.y, half.z);
    // The dark inside.
    let inner = |x: f64, y: f64, z: f64| {
        frame.transform_point(Vec3::new(x * (l - 0.03), y * (h - 0.05), z * (w - 0.05)))
    };
    let dark = [[0.01, 0.01]; 3];
    for (q, n) in [
        (
            [(-1., 0., 1.), (1., 0., 1.), (1., 1., 1.), (-1., 1., 1.)],
            Vec3::Z,
        ),
        (
            [(1., 0., -1.), (-1., 0., -1.), (-1., 1., -1.), (1., 1., -1.)],
            -Vec3::Z,
        ),
        (
            [(1., 0., 1.), (1., 0., -1.), (1., 1., -1.), (1., 1., 1.)],
            Vec3::X,
        ),
        (
            [(-1., 0., -1.), (-1., 0., 1.), (-1., 1., 1.), (-1., 1., -1.)],
            -Vec3::X,
        ),
        (
            [(-1., 1., 1.), (1., 1., 1.), (1., 1., -1.), (-1., 1., -1.)],
            Vec3::Y,
        ),
    ] {
        let c = q.map(|(x, y, z)| inner(x, y, z));
        let n = frame.rotation * n;
        mesh.textured([c[0], c[1], c[2]], n, dark);
        mesh.textured([c[0], c[2], c[3]], n, dark);
    }
    let (sides, top) = (2.0 * l * h, 2.0 * l * 2.0 * w);
    let count = ((2.0 * sides + top) * HEDGE_LEAVES_PER_M2) as usize;
    for k in 0..count {
        let (d, e) = (draws(seed, 2 * k), draws(seed, 2 * k + 1));
        let x = (2.0 * d[0] - 1.0) * l;
        let pick = d[2] * (2.0 * sides + top);
        let bump = 0.04 * (e[2] - 0.4);
        let (at, out) = if pick < top {
            (Vec3::new(x, h + bump, (2.0 * d[1] - 1.0) * w), Vec3::Y)
        } else {
            let side = if pick < top + sides { 1.0 } else { -1.0 };
            (Vec3::new(x, d[1] * h, side * (w + bump)), Vec3::Z * side)
        };
        leaf(
            mesh,
            frame.transform_point(at),
            frame.rotation * out,
            0.075,
            false,
            e,
        );
    }
}

/// A street tree's crown above its 3 m trunk, green or gold: the survey
/// photos show the city in autumn.
fn crown(mesh: &mut SolidMesh, foot: Vec3, seed: i64) {
    let gold = hash(seed, 1, 39) < 0.6;
    let radius = 1.3 + 0.5 * hash(seed, 2, 39);
    // Leaves in clumps on an upright ellipsoid.
    let clumps: Vec<(Vec3, f64)> = (0..26)
        .map(|k| {
            let d = draws(seed, 90_000 + k);
            let (s, c) = (TAU * d[0]).sin_cos();
            let y = 2.0 * d[1] - 1.0;
            let r = (1.0 - y * y).sqrt() * (0.45 + 0.4 * d[2]);
            let at = Vec3::new(r * c * radius, 4.6 + 2.0 * y * 0.85, r * s * radius);
            (at, 0.55 + 0.35 * d[3])
        })
        .collect();
    let middle = Vec3::Y * 4.4;
    for k in 0..TREE_LEAVES {
        let (d, e) = (draws(seed, 2 * k), draws(seed, 2 * k + 1));
        let (centre, size) = clumps[k % clumps.len()];
        let (s, c) = (TAU * d[0]).sin_cos();
        let y = 2.0 * d[1] - 1.0;
        let r = (1.0 - y * y).sqrt();
        let way = Vec3::new(r * c, y, r * s);
        let at = centre + way * size * (0.7 + 0.3 * d[2]);
        let out = (way + (at - middle) * 0.5).normalize_or(Vec3::Y);
        leaf(mesh, foot + at, out, 0.13, gold, e);
    }
}

fn trunk() -> Builder {
    let mut b = Builder::default();
    b.rod(Vec3::ZERO, Vec3::Y * 3.2, (0.17, 0.12), 10);
    b.rod(Vec3::Y * 3.2, Vec3::Y * 5.6, (0.12, 0.04), 8);
    for (k, y) in [2.9, 3.3, 3.8, 4.3].into_iter().enumerate() {
        let (s, c) = (2.4 * k as f64).sin_cos();
        let tip = Vec3::new(c * 0.9, y + 1.0, s * 0.9);
        b.rod(Vec3::Y * y, tip, (0.06, 0.02), 6);
    }
    b
}

/// An 8 m post whose lamp reaches out along +x.
fn lamp_post() -> Vec<(Builder, Finish)> {
    let (mut post, mut light) = <(Builder, Builder)>::default();
    post.rod(Vec3::ZERO, Vec3::Y * 0.9, (0.13, 0.12), 14);
    post.rod(Vec3::Y * 0.9, Vec3::Y * 7.9, (0.085, 0.055), 14);
    let elbow = Vec3::new(0.35, 8.0, 0.0);
    post.rod(Vec3::Y * 7.8, elbow, (0.045, 0.04), 8);
    post.rod(elbow, Vec3::new(1.1, 8.08, 0.0), (0.04, 0.035), 8);
    post.block(Vec3::new(1.35, 8.1, 0.0), Vec3::new(0.62, 0.09, 0.24));
    light.block(Vec3::new(1.38, 8.05, 0.0), Vec3::new(0.46, 0.03, 0.18));
    vec![(post, gloss(POST)), (light, lamp([240, 240, 228]))]
}

/// A drinks machine 1 m wide and 1.8 m tall, its front at +x.
fn vending_machine(paint: [u8; 3]) -> Vec<(Builder, Finish)> {
    let (mut body, mut window, mut dark) = <(Builder, Builder, Builder)>::default();
    body.block(Vec3::new(0.0, 0.93, 0.0), Vec3::new(0.7, 1.74, 1.0));
    window.block(Vec3::new(0.35, 1.3, 0.0), Vec3::new(0.02, 0.8, 0.88));
    dark.block(Vec3::new(0.355, 0.38, -0.05), Vec3::new(0.02, 0.2, 0.6));
    dark.block(Vec3::new(0.355, 0.72, 0.3), Vec3::new(0.02, 0.16, 0.2));
    dark.block(Vec3::new(0.0, 0.03, 0.0), Vec3::new(0.62, 0.06, 0.94));
    let mut drinks: [Builder; 4] = Default::default();
    for row in 0..3 {
        let y = 1.0 + 0.26 * f64::from(row);
        dark.block(
            Vec3::new(0.365, y - 0.02, 0.0),
            Vec3::new(0.02, 0.025, 0.86),
        );
        for k in 0..9 {
            let z = -0.38 + 0.095 * f64::from(k);
            let at = Vec3::new(0.37, y, z);
            drinks[(k * 5 + row * 3) as usize % 4].rod(at, at + Vec3::Y * 0.17, (0.03, 0.026), 8);
        }
    }
    let mut parts = vec![
        (body, gloss(paint)),
        (window, lamp([226, 232, 236])),
        (dark, matt([40, 42, 46])),
    ];
    let colours = [[190, 40, 36], [44, 110, 60], [226, 190, 70], [40, 66, 130]];
    parts.extend(drinks.into_iter().zip(colours.map(gloss)));
    parts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn street_furniture_is_told_apart_by_size() {
        assert_eq!(kind(0.4, 0.4, 3.0), Prop::Tree);
        assert_eq!(kind(0.3, 0.3, 8.0), Prop::LampPost);
        assert_eq!(kind(0.7, 1.0, 1.8), Prop::VendingMachine);
        assert_eq!(kind(0.25, 5.0, 1.0), Prop::Box);
    }

    #[test]
    fn a_hedge_stays_close_to_the_box_the_sensors_see() {
        let mut mesh = SolidMesh::default();
        hedge(
            &mut mesh,
            &Transform3::IDENTITY,
            Vec3::new(2.5, 1.0, 0.4),
            7,
        );
        assert!(mesh.positions.len() > 1_000);
        for [x, y, z] in &mesh.positions {
            assert!(x.abs() < 2.6 && (-0.1..1.12).contains(y) && z.abs() < 0.52);
        }
    }
}
