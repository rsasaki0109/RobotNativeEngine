//! Flat roofs with something on them: a waterproofed surface, a parapet
//! along the edges, and the stair houses, water tanks, air conditioners,
//! cooling towers and ducts that stand on roofs in Tokyo, chosen by each
//! building's height and the free area of the roof.
//!
//! The render only: the GNSS ray tracing and the LiDAR use the mesh as it is.

use crate::facades::wall_colour;
use crate::plateau::{Building, GLASS_TOWER_HEIGHT_M};
use crate::render::{linear, p, SolidMesh};
use crate::streets::{hash, noise, to_srgb};
use rne_math::{Quat, Vec3};
use rne_render::{ImageFrame, RenderSceneItem};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;
use std::sync::Arc;

/// Steeper surfaces are pitched roofs, left as they are.
const FLAT_NORMAL_Z: f64 = 0.985;
/// Roof surfaces of one building closer in height than this are one roof.
const LEVEL_GAP_M: f64 = 0.4;
/// One tile of the roof texture spans this, metres.
const TILE_M: f64 = 8.0;
/// Equipment keeps this far from the camera's line to the robot.
const SIGHT_CLEARANCE_M: f64 = 2.5;

/// The roof finishes (sRGB): concrete, green urethane, pale sheet, brown
/// asphalt felt.
const FINISHES: [[u8; 3]; 4] = [
    [150, 149, 146],
    [118, 134, 114],
    [178, 180, 178],
    [138, 128, 118],
];

type Triangle = [Vec3; 3];

/// Collects the roofs of the city and turns them into draw items.
#[derive(Default)]
pub(crate) struct Rooftops {
    /// Upward triangles per building, flat and pitched (ENU).
    flat: BTreeMap<usize, Vec<Triangle>>,
    pitched: BTreeMap<usize, Vec<Triangle>>,
}

impl Rooftops {
    /// Takes an upward ENU triangle of a building. Returns false for a
    /// pitched one, which the caller draws as before.
    pub(crate) fn add(&mut self, index: usize, normal: Vec3, enu: Triangle) -> bool {
        let flat = normal.z > FLAT_NORMAL_Z;
        let roofs = if flat {
            &mut self.flat
        } else {
            &mut self.pitched
        };
        roofs.entry(index).or_default().push(enu);
        flat
    }

    /// The roofs and what stands on them; nothing is placed within
    /// [`SIGHT_CLEARANCE_M`] of the `sights`, the camera's lines to the robot.
    pub(crate) fn items(
        self,
        buildings: &[Building],
        sights: &[(Vec3, Vec3)],
    ) -> Vec<RenderSceneItem> {
        let mut parts = Parts::default();
        for (index, mut triangles) in self.flat {
            triangles.sort_by(|a, b| mean_z(a).total_cmp(&mean_z(b)));
            let mut levels: Vec<Vec<Triangle>> = Vec::new();
            for t in &triangles {
                match levels.last_mut() {
                    Some(level)
                        if level
                            .last()
                            .is_some_and(|l| mean_z(t) - mean_z(l) < LEVEL_GAP_M) =>
                    {
                        level.push(*t);
                    }
                    _ => levels.push(vec![*t]),
                }
            }
            let pitched = self.pitched.get(&index).map_or(&[][..], Vec::as_slice);
            for (k, level) in levels.iter().enumerate() {
                let above: Vec<Triangle> = levels[k + 1..]
                    .iter()
                    .flatten()
                    .chain(pitched.iter().filter(|t| mean_z(t) > mean_z(&level[0])))
                    .copied()
                    .collect();
                let seed = (index as u64) * 64 + k as u64;
                parts.roof(&buildings[index], index, level, &above, sights, seed);
            }
        }
        parts.items()
    }
}

fn mean_z(t: &Triangle) -> f64 {
    (t[0].z + t[1].z + t[2].z) / 3.0
}

/// Whether `(x, y)` lies in one of the triangles, seen from above.
fn covered(triangles: &[Triangle], x: f64, y: f64) -> bool {
    triangles.iter().any(|t| {
        let side = |a: Vec3, b: Vec3| (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x);
        let s = [side(t[0], t[1]), side(t[1], t[2]), side(t[2], t[0])];
        s.iter().all(|&v| v >= 0.0) || s.iter().all(|&v| v <= 0.0)
    })
}

/// A roof's free area as a grid along its longest edge.
struct Plan {
    /// The grid's axes in the ENU plane: `u` along the roof, `v` across it.
    u: (f64, f64),
    origin: (f64, f64),
    cell: f64,
    size: (usize, usize),
    free: Vec<bool>,
    z: f64,
}

impl Plan {
    fn new(roof: &[Triangle], above: &[Triangle]) -> Self {
        let mut longest = (0.0, (1.0, 0.0));
        for t in roof {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let (dx, dy) = (b.x - a.x, b.y - a.y);
                let length = dx.hypot(dy);
                if length > longest.0 {
                    longest = (length, (dx / length, dy / length));
                }
            }
        }
        let u = longest.1;
        let local = |v: Vec3| (v.x * u.0 + v.y * u.1, -v.x * u.1 + v.y * u.0);
        let (mut lo, mut hi) = (
            (f64::INFINITY, f64::INFINITY),
            (f64::NEG_INFINITY, f64::NEG_INFINITY),
        );
        for (a, b) in roof.iter().flatten().map(|&v| local(v)) {
            lo = (lo.0.min(a), lo.1.min(b));
            hi = (hi.0.max(a), hi.1.max(b));
        }
        let span = (hi.0 - lo.0).max(hi.1 - lo.1);
        let cell = if span > 60.0 { 1.0 } else { 0.5 };
        let size = (
            ((hi.0 - lo.0) / cell).ceil().max(1.0) as usize,
            ((hi.1 - lo.1) / cell).ceil().max(1.0) as usize,
        );
        let mut plan = Self {
            u,
            origin: lo,
            cell,
            size,
            free: vec![false; size.0 * size.1],
            z: roof.iter().map(mean_z).fold(f64::NEG_INFINITY, f64::max),
        };
        for (triangles, value) in [(roof, true), (above, false)] {
            for t in triangles {
                plan.raster(t, value);
            }
        }
        plan
    }

    fn world(&self, a: f64, b: f64) -> (f64, f64) {
        (a * self.u.0 - b * self.u.1, a * self.u.1 + b * self.u.0)
    }

    /// Marks the cells whose centre lies in the triangle.
    fn raster(&mut self, t: &Triangle, value: bool) {
        let c = t.map(|v| {
            (
                (v.x * self.u.0 + v.y * self.u.1 - self.origin.0) / self.cell,
                (-v.x * self.u.1 + v.y * self.u.0 - self.origin.1) / self.cell,
            )
        });
        let range = |k: fn(&(f64, f64)) -> f64, n: usize| {
            let lo = c.iter().map(k).fold(f64::INFINITY, f64::min);
            let hi = c.iter().map(k).fold(f64::NEG_INFINITY, f64::max);
            let clamp = |v: f64| v.clamp(0.0, n as f64) as usize;
            clamp(lo.floor())..clamp(hi.ceil())
        };
        for j in range(|p| p.1, self.size.1) {
            for i in range(|p| p.0, self.size.0) {
                let centre = [Vec3::new(i as f64 + 0.5, j as f64 + 0.5, 0.0)];
                let flat = c.map(|(x, y)| Vec3::new(x, y, 0.0));
                if covered(&[flat], centre[0].x, centre[0].y) {
                    self.free[j * self.size.0 + i] = value;
                }
            }
        }
    }

    fn area(&self) -> f64 {
        self.free.iter().filter(|&&f| f).count() as f64 * self.cell * self.cell
    }

    /// Cells within `margin` of a `w` by `d` box at grid position `(i, j)`,
    /// or `None` where it reaches past the grid.
    fn cells(&self, i: usize, j: usize, w: f64, d: f64) -> Option<Vec<usize>> {
        let n = |m: f64| (m / self.cell).ceil() as usize;
        let (nw, nd) = (n(w), n(d));
        (i + nw <= self.size.0 && j + nd <= self.size.1).then(|| {
            (j..j + nd)
                .flat_map(|b| (i..i + nw).map(move |a| (a, b)))
                .map(|(a, b)| b * self.size.0 + a)
                .collect()
        })
    }

    /// Finds room for a `w` by `d` by `h` box with `margin` around it, clear
    /// of the camera's sights, takes it and returns its centre (ENU).
    fn place(
        &mut self,
        (w, d, h): (f64, f64, f64),
        margin: f64,
        sights: &[(Vec3, Vec3)],
        dice: &mut Dice,
    ) -> Option<Vec3> {
        let (fw, fd) = (w + 2.0 * margin, d + 2.0 * margin);
        for _ in 0..30 {
            let i = (dice.roll() * self.size.0 as f64) as usize;
            let j = (dice.roll() * self.size.1 as f64) as usize;
            let Some(cells) = self.cells(i, j, fw, fd) else {
                continue;
            };
            if !cells.iter().all(|&c| self.free[c]) {
                continue;
            }
            let (x, y) = self.world(
                self.origin.0 + i as f64 * self.cell + fw * 0.5,
                self.origin.1 + j as f64 * self.cell + fd * 0.5,
            );
            let reach = 0.5 * w.hypot(d).hypot(h) + SIGHT_CLEARANCE_M;
            let centre = Vec3::new(x, y, self.z + 0.5 * h);
            if sights
                .iter()
                .any(|&(a, b)| segment_distance(centre, a, b) < reach)
            {
                continue;
            }
            for c in cells {
                self.free[c] = false;
            }
            return Some(Vec3::new(x, y, self.z));
        }
        None
    }
}

pub(crate) fn segment_distance(v: Vec3, a: Vec3, b: Vec3) -> f64 {
    let d = b - a;
    let t = ((v - a).dot(d) / d.dot(d).max(1.0e-9)).clamp(0.0, 1.0);
    (v - a - d * t).length()
}

/// Repeatable numbers in 0..1 from a seed.
struct Dice {
    seed: u64,
    count: i64,
}

impl Dice {
    fn roll(&mut self) -> f64 {
        self.count += 1;
        hash(self.count, 11, self.seed)
    }

    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.roll()
    }
}

/// The meshes, one per material.
#[derive(Default)]
struct Parts {
    surfaces: [SolidMesh; FINISHES.len()],
    /// Parapets and stair houses in the colour of the building's walls.
    walls: BTreeMap<[u8; 3], SolidMesh>,
    metal: SolidMesh,
    tanks: SolidMesh,
    dark: SolidMesh,
}

/// A box standing at `foot` (ENU), turned with the roof; `w` along it.
fn stand(mesh: &mut SolidMesh, foot: Vec3, (w, d, h): (f64, f64, f64), turn: f64) {
    mesh.box_at(
        p(foot.x, foot.y, foot.z + 0.5 * h),
        Vec3::new(0.5 * w, 0.5 * h, 0.5 * d),
        Quat::from_rotation_y(turn),
    );
}

/// A flat disc facing up.
fn disc(mesh: &mut SolidMesh, centre: Vec3, radius: f64) {
    let rim = |k: usize| {
        let a = k as f64 / 12.0 * TAU;
        p(
            centre.x + radius * a.cos(),
            centre.y + radius * a.sin(),
            centre.z,
        )
    };
    for k in 0..12 {
        mesh.triangle(
            [p(centre.x, centre.y, centre.z), rim(k), rim(k + 1)],
            Vec3::Y,
        );
    }
}

impl Parts {
    fn roof(
        &mut self,
        building: &Building,
        index: usize,
        roof: &[Triangle],
        above: &[Triangle],
        sights: &[(Vec3, Vec3)],
        seed: u64,
    ) {
        let mut dice = Dice { seed, count: 0 };
        let mut plan = Plan::new(roof, above);
        let height = plan.z - building.z_range.0;
        let tower = building.z_range.1 - building.z_range.0 >= GLASS_TOWER_HEIGHT_M;
        // One finish per building, green urethane mostly on low ones.
        let pick = hash(index as i64, 3, 57);
        let finish = match (height < 25.0, pick) {
            (true, r) if r < 0.4 => 1,
            (_, r) if r < 0.6 => 0,
            (_, r) if r < 0.85 => 2,
            _ => 3,
        };
        let surface = &mut self.surfaces[finish];
        for t in roof {
            let uv = t.map(|v| {
                [
                    ((v.x * plan.u.0 + v.y * plan.u.1) / TILE_M) as f32,
                    ((v.y * plan.u.0 - v.x * plan.u.1) / TILE_M) as f32,
                ]
            });
            let c = t.map(|v| p(v.x, v.y, v.z));
            surface.textured(c, Vec3::Y, uv);
            surface.textured([c[0], c[2], c[1]], -Vec3::Y, [uv[0], uv[2], uv[1]]);
        }

        let area = plan.area();
        if area < 8.0 || height < 2.5 {
            return;
        }
        let wall = wall_colour(building, index, tower);
        let walls = self.walls.entry(wall).or_default();
        let rail = if height < 12.0 {
            dice.between(0.3, 0.6)
        } else {
            dice.between(0.6, 1.1)
        };
        parapet(walls, roof, above, rail);
        if area < 15.0 {
            return;
        }

        let turn = plan.u.1.atan2(plan.u.0);
        let across = (-plan.u.1, plan.u.0);
        // The stairs come out on the highest roof only.
        if above.is_empty() && !tower && height > 9.0 && area > 70.0 {
            let size = (
                dice.between(3.0, 5.0),
                dice.between(2.6, 3.6),
                dice.between(2.5, 3.0),
            );
            if let Some(at) = plan.place(size, 1.2, sights, &mut dice) {
                stand(walls, at, size, turn);
                let top = at + Vec3::Z * size.2;
                stand(
                    &mut self.metal,
                    top,
                    (size.0 + 0.3, size.1 + 0.3, 0.15),
                    turn,
                );
                // Its door.
                let front = 0.5 * size.1;
                let door = at + Vec3::new(across.0 * front, across.1 * front, 0.0);
                stand(&mut self.dark, door, (0.9, 0.08, 2.0), turn);
            }
        }
        if !tower && (10.0..45.0).contains(&height) && area > 60.0 && dice.roll() < 0.6 {
            let side = dice.between(1.8, 2.6);
            let size = (side * 1.3, side, 0.7 + side);
            if let Some(at) = plan.place(size, 0.8, sights, &mut dice) {
                stand(
                    &mut self.dark,
                    at,
                    (size.0 * 0.85, size.1 * 0.85, 0.7),
                    turn,
                );
                stand(
                    &mut self.tanks,
                    at + Vec3::Z * 0.7,
                    (size.0, size.1, side),
                    turn,
                );
            }
        }
        if tower {
            for _ in 0..((area / 220.0) as usize).clamp(1, 8) {
                let size = (6.0, 3.2, 3.0);
                let Some(at) = plan.place(size, 1.0, sights, &mut dice) else {
                    continue;
                };
                stand(&mut self.metal, at, size, turn);
                for side in [-1.5, 1.5] {
                    let fan = at + Vec3::new(plan.u.0 * side, plan.u.1 * side, size.2 + 0.02);
                    disc(&mut self.dark, fan, 1.2);
                }
            }
        }
        // Rows of outdoor units: many on offices and shops, a few on flats,
        // whose units stand on the balconies.
        let rows = if height < 9.0 {
            area / 60.0
        } else {
            area / 45.0
        };
        for _ in 0..(rows.round() as usize).clamp(1, 16) {
            let units = 1 + (dice.roll() * 4.0) as usize;
            let (w, d, h) = if dice.roll() < 0.55 {
                (0.95, 0.8, 1.6)
            } else {
                (0.85, 0.4, 0.8)
            };
            let pitch = w + 0.2;
            let size = (units as f64 * pitch, d, h + 0.15);
            let Some(at) = plan.place(size, 0.5, sights, &mut dice) else {
                continue;
            };
            stand(&mut self.dark, at, (size.0, d * 0.7, 0.15), turn);
            for k in 0..units {
                let along = (k as f64 + 0.5) * pitch - 0.5 * size.0;
                let foot = at + Vec3::new(plan.u.0 * along, plan.u.1 * along, 0.15);
                stand(&mut self.metal, foot, (w, d, h), turn);
                if d > 0.6 {
                    disc(&mut self.dark, foot + Vec3::Z * (h + 0.02), 0.32);
                } else {
                    // The fan behind its grille, on the front.
                    let front = 0.5 * d;
                    let grille = foot + Vec3::new(across.0 * front, across.1 * front, 0.12);
                    stand(&mut self.dark, grille, (0.5, 0.03, 0.55), turn);
                }
            }
        }
        for _ in 0..((area / 180.0) as usize).min(6) {
            let size = (dice.between(4.0, 9.0), 0.5, 0.75);
            if let Some(at) = plan.place(size, 0.3, sights, &mut dice) {
                stand(
                    &mut self.metal,
                    at + Vec3::Z * 0.25,
                    (size.0, 0.5, 0.5),
                    turn,
                );
            }
        }
    }

    fn items(self) -> Vec<RenderSceneItem> {
        let mut items = Vec::new();
        let texture = Arc::new(sheet());
        for (mesh, colour) in self.surfaces.into_iter().zip(FINISHES) {
            if mesh.positions.is_empty() {
                continue;
            }
            let mut item = mesh.item(linear(colour), 0.9, 0.0, [0.0; 3]);
            item.base_color_texture = Some(texture.clone());
            items.push(item);
        }
        let solids = self
            .walls
            .into_iter()
            .map(|(colour, mesh)| (mesh, colour, 0.8, 0.0))
            .chain([
                (self.metal, [186, 188, 186], 0.55, 0.2),
                (self.tanks, [214, 210, 192], 0.6, 0.0),
                (self.dark, [62, 65, 68], 0.8, 0.1),
            ]);
        for (mesh, colour, roughness, metallic) in solids {
            if !mesh.positions.is_empty() {
                items.push(mesh.item(linear(colour), roughness, metallic, [0.0; 3]));
            }
        }
        items
    }
}

/// A low wall just inside every outer edge of the roof: where one side of
/// the edge is roof and the other neither roof nor a higher part.
fn parapet(mesh: &mut SolidMesh, roof: &[Triangle], above: &[Triangle], height: f64) {
    const THICK_M: f64 = 0.2;
    let key = |v: Vec3| ((v.x * 100.0).round() as i64, (v.y * 100.0).round() as i64);
    let mut seen = BTreeSet::new();
    for t in roof {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let (ka, kb) = (key(a), key(b));
            if !seen.insert((ka.min(kb), ka.max(kb))) {
                continue;
            }
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let length = dx.hypot(dy);
            if length < 0.1 {
                continue;
            }
            let (nx, ny) = (-dy / length, dx / length);
            let (mx, my) = (0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
            let off = 0.15;
            let left = covered(roof, mx + nx * off, my + ny * off);
            let right = covered(roof, mx - nx * off, my - ny * off);
            if left == right {
                continue;
            }
            let inward = if left { 1.0 } else { -1.0 };
            if covered(above, mx - inward * nx * off, my - inward * ny * off) {
                continue;
            }
            let shift = inward * 0.5 * THICK_M;
            let foot = Vec3::new(mx + nx * shift, my + ny * shift, 0.5 * (a.z + b.z));
            stand(mesh, foot, (length, THICK_M, height), dy.atan2(dx));
        }
    }
}

/// The waterproofing, tinted by the finish: seams every 2 m, stains and
/// puddle marks.
fn sheet() -> ImageFrame {
    const SIZE: u32 = 512;
    let mut rgba = Vec::with_capacity((SIZE * SIZE * 4) as usize);
    for y in 0..SIZE {
        for x in 0..SIZE {
            let (u, v) = (
                f64::from(x) / f64::from(SIZE),
                f64::from(y) / f64::from(SIZE),
            );
            let seam = x % (SIZE / 4) < 3 || y % (SIZE / 2) < 3;
            let broad = noise(u, v, 3, 71) * 0.6 + noise(u, v, 7, 72) * 0.4;
            let puddle = if noise(u, v, 5, 73) > 0.72 { 0.9 } else { 1.0 };
            let grain = hash(i64::from(x), i64::from(y), 74) - 0.5;
            let tone = (0.98 + (broad - 0.5) * 0.22 + grain * 0.03)
                * puddle
                * if seam { 0.86 } else { 1.0 };
            rgba.extend(to_srgb([tone * 235.0; 3]));
        }
    }
    ImageFrame::from_rgba8(SIZE, SIZE, rgba)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A `w` by `d` rectangle at height `z`, as two triangles.
    fn slab(x: f64, y: f64, w: f64, d: f64, z: f64) -> [Triangle; 2] {
        let v = |a: f64, b: f64| Vec3::new(x + a * w, y + b * d, z);
        [
            [v(0.0, 0.0), v(1.0, 0.0), v(1.0, 1.0)],
            [v(0.0, 0.0), v(1.0, 1.0), v(0.0, 1.0)],
        ]
    }

    #[test]
    fn the_plan_leaves_out_what_a_higher_part_covers() {
        let plan = Plan::new(
            &slab(5.0, -3.0, 20.0, 10.0, 12.0),
            &slab(5.0, -3.0, 5.0, 10.0, 16.0),
        );
        assert!((plan.area() - 150.0).abs() < 5.0, "{}", plan.area());
    }

    #[test]
    fn equipment_stands_on_the_roof_apart_and_out_of_the_sights() {
        let roof = slab(0.0, 0.0, 30.0, 12.0, 20.0);
        let sight = (Vec3::new(10.0, -20.0, 0.0), Vec3::new(10.0, 20.0, 40.0));
        let mut plan = Plan::new(&roof, &[]);
        let mut dice = Dice { seed: 5, count: 0 };
        let mut placed: Vec<Vec3> = Vec::new();
        for _ in 0..12 {
            if let Some(at) = plan.place((2.0, 2.0, 2.0), 0.5, &[sight], &mut dice) {
                assert!((1.5..=28.5).contains(&at.x) && (1.5..=10.5).contains(&at.y));
                assert!(segment_distance(at, sight.0, sight.1) > SIGHT_CLEARANCE_M);
                for other in &placed {
                    let d = (*other - at).abs();
                    assert!(d.x > 2.0 || d.y > 2.0, "{at} and {other} overlap");
                }
                placed.push(at);
            }
        }
        assert!(placed.len() > 4, "only {} placed", placed.len());
    }

    #[test]
    fn the_parapet_follows_the_outline_only() {
        let quads = |roof: &[Triangle], above: &[Triangle]| {
            let mut mesh = SolidMesh::default();
            parapet(&mut mesh, roof, above, 1.0);
            // Twelve triangles of three corners per box.
            mesh.positions.len() / 36
        };
        let roof = slab(0.0, 0.0, 10.0, 8.0, 10.0);
        // Four sides, not the diagonal.
        assert_eq!(quads(&roof, &[]), 4);
        // None where a higher part of the building begins.
        assert_eq!(quads(&roof, &slab(10.0, 0.0, 5.0, 8.0, 15.0)), 3);
        // Nor between two halves of a roof.
        let halves = [roof, slab(10.0, 0.0, 10.0, 8.0, 10.0)].concat();
        assert_eq!(quads(&halves, &[]), 6);
    }
}
