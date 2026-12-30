//! Walls with depth for the render: the triangles of each PLATEAU wall
//! grouped into planes, whole bays and storeys fitted to them, and along the
//! route the parts that stand out of the plane built as geometry — piers and
//! spandrels around set-back windows, mullion fins, balconies — so that they
//! cast shadows. At street level shop fronts with name boards and awnings,
//! above them blade signs.
//!
//! The render only: the GNSS ray tracing and the LiDAR use the mesh as it is.

use crate::facades::{style_of, Pattern, Style, STYLES};
use crate::plateau::{Building, PlateauCity};
use crate::props::Kit;
use crate::render::{linear, p, SolidMesh};
use crate::streets::hash;
use rne_math::Vec3;
use rne_render::{ImageFrame, RenderSceneItem};
use std::collections::BTreeMap;
use std::sync::Arc;

/// Walls farther than this from the route stay flat, metres.
const RELIEF_REACH_M: f64 = 110.0;
/// Shop fronts are built within this distance of the route, metres.
const SHOP_REACH_M: f64 = 45.0;
/// The height of a shop front and of the name board at its top, metres.
const SHOP_M: f64 = 3.6;
const BOARD_M: f64 = 0.75;
/// Blade signs keep this far from the camera's lines to the robot.
const SIGHT_CLEARANCE_M: f64 = 2.5;

/// A wall plane: `n` outward, `d` its offset, its triangles in the plane's
/// coordinates (`a` to the right seen from outside, `z` up).
struct Wall {
    n: (f64, f64),
    d: f64,
    glass: bool,
    triangles: Vec<[(f64, f64); 3]>,
    a: (f64, f64),
    z: (f64, f64),
}

impl Wall {
    /// The ENU point at `(a, z)`, `out` metres in front of the plane.
    fn at(&self, a: f64, z: f64, out: f64) -> Vec3 {
        let d = self.d + out;
        Vec3::new(self.n.0 * d - self.n.1 * a, self.n.1 * d + self.n.0 * a, z)
    }

    fn covers(&self, a: f64, z: f64) -> bool {
        self.triangles.iter().any(|t| {
            let side =
                |p: (f64, f64), q: (f64, f64)| (q.0 - p.0) * (z - p.1) - (q.1 - p.1) * (a - p.0);
            let s = [side(t[0], t[1]), side(t[1], t[2]), side(t[2], t[0])];
            s.iter().all(|&v| v >= -1.0e-9) || s.iter().all(|&v| v <= 1.0e-9)
        })
    }

    /// Whether the rectangle lies on the wall (its corners and centre do).
    fn holds(&self, a: (f64, f64), z: (f64, f64)) -> bool {
        const INSET_M: f64 = 0.03;
        let (a0, a1) = (a.0 + INSET_M, a.1 - INSET_M);
        let (z0, z1) = (z.0 + INSET_M, z.1 - INSET_M);
        [
            (a0, z0),
            (a1, z0),
            (a1, z1),
            (a0, z1),
            (0.5 * (a0 + a1), 0.5 * (z0 + z1)),
        ]
        .iter()
        .all(|&(a, z)| self.covers(a, z))
    }

    /// A box in front of the wall between `out.0` and `out.1`, without the
    /// face toward the wall; texture coordinates in metres.
    fn slab(&self, mesh: &mut SolidMesh, a: (f64, f64), z: (f64, f64), out: (f64, f64)) {
        let q = |a: f64, z: f64, o: f64| (self.at(a, z, o), (a, z, o));
        let (a0, a1, z0, z1, i, o) = (a.0, a.1, z.0, z.1, out.0, out.1);
        for (corners, uv) in [
            ([q(a0, z0, o), q(a1, z0, o), q(a1, z1, o), q(a0, z1, o)], 0),
            ([q(a0, z1, o), q(a1, z1, o), q(a1, z1, i), q(a0, z1, i)], 1),
            ([q(a0, z0, i), q(a1, z0, i), q(a1, z0, o), q(a0, z0, o)], 1),
            ([q(a1, z0, o), q(a1, z0, i), q(a1, z1, i), q(a1, z1, o)], 2),
            ([q(a0, z0, i), q(a0, z0, o), q(a0, z1, o), q(a0, z1, i)], 2),
        ] {
            let uvs = corners.map(|(_, (a, z, o))| match uv {
                0 => [a as f32, z as f32],
                1 => [a as f32, o as f32],
                _ => [o as f32, z as f32],
            });
            quad(mesh, corners.map(|(v, _)| v), uvs);
        }
    }
}

/// A quad (ENU, counterclockwise seen from its front).
fn quad(mesh: &mut SolidMesh, c: [Vec3; 4], uv: [[f32; 2]; 4]) {
    let n = (c[1] - c[0]).cross(c[2] - c[0]).normalize_or_zero();
    let r = c.map(|v| p(v.x, v.y, v.z));
    let normal = p(n.x, n.y, n.z);
    mesh.textured([r[0], r[1], r[2]], normal, [uv[0], uv[1], uv[2]]);
    mesh.textured([r[0], r[2], r[3]], normal, [uv[0], uv[2], uv[3]]);
}

/// Groups a building's wall triangles into planes.
fn walls_of(triangles: &[([Vec3; 3], bool)]) -> Vec<Wall> {
    let mut walls: Vec<Wall> = Vec::new();
    for (t, glass) in triangles {
        let n = (t[1] - t[0]).cross(t[2] - t[0]);
        let h = n.x.hypot(n.y);
        if h < 1.0e-9 {
            continue;
        }
        let n = (n.x / h, n.y / h);
        let d = (n.0 * t[0].x + n.1 * t[0].y + n.0 * t[1].x + n.1 * t[1].y) * 0.5;
        let local = t.map(|v| (-n.1 * v.x + n.0 * v.y, v.z));
        let wall = walls.iter_mut().find(|w| {
            // The offset compared at the triangle, where a small difference
            // in direction does not matter.
            let off = w.n.0 * t[0].x + w.n.1 * t[0].y - w.d;
            w.n.0 * n.0 + w.n.1 * n.1 > 0.9998 && off.abs() < 0.06 && w.glass == *glass
        });
        let wall = match wall {
            Some(w) => w,
            None => {
                walls.push(Wall {
                    n,
                    d,
                    glass: *glass,
                    triangles: Vec::new(),
                    a: (f64::INFINITY, f64::NEG_INFINITY),
                    z: (f64::INFINITY, f64::NEG_INFINITY),
                });
                walls.last_mut().expect("just pushed")
            }
        };
        for (a, z) in local {
            wall.a = (wall.a.0.min(a), wall.a.1.max(a));
            wall.z = (wall.z.0.min(z), wall.z.1.max(z));
        }
        wall.triangles.push(local);
    }
    walls
}

/// Collects the walls of the city and turns them into draw items.
#[derive(Default)]
pub(crate) struct Walls {
    buildings: BTreeMap<usize, Vec<([Vec3; 3], bool)>>,
}

/// The meshes of the walls, by style.
struct Meshes {
    flat: Vec<SolidMesh>,
    raised: Vec<SolidMesh>,
    fronts: SolidMesh,
    boards: SolidMesh,
    kit: Kit,
}

impl Walls {
    /// Takes an ENU wall triangle of a building. Returns false for a surface
    /// that is not a wall, which the caller draws as before.
    pub(crate) fn add(&mut self, index: usize, glass: bool, enu: [Vec3; 3]) -> bool {
        let n = (enu[1] - enu[0]).cross(enu[2] - enu[0]).normalize_or_zero();
        if n.z.abs() > 0.3 {
            return false;
        }
        self.buildings.entry(index).or_default().push((enu, glass));
        true
    }

    /// The walls; `route` and `sights` as in the city's other items.
    pub(crate) fn items(
        self,
        city: &PlateauCity,
        route: &[(f64, f64)],
        sights: &[(Vec3, Vec3)],
    ) -> Vec<RenderSceneItem> {
        let empty = || STYLES.iter().map(|_| SolidMesh::default()).collect();
        let mut m = Meshes {
            flat: empty(),
            raised: empty(),
            fronts: SolidMesh::default(),
            boards: SolidMesh::default(),
            kit: Kit::default(),
        };
        for (&index, triangles) in &self.buildings {
            let building = &city.buildings[index];
            for (k, mut wall) in walls_of(triangles).into_iter().enumerate() {
                let style = style_of(building, index, wall.glass);
                let seed = (index * 512 + k) as u64;
                let middle = wall.at(0.5 * (wall.a.0 + wall.a.1), 0.0, 0.0);
                let near = crate::nav::distance_to_route(route, middle.x, middle.y)
                    - 0.5 * (wall.a.1 - wall.a.0);
                let mut open = near < RELIEF_REACH_M;
                if open {
                    // Which side is outside, and whether it is open: walls
                    // between two buildings stay flat.
                    let z = 0.5 * (wall.z.0 + wall.z.1);
                    let a = 0.5 * (wall.a.0 + wall.a.1);
                    let free = |out: f64| !city.mesh.contains(wall.at(a, z, out));
                    open = match (free(0.4), free(-0.4)) {
                        (true, _) => true,
                        (false, true) => {
                            wall = turned(wall);
                            true
                        }
                        (false, false) => false,
                    };
                }
                let foot = {
                    let v = wall.at(0.5 * (wall.a.0 + wall.a.1), 0.0, 1.0);
                    city.ground_m(v.x, v.y).max(building.z_range.0)
                };
                let shop = open
                    && near < SHOP_REACH_M
                    && wall.a.1 - wall.a.0 > 2.4
                    && wall.holds((wall.a.0, wall.a.1), (foot + 0.8, foot + SHOP_M));
                let grid = Grid::new(&wall, &STYLES[style], building);
                flat(&mut m.flat[style], &wall, &STYLES[style], &grid, seed);
                if open {
                    let from = if shop { foot + SHOP_M } else { foot + 0.4 };
                    raised(&mut m, &wall, style, &grid, from);
                }
                if shop {
                    shop_front(&mut m, &wall, building, foot, sights, seed);
                }
            }
        }
        m.items()
    }
}

/// The same wall facing the other way.
fn turned(mut wall: Wall) -> Wall {
    wall.n = (-wall.n.0, -wall.n.1);
    wall.d = -wall.d;
    wall.a = (-wall.a.1, -wall.a.0);
    for t in &mut wall.triangles {
        *t = t.map(|(a, z)| (-a, z));
    }
    wall
}

/// Bays and storeys fitted to a wall: whole bays from edge to edge, storeys
/// from the building's foot.
struct Grid {
    a0: f64,
    bay: f64,
    bays: usize,
    base: f64,
    storey: f64,
    /// Rows of the wall above the base.
    rows: (usize, usize),
}

impl Grid {
    fn new(wall: &Wall, style: &Style, building: &Building) -> Self {
        let length = (wall.a.1 - wall.a.0).max(0.01);
        let bays = (length / style.bay_m).round().max(1.0);
        let base = building.z_range.0;
        let row = |z: f64| ((z - base) / style.storey_m).max(0.0);
        Self {
            a0: wall.a.0,
            bay: length / bays,
            bays: bays as usize,
            base,
            storey: style.storey_m,
            rows: (
                row(wall.z.0 + 0.05).floor() as usize,
                row(wall.z.1).ceil() as usize,
            ),
        }
    }
}

/// The wall plane itself with the windows of its style, both sides drawn.
fn flat(mesh: &mut SolidMesh, wall: &Wall, style: &Style, grid: &Grid, seed: u64) {
    let (bays, storeys) = crate::facades::TILE;
    // A sliver narrower than half a bay gets a stretch of blank wall between
    // two windows instead of a squeezed one.
    let narrow = grid.bay < 0.5 * style.bay_m;
    let shift = (hash(seed as i64, 5, 91) * bays).floor();
    for t in &wall.triangles {
        let uv = t.map(|(a, z)| {
            let u = if narrow {
                0.04 * (a - grid.a0) / grid.bay - 0.02
            } else {
                shift + (a - grid.a0) / grid.bay
            };
            [
                (u / bays) as f32,
                ((z - grid.base) / (grid.storey * storeys)) as f32,
            ]
        });
        let v = t.map(|(a, z)| {
            let e = wall.at(a, z, 0.0);
            p(e.x, e.y, e.z)
        });
        let normal = p(wall.n.0, wall.n.1, 0.0);
        // The triangle's own winding may face either way after `turned`.
        let front = (v[1] - v[0]).cross(v[2] - v[0]).dot(normal) > 0.0;
        let (n0, n1) = if front {
            (normal, -normal)
        } else {
            (-normal, normal)
        };
        mesh.textured(v, n0, uv);
        mesh.textured([v[0], v[2], v[1]], n1, [uv[0], uv[2], uv[1]]);
    }
}

/// What stands out of the wall plane, from `from_z` up.
fn raised(m: &mut Meshes, wall: &Wall, style_index: usize, grid: &Grid, from_z: f64) {
    let style = &STYLES[style_index];
    if grid.bay < 0.5 * style.bay_m {
        return;
    }
    let half = 0.5 * style.window_w;
    for row in grid.rows.0..grid.rows.1 {
        let z0 = grid.base + row as f64 * grid.storey;
        let z1 = z0 + grid.storey;
        if z0 < from_z - 0.05 {
            continue;
        }
        let (sill, head) = (
            z0 + style.sill * grid.storey,
            z0 + (style.sill + style.window_h) * grid.storey,
        );
        // Runs of neighbouring bays that lie on the wall.
        let at = |k: usize| grid.a0 + k as f64 * grid.bay;
        let mut k = 0;
        while k < grid.bays {
            if !wall.holds((at(k), at(k + 1)), (z0, z1)) {
                k += 1;
                continue;
            }
            let first = k;
            while k < grid.bays && wall.holds((at(k), at(k + 1)), (z0, z1)) {
                k += 1;
            }
            let run = (at(first), at(k));
            match style.pattern {
                Pattern::Punched | Pattern::Tiled => {
                    let depth = if style.pattern == Pattern::Tiled {
                        0.16
                    } else {
                        0.26
                    };
                    let mesh = &mut m.raised[style_index];
                    wall.slab(mesh, run, (z0, sill), (0.0, depth));
                    wall.slab(mesh, run, (head, z1), (0.0, depth));
                    for b in first..=k {
                        let edge = at(b);
                        let pier = (0.5 - half) * grid.bay;
                        let a = ((edge - pier).max(run.0), (edge + pier).min(run.1));
                        wall.slab(mesh, a, (sill, head), (0.0, depth));
                    }
                    for b in first..k {
                        let centre = at(b) + 0.5 * grid.bay;
                        let w = half * grid.bay + 0.05;
                        wall.slab(
                            m.kit.mesh([176, 174, 170], 0.6, 0.0),
                            (centre - w, centre + w),
                            (sill - 0.07, sill),
                            (depth, depth + 0.08),
                        );
                        // The sash across the pane.
                        wall.slab(
                            m.kit.mesh([96, 99, 102], 0.45, 0.4),
                            (centre - 0.03, centre + 0.03),
                            (sill, head),
                            (0.0, 0.05),
                        );
                    }
                }
                Pattern::Ribbon => {
                    let mesh = &mut m.raised[style_index];
                    wall.slab(mesh, run, (z0, sill), (0.0, 0.3));
                    wall.slab(mesh, run, (head, z1), (0.0, 0.3));
                    let sash = m.kit.mesh([110, 114, 118], 0.4, 0.5);
                    for b in 2 * first..=2 * k {
                        let a = grid.a0 + 0.5 * b as f64 * grid.bay;
                        wall.slab(sash, (a - 0.04, a + 0.04), (sill, head), (0.0, 0.12));
                    }
                }
                Pattern::Curtain => {
                    // The mullions stay in the texture (a bar thinner than a
                    // shadow texel shimmers); columns every fourth bay and a
                    // band at each floor stand out.
                    let metal = m.kit.mesh([158, 164, 168], 0.35, 0.4);
                    for b in (first..=k).filter(|b| b % 4 == 0 || *b == grid.bays) {
                        let a = at(b);
                        wall.slab(metal, (a - 0.16, a + 0.16), (z0, z1), (0.0, 0.35));
                    }
                    wall.slab(metal, run, (z0 - 0.14, z0 + 0.14), (0.0, 0.22));
                }
                Pattern::Balconies => balconies(m, wall, style_index, run, (z0, z1), grid),
            }
        }
    }
}

/// One storey's balcony: the slab, the railing with its handrail, and the
/// partitions between flats (every second bay), with an air conditioner in
/// some.
fn balconies(
    m: &mut Meshes,
    wall: &Wall,
    style_index: usize,
    run: (f64, f64),
    (z0, z1): (f64, f64),
    grid: &Grid,
) {
    const DEPTH_M: f64 = 1.15;
    let run = (run.0 + 0.1, run.1 - 0.1);
    let mesh = &mut m.raised[style_index];
    wall.slab(mesh, run, (z0 - 0.1, z0 + 0.1), (0.0, DEPTH_M));
    // A solid parapet on some buildings, frosted panels on the others.
    let rail = (z0 + 0.1, z0 + 1.1);
    let panel = if style_index.is_multiple_of(2) {
        m.kit.mesh([176, 186, 190], 0.25, 0.1)
    } else {
        &mut m.raised[style_index]
    };
    wall.slab(panel, run, rail, (DEPTH_M - 0.08, DEPTH_M));
    let back = [
        wall.at(run.1, rail.0, DEPTH_M - 0.08),
        wall.at(run.0, rail.0, DEPTH_M - 0.08),
        wall.at(run.0, rail.1, DEPTH_M - 0.08),
        wall.at(run.1, rail.1, DEPTH_M - 0.08),
    ];
    quad(panel, back, [[0.0; 2]; 4]);
    let metal = m.kit.mesh([128, 132, 136], 0.4, 0.5);
    wall.slab(
        metal,
        run,
        (rail.1, rail.1 + 0.06),
        (DEPTH_M - 0.1, DEPTH_M + 0.02),
    );
    let bays = ((run.1 - run.0) / grid.bay).round() as usize;
    for b in (0..=bays).step_by(2) {
        let a = (run.0 + b as f64 * grid.bay).min(run.1 - 0.05);
        let partition = &mut m.raised[style_index];
        wall.slab(
            partition,
            (a - 0.05, a + 0.05),
            (z0 + 0.1, z1 - 0.1),
            (0.0, DEPTH_M - 0.1),
        );
        if a + 1.4 < run.1 && hash((a * 10.0) as i64, (z0 * 10.0) as i64, 17) < 0.6 {
            wall.slab(
                m.kit.mesh([206, 206, 200], 0.6, 0.0),
                (a + 0.3, a + 1.1),
                (z0 + 0.1, z0 + 0.75),
                (0.15, 0.45),
            );
        }
    }
}

/// The name boards' background and lettering colours (sRGB).
const BOARDS: [([u8; 3], [u8; 3]); 10] = [
    ([188, 36, 36], [250, 248, 240]),
    ([242, 240, 232], [36, 38, 44]),
    ([28, 72, 140], [250, 250, 250]),
    ([246, 196, 40], [40, 32, 28]),
    ([30, 34, 38], [240, 226, 180]),
    ([24, 110, 72], [250, 250, 244]),
    ([232, 112, 32], [255, 252, 246]),
    ([120, 44, 90], [250, 240, 246]),
    ([238, 236, 230], [186, 40, 40]),
    ([70, 160, 196], [252, 254, 255]),
];
const NAMES: [&str; 10] = [
    "RAMEN", "BOOKS", "BANK", "CAFE", "BAR", "DRUGS", "SHOES", "SALON", "SUSHI", "GYM",
];

/// Shop fronts along the foot of a wall, 4 to 8 m each: glass between dark
/// frames, a name board, an awning on some, and a blade sign above.
fn shop_front(
    m: &mut Meshes,
    wall: &Wall,
    building: &Building,
    foot: f64,
    sights: &[(Vec3, Vec3)],
    seed: u64,
) {
    let length = wall.a.1 - wall.a.0;
    let shops = (length / 6.0).round().max(1.0) as usize;
    let width = length / shops as f64;
    let tower = building.z_range.1 - building.z_range.0 > 45.0;
    for s in 0..shops {
        let roll = |k: i64| hash(seed as i64 * 16 + s as i64, k, 23);
        let (a0, a1) = (
            wall.a.0 + s as f64 * width,
            wall.a.0 + (s + 1) as f64 * width,
        );
        let top = foot + SHOP_M;
        let kind = (roll(1) * NAMES.len() as f64) as usize % NAMES.len();
        // Glass with the lit shop behind it, one tile per 6 m, four kinds.
        let front = (roll(2) * 4.0).floor();
        let glass_top = top - BOARD_M;
        let uv = |u: f64, v: f64| [(u) as f32, ((front + v) / 4.0) as f32];
        quad(
            &mut m.fronts,
            [
                wall.at(a0, foot - 0.3, 0.04),
                wall.at(a1, foot - 0.3, 0.04),
                wall.at(a1, glass_top, 0.04),
                wall.at(a0, glass_top, 0.04),
            ],
            [
                uv(0.0, 0.004),
                uv(1.0, 0.004),
                uv(1.0, 0.996),
                uv(0.0, 0.996),
            ],
        );
        let stone = [[92, 90, 88], [150, 144, 134], [70, 64, 60]][(roll(3) * 3.0) as usize % 3];
        let frame = m.kit.mesh(stone, 0.6, 0.1);
        for a in [a0, a1 - 0.3] {
            wall.slab(frame, (a, a + 0.3), (foot - 0.3, top), (0.0, 0.32));
        }
        wall.slab(frame, (a0, a1), (foot - 0.3, foot + 0.18), (0.0, 0.2));
        if tower && roll(4) < 0.6 {
            // A lobby: a plain canopy instead of a name board.
            wall.slab(frame, (a0, a1), (glass_top, top), (0.0, 0.3));
            wall.slab(
                m.kit.mesh([170, 174, 178], 0.35, 0.6),
                (a0, a1),
                (glass_top - 0.12, glass_top),
                (0.0, 1.2),
            );
            continue;
        }
        wall.slab(frame, (a0, a1), (glass_top, top), (0.0, 0.3));
        board(
            m,
            wall,
            (a0 + 0.1, a1 - 0.1),
            (glass_top + 0.06, top - 0.04),
            0.42,
            kind,
        );
        if roll(5) < 0.35 {
            // A sloped awning in the board's colour.
            let cloth = m.kit.mesh(BOARDS[kind].0, 0.85, 0.0);
            let (i0, i1) = (
                wall.at(a0 + 0.3, glass_top, 0.05),
                wall.at(a1 - 0.3, glass_top, 0.05),
            );
            let (o0, o1) = (
                wall.at(a0 + 0.3, glass_top - 0.55, 1.1),
                wall.at(a1 - 0.3, glass_top - 0.55, 1.1),
            );
            let drop = Vec3::new(0.0, 0.0, -0.22);
            quad(cloth, [o0, o1, i1, i0], [[0.0; 2]; 4]);
            quad(cloth, [i0, i1, o1, o0], [[0.0; 2]; 4]);
            quad(cloth, [o0 + drop, o1 + drop, o1, o0], [[0.0; 2]; 4]);
        }
        // A blade sign with a stack of tenants' names.
        let height = (2.0 + 4.0 * roll(6)).min(wall.z.1 - top - 1.5);
        if !tower && height > 1.8 && roll(7) < 0.75 && wall.holds((a0, a1), (top, top + 1.0)) {
            blade(
                m,
                wall,
                a0 + 0.35,
                (top + 0.7, top + 0.7 + height),
                sights,
                seed + s as u64,
            );
        }
    }
}

/// A lit name board on the wall.
fn board(m: &mut Meshes, wall: &Wall, a: (f64, f64), z: (f64, f64), out: f64, kind: usize) {
    wall.slab(m.kit.mesh(BOARDS[kind].0, 0.5, 0.0), a, z, (0.0, out));
    // The name keeps its proportions: 4:1 in the atlas.
    let centre = 0.5 * (a.0 + a.1);
    let half = (2.0 * (z.1 - z.0)).min(0.5 * (a.1 - a.0));
    let row = kind as f32 / NAMES.len() as f32;
    let next = (kind + 1) as f32 / NAMES.len() as f32;
    let o = out + 0.01;
    quad(
        &mut m.boards,
        [
            wall.at(centre - half, z.0, o),
            wall.at(centre + half, z.0, o),
            wall.at(centre + half, z.1, o),
            wall.at(centre - half, z.1, o),
        ],
        [
            [0.0, 1.0 - next],
            [1.0, 1.0 - next],
            [1.0, 1.0 - row],
            [0.0, 1.0 - row],
        ],
    );
}

/// A blade sign across the pavement: panels stacked in a frame, the names on
/// both faces.
fn blade(m: &mut Meshes, wall: &Wall, a: f64, z: (f64, f64), sights: &[(Vec3, Vec3)], seed: u64) {
    let (inner, outer) = (0.25, 1.35);
    let centre = wall.at(a, 0.5 * (z.0 + z.1), 0.8);
    let reach = 0.5 * (z.1 - z.0) + SIGHT_CLEARANCE_M;
    if sights
        .iter()
        .any(|&(s, e)| crate::rooftops::segment_distance(centre, s, e) < reach)
    {
        return;
    }
    let steel = m.kit.mesh([84, 86, 90], 0.5, 0.4);
    wall.slab(steel, (a - 0.13, a + 0.13), z, (inner, outer));
    for bracket in [z.0 + 0.3, z.1 - 0.3] {
        wall.slab(
            steel,
            (a - 0.04, a + 0.04),
            (bracket - 0.04, bracket + 0.04),
            (0.0, inner),
        );
    }
    let panels = ((z.1 - z.0) / 0.62).floor() as usize;
    let step = (z.1 - z.0) / panels as f64;
    for k in 0..panels {
        let kind = (hash(seed as i64, k as i64, 29) * NAMES.len() as f64) as usize % NAMES.len();
        let (z0, z1) = (
            z.0 + k as f64 * step + 0.03,
            z.0 + (k + 1) as f64 * step - 0.03,
        );
        let (v0, v1) = (
            1.0 - (kind + 1) as f32 / NAMES.len() as f32,
            1.0 - kind as f32 / NAMES.len() as f32,
        );
        // The middle half of the row, where the lettering is.
        let uv = [[0.17, v0], [0.83, v0], [0.83, v1], [0.17, v1]];
        let (i, o) = (inner + 0.04, outer - 0.04);
        quad(
            &mut m.boards,
            [
                wall.at(a + 0.14, z0, o),
                wall.at(a + 0.14, z0, i),
                wall.at(a + 0.14, z1, i),
                wall.at(a + 0.14, z1, o),
            ],
            uv,
        );
        quad(
            &mut m.boards,
            [
                wall.at(a - 0.14, z0, i),
                wall.at(a - 0.14, z0, o),
                wall.at(a - 0.14, z1, o),
                wall.at(a - 0.14, z1, i),
            ],
            uv,
        );
    }
}

impl Meshes {
    fn items(self) -> Vec<RenderSceneItem> {
        let mut items = Vec::new();
        for (k, (flat, raised)) in self.flat.into_iter().zip(self.raised).enumerate() {
            let style = &STYLES[k];
            if !flat.positions.is_empty() {
                items.push(crate::facades::item(flat, style, 100 + 10 * k as u64));
            }
            if !raised.positions.is_empty() {
                items.push(crate::facades::wall_item(
                    raised,
                    style,
                    105 + 10 * k as u64,
                ));
            }
        }
        for (mesh, image, glow, roughness) in [
            (self.fronts, shop_windows(), 0.35, 0.12),
            (self.boards, name_boards(), 0.45, 0.5),
        ] {
            if mesh.positions.is_empty() {
                continue;
            }
            let image = Arc::new(image);
            let mut item = mesh.item(linear([255, 255, 255]), roughness, 0.0, [glow; 3]);
            item.base_color_texture = Some(image.clone());
            item.material.emissive_texture = Some(image);
            items.push(item);
        }
        items.extend(self.kit.items());
        items
    }
}

/// Four shop windows stacked, bottom one first in texture coordinates: a
/// 6 m front with a door, goods on shelves and people-sized shadows behind
/// the glass, lit warm or cool.
fn shop_windows() -> ImageFrame {
    const W: u32 = 512;
    const ROW: u32 = 256;
    let mut rgba = Vec::with_capacity((W * ROW * 16) as usize);
    for y in 0..4 * ROW {
        let kind = i64::from(3 - y / ROW);
        let v = 1.0 - f64::from(y % ROW) / f64::from(ROW); // 0 at the floor
        for x in 0..W {
            let u = f64::from(x) / f64::from(W);
            let door = (0.40..0.60).contains(&u) == (kind % 2 == 0) && (0.40..0.60).contains(&u);
            let pane = (u * 5.0).fract();
            let frame = !(0.02..=0.98).contains(&pane) || v > 0.97 || (door && v < 0.06);
            let light = [[255.0, 226.0, 178.0], [226.0, 238.0, 250.0]][(kind % 2) as usize];
            let colour = if frame {
                [52.0, 54.0, 58.0]
            } else {
                // Brighter toward the ceiling lamps, dim at the floor.
                let lamp = if v > 0.86 && (u * 10.0).fract() < 0.5 {
                    0.95
                } else {
                    0.0
                };
                let mut c = light.map(|c| c * (0.22 + 0.34 * v + lamp * 0.5));
                let shelf = (v * 6.0).fract();
                if !door && v < 0.62 {
                    let item = hash((u * 46.0) as i64, (v * 6.0) as i64 + 10 * kind, 71);
                    if shelf < 0.1 {
                        c = c.map(|c| c * 0.5);
                    } else if shelf < 0.35 + 0.55 * item {
                        let tint = [
                            0.62 + 0.4 * hash((item * 1.0e4) as i64, 1, 72),
                            0.60 + 0.4 * hash((item * 1.0e4) as i64, 2, 72),
                            0.55 + 0.45 * hash((item * 1.0e4) as i64, 3, 72),
                        ];
                        c = [c[0] * tint[0], c[1] * tint[1], c[2] * tint[2]];
                    }
                }
                c
            };
            rgba.extend(crate::streets::to_srgb(colour));
        }
    }
    ImageFrame::from_rgba8(W, 4 * ROW, rgba)
}

/// 5 by 7 bitmaps of the letters in [`NAMES`], a row per byte.
fn glyph(c: char) -> [u8; 7] {
    match c {
        'A' => [14, 17, 17, 31, 17, 17, 17],
        'B' => [30, 17, 17, 30, 17, 17, 30],
        'C' => [14, 17, 16, 16, 16, 17, 14],
        'D' => [30, 17, 17, 17, 17, 17, 30],
        'E' => [31, 16, 16, 30, 16, 16, 31],
        'F' => [31, 16, 16, 30, 16, 16, 16],
        'G' => [14, 17, 16, 23, 17, 17, 15],
        'H' => [17, 17, 17, 31, 17, 17, 17],
        'I' => [14, 4, 4, 4, 4, 4, 14],
        'K' => [17, 18, 20, 24, 20, 18, 17],
        'L' => [16, 16, 16, 16, 16, 16, 31],
        'M' => [17, 27, 21, 21, 17, 17, 17],
        'N' => [17, 25, 21, 19, 17, 17, 17],
        'O' => [14, 17, 17, 17, 17, 17, 14],
        'R' => [30, 17, 17, 30, 20, 18, 17],
        'S' => [15, 16, 16, 14, 1, 1, 30],
        'U' => [17, 17, 17, 17, 17, 17, 14],
        'Y' => [17, 17, 10, 4, 4, 4, 4],
        _ => [0; 7],
    }
}

/// The name boards, one 4:1 row each, the first at the top.
fn name_boards() -> ImageFrame {
    const W: u32 = 384;
    const ROW: u32 = 96;
    const DOT: f64 = 8.0;
    let mut rgba = Vec::with_capacity((W * ROW * 4) as usize * NAMES.len());
    for (name, (ground, ink)) in NAMES.iter().zip(BOARDS) {
        let glyphs: Vec<[u8; 7]> = name.chars().map(glyph).collect();
        let width = (glyphs.len() * 6 - 1) as f64 * DOT;
        for y in 0..ROW {
            for x in 0..W {
                let (gx, gy) = (
                    (f64::from(x) - 0.5 * (f64::from(W) - width)) / DOT,
                    (f64::from(y) - 0.5 * (f64::from(ROW) - 7.0 * DOT)) / DOT,
                );
                let inked = gx >= 0.0 && gx < width / DOT && (0.0..7.0).contains(&gy) && {
                    let (column, bit) = (gx as usize / 6, gx as usize % 6);
                    bit < 5 && glyphs[column][gy as usize] >> (4 - bit) & 1 == 1
                };
                let c = if inked { ink } else { ground };
                rgba.extend([c[0], c[1], c[2], 255]);
            }
        }
    }
    ImageFrame::from_rgba8(W, ROW * NAMES.len() as u32, rgba)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 10 by 9 m wall facing south at y = 2.
    fn south_wall() -> Vec<([Vec3; 3], bool)> {
        let c = [
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::new(10.0, 2.0, 0.0),
            Vec3::new(10.0, 2.0, 9.0),
            Vec3::new(0.0, 2.0, 9.0),
        ];
        vec![([c[0], c[1], c[2]], false), ([c[0], c[2], c[3]], false)]
    }

    #[test]
    fn the_triangles_of_a_wall_become_one_plane() {
        let walls = walls_of(&south_wall());
        assert_eq!(walls.len(), 1);
        let wall = &walls[0];
        assert!((wall.n.1 + 1.0).abs() < 1.0e-9);
        assert!((wall.a.1 - wall.a.0 - 10.0).abs() < 1.0e-9);
        assert!(wall.holds(wall.a, wall.z));
        assert!(!wall.holds((wall.a.0, wall.a.1 + 1.0), wall.z));
        // In front of a wall facing south is farther south.
        assert!((wall.at(wall.a.0, 1.0, 0.5).y - 1.5).abs() < 1.0e-9);
        // To the right seen from outside, looking north, is east.
        assert!((wall.at(wall.a.0, 1.0, 0.0).x - 0.0).abs() < 1.0e-9);
    }

    #[test]
    fn a_slab_faces_away_from_its_middle() {
        let wall = &walls_of(&south_wall())[0];
        let mut mesh = SolidMesh::default();
        wall.slab(&mut mesh, (1.0, 2.0), (3.0, 5.0), (0.0, 0.4));
        let middle = wall.at(1.5, 4.0, 0.2);
        let middle = p(middle.x, middle.y, middle.z);
        for t in mesh.positions.chunks(3) {
            let v =
                |k: usize| Vec3::new(f64::from(t[k][0]), f64::from(t[k][1]), f64::from(t[k][2]));
            let normal = (v(1) - v(0)).cross(v(2) - v(0));
            assert!(normal.dot(v(0) - middle) > 0.0);
        }
    }

    #[test]
    fn turning_a_wall_keeps_its_points() {
        let wall = walls_of(&south_wall()).remove(0);
        let before = wall.at(wall.a.0, 1.0, 0.0);
        let turned = turned(wall);
        let after = turned.at(turned.a.1, 1.0, 0.0);
        assert!((before - after).length() < 1.0e-9);
        assert!(turned.holds(turned.a, turned.z));
    }

    #[test]
    fn every_name_has_its_letters() {
        for c in NAMES.iter().flat_map(|n| n.chars()) {
            assert_ne!(glyph(c), [0; 7], "{c}");
        }
    }
}
