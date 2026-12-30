//! What stands and moves on the street, for the render: vehicles, people
//! with umbrellas in the rain, the robot, and the street furniture as trees,
//! lamps, signposts and vending machines. Each is built around the box the
//! sensors see ([`VehicleBox`], the furniture's boxes in the mesh).

use crate::plateau::PlateauCity;
use crate::render::{linear, p, SolidMesh};
use crate::streets::hash;
use crate::traffic::VehicleBox;
use rne_gnss::SurfaceMaterial;
use rne_math::{Quat, Vec3};
use rne_render::RenderSceneItem;
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Leaf crowns keep this far from the camera's lines to the robot.
const SIGHT_CLEARANCE_M: f64 = 2.8;

/// Meshes by plain material.
#[derive(Default)]
pub(crate) struct Kit {
    parts: Vec<(Material, SolidMesh)>,
}

#[derive(Clone, Copy, PartialEq)]
struct Material {
    colour: [u8; 3],
    roughness: f32,
    metallic: f32,
    /// Emission as a share of the colour.
    glow: f32,
}

impl Kit {
    pub(crate) fn mesh(
        &mut self,
        colour: [u8; 3],
        roughness: f32,
        metallic: f32,
    ) -> &mut SolidMesh {
        self.glowing(colour, roughness, metallic, 0.0)
    }

    fn glowing(
        &mut self,
        colour: [u8; 3],
        roughness: f32,
        metallic: f32,
        glow: f32,
    ) -> &mut SolidMesh {
        let material = Material {
            colour,
            roughness,
            metallic,
            glow,
        };
        let k = self
            .parts
            .iter()
            .position(|(m, _)| *m == material)
            .unwrap_or_else(|| {
                self.parts.push((material, SolidMesh::default()));
                self.parts.len() - 1
            });
        &mut self.parts[k].1
    }

    /// Every triangle's corners in the ENU frame, and its colour with its glow (0 to
    /// 255) behind.
    pub(crate) fn triangles(&self) -> impl Iterator<Item = ([Vec3; 3], [u8; 4])> + '_ {
        self.parts.iter().flat_map(|(material, mesh)| {
            let [r, g, b] = material.colour;
            let glow = (material.glow.clamp(0.0, 1.0) * 255.0) as u8;
            mesh.indices.chunks_exact(3).map(move |corners| {
                let at = |i: u32| {
                    let [x, up, south] = mesh.positions[i as usize].map(f64::from);
                    Vec3::new(x, -south, up)
                };
                (
                    [at(corners[0]), at(corners[1]), at(corners[2])],
                    [r, g, b, glow],
                )
            })
        })
    }

    pub(crate) fn items(self) -> Vec<RenderSceneItem> {
        self.parts
            .into_iter()
            .filter(|(_, mesh)| !mesh.positions.is_empty())
            .map(|(m, mesh)| {
                let c = linear(m.colour);
                let glow = [c[0] * m.glow, c[1] * m.glow, c[2] * m.glow];
                mesh.item(c, m.roughness, m.metallic, glow)
            })
            .collect()
    }
}

/// A local frame on the ground: x forward, y up, z to the right.
#[derive(Clone, Copy)]
struct Place {
    origin: Vec3,
    turn: Quat,
}

impl Place {
    /// At an ENU point, heading `yaw` (counterclockwise from east).
    fn new(x: f64, y: f64, z: f64, yaw: f64) -> Self {
        Self {
            origin: p(x, y, z),
            turn: Quat::from_rotation_y(yaw),
        }
    }

    fn at(&self, x: f64, y: f64, z: f64) -> Vec3 {
        self.origin + self.turn * Vec3::new(x, y, z)
    }

    fn block(&self, mesh: &mut SolidMesh, centre: [f64; 3], half: [f64; 3]) {
        mesh.box_at(
            self.at(centre[0], centre[1], centre[2]),
            Vec3::from_array(half),
            self.turn,
        );
    }
}

/// A flat quad facing away from `inside`.
fn panel(mesh: &mut SolidMesh, c: [Vec3; 4], inside: Vec3) {
    let normal = (c[2] - c[0]).cross(c[3] - c[1]).normalize_or_zero();
    let middle = (c[0] + c[1] + c[2] + c[3]) * 0.25;
    if normal.dot(middle - inside) >= 0.0 {
        mesh.face(c, normal);
    } else {
        mesh.face([c[3], c[2], c[1], c[0]], -normal);
    }
}

/// A closed body through cross-sections of equal point counts.
fn loft(mesh: &mut SolidMesh, sections: &[Vec<Vec3>]) {
    let middle = |s: &[Vec3]| s.iter().fold(Vec3::ZERO, |a, &b| a + b) / s.len() as f64;
    for pair in sections.windows(2) {
        let inside = (middle(&pair[0]) + middle(&pair[1])) * 0.5;
        let n = pair[0].len();
        for k in 0..n {
            let l = (k + 1) % n;
            panel(
                mesh,
                [pair[0][k], pair[0][l], pair[1][l], pair[1][k]],
                inside,
            );
        }
    }
    let (Some(first), Some(last)) = (sections.first(), sections.last()) else {
        return;
    };
    let inside = (middle(first) + middle(last)) * 0.5;
    for end in [first, last] {
        let centre = middle(end);
        for k in 0..end.len() {
            let (a, b) = (end[k], end[(k + 1) % end.len()]);
            panel(mesh, [a, b, centre, centre], inside);
        }
    }
}

/// A rounded rod from `a` to `b` (renderer coordinates), its radius going
/// from `ra` to `rb`, open at the ends.
fn rod(mesh: &mut SolidMesh, a: Vec3, b: Vec3, ra: f64, rb: f64, sides: usize) {
    let axis = (b - a).normalize_or_zero();
    let side = if axis.y.abs() > 0.9 { Vec3::X } else { Vec3::Y };
    let u = axis.cross(side).normalize_or_zero();
    let w = axis.cross(u);
    let out = |k: usize| {
        let angle = k as f64 / sides as f64 * TAU;
        u * angle.cos() + w * angle.sin()
    };
    for k in 0..sides {
        let (n0, n1) = (out(k), out(k + 1));
        let c = [a + n0 * ra, a + n1 * ra, b + n1 * rb, b + n0 * rb];
        mesh.smooth([c[0], c[1], c[2]], [n0, n1, n1]);
        mesh.smooth([c[0], c[2], c[3]], [n0, n1, n0]);
    }
}

/// An ellipsoid.
fn ball(mesh: &mut SolidMesh, centre: Vec3, radius: Vec3, turn: Quat) {
    const RINGS: usize = 6;
    const SIDES: usize = 10;
    let unit = |i: usize, k: usize| {
        let (a, b) = (i as f64 / RINGS as f64 * PI, k as f64 / SIDES as f64 * TAU);
        Vec3::new(a.sin() * b.cos(), a.cos(), -a.sin() * b.sin())
    };
    let point = |v: Vec3| centre + turn * (v * radius);
    let normal = |v: Vec3| (turn * (v / radius)).normalize_or_zero();
    for i in 0..RINGS {
        for k in 0..SIDES {
            let c = [
                unit(i, k),
                unit(i + 1, k),
                unit(i + 1, k + 1),
                unit(i, k + 1),
            ];
            if i + 1 < RINGS {
                mesh.smooth(
                    [c[0], c[1], c[2]].map(point),
                    [c[0], c[1], c[2]].map(normal),
                );
            }
            if i > 0 {
                mesh.smooth(
                    [c[0], c[2], c[3]].map(point),
                    [c[0], c[2], c[3]].map(normal),
                );
            }
        }
    }
}

/// A wheel with its rim, the axle across the vehicle.
fn wheel(kit: &mut Kit, place: &Place, (x, z): (f64, f64), radius: f64, width: f64) {
    let side = z.signum();
    let (inner, outer) = (
        place.at(x, radius, z - side * width),
        place.at(x, radius, z),
    );
    rod(
        kit.mesh([26, 26, 28], 0.9, 0.0),
        inner,
        outer,
        radius,
        radius,
        14,
    );
    // The faces: the tyre's side, and a smaller bright rim on it.
    let out = (outer - inner).normalize_or_zero();
    let up = place.turn * Vec3::Y;
    let fore = place.turn * Vec3::X;
    for (r, lift, colour, metallic) in [
        (radius, 0.0, [26, 26, 28], 0.0),
        (radius * 0.62, 0.01, [168, 170, 174], 0.7),
    ] {
        let mesh = kit.mesh(colour, 0.6, metallic);
        let centre = outer + out * lift;
        let rim = |k: usize| {
            let a = k as f64 / 14.0 * TAU;
            centre + (fore * a.cos() + up * a.sin()) * r
        };
        for k in 0..14 {
            panel(mesh, [rim(k), rim(k + 1), centre, centre], inner);
        }
    }
}

/// Car paint, mostly white, silver and black as on the streets.
const PAINTS: [[u8; 3]; 8] = [
    [236, 236, 234],
    [226, 228, 230],
    [168, 172, 176],
    [30, 32, 36],
    [44, 46, 52],
    [150, 28, 30],
    [34, 62, 112],
    [92, 98, 96],
];
const GLASS: [u8; 3] = [24, 30, 36];

/// The vehicles, shaped by their size: buses, trucks, and cars with some
/// taxis among them.
pub(crate) fn vehicles(kit: &mut Kit, vehicles: &[VehicleBox]) {
    for v in vehicles {
        let place = Place::new(v.center.0, v.center.1, v.ground_m, v.yaw_rad);
        let (hl, hw, hh) = v.half;
        let height = 2.0 * hh;
        if hl > 5.0 {
            bus(kit, &place, hl, hw, height);
        } else if hl > 3.0 {
            truck(kit, &place, hl, hw, height, v.id);
        } else {
            car(kit, &place, hl, hw, height, v.id);
        }
    }
}

fn car(kit: &mut Kit, place: &Place, hl: f64, hw: f64, height: f64, id: usize) {
    let taxi = hash(id as i64, 2, 61) < 0.3;
    let paint = if taxi {
        [22, 30, 58]
    } else {
        PAINTS[(hash(id as i64, 1, 61) * PAINTS.len() as f64) as usize % PAINTS.len()]
    };
    // The lower body: the belt line falls toward the bonnet, the plan
    // narrows toward the bumpers.
    let stations = [
        (-1.0, 0.50, 0.84),
        (-0.96, 0.58, 0.92),
        (-0.72, 0.61, 1.0),
        (0.0, 0.60, 1.0),
        (0.42, 0.57, 1.0),
        (0.80, 0.49, 0.97),
        (0.95, 0.43, 0.90),
        (1.0, 0.34, 0.80),
    ];
    let sections: Vec<Vec<Vec3>> = stations
        .iter()
        .map(|&(x, belt, w)| {
            let (w, top) = (w * hw, belt * height);
            [
                (0.86, 0.17),
                (1.0, 0.30),
                (1.0, 0.72 * top),
                (0.94, top),
                (-0.94, top),
                (-1.0, 0.72 * top),
                (-1.0, 0.30),
                (-0.86, 0.17),
            ]
            .iter()
            .map(|&(z, y)| place.at(x * hl, y, z * w))
            .collect()
        })
        .collect();
    loft(kit.mesh(paint, 0.28, 0.25), &sections);
    // The cabin: glass between pillars, under a painted roof.
    let (belt, roof) = (0.57 * height, 0.97 * height);
    let ring = |x0: f64, x1: f64, w: f64, y: f64| {
        [(x0, -w), (x1, -w), (x1, w), (x0, w)].map(|(x, z)| place.at(x * hl, y, z * hw))
    };
    let low = ring(-0.90, 0.46, 0.93, belt);
    let high = ring(-0.66, 0.10, 0.76, roof);
    loft(kit.mesh(GLASS, 0.06, 0.1), &[low.to_vec(), high.to_vec()]);
    let shell = kit.mesh(paint, 0.28, 0.25);
    let top = ring(-0.60, 0.05, 0.68, height);
    let eave = ring(-0.68, 0.12, 0.775, roof - 0.03);
    loft(shell, &[eave.to_vec(), top.to_vec()]);
    for k in 0..4 {
        rod(shell, low[k], high[k], 0.045, 0.045, 5);
    }
    for z in [-1.0, 1.0] {
        rod(
            kit.mesh(paint, 0.28, 0.25),
            place.at(-0.16 * hl, belt, z * 0.94 * hw),
            place.at(-0.22 * hl, roof, z * 0.77 * hw),
            0.04,
            0.04,
            5,
        );
        let radius = 0.215 * height;
        for x in [-0.62, 0.64] {
            wheel(kit, place, (x * hl, z * 0.99 * hw), radius, 0.2);
        }
        lamps(
            kit,
            place,
            hl,
            z * 0.62 * hw,
            (0.36 * height, 0.46 * height),
        );
    }
    if taxi {
        place.block(
            kit.glowing([250, 210, 90], 0.4, 0.0, 0.8),
            [-0.25 * hl, height + 0.07, 0.0],
            [0.09, 0.08, 0.2],
        );
        for z in [-1.0, 1.0] {
            place.block(
                kit.mesh([240, 196, 40], 0.4, 0.1),
                [-0.1 * hl, 0.36 * height, z * 1.0 * hw],
                [0.42 * hl, 0.05, 0.006],
            );
        }
    }
}

/// A headlamp and a tail lamp on one side.
fn lamps(kit: &mut Kit, place: &Place, hl: f64, z: f64, (front, rear): (f64, f64)) {
    place.block(
        kit.glowing([255, 246, 224], 0.2, 0.0, 1.2),
        [0.955 * hl, front, z],
        [0.05, 0.05, 0.13],
    );
    place.block(
        kit.glowing([200, 20, 18], 0.3, 0.0, 0.7),
        [-0.965 * hl, rear, z],
        [0.05, 0.07, 0.12],
    );
}

fn bus(kit: &mut Kit, place: &Place, hl: f64, hw: f64, height: f64) {
    // The city's buses: pale with a green band.
    shell(
        kit.mesh([226, 226, 214], 0.35, 0.15),
        place,
        (-hl, hl),
        hw,
        (0.3, height),
    );
    let glass = kit.mesh(GLASS, 0.06, 0.1);
    for z in [-1.0, 1.0] {
        let panes = 7;
        for k in 0..panes {
            let x = -0.9 * hl + (f64::from(k) + 0.5) * 1.8 * hl / f64::from(panes);
            place.block(
                glass,
                [x, 0.62 * height, z * hw],
                [0.9 * hl / f64::from(panes) - 0.06, 0.15 * height, 0.015],
            );
        }
        // Doors on the kerb side (left).
        if z < 0.0 {
            for x in [0.80, -0.05] {
                place.block(
                    glass,
                    [x * hl, 0.43 * height, z * hw],
                    [0.5, 0.33 * height, 0.02],
                );
            }
        }
    }
    place.block(
        glass,
        [hl, 0.58 * height, 0.0],
        [0.02, 0.2 * height, 0.9 * hw],
    );
    place.block(
        glass,
        [-hl, 0.66 * height, 0.0],
        [0.02, 0.13 * height, 0.8 * hw],
    );
    for z in [-1.0, 1.0] {
        place.block(
            kit.mesh([40, 132, 74], 0.4, 0.1),
            [0.0, 0.34 * height, z * hw],
            [0.985 * hl, 0.05 * height, 0.01],
        );
        for x in [-0.52, 0.62] {
            wheel(kit, place, (x * hl, z * (hw + 0.012)), 0.48, 0.3);
        }
        lamps(kit, place, hl * 1.04, z * 0.75 * hw, (0.75, 0.95));
    }
    // The destination display and the roof's air conditioner.
    place.block(
        kit.glowing([255, 160, 50], 0.4, 0.0, 0.9),
        [hl, 0.87 * height, 0.0],
        [0.03, 0.05 * height, 0.55 * hw],
    );
    place.block(
        kit.mesh([204, 206, 202], 0.6, 0.1),
        [-0.2 * hl, height + 0.1, 0.0],
        [1.3, 0.12, 0.7 * hw],
    );
}

fn truck(kit: &mut Kit, place: &Place, hl: f64, hw: f64, height: f64, id: usize) {
    let paint = [
        [232, 232, 228],
        [40, 84, 150],
        [214, 176, 60],
        [226, 228, 230],
    ][(hash(id as i64, 3, 61) * 4.0) as usize % 4];
    let cab = 0.52 * hl;
    place.block(
        kit.mesh([44, 46, 50], 0.7, 0.3),
        [0.0, 0.62, 0.0],
        [0.97 * hl, 0.12, 0.7 * hw],
    );
    // The box body with its corner posts.
    shell(
        kit.mesh([232, 233, 230], 0.45, 0.1),
        place,
        (-hl, cab - 0.12),
        hw,
        (0.78, height),
    );
    let post = kit.mesh([150, 154, 158], 0.4, 0.6);
    for x in [-hl, cab - 0.12] {
        for z in [-1.0, 1.0] {
            place.block(
                post,
                [x, 0.5 * (height + 0.78), z * hw],
                [0.03, 0.5 * (height - 0.78), 0.03],
            );
        }
    }
    place.block(
        post,
        [-hl, 0.5 * (height + 0.78), 0.0],
        [0.02, 0.5 * (height - 0.78), 0.025],
    );
    let section = |x: f64, top: f64, w: f64| {
        [(-w, 0.42), (-w, top), (w, top), (w, 0.42)]
            .map(|(z, y)| place.at(x, y, z * hw))
            .to_vec()
    };
    let roof = 0.76 * height;
    loft(
        kit.mesh(paint, 0.3, 0.2),
        &[
            section(cab, roof, 0.95),
            section(0.86 * hl, roof, 0.95),
            section(hl, 0.45 * height, 0.93),
        ],
    );
    let glass = kit.mesh(GLASS, 0.06, 0.1);
    // The windscreen just above the sloping front, and the side windows.
    let (a, b) = ((0.875 * hl, roof - 0.08), (0.985 * hl, 0.48 * height));
    let lift = 0.025;
    panel(
        glass,
        [
            place.at(a.0 + lift, a.1 + lift, -0.86 * hw),
            place.at(a.0 + lift, a.1 + lift, 0.86 * hw),
            place.at(b.0 + lift, b.1 + lift, 0.86 * hw),
            place.at(b.0 + lift, b.1 + lift, -0.86 * hw),
        ],
        place.at(0.0, 0.5, 0.0),
    );
    for z in [-1.0, 1.0] {
        place.block(
            kit.mesh(GLASS, 0.06, 0.1),
            [0.76 * hl, 0.61 * height, z * 0.95 * hw],
            [0.09 * hl, 0.1 * height, 0.015],
        );
        for x in [-0.55, 0.72] {
            wheel(kit, place, (x * hl, z * 0.99 * hw), 0.42, 0.28);
        }
        lamps(kit, place, hl * 1.03, z * 0.75 * hw, (0.68, 0.72));
    }
}

/// A long box with chamfered upper edges.
fn shell(mesh: &mut SolidMesh, place: &Place, x: (f64, f64), hw: f64, y: (f64, f64)) {
    const CUT_M: f64 = 0.16;
    let section = |x: f64, shrink: f64| {
        let w = hw - shrink;
        [
            (-w, y.0),
            (-w, y.1 - CUT_M),
            (-w + CUT_M, y.1 - shrink),
            (w - CUT_M, y.1 - shrink),
            (w, y.1 - CUT_M),
            (w, y.0),
        ]
        .map(|(z, y)| place.at(x, y, z))
        .to_vec()
    };
    loft(
        mesh,
        &[
            section(x.0, 0.06),
            section(x.0 + 0.08, 0.0),
            section(x.1 - 0.08, 0.0),
            section(x.1, 0.06),
        ],
    );
}

const COATS: [[u8; 3]; 8] = [
    [38, 42, 56],
    [28, 28, 30],
    [138, 52, 48],
    [208, 202, 188],
    [92, 104, 84],
    [120, 128, 140],
    [176, 146, 108],
    [62, 84, 120],
];
const TROUSERS: [[u8; 3]; 4] = [[34, 36, 44], [58, 66, 86], [96, 86, 74], [24, 24, 26]];
const UMBRELLAS: [[u8; 3]; 5] = [
    [30, 32, 38],
    [40, 54, 92],
    [200, 206, 210],
    [150, 40, 52],
    [214, 184, 90],
];

/// One person: where they stand, which way they walk and whether at all.
pub(crate) struct Person {
    pub at: Vec3,
    pub yaw: f64,
    pub walking: bool,
}

/// The people, in stride by the time `t`, most under umbrellas in the rain.
pub(crate) fn people(kit: &mut Kit, people: &[Person], t: f64, rain: bool) {
    for (i, person) in people.iter().enumerate() {
        let roll = |k: i64| hash(i as i64, k, 83);
        let place = Place::new(person.at.x, person.at.y, person.at.z, person.yaw);
        let size = 0.93 + 0.12 * roll(1);
        let at = |x: f64, y: f64, z: f64| place.at(x * size, y * size, z * size);
        let swing = if person.walking {
            0.42 * (t * 5.2 + TAU * roll(2)).sin()
        } else {
            0.03
        };
        let trousers = TROUSERS[(roll(3) * 4.0) as usize % 4];
        let coat = COATS[(roll(4) * COATS.len() as f64) as usize % COATS.len()];
        let umbrella = rain && roll(5) < 0.75;
        for side in [-1.0, 1.0] {
            let step = swing * side;
            let hip = at(0.0, 0.86, side * 0.09);
            let foot = at(0.86 * step.sin(), 0.90 - 0.83 * step.cos(), side * 0.09);
            rod(
                kit.mesh(trousers, 0.85, 0.0),
                hip,
                foot,
                0.085 * size,
                0.055 * size,
                7,
            );
            ball(
                kit.mesh([34, 30, 28], 0.6, 0.0),
                foot + place.turn * Vec3::new(0.05, 0.0, 0.0),
                Vec3::new(0.13, 0.05, 0.05),
                place.turn,
            );
            let shoulder = at(0.0, 1.38, side * 0.20);
            let hand = if umbrella && side > 0.0 {
                at(0.22, 1.12, 0.12)
            } else {
                at(-0.5 * step.sin(), 0.86, side * 0.25)
            };
            rod(
                kit.mesh(coat, 0.85, 0.0),
                shoulder,
                hand,
                0.055 * size,
                0.04 * size,
                6,
            );
            ball(
                kit.mesh([222, 182, 150], 0.7, 0.0),
                hand,
                Vec3::splat(0.045),
                place.turn,
            );
        }
        let ring = |y: f64, fore: f64, across: f64| {
            (0..10)
                .map(|k| {
                    let a = f64::from(k) / 10.0 * TAU;
                    at(fore * a.cos(), y, across * a.sin())
                })
                .collect::<Vec<_>>()
        };
        loft(
            kit.mesh(coat, 0.85, 0.0),
            &[
                ring(0.80, 0.13, 0.18),
                ring(1.05, 0.11, 0.155),
                ring(1.32, 0.13, 0.21),
                ring(1.44, 0.08, 0.13),
            ],
        );
        let skin = kit.mesh([222, 182, 150], 0.7, 0.0);
        rod(skin, at(0.0, 1.40, 0.0), at(0.0, 1.52, 0.0), 0.05, 0.05, 6);
        ball(
            skin,
            at(0.0, 1.59, 0.0),
            Vec3::new(0.095, 0.115, 0.08),
            place.turn,
        );
        let hair =
            [[26, 22, 20], [52, 36, 26], [120, 116, 112]][((roll(6) * 3.4) as usize).min(5) % 3];
        ball(
            kit.mesh(hair, 0.7, 0.0),
            at(-0.02, 1.625, 0.0),
            Vec3::new(0.105, 0.105, 0.092),
            place.turn,
        );
        if umbrella {
            let colour = UMBRELLAS[(roll(7) * 5.0) as usize % 5];
            let (grip, tip) = (at(0.22, 1.05, 0.12), at(0.08, 2.05, 0.05));
            rod(kit.mesh([90, 90, 94], 0.4, 0.6), grip, tip, 0.012, 0.012, 5);
            canopy(kit.mesh(colour, 0.6, 0.0), tip, 0.52);
        } else if roll(8) < 0.45 {
            // A rucksack.
            place.block(
                kit.mesh(COATS[(roll(9) * 8.0) as usize % 8], 0.9, 0.0),
                [-0.19 * size, 1.18 * size, 0.0],
                [0.07, 0.19, 0.13],
            );
        }
    }
}

/// An open umbrella below its tip, both sides drawn.
fn canopy(mesh: &mut SolidMesh, tip: Vec3, radius: f64) {
    const RIBS: usize = 8;
    let point = |ring: f64, k: usize| {
        let a = k as f64 / RIBS as f64 * TAU;
        tip + Vec3::new(
            radius * ring * a.cos(),
            -0.24 * ring * ring,
            radius * ring * a.sin(),
        )
    };
    let below = tip - Vec3::Y * 3.0;
    let above = tip + Vec3::Y * 3.0;
    for k in 0..RIBS {
        for inside in [below, above] {
            for (r0, r1) in [(0.0, 0.5), (0.5, 1.0)] {
                panel(
                    mesh,
                    [
                        point(r0, k),
                        point(r0, k + 1),
                        point(r1, k + 1),
                        point(r1, k),
                    ],
                    inside,
                );
            }
        }
    }
}

/// The delivery robot: a rounded body on six wheels, a lid, lamps, the
/// LiDAR on its mast and a flag. The antennas are drawn by the caller.
pub(crate) fn robot(kit: &mut Kit, x: f64, y: f64, z: f64, yaw: f64) {
    let place = Place::new(x, y, z, yaw);
    let section = |x: f64, shrink: f64, top: f64| {
        let w = 0.27 - shrink;
        [
            (-w, 0.16),
            (-w, top - 0.08),
            (-w + 0.07, top),
            (w - 0.07, top),
            (w, top - 0.08),
            (w, 0.16),
        ]
        .map(|(z, y)| place.at(x, y, z))
        .to_vec()
    };
    loft(
        kit.glowing([250, 198, 40], 0.35, 0.0, 0.12),
        &[
            section(-0.47, 0.05, 0.50),
            section(-0.42, 0.0, 0.58),
            section(0.30, 0.0, 0.58),
            section(0.44, 0.02, 0.50),
            section(0.49, 0.06, 0.42),
        ],
    );
    let dark = kit.mesh([36, 38, 42], 0.5, 0.2);
    place.block(dark, [0.0, 0.17, 0.0], [0.46, 0.05, 0.25]);
    place.block(dark, [-0.06, 0.585, 0.0], [0.30, 0.012, 0.19]);
    place.block(dark, [0.475, 0.36, 0.0], [0.02, 0.06, 0.16]);
    for side in [-1.0, 1.0] {
        for wheel_x in [-0.32, 0.0, 0.32] {
            wheel(kit, &place, (wheel_x, side * 0.33), 0.13, 0.08);
        }
        place.block(
            kit.glowing([255, 250, 236], 0.2, 0.0, 1.4),
            [0.485, 0.36, side * 0.11],
            [0.02, 0.025, 0.03],
        );
        place.block(
            kit.glowing([220, 24, 20], 0.3, 0.0, 1.0),
            [-0.475, 0.40, side * 0.14],
            [0.01, 0.03, 0.04],
        );
    }
    let mast = kit.mesh([196, 200, 204], 0.35, 0.7);
    rod(
        mast,
        place.at(0.12, 0.58, 0.0),
        place.at(0.12, 0.92, 0.0),
        0.025,
        0.025,
        8,
    );
    let lidar = kit.mesh([30, 32, 36], 0.2, 0.3);
    rod(
        lidar,
        place.at(0.12, 0.92, 0.0),
        place.at(0.12, 1.02, 0.0),
        0.07,
        0.07,
        14,
    );
    ball(
        lidar,
        place.at(0.12, 1.02, 0.0),
        Vec3::new(0.07, 0.025, 0.07),
        place.turn,
    );
    let pole = (place.at(-0.42, 0.5, -0.2), place.at(-0.46, 1.55, -0.2));
    rod(
        kit.mesh([230, 230, 230], 0.5, 0.0),
        pole.0,
        pole.1,
        0.01,
        0.008,
        5,
    );
    place.block(
        kit.glowing([240, 90, 30], 0.7, 0.0, 0.3),
        [-0.60, 1.45, -0.2],
        [0.14, 0.09, 0.005],
    );
}

/// The furniture of the mesh (poles and vending machines) as street trees,
/// lamps, signposts and vending machines. A tree's crown is left out where
/// it would stand in the camera's `sights`; the pole is a lamp there.
pub(crate) fn furniture(
    kit: &mut Kit,
    city: &PlateauCity,
    route: &[(f64, f64)],
    sights: &[(Vec3, Vec3)],
) {
    let mut boxes: BTreeMap<u32, (Vec3, Vec3)> = BTreeMap::new();
    for t in city.mesh.triangles() {
        if t.material != SurfaceMaterial::ABSORBER || t.object < 1_000_000 {
            continue;
        }
        let entry = boxes
            .entry(t.object)
            .or_insert((Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY)));
        for v in t.vertices {
            *entry = (entry.0.min(v), entry.1.max(v));
        }
    }
    for (object, (lo, hi)) in boxes {
        let (x, y) = (0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y));
        let ground = city.ground_m(x, y);
        let toward = toward_route(route, x, y);
        let place = Place::new(x, y, ground, toward);
        if hi.z - ground < 3.0 {
            vending(kit, &place, object);
            continue;
        }
        let crown = Vec3::new(x + 0.5 * toward.cos(), y + 0.5 * toward.sin(), ground + 5.6);
        let hides = sights.iter().any(|&(a, b)| {
            crate::rooftops::segment_distance(crown, a, b) < 1.6 + SIGHT_CLEARANCE_M
        });
        match hash(i64::from(object), 1, 97) {
            r if r < 0.5 && !hides => tree(kit, &place, i64::from(object)),
            r if r < 0.85 => lamp(kit, &place),
            _ => signpost(kit, &place, object),
        }
    }
}

/// The direction (ENU yaw) from a point to the nearest point of the route.
fn toward_route(route: &[(f64, f64)], x: f64, y: f64) -> f64 {
    let mut best = (f64::INFINITY, 0.0);
    for leg in route.windows(2) {
        let (a, b) = (leg[0], leg[1]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let t =
            (((x - a.0) * dx + (y - a.1) * dy) / (dx * dx + dy * dy).max(1.0e-12)).clamp(0.0, 1.0);
        let (ex, ey) = (a.0 + t * dx - x, a.1 + t * dy - y);
        if ex.hypot(ey) < best.0 {
            best = (ex.hypot(ey), ey.atan2(ex));
        }
    }
    best.1
}

/// A street tree: a trunk with a few limbs under a crown of leaf cards.
fn tree(kit: &mut Kit, place: &Place, seed: i64) {
    let roll = |k: i64| hash(seed, k, 101);
    let bark = kit.mesh([92, 78, 64], 0.95, 0.0);
    let fork = place.at(0.05, 3.2, 0.0);
    rod(bark, place.at(0.0, -0.1, 0.0), fork, 0.15, 0.10, 9);
    let centre = place.at(0.45, 5.6, 0.0);
    for k in 0..5 {
        let a = TAU * (f64::from(k) + roll(i64::from(k))) / 5.0;
        rod(
            bark,
            fork,
            centre
                + Vec3::new(
                    0.9 * a.cos(),
                    0.3 + 0.8 * roll(20 + i64::from(k)),
                    0.9 * a.sin(),
                ),
            0.07,
            0.02,
            6,
        );
    }
    // The kerbed bed at its foot.
    place.block(
        kit.mesh([134, 130, 122], 0.9, 0.0),
        [0.0, 0.06, 0.0],
        [0.5, 0.08, 0.5],
    );
    place.block(
        kit.mesh([74, 62, 48], 1.0, 0.0),
        [0.0, 0.10, 0.0],
        [0.42, 0.06, 0.42],
    );
    const GREENS: [[u8; 3]; 4] = [[58, 92, 40], [76, 112, 48], [92, 128, 58], [48, 76, 38]];
    for k in 0..760_i64 {
        let r = |j: i64| hash(seed * 31 + k, j, 103);
        // In a shell of the crown, denser outside, lumpy.
        let (a, h) = (TAU * r(1), 2.0 * r(2) - 1.0);
        let round = (1.0 - h * h).sqrt();
        let lump = 0.8 + 0.3 * (3.0 * a + seed as f64).sin() * (4.0 * h).cos();
        let reach = r(3).cbrt() * lump;
        let out = Vec3::new(round * a.cos(), h, round * a.sin());
        let at = centre + out * Vec3::new(1.65, 2.1, 1.65) * reach;
        let tilt = Quat::from_rotation_arc(
            Vec3::Y,
            (out + Vec3::new(r(4) - 0.5, r(5), r(6) - 0.5) * 1.1).normalize_or(Vec3::Y),
        );
        let (w, l) = (0.13 + 0.08 * r(7), 0.17 + 0.09 * r(8));
        let c = [(-l, 0.0), (0.0, -w), (l, 0.0), (0.0, w)]
            .map(|(x, z)| at + tilt * Vec3::new(x, 0.0, z));
        // Shaded inside and below, light on top.
        let shade = ((reach * 0.6 + (h + 1.0) * 0.35 + 0.35 * r(9)) * 2.2) as usize;
        let leaf = kit.mesh(GREENS[[3, 0, 1, 2][shade.min(3)]], 0.75, 0.0);
        panel(leaf, c, at - out);
        panel(leaf, c, at + out);
    }
}

/// A street lamp with its arm over the pavement.
fn lamp(kit: &mut Kit, place: &Place) {
    let steel = kit.mesh([88, 94, 98], 0.45, 0.5);
    rod(
        steel,
        place.at(0.0, -0.1, 0.0),
        place.at(0.0, 0.9, 0.0),
        0.12,
        0.11,
        10,
    );
    rod(
        steel,
        place.at(0.0, 0.9, 0.0),
        place.at(0.0, 7.7, 0.0),
        0.08,
        0.05,
        10,
    );
    rod(
        steel,
        place.at(0.0, 7.65, 0.0),
        place.at(1.5, 8.0, 0.0),
        0.045,
        0.035,
        8,
    );
    place.block(steel, [1.75, 8.02, 0.0], [0.38, 0.05, 0.13]);
    place.block(
        kit.glowing([255, 244, 220], 0.4, 0.0, 0.6),
        [1.78, 7.96, 0.0],
        [0.3, 0.02, 0.1],
    );
    // The banner most shopping streets hang from their lamps.
    place.block(
        kit.mesh([44, 110, 150], 0.8, 0.0),
        [0.42, 4.6, 0.0],
        [0.28, 0.75, 0.012],
    );
    place.block(
        kit.mesh([88, 94, 98], 0.45, 0.5),
        [0.36, 5.38, 0.0],
        [0.36, 0.02, 0.02],
    );
}

/// A tall post with road signs.
fn signpost(kit: &mut Kit, place: &Place, object: u32) {
    let steel = kit.mesh([170, 174, 178], 0.4, 0.6);
    rod(
        steel,
        place.at(0.0, -0.1, 0.0),
        place.at(0.0, 7.9, 0.0),
        0.09,
        0.07,
        10,
    );
    rod(
        steel,
        place.at(0.0, 6.6, 0.0),
        place.at(2.6, 6.6, 0.0),
        0.05,
        0.04,
        8,
    );
    let board = [1.7, 6.6, 0.07];
    place.block(kit.mesh([24, 74, 158], 0.5, 0.0), board, [0.85, 0.42, 0.02]);
    let white = kit.mesh([244, 244, 240], 0.5, 0.0);
    for (x, y, w) in [(1.35, 6.72, 0.3), (1.5, 6.48, 0.42), (2.25, 6.6, 0.07)] {
        let h = if w < 0.1 { 0.24 } else { 0.05 };
        place.block(white, [x, y, 0.075], [w, h, 0.02]);
    }
    let round = if object.is_multiple_of(2) {
        [196, 30, 34]
    } else {
        [30, 84, 170]
    };
    let (back, front) = (place.at(0.0, 2.9, 0.08), place.at(0.0, 2.9, 0.12));
    let fore = place.turn * Vec3::X;
    for (r, colour, lift) in [(0.32, round, 0.0), (0.22, [240, 240, 238], 0.006)] {
        let mesh = kit.mesh(colour, 0.5, 0.0);
        let centre = front + (front - back).normalize_or_zero() * lift;
        let rim = |k: usize| {
            let a = k as f64 / 18.0 * TAU;
            centre + (fore * a.cos() + Vec3::Y * a.sin()) * r
        };
        for k in 0..18 {
            for inside in [back, front + (front - back) * 9.0] {
                panel(mesh, [rim(k), rim(k + 1), centre, centre], inside);
            }
        }
    }
}

/// A vending machine facing the street, bottles behind a lit front.
fn vending(kit: &mut Kit, place: &Place, object: u32) {
    let body = [[198, 32, 34], [236, 236, 236], [30, 82, 160]][object as usize % 3];
    let (hd, hw, h) = (0.35, 0.5, 1.8);
    place.block(
        kit.mesh(body, 0.4, 0.1),
        [0.0, 0.5 * h, 0.0],
        [hd, 0.5 * h, hw],
    );
    place.block(
        kit.glowing([244, 248, 250], 0.2, 0.0, 0.45),
        [hd, 1.24, 0.0],
        [0.008, 0.46, 0.43],
    );
    for row in 0..3 {
        for column in 0..8 {
            let colour = PAINTS_DRINKS[(row * 5 + column * 3 + object as usize) % 6];
            place.block(
                kit.mesh(colour, 0.4, 0.0),
                [
                    hd + 0.012,
                    0.95 + 0.29 * row as f64,
                    -0.36 + 0.103 * column as f64,
                ],
                [0.012, 0.085, 0.032],
            );
        }
    }
    place.block(
        kit.mesh([28, 28, 30], 0.6, 0.0),
        [hd, 0.32, 0.0],
        [0.01, 0.09, 0.3],
    );
}

const PAINTS_DRINKS: [[u8; 3]; 6] = [
    [186, 30, 30],
    [40, 120, 60],
    [226, 150, 40],
    [40, 90, 170],
    [90, 56, 36],
    [230, 230, 224],
];

/// The heading of a move, or `None` when it is too short to tell.
pub(crate) fn heading(from: (f64, f64), to: (f64, f64)) -> Option<f64> {
    let (dx, dy) = (to.0 - from.0, to.1 - from.1);
    (dx.hypot(dy) > 0.05).then(|| dy.atan2(dx))
}

/// A standing person faces some way or other.
pub(crate) fn idle_heading(index: usize) -> f64 {
    (hash(index as i64, 4, 89) * 4.0).floor() * FRAC_PI_2
}

#[cfg(test)]
mod tests {
    use super::*;

    fn vehicle(half: (f64, f64, f64)) -> VehicleBox {
        VehicleBox {
            id: 3,
            center: (0.0, 0.0),
            ground_m: 0.0,
            yaw_rad: 0.0,
            half,
        }
    }

    #[test]
    fn vehicles_fill_the_box_the_sensors_see() {
        for half in [(2.25, 0.9, 0.75), (3.75, 1.15, 1.5), (5.5, 1.25, 1.6)] {
            let mut kit = Kit::default();
            vehicles(&mut kit, &[vehicle(half)]);
            let mut reach = [0.0_f64; 3];
            for q in kit.parts.iter().flat_map(|(_, m)| &m.positions) {
                for (r, v) in reach.iter_mut().zip(q) {
                    *r = r.max(f64::from(v.abs()));
                }
            }
            assert!((reach[0] - half.0).abs() < 0.35, "{reach:?}");
            assert!((reach[2] - half.1).abs() < 0.1, "{reach:?}");
            assert!((reach[1] - 2.0 * half.2).abs() < 0.3, "{reach:?}");
        }
    }

    #[test]
    fn rods_and_balls_face_outward() {
        let mut mesh = SolidMesh::default();
        ball(
            &mut mesh,
            Vec3::ZERO,
            Vec3::new(1.0, 2.0, 1.0),
            Quat::IDENTITY,
        );
        rod(&mut mesh, -Vec3::Y, Vec3::Y, 0.5, 0.3, 8);
        for t in mesh.positions.chunks(3) {
            let v =
                |k: usize| Vec3::new(f64::from(t[k][0]), f64::from(t[k][1]), f64::from(t[k][2]));
            let normal = (v(1) - v(0)).cross(v(2) - v(0));
            let middle = (v(0) + v(1) + v(2)) / 3.0;
            assert!(normal.dot(middle) > 0.0);
        }
    }

    #[test]
    fn people_face_where_they_walk() {
        assert_eq!(heading((0.0, 0.0), (0.0, 1.0)), Some(FRAC_PI_2));
        assert_eq!(heading((0.0, 0.0), (0.01, 0.0)), None);
    }
}
