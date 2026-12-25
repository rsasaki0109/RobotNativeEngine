//! The people, vehicles and robot of the 3D render. Only their looks: the
//! LiDAR and GNSS models still see the plain boxes of `traffic.rs` and
//! `crowd.rs`. People are the repository's CC0 human mesh in a walk cycle
//! made here, under umbrellas when it rains; vehicles and the robot are
//! built from original geometry. Models are Y-up with +x forward, their
//! origin on the ground under the centre.

use crate::gnss::LEVER_ARMS_M;
use crate::lidar3d::SENSOR_HEIGHT_M;
use crate::render::linear;
use crate::traffic::VehicleBox;
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{
    load_gltf_scene, GltfSceneAsset, ImageFrame, PbrMaterial, RenderScene, RenderSceneItem,
    TriangleMesh,
};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::path::Path;
use std::sync::Arc;

const HUMAN_GLB: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../assets/fixtures/kick_human/cc0_sport_human.glb"
);
/// Poses in a walk cycle, and the ground a cycle (two steps) covers.
const WALK_POSES: usize = 24;
const STRIDE_M: f64 = 1.35;
/// People farther than these from the camera get coarser meshes.
const NEAR_M: f64 = 9.0;
const MIDDLE_M: f64 = 26.0;
/// Vertices closer than this merge in the middle and far meshes, meters.
const COARSE_CELL_M: [f32; 2] = [0.022, 0.05];
/// Of people in the rain, the share without an umbrella.
const NO_UMBRELLA_EVERY: usize = 7;

const RUBBER: [u8; 3] = [28, 28, 30];
const GLASS: [u8; 3] = [22, 28, 34];
const CHROME: [u8; 3] = [175, 178, 184];
const DARK: [u8; 3] = [38, 40, 44];

/// How a part's surface looks.
#[derive(Clone, Copy)]
pub(crate) struct Finish {
    colour: [u8; 3],
    roughness: f32,
    metallic: f32,
    glow: f32,
}

pub(crate) const fn matt(colour: [u8; 3]) -> Finish {
    Finish {
        colour,
        roughness: 0.75,
        metallic: 0.0,
        glow: 0.0,
    }
}

pub(crate) const fn gloss(colour: [u8; 3]) -> Finish {
    Finish {
        colour,
        roughness: 0.22,
        metallic: 0.1,
        glow: 0.0,
    }
}

pub(crate) const fn lamp(colour: [u8; 3]) -> Finish {
    Finish {
        colour,
        roughness: 0.4,
        metallic: 0.0,
        glow: 0.9,
    }
}

/// A part shared by every copy of a figure.
#[derive(Clone)]
pub(crate) struct Part {
    mesh: Arc<TriangleMesh>,
    texture: Option<Arc<ImageFrame>>,
    material: PbrMaterial,
}

impl Part {
    fn item(&self, transform: Transform3) -> RenderSceneItem {
        let mut item = RenderScene::item_from_dynamic_mesh(empty_mesh(), [1.0; 4]);
        item.mesh = Some(Arc::clone(&self.mesh));
        item.transform = transform;
        item.material = self.material.clone();
        item.base_color_texture.clone_from(&self.texture);
        item
    }
}

fn empty_mesh() -> TriangleMesh {
    TriangleMesh {
        positions: Vec::new(),
        normals: Vec::new(),
        texcoords: Vec::new(),
        indices: Vec::new(),
        skinning: None,
    }
}

/// A frame's figures, the untextured parts of one material merged into one
/// mesh each: the renderer takes a limited number of items.
#[derive(Default)]
pub(crate) struct Batch {
    merged: HashMap<[u32; 6], (PbrMaterial, TriangleMesh)>,
    textured: Vec<RenderSceneItem>,
}

impl Batch {
    fn add(&mut self, part: &Part, transform: Transform3, colour: Option<[f32; 4]>) {
        let mut material = part.material.clone();
        if let Some(colour) = colour {
            material.base_color_rgba = colour;
        }
        if part.texture.is_some() {
            let mut item = part.item(transform);
            item.material = material;
            self.textured.push(item);
            return;
        }
        let c = material.base_color_rgba;
        let key = [
            c[0],
            c[1],
            c[2],
            material.roughness,
            material.metallic,
            material.emissive_rgb[0],
        ]
        .map(f32::to_bits);
        let (_, mesh) = self
            .merged
            .entry(key)
            .or_insert_with(|| (material, empty_mesh()));
        let base = mesh.positions.len() as u32;
        let wide = |v: [f32; 3]| Vec3::from_array(v.map(f64::from));
        for (v, n) in part.mesh.positions.iter().zip(&part.mesh.normals) {
            let v = transform.transform_point(wide(*v));
            mesh.positions.push(v.as_vec3().to_array());
            // Scales are uniform.
            let n = transform.rotation * wide(*n);
            mesh.normals.push(n.as_vec3().to_array());
        }
        mesh.texcoords.resize(mesh.positions.len(), [0.0; 2]);
        mesh.indices
            .extend(part.mesh.indices.iter().map(|i| base + i));
    }

    pub(crate) fn place(&mut self, part: &Part, transform: Transform3) {
        self.add(part, transform, None);
    }

    /// Puts the figures in the scene, in an order that does not vary.
    pub(crate) fn finish(self, scene: &mut RenderScene) {
        let mut merged: Vec<_> = self.merged.into_iter().collect();
        merged.sort_by_key(|(key, _)| *key);
        for (_, (material, mesh)) in merged {
            let mut item = RenderScene::item_from_dynamic_mesh(mesh, [1.0; 4]);
            item.material = material;
            scene.items.push(item);
        }
        scene.items.extend(self.textured);
    }
}

/// Builds one part: closed shapes whose triangles are flat or smooth.
#[derive(Default)]
pub(crate) struct Builder {
    positions: Vec<Vec3>,
    normals: Vec<Vec3>,
    indices: Vec<u32>,
}

impl Builder {
    pub(crate) fn flat(&mut self, corners: &[Vec3], normal: Vec3) {
        let base = self.positions.len() as u32;
        self.positions.extend(corners);
        self.normals.extend(corners.iter().map(|_| normal));
        for k in 1..corners.len() as u32 - 1 {
            self.indices.extend([base, base + k, base + k + 1]);
        }
    }

    /// A box from its centre and full size.
    pub(crate) fn block(&mut self, centre: Vec3, size: Vec3) {
        let h = size * 0.5;
        for axis in 0..3 {
            for sign in [-1.0, 1.0] {
                let unit = |k: usize, s: f64| match k % 3 {
                    0 => Vec3::new(s * h.x, 0.0, 0.0),
                    1 => Vec3::new(0.0, s * h.y, 0.0),
                    _ => Vec3::new(0.0, 0.0, s * h.z),
                };
                let c = centre + unit(axis, sign);
                let (u, v) = (unit(axis + 1, 1.0), unit(axis + 2, sign));
                self.flat(
                    &[c - u - v, c + u - v, c + u + v, c - u + v],
                    unit(axis, sign).normalize(),
                );
            }
        }
    }

    /// Joins rings of equal length, smooth along and around, with flat caps.
    fn loft(&mut self, rings: &[Vec<Vec3>], caps: bool) {
        let n = rings[0].len();
        let base = self.positions.len() as u32;
        let mut normals = vec![Vec3::ZERO; rings.len() * n];
        let at = |r: usize, k: usize| rings[r][k % n];
        let mut faces = Vec::new();
        for r in 0..rings.len() - 1 {
            for k in 0..n {
                let ids = [
                    r * n + k,
                    r * n + (k + 1) % n,
                    (r + 1) * n + (k + 1) % n,
                    (r + 1) * n + k,
                ];
                let normal = (at(r + 1, k) - at(r, k + 1)).cross(at(r + 1, k + 1) - at(r, k));
                for id in ids {
                    normals[id] += normal;
                }
                faces.extend([ids[0], ids[1], ids[2], ids[0], ids[2], ids[3]]);
            }
        }
        // The rings may run either way round: outward is away from the axis.
        let centre = |r: usize| rings[r].iter().fold(Vec3::ZERO, |s, v| s + *v) / n as f64;
        let outward: f64 = (0..rings.len() * n)
            .map(|i| normals[i].dot(rings[i / n][i % n] - centre(i / n)))
            .sum();
        let sign = if outward < 0.0 { -1.0 } else { 1.0 };
        for (i, normal) in normals.iter().enumerate() {
            self.positions.push(rings[i / n][i % n]);
            self.normals.push((*normal * sign).normalize_or(Vec3::Y));
        }
        self.indices.extend(faces.iter().map(|i| base + *i as u32));
        if caps {
            for (r, next) in [(0, 1), (rings.len() - 1, rings.len() - 2)] {
                let normal = (centre(r) - centre(next)).normalize_or(Vec3::Y);
                self.flat(&rings[r], normal);
            }
        }
    }

    /// A cylinder (a cone frustum if the radii differ) between two points.
    pub(crate) fn rod(&mut self, from: Vec3, to: Vec3, radii: (f64, f64), sides: usize) {
        let axis = (to - from).normalize_or(Vec3::Y);
        let helper = if axis.y.abs() < 0.9 { Vec3::Y } else { Vec3::X };
        let u = axis.cross(helper).normalize();
        let v = axis.cross(u);
        let ring = |c: Vec3, r: f64| -> Vec<Vec3> {
            (0..sides)
                .map(|k| {
                    let (s, co) = (TAU * k as f64 / sides as f64).sin_cos();
                    c + (u * co + v * s) * r
                })
                .collect()
        };
        self.loft(&[ring(from, radii.0), ring(to, radii.1)], true);
    }

    pub(crate) fn part(mut self, finish: Finish) -> Part {
        // Wind every triangle the way its normals point: the renderer drops
        // back faces.
        for t in self.indices.chunks_exact_mut(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| i as usize);
            let face = (self.positions[b] - self.positions[a])
                .cross(self.positions[c] - self.positions[a]);
            if face.dot(self.normals[a] + self.normals[b] + self.normals[c]) < 0.0 {
                t.swap(1, 2);
            }
        }
        let f = |v: &Vec3| v.as_vec3().to_array();
        let colour = linear(finish.colour);
        Part {
            mesh: Arc::new(TriangleMesh {
                texcoords: vec![[0.0; 2]; self.positions.len()],
                positions: self.positions.iter().map(f).collect(),
                normals: self.normals.iter().map(f).collect(),
                indices: self.indices,
                skinning: None,
            }),
            texture: None,
            material: PbrMaterial::new(
                colour,
                finish.roughness,
                finish.metallic,
                [0, 1, 2].map(|k| colour[k] * finish.glow),
            ),
        }
    }
}

/// Piecewise-linear interpolation through `(x, value)` knots.
fn knots(x: f64, points: &[(f64, f64)]) -> f64 {
    for pair in points.windows(2) {
        let ((x0, y0), (x1, y1)) = (pair[0], pair[1]);
        if x <= x1 {
            return y0 + ((x - x0) / (x1 - x0)).clamp(0.0, 1.0) * (y1 - y0);
        }
    }
    points[points.len() - 1].1
}

/// A cross-section at `x`: a rounded rectangle from `low` to `high`, half as
/// wide as `foot` at the bottom and `head` at the top.
fn section(x: f64, (low, high): (f64, f64), (foot, head): (f64, f64), power: f64) -> Vec<Vec3> {
    let (mid, h) = ((low + high) * 0.5, ((high - low) * 0.5).max(1.0e-3));
    (0..28)
        .map(|k| {
            let (s, c) = (TAU * (f64::from(k) + 0.5) / 28.0).sin_cos();
            let round = |v: f64| v.signum() * v.abs().powf(power);
            let y = mid + h * round(s);
            let w = foot + (head - foot) * (y - low) / (2.0 * h);
            Vec3::new(x, y, w * round(c))
        })
        .collect()
}

/// Wheels at `(x, half track)` with rims, hubs and the dark arches above.
fn wheels(axles: &[(f64, f64)], radius: f64, width: f64) -> Vec<Part> {
    let (mut tyres, mut rims, mut hubs) = <(Builder, Builder, Builder)>::default();
    for &(x, track) in axles {
        for side in [-1.0, 1.0] {
            let at = |z: f64| Vec3::new(x, radius, side * z);
            tyres.rod(at(track - width), at(track - 0.02), (radius, radius), 28);
            tyres.rod(at(track - 0.02), at(track), (radius, radius * 0.93), 28);
            rims.rod(
                at(track),
                at(track + 0.008),
                (radius * 0.66, radius * 0.62),
                24,
            );
            hubs.rod(
                at(track),
                at(track + 0.016),
                (radius * 0.2, radius * 0.17),
                12,
            );
            // Gaps between the spokes.
            for k in 0..5 {
                let (s, c) = (TAU * f64::from(k) / 5.0).sin_cos();
                let hole = Vec3::new(c, s, 0.0) * radius * 0.41;
                hubs.rod(
                    at(track) + hole,
                    at(track + 0.011) + hole,
                    (radius * 0.13, radius * 0.13),
                    8,
                );
            }
        }
    }
    vec![
        tyres.part(matt(RUBBER)),
        rims.part(gloss(CHROME)),
        hubs.part(matt(DARK)),
    ]
}

/// The profile of a car: `(x, height)` knots, front at +x.
struct Profile {
    /// The painted body's top, from the tail to the nose.
    belt: &'static [(f64, f64)],
    /// The glasshouse's top.
    roof: &'static [(f64, f64)],
    /// Where the pillars stand.
    pillars: &'static [(f64, f64)],
    lamp_y: f64,
}

const SEDAN: Profile = Profile {
    belt: &[
        (-2.25, 0.66),
        (-2.15, 0.93),
        (-1.6, 0.98),
        (0.95, 0.94),
        (1.75, 0.83),
        (2.15, 0.7),
        (2.25, 0.5),
    ],
    roof: &[
        (-1.85, 0.95),
        (-1.05, 1.38),
        (-0.3, 1.47),
        (0.15, 1.44),
        (1.1, 0.92),
    ],
    pillars: &[(-1.75, -1.0), (-0.42, -0.42), (0.95, 0.2)],
    lamp_y: 0.68,
};
const TALL_CAR: Profile = Profile {
    belt: &[
        (-2.25, 0.72),
        (-2.2, 1.0),
        (-1.6, 1.0),
        (1.2, 0.98),
        (1.8, 0.92),
        (2.18, 0.78),
        (2.25, 0.5),
    ],
    roof: &[
        (-2.2, 0.98),
        (-1.95, 1.52),
        (-0.6, 1.6),
        (0.35, 1.55),
        (1.35, 0.96),
    ],
    pillars: &[(-2.1, -1.88), (-0.75, -0.75), (0.32, 0.32), (1.22, 0.42)],
    lamp_y: 0.76,
};

/// A 4.5 m passenger car; a taxi also has the roof sign.
fn car(profile: &Profile, paint: [u8; 3], taxi: bool) -> Vec<Part> {
    let half_width = |x: f64| {
        knots(
            x,
            &[
                (-2.25, 0.74),
                (-2.0, 0.86),
                (1.6, 0.87),
                (2.1, 0.76),
                (2.25, 0.62),
            ],
        )
    };
    let stations = |from: f64, to: f64, n: usize| {
        (0..=n).map(move |k| from + (to - from) * k as f64 / n as f64)
    };
    let mut body = Builder::default();
    let rings: Vec<_> = stations(-2.25, 2.25, 36)
        .map(|x| {
            let low = knots(x, &[(-2.25, 0.34), (-2.0, 0.22), (2.0, 0.2), (2.25, 0.3)]);
            let w = half_width(x);
            section(x, (low, knots(x, profile.belt)), (w, w - 0.07), 0.36)
        })
        .collect();
    body.loft(&rings, true);
    let (tail, nose) = (profile.roof[0].0, profile.roof[profile.roof.len() - 1].0);
    let top = |x: f64| knots(x, profile.roof);
    // Half width of the glasshouse at a height: it leans in to the roof.
    let lean = |y: f64| knots(y, &[(0.9, 0.8), (1.55, 0.6)]);
    let mut glass = Builder::default();
    let rings: Vec<_> = stations(tail, nose, 28)
        .map(|x| section(x, (0.8, top(x)), (0.82, lean(top(x))), 0.3))
        .collect();
    glass.loft(&rings, true);
    let mut trim = Builder::default();
    // The roof skin where the top is nearly flat.
    let crown = top(-0.3) - 0.13;
    let flat: Vec<f64> = stations(tail, nose, 60)
        .filter(|&x| top(x) > crown)
        .collect();
    let rings: Vec<_> = flat
        .iter()
        .map(|&x| {
            let y = top(x);
            section(
                x,
                (y - 0.05, y + 0.012),
                (lean(y) + 0.03, lean(y) - 0.02),
                0.4,
            )
        })
        .collect();
    trim.loft(&rings, true);
    for &(foot, head) in profile.pillars {
        for side in [-1.0, 1.0] {
            let (y0, y1) = (0.93, top(head) - 0.02);
            trim.rod(
                Vec3::new(foot, y0, side * 0.785),
                Vec3::new(head, y1, side * (lean(y1) + 0.012)),
                (0.035, 0.03),
                8,
            );
        }
    }
    for side in [-1.0, 1.0] {
        trim.block(
            Vec3::new(0.78, 1.0, side * 0.93),
            Vec3::new(0.12, 0.12, 0.18),
        );
    }
    let mut dark = Builder::default();
    for side in [-1.0, 1.0] {
        // Door gaps, sill and wheel arches.
        for x in [-1.12, -0.42, 0.72] {
            dark.block(
                Vec3::new(x, 0.62, side * 0.855),
                Vec3::new(0.012, 0.6, 0.03),
            );
        }
        dark.block(
            Vec3::new(0.0, 0.22, side * 0.83),
            Vec3::new(2.0, 0.08, 0.07),
        );
        for x in [-1.32, 1.36] {
            dark.rod(
                Vec3::new(x, 0.39, side * 0.6),
                Vec3::new(x, 0.39, side * 0.874),
                (0.385, 0.385),
                28,
            );
        }
    }
    dark.block(Vec3::new(2.2, 0.45, 0.0), Vec3::new(0.12, 0.17, 1.0));
    dark.block(Vec3::new(-2.2, 0.38, 0.0), Vec3::new(0.12, 0.12, 1.2));
    let (mut head, mut tail_lamps, mut plates) = <(Builder, Builder, Builder)>::default();
    for side in [-1.0, 1.0] {
        let (y, z) = (profile.lamp_y, side * 0.56);
        head.block(Vec3::new(2.12, y - 0.04, z), Vec3::new(0.16, 0.1, 0.28));
        tail_lamps.block(Vec3::new(-2.2, y + 0.08, z), Vec3::new(0.1, 0.13, 0.3));
    }
    plates.block(Vec3::new(2.265, 0.44, 0.0), Vec3::new(0.01, 0.165, 0.33));
    plates.block(Vec3::new(-2.265, 0.6, 0.0), Vec3::new(0.01, 0.165, 0.33));
    let mut parts = vec![
        body.part(gloss(paint)),
        glass.part(gloss(GLASS)),
        trim.part(gloss(paint)),
        dark.part(matt(DARK)),
        head.part(lamp([235, 238, 230])),
        tail_lamps.part(lamp([170, 16, 16])),
        plates.part(matt([225, 228, 222])),
    ];
    if taxi {
        let mut sign = Builder::default();
        sign.block(Vec3::new(-0.1, 1.67, 0.0), Vec3::new(0.16, 0.13, 0.42));
        parts.push(sign.part(lamp([250, 200, 60])));
    }
    parts.extend(wheels(&[(1.36, 0.865), (-1.32, 0.865)], 0.32, 0.2));
    parts
}

/// A 7.5 m box truck.
fn truck(cab_paint: [u8; 3]) -> Vec<Part> {
    let mut cab = Builder::default();
    let rings: Vec<_> = (0..=10)
        .map(|k| {
            let x = 1.95 + 1.8 * f64::from(k) / 10.0;
            let high = knots(x, &[(1.95, 2.35), (3.0, 2.32), (3.45, 2.1), (3.75, 1.35)]);
            section(x, (0.45, high), (1.08, 0.98), 0.25)
        })
        .collect();
    cab.loft(&rings, true);
    let mut glass = Builder::default();
    glass.flat(
        &[
            Vec3::new(3.735, 1.42, -0.92),
            Vec3::new(3.735, 1.42, 0.92),
            Vec3::new(3.47, 2.12, 0.86),
            Vec3::new(3.47, 2.12, -0.86),
        ],
        Vec3::new(0.93, 0.35, 0.0),
    );
    let mut cargo = Builder::default();
    cargo.block(Vec3::new(-0.95, 1.97, 0.0), Vec3::new(5.6, 2.06, 2.26));
    let (mut dark, mut rails) = <(Builder, Builder)>::default();
    for side in [-1.0, 1.0] {
        glass.block(
            Vec3::new(2.8, 1.72, side * 1.0),
            Vec3::new(0.85, 0.56, 0.08),
        );
        dark.block(
            Vec3::new(3.45, 1.75, side * 1.2),
            Vec3::new(0.1, 0.42, 0.16),
        );
        dark.block(
            Vec3::new(-0.5, 0.62, side * 0.98),
            Vec3::new(2.2, 0.35, 0.08),
        );
        for y in [0.97, 2.98] {
            rails.block(
                Vec3::new(-0.95, y, side * 1.13),
                Vec3::new(5.64, 0.07, 0.05),
            );
        }
        for x in [-3.74, 1.84] {
            rails.block(Vec3::new(x, 1.97, side * 1.12), Vec3::new(0.06, 2.06, 0.06));
        }
    }
    rails.block(Vec3::new(-3.76, 1.97, 0.0), Vec3::new(0.02, 2.0, 0.03));
    dark.block(Vec3::new(-0.9, 0.78, 0.0), Vec3::new(5.5, 0.24, 0.9));
    dark.block(Vec3::new(3.74, 0.55, 0.0), Vec3::new(0.12, 0.24, 2.0));
    dark.block(Vec3::new(3.735, 1.1, 0.0), Vec3::new(0.05, 0.2, 1.2));
    let (mut head, mut tail) = <(Builder, Builder)>::default();
    for side in [-1.0, 1.0] {
        head.block(
            Vec3::new(3.77, 0.82, side * 0.82),
            Vec3::new(0.06, 0.16, 0.28),
        );
        tail.block(
            Vec3::new(-3.77, 0.75, side * 0.85),
            Vec3::new(0.05, 0.13, 0.36),
        );
    }
    let mut parts = vec![
        cab.part(gloss(cab_paint)),
        glass.part(gloss(GLASS)),
        cargo.part(matt([222, 224, 226])),
        rails.part(gloss(CHROME)),
        dark.part(matt(DARK)),
        head.part(lamp([235, 238, 230])),
        tail.part(lamp([170, 16, 16])),
    ];
    parts.extend(wheels(&[(2.75, 1.08), (-2.2, 1.08)], 0.42, 0.28));
    parts
}

/// An 11 m city bus.
fn bus(paint: [u8; 3], stripe: [u8; 3]) -> Vec<Part> {
    let shell = |low: f64, high: f64, grow: f64| {
        let mut b = Builder::default();
        let rings: Vec<_> = [-5.5, -5.42, -5.2, 0.0, 5.2, 5.42, 5.5]
            .iter()
            .map(|&x: &f64| {
                let w = knots(x.abs(), &[(5.2, 1.22), (5.42, 1.16), (5.5, 1.06)]) + grow;
                // Grown at the ends too, or the stripe's would flicker.
                section(x + grow * x.signum(), (low, high), (w, w - 0.02), 0.16)
            })
            .collect();
        b.loft(&rings, true);
        b
    };
    let (mut glass, mut dark, mut frames) = <(Builder, Builder, Builder)>::default();
    for side in [-1.0, 1.0] {
        glass.block(
            Vec3::new(-0.2, 2.03, side * 1.215),
            Vec3::new(9.9, 0.86, 0.05),
        );
        for k in 0..8 {
            let x = -4.4 + 1.25 * f64::from(k);
            frames.block(Vec3::new(x, 2.03, side * 1.22), Vec3::new(0.07, 0.9, 0.06));
        }
        dark.block(
            Vec3::new(5.35, 2.2, side * 1.36),
            Vec3::new(0.12, 0.4, 0.18),
        );
        for x in [-2.9, 3.0] {
            dark.rod(
                Vec3::new(x, 0.56, side * 0.9),
                Vec3::new(x, 0.56, side * 1.226),
                (0.56, 0.56),
                28,
            );
        }
    }
    // Two doors on the kerb side: traffic keeps left, so the bus's left.
    for x in [4.35, 0.05] {
        glass.block(Vec3::new(x, 1.45, -1.225), Vec3::new(1.05, 2.0, 0.05));
        frames.block(Vec3::new(x, 1.45, -1.235), Vec3::new(0.05, 2.0, 0.05));
    }
    glass.block(Vec3::new(5.47, 1.95, 0.0), Vec3::new(0.09, 1.25, 2.1));
    glass.block(Vec3::new(-5.47, 2.1, 0.0), Vec3::new(0.09, 0.8, 1.9));
    let (mut sign, mut head, mut tail, mut roof) =
        <(Builder, Builder, Builder, Builder)>::default();
    sign.block(Vec3::new(5.5, 2.82, 0.0), Vec3::new(0.06, 0.26, 1.5));
    for side in [-1.0, 1.0] {
        head.block(
            Vec3::new(5.5, 0.72, side * 0.85),
            Vec3::new(0.05, 0.16, 0.36),
        );
        tail.block(
            Vec3::new(-5.5, 1.0, side * 0.95),
            Vec3::new(0.05, 0.4, 0.14),
        );
    }
    roof.block(Vec3::new(-1.0, 3.13, 0.0), Vec3::new(2.6, 0.18, 1.6));
    let mut parts = vec![
        shell(0.3, 3.06, 0.0).part(gloss(paint)),
        shell(0.86, 1.22, 0.008).part(gloss(stripe)),
        glass.part(gloss(GLASS)),
        frames.part(matt(DARK)),
        dark.part(matt(DARK)),
        roof.part(matt([205, 208, 210])),
        sign.part(lamp([255, 150, 30])),
        head.part(lamp([235, 238, 230])),
        tail.part(lamp([170, 16, 16])),
    ];
    parts.extend(wheels(&[(3.0, 1.235), (-2.9, 1.235)], 0.48, 0.3));
    parts
}

/// The robot: a four-wheeled delivery rover with its LiDAR and the two
/// antennas where the simulation has them.
fn rover() -> Vec<Part> {
    let mut hull = Builder::default();
    let rings: Vec<_> = (0..=16)
        .map(|k| {
            let x = -0.44 + 0.88 * f64::from(k) / 16.0;
            let high = knots(
                x,
                &[(-0.44, 0.38), (-0.38, 0.46), (0.3, 0.46), (0.44, 0.32)],
            );
            let w = knots(x.abs(), &[(0.36, 0.215), (0.44, 0.17)]);
            section(x, (0.13, high), (w, w - 0.02), 0.3)
        })
        .collect();
    hull.loft(&rings, true);
    let (mut dark, mut steel, mut band) = <(Builder, Builder, Builder)>::default();
    dark.block(Vec3::new(0.0, 0.2, 0.0), Vec3::new(0.7, 0.08, 0.45));
    // The LiDAR on its mast.
    let up = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    steel.rod(
        up(0.0, 0.45, 0.0),
        up(0.0, SENSOR_HEIGHT_M - 0.04, 0.0),
        (0.03, 0.03),
        12,
    );
    dark.rod(
        up(0.0, SENSOR_HEIGHT_M - 0.05, 0.0),
        up(0.0, SENSOR_HEIGHT_M + 0.05, 0.0),
        (0.055, 0.055),
        24,
    );
    band.rod(
        up(0.0, SENSOR_HEIGHT_M - 0.012, 0.0),
        up(0.0, SENSOR_HEIGHT_M + 0.012, 0.0),
        (0.057, 0.057),
        24,
    );
    let mut domes = Builder::default();
    for lever in LEVER_ARMS_M {
        let (x, z) = (lever.x, -lever.y);
        steel.rod(up(x, 0.4, z), up(x, 0.8, z), (0.012, 0.012), 8);
        domes.rod(up(x, 0.8, z), up(x, 0.83, z), (0.075, 0.075), 20);
        domes.rod(up(x, 0.83, z), up(x, 0.865, z), (0.072, 0.03), 20);
    }
    let (mut head, mut tail) = <(Builder, Builder)>::default();
    for side in [-1.0, 1.0] {
        head.block(up(0.435, 0.27, side * 0.1), up(0.02, 0.035, 0.08));
        tail.block(up(-0.44, 0.34, side * 0.11), up(0.02, 0.03, 0.09));
    }
    let mut parts = vec![
        hull.part(gloss([250, 176, 24])),
        dark.part(matt(DARK)),
        steel.part(gloss(CHROME)),
        band.part(lamp([60, 240, 255])),
        domes.part(gloss([238, 240, 242])),
        head.part(lamp([240, 245, 255])),
        tail.part(lamp([230, 30, 30])),
    ];
    parts.extend(wheels(&[(0.28, 0.27), (-0.28, 0.27)], 0.14, 0.09));
    parts
}

/// An open umbrella about its handle's top end, and the shaft down to it.
fn umbrella() -> (Part, Part) {
    let mut canopy = Builder::default();
    // Eight panels, their rims drawn in between the ribs.
    let rings: Vec<Vec<Vec3>> = [(0.02, 0.8), (0.18, 0.775), (0.36, 0.7), (0.5, 0.56)]
        .iter()
        .map(|&(r, y)| {
            (0..32)
                .map(|k| {
                    let a = TAU * f64::from(k) / 32.0;
                    let r = r * (1.0 - 0.07 * (4.0 * a).sin().powi(2));
                    Vec3::new(r * a.cos(), y, r * a.sin())
                })
                .collect()
        })
        .collect();
    canopy.loft(&rings, false);
    // The inside, so that it shows from below too.
    let below: Vec<Vec<Vec3>> = rings
        .iter()
        .map(|ring| ring.iter().map(|v| *v - Vec3::Y * 0.006).collect())
        .collect();
    let first = canopy.normals.len();
    canopy.loft(&below, false);
    for normal in &mut canopy.normals[first..] {
        *normal = -*normal;
    }
    let mut shaft = Builder::default();
    shaft.rod(Vec3::Y * -0.1, Vec3::Y * 0.84, (0.009, 0.007), 6);
    (canopy.part(matt(DARK)), shaft.part(gloss(CHROME)))
}

/// A walk pose at phase `u` in [0, 1): rotations by joint name about the
/// mesh's axes (x to the person's left, y up, z forward), each after its
/// parents'. With an umbrella the right hand holds it up in front.
fn walk_pose(u: f64, umbrella: bool) -> Vec<(&'static str, Quat)> {
    let about_x = |deg: f64| Quat::from_rotation_x(deg.to_radians());
    let about_z = |deg: f64| Quat::from_rotation_z(deg.to_radians());
    let bump = |t: f64, at: f64, width: f64| (-((t - at) / width).powi(2)).exp();
    // From a heel strike at 0: hip and knee flexion and the foot's pitch
    // (toes down positive), degrees.
    let leg = |t: f64| {
        let t = t.rem_euclid(1.0);
        let hip = 3.0 + 18.0 * (TAU * (t + 0.03)).cos();
        let knee = 2.0 + 7.0 * bump(t, 0.14, 0.09) + 50.0 * bump(t, 0.72, 0.12);
        let foot = knots(
            t,
            &[
                (0.0, -16.0),
                (0.1, 0.0),
                (0.4, 2.0),
                (0.6, 38.0),
                (0.72, 34.0),
                (0.88, -4.0),
                (1.0, -16.0),
            ],
        );
        // The foot joint follows the thigh and the shin.
        (hip, knee, foot + hip - knee)
    };
    let (left, right) = (leg(u), leg(u + 0.5));
    let swing = 20.0 * (TAU * u).cos();
    let mut pose = vec![
        ("spine_01", about_x(1.0)),
        ("thigh_l", about_x(-left.0)),
        ("calf_l", about_x(left.1)),
        ("foot_l", about_x(left.2)),
        ("thigh_r", about_x(-right.0)),
        ("calf_r", about_x(right.1)),
        ("foot_r", about_x(right.2)),
        ("upperarm_l", about_x(swing)),
        ("lowerarm_l", about_x(-18.0 + 0.4 * swing)),
    ];
    if umbrella {
        pose.push(("upperarm_r", about_x(-18.0) * about_z(6.0)));
        pose.push(("lowerarm_r", about_x(-98.0)));
    } else {
        pose.push(("upperarm_r", about_x(-swing)));
        pose.push(("lowerarm_r", about_x(-18.0 - 0.4 * swing)));
    }
    pose
}

/// The pose's node-local transforms, from the standing pose's.
fn posed(
    asset: &GltfSceneAsset,
    standing: &[Transform3],
    pose: &[(&str, Quat)],
) -> Vec<Transform3> {
    fn global(
        index: usize,
        asset: &GltfSceneAsset,
        locals: &mut [Transform3],
        done: &mut [Option<Quat>],
        pose: &[(&str, Quat)],
    ) -> Quat {
        if let Some(rotation) = done[index] {
            return rotation;
        }
        let parent = asset.nodes[index]
            .parent_index
            .map_or(Quat::IDENTITY, |k| global(k, asset, locals, done, pose));
        let mut rotation = parent * locals[index].rotation;
        let name = asset.nodes[index].name.as_deref();
        if let Some((_, turn)) = pose.iter().find(|(n, _)| Some(*n) == name) {
            rotation = *turn * rotation;
            locals[index].rotation = parent.inverse() * rotation;
        }
        done[index] = Some(rotation);
        rotation
    }
    let mut locals = standing.to_vec();
    let mut done = vec![None; locals.len()];
    for index in 0..locals.len() {
        global(index, asset, &mut locals, &mut done, pose);
    }
    locals
}

fn node_position(asset: &GltfSceneAsset, locals: &[Transform3], name: &str) -> Option<Vec3> {
    let mut index = asset
        .nodes
        .iter()
        .position(|n| n.name.as_deref() == Some(name))?;
    let mut point = Vec3::ZERO;
    loop {
        point = locals[index].transform_point(point);
        match asset.nodes[index].parent_index {
            Some(parent) => index = parent,
            None => return Some(point),
        }
    }
}

/// Merges the vertices of each `cell`-sized cube and drops the triangles
/// that collapse.
fn coarser(mesh: &TriangleMesh, cell: f32) -> TriangleMesh {
    let mut ids: HashMap<[i32; 3], u32> = HashMap::new();
    let (mut sums, mut out): (Vec<([f32; 8], f32)>, _) = (Vec::new(), empty_mesh());
    let map: Vec<u32> = (0..mesh.positions.len())
        .map(|i| {
            let v = mesh.positions[i];
            let next = sums.len() as u32;
            let id = *ids
                .entry(v.map(|c| (c / cell).floor() as i32))
                .or_insert(next);
            if id == next {
                sums.push(([0.0; 8], 0.0));
            }
            let (n, t) = (mesh.normals[i], mesh.texcoords[i]);
            let all = [v[0], v[1], v[2], n[0], n[1], n[2], t[0], t[1]];
            let slot = &mut sums[id as usize];
            (0..8).for_each(|k| slot.0[k] += all[k]);
            slot.1 += 1.0;
            id
        })
        .collect();
    for (s, count) in sums {
        out.positions.push([0, 1, 2].map(|k| s[k] / count));
        let length = (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]).sqrt().max(1.0e-6);
        out.normals.push([3, 4, 5].map(|k| s[k] / length));
        out.texcoords.push([6, 7].map(|k| s[k] / count));
    }
    for t in mesh.indices.chunks_exact(3) {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| map[i as usize]);
        if a != b && b != c && c != a {
            out.indices.extend([a, b, c]);
        }
    }
    out
}

/// Hair for the bald mesh: the scalp's triangles (chosen in the bind pose),
/// lifted off the skin by up to `thick`, thinner toward the hairline.
fn hair(bind: &TriangleMesh, posed: &TriangleMesh, long: bool, thick: f32) -> TriangleMesh {
    // How far inside the hair a point of the skin is, meters: the hairline
    // runs from the forehead back over the ears to the nape.
    let depth = |v: [f32; 3]| {
        let nape = if long { 1.5 } else { 1.575 };
        let crown = v[1] - 1.688;
        let back = (0.045 - v[2]).min(v[1] - nape);
        // Not the shoulders.
        if v[0].abs() < 0.13 {
            crown.max(back)
        } else {
            -1.0
        }
    };
    let mut out = posed.clone();
    for (i, v) in out.positions.iter_mut().enumerate() {
        let lift = thick * (depth(bind.positions[i]) / 0.03).clamp(0.15, 1.0);
        (0..3).for_each(|k| v[k] += posed.normals[i][k] * lift);
    }
    out.indices = posed
        .indices
        .chunks_exact(3)
        .filter(|t| t.iter().all(|i| depth(bind.positions[*i as usize]) > 0.0))
        .flatten()
        .copied()
        .collect();
    compact(&out)
}

/// The mesh without the vertices no triangle uses.
fn compact(mesh: &TriangleMesh) -> TriangleMesh {
    let mut ids = vec![u32::MAX; mesh.positions.len()];
    let mut out = empty_mesh();
    for &i in &mesh.indices {
        let i = i as usize;
        if ids[i] == u32::MAX {
            ids[i] = out.positions.len() as u32;
            out.positions.push(mesh.positions[i]);
            out.normals.push(mesh.normals[i]);
            out.texcoords.push(mesh.texcoords[i]);
        }
        out.indices.push(ids[i]);
    }
    out
}

/// The mean linear colour of a texture where a mesh uses it.
fn mean_colour(texture: &ImageFrame, mesh: &TriangleMesh) -> [f32; 4] {
    let mut sum = [0.0; 3];
    for [u, v] in &mesh.texcoords {
        let at = |c: f32, size: u32| (c.rem_euclid(1.0) * size as f32) as u32 % size;
        // The renderer's v runs up.
        let (x, y) = (at(*u, texture.width), at(1.0 - v, texture.height));
        let o = ((y * texture.width + x) * 4) as usize;
        let c = linear([0, 1, 2].map(|k| texture.rgba8[o + k]));
        (0..3).for_each(|k| sum[k] += c[k]);
    }
    let n = mesh.texcoords.len().max(1) as f32;
    [sum[0] / n, sum[1] / n, sum[2] / n, 1.0]
}

/// The mesh with every vertex moved out by `by`, so clothes hang looser.
fn loosened(mesh: &TriangleMesh, by: f32) -> TriangleMesh {
    let mut out = mesh.clone();
    for (v, n) in out.positions.iter_mut().zip(&mesh.normals) {
        (0..3).for_each(|k| v[k] += n[k] * by);
    }
    out
}

/// What a person part takes its colour from.
#[derive(Clone, Copy, PartialEq)]
enum Wear {
    Own,
    Skin,
    Top,
    Trousers,
    ShortHair,
    LongHair,
}

/// One walk pose at one level of detail, and where its right hand is.
struct Pose {
    parts: Vec<(Part, Wear)>,
    hand: Vec3,
}

const TOPS: [[u8; 3]; 9] = [
    [38, 42, 54],
    [205, 200, 190],
    [72, 78, 88],
    [120, 36, 40],
    [62, 84, 68],
    [30, 30, 34],
    [150, 124, 92],
    [54, 76, 118],
    [176, 178, 182],
];
const TROUSERS: [[u8; 3]; 5] = [
    [32, 34, 42],
    [58, 64, 84],
    [92, 84, 72],
    [24, 24, 28],
    [110, 112, 116],
];
const HAIR: [[u8; 3]; 5] = [
    [22, 20, 20],
    [34, 26, 22],
    [18, 18, 20],
    [62, 44, 32],
    [120, 118, 116],
];
/// Clear plastic is the usual umbrella in Tokyo; it is drawn whitish.
const CANOPIES: [[u8; 3]; 7] = [
    [222, 230, 236],
    [30, 34, 48],
    [222, 230, 236],
    [34, 34, 36],
    [150, 40, 52],
    [222, 230, 236],
    [70, 104, 140],
];
const PAINTS: [[u8; 3]; 6] = [
    [232, 234, 236],
    [28, 30, 34],
    [150, 154, 160],
    [120, 22, 28],
    [30, 52, 96],
    [198, 202, 206],
];

/// Each person's gait: where they were, which way they face, how far into
/// the walk cycle they are, and whether they walk.
#[derive(Clone, Copy)]
struct Gait {
    at: (f64, f64),
    yaw: f64,
    phase: f64,
    walking: bool,
}

/// Every model, and the people's gaits from frame to frame.
pub(crate) struct Figures {
    /// By level of detail, umbrella or not, and pose; the last is standing.
    people: Vec<[Vec<Pose>; 2]>,
    canopy: Part,
    shaft: Part,
    cars: Vec<Vec<Part>>,
    trucks: Vec<Vec<Part>>,
    buses: Vec<Vec<Part>>,
    rover: Vec<Part>,
    gaits: Vec<Gait>,
}

impl Figures {
    pub(crate) fn new() -> Result<Self, Box<dyn std::error::Error>> {
        let (canopy, shaft) = umbrella();
        let mut cars: Vec<Vec<Part>> = PAINTS.iter().map(|c| car(&SEDAN, *c, false)).collect();
        cars.extend(PAINTS[..3].iter().map(|c| car(&TALL_CAR, *c, false)));
        // Tokyo's taxis are deep indigo.
        cars.push(car(&TALL_CAR, [22, 26, 52], true));
        cars.push(car(&TALL_CAR, [22, 26, 52], true));
        Ok(Self {
            people: people()?,
            canopy,
            shaft,
            cars,
            trucks: [[58, 96, 150], [230, 232, 234]].map(truck).to_vec(),
            buses: vec![
                bus([228, 232, 226], [44, 128, 78]),
                bus([236, 228, 214], [176, 40, 44]),
            ],
            rover: rover(),
            gaits: Vec::new(),
        })
    }

    pub(crate) fn push_rover(&self, batch: &mut Batch, at: Vec3, yaw_rad: f64) {
        let transform = placed(at, yaw_rad, 1.0);
        for part in &self.rover {
            batch.add(part, transform, None);
        }
    }

    pub(crate) fn push_vehicle(&self, batch: &mut Batch, v: &VehicleBox) {
        let models = if v.half.0 > 5.0 {
            &self.buses
        } else if v.half.0 > 3.0 {
            &self.trucks
        } else {
            &self.cars
        };
        let at = crate::render::p(v.center.0, v.center.1, v.ground_m);
        let transform = placed(at, v.yaw_rad, 1.0);
        let model = &models[v.id * 7 % models.len()];
        for part in model {
            batch.add(part, transform, None);
        }
    }

    /// Moves everyone's gait on to where they are now.
    pub(crate) fn walk(&mut self, people: &[(f64, f64)]) {
        if self.gaits.len() != people.len() {
            self.gaits = people
                .iter()
                .enumerate()
                .map(|(i, &at)| Gait {
                    at,
                    yaw: i as f64 * 2.4,
                    phase: (i as f64 * 0.618).fract(),
                    walking: false,
                })
                .collect();
            return;
        }
        for (gait, &at) in self.gaits.iter_mut().zip(people) {
            let (dx, dy) = (at.0 - gait.at.0, at.1 - gait.at.1);
            let moved = dx.hypot(dy);
            gait.walking = moved > 0.02;
            if gait.walking {
                let mut turn = dy.atan2(dx) - gait.yaw;
                turn = (turn + PI).rem_euclid(TAU) - PI;
                gait.yaw += turn * if turn.abs() > 2.0 { 1.0 } else { 0.5 };
                gait.phase = (gait.phase + moved / STRIDE_M).fract();
            }
            gait.at = at;
        }
    }

    /// Person `i`, whose feet are at `at`, seen from `eye`.
    pub(crate) fn push_person(&self, batch: &mut Batch, i: usize, at: Vec3, eye: Vec3, rain: bool) {
        let gait = self.gaits[i];
        let distance = (at - eye).length();
        let level = usize::from(distance > NEAR_M) + usize::from(distance > MIDDLE_M);
        let umbrella = rain && !i.is_multiple_of(NO_UMBRELLA_EVERY);
        let poses = &self.people[level][usize::from(umbrella)];
        let pose = &poses[if gait.walking {
            (gait.phase * WALK_POSES as f64) as usize % WALK_POSES
        } else {
            WALK_POSES
        }];
        let scale = 0.9 + 0.13 * (i as f64 * 0.7548).fract();
        // The mesh faces +z; the figures face +x.
        let mut transform = placed(at, gait.yaw, scale);
        transform.rotation *= Quat::from_rotation_y(FRAC_PI_2);
        for (part, wear) in &pose.parts {
            let other = if i.is_multiple_of(2) {
                Wear::LongHair
            } else {
                Wear::ShortHair
            };
            if *wear == other {
                continue;
            }
            let colour = match wear {
                Wear::Own => None,
                // The texture is tanned.
                Wear::Skin => {
                    let c = part.material.base_color_rgba;
                    Some([c[0] * 1.35, c[1] * 1.45, c[2] * 1.55, 1.0])
                }
                Wear::ShortHair | Wear::LongHair => Some(linear(HAIR[i * 3 % HAIR.len()])),
                Wear::Top => Some(linear(TOPS[i * 5 % TOPS.len()])),
                Wear::Trousers => Some(linear(TROUSERS[i * 3 % TROUSERS.len()])),
            };
            batch.add(part, transform, colour);
        }
        if umbrella {
            let mut held = placed(transform.transform_point(pose.hand), gait.yaw, 1.0);
            held.rotation *= Quat::from_rotation_z(-0.1);
            batch.add(&self.shaft, held, None);
            let colour = linear(CANOPIES[i * 3 % CANOPIES.len()]);
            batch.add(&self.canopy, held, Some(colour));
        }
    }
}

fn placed(at: Vec3, yaw_rad: f64, scale: f64) -> Transform3 {
    Transform3 {
        translation: at,
        rotation: Quat::from_rotation_y(yaw_rad),
        scale: Vec3::splat(scale),
    }
}

/// Every walk pose, with and without an umbrella, in three levels of detail.
fn people() -> Result<Vec<[Vec<Pose>; 2]>, Box<dyn std::error::Error>> {
    let asset = load_gltf_scene(Path::new(HUMAN_GLB))?;
    // A clip's first frame is a relaxed standing pose.
    let standing = asset
        .animations
        .first()
        .ok_or("the human mesh has no animation")?
        .sample_node_transforms(&asset.nodes, 0.0);
    let mut looks: Vec<(Option<Arc<ImageFrame>>, PbrMaterial, Wear)> = asset
        .parts
        .iter()
        .enumerate()
        .map(|(k, part)| {
            let render = &part.render_part;
            let wear = match k {
                0 => Wear::Skin,
                1 => Wear::Top,
                2 => Wear::Trousers,
                _ => Wear::Own,
            };
            // Clothes are dyed by the material alone.
            let texture = render
                .base_color_texture
                .as_ref()
                .filter(|_| matches!(wear, Wear::Own | Wear::Skin))
                .map(|t| Arc::new(t.clone()));
            let mut material = render.material.clone();
            if let Some(colour) = render.base_color_rgba {
                material.base_color_rgba = colour;
            }
            (texture, material, wear)
        })
        .collect();
    for wear in [Wear::ShortHair, Wear::LongHair] {
        looks.push((None, PbrMaterial::new([1.0; 4], 0.55, 0.0, [0.0; 3]), wear));
    }
    let scalp = asset.sample_bind_pose(0)?;
    let mut levels: Vec<[Vec<Pose>; 2]> = (0..3).map(|_| Default::default()).collect();
    for umbrella in [false, true] {
        for k in 0..=WALK_POSES {
            let mut turns = walk_pose(k as f64 / WALK_POSES as f64, umbrella);
            if k == WALK_POSES {
                turns.retain(|(name, _)| umbrella && name.ends_with("arm_r"));
            }
            let locals = posed(&asset, &standing, &turns);
            let mut meshes = (0..asset.parts.len())
                .map(|part| asset.sample_part_with_node_transforms(part, &locals))
                .collect::<Result<Vec<_>, _>>()?;
            // The lowest foot stands on the ground.
            let low = meshes
                .iter()
                .flat_map(|m| m.positions.iter().map(|v| v[1]))
                .fold(f32::INFINITY, f32::min);
            for v in meshes.iter_mut().flat_map(|m| &mut m.positions) {
                v[1] -= low;
            }
            meshes[1] = loosened(&meshes[1], 0.016);
            meshes[2] = loosened(&meshes[2], 0.014);
            meshes.push(hair(&scalp, &meshes[0], false, 0.014));
            meshes.push(hair(&scalp, &meshes[0], true, 0.024));
            let hand = node_position(&asset, &locals, "hand_r").ok_or("no hand_r joint")?
                - Vec3::Y * f64::from(low);
            for (level, out) in levels.iter_mut().enumerate() {
                let parts = meshes
                    .iter()
                    .zip(&looks)
                    // The eyes and soles do not show from afar.
                    .enumerate()
                    .filter(|(k, _)| level == 0 || !(4..asset.parts.len()).contains(k))
                    .map(|(_, (mesh, (texture, material, wear)))| {
                        let mesh = match level {
                            0 => mesh.clone(),
                            _ => coarser(mesh, COARSE_CELL_M[level - 1]),
                        };
                        let mut part = Part {
                            mesh: Arc::new(mesh),
                            texture: texture.clone(),
                            material: material.clone(),
                        };
                        // From afar a texture's mean colour does.
                        if let Some(texture) = part.texture.take_if(|_| level > 0) {
                            part.material.base_color_rgba = mean_colour(&texture, &part.mesh);
                        }
                        (part, *wear)
                    })
                    .collect();
                out[usize::from(umbrella)].push(Pose { parts, hand });
            }
        }
    }
    Ok(levels)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn size(parts: &[Part]) -> (Vec3, Vec3) {
        let (mut lo, mut hi) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        for part in parts {
            assert_eq!(part.mesh.positions.len(), part.mesh.normals.len());
            for v in &part.mesh.positions {
                let v = Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2]));
                (lo, hi) = (lo.min(v), hi.max(v));
            }
        }
        (lo, hi)
    }

    #[test]
    fn vehicles_stand_on_the_ground_and_fill_their_boxes() {
        for (parts, length, width, height) in [
            (car(&SEDAN, [0; 3], false), 4.5, 1.8, 1.5),
            (car(&TALL_CAR, [0; 3], false), 4.5, 1.8, 1.6),
            (truck([0; 3]), 7.5, 2.3, 3.0),
            (bus([0; 3], [0; 3]), 11.0, 2.5, 3.2),
        ] {
            let (lo, hi) = size(&parts);
            let d = hi - lo;
            assert!(lo.y.abs() < 0.01, "{lo:?}");
            assert!((d.x - length).abs() < 0.15, "length {}", d.x);
            // The mirrors stand out.
            assert!((d.z - width).abs() < 0.45, "width {}", d.z);
            assert!((d.y - height).abs() < 0.1, "height {}", d.y);
        }
    }

    #[test]
    fn walkers_keep_a_foot_on_the_ground_and_coarse_ones_are_lighter() {
        let levels = people().expect("the human mesh");
        let triangles = |pose: &Pose| -> usize {
            pose.parts
                .iter()
                .map(|(p, _)| p.mesh.indices.len() / 3)
                .sum()
        };
        for pose in &levels[0][0] {
            let parts: Vec<Part> = pose.parts.iter().map(|(p, _)| p.clone()).collect();
            let (lo, hi) = size(&parts);
            assert!(
                lo.y.abs() < 1.0e-5 && (1.6..1.8).contains(&hi.y),
                "{lo:?} {hi:?}"
            );
        }
        let [near, middle, far] = [0, 1, 2].map(|l| triangles(&levels[l][1][0]));
        assert!(
            near > 3 * middle && middle > 2 * far,
            "{near} {middle} {far}"
        );
    }

    #[test]
    fn a_walker_faces_where_it_goes() {
        let mut figures = Figures::new().expect("figures");
        for k in 0..6 {
            figures.walk(&[(0.0, f64::from(k) * 0.3)]);
        }
        let gait = figures.gaits[0];
        assert!(
            gait.walking && (gait.yaw.sin() - 1.0).abs() < 0.02,
            "{}",
            gait.yaw
        );
        figures.walk(&[(0.0, 1.5)]);
        assert!(!figures.gaits[0].walking);
    }
}
