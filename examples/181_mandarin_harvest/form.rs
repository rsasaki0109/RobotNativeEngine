//! Meshes put together from tubes, boxes and the like.

use rne_core::DeterministicRng;
use rne_math::Vec3;
use rne_render::TriangleMesh;
use std::f64::consts::{PI, TAU};

/// Chance with a few shorthands.
#[derive(Clone, Debug)]
pub(crate) struct Chance(DeterministicRng);

impl Chance {
    pub(crate) fn new(seed: u64, what: u64) -> Self {
        Self(DeterministicRng::from_state(
            seed.wrapping_mul(0x9E37_79B9).wrapping_add(what << 40),
        ))
    }

    pub(crate) fn within(&mut self, low: f64, high: f64) -> f64 {
        self.0.uniform_f64(low, high)
    }

    pub(crate) fn is(&mut self, share: f64) -> bool {
        self.within(0.0, 1.0) < share
    }

    pub(crate) fn one_of(&mut self, count: usize) -> usize {
        self.0.uniform_usize(count)
    }

    /// A direction, all alike.
    pub(crate) fn direction(&mut self) -> Vec3 {
        let (y, turn) = (self.within(-1.0, 1.0), self.within(0.0, TAU));
        let r = (1.0 - y * y).sqrt();
        Vec3::new(r * turn.cos(), y, r * turn.sin())
    }
}

/// Triangles in the making.
#[derive(Clone, Debug, Default)]
pub(crate) struct Form {
    mesh: Option<TriangleMesh>,
}

fn f32s(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

impl Form {
    fn mesh(&mut self) -> &mut TriangleMesh {
        self.mesh.get_or_insert_with(|| TriangleMesh {
            positions: Vec::new(),
            normals: Vec::new(),
            texcoords: Vec::new(),
            indices: Vec::new(),
            skinning: None,
        })
    }

    pub(crate) fn finish(mut self) -> TriangleMesh {
        self.mesh();
        self.mesh.take().unwrap_or_else(|| unreachable!())
    }

    /// Adds another mesh, moved.
    pub(crate) fn take_in(&mut self, other: &TriangleMesh, by: Vec3) {
        let first = self.mesh().positions.len() as u32;
        let by = f32s(by);
        let moved = |p: &[f32; 3]| [p[0] + by[0], p[1] + by[1], p[2] + by[2]];
        let mesh = self.mesh();
        mesh.positions.extend(other.positions.iter().map(moved));
        mesh.normals.extend(&other.normals);
        mesh.texcoords.extend(&other.texcoords);
        mesh.indices.extend(other.indices.iter().map(|i| i + first));
    }

    fn point(&mut self, at: Vec3, normal: Vec3, uv: [f64; 2]) -> u32 {
        let mesh = self.mesh();
        mesh.positions.push(f32s(at));
        mesh.normals.push(f32s(normal));
        mesh.texcoords.push([uv[0] as f32, uv[1] as f32]);
        mesh.positions.len() as u32 - 1
    }

    /// A net of `rows` by `columns` points: `at` gives place, normal and uv.
    pub(crate) fn net(
        &mut self,
        rows: usize,
        columns: usize,
        mut at: impl FnMut(usize, usize) -> (Vec3, Vec3, [f64; 2]),
    ) {
        let first = self.mesh().positions.len() as u32;
        for row in 0..rows {
            for column in 0..columns {
                let (place, normal, uv) = at(row, column);
                self.point(place, normal, uv);
            }
        }
        let wide = columns as u32;
        for row in 0..rows as u32 - 1 {
            for column in 0..wide - 1 {
                let a = first + row * wide + column;
                self.mesh()
                    .indices
                    .extend([a, a + 1, a + wide, a + 1, a + wide + 1, a + wide]);
            }
        }
    }

    /// A flat face with corners in order.
    pub(crate) fn face(&mut self, corners: &[Vec3]) {
        let normal = (corners[1] - corners[0])
            .cross(corners[2] - corners[0])
            .normalize_or_zero();
        let first = self.mesh().positions.len() as u32;
        for corner in corners {
            self.point(*corner, normal, [corner.x * 4.0, corner.z * 4.0]);
        }
        for k in 1..corners.len() as u32 - 1 {
            self.mesh()
                .indices
                .extend([first, first + k, first + k + 1]);
        }
    }

    /// A plate: this outline, and the same moved by `thick`.
    pub(crate) fn plate(&mut self, outline: &[Vec3], thick: Vec3) {
        let other: Vec<Vec3> = outline.iter().map(|p| *p + thick).collect();
        let back: Vec<Vec3> = other.iter().rev().copied().collect();
        self.face(outline);
        self.face(&back);
        for k in 0..outline.len() {
            let next = (k + 1) % outline.len();
            self.face(&[outline[k], other[k], other[next], outline[next]]);
        }
    }

    /// A box between two corners.
    pub(crate) fn block(&mut self, low: Vec3, high: Vec3) {
        let at = |x: f64, z: f64| Vec3::new(x, low.y, z);
        self.plate(
            &[
                at(low.x, low.z),
                at(high.x, low.z),
                at(high.x, high.z),
                at(low.x, high.z),
            ],
            Vec3::Y * (high.y - low.y),
        );
    }

    /// A tube through these points, each with its radius.
    pub(crate) fn tube(&mut self, points: &[(Vec3, f64)], sides: usize) {
        let mut side = (points[1].0 - points[0].0)
            .normalize_or(Vec3::Y)
            .any_orthonormal_vector();
        let mut rings = Vec::with_capacity(points.len());
        let mut long = 0.0;
        for k in 0..points.len() {
            let before = points[k.saturating_sub(1)].0;
            let along = (points[(k + 1).min(points.len() - 1)].0 - before).normalize_or_zero();
            side = (side - along * along.dot(side)).normalize_or_zero();
            long += (points[k].0 - before).length();
            rings.push((side, along.cross(side), long));
        }
        self.net(points.len(), sides + 1, |row, column| {
            let turn = TAU * column as f64 / sides as f64;
            let (a, b, long) = rings[row];
            let normal = a * turn.cos() + b * turn.sin();
            let (middle, radius) = points[row];
            let uv = [column as f64 / sides as f64, long * 8.0];
            (middle + normal * radius, normal, uv)
        });
    }

    /// A ball whose radius `far` gives by direction; its poles are up and down.
    pub(crate) fn ball(&mut self, rows: usize, far: impl Fn(Vec3) -> f64) {
        let columns = rows * 2;
        let place = |down: f64, turn: f64| {
            let n = Vec3::new(down.sin() * turn.cos(), down.cos(), down.sin() * turn.sin());
            n * far(n)
        };
        self.net(rows + 1, columns + 1, |row, column| {
            let down = (PI * row as f64 / rows as f64).clamp(0.01, PI - 0.01);
            let turn = TAU * column as f64 / columns as f64;
            let here = place(down, turn);
            let step = 1.0e-3;
            let normal = (place(down, turn + step) - here).cross(place(down + step, turn) - here);
            let uv = [turn / TAU, 1.0 - down / PI];
            (here, normal.normalize_or_zero(), uv)
        });
    }
}
