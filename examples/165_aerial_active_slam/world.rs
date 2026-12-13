//! The apartment the drone explores: the `ReplicaCAD` stage (`RNE_MESH_SCENE`,
//! as in example 164) as a render scene, and as ground truth for scoring:
//! its surface voxelized, a fine occupancy grid for collisions, and the part
//! of the surface the drone's camera could see from anywhere it can fly.

use crate::map3d::{distance_field, CameraModel, Lattice, CLEARANCE_VOXELS, RANGE_M, VOXEL_M};
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{load_mesh_parts, RenderScene, RenderSceneItem, VisualShape};
use std::path::Path;

/// Added to the apartment's coordinates (x, z), as in examples 113 and 164.
const APARTMENT_OFFSET: (f64, f64) = (-5.04, -5.20);
/// The apartment's floor plan bounds (x, z) after the offset.
const BOUNDS: (f64, f64, f64, f64) = (-9.0, 1.0, -11.0, 4.0);
/// The map's top: the drone flies below the ceiling's lights and beams.
pub(crate) const TOP_M: f64 = 2.4;
/// Triangle sample spacing, and the collision grid's cell.
const SAMPLE_M: f64 = 0.03;
const FINE_M: f64 = 0.05;

pub(crate) struct Apartment {
    pub(crate) render: RenderScene,
    pub(crate) lattice: Lattice,
    /// Voxels the stage's surface passes through.
    surface: Vec<bool>,
    /// Collision grid.
    fine: Vec<bool>,
    fine_n: (usize, usize, usize),
}

impl Apartment {
    pub(crate) fn load() -> Self {
        let path = std::env::var("RNE_MESH_SCENE")
            .expect("set RNE_MESH_SCENE to the ReplicaCAD stage .glb (see example 164)");
        let parts = load_mesh_parts(Path::new(&path)).expect("load RNE_MESH_SCENE");
        let lattice = Lattice::new(
            Vec3::new(BOUNDS.0, -0.5 * VOXEL_M, BOUNDS.2),
            Vec3::new(BOUNDS.1, TOP_M, BOUNDS.3),
        );
        let fine_n = (
            ((BOUNDS.1 - BOUNDS.0) / FINE_M).ceil() as usize,
            ((TOP_M + 0.5) / FINE_M).ceil() as usize,
            ((BOUNDS.3 - BOUNDS.2) / FINE_M).ceil() as usize,
        );
        let mut surface = vec![false; lattice.len()];
        let mut fine = vec![false; fine_n.0 * fine_n.1 * fine_n.2];
        let offset = Vec3::new(APARTMENT_OFFSET.0, 0.0, APARTMENT_OFFSET.1);
        let mut render = RenderScene::new();
        for mut part in parts {
            let p = &part.mesh.positions;
            for tri in part.mesh.indices.chunks_exact(3) {
                let [a, b, c] = [0, 1, 2].map(|k| {
                    let v = p[tri[k] as usize];
                    Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2])) + offset
                });
                let n = (((b - a).length().max((c - a).length())) / SAMPLE_M)
                    .ceil()
                    .max(1.0) as usize;
                for i in 0..=n {
                    for j in 0..=(n - i) {
                        let q =
                            a + (b - a) * (i as f64 / n as f64) + (c - a) * (j as f64 / n as f64);
                        if let Some(v) = lattice.index(q) {
                            surface[v] = true;
                        }
                        if let Some(f) = fine_index(fine_n, q) {
                            fine[f] = true;
                        }
                    }
                }
            }
            // ReplicaCAD's textures run v the other way (113's RNE_MESH_FLIP_V).
            for uv in &mut part.mesh.texcoords {
                uv[1] = 1.0 - uv[1];
            }
            render.items.push(RenderSceneItem {
                transform: Transform3::from_translation_rotation(offset, Quat::IDENTITY),
                shape: VisualShape::DynamicMesh,
                color_rgba: part.base_color_rgba.unwrap_or([1.0; 4]),
                mesh: Some(std::sync::Arc::new(part.mesh)),
                base_color_texture: part.base_color_texture.map(std::sync::Arc::new),
                material: part.material,
            });
        }
        Self {
            render,
            lattice,
            surface,
            fine,
            fine_n,
        }
    }

    /// Whether a sphere of `radius` at `centre` touches the stage.
    pub(crate) fn collides(&self, centre: Vec3, radius: f64) -> bool {
        let r = (radius / FINE_M).ceil() as i64;
        let Some(c) = fine_coords(self.fine_n, centre) else {
            return true;
        };
        for a in -r..=r {
            for b in -r..=r {
                for d in -r..=r {
                    let (x, y, z) = (c.0 + a, c.1 + b, c.2 + d);
                    if x < 0 || y < 0 || z < 0 {
                        continue;
                    }
                    let (x, y, z) = (x as usize, y as usize, z as usize);
                    if x >= self.fine_n.0 || y >= self.fine_n.1 || z >= self.fine_n.2 {
                        continue;
                    }
                    let cell = Vec3::new(
                        BOUNDS.0 + (x as f64 + 0.5) * FINE_M,
                        -0.5 + (y as f64 + 0.5) * FINE_M,
                        BOUNDS.2 + (z as f64 + 0.5) * FINE_M,
                    );
                    if self.fine[(z * self.fine_n.1 + y) * self.fine_n.0 + x]
                        && (cell - centre).length() < radius
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// The height of the stage's top surface under `at` within `radius`
    /// (highest and lowest), for judging a landing.
    pub(crate) fn support(&self, at: Vec3, radius: f64) -> Option<(f64, f64)> {
        let r = (radius / FINE_M).ceil() as i64;
        let c = fine_coords(self.fine_n, at)?;
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for a in -r..=r {
            for d in -r..=r {
                let (x, z) = (c.0 + a, c.2 + d);
                if x < 0 || z < 0 || x as usize >= self.fine_n.0 || z as usize >= self.fine_n.2 {
                    return None;
                }
                let (x, z) = (x as usize, z as usize);
                let top = (0..=c.1.max(0) as usize)
                    .rev()
                    .find(|&y| self.fine[(z * self.fine_n.1 + y) * self.fine_n.0 + x])?;
                let h = -0.5 + (top as f64 + 1.0) * FINE_M;
                lo = lo.min(h);
                hi = hi.max(h);
            }
        }
        Some((lo, hi))
    }
}

fn fine_coords(n: (usize, usize, usize), p: Vec3) -> Option<(i64, i64, i64)> {
    let c = (
        ((p.x - BOUNDS.0) / FINE_M).floor() as i64,
        ((p.y + 0.5) / FINE_M).floor() as i64,
        ((p.z - BOUNDS.2) / FINE_M).floor() as i64,
    );
    (c.0 >= 0
        && c.1 >= 0
        && c.2 >= 0
        && (c.0 as usize) < n.0
        && (c.1 as usize) < n.1
        && (c.2 as usize) < n.2)
        .then_some(c)
}

fn fine_index(n: (usize, usize, usize), p: Vec3) -> Option<usize> {
    let (x, y, z) = fine_coords(n, p)?;
    Some((z as usize * n.1 + y as usize) * n.0 + x as usize)
}

/// What of the surface the camera can see, and has seen.
pub(crate) struct Coverage {
    lattice: Lattice,
    surface: Vec<bool>,
    observable: Vec<bool>,
    seen: Vec<bool>,
    observable_count: usize,
}

impl Coverage {
    /// The surface voxels the camera sees from some position the drone can
    /// fly to from `start` (true flying space: [`CLEARANCE_VOXELS`] from the
    /// stage), every half metre across, at 0.5-2 m, facing 12 headings.
    pub(crate) fn new(apartment: &Apartment, camera: &CameraModel, start: Vec3) -> Self {
        let l = apartment.lattice;
        let surface = apartment.surface.clone();
        let clearance = distance_field(&l, |v| surface[v]);
        let mut reached = vec![false; l.len()];
        let mut queue = std::collections::VecDeque::new();
        if let Some(s) = l.index(start) {
            reached[s] = true;
            queue.push_back(s);
        }
        while let Some(v) = queue.pop_front() {
            let (i, j, k) = l.coords(v);
            for (a, b, c) in [
                (1, 0, 0),
                (-1, 0, 0),
                (0, 1, 0),
                (0, -1, 0),
                (0, 0, 1),
                (0, 0, -1),
            ] {
                let (x, y, z) = (i as i64 + a, j as i64 + b, k as i64 + c);
                if x < 0
                    || y < 0
                    || z < 0
                    || x as usize >= l.nx
                    || y as usize >= l.ny
                    || z as usize >= l.nz
                {
                    continue;
                }
                let n = l.at(x as usize, y as usize, z as usize);
                if !reached[n] && clearance[n] >= CLEARANCE_VOXELS {
                    reached[n] = true;
                    queue.push_back(n);
                }
            }
        }
        let mut observable = vec![false; l.len()];
        let (w, h) = (f64::from(camera.width), f64::from(camera.height));
        for v in (0..l.len()).filter(|&v| reached[v]) {
            let (i, j, k) = l.coords(v);
            let c = l.centre(v);
            if i % 5 != 0 || k % 5 != 0 || j % 5 != 0 || c.y < 0.45 || c.y > 2.05 {
                continue;
            }
            for yaw_step in 0..12 {
                let (origin, rotation) =
                    camera.pose(c, std::f64::consts::TAU * f64::from(yaw_step) / 12.0);
                for a in 0..32 {
                    for b in 0..24 {
                        let u = (f64::from(a) + 0.5) / 32.0 * w - 0.5 * w;
                        let v = (f64::from(b) + 0.5) / 24.0 * h - 0.5 * h;
                        let dir = (rotation
                            * Vec3::new(u / camera.focal_px, v / camera.focal_px, 1.0))
                        .normalize();
                        l.walk(origin, dir, 0.0, RANGE_M, |x| {
                            if surface[x] {
                                observable[x] = true;
                                return false;
                            }
                            true
                        });
                    }
                }
            }
        }
        let observable_count = observable.iter().filter(|&&o| o).count();
        Self {
            lattice: l,
            seen: vec![false; l.len()],
            surface,
            observable,
            observable_count,
        }
    }

    /// Marks the surface voxels the depth image's points (placed with the
    /// true pose) land in.
    pub(crate) fn see(&mut self, points: &[Vec3]) {
        let near = [
            Vec3::ZERO,
            Vec3::X,
            -Vec3::X,
            Vec3::Y,
            -Vec3::Y,
            Vec3::Z,
            -Vec3::Z,
        ];
        for &p in points {
            for d in near {
                if let Some(v) = self
                    .lattice
                    .index(p + d * (0.5 * VOXEL_M))
                    .filter(|&v| self.surface[v])
                {
                    self.seen[v] = true;
                    break;
                }
            }
        }
    }

    /// Share of the observable surface seen.
    pub(crate) fn fraction(&self) -> f64 {
        let seen = self
            .seen
            .iter()
            .zip(&self.observable)
            .filter(|(s, o)| **s && **o)
            .count();
        seen as f64 / self.observable_count.max(1) as f64
    }

    pub(crate) const fn observable_count(&self) -> usize {
        self.observable_count
    }
}
