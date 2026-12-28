//! The place the drone explores, as a render scene and as ground truth for
//! scoring: its surface voxelized, a fine occupancy grid for collisions, and
//! the part of the surface the drone's camera could see from anywhere it can
//! fly. The `ReplicaCAD` apartment (`RNE_MESH_SCENE`, as in example 164), or
//! a PLATEAU city block ([`crate::city`]).

use crate::map3d::{distance_field, largest_region, CameraModel, Lattice};
use crate::scale::scale;
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{load_mesh_parts, RenderScene, RenderSceneItem, VisualShape};
use std::path::Path;

/// Added to the apartment's coordinates (x, z), as in examples 113 and 164.
const APARTMENT_OFFSET: (f64, f64) = (-5.04, -5.20);
/// The apartment's floor plan bounds (x, z) after the offset.
const BOUNDS: (f64, f64, f64, f64) = (-9.0, 1.0, -11.0, 4.0);
/// The apartment map's top: the drone flies below the ceiling's lights and
/// beams.
const TOP_M: f64 = 2.4;

pub(crate) struct Stage {
    pub(crate) render: RenderScene,
    pub(crate) lattice: Lattice,
    /// Voxels the stage's surface passes through.
    surface: Vec<bool>,
    /// That surface.
    triangles: Vec<[Vec3; 3]>,
    /// Collision grid, one bit a cell, from `fine_min`.
    fine: Vec<u64>,
    fine_min: Vec3,
    fine_n: (usize, usize, usize),
    /// Traffic drawn over the stage (not part of its surface).
    pub(crate) movers: Option<crate::movers::Movers>,
    /// How the drones look to each other's cameras, with more than one.
    pub(crate) drone_look: Option<crate::movers::DroneLook>,
}

impl Stage {
    /// The `ReplicaCAD` apartment.
    pub(crate) fn apartment() -> Self {
        let path = std::env::var("RNE_MESH_SCENE")
            .expect("set RNE_MESH_SCENE to the ReplicaCAD stage .glb (see example 164)");
        let parts = load_mesh_parts(Path::new(&path)).expect("load RNE_MESH_SCENE");
        let offset = Vec3::new(APARTMENT_OFFSET.0, 0.0, APARTMENT_OFFSET.1);
        let mut render = RenderScene::new();
        let mut triangles = Vec::new();
        for part in parts {
            let p = &part.mesh.positions;
            for tri in part.mesh.indices.chunks_exact(3) {
                triangles.push([0, 1, 2].map(|k| {
                    let v = p[tri[k] as usize];
                    Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2])) + offset
                }));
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
        Self::new(
            render,
            &triangles,
            Vec3::new(BOUNDS.0, -0.5 * scale().voxel_m, BOUNDS.2),
            Vec3::new(BOUNDS.1, TOP_M, BOUNDS.3),
            -0.5,
        )
    }

    /// A stage drawn as `render` whose surface is `triangles`, mapped from
    /// `min` to `max`; the collision grid starts at height `fine_floor`.
    pub(crate) fn new(
        render: RenderScene,
        triangles: &[[Vec3; 3]],
        min: Vec3,
        max: Vec3,
        fine_floor: f64,
    ) -> Self {
        let lattice = Lattice::new(min, max);
        let fine_m = scale().fine_m;
        let fine_min = Vec3::new(min.x, fine_floor, min.z);
        let fine_n = (
            ((max.x - min.x) / fine_m).ceil() as usize,
            ((max.y - fine_floor) / fine_m).ceil() as usize,
            ((max.z - min.z) / fine_m).ceil() as usize,
        );
        let mut surface = vec![false; lattice.len()];
        let mut fine = vec![0_u64; (fine_n.0 * fine_n.1 * fine_n.2).div_ceil(64)];
        for &[a, b, c] in triangles {
            let n = (((b - a).length().max((c - a).length())) / scale().sample_m)
                .ceil()
                .max(1.0) as usize;
            for i in 0..=n {
                for j in 0..=(n - i) {
                    let q = a + (b - a) * (i as f64 / n as f64) + (c - a) * (j as f64 / n as f64);
                    if let Some(v) = lattice.index(q) {
                        surface[v] = true;
                    }
                    if let Some(f) = fine_index(fine_min, fine_n, q) {
                        fine[f / 64] |= 1 << (f % 64);
                    }
                }
            }
        }
        Self {
            render,
            lattice,
            surface,
            triangles: triangles.to_vec(),
            fine,
            fine_min,
            fine_n,
            movers: None,
            drone_look: None,
        }
    }

    /// The scene as the cameras see it at `t_s`: the stage, its traffic
    /// and the other drones, at `drones` (body position and rotation).
    pub(crate) fn scene_at(
        &self,
        t_s: f64,
        drones: &[(Vec3, Quat)],
    ) -> std::borrow::Cow<'_, RenderScene> {
        let look = self.drone_look.as_ref().filter(|_| !drones.is_empty());
        if self.movers.is_none() && look.is_none() {
            return std::borrow::Cow::Borrowed(&self.render);
        }
        let mut scene = self.render.clone();
        if let Some(movers) = &self.movers {
            scene.items.extend(movers.items(t_s));
        }
        if let Some(look) = look {
            scene.items.extend(look.items(drones));
        }
        std::borrow::Cow::Owned(scene)
    }

    fn fine_at(&self, x: usize, y: usize, z: usize) -> bool {
        let f = (z * self.fine_n.1 + y) * self.fine_n.0 + x;
        self.fine[f / 64] >> (f % 64) & 1 == 1
    }

    /// How many of `voxels` are more than a voxel from the stage's
    /// surface: what the map holds that is not there (traffic that has
    /// moved on, or a drifted estimate's doubles).
    pub(crate) fn off_surface(&self, voxels: impl Iterator<Item = usize>) -> Vec<usize> {
        let l = self.lattice;
        voxels
            .filter(|&v| {
                let (i, j, k) = l.coords(v);
                !(i.saturating_sub(1)..=(i + 1).min(l.nx - 1)).any(|a| {
                    (j.saturating_sub(1)..=(j + 1).min(l.ny - 1)).any(|b| {
                        (k.saturating_sub(1)..=(k + 1).min(l.nz - 1))
                            .any(|c| self.surface[l.at(a, b, c)])
                    })
                })
            })
            .collect()
    }

    /// How high voxel `v` is over the stage's surface below it (m), if
    /// there is any.
    pub(crate) fn height_over_surface(&self, v: usize) -> Option<f64> {
        let l = self.lattice;
        let (i, j, k) = l.coords(v);
        (0..j)
            .rev()
            .find(|&b| self.surface[l.at(i, b, k)])
            .map(|b| (j - b) as f64 * scale().voxel_m)
    }

    /// The largest connected part of the space the drones can fly in
    /// (`clearance_voxels` from the surface), as lattice voxels.
    pub(crate) fn open_air(&self) -> Vec<bool> {
        let clearance = distance_field(&self.lattice, |v| self.surface[v]);
        largest_region(&self.lattice, |v| clearance[v] >= scale().clearance_voxels)
    }

    /// Whether a sphere of `radius` at `centre` touches the stage.
    pub(crate) fn collides(&self, centre: Vec3, radius: f64) -> bool {
        let fine_m = scale().fine_m;
        let r = (radius / fine_m).ceil() as i64;
        let Some(c) = fine_coords(self.fine_min, self.fine_n, centre) else {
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
                    let cell = self.fine_min
                        + Vec3::new(x as f64 + 0.5, y as f64 + 0.5, z as f64 + 0.5) * fine_m;
                    if self.fine_at(x, y, z) && (cell - centre).length() < radius {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// The lowest and highest the stage's surface is under `at` within
    /// `radius`, for judging a landing. On the triangles themselves: the
    /// collision grid makes steps of its cells out of a slope.
    pub(crate) fn support(&self, at: Vec3, radius: f64) -> Option<(f64, f64)> {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for ring in 0..=2 {
            for i in 0..if ring == 0 { 1 } else { 8 } {
                let r = radius * f64::from(ring) / 2.0;
                let (sin, cos) = (std::f64::consts::TAU * f64::from(i) / 8.0).sin_cos();
                let (x, z) = (at.x + r * cos, at.z + r * sin);
                let top = self
                    .triangles
                    .iter()
                    .filter_map(|t| height_on(t, x, z))
                    .filter(|h| *h <= at.y + radius)
                    .fold(f64::NEG_INFINITY, f64::max);
                if top == f64::NEG_INFINITY {
                    return None;
                }
                (lo, hi) = (lo.min(top), hi.max(top));
            }
        }
        Some((lo, hi))
    }
}

/// The height of triangle `t` over (`x`, `z`), if it lies over it and is not
/// upright.
fn height_on(t: &[Vec3; 3], x: f64, z: f64) -> Option<f64> {
    let [a, b, c] = *t;
    let area = (b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z);
    if area.abs() < 1e-9 {
        return None;
    }
    let v = ((x - a.x) * (c.z - a.z) - (c.x - a.x) * (z - a.z)) / area;
    let w = ((b.x - a.x) * (z - a.z) - (x - a.x) * (b.z - a.z)) / area;
    let inside = -1e-9;
    (v >= inside && w >= inside && v + w <= 1.0 - inside)
        .then_some(a.y + (b.y - a.y) * v + (c.y - a.y) * w)
}

fn fine_coords(min: Vec3, n: (usize, usize, usize), p: Vec3) -> Option<(i64, i64, i64)> {
    let fine_m = scale().fine_m;
    let c = (
        ((p.x - min.x) / fine_m).floor() as i64,
        ((p.y - min.y) / fine_m).floor() as i64,
        ((p.z - min.z) / fine_m).floor() as i64,
    );
    (c.0 >= 0
        && c.1 >= 0
        && c.2 >= 0
        && (c.0 as usize) < n.0
        && (c.1 as usize) < n.1
        && (c.2 as usize) < n.2)
        .then_some(c)
}

fn fine_index(min: Vec3, n: (usize, usize, usize), p: Vec3) -> Option<usize> {
    let (x, y, z) = fine_coords(min, n, p)?;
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
    /// fly to from `start` (true flying space: `clearance_voxels` from the
    /// stage), every few voxels across, at `observe_heights_m`, facing 12 headings.
    pub(crate) fn new(stage: &Stage, camera: &CameraModel, start: Vec3) -> Self {
        let l = stage.lattice;
        let surface = stage.surface.clone();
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
                if !reached[n] && clearance[n] >= scale().clearance_voxels {
                    reached[n] = true;
                    queue.push_back(n);
                }
            }
        }
        let (w, h) = (f64::from(camera.width), f64::from(camera.height));
        let (step, (low, high)) = (scale().observe_step, scale().observe_heights_m);
        let from: Vec<usize> = (0..l.len())
            .filter(|&v| {
                let (i, j, k) = l.coords(v);
                let y = l.centre(v).y;
                reached[v] && [i, j, k].iter().all(|n| n % step == 0) && y >= low && y <= high
            })
            .collect();
        let look_from = &|v: usize, observable: &mut [bool]| {
            let c = l.centre(v);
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
                        l.walk(origin, dir, 0.0, scale().range_m, |x| {
                            if surface[x] {
                                observable[x] = true;
                                return false;
                            }
                            true
                        });
                    }
                }
            }
        };
        let threads = std::thread::available_parallelism().map_or(1, usize::from);
        let mut observable = vec![false; l.len()];
        std::thread::scope(|scope| {
            let parts: Vec<_> = from
                .chunks(from.len().div_ceil(threads).max(1))
                .map(|part| {
                    scope.spawn(move || {
                        let mut seen = vec![false; l.len()];
                        for &v in part {
                            look_from(v, &mut seen);
                        }
                        seen
                    })
                })
                .collect();
            for part in parts {
                for (all, seen) in observable.iter_mut().zip(part.join().expect("a worker")) {
                    *all |= seen;
                }
            }
        });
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
                    .index(p + d * (0.5 * scale().voxel_m))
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

#[cfg(test)]
mod tests {
    use super::*;

    /// Two triangles over x and z from -1 to 1, at heights `h(x)`.
    fn sheet(x: (f64, f64), h: impl Fn(f64) -> f64) -> [[Vec3; 3]; 2] {
        let at = |x: f64, z: f64| Vec3::new(x, h(x), z);
        [
            [at(x.0, -1.0), at(x.0, 1.0), at(x.1, -1.0)],
            [at(x.1, -1.0), at(x.0, 1.0), at(x.1, 1.0)],
        ]
    }

    fn stage(triangles: &[[Vec3; 3]]) -> Stage {
        let corner = Vec3::new(1.0, 1.0, 1.0);
        Stage::new(RenderScene::new(), triangles, -corner, corner, -1.0)
    }

    #[test]
    fn a_gentle_slope_is_no_step_but_a_kerb_is() {
        // 2 degrees, through a boundary between the grid's cells.
        let slope = stage(&sheet((-1.0, 1.0), |x| 0.035 * x));
        let (lo, hi) = slope.support(Vec3::new(0.0, 0.3, 0.0), 0.25).unwrap();
        assert!((hi - lo - 0.5 * 0.035).abs() < 1e-6, "{lo} {hi}");

        let mut kerb = sheet((-1.0, 0.1), |_| 0.0).to_vec();
        kerb.extend(sheet((0.1, 1.0), |_| 0.2));
        let (lo, hi) = stage(&kerb)
            .support(Vec3::new(0.0, 0.3, 0.0), 0.25)
            .unwrap();
        assert!((lo.abs() < 1e-9) && (hi - 0.2).abs() < 1e-9, "{lo} {hi}");
    }

    #[test]
    fn what_is_overhead_is_no_support() {
        let mut roofed = sheet((-1.0, 1.0), |_| 0.0).to_vec();
        roofed.extend(sheet((-1.0, 1.0), |_| 0.8));
        let at = Vec3::new(0.0, 0.3, 0.0);
        assert_eq!(stage(&roofed).support(at, 0.1), Some((0.0, 0.0)));
        assert_eq!(stage(&[]).support(at, 0.1), None);
    }
}
