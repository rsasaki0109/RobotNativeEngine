//! `--nbv3d` (with `--visloc`): after the floor is explored, next-best-view
//! goals for the 3D reconstruction (`docs/PLAN_ACTIVE_SLAM.md`, "3D next best
//! view").
//!
//! The floor plan's frontiers end exploration once every reachable floor
//! cell is known, but the camera has not then seen every surface in 3D: the
//! sides of furniture facing away from where the robot drove, the floor under
//! and behind tables, walls only seen at a grazing angle. The robot keeps a
//! 3D voxel map from its depth image at its estimated pose ([`VoxelMap`]:
//! unknown, free or occupied, [`VOXEL_M`] cubes from the floor to
//! [`TOP_M`]). Its 3D frontier is the unknown voxels next to free ones: the
//! edge of the seen space. Once the floor plan's explorer is done, every
//! reachable cell (every [`CANDIDATE_STEP_M`]) at eight headings is scored by
//! the frontier voxels its camera would see (rays through free space to the
//! first voxel that is not free) against the drive there, and the robot
//! drives to the best and turns to its heading. Frontier voxels a view
//! promised but did not see are given up. It stops when no view sees
//! [`MIN_GAIN_VOXELS`] frontier voxels, or after `--nbv-time` seconds.
//!
//! The score uses only the robot's own map. Ground truth scores the run
//! ([`SurfaceTruth`]): the stage's mesh, voxelized, is the surface; the part
//! of it a camera at the robot's height sees from some reachable floor
//! sample is the observable surface; a voxel of it is seen when a depth
//! pixel, placed with the true pose, lands in it.

use crate::visual::DepthView;
use rne_explore::ReachMap;
use rne_math::Vec3;
use rne_nav::{Costmap, CostmapConfig, OccupancyGrid, Pose2d};

/// Voxel edge.
pub(crate) const VOXEL_M: f64 = 0.1;
/// The map spans from just below the floor (its first layer is centred on
/// the floor) to this height.
pub(crate) const TOP_M: f64 = 1.9;
const BOTTOM_M: f64 = -0.5 * VOXEL_M;
/// Candidate views: reachable cells this far apart.
const CANDIDATE_STEP_M: f64 = 0.4;
/// Headings per candidate cell.
const HEADINGS: usize = 8;
/// A view must see this many frontier voxels.
pub(crate) const MIN_GAIN_VOXELS: usize = 30;
/// Candidate rays start this far from the camera (its own voxel is never
/// seen).
const CAMERA_CLEAR_M: f64 = 0.3;
/// The next-best-view phase stops after this long (`--nbv-time`).
pub(crate) const PHASE_TIME_S: f64 = 120.0;
/// Frontier voxels one metre of driving must buy (`--nbv-weight`).
pub(crate) const DISTANCE_WEIGHT: f64 = 15.0;
/// Views within this distance and heading of one already driven to are not
/// chosen again.
const TRIED_RADIUS_M: f64 = 0.4;
const TRIED_YAW_RAD: f64 = 0.5;
/// Rays of a candidate view (azimuth, elevation) and their range.
const VIEW_RAYS: (usize, usize) = (40, 24);
const RANGE_M: f64 = 4.0;
/// Log-odds per hit and per pass, and the clamp.
const HIT: i8 = 4;
const PASS: i8 = 1;
const CLAMP: i8 = 40;

/// The voxel lattice over a floor plan grid's footprint.
#[derive(Clone, Copy, Debug)]
struct Lattice {
    min: (f64, f64),
    nx: usize,
    ny: usize,
    nz: usize,
}

impl Lattice {
    fn over(grid: &OccupancyGrid) -> Self {
        let r = grid.resolution_m();
        let o = grid.origin();
        Self {
            min: (o.x_m - 0.5 * r, o.y_m - 0.5 * r),
            nx: (grid.width() as f64 * r / VOXEL_M).ceil() as usize,
            ny: (grid.height() as f64 * r / VOXEL_M).ceil() as usize,
            nz: ((TOP_M - BOTTOM_M) / VOXEL_M).round() as usize,
        }
    }

    fn len(&self) -> usize {
        self.nx * self.ny * self.nz
    }

    /// The voxel at plan position (x, y) and height h.
    fn index(&self, p: [f64; 3]) -> Option<usize> {
        let i = ((p[0] - self.min.0) / VOXEL_M).floor();
        let j = ((p[1] - self.min.1) / VOXEL_M).floor();
        let k = ((p[2] - BOTTOM_M) / VOXEL_M).floor();
        if i < 0.0 || j < 0.0 || k < 0.0 {
            return None;
        }
        let (i, j, k) = (i as usize, j as usize, k as usize);
        (i < self.nx && j < self.ny && k < self.nz).then_some((k * self.ny + j) * self.nx + i)
    }

    /// Walks from `from` along the unit `dir` up to `range` in half-voxel
    /// steps, calling `visit` once per voxel entered until it returns false
    /// or the ray leaves the lattice.
    fn walk(&self, from: [f64; 3], dir: [f64; 3], range: f64, visit: impl FnMut(usize) -> bool) {
        self.walk_from(from, dir, 0.0, range, visit);
    }

    /// [`Lattice::walk`] from `start` along the ray.
    fn walk_from(
        &self,
        from: [f64; 3],
        dir: [f64; 3],
        start: f64,
        range: f64,
        mut visit: impl FnMut(usize) -> bool,
    ) {
        let step = 0.5 * VOXEL_M;
        let mut last = usize::MAX;
        let mut t = start;
        while t <= range {
            let p = [
                from[0] + dir[0] * t,
                from[1] + dir[1] * t,
                from[2] + dir[2] * t,
            ];
            let Some(v) = self.index(p) else {
                return;
            };
            if v != last {
                last = v;
                if !visit(v) {
                    return;
                }
            }
            t += step;
        }
    }
}

/// A base-frame point (x forward, height, z right) at the plan pose.
fn place(pose: Pose2d, p: [f64; 3]) -> [f64; 3] {
    let (s, c) = pose.yaw_rad.sin_cos();
    [
        pose.x_m + p[0] * c - p[2] * s,
        pose.y_m + p[0] * s + p[2] * c,
        p[1],
    ]
}

/// A chosen view: where to drive and which way to look.
#[derive(Clone, Debug)]
pub(crate) struct View {
    pub(crate) pose: Pose2d,
    pub(crate) gain_voxels: usize,
    pub(crate) path: Vec<Vec3>,
}

/// The robot's 3D map from its depth camera.
pub(crate) struct VoxelMap {
    lattice: Lattice,
    log_odds: Vec<i8>,
    frontier: Vec<bool>,
    promised: Vec<usize>,
    given_up: Vec<bool>,
    stamp: Vec<u32>,
    epoch: u32,
    tried: Vec<Pose2d>,
    /// `--nbv-random`: views chosen at random instead (a baseline).
    random: Option<u64>,
}

impl VoxelMap {
    pub(crate) fn new(grid: &OccupancyGrid) -> Self {
        let lattice = Lattice::over(grid);
        Self {
            lattice,
            log_odds: vec![0; lattice.len()],
            frontier: Vec::new(),
            promised: Vec::new(),
            given_up: vec![false; lattice.len()],
            stamp: vec![0; lattice.len()],
            epoch: 0,
            tried: Vec::new(),
            random: None,
        }
    }

    /// Chooses reachable views at random (seeded), not by their gain: the
    /// baseline the next-best views are compared with.
    pub(crate) fn randomize(&mut self, seed: u64) {
        self.random = Some(seed.max(1));
    }

    /// Integrates the depth image's points, the base at `pose`: free along
    /// each ray, occupied where it ends.
    pub(crate) fn observe(&mut self, view: &DepthView, pose: Pose2d) {
        let origin = place(pose, view.origin);
        let mut hits = Vec::with_capacity(view.points.len());
        for &p in &view.points {
            let end = place(pose, p);
            let d = [end[0] - origin[0], end[1] - origin[1], end[2] - origin[2]];
            let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            if len < 1e-6 {
                continue;
            }
            let dir = [d[0] / len, d[1] / len, d[2] / len];
            let end_voxel = self.lattice.index(end);
            let log_odds = &mut self.log_odds;
            self.lattice.walk(origin, dir, len, |v| {
                if Some(v) == end_voxel {
                    return false;
                }
                log_odds[v] = (log_odds[v] - PASS).max(-CLAMP);
                true
            });
            hits.extend(end_voxel);
        }
        for v in hits {
            self.log_odds[v] = (self.log_odds[v] + HIT).min(CLAMP);
        }
    }

    /// Marks the 3D frontier: unknown voxels next to a free one.
    fn update_frontier(&mut self) {
        let Lattice { nx, ny, nz, .. } = self.lattice;
        self.frontier.clear();
        self.frontier.resize(self.log_odds.len(), false);
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let v = (k * ny + j) * nx + i;
                    if self.log_odds[v] != 0 || self.given_up[v] {
                        continue;
                    }
                    let free = |v: usize| self.log_odds[v] < 0;
                    self.frontier[v] = (i > 0 && free(v - 1))
                        || (i + 1 < nx && free(v + 1))
                        || (j > 0 && free(v - nx))
                        || (j + 1 < ny && free(v + nx))
                        || (k > 0 && free(v - nx * ny))
                        || (k + 1 < nz && free(v + nx * ny));
                }
            }
        }
    }

    /// Distinct frontier voxels the camera sees with the base at `pose`:
    /// each ray goes through free space to the first voxel that is not, and
    /// counts it if it is on the frontier.
    fn gain(
        &mut self,
        pose: Pose2d,
        view_origin: [f64; 3],
        fov: (f64, f64),
        mut seen: Option<&mut Vec<usize>>,
    ) -> usize {
        self.epoch += 1;
        let origin = place(pose, view_origin);
        let (na, ne) = VIEW_RAYS;
        let mut count = 0;
        for a in 0..na {
            let az = pose.yaw_rad + fov.0 * ((a as f64 + 0.5) / na as f64 - 0.5);
            let (sa, ca) = az.sin_cos();
            for e in 0..ne {
                let el = fov.1 * ((e as f64 + 0.5) / ne as f64 - 0.5);
                let (se, ce) = el.sin_cos();
                let dir = [ca * ce, sa * ce, se];
                let (log_odds, frontier) = (&self.log_odds, &self.frontier);
                let (stamp, epoch) = (&mut self.stamp, self.epoch);
                // The camera never sees the space it is in: start past it.
                self.lattice
                    .walk_from(origin, dir, CAMERA_CLEAR_M, RANGE_M, |v| {
                        if log_odds[v] < 0 {
                            return true;
                        }
                        if frontier[v] && stamp[v] != epoch {
                            stamp[v] = epoch;
                            count += 1;
                            if let Some(seen) = seen.as_mut() {
                                seen.push(v);
                            }
                        }
                        false
                    });
            }
        }
        count
    }

    /// The best view from `robot`, if any sees enough unknown voxels.
    pub(crate) fn best_view(
        &mut self,
        grid: &OccupancyGrid,
        costmap: &CostmapConfig,
        escape_radius_m: f64,
        robot: Pose2d,
        camera: ([f64; 3], (f64, f64)),
        distance_weight: f64,
    ) -> Option<View> {
        // Frontier voxels the last view promised but did not see (a bump, a
        // blind spot, an edge the depth image does not resolve) are given up.
        for &v in &self.promised {
            if self.log_odds[v] == 0 {
                self.given_up[v] = true;
            }
        }
        self.promised.clear();
        self.update_frontier();
        let costmap = Costmap::from_occupancy(grid, costmap).ok()?;
        let reach = ReachMap::compute(
            &costmap,
            Vec3::new(robot.x_m, robot.y_m, 0.0),
            escape_radius_m,
        )?;
        let every = (CANDIDATE_STEP_M / grid.resolution_m()).round().max(1.0) as usize;
        let mut best: Option<(f64, Pose2d, usize, rne_nav::GridCoord)> = None;
        for y in (0..grid.height()).step_by(every) {
            for x in (0..grid.width()).step_by(every) {
                let cell = rne_nav::GridCoord {
                    x: x as isize,
                    y: y as isize,
                };
                let Some(path_m) = reach.distance_m(cell) else {
                    continue;
                };
                let at = grid.grid_to_world(cell);
                for h in 0..HEADINGS {
                    let yaw = std::f64::consts::TAU * h as f64 / HEADINGS as f64;
                    let pose = Pose2d::new(at.x, at.y, yaw);
                    if self.tried.iter().any(|t| {
                        (t.x_m - pose.x_m).hypot(t.y_m - pose.y_m) < TRIED_RADIUS_M
                            && crate::wrap(t.yaw_rad - yaw).abs() < TRIED_YAW_RAD
                    }) {
                        continue;
                    }
                    let gain = self.gain(pose, camera.0, camera.1, None);
                    let utility = if let Some(state) = self.random.as_mut() {
                        // xorshift64
                        *state ^= *state << 13;
                        *state ^= *state >> 7;
                        *state ^= *state << 17;
                        (*state >> 11) as f64
                    } else if gain < MIN_GAIN_VOXELS {
                        continue;
                    } else {
                        gain as f64 - distance_weight * path_m
                    };
                    if best.as_ref().is_none_or(|b| utility > b.0) {
                        best = Some((utility, pose, gain, cell));
                    }
                }
            }
        }
        let (_, pose, gain_voxels, cell) = best?;
        let mut promised = std::mem::take(&mut self.promised);
        self.gain(pose, camera.0, camera.1, Some(&mut promised));
        self.promised = promised;
        let mut path: Vec<Vec3> = reach
            .path_to(cell)?
            .into_iter()
            .map(|c| grid.grid_to_world(c))
            .collect();
        path[0] = Vec3::new(robot.x_m, robot.y_m, 0.0);
        Some(View {
            pose,
            gain_voxels,
            path,
        })
    }

    /// Marks a view as chosen: it is not chosen again.
    pub(crate) fn tried(&mut self, pose: Pose2d) {
        self.tried.push(pose);
    }

    /// Voxels known (free or occupied).
    pub(crate) fn known(&self) -> usize {
        self.log_odds.iter().filter(|&&l| l != 0).count()
    }
}

/// The true surface, what of it can be seen, and what has been.
pub(crate) struct SurfaceTruth {
    lattice: Lattice,
    surface: Vec<bool>,
    observable: Vec<bool>,
    seen: Vec<bool>,
    observable_count: usize,
}

impl SurfaceTruth {
    /// `mesh_points` (world x, height, z) and the reachable floor `samples`
    /// (plan), both placed into the map frame by `start`.
    pub(crate) fn new(
        grid: &OccupancyGrid,
        mesh_points: &[Vec3],
        samples: &[Vec3],
        start: Pose2d,
        camera: ([f64; 3], (f64, f64)),
    ) -> Self {
        let lattice = Lattice::over(grid);
        let mut surface = vec![false; lattice.len()];
        let to_map = start.inverse();
        for p in mesh_points {
            let m = to_map.transform_point(Vec3::new(p.x, p.z, 0.0));
            if let Some(v) = lattice.index([m.x, m.y, p.y]) {
                surface[v] = true;
            }
        }
        // A camera at the robot's height, turning all the way round, at every
        // third floor sample.
        let mut observable = vec![false; lattice.len()];
        let (na, ne) = (240, 32);
        for (k, s) in samples.iter().enumerate() {
            if k % 9 != 0 {
                continue;
            }
            let origin = [s.x, s.y, camera.0[1]];
            for a in 0..na {
                let az = std::f64::consts::TAU * a as f64 / na as f64;
                let (sa, ca) = az.sin_cos();
                for e in 0..ne {
                    let el = camera.1 .1 * ((e as f64 + 0.5) / ne as f64 - 0.5);
                    let (se, ce) = el.sin_cos();
                    lattice.walk(origin, [ca * ce, sa * ce, se], RANGE_M, |v| {
                        if surface[v] {
                            observable[v] = true;
                            return false;
                        }
                        true
                    });
                }
            }
        }
        let observable_count = observable.iter().filter(|&&o| o).count();
        Self {
            lattice,
            seen: vec![false; lattice.len()],
            surface,
            observable,
            observable_count,
        }
    }

    /// Marks the surface voxels the depth image's points land in, the base at
    /// the true `pose` (map frame).
    pub(crate) fn see(&mut self, view: &DepthView, pose: Pose2d) {
        for &p in &view.points {
            let q = place(pose, p);
            // The voxel the point lands in, or else a neighbour on the
            // surface (a point on a face can fall just across it).
            let near = [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [-1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, -1.0, 0.0],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, -1.0],
            ];
            for d in near {
                let r = [
                    q[0] + d[0] * 0.5 * VOXEL_M,
                    q[1] + d[1] * 0.5 * VOXEL_M,
                    q[2] + d[2] * 0.5 * VOXEL_M,
                ];
                if let Some(v) = self.lattice.index(r).filter(|&v| self.surface[v]) {
                    self.seen[v] = true;
                    break;
                }
            }
        }
    }

    /// Share of the observable surface seen.
    pub(crate) fn coverage(&self) -> f64 {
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
