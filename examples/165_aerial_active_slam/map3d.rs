//! The drone's 3D map and what it plans on it: a voxel map from the depth
//! camera, the free space a drone fits through, 3D paths, next-best views and
//! landing sites.
//!
//! [`VoxelMap`] holds log-odds per `voxel_m` cube of the [`Lattice`]:
//! unknown (never touched), free or occupied. Flying space is the free voxels
//! at least `clearance_voxels` voxels (Chebyshev, so at least that far in
//! any direction) from every occupied or unknown voxel: the drone does not
//! fly next to space it has not seen. Paths run through flying space
//! (Dijkstra on the 26-neighbourhood).
//!
//! A view is a hover position and heading. Its gain is the 3D frontier
//! voxels (unknown, next to free) its camera would see: rays across the
//! image, through free space to the first voxel that is not free, counting it
//! if it is on the frontier. The next view maximises gain minus a weight
//! times the path length or, over the city, the surface voxels the view
//! should find for the metres there ([`ViewScore`]): its rays go on through
//! unknown voxels, each holding surface as often as the known voxels at its
//! height do. Frontier voxels a view promised but did not see are given up,
//! so a blind spot does not draw the drone back forever.
//!
//! A landing site is the top of an occupied layer, flat over the drone's
//! footprint and free above it, below flying space the drone can reach.

use crate::scale::{scale, ViewScore};
use rne_math::{Quat, Vec3};
use std::cmp::Ordering;
use std::collections::BinaryHeap;

/// Log-odds per hit and per pass, and the clamp.
const HIT: i8 = 4;
const PASS: i8 = 1;
const CLAMP: i8 = 40;
const HEADINGS: usize = 8;
/// Candidate rays across the image (columns, rows), and their range.
const VIEW_RAYS: (usize, usize) = (40, 30);
/// Rays (of [`VIEW_RAYS`]) ending on a known textured surface for a view to
/// count in full; a view with fewer is worth proportionally less, so the
/// drone prefers views the visual tracker can follow.
const TRACKING_RAYS: usize = 150;
/// What a view with no textured surface in sight is still worth (a
/// fraction of its gain): never nothing, as a fresh map knows no texture.
const TRACKING_FLOOR: f64 = 0.25;
/// How fast texture evidence rises per textured hit (it falls by one per
/// blank hit), and its bound.
const TEXTURE_UP: i8 = 2;
const TEXTURE_CLAMP: i8 = 8;
/// Known voxels at each height, and the surface ones among them, assumed
/// before any is seen.
const LAYER_PRIOR: (f64, f64) = (10.0, 1.0);
/// A ray through unknown voxels ends when it has gone on with at most this
/// probability.
const RAY_ENDS: f64 = 0.05;
const TRIED_YAW_RAD: f64 = 0.5;
/// Landing sites closer than this (voxels) to one looked round from see
/// much the same.
const LANDING_STEP_VOXELS: f64 = 4.0;

/// Where to land: the surface point to touch down on, the path to the point
/// above it, the heading that sees the most texture once landed and how
/// many rays of a view that is.
pub(crate) struct Landing {
    pub(crate) site: Vec3,
    pub(crate) path: Vec<Vec3>,
    pub(crate) yaw_rad: f64,
    pub(crate) textured_rays: usize,
}

/// The voxel lattice: `nx` by `ny` (height) by `nz` cubes from `min`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Lattice {
    pub(crate) min: Vec3,
    pub(crate) nx: usize,
    pub(crate) ny: usize,
    pub(crate) nz: usize,
}

impl Lattice {
    /// Covers `min` to `max` (world, Y up).
    pub(crate) fn new(min: Vec3, max: Vec3) -> Self {
        let n = |a: f64, b: f64| ((b - a) / scale().voxel_m).ceil().max(1.0) as usize;
        Self {
            min,
            nx: n(min.x, max.x),
            ny: n(min.y, max.y),
            nz: n(min.z, max.z),
        }
    }

    pub(crate) fn len(&self) -> usize {
        self.nx * self.ny * self.nz
    }

    pub(crate) fn coords(&self, v: usize) -> (usize, usize, usize) {
        (
            v % self.nx,
            (v / self.nx) % self.ny,
            v / (self.nx * self.ny),
        )
    }

    pub(crate) fn at(&self, i: usize, j: usize, k: usize) -> usize {
        (k * self.ny + j) * self.nx + i
    }

    pub(crate) fn index(&self, p: Vec3) -> Option<usize> {
        let f = |x: f64, lo: f64, n: usize| {
            let i = ((x - lo) / scale().voxel_m).floor();
            (i >= 0.0 && (i as usize) < n).then_some(i as usize)
        };
        Some(self.at(
            f(p.x, self.min.x, self.nx)?,
            f(p.y, self.min.y, self.ny)?,
            f(p.z, self.min.z, self.nz)?,
        ))
    }

    pub(crate) fn centre(&self, v: usize) -> Vec3 {
        let (i, j, k) = self.coords(v);
        self.min + Vec3::new(i as f64 + 0.5, j as f64 + 0.5, k as f64 + 0.5) * scale().voxel_m
    }

    /// The up to 26 neighbours of `v` with their distances.
    fn neighbours(&self, v: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        let (i, j, k) = self.coords(v);
        (-1_i64..=1)
            .flat_map(|a| (-1_i64..=1).flat_map(move |b| (-1_i64..=1).map(move |c| (a, b, c))))
            .filter(|&d| d != (0, 0, 0))
            .filter_map(move |(a, b, c)| {
                let (x, y, z) = (i as i64 + a, j as i64 + b, k as i64 + c);
                (x >= 0
                    && y >= 0
                    && z >= 0
                    && (x as usize) < self.nx
                    && (y as usize) < self.ny
                    && (z as usize) < self.nz)
                    .then(|| {
                        (
                            self.at(x as usize, y as usize, z as usize),
                            scale().voxel_m * ((a * a + b * b + c * c) as f64).sqrt(),
                        )
                    })
            })
    }

    /// Walks from `from` along the unit `dir`, from `start` to `range`, in
    /// half-voxel steps, calling `visit` once per voxel entered until it
    /// returns false or the ray leaves the lattice.
    pub(crate) fn walk(
        &self,
        from: Vec3,
        dir: Vec3,
        start: f64,
        range: f64,
        mut visit: impl FnMut(usize) -> bool,
    ) {
        let mut last = usize::MAX;
        let mut t = start;
        while t <= range {
            let Some(v) = self.index(from + dir * t) else {
                return;
            };
            if v != last {
                last = v;
                if !visit(v) {
                    return;
                }
            }
            t += 0.5 * scale().voxel_m;
        }
    }
}

/// Chebyshev distance (voxels, capped at 255) from every voxel to the nearest
/// one `blocked` says is blocked.
pub(crate) fn distance_field(lattice: &Lattice, blocked: impl Fn(usize) -> bool) -> Vec<u8> {
    let mut dist = vec![u8::MAX; lattice.len()];
    let mut queue = std::collections::VecDeque::new();
    for (v, d) in dist.iter_mut().enumerate() {
        if blocked(v) {
            *d = 0;
            queue.push_back(v);
        }
    }
    while let Some(v) = queue.pop_front() {
        let next = dist[v].saturating_add(1);
        for (n, _) in lattice.neighbours(v) {
            if dist[n] > next {
                dist[n] = next;
                queue.push_back(n);
            }
        }
    }
    dist
}

/// The largest connected part of the voxels `open` holds for.
pub(crate) fn largest_region(lattice: &Lattice, open: impl Fn(usize) -> bool) -> Vec<bool> {
    // 0: closed or not reached yet, else the part's number.
    let mut part = vec![0_u32; lattice.len()];
    let (mut count, mut largest) = (0, (0, 0));
    for start in 0..lattice.len() {
        if part[start] != 0 || !open(start) {
            continue;
        }
        count += 1;
        part[start] = count;
        let mut size = 0;
        let mut stack = vec![start];
        while let Some(v) = stack.pop() {
            size += 1;
            for (n, _) in lattice.neighbours(v) {
                if part[n] == 0 && open(n) {
                    part[n] = count;
                    stack.push(n);
                }
            }
        }
        largest = largest.max((size, count));
    }
    part.into_iter().map(|p| p != 0 && p == largest.1).collect()
}

/// The camera on the drone: where it sits on the body, how far it is pitched
/// down, and its pinhole (focal length in pixels, image size).
#[derive(Clone, Copy, Debug)]
pub(crate) struct CameraModel {
    pub(crate) offset: Vec3,
    pub(crate) pitch_rad: f64,
    pub(crate) focal_px: f64,
    pub(crate) width: u32,
    pub(crate) height: u32,
}

impl CameraModel {
    /// The body-to-camera rotation, the camera in `OpenCV`'s convention
    /// (x right, y down, z forward); the body is x forward, y up, z right.
    pub(crate) fn body_from_camera(&self) -> Quat {
        Quat::from_rotation_z(-self.pitch_rad)
            * Quat::from_rotation_y(-std::f64::consts::FRAC_PI_2)
            * Quat::from_rotation_x(std::f64::consts::PI)
    }

    /// The camera's centre and rotation (`OpenCV`) for a level body at
    /// `position` facing `yaw` (RNE's sense: `Quat::from_rotation_y(yaw)`).
    pub(crate) fn pose(&self, position: Vec3, yaw: f64) -> (Vec3, Quat) {
        let body = Quat::from_rotation_y(yaw);
        (
            position + body * self.offset,
            body * self.body_from_camera(),
        )
    }
}

/// The camera's centre and [`VIEW_RAYS`] directions across its image, for a
/// level body at `position` facing `yaw`.
fn view_rays(camera: &CameraModel, position: Vec3, yaw: f64) -> impl Iterator<Item = (Vec3, Vec3)> {
    let (origin, rotation) = camera.pose(position, yaw);
    let (nu, nv) = VIEW_RAYS;
    let (w, h, focal_px) = (
        f64::from(camera.width),
        f64::from(camera.height),
        camera.focal_px,
    );
    (0..nu * nv).map(move |n| {
        let (a, b) = (n / nv, n % nv);
        let u = (a as f64 + 0.5) / nu as f64 * w - 0.5 * w;
        let v = (b as f64 + 0.5) / nv as f64 * h - 0.5 * h;
        let dir = rotation * Vec3::new(u / focal_px, v / focal_px, 1.0);
        (origin, dir.normalize())
    })
}

/// A chosen view: where to fly and which way to face.
#[derive(Clone, Debug)]
pub(crate) struct View {
    pub(crate) position: Vec3,
    pub(crate) yaw_rad: f64,
    pub(crate) gain_voxels: usize,
    /// Surface voxels it should find, if the score asks
    /// ([`ViewScore::counts_surface`]).
    pub(crate) surface_voxels: Option<f64>,
    /// Rays ending on a known textured surface.
    pub(crate) textured_rays: usize,
    pub(crate) path: Vec<Vec3>,
}

#[derive(Clone, Copy, PartialEq)]
struct Node(f64, usize);

impl Eq for Node {}

impl Ord for Node {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .0
            .total_cmp(&self.0)
            .then_with(|| other.1.cmp(&self.1))
    }
}

impl PartialOrd for Node {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Path lengths through flying space from one voxel.
pub(crate) struct Reach {
    dist: Vec<f64>,
    from: Vec<usize>,
}

impl Reach {
    pub(crate) fn distance_m(&self, v: usize) -> Option<f64> {
        self.dist[v].is_finite().then_some(self.dist[v])
    }

    /// The voxels from the start to `v`.
    pub(crate) fn path(&self, v: usize) -> Option<Vec<usize>> {
        self.distance_m(v)?;
        let mut path = vec![v];
        let mut at = v;
        while self.from[at] != usize::MAX {
            at = self.from[at];
            path.push(at);
        }
        path.reverse();
        Some(path)
    }
}

/// The drone's map.
pub(crate) struct VoxelMap {
    pub(crate) lattice: Lattice,
    log_odds: Vec<i8>,
    frontier: Vec<bool>,
    /// The share of known voxels that hold surface, by height layer.
    surface_share: Vec<f64>,
    /// Per drone, the frontier voxels its current view promised.
    promised: Vec<Vec<usize>>,
    /// The drone (plus one; zero for none) a frontier voxel is promised
    /// to: the others' views do not count it.
    claim: Vec<u8>,
    given_up: Vec<bool>,
    stamp: Vec<u32>,
    epoch: u32,
    tried: Vec<(Vec3, f64)>,
    /// Voxels the drone bumped into: occupied whatever the camera says.
    bumped: Vec<bool>,
    /// Evidence that a voxel's surface has texture a tracker can use:
    /// up for textured hits, down for blank ones.
    texture: Vec<i8>,
}

impl VoxelMap {
    pub(crate) fn new(lattice: Lattice) -> Self {
        Self {
            lattice,
            log_odds: vec![0; lattice.len()],
            frontier: vec![false; lattice.len()],
            surface_share: Vec::new(),
            promised: Vec::new(),
            claim: vec![0; lattice.len()],
            given_up: vec![false; lattice.len()],
            stamp: vec![0; lattice.len()],
            epoch: 0,
            tried: Vec::new(),
            bumped: vec![false; lattice.len()],
            texture: vec![0; lattice.len()],
        }
    }

    pub(crate) fn is_free(&self, v: usize) -> bool {
        self.log_odds[v] < 0
    }

    pub(crate) fn is_occupied(&self, v: usize) -> bool {
        self.log_odds[v] > 0
    }

    /// Voxels known (free or occupied).
    /// The voxels the map holds occupied.
    pub(crate) fn occupied(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.lattice.len()).filter(|&v| self.is_occupied(v))
    }

    pub(crate) fn known(&self) -> usize {
        self.log_odds.iter().filter(|&&l| l != 0).count()
    }

    /// Marks the voxels within `radius` of `centre` horizontally, from
    /// `bottom` to `top` high, free: the space around the take-off pad,
    /// assumed empty before the camera has seen it.
    pub(crate) fn assume_free(&mut self, centre: Vec3, radius: f64, bottom: f64, top: f64) {
        for v in 0..self.lattice.len() {
            let c = self.lattice.centre(v);
            if (c.x - centre.x).hypot(c.z - centre.z) <= radius && c.y >= bottom && c.y <= top {
                self.log_odds[v] = -CLAMP / 2;
            }
        }
    }

    /// Marks the voxels within `radius` of `at` occupied for good: the drone
    /// felt a bump there. The camera can miss what it hit (the underside of
    /// the stairs, which a camera looking down never sees, or a surface
    /// whose back the renderer does not draw), so its rays must not clear
    /// them again.
    pub(crate) fn mark_bump(&mut self, at: Vec3, radius: f64) {
        for v in 0..self.lattice.len() {
            if (self.lattice.centre(v) - at).length() <= radius {
                self.log_odds[v] = CLAMP;
                self.bumped[v] = true;
            }
        }
    }

    /// Integrates the depth image's points (world) seen from `origin`: free
    /// along each ray, occupied where it ends.
    pub(crate) fn observe(&mut self, origin: Vec3, points: &[Vec3]) {
        let mut hits = Vec::with_capacity(points.len());
        for &p in points {
            let d = p - origin;
            let len = d.length();
            if len < 1e-6 {
                continue;
            }
            let end = self.lattice.index(p);
            let (log_odds, bumped) = (&mut self.log_odds, &self.bumped);
            self.lattice.walk(origin, d / len, 0.0, len, |v| {
                if Some(v) == end {
                    return false;
                }
                if !bumped[v] {
                    log_odds[v] = (log_odds[v] - PASS).max(-CLAMP);
                }
                true
            });
            hits.extend(end);
        }
        for v in hits {
            self.log_odds[v] = (self.log_odds[v] + HIT).min(CLAMP);
        }
    }

    /// Marks the space along rays from `origin` to each of `ends` free: rays
    /// the camera saw nothing on.
    pub(crate) fn observe_free(&mut self, origin: Vec3, ends: &[Vec3]) {
        for &p in ends {
            let d = p - origin;
            let len = d.length();
            if len < 1e-6 {
                continue;
            }
            let (log_odds, bumped) = (&mut self.log_odds, &self.bumped);
            self.lattice.walk(origin, d / len, 0.0, len, |v| {
                if !bumped[v] {
                    log_odds[v] = (log_odds[v] - PASS).max(-CLAMP);
                }
                true
            });
        }
    }

    /// Records whether the surface at each point looked textured.
    pub(crate) fn see_texture(&mut self, points: &[Vec3], textured: &[bool]) {
        for (&p, &t) in points.iter().zip(textured) {
            if let Some(v) = self.lattice.index(p) {
                let step = if t { TEXTURE_UP } else { -1 };
                self.texture[v] = (self.texture[v] + step).clamp(-TEXTURE_CLAMP, TEXTURE_CLAMP);
            }
        }
    }

    /// Distance (voxels) from each voxel to the nearest occupied or unknown.
    pub(crate) fn clearance(&self) -> Vec<u8> {
        distance_field(&self.lattice, |v| self.log_odds[v] >= 0)
    }

    /// Path lengths from `start` through flying space (`clearance` at least
    /// `clearance_voxels`), leaving it only within `escape_m` of the start.
    pub(crate) fn reach(&self, start: Vec3, clearance: &[u8]) -> Option<Reach> {
        let s = self.lattice.index(start)?;
        let mut dist = vec![f64::INFINITY; self.lattice.len()];
        let mut from = vec![usize::MAX; self.lattice.len()];
        let mut heap = BinaryHeap::new();
        dist[s] = 0.0;
        heap.push(Node(0.0, s));
        while let Some(Node(d, v)) = heap.pop() {
            if d > dist[v] {
                continue;
            }
            for (n, step) in self.lattice.neighbours(v) {
                let nd = d + step;
                let flyable = clearance[n] >= scale().clearance_voxels
                    || (nd <= scale().escape_m && self.is_free(n) && clearance[n] >= 1);
                if flyable && nd < dist[n] {
                    dist[n] = nd;
                    from[n] = v;
                    heap.push(Node(nd, n));
                }
            }
        }
        Some(Reach { dist, from })
    }

    fn update_frontier(&mut self) {
        let l = self.lattice;
        for v in 0..l.len() {
            self.frontier[v] = self.log_odds[v] == 0 && !self.given_up[v] && {
                let (i, j, k) = l.coords(v);
                let free = |a: usize| self.log_odds[a] < 0;
                (i > 0 && free(v - 1))
                    || (i + 1 < l.nx && free(v + 1))
                    || (j > 0 && free(v - l.nx))
                    || (j + 1 < l.ny && free(v + l.nx))
                    || (k > 0 && free(v - l.nx * l.ny))
                    || (k + 1 < l.nz && free(v + l.nx * l.ny))
            };
        }
    }

    fn update_surface_share(&mut self) {
        let l = self.lattice;
        let mut layers = vec![LAYER_PRIOR; l.ny];
        for (v, log_odds) in self.log_odds.iter().enumerate() {
            let (known, surface) = &mut layers[l.coords(v).1];
            *known += f64::from(u8::from(*log_odds != 0));
            *surface += f64::from(u8::from(*log_odds > 0));
        }
        self.surface_share = layers.iter().map(|(known, on)| on / known).collect();
    }

    /// The surface voxels drone `who` should find from a level body at
    /// `position` facing `yaw`. A ray runs through free voxels and on into
    /// unknown ones; each of those holds surface, and ends the ray, with its
    /// layer's share. A voxel counts once, for the first ray through it, and
    /// not if it was given up or promised to another drone.
    fn expected_surface(
        &mut self,
        camera: &CameraModel,
        position: Vec3,
        yaw: f64,
        who: usize,
    ) -> f64 {
        let mine = u8::try_from(who + 1).expect("fewer than 255 drones");
        self.epoch += 1;
        let l = self.lattice;
        let mut sum = 0.0;
        for (origin, dir) in view_rays(camera, position, yaw) {
            let mut goes_on = 1.0;
            l.walk(origin, dir, scale().camera_clear_m, scale().range_m, |v| {
                if self.log_odds[v] != 0 {
                    return self.log_odds[v] < 0;
                }
                let share = self.surface_share[l.coords(v).1];
                let open = self.claim[v] == 0 || self.claim[v] == mine;
                if self.stamp[v] != self.epoch && !self.given_up[v] && open {
                    self.stamp[v] = self.epoch;
                    sum += goes_on * share;
                }
                goes_on *= 1.0 - share;
                goes_on > RAY_ENDS
            });
        }
        sum
    }

    /// Distinct frontier voxels the camera sees from a level body at
    /// `position` facing `yaw`, and how many of its rays end on a known
    /// textured surface (something for the tracker to hold on to).
    fn gain(
        &mut self,
        camera: &CameraModel,
        position: Vec3,
        yaw: f64,
        who: usize,
        mut seen: Option<&mut Vec<usize>>,
    ) -> (usize, usize) {
        let mine = u8::try_from(who + 1).expect("fewer than 255 drones");
        self.epoch += 1;
        let mut count = 0;
        let mut textured = 0;
        for (origin, dir) in view_rays(camera, position, yaw) {
            self.lattice
                .walk(origin, dir, scale().camera_clear_m, scale().range_m, |v| {
                    if self.log_odds[v] < 0 {
                        return true;
                    }
                    if self.log_odds[v] > 0 && self.texture[v] > 0 {
                        textured += 1;
                    }
                    if self.frontier[v]
                        && self.stamp[v] != self.epoch
                        && (self.claim[v] == 0 || self.claim[v] == mine)
                    {
                        self.stamp[v] = self.epoch;
                        count += 1;
                        if let Some(seen) = seen.as_mut() {
                            seen.push(v);
                        }
                    }
                    false
                });
        }
        (count, textured)
    }

    /// Gives up what drone `who` was promised and has not seen, and frees
    /// the rest for the others.
    pub(crate) fn release(&mut self, who: usize) {
        if who >= self.promised.len() {
            return;
        }
        let mine = u8::try_from(who + 1).expect("fewer than 255 drones");
        for v in std::mem::take(&mut self.promised[who]) {
            if self.log_odds[v] == 0 {
                self.given_up[v] = true;
            }
            if self.claim[v] == mine {
                self.claim[v] = 0;
            }
        }
    }

    /// The best view for drone `who` from `position`, if any sees
    /// `min_gain_voxels` (of frontier no other drone was promised), at
    /// least `separation_m` from every point in `keep_off` (the other
    /// drones and where they are going), with its score. `score` compares
    /// them. The drone that goes there says so with [`Self::promise`].
    pub(crate) fn best_view(
        &mut self,
        camera: &CameraModel,
        position: Vec3,
        floor_y: f64,
        score: ViewScore,
        who: usize,
        keep_off: &[Vec3],
    ) -> Option<(f64, View)> {
        self.release(who);
        self.update_frontier();
        if score.counts_surface() {
            self.update_surface_share();
        }
        let clearance = self.clearance();
        let reach = self.reach(position, &clearance)?;
        let l = self.lattice;
        let mut best: Option<(f64, usize, View)> = None;
        for height in scale().candidate_heights_m {
            let Some(j) = l
                .index(Vec3::new(l.min.x, floor_y + height, l.min.z))
                .map(|v| l.coords(v).1)
            else {
                continue;
            };
            for k in (0..l.nz).step_by(scale().candidate_step) {
                for i in (0..l.nx).step_by(scale().candidate_step) {
                    let v = l.at(i, j, k);
                    if clearance[v] < scale().clearance_voxels {
                        continue;
                    }
                    let Some(path_m) = reach.distance_m(v) else {
                        continue;
                    };
                    let at = l.centre(v);
                    if (at - position).length() > scale().candidate_radius_m
                        || keep_off
                            .iter()
                            .any(|p| (*p - at).length() < scale().separation_m)
                    {
                        continue;
                    }
                    for h in 0..HEADINGS {
                        let yaw = std::f64::consts::TAU * h as f64 / HEADINGS as f64;
                        if self.tried.iter().any(|(p, y)| {
                            (*p - at).length() < scale().tried_radius_m
                                && wrap(y - yaw).abs() < TRIED_YAW_RAD
                        }) {
                            continue;
                        }
                        let (gain, textured) = self.gain(camera, at, yaw, who, None);
                        if gain < scale().min_gain_voxels {
                            continue;
                        }
                        let tracking = TRACKING_FLOOR
                            + (1.0 - TRACKING_FLOOR)
                                * (textured as f64 / TRACKING_RAYS as f64).min(1.0);
                        let surface_voxels = score
                            .counts_surface()
                            .then(|| self.expected_surface(camera, at, yaw, who));
                        let worth = surface_voxels.unwrap_or(gain as f64);
                        let utility = score.of(worth * tracking, path_m);
                        if best.as_ref().is_none_or(|b| utility > b.0) {
                            let view = View {
                                position: at,
                                yaw_rad: yaw,
                                gain_voxels: gain,
                                surface_voxels,
                                textured_rays: textured,
                                path: Vec::new(),
                            };
                            best = Some((utility, v, view));
                        }
                    }
                }
            }
        }
        let (utility, v, mut view) = best?;
        view.path = reach.path(v)?.into_iter().map(|p| l.centre(p)).collect();
        view.path[0] = position;
        Some((utility, view))
    }

    /// Drone `who` goes to `view`: what it will see there no longer counts
    /// for the others, and the view is not offered again.
    pub(crate) fn promise(&mut self, camera: &CameraModel, who: usize, view: &View) {
        let (at, yaw) = (view.position, view.yaw_rad);
        let mut promised = Vec::new();
        self.gain(camera, at, yaw, who, Some(&mut promised));
        let mine = u8::try_from(who + 1).expect("fewer than 255 drones");
        for &v in &promised {
            if self.claim[v] == 0 {
                self.claim[v] = mine;
            }
        }
        if self.promised.len() <= who {
            self.promised.resize(who + 1, Vec::new());
        }
        self.promised[who] = promised;
        self.tried.push((at, yaw));
    }

    /// Whether every voxel along `path` (from `from` on) is still free.
    pub(crate) fn path_clear(&self, path: &[Vec3], from: usize) -> bool {
        path.iter()
            .skip(from)
            .filter_map(|p| self.lattice.index(*p))
            .all(|v| !self.is_occupied(v))
    }

    /// Whether the straight way from `a` to `b` runs through free voxels
    /// with nothing occupied or unknown next to them.
    pub(crate) fn line_clear(&self, a: Vec3, b: Vec3) -> bool {
        let l = self.lattice;
        let steps = ((b - a).length() / (0.5 * scale().voxel_m)).ceil() as usize;
        (0..=steps).all(|s| {
            let p = a + (b - a) * (s as f64 / steps.max(1) as f64);
            (-1..=1).all(|i| {
                (-1..=1).all(|j| {
                    (-1..=1).all(|k| {
                        let next = Vec3::new(f64::from(i), f64::from(j), f64::from(k));
                        l.index(p + next * scale().voxel_m)
                            .is_some_and(|v| self.is_free(v))
                    })
                })
            })
        })
    }

    /// A path from `position` through flying space to `goal` (to the free
    /// voxel nearest it with room for the drone, within `slack_m`).
    pub(crate) fn path_to(&self, position: Vec3, goal: Vec3, slack_m: f64) -> Option<Vec<Vec3>> {
        self.paths_to(position, &[goal], slack_m).pop()?
    }

    /// [`Self::path_to`] each of `goals`, for little more than one costs.
    pub(crate) fn paths_to(
        &self,
        position: Vec3,
        goals: &[Vec3],
        slack_m: f64,
    ) -> Vec<Option<Vec<Vec3>>> {
        let clearance = self.clearance();
        let Some(reach) = self.reach(position, &clearance) else {
            return vec![None; goals.len()];
        };
        goals
            .iter()
            .map(|goal| self.path_within(&reach, &clearance, position, *goal, slack_m))
            .collect()
    }

    fn path_within(
        &self,
        reach: &Reach,
        clearance: &[u8],
        position: Vec3,
        goal: Vec3,
        slack_m: f64,
    ) -> Option<Vec<Vec3>> {
        let l = self.lattice;
        let r = (slack_m / scale().voxel_m).ceil() as i64;
        let g = l.index(goal)?;
        let (gi, gj, gk) = l.coords(g);
        let mut best: Option<(f64, usize)> = None;
        for a in -r..=r {
            for b in -r..=r {
                for c in -r..=r {
                    let (i, j, k) = (gi as i64 + a, gj as i64 + b, gk as i64 + c);
                    if i < 0 || j < 0 || k < 0 {
                        continue;
                    }
                    let (i, j, k) = (i as usize, j as usize, k as usize);
                    if i >= l.nx || j >= l.ny || k >= l.nz {
                        continue;
                    }
                    let v = l.at(i, j, k);
                    if clearance[v] < scale().clearance_voxels || reach.distance_m(v).is_none() {
                        continue;
                    }
                    let off = (l.centre(v) - goal).length();
                    if off <= slack_m && best.is_none_or(|b| off < b.0) {
                        best = Some((off, v));
                    }
                }
            }
        }
        let (_, v) = best?;
        let mut path: Vec<Vec3> = reach.path(v)?.into_iter().map(|p| l.centre(p)).collect();
        path[0] = position;
        Some(path)
    }

    /// The nearest reachable landing site from `position`, at least
    /// `separation_m` from every point in `keep_off`, with [`TRACKING_RAYS`]
    /// on textured surfaces in some heading once landed; without any, the
    /// one with the most. On a plain roof the camera sees that roof and the
    /// sky, and the VIO loses hold on the way down.
    pub(crate) fn landing_site(
        &mut self,
        camera: &CameraModel,
        position: Vec3,
        keep_off: &[Vec3],
    ) -> Option<Landing> {
        let clearance = self.clearance();
        let reach = self.reach(position, &clearance)?;
        let l = self.lattice;
        let mut sites = self.flat_tops(&reach, keep_off);
        sites.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut tried: Vec<Vec3> = Vec::new();
        let mut best: Option<(usize, f64, usize, usize)> = None;
        for (_, hover, surface) in sites {
            let at = l.centre(surface);
            if tried
                .iter()
                .any(|t| (*t - at).length() < LANDING_STEP_VOXELS * scale().voxel_m)
            {
                continue;
            }
            tried.push(at);
            let eye = at + Vec3::new(0.0, 1.5 * scale().voxel_m + scale().rest_height_m, 0.0);
            for h in 0..HEADINGS {
                let yaw = std::f64::consts::TAU * h as f64 / HEADINGS as f64;
                let rays = self.gain(camera, eye, yaw, 0, None).1;
                if best.is_none_or(|b| rays > b.0) {
                    best = Some((rays, yaw, hover, surface));
                }
            }
            if best.is_some_and(|b| b.0 >= TRACKING_RAYS) {
                break;
            }
        }
        let (textured_rays, yaw_rad, hover, surface) = best?;
        let mut path: Vec<Vec3> = reach
            .path(hover)?
            .into_iter()
            .map(|p| l.centre(p))
            .collect();
        path[0] = position;
        Some(Landing {
            site: l.centre(surface) + Vec3::new(0.0, 0.5 * scale().voxel_m, 0.0),
            path,
            yaw_rad,
            textured_rays,
        })
    }

    /// Flat tops within `reach` (occupied, free above, over the footprint),
    /// off `keep_off`: the path length to the point `landing_headroom_voxels`
    /// above, that voxel and the surface's.
    fn flat_tops(&self, reach: &Reach, keep_off: &[Vec3]) -> Vec<(f64, usize, usize)> {
        let l = self.lattice;
        let r = scale().landing_radius_voxels;
        let mut sites = Vec::new();
        for k in 0..l.nz {
            for i in 0..l.nx {
                for j in 0..l.ny.saturating_sub(scale().landing_headroom_voxels + 1) {
                    let hover = l.at(i, j + scale().landing_headroom_voxels, k);
                    let Some(path_m) = reach.distance_m(hover) else {
                        continue;
                    };
                    let flat = (-r..=r).all(|a| {
                        (-r..=r).all(|c| {
                            let (x, z) = (i as i64 + a, k as i64 + c);
                            if x < 0 || z < 0 || x as usize >= l.nx || z as usize >= l.nz {
                                return false;
                            }
                            let (x, z) = (x as usize, z as usize);
                            self.is_occupied(l.at(x, j, z))
                                && (1..=scale().landing_headroom_voxels)
                                    .all(|up| self.is_free(l.at(x, j + up, z)))
                        })
                    });
                    if flat
                        && !keep_off
                            .iter()
                            .any(|p| (*p - l.centre(hover)).length() < scale().separation_m)
                    {
                        sites.push((path_m, hover, l.at(i, j, k)));
                    }
                }
            }
        }
        sites
    }
}

pub(crate) fn wrap(angle: f64) -> f64 {
    (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAMERA: CameraModel = CameraModel {
        offset: Vec3::new(0.1, 0.0, 0.0),
        pitch_rad: 0.35,
        focal_px: 350.0,
        width: 640,
        height: 480,
    };

    /// A 4 x 2.5 x 4 m room, seen all round from its centre.
    fn room() -> (VoxelMap, Vec3) {
        let (map, eye, _) = room_points();
        (map, eye)
    }

    /// [`room`] and the surface points the camera saw.
    fn room_points() -> (VoxelMap, Vec3, Vec<Vec3>) {
        let lattice = Lattice::new(Vec3::new(-2.0, -0.05, -2.0), Vec3::new(2.0, 2.45, 2.0));
        let mut map = VoxelMap::new(lattice);
        let eye = Vec3::new(0.0, 1.2, 0.0);
        let mut points = Vec::new();
        for a in 0..360 {
            for e in -60..60 {
                let (az, el) = (f64::from(a).to_radians(), f64::from(e).to_radians());
                let d = Vec3::new(az.cos() * el.cos(), el.sin(), az.sin() * el.cos());
                // The first wall, floor or ceiling the ray meets.
                let t = [
                    (1.95 / d.x.abs()),
                    (1.95 / d.z.abs()),
                    if d.y < 0.0 { 1.2 / -d.y } else { 1.2 / d.y },
                ]
                .into_iter()
                .fold(f64::INFINITY, f64::min);
                points.push(eye + d * t);
            }
        }
        map.observe(eye, &points);
        (map, eye, points)
    }

    #[test]
    fn views_of_a_textured_wall_have_something_to_track() {
        let (mut map, eye, points) = room_points();
        // Only the +x wall has texture.
        let textured: Vec<bool> = points.iter().map(|p| p.x > 1.9).collect();
        map.see_texture(&points, &textured);
        let rays: Vec<usize> = (0..HEADINGS)
            .map(|h| {
                let yaw = std::f64::consts::TAU * h as f64 / HEADINGS as f64;
                map.gain(&CAMERA, eye, yaw, 0, None).1
            })
            .collect();
        assert!(rays.iter().any(|&r| r >= TRACKING_RAYS), "{rays:?}");
        assert!(rays.contains(&0), "{rays:?}");
    }

    #[test]
    fn the_room_is_flyable_and_paths_stay_clear_of_walls() {
        let (map, eye) = room();
        let clearance = map.clearance();
        let reach = map.reach(eye, &clearance).expect("reach");
        let goal = map.lattice.index(Vec3::new(1.4, 0.8, -1.4)).expect("goal");
        let path = reach.path(goal).expect("a path to the corner");
        for v in &path[1..] {
            assert!(clearance[*v] >= scale().clearance_voxels);
        }
        // Not within clearance of a wall.
        let wall = map.lattice.index(Vec3::new(1.85, 1.0, 0.0)).expect("wall");
        assert!(reach.distance_m(wall).is_none());
    }

    #[test]
    fn a_path_back_ends_near_the_goal_or_not_at_all() {
        let (map, eye) = room();
        // A corner in flying space: the path ends within the slack of it.
        let corner = Vec3::new(1.3, 0.9, -1.3);
        let path = map.path_to(eye, corner, 0.2).expect("a path to the corner");
        assert_eq!(path[0], eye);
        assert!((path[path.len() - 1] - corner).length() <= 0.2);
        // Inside a wall: nothing within the slack is flyable.
        assert!(map.path_to(eye, Vec3::new(1.97, 1.0, 0.0), 0.1).is_none());
    }

    #[test]
    fn a_bump_blocks_the_way_and_rays_do_not_clear_it() {
        let (mut map, eye) = room();
        let goal = map.lattice.index(Vec3::new(1.4, 0.8, -1.4)).expect("goal");
        let bump = Vec3::new(0.7, 0.8, -0.7);
        map.mark_bump(bump, 0.15);
        // The camera looks straight through it again, as through the back
        // of a surface it cannot see.
        for _ in 0..60 {
            map.observe(eye, &[Vec3::new(1.85, 0.8, -1.85)]);
        }
        let v = map.lattice.index(bump).expect("bump");
        assert!(map.is_occupied(v));
        let clearance = map.clearance();
        let reach = map.reach(eye, &clearance).expect("reach");
        let path = reach.path(goal).expect("a way round");
        for &v in &path {
            assert!(
                (map.lattice.centre(v) - bump).length() > 0.3,
                "the path goes round the bump"
            );
        }
    }

    #[test]
    fn a_seen_room_offers_no_view_and_the_floor_is_a_landing_site() {
        let (mut map, eye) = room();
        // Everything inside was seen; only slivers can remain.
        let view = map.best_view(&CAMERA, eye, 0.0, scale().view_score, 0, &[]);
        assert!(view.is_none_or(|(_, v)| v.gain_voxels < 200));
        let landing = map.landing_site(&CAMERA, eye, &[]).expect("a landing site");
        let site = landing.site;
        assert!(site.y.abs() < 0.11, "lands on the floor: {site:?}");
        assert!(landing.path.len() >= 2);
    }

    #[test]
    fn a_landing_faces_the_wall_with_texture() {
        let (mut map, eye, points) = room_points();
        // Only the +x wall (yaw 0) has texture.
        let textured: Vec<bool> = points.iter().map(|p| p.x > 1.9).collect();
        map.see_texture(&points, &textured);
        let landing = map.landing_site(&CAMERA, eye, &[]).expect("a landing site");
        assert!(landing.textured_rays >= TRACKING_RAYS);
        assert!(wrap(landing.yaw_rad).abs() < 1.0, "{}", landing.yaw_rad);
    }

    #[test]
    fn an_unseen_half_draws_the_view() {
        let lattice = Lattice::new(Vec3::new(-2.0, -0.05, -2.0), Vec3::new(2.0, 2.45, 2.0));
        let mut map = VoxelMap::new(lattice);
        map.assume_free(Vec3::new(0.0, 0.0, 0.0), 0.8, 0.0, 2.0);
        let (_, view) = map
            .best_view(
                &CAMERA,
                Vec3::new(0.0, 1.1, 0.0),
                0.0,
                scale().view_score,
                0,
                &[],
            )
            .expect("a view of the unknown");
        assert!(view.gain_voxels >= scale().min_gain_voxels);
    }

    #[test]
    fn unknown_voxels_count_by_how_often_their_height_holds_surface() {
        let lattice = Lattice::new(Vec3::new(-2.0, -0.05, -2.0), Vec3::new(2.0, 2.45, 2.0));
        let mut map = VoxelMap::new(lattice);
        let eye = Vec3::new(0.0, 1.1, 0.0);
        map.assume_free(Vec3::new(0.0, 0.0, 0.0), 0.8, 0.0, 2.0);
        let mut worth = |share: f64| {
            map.surface_share = vec![share; lattice.ny];
            map.expected_surface(&CAMERA, eye, 0.0, 0)
        };
        let (none, few, many) = (worth(0.0), worth(0.01), worth(0.1));
        assert_eq!(none, 0.0, "empty air is worth nothing");
        assert!(few > 0.0 && many > 2.0 * few, "{few} {many}");
        // Certain to end on the first unknown voxel: the frontier, and those a
        // ray reaches across an edge.
        map.surface_share = vec![1.0; lattice.ny];
        map.update_frontier();
        let first = map.expected_surface(&CAMERA, eye, 0.0, 0);
        let frontier = map.gain(&CAMERA, eye, 0.0, 0, None).0 as f64;
        assert!(
            first >= frontier && first < 1.5 * frontier,
            "{first} {frontier}"
        );
        // Promised to the first drone, they are worth nothing to the second.
        let (_, view) = map
            .best_view(
                &CAMERA,
                eye,
                0.0,
                ViewScore::Rate { overhead_m: 1.0 },
                0,
                &[],
            )
            .expect("a view of the unknown");
        assert!(view.surface_voxels.is_some_and(|n| n > 0.0));
        map.promise(&CAMERA, 0, &view);
        let (at, yaw) = (view.position, view.yaw_rad);
        let first = map.expected_surface(&CAMERA, at, yaw, 0);
        assert!(map.expected_surface(&CAMERA, at, yaw, 1) < first);
    }

    #[test]
    fn a_layer_with_walls_has_a_larger_share_than_the_air_above() {
        let (mut map, _) = room();
        map.update_surface_share();
        let layer = |y: f64| {
            let v = map.lattice.index(Vec3::new(0.0, y, 0.0)).expect("inside");
            map.surface_share[map.lattice.coords(v).1]
        };
        assert!(layer(0.0) > 2.0 * layer(1.0), "the floor against the room");
        assert!(layer(1.0) > 0.0 && layer(1.0) < 0.5);
        let blank = VoxelMap::new(map.lattice);
        assert!(blank.surface_share.is_empty(), "only when a score asks");
    }

    #[test]
    fn the_largest_region_leaves_out_a_walled_yard() {
        let l = Lattice::new(Vec3::ZERO, Vec3::new(2.0, 0.3, 1.0));
        // A wall across x = 0.55 closes the smaller end off.
        let open = |v: usize| l.coords(v).0 != 5;
        let region = largest_region(&l, open);
        let at = |x: f64| region[l.index(Vec3::new(x, 0.15, 0.5)).unwrap()];
        assert!(at(1.5) && !at(0.55) && !at(0.25));
        // With a gap in the wall it is one region.
        let gap = |v: usize| l.coords(v).0 != 5 || l.coords(v).2 == 9;
        assert!(largest_region(&l, gap)[l.index(Vec3::new(0.25, 0.15, 0.5)).unwrap()]);
    }

    #[test]
    fn a_second_drone_does_not_count_what_the_first_was_promised() {
        let lattice = Lattice::new(Vec3::new(-2.0, -0.05, -2.0), Vec3::new(2.0, 2.45, 2.0));
        let mut map = VoxelMap::new(lattice);
        map.assume_free(Vec3::new(0.0, 0.0, 0.0), 0.8, 0.0, 2.0);
        let eye = Vec3::new(0.0, 1.1, 0.0);
        let mut best = || {
            map.best_view(&CAMERA, eye, 0.0, scale().view_score, 0, &[])
                .expect("a view for the first drone")
                .1
        };
        let first = best();
        // Only looked up, not promised: it is still on offer.
        assert_eq!(best().position, first.position);
        map.promise(&CAMERA, 0, &first);
        let (for_first, _) = map.gain(&CAMERA, first.position, first.yaw_rad, 0, None);
        let (for_second, _) = map.gain(&CAMERA, first.position, first.yaw_rad, 1, None);
        assert_eq!(for_first, first.gain_voxels);
        assert_eq!(
            for_second, 0,
            "the first drone's view holds nothing for the second"
        );
        // The second drone keeps off the first and its view.
        let second = map.best_view(&CAMERA, eye, 0.0, scale().view_score, 1, &[first.position]);
        assert!(second
            .is_none_or(|(_, v)| (v.position - first.position).length() >= scale().separation_m));
        // Released, the first drone's promise counts for the second again.
        map.release(0);
        let (after, _) = map.gain(&CAMERA, first.position, first.yaw_rad, 1, None);
        assert_eq!(after, first.gain_voxels);
    }
}
