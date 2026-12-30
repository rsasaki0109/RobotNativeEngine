//! Triangle meshes in the scene: a bounding-volume hierarchy for the LiDAR's rays, and a 2D
//! occupancy grid of what the platform would run into.
//!
//! Everything here is z-up and in metres, like the rest of the crate. Vertices are stored as
//! `f32` (a scene of a million triangles is 36 MB) and intersected in `f64`.

/// A triangle mesh with a material index per triangle.
#[derive(Clone, Debug, Default)]
pub struct MeshInput {
    /// Vertex positions, x y z per vertex, z-up, in metres.
    pub positions: Vec<f32>,
    /// Three vertex indices per triangle.
    pub indices: Vec<u32>,
    /// One material index per triangle (into the materials given with the mesh), or empty for
    /// material 0 everywhere.
    pub materials: Vec<u16>,
}

impl MeshInput {
    /// Checks the indices against the positions and the material count.
    pub fn validate(&self, material_count: usize) -> Result<(), String> {
        if !self.positions.len().is_multiple_of(3) {
            return Err("mesh: positions must be x y z triples".into());
        }
        if !self.indices.len().is_multiple_of(3) {
            return Err("mesh: indices must come three per triangle".into());
        }
        let vertices = self.positions.len() / 3;
        if let Some(bad) = self.indices.iter().find(|&&i| i as usize >= vertices) {
            return Err(format!("mesh: index {bad} is past the {vertices} vertices"));
        }
        if let Some(bad) = self.positions.iter().find(|p| !p.is_finite()) {
            return Err(format!("mesh: a position is not finite ({bad})"));
        }
        let triangles = self.indices.len() / 3;
        if !self.materials.is_empty() {
            if self.materials.len() != triangles {
                return Err(format!(
                    "mesh: {} material indices for {triangles} triangles",
                    self.materials.len()
                ));
            }
            if let Some(bad) = self
                .materials
                .iter()
                .find(|&&m| m as usize >= material_count.max(1))
            {
                return Err(format!(
                    "mesh: material {bad} is past the {material_count} materials"
                ));
            }
        }
        Ok(())
    }
}

// A node of the binary hierarchy the build makes, before it is collapsed into `Wide`s.
#[derive(Clone, Copy, Debug)]
struct Node {
    min: [f32; 3],
    max: [f32; 3],
    // A leaf: `count` triangles of `order` from `first`. An inner node (count 0): children
    // `first` and `first + 1`.
    first: u32,
    count: u32,
}

const WIDTH: usize = 4;

/// A node of the hierarchy the rays visit: up to four children, whose boxes are laid out so that
/// one ray is tested against all of them at once.
#[derive(Clone, Copy, Debug)]
struct Wide {
    // Per axis, the children's bounds, grown by `SLACK` (an unused child's are empty: +inf, -inf).
    min: [[f32; WIDTH]; 3],
    max: [[f32; WIDTH]; 3],
    // A leaf child (count above 0): `count` triangles from `first`. Otherwise a `Wide` at `first`.
    first: [u32; WIDTH],
    count: [u32; WIDTH],
}

/// The boxes are tested in `f32` and the triangles in `f64`. Each box is grown by this many metres,
/// plus `SLACK_PER_M` for each metre its farthest coordinate is from the origin, so that rounding
/// never loses a box the exact ray touches.
const SLACK_M: f32 = 1e-4;
const SLACK_PER_M: f32 = 1e-6;

/// The triangles and their hierarchy.
#[derive(Clone, Debug, Default)]
pub struct TriMesh {
    // Three vertices per triangle, in the order of `order`'s leaves.
    tris: Vec<[[f32; 3]; 3]>,
    // The original triangle index of each entry of `tris` (ties go to the lower one).
    ids: Vec<u32>,
    materials: Vec<u16>,
    nodes: Vec<Wide>,
    top_m: f64,
}

/// The traversal's pending children (first, count, as in [`Wide`]) with the distance at which the
/// ray enters each. The first ones
/// are kept in place, so that a ray allocates nothing; a tree deeper than that spills to the heap.
struct Stack {
    near: [(u32, u32, f32); 64],
    len: usize,
    spill: Vec<(u32, u32, f32)>,
}

impl Stack {
    fn new() -> Self {
        Self {
            near: [(0, 0, 0.0); 64],
            len: 0,
            spill: Vec::new(),
        }
    }

    fn push(&mut self, child: (u32, u32, f32)) {
        if self.len < self.near.len() {
            self.near[self.len] = child;
            self.len += 1;
        } else {
            self.spill.push(child);
        }
    }

    fn pop(&mut self) -> Option<(u32, u32, f32)> {
        if let Some(top) = self.spill.pop() {
            return Some(top);
        }
        self.len = self.len.checked_sub(1)?;
        Some(self.near[self.len])
    }
}

const LEAF_SIZE: usize = 4;
const BINS: usize = 12;

fn grow(min: &mut [f32; 3], max: &mut [f32; 3], p: [f32; 3]) {
    for k in 0..3 {
        min[k] = min[k].min(p[k]);
        max[k] = max[k].max(p[k]);
    }
}

fn area(min: [f32; 3], max: [f32; 3]) -> f32 {
    let e = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
    if e[0] < 0.0 {
        return 0.0;
    }
    2.0 * (e[0] * e[1] + e[1] * e[2] + e[2] * e[0])
}

impl TriMesh {
    /// Builds the hierarchy over `input`'s triangles (degenerate ones are dropped).
    pub fn new(input: &MeshInput) -> Self {
        let p = &input.positions;
        let vertex = |i: u32| {
            let i = i as usize * 3;
            [p[i], p[i + 1], p[i + 2]]
        };
        let mut tris = Vec::with_capacity(input.indices.len() / 3);
        let mut ids = Vec::with_capacity(tris.capacity());
        let mut materials = Vec::with_capacity(tris.capacity());
        for (t, idx) in input.indices.chunks_exact(3).enumerate() {
            let v = [vertex(idx[0]), vertex(idx[1]), vertex(idx[2])];
            let e1 = sub32(v[1], v[0]);
            let e2 = sub32(v[2], v[0]);
            let n = cross(
                [e1[0] as f64, e1[1] as f64, e1[2] as f64],
                [e2[0] as f64, e2[1] as f64, e2[2] as f64],
            );
            if n[0] * n[0] + n[1] * n[1] + n[2] * n[2] <= 1e-18 {
                continue;
            }
            tris.push(v);
            ids.push(t as u32);
            materials.push(input.materials.get(t).copied().unwrap_or(0));
        }
        let mut mesh = Self {
            tris,
            ids,
            materials,
            nodes: Vec::new(),
            top_m: 0.0,
        };
        if !mesh.tris.is_empty() {
            mesh.build();
        }
        mesh
    }

    /// The number of triangles kept.
    pub fn len(&self) -> usize {
        self.tris.len()
    }

    /// The highest vertex's height (0 with no triangles), in metres.
    pub fn top_m(&self) -> f64 {
        self.top_m
    }

    /// Whether there are no triangles.
    pub fn is_empty(&self) -> bool {
        self.tris.is_empty()
    }

    fn build(&mut self) {
        let n = self.tris.len();
        let centroids: Vec<[f32; 3]> = self
            .tris
            .iter()
            .map(|t| {
                [
                    (t[0][0] + t[1][0] + t[2][0]) / 3.0,
                    (t[0][1] + t[1][1] + t[2][1]) / 3.0,
                    (t[0][2] + t[1][2] + t[2][2]) / 3.0,
                ]
            })
            .collect();
        let mut order: Vec<u32> = (0..n as u32).collect();
        let mut nodes = vec![Node {
            min: [0.0; 3],
            max: [0.0; 3],
            first: 0,
            count: n as u32,
        }];
        // (node, start, end) still to split.
        let mut todo = vec![(0usize, 0usize, n)];
        while let Some((node, start, end)) = todo.pop() {
            let mut min = [f32::INFINITY; 3];
            let mut max = [f32::NEG_INFINITY; 3];
            let mut cmin = [f32::INFINITY; 3];
            let mut cmax = [f32::NEG_INFINITY; 3];
            for &t in &order[start..end] {
                for v in self.tris[t as usize] {
                    grow(&mut min, &mut max, v);
                }
                grow(&mut cmin, &mut cmax, centroids[t as usize]);
            }
            nodes[node].min = min;
            nodes[node].max = max;
            let count = end - start;
            if count <= LEAF_SIZE {
                nodes[node].first = start as u32;
                nodes[node].count = count as u32;
                continue;
            }
            // Binned surface-area heuristic over the three axes.
            let bin_of = |t: u32, axis: usize| {
                let extent = cmax[axis] - cmin[axis];
                (((centroids[t as usize][axis] - cmin[axis]) / extent * BINS as f32) as usize)
                    .min(BINS - 1)
            };
            let mut best = (f32::INFINITY, 0usize, 0usize);
            for axis in 0..3 {
                if cmax[axis] - cmin[axis] <= 0.0 {
                    continue;
                }
                let mut bin_count = [0usize; BINS];
                let mut bin_min = [[f32::INFINITY; 3]; BINS];
                let mut bin_max = [[f32::NEG_INFINITY; 3]; BINS];
                for &t in &order[start..end] {
                    let b = bin_of(t, axis);
                    bin_count[b] += 1;
                    for v in self.tris[t as usize] {
                        grow(&mut bin_min[b], &mut bin_max[b], v);
                    }
                }
                for split in 1..BINS {
                    let (mut lmin, mut lmax) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
                    let (mut rmin, mut rmax) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
                    let (mut lc, mut rc) = (0, 0);
                    for b in 0..BINS {
                        if bin_count[b] == 0 {
                            continue;
                        }
                        if b < split {
                            lc += bin_count[b];
                            grow(&mut lmin, &mut lmax, bin_min[b]);
                            grow(&mut lmin, &mut lmax, bin_max[b]);
                        } else {
                            rc += bin_count[b];
                            grow(&mut rmin, &mut rmax, bin_min[b]);
                            grow(&mut rmin, &mut rmax, bin_max[b]);
                        }
                    }
                    if lc == 0 || rc == 0 {
                        continue;
                    }
                    let cost = area(lmin, lmax) * lc as f32 + area(rmin, rmax) * rc as f32;
                    if cost < best.0 {
                        best = (cost, split, axis);
                    }
                }
            }
            let mid = if best.0.is_finite() {
                // Stable partition, so the build does not depend on anything but the input.
                let (left, right): (Vec<u32>, Vec<u32>) = order[start..end]
                    .iter()
                    .partition(|&&t| bin_of(t, best.2) < best.1);
                let m = start + left.len();
                order[start..m].copy_from_slice(&left);
                order[m..end].copy_from_slice(&right);
                m
            } else {
                start + count / 2
            };
            let left = nodes.len();
            for _ in 0..2 {
                nodes.push(Node {
                    min: [0.0; 3],
                    max: [0.0; 3],
                    first: 0,
                    count: 0,
                });
            }
            nodes[node].first = left as u32;
            nodes[node].count = 0;
            todo.push((left, start, mid));
            todo.push((left + 1, mid, end));
        }
        self.tris = order.iter().map(|&t| self.tris[t as usize]).collect();
        self.ids = order.iter().map(|&t| self.ids[t as usize]).collect();
        self.materials = order.iter().map(|&t| self.materials[t as usize]).collect();
        self.top_m = nodes[0].max[2] as f64;
        self.collapse(&nodes);
    }

    /// Makes the four-wide hierarchy of the binary one: each node takes in its largest inner
    /// children's children until it has four.
    fn collapse(&mut self, binary: &[Node]) {
        let empty = Wide {
            min: [[f32::INFINITY; WIDTH]; 3],
            max: [[f32::NEG_INFINITY; WIDTH]; 3],
            first: [0; WIDTH],
            count: [0; WIDTH],
        };
        self.nodes.push(empty);
        // (wide node to fill, binary node it stands for).
        let mut todo = vec![(0usize, 0usize)];
        while let Some((wide, node)) = todo.pop() {
            let mut children = vec![node];
            while children.len() < WIDTH {
                let inner = (0..children.len())
                    .filter(|&c| binary[children[c]].count == 0)
                    .max_by(|&a, &b| {
                        let area_of =
                            |c: usize| area(binary[children[c]].min, binary[children[c]].max);
                        area_of(a).total_cmp(&area_of(b))
                    });
                let Some(c) = inner else { break };
                let first = binary[children[c]].first as usize;
                children[c] = first;
                children.push(first + 1);
            }
            for (slot, &child) in children.iter().enumerate() {
                let b = &binary[child];
                for k in 0..3 {
                    let slack = SLACK_M + SLACK_PER_M * b.min[k].abs().max(b.max[k].abs());
                    self.nodes[wide].min[k][slot] = b.min[k] - slack;
                    self.nodes[wide].max[k][slot] = b.max[k] + slack;
                }
                self.nodes[wide].count[slot] = b.count;
                self.nodes[wide].first[slot] = if b.count > 0 {
                    b.first
                } else {
                    self.nodes.push(empty);
                    todo.push((self.nodes.len() - 1, child));
                    self.nodes.len() as u32 - 1
                };
            }
        }
    }

    /// The nearest triangle along the unit ray within `max_t`: distance, unit normal facing the
    /// ray, material index and original triangle index. Equal distances go to the lower
    /// triangle index.
    pub fn nearest(
        &self,
        o: [f64; 3],
        d: [f64; 3],
        max_t: f64,
    ) -> Option<(f64, [f64; 3], u16, u32)> {
        if self.nodes.is_empty() {
            return None;
        }
        let ray = BoxRay::new(o, d);
        let mut best: Option<(f64, usize)> = None;
        let mut limit = max_t;
        // `limit` for the boxes: rounded up.
        let mut reach = round_up(limit);
        let mut stack = Stack::new();
        stack.push((0, 0, 0.0));
        while let Some((first, count, entry)) = stack.pop() {
            // A hit found since the child was pushed can be nearer than the child.
            if entry > reach {
                continue;
            }
            if count > 0 {
                for k in first as usize..(first + count) as usize {
                    if let Some(t) = intersect(&self.tris[k], o, d) {
                        let better = match best {
                            None => t <= limit,
                            Some((bt, bk)) => t < bt || (t == bt && self.ids[k] < self.ids[bk]),
                        };
                        if better {
                            best = Some((t, k));
                            limit = t;
                            reach = round_up(limit);
                        }
                    }
                }
                continue;
            }
            let node = &self.nodes[first as usize];
            let (enter, leave) = ray.enter_leave(node, reach);
            // The children hit, farthest first, so that the nearest is popped next.
            let mut hit = [(0u32, 0u32, 0.0f32); WIDTH];
            let mut hits = 0;
            for slot in 0..WIDTH {
                if enter[slot] <= leave[slot] {
                    let mut at = hits;
                    while at > 0 && hit[at - 1].2 < enter[slot] {
                        hit[at] = hit[at - 1];
                        at -= 1;
                    }
                    hit[at] = (node.first[slot], node.count[slot], enter[slot]);
                    hits += 1;
                }
            }
            for &child in &hit[..hits] {
                stack.push(child);
            }
        }
        best.map(|(t, k)| {
            let v = self.tris[k];
            let e1 = sub64(v[1], v[0]);
            let e2 = sub64(v[2], v[0]);
            let mut n = cross(e1, e2);
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            n = [n[0] / len, n[1] / len, n[2] / len];
            if n[0] * d[0] + n[1] * d[1] + n[2] * d[2] > 0.0 {
                n = [-n[0], -n[1], -n[2]];
            }
            (t, n, self.materials[k], self.ids[k])
        })
    }

    /// The same as [`TriMesh::nearest`], by testing every triangle.
    #[cfg(test)]
    pub fn nearest_brute(&self, o: [f64; 3], d: [f64; 3], max_t: f64) -> Option<(f64, u32)> {
        let mut best: Option<(f64, u32)> = None;
        for (k, tri) in self.tris.iter().enumerate() {
            if let Some(t) = intersect(tri, o, d) {
                if t <= max_t && best.is_none_or(|(bt, bi)| t < bt || (t == bt && self.ids[k] < bi))
                {
                    best = Some((t, self.ids[k]));
                }
            }
        }
        best
    }

    /// Every triangle, for the occupancy grid.
    pub fn triangles(&self) -> &[[[f32; 3]; 3]] {
        &self.tris
    }
}

fn sub32(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn sub64(a: [f32; 3], b: [f32; 3]) -> [f64; 3] {
    [
        a[0] as f64 - b[0] as f64,
        a[1] as f64 - b[1] as f64,
        a[2] as f64 - b[2] as f64,
    ]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The next `f32` at or above `v`, or one above that (`v` at least 0).
fn round_up(v: f64) -> f32 {
    (v * (1.0 + 2.5e-7)) as f32
}

/// A ray as the box tests take it.
struct BoxRay {
    o: [f32; 3],
    inv: [f32; 3],
    // Per axis, whether the ray runs towards lower coordinates and so enters a box at its max.
    down: [bool; 3],
}

impl BoxRay {
    fn new(o: [f64; 3], d: [f64; 3]) -> Self {
        // A direction parallel to an axis plane is tilted by less than the boxes' slack over any
        // range here, which keeps the products below finite.
        let inv = d.map(|c| {
            let c = if c.abs() < 1e-9 {
                1e-9f64.copysign(c)
            } else {
                c
            };
            (1.0 / c) as f32
        });
        Self {
            o: o.map(|c| c as f32),
            inv,
            down: d.map(|c| c.is_sign_negative()),
        }
    }

    /// Where the ray enters (at least 0) and leaves (at most `reach`) each child's box; it misses
    /// those it would leave before entering.
    #[inline(always)]
    fn enter_leave(&self, node: &Wide, reach: f32) -> ([f32; WIDTH], [f32; WIDTH]) {
        let mut enter = [0.0f32; WIDTH];
        let mut leave = [reach; WIDTH];
        for k in 0..3 {
            let (near, far) = if self.down[k] {
                (&node.max[k], &node.min[k])
            } else {
                (&node.min[k], &node.max[k])
            };
            for i in 0..WIDTH {
                let a = (near[i] - self.o[k]) * self.inv[k];
                enter[i] = if a > enter[i] { a } else { enter[i] };
                let b = (far[i] - self.o[k]) * self.inv[k];
                leave[i] = if b < leave[i] { b } else { leave[i] };
            }
        }
        (enter, leave)
    }
}

/// Möller-Trumbore, two-sided: the distance to the triangle, if ahead of the origin.
fn intersect(tri: &[[f32; 3]; 3], o: [f64; 3], d: [f64; 3]) -> Option<f64> {
    let v0 = [tri[0][0] as f64, tri[0][1] as f64, tri[0][2] as f64];
    let e1 = sub64(tri[1], tri[0]);
    let e2 = sub64(tri[2], tri[0]);
    let p = cross(d, e2);
    let det = e1[0] * p[0] + e1[1] * p[1] + e1[2] * p[2];
    if det.abs() < 1e-14 {
        return None;
    }
    let inv = 1.0 / det;
    let s = [o[0] - v0[0], o[1] - v0[1], o[2] - v0[2]];
    let u = (s[0] * p[0] + s[1] * p[1] + s[2] * p[2]) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = cross(s, e1);
    let v = (d[0] * q[0] + d[1] * q[1] + d[2] * q[2]) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]) * inv;
    (t > 1e-9).then_some(t)
}

/// What the platform cannot pass through: for each cell of a 0.1 m grid over the ground plan, the
/// height ranges the mesh's walls cover there.
///
/// Only steep triangles count (those that do not face up or down within `max_slope_deg`): floors,
/// ramps, table tops and ceilings are surfaces to stand on or pass under, and their sides are what
/// stops the platform. A thin horizontal plate with no sides therefore stops nothing. Each steep
/// triangle is clipped to every cell it crosses, and the clipped piece's height range is kept, so
/// [`Occupancy::blocks`] can ask about any band of heights, such as the one between a ramp's
/// surface and the top of the platform standing on it.
#[derive(Clone, Debug, Default)]
pub struct Occupancy {
    origin: [f64; 2],
    cell_m: f64,
    dims: [usize; 2],
    // Cell c's height ranges are ranges[starts[c]..starts[c + 1]], sorted and merged.
    starts: Vec<u32>,
    ranges: Vec<[f32; 2]>,
}

/// Edge of an occupancy cell, in metres.
pub const OCCUPANCY_CELL_M: f64 = 0.1;

impl Occupancy {
    /// The height ranges of `mesh`'s steep triangles, cell by cell.
    pub fn new(mesh: &TriMesh, max_slope_deg: f64) -> Self {
        let cos_slope = max_slope_deg.to_radians().cos();
        let steep: Vec<[[f64; 3]; 3]> = mesh
            .triangles()
            .iter()
            .map(|t| t.map(|v| [v[0] as f64, v[1] as f64, v[2] as f64]))
            .filter(|t| {
                let n = cross(
                    [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]],
                    [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]],
                );
                let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                n[2].abs() < cos_slope * len
            })
            .collect();
        if steep.is_empty() {
            return Self::default();
        }
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for t in &steep {
            for v in t {
                lo = [lo[0].min(v[0]), lo[1].min(v[1])];
                hi = [hi[0].max(v[0]), hi[1].max(v[1])];
            }
        }
        let cell_m = OCCUPANCY_CELL_M;
        let origin = [lo[0] - cell_m, lo[1] - cell_m];
        let dims = [
            ((hi[0] - origin[0]) / cell_m).ceil() as usize + 2,
            ((hi[1] - origin[1]) / cell_m).ceil() as usize + 2,
        ];
        // (cell, z0, z1) of every clipped piece.
        let mut pieces: Vec<(u32, f32, f32)> = Vec::new();
        for t in &steep {
            let cell_of = |v: f64, k: usize| ((v - origin[k]) / cell_m).floor() as usize;
            let (mut bx0, mut by0, mut bx1, mut by1) = (usize::MAX, usize::MAX, 0, 0);
            for v in t {
                bx0 = bx0.min(cell_of(v[0], 0));
                by0 = by0.min(cell_of(v[1], 1));
                bx1 = bx1.max(cell_of(v[0], 0));
                by1 = by1.max(cell_of(v[1], 1));
            }
            for cy in by0..=by1.min(dims[1] - 1) {
                for cx in bx0..=bx1.min(dims[0] - 1) {
                    let x0 = origin[0] + cx as f64 * cell_m;
                    let y0 = origin[1] + cy as f64 * cell_m;
                    if let Some((z0, z1)) = clip_to_cell(t, x0, y0, cell_m) {
                        pieces.push(((cy * dims[0] + cx) as u32, z0 as f32, z1 as f32));
                    }
                }
            }
        }
        pieces.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let mut starts = vec![0u32; dims[0] * dims[1] + 1];
        let mut ranges: Vec<[f32; 2]> = Vec::new();
        let mut i = 0;
        for (cell, start) in starts.iter_mut().take(dims[0] * dims[1]).enumerate() {
            *start = ranges.len() as u32;
            let first = ranges.len();
            while i < pieces.len() && pieces[i].0 as usize == cell {
                let (_, z0, z1) = pieces[i];
                let merge = ranges.len() > first && ranges.last().is_some_and(|l| z0 <= l[1]);
                if let (true, Some(last)) = (merge, ranges.last_mut()) {
                    last[1] = last[1].max(z1);
                } else {
                    ranges.push([z0, z1]);
                }
                i += 1;
            }
        }
        starts[dims[0] * dims[1]] = ranges.len() as u32;
        Self {
            origin,
            cell_m,
            dims,
            starts,
            ranges,
        }
    }

    /// Whether a wall comes within `radius` of (x, y) somewhere between the heights `z0` and `z1`.
    pub fn blocks(&self, x: f64, y: f64, radius: f64, z0: f64, z1: f64) -> bool {
        if self.ranges.is_empty() {
            return false;
        }
        let c = self.cell_m;
        let cx0 = ((x - radius - self.origin[0]) / c).floor().max(0.0) as usize;
        let cy0 = ((y - radius - self.origin[1]) / c).floor().max(0.0) as usize;
        let cx1 = ((x + radius - self.origin[0]) / c).floor();
        let cy1 = ((y + radius - self.origin[1]) / c).floor();
        if cx1 < 0.0 || cy1 < 0.0 {
            return false;
        }
        let cx1 = (cx1 as usize).min(self.dims[0] - 1);
        let cy1 = (cy1 as usize).min(self.dims[1] - 1);
        for cy in cy0..=cy1 {
            for cx in cx0..=cx1 {
                let cell = cy * self.dims[0] + cx;
                let ranges =
                    &self.ranges[self.starts[cell] as usize..self.starts[cell + 1] as usize];
                if !ranges
                    .iter()
                    .any(|r| (r[1] as f64) > z0 && (r[0] as f64) < z1)
                {
                    continue;
                }
                // The cell's nearest point to the centre.
                let x0 = self.origin[0] + cx as f64 * c;
                let y0 = self.origin[1] + cy as f64 * c;
                let nx = x.clamp(x0, x0 + c);
                let ny = y.clamp(y0, y0 + c);
                if (nx - x).hypot(ny - y) < radius {
                    return true;
                }
            }
        }
        false
    }

    /// How many cells hold a wall.
    #[cfg(test)]
    pub fn count(&self) -> usize {
        self.starts.windows(2).filter(|w| w[1] > w[0]).count()
    }
}

/// The height range of the part of a triangle over the square cell from (x0, y0), if any part is.
fn clip_to_cell(t: &[[f64; 3]; 3], x0: f64, y0: f64, size: f64) -> Option<(f64, f64)> {
    let mut poly: Vec<[f64; 3]> = t.to_vec();
    // Keep x >= x0, x <= x0 + size, y >= y0, y <= y0 + size, in turn.
    for (axis, bound, keep_above) in [
        (0, x0, true),
        (0, x0 + size, false),
        (1, y0, true),
        (1, y0 + size, false),
    ] {
        let inside = |p: &[f64; 3]| {
            if keep_above {
                p[axis] >= bound
            } else {
                p[axis] <= bound
            }
        };
        let mut out = Vec::with_capacity(poly.len() + 1);
        for i in 0..poly.len() {
            let a = poly[i];
            let b = poly[(i + 1) % poly.len()];
            let (ia, ib) = (inside(&a), inside(&b));
            if ia {
                out.push(a);
            }
            if ia != ib {
                let f = (bound - a[axis]) / (b[axis] - a[axis]);
                out.push([
                    a[0] + f * (b[0] - a[0]),
                    a[1] + f * (b[1] - a[1]),
                    a[2] + f * (b[2] - a[2]),
                ]);
            }
        }
        poly = out;
        if poly.is_empty() {
            return None;
        }
    }
    let z0 = poly.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
    let z1 = poly.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
    Some((z0, z1))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lcg(state: &mut u64) -> f64 {
        *state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (*state >> 11) as f64 / (1u64 << 53) as f64
    }

    #[test]
    fn the_hierarchy_finds_the_same_nearest_triangle_as_brute_force() {
        let mut state = 11;
        let mut input = MeshInput::default();
        for t in 0..3000u32 {
            let c = [
                lcg(&mut state) * 60.0 - 30.0,
                lcg(&mut state) * 60.0 - 30.0,
                lcg(&mut state) * 10.0,
            ];
            let size = 0.1 + lcg(&mut state) * 3.0;
            for _ in 0..3 {
                for ck in c {
                    input
                        .positions
                        .push((ck + (lcg(&mut state) - 0.5) * size) as f32);
                }
            }
            input
                .indices
                .extend_from_slice(&[3 * t, 3 * t + 1, 3 * t + 2]);
        }
        // Duplicates of some triangles, for ties.
        for t in 0..50u32 {
            input
                .indices
                .extend_from_slice(&[3 * t, 3 * t + 1, 3 * t + 2]);
        }
        input.validate(1).unwrap();
        let mesh = TriMesh::new(&input);
        let mut hits = 0;
        for _ in 0..20_000 {
            let o = [
                lcg(&mut state) * 70.0 - 35.0,
                lcg(&mut state) * 70.0 - 35.0,
                lcg(&mut state) * 12.0 - 1.0,
            ];
            let (az, el) = (
                lcg(&mut state) * std::f64::consts::TAU,
                (lcg(&mut state) - 0.5) * 3.0,
            );
            let d = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
            let fast = mesh.nearest(o, d, 80.0).map(|(t, _, _, id)| (t, id));
            assert_eq!(fast, mesh.nearest_brute(o, d, 80.0), "{o:?} {d:?}");
            hits += fast.is_some() as usize;
        }
        assert!(hits > 2000, "{hits}");
        // The same input builds the same hierarchy.
        let again = TriMesh::new(&input);
        assert_eq!(again.ids, mesh.ids);
    }

    #[test]
    fn boxes_of_a_room_are_hit_as_by_brute_force() {
        // Axis-aligned boxes standing on a floor, some touching: their triangles lie in the faces
        // of the hierarchy's boxes, where a rounding error in a box test loses the triangle.
        let mut state = 5;
        let mut input = MeshInput::default();
        let mut add = |lo: [f64; 3], hi: [f64; 3]| {
            let base = input.positions.len() as u32 / 3;
            for i in 0..8 {
                for k in 0..3 {
                    let v = if i >> k & 1 == 1 { hi[k] } else { lo[k] };
                    input.positions.push(v as f32);
                }
            }
            for q in [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ] {
                for t in [[0, 1, 2], [0, 2, 3]] {
                    input.indices.extend(t.map(|v| base + q[v]));
                }
            }
        };
        add([0.0, 0.0, -0.1], [40.0, 28.0, 0.0]);
        for i in 0..400 {
            let x = (i % 40) as f64;
            let y = (i / 40) as f64 * 2.8;
            let (w, h) = (0.1 + lcg(&mut state) * 0.9, 0.1 + lcg(&mut state) * 2.0);
            add([x, y, 0.0], [x + w, y + 0.6, h]);
        }
        let mesh = TriMesh::new(&input);
        for i in 0..60_000 {
            let o = [
                lcg(&mut state) * 40.0,
                lcg(&mut state) * 28.0,
                0.3 + lcg(&mut state) * 2.0,
            ];
            let (az, el) = (
                lcg(&mut state) * std::f64::consts::TAU,
                lcg(&mut state) - 0.6,
            );
            let mut d = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
            if i % 8 == 0 {
                d[i / 8 % 3] = 0.0;
                let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                d = d.map(|c| c / l);
            }
            let fast = mesh.nearest(o, d, 70.0).map(|(t, _, _, id)| (t, id));
            assert_eq!(fast, mesh.nearest_brute(o, d, 70.0), "{o:?} {d:?}");
        }
    }

    #[test]
    fn normals_face_the_ray_and_axis_aligned_rays_work() {
        let input = MeshInput {
            positions: vec![0.0, -1.0, -1.0, 0.0, 1.0, -1.0, 0.0, 0.0, 1.0],
            indices: vec![0, 1, 2],
            materials: vec![],
        };
        let mesh = TriMesh::new(&input);
        let (t, n, m, _) = mesh
            .nearest([-2.0, 0.0, 0.0], [1.0, 0.0, 0.0], 10.0)
            .unwrap();
        assert!((t - 2.0).abs() < 1e-12 && n[0] < -0.999 && m == 0);
        let (_, n, _, _) = mesh
            .nearest([3.0, 0.0, 0.0], [-1.0, 0.0, 0.0], 10.0)
            .unwrap();
        assert!(n[0] > 0.999);
        assert!(mesh
            .nearest([-2.0, 0.0, 0.0], [1.0, 0.0, 0.0], 1.5)
            .is_none());
        assert!(mesh
            .nearest([-2.0, 5.0, 0.0], [1.0, 0.0, 0.0], 10.0)
            .is_none());
        // Straight down onto a grid of unit squares, from a vertex's x and y: the boxes of the
        // hierarchy have their faces on the ray.
        let mut grid = MeshInput::default();
        for j in 0..=8 {
            for i in 0..=8 {
                grid.positions
                    .extend_from_slice(&[i as f32, j as f32, 0.25 * (i + j) as f32]);
            }
        }
        for j in 0..8u32 {
            for i in 0..8u32 {
                let a = j * 9 + i;
                grid.indices
                    .extend_from_slice(&[a, a + 1, a + 10, a, a + 10, a + 9]);
            }
        }
        let grid = TriMesh::new(&grid);
        for (x, y) in [(3.0, 5.0), (0.0, 0.0), (8.0, 4.0), (2.5, 7.0)] {
            let (t, ..) = grid
                .nearest([x, y, 10.0], [0.0, 0.0, -1.0], 20.0)
                .unwrap_or_else(|| panic!("missed at ({x}, {y})"));
            assert!(
                (t - (10.0 - 0.25 * (x + y))).abs() < 1e-9,
                "({x}, {y}): {t}"
            );
        }
        // Degenerate triangles are dropped.
        let flat = MeshInput {
            positions: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 2.0, 0.0, 0.0],
            indices: vec![0, 1, 2],
            materials: vec![],
        };
        assert!(TriMesh::new(&flat).is_empty());
    }

    #[test]
    fn occupancy_keeps_the_walls_height_ranges() {
        // A vertical wall along y at x = 1 from z 0 to 2, a floor quad, a high ceiling quad, and a
        // ramp rising 1 m over x = -4..-2 (about 27 degrees).
        let input = MeshInput {
            positions: vec![
                1.0, -1.0, 0.0, 1.0, 1.0, 0.0, 1.0, 1.0, 2.0, 1.0, -1.0, 2.0, // wall
                -5.0, -5.0, 0.0, 5.0, -5.0, 0.0, 5.0, 5.0, 0.0, -5.0, 5.0, 0.0, // floor
                -5.0, -5.0, 3.0, 5.0, -5.0, 3.0, 5.0, 5.0, 3.0, -5.0, 5.0, 3.0, // ceiling
                -4.0, -1.0, 0.0, -2.0, -1.0, 1.0, -2.0, 1.0, 1.0, -4.0, 1.0, 0.0, // ramp
            ],
            indices: vec![
                0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7, 8, 9, 10, 8, 10, 11, 12, 13, 14, 12, 14, 15,
            ],
            materials: vec![],
        };
        let grid = Occupancy::new(&TriMesh::new(&input), 30.0);
        // About 2 m of wall, one or two cells thick; the floor, ceiling and ramp are not walls.
        assert!((20..=44).contains(&grid.count()), "{}", grid.count());
        assert!(grid.blocks(0.8, 0.0, 0.25, 0.05, 1.5));
        assert!(!grid.blocks(0.5, 0.0, 0.25, 0.05, 1.5));
        assert!(!grid.blocks(1.0, 1.5, 0.25, 0.05, 1.5));
        assert!(!grid.blocks(-3.0, 0.0, 0.25, 0.55, 2.0));
        // Above the wall's top, nothing; a band reaching into it, blocked.
        assert!(!grid.blocks(0.8, 0.0, 0.25, 2.05, 3.5));
        assert!(grid.blocks(0.8, 0.0, 0.25, 1.95, 3.5));
        // A steeper limit makes the ramp a wall.
        let strict = Occupancy::new(&TriMesh::new(&input), 20.0);
        assert!(strict.blocks(-3.0, 0.0, 0.25, 0.55, 2.0));
    }
}
