//! Bounding volume hierarchy over world-space triangles.

use glam::{Vec3, Vec3A, Vec4, Vec4Swizzles};

/// A world-space triangle with its shading attributes.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Triangle {
    pub(crate) v0: Vec3,
    pub(crate) e1: Vec3,
    pub(crate) e2: Vec3,
    pub(crate) n: [Vec3; 3],
    pub(crate) uv: [[f32; 2]; 3],
    /// Index of the scene item the triangle belongs to.
    pub(crate) item: u32,
}

impl Triangle {
    fn bounds(&self) -> Aabb {
        let a = self.v0;
        let b = self.v0 + self.e1;
        let c = self.v0 + self.e2;
        Aabb {
            min: a.min(b).min(c),
            max: a.max(b).max(c),
        }
    }

    fn centroid(&self) -> Vec3 {
        self.v0 + (self.e1 + self.e2) / 3.0
    }
}

/// The corners of a triangle and its item.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Bare {
    v0: Vec3,
    e1: Vec3,
    e2: Vec3,
    item: u32,
}

impl Bare {
    pub(crate) fn of(triangle: &Triangle) -> Self {
        Self {
            v0: triangle.v0,
            e1: triangle.e1,
            e2: triangle.e2,
            item: triangle.item,
        }
    }

    /// Möller–Trumbore: distance and barycentrics `(u, v)` of a hit in `(t_min, t_max)`.
    #[inline]
    pub(crate) fn intersect(
        &self,
        origin: Vec3,
        dir: Vec3,
        t_min: f32,
        t_max: f32,
    ) -> Option<(f32, f32, f32)> {
        let p = dir.cross(self.e2);
        let det = self.e1.dot(p);
        if det.abs() < 1e-12 {
            return None;
        }
        let inv = 1.0 / det;
        let s = origin - self.v0;
        let u = s.dot(p) * inv;
        if !(0.0..=1.0).contains(&u) {
            return None;
        }
        let q = s.cross(self.e1);
        let v = dir.dot(q) * inv;
        if v < 0.0 || u + v > 1.0 {
            return None;
        }
        let t = self.e2.dot(q) * inv;
        (t > t_min && t < t_max).then_some((t, u, v))
    }
}

/// Axis-aligned bounding box.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Aabb {
    pub(crate) min: Vec3,
    pub(crate) max: Vec3,
}

impl Aabb {
    pub(crate) const EMPTY: Self = Self {
        min: Vec3::splat(f32::INFINITY),
        max: Vec3::splat(f32::NEG_INFINITY),
    };

    pub(crate) fn union(self, other: Self) -> Self {
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    /// Entry distance of a ray, if it crosses the box within `(t_min, t_max)`.
    ///
    /// `inv_dir` is `dir.recip()`. An axis the ray does not move along
    /// (infinite reciprocal) only checks that the origin lies inside the slab;
    /// computing `0 * inf` there would give NaN and drop rays that run exactly
    /// along a face.
    #[inline]
    pub(crate) fn hit(&self, origin: Vec3, inv_dir: Vec3, t_min: f32, t_max: f32) -> Option<f32> {
        let (near, far) = slab_interval(self.min, self.max, origin, inv_dir, t_min, t_max)?;
        Some(near).filter(|_| near <= far)
    }
}

/// Parameter interval in which a ray is inside the box `[min, max]`, clipped
/// to `(t_min, t_max)`, with the axis that sets the entry; see [`Aabb::hit`].
#[inline]
pub(crate) fn slab_interval(
    min: Vec3,
    max: Vec3,
    origin: Vec3,
    inv_dir: Vec3,
    t_min: f32,
    t_max: f32,
) -> Option<(f32, f32)> {
    let mut near = t_min;
    let mut far = t_max;
    for axis in 0..3 {
        let inv = inv_dir[axis];
        if !inv.is_finite() {
            if origin[axis] < min[axis] || origin[axis] > max[axis] {
                return None;
            }
            continue;
        }
        let a = (min[axis] - origin[axis]) * inv;
        let b = (max[axis] - origin[axis]) * inv;
        near = near.max(a.min(b));
        far = far.min(a.max(b));
    }
    (near <= far).then_some((near, far))
}

/// A box of the tree and what is in it, in two registers.
#[derive(Clone, Copy, Debug)]
struct Node {
    /// Low corner, and as bits: for a leaf the first thing, for an inner node
    /// the index of the right child (left is next).
    min_start: Vec4,
    /// High corner, and as bits how many things a leaf has, zero for an inner
    /// node.
    max_count: Vec4,
}

impl Node {
    fn new(bounds: Aabb, start_or_right: u32, count: u32) -> Self {
        Self {
            min_start: bounds.min.extend(f32::from_bits(start_or_right)),
            max_count: bounds.max.extend(f32::from_bits(count)),
        }
    }

    #[inline]
    fn start_or_right(&self) -> u32 {
        self.min_start.w.to_bits()
    }

    #[inline]
    fn count(&self) -> u32 {
        self.max_count.w.to_bits()
    }
}

/// A ray as the boxes want it.
struct Slabs {
    origin: Vec3A,
    inv_dir: Vec3A,
    /// The ray does not run along an axis.
    slanted: bool,
}

impl Slabs {
    fn new(origin: Vec3, dir: Vec3) -> Self {
        let inv_dir = dir.recip();
        Self {
            origin: origin.into(),
            inv_dir: inv_dir.into(),
            slanted: inv_dir.is_finite(),
        }
    }

    /// The same as [`Aabb::hit`].
    #[inline]
    fn enter(&self, node: &Node, t_min: f32, t_max: f32) -> Option<f32> {
        if self.slanted {
            let a = (Vec3A::from_vec4(node.min_start) - self.origin) * self.inv_dir;
            let b = (Vec3A::from_vec4(node.max_count) - self.origin) * self.inv_dir;
            let near = a.min(b).max_element().max(t_min);
            let far = a.max(b).min_element().min(t_max);
            return (near <= far).then_some(near);
        }
        let bounds = Aabb {
            min: node.min_start.xyz(),
            max: node.max_count.xyz(),
        };
        bounds.hit(self.origin.into(), self.inv_dir.into(), t_min, t_max)
    }
}

/// What the tree needs to know of a thing: its bounds and center, and where it
/// comes in the list. `item` orders things with the same center.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Key {
    pub(crate) bounds: Aabb,
    pub(crate) center: Vec3,
    pub(crate) item: u32,
    pub(crate) index: u32,
}

/// Flattened median-split tree over things of any kind.
#[derive(Debug, Default)]
pub(crate) struct Tree {
    nodes: Vec<Node>,
}

const LEAF_SIZE: usize = 4;

impl Tree {
    /// Builds a tree over things that are then to be put in the order the keys
    /// are left in.
    pub(crate) fn build(keys: &mut [Key]) -> Self {
        Self::split_by(keys, |keys, axis, _| halve(keys, axis))
    }

    /// The same with splits that rays have less work with. They take longer to
    /// find.
    pub(crate) fn build_fast(keys: &mut [Key]) -> Self {
        Self::split_by(keys, |keys, axis, depth| {
            let cheapest = (depth < DEEPEST).then(|| cheapest_split(keys)).flatten();
            cheapest.unwrap_or_else(|| halve(keys, axis))
        })
    }

    fn split_by(
        keys: &mut [Key],
        mut split: impl FnMut(&mut [Key], usize, usize) -> usize,
    ) -> Self {
        let mut nodes = Vec::with_capacity(keys.len().max(1) * 2 / LEAF_SIZE + 1);
        if !keys.is_empty() {
            let len = keys.len();
            build_node(&mut nodes, keys, [0, len], 0, &mut split);
        }
        Self { nodes }
    }

    /// Goes to the things a ray may hit, nearer boxes first. `visit` takes a
    /// thing and the farthest distance of interest, and returns a nearer one
    /// after a hit.
    #[inline]
    pub(crate) fn closest(
        &self,
        origin: Vec3,
        dir: Vec3,
        t_min: f32,
        t_max: f32,
        mut visit: impl FnMut(usize, f32) -> Option<f32>,
    ) {
        if self.nodes.is_empty() {
            return;
        }
        let ray = Slabs::new(origin, dir);
        let mut limit = t_max;
        let Some(start) = ray.enter(&self.nodes[0], t_min, limit) else {
            return;
        };
        // Nodes to go to, and where the ray enters them.
        let mut stack = [(0_u32, start); 64];
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let (here, enters) = stack[top];
            if enters > limit {
                continue;
            }
            let node = &self.nodes[here as usize];
            if node.count() > 0 {
                let start = node.start_or_right() as usize;
                for index in start..start + node.count() as usize {
                    if let Some(t) = visit(index, limit) {
                        limit = t;
                    }
                }
            } else {
                let left = here + 1;
                let right = node.start_or_right();
                // Visit the nearer child first.
                let left_t = ray.enter(&self.nodes[left as usize], t_min, limit);
                let right_t = ray.enter(&self.nodes[right as usize], t_min, limit);
                match (left_t, right_t) {
                    (Some(l), Some(r)) => {
                        let (near, far) = if l <= r {
                            ((left, l), (right, r))
                        } else {
                            ((right, r), (left, l))
                        };
                        stack[top] = far;
                        stack[top + 1] = near;
                        top += 2;
                    }
                    (Some(l), None) => {
                        stack[top] = (left, l);
                        top += 1;
                    }
                    (None, Some(r)) => {
                        stack[top] = (right, r);
                        top += 1;
                    }
                    (None, None) => {}
                }
            }
        }
    }

    /// Whether `blocks` holds for any of the things a ray may hit within
    /// `(t_min, t_max)`.
    #[inline]
    pub(crate) fn any(
        &self,
        origin: Vec3,
        dir: Vec3,
        t_min: f32,
        t_max: f32,
        mut blocks: impl FnMut(usize) -> bool,
    ) -> bool {
        if self.nodes.is_empty() {
            return false;
        }
        let ray = Slabs::new(origin, dir);
        let mut stack = [0_u32; 64];
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let index = stack[top];
            let node = &self.nodes[index as usize];
            if ray.enter(node, t_min, t_max).is_none() {
                continue;
            }
            if node.count() > 0 {
                let start = node.start_or_right() as usize;
                if (start..start + node.count() as usize).any(&mut blocks) {
                    return true;
                }
            } else {
                stack[top] = index + 1;
                stack[top + 1] = node.start_or_right();
                top += 2;
            }
        }
        false
    }
}

/// Triangles in a tree. They are reordered on build.
#[derive(Debug, Default)]
pub(crate) struct Bvh {
    tree: Tree,
    pub(crate) triangles: Vec<Triangle>,
    /// The same, with only what it takes to hit them.
    bare: Vec<Bare>,
}

impl Bvh {
    pub(crate) fn build(triangles: &[Triangle], fast: bool) -> Self {
        // Sorting small keys is much faster than sorting the triangles.
        let mut keys: Vec<Key> = triangles
            .iter()
            .enumerate()
            .map(|(index, tri)| Key {
                bounds: tri.bounds(),
                center: tri.centroid(),
                item: tri.item,
                index: index as u32,
            })
            .collect();
        let tree = if fast {
            Tree::build_fast(&mut keys)
        } else {
            Tree::build(&mut keys)
        };
        let triangles: Vec<Triangle> = keys
            .iter()
            .map(|key| triangles[key.index as usize])
            .collect();
        Self {
            tree,
            bare: triangles.iter().map(Bare::of).collect(),
            triangles,
        }
    }

    /// Closest hit of the triangles that are `shown`: `(t, triangle index, u, v)`.
    pub(crate) fn closest(
        &self,
        origin: Vec3,
        dir: Vec3,
        t_min: f32,
        t_max: f32,
        shown: impl Fn(u32) -> bool,
    ) -> Option<(f32, usize, f32, f32)> {
        let mut best = None;
        self.tree
            .closest(origin, dir, t_min, t_max, |index, limit| {
                let tri = &self.bare[index];
                let (t, u, v) = tri.intersect(origin, dir, t_min, limit)?;
                if !shown(tri.item) {
                    return None;
                }
                best = Some((t, index, u, v));
                Some(t)
            });
        best
    }

    /// Whether a triangle that is `shown` blocks the ray within `(t_min, t_max)`.
    pub(crate) fn occluded(
        &self,
        origin: Vec3,
        dir: Vec3,
        t_min: f32,
        t_max: f32,
        shown: impl Fn(u32) -> bool,
    ) -> bool {
        self.tree.any(origin, dir, t_min, t_max, |index| {
            let tri = &self.bare[index];
            tri.intersect(origin, dir, t_min, t_max).is_some() && shown(tri.item)
        })
    }
}

/// Sorts the things into two halves along an axis and gives the size of the
/// first.
fn halve(keys: &mut [Key], axis: usize) -> usize {
    let mid = keys.len() / 2;
    keys.select_nth_unstable_by(mid, |a, b| {
        a.center[axis]
            .total_cmp(&b.center[axis])
            .then_with(|| a.item.cmp(&b.item))
    });
    mid
}

/// How many places to try for a split.
const BINS: usize = 16;
/// From here on things are halved, for the depth to stay below the stack.
const DEEPEST: usize = 36;

/// Sorts the things into two parts such that few rays have to look at many.
fn cheapest_split(keys: &mut [Key]) -> Option<usize> {
    let low = keys
        .iter()
        .fold(Vec3::INFINITY, |acc, key| acc.min(key.center));
    let high = keys
        .iter()
        .fold(Vec3::NEG_INFINITY, |acc, key| acc.max(key.center));
    let size = high - low;
    let bin = |key: &Key, axis: usize| {
        let share = (key.center[axis] - low[axis]) / size[axis];
        ((share * BINS as f32) as usize).min(BINS - 1)
    };
    let area = |b: &Aabb| {
        let d = (b.max - b.min).max(Vec3::ZERO);
        d.x * d.y + d.y * d.z + d.z * d.x
    };
    let mut best: Option<(f32, usize, usize)> = None;
    for axis in 0..3 {
        if size[axis] <= 0.0 {
            continue;
        }
        let mut bins = [(Aabb::EMPTY, 0_usize); BINS];
        for key in keys.iter() {
            let slot = &mut bins[bin(key, axis)];
            *slot = (slot.0.union(key.bounds), slot.1 + 1);
        }
        let mut above = [0.0; BINS];
        let mut sum = (Aabb::EMPTY, 0);
        for k in (1..BINS).rev() {
            sum = (sum.0.union(bins[k].0), sum.1 + bins[k].1);
            above[k] = area(&sum.0) * sum.1 as f32;
        }
        let mut sum = (Aabb::EMPTY, 0);
        for k in 1..BINS {
            sum = (sum.0.union(bins[k - 1].0), sum.1 + bins[k - 1].1);
            let cost = area(&sum.0) * sum.1 as f32 + above[k];
            let parts = sum.1 > 0 && sum.1 < keys.len();
            if parts && best.is_none_or(|(least, ..)| cost < least) {
                best = Some((cost, axis, k));
            }
        }
    }
    let (_, axis, first) = best?;
    let mut count = 0;
    for k in 0..keys.len() {
        if bin(&keys[k], axis) < first {
            keys.swap(count, k);
            count += 1;
        }
    }
    Some(count)
}

fn build_node(
    nodes: &mut Vec<Node>,
    keys: &mut [Key],
    [start, end]: [usize; 2],
    depth: usize,
    split: &mut impl FnMut(&mut [Key], usize, usize) -> usize,
) -> u32 {
    let slice = &mut keys[start..end];
    let bounds = slice
        .iter()
        .fold(Aabb::EMPTY, |acc, key| acc.union(key.bounds));
    let index = nodes.len() as u32;
    // Depth stays below the traversal stack: halves get small soon.
    if slice.len() <= LEAF_SIZE {
        nodes.push(Node::new(bounds, start as u32, slice.len() as u32));
        return index;
    }
    let centers = slice.iter().fold(Aabb::EMPTY, |acc, key| {
        acc.union(Aabb {
            min: key.center,
            max: key.center,
        })
    });
    let extent = centers.max - centers.min;
    let axis = if extent.x >= extent.y && extent.x >= extent.z {
        0
    } else if extent.y >= extent.z {
        1
    } else {
        2
    };
    let mid = split(slice, axis, depth);
    nodes.push(Node::new(bounds, 0, 0));
    build_node(nodes, keys, [start, start + mid], depth + 1, split);
    let right = build_node(nodes, keys, [start + mid, end], depth + 1, split);
    nodes[index as usize] = Node::new(bounds, right, 0);
    index
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tri(a: Vec3, b: Vec3, c: Vec3, item: u32) -> Triangle {
        Triangle {
            v0: a,
            e1: b - a,
            e2: c - a,
            n: [Vec3::Z; 3],
            uv: [[0.0; 2]; 3],
            item,
        }
    }

    #[test]
    fn bvh_matches_brute_force() {
        // A grid of small triangles at varying depths.
        let mut triangles = Vec::new();
        for i in 0..40 {
            for j in 0..40 {
                let x = i as f32 * 0.25;
                let y = j as f32 * 0.25;
                let z = ((i * 7 + j * 13) % 11) as f32 * 0.1;
                triangles.push(tri(
                    Vec3::new(x, y, z),
                    Vec3::new(x + 0.2, y, z),
                    Vec3::new(x, y + 0.2, z),
                    (i * 40 + j) as u32,
                ));
            }
        }
        let brute = triangles.clone();
        let bvh = Bvh::build(&triangles, false);
        for k in 0..500 {
            let origin = Vec3::new((k % 37) as f32 * 0.27, (k % 23) as f32 * 0.41, 5.0);
            let dir = Vec3::new(0.01 * (k % 5) as f32, -0.02 * (k % 3) as f32, -1.0);
            let expected = brute
                .iter()
                .filter_map(|t| {
                    Bare::of(t)
                        .intersect(origin, dir, 0.0, f32::INFINITY)
                        .map(|h| (h.0, t.item))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let got = bvh
                .closest(origin, dir, 0.0, f32::INFINITY, |_| true)
                .map(|(t, index, _, _)| (t, bvh.triangles[index].item));
            assert_eq!(got.map(|g| g.0), expected.map(|e| e.0), "ray {k}");
            assert_eq!(
                bvh.occluded(origin, dir, 0.0, f32::INFINITY, |_| true),
                expected.is_some()
            );
        }
    }
}
