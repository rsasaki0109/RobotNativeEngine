//! A mandarin tree grown from a seed: branches, leaves that turn aside, and
//! fruit on stalks.

use crate::form::{Chance, Form};
use crate::paint::LEAF_LOOKS;
use crate::weather::{leaf_beads, Weather};
use rne_math::{Quat, Vec3};
use rne_render::TriangleMesh;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

/// Half height of the crown, and its middle above the ground.
const CROWN_M: [f64; 2] = [0.88, 1.18];
/// Where the trunk ends.
const FORK_M: f64 = 0.32;
const TWIGS: usize = 820;
/// Half as thick as the twigs that bend, and the least that wood is which does not.
pub(crate) const THIN_M: f64 = 0.0019;
pub(crate) const STIFF_M: f64 = 0.002;
/// How wide a fruit is for its height.
pub(crate) const FLATNESS: f64 = 0.84;
/// Where a stalk is cut, above the top of the fruit.
pub(crate) const CUT_M: f64 = 0.007;

/// A leaf, by where it grows and how it lies there.
#[derive(Clone, Debug)]
pub(crate) struct Leaf {
    base: Vec3,
    /// From the stalk to the tip, and up from the upper side.
    along: Vec3,
    up: Vec3,
    long_m: f64,
    wide_m: f64,
    bend: f64,
    fold: f64,
    wave: f64,
    look: usize,
    /// On which twig it grows, and so many of its points from the root.
    pub(crate) twig: usize,
    pub(crate) along_twig: f64,
}

/// A twig that bends, from thicker wood to its tip.
#[derive(Clone, Debug)]
pub(crate) struct Twig {
    pub(crate) points: Vec<Vec3>,
    /// So many of them are old wood without leaves.
    pub(crate) old: usize,
    /// Which way the wood goes before it.
    pub(crate) ahead: Vec3,
    pub(crate) fruit: Option<usize>,
}

/// A mandarin.
#[derive(Clone, Debug)]
pub(crate) struct Fruit {
    /// Its middle.
    pub(crate) at: Vec3,
    /// Half its width.
    pub(crate) radius_m: f64,
    /// How it is turned about the vertical.
    pub(crate) turn: f64,
    /// A share of green and of brightness.
    pub(crate) tint: [f32; 3],
    /// From the twig to the fruit.
    pub(crate) stalk: Vec<Vec3>,
    /// How it is turned from how it grew.
    pub(crate) lean: Quat,
    /// On which twig it hangs, and so many of its points from the root.
    pub(crate) twig: usize,
    pub(crate) along_twig: f64,
    /// Stiff wood around it.
    pub(crate) near_wood: Vec<(Vec3, Vec3, f64)>,
}

impl Fruit {
    /// Top of the fruit, where the stalk begins.
    pub(crate) fn top(&self) -> Vec3 {
        self.at + self.lean * Vec3::Y * (self.radius_m * FLATNESS * 0.93)
    }

    /// Where its stalk is to be cut.
    pub(crate) fn cut(&self) -> Vec3 {
        self.top() + self.lean * Vec3::Y * CUT_M
    }

    pub(crate) fn rotation(&self) -> Quat {
        self.lean * Quat::from_rotation_y(self.turn)
    }
}

/// A tree that stands at the origin.
#[derive(Clone, Debug)]
pub(crate) struct Tree {
    /// Bark of the branches that do not bend.
    pub(crate) wood: Arc<TriangleMesh>,
    pub(crate) twigs: Vec<Twig>,
    pub(crate) leaves: Vec<Leaf>,
    pub(crate) fruits: Vec<Fruit>,
    /// Branches as lines: from, to, and how thick.
    pub(crate) lines: Vec<(Vec3, Vec3, f64)>,
}

struct Node {
    at: Vec3,
    parent: usize,
    /// Way to the ground along the wood.
    down_m: f64,
    bears: f64,
}

/// Branches that reach all these places, each from the nearest wood there is.
fn branches(ends: &[Vec3], chance: &mut Chance) -> (Vec<Node>, Vec<usize>) {
    let mut nodes = vec![Node {
        at: Vec3::ZERO,
        parent: 0,
        down_m: 0.0,
        bears: 0.0,
    }];
    let mut grow = |nodes: &mut Vec<Node>, from: usize, to: Vec3, wild: f64| {
        let start = nodes[from].at;
        let count = ((to - start).length() / 0.07).ceil().max(1.0) as usize;
        let side = chance.direction() * ((to - start).length() * wild);
        let mut last = from;
        for k in 1..=count {
            let t = k as f64 / count as f64;
            let sway = side * (PI * t).sin() + chance.direction() * 0.006 * (1.0 - t);
            let at = start.lerp(to, t) + sway;
            let down_m = nodes[last].down_m + (at - nodes[last].at).length();
            nodes.push(Node {
                at,
                parent: last,
                down_m,
                bears: 0.0,
            });
            last = nodes.len() - 1;
        }
        last
    };
    let fork = grow(&mut nodes, 0, Vec3::new(0.02, FORK_M, -0.02), 0.05);
    let heart = nodes[fork].at;
    let mut order: Vec<(usize, &Vec3)> = ends.iter().enumerate().collect();
    order.sort_by(|a, b| (*a.1 - heart).length().total_cmp(&(*b.1 - heart).length()));
    let mut tips = vec![0; ends.len()];
    for (k, end) in order {
        let way = |node: &Node| (node.at - *end).length() + 0.45 * node.down_m;
        let nearest = (fork..nodes.len())
            .min_by(|a, b| way(&nodes[*a]).total_cmp(&way(&nodes[*b])))
            .unwrap_or(fork);
        let mut tip = grow(&mut nodes, nearest, *end, 0.10);
        tips[k] = tip;
        while tip != 0 {
            nodes[tip].bears += 1.0;
            tip = nodes[tip].parent;
        }
    }
    (nodes, tips)
}

/// A twig from `from` on: it goes out and bends down under its load.
fn twig(from: Vec3, out: Vec3, long_m: f64, droop: f64) -> Vec<Vec3> {
    let mut way = (out + Vec3::Y * 0.45).normalize();
    let mut points = vec![from];
    for _ in 0..7 {
        way = (way - Vec3::Y * droop).normalize();
        points.push(points[points.len() - 1] + way * (long_m / 7.0));
    }
    points
}

fn along(points: &[Vec3], t: f64) -> (Vec3, Vec3) {
    let x = t * (points.len() - 1) as f64;
    let k = (x as usize).min(points.len() - 2);
    let way = points[k + 1] - points[k];
    (points[k] + way * (x - k as f64), way.normalize_or_zero())
}

/// A stalk that leaves the twig and bends over until the fruit hangs.
fn stalk(from: Vec3, out: Vec3, long_m: f64) -> Vec<Vec3> {
    let out = Vec3::new(out.x, 0.0, out.z).normalize_or(Vec3::X);
    let shape = [[0.0, 0.0], [0.16, 0.05], [0.30, 0.02], [0.38, -0.12]];
    let mut points: Vec<Vec3> = shape
        .iter()
        .map(|[x, y]| from + (out * *x + Vec3::Y * *y) * long_m)
        .collect();
    points.extend(
        [0.3, 0.55, 0.8, 1.0].map(|y| from + out * (0.40 * long_m) - Vec3::Y * (y * long_m)),
    );
    points
}

impl Tree {
    pub(crate) fn grow(seed: u64) -> Self {
        let mut chance = Chance::new(seed, 1);
        let mut shoots: Vec<(Vec3, Vec3)> = Vec::new();
        while shoots.len() < TWIGS {
            let way = chance.direction();
            // Fuller below, and not a ball.
            let lump = 1.0 + 0.10 * (3.0 * way.x + 5.0 * way.y).sin() * (4.0 * way.z).cos();
            let deep = 1.0 - 0.45 * chance.within(0.0, 1.0).powi(2);
            let size = Vec3::new(1.05, CROWN_M[0], 1.05) * lump * (deep - 0.2);
            let end = Vec3::Y * CROWN_M[1] + way * size;
            if end.y > 0.35 {
                shoots.push((end, way));
            }
        }
        let ends: Vec<Vec3> = shoots.iter().map(|shoot| shoot.0).collect();
        let (nodes, tips) = branches(&ends, &mut chance);
        let mut wood = Form::default();
        let mut lines = Vec::new();
        let thick = |bears: f64| 0.0019 * bears.max(1.0).powf(0.47);
        for node in &nodes[1..] {
            let before = &nodes[node.parent];
            let (r, s) = (thick(node.bears), thick(before.bears.min(node.bears * 1.4)));
            lines.push((before.at, node.at, r));
            let sides = if r > 0.01 { 10 } else { 6 };
            if r >= STIFF_M {
                wood.tube(&[(before.at, s), (node.at, r)], sides);
            }
        }
        let mut tree = Self {
            wood: Arc::new(wood.finish()),
            twigs: Vec::new(),
            leaves: Vec::new(),
            fruits: Vec::new(),
            lines,
        };
        for ((from, way), tip) in shoots.into_iter().zip(tips) {
            let out = (way + chance.direction() * 0.55).normalize();
            let points = twig(
                from,
                out,
                chance.within(0.16, 0.30),
                chance.within(0.06, 0.2),
            );
            tree.lines
                .extend(points.windows(2).map(|p| (p[0], p[1], THIN_M)));
            // Back to where thicker wood holds it.
            let (mut chain, mut node) = (Vec::new(), tip);
            while thick(nodes[node].bears) < STIFF_M && node != 0 {
                node = nodes[node].parent;
                chain.push(nodes[node].at);
            }
            chain.reverse();
            let before = nodes[nodes[node].parent].at;
            tree.twigs.push(Twig {
                old: chain.len(),
                ahead: (nodes[node].at - before).normalize_or(Vec3::Y),
                points: chain.into_iter().chain(points.iter().copied()).collect(),
                fruit: None,
            });
            tree.leaf_out(&points, way, &mut chance);
            if chance.is(0.24) {
                tree.bear(&points, &mut chance);
            }
        }
        let stiff: Vec<_> = tree.lines.iter().filter(|line| line.2 >= STIFF_M).collect();
        for fruit in &mut tree.fruits {
            let near = stiff
                .iter()
                .filter(|(a, b, _)| distance(fruit.at, *a, *b).0 < 0.2);
            fruit.near_wood = near.map(|line| **line).collect();
        }
        // No leaf goes through a fruit.
        let fruits = &tree.fruits;
        tree.leaves.retain(|leaf| {
            fruits.iter().all(|fruit| {
                [0.3, 0.6, 0.9].iter().all(|t| {
                    let p = leaf.base + leaf.along * (t * leaf.long_m);
                    (p - fruit.at).length() > fruit.radius_m + 0.004
                })
            })
        });
        tree
    }

    fn leaf_out(&mut self, points: &[Vec3], outward: Vec3, chance: &mut Chance) {
        let count = 7 + chance.one_of(6);
        let mut turn = chance.within(0.0, TAU);
        let old = chance.is(0.05);
        for k in 0..count {
            let part = (k as f64 + 0.6) / count as f64;
            let (base, way) = along(points, part);
            turn += 2.4 + chance.within(-0.3, 0.3);
            let side = Quat::from_axis_angle(way, turn) * way.any_orthonormal_vector();
            let last = k + 1 == count;
            let open = if last { 0.3 } else { chance.within(0.7, 1.5) };
            let ahead = way * open.cos() + side * open.sin() - Vec3::Y * chance.within(0.1, 0.9);
            let ahead = ahead.normalize();
            // The upper side seeks the light.
            let light = Vec3::Y * 0.55 + outward * 0.6 + chance.direction() * 0.7;
            let up =
                (light - ahead * ahead.dot(light)).normalize_or(ahead.any_orthonormal_vector());
            let long_m = chance.within(0.055, 0.098);
            let fresh = [0, 1, 2, 3, 4, 0, 1, 2, 4, 5];
            self.leaves.push(Leaf {
                base,
                along: ahead,
                up,
                long_m,
                wide_m: long_m * chance.within(0.44, 0.56),
                bend: chance.within(-0.1, 0.9),
                fold: chance.within(0.05, 0.5),
                wave: chance.within(0.0, TAU),
                look: if old && chance.is(0.7) || chance.is(0.012) {
                    6 + chance.one_of(2)
                } else {
                    fresh[chance.one_of(fresh.len())]
                },
                twig: self.twigs.len() - 1,
                along_twig: self.on_twig(part, points),
            });
        }
    }

    /// A share of a new shoot, in points of the twig that it is the end of.
    fn on_twig(&self, part: f64, points: &[Vec3]) -> f64 {
        let old = self.twigs[self.twigs.len() - 1].old;
        old as f64 + part * (points.len() - 1) as f64
    }

    /// The twigs as they are now: of old wood, and green.
    pub(crate) fn draw_twigs(&self) -> [TriangleMesh; 2] {
        let (mut wood, mut green) = (Form::default(), Form::default());
        for twig in &self.twigs {
            if twig.old > 0 {
                let old = twig.points[..=twig.old].iter();
                let drawn: Vec<(Vec3, f64)> = old.map(|p| (*p, THIN_M)).collect();
                wood.tube(&drawn, 6);
            }
            let new = twig.points[twig.old..].iter().enumerate();
            let drawn: Vec<(Vec3, f64)> = new
                .map(|(k, p)| (*p, THIN_M - 0.00014 * k as f64))
                .collect();
            green.tube(&drawn, 6);
        }
        [wood.finish(), green.finish()]
    }

    fn bear(&mut self, points: &[Vec3], chance: &mut Chance) {
        let part = chance.within(0.35, 1.0);
        let (from, way) = along(points, part);
        let radius_m = chance.within(0.025, 0.032);
        let stalk = stalk(from, way, chance.within(0.035, 0.085));
        let at = stalk[stalk.len() - 1] - Vec3::Y * (radius_m * FLATNESS * 0.93);
        let clear = self
            .fruits
            .iter()
            .all(|other| (other.at - at).length() > other.radius_m + radius_m + 0.004);
        let free = self
            .lines
            .iter()
            .all(|(a, b, thick)| distance(at, *a, *b).0 > radius_m + thick + 0.002);
        if !clear || !free || at.y < 0.25 {
            return;
        }
        let twig = self.twigs.len() - 1;
        self.twigs[twig].fruit = Some(self.fruits.len());
        let along_twig = self.on_twig(part, points);
        let (green, bright) = (chance.within(0.0, 1.0).powi(4), chance.within(0.85, 1.08));
        self.fruits.push(Fruit {
            at,
            radius_m,
            turn: chance.within(0.0, TAU),
            tint: [
                (bright * (1.0 - 0.45 * green)) as f32,
                (bright * (1.0 + 0.25 * green)) as f32,
                bright as f32,
            ],
            stalk,
            lean: Quat::IDENTITY,
            twig,
            along_twig,
            near_wood: Vec::new(),
        });
    }
}

/// How far a point is from a line between two, and how far along that is.
pub(crate) fn distance(p: Vec3, a: Vec3, b: Vec3) -> (f64, f64) {
    let way = b - a;
    let t = ((p - a).dot(way) / way.length_squared().max(1.0e-12)).clamp(0.0, 1.0);
    ((p - a - way * t).length(), t)
}

/// What leaves make way for: thick lines.
#[derive(Clone, Debug, Default)]
pub(crate) struct Pushing(pub(crate) Vec<(Vec3, Vec3, f64)>);

impl Leaf {
    /// Turned about its stalk by wind, and aside by what is in its way.
    fn now(&self, time_s: f64, wind: f64, pushing: &Pushing) -> Self {
        let mut leaf = self.clone();
        let gust = 0.6 + 0.4 * (0.9 * time_s + 1.7 * self.base.x).sin();
        let beat = (5.1 * time_s + self.wave).sin() + 0.5 * (8.3 * time_s + 2.0 * self.wave).sin();
        let sway = Quat::from_axis_angle(self.along, wind * gust * beat)
            * Quat::from_axis_angle(
                self.along.cross(self.up),
                0.5 * wind * gust * (3.7 * time_s + self.wave).cos(),
            );
        leaf.turn(sway);
        for (a, b, thick) in &pushing.0 {
            // The part of it that is deepest in the way decides.
            let mut worst = (0.0, Quat::IDENTITY);
            for t in [0.45, 0.75, 1.0] {
                let arm = leaf.along * (t * self.long_m);
                let p = self.base + arm;
                let (off, at) = distance(p, *a, *b);
                let deep = thick - off;
                if deep > worst.0 {
                    let away = (p - a.lerp(*b, at)).normalize_or(self.up);
                    let to = (arm + away * deep).normalize_or(leaf.along);
                    worst = (deep, Quat::from_rotation_arc(leaf.along, to));
                }
            }
            leaf.turn(worst.1);
        }
        leaf
    }

    /// Moves it with its twig.
    pub(crate) fn carry(&mut self, to: Vec3, by: Quat) {
        self.base = to;
        self.turn(by);
    }

    fn turn(&mut self, by: Quat) {
        self.along = (by * self.along).normalize();
        self.up = (by * self.up).normalize();
    }

    /// A point of it: `t` from the stalk to the tip, `s` from side to side.
    fn spot(&self, t: f64, s: f64) -> Vec3 {
        let side = self.along.cross(self.up);
        let stem = 0.10 * self.long_m;
        // Widest a little below the middle, pointed at the tip.
        let broad = (PI * t.powf(0.82)).sin().max(0.0).powf(0.85) * (1.0 - 0.25 * t);
        let half = 0.5 * self.wide_m * broad + 0.0006;
        let wave = 0.035 * (self.wave + 9.0 * t).sin() * s * s * self.wide_m;
        let low = -self.bend * 0.28 * t * t * self.long_m;
        let high = self.fold * s.abs() * half * (1.0 - 0.3 * s.abs()) + wave + low;
        let long = stem + t * self.long_m * (1.0 - 0.10 * self.bend);
        self.base + self.along * long + side * (s * half) + self.up * high
    }

    /// A little snow on it, if it lies flat enough and is not deep in the tree.
    fn snow(&self, form: &mut Form) {
        let out = Vec3::new(
            self.base.x / 1.05,
            (self.base.y - CROWN_M[1]) / CROWN_M[0],
            self.base.z / 1.05,
        );
        let share = (1.5 * (out.length() - 0.35) + 0.3 * out.y).clamp(0.0, 0.85);
        if self.up.y < 0.45 || (self.wave * 13.7).fract() > share {
            return;
        }
        let (from, long) = (0.12 + 0.2 * (self.wave * 3.1).fract(), 0.5);
        let place = |a: f64, b: f64| {
            let round = (1.0 - (2.0 * a - 1.0).powi(4)).max(0.0).sqrt();
            let edge = round * (0.5 + 0.16 * (self.wave + 7.0 * a + b.signum()).sin());
            let high = 0.0035 * (1.0 - b.powi(4)) * (PI * a).sin().max(0.0).sqrt();
            self.spot(from + long * a, b * edge) + self.up * (high - 0.0002)
        };
        form.net(17, 7, |row, column| {
            let (a, b) = (row as f64 / 16.0, column as f64 / 3.0 - 1.0);
            let d = 0.02;
            let normal = (place(a, b + d) - place(a, b - d))
                .cross(place((a + d).min(1.0), b) - place((a - d).max(0.0), b))
                .normalize_or(self.up);
            let normal = if normal.dot(self.up) < 0.0 {
                -normal
            } else {
                normal
            };
            (place(a, b), normal, [0.5, 0.5])
        });
    }

    /// Adds it to a mesh, in so many parts along and across.
    fn draw(&self, form: &mut Form, rows: usize, columns: usize) {
        let side = self.along.cross(self.up);
        let sheet = [self.look % LEAF_LOOKS[0], self.look / LEAF_LOOKS[0]];
        let place = |t: f64, s: f64| self.spot(t, s);
        form.net(rows, columns, |row, column| {
            let t = row as f64 / (rows - 1) as f64;
            let s = 2.0 * column as f64 / (columns - 1) as f64 - 1.0;
            let (dt, ds) = (0.01, 0.02);
            let ahead = place((t + dt).min(1.0), s) - place((t - dt).max(0.0), s);
            let across = place(t, s + ds) - place(t, s - ds);
            let normal = across.cross(ahead).normalize_or(self.up);
            let normal = if normal.dot(self.up) < 0.0 {
                -normal
            } else {
                normal
            };
            let inside = |c: usize, x: f64, n: usize| (c as f64 + 0.01 + 0.98 * x) / n as f64;
            let uv = [
                inside(sheet[0], 0.5 + 0.5 * s, LEAF_LOOKS[0]),
                inside(sheet[1], t, LEAF_LOOKS[1]),
            ];
            (place(t, s), normal, uv)
        });
        // Its stalk.
        let root = [(self.base, 0.0009), (place(0.04, 0.0), 0.0008)];
        form.net(2, 2, |row, column| {
            let uv = [
                inside_rib(sheet[0]),
                (sheet[1] as f64 + 0.3) / LEAF_LOOKS[1] as f64,
            ];
            let s = if column == 0 { -1.0 } else { 1.0 };
            (root[row].0 + side * (s * root[row].1), self.up, uv)
        });
    }
}

fn inside_rib(column: usize) -> f64 {
    (column as f64 + 0.5) / LEAF_LOOKS[0] as f64
}

/// All leaves at an instant, finer near `eye`.
pub(crate) fn foliage(
    leaves: &[Leaf],
    eye: Vec3,
    time_s: f64,
    wind: f64,
    pushing: &Pushing,
) -> TriangleMesh {
    let mut form = Form::default();
    for leaf in leaves {
        let far = (leaf.base - eye).length();
        let (rows, columns) = if far < 0.35 {
            (19, 9)
        } else if far < 1.0 {
            (11, 5)
        } else if far < 2.0 {
            (7, 3)
        } else {
            (5, 3)
        };
        leaf.now(time_s, wind, pushing)
            .draw(&mut form, rows, columns);
    }
    form.finish()
}

/// What the weather leaves on the leaves as [`foliage`] has them: snow, or beads
/// of water on those near the camera.
pub(crate) fn on_foliage(
    weather: Weather,
    leaves: &[Leaf],
    eye: Vec3,
    (time_s, wind): (f64, f64),
    pushing: &Pushing,
) -> Option<TriangleMesh> {
    let mut form = Form::default();
    for leaf in leaves {
        match weather {
            Weather::Dry => return None,
            Weather::Snow => leaf.now(time_s, wind, pushing).snow(&mut form),
            Weather::Rain if (leaf.base - eye).length() < 0.6 => {
                let leaf = leaf.now(time_s, wind, pushing);
                leaf_beads(&mut form, leaf.wave, |t, s| leaf.spot(t, s), leaf.up);
            }
            Weather::Rain => {}
        }
    }
    Some(form.finish())
}
