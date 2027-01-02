//! Trusses that swing. A truss is a chain of points, its stalk, with a fruit on a short
//! stalk at most of them. It bends as a round rod of green stalk does, and it grew so
//! that it carries its own weight just in the shape that it has: nothing moves until
//! something pushes. Forces are in newtons, steps are explicit and short.
//!
//! Chosen and not measured: a stalk of 200 MPa, fruits that give way by 1 mm for 3 N,
//! friction of 0.4, and how fast swinging dies away.

use crate::limb::{distance, Thick};
use crate::plant::{stalk_radius_m, Truss};
use rne_math::{Quat, Vec3};
use std::f64::consts::PI;

pub(crate) const STEP_S: f64 = 1.0e-4;
const GRAVITY: Vec3 = Vec3::new(0.0, -9.81, 0.0);
const STALK_PA: f64 = 2.0e8;
const STRETCH_N_M: f64 = 2.0e3;
const STALK_KG: f64 = 4.0e-4;
/// What holds a fruit where it grew on its stalk.
const PEDICEL_N_M: f64 = 60.0;
const PEEL_N_M: f64 = 3.0e3;
const BARK_N_M: f64 = 5.0e2;
const FRICTION: f64 = 0.4;
/// From here on a fruit is red.
const RED: f64 = 0.95;
/// Slower than this for half a second, and it rests.
const RESTS_M_S: f64 = 0.006;
const RESTS_S: f64 = 0.5;

/// Something hard that moves: a thick line, and how fast its two ends go.
pub(crate) type Hull = (Thick, [Vec3; 2]);

/// The box that trusses are laid into: the middle of its floor, its inner size, and how
/// fast it goes.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Tray {
    pub(crate) floor: Vec3,
    pub(crate) size: Vec3,
    pub(crate) speed: Vec3,
}

/// What holds the stalk at one end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Held {
    /// It grows from the stem.
    Grows,
    /// In the jaws, which hold it between this point and the next; cut off above this one.
    Jaws { cut: usize, at: usize },
    /// By nothing, and cut off above this point.
    Loose { cut: usize },
}

/// A truss and how it moves.
#[derive(Clone, Debug)]
pub(crate) struct Vine {
    /// Number of its plant, from one.
    pub(crate) plant: u32,
    pub(crate) truss: Truss,
    /// The stalk, then the fruits.
    pub(crate) at: Vec<Vec3>,
    speed: Vec<Vec3>,
    kg: Vec<f64>,
    /// How long each part of the stalk is.
    long_m: Vec<f64>,
    /// What stays at the stem when it is cut off.
    pub(crate) stub: Vec<Vec3>,
    /// Of every joint, as its segment before sees it: where the next one went, and the
    /// moment that carried all beyond.
    went: Vec<Vec3>,
    carried: Vec<Vec3>,
    /// Of every fruit, as its segment sees it: where it was from its stalk.
    hung: Vec<Vec3>,
    /// How the first free segment is turned.
    frame: Quat,
    first: Vec3,
    pub(crate) held: Held,
    still_s: f64,
    pub(crate) awake: bool,
    /// Whether it ever moved.
    pub(crate) moved: bool,
    /// The hardest that anything hard pressed on one of its fruits.
    pub(crate) pressed_n: f64,
}

/// Between two balls or a ball and a line: what pushes the first away.
fn push(off: Vec3, apart_m: f64, stiff: f64, slides: Vec3, kg: f64) -> Option<(Vec3, f64)> {
    let far = off.length();
    if far >= apart_m || far < 1.0e-9 {
        return None;
    }
    let normal = off / far;
    let damp = 0.5 * (stiff * kg).sqrt();
    let n = (stiff * (apart_m - far) - damp * slides.dot(normal)).max(0.0);
    let along = slides - normal * slides.dot(normal);
    let speed = along.length();
    let rubs = (FRICTION * n).min(0.3 * kg / STEP_S * speed);
    Some((normal * n - along.normalize_or_zero() * rubs, n))
}

fn frames(points: &[Vec3], first: Quat) -> Vec<Quat> {
    let mut all = vec![first];
    for k in 1..points.len() - 1 {
        let (a, b) = (points[k] - points[k - 1], points[k + 1] - points[k]);
        let bend = Quat::from_rotation_arc(a.normalize_or(Vec3::X), b.normalize_or(Vec3::X));
        all.push((bend * all[k - 1]).normalize());
    }
    all
}

impl Vine {
    pub(crate) fn new(plant: u32, truss: Truss) -> Self {
        let n = truss.stalk.len();
        let mut at = truss.stalk.clone();
        at.extend(truss.hung.iter().map(|h| h.at));
        let mut kg = vec![STALK_KG; n];
        kg.extend(truss.hung.iter().map(|h| h.kg.max(STALK_KG)));
        let turns = frames(&at[..n], Quat::IDENTITY);
        let on = |k: usize| truss.hung[k].on.min(n - 2);
        let mut went = vec![Vec3::ZERO; n - 1];
        let mut carried = vec![Vec3::ZERO; n - 1];
        // From the tip on: what every segment needs to carry all beyond. Twist is not
        // passed on, as segments only know where they point.
        let mut moment = Vec3::ZERO;
        let mut beyond = 0.0;
        for j in (1..n - 1).rev() {
            let way = at[j + 1] - at[j];
            beyond += kg[j + 1];
            let mut load = Vec3::ZERO;
            for (k, hung) in truss.hung.iter().enumerate() {
                if hung.on == j + 1 {
                    beyond += kg[n + k];
                }
                if on(k) == j {
                    load += (at[n + k] - at[hung.on]).cross(GRAVITY * kg[n + k]);
                }
            }
            let needs = moment - load - way.cross(GRAVITY * beyond);
            let along = way.normalize();
            moment = needs - along * needs.dot(along);
            let back = turns[j - 1].inverse();
            went[j] = back * along;
            carried[j] = back * moment;
        }
        // It is as long as it is because its load pulls on it.
        let long_m = (0..n - 1).map(|j| {
            let way = at[j + 1] - at[j];
            let fruits = (0..truss.hung.len()).filter(|k| truss.hung[*k].on > j);
            let kg = kg[j + 1..n].iter().sum::<f64>() + fruits.map(|k| kg[n + k]).sum::<f64>();
            way.length() - (GRAVITY * kg).dot(way.normalize()) / STRETCH_N_M
        });
        let long_m = long_m.collect();
        let hung = (0..truss.hung.len())
            .map(|k| turns[on(k)].inverse() * (at[n + k] - at[truss.hung[k].on]))
            .collect();
        Self {
            plant,
            speed: vec![Vec3::ZERO; at.len()],
            kg,
            long_m,
            stub: Vec::new(),
            went,
            carried,
            hung,
            frame: Quat::IDENTITY,
            first: (at[1] - at[0]).normalize(),
            held: Held::Grows,
            still_s: 0.0,
            awake: false,
            moved: false,
            pressed_n: 0.0,
            at,
            truss,
        }
    }

    pub(crate) fn points(&self) -> usize {
        self.truss.stalk.len()
    }

    /// How thick a point or a fruit is.
    pub(crate) fn radius_m(&self, k: usize) -> f64 {
        if k < self.points() {
            stalk_radius_m(k)
        } else {
            self.truss.hung[k - self.points()].radius_m
        }
    }

    pub(crate) fn kg(&self) -> f64 {
        self.kg.iter().sum()
    }

    /// Whether all its fruits are ripe.
    pub(crate) fn ripe(&self) -> bool {
        self.truss.hung.iter().all(|h| h.ripe >= 1.0)
    }

    /// Whether it is red all over. Nobody sees whether such a truss is quite ripe.
    pub(crate) fn red(&self) -> bool {
        self.truss.hung.iter().all(|h| h.ripe >= RED)
    }

    pub(crate) fn hangs(&self) -> bool {
        self.held == Held::Grows
    }

    /// The first point that still is a part of it.
    pub(crate) fn from(&self) -> usize {
        match self.held {
            Held::Grows => 0,
            Held::Jaws { cut, .. } | Held::Loose { cut } => cut,
        }
    }

    /// The first point that moves freely.
    fn free(&self) -> usize {
        match self.held {
            Held::Grows => 2,
            Held::Jaws { at, .. } => at + 2,
            Held::Loose { cut } => cut,
        }
    }

    pub(crate) fn wake(&mut self) {
        (self.awake, self.moved, self.still_s) = (true, true, 0.0);
    }

    /// The jaws take it between `at` and the next point, and it is cut at `place`, between
    /// `cut` and the next point.
    pub(crate) fn hold(&mut self, (cut, place): (usize, Vec3), at: usize) {
        self.stub = self.at[..=cut].to_vec();
        self.stub.push(place);
        self.at[cut] = place;
        self.long_m[cut] = (self.at[cut + 1] - place).length().max(1.0e-3);
        let turns = frames(&self.at[..self.points()], self.frame);
        self.frame = turns[at - self.start()];
        self.held = Held::Jaws { cut, at };
        self.first = (self.at[at + 1] - self.at[at]).normalize();
        self.wake();
    }

    /// The jaws let it go.
    pub(crate) fn let_go(&mut self) {
        if let Held::Jaws { cut, at } = self.held {
            // The frame goes back from the jaws to where it was cut.
            for k in (cut..at).rev() {
                let (a, b) = (self.at[k + 1] - self.at[k], self.at[k + 2] - self.at[k + 1]);
                let bend = Quat::from_rotation_arc(b.normalize(), a.normalize());
                self.frame = (bend * self.frame).normalize();
            }
            self.first = (self.at[cut + 1] - self.at[cut]).normalize();
            self.held = Held::Loose { cut };
        }
    }

    /// The segment that `frame` is of.
    fn start(&self) -> usize {
        match self.held {
            Held::Grows => 0,
            Held::Jaws { at, .. } => at,
            Held::Loose { cut } => cut,
        }
    }

    /// What is in the jaws goes with them: `carry` says where a place goes, and `turn`
    /// how all turns.
    pub(crate) fn carried(&mut self, turn: Quat, carry: impl Fn(Vec3) -> Vec3, after_s: f64) {
        if let Held::Jaws { cut, at } = self.held {
            for k in cut..=at + 1 {
                let to = carry(self.at[k]);
                self.speed[k] = (to - self.at[k]) / after_s;
                self.at[k] = to;
            }
            self.frame = (turn * self.frame).normalize();
            self.first = turn * self.first;
        }
    }

    /// Forces inside of it, and weight. Gives how hard the jaws must hold.
    fn bends(&self, force: &mut [Vec3]) -> f64 {
        let (n, start) = (self.points(), self.start());
        let turns = frames(&self.at[start..n], self.frame);
        let along = |k: usize| (self.at[k + 1] - self.at[k]).normalize_or(Vec3::X);
        let couple = |force: &mut [Vec3], k: usize, moment: Vec3| {
            let way = self.at[k + 1] - self.at[k];
            let f = moment.cross(way) / way.length_squared().max(1.0e-8);
            force[k + 1] += f;
            force[k] -= f;
        };
        let weighs = self.speed.iter().zip(&self.kg).zip(&mut *force);
        for ((speed, kg), force) in weighs.skip(self.from()) {
            *force += (GRAVITY - *speed * 0.4) * *kg;
        }
        for k in start..n - 1 {
            let way = self.at[k + 1] - self.at[k];
            let pull = way.normalize_or(Vec3::X) * (STRETCH_N_M * (way.length() - self.long_m[k]));
            let f = pull + (self.speed[k + 1] - self.speed[k]) * 0.06;
            force[k] += f;
            force[k + 1] -= f;
        }
        for j in start + 1..n - 1 {
            let turn = turns[j - 1 - start];
            let r = stalk_radius_m(j);
            let stiff = STALK_PA * PI / 4.0 * r.powi(4) / self.long_m[j];
            let moment = turn * self.carried[j] + along(j).cross(turn * self.went[j]) * stiff;
            couple(force, j, moment);
            couple(force, j - 1, -moment);
        }
        for (k, hung) in self.truss.hung.iter().enumerate() {
            let (on, segment) = (hung.on, hung.on.min(n - 2));
            if on < start {
                continue;
            }
            let turn = turns[segment - start];
            let (off, kg) = (turn * self.hung[k], self.kg[n + k]);
            let slips = self.speed[n + k] - self.speed[on];
            // It grew so that its weight is carried just there.
            let lifts = -GRAVITY * kg;
            let f = lifts + (self.at[on] + off - self.at[n + k]) * PEDICEL_N_M - slips * 0.10;
            force[n + k] += f;
            force[on] -= f;
            couple(force, segment, -(self.at[n + k] - self.at[on]).cross(f));
        }
        match self.held {
            Held::Jaws { cut, at } => force[cut..=at + 1].iter().sum::<Vec3>().length(),
            _ => 0.0,
        }
    }

    fn touches(&self, force: &mut [Vec3], hulls: &[Hull], tray: &Tray) -> (f64, f64) {
        let n = self.points();
        let (mut most, mut all, mut hits) = (0.0_f64, 0.0, 0.0_f64);
        for (k, force) in force.iter_mut().enumerate().skip(self.free()) {
            let (p, r) = (self.at[k], self.radius_m(k));
            let stiff = if k < n { BARK_N_M } else { PEEL_N_M };
            for (((a, b, thick), [va, vb]), hull) in hulls.iter().zip(0..) {
                let (off, t) = distance(p, *a, *b);
                if off > r + thick {
                    continue;
                }
                // Jaws that close on a stalk may press it where they like.
                let middle = a.lerp(*b, t);
                let slips = self.speed[k] - va.lerp(*vb, t);
                if let Some((f, n_n)) = push(p - middle, r + thick, stiff, slips, self.kg[k]) {
                    *force += f;
                    all += n_n;
                    if k >= n || hull > 1 {
                        most = most.max(n_n);
                    }
                }
            }
            if self.hangs() {
                continue;
            }
            // Its floor, and walls that are thin and have two sides.
            let (half, inner) = (tray.size / 2.0, p - tray.floor);
            let over = inner.x.abs() < half.x + r && inner.z.abs() < half.z + r;
            if !over || !(-r..tray.size.y + r).contains(&inner.y) {
                continue;
            }
            let slips = self.speed[k] - tray.speed;
            let mut wall = |off: Vec3| {
                if let Some((f, n_n)) = push(off, r, stiff, slips, self.kg[k]) {
                    *force += f;
                    hits = hits.max(n_n);
                }
            };
            wall(Vec3::Y * inner.y.max(1.0e-6));
            let high = Vec3::Y * (inner.y - tray.size.y).max(0.0);
            for side in [-1.0, 1.0] {
                wall(Vec3::X * (inner.x - side * half.x) + high);
                wall(Vec3::Z * (inner.z - side * half.z) + high);
            }
        }
        (most.max(hits), all)
    }

    fn go(&mut self, force: &[Vec3], kicks: f64) {
        let (n, free) = (self.points(), self.free());
        let mut fastest = 0.0_f64;
        for (k, force) in force.iter().enumerate().skip(free) {
            if k >= n && self.truss.hung[k - n].on < self.from() {
                continue;
            }
            self.speed[k] += *force / self.kg[k] * STEP_S;
            self.at[k] += self.speed[k] * STEP_S;
            fastest = fastest.max(self.speed[k].length());
        }
        if let Held::Loose { cut } = self.held {
            let now = (self.at[cut + 1] - self.at[cut]).normalize_or(self.first);
            self.frame = (Quat::from_rotation_arc(self.first, now) * self.frame).normalize();
            self.first = now;
        }
        self.still_s = if fastest < RESTS_M_S && kicks == 0.0 {
            self.still_s + STEP_S
        } else {
            0.0
        };
        if self.still_s > RESTS_S && !matches!(self.held, Held::Jaws { .. }) {
            self.awake = false;
            self.speed.fill(Vec3::ZERO);
        }
    }

    fn bounds(&self) -> (Vec3, Vec3) {
        let points = &self.at[self.from()..];
        let low = points.iter().fold(points[0], |a, b| a.min(*b));
        let high = points.iter().fold(points[0], |a, b| a.max(*b));
        (low - Vec3::splat(0.02), high + Vec3::splat(0.02))
    }

    fn near(&self, other: &Self) -> bool {
        let ((a, b), (c, d)) = (self.bounds(), other.bounds());
        a.cmple(d).all() && c.cmple(b).all()
    }

    /// Where its parts are now.
    pub(crate) fn now(&self) -> Truss {
        let n = self.points();
        let mut truss = self.truss.clone();
        truss.stalk.clone_from_slice(&self.at[..n]);
        let from = self.from();
        let first = self.at[from];
        truss.stalk[..from].fill(first);
        for (k, hung) in truss.hung.iter_mut().enumerate() {
            hung.at = self.at[n + k];
            let to = (hung.at - self.at[hung.on]).normalize_or(-Vec3::Y);
            hung.top = hung.at - to * hung.radius_m;
        }
        truss
    }
}

/// How near two fruits of two trusses may come: as near as they grew.
fn apart(a: &Vine, i: usize, b: &Vine, j: usize, grown: bool) -> f64 {
    let sum = a.radius_m(i) + b.radius_m(j);
    if !grown {
        return sum;
    }
    let (i, j) = (i - a.points(), j - b.points());
    sum.min((a.truss.hung[i].at - b.truss.hung[j].at).length())
}

/// What came of some steps.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Felt {
    /// The most that one fruit that is not to be picked was pressed with, and the jaws
    /// had to hold.
    pub(crate) pressed_n: f64,
    pub(crate) holds_n: f64,
}

/// Lets so many steps go by for all that are awake.
pub(crate) fn run(vines: &mut [Vine], hulls: &[Hull], tray: &Tray, steps: usize) -> Felt {
    let mut felt = Felt::default();
    for vine in vines.iter_mut().filter(|vine| !vine.awake) {
        let (low, high) = vine.bounds();
        let near = hulls.iter().any(|((a, b, r), speeds)| {
            let r = Vec3::splat(r + 0.02);
            speeds.iter().any(|v| v.length() > 1.0e-6)
                && (a.min(*b) - r).cmple(high).all()
                && low.cmple(a.max(*b) + r).all()
                && vine.hangs()
        });
        if near {
            let hits = vine.at.iter().enumerate().any(|(k, p)| {
                let reach = vine.radius_m(k) + 0.004;
                hulls
                    .iter()
                    .any(|((a, b, r), _)| distance(*p, *a, *b).0 < r + reach)
            });
            if hits {
                vine.wake();
            }
        }
    }
    // Who may touch whom in these few steps.
    let mut pairs = Vec::new();
    for i in 0..vines.len() {
        for j in i + 1..vines.len() {
            if (vines[i].awake || vines[j].awake) && vines[i].near(&vines[j]) {
                pairs.push((i, j));
            }
        }
    }
    let mut moved = hulls.to_vec();
    for _ in 0..steps {
        let mut knocked: Vec<usize> = Vec::new();
        for ((a, b, _), [va, vb]) in &mut moved {
            (*a, *b) = (*a + *va * STEP_S, *b + *vb * STEP_S);
        }
        let mut forces: Vec<Vec<Vec3>> = vines
            .iter()
            .map(|vine| vec![Vec3::ZERO; if vine.awake { vine.at.len() } else { 0 }])
            .collect();
        for (i, j) in &pairs {
            let (a, b) = (&vines[*i], &vines[*j]);
            let grown = a.hangs() && b.hangs();
            for p in a.points()..a.at.len() {
                for q in b.points()..b.at.len() {
                    let off = a.at[p] - b.at[q];
                    if off.length_squared() > 0.0016 {
                        continue;
                    }
                    let most = apart(a, p, b, q, grown);
                    let kg = a.kg[p].min(b.kg[q]);
                    let slips = a.speed[p] - b.speed[q];
                    if let Some((f, n_n)) = push(off, most, 0.5 * PEEL_N_M, slips, kg) {
                        if a.awake {
                            forces[*i][p] += f;
                        }
                        if b.awake {
                            forces[*j][q] -= f;
                        }
                        if n_n > 0.2 {
                            knocked.extend([*i, *j]);
                        }
                    }
                }
            }
        }
        for (vine, force) in vines.iter_mut().zip(&mut forces) {
            if !vine.awake {
                continue;
            }
            own(vine, force);
            let holds = vine.bends(force);
            felt.holds_n = felt.holds_n.max(holds);
            let (most, all) = vine.touches(force, &moved, tray);
            vine.pressed_n = vine.pressed_n.max(most);
            if vine.hangs() {
                felt.pressed_n = felt.pressed_n.max(most);
            }
            vine.go(force, all);
        }
        for k in knocked {
            if !vines[k].awake {
                vines[k].wake();
            }
        }
    }
    felt
}

/// Fruits of one truss keep each other away.
fn own(vine: &Vine, force: &mut [Vec3]) {
    for p in vine.points()..vine.at.len() {
        for q in p + 1..vine.at.len() {
            let off = vine.at[p] - vine.at[q];
            if off.length_squared() > 0.0016 {
                continue;
            }
            let slips = vine.speed[p] - vine.speed[q];
            let most = apart(vine, p, vine, q, true);
            if let Some((f, _)) = push(off, most, 0.5 * PEEL_N_M, slips, vine.kg[p]) {
                force[p] += f;
                force[q] -= f;
            }
        }
    }
}
