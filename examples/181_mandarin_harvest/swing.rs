//! Green twigs that bend, fruits that swing on their stalks, and the fingers that
//! hold one by friction. Each twig is a chain of points with the stiffness of a round
//! rod, and steps are implicit, so that stiff and light parts stay calm.
//!
//! Chosen and not measured: green wood of 4 GPa (cut citrus wood has 8.5), a fruit
//! that gives way by 1 mm for 3 N between two plates, and friction of 0.5 on the pads
//! and 0.3 elsewhere. Twigs do not touch each other, and their leaves only weigh.

use crate::arm::{Posed, Ride, RIDE_HZ};
use crate::hand::{pad_low, OPEN_M, PADS_Z, PAD_HIGH_M, SCREW, TIP};
use crate::judge::Verdict;
use crate::limb::{distance, Thick};
use crate::pick::{Pick, Stand};
use crate::tree::{Fruit, Tree, FLATNESS, THIN_M};
use rne_math::{Quat, Transform3, Vec3};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Steps in a second.
pub(crate) const STEP_HZ: f64 = 500.0;
const DT: f64 = 1.0 / STEP_HZ;
/// Of green wood, and of a fruit.
const YOUNG_PA: f64 = 4.0e9;
const FRUIT_KG_M3: f64 = 900.0;
/// A twig with its leaves, and without.
const TWIG_KG_M: [f64; 2] = [0.030, 0.011];
const STRETCH_N_M: f64 = 3.0e4;
/// What turns a stalk back to where it grew, on its twig.
const STALK_NM: f64 = 0.12;
/// Air and leaves slow all down by this share in a second.
const DRAG_HZ: f64 = 3.0;
/// How hard a hull is to a twig, and one side of a fruit to anything.
const HULL_N_M: f64 = 4.0e3;
const PEEL_N_M: f64 = 6.0e3;
const PAD_FRICTION: f64 = 0.5;
const FRICTION: f64 = 0.3;
/// The fingers close until they press this hard.
pub(crate) const GRIP_N: f64 = 5.0;
const CLOSE_M_S: f64 = 0.06;
/// Against a fruit or a twig that presses back more than this the arm stops.
const FEELS_N: f64 = 5.0;
const GRAVITY: f64 = 9.81;

/// A twig that has been moved.
#[derive(Clone, Debug)]
struct Rod {
    points: Vec<Vec3>,
    speeds: Vec<Vec3>,
    awake: bool,
}

/// A fruit that has been moved: its middle, and how it is turned.
#[derive(Clone, Copy, Debug)]
struct Ball {
    at: Vec3,
    speed: Vec3,
    turn: Quat,
}

/// A fruit off its tree.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Loose {
    pub(crate) fruit: usize,
    ball: Ball,
    /// How it lies in the hand.
    grasp: Quat,
}

/// Where twigs and fruits are that are not where they grew.
#[derive(Clone, Debug, Default)]
pub(crate) struct Bent {
    twigs: Vec<(usize, Vec<Vec3>)>,
    fruits: Vec<(usize, Vec3, Quat)>,
}

impl Bent {
    /// The tree as it then is.
    pub(crate) fn tree(&self, tree: &Tree) -> Tree {
        let mut now = tree.clone();
        for (k, points) in &self.twigs {
            now.twigs[*k].points.clone_from(points);
        }
        let turned: BTreeMap<usize, Vec<Quat>> = self
            .twigs
            .iter()
            .map(|(k, points)| (*k, frames(&tree.twigs[*k].points, points)))
            .collect();
        for leaf in &mut now.leaves {
            let Some(turns) = turned.get(&leaf.twig) else {
                continue;
            };
            let segment = (leaf.along_twig as usize).min(turns.len() - 1);
            let at = between(&now.twigs[leaf.twig].points, leaf.along_twig);
            leaf.carry(at, turns[segment]);
        }
        for (k, at, turn) in &self.fruits {
            let fruit = &mut now.fruits[*k];
            let from = fruit.at;
            for p in &mut fruit.stalk {
                *p = *at + *turn * (*p - from);
            }
            (fruit.at, fruit.lean) = (*at, *turn);
        }
        now
    }
}

/// What came about since it was last asked.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Felt {
    /// The most that another fruit and a twig pressed against hand or arm.
    pub(crate) fruit_n: f64,
    pub(crate) twig_n: f64,
    /// The most that a twig was bent, as strain of its bark.
    pub(crate) strain: f64,
    /// How hard the fingers pressed, and how flat that made the fruit.
    pub(crate) grip_n: f64,
    pub(crate) squeezed_m: f64,
}

/// A hull of hand or arm, with how fast its two ends go.
type Hull = (Thick, [Vec3; 2]);

/// What the hand is at one step.
struct Now {
    stand: Stand,
    /// How fast a point that moves with the hand goes: at its origin, and turning.
    speed: Vec3,
    turning: Vec3,
    hulls: Vec<Hull>,
}

impl Now {
    fn speed_at(&self, p: Vec3) -> Vec3 {
        self.speed + self.turning.cross(p - self.stand.at)
    }
}

/// Hulls that are fingers: for fruits these are boxes.
const FINGERS: usize = 2;

/// Twigs, fruits and fingers as they go on.
#[derive(Clone, Debug)]
pub(crate) struct Swing {
    rods: BTreeMap<usize, Rod>,
    balls: BTreeMap<usize, Ball>,
    /// Fruits cut off.
    pub(crate) gone: Vec<usize>,
    pub(crate) loose: Option<Loose>,
    pub(crate) half_gap_m: f64,
    /// How hard each finger presses.
    presses: [f64; 2],
    /// What the blades are about to cut, and what was seen of the grip before.
    between_blades: Option<usize>,
    pub(crate) before_grip: Option<Verdict>,
    pub(crate) at_cut: Option<Verdict>,
    pub(crate) felt: Felt,
    /// Steps since this try began.
    step: usize,
    hulls: Vec<Thick>,
    young_pa: f64,
}

/// Rows of a push on up to three points: their numbers and shares.
type Shares = [(Option<usize>, f64); 3];

/// Linear equations for the speeds of some points after a step.
struct Equations {
    size: usize,
    left: Vec<f64>,
    right: Vec<f64>,
}

impl Equations {
    fn new(points: usize) -> Self {
        let size = 3 * points;
        Self {
            size,
            left: vec![0.0; size * size],
            right: vec![0.0; size],
        }
    }

    fn mass(&mut self, point: usize, kg: f64, speed: Vec3, force: Vec3) {
        let right = speed * kg + force * DT;
        for (axis, value) in right.to_array().into_iter().enumerate() {
            let row = 3 * point + axis;
            self.left[row * self.size + row] += kg * (1.0 + DRAG_HZ * DT);
            self.right[row] += value;
        }
    }

    /// A force on points by their shares, which falls by `slope` along `normal` and by
    /// `even` along all ways for each meter a second more.
    fn push(&mut self, on: &Shares, force: Vec3, (normal, slope): (Vec3, f64), even: f64) {
        let (f, n) = (force.to_array(), normal.to_array());
        for (a, by) in on {
            let Some(a) = a else { continue };
            for i in 0..3 {
                self.right[3 * a + i] += DT * by * f[i];
                for (b, other) in on {
                    let Some(b) = b else { continue };
                    for j in 0..3 {
                        let same = if i == j { even } else { 0.0 };
                        self.left[(3 * a + i) * self.size + 3 * b + j] +=
                            DT * by * other * (slope * n[i] * n[j] + same);
                    }
                }
            }
        }
    }

    /// Turns a part of a twig, from this free point to the next, by a pair of forces.
    fn twist(&mut self, from: Option<usize>, way: Vec3, moment: Vec3) {
        let force = moment.cross(way) / way.length_squared();
        let on: Shares = [
            (from, -1.0),
            (Some(from.map_or(0, |p| p + 1)), 1.0),
            (None, 0.0),
        ];
        self.push(&on, force, (Vec3::Y, 0.0), 0.0);
    }

    /// Solves them; the matrix is symmetric and mostly zero far from its middle.
    fn solve(mut self) -> Vec<Vec3> {
        let n = self.size;
        let mut first = vec![0; n];
        for row in 0..n {
            first[row] = (0..row)
                .find(|k| self.left[row * n + k] != 0.0)
                .unwrap_or(row);
            for column in first[row]..=row {
                let from = first[row].max(first[column]);
                let mut sum = self.left[row * n + column];
                for k in from..column {
                    sum -= self.left[row * n + k] * self.left[column * n + k];
                }
                self.left[row * n + column] = if row == column {
                    sum.max(1.0e-12).sqrt()
                } else {
                    sum / self.left[column * n + column]
                };
            }
        }
        let mut x = self.right;
        for row in 0..n {
            for k in first[row]..row {
                x[row] -= self.left[row * n + k] * x[k];
            }
            x[row] /= self.left[row * n + row];
        }
        for row in (0..n).rev() {
            x[row] /= self.left[row * n + row];
            for k in first[row]..row {
                x[k] -= self.left[row * n + k] * x[row];
            }
        }
        x.chunks_exact(3).map(Vec3::from_slice).collect()
    }
}

/// A place so many points along a chain.
fn between(points: &[Vec3], along: f64) -> Vec3 {
    let k = (along as usize).min(points.len() - 2);
    points[k].lerp(points[k + 1], along - k as f64)
}

/// How each part of a chain is turned from how it grew.
fn frames(grown: &[Vec3], now: &[Vec3]) -> Vec<Quat> {
    let mut turn = Quat::IDENTITY;
    grown
        .windows(2)
        .zip(now.windows(2))
        .map(|(a, b)| {
            let (was, is) = ((a[1] - a[0]).normalize(), (b[1] - b[0]).normalize());
            turn = (Quat::from_rotation_arc((turn * was).normalize(), is) * turn).normalize();
            turn
        })
        .collect()
}

/// Where two lines come closest, as shares of each.
fn closest((a, b): (Vec3, Vec3), (c, d): (Vec3, Vec3)) -> (f64, f64) {
    let (u, v, w) = (b - a, d - c, a - c);
    let (uu, uv, vv) = (u.dot(u).max(1e-12), u.dot(v), v.dot(v).max(1e-12));
    let (uw, vw) = (u.dot(w), v.dot(w));
    let flat = uu * vv - uv * uv;
    let s = if flat > 1.0e-12 * uu * vv {
        ((uv * vw - vv * uw) / flat).clamp(0.0, 1.0)
    } else {
        0.5
    };
    let t = ((uv * s + vw) / vv).clamp(0.0, 1.0);
    (((uv * t - uw) / uu).clamp(0.0, 1.0), t)
}

/// The blades as thick lines.
fn blades(stand: &Stand, open_rad: f64) -> [Thick; 2] {
    let ahead = TIP - Vec3::new(0.0, SCREW.y, SCREW.z);
    let up = Vec3::X.cross(ahead.normalize()).normalize();
    [-1.0, 1.0].map(|side| {
        let screw = Vec3::new(side * SCREW.x, SCREW.y, SCREW.z);
        let tip = screw + Quat::from_axis_angle(up, -side * open_rad) * ahead
            - Vec3::X * (side * SCREW.x);
        let pose = stand.pose();
        (
            pose.transform_point(screw),
            pose.transform_point(tip),
            0.0015,
        )
    })
}

fn weight_kg(fruit: &Fruit) -> f64 {
    FRUIT_KG_M3 * FLATNESS * 4.0 / 3.0 * PI * fruit.radius_m.powi(3)
}

/// From the middle of a fruit to its peel, this way.
fn reach(fruit: &Fruit, turn: Quat, way: Vec3) -> f64 {
    let way = turn.inverse() * way;
    fruit.radius_m * Vec3::new(way.x, way.y * FLATNESS, way.z).length()
}

/// A push with friction on some points, which now go at `speed`.
struct Touch {
    normal: Vec3,
    press_n: f64,
    stiff: f64,
    friction: f64,
    /// Of what touches them.
    speed: Vec3,
    slides: Vec3,
    /// Below this speed it sticks, more or less.
    creep: f64,
}

impl Touch {
    fn put(&self, on: &Shares, equations: &mut Equations) {
        let normal = self.normal;
        let past = self.slides - self.speed;
        let past = past - normal * past.dot(normal);
        let rub = self.friction * self.press_n / past.length().max(self.creep);
        let force = normal * (self.press_n + self.stiff * DT * self.speed.dot(normal))
            + (self.speed - normal * self.speed.dot(normal)) * rub;
        // Along the normal there is only the spring.
        equations.push(on, force, (normal, self.stiff * DT - rub), rub);
    }
}

impl Swing {
    pub(crate) fn new() -> Self {
        Self {
            rods: BTreeMap::new(),
            balls: BTreeMap::new(),
            gone: Vec::new(),
            loose: None,
            half_gap_m: OPEN_M,
            presses: [0.0; 2],
            between_blades: None,
            before_grip: None,
            at_cut: None,
            felt: Felt::default(),
            step: 0,
            hulls: Vec::new(),
            young_pa: YOUNG_PA,
        }
    }

    /// A new try begins, where the last one ended.
    pub(crate) fn begin(&mut self) {
        self.step = 0;
        self.hulls.clear();
        self.felt = Felt::default();
        (self.before_grip, self.at_cut) = (None, None);
    }

    pub(crate) fn bent(&self) -> Bent {
        Bent {
            twigs: self
                .rods
                .iter()
                .map(|(k, rod)| (*k, rod.points.clone()))
                .collect(),
            fruits: self
                .balls
                .iter()
                .map(|(k, ball)| (*k, ball.at, ball.turn))
                .collect(),
        }
    }

    /// The fruit that was cut off, if it has not fallen to the ground.
    pub(crate) fn held(&self, tree: &Tree) -> Option<(usize, Transform3)> {
        let loose = self.loose?;
        let fruit = &tree.fruits[loose.fruit];
        Some((
            loose.fruit,
            Transform3 {
                translation: loose.ball.at,
                rotation: loose.ball.turn * Quat::from_rotation_y(fruit.turn),
                scale: Vec3::ONE,
            },
        ))
    }

    /// The fruit that hangs nearest to here, and how far it is from where it grew.
    pub(crate) fn nearest(&self, tree: &Tree, here: Vec3) -> Option<(usize, Vec3, f64)> {
        let hang = (0..tree.fruits.len()).filter(|k| !self.gone.contains(k));
        let at = hang.map(|k| (k, self.ball(tree, k).at));
        let (k, at) = at.min_by(|a, b| (a.1 - here).length().total_cmp(&(b.1 - here).length()))?;
        Some((k, at, (at - tree.fruits[k].at).length()))
    }

    pub(crate) fn speed(&self) -> Vec3 {
        self.loose.map_or(Vec3::ZERO, |loose| loose.ball.speed)
    }

    /// Whether both fingers press on something.
    pub(crate) fn grips(&self) -> bool {
        self.presses.iter().all(|n| *n > 0.3)
    }

    /// Goes on with this pick until then. With `feels` it ends where something presses
    /// too hard or wood does not give way; otherwise it says the first such.
    pub(crate) fn run(
        &mut self,
        tree: &Tree,
        pick: &Pick,
        ride: &Ride,
        until_s: f64,
        feels: bool,
    ) -> Option<(f64, &'static str)> {
        let mut first = None;
        while (self.step + 1) as f64 * DT <= until_s + 1.0e-9 {
            self.step += 1;
            let time_s = self.step as f64 * DT;
            let arm = arm_at(ride, time_s);
            let moment = pick.at(time_s);
            self.judge(tree, pick, time_s, &moment.stand);
            let (hand, before) = (moment.stand.pose(), pick.at(time_s - DT).stand.pose());
            let mut hulls = arm.lines(&moment.stand, self.half_gap_m);
            hulls.extend(blades(&moment.stand, moment.blades_rad));
            if self.hulls.is_empty() {
                self.hulls.clone_from(&hulls);
            }
            let turned = hand.rotation * before.rotation.inverse();
            let now = Now {
                stand: moment.stand,
                speed: (hand.translation - before.translation) / DT,
                turning: Vec3::new(turned.x, turned.y, turned.z) * (2.0 * turned.w.signum() / DT),
                hulls: hulls
                    .iter()
                    .zip(&self.hulls)
                    .map(|(a, b)| (*a, [(a.0 - b.0) / DT, (a.1 - b.1) / DT]))
                    .collect(),
            };
            self.hulls = hulls;
            self.fingers(pick.closes(time_s));
            let pressed = self.advance(tree, &now);
            if first.is_none() {
                let wood = self.step.is_multiple_of(10)
                    && arm.touches_wood(&moment.stand, self.half_gap_m, tree);
                first = pressed
                    .or(wood.then_some("wood"))
                    .map(|what| (time_s, what));
                if feels && first.is_some() {
                    return first;
                }
            }
        }
        first
    }

    /// What is between the fingers and the blades as they close.
    fn judge(&mut self, tree: &Tree, pick: &Pick, time_s: f64, stand: &Stand) {
        let at = |event_s: f64| (event_s * STEP_HZ).round() as usize == self.step;
        let [closes_s, cuts_s, off_s] = pick.grip_times_s();
        debug_assert!(time_s >= 0.0);
        if !pick.grips() {
            return;
        }
        if at(closes_s) || at(cuts_s) {
            let now = self.bent().tree(tree);
            let verdict = Verdict::of(&now, &self.gone, stand);
            if at(closes_s) {
                self.before_grip = verdict;
            } else {
                self.at_cut = verdict;
                let cut = verdict.filter(|v| v.stub_m.is_some());
                self.between_blades = cut.map(|v| v.fruit);
            }
        }
        if at(off_s) {
            let Some(fruit) = self.between_blades.take() else {
                return;
            };
            let ball = self.ball(tree, fruit);
            self.balls.remove(&fruit);
            self.wake(tree, tree.fruits[fruit].twig);
            self.gone.push(fruit);
            self.loose = Some(Loose {
                fruit,
                ball,
                grasp: stand.rotation().inverse() * ball.turn,
            });
        }
    }

    fn ball(&self, tree: &Tree, k: usize) -> Ball {
        self.balls.get(&k).copied().unwrap_or(Ball {
            at: tree.fruits[k].at,
            speed: Vec3::ZERO,
            turn: Quat::IDENTITY,
        })
    }

    /// The fingers close until they press hard enough, or open.
    fn fingers(&mut self, close: bool) {
        let press = 0.5 * (self.presses[0] + self.presses[1]);
        let speed = if close {
            -CLOSE_M_S * (1.0 - press / GRIP_N).clamp(-1.0, 1.0)
        } else {
            2.0 * CLOSE_M_S
        };
        self.half_gap_m = (self.half_gap_m + speed * DT).clamp(0.006, OPEN_M);
        if close {
            self.felt.grip_n = self.felt.grip_n.max(press);
        }
        self.presses = [0.0; 2];
    }

    fn wake(&mut self, tree: &Tree, k: usize) {
        let points = &tree.twigs[k].points;
        self.rods
            .entry(k)
            .or_insert_with(|| Rod {
                points: points.clone(),
                speeds: vec![Vec3::ZERO; points.len()],
                awake: true,
            })
            .awake = true;
    }

    /// Wakes the twigs that something comes near to, and lets the calm ones rest.
    fn watch(&mut self, tree: &Tree, now: &Now) {
        for (k, twig) in tree.twigs.iter().enumerate() {
            let points = self.rods.get(&k).map_or(&twig.points, |rod| &rod.points);
            let fruit = twig.fruit.filter(|f| !self.gone.contains(f));
            let ball = fruit.map(|f| (self.ball(tree, f).at, tree.fruits[f].radius_m));
            let (a, b) = (points[0], points[points.len() - 1]);
            let (middle, mut wide) = (a.lerp(b, 0.5), 0.0_f64);
            for p in points {
                wide = wide.max((*p - middle).length());
            }
            if let Some((at, radius)) = ball {
                wide = wide.max((at - middle).length() + radius);
            }
            let near = now
                .hulls
                .iter()
                .any(|((a, b, r), _)| distance(middle, *a, *b).0 < wide + r + 0.04);
            let pushed = ball.is_some_and(|(at, radius)| {
                self.balls.iter().any(|(other, it)| {
                    Some(*other) != fruit
                        && (it.at - at).length() < radius + tree.fruits[*other].radius_m + 0.01
                })
            });
            let awake = self.rods.get(&k).is_some_and(|rod| rod.awake);
            if (near || pushed) && !awake {
                self.wake(tree, k);
            } else if awake && !near {
                let ball_speed = fruit.map_or(0.0, |f| self.ball(tree, f).speed.length());
                let rod = self.rods.get_mut(&k).expect("it is awake");
                let most = rod
                    .speeds
                    .iter()
                    .map(|v| v.length())
                    .fold(ball_speed, f64::max);
                if most < 2.0e-4 {
                    rod.awake = false;
                }
            }
        }
    }

    /// One step. Says what presses too hard.
    fn advance(&mut self, tree: &Tree, now: &Now) -> Option<&'static str> {
        if self.step % 10 == 1 {
            self.watch(tree, now);
        }
        let mut found = None;
        let awake: Vec<usize> = self
            .rods
            .iter()
            .filter(|(_, rod)| rod.awake)
            .map(|(k, _)| *k)
            .collect();
        for k in awake {
            found = found.or(self.advance_twig(tree, now, k));
        }
        if let Some(mut loose) = self.loose {
            let fruit = &tree.fruits[loose.fruit];
            let mut equations = Equations::new(1);
            let kg = weight_kg(fruit);
            equations.mass(0, kg, loose.ball.speed, Vec3::Y * (-GRAVITY * kg));
            self.press(tree, now, loose.fruit, &loose.ball, 0, &mut equations);
            loose.ball.speed = equations.solve()[0];
            loose.ball.at += loose.ball.speed * DT;
            if self.grips() {
                loose.ball.turn = now.stand.rotation() * loose.grasp;
            }
            let low = loose.ball.at.y < fruit.radius_m;
            self.loose = (!low).then_some(loose);
        }
        found
    }

    /// Everything that presses on a fruit. The most that presses on it, but for pads
    /// and blades.
    fn press(
        &mut self,
        tree: &Tree,
        now: &Now,
        k: usize,
        ball: &Ball,
        point: usize,
        equations: &mut Equations,
    ) -> f64 {
        let fruit = &tree.fruits[k];
        let on: Shares = [(Some(point), 1.0), (None, 0.0), (None, 0.0)];
        let mut most: f64 = 0.0;
        let mut touch =
            |from: Vec3, thick: f64, speed: Vec3, (friction, creep, give): (f64, f64, f64)| {
                let way = ball.at - from;
                let normal = way.normalize_or(Vec3::Y);
                let deep = thick + reach(fruit, ball.turn, normal) - way.length();
                if deep <= 0.0 {
                    return 0.0;
                }
                let stiff = PEEL_N_M * give;
                let press_n = stiff * deep;
                Touch {
                    normal,
                    press_n,
                    stiff,
                    friction,
                    speed,
                    slides: ball.speed,
                    creep,
                }
                .put(&on, equations);
                press_n
            };
        let blades = now.hulls.len() - 2;
        for ((a, b, r), [u, v]) in &now.hulls[FINGERS..blades] {
            let (_, t) = distance(ball.at, *a, *b);
            most = most.max(touch(
                a.lerp(*b, t),
                *r,
                u.lerp(*v, t),
                (FRICTION, 0.01, 1.0),
            ));
        }
        // The fingers, as boxes.
        let pose = now.stand.pose();
        let seen = pose.inverse().transform_point(ball.at);
        for (finger, side) in [-1.0, 1.0].into_iter().enumerate() {
            let z = seen.z.clamp(PADS_Z[0], -0.070);
            let low = pad_low(z);
            let x = (side * seen.x).clamp(self.half_gap_m, self.half_gap_m + 0.015);
            let from = Vec3::new(side * x, seen.y.clamp(low, low + PAD_HIGH_M), z);
            let from = pose.transform_point(from);
            let opens = if finger == 0 { -1.0 } else { 1.0 };
            debug_assert!(opens == side);
            let press_n = touch(from, 0.0, now.speed_at(from), (PAD_FRICTION, 2.0e-4, 1.0));
            self.presses[finger] = self.presses[finger].max(press_n);
            self.felt.squeezed_m = self.felt.squeezed_m.max(2.0 * press_n / PEEL_N_M);
        }
        // Other fruits, each of which gives way, and wood that does not.
        for (other, its) in &self.balls {
            if *other != k && !self.gone.contains(other) {
                let thick = reach(&tree.fruits[*other], its.turn, ball.at - its.at)
                    / (ball.at - its.at).length().max(1.0e-9);
                touch(its.at, thick, its.speed, (FRICTION, 0.01, 0.5));
            }
        }
        if (ball.at - fruit.at).length() < 0.3 {
            for (a, b, r) in &fruit.near_wood {
                let (_, t) = distance(ball.at, *a, *b);
                touch(a.lerp(*b, t), *r, Vec3::ZERO, (FRICTION, 0.01, 1.0));
            }
        }
        most
    }

    fn advance_twig(&mut self, tree: &Tree, now: &Now, k: usize) -> Option<&'static str> {
        let twig = &tree.twigs[k];
        let rod = self.rods.get(&k).expect("it is awake").clone();
        let count = rod.points.len();
        // The first point is held by thicker wood.
        let free = |point: usize| point.checked_sub(1);
        let hangs = twig.fruit.filter(|f| !self.gone.contains(f));
        let mut equations = Equations::new(count - 1 + usize::from(hangs.is_some()));
        let turns = frames(&twig.points, &rod.points);
        let long = |p: usize| (twig.points[p + 1] - twig.points[p]).length();
        for p in 1..count {
            let meters = 0.5 * (long(p - 1) + if p + 1 < count { long(p) } else { 0.0 });
            let kg = meters * TWIG_KG_M[usize::from(p < twig.old)];
            equations.mass(p - 1, kg, rod.speeds[p], Vec3::ZERO);
        }
        let bends = self.young_pa * PI / 4.0 * THIN_M.powi(4);
        for p in 0..count - 1 {
            let way = rod.points[p + 1] - rod.points[p];
            let (is, normal) = (way.length(), way.normalize());
            let on: Shares = [(free(p), -1.0), (free(p + 1), 1.0), (None, 0.0)];
            let force = normal * (-STRETCH_N_M * (is - long(p)));
            equations.push(&on, force, (normal, STRETCH_N_M * DT), 0.0);
            // How much it turns here, and how much it did as it grew.
            let (before, was, turn) = match p.checked_sub(1) {
                Some(q) => (
                    (rod.points[p] - rod.points[q]) / long(q),
                    (twig.points[p] - twig.points[q]) / long(q),
                    turns[q],
                ),
                None => (twig.ahead, twig.ahead, Quat::IDENTITY),
            };
            let grown = (twig.points[p + 1] - twig.points[p]) / long(p) - was;
            let more = way / long(p) - before - turn * grown;
            let part = match p.checked_sub(1) {
                Some(q) => 0.5 * (long(q) + long(p)),
                None => 0.5 * long(p),
            };
            self.felt.strain = self.felt.strain.max(THIN_M * more.length() / part);
            // Chords are shorter than angles: this keeps a sharp bend from folding flat.
            let sharp = 1.0 / (1.0 - 0.25 * more.length_squared()).max(0.05);
            let (stiff, a, b) = (
                sharp * bends / part,
                1.0 / long(p),
                p.checked_sub(1).map_or(0.0, |q| 1.0 / long(q)),
            );
            let on: Shares = [
                (p.checked_sub(1).and_then(free), b),
                (free(p), -a - b),
                (free(p + 1), a),
            ];
            equations.push(&on, -more * stiff, (Vec3::X, 0.0), stiff * (DT + 0.002));
            // The part before holds against it, as what grew bent turns with it.
            if let Some(q) = p.checked_sub(1) {
                let moment = (turn * grown).cross(more) * stiff;
                equations.twist(free(q), rod.points[p] - rod.points[q], moment);
            }
        }
        // The twig grew under the weight of its fruit, and has that in its wood.
        if let Some(fruit) = twig.fruit.map(|f| &tree.fruits[f]) {
            let segment = (fruit.along_twig as usize).min(count - 2);
            let share = fruit.along_twig - segment as f64;
            let on: Shares = [
                (free(segment), 1.0 - share),
                (free(segment + 1), share),
                (None, 0.0),
            ];
            let load = Vec3::Y * (weight_kg(fruit) * GRAVITY);
            equations.push(&on, load, (Vec3::Y, 0.0), 0.0);
        }
        let mut most = [0.0_f64; 2];
        most[0] = self.press_twig(now, k, &mut equations);
        let mut ball = None;
        if let Some(f) = hangs {
            let (found, press_n) = self.hang(tree, now, (f, &turns, &rod), &mut equations);
            most[1] = press_n;
            ball = Some((f, found));
        }
        let speeds = equations.solve();
        let rod = self.rods.get_mut(&k).expect("it is awake");
        rod.speeds[1..].copy_from_slice(&speeds[..count - 1]);
        for (p, speed) in rod.points[1..].iter_mut().zip(&speeds) {
            *p += *speed * DT;
        }
        if let Some((f, mut ball)) = ball {
            let fruit = &tree.fruits[f];
            ball.speed = speeds[count - 1];
            ball.at += ball.speed * DT;
            let grown = fruit.at - between(&twig.points, fruit.along_twig);
            let is = ball.at - between(&rod.points, fruit.along_twig);
            let segment = (fruit.along_twig as usize).min(turns.len() - 1);
            let carried = turns[segment];
            let arc = Quat::from_rotation_arc((carried * grown).normalize(), is.normalize());
            ball.turn = arc * carried;
            self.balls.insert(f, ball);
        }
        self.felt.twig_n = self.felt.twig_n.max(most[0]);
        self.felt.fruit_n = self.felt.fruit_n.max(most[1]);
        if most[1] > FEELS_N {
            Some("fruit")
        } else {
            (most[0] > FEELS_N).then_some("twig")
        }
    }

    /// Hand and arm press on a twig. Says how much at most.
    fn press_twig(&self, now: &Now, k: usize, equations: &mut Equations) -> f64 {
        let rod = &self.rods[&k];
        let mut most: f64 = 0.0;
        for p in 0..rod.points.len() - 1 {
            let (from, to) = (rod.points[p], rod.points[p + 1]);
            for ((a, b, r), [u, v]) in &now.hulls {
                let (s, t) = closest((from, to), (*a, *b));
                let (at, hull) = (from.lerp(to, s), a.lerp(*b, t));
                let way = at - hull;
                let deep = r + THIN_M - way.length();
                if deep <= 0.0 || (p == 0 && s < 0.2) {
                    continue;
                }
                let press_n = HULL_N_M * deep;
                most = most.max(press_n);
                let on: Shares = [(p.checked_sub(1), 1.0 - s), (Some(p), s), (None, 0.0)];
                Touch {
                    normal: way.normalize_or(Vec3::Y),
                    press_n,
                    stiff: HULL_N_M,
                    friction: FRICTION,
                    speed: u.lerp(*v, t),
                    slides: rod.speeds[p].lerp(rod.speeds[p + 1], s),
                    creep: 0.01,
                }
                .put(&on, equations);
            }
        }
        most
    }

    /// A fruit on its stalk. Gives it, and how much hand and arm press on it.
    fn hang(
        &mut self,
        tree: &Tree,
        now: &Now,
        (f, turns, rod): (usize, &[Quat], &Rod),
        equations: &mut Equations,
    ) -> (Ball, f64) {
        let (fruit, ball) = (&tree.fruits[f], self.ball(tree, f));
        let twig = &tree.twigs[fruit.twig].points;
        let (mine, kg) = (rod.points.len() - 1, weight_kg(fruit));
        let segment = (fruit.along_twig as usize).min(turns.len() - 1);
        let share = fruit.along_twig - segment as f64;
        equations.mass(mine, kg, ball.speed, Vec3::Y * (-GRAVITY * kg));
        let root = between(&rod.points, fruit.along_twig);
        let on: Shares = [
            (segment.checked_sub(1), share - 1.0),
            (Some(segment), -share),
            (Some(mine), 1.0),
        ];
        // Its stalk keeps its length, and turns back to how it grew under the load.
        let grown = fruit.at - between(twig, fruit.along_twig);
        let (long, way) = (grown.length(), ball.at - root);
        let normal = way.normalize();
        let pull = STRETCH_N_M * (way.length() - long);
        equations.push(&on, -normal * pull, (normal, STRETCH_N_M * DT), 0.0);
        let stiff = STALK_NM / (long * long);
        let c = grown / long;
        let raised = (Vec3::Y - c * c.y) * (kg * GRAVITY / stiff);
        let back = (turns[segment] * grown + raised - way) * stiff;
        let back = back - normal * back.dot(normal);
        equations.push(&on, back, (normal, -stiff * DT), stiff * DT);
        let part = rod.points[segment + 1] - rod.points[segment];
        // The twig grew under this turn, too.
        let moment = (grown.cross(raised) * stiff) - way.cross(back);
        equations.twist(segment.checked_sub(1), part, moment);
        let most = self.press(tree, now, f, &ball, mine, equations);
        // Hand and blades push the stalk aside, but not the one that is being cut.
        if self.between_blades != Some(f) {
            let top = ball.at + ball.turn * (fruit.top() - fruit.at);
            for ((a, b, r), [u, v]) in &now.hulls {
                let (s, t) = closest((root, top), (*a, *b));
                let (at, hull) = (root.lerp(top, s), a.lerp(*b, t));
                let way = at - hull;
                let deep = r + THIN_M - way.length();
                if deep <= 0.0 {
                    continue;
                }
                let s = s * (top - root).length() / long;
                let on: Shares = [
                    (on[0].0, (1.0 - s) * (1.0 - share)),
                    (on[1].0, (1.0 - s) * share),
                    (Some(mine), s),
                ];
                let speed = |point: Option<usize>| point.map_or(Vec3::ZERO, |p| rod.speeds[p + 1]);
                Touch {
                    normal: way.normalize_or(Vec3::Y),
                    press_n: HULL_N_M * deep,
                    stiff: HULL_N_M,
                    friction: FRICTION,
                    speed: u.lerp(*v, t),
                    slides: speed(on[0].0) * on[0].1 + speed(on[1].0) * on[1].1 + ball.speed * s,
                    creep: 0.01,
                }
                .put(&on, equations);
            }
        }
        (ball, most)
    }
}

/// The arm between two steps of its ride.
pub(crate) fn arm_at(ride: &Ride, time_s: f64) -> Posed {
    let last = ride.steps.len() - 1;
    let x = (time_s * RIDE_HZ).min(last as f64);
    let (k, part) = (x as usize, x.fract());
    let (a, b) = (ride.steps[k], ride.steps[(k + 1).min(last)]);
    let mut joints = a.joints;
    for (q, to) in joints.iter_mut().zip(b.joints) {
        *q += (to - *q) * part;
    }
    Posed {
        shoulder: a.shoulder.lerp(b.shoulder, part),
        joints,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tree::Twig;

    fn no_hand() -> Now {
        Now {
            stand: Stand {
                at: Vec3::new(50.0, 1.0, 50.0),
                turn: 0.0,
                dip: 0.0,
            },
            speed: Vec3::ZERO,
            turning: Vec3::ZERO,
            hulls: vec![
                (
                    (Vec3::splat(50.0), Vec3::splat(51.0), 0.01),
                    [Vec3::ZERO; 2]
                );
                4
            ],
        }
    }

    #[test]
    fn a_tree_that_nothing_touches_stays_as_it_grew() {
        let tree = Tree::grow(3);
        let mut swing = Swing::new();
        for k in 0..60 {
            swing.wake(&tree, k);
        }
        for _ in 0..250 {
            for k in 0..60 {
                swing.advance_twig(&tree, &no_hand(), k);
            }
        }
        let mut most: f64 = 0.0;
        for (k, rod) in &swing.rods {
            for (a, b) in rod.points.iter().zip(&tree.twigs[*k].points) {
                most = most.max((*a - *b).length());
            }
        }
        for (k, ball) in &swing.balls {
            most = most.max((ball.at - tree.fruits[*k].at).length());
        }
        println!("{} fruits, {most} m", swing.balls.len());
        assert!(swing.balls.len() > 3 && most < 2.0e-4, "{most}");
    }

    #[test]
    fn twigs_that_are_knocked_come_to_rest() {
        let tree = Tree::grow(10);
        let mut swing = Swing::new();
        let count = tree.twigs.len().min(120);
        for k in 0..count {
            swing.wake(&tree, k);
            let speeds = &mut swing.rods.get_mut(&k).expect("awake").speeds;
            for (p, speed) in speeds.iter_mut().enumerate().skip(1) {
                *speed = Vec3::new(1.0, 0.6, -0.8) * (0.15 * p as f64);
            }
        }
        for _ in 0..3000 {
            for k in 0..count {
                swing.advance_twig(&tree, &no_hand(), k);
            }
        }
        let far = |k: &usize, rod: &Rod| {
            let pairs = rod.points.iter().zip(&tree.twigs[*k].points);
            pairs.map(|(a, b)| (*a - *b).length()).fold(0.0, f64::max)
        };
        let mut off: Vec<f64> = swing.rods.iter().map(|(k, rod)| far(k, rod)).collect();
        off.sort_by(f64::total_cmp);
        println!("at most {:?} m", &off[count - 5..]);
        assert!(off[count - 1] < 0.003);
    }

    #[test]
    fn a_twig_rises_as_a_beam_does_when_its_fruit_is_cut_off() {
        let mut tree = Tree::grow(3);
        let mut fruit = tree.fruits[0].clone();
        let long = 0.2;
        let points: Vec<Vec3> = (0..=8)
            .map(|k| Vec3::new(long * f64::from(k) / 8.0, 1.0, 0.0))
            .collect();
        (fruit.radius_m, fruit.twig, fruit.along_twig) = (0.012, 0, 8.0);
        fruit.at = points[8] - Vec3::Y * 0.06;
        let load_n = weight_kg(&fruit) * GRAVITY;
        tree.fruits = vec![fruit];
        tree.twigs = vec![Twig {
            points,
            old: 0,
            ahead: Vec3::X,
            fruit: Some(0),
        }];
        let mut swing = Swing::new();
        swing.wake(&tree, 0);
        let run = |swing: &mut Swing| {
            for _ in 0..2500 {
                swing.advance_twig(&tree, &no_hand(), 0);
            }
            swing.rods[&0].points[8].y - 1.0
        };
        let hangs = run(&mut swing);
        swing.gone.push(0);
        let rises = run(&mut swing);
        let bends = YOUNG_PA * PI / 4.0 * THIN_M.powi(4);
        let beam = load_n * long.powi(3) / (3.0 * bends);
        println!("{hangs} then {rises}, a beam {beam}");
        assert!(hangs.abs() < 1.0e-5);
        assert!((rises / beam - 1.0).abs() < 0.05);
    }
}
