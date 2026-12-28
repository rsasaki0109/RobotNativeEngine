//! Looks ahead along one line over the floor: how the ball is to roll, and
//! where the feet are to land on it, so that the body stays above it.
//!
//! The body is a pendulum on a ball that is light against it: the push of the
//! feet goes along the line from the ball's foot on the floor to the center of
//! mass, a little off it to make the ball roll. It must pass through the soles
//! that stand, and those are carried along by the ball. So a ball that rolls
//! under one foot goes where that foot lets it, and to go anywhere takes steps.

/// Knots looked ahead, and the time between two.
pub(crate) const KNOTS: usize = 40;
pub(crate) const KNOT_S: f64 = 0.03;

/// Weights of the squares of what should be small: how far the ball and the
/// body are from their goal, how fast they are against it, the ball's
/// acceleration, how far a foot is from its home, and the push from the middle
/// of the sole.
const BALL: f64 = 16.0;
const BODY: f64 = 15.0;
const BALL_SPEED: f64 = 9.9;
const BODY_SPEED: f64 = 7.6;
const ROLL: f64 = 0.0098;
const HOME: f64 = 2.1;
const MIDDLE: f64 = 17.0;
/// The first four of them, for the last knot, are so many times as much.
const LAST: f64 = 10.0;
/// Weights of the squares by which limits are passed. A plan always exists
/// this way, and when the robot is thrown far off it is still a good one.
const ON_SOLE: f64 = 1.05e3;
const IN_REACH: f64 = 850.0;
const CLEAR: f64 = 1.07e4;
const ROLL_LIMIT: f64 = 1.0e3;
/// Most acceleration of the ball.
const ROLL_M_S2: f64 = 25.0;
/// Accelerations are large against ways; the solver ties them so much looser.
const ROLL_SCALE: f64 = 0.01;
/// The way toward the middle of the other foot that must stay free.
const CLEAR_M: f64 = 0.101;
/// How hard the solver ties the limits to the rest, and how often it goes
/// between the two.
const TIE: f64 = 250.0;
const PASSES: usize = 70;

/// Place and speed of the body and the ball along the line.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Along {
    pub(crate) body: f64,
    pub(crate) body_v: f64,
    pub(crate) ball: f64,
    pub(crate) ball_v: f64,
}

/// A foot that stands from one knot to before another. All places of feet are
/// from the ball's middle.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Stand {
    pub(crate) foot: usize,
    pub(crate) from: usize,
    pub(crate) until: usize,
    /// Where it stands now; `None` if it is yet to land.
    pub(crate) now: Option<f64>,
    /// Where it likes to stand.
    pub(crate) home: f64,
    /// How far from there it lands, for the ball to carry it past.
    pub(crate) lead: f64,
}

/// What stays the same along a line.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Line {
    /// Gravity over the height of the body over the floor, in 1/s^2.
    pub(crate) ease: f64,
    /// Height of the soles over that of the body.
    pub(crate) share: f64,
    /// How far the push must pass the ball's foot for each m/s^2 of the ball.
    pub(crate) push: f64,
    /// How far from the middle of a sole the push may be, behind and ahead.
    pub(crate) sole_m: [f64; 2],
    /// How far off its home a foot may land, inward and outward.
    pub(crate) reach_m: [f64; 2],
    /// Whether the feet stand beside each other along this line, foot 0 before
    /// foot 1, or level with each other.
    pub(crate) beside: bool,
}

/// What to do now, along a line.
#[derive(Clone, Debug, Default)]
pub(crate) struct Plan {
    /// Acceleration of the ball, in m/s^2.
    pub(crate) roll: f64,
    /// Where the next foot is to land, if one is to.
    pub(crate) landing: Option<f64>,
}

/// A linear expression in the unknowns: their factors, then the constant.
#[derive(Clone, Debug)]
struct Row(Vec<f64>);

impl Row {
    fn constant(unknowns: usize, value: f64) -> Self {
        let mut row = vec![0.0; unknowns + 1];
        row[unknowns] = value;
        Self(row)
    }

    fn unknown(unknowns: usize, index: usize) -> Self {
        let mut row = vec![0.0; unknowns + 1];
        row[index] = 1.0;
        Self(row)
    }

    /// This and `by` times another.
    fn plus(&self, by: f64, other: &Self) -> Self {
        let pairs = self.0.iter().zip(&other.0);
        Self(pairs.map(|(a, b)| a + by * b).collect())
    }

    fn times(&self, by: f64) -> Self {
        Self(self.0.iter().map(|a| a * by).collect())
    }

    /// This less a number.
    fn less(mut self, value: f64) -> Self {
        *self.0.last_mut().expect("a constant") -= value;
        self
    }

    fn middle(&self, other: &Self) -> Self {
        self.plus(1.0, other).times(0.5)
    }
}

/// An expression, what it should be at least and at most, and the weight of the
/// square of how much it is beyond that.
type Limit = (Row, f64, f64, f64);

/// Body, its speed, ball, and its speed at a knot.
type Knot = [Row; 4];

/// The state at every knot, for an acceleration of the ball that is another
/// unknown from each knot to the next.
fn roll_out(line: &Line, now: &Along, unknowns: usize) -> Vec<Knot> {
    const PARTS: usize = 4;
    let h = KNOT_S / PARTS as f64;
    let start = [now.body, now.body_v, now.ball, now.ball_v];
    let mut knots = vec![start.map(|value| Row::constant(unknowns, value))];
    for k in 0..KNOTS {
        let roll = Row::unknown(unknowns, k);
        let [mut body, mut body_v, mut ball, mut ball_v] = knots[k].clone();
        let falls = |body: &Row, ball: &Row| {
            let off = body.plus(-1.0, ball).plus(-line.push, &roll);
            off.times(line.ease)
        };
        for _ in 0..PARTS {
            let halfway = body_v.plus(0.5 * h, &falls(&body, &ball));
            body = body.plus(h, &halfway);
            ball = ball.plus(h, &ball_v).plus(0.5 * h * h, &roll);
            ball_v = ball_v.plus(h, &roll);
            body_v = halfway.plus(0.5 * h, &falls(&body, &ball));
        }
        knots.push([body, body_v, ball, ball_v]);
    }
    knots
}

/// The feet on the ball in the time to come.
struct Feet<'a> {
    stands: &'a [Stand],
    landings: Vec<Row>,
    knots: &'a [Knot],
}

impl Feet<'_> {
    /// Where a foot is at a knot: the ball's skin there moves on ahead of its
    /// middle as fast as that goes itself.
    fn place(&self, index: usize, knot: usize) -> Row {
        let ball = |k: usize| &self.knots[k][2];
        let from = self.stands[index].from.min(KNOTS);
        let landing = &self.landings[index];
        landing.plus(1.0, ball(knot)).plus(-1.0, ball(from))
    }

    fn standing(&self, knot: usize) -> Vec<usize> {
        let stands = |i: &usize| self.stands[*i].from <= knot && knot < self.stands[*i].until;
        (0..self.stands.len()).filter(stands).collect()
    }

    /// Where the feet may land.
    fn limit_landings(&self, line: &Line, limits: &mut Vec<Limit>) {
        for (i, stand) in self.stands.iter().enumerate() {
            if stand.now.is_some() {
                continue;
            }
            let [low, high] = reach(line, stand).map(|end| end + stand.lead);
            limits.push((self.landings[i].clone(), low, high, IN_REACH));
            if !line.beside || stand.from >= KNOTS {
                continue;
            }
            for j in self.standing(stand.from) {
                if self.stands[j].foot == stand.foot {
                    continue;
                }
                let apart = self
                    .place(i, stand.from)
                    .plus(-1.0, &self.place(j, stand.from));
                let outward = if stand.foot == 0 { -1.0 } else { 1.0 };
                let apart = apart.times(outward);
                limits.push((apart, CLEAR_M, f64::INFINITY, CLEAR));
            }
        }
    }
}

fn reach(line: &Line, stand: &Stand) -> [f64; 2] {
    let [inward, outward] = line.reach_m;
    let ends = if stand.foot == 0 {
        [-outward, inward]
    } else {
        [-inward, outward]
    };
    ends.map(|end| stand.home + end)
}

/// Plans along a line; `goal` has the ball's place and speed at every knot, and
/// `memory` what the solver keeps from one plan to the next.
pub(crate) fn plan(
    line: &Line,
    now: &Along,
    stands: &[Stand],
    goal: &[(f64, f64)],
    memory: &mut Vec<f64>,
) -> Plan {
    let coming = stands.iter().filter(|stand| stand.now.is_none()).count();
    let unknowns = KNOTS + coming;
    let knots = roll_out(line, now, unknowns);
    let mut next = KNOTS..;
    let landings = stands.iter().map(|stand| match stand.now {
        Some(at) => Row::constant(unknowns, at),
        None => Row::unknown(unknowns, next.next().expect("endless")),
    });
    let feet = Feet {
        stands,
        landings: landings.collect(),
        knots: &knots,
    };
    let mut costs: Vec<(Row, f64)> = Vec::new();
    let mut limits: Vec<Limit> = Vec::new();
    feet.limit_landings(line, &mut limits);
    for k in 0..KNOTS {
        let roll = Row::unknown(unknowns, k);
        costs.push((roll.clone(), ROLL));
        let most = ROLL_M_S2 * ROLL_SCALE;
        limits.push((roll.times(ROLL_SCALE), -most, most, ROLL_LIMIT));
        let on = feet.standing(k);
        for &i in &on {
            let stand = &stands[i];
            let at = feet.place(i, k);
            costs.push((at.clone().less(stand.home), HOME));
            if stand.from < k {
                let more = 0.5 * line.reach_m[1] + stand.lead.abs();
                let [low, high] = reach(line, stand);
                limits.push((at, low - more, high + more, IN_REACH));
            }
        }
        // Where the push goes through the ball's skin, halfway to the next knot.
        let during = |part: usize| knots[k][part].middle(&knots[k + 1][part]);
        let push = during(0).plus(-1.0, &during(2)).times(line.share);
        let push = push.plus(line.push * (1.0 - line.share), &roll);
        match on[..] {
            [i] => {
                let off = push.plus(-1.0, &feet.place(i, k));
                costs.push((off.clone(), MIDDLE));
                limits.push((off, -line.sole_m[0], line.sole_m[1], ON_SOLE));
            }
            [i, j] => {
                let first_is_0 = stands[i].foot < stands[j].foot;
                let (i, j) = if first_is_0 { (i, j) } else { (j, i) };
                let (one, other) = (feet.place(i, k), feet.place(j, k));
                let off = push.plus(-1.0, &one.middle(&other));
                costs.push((off.clone(), 0.2 * MIDDLE));
                if line.beside {
                    let from_one = push.plus(-1.0, &one);
                    let from_other = push.plus(-1.0, &other);
                    limits.push((from_one, -line.sole_m[0], f64::INFINITY, ON_SOLE));
                    limits.push((from_other, f64::NEG_INFINITY, line.sole_m[1], ON_SOLE));
                } else {
                    limits.push((off, -line.sole_m[0], line.sole_m[1], ON_SOLE));
                }
            }
            _ => {}
        }
    }
    for (k, (place, speed)) in goal.iter().enumerate().skip(1) {
        let more = if k == KNOTS { LAST } else { 1.0 };
        let goals = [
            (*place, BODY),
            (*speed, BODY_SPEED),
            (*place, BALL),
            (*speed, BALL_SPEED),
        ];
        for (state, (goal, weight)) in knots[k].iter().zip(goals) {
            costs.push((state.clone().less(goal), more * weight));
        }
    }
    let solution = solve(unknowns, &costs, &limits, memory);
    Plan {
        roll: solution[0],
        landing: solution.get(KNOTS).copied(),
    }
}

/// Lower triangle of a symmetric positive matrix's root, row by row.
struct Root {
    size: usize,
    lower: Vec<f64>,
}

impl Root {
    fn new(size: usize, mut lower: Vec<f64>) -> Self {
        for i in 0..size {
            for j in 0..=i {
                let (above, row) = lower.split_at(i * size);
                let other = if i == j { row } else { &above[j * size..] };
                let shared: f64 = row[..j].iter().zip(&other[..j]).map(|(a, b)| a * b).sum();
                let left = lower[i * size + j] - shared;
                lower[i * size + j] = if i == j {
                    left.max(1.0e-12).sqrt()
                } else {
                    left / lower[j * size + j]
                };
            }
        }
        Self { size, lower }
    }

    fn solve(&self, mut b: Vec<f64>) -> Vec<f64> {
        let row = |i: usize| &self.lower[i * self.size..(i + 1) * self.size];
        for i in 0..self.size {
            let known: f64 = row(i)[..i].iter().zip(&b).map(|(l, x)| l * x).sum();
            b[i] = (b[i] - known) / row(i)[i];
        }
        for i in (0..self.size).rev() {
            b[i] /= row(i)[i];
            let x = b[i];
            for (left, l) in b[..i].iter_mut().zip(row(i)) {
                *left -= l * x;
            }
        }
        b
    }
}

/// The unknowns with the least cost, by going back and forth between the costs
/// and the limits (the alternating direction method of multipliers).
fn solve(
    unknowns: usize,
    costs: &[(Row, f64)],
    limits: &[Limit],
    memory: &mut Vec<f64>,
) -> Vec<f64> {
    let mut square = vec![0.0; unknowns * unknowns];
    let mut pull = vec![0.0; unknowns];
    let tied = limits.iter().map(|(row, ..)| (row, TIE, false));
    let paid = costs.iter().map(|(row, weight)| (row, *weight, true));
    for (Row(row), weight, pulls) in paid.chain(tied) {
        for i in 0..unknowns {
            let by = weight * row[i];
            if by == 0.0 {
                continue;
            }
            if pulls {
                pull[i] -= by * row[unknowns];
            }
            let line = &mut square[i * unknowns..=i * unknowns + i];
            line.iter_mut().zip(row).for_each(|(sum, a)| *sum += by * a);
        }
    }
    let root = Root::new(unknowns, square);
    let count = limits.len();
    if memory.len() != 2 * count {
        *memory = vec![0.0; 2 * count];
    }
    let (kept, owed) = memory.split_at_mut(count);
    let mut x = vec![0.0; unknowns];
    for _ in 0..PASSES {
        let mut b = pull.clone();
        for (r, (Row(row), ..)) in limits.iter().enumerate() {
            let by = TIE * (kept[r] - owed[r]);
            b.iter_mut().zip(row).for_each(|(sum, a)| *sum += by * a);
        }
        x = root.solve(b);
        for (r, (Row(row), low, high, weight)) in limits.iter().enumerate() {
            let value: f64 = row.iter().zip(&x).map(|(a, x)| a * x).sum();
            let to = value + owed[r];
            let within = to.clamp(low - row[unknowns], high - row[unknowns]);
            kept[r] = (TIE * to + weight * within) / (TIE + weight);
            owed[r] = to - kept[r];
        }
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_limit_gives_way_by_its_weight() {
        // Least of (x - 3)^2 + 9 (x - 1)^2 beyond x = 1 is at 1.2.
        let x = Row::unknown(1, 0);
        let costs = [(x.clone().less(3.0), 1.0)];
        let limits = [(x, f64::NEG_INFINITY, 1.0, 9.0)];
        let mut memory = Vec::new();
        for _ in 0..40 {
            solve(1, &costs, &limits, &mut memory);
        }
        let solution = solve(1, &costs, &limits, &mut memory);
        assert!((solution[0] - 1.2).abs() < 1.0e-3, "{solution:?}");
    }

    #[test]
    fn the_ball_goes_after_a_body_that_leans() {
        let line = Line {
            ease: 7.6,
            share: 0.5,
            push: 0.002,
            sole_m: [0.06; 2],
            reach_m: [0.1; 2],
            beside: false,
        };
        let now = Along {
            body: 0.02,
            body_v: 0.05,
            ball: 0.0,
            ball_v: 0.0,
        };
        let stands = [0, 1].map(|foot| Stand {
            foot,
            from: 0,
            until: usize::MAX,
            now: Some(0.0),
            home: 0.0,
            lead: 0.0,
        });
        let goal = [(0.0, 0.0); KNOTS + 1];
        let plan = plan(&line, &now, &stands, &goal, &mut Vec::new());
        assert!((1.0..ROLL_M_S2).contains(&plan.roll), "{plan:?}");
        assert_eq!(plan.landing, None);
    }
}
