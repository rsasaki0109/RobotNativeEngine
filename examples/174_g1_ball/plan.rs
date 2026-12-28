//! Looks ahead along one line over the floor: how the ball is to roll, and
//! where the feet are to land on it, so that the body stays above it.

use crate::rider::ev;

/// Knots looked ahead, and the time between two.
pub(crate) const KNOTS: usize = 40;
pub(crate) const KNOT_S: f64 = 0.03;

/// Place and speed of the body and the ball along the line.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Along {
    pub(crate) com: f64,
    pub(crate) com_v: f64,
    pub(crate) ball: f64,
    pub(crate) ball_v: f64,
}

/// A foot that stands from one knot to before another.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Stand {
    pub(crate) foot: usize,
    pub(crate) from: usize,
    pub(crate) until: usize,
    /// Where it stands now from the ball's middle; `None` if it is yet to land.
    pub(crate) now: Option<f64>,
    /// Where it likes to stand.
    pub(crate) home: f64,
    /// How far from there it lands, for the ball to carry it past.
    pub(crate) lead: f64,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Line {
    /// `g / height` of the body over the floor.
    pub(crate) ease: f64,
    /// Height of the soles over that of the body.
    pub(crate) share: f64,
    /// Place of the push on the ball for each m/s^2 of the ball.
    pub(crate) push: f64,
    /// Half the length of a sole that may be used.
    pub(crate) half: f64,
    /// How far off its home a foot may stand, inward and outward.
    pub(crate) reach: [f64; 2],
    /// Feet stand beside each other along this line.
    pub(crate) beside: bool,
}

impl Line {
    /// Where a foot may land: `reach` inward and outward of its home.
    fn range(&self, stand: &Stand) -> (f64, f64) {
        let home = stand.home;
        if stand.foot == 0 { (home - self.reach[1], home + self.reach[0]) } else { (home - self.reach[0], home + self.reach[1]) }
    }
}

/// A linear expression in the unknowns: factors, and the constant last.
type Row = Vec<f64>;

fn add(a: &Row, b: &Row, by: f64) -> Row {
    a.iter().zip(b).map(|(a, b)| a + by * b).collect()
}

/// Ball's acceleration now, places where the feet yet to land do so, and how
/// far the plan breaks its limits.
pub(crate) fn plan(line: &Line, now: &Along, stands: &[Stand], goal: &[(f64, f64)], warm: &mut Vec<f64>) -> (f64, Vec<f64>, f64) {
    let coming = stands.iter().filter(|s| s.now.is_none()).count();
    let n = KNOTS + coming;
    let zero = vec![0.0; n + 1];
    let constant = |v: f64| { let mut r = zero.clone(); r[n] = v; r };
    let unknown = |k: usize| { let mut r = zero.clone(); r[k] = 1.0; r };
    // States at the knots.
    let mut x = vec![[constant(now.com), constant(now.com_v), constant(now.ball), constant(now.ball_v)]];
    let parts = 4;
    let h = KNOT_S / f64::from(parts);
    for k in 0..KNOTS {
        let u = unknown(k);
        let [mut c, mut v, mut b, mut w] = x[k].clone();
        for _ in 0..parts {
            let a = add(&add(&c, &b, -1.0), &u, -line.push).iter().map(|f| f * line.ease).collect::<Row>();
            let half_v = add(&v, &a, 0.5 * h);
            c = add(&c, &half_v, h);
            b = add(&add(&b, &w, h), &u, 0.5 * h * h);
            w = add(&w, &u, h);
            let a = add(&add(&c, &b, -1.0), &u, -line.push).iter().map(|f| f * line.ease).collect::<Row>();
            v = add(&half_v, &a, 0.5 * h);
        }
        x.push([c, v, b, w]);
    }
    let mut cost: Vec<(Row, f64)> = Vec::new();
    let mut limits: Vec<(Row, f64, f64, f64)> = Vec::new();
    let (land, sole) = (ev("SL", 1e3), ev("SS", 3e3));
    // Where a foot is from the ball's middle at a knot.
    let mut landing = Vec::new();
    let mut next = KNOTS;
    for stand in stands {
        landing.push(if let Some(at) = stand.now { constant(at) } else {
            next += 1;
            let row = unknown(next - 1);
            let (lo, hi) = line.range(stand);
            let (lo, hi) = (lo + stand.lead, hi + stand.lead);
            limits.push((row.clone(), lo, hi, land));
            row
        });
    }
    let place = |i: usize, k: usize| {
        let stand = &stands[i];
        add(&add(&landing[i], &x[k][2], 1.0), &x[stand.from.min(KNOTS)][2], -1.0)
    };
    // A foot lands clear of the other.
    if line.beside {
        for i in (0..stands.len()).filter(|i| stands[*i].now.is_none() && stands[*i].from < KNOTS) {
            let k = stands[i].from;
            let Some(j) = (0..stands.len()).find(|j| stands[*j].foot != stands[i].foot && stands[*j].from <= k && k < stands[*j].until) else { continue; };
            let apart = add(&place(i, k), &place(j, k), -1.0);
            let clear = ev("CLEAR", 0.068);
            if stands[i].foot == 0 { limits.push((apart, -9.0, -clear, ev("SC", 3e3))); } else { limits.push((apart, clear, 9.0, ev("SC", 3e3))); }
        }
    }
    for k in 0..KNOTS {
        let u = unknown(k);
        cost.push((u.clone(), ev("QU", 5.0e-2)));
        limits.push((u.clone().iter().map(|f| f * 0.01).collect(), -0.01 * ev("UMAX", 10.0), 0.01 * ev("UMAX", 10.0), 1e3));
        // Middle of the push while the knot lasts.
        let mid = |j: usize| add(&x[k][j], &x[k + 1][j], 1.0).iter().map(|f| 0.5 * f).collect::<Row>();
        let push = add(&add(&mid(0), &mid(2), -1.0).iter().map(|f| f * line.share).collect(), &u, line.push * (1.0 - line.share));
        let on: Vec<usize> = (0..stands.len()).filter(|i| stands[*i].from <= k && k < stands[*i].until).collect();
        for &i in &on {
            let at = place(i, k);
            let home = stands[i].home;
            cost.push((add(&at, &constant(home), -1.0), ev("QR", 20.0)));
            if stands[i].from < k { let (lo, hi) = line.range(&stands[i]); let more = 0.5 * line.reach[1] + stands[i].lead.abs(); limits.push((at, lo - more, hi + more, land)); }
        }
        match on[..] {
            [i] => {
                let off = add(&push, &place(i, k), -1.0);
                cost.push((off.clone(), ev("QS", 100.0)));
                limits.push((off, -line.half, line.half, sole));
            }
            [i, j] => {
                let (i, j) = if stands[i].foot < stands[j].foot { (i, j) } else { (j, i) };
                let middle = add(&place(i, k), &place(j, k), 1.0).iter().map(|f| 0.5 * f).collect::<Row>();
                let off = add(&push, &middle, -1.0);
                cost.push((off.clone(), 0.2 * ev("QS", 100.0)));
                if line.beside {
                    limits.push((add(&push, &place(i, k), -1.0), -line.half, 9.0, sole));
                    limits.push((add(&push, &place(j, k), -1.0), -9.0, line.half, sole));
                } else { limits.push((off, -line.half, line.half, sole)); }
            }
            _ => {}
        }
    }
    for k in 1..=KNOTS {
        let last = if k == KNOTS { ev("QT", 10.0) } else { 1.0 };
        let (to, to_v) = goal[k];
        cost.push((add(&x[k][2], &constant(to), -1.0), last * ev("QB", 5.0)));
        cost.push((add(&x[k][3], &constant(to_v), -1.0), last * ev("QV", 1.0)));
        cost.push((add(&x[k][0], &constant(to), -1.0), last * ev("QC", 5.0)));
        cost.push((add(&x[k][1], &constant(to_v), -1.0), last * ev("QD", 1.0)));
    }
    solve(n, &cost, &limits, warm, line, &landing_index(stands))
}

fn landing_index(stands: &[Stand]) -> Vec<bool> { stands.iter().map(|s| s.now.is_none()).collect() }

/// Splits the quadratic program into a linear one with a fixed matrix and a
/// clamp, and goes back and forth.
fn solve(n: usize, cost: &[(Row, f64)], limits: &[(Row, f64, f64, f64)], warm: &mut Vec<f64>, _line: &Line, _l: &[bool]) -> (f64, Vec<f64>, f64) {
    let rho = ev("RHO", 1.0e2);
    let mut m = vec![0.0; n * n];
    let mut g = vec![0.0; n];
    for (row, w) in cost.iter().map(|(r, w)| (r, *w)).chain(limits.iter().map(|(r, _, _, _)| (r, 0.0))) {
        let q = if w == 0.0 { rho } else { w };
        for i in 0..n {
            if row[i] == 0.0 { continue; }
            if w != 0.0 { g[i] += q * row[i] * row[n]; }
            for j in 0..=i { m[i * n + j] += q * row[i] * row[j]; }
        }
    }
    for i in 0..n {
        for j in 0..=i {
            let mut s = m[i * n + j];
            for k in 0..j { s -= m[i * n + k] * m[j * n + k]; }
            m[i * n + j] = if i == j { s.max(1e-12).sqrt() } else { s / m[j * n + j] };
        }
    }
    let back = |mut b: Vec<f64>| {
        for i in 0..n { for k in 0..i { b[i] -= m[i * n + k] * b[k]; } b[i] /= m[i * n + i]; }
        for i in (0..n).rev() { for k in i + 1..n { b[i] -= m[k * n + i] * b[k]; } b[i] /= m[i * n + i]; }
        b
    };
    let rows = limits.len();
    if warm.len() != 2 * rows { *warm = vec![0.0; 2 * rows]; }
    let mut x = vec![0.0; n];
    let mut broken = 0.0;
    for _ in 0..ev("ITER", 60.0) as usize {
        let mut b: Vec<f64> = g.iter().map(|g| -g).collect();
        for (r, (row, _, _, _)) in limits.iter().enumerate() {
            let w = rho * (warm[r] - warm[rows + r]);
            for i in 0..n { b[i] += w * row[i]; }
        }
        x = back(b);
        broken = 0.0_f64;
        for (r, (row, lo, hi, soft)) in limits.iter().enumerate() {
            let v: f64 = (0..n).map(|i| row[i] * x[i]).sum();
            let (lo, hi) = (lo - row[n], hi - row[n]);
            let to = v + warm[rows + r];
            let z = (rho * to + soft * to.clamp(lo, hi)) / (rho + soft);
            warm[rows + r] += v - z;
            warm[r] = z;
            let _ = z;
            broken = broken.max(lo - v).max(v - hi);
        }
    }
    (x[0], x[KNOTS..].to_vec(), broken)
}
