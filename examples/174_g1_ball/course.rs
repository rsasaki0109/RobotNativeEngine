//! The way to go: winding through gates into a circle.

use rne_math::{Quat, Vec3};
use std::f64::consts::{PI, TAU};

/// Pieces that the way is cut into to measure it.
const PIECES: usize = 400;
/// Part of the time in which the ball gains its speed, and loses it again.
const RAMP: f64 = 0.22;
/// How far it backs off from the end if it is to, and in how long.
const BACKS_M: f64 = 0.5;
pub(crate) const BACKS_S: f64 = 6.0;
/// How long it moves aside if it is to.
pub(crate) const ASIDE_S: f64 = 1.5;
/// How long it takes to ride on again.
const ONWARD_S: f64 = 1.0;
/// When it is where it fetches something first, when it leaves again, and when
/// it turns around to where the way goes; all from the time at which it sets off.
const THERE_S: f64 = 4.0;
const LEAVES_S: f64 = 10.0;
const TURNS_S: [f64; 2] = [13.5, 18.5];
/// How much later it leaves than that at most.
const LATEST_S: f64 = 15.0;
/// How long it takes to move aside and turn to what it fetches, and then to go
/// straight ahead to it; the second begins before the first is over.
const PART_S: f64 = 2.6;
/// Between the posts of a gate.
pub(crate) const GATE_M: f64 = 1.0;
/// Where the gates are, as parts of the way along x: where it is farthest to
/// one side, where it crosses over at its steepest, and farthest to the other.
const GATES: [f64; 3] = [1.0 / 3.0, 0.5, 2.0 / 3.0];

/// Where the ball is to be, how fast, and which way the robot is to face.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Goal {
    pub(crate) ball: Vec3,
    pub(crate) velocity: Vec3,
    pub(crate) yaw: f64,
}

/// A way from the origin along +x, first to one side, then to the other.
#[derive(Clone, Debug)]
pub(crate) struct Course {
    pub(crate) begin_s: f64,
    pub(crate) end_s: f64,
    /// When to back off again after the end, if ever.
    pub(crate) backs_from_s: f64,
    /// When it is to move aside after the end, and how far, each time.
    pub(crate) aside: Vec<(f64, Vec3)>,
    /// Whether it gets off the ball in the end, and since when it is at that and
    /// how fast it rides on for it.
    pub(crate) gets_off: bool,
    leaves: Option<(f64, f64)>,
    /// When it sets off to fetch something, if it does, to where, and how it is
    /// to face there.
    fetches: Option<(f64, Vec3, f64)>,
    /// How much later than planned it leaves with that.
    late_s: f64,
    far_m: f64,
    aside_m: f64,
    gates: &'static [f64],
    /// Length of the way to each piece's begin.
    lengths_m: Vec<f64>,
}

impl Goal {
    /// How far something is ahead, the way that it faces.
    pub(crate) fn ahead(&self, way: Vec3) -> f64 {
        way.dot(Quat::from_rotation_y(self.yaw) * Vec3::X)
    }
}

impl Course {
    /// A course that ends `far_m` ahead, winds by `aside_m` to each side, first
    /// to the right if that is positive, and is ridden at up to `speed_m_s`.
    pub(crate) fn new(begin_s: f64, far_m: f64, aside_m: f64, speed_m_s: f64) -> Self {
        let mut course = Self {
            begin_s,
            end_s: begin_s,
            backs_from_s: f64::INFINITY,
            aside: Vec::new(),
            gets_off: true,
            leaves: None,
            fetches: None,
            late_s: 0.0,
            far_m,
            aside_m,
            gates: &GATES,
            lengths_m: vec![0.0],
        };
        let mut length = 0.0;
        for piece in 0..PIECES {
            let part = (piece as f64 + 0.5) / PIECES as f64;
            length += course.slope(part).length() / PIECES as f64;
            course.lengths_m.push(length);
        }
        course.end_s += length / speed_m_s / (1.0 - RAMP);
        course
    }

    /// The same way the other way around, after something was fetched from
    /// where the ball is at a place and the robot faces some way.
    pub(crate) fn fetching(mut self, ball: Vec3, yaw: f64) -> Self {
        self.fetches = Some((self.begin_s, ball, yaw));
        self.begin_s += TURNS_S[1];
        self.end_s += TURNS_S[1];
        self
    }

    /// When it is where it fetches something.
    pub(crate) fn there_s(&self) -> f64 {
        self.fetches
            .map_or(f64::INFINITY, |fetch| fetch.0 + THERE_S)
    }

    /// Has it stay where it fetches something until a time at least, but not for
    /// ever.
    pub(crate) fn stay(&mut self, until_s: f64) {
        let leaves_s = self.there_s() - THERE_S + LEAVES_S + self.late_s;
        let more_s = (until_s - leaves_s).min(LATEST_S - self.late_s);
        if more_s > 0.0 {
            self.late_s += more_s;
            self.begin_s += more_s;
            self.end_s += more_s;
        }
    }

    /// Turns the way around if something is fetched first.
    fn around(&self) -> Quat {
        Quat::from_rotation_y(self.fetches.map_or(0.0, |_| PI))
    }

    /// Which way the way goes at its end.
    pub(crate) fn ahead(&self) -> Vec3 {
        self.around() * Vec3::X
    }

    /// No way at all: standing on the spot, without gates, until a time.
    pub(crate) fn spot(end_s: f64) -> Self {
        let mut course = Self::new(end_s, 1.0e-3, 0.0, 1.0);
        course.gates = &[];
        course.gets_off = false;
        course
    }

    /// The place at a part of the way along x.
    fn place(&self, part: f64) -> Vec3 {
        // At most one, at a third of the way.
        let side = (0.5 * (TAU * part).sin() - 0.25 * (2.0 * TAU * part).sin()) / 0.75;
        let side = side / (PI / 3.0).sin();
        Vec3::new(self.far_m * part, 0.0, self.aside_m * side)
    }

    /// How the place changes with that part.
    fn slope(&self, part: f64) -> Vec3 {
        let side = PI * ((TAU * part).cos() - (2.0 * TAU * part).cos()) / 0.75;
        let side = side / (PI / 3.0).sin();
        Vec3::new(self.far_m, 0.0, self.aside_m * side)
    }

    /// The part of the way along x at which its length is this.
    fn part(&self, length_m: f64) -> f64 {
        let next = self.lengths_m.partition_point(|length| *length <= length_m);
        if next > PIECES {
            return 1.0;
        }
        let (from, to) = (self.lengths_m[next - 1], self.lengths_m[next]);
        ((next - 1) as f64 + (length_m - from) / (to - from)) / PIECES as f64
    }

    /// The goal at a time.
    pub(crate) fn at(&self, t: f64) -> Goal {
        let seconds = self.end_s - self.begin_s;
        let u = ((t - self.begin_s) / seconds).clamp(0.0, 1.0);
        let gone = |x: f64| RAMP * x * x * x * (1.0 - 0.5 * x);
        let fast = |x: f64| x * x * (3.0 - 2.0 * x);
        let (done, rate) = if u < RAMP {
            (gone(u / RAMP), fast(u / RAMP))
        } else if u > 1.0 - RAMP {
            let left = (1.0 - u) / RAMP;
            (1.0 - RAMP - gone(left), fast(left))
        } else {
            (u - 0.5 * RAMP, 1.0)
        };
        let whole = self.lengths_m[PIECES] / (1.0 - RAMP);
        let part = self.part(whole * done);
        let ahead = self.slope(part).normalize();
        let back = ((t - self.backs_from_s) / BACKS_S).clamp(0.0, 1.0);
        let backing = 6.0 * back * (1.0 - back) / BACKS_S;
        let mut goal = Goal {
            ball: self.around() * (self.place(part) - ahead * (BACKS_M * fast(back))),
            velocity: self.around() * ahead * (whole * rate / seconds - BACKS_M * backing),
            yaw: (-ahead.z).atan2(ahead.x),
        };
        if let Some((from, speed)) = self.leaves {
            // Away from the table, if there is one.
            let turn_s = self.turn_s();
            if turn_s > 0.0 {
                let u = ((t - from) / turn_s).clamp(0.0, 1.0);
                goal.yaw -= PI * fast(u);
                // To the middle of the last gate, lest it lands on a post.
                let aside = self.around() * (Vec3::Z * self.place(GATES[2]).z);
                goal.ball += aside * fast(u);
                goal.velocity += aside * (6.0 * u * (1.0 - u) / turn_s);
            }
            let t = t - from - turn_s;
            let u = (t / ONWARD_S).clamp(0.0, 1.0);
            let gone = ONWARD_S * u * u * u * (1.0 - 0.5 * u) + (t - ONWARD_S).max(0.0);
            goal.ball += Vec3::X * speed * gone;
            goal.velocity += Vec3::X * speed * fast(u);
        }
        for (from, way) in &self.aside {
            let u = ((t - from) / ASIDE_S).clamp(0.0, 1.0);
            goal.ball += *way * fast(u);
            goal.velocity += *way * (6.0 * u * (1.0 - u) / ASIDE_S);
        }
        if let Some((from, spot, yaw)) = self.fetches {
            let moved = |begin: f64, end: f64| {
                let u = ((t - from - begin) / (end - begin)).clamp(0.0, 1.0);
                (fast(u), 6.0 * u * (1.0 - u) / (end - begin))
            };
            // Hands that came from aside would push it away.
            let facing = Quat::from_rotation_y(yaw) * Vec3::X;
            let ahead = facing * spot.dot(facing);
            let leaves_s = LEAVES_S + self.late_s;
            let gone_s = leaves_s + THERE_S;
            let between = |to: (f64, f64), back: (f64, f64)| (to.0 - back.0, to.1 - back.1);
            let beside = between(moved(0.0, PART_S), moved(gone_s - PART_S, gone_s));
            let near = between(
                moved(THERE_S - PART_S, THERE_S),
                moved(leaves_s, leaves_s + PART_S),
            );
            goal.ball += (spot - ahead) * beside.0 + ahead * near.0;
            goal.velocity += (spot - ahead) * beside.1 + ahead * near.1;
            let turns_s = TURNS_S.map(|at| at + self.late_s);
            goal.yaw += yaw * beside.0 + PI * moved(turns_s[0], turns_s[1]).0;
        }
        goal
    }

    /// How long it turns to face +x before it rides on to get off.
    fn turn_s(&self) -> f64 {
        self.fetches.map_or(0.0, |_| TURNS_S[1] - TURNS_S[0])
    }

    /// Whether it is on its way to get off the ball.
    pub(crate) fn leaving(&self, t: f64) -> bool {
        self.leaves.is_some_and(|(from, _)| t > from)
    }

    /// Has it ride on along +x to get off the ball, from a time on, and says when
    /// it is fast enough.
    pub(crate) fn leave(&mut self, from_s: f64, speed_m_s: f64) -> f64 {
        self.leaves = Some((from_s, speed_m_s));
        from_s + self.turn_s() + ONWARD_S
    }

    /// Where the way ends.
    pub(crate) fn end(&self) -> Vec3 {
        self.around() * self.place(1.0)
    }

    /// The feet of the posts of the gates.
    pub(crate) fn posts(&self) -> Vec<Vec3> {
        let gate = |part: f64| {
            let ahead = self.slope(part).normalize();
            let aside = Vec3::new(-ahead.z, 0.0, ahead.x) * (0.5 * GATE_M);
            [-aside, aside].map(|aside| self.around() * (self.place(part) + aside))
        };
        self.gates.iter().copied().flat_map(gate).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_way_is_smooth_and_ends_where_it_should() {
        let course = Course::new(2.0, 4.2, 0.43, 0.4);
        let end = course.at(course.end_s + 1.0);
        assert!((end.ball - Vec3::X * 4.2).length() < 1.0e-9);
        assert_eq!(end.velocity, Vec3::ZERO);
        assert!(end.yaw.abs() < 1.0e-9);
        let step = 1.0e-3;
        let mut steepest: f64 = 0.0;
        for k in 0..((course.end_s - course.begin_s) / step) as usize {
            let t = course.begin_s + k as f64 * step;
            let (now, next) = (course.at(t), course.at(t + step));
            let speed = (next.ball - now.ball) / step;
            assert!((speed - now.velocity).length() < 0.01, "{t}: {speed}");
            assert!(now.velocity.length() < 0.4 + 1.0e-9);
            assert!((next.yaw - now.yaw).abs() < 1.0 * step, "{t}");
            steepest = steepest.max(now.yaw.abs());
        }
        let mut course = course;
        course.backs_from_s = course.end_s + 1.0;
        let back = course.at(course.backs_from_s + BACKS_S);
        assert!((course.end() - back.ball - Vec3::X * BACKS_M).length() < 1.0e-9);
        assert_eq!(back.velocity, Vec3::ZERO);
        assert!((40.0..50.0).contains(&steepest.to_degrees()), "{steepest}");
    }
}
