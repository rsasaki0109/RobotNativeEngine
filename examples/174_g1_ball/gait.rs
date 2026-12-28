//! Quick steps on the ball, by the clock and as the feet touch.

use crate::plan::{Stand, KNOTS, KNOT_S};

/// A step, and the part of it in which both feet stand, half before the foot
/// lifts and half after it lands.
pub(crate) const STEP_S: f64 = 0.155;
const DOUBLE: f64 = 0.21;
/// Part of a swing after which a foot that touches has landed.
const EARLY: f64 = 0.5;
/// Time in which a foot takes up its load, and gives it back.
const LOADING_S: f64 = 0.02;
/// Least part of its load that a standing foot may bear.
const LEAST: f64 = 0.02;

/// A foot on its way.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Swing {
    pub(crate) foot: usize,
    /// Which step it is.
    pub(crate) number: i64,
    /// Part of the swing that is over, and how long it takes.
    pub(crate) done: f64,
    pub(crate) seconds: f64,
    /// Time since the foot should have landed.
    pub(crate) late_s: f64,
}

/// Steps with foot 0 and foot 1 in turn.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Gait {
    begin_s: f64,
    t: f64,
    /// The step now, below zero before the first.
    number: i64,
    /// The last step whose foot has landed.
    landed: i64,
    /// When each foot last landed.
    came_s: [f64; 2],
}

impl Gait {
    pub(crate) fn new(begin_s: f64) -> Self {
        Self {
            begin_s,
            t: 0.0,
            number: -1,
            landed: -1,
            came_s: [f64::NEG_INFINITY; 2],
        }
    }

    /// When the foot of a step lifts, and when it lands.
    fn span(&self, number: i64) -> (f64, f64) {
        let start = self.begin_s + number as f64 * STEP_S;
        let still = 0.5 * DOUBLE * STEP_S;
        (start + still, start + STEP_S - still)
    }

    fn foot(number: i64) -> usize {
        (number % 2) as usize
    }

    /// The foot in the air at a time, if one is.
    pub(crate) fn at(&mut self, t: f64, touching: [bool; 2]) -> Option<Swing> {
        self.t = t;
        self.number = ((t - self.begin_s) / STEP_S).floor() as i64;
        if self.number < 0 || self.landed >= self.number {
            return None;
        }
        let foot = Self::foot(self.number);
        let (up, down) = self.span(self.number);
        let seconds = down - up;
        if t < up {
            return None;
        }
        if t > up + EARLY * seconds && touching[foot] {
            self.landed = self.number;
            self.came_s[foot] = t;
            return None;
        }
        Some(Swing {
            foot,
            number: self.number,
            done: ((t - up) / seconds).min(1.0),
            seconds,
            late_s: (t - down).max(0.0),
        })
    }

    /// When and which feet stand from now on, the first to stand first; their
    /// places are yet to be filled in.
    pub(crate) fn stands(&self, swing: Option<Swing>) -> Vec<Stand> {
        let knot = |time: f64| ((time - self.t) / KNOT_S).round().max(0.0) as usize;
        let mut stands = Vec::new();
        for foot in 0..2 {
            let stand = |from: usize, until: usize, now: bool| Stand {
                foot,
                from,
                until,
                now: now.then_some(0.0),
                home: 0.0,
                lead: 0.0,
            };
            let in_air = swing.is_some_and(|swing| swing.foot == foot);
            let mut since = (!in_air).then_some((0, true));
            let first = self.number.max(0).max(self.landed + 1);
            for number in (first..).take_while(|n| knot(self.span(*n).0) < KNOTS) {
                if Self::foot(number) != foot {
                    continue;
                }
                let (up, down) = self.span(number);
                if let Some((from, now)) = since {
                    if knot(up) > from {
                        stands.push(stand(from, knot(up), now));
                    }
                }
                since = Some((knot(down).max(1), false));
            }
            if let Some((from, now)) = since.filter(|(from, _)| *from < KNOTS) {
                stands.push(stand(from, usize::MAX, now));
            }
        }
        stands.sort_by_key(|stand| stand.from);
        stands
    }

    /// The part of its full load that each foot may bear now.
    pub(crate) fn loads(&self) -> [f64; 2] {
        [0, 1].map(|foot| {
            let since = (self.t - self.came_s[foot]) / LOADING_S;
            let next = (self.number.max(0)..=self.number.max(0) + 1)
                .filter(|number| *number > self.landed && Self::foot(*number) == foot)
                .map(|number| self.span(number).0 - self.t)
                .find(|left| *left > 0.0);
            let left = next.map_or(1.0, |left| left / LOADING_S);
            since.min(left).clamp(LEAST, 1.0)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_foot_always_stands_and_they_take_turns() {
        let mut gait = Gait::new(1.0);
        let mut last = None;
        for k in 0..1000 {
            let t = 0.002 * f64::from(k);
            // It touches on time.
            let on_time = gait.at(t, [false; 2]).is_some_and(|s| s.late_s > 0.0);
            let swing = gait.at(t, [on_time; 2]);
            let stands = gait.stands(swing);
            for knot in 0..KNOTS {
                let on = stands.iter().filter(|s| s.from <= knot && knot < s.until);
                assert!((1..=2).contains(&on.count()), "{t} {knot}: {stands:?}");
            }
            if let Some(swing) = swing {
                assert!(last.is_none_or(|(n, f)| n == swing.number || f != swing.foot));
                last = Some((swing.number, swing.foot));
                assert!(gait.loads()[1 - swing.foot] > 0.9 || swing.done > 0.8);
            }
        }
        let steps = (0.998 / STEP_S) as i64;
        assert_eq!(last.map(|(number, _)| number), Some(steps));
    }
}
