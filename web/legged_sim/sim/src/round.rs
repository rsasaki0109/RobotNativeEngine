//! A round: places to go to one after the other. One it does not get to is left out, with the
//! reason, and after a fall it gets up and goes on.

use crate::nav::State;
use serde::Serialize;

/// Most places in a round.
pub const MOST_PLACES: usize = 20;
/// It lies this long before it gets up, in seconds.
pub const GET_UP_AFTER_S: f64 = 2.0;
/// After so many falls on the way to one place, without getting so much nearer to it than at the
/// first of them, in metres, it goes on to the next.
const MOST_FALLS: u32 = 3;
const NEARER_M: f64 = 1.0;

/// How it went with one place.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Outcome {
    /// It was there, or takes itself to have been.
    Arrived,
    /// See [`State::NoWay`].
    NoWay,
    /// See [`State::Stuck`].
    Stuck,
    /// Your own navigation gave up.
    Failed,
    /// It fell too often on the way.
    Fell,
}

/// One place of a round.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Stop {
    /// x and y on the course, in metres.
    pub at: [f64; 2],
    /// `None` until it is over.
    pub outcome: Option<Outcome>,
    /// Why your own navigation gave up, if it said so.
    pub reason: Option<String>,
    /// How far from it the robot was then, by the truth, in metres.
    pub off_m: Option<f64>,
    /// Falls on the way to it.
    pub falls: u32,
    /// Those since it last got nearer, and how far off it took itself to be then, in metres.
    #[serde(skip)]
    in_vain: u32,
    #[serde(skip)]
    fell_off_m: f64,
}

impl Stop {
    fn new(at: [f64; 2]) -> Self {
        Self {
            at,
            outcome: None,
            reason: None,
            off_m: None,
            falls: 0,
            in_vain: 0,
            fell_off_m: f64::INFINITY,
        }
    }
}

/// The places and how far it has got.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Round {
    /// In the order of the round.
    pub stops: Vec<Stop>,
    /// How fast it goes, in m/s.
    pub speed: f64,
}

impl Round {
    /// Through `places`, x and y on the course, at `speed` m/s. `None` for none, too many, or one
    /// that is no place.
    pub fn new(places: &[[f64; 2]], speed: f64) -> Option<Self> {
        let good = (1..=MOST_PLACES).contains(&places.len())
            && places.iter().flatten().all(|v| v.is_finite());
        good.then(|| Self {
            stops: places.iter().copied().map(Stop::new).collect(),
            speed,
        })
    }

    /// Adds one more; false if there are too many, or it is no place.
    pub fn add(&mut self, place: [f64; 2]) -> bool {
        let good = self.stops.len() < MOST_PLACES && place.iter().all(|v| v.is_finite());
        if good {
            self.stops.push(Stop::new(place));
        }
        good
    }

    /// The places still to go to, the next one first.
    pub fn left(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        self.stops
            .iter()
            .filter(|stop| stop.outcome.is_none())
            .map(|stop| stop.at)
    }

    /// Whether every place is done with.
    pub fn is_over(&self) -> bool {
        self.left().next().is_none()
    }

    /// Takes in what navigation is doing with the robot at `here`; whether a place is done with.
    pub fn take(&mut self, state: State, reason: Option<&str>, here: [f64; 2]) -> bool {
        let outcome = match state {
            State::Idle | State::Walking => return false,
            State::Arrived => Outcome::Arrived,
            State::NoWay => Outcome::NoWay,
            State::Stuck => Outcome::Stuck,
            State::Failed => Outcome::Failed,
        };
        self.end(outcome, reason, here);
        true
    }

    /// Counts a fall at `here`, where the robot takes itself to be at `believed`, if it knows.
    pub fn fell(&mut self, here: [f64; 2], believed: Option<[f64; 2]>) {
        let Some(stop) = self.next() else {
            return;
        };
        stop.falls += 1;
        if let Some([x, y]) = believed {
            let off_m = (x - stop.at[0]).hypot(y - stop.at[1]);
            if off_m < stop.fell_off_m - NEARER_M {
                (stop.in_vain, stop.fell_off_m) = (0, off_m);
            }
        }
        stop.in_vain += 1;
        if stop.in_vain >= MOST_FALLS {
            self.end(Outcome::Fell, None, here);
        }
    }

    fn next(&mut self) -> Option<&mut Stop> {
        self.stops.iter_mut().find(|stop| stop.outcome.is_none())
    }

    fn end(&mut self, outcome: Outcome, reason: Option<&str>, here: [f64; 2]) {
        if let Some(stop) = self.next() {
            stop.outcome = Some(outcome);
            stop.reason = reason.map(str::to_owned);
            stop.off_m = Some((here[0] - stop.at[0]).hypot(here[1] - stop.at[1]));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn goes_on_after_failures_and_falls() {
        assert_eq!(Round::new(&[], 0.5), None);
        assert_eq!(Round::new(&[[0.0, f64::NAN]], 0.5), None);
        assert_eq!(Round::new(&[[0.0; 2]; MOST_PLACES + 1], 0.5), None);
        let mut round = Round::new(&[[1.0, 0.0], [2.0, 0.0], [3.0, 0.0]], 0.5).unwrap();
        assert!(!round.take(State::Walking, None, [0.0; 2]));
        assert!(round.take(State::NoWay, None, [0.0; 2]));
        for _ in 0..MOST_FALLS {
            assert_eq!(round.left().next(), Some([2.0, 0.0]));
            round.fell([1.5, 0.0], None);
        }
        round.fell([1.5, 0.0], None);
        assert!(!round.is_over());
        assert!(round.add([4.0, 0.0]) && !round.add([f64::NAN, 0.0]));
        assert!(round.take(State::Arrived, None, [3.0, 0.1]));
        assert!(round.take(State::Failed, Some("no"), [3.0, 0.1]));
        assert!(round.is_over() && round.stops[3].reason.as_deref() == Some("no"));
        let outcomes: Vec<_> = round.stops.iter().map(|stop| stop.outcome).collect();
        let expected = [
            Outcome::NoWay,
            Outcome::Fell,
            Outcome::Arrived,
            Outcome::Failed,
        ]
        .map(Some);
        assert_eq!(outcomes, expected);
        assert_eq!(round.stops[2].falls, 1);
        assert!((round.stops[2].off_m.unwrap() - 0.1).abs() < 1e-9);
    }

    #[test]
    fn gives_up_only_if_it_falls_without_getting_nearer() {
        let mut round = Round::new(&[[10.0, 0.0]], 0.5).unwrap();
        for x in [1.0, 1.5, 3.0, 4.5, 4.6] {
            round.fell([x, 0.0], Some([x, 0.0]));
            assert!(!round.is_over(), "{x}");
        }
        // It counts where it takes itself to be, not where it is.
        round.fell([8.0, 0.0], Some([4.4, 0.0]));
        assert_eq!(round.stops[0].outcome, Some(Outcome::Fell));
        assert_eq!(round.stops[0].falls, 6);
    }
}
