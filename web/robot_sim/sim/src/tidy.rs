//! Tidying up: everything there is to pick up goes to one area, thing after thing, each by a
//! fetch of [`crate::manip`]. What is where the robot has only from its cameras: it takes what it
//! knows of first, the nearest first, searches for the rest, and goes back for what did not work
//! out or has rolled off again.

use crate::autonomy::Task;
use crate::manip::{Job, Stage};
use crate::own::OwnTask;
use crate::perception::Perception;
use crate::sim::Sim;
use serde::Serialize;

/// Something this close to the middle of the area is tidied up.
const AREA_R_M: f64 = 0.37;
/// The things go this far apart, in three rows of three.
const SPACING_M: f64 = 0.2;
/// A place in the area is free when nothing is known closer to it than this.
const FREE_M: f64 = 0.12;
/// How often it goes for one thing before it leaves it.
const TRIES: u32 = 3;

/// The middle first, so that those around it do not stand in the way.
const PLACES: [[f64; 2]; 9] = [
    [0.0, 0.0],
    [1.0, 0.0],
    [-1.0, 0.0],
    [0.0, 1.0],
    [0.0, -1.0],
    [1.0, 1.0],
    [-1.0, -1.0],
    [1.0, -1.0],
    [-1.0, 1.0],
];

pub struct Tidy {
    /// The middle of the area, map frame.
    pub at: [f64; 2],
    /// Of each kind: whether it is to be tidied up, and how often that went wrong.
    wanted: Vec<bool>,
    tries: Vec<u32>,
    /// How it ended.
    pub end: Option<Stage>,
}

/// How far it is, for the page.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct TidyView {
    pub tidied: usize,
    pub of: usize,
}

fn off(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

impl Tidy {
    pub(crate) fn new(at: [f64; 2], wanted: Vec<bool>) -> Self {
        Self {
            at,
            tries: vec![0; wanted.len()],
            wanted,
            end: None,
        }
    }

    /// Whether thing `k` lies in the area, as far as the robot knows.
    fn there(&self, k: usize, seen: &Perception) -> bool {
        seen.memory[k].is_some_and(|s| off([s.x_m, s.y_m], self.at) < AREA_R_M)
    }

    pub(crate) fn view(&self, seen: &Perception) -> TidyView {
        let of = (0..self.wanted.len()).filter(|&k| self.wanted[k]);
        TidyView {
            tidied: of.clone().filter(|&k| self.there(k, seen)).count(),
            of: of.count(),
        }
    }

    /// What to fetch next from map point `from`: what failed least, then the nearest known.
    fn next(&self, seen: &Perception, from: [f64; 2]) -> Option<usize> {
        let far = |k: usize| seen.memory[k].map_or(f64::MAX, |s| off([s.x_m, s.y_m], from));
        (0..self.wanted.len())
            .filter(|&k| self.wanted[k] && self.tries[k] < TRIES && !self.there(k, seen))
            .min_by(|&a, &b| (self.tries[a].cmp(&self.tries[b])).then(far(a).total_cmp(&far(b))))
    }

    /// Where in the area the next thing goes.
    fn free_place(&self, seen: &Perception) -> [f64; 2] {
        let places = PLACES.map(|[x, y]| [self.at[0] + SPACING_M * x, self.at[1] + SPACING_M * y]);
        (places.into_iter())
            .find(|&p| (seen.memory.iter().flatten()).all(|s| off([s.x_m, s.y_m], p) > FREE_M))
            .unwrap_or(self.at)
    }
}

impl Sim {
    /// Tidies the named things up, or all of them, to around map point `at`. False when a name is
    /// not known.
    pub fn tidy_up(&mut self, at: [f64; 2], names: Option<&[String]>) -> bool {
        let kinds = &self.perception.kinds;
        let known = |name: &String| kinds.iter().any(|kind| kind.name == *name);
        if !names.is_none_or(|names| names.iter().all(known)) {
            return false;
        }
        let wanted = (kinds.iter())
            .map(|kind| names.is_none_or(|names| names.contains(&kind.name)))
            .collect();
        self.set_task(Task::Idle);
        let tidy = Tidy::new(at, wanted);
        if self.own_takes("tidy") {
            let wanted =
                (tidy.wanted.iter().enumerate()).fold(0, |all, (k, &w)| all | u32::from(w) << k);
            self.start_own(OwnTask::Tidy { at, wanted });
        }
        self.tidy = Some(tidy);
        if !self.own_takes("tidy") {
            self.autonomous = true;
            self.next_thing();
        }
        true
    }

    /// Goes on with the next thing, once a fetch has ended; and while it is still searching for
    /// one, takes another that has come into view.
    pub(crate) fn tidy_tick(&mut self) {
        let Some(tidy) = self.tidy.as_mut().filter(|t| t.end.is_none()) else {
            return;
        };
        let Some(m) = &mut self.manip else {
            return;
        };
        let item = m.item().unwrap();
        match m.stage {
            Stage::Done => self.next_thing(),
            Stage::Failed { .. } => {
                tidy.tries[item] += 1;
                self.next_thing();
            }
            Stage::Searching if m.attempts == 0 && self.perception.memory[item].is_none() => {
                let e = self.autonomy.estimate;
                let next = tidy.next(&self.perception, [e.x_m, e.y_m]);
                if let Some(k) = next.filter(|&k| self.perception.memory[k].is_some()) {
                    let at = tidy.free_place(&self.perception);
                    m.job = Job::Fetch { item: k, at };
                }
            }
            _ => {}
        }
    }

    fn next_thing(&mut self) {
        let tidy = self.tidy.as_mut().unwrap();
        let e = self.autonomy.estimate;
        // What it could not put down is still in the hand.
        let held = (self.perception.held).filter(|&k| tidy.tries[k] < TRIES);
        let next = held.or_else(|| tidy.next(&self.perception, [e.x_m, e.y_m]));
        let Some(item) = next else {
            let kinds = self.perception.kinds.iter().enumerate();
            let left: Vec<&str> = kinds
                .filter(|&(k, _)| tidy.wanted[k] && !tidy.there(k, &self.perception))
                .map(|(_, kind)| kind.name.as_str())
                .collect();
            tidy.end = Some(if left.is_empty() {
                Stage::Done
            } else {
                Stage::Failed {
                    reason: format!("not tidied up: {}", left.join(", ")),
                }
            });
            return;
        };
        let at = tidy.free_place(&self.perception);
        self.go_on_with(Job::Fetch { item, at });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::perception::Kind;

    fn perception(at: &[Option<[f64; 2]>]) -> Perception {
        let kind = |k: usize| Kind {
            name: format!("thing {k}"),
            rgb: k as u32,
            model: Default::default(),
            size_m: None,
        };
        let mut seen = Perception::new((0..at.len()).map(kind).collect());
        for (k, at) in at.iter().enumerate() {
            if let Some([x, y]) = *at {
                seen.put(k, x, y, 0.1, 0.0);
            }
        }
        seen
    }

    #[test]
    fn takes_the_nearest_it_knows_first_and_what_failed_last() {
        let seen = perception(&[None, Some([4.0, 0.0]), Some([2.0, 0.0]), Some([0.1, 0.1])]);
        let mut tidy = Tidy::new([0.0, 0.0], vec![true; 4]);
        assert_eq!(tidy.view(&seen).tidied, 1);
        assert_eq!(tidy.next(&seen, [1.0, 0.0]), Some(2));
        tidy.tries[2] = 1;
        assert_eq!(tidy.next(&seen, [1.0, 0.0]), Some(1));
        tidy.tries[1] = TRIES;
        assert_eq!(tidy.next(&seen, [1.0, 0.0]), Some(0));
        tidy.tries[0] = TRIES;
        tidy.tries[2] = TRIES;
        assert_eq!(tidy.next(&seen, [1.0, 0.0]), None);
    }

    #[test]
    fn puts_things_apart_and_all_of_them_in_the_area() {
        let mut seen = perception(&[None; 9]);
        let tidy = Tidy::new([3.0, 1.0], vec![true; 9]);
        for k in 0..9 {
            let [x, y] = tidy.free_place(&seen);
            assert!(seen
                .memory
                .iter()
                .flatten()
                .all(|s| off([s.x_m, s.y_m], [x, y]) > SPACING_M - 1e-9));
            seen.put(k, x, y, 0.1, 0.0);
        }
        assert_eq!(tidy.view(&seen).tidied, 9);
    }
}
