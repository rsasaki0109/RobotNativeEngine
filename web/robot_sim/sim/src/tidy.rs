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
/// One thing goes in the middle and seven on a circle around it, so that the hand gets to each from
/// outside and there is as much room between them as there can be, about 26 cm.
const RING_M: f64 = 0.3;
/// The order around the circle, so that the first ones have the most room.
const RING: [usize; 7] = [0, 2, 4, 6, 1, 3, 5];
/// A place in the area is free when nothing is known closer to it than this.
const FREE_M: f64 = 0.12;
/// How often it goes for one thing before it leaves it.
const TRIES: u32 = 3;
/// After so many failed attempts to put a thing down it takes another free place for it, and so
/// often at most.
const PLACE_TRIES: u32 = 2;
const OTHER_PLACES: u32 = 4;
/// And so it does after looking at a place from so many sides without finding a way to it.
const PLACE_SCOUTS: u32 = 2;
/// What it could not take, and has looked for another way to for so long, waits until the others
/// are done.
const STUCK_S: f64 = 40.0;

/// The places in the area around `at`: the middle first, so that the others are not in the way.
fn places(at: [f64; 2]) -> impl Iterator<Item = [f64; 2]> {
    let ring = RING.map(|k| {
        let (s, c) = (k as f64 * std::f64::consts::TAU / RING.len() as f64).sin_cos();
        [at[0] + RING_M * c, at[1] + RING_M * s]
    });
    std::iter::once(at).chain(ring)
}

pub struct Tidy {
    /// The middle of the area, map frame.
    pub at: [f64; 2],
    /// Of each kind: whether it is to be tidied up, and how often that went wrong.
    wanted: Vec<bool>,
    tries: Vec<u32>,
    /// How often it took another place for it.
    moves: Vec<u32>,
    /// Since when it has been looking for another way to what it could not take.
    stuck_since_s: Option<f64>,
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
            moves: vec![0; wanted.len()],
            wanted,
            stuck_since_s: None,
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

    /// Whether there is something else to fetch than `item` that has not failed more often.
    fn others(&self, item: usize, seen: &Perception) -> bool {
        (0..self.wanted.len()).any(|k| {
            k != item && self.wanted[k] && self.tries[k] <= self.tries[item] && !self.there(k, seen)
        })
    }

    /// What to fetch next from map point `from`: what failed least, then the nearest known.
    fn next(&self, seen: &Perception, from: [f64; 2]) -> Option<usize> {
        let far = |k: usize| seen.memory[k].map_or(f64::MAX, |s| off([s.x_m, s.y_m], from));
        (0..self.wanted.len())
            .filter(|&k| self.wanted[k] && self.tries[k] < TRIES && !self.there(k, seen))
            .min_by(|&a, &b| (self.tries[a].cmp(&self.tries[b])).then(far(a).total_cmp(&far(b))))
    }

    /// Where in the area thing `k` goes: the first free place, or a later one if it could not be
    /// put down there.
    fn free_place(&self, k: usize, seen: &Perception) -> [f64; 2] {
        let known = || seen.memory.iter().flatten();
        let free: Vec<[f64; 2]> = places(self.at)
            .filter(|&p| known().all(|s| off([s.x_m, s.y_m], p) > FREE_M))
            .collect();
        match free.len() {
            0 => self.at,
            n => free[self.moves[k] as usize % n],
        }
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
        let now = self.time_s();
        let Some(tidy) = self.tidy.as_mut().filter(|t| t.end.is_none()) else {
            return;
        };
        let Some(m) = &mut self.manip else {
            return;
        };
        let item = m.item().unwrap();
        if m.stage != Stage::Searching || m.attempts == 0 {
            tidy.stuck_since_s = None;
        } else if now - *tidy.stuck_since_s.get_or_insert(now) > STUCK_S
            && tidy.others(item, &self.perception)
        {
            tidy.stuck_since_s = None;
            tidy.tries[item] += 1;
            self.next_thing();
            return;
        }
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
                    let at = tidy.free_place(k, &self.perception);
                    m.job = Job::Fetch { item: k, at };
                }
            }
            Stage::PlaceApproaching
                if (m.attempts >= PLACE_TRIES || m.place_scouts() > PLACE_SCOUTS)
                    && tidy.moves[item] < OTHER_PLACES
                    && self.perception.held == Some(item) =>
            {
                tidy.moves[item] += 1;
                self.next_thing();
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
        let at = tidy.free_place(item, &self.perception);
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
        let mut seen = perception(&[None; 8]);
        let tidy = Tidy::new([3.0, 1.0], vec![true; 8]);
        for k in 0..8 {
            let [x, y] = tidy.free_place(k, &seen);
            assert!(seen
                .memory
                .iter()
                .flatten()
                .all(|s| off([s.x_m, s.y_m], [x, y]) > 0.25));
            seen.put(k, x, y, 0.1, 0.0);
        }
        assert_eq!(tidy.view(&seen).tidied, 8);
    }

    #[test]
    fn takes_another_place_for_what_cannot_be_put_down() {
        let seen = perception(&[None, Some([3.0, 1.0])]);
        let mut tidy = Tidy::new([3.0, 1.0], vec![true; 2]);
        let first = tidy.free_place(0, &seen);
        tidy.moves[0] = 1;
        let next = tidy.free_place(0, &seen);
        assert!(off(first, next) > 0.25);
        assert!(off(next, tidy.at) < AREA_R_M);
        assert_eq!(tidy.free_place(1, &seen), first);
    }
}
