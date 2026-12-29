//! Tidying up: one errand after the other, until all the things told of stand in a row.
//!
//! The robot is told roughly where each thing stands, where the row goes, and which way to face as it
//! puts them down. On its way it keeps off what stands in the row already and what it still has to
//! fetch. What fails it tries once more, after the others.

use crate::fetch::Outcome;
use rne_locomotion::go2_learning::terrain_height_m;
use rne_physics::ColliderShape;
use serde::Serialize;
use std::f64::consts::TAU;

/// Most things at once.
pub const MOST_THINGS: usize = 6;
/// How often it tries to bring one.
const MOST_ATTEMPTS: u32 = 2;
/// From one to the next in the row, in metres.
pub const APART_M: f64 = 0.28;
/// The floor is free and level so far behind the row, where the robot stands, beyond it, and beside it, in metres.
const ROOM_M: [f64; 3] = [1.2, 0.2, 0.3];
/// And no thing stands so far beyond it: fetching that, the robot would stand in the row.
const BEYOND_M: f64 = 0.9;
/// How level, in metres.
const LEVEL_M: f64 = 0.03;
/// How far off the place told the row may be, in metres, and in how many directions that is tried.
const SHIFTS_M: [(f64, u32); 3] = [(0.0, 1), (0.25, 8), (0.5, 8)];
/// Ways to face that are tried.
const WAYS: i32 = 16;

/// One thing to bring.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Job {
    /// Where it is said to stand, on the course.
    pub from_m: [f64; 2],
    /// Its place in the row.
    pub to_m: [f64; 2],
    /// `None` until it is over; before another attempt, how the last one ended.
    pub outcome: Option<Outcome>,
    /// How often it has set out for it.
    pub attempts: u32,
    /// Which thing it put down, and how far from its place, by the truth.
    pub brought: Option<(usize, f64)>,
}

impl Job {
    fn is_over(&self) -> bool {
        match self.outcome {
            None => false,
            // It would find the same again.
            Some(Outcome::Brought | Outcome::TooWide) => true,
            Some(_) => self.attempts >= MOST_ATTEMPTS,
        }
    }
}

/// The things, and how far it has got.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Tidy {
    /// The middle of the row, on the course, and which way it faces as it puts them down.
    pub at_m: [f64; 2],
    /// See `at_m`.
    pub facing_rad: f64,
    /// In the order told.
    pub jobs: Vec<Job>,
    /// How fast it goes, in m/s.
    pub speed: f64,
    /// The one it is at.
    pub now: Option<usize>,
    /// How long it took, once it is over, in seconds.
    pub took_s: Option<f64>,
    #[serde(skip)]
    from_s: f64,
}

impl Tidy {
    /// The things near `places` are to stand in a row with its middle at `at`, all on the course, for the robot at `robot`.
    /// It faces away from there if the floor before the row is level and free of the things at `taken`, or else as nearly
    /// so as it can. `None` for no or too many things, and where there is no room for the row.
    pub fn new(
        places: &[[f64; 2]],
        at: [f64; 2],
        robot: [f64; 2],
        taken: &[[f64; 2]],
        terrain: &ColliderShape,
        speed: f64,
        time_s: f64,
    ) -> Option<Self> {
        let good = (1..=MOST_THINGS).contains(&places.len())
            && places.iter().flatten().chain(&at).all(|v| v.is_finite());
        if !good {
            return None;
        }
        let half_m = 0.5 * (places.len() - 1) as f64 * APART_M;
        let is_free = |(at, way): &&([f64; 2], f64)| {
            taken.iter().all(|thing| {
                let [ahead, left] = seen_from(*at, *way, *thing);
                !(-ROOM_M[0]..BEYOND_M).contains(&ahead) || left.abs() > half_m + ROOM_M[2]
            })
        };
        // As near to the place as there is room, and as nearly facing away from the robot.
        let mut level = Vec::new();
        for (radius_m, around) in SHIFTS_M {
            for k in 0..around {
                let (sin, cos) = (f64::from(k) * TAU / f64::from(around)).sin_cos();
                let at = [at[0] + radius_m * cos, at[1] + radius_m * sin];
                let wanted = (at[1] - robot[1]).atan2(at[0] - robot[0]);
                let ways = (0..WAYS).map(|k| {
                    let off = (k + 1) / 2 * if k % 2 == 0 { 1 } else { -1 };
                    wanted + f64::from(off) * TAU / f64::from(WAYS)
                });
                level.extend(
                    ways.filter(|way| is_level(terrain, at, *way, half_m))
                        .map(|way| (at, way)),
                );
            }
        }
        let (at, facing_rad) = *level.iter().find(is_free).or(level.first())?;
        let (sin, cos) = facing_rad.sin_cos();
        let job = |(i, from_m): (usize, &[f64; 2])| {
            let left = half_m - i as f64 * APART_M;
            Job {
                from_m: *from_m,
                to_m: [at[0] - sin * left, at[1] + cos * left],
                outcome: None,
                attempts: 0,
                brought: None,
            }
        };
        Some(Self {
            at_m: at,
            facing_rad,
            jobs: places.iter().enumerate().map(job).collect(),
            speed,
            now: None,
            took_s: None,
            from_s: time_s,
        })
    }

    /// Whether there is nothing more to do.
    pub fn is_over(&self) -> bool {
        self.took_s.is_some()
    }

    /// Goes on to the next thing: those tried least often first, and of these the nearest to the row, since the robot
    /// needs room to turn there. `None` once all are over.
    pub fn next(&mut self, time_s: f64) -> Option<&Job> {
        let left = self
            .jobs
            .iter()
            .enumerate()
            .filter(|(_, job)| !job.is_over());
        let [x, y] = self.at_m;
        let away_m = |job: &Job| (job.from_m[0] - x).hypot(job.from_m[1] - y);
        self.now = left
            .min_by(|(_, a), (_, b)| {
                (a.attempts.cmp(&b.attempts)).then(away_m(a).total_cmp(&away_m(b)))
            })
            .map(|(i, _)| i);
        match self.now {
            Some(now) => {
                self.jobs[now].attempts += 1;
                Some(&self.jobs[now])
            }
            None => {
                self.took_s = Some(time_s - self.from_s);
                None
            }
        }
    }

    /// The errand for the thing it is at is over; what it was after may lie near `near_m` now.
    pub fn take(
        &mut self,
        outcome: Outcome,
        brought: Option<(usize, f64)>,
        near_m: Option<[f64; 2]>,
    ) {
        if let Some(job) = self.now.and_then(|now| self.jobs.get_mut(now)) {
            job.outcome = Some(outcome);
            job.brought = brought;
            if let Some(near_m) = near_m {
                job.from_m = near_m;
            }
        }
    }

    /// The places in the row where something stands.
    pub fn done(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        let done = self
            .jobs
            .iter()
            .filter(|job| job.outcome == Some(Outcome::Brought));
        done.map(|job| job.to_m)
    }

    /// Where the other things still to fetch stand than the one it is at, as far as it was told.
    pub fn others(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        let others = self
            .jobs
            .iter()
            .enumerate()
            .filter(|(i, job)| Some(*i) != self.now && job.outcome != Some(Outcome::Brought));
        others.map(|(_, job)| job.from_m)
    }
}

/// How far ahead and to the left `thing` is from `at`, facing `way`.
fn seen_from(at: [f64; 2], way: f64, thing: [f64; 2]) -> [f64; 2] {
    let (sin, cos) = way.sin_cos();
    let off = [thing[0] - at[0], thing[1] - at[1]];
    [cos * off[0] + sin * off[1], cos * off[1] - sin * off[0]]
}

fn is_level(terrain: &ColliderShape, at: [f64; 2], way: f64, half_m: f64) -> bool {
    const EVERY_M: f64 = 0.1;
    let (sin, cos) = way.sin_cos();
    let here = terrain_height_m(terrain, at[0], at[1]);
    let count = |length_m: f64| (length_m / EVERY_M).ceil() as i32;
    (-count(ROOM_M[0])..=count(ROOM_M[1])).all(|i| {
        let most = count(half_m + ROOM_M[2]);
        (-most..=most).all(|k| {
            let [ahead, left] = [i, k].map(|n| f64::from(n) * EVERY_M);
            let (x, y) = (
                at[0] + cos * ahead - sin * left,
                at[1] + sin * ahead + cos * left,
            );
            (terrain_height_m(terrain, x, y) - here).abs() < LEVEL_M
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::course::{self, Kind};

    fn tidy(at: [f64; 2], taken: &[[f64; 2]]) -> Option<Tidy> {
        let terrain = course::terrain(Kind::House, 6.0, 1);
        let places = [[-6.0, 1.0], [-3.0, 0.0], [8.0, 1.0]];
        Tidy::new(&places, at, [-8.5, 0.0], taken, &terrain, 0.5, 10.0)
    }

    #[test]
    fn the_row_goes_where_there_is_room() {
        let free = tidy([-7.0, 0.0], &[]).unwrap();
        assert_eq!((free.at_m, free.facing_rad), ([-7.0, 0.0], 0.0));
        let left: Vec<f64> = free.jobs.iter().map(|job| job.to_m[1]).collect();
        assert!((left[0] - APART_M).abs() < 1e-9 && left[1].abs() < 1e-9 && left[2] < 0.0);
        // Something stands where the robot would.
        let turned = tidy([-7.0, 0.0], &[[-7.6, 0.1]]).unwrap();
        assert!(turned.facing_rad.abs() > 0.3 || turned.at_m != free.at_m);
        assert!(tidy([-20.0, 0.0], &[]).is_none(), "outside");
        assert!(tidy([f64::NAN, 0.0], &[]).is_none());
    }

    #[test]
    fn what_fails_comes_once_more_after_the_others() {
        let mut tidy = tidy([-7.0, 0.0], &[]).unwrap();
        let mut order = Vec::new();
        while tidy.next(100.0).is_some() {
            let now = tidy.now.unwrap();
            order.push(now);
            assert_eq!(tidy.others().count() + tidy.done().count(), 2);
            let outcome = [Outcome::Lost, Outcome::Brought, Outcome::TooWide][now];
            tidy.take(outcome, None, (now == 0).then_some([1.0, 2.0]));
        }
        assert_eq!(order, [0, 1, 2, 0]);
        assert_eq!(tidy.jobs[0].from_m, [1.0, 2.0]);
        assert_eq!((tidy.is_over(), tidy.took_s), (true, Some(90.0)));
        assert_eq!(tidy.done().next(), Some(tidy.jobs[1].to_m));
    }
}
