//! What moves around the robot, found in the LiDAR's points: something upright that stands apart from
//! the rest, is no larger than a person, and is seen to move. Nothing says that it is a person.

use rne_math::Vec3;
use std::collections::BTreeMap;

/// The points are grouped by cells of this size, in metres.
const CELL_M: f64 = 0.1;
/// Cells so far apart are of the same thing.
const GAP: i32 = 3;
/// The most it measures along x and y, and the least from its lowest to its highest point, in metres.
const MOST_WIDE_M: f64 = 0.8;
const LEAST_HIGH_M: f64 = 0.4;
/// So many points of a frame make one.
const LEAST_POINTS: usize = 8;
/// Points this near to the middle of one that is known are of it.
const REACH_M: f64 = 0.45;
/// It is the same as before if it is found this near to where it was to be, in metres.
const SAME_M: f64 = 0.5;
/// How much of what is found goes into the place, and into the speed.
const PLACE_GAIN: f64 = 0.4;
const SPEED_GAIN: f64 = 0.08;
const MOST_M_S: f64 = 1.2;
/// It is taken to be still around for so long after it was last seen, in seconds.
const MEMORY_S: f64 = 1.5;
/// It moves once it is this far from where it stood, in metres; what has not within so
/// many seconds is a part of the house.
const MOVED_M: f64 = 0.3;
const PROVE_S: f64 = 1.0;
/// Someone who stops right after coming into view has come at least this far, in metres.
const SHIFTED_M: f64 = 0.15;
/// So is what has moved, or stands in the robot's way, once it has stood for so long: someone may
/// have stopped there to let the robot pass.
const REST_S: f64 = 8.0;

/// One of them, in the map's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mover {
    /// Its middle, in metres; z is 0.
    pub at: Vec3,
    /// In m/s.
    pub velocity: Vec3,
    /// When it was last seen, in seconds.
    pub seen_s: f64,
    /// Where it stood last, and since when.
    from: Vec3,
    since_s: f64,
    moved: bool,
    /// Whether it has come any way at all.
    shifted: bool,
    /// Whether it is in the robot's way, or was: the way soon leads past it.
    in_way: bool,
}

impl Mover {
    /// Where it will be in `ahead_s`, if it goes on so.
    pub fn after(&self, ahead_s: f64) -> Vec3 {
        self.at + self.velocity * ahead_s
    }

    /// Whether it may be a part of the house.
    fn stands(&self, time_s: f64) -> bool {
        let rests_s = if self.moved || self.in_way {
            REST_S
        } else {
            PROVE_S
        };
        time_s - self.since_s > rests_s
    }

    fn found(&mut self, at: Vec3, time_s: f64, dt_s: f64) {
        let off = at - self.at;
        self.at += PLACE_GAIN * off;
        self.velocity = (self.velocity + off * (SPEED_GAIN / dt_s)).clamp_length_max(MOST_M_S);
        self.seen_s = time_s;
        self.shifted |= (self.at - self.from).length() > SHIFTED_M;
        if (self.at - self.from).length() > MOVED_M {
            self.moved = true;
            (self.from, self.since_s) = (self.at, time_s);
        }
    }
}

/// All of them.
#[derive(Default)]
pub struct Movers {
    /// With those that have not moved yet.
    all: Vec<Mover>,
    around: Vec<Mover>,
}

impl Movers {
    /// Those around now.
    pub fn around(&self) -> &[Mover] {
        &self.around
    }

    /// Those and whoever has stopped, however long ago: still someone, and not to be walked into.
    pub fn and_standing(&self) -> impl Iterator<Item = &Mover> {
        let stopped = |mover: &&Mover| mover.shifted && !self.around.contains(mover);
        self.around.iter().chain(self.all.iter().filter(stopped))
    }

    /// Takes in the points of a frame that are above the ground, each with whether the map has
    /// something there already, and tells of each whether it is of something that moves, or may.
    /// `in_way` tells whether a place is in the robot's way.
    pub fn see(
        &mut self,
        points: &[(Vec3, bool)],
        in_way: impl Fn(Vec3) -> bool,
        time_s: f64,
        dt_s: f64,
    ) -> Vec<bool> {
        for mover in &mut self.all {
            mover.at = mover.after(dt_s);
            mover.in_way |= in_way(mover.at);
        }
        let mut moves = vec![false; points.len()];
        // Those known to move, even close to a wall.
        for mover in self
            .all
            .iter_mut()
            .filter(|mover| mover.moved && !mover.stands(time_s))
        {
            let (mut sum, mut n) = (Vec3::ZERO, 0);
            for ((point, mapped), moves) in points.iter().zip(&mut moves) {
                let point = Vec3::new(point.x, point.y, 0.0);
                if !*mapped && !*moves && (point - mover.at).length() < REACH_M {
                    *moves = true;
                    sum += point;
                    n += 1;
                }
            }
            if n >= LEAST_POINTS {
                mover.found(sum / n as f64, time_s, dt_s);
            }
        }
        for group in groups(points, &moves) {
            if group.len() < LEAST_POINTS {
                // Too little to tell yet.
                for i in group {
                    moves[i] = true;
                }
                continue;
            }
            let Some(middle) = person_sized(points, &group) else {
                continue;
            };
            let mapped = group.iter().filter(|&&i| points[i].1).count() * 2 > group.len();
            if self.find(middle, mapped, time_s, dt_s) {
                for i in group {
                    moves[i] = true;
                }
            }
        }
        self.all.retain(|mover| time_s - mover.seen_s < MEMORY_S);
        let around = self.all.iter().filter(|mover| !mover.stands(time_s));
        self.around = around.copied().collect();
        moves
    }

    /// Whether what was found at `at` moves, or may.
    fn find(&mut self, at: Vec3, mapped: bool, time_s: f64, dt_s: f64) -> bool {
        let away = |mover: &Mover| (mover.at - at).length();
        let same = self
            .all
            .iter_mut()
            .filter(|mover| mover.seen_s < time_s && away(mover) < SAME_M)
            .min_by(|a, b| away(a).total_cmp(&away(b)));
        let Some(mover) = same else {
            self.all.push(Mover {
                at,
                velocity: Vec3::ZERO,
                seen_s: time_s,
                from: at,
                // What the map has already has stood long enough.
                since_s: if mapped { f64::NEG_INFINITY } else { time_s },
                moved: false,
                shifted: false,
                in_way: false,
            });
            return !mapped;
        };
        if mapped && !mover.moved {
            mover.from = at;
        }
        mover.found(at, time_s, dt_s);
        !mover.stands(time_s)
    }
}

/// The points not `taken` in groups that stand apart from each other.
fn groups(points: &[(Vec3, bool)], taken: &[bool]) -> Vec<Vec<usize>> {
    let mut cells: BTreeMap<[i32; 2], Vec<usize>> = BTreeMap::new();
    for (i, (point, _)) in points.iter().enumerate().filter(|(i, _)| !taken[*i]) {
        let cell = [point.x, point.y].map(|along| (along / CELL_M).floor() as i32);
        cells.entry(cell).or_default().push(i);
    }
    let mut groups = Vec::new();
    while let Some((first, points)) = cells.pop_first() {
        let (mut group, mut next) = (points, vec![first]);
        while let Some([x, y]) = next.pop() {
            for x in x - GAP..=x + GAP {
                for y in y - GAP..=y + GAP {
                    if let Some(more) = cells.remove(&[x, y]) {
                        group.extend(more);
                        next.push([x, y]);
                    }
                }
            }
        }
        groups.push(group);
    }
    groups
}

/// The middle of a group, if it is large enough and no larger than a person.
fn person_sized(points: &[(Vec3, bool)], group: &[usize]) -> Option<Vec3> {
    let (mut low, mut high) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
    let mut sum = Vec3::ZERO;
    for &i in group {
        low = low.min(points[i].0);
        high = high.max(points[i].0);
        sum += points[i].0;
    }
    let size = high - low;
    let fits = size.x.max(size.y) < MOST_WIDE_M && size.z > LEAST_HIGH_M;
    let middle = sum / group.len() as f64;
    fits.then(|| Vec3::new(middle.x, middle.y, 0.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Points on something upright of a person's size around (`x`, `y`).
    fn upright(x: f64, y: f64, mapped: bool) -> Vec<(Vec3, bool)> {
        let on = |i: u32| {
            let around = f64::from(i) * 0.7;
            Vec3::new(
                x + 0.15 * around.cos(),
                y + 0.15 * around.sin(),
                0.3 + 0.04 * f64::from(i),
            )
        };
        (0..30).map(|i| (on(i), mapped)).collect()
    }

    /// A wall along x, seen from `from` to `to`.
    fn wall(from: f64, to: f64) -> Vec<(Vec3, bool)> {
        let n = ((to - from) / 0.05) as u32;
        (0..n * 5)
            .map(|i| {
                let along = from + 0.05 * f64::from(i / 5);
                (Vec3::new(along, 2.0, 0.3 + 0.3 * f64::from(i % 5)), false)
            })
            .collect()
    }

    #[test]
    fn follows_who_walks_and_not_the_house() {
        let mut movers = Movers::default();
        let dt_s = 0.1;
        for frame in 0..60 {
            let time_s = f64::from(frame) * dt_s;
            // Someone at 0.6 m/s, a column, and a wall of which more comes into view.
            let walker = Vec3::new(-2.0 + 0.6 * time_s, 0.5, 0.0);
            let mut points = upright(walker.x, walker.y, false);
            points.extend(upright(1.0, -1.5, false));
            points.extend(wall(-3.0, -1.0 + 0.5 * time_s));
            let moves = movers.see(&points, |_| false, time_s, dt_s);
            assert!(moves[..30].iter().all(|moves| *moves), "at {time_s}");
            assert!(moves[60..].iter().all(|moves| !*moves), "at {time_s}");
            if time_s > 3.0 {
                assert!(moves[30..60].iter().all(|moves| !*moves), "at {time_s}");
                let [mover] = movers.around() else {
                    panic!("{:?}", movers.around());
                };
                assert!((mover.at - walker).length() < 0.15, "{mover:?}");
                assert_eq!(movers.and_standing().count(), 1);
                assert!((mover.velocity.x - 0.6).abs() < 0.1, "{mover:?}");
            }
        }
        // Out of sight it is soon forgotten.
        for frame in 60..80 {
            movers.see(
                &upright(1.0, -1.5, true),
                |_| false,
                f64::from(frame) * dt_s,
                dt_s,
            );
        }
        assert!(movers.around().is_empty());
    }

    #[test]
    fn who_stands_for_long_becomes_a_part_of_the_house() {
        let mut movers = Movers::default();
        let mut last = Vec::new();
        for frame in 0..200 {
            let time_s = f64::from(frame) * 0.1;
            let x = 0.6 * time_s.min(2.0);
            last = movers.see(&upright(x, 0.0, false), |_| false, time_s, 0.1);
            assert!(time_s > 9.0 || last[0], "at {time_s}");
        }
        assert!(!last[0] && movers.around().is_empty());
        // But it is still someone.
        assert_eq!(movers.and_standing().count(), 1);
    }

    #[test]
    fn who_stands_in_the_way_is_given_time_to_go() {
        // Never seen to move, as after a fall: how long it takes to be a part of the house.
        let proven_s = |in_way: bool| {
            let mut movers = Movers::default();
            (0..200)
                .map(|frame| f64::from(frame) * 0.1)
                .find(|time_s| !movers.see(&upright(1.0, 0.0, false), |_| in_way, *time_s, 0.1)[0])
                .unwrap()
        };
        assert!((proven_s(false) - PROVE_S).abs() < 0.2);
        assert!((proven_s(true) - REST_S).abs() < 0.2);
    }
}
