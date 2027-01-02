//! What an arm does at a tree, as it goes on: try after try, with the twigs that it
//! bends, the fruit that it holds, and its crate.

use crate::arm::{crate_on, Follow, Ride, RIDE_HZ};
use crate::episode::{Frame, Setting};
use crate::pick::{Outcome, Pick, Way};
use crate::pile::{Pile, INNER_M};
use crate::swing::{arm_at, Swing};
use crate::tree::Tree;
use rne_math::Vec3;

/// What something was, and when it was touched.
pub(crate) type Bump = (f64, &'static str);

/// An arm at work.
pub(crate) struct Work {
    pub(crate) swing: Swing,
    pub(crate) pile: Pile,
    /// Fruits in the crate before, and from the tree since.
    pub(crate) before: usize,
    pub(crate) crated: Vec<usize>,
    /// Of this try: where the hand went, and whether it closed there.
    pub(crate) ways: Vec<Way>,
    grips: bool,
    came: Option<Outcome>,
    /// How many of this tree were in the crate as it began.
    crated_before: usize,
    /// The joints as it began.
    pub(crate) from: Option<Follow>,
    /// Chunks of a 50th of a second that are done.
    done: usize,
    /// How often to keep a frame, and those kept.
    film_hz: Option<f64>,
    pub(crate) frames: Vec<Frame>,
    pub(crate) picks: Vec<Pick>,
    start_s: f64,
}

/// Rounds a time so that it ends with a step of the arm.
pub(crate) fn even(time_s: f64) -> f64 {
    (time_s * RIDE_HZ).round() / RIDE_HZ
}

impl Work {
    pub(crate) fn new(setting: &Setting, film_hz: Option<f64>) -> Self {
        let pile = Pile::new(setting.seed, setting.crated);
        Self {
            swing: Swing::new(),
            before: pile.lying().len(),
            pile,
            crated: Vec::new(),
            ways: Vec::new(),
            grips: false,
            came: None,
            crated_before: 0,
            from: None,
            done: 0,
            film_hz,
            frames: Vec::new(),
            picks: Vec::new(),
            start_s: 0.0,
        }
    }

    /// So many were in the crate as this try began.
    pub(crate) fn crated_before(&self) -> usize {
        self.crated_before
    }

    /// Whether it cut a fruit off in this try.
    pub(crate) fn has_cut(&self) -> bool {
        self.came.is_some()
    }

    fn pick(&self, tree: &Tree, next: Way) -> Pick {
        let did = (self.came, self.grips);
        Pick::along(tree, &self.ways, did, next, self.crated_before)
    }

    /// The arm for this pick; `true` if it has to begin anew for it.
    fn ride(&self, pick: &Pick, until_s: f64) -> Option<(Ride, bool)> {
        let until_s = until_s + 0.04;
        let ride = Ride::of(pick, self.from, until_s).map(|ride| (ride, false));
        ride.or_else(|| Ride::of(pick, None, until_s).map(|ride| (ride, true)))
    }

    /// Goes on until then.
    fn run(&mut self, tree: &Tree, pick: &Pick, until_s: f64, feels: bool) -> Option<Bump> {
        let Some((ride, stuck)) = self.ride(pick, until_s) else {
            return Some((until_s, "the arm is stuck"));
        };
        let mut first = stuck.then_some((until_s, "the arm is stuck"));
        while (self.done + 1) as f64 / RIDE_HZ <= until_s + 1.0e-6 {
            if let Some(hz) = self.film_hz {
                let kept = |k: usize| ((k as f64 / RIDE_HZ + self.start_s) * hz + 1.0e-6) as usize;
                if self.done == 0 && self.frames.is_empty()
                    || kept(self.done) != kept(self.done + 1)
                {
                    self.keep(tree, pick, &ride);
                }
            }
            self.done += 1;
            let now_s = self.done as f64 / RIDE_HZ;
            let bump = self.swing.run(tree, pick, &ride, now_s, feels);
            first = first.or(bump);
            if feels && first.is_some() {
                return first;
            }
            self.pile.run(1.0 / RIDE_HZ);
            self.put_down(tree, &ride, now_s);
        }
        first
    }

    /// A fruit that the fingers let go over the crate lies there from now on.
    fn put_down(&mut self, tree: &Tree, ride: &Ride, now_s: f64) {
        let Some((k, at)) = self.swing.held(tree).filter(|_| !self.swing.grips()) else {
            return;
        };
        let into = crate_on(arm_at(ride, now_s).shoulder).inverse();
        let inside = into.mul_transform(&at);
        let p = inside.translation;
        let wide = 0.5 * INNER_M - Vec3::splat(tree.fruits[k].radius_m);
        if p.x.abs() < wide.x && p.z.abs() < wide.z && (0.0..INNER_M.y + 0.05).contains(&p.y) {
            let speed = into.rotation * self.swing.speed();
            let fruit = &tree.fruits[k];
            self.pile
                .put(fruit.radius_m, fruit.tint, p, inside.rotation, speed);
            self.crated.push(k);
            self.swing.loose = None;
        }
    }

    /// The instant as a frame.
    fn keep(&mut self, tree: &Tree, pick: &Pick, ride: &Ride) {
        let time_s = self.done as f64 / RIDE_HZ;
        let mut moment = pick.at(time_s);
        moment.half_gap_m = self.swing.half_gap_m;
        self.frames.push(Frame {
            time_s: self.start_s + time_s,
            moment,
            arm: Some(arm_at(ride, time_s)),
            bent: Some(self.swing.bent()),
            target: pick.fruit,
            gone: self.swing.gone.clone(),
            crated: self.crated.clone(),
            held: self.swing.held(tree),
            before: self.before,
            lying: self.pile.lying(),
        });
    }

    /// Whether the arm gets from the last try to this stand.
    pub(crate) fn comes(&self, tree: &Tree, way: Way) -> bool {
        self.ways.is_empty() || {
            let pick = self.pick(tree, way);
            Ride::of(&pick, self.from, pick.long_s + 0.04).is_some()
        }
    }

    /// Ends the last try, if there was one, on the way to this stand, and begins a new
    /// one there. Says what it ran into.
    pub(crate) fn begin(&mut self, tree: &Tree, way: Way) -> Option<Bump> {
        let mut struck = None;
        if !self.ways.is_empty() {
            let pick = self.pick(tree, way);
            struck = self.run(tree, &pick, pick.long_s, false);
            self.from = Ride::of(&pick, self.from, pick.long_s).map(|ride| ride.end);
            self.start_s += self.done as f64 / RIDE_HZ;
            self.picks.push(pick);
        }
        self.ways = vec![way];
        (self.grips, self.came, self.done) = (false, None, 0);
        self.crated_before = self.crated.len();
        self.swing.begin();
        struck
    }

    /// Goes on to there. With `feels` it stops where it touches something that does not
    /// give way, and says what.
    pub(crate) fn go(&mut self, tree: &Tree, way: Way, feels: bool) -> Option<Bump> {
        let begins = 0.4 + self.ways[1..].iter().map(|way| way.took_s).sum::<f64>();
        self.ways.push(way);
        let before = (self.swing.clone(), self.done);
        let pick = self.pick(tree, self.ways[0]);
        let bump = self.run(tree, &pick, begins + way.took_s, feels)?;
        if feels {
            // It slows down instead, so as to stand there.
            let time_s = even(bump.0);
            *self.ways.last_mut().expect("it was put there") = Way {
                stand: pick.at(time_s).stand,
                took_s: even(1.9 * (time_s - begins)).max(0.3),
                shoulder: pick.shoulder(time_s),
                open: way.open,
            };
            (self.swing, self.done) = before;
            let pick = self.pick(tree, self.ways[0]);
            let ends = begins + self.ways[self.ways.len() - 1].took_s;
            self.run(tree, &pick, ends, false);
        }
        Some(bump)
    }

    /// Closes the hand where it is, or not, and comes back with what it then has.
    pub(crate) fn end(&mut self, tree: &Tree, grips: bool) -> Option<Bump> {
        self.grips = grips;
        let mut first = None;
        if grips {
            let pick = self.pick(tree, self.ways[0]);
            first = self.run(tree, &pick, pick.knows_s(), false);
            self.came = self.swing.loose.map(|loose| Outcome {
                fruit: loose.fruit,
                cuts: true,
                holds: self.swing.grips(),
                struck: 0,
            });
        }
        let pick = self.pick(tree, self.ways[0]);
        let more = self.run(tree, &pick, pick.done_s(), false);
        first.or(more)
    }
}
