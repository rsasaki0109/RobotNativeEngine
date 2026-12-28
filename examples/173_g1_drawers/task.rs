//! The errand: the left hand opens a drawer and holds it, the right one takes
//! the roll out; the left one shuts it and opens the one above, and the right
//! one puts the roll in.

use crate::arm::{Arm, Grip, Hand, Lost, Reach, CONTROL_HZ};
use crate::room::{self, Room, BAR_M, DRAWERS, FLOOR_M, HOLE_M, ROLL, ROLL_M, TABLE_M, TALL_M};
use crate::sight::{Eyes, Seen};
use rne_math::{Quat, Transform3, Vec3};
use std::rc::Rc;

/// The hand hooked over a bar, open around the wall of the roll, and shut.
const HOOKED: Grip = Grip {
    thumb: [0.3, 0.0],
    fingers: [0.35, 1.13],
};
const OPEN: Grip = Grip {
    thumb: [-0.35, 0.0],
    fingers: [1.05, 0.0],
};
const SHUT: Grip = Grip {
    thumb: [-0.75, -0.1],
    fingers: [1.55, 0.15],
};
/// How far the fingers slope below level when they hook and when they pinch.
const HOOK_PITCH: f64 = 0.17;
const PINCH_PITCH: f64 = 0.35;
/// How far a drawer is pulled: a little farther than it goes, to its stop.
const PULL_M: f64 = 0.24;
/// From the middle of a bar to the fingers behind it.
const BEHIND_M: f64 = 0.021;
/// Height of the fingertips over the floor under the roll, and of the hand
/// over an open drawer's middle, to carry the roll over its front.
const LOW_M: f64 = 0.012;
const OVER_M: f64 = 0.095;
/// Where the roll is put in a drawer: back from the front's face, and to the
/// right of the middle.
const BACK_M: f64 = 0.062;
const BESIDE_M: f64 = 0.03;
/// How far left of a bar's middle the left hand takes it to pull and to push,
/// and how far outward its fingers point then. They hook the bar on both sides
/// of its left post: against the post they would push the robot aside. They
/// point inward, as the arms come from both sides, and more so to push, to keep
/// the wrist off the chest.
const PULLS: (f64, f64) = (0.06, -0.25);
const PUSHES: (f64, f64) = (0.035, -0.6);
/// The same for the right hand's fingers.
const PINCH_RAD: f64 = -0.25;
/// How far before the bar the hand comes down to push it: nearer, a finger may
/// land on top, fall behind the bar at the end, and pull the drawer open again.
const BEFORE_M: f64 = 0.055;
/// How far over a bar the hand goes to and fro.
const HIGH_M: f64 = 0.06;
/// Where the right hand waits, from the top bar when shut, with the roll or
/// without: beside the drawers.
const WAITS: Vec3 = Vec3::new(-0.20, 0.10, 0.25);
/// The part of the way to a place that the waist turns to face it.
const GAZE: f64 = 0.6;
/// Where the drawers' bars are best, from where it stands, how far before that
/// the soles' middle is, and how far the waist leans forward there, to look
/// far, and to look for what it did not find so: the camera looks down.
const REACH: Vec3 = Vec3::new(0.49, 0.0, -0.05);
const SOLES_M: f64 = 0.015;
const LEAN: f64 = -0.1;
const FAR_LEAN: f64 = -0.25;
const FARTHER_LEAN: f64 = -0.4;
/// How near to that is near enough, and how far short of it
/// each walk ends.
const STAND_M: f64 = 0.03;
const STAND_RAD: f64 = 0.12;
const SHORT_M: [f64; 5] = [0.4, 0.0, 0.0, 0.0, 0.0];
/// How often it looks for what it does not find.
const LOOKS: usize = 3;
/// How often it looks which way the drawers face.
const FACINGS: usize = 5;
/// Where the right fingertips wait before the work and after it; the left ones
/// as far on the other side.
const START: Vec3 = Vec3::new(0.36, TABLE_M + 0.20, 0.22);
/// How well a drawer must be shut and open: the fingers give a little.
const NEARLY_M: f64 = 0.03;
const OPEN_M: f64 = 0.18;

/// How long the hand takes to go straight up or down by so much: the whole robot
/// bends for that, and rising faster it would tip over.
fn rise_s(by_m: f64) -> f64 {
    0.15 + 4.0 * by_m
}

/// The middle one of some places and headings, each value for itself.
fn middle(found: &[(Vec3, f64)]) -> (Vec3, f64) {
    let middle = |value: fn(&(Vec3, f64)) -> f64| {
        let mut values: Vec<f64> = found.iter().map(value).collect();
        values.sort_by(f64::total_cmp);
        values[values.len() / 2]
    };
    let at = Vec3::new(middle(|f| f.0.x), middle(|f| f.0.y), middle(|f| f.0.z));
    (at, middle(|f| f.1))
}

/// How the errand went.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum End {
    /// The roll lies in the closed upper drawer.
    Done,
    /// The robot lay on the floor.
    Fell,
    /// It did not get to stand in front of the drawers.
    NotReached,
    /// The drawers were not found.
    NoDrawers,
    /// The roll was not found.
    NoRoll,
    /// A drawer did not open this far.
    NotOpened(usize),
    /// The roll did not come up with the hand.
    NotTaken,
    /// The roll did not end up where it was put.
    NotPlaced,
    /// A drawer was left open.
    NotClosed(usize),
}

/// What came of it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Outcome {
    pub(crate) end: End,
    pub(crate) seconds: f64,
    /// Tries beyond the first, to open or to take.
    pub(crate) again: usize,
    /// Largest distance of the asked palm from where it was wanted: the arm's
    /// reach, in meters.
    pub(crate) missed_m: f64,
    /// Control steps at whose end the arm pressed on the robot's own body.
    pub(crate) touched: u64,
    /// Walks until it stood in the right place, and how far they went, in
    /// meters.
    pub(crate) walks: usize,
    pub(crate) walked_m: f64,
    /// Largest distance on them of where the body was about to tip to from
    /// the plan, in meters.
    pub(crate) off_m: f64,
    /// How far a foot got from where the last walk had put it, in meters.
    pub(crate) slipped_m: f64,
    /// Pictures taken, and the largest error in where on the table a bar or the
    /// roll was taken to be, in meters.
    pub(crate) looks: usize,
    pub(crate) misjudged_m: f64,
    /// How wrong the robot was about its own pelvis.
    pub(crate) lost: Lost,
}

/// The errand under way.
pub(crate) struct Errand<'a> {
    arm: &'a mut Arm,
    eyes: Eyes,
    watch: &'a mut dyn FnMut(&Arm),
    again: usize,
    walks: usize,
    looks: usize,
    misjudged_m: f64,
    /// Where the bars of the drawers are taken to be, and how far off they
    /// were when shut.
    bars: [Vec3; 3],
    shut_m: f64,
    /// What the right hand does along with the left one's next motion.
    meanwhile: Option<Hand>,
}

impl<'a> Errand<'a> {
    pub(crate) fn new(arm: &'a mut Arm, eyes: Eyes, watch: &'a mut dyn FnMut(&Arm)) -> Self {
        Self {
            arm,
            eyes,
            watch,
            again: 0,
            walks: 0,
            looks: 0,
            misjudged_m: 0.0,
            bars: [Vec3::ZERO; 3],
            shut_m: 0.0,
            meanwhile: None,
        }
    }

    /// Moves the roll from the middle drawer to the top one.
    pub(crate) fn run(&mut self) -> Outcome {
        let mut end = self.steps().err().unwrap_or(End::Done);
        if end == End::Done && !self.is_done() {
            end = End::NotPlaced;
        }
        if self.arm.has_fallen() {
            end = End::Fell;
        }
        Outcome {
            end,
            seconds: self.arm.steps as f64 / CONTROL_HZ,
            again: self.again,
            missed_m: self.arm.missed_m,
            touched: self.arm.touched,
            slipped_m: self.arm.slipped_m,
            walks: self.walks,
            walked_m: self.arm.walked_m,
            off_m: self.arm.off_m,
            looks: self.looks,
            misjudged_m: self.misjudged_m,
            lost: self.arm.lost,
        }
    }

    fn steps(&mut self) -> Result<(), End> {
        self.approach()?;
        self.find_drawers()?;
        self.meanwhile = Some(self.waiting(OPEN));
        self.open(1)?;
        self.fetch()?;
        self.meanwhile = Some(self.waiting(SHUT));
        self.close(1)?;
        self.find_itself();
        self.open(2)?;
        let inside = Vec3::new(BAR_M + BACK_M, FLOOR_M, BESIDE_M);
        self.put(self.bars[2] + inside, Room::drawer_m(2) + OVER_M);
        self.meanwhile = Some(self.waiting(OPEN));
        self.close(2)?;
        self.arm.gaze = 0.0;
        self.start(1.0);
        self.wait(0.3);
        Ok(())
    }

    /// Walks to where the unit is in reach, and reckons from there on in the
    /// unit's directions. From afar those are known to a few degrees only, so
    /// it stops short of the table, brings its hand up, and looks again; and
    /// again on arrival.
    fn approach(&mut self) -> Result<(), End> {
        self.arm.lean = FAR_LEAN;
        for short_m in SHORT_M {
            if self.walks == 0 || short_m > 0.0 {
                self.wait(0.7);
            } else {
                self.start(1.0);
            }
            let (unit, heading) = self.find_unit().ok_or(End::NoDrawers)?;
            let turned = Quat::from_rotation_y(heading);
            let stand = unit - turned * (REACH + Vec3::X * short_m);
            if short_m == 0.0 && stand.length() < STAND_M && heading.abs() < STAND_RAD {
                self.reframe(Vec3::ZERO, turned);
                self.arm.is_at_work = true;
                return Ok(());
            }
            self.walks += 1;
            self.arm.lean = 0.0;
            self.wait(0.4);
            let soles = stand + turned * Vec3::X * SOLES_M;
            self.arm.walk((soles, heading), short_m > 0.0, self.watch);
            if self.arm.has_fallen() {
                return Err(End::Fell);
            }
            self.reframe(stand, turned);
            self.arm.lean = LEAN;
        }
        Err(End::NotReached)
    }

    /// Looks for the unit a few times: one picture tells which way it faces to
    /// a few degrees only.
    fn find_unit(&mut self) -> Option<(Vec3, f64)> {
        let mut first = self.look_for(|seen| seen.unit);
        if first.is_none() {
            self.arm.lean = FARTHER_LEAN;
            self.wait(0.5);
            first = self.look_for(|seen| seen.unit);
        }
        let first = first?;
        let mut found = vec![first];
        for _ in 1..FACINGS {
            self.wait(0.1);
            found.extend(self.look().unit);
        }
        Some(middle(&found))
    }

    /// Looks at the shut drawers again, and reckons from where it finds itself:
    /// its feet may have turned a little at work, which it does not feel.
    fn find_itself(&mut self) {
        let mut found = Vec::new();
        for _ in 0..FACINGS {
            let seen = self.look();
            let whole = seen.bars.iter().flatten();
            let mut whole = whole.filter_map(|(off, across)| Some((*off, (*across)?)));
            if let (Some((_, heading)), Some((off, across))) = (seen.unit, whole.next_back()) {
                found.push((Vec3::new(off, 0.0, across), heading));
            }
            self.wait(0.1);
        }
        if found.len() < LOOKS {
            return;
        }
        let (at, heading) = middle(&found);
        let turned = Quat::from_rotation_y(heading);
        let bar = Vec3::new(self.shut_m, 0.0, self.bars[2].z);
        self.reframe(at - turned * bar, turned);
    }

    /// Looks for something, more than once if need be: the camera's holes are
    /// elsewhere in the next picture.
    fn look_for<T>(&mut self, find: impl Fn(&Seen) -> Option<T>) -> Option<T> {
        self.try_looking(|errand| find(&errand.look()))
    }

    fn try_looking<T>(&mut self, look: impl Fn(&mut Self) -> Option<T>) -> Option<T> {
        for _ in 0..LOOKS {
            let found = look(self);
            if found.is_some() {
                return found;
            }
            self.wait(0.1);
        }
        None
    }

    /// Reckons from another place on the floor.
    fn reframe(&mut self, at: Vec3, turned: Quat) {
        self.arm
            .reframe(Transform3::from_translation_rotation(at, turned));
    }

    /// Holds the hands still.
    fn wait(&mut self, seconds: f64) {
        self.arm.go([None, None], seconds, self.watch);
    }

    /// Brings the hands to where they wait before the work and after it.
    fn start(&mut self, seconds: f64) {
        let hand = |z: f64| {
            let reach = Reach {
                point: HOOKED.fingertips(),
                at: Vec3::new(START.x, START.y, z),
                pitch: HOOK_PITCH,
                turn: 0.0,
            };
            Some((reach, HOOKED))
        };
        let hands = [hand(START.z), hand(-START.z)];
        self.arm.go(hands, seconds, self.watch);
    }

    /// The simulator's word on it, which the robot never hears: the roll lies
    /// in the upper drawer and both are shut.
    fn is_done(&self) -> bool {
        let roll = self.arm.place(ROLL);
        let drawer = self.arm.place(DRAWERS[2]);
        let slides = DRAWERS.map(|name| self.arm.sim.named_joint_position(name).expect("slide"));
        (roll.y - drawer.y).abs() < 0.5 * room::PITCH_M
            && (roll - drawer).dot(self.arm.ahead(DRAWERS[2])) > 0.0
            && slides.iter().all(|slide| *slide < NEARLY_M)
    }

    /// Takes a picture.
    fn look(&mut self) -> Rc<Seen> {
        let seen = Rc::new(self.eyes.look(self.arm));
        self.looks += 1;
        self.arm.seen = Some(seen.clone());
        seen
    }

    /// Keeps the score of a bar it goes by.
    fn judge_bar(&mut self, drawer: usize, (off, across): (f64, Option<f64>)) {
        let name = DRAWERS[drawer];
        let real = self.arm.place(name) - self.arm.ahead(name) * BAR_M;
        let across = across.unwrap_or(real.z);
        self.misjudge(Vec3::new(off, real.y, across), real);
    }

    /// Takes a picture to tell where the roll is.
    fn look_for_roll(&mut self) -> Option<Vec3> {
        let roll = self.look().roll?;
        let real = self.arm.place(ROLL);
        self.misjudge(Vec3::new(roll.x, real.y, roll.z), real);
        Some(roll)
    }

    /// Keeps the score of the robot's sight.
    fn misjudge(&mut self, seen: Vec3, real: Vec3) {
        self.misjudged_m = self.misjudged_m.max(seen.distance(real));
    }

    fn find_drawers(&mut self) -> Result<(), End> {
        let bars = self.look_for(|seen| {
            let mut whole = seen.bars.iter().flatten();
            let is_whole = whole.any(|(_, across)| across.is_some());
            is_whole.then_some(seen.bars)
        });
        let bars = bars.ok_or(End::NoDrawers)?;
        for (drawer, bar) in bars.iter().enumerate() {
            if let Some(bar) = bar {
                self.judge_bar(drawer, *bar);
            }
        }
        let bars: Vec<_> = bars.into_iter().flatten().collect();
        let across: Vec<f64> = bars.iter().filter_map(|(_, across)| *across).collect();
        let mean = |values: &[f64]| values.iter().sum::<f64>() / values.len() as f64;
        self.shut_m = mean(&bars.iter().map(|(off, _)| *off).collect::<Vec<_>>());
        let across = mean(&across);
        self.bars = [0, 1, 2].map(|drawer| Vec3::new(self.shut_m, Room::drawer_m(drawer), across));
        Ok(())
    }

    /// Looks how far a drawer is pulled out. Hidden by the hand that holds or
    /// shut it, the bar is taken to be where that is, `held`.
    fn pulled_m(&mut self, drawer: usize, held: f64) -> f64 {
        let seen = self.look_for(|seen| seen.bars[drawer]);
        if let Some(bar) = seen {
            self.judge_bar(drawer, bar);
        }
        self.bars[drawer].x = seen.map_or(held, |bar| bar.0);
        self.shut_m - self.bars[drawer].x
    }

    /// Turns the head, and all above the waist, to a place.
    fn face(&mut self, place: Vec3) {
        let was = self.arm.gaze;
        self.arm.gaze = -GAZE * place.z.atan2(place.x);
        self.wait(0.2 + 1.2 * (self.arm.gaze - was).abs());
    }

    /// Looks at the roll a few times: every look errs.
    fn find_roll(&mut self) -> Result<Vec3, End> {
        let first = self.try_looking(Self::look_for_roll).ok_or(End::NoRoll)?;
        self.face(first);
        let mut seen = vec![(first, 0.0)];
        for _ in 0..LOOKS {
            seen.extend(self.look_for_roll().map(|roll| (roll, 0.0)));
            self.wait(0.1);
        }
        Ok(middle(&seen).0)
    }

    /// The left hand's fingertips to a place about a bar, turned to pull, and the
    /// right hand with it if there is something for it to do.
    fn hook(&mut self, at: Vec3, seconds: f64) {
        self.touch(at, PULLS, seconds);
    }

    /// The same, turned to pull or to push.
    fn touch(&mut self, at: Vec3, (left_m, turn): (f64, f64), seconds: f64) {
        let reach = Reach {
            point: HOOKED.fingertips(),
            at: at - Vec3::Z * left_m,
            pitch: HOOK_PITCH,
            turn,
        };
        let hands = [self.meanwhile.take(), Some((reach, HOOKED))];
        self.arm.go(hands, seconds, self.watch);
    }

    /// The right hand around the far wall of a roll that stands at `foot`.
    fn around(foot: Vec3, grip: Grip) -> Hand {
        let turn = PINCH_RAD;
        let wall = Quat::from_rotation_y(-turn) * Vec3::X * (0.5 * (ROLL_M + HOLE_M));
        let reach = Reach {
            turn,
            point: (OPEN.fingertips() + OPEN.thumb_tip()) * 0.5,
            at: foot + wall + Vec3::Y * LOW_M,
            pitch: PINCH_PITCH,
        };
        (reach, grip)
    }

    fn pinch(&mut self, foot: Vec3, grip: Grip, seconds: f64) {
        let hands = [Some(Self::around(foot, grip)), None];
        self.arm.go(hands, seconds, self.watch);
    }

    /// The right hand out of the left one's way.
    fn waiting(&self, grip: Grip) -> Hand {
        let top = Vec3::new(self.shut_m, self.bars[2].y, self.bars[2].z);
        Self::around(top + WAITS, grip)
    }

    /// Hooks the left fingers behind a drawer's bar, pulls, and stays there.
    fn open(&mut self, drawer: usize) -> Result<(), End> {
        self.arm.gaze = 0.0;
        for _ in 0..3 {
            let bar = self.bars[drawer];
            self.hook(bar + Vec3::new(-0.08, 0.03, 0.0), 1.1);
            self.hook(bar + Vec3::new(BEHIND_M, 0.03, 0.0), 0.6);
            self.hook(bar + Vec3::new(BEHIND_M, -0.02, 0.0), 0.4);
            let out = self.shut_m - PULL_M;
            self.hook(Vec3::new(out + BEHIND_M, bar.y - 0.02, bar.z), 1.2);
            // The fingers give, and the drawer comes after them.
            self.wait(0.35);
            if self.pulled_m(drawer, out) > OPEN_M {
                // It only keeps the fingers behind the bar: pulling on at the
                // stop would turn the robot on its feet.
                let bar = self.bars[drawer];
                self.hook(bar + Vec3::new(BEHIND_M, -0.02, 0.0), 0.3);
                return Ok(());
            }
            self.again += 1;
            self.hook(Vec3::new(out + BEHIND_M, bar.y + HIGH_M, bar.z), 0.5);
            self.pulled_m(drawer, bar.x);
        }
        Err(End::NotOpened(drawer))
    }

    /// Takes the roll out of the middle drawer, which the left hand holds.
    fn fetch(&mut self) -> Result<(), End> {
        let over = Room::drawer_m(1) + OVER_M;
        for _ in 0..3 {
            let foot = self.find_roll()? - Vec3::Y * (0.5 * TALL_M);
            let high = Vec3::new(foot.x, over, foot.z);
            self.pinch(high, OPEN, 0.9);
            self.pinch(foot, OPEN, rise_s(over - foot.y));
            self.pinch(foot, SHUT, 0.45);
            self.pinch(high, SHUT, rise_s(over - foot.y));
            let seen = self.look().pink_m;
            if seen.is_none_or(|height| height > 0.5 * (foot.y + over)) {
                return Ok(());
            }
            self.again += 1;
            let (reach, _) = self.waiting(OPEN);
            self.arm.go([Some((reach, OPEN)), None], 0.8, self.watch);
        }
        Err(End::NotTaken)
    }

    /// Puts the roll down on `foot`, coming and going over it at a height.
    fn put(&mut self, foot: Vec3, over: f64) {
        let high = Vec3::new(foot.x, over, foot.z);
        self.pinch(high, SHUT, 1.0);
        self.pinch(foot + Vec3::Y * 0.002, SHUT, rise_s(over - foot.y));
        self.pinch(foot, OPEN, 0.4);
        self.pinch(high, OPEN, rise_s(over - foot.y));
    }

    /// Lets go of a drawer's bar and pushes it shut with the left fingertips.
    fn close(&mut self, drawer: usize) -> Result<(), End> {
        for _ in 0..2 {
            let bar = self.bars[drawer];
            self.hook(bar + Vec3::new(BEHIND_M, HIGH_M, 0.0), 0.4);
            self.touch(bar + Vec3::new(-BEFORE_M, HIGH_M, 0.0), PUSHES, 0.5);
            self.touch(bar + Vec3::new(-BEFORE_M, -0.015, 0.0), PUSHES, 0.4);
            let shut = Vec3::new(self.shut_m, bar.y, bar.z);
            self.touch(shut + Vec3::new(0.005, -0.015, 0.0), PUSHES, 1.1);
            self.hook(shut + Vec3::new(-0.07, 0.0, 0.0), 0.35);
            if self.pulled_m(drawer, shut.x) < NEARLY_M {
                self.bars[drawer].x = self.shut_m;
                return Ok(());
            }
            self.again += 1;
        }
        Err(End::NotClosed(drawer))
    }
}
