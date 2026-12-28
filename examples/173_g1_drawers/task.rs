//! The errand: open a drawer, take the roll out, close it, and put the roll
//! into the drawer above.

use crate::arm::{Arm, Grip, Lost, Reach, CONTROL_HZ};
use crate::room::{self, Room, BAR_M, DRAWERS, FLOOR_M, HOLE_M, ROLL, ROLL_M, TABLE_M, TALL_M};
use crate::sight::{Eyes, Line, Seen};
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
/// How far a drawer is pulled.
const PULL_M: f64 = 0.228;
/// From the middle of a bar to the fingers behind it.
const BEHIND_M: f64 = 0.021;
/// Height of the fingertips over the floor under the roll, and of the hand
/// over an open drawer's middle, to carry the roll over its front.
const LOW_M: f64 = 0.012;
const OVER_M: f64 = 0.095;
/// Where the roll is put: back from the front's face in a drawer, and on the
/// table in front of the unit, right of it.
const BACK_M: f64 = 0.062;
const ASIDE_M: [f64; 2] = [-0.17, 0.22];

/// How far before an open drawer's bar the hand goes up and down beside it.
const CLEAR_M: f64 = 0.03;
/// How far from the table's edge the middle of the roll is put at least; much
/// farther, and the open drawer would be in the arm's way.
const INSIDE_M: f64 = 0.05;

/// From an open drawer's bar to where the hand waits before it shuts it.
const ABOVE: Vec3 = Vec3::new(-0.065, 0.14, 0.0);
/// How far before the bar the hand comes down to push it: nearer, a finger may
/// land on top, fall behind the bar at the end, and pull the drawer open again.
const BEFORE_M: f64 = 0.055;
/// From the top drawer's bar to where the hand hides nothing.
const CLEAR: Vec3 = Vec3::new(-0.06, 0.10, 0.20);
/// Where the hand hides nothing on the right of the table, how far it turns
/// there, and the part of the way to a place that the waist turns to face it.
const BESIDE: Vec3 = Vec3::new(0.2, 1.02, 0.45);
const ASIDE_RAD: f64 = 0.8;
const PINCH_RAD: f64 = 0.4;
const GAZE: f64 = 0.6;
/// Where the drawers' bars are best, from where it stands, how far before that
/// the soles' middle is, and how far the waist leans forward there, to look
/// far, and to look for what it did not find so: the camera looks down.
const REACH: Vec3 = Vec3::new(0.478, 0.0, 0.18);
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
/// Where the fingertips wait before the work and after it.
const START: Vec3 = Vec3::new(0.36, TABLE_M + 0.20, 0.22);
/// How well a drawer must be shut or open.
const NEARLY_M: f64 = 0.03;

/// How long the hand takes to go straight up or down by so much. Low over the
/// table the whole robot bends for that, and rising faster it would tip over.
fn rise_s(by_m: f64) -> f64 {
    0.15 + 4.0 * by_m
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
    /// The table's near edge, as last seen on the way.
    edge: Option<Line>,
    /// The hand went out of the way and is not over a bar.
    is_aside: bool,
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
            edge: None,
            is_aside: false,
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
        self.open(1)?;
        let front = Vec3::new(self.shut_m + BAR_M, TABLE_M, self.bars[1].z);
        let aside = self.on_table(front + Vec3::new(ASIDE_M[0], 0.0, ASIDE_M[1]));
        self.bring(1, self.bars[1], aside)?;
        self.close(1)?;
        self.open(2)?;
        let inside = self.bars[2] + Vec3::new(BAR_M + BACK_M, FLOOR_M, 0.0);
        self.bring(2, aside, inside)?;
        self.close(2)?;
        self.arm.gaze = 0.0;
        self.hook(START, 1.0);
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
                self.hook(START, 1.0);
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
        self.edge = self.arm.seen.as_ref().and_then(|seen| seen.edge);
        let middle = |value: fn(&(Vec3, f64)) -> f64| {
            let mut values: Vec<f64> = found.iter().map(value).collect();
            values.sort_by(f64::total_cmp);
            values[values.len() / 2]
        };
        let at = Vec3::new(middle(|f| f.0.x), 0.0, middle(|f| f.0.z));
        Some((at, middle(|f| f.1)))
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

    /// A place moved toward the drawers' back if it is too near the table's
    /// edge for the roll.
    fn on_table(&self, place: Vec3) -> Vec3 {
        let Some(edge) = self.edge else {
            return place;
        };
        let inward = Quat::from_rotation_y(edge.heading) * Vec3::X;
        let lacks = INSIDE_M - (place - edge.middle).dot(inward);
        place + Vec3::X * (lacks.max(0.0) / inward.x)
    }

    /// Reckons from another place on the floor.
    fn reframe(&mut self, at: Vec3, turned: Quat) {
        if let Some(edge) = &mut self.edge {
            let inward = turned.inverse() * (Quat::from_rotation_y(edge.heading) * Vec3::X);
            edge.middle = turned.inverse() * (edge.middle - at);
            edge.heading = (-inward.z).atan2(inward.x);
        }
        self.arm
            .reframe(Transform3::from_translation_rotation(at, turned));
    }

    /// Holds the hand still.
    fn wait(&mut self, seconds: f64) {
        let (at, pitch, turn) = self.arm.hand;
        let still = Reach {
            point: Vec3::ZERO,
            at,
            pitch,
            turn,
        };
        self.arm.go(still, HOOKED, seconds, self.watch);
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

    /// Looks how far a drawer is pulled out, and once more with the hand out
    /// of the way if it hides the bar; hidden still, the bar is taken to be
    /// where it was.
    fn pulled_m(&mut self, drawer: usize) -> f64 {
        let mut seen = self.look_for(|seen| seen.bars[drawer]);
        if seen.is_none() {
            self.step_aside();
            seen = self.look_for(|seen| seen.bars[drawer]);
        }
        if let Some(bar) = seen {
            self.judge_bar(drawer, bar);
            self.bars[drawer].x = bar.0;
        }
        self.shut_m - self.bars[drawer].x
    }

    /// Moves the hand to where it hides nothing.
    fn step_aside(&mut self) {
        if self.arm.gaze < -0.3 {
            let beside = Reach {
                point: HOOKED.fingertips(),
                at: BESIDE,
                pitch: HOOK_PITCH,
                turn: ASIDE_RAD,
            };
            self.arm.go(beside, HOOKED, 1.0, self.watch);
        } else {
            self.hook(self.bars[2] + CLEAR, 1.0);
        }
        self.is_aside = true;
    }

    /// Turns the head, and all above the waist, to a place.
    fn face(&mut self, place: Vec3) {
        let was = self.arm.gaze;
        self.arm.gaze = -GAZE * place.z.atan2(place.x);
        self.wait(0.2 + 1.2 * (self.arm.gaze - was).abs());
    }

    /// Looks for the roll `near` a place.
    fn find_roll(&mut self, near: Vec3) -> Result<Vec3, End> {
        let gaze = -GAZE * near.z.atan2(near.x);
        if gaze < -0.3 {
            // The arm is in the way there: it goes aside as the head turns.
            self.arm.gaze = gaze;
            self.step_aside();
        } else {
            self.face(near);
        }
        if let Some(roll) = self.try_looking(Self::look_for_roll) {
            return Ok(roll);
        }
        self.step_aside();
        self.try_looking(Self::look_for_roll).ok_or(End::NoRoll)
    }

    /// Turns to the roll it is about to take and looks a few times more: at
    /// the edge of the picture a part of it is cut off, and every look errs.
    fn look_closely(&mut self, roll: Vec3) -> Vec3 {
        self.face(roll);
        self.wait(0.2);
        let mut seen = Vec::new();
        for _ in 0..LOOKS {
            seen.extend(self.look_for_roll());
            self.wait(0.1);
        }
        if seen.is_empty() {
            return roll;
        }
        let middle = |axis: fn(&Vec3) -> f64| {
            let mut values: Vec<f64> = seen.iter().map(axis).collect();
            values.sort_by(f64::total_cmp);
            values[values.len() / 2]
        };
        Vec3::new(middle(|at| at.x), middle(|at| at.y), middle(|at| at.z))
    }

    /// Where the hand comes from and goes to over a place, higher than an open
    /// drawer. On the table beside that it comes from before the drawer: else
    /// the arm would get under it and lift it on the way up.
    fn above(&self, foot: Vec3, drawer: usize) -> Vec3 {
        let mut high = Vec3::new(foot.x, Room::drawer_m(drawer) + OVER_M, foot.z);
        if foot.y < TABLE_M + 0.5 * room::PITCH_M {
            high.x = high.x.min(self.bars[drawer].x - CLEAR_M);
        }
        high
    }

    fn hook(&mut self, at: Vec3, seconds: f64) {
        self.hook_turned(at, 0.0, seconds);
    }

    /// The same with the fingers turned to the right.
    fn hook_turned(&mut self, at: Vec3, turn: f64, seconds: f64) {
        let reach = Reach {
            point: HOOKED.fingertips(),
            at,
            pitch: HOOK_PITCH,
            turn,
        };
        self.arm.go(reach, HOOKED, seconds, self.watch);
    }

    /// The hand around the far wall of a roll that stands at `foot`.
    fn pinch(&mut self, foot: Vec3, grip: Grip, seconds: f64) {
        // Off to the side the whole arm turns there, but the wrist stays clear
        // of an open drawer.
        let turn = PINCH_RAD * ((foot.z - 0.27) / 0.18).clamp(0.0, 1.0);
        let wall = Quat::from_rotation_y(-turn) * Vec3::X * (0.5 * (ROLL_M + HOLE_M));
        let reach = Reach {
            turn,
            point: (OPEN.fingertips() + OPEN.thumb_tip()) * 0.5,
            at: foot + wall + Vec3::Y * LOW_M,
            pitch: PINCH_PITCH,
        };
        self.arm.go(reach, grip, seconds, self.watch);
    }

    /// Hooks the fingers behind a drawer's bar and pulls.
    fn open(&mut self, drawer: usize) -> Result<(), End> {
        self.arm.gaze = 0.0;
        for _ in 0..3 {
            let bar = self.bars[drawer];
            self.hook(bar + Vec3::new(-0.08, 0.03, 0.0), 1.1);
            self.hook(bar + Vec3::new(BEHIND_M, 0.03, 0.0), 0.6);
            self.hook(bar + Vec3::new(BEHIND_M, -0.02, 0.0), 0.4);
            let out = self.shut_m - PULL_M;
            self.hook(Vec3::new(out + BEHIND_M, bar.y - 0.02, bar.z), 1.2);
            self.hook(Vec3::new(out + 0.01, bar.y + 0.17, bar.z), 0.7);
            if self.pulled_m(drawer) > PULL_M - NEARLY_M {
                return Ok(());
            }
            self.again += 1;
        }
        Err(End::NotOpened(drawer))
    }

    /// Brings the roll to stand on `goal`, over an open drawer.
    fn bring(&mut self, drawer: usize, near: Vec3, goal: Vec3) -> Result<(), End> {
        let mut roll = self.find_roll(near)?;
        for _ in 0..3 {
            roll = self.look_closely(roll);
            let foot = roll - Vec3::Y * (0.5 * TALL_M);
            if self.take(foot, self.above(foot, drawer)) {
                self.put(goal, self.above(goal, drawer));
                if goal.y < near.y && !self.still_in(drawer) {
                    // It is looked for when it is needed again.
                    self.is_aside = true;
                    return Ok(());
                }
            }
            self.is_aside = goal.z > self.bars[drawer].z + 0.1;
            if !self.is_aside {
                self.hook(self.bars[drawer] + ABOVE, 0.9);
            }
            roll = match self.find_roll(goal) {
                Ok(roll) => roll,
                // Behind the open drawer: it will be seen when that is shut.
                Err(_) if goal.y < near.y => return Ok(()),
                Err(end) => return Err(end),
            };
            if (roll.x - goal.x).hypot(roll.z - goal.z) < 0.04 {
                return Ok(());
            }
            self.again += 1;
        }
        Err(End::NotTaken)
    }

    /// Whether the roll is seen to lie in an open drawer, by its height.
    fn still_in(&mut self, drawer: usize) -> bool {
        let seen = self.look().roll;
        seen.is_some_and(|roll| roll.y > Room::drawer_m(drawer) - 0.5 * room::PITCH_M)
    }

    /// Takes a roll that stands on `foot` by its wall and lifts it; the hand
    /// comes and goes at that height. False if it is seen to have stayed
    /// down; bent over the table, the robot does not see its hand.
    fn take(&mut self, foot: Vec3, high: Vec3) -> bool {
        let over = high.y;
        self.pinch(high, OPEN, 1.0);
        self.pinch(foot, OPEN, rise_s(over - foot.y));
        self.pinch(foot, SHUT, 0.45);
        self.pinch(high, SHUT, rise_s(over - foot.y));
        let seen = self.look().pink_m;
        seen.is_none_or(|height| height > 0.5 * (foot.y + over))
    }

    /// Puts the roll down on `foot`.
    fn put(&mut self, foot: Vec3, high: Vec3) {
        let over = high.y;
        self.pinch(high, SHUT, 1.1);
        self.pinch(foot + Vec3::Y * 0.002, SHUT, rise_s(over - foot.y));
        self.pinch(foot, OPEN, 0.4);
        self.pinch(high, OPEN, rise_s(over - foot.y));
    }

    /// Pushes a drawer shut with the fingertips on its bar.
    fn close(&mut self, drawer: usize) -> Result<(), End> {
        // An open drawer is close: the right half of the chest gives way to
        // the arm, and the hand comes from the right.
        self.arm.gaze = -0.3;
        let slant = -0.5;
        for _ in 0..2 {
            if self.is_aside {
                // Not past its own chest.
                self.hook_turned(
                    self.bars[drawer] + ABOVE + Vec3::new(0.14, 0.05, 0.10),
                    slant,
                    0.7,
                );
                self.hook_turned(self.bars[drawer] + ABOVE, slant, 0.8);
                self.is_aside = false;
            }
            let bar = self.bars[drawer];
            self.hook_turned(bar + Vec3::new(-BEFORE_M, -0.015, 0.0), slant, 0.5);
            let shut = Vec3::new(self.shut_m, bar.y, bar.z);
            self.hook_turned(shut + Vec3::new(-0.01, -0.015, 0.0), slant, 1.1);
            self.hook_turned(shut + Vec3::new(-0.07, 0.0, 0.0), slant, 0.35);
            if self.pulled_m(drawer) < NEARLY_M {
                return Ok(());
            }
            self.again += 1;
            self.step_aside();
        }
        Err(End::NotClosed(drawer))
    }
}
