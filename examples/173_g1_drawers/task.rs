//! The errand: open a drawer, take the roll out, close it, and put the roll
//! into the drawer above.

use crate::arm::{Arm, Grip, Reach, CONTROL_HZ};
use crate::room::{self, Room, BAR_M, DRAWERS, FLOOR_M, HOLE_M, ROLL, ROLL_M, TABLE_M, TALL_M};
use rne_math::Vec3;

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

/// How the errand went.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum End {
    /// The roll lies in the closed upper drawer.
    Done,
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
}

/// The errand under way.
pub(crate) struct Errand<'a> {
    pub(crate) arm: &'a mut Arm,
    pub(crate) watch: &'a mut dyn FnMut(&Arm),
    again: usize,
}

impl<'a> Errand<'a> {
    pub(crate) fn new(arm: &'a mut Arm, watch: &'a mut dyn FnMut(&Arm)) -> Self {
        Self {
            arm,
            watch,
            again: 0,
        }
    }

    /// Moves the roll from the middle drawer to the top one.
    pub(crate) fn run(&mut self, room: &Room) -> Outcome {
        let end = self.steps(room).err().unwrap_or(End::Done);
        Outcome {
            end,
            seconds: self.arm.steps as f64 / CONTROL_HZ,
            again: self.again,
            missed_m: self.arm.missed_m,
            touched: self.arm.touched,
        }
    }

    fn steps(&mut self, room: &Room) -> Result<(), End> {
        let [face, across] = room.unit;
        self.open(1)?;
        self.take(self.over(1))?;
        let aside = Vec3::new(face + ASIDE_M[0], TABLE_M, across + ASIDE_M[1]);
        self.put(aside, self.over(1))?;
        self.close(1)?;
        self.open(2)?;
        self.take(self.over(2))?;
        let inside = self.bar(2) + Vec3::new(BAR_M + BACK_M, FLOOR_M, 0.0);
        self.put(inside, self.over(2))?;
        self.close(2)?;
        let back = self.bar(2) + Vec3::new(-0.10, 0.0, 0.08);
        self.hook(back, 0.8);
        let roll = self.roll();
        let kept = (roll.y - Room::drawer_m(2)).abs() < 0.5 * room::PITCH_M && roll.x > face;
        if kept {
            Ok(())
        } else {
            Err(End::NotPlaced)
        }
    }

    /// Middle of a drawer's bar, wherever the drawer is.
    fn bar(&self, drawer: usize) -> Vec3 {
        let front = self.arm.sim.named_transform(DRAWERS[drawer]);
        front.expect("drawer").translation - Vec3::X * BAR_M
    }

    /// Middle of the roll.
    fn roll(&self) -> Vec3 {
        let roll = self.arm.sim.named_transform(ROLL);
        roll.expect("roll").translation
    }

    fn opened_m(&self, drawer: usize) -> f64 {
        let slide = self.arm.sim.named_joint_position(DRAWERS[drawer]);
        slide.expect("slide")
    }

    /// Height that clears an open drawer.
    fn over(&self, drawer: usize) -> f64 {
        Room::drawer_m(drawer) + OVER_M
    }

    fn hook(&mut self, at: Vec3, seconds: f64) {
        let reach = Reach {
            point: HOOKED.fingertips(),
            at,
            pitch: HOOK_PITCH,
        };
        self.arm.go(reach, HOOKED, seconds, self.watch);
    }

    /// The hand around the far wall of a roll that stands at `foot`.
    fn pinch(&mut self, foot: Vec3, grip: Grip, seconds: f64) {
        let reach = Reach {
            point: (OPEN.fingertips() + OPEN.thumb_tip()) * 0.5,
            at: foot + Vec3::new(0.5 * (ROLL_M + HOLE_M), LOW_M, 0.0),
            pitch: PINCH_PITCH,
        };
        self.arm.go(reach, grip, seconds, self.watch);
    }

    /// Hooks the fingers behind a drawer's bar and pulls.
    fn open(&mut self, drawer: usize) -> Result<(), End> {
        for _ in 0..3 {
            let bar = self.bar(drawer);
            self.hook(bar + Vec3::new(-0.08, 0.03, 0.0), 1.6);
            self.hook(bar + Vec3::new(BEHIND_M, 0.03, 0.0), 0.7);
            self.hook(bar + Vec3::new(BEHIND_M, -0.02, 0.0), 0.5);
            let pull = PULL_M - self.opened_m(drawer);
            self.hook(bar + Vec3::new(BEHIND_M - pull, -0.02, 0.0), 1.6);
            let bar = self.bar(drawer);
            self.hook(bar + Vec3::new(0.01, 0.17, 0.0), 0.9);
            if self.opened_m(drawer) > PULL_M - 0.03 {
                return Ok(());
            }
            self.again += 1;
        }
        Err(End::NotOpened(drawer))
    }

    /// Takes the roll by its wall and lifts it to a height; the hand comes and
    /// goes at that height.
    fn take(&mut self, over: f64) -> Result<(), End> {
        for _ in 0..3 {
            let foot = self.roll() - Vec3::Y * (0.5 * TALL_M);
            let high = Vec3::new(foot.x, over, foot.z);
            self.pinch(high, OPEN, 1.3);
            self.pinch(foot, OPEN, 0.5 + 1.5 * (over - foot.y));
            self.pinch(foot, SHUT, 0.5);
            self.pinch(high, SHUT, 0.5 + 2.0 * (over - foot.y));
            if self.roll().y > 0.5 * (foot.y + over) {
                return Ok(());
            }
            self.again += 1;
        }
        Err(End::NotTaken)
    }

    /// Puts the roll down on `foot`.
    fn put(&mut self, foot: Vec3, over: f64) -> Result<(), End> {
        let high = Vec3::new(foot.x, over, foot.z);
        self.pinch(high, SHUT, 1.5);
        self.pinch(foot + Vec3::Y * 0.002, SHUT, 0.5 + 2.0 * (over - foot.y));
        self.pinch(foot, OPEN, 0.4);
        self.pinch(high, OPEN, 0.4 + 1.5 * (over - foot.y));
        let off = self.roll() - foot;
        if Vec3::new(off.x, off.y - 0.5 * TALL_M, off.z).length() < 0.04 {
            Ok(())
        } else {
            Err(End::NotPlaced)
        }
    }

    /// Pushes a drawer shut with the fingertips on its bar.
    fn close(&mut self, drawer: usize) -> Result<(), End> {
        let bar = self.bar(drawer);
        self.hook(bar + Vec3::new(-0.04, 0.14, 0.0), 1.2);
        self.hook(bar + Vec3::new(-0.03, -0.015, 0.0), 0.6);
        let shut = bar + Vec3::X * self.opened_m(drawer);
        self.hook(shut + Vec3::new(-0.01, -0.015, 0.0), 1.5);
        self.hook(shut + Vec3::new(-0.07, 0.0, 0.0), 0.4);
        if self.opened_m(drawer) < 0.01 {
            Ok(())
        } else {
            Err(End::NotClosed(drawer))
        }
    }
}
