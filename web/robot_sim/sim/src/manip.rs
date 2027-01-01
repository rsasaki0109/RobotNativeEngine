//! Fetching things on its own: find an object, drive up to it, look at it with the hand camera,
//! grasp it, carry it, and put it down at a place on the floor or on furniture.
//!
//! The robot works only from what it knows: object sightings from its base camera in its own
//! map, its SLAM estimate, the height of surfaces its depth camera has seen, hand-camera images
//! and its joint and finger positions. A grasp that misses is seen by the fingers closing on
//! nothing, and is tried again from a fresh look.

use crate::arm::{carry, closing_along, hand_out, top_down, CARRY_AT, SCAN, TURRET_AT};
use crate::autonomy::{HeightMap, NavState, Task};
use crate::grasp::{self, Front, Grasp};
use crate::own::OwnTask;
use crate::pads::Feel;
use crate::perception::{label, surface_z, top_face, Sighting, HELD};
use crate::robot::{BASE_Z, FINGER_OPEN_M, MAX_GAP_M};
use crate::sensors::{self, Depth};
use crate::sim::Sim;
use rne_math::Vec3;
use rne_nav::{GridCoord, OccupancyGrid, Pose2d};
use serde::Serialize;
use std::collections::VecDeque;

/// The grasp point this far above the top of what it looks at, so the hand camera sees around it.
const LOOK_CLEAR_M: f32 = 0.10;
/// Lower, when the arm does not reach that high so far out.
const MIN_LOOK_CLEAR_M: f32 = 0.05;
/// The grasp point above the cube's centre for the grasp (the fingertips clear the surface).
const GRASP_ABOVE_CENTRE_M: f32 = 0.008;
/// Above a cube before going down to it, and when lifting it.
const PRE_GRASP_M: f32 = 0.07;
/// The same for a thing of unknown shape, from its top: about how far below that it is grasped, and
/// how far above it the hand gets ready.
const GRASP_BELOW_TOP_M: f32 = 0.032;
const PRE_GRASP_ABOVE_TOP_M: f32 = 0.03;
/// Lifted this far, what is held is felt for before it goes further.
const TRY_LIFT_M: f32 = 0.05;
/// Fingers closer together than this have closed on nothing.
pub(crate) const EMPTY_GAP_M: f32 = 0.012;
/// Bases from which the arm works on something, metres from it.
const RADII: [f64; 11] = [
    0.5, 0.525, 0.55, 0.575, 0.6, 0.625, 0.65, 0.675, 0.7, 0.725, 0.75,
];
/// And to put something down, out to where a place moved towards the base is still reached.
const PLACE_RADII: [f64; 23] = [
    0.5, 0.525, 0.55, 0.575, 0.6, 0.625, 0.65, 0.675, 0.7, 0.725, 0.75, 0.775, 0.8, 0.825, 0.85,
    0.875, 0.9, 0.925, 0.95, 0.975, 1.0, 1.025, 1.05,
];
/// Where the hand goes back to before folding to carry, base frame x.
const BACK_X: f32 = CARRY_AT[0];
/// A closed grasp on a cube leaves the fingers this far apart.
const HELD_GAP: [f32; 2] = [0.03, 0.075];
/// A move counts as done this long after its setpoints arrive, so the joints catch up.
const SETTLE_S: f64 = 2.0;
/// Joint error (radians, the largest of the joints) to pass a waypoint, and to finish a move.
const VIA_TOLERANCE: f32 = 0.06;
const ARRIVED_TOLERANCE: f32 = 0.015;
const GRIP_S: f64 = 1.0;
/// Viewpoints around a place to look at it from when no approach is known yet, per ring.
const SCOUT_VIEWS: u8 = 8;
const ATTEMPTS: u32 = 5;
/// An approach pose this near one that could not be driven to is not tried again.
const AVOID_M: f64 = 0.15;
/// With less than this left to see of what it goes to look at, it goes on to the next.
const STILL_UNVIEWED: f64 = 0.15;
const TELL_S: f64 = 1.2;
/// Tops nearer than this are looked at before anything else.
const TOP_FIRST_M: f64 = 3.0;
/// While it explores it looks this often for a table so near to its way.
const GLANCE_S: f64 = 2.0;
const GLANCE_M: f64 = 2.5;
/// If there is at least so much to see ([`Autonomy::next_view`]).
const GLANCE_WORTH: f64 = 9.0;
/// What it has checked is not checked again within this.
const CHECKED_M: f64 = 0.25;
/// A place out of reach is moved towards the base by up to this, each metre of it costing as
/// much as this many metres of driving.
const MAX_PLACE_SHIFT_M: f32 = 0.35;
const PLACE_SHIFT_COST: f64 = 20.0;
/// A thing that is not a cube is let go this far above where it stood in the hand.
const PUT_CLEAR_M: f32 = 0.006;
/// From the side: bases to take something from, metres from it; how far off its middle the grasp
/// point stops to look; the lowest and the highest grasp above the surface it stands on.
const SIDE_RADII: [f64; 13] = [
    0.5, 0.525, 0.55, 0.575, 0.6, 0.65, 0.7, 0.74, 0.78, 0.82, 0.86, 0.9, 0.94,
];
const SIDE_LOOK_M: f32 = 0.16;
/// It looks from this much higher: the map has the surface only to within a few centimetres.
const SIDE_LOOK_UP_M: f32 = 0.04;
const SIDE_SHARE: f32 = 0.62;
const SIDE_LOW_M: f32 = 0.038;
const SIDE_HIGH_M: f32 = 0.105;
/// Something remembered closer than this to a place is in the way there.
const TAKEN_M: f64 = 0.12;
/// Something seen in fewer pixels than this in all is looked at from so near first, if it gets there
/// in time.
const GLIMPSE_PIXELS: f64 = 25.0;
const GLIMPSE_RADII: [f64; 3] = [1.0, 1.15, 1.3];
const GLIMPSE_S: f64 = 15.0;
/// Taller things than this are rather taken from the side.
const TALL_M: f64 = 0.165;
/// Around a thing held over its place, the surface shows within this.
const PLACE_AROUND_M: f32 = 0.13;
/// It pushes something round so many times, at once when the base cannot get to its narrow side, or
/// after so many attempts, or when one push will probably do: with one finger from so far before it.
const NUDGES: u32 = 4;
const NUDGE_AFTER: u32 = 2;
const NUDGE_FROM_M: f32 = 0.07;
const NUDGE_REACH_M: f32 = 0.13;
const NUDGES_FROM: [NudgeFrom; 3] = [
    NudgeFrom::new(0.045, 0.012, 9, 0.0),
    NudgeFrom::new(0.055, 0.006, 5, 0.0),
    NudgeFrom::new(0.065, 0.006, 3, 30.0),
];
const NUDGE_LEAST_CM: u32 = 2;
/// One push so far on will probably do for something off by less than the first of these, and so
/// much more per metre of the push.
const NUDGE_DOES_DEG: [f64; 2] = [35.0, 300.0];
/// After a push there are at least so many attempts left: what went wrong before was with the thing
/// pointing elsewhere.
const NUDGE_LEAVES: u32 = 3;
/// A place from which the arm has no way to push it is as bad as so much more driving.
const NO_NUDGE_COST_M: f64 = 6.0;
/// Something is lower than it can be from so much on.
const PART_SEEN_M: f32 = 0.02;
/// The fingertips are this far past the grasp point.
const TIP_M: f32 = 0.02;
/// It goes along a long side within this angle.
const ALONG_RAD: f64 = 0.27;
/// Until its long side is measured, a place is as bad as so much more driving if it is off the way
/// that side was seen to point by the second of these, and not at all worse up to the first.
const SEEN_ALONG_RAD: [f64; 2] = [0.1, 0.4];
const SEEN_ALONG_COST_M: f64 = 8.0;
/// With the hand level the upper arm comes low over a table's edge: at best this clear of it; closer
/// is as bad as so much more driving. The base stops a little off, so once there this much less than
/// none will do: the links are that much thinner than they are counted.
const SIDE_CLEAR_M: f32 = 0.02;
const SIDE_TIGHT_COST_M: f64 = 1.5;
const SIDE_ALLOW_M: f32 = 0.006;
/// Seen small and from afar, a thing is often thought to be nearer than it is. A place close to an
/// edge from which the arm does not reach it so much further away costs this more.
const SIDE_FURTHER_M: f64 = 0.02;
const SIDE_FURTHER_COST_M: f64 = 1.0;
/// The map has a table higher than it is by up to this. A look from the side measures it.
const MAP_HIGH_M: f32 = 0.015;
const LEVEL_M: f32 = 0.03;
const LEVEL_R_M: f64 = 1.0;
/// What a place is worth from where there is only room if the map has the table too high.
const SIDE_HOPE_COST_M: f64 = 3.0;
/// The hand turns level this far from the turret, and no lower than this (base frame).
const FOLD_R: f32 = 0.35;
const FOLD_Z: f32 = 0.2;
/// A thing held from the side is let down from this far above the surface, to this far below where
/// the map has that, a step at a time.
const PUT_FROM_M: f32 = 0.05;
const PUT_PAST_M: f32 = 0.03;
const PUT_STEP_M: f32 = 0.003;
const LOWER_S: f64 = 0.1;
/// It stands when the pads carry less than this share of its weight.
const STANDS_SHARE: f32 = 0.5;
/// Another approach is worth the way when it gets the cube this much nearer to its place.
const NEARER_M: f32 = 0.06;
/// Put down closer than this to its place, a cube needs no better approach.
const NEAR_ENOUGH_M: f32 = 0.10;
/// How many times one job goes to a better approach before it makes do.
const MAX_MOVES: u32 = 3;
/// When no approach to a place is found from anywhere around it, wait this long and look again, so
/// many times: people who stood there walk on.
const PLACE_WAIT_S: f64 = 6.0;
const PLACE_ROUNDS: u32 = 4;
/// From this close to a place it goes to viewpoints around it, not to the place itself.
const SCOUT_FROM_M: f64 = 5.0;
/// A place has the same surface all around it for this far: room for the cube.
const PLACE_ROOM_M: f64 = 0.10;
/// The arm's links keep this far above what is under them where an approach is planned. Once the
/// base is there they only have to clear it: the links are checked thicker than they are.
const ARM_CLEARANCE_M: f32 = 0.03;
/// The arm must reach from an approach pose even if the base stops this far off it.
const REACH_MARGIN_M: f32 = 0.04;
/// The same two for a thing that has been seen from close by already.
const NEAR_REACH_MARGIN_M: f32 = 0.02;
const NEAR_LOOK_CLEAR_M: f32 = 0.035;
/// Looking at a place, the grasp point is best this high above the floor, and at least at the
/// lower height when the arm does not reach out so far that high: both are above the tallest
/// table with room for the cube in the hand.
const PLACE_LOOK_M: f32 = 0.92;
const PLACE_LOOK_MIN_M: f32 = 0.84;

/// What the page asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Job {
    Pick {
        item: usize,
    },
    /// Put what is held at a map-frame point.
    Place {
        at: [f64; 2],
    },
    Fetch {
        item: usize,
        at: [f64; 2],
    },
}

impl Job {
    pub fn kind(self) -> &'static str {
        match self {
            Self::Pick { .. } => "pick",
            Self::Place { .. } => "place",
            Self::Fetch { .. } => "fetch",
        }
    }

    pub fn item(self) -> Option<usize> {
        match self {
            Self::Pick { item } | Self::Fetch { item, .. } => Some(item),
            Self::Place { .. } => None,
        }
    }

    pub fn place(self) -> Option<[f64; 2]> {
        match self {
            Self::Place { at } | Self::Fetch { at, .. } => Some(at),
            Self::Pick { .. } => None,
        }
    }
}

/// Where a job is, for the page.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Stage {
    Searching,
    Approaching,
    Looking,
    Grasping,
    Lifting,
    PlaceApproaching,
    PlaceLooking,
    Placing,
    Retreating,
    /// An outside program is at it (see [`crate::own`]).
    Own {
        note: String,
    },
    Done,
    Failed {
        reason: String,
    },
}

#[derive(Clone, Copy, Debug)]
enum Step {
    Arm([f32; 5]),
    /// A point the arm passes through: done as soon as its setpoints arrive.
    Via([f32; 5]),
    Grip(bool),
    /// A little further down, until the pads feel that what is held stands on something: then the
    /// others that follow are left out.
    Lower([f32; 5]),
}

/// How a thing that is not a cube is taken.
#[derive(Clone, Copy, Debug)]
enum Way {
    Above(Grasp),
    /// With the hand level, the grasp point here.
    Side([f32; 3]),
}

pub struct Manip {
    pub job: Job,
    pub stage: Stage,
    pub attempts: u32,
    /// Why it last had to try again.
    pub why: String,
    queue: VecDeque<Step>,
    /// The head of the queue has been started, and for how long its end condition has held.
    started: bool,
    held_s: f64,
    /// What is worked on, in the map frame (z above the floor): the object or the place.
    target: Option<[f64; 3]>,
    /// The cube's top face as the hand camera saw it, base frame.
    face: Option<crate::perception::TopFace>,
    /// How the thing in work is being grasped, for one that is not a cube, and how far below the
    /// grasp point it stands.
    way: Option<Way>,
    below: f32,
    /// It is approached to be taken from the side, not from above, and if it has a long side, along
    /// that (map frame).
    level: bool,
    /// It is looked at from above lower than its top may be: there was no other way.
    low: bool,
    long: Option<f64>,
    /// How long its sides are, measured with that.
    sides: [f32; 2],
    /// How often it has pushed it round, because it could not get to its narrow side.
    nudges: u32,
    /// How often grasping it went wrong: the next try takes the next way.
    misses: usize,
    /// It was not where it should be once already.
    lost: bool,
    /// The surface to put something on, base frame z.
    surface: f32,
    /// Turns on the spot done while searching, the floor patch being looked at, and whether
    /// exploration has run out of frontiers.
    turns: u8,
    viewing: Vec<GridCoord>,
    seen_since_s: Option<f64>,
    /// Where it went to see whether that is what it searches for.
    checked: Vec<[f64; 2]>,
    /// When it looks next for a table on its way while it explores.
    next_glance_s: f64,
    explored: bool,
    /// Everything has been looked at once already.
    searched: bool,
    /// Heading for a place not mapped well enough to plan the approach yet, and how many
    /// viewpoints around it have been tried.
    scouting: bool,
    scouts: u8,
    /// How often all of them have been tried, and when to start on them again.
    rounds: u32,
    scout_from_s: f64,
    /// The place asked for (map frame); `target` is where the hand will put it.
    place_at: [f64; 2],
    /// Whether the place asked for is on the floor (else on furniture).
    on_floor: bool,
    /// How far short of the place asked for the cube goes from the approach in hand, and how
    /// often a better one was gone to.
    shift: f32,
    moves: u32,
    /// The place's height above the floor, once the hand camera has seen it.
    looked_m: Option<f64>,
    /// When to look for an approach again; the search costs a pass over the whole map.
    next_try_s: f64,
    next_approach_s: f64,
    /// Until when it looks at what it has only glimpsed.
    glimpsed_s: Option<f64>,
    /// Approach poses that could not be driven to.
    avoid: Vec<[f64; 2]>,
    /// The height above the floor of what the thing stands on, once measured from the side.
    stands_on: Option<f32>,
}

impl Manip {
    pub fn new(job: Job) -> Self {
        Self {
            job,
            stage: Stage::Searching,
            attempts: 0,
            why: String::new(),
            queue: VecDeque::new(),
            started: false,
            held_s: 0.0,
            target: None,
            face: None,
            way: None,
            below: 0.0,
            level: false,
            low: false,
            long: None,
            sides: [0.0; 2],
            nudges: 0,
            misses: 0,
            lost: false,
            surface: 0.0,
            turns: 0,
            viewing: Vec::new(),
            seen_since_s: None,
            checked: Vec::new(),
            next_glance_s: 0.0,
            explored: false,
            searched: false,
            scouting: false,
            scouts: 0,
            rounds: 0,
            scout_from_s: 0.0,
            place_at: [0.0; 2],
            on_floor: true,
            shift: 0.0,
            moves: 0,
            looked_m: None,
            next_try_s: 0.0,
            next_approach_s: 0.0,
            glimpsed_s: None,
            avoid: Vec::new(),
            stands_on: None,
        }
    }

    /// How far above the thing the hand has to stay to look at it: less once it has been seen from
    /// close by, and its top is known.
    fn look_clear_m(&self) -> f32 {
        if self.long.is_some() {
            NEAR_LOOK_CLEAR_M
        } else {
            MIN_LOOK_CLEAR_M
        }
    }

    /// Whether it means to take the thing from the side.
    pub fn is_level(&self) -> bool {
        self.level
    }

    pub fn finished(&self) -> bool {
        matches!(self.stage, Stage::Done | Stage::Failed { .. })
    }

    /// Whether `pose` is near an approach pose that could not be driven to.
    /// From how many viewpoints it has looked for a way to the place, while it knows of none.
    pub(crate) fn place_scouts(&self) -> u32 {
        if self.scouting {
            self.scouts as u32
        } else {
            0
        }
    }

    fn avoids(avoid: &[[f64; 2]], pose: Pose2d) -> bool {
        avoid
            .iter()
            .any(|a| (a[0] - pose.x_m).hypot(a[1] - pose.y_m) < AVOID_M)
    }

    pub fn item(&self) -> Option<usize> {
        self.job.item()
    }

    pub fn place(&self) -> Option<[f64; 2]> {
        self.job.place()
    }
}

impl Sim {
    /// Starts a job, replacing any other task.
    pub fn start_job(&mut self, job: Job) {
        self.tidy = None;
        self.manip = None;
        self.set_task(Task::Idle);
        if self.own_takes(job.kind()) {
            self.start_own(OwnTask::Job(job));
            return;
        }
        self.go_on_with(job);
    }

    /// Starts `job` with the built-in pick and place, with what is in the hand if it is that.
    pub(crate) fn go_on_with(&mut self, job: Job) {
        let mut m = Manip::new(job);
        if job.item().is_none() || (self.holding() && job.item() == self.perception.held) {
            m.stage = Stage::PlaceApproaching;
        }
        self.manip = Some(m);
        self.autonomous = true;
        if let Some(m) = &self.manip {
            if m.stage == Stage::PlaceApproaching {
                self.begin_place();
            }
        }
    }

    pub fn cancel_job(&mut self) {
        self.tidy = None;
        let own = (self.own.as_ref()).is_some_and(|own| own.task.handles());
        if own {
            self.set_task(Task::Idle);
        }
        if self.manip.take().is_some() {
            self.autonomy.set_task(Task::Idle);
            self.autonomous = false;
        }
    }

    /// One control step of the job.
    pub(crate) fn job_tick(&mut self, dt: f64) {
        self.work(dt);
        // The end of one fetch is not that of all.
        self.tidy_tick();
    }

    fn work(&mut self, dt: f64) {
        let Some(m) = &self.manip else {
            return;
        };
        if m.finished() {
            return;
        }
        // Carrying: the fingers closing on nothing means it fell. Go back for it.
        if matches!(m.stage, Stage::PlaceApproaching | Stage::PlaceLooking)
            && self.perception.held.is_some()
            && !self.holding()
        {
            self.dropped();
            return;
        }
        // The arm and gripper steps first; a stage moves on when its steps are done.
        if !self.run_queue(dt) {
            return;
        }
        let stage = self.manip.as_ref().map(|m| m.stage.clone()).unwrap();
        match stage {
            Stage::Searching => self.search(),
            Stage::Approaching | Stage::PlaceApproaching => self.arrive(),
            Stage::Looking => self.look_at_object(),
            Stage::Grasping => self.check_grasp(),
            Stage::Lifting => self.check_lift(),
            Stage::PlaceLooking => self.look_at_place(),
            Stage::Placing => self.released(),
            Stage::Retreating => self.finish_place(),
            Stage::Own { .. } | Stage::Done | Stage::Failed { .. } => {}
        }
    }

    /// Runs the head of the step queue; true when the queue is empty.
    fn run_queue(&mut self, dt: f64) -> bool {
        let m = self.manip.as_mut().unwrap();
        let Some(&step) = m.queue.front() else {
            return true;
        };
        if !m.started {
            m.started = true;
            m.held_s = 0.0;
            match step {
                Step::Arm(q) | Step::Via(q) | Step::Lower(q) => self.robot.set_arm_goal(q),
                Step::Grip(closed) => self.robot.set_gripper(closed),
            }
            return false;
        }
        // The joints lag their setpoints under load: a waypoint is passed when the joints are
        // near it, and a move is done when they have caught up (or after a while, if a load
        // keeps one off).
        let off = arm_error(
            &self.robot.arm_angles(&self.physics),
            &self.robot.arm_goal(),
        );
        let settled = self.robot.arm_settled();
        if matches!(step, Step::Lower(_)) && self.pads.lift_n < STANDS_SHARE * self.weight_n {
            self.robot.hold_arm();
            let m = self.manip.as_mut().unwrap();
            m.started = false;
            while matches!(m.queue.front(), Some(Step::Lower(_))) {
                m.queue.pop_front();
            }
            return false;
        }
        let m = self.manip.as_mut().unwrap();
        if settled || matches!(step, Step::Grip(_)) {
            m.held_s += dt;
        }
        let done = match step {
            Step::Via(_) => settled && off < VIA_TOLERANCE,
            Step::Arm(_) => (off < ARRIVED_TOLERANCE && m.held_s >= 0.2) || m.held_s >= SETTLE_S,
            Step::Grip(_) => m.held_s >= GRIP_S,
            Step::Lower(_) => m.held_s >= LOWER_S,
        };
        if done {
            m.queue.pop_front();
            m.started = false;
        }
        false
    }

    fn fail(&mut self, reason: &str) {
        self.autonomy.set_task(Task::Idle);
        if let Some(m) = self.manip.as_mut() {
            m.queue.clear();
            m.stage = Stage::Failed {
                reason: reason.to_string(),
            };
        }
    }

    fn set_stage(&mut self, stage: Stage, steps: &[Step]) {
        let m = self.manip.as_mut().unwrap();
        m.stage = stage;
        m.queue = steps.iter().copied().collect();
        m.started = false;
    }

    /// Where `target` (map frame, z above the floor) is from the base, by the robot's estimate.
    fn to_base(&self, target: [f64; 3]) -> [f32; 3] {
        let p = self
            .autonomy
            .estimate
            .inverse_transform_point(Vec3::new(target[0], target[1], 0.0));
        [p.x as f32, p.y as f32, (target[2] - BASE_Z as f64) as f32]
    }

    /// Back from over a table: across to above the base at height `z`, then up or down to carry.
    fn back(&self, z: f32) -> Vec<Step> {
        self.back_from(crate::arm::forward(&self.robot.arm_goal()).grasp, z)
    }

    /// [`Sim::back`] from grasp point `from`, where earlier steps leave the hand.
    fn back_from(&self, from: [f32; 3], z: f32) -> Vec<Step> {
        let mut steps = line(from, [BACK_X, 0.0, z], 0.0).unwrap_or_default();
        steps.extend(line([BACK_X, 0.0, z], CARRY_AT, 0.0).unwrap_or_default());
        steps.push(Step::Arm(carry()));
        steps
    }

    // --- Picking -------------------------------------------------------------------------

    fn search(&mut self) {
        let item = self.manip.as_ref().unwrap().item().unwrap();
        let now = self.time_s();
        if let Some(seen) = self.perception.memory[item] {
            if self.look_closer(item, seen, now) {
                return;
            }
            let m = self.manip.as_mut().unwrap();
            if now >= m.next_approach_s {
                m.next_approach_s = now + 1.0;
                if let Some(pose) = self.pick_pose(item, seen) {
                    let m = self.manip.as_mut().unwrap();
                    m.target = Some([seen.x_m, seen.y_m, seen.z_m]);
                    self.autonomy.set_task(Task::GoTo {
                        goal: pose,
                        face: true,
                    });
                    self.set_stage(Stage::Approaching, &[Step::Arm(carry())]);
                    return;
                }
            }
        }
        // Look over table tops with the hand camera while searching.
        let m = self.manip.as_mut().unwrap();
        if m.queue.is_empty() && self.robot.arm_goal() != SCAN {
            m.queue.push_back(Step::Arm(SCAN));
            m.started = false;
        }
        self.look_around(item, now);
    }

    /// Goes to look at something of unknown shape that has only been glimpsed, from afar or at the
    /// edge of an image: how high it is decides how it is taken. Whether it is on the way.
    fn look_closer(&mut self, item: usize, seen: Sighting, now: f64) -> bool {
        if self.perception.kinds[item].size_m.is_some() || seen.weight >= GLIMPSE_PIXELS {
            return false;
        }
        match self.manip.as_ref().unwrap().glimpsed_s {
            Some(until) => {
                let there = matches!(
                    self.autonomy.state,
                    NavState::Idle | NavState::Reached | NavState::Failed { .. }
                );
                now < until && !there
            }
            None => {
                self.manip.as_mut().unwrap().glimpsed_s = Some(now + GLIMPSE_S);
                let at = Vec3::new(seen.x_m, seen.y_m, 0.0);
                let Some(goal) = self.autonomy.approach(at, &GLIMPSE_RADII, |_| Some(0.0)) else {
                    return false;
                };
                self.autonomy.set_task(Task::GoTo { goal, face: true });
                true
            }
        }
    }

    /// Whether the hand camera is held up to search with.
    pub(crate) fn scanning(&self) -> bool {
        self.manip
            .as_ref()
            .is_some_and(|m| m.stage == Stage::Searching)
            && arm_error(&self.robot.arm_angles(&self.physics), &SCAN) < 0.05
    }

    /// A base pose to pick up `item` from, and with that whether from above or from the side.
    fn pick_pose(&mut self, item: usize, seen: Sighting) -> Option<Pose2d> {
        let [_, _, top] = self.heights(item, (seen.z_m - BASE_Z as f64) as f32);
        if self.perception.kinds[item].size_m.is_some() {
            return self.pick_approach(item, seen, top);
        }
        // From above if it can, but not again and again, nor by the neck of something tall.
        let tall = seen.z_m - self.support_m([seen.x_m, seen.y_m], seen.z_m) > TALL_M;
        let m = self.manip.as_ref().unwrap();
        let first = (tall != (m.misses % 3 == 2)) || m.long.is_some();
        // Standing as it usually does it may be higher than what was seen of it, and the hand would run
        // into it. From above where it cannot look over that only if there is no other way.
        let usual = self
            .usual_top(item, [seen.x_m, seen.y_m, seen.z_m])
            .max(top);
        let ways = [
            (first, usual, false),
            (!first, usual, false),
            (false, top, usual > top),
        ];
        ways.into_iter().find_map(|(level, top, low)| {
            let pose = if level {
                self.side_approach(item, seen)
            } else {
                self.pick_approach(item, seen, top)
            }?;
            let m = self.manip.as_mut().unwrap();
            (m.level, m.low) = (level, low);
            Some(pose)
        })
    }

    /// The height above the floor of what something at map point `at` with its top at `top_m`
    /// stands on, as far as the map has it.
    fn support_m(&self, at: [f64; 2], top_m: f64) -> f64 {
        (self.autonomy.surface_height(Vec3::new(at[0], at[1], 0.0)))
            .map(f64::from)
            .filter(|&z| z < top_m && z > 0.1)
            .unwrap_or(0.0)
    }

    /// A base pose to take something of unknown shape from the side; or, when there is none along its
    /// long side, one near enough to push it round.
    fn side_approach(&mut self, item: usize, seen: Sighting) -> Option<Pose2d> {
        let m = self.manip.as_ref().unwrap();
        let long = m.long;
        let push = long.is_some() && m.nudges < NUDGES;
        let along = self.side_approach_along(item, seen, long, false);
        along.or_else(|| {
            push.then(|| self.side_approach_along(item, seen, long, true))
                .flatten()
        })
    }

    /// The height map, with the surface around map point `at` as high as it was measured, and how far
    /// the arm may be into it: the map alone may have that too high.
    fn side_map(&self, at: [f64; 2]) -> (HeightMap, f32) {
        let mut map = self.autonomy.height_map();
        let Some(z) = self.manip.as_ref().unwrap().stands_on else {
            return (map, MAP_HIGH_M);
        };
        map.level(at, LEVEL_R_M, z, LEVEL_M);
        (map, 0.0)
    }

    /// A base pose to take `item` from the side along `long`, if that is known, else rather along what
    /// was seen to be its longer side. Or, to `push` it round, one from anywhere, but rather where the
    /// arm has a way to do that.
    fn side_approach_along(
        &mut self,
        item: usize,
        seen: Sighting,
        long: Option<f64>,
        push: bool,
    ) -> Option<Pose2d> {
        // It would still reach it so much further away.
        let margin = if push { NUDGE_REACH_M } else { REACH_MARGIN_M };
        let (long, turned) = if push { (None, long) } else { (long, None) };
        let at = [seen.x_m, seen.y_m];
        let support = self.support_m(at, seen.z_m);
        let z = (support - BASE_Z as f64) as f32 + side_height((seen.z_m - support) as f32);
        let (map, high) = self.side_map(at);
        let m = self.manip.as_ref().unwrap();
        let (avoid, sides) = (m.avoid.clone(), m.sides);
        let seen_long = match long {
            None => self.perception.longer(item),
            Some(_) => None,
        };
        let off = move |pose: Pose2d| {
            let [most, all] = SEEN_ALONG_RAD;
            seen_long.map_or(0.0, |long| {
                let turn = (sensors::wrap(2.0 * (pose.yaw_rad - long)) / 2.0).abs();
                SEEN_ALONG_COST_M * ((turn - most) / (all - most)).clamp(0.0, 1.0)
            })
        };
        let fits = move |pose: Pose2d| {
            if Manip::avoids(&avoid, pose) {
                return None;
            }
            if let Some(long) = long {
                let turn = sensors::wrap(2.0 * (pose.yaw_rad - long)) / 2.0;
                if turn.abs() > ALONG_RAD {
                    return None;
                }
            }
            let p = pose.inverse_transform_point(Vec3::new(at[0], at[1], 0.0));
            let to = [p.x as f32, p.y as f32];
            let takes = |clear_m| takes_level(to, z, margin, clear_m, &map, pose);
            // Rather a little further away than with the arm close to a table's edge.
            let cost = if takes(SIDE_CLEAR_M) {
                Some(0.0)
            } else if takes(0.0) {
                let on = 1.0 + (SIDE_FURTHER_M / p.x.hypot(p.y)) as f32;
                let still = takes_level(to.map(|v| v * on), z, 0.0, 0.0, &map, pose);
                Some(SIDE_TIGHT_COST_M + if still { 0.0 } else { SIDE_FURTHER_COST_M })
            } else {
                (high > 0.0 && takes(-high)).then_some(SIDE_HOPE_COST_M)
            };
            let pushes = |long: f64| {
                let (r, yaw) = from_turret(to);
                Push {
                    support: (support - BASE_Z as f64) as f32,
                    top: (seen.z_m - BASE_Z as f64) as f32,
                    ..Push::of(sides, r, yaw, (long - pose.yaw_rad) as f32)
                }
                .steps(polar(yaw, r - SIDE_LOOK_M, z + SIDE_LOOK_UP_M), &map, pose)
                .is_some()
            };
            cost.map(|cost| {
                let stuck = turned.is_some_and(|long| !pushes(long));
                cost + off(pose) + if stuck { NO_NUDGE_COST_M } else { 0.0 }
            })
        };
        self.autonomy
            .approach(Vec3::new(at[0], at[1], 0.0), &SIDE_RADII, fits)
    }

    /// The heights of the grasp point to grasp `item`, and to get ready for that above it, and the
    /// height of its top, when `z` is that of its sighting.
    fn heights(&self, item: usize, z: f32) -> [f32; 3] {
        match self.perception.kinds[item].size_m {
            Some(size) => [z + GRASP_ABOVE_CENTRE_M, z + PRE_GRASP_M, z + size / 2.0],
            None => [z - GRASP_BELOW_TOP_M, z + PRE_GRASP_ABOVE_TOP_M, z],
        }
    }

    /// A base pose to pick up `item`, last seen at `seen`, from above, near enough to look at it even
    /// if its top is at `top`, base frame.
    fn pick_approach(&mut self, item: usize, seen: Sighting, top: f32) -> Option<Pose2d> {
        let target = [seen.x_m, seen.y_m];
        let [grasp, ready, _] = self.heights(item, (seen.z_m - BASE_Z as f64) as f32);
        let map = self.autonomy.height_map();
        let m = self.manip.as_ref().unwrap();
        let avoid = m.avoid.clone();
        let look = top + m.look_clear_m();
        let margin = if m.long.is_some() {
            NEAR_REACH_MARGIN_M
        } else {
            REACH_MARGIN_M
        };
        let fits = move |pose: Pose2d| {
            if Manip::avoids(&avoid, pose) {
                return None;
            }
            let p = pose.inverse_transform_point(Vec3::new(target[0], target[1], 0.0));
            let (x, y) = (p.x as f32, p.y as f32);
            (reaches([x, y], &[ready, grasp], margin, Some((&map, pose)))
                && reaches([x, y], &[look], margin, Some((&map, pose)))
                && over([x, y, look], 0.0)
                    .is_some_and(|steps| steps_clear(&map, pose, &steps, ARM_CLEARANCE_M)))
            .then_some(0.0)
        };
        self.autonomy
            .approach(Vec3::new(target[0], target[1], 0.0), &RADII, fits)
    }

    /// Searches for something not seen yet: a turn on the spot first, then exploration of what
    /// is not mapped (the camera looks ahead as the base drives), then a visit to each larger
    /// patch of floor the camera has still not looked at.
    fn look_around(&mut self, item: usize, now: f64) {
        let state = self.autonomy.state.clone();
        let busy = !matches!(
            state,
            NavState::Idle | NavState::Reached | NavState::Explored | NavState::Failed { .. }
        );
        let m = self.manip.as_mut().unwrap();
        // On the way it may have seen what it was going to look at.
        let in_view =
            !m.viewing.is_empty() && self.autonomy.still_unviewed(&m.viewing) < STILL_UNVIEWED;
        // It takes a few images to tell what is there.
        let since = m.seen_since_s.get_or_insert(now);
        let seen = in_view && now - *since > TELL_S;
        if !in_view {
            m.seen_since_s = None;
        }
        let glances = self.autonomy.task == Task::Explore && now >= m.next_glance_s;
        if busy && glances {
            m.next_glance_s = now + GLANCE_S;
            self.go_to_view(item, false, GLANCE_M, GLANCE_WORTH);
            return;
        }
        let m = self.manip.as_mut().unwrap();
        match self.autonomy.task {
            Task::Turn { .. } | Task::Explore | Task::GoTo { .. } if busy && !seen => return,
            Task::Explore => m.explored = true,
            Task::GoTo { .. } => {
                let cells = std::mem::take(&mut m.viewing);
                self.autonomy.give_up_on(&cells);
            }
            _ => {}
        }
        // It knows where the thing is, but not how to get next to it: look at what is around it
        // from closer up, which sharpens the map there.
        if let Some(seen) = self.perception.memory[item] {
            if self.scout_around([seen.x_m, seen.y_m]) {
                return;
            }
            // Seen from all around, what did not work before may do now.
            let m = self.manip.as_mut().unwrap();
            if !m.avoid.is_empty() {
                m.avoid.clear();
                m.scouts = 0;
                m.next_approach_s = 0.0;
                return;
            }
        }
        // The hand camera sees the most: not before it is up.
        if self.manip.as_ref().unwrap().turns == 0 && !self.scanning() {
            self.autonomy.set_task(Task::Idle);
            return;
        }
        let m = self.manip.as_mut().unwrap();
        if m.turns < 3 {
            m.turns += 1;
            let yaw = self.autonomy.estimate.yaw_rad + std::f64::consts::TAU / 3.0;
            self.autonomy.set_task(Task::Turn {
                yaw: crate::sensors::wrap(yaw),
            });
            return;
        }
        if now < m.next_try_s {
            self.autonomy.set_task(Task::Idle);
            return;
        }
        m.next_try_s = now + 0.5;
        // The tops of tables close by first, then all over the place, then what it has not looked at yet.
        let explored = self.manip.as_ref().unwrap().explored;
        let (within, least) = if explored {
            (f64::INFINITY, 0.0)
        } else {
            (TOP_FIRST_M, GLANCE_WORTH)
        };
        if self.go_to_view(item, explored, within, least) {
            return;
        }
        if !self.manip.as_ref().unwrap().explored {
            self.autonomy.set_task(Task::Explore);
            return;
        }
        let name = self.perception.kinds[item].name.clone();
        if self.perception.memory[item].is_some() {
            self.fail(&format!("cannot get close enough to the {name}"));
        } else if !std::mem::replace(&mut self.manip.as_mut().unwrap().searched, true) {
            // It can have been behind something, or only just in view: once more around.
            self.autonomy.forget_views();
            self.manip.as_mut().unwrap().turns = 0;
        } else {
            self.fail(&format!("could not find the {name}"));
        }
    }

    /// Goes to where it sees the most of what it has not looked at yet ([`Autonomy::next_view`]), if
    /// there is any such place no further than `most_m`.
    fn go_to_view(&mut self, item: usize, floor: bool, most_m: f64, least: f64) -> bool {
        let checked = |at: &[f64; 2], all: &[[f64; 2]]| {
            (all.iter()).any(|c| (c[0] - at[0]).hypot(c[1] - at[1]) < CHECKED_M)
        };
        let mut hints = if floor {
            self.perception.maybe(item)
        } else {
            Vec::new()
        };
        let m = self.manip.as_ref().unwrap();
        hints.retain(|(at, _)| !checked(at, &m.checked));
        let Some((goal, cells, hinted)) = self.autonomy.next_view(floor, most_m, &hints, least)
        else {
            return false;
        };
        let m = self.manip.as_mut().unwrap();
        // To a hint it goes all the way.
        m.viewing = if hinted.is_empty() { cells } else { Vec::new() };
        m.checked.extend(hinted);
        self.autonomy.set_task(Task::GoTo { goal, face: true });
        true
    }

    /// How high the top of `item`, seen at map point `target`, is if it stands as it usually does, base
    /// frame.
    fn usual_top(&self, item: usize, target: [f64; 3]) -> f32 {
        let at = Vec3::new(target[0], target[1], 0.0);
        let Some(usual) = self.perception.kinds[item].model.poses.first() else {
            return f32::MIN;
        };
        // Where the map has it that much higher than its top was seen, that is the thing itself, unless
        // it is higher than such a thing can reach: then it lies under something.
        let seen = target[2] + f64::from(PART_SEEN_M);
        let most = target[2] + f64::from(usual.high[1]);
        match self.autonomy.surface_height(at) {
            Some(z) if (seen..most).contains(&f64::from(z)) => z - BASE_Z,
            _ => self.support_m([target[0], target[1]], seen) as f32 + usual.high[1] - BASE_Z,
        }
    }

    /// How high the top of `item`, seen at map point `target`, is at least, base frame. Seen lower than
    /// such a thing can be, only its foot was seen: then as high as it usually is.
    fn least_top(&self, item: usize, target: [f64; 3]) -> f32 {
        let support =
            self.support_m([target[0], target[1]], target[2] + f64::from(PART_SEEN_M)) as f32;
        let poses = &self.perception.kinds[item].model.poses;
        let lowest = poses.iter().map(|p| p.high[0]).fold(f32::MAX, f32::min);
        match poses.first() {
            Some(usual) if (target[2] as f32) < support + lowest - PART_SEEN_M => {
                support + usual.high[1] - BASE_Z
            }
            _ => f32::MIN,
        }
    }

    /// On the way to a thing of unknown shape, keeps to where it was last seen and to the highest its
    /// top was: the first sighting may have been of a part of it, and it can go out of view before
    /// the base is there.
    fn keep_target(&mut self) {
        let m = self.manip.as_ref().unwrap();
        let on_the_way = m.stage == Stage::Approaching && self.autonomy.state != NavState::Reached;
        let (true, Some(item), Some(target)) = (on_the_way, m.item(), m.target) else {
            return;
        };
        if self.perception.kinds[item].size_m.is_some() {
            return;
        }
        if let Some(seen) = self.perception.memory[item] {
            let top = seen.z_m.max(target[2]);
            self.manip.as_mut().unwrap().target = Some([seen.x_m, seen.y_m, top]);
        }
    }

    fn arrive(&mut self) {
        self.keep_target();
        let m = self.manip.as_ref().unwrap();
        // The map fills in on the way: an approach pose that turns out to be too close to
        // something is replaced, rather than let the planner stop somewhere near it.
        if !m.scouting && !matches!(self.autonomy.state, NavState::Reached) {
            let now = self.time_s();
            if now >= m.next_approach_s {
                self.manip.as_mut().unwrap().next_approach_s = now + 1.0;
                if let Task::GoTo { goal, .. } = self.autonomy.task {
                    if !self.autonomy.docks_at(goal) || !self.still_clear(goal) {
                        self.reapproach();
                        return;
                    }
                    let m = self.manip.as_ref().unwrap();
                    if m.stage == Stage::PlaceApproaching {
                        let (at, off) = (m.place_at, m.shift);
                        if let Some(plan) = self.better_place(off, false) {
                            self.go_to_place(at, plan);
                            return;
                        }
                    }
                }
            }
        }
        let m = self.manip.as_ref().unwrap();
        if m.scouting {
            let now = self.time_s();
            let done = matches!(
                self.autonomy.state,
                NavState::Idle | NavState::Reached | NavState::Failed { .. }
            ) && now >= m.scout_from_s;
            if now >= m.next_try_s || done {
                let place = m.place_at;
                self.manip.as_mut().unwrap().next_try_s = now + 1.0;
                self.begin_place_at(place);
                // On the way there: from when the floor around it is in view, look from there.
                let m = self.manip.as_ref().unwrap();
                if m.scouting
                    && m.scouts == 0
                    && now >= m.scout_from_s
                    && self.scout_from_here(place)
                {
                    return;
                }
                if done && self.manip.as_ref().unwrap().scouting && !self.scout_around(place) {
                    let m = self.manip.as_mut().unwrap();
                    m.rounds += 1;
                    if m.rounds >= PLACE_ROUNDS {
                        self.fail("no way to get next to that place");
                        return;
                    }
                    m.scouts = 0;
                    m.scout_from_s = now + PLACE_WAIT_S;
                    // What the cameras saw of them stays on the map otherwise.
                    self.autonomy.forget_far();
                    self.autonomy.set_task(Task::Idle);
                }
            }
            return;
        }
        match self.autonomy.state.clone() {
            NavState::Reached => {}
            NavState::Idle if m.stage == Stage::PlaceApproaching => {
                // Back from a place that did not work out: plan another approach.
                let at = m.place_at;
                self.begin_place_at(at);
                return;
            }
            NavState::Failed { reason } => {
                // Wedged or cut off for now: plan another approach, a few times.
                let goal = match self.autonomy.task {
                    Task::GoTo { goal, .. } => Some([goal.x_m, goal.y_m]),
                    _ => None,
                };
                let m = self.manip.as_mut().unwrap();
                m.avoid.extend(goal);
                if m.stage == Stage::PlaceApproaching {
                    m.attempts += 1;
                    if m.attempts >= ATTEMPTS {
                        self.fail(&reason);
                    } else {
                        let at = m.place_at;
                        self.autonomy.set_task(Task::Idle);
                        self.begin_place_at(at);
                    }
                } else {
                    self.retry(&reason);
                }
                return;
            }
            _ => return,
        }
        self.autonomy.set_task(Task::Idle);
        let m = self.manip.as_ref().unwrap();
        let placing = m.stage == Stage::PlaceApproaching;
        if placing {
            // As near the place asked for as the arm reaches from where the base stopped.
            let (at, height, on_floor) = (m.place_at, m.target.unwrap()[2], m.on_floor);
            let held = self.held_size();
            let pose = self.autonomy.estimate;
            let grid = self.autonomy.merged_grid().clone();
            let map = self.autonomy.height_map();
            if let Some(shift) = place_shift(pose, at, (height, on_floor), held, 0.0, &grid, &map) {
                let here = PlacePlan {
                    pose,
                    shift,
                    height,
                    on_floor,
                };
                let m = self.manip.as_mut().unwrap();
                m.target = Some(here.target(at));
                m.shift = shift;
            }
            let off = self.manip.as_ref().unwrap().shift;
            if let Some(plan) = self.better_place(off, true) {
                self.manip.as_mut().unwrap().moves += 1;
                self.go_to_place(at, plan);
                return;
            }
        }
        if !placing {
            // The latest sighting: closer up, the base camera saw it better than when the
            // approach was planned.
            let item = self.manip.as_ref().unwrap().item().unwrap();
            if let Some(seen) = self.perception.memory[item] {
                self.manip.as_mut().unwrap().target = Some([seen.x_m, seen.y_m, seen.z_m]);
            }
        }
        if !placing && self.manip.as_ref().unwrap().low {
            // By now the map may show another way.
            let item = self.manip.as_ref().unwrap().item().unwrap();
            let Some(seen) = self.perception.memory[item] else {
                self.retry("lost track of it");
                return;
            };
            let pose = self.pick_pose(item, seen);
            let m = self.manip.as_mut().unwrap();
            if let (Some(goal), false) = (pose, m.low) {
                self.autonomy.set_task(Task::GoTo { goal, face: true });
                return;
            }
            (m.level, m.low) = (false, true);
        }
        let m = self.manip.as_ref().unwrap();
        let target = m.target.unwrap();
        let at = self.to_base(target);
        if !placing && m.level {
            self.look_from_the_side(target);
            return;
        }
        let [look_z, lowest] = if placing {
            place_look_z(at[2], self.held_size())
        } else {
            let item = m.item().unwrap();
            let [_, _, top] = self.heights(item, at[2]);
            let least = top.max(self.least_top(item, target));
            // Until it has been measured it may be as high as it usually is.
            let most = least.max(self.usual_top(item, target));
            let known = if m.low { least } else { most };
            [most + LOOK_CLEAR_M, known + m.look_clear_m()]
        };
        let yaw = self.keep_roll([at[0], at[1]]);
        // As high as the arm reaches over there and keeps clear of what is under it all the way.
        let map = self.autonomy.height_map();
        let estimate = self.autonomy.estimate;
        let path = (0..=5)
            .map(|i| look_z - (look_z - lowest) * i as f32 / 5.0)
            .filter_map(|z| over([at[0], at[1], z], yaw))
            .find(|steps| steps_clear(&map, estimate, steps, 0.0));
        match path {
            Some(steps) => {
                let stage = if placing {
                    Stage::PlaceLooking
                } else {
                    Stage::Looking
                };
                self.set_stage(stage, &steps);
            }
            None => {
                // The base stopped short or the map moved: find another way up to it.
                if placing {
                    self.retry_place("the arm cannot reach it from here");
                } else {
                    self.avoid_here();
                    self.retry("the arm cannot reach it from here");
                }
            }
        }
    }

    /// Whether the arm still has room to take a thing from the side at `goal`, now that the map has
    /// more in it.
    fn still_clear(&self, goal: Pose2d) -> bool {
        let m = self.manip.as_ref().unwrap();
        let (Some(target), true) = (m.target, m.level && m.stage == Stage::Approaching) else {
            return true;
        };
        let p = goal.inverse_transform_point(Vec3::new(target[0], target[1], 0.0));
        let support = self.support_m([target[0], target[1]], target[2]);
        let z = (support - BASE_Z as f64) as f32 + side_height((target[2] - support) as f32);
        let (map, high) = self.side_map([target[0], target[1]]);
        takes_level(
            [p.x as f32, p.y as f32],
            z,
            0.0,
            -SIDE_ALLOW_M - high,
            &map,
            goal,
        )
    }

    /// Plans the approach again from here.
    fn reapproach(&mut self) {
        let m = self.manip.as_ref().unwrap();
        if m.stage == Stage::PlaceApproaching {
            let at = m.place_at;
            self.begin_place_at(at);
            return;
        }
        let item = m.item().unwrap();
        let Some(seen) = self.perception.memory[item] else {
            self.retry("lost track of it");
            return;
        };
        match self.pick_pose(item, seen) {
            Some(pose) => {
                self.manip.as_mut().unwrap().target = Some([seen.x_m, seen.y_m, seen.z_m]);
                self.autonomy.set_task(Task::GoTo {
                    goal: pose,
                    face: true,
                });
            }
            None => self.retry("no way to get next to it"),
        }
    }

    /// A cube yaw for [`top_down`] that keeps the wrist roll as it is now, so a held cube does
    /// not turn in the hand.
    pub(crate) fn keep_roll(&self, at: [f32; 2]) -> f32 {
        let roll = self.robot.arm_goal()[4];
        let turret = (at[1] - TURRET_AT[1]).atan2(at[0] - TURRET_AT[0]);
        turret + std::f32::consts::FRAC_PI_2 - roll
    }

    fn wrist_image(&mut self) -> Depth {
        let mut image = sensors::wrist(&self.physics, &self.robot, &self.lamps, &mut self.noise);
        self.look(&mut image);
        self.wrist = Some(image.clone());
        image
    }

    fn look_at_object(&mut self) {
        let item = self.manip.as_ref().unwrap().item().unwrap();
        let kind = self.perception.kinds[item].clone();
        let image = self.wrist_image();
        let Some(size) = kind.size_m else {
            if self.manip.as_ref().unwrap().level {
                self.take_from_the_side(item, &image);
            } else {
                self.look_at_thing(item, &image);
            }
            return;
        };
        self.squeeze_fully();
        let Some(face) = top_face(&image, label(item), size) else {
            // Not where the map said: forget it and look for it again.
            self.perception.forget(item);
            self.retry("lost sight of it");
            return;
        };
        let c = face.centre;
        // The hand camera's close look is the best there is: approach again from it if need be.
        let at = self
            .autonomy
            .estimate
            .transform_point(Vec3::new(c[0] as f64, c[1] as f64, 0.0));
        let now = self.time_s();
        self.perception
            .put(item, at.x, at.y, (c[2] + BASE_Z) as f64, now);
        let from = crate::arm::forward(&self.robot.arm_goal()).grasp;
        let pre_at = [c[0], c[1], c[2] + PRE_GRASP_M];
        let grasp_at = [c[0], c[1], c[2] + GRASP_ABOVE_CENTRE_M];
        let (Some(to_pre), Some(down)) = (
            line(from, pre_at, face.yaw),
            line(pre_at, grasp_at, face.yaw),
        ) else {
            self.retry("out of the arm's reach");
            return;
        };
        self.manip.as_mut().unwrap().face = Some(face);
        let mut steps = vec![Step::Grip(false)];
        steps.extend(to_pre);
        steps.extend(down);
        steps.push(Step::Grip(true));
        self.set_stage(Stage::Grasping, &steps);
    }

    /// The hand camera does not see a thing where it should be: the first time it looks from
    /// elsewhere, then it searches anew.
    fn lose(&mut self, item: usize) {
        let m = self.manip.as_mut().unwrap();
        if std::mem::replace(&mut m.lost, true) {
            self.perception.forget(item);
        }
        self.avoid_here();
        self.retry("lost sight of it");
    }

    /// Measures a thing it has no model of, and grasps it the best way that did not fail yet.
    fn look_at_thing(&mut self, item: usize, image: &Depth) {
        let m = self.manip.as_ref().unwrap();
        let misses = m.misses;
        let near = self.to_base(m.target.unwrap());
        let Some(shape) = grasp::measure(image, [near[0], near[1]]) else {
            self.lose(item);
            return;
        };
        let [x, y] = shape.centre.map(f64::from);
        let at = (self.autonomy.estimate).transform_point(Vec3::new(x, y, 0.0));
        let now = self.time_s();
        self.perception
            .put(item, at.x, at.y, (shape.top + BASE_Z) as f64, now);
        let ways = shape.grasps(image);
        if ways.is_empty() {
            self.avoid_here();
            self.retry("no way for the fingers to take it");
            return;
        }
        let from = crate::arm::forward(&self.robot.arm_goal()).grasp;
        let ready = shape.top + PRE_GRASP_ABOVE_TOP_M;
        // After a miss it begins with the next way.
        let chosen = (0..ways.len())
            .map(|i| ways[(misses + i) % ways.len()])
            .find_map(|way| {
                let above = [way.at[0], way.at[1], ready];
                let mut steps = line_closing(from, above, way.closing)?;
                steps.extend(line_closing(above, way.at, way.closing)?);
                Some((way, steps))
            });
        let Some((way, down)) = chosen else {
            self.retry("out of the arm's reach");
            return;
        };
        let m = self.manip.as_mut().unwrap();
        m.way = Some(Way::Above(way));
        m.below = way.at[2] - shape.support;
        let mut steps = vec![Step::Grip(false)];
        steps.extend(down);
        steps.push(Step::Grip(true));
        self.feel = Some(Feel::default());
        self.set_stage(Stage::Grasping, &steps);
    }

    /// Holds the hand level before a thing at map point `target`, to look at it.
    fn look_from_the_side(&mut self, target: [f64; 3]) {
        let at = self.to_base(target);
        let support = self.support_m([target[0], target[1]], target[2]);
        let z = (support - BASE_Z as f64) as f32 + side_height((target[2] - support) as f32);
        let (r, yaw) = from_turret([at[0], at[1]]);
        // The map may have filled in since this place was chosen.
        let (map, high) = self.side_map([target[0], target[1]]);
        let clear = takes_level(
            [at[0], at[1]],
            z,
            0.0,
            -SIDE_ALLOW_M - high,
            &map,
            self.autonomy.estimate,
        );
        match swing_out(yaw, r - SIDE_LOOK_M, z + SIDE_LOOK_UP_M).filter(|_| clear) {
            Some(steps) => self.set_stage(Stage::Looking, &steps),
            None => {
                self.avoid_here();
                self.retry("the arm cannot reach it from here");
            }
        }
    }

    /// Measures what stands before the level hand, and takes it between the fingers.
    fn take_from_the_side(&mut self, item: usize, image: &Depth) {
        let target = self.manip.as_ref().unwrap().target.unwrap();
        let near = self.to_base(target);
        let support = self.support_m([target[0], target[1]], target[2]);
        let from = crate::arm::forward(&self.robot.arm_goal()).grasp;
        let (_, toward) = from_turret([from[0], from[1]]);
        let floor = support as f32 - BASE_Z;
        let eye = [TURRET_AT[0], TURRET_AT[1]];
        let up = from[2] - SIDE_LOOK_UP_M - floor;
        let Some(front) = grasp::measure_front(image, [near[0], near[1]], floor, eye, toward, up)
        else {
            self.lose(item);
            return;
        };
        self.manip.as_mut().unwrap().stands_on = Some(front.support + BASE_Z);
        if !front.fits() {
            // Along its long side it is narrower.
            let yaw = self.autonomy.estimate.yaw_rad;
            let m = self.manip.as_mut().unwrap();
            m.long = front.long.map(|a| yaw + a as f64);
            m.sides = front.sides;
            self.perception
                .measured(item, target[2].max((front.top + BASE_Z) as f64));
            self.avoid_here();
            if self.nudge(item, &front, toward, from) {
                return;
            }
            self.retry("too wide for the fingers from here");
            return;
        }
        let r = front.reach().hypot(front.left);
        let yaw = toward + front.left.atan2(front.reach());
        let z = front.support + side_height(front.top - front.support);
        let at = polar(yaw, r, z);
        let ready = polar(yaw, r - SIDE_LOOK_M, z);
        let seen =
            (self.autonomy.estimate).transform_point(Vec3::new(at[0] as f64, at[1] as f64, 0.0));
        let now = self.time_s();
        // Its top may be out of view this near.
        let top = target[2].max((front.top + BASE_Z) as f64);
        self.perception.put(item, seen.x, seen.y, top, now);
        let (Some(aim), Some(out)) = (line_out(from, ready), line_out(ready, at)) else {
            self.avoid_here();
            self.retry("out of the arm's reach");
            return;
        };
        // It may be further away than it was thought to be.
        let (map, _) = self.side_map([target[0], target[1]]);
        if !steps_clear(&map, self.autonomy.estimate, &out, -SIDE_ALLOW_M) {
            self.avoid_here();
            self.retry("the arm cannot reach it from here");
            return;
        }
        let m = self.manip.as_mut().unwrap();
        m.way = Some(Way::Side(at));
        m.below = z - front.support;
        let mut steps = vec![Step::Grip(false)];
        steps.extend(aim);
        steps.extend(out);
        steps.push(Step::Grip(true));
        self.feel = Some(Feel::default());
        self.set_stage(Stage::Grasping, &steps);
    }

    /// Pushes the far end of a thing with a long side on, so that it turns that side towards the
    /// robot, and looks again: when the base cannot get to where that side points. Whether it does.
    fn nudge(&mut self, item: usize, front: &Front, toward: f32, from: [f32; 3]) -> bool {
        let Some(long) = front.long else {
            return false;
        };
        let m = self.manip.as_ref().unwrap();
        if m.nudges >= NUDGES {
            return false;
        }
        let (seen, along, early, target) = (
            self.perception.memory[item],
            m.long,
            m.attempts < NUDGE_AFTER,
            m.target.unwrap(),
        );
        let goes_round = seen.is_some_and(|s| {
            let pose = self.side_approach_along(item, s, along, false);
            pose.is_some()
        });
        let side = far_side(long, toward);
        let off = (sensors::wrap(2.0 * (long - toward) as f64) / 2.0).abs();
        let push = Push {
            toward,
            side,
            off: off as f32,
            end: front.ends[usize::from(side > 0.0)],
            support: front.support,
            top: front.top,
        };
        // As when this place was chosen.
        let (map, _) = self.side_map([target[0], target[1]]);
        let Some((on, steps)) = push.steps(from, &map, self.autonomy.estimate) else {
            return false;
        };
        let does = off.to_degrees() < NUDGE_DOES_DEG[0] + NUDGE_DOES_DEG[1] * on as f64;
        if early && goes_round && !does {
            return false;
        }
        let m = self.manip.as_mut().unwrap();
        m.nudges += 1;
        // It gets on by pushing: the look before it was no failed attempt.
        m.attempts = m.attempts.saturating_sub(1).min(ATTEMPTS - NUDGE_LEAVES);
        m.long = None;
        m.avoid.pop();
        self.perception.turned(item);
        let mut all = vec![Step::Grip(false)];
        all.extend(steps);
        self.set_stage(Stage::Looking, &all);
        true
    }

    /// Takes a thing held from the side up and back, and turns the hand down with it to carry.
    fn lift_level(&mut self, at: [f32; 3]) {
        let (r, yaw) = from_turret([at[0], at[1]]);
        let up = at[2] + TRY_LIFT_M;
        let mut steps = line_out(at, polar(yaw, r, up)).unwrap_or_default();
        steps.extend(self.fold(yaw, r, up));
        self.set_stage(Stage::Lifting, &steps);
    }

    /// From the hand level at (`yaw`, `r`, `z`) straight back, and down to carry.
    fn fold(&self, yaw: f32, r: f32, z: f32) -> Vec<Step> {
        let (near, high) = (r.min(FOLD_R), z.max(FOLD_Z));
        let mut steps = line_out(polar(yaw, r, z), polar(yaw, near, high)).unwrap_or_default();
        steps.extend(swing_in(yaw, near, high).unwrap_or_default());
        steps.push(Step::Arm(carry()));
        steps
    }

    /// Puts what is held from the side down at base point `at` on the surface at height `surface`,
    /// by feel: with the hand level, its camera sees nothing past it.
    fn put_level(&mut self, at: [f32; 2], surface: f32) {
        let (r, yaw) = from_turret(at);
        let above = surface + self.held_size().lowest + PUT_FROM_M;
        let lower = ((PUT_FROM_M + PUT_PAST_M) / PUT_STEP_M) as usize;
        let place =
            self.autonomy
                .estimate
                .transform_point(Vec3::new(at[0] as f64, at[1] as f64, 0.0));
        let steps = swing_out(yaw, r, above).and_then(|mut steps| {
            for i in 1..=lower {
                let z = above - i as f32 * PUT_STEP_M;
                steps.push(Step::Lower(hand_out(polar(yaw, r, z), 0.0)?));
            }
            steps.push(Step::Grip(false));
            Some(steps)
        });
        let Some(steps) = steps else {
            self.retry_place("the arm cannot reach it from here");
            return;
        };
        self.weight_n = self.pads.lift_n;
        let m = self.manip.as_mut().unwrap();
        m.target = Some([place.x, place.y, (surface + BASE_Z) as f64]);
        let mut all = self.back(crate::arm::forward(&self.robot.arm_goal()).grasp[2]);
        all.extend(steps);
        self.set_stage(Stage::Placing, &all);
    }

    /// Does not come back to where the base stands now for this job.
    fn avoid_here(&mut self) {
        let e = self.autonomy.estimate;
        self.manip.as_mut().unwrap().avoid.push([e.x_m, e.y_m]);
    }

    /// Folds the arm and approaches the place from somewhere else, up to [`ATTEMPTS`] times.
    fn retry_place(&mut self, reason: &str) {
        self.avoid_here();
        let m = self.manip.as_mut().unwrap();
        m.attempts += 1;
        m.why = reason.to_string();
        if m.attempts >= ATTEMPTS {
            self.fail(reason);
            return;
        }
        let steps = self.back(crate::arm::forward(&self.robot.arm_goal()).grasp[2]);
        self.autonomy.set_task(Task::Idle);
        self.set_stage(Stage::PlaceApproaching, &steps);
    }

    /// Starts over from the search, up to [`ATTEMPTS`] times.
    fn retry(&mut self, reason: &str) {
        let m = self.manip.as_mut().unwrap();
        m.attempts += 1;
        m.why = reason.to_string();
        if m.attempts >= ATTEMPTS {
            self.fail(reason);
            return;
        }
        let z = self.robot_grasp_z();
        let mut steps = vec![Step::Grip(false)];
        steps.extend(self.back_home(z));
        self.autonomy.set_task(Task::Idle);
        self.set_stage(Stage::Searching, &steps);
    }

    /// Back to carry from wherever the hand is, held level or down.
    fn back_home(&self, z: f32) -> Vec<Step> {
        let q = self.robot.arm_goal();
        if q[1] + q[2] + q[3] > std::f32::consts::FRAC_PI_4 {
            return self.back(z);
        }
        let at = crate::arm::forward(&q).grasp;
        let (r, yaw) = from_turret([at[0], at[1]]);
        self.fold(yaw, r, at[2])
    }

    /// The grasp point's height in the base frame, from the arm's joints.
    fn robot_grasp_z(&self) -> f32 {
        crate::arm::forward(&self.robot.arm_angles(&self.physics)).grasp[2]
    }

    fn holding(&self) -> bool {
        let gap = self.robot.gripper_gap(&self.physics);
        let held = if self.feel.is_some() {
            gap > EMPTY_GAP_M
        } else {
            gap > HELD_GAP[0] && gap < HELD_GAP[1]
        };
        self.robot.gripper_closed() && held
    }

    /// Takes a thing a little way up, by which the pads feel its weight, and then to carry.
    fn lift_thing(&mut self, way: Grasp) {
        let [x, y, z] = way.at;
        let ready = z + GRASP_BELOW_TOP_M + PRE_GRASP_ABOVE_TOP_M;
        let try_at = [x, y, z + TRY_LIFT_M];
        let mut steps = line_closing(way.at, try_at, way.closing).unwrap_or_default();
        steps.extend(line_closing(try_at, [x, y, ready], way.closing).unwrap_or_default());
        // On up to carry in one line, the hand unturned: a long thing turned or drawn in down
        // there would hit the base.
        let roll = closing_along(way.at, way.closing).map_or(0.0, |q| q[4]);
        let unturned = |p| {
            let mut q = top_down(p, 0.0)?;
            q[4] = roll;
            Some(q)
        };
        steps.extend(line_by([x, y, ready], CARRY_AT, unturned).unwrap_or_default());
        steps.push(Step::Arm(carry()));
        self.set_stage(Stage::Lifting, &steps);
    }

    fn check_grasp(&mut self) {
        if let Some(way) = self.manip.as_ref().unwrap().way {
            if self.holding() {
                match way {
                    Way::Above(grasp) => self.lift_thing(grasp),
                    Way::Side(at) => self.lift_level(at),
                }
            } else {
                self.manip.as_mut().unwrap().misses += 1;
                self.retry("the grasp missed");
            }
            return;
        }
        let face = self.manip.as_ref().unwrap().face.unwrap();
        if !self.holding() {
            self.retry("the grasp missed");
            return;
        }
        let c = face.centre;
        let lift_z = c[2] + PRE_GRASP_M;
        let from = crate::arm::forward(&self.robot.arm_goal()).grasp;
        let mut steps = line(from, [c[0], c[1], lift_z], face.yaw).unwrap_or_default();
        steps.extend(self.back_from([c[0], c[1], lift_z], lift_z));
        self.set_stage(Stage::Lifting, &steps);
    }

    fn check_lift(&mut self) {
        if !self.holding() {
            self.manip.as_mut().unwrap().misses += 1;
            self.retry("it slipped out of the hand");
            return;
        }
        let m = self.manip.as_ref().unwrap();
        let item = m.item().unwrap();
        self.perception.take(item);
        self.perception.held_below_m = m.below;
        self.perception.held_level = matches!(m.way, Some(Way::Side(_)));
        self.perception.forget(item);
        match m.job {
            Job::Fetch { at, .. } => {
                let m = self.manip.as_mut().unwrap();
                m.attempts = 0;
                m.avoid.clear();
                self.begin_place_at(at);
            }
            _ => {
                self.set_stage(Stage::Done, &[]);
            }
        }
    }

    /// The held object fell on the way: look for it again and pick it up, if the job was to
    /// fetch it.
    fn dropped(&mut self) {
        let k = self.perception.held.take().unwrap();
        self.perception.forget(k);
        let m = self.manip.as_mut().unwrap();
        m.attempts += 1;
        if !matches!(m.job, Job::Fetch { .. }) || m.attempts >= ATTEMPTS {
            self.fail("it fell out of the hand");
            return;
        }
        m.turns = 0;
        m.scouts = 0;
        m.avoid.clear();
        m.explored = false;
        m.searched = false;
        m.scouting = false;
        self.autonomy.set_task(Task::Idle);
        self.set_stage(Stage::Searching, &[Step::Grip(false), Step::Arm(carry())]);
    }

    // --- Placing -------------------------------------------------------------------------

    fn begin_place(&mut self) {
        let at = self.manip.as_ref().unwrap().place().unwrap();
        self.begin_place_at(at);
    }

    fn begin_place_at(&mut self, at: [f64; 2]) {
        if self.perception.held.is_none() {
            self.fail("nothing in the hand");
            return;
        }
        match self.plan_place(at) {
            Some(plan) => self.go_to_place(at, plan),
            None => {
                // Not mapped well enough yet: head that way, and try again as the map fills in.
                let now = self.time_s();
                let m = self.manip.as_mut().unwrap();
                if m.scouting {
                    return;
                }
                m.scouting = true;
                m.scouts = 0;
                m.place_at = at;
                m.next_try_s = now + 1.0;
                self.set_stage(Stage::PlaceApproaching, &[Step::Arm(carry())]);
                // Close by, look at it from around it. The place itself may be on a table, and the
                // navigation would search the whole building for a way onto that.
                if !self.scout_from_here(at) {
                    self.autonomy.set_task(Task::GoTo {
                        goal: Pose2d::new(at[0], at[1], 0.0),
                        face: false,
                    });
                }
            }
        }
    }

    /// The best approach to put what is held down at map point `at`, as the map is now.
    fn plan_place(&mut self, at: [f64; 2]) -> Option<PlacePlan> {
        let held = self.held_size();
        let grid = self.autonomy.merged_grid().clone();
        let map = self.autonomy.height_map();
        let looked_m = self.manip.as_ref().unwrap().looked_m;
        let on_floor = match looked_m {
            Some(z) => z < 0.05,
            None => {
                grid.world_to_grid(Vec3::new(at[0], at[1], 0.0))
                    .is_some_and(|c| grid.is_free(c))
                    // The LiDAR sees the floor under a table.
                    && map.max_near(at[0], at[1], 0.08) == 0.0
            }
        };
        // Furniture no camera has seen anything of yet may be behind a wall, or too high.
        let height = if on_floor {
            0.0
        } else if let Some(z) = looked_m {
            z
        } else {
            self.autonomy.surface_height(Vec3::new(at[0], at[1], 0.0))? as f64
        };
        let avoid = self.manip.as_ref().unwrap().avoid.clone();
        let shift = |pose: Pose2d| {
            let surface = (height, on_floor);
            place_shift(pose, at, surface, held, REACH_MARGIN_M, &grid, &map)
        };
        let fits = |pose: Pose2d| {
            (!Manip::avoids(&avoid, pose))
                .then(|| shift(pose))
                .flatten()
                .map(|shift| PLACE_SHIFT_COST * shift as f64)
        };
        let pose = self
            .autonomy
            .approach(Vec3::new(at[0], at[1], 0.0), &PLACE_RADII, fits)?;
        Some(PlacePlan {
            pose,
            shift: shift(pose).unwrap_or(0.0),
            height,
            on_floor,
        })
    }

    /// Drives to the approach of `plan`, to put what is held down at `at` or as near it as the
    /// arm reaches from there.
    fn go_to_place(&mut self, at: [f64; 2], plan: PlacePlan) {
        let m = self.manip.as_mut().unwrap();
        m.target = Some(plan.target(at));
        m.on_floor = plan.on_floor;
        m.shift = plan.shift;
        m.place_at = at;
        m.scouting = false;
        self.autonomy.set_task(Task::GoTo {
            goal: plan.pose,
            face: true,
        });
        self.set_stage(Stage::PlaceApproaching, &[Step::Arm(carry())]);
    }

    /// An approach that gets the cube nearer to its place than `off`, by enough to be worth
    /// going there. The map fills in on the way and up close. `there`: the base stands at its
    /// approach, and `off` has no margin for stopping short any more.
    fn better_place(&mut self, off: f32, there: bool) -> Option<PlacePlan> {
        let m = self.manip.as_ref().unwrap();
        if off <= NEAR_ENOUGH_M || m.moves >= MAX_MOVES {
            return None;
        }
        let at = m.place_at;
        let margin = if there { REACH_MARGIN_M } else { 0.0 };
        self.plan_place(at)
            .filter(|plan| plan.shift - margin + NEARER_M <= off)
    }

    /// [`Sim::scout_around`], if the robot is close by and the floor around the place is on the
    /// map; else it starts anew the next time.
    fn scout_from_here(&mut self, at: [f64; 2]) -> bool {
        let e = self.autonomy.estimate;
        if (e.x_m - at[0]).hypot(e.y_m - at[1]) > SCOUT_FROM_M {
            return false;
        }
        let found = self.scout_around(at);
        if !found {
            self.manip.as_mut().unwrap().scouts = 0;
        }
        found
    }

    /// What is held, for putting it down.
    fn held_size(&self) -> Held {
        let size = (self.perception.held).and_then(|k| self.perception.kinds[k].size_m);
        match (self.perception.held, size) {
            (Some(_), None) => Held {
                lowest: self.perception.held_below_m + PUT_CLEAR_M,
                room: if self.perception.held_level {
                    // It lies across below the hand until that is turned up.
                    MAX_GAP_M / 2.0
                } else {
                    self.perception.held_below_m + PUT_CLEAR_M
                },
                level: self.perception.held_level,
            },
            (_, size) => {
                let size = size.unwrap_or(0.05);
                Held {
                    lowest: size / 2.0 + 0.012,
                    room: size,
                    level: false,
                }
            }
        }
    }

    /// Goes to look at the place from the next viewpoint around it that the base fits at,
    /// facing it; false once all have been tried.
    fn scout_around(&mut self, at: [f64; 2]) -> bool {
        let e = self.autonomy.estimate;
        let start = (e.y_m - at[1]).atan2(e.x_m - at[0]);
        loop {
            let m = self.manip.as_mut().unwrap();
            if m.scouts >= SCOUT_VIEWS * 2 {
                return false;
            }
            let k = m.scouts;
            m.scouts += 1;
            // Alternating either way round from the side the robot is on, near ring first.
            let step = (k % SCOUT_VIEWS).div_ceil(2);
            let sign = if k.is_multiple_of(2) { 1.0 } else { -1.0 };
            let r = if k < SCOUT_VIEWS { 1.0 } else { 1.4 };
            let a = start + sign * step as f64 * std::f64::consts::TAU / SCOUT_VIEWS as f64;
            let (x, y) = (at[0] + r * a.cos(), at[1] + r * a.sin());
            if !self.autonomy.fits_at(Vec3::new(x, y, 0.0)) {
                continue;
            }
            self.autonomy.set_task(Task::GoTo {
                goal: Pose2d::new(x, y, (at[1] - y).atan2(at[0] - x)),
                face: true,
            });
            return true;
        }
    }

    fn look_at_place(&mut self) {
        let m = self.manip.as_ref().unwrap();
        let target = m.target.unwrap();
        let wanted = self.to_base([m.place_at[0], m.place_at[1], 0.0]);
        let on_floor = m.on_floor;
        let at = self.to_base(target);
        let k = self.perception.held.unwrap();
        let kind = self.perception.kinds[k].clone();
        let held = self.held_size();
        let mut image = self.wrist_image();
        // What the hand holds is not the surface.
        for (hit, c) in image.hit.iter_mut().zip(&image.labels) {
            if *c == HELD {
                *hit = false;
            }
        }
        // Along the line out from the base through the planned spot, the place nearest the one
        // asked for where the hand camera sees a flat surface all around (a table's edge is
        // where the map put it only to within a few centimetres), of the kind asked for.
        let floor = -BASE_Z;
        // Floor or furniture: as the hand camera sees the place asked for, or else the planned
        // spot, which the plan kept on the same kind of surface (the map has the floor under a
        // high table where the LiDAR sees beneath it).
        let on_floor = surface_z(&image, wanted[0], wanted[1], 0.05)
            .or_else(|| surface_z(&image, at[0], at[1], 0.05))
            .map_or(on_floor, |z| z < floor + 0.05);
        let d = at[0].hypot(at[1]).max(1e-6);
        let dir = [at[0] / d, at[1] / d];
        let yaw = self.keep_roll([at[0], at[1]]);
        let from = crate::arm::forward(&self.robot.arm_goal()).grasp;
        let map = self.autonomy.height_map();
        let base = self.autonomy.estimate;
        let mut best: Option<(f32, f32, Vec<Step>, [f32; 2])> = None;
        for i in -6..=8 {
            let p = [
                at[0] + 0.02 * i as f32 * dir[0],
                at[1] + 0.02 * i as f32 * dir[1],
            ];
            let mut level = flat_surface(&image, p, PLACE_ROOM_M as f32);
            if level.is_none() && kind.size_m.is_none() {
                // It hides what is right below it: then what shows around it counts, or else what
                // the base's camera saw on the way here.
                level = flat_surface(&image, p, PLACE_AROUND_M)
                    .or_else(|| self.known_surface(p, on_floor, held.level, &map));
            }
            let Some(level) = level.filter(|_| !self.taken(p)) else {
                continue;
            };
            let right_kind = if on_floor {
                level < floor + 0.05
            } else {
                level > floor + 0.1
            };
            if !right_kind {
                continue;
            }
            let score = (p[0] - wanted[0]).hypot(p[1] - wanted[1]);
            if best.as_ref().is_some_and(|b| b.0 <= score) {
                continue;
            }
            let down = [p[0], p[1], level + held.lowest];
            let way = if held.level {
                puts_level(p, down[2], 0.0, &map, base).then(Vec::new)
            } else {
                line(from, down, yaw).filter(|s| steps_clear(&map, base, s, 0.0))
            };
            if let Some(steps) = way {
                best = Some((score, level, steps, p));
            }
        }
        let Some((off, surface, mut steps, p)) = best else {
            self.retry_place("no clear spot there to put it down");
            return;
        };
        // Put down here it would be well short of its place: is there a better side, now that
        // the place has been seen from close by?
        self.manip.as_mut().unwrap().looked_m = Some((surface + BASE_Z) as f64);
        self.avoid_here();
        if self.better_place(off, true).is_some() {
            self.manip.as_mut().unwrap().moves += 1;
            let steps = self.back(from[2]);
            self.set_stage(Stage::PlaceApproaching, &steps);
            return;
        }
        // Remember where it goes, in the map frame.
        let q = self
            .autonomy
            .estimate
            .transform_point(Vec3::new(p[0] as f64, p[1] as f64, 0.0));
        let m = self.manip.as_mut().unwrap();
        m.surface = surface;
        if held.level {
            self.put_level(p, surface);
            return;
        }
        m.target = Some([q.x, q.y, target[2]]);
        steps.push(Step::Grip(false));
        self.set_stage(Stage::Placing, &steps);
    }

    /// Whether something the robot remembers lies at base point `p`.
    fn taken(&self, p: [f32; 2]) -> bool {
        let q = (self.autonomy.estimate).transform_point(Vec3::new(p[0] as f64, p[1] as f64, 0.0));
        (self.perception.memory.iter().flatten())
            .any(|s| (s.x_m - q.x).hypot(s.y_m - q.y) < TAKEN_M)
    }

    /// The height of the surface at base point `p` by the map, base frame, where that will do: the
    /// floor, with nothing standing on it, or furniture for what is put down by feel.
    fn known_surface(
        &self,
        p: [f32; 2],
        floor: bool,
        by_feel: bool,
        map: &HeightMap,
    ) -> Option<f32> {
        let q = (self.autonomy.estimate).transform_point(Vec3::new(p[0] as f64, p[1] as f64, 0.0));
        if floor {
            return (map.max_near(q.x, q.y, PLACE_ROOM_M) == 0.0).then_some(-BASE_Z);
        }
        let z = by_feel.then(|| self.autonomy.surface_height(q)).flatten()?;
        Some(z - BASE_Z)
    }

    fn released(&mut self) {
        let m = self.manip.as_ref().unwrap();
        let target = m.target.unwrap();
        let surface = m.surface;
        let at = self.to_base(target);
        let k = self.perception.held.take().unwrap();
        // Where its sighting would be (see [`Sighting`]), and its top, above the surface.
        let (seen, top) = match self.perception.kinds[k].size_m {
            Some(size) => (size / 2.0, size),
            None => {
                let top = self.perception.held_below_m + GRASP_BELOW_TOP_M;
                (top, top)
            }
        };
        let time_s = self.time_s();
        self.perception.put(
            k,
            target[0],
            target[1],
            (surface + BASE_Z + seen) as f64,
            time_s,
        );
        if self.perception.held_level {
            let at = crate::arm::forward(&self.robot.arm_goal()).grasp;
            let (r, yaw) = from_turret([at[0], at[1]]);
            let steps = self.fold(yaw, r, at[2]);
            self.set_stage(Stage::Retreating, &steps);
            return;
        }
        let up_z = surface + top + LOOK_CLEAR_M;
        let yaw = self.keep_roll([at[0], at[1]]);
        let from = crate::arm::forward(&self.robot.arm_goal()).grasp;
        let mut steps = line(from, [at[0], at[1], up_z], yaw).unwrap_or_default();
        steps.extend(self.back_from([at[0], at[1], up_z], up_z));
        self.set_stage(Stage::Retreating, &steps);
    }

    fn finish_place(&mut self) {
        self.set_stage(Stage::Done, &[]);
    }
}

/// Whether the arm puts something held from the side down at base point `p`, the grasp point at
/// height `z` then, clear of what the map has.
fn puts_level(p: [f32; 2], z: f32, margin: f32, map: &HeightMap, pose: Pose2d) -> bool {
    let (r, yaw) = from_turret(p);
    let above = z + PUT_FROM_M;
    let Some(out) = swing_out(yaw, r, above) else {
        return false;
    };
    let ends = [
        polar(yaw, r + margin, above),
        polar(yaw, r + margin, z - PUT_PAST_M),
        polar(yaw, r, z - PUT_PAST_M),
    ];
    ends.iter().all(|&at| hand_out(at, 0.0).is_some()) && steps_clear(map, pose, &out, 0.0)
}

/// To the left (1) or to the right (-1) of the way the hand points is the far end of a thing whose
/// long side points along `long`.
fn far_side(long: f32, toward: f32) -> f32 {
    (sensors::wrap(2.0 * (long - toward) as f64) / 2.0).signum() as f32
}

/// A push with one open finger against the far end of a thing, by which it turns: base frame.
struct Push {
    /// The way the hand points, and to which side of it the far end is.
    toward: f32,
    side: f32,
    /// How far its long side points away from there.
    off: f32,
    /// That end: how far away, and to the left.
    end: [f32; 2],
    support: f32,
    top: f32,
}

/// Where the finger pushes something round: so high above what it stands on, so far in from its end,
/// and at most so far on, if its long side points at least so far away. The higher ones are for when a
/// table's edge is in the arm's way: up there a box falls over rather than turning, unless pushed
/// right at its end and not far, and at the top the finger must not get in beside it.
#[derive(Clone, Copy)]
struct NudgeFrom {
    up: f32,
    inside: f32,
    most_cm: u32,
    least_deg: f32,
}

impl NudgeFrom {
    const fn new(up: f32, inside: f32, most_cm: u32, least_deg: f32) -> NudgeFrom {
        NudgeFrom {
            up,
            inside,
            most_cm,
            least_deg,
        }
    }
}

impl Push {
    /// To push a thing with these `sides`, its middle `r` before the turret towards `toward`, and its
    /// long side along `long`; with the heights still open.
    fn of([length, width]: [f32; 2], r: f32, toward: f32, long: f32) -> Push {
        let side = far_side(long, toward);
        let turn = (sensors::wrap(2.0 * (long - toward) as f64) / 2.0).abs() as f32;
        let (s, c) = turn.sin_cos();
        let end = [
            r + (c * length - s * width) / 2.0,
            side * (s * length + c * width) / 2.0,
        ];
        let (support, top) = (0.0, 0.0);
        Push {
            toward,
            side,
            off: turn,
            end,
            support,
            top,
        }
    }

    /// As far on as the arm can push it at `pose`, and the way of the hand from `from` and back.
    fn steps(&self, from: [f32; 3], map: &HeightMap, pose: Pose2d) -> Option<(f32, Vec<Step>)> {
        self.ways().find_map(|(at, on)| {
            let steps = self.steps_at(at, on, from)?;
            steps_clear(map, pose, &steps, -SIDE_ALLOW_M).then_some((on, steps))
        })
    }

    /// Where the finger may push it, and how far on: the best first.
    fn ways(&self) -> impl Iterator<Item = (NudgeFrom, f32)> {
        let middle = (self.top - self.support) / 2.0;
        let off_deg = self.off.to_degrees();
        (NUDGES_FROM.into_iter().enumerate())
            .filter(move |&(i, at)| i == 0 || at.up < middle)
            .filter(move |(_, at)| off_deg >= at.least_deg)
            .flat_map(|(_, at)| {
                let on = (NUDGE_LEAST_CM..=at.most_cm).rev();
                on.map(move |cm| (at, cm as f32 / 100.0))
            })
    }

    /// The way of the hand from `from` to push it there, so far on, and back.
    fn steps_at(&self, at: NudgeFrom, on: f32, from: [f32; 3]) -> Option<Vec<Step>> {
        // One of the open fingers meets it, and the other passes beside it.
        let left = self.end[1] + self.side * (FINGER_OPEN_M - at.inside);
        let low = self.support + at.up;
        let at = |far: f32, z: f32| polar(self.toward + left.atan2(far), far.hypot(left), z);
        // Across first, while still back from it: at a slant the hand runs into its near end.
        let beside = at(from_turret([from[0], from[1]]).0, from[2]);
        let before = at(self.end[0] - NUDGE_FROM_M, low);
        let past = at(self.end[0] - TIP_M + on, low);
        let mut steps = line_out(from, beside)?;
        steps.extend(line_out(beside, before)?);
        steps.extend(line_out(before, past)?);
        steps.extend(line_out(past, before)?);
        steps.extend(line_out(before, beside)?);
        steps.extend(line_out(beside, from)?);
        Some(steps)
    }
}

/// Whether the arm, with the hand level, looks at something at base point `p` and takes it at height
/// `z`, `clear_m` clear of what the map has, even if it is `margin` further away.
fn takes_level(
    p: [f32; 2],
    z: f32,
    margin: f32,
    clear_m: f32,
    map: &HeightMap,
    pose: Pose2d,
) -> bool {
    let (r, yaw) = from_turret(p);
    let near = r - SIDE_LOOK_M;
    let (Some(swing), Some(out)) = (
        swing_out(yaw, near, z + SIDE_LOOK_UP_M),
        line_out(polar(yaw, near, z), polar(yaw, r, z)),
    ) else {
        return false;
    };
    hand_out(polar(yaw, r + margin, z), 0.0).is_some()
        && steps_clear(map, pose, &swing, clear_m)
        && steps_clear(map, pose, &out, clear_m)
}

/// How far base point `at` is from the turret's axis, and in which direction.
fn from_turret(at: [f32; 2]) -> (f32, f32) {
    let (x, y) = (at[0] - TURRET_AT[0], at[1] - TURRET_AT[1]);
    (x.hypot(y), y.atan2(x))
}

/// The base point `r` from the turret's axis in direction `yaw`, at height `z`.
fn polar(yaw: f32, r: f32, z: f32) -> [f32; 3] {
    let (s, c) = yaw.sin_cos();
    [TURRET_AT[0] + r * c, TURRET_AT[1] + r * s, z]
}

/// How far above the surface a thing `height` high is taken from the side: a little above its middle, but
/// clear of the surface and not far above it.
fn side_height(height: f32) -> f32 {
    (SIDE_SHARE * height).clamp(SIDE_LOW_M, SIDE_HIGH_M)
}

/// From carry, the hand turned up until it is level, the grasp point `r` from the turret in
/// direction `yaw` at height `z`.
fn swing_out(yaw: f32, r: f32, z: f32) -> Option<Vec<Step>> {
    let (near, high) = (r.min(FOLD_R), z.max(FOLD_Z));
    let mut steps: Vec<Step> = (swings(yaw, near, high)?.into_iter())
        .map(Step::Via)
        .collect();
    steps.extend(line_out(polar(yaw, near, high), polar(yaw, r, z))?);
    Some(steps)
}

/// The way of [`swing_out`] back.
fn swing_in(yaw: f32, r: f32, z: f32) -> Option<Vec<Step>> {
    Some(
        swings(yaw, r, z)?
            .into_iter()
            .rev()
            .map(Step::Via)
            .collect(),
    )
}

fn swings(yaw: f32, r: f32, z: f32) -> Option<Vec<[f32; 5]>> {
    let (end, n) = (polar(yaw, r, z), 6);
    (1..=n)
        .map(|i| {
            let t = i as f32 / n as f32;
            let p = [0, 1, 2].map(|k| CARRY_AT[k] + t * (end[k] - CARRY_AT[k]));
            hand_out(p, (1.0 - t) * std::f32::consts::FRAC_PI_2)
        })
        .collect()
}

/// [`line`] with the hand level.
fn line_out(from: [f32; 3], to: [f32; 3]) -> Option<Vec<Step>> {
    line_by(from, to, |p| hand_out(p, 0.0))
}

/// How a held thing hangs in the hand, metres.
#[derive(Clone, Copy)]
struct Held {
    /// The grasp point this far above a surface puts it down there.
    lowest: f32,
    /// And with at least so much more than the look's clearance, the hand camera sees past it.
    room: f32,
    /// It is held from the side.
    level: bool,
}

/// Where to stand to put something down, and what comes of it.
struct PlacePlan {
    pose: Pose2d,
    /// How far short of the place asked for the arm reaches from there.
    shift: f32,
    /// The surface's height above the floor.
    height: f64,
    on_floor: bool,
}

impl PlacePlan {
    /// Where the cube goes: `at`, or `shift` towards the base from it.
    fn target(&self, at: [f64; 2]) -> [f64; 3] {
        let (dx, dy) = (self.pose.x_m - at[0], self.pose.y_m - at[1]);
        let k = self.shift as f64 / dx.hypot(dy).max(1e-6);
        [at[0] + k * dx, at[1] + k * dy, self.height]
    }
}

/// How far (metres, in 2 cm steps up to [`MAX_PLACE_SHIFT_M`]) a place at map point `at` on
/// a surface `height` above the floor has to move towards a base at `pose` for the arm to
/// reach it with `held` in the hand; `None` when even that is out of reach.
fn place_shift(
    pose: Pose2d,
    at: [f64; 2],
    (height, on_floor): (f64, bool),
    held: Held,
    margin: f32,
    floor: &OccupancyGrid,
    map: &HeightMap,
) -> Option<f32> {
    let p = pose.inverse_transform_point(Vec3::new(at[0], at[1], 0.0));
    let (x, y) = (p.x as f32, p.y as f32);
    let d = x.hypot(y).max(1e-6);
    let s = (height - BASE_Z as f64) as f32;
    // A place on furniture stays on it, and one on the floor on the floor, with room around
    // it for the cube: the cells within a margin are all free floor, or all furniture.
    let kind = |q: [f64; 2], r: f64| -> Option<bool> {
        let centre = floor.world_to_grid(Vec3::new(q[0], q[1], 0.0))?;
        let n = (r / floor.resolution_m()).ceil() as isize;
        let mut free = 0;
        let mut other = 0;
        for dy in -n..=n {
            for dx in -n..=n {
                if dx * dx + dy * dy > n * n {
                    continue;
                }
                let c = GridCoord {
                    x: centre.x + dx,
                    y: centre.y + dy,
                };
                if floor.is_free(c) {
                    free += 1;
                } else {
                    other += 1;
                }
            }
        }
        // The LiDAR sees the floor under a table, and the cameras not all of its top.
        match (free, other) {
            (_, 0) => Some(true),
            _ if other >= 3 * free => Some(false),
            _ => None,
        }
    };
    let toward = (pose.x_m - at[0]).hypot(pose.y_m - at[1]).max(1e-6);
    // What stands before a table hides parts of its top. Between the place asked for and a rim of
    // the table's height nearer to the base, it is still the table.
    let inside_rim = |k: f64, q: [f64; 2]| {
        !on_floor
            && (2..=8).map(|i| i as f64 * 0.05).any(|on| {
                let f = on / toward;
                k + f < 1.0 && {
                    let (x, y) = (q[0] + f * (pose.x_m - at[0]), q[1] + f * (pose.y_m - at[1]));
                    (map.max_near(x, y, 0.04) as f64 - height).abs() < 0.05
                }
            })
    };
    (0..=(MAX_PLACE_SHIFT_M / 0.02) as usize)
        .map(|i| i as f32 * 0.02)
        .find(|shift| {
            let k = *shift as f64 / toward;
            let q = [
                at[0] + k * (pose.x_m - at[0]),
                at[1] + k * (pose.y_m - at[1]),
            ];
            let p = [x - shift * x / d, y - shift * y / d];
            // The arm is checked against what it passes over only where the height is known:
            // looking from above. Going down is checked once the hand camera has seen the
            // surface.
            // The place asked for is taken at its word: of a high table the base camera sees no
            // more than the rim, and the hand camera looks before anything is put down.
            let room = *shift == 0.0 || kind(q, PLACE_ROOM_M) == Some(on_floor) || inside_rim(k, q);
            if held.level {
                return room
                    && puts_level(p, s + held.lowest, margin, map, pose)
                    && reaches(p, &[place_look_z(s, held)[1]], margin, Some((map, pose)));
            }
            room && reaches(p, &[s + held.lowest], margin, None)
                && reaches(p, &[place_look_z(s, held)[1]], margin, Some((map, pose)))
                && over([p[0], p[1], place_look_z(s, held)[1]], 0.0)
                    .is_some_and(|steps| steps_clear(map, pose, &steps, ARM_CLEARANCE_M))
        })
}

/// The grasp point's best and lowest heights (base frame) for looking at a place on a surface at `surface`
/// (base frame) with `held` in the hand: clear of it, and never lower than
/// [`PLACE_LOOK_M`] and [`PLACE_LOOK_MIN_M`] above the floor, since the map's height of a surface is only a guess
/// (the base camera cannot see the top of a table it is close to).
fn place_look_z(surface: f32, held: Held) -> [f32; 2] {
    [
        (surface + held.room + LOOK_CLEAR_M).max(PLACE_LOOK_M - BASE_Z),
        (surface + held.room + MIN_LOOK_CLEAR_M).max(PLACE_LOOK_MIN_M - BASE_Z),
    ]
}

/// Whether the arm reaches base point `at` hand down at each of `heights`, and still would
/// were the point `margin` further from the base or nearer to it (where the base stops is only
/// so precise).
/// With `clear`, the arm also has to keep clear of what the depth camera has seen, there and
/// `margin` further out, where it is stretched lower.
fn reaches(
    at: [f32; 2],
    heights: &[f32],
    margin: f32,
    clear: Option<(&HeightMap, Pose2d)>,
) -> bool {
    let d = at[0].hypot(at[1]).max(1e-6);
    [-margin, 0.0, margin].iter().all(|&m| {
        let p = [at[0] + m * at[0] / d, at[1] + m * at[1] / d];
        heights
            .iter()
            .all(|&z| match top_down([p[0], p[1], z], 0.0) {
                Some(q) => {
                    m < 0.0
                        || clear.is_none_or(|(map, pose)| arm_clear(map, pose, &q, ARM_CLEARANCE_M))
                }
                None => false,
            })
    })
}

/// Whether the upper arm and forearm at joint angles `q`, with the base at map pose `pose`,
/// keep `clearance_m` above every obstacle top the depth camera has seen: a table's edge under an arm
/// reaching over it.
fn arm_clear(map: &HeightMap, pose: Pose2d, q: &[f32; 5], clearance_m: f32) -> bool {
    let fk = crate::arm::forward(q);
    let links = [
        (crate::arm::shoulder(), fk.elbow, 0.05),
        (fk.elbow, fk.wrist, 0.04),
    ];
    links.iter().all(|&(a, b, radius)| {
        let len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        let n = ((len / 0.04).ceil() as usize).max(1);
        (0..=n).all(|i| {
            let t = i as f32 / n as f32;
            let p = [
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                a[2] + t * (b[2] - a[2]),
            ];
            let at = pose.transform_point(Vec3::new(p[0] as f64, p[1] as f64, 0.0));
            let below = (p[2] + BASE_Z - radius - clearance_m) as f64;
            (map.max_near(at.x, at.y, radius as f64) as f64) < below
        })
    })
}

/// The hand moved straight up or down above the base from the carry pose to the height of `at`,
/// then out over `at`: a way onto a table that keeps clear of its edge.
fn over(at: [f32; 3], yaw: f32) -> Option<Vec<Step>> {
    let z = at[2];
    let up = top_down([BACK_X, 0.0, z], 0.0)?;
    let mut steps = vec![Step::Via(up)];
    steps.extend(line([BACK_X, 0.0, z], at, yaw)?);
    Some(steps)
}

/// Whether the arm keeps clear ([`arm_clear`]) at every one of `steps`.
fn steps_clear(map: &HeightMap, pose: Pose2d, steps: &[Step], clearance_m: f32) -> bool {
    steps.iter().all(|step| match step {
        Step::Arm(q) | Step::Via(q) | Step::Lower(q) => arm_clear(map, pose, q, clearance_m),
        Step::Grip(_) => true,
    })
}

/// Straight-line moves of the grasp point from `from` to `to` (hand down), in pieces short
/// enough that the joints' interpolation between them stays near the line; the last one
/// settles. `None` when a point on the way is out of reach.
fn line(from: [f32; 3], to: [f32; 3], yaw: f32) -> Option<Vec<Step>> {
    line_by(from, to, |p| top_down(p, yaw))
}

/// [`line`] with the fingers closing along `closing`.
fn line_closing(from: [f32; 3], to: [f32; 3], closing: f32) -> Option<Vec<Step>> {
    line_by(from, to, |p| closing_along(p, closing))
}

fn line_by(
    from: [f32; 3],
    to: [f32; 3],
    joints: impl Fn([f32; 3]) -> Option<[f32; 5]>,
) -> Option<Vec<Step>> {
    let d =
        ((to[0] - from[0]).powi(2) + (to[1] - from[1]).powi(2) + (to[2] - from[2]).powi(2)).sqrt();
    let n = ((d / 0.05).ceil() as usize).max(1);
    let mut steps = Vec::with_capacity(n);
    for i in 1..=n {
        let t = i as f32 / n as f32;
        let p = [
            from[0] + t * (to[0] - from[0]),
            from[1] + t * (to[1] - from[1]),
            from[2] + t * (to[2] - from[2]),
        ];
        let q = joints(p)?;
        steps.push(if i == n { Step::Arm(q) } else { Step::Via(q) });
    }
    Some(steps)
}

fn arm_error(q: &[f32; 5], goal: &[f32; 5]) -> f32 {
    q.iter()
        .zip(goal)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f32::max)
}

/// The height of a flat surface around base point `at` in a hand image: the median height of
/// the points within `radius_m`, when nearly all of them are within a centimetre of it (no
/// edge, nothing standing there).
fn flat_surface(image: &Depth, at: [f32; 2], radius_m: f32) -> Option<f32> {
    let z = surface_z(image, at[0], at[1], radius_m)?;
    let near: Vec<f32> = image
        .base_points
        .iter()
        .zip(&image.hit)
        .filter(|(p, &hit)| hit && (p[0] - at[0]).hypot(p[1] - at[1]) < radius_m)
        .map(|(p, _)| p[2])
        .collect();
    let level = near.iter().filter(|&&v| (v - z).abs() < 0.012).count();
    (near.len() >= 8 && level * 10 >= near.len() * 9).then_some(z)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::Options;
    use crate::things::Things;
    use rapier3d::prelude::*;

    /// The robot before a desk with a snack box, whose long side points `off_deg` away from where the
    /// hand does, pushes it at the highest place that it would try: how high that is, and how
    /// upright the box stays.
    fn pushed_high_up(off_deg: f32) -> (f32, Real) {
        let mut sim = Sim::new(Options {
            seed: 1,
            things: Things::Household,
            start: Some([8.0, 2.8, 0.0]),
            ..Options::default()
        });
        let item = sim.perception.index("snack box").unwrap();
        let handle = sim.world.items[item].body;
        let at = *sim.physics.bodies[handle].translation();
        let at = Vector::new(9.03, 3.45, at.z);
        let turn = |sim: &mut Sim, turn: f32| {
            let turned = Isometry::new(at, Vector::z() * turn);
            sim.physics.bodies[handle].set_position(turned, true);
        };
        // Its narrow side is out of reach, so it is about to push it.
        turn(&mut sim, 150_f32.to_radians());
        sim.start_job(Job::Pick { item });
        while sim.manip.as_ref().unwrap().nudges == 0 {
            assert!(sim.time_s() < 60.0, "it did not push it");
            sim.step();
        }
        let base = sim.truth();
        let near = base.inverse_transform_point(Vec3::new(at.x as f64, at.y as f64, 0.0));
        let (r, toward) = from_turret([near.x as f32, near.y as f32]);
        let long = toward + off_deg.to_radians();
        turn(&mut sim, long + base.yaw_rad as f32);

        let half = sim.world.items[item].height_m / 2.0;
        let push = Push {
            support: at.z - half - BASE_Z,
            top: at.z + half - BASE_Z,
            ..Push::of([0.1, 0.05], r, toward, long)
        };
        let from = crate::arm::forward(&sim.robot.arm_goal()).grasp;
        let highest = push.ways().map(|(at, _)| at.up).fold(0.0, f32::max);
        let mut ways = push.ways().filter(|(at, _)| at.up == highest);
        let steps = ways.find_map(|(at, on)| push.steps_at(at, on, from));
        sim.set_stage(Stage::Looking, &steps.expect("within reach"));
        let mut upright = Real::MAX;
        while !sim.manip.as_ref().unwrap().queue.is_empty() {
            sim.step();
            let up = sim.physics.bodies[handle].rotation() * Vector::z();
            upright = upright.min(up.z);
        }
        (highest, upright)
    }

    #[test]
    fn a_push_high_up_leaves_a_box_standing() {
        // Pushed further in from its end, and 5 cm on, a box that nearly points at the robot falls
        // over: the finger gets in beside it.
        std::thread::scope(|scope| {
            for off in [15.0, 20.0, 25.0, 40.0] {
                scope.spawn(move || {
                    for off in [-off, off] {
                        let (up, upright) = pushed_high_up(off);
                        assert_eq!(up > 0.06, off.abs() > 30.0, "{off} degrees off: {up} m up");
                        assert!(upright > 0.9, "{off} degrees off: upright {upright}");
                    }
                });
            }
        });
    }
}
