//! Fetching things on its own: find an object, drive up to it, look at it with the hand camera,
//! grasp it, carry it, and put it down at a place on the floor or on furniture.
//!
//! The robot works only from what it knows: object sightings from its base camera in its own
//! map, its SLAM estimate, the height of surfaces its depth camera has seen, hand-camera images
//! and its joint and finger positions. A grasp that misses is seen by the fingers closing on
//! nothing, and is tried again from a fresh look.

use crate::arm::{carry, top_down, CARRY_AT, SCAN, TURRET_AT};
use crate::autonomy::{HeightMap, NavState, Task};
use crate::own::OwnTask;
use crate::perception::{surface_z, top_face, Sighting};
use crate::robot::BASE_Z;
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
/// Unseen floor cells (of a 7 × 7 window) worth driving over to look at.
const UNVIEWED_PATCH: usize = 30;
/// A place out of reach is moved towards the base by up to this, each metre of it costing as
/// much as this many metres of driving.
const MAX_PLACE_SHIFT_M: f32 = 0.35;
const PLACE_SHIFT_COST: f64 = 20.0;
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
}

pub struct Manip {
    pub job: Job,
    pub stage: Stage,
    pub attempts: u32,
    queue: VecDeque<Step>,
    /// The head of the queue has been started, and for how long its end condition has held.
    started: bool,
    held_s: f64,
    /// What is worked on, in the map frame (z above the floor): the object or the place.
    target: Option<[f64; 3]>,
    /// The cube's top face as the hand camera saw it, base frame.
    face: Option<crate::perception::TopFace>,
    /// The surface to put something on, base frame z.
    surface: f32,
    /// Turns on the spot done while searching, the floor patch being looked at, and whether
    /// exploration has run out of frontiers.
    turns: u8,
    viewing: Option<Vec3>,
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
    /// Approach poses that could not be driven to.
    avoid: Vec<[f64; 2]>,
}

impl Manip {
    pub fn new(job: Job) -> Self {
        Self {
            job,
            stage: Stage::Searching,
            attempts: 0,
            queue: VecDeque::new(),
            started: false,
            held_s: 0.0,
            target: None,
            face: None,
            surface: 0.0,
            turns: 0,
            viewing: None,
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
            avoid: Vec::new(),
        }
    }

    pub fn finished(&self) -> bool {
        matches!(self.stage, Stage::Done | Stage::Failed { .. })
    }

    /// Whether `pose` is near an approach pose that could not be driven to.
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
        self.manip = None;
        self.set_task(Task::Idle);
        if self.own_takes(job.kind()) {
            self.start_own(OwnTask::Job(job));
            return;
        }
        let mut m = Manip::new(job);
        if let Job::Place { .. } = job {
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
        let own = (self.own.as_ref()).is_some_and(|own| matches!(own.task, OwnTask::Job(_)));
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
                Step::Arm(q) | Step::Via(q) => self.robot.set_arm_goal(q),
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
        let m = self.manip.as_mut().unwrap();
        if settled || matches!(step, Step::Grip(_)) {
            m.held_s += dt;
        }
        let done = match step {
            Step::Via(_) => settled && off < VIA_TOLERANCE,
            Step::Arm(_) => (off < ARRIVED_TOLERANCE && m.held_s >= 0.2) || m.held_s >= SETTLE_S,
            Step::Grip(_) => m.held_s >= GRIP_S,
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
            let m = self.manip.as_mut().unwrap();
            if now >= m.next_approach_s {
                m.next_approach_s = now + 1.0;
                if let Some(pose) = self.pick_approach(item, seen) {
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

    /// Whether the hand camera is held up to search with.
    pub(crate) fn scanning(&self) -> bool {
        self.manip
            .as_ref()
            .is_some_and(|m| m.stage == Stage::Searching)
            && arm_error(&self.robot.arm_angles(&self.physics), &SCAN) < 0.05
    }

    /// A base pose to pick up `item`, last seen at `seen`, from.
    fn pick_approach(&mut self, item: usize, seen: Sighting) -> Option<Pose2d> {
        let size = self.perception.kinds[item].size_m;
        let target = [seen.x_m, seen.y_m];
        let centre = (seen.z_m - BASE_Z as f64) as f32;
        let map = self.autonomy.height_map();
        let avoid = self.manip.as_ref().unwrap().avoid.clone();
        let fits = move |pose: Pose2d| {
            if Manip::avoids(&avoid, pose) {
                return None;
            }
            let p = pose.inverse_transform_point(Vec3::new(target[0], target[1], 0.0));
            let (x, y) = (p.x as f32, p.y as f32);
            (reaches(
                [x, y],
                &[centre + PRE_GRASP_M, centre + GRASP_ABOVE_CENTRE_M],
                REACH_MARGIN_M,
                Some((&map, pose)),
            ) && reaches(
                [x, y],
                &[centre + size / 2.0 + MIN_LOOK_CLEAR_M],
                REACH_MARGIN_M,
                Some((&map, pose)),
            ) && over([x, y, centre + size / 2.0 + MIN_LOOK_CLEAR_M], 0.0)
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
        match self.autonomy.task {
            Task::Turn { .. } | Task::Explore | Task::GoTo { .. } if busy => return,
            Task::Explore => m.explored = true,
            Task::GoTo { .. } => {
                if let Some(at) = m.viewing.take() {
                    self.autonomy.give_up_on(at, 0.4);
                }
            }
            _ => {}
        }
        // It knows where the thing is, but not how to get next to it: look at what is around it
        // from closer up, which sharpens the map there.
        if let Some(seen) = self.perception.memory[item] {
            if self.scout_around([seen.x_m, seen.y_m]) {
                return;
            }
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
        if !m.explored {
            self.autonomy.set_task(Task::Explore);
            return;
        }
        if let Some(at) = self.autonomy.unviewed(UNVIEWED_PATCH) {
            match self.autonomy.approach(at, &[1.0, 1.4, 1.8], |_| Some(0.0)) {
                Some(pose) => {
                    self.manip.as_mut().unwrap().viewing = Some(at);
                    self.autonomy.set_task(Task::GoTo {
                        goal: pose,
                        face: true,
                    });
                }
                None => {
                    self.autonomy.give_up_on(at, 0.5);
                    self.autonomy.set_task(Task::Idle);
                }
            }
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

    fn arrive(&mut self) {
        let m = self.manip.as_ref().unwrap();
        // The map fills in on the way: an approach pose that turns out to be too close to
        // something is replaced, rather than let the planner stop somewhere near it.
        if !m.scouting && !matches!(self.autonomy.state, NavState::Reached) {
            let now = self.time_s();
            if now >= m.next_approach_s {
                self.manip.as_mut().unwrap().next_approach_s = now + 1.0;
                if let Task::GoTo { goal, .. } = self.autonomy.task {
                    if !self.autonomy.docks_at(goal) {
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
        let m = self.manip.as_ref().unwrap();
        let target = m.target.unwrap();
        let at = self.to_base(target);
        let [look_z, lowest] = if placing {
            place_look_z(at[2], self.held_size())
        } else {
            let top = at[2] + self.perception.kinds[m.item().unwrap()].size_m / 2.0;
            [top + LOOK_CLEAR_M, top + MIN_LOOK_CLEAR_M]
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
        match self.pick_approach(item, seen) {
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
        let image = sensors::wrist(&self.physics, &self.robot, &mut self.noise);
        self.wrist = Some(image.clone());
        image
    }

    fn look_at_object(&mut self) {
        let item = self.manip.as_ref().unwrap().item().unwrap();
        let kind = self.perception.kinds[item].clone();
        let image = self.wrist_image();
        let Some(face) = top_face(&image, kind.rgb, kind.size_m) else {
            // Not where the map said: forget it and look for it again.
            self.perception.memory[item] = None;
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
        if m.attempts >= ATTEMPTS {
            self.fail(reason);
            return;
        }
        let z = self.robot_grasp_z();
        let mut steps = vec![Step::Grip(false)];
        steps.extend(self.back(z));
        self.autonomy.set_task(Task::Idle);
        self.set_stage(Stage::Searching, &steps);
    }

    /// The grasp point's height in the base frame, from the arm's joints.
    fn robot_grasp_z(&self) -> f32 {
        crate::arm::forward(&self.robot.arm_angles(&self.physics)).grasp[2]
    }

    fn holding(&self) -> bool {
        let gap = self.robot.gripper_gap(&self.physics);
        self.robot.gripper_closed() && gap > HELD_GAP[0] && gap < HELD_GAP[1]
    }

    fn check_grasp(&mut self) {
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
            self.retry("it slipped out of the hand");
            return;
        }
        let m = self.manip.as_ref().unwrap();
        let item = m.item().unwrap();
        self.perception.held = Some(item);
        self.perception.memory[item] = None;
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
        self.perception.memory[k] = None;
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

    fn held_size(&self) -> f32 {
        self.perception
            .held
            .map_or(0.05, |k| self.perception.kinds[k].size_m)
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
        let mut image = self.wrist_image();
        // What the hand holds is not the surface.
        for (hit, c) in image.hit.iter_mut().zip(&image.colors) {
            if *c == kind.rgb {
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
            let Some(level) = flat_surface(&image, p, PLACE_ROOM_M as f32) else {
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
            let down = [p[0], p[1], level + kind.size_m / 2.0 + 0.012];
            if let Some(steps) = line(from, down, yaw).filter(|s| steps_clear(&map, base, s, 0.0)) {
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
        steps.push(Step::Grip(false));
        let m = self.manip.as_mut().unwrap();
        m.surface = surface;
        m.target = Some([q.x, q.y, target[2]]);
        self.set_stage(Stage::Placing, &steps);
    }

    fn released(&mut self) {
        let m = self.manip.as_ref().unwrap();
        let target = m.target.unwrap();
        let surface = m.surface;
        let at = self.to_base(target);
        let k = self.perception.held.take().unwrap();
        let size = self.perception.kinds[k].size_m;
        let time_s = self.time_s();
        self.perception.put(
            k,
            target[0],
            target[1],
            (surface + BASE_Z + size / 2.0) as f64,
            time_s,
        );
        let up_z = surface + size + LOOK_CLEAR_M;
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
/// reach it with a held cube of edge `held`; `None` when even that is out of reach.
fn place_shift(
    pose: Pose2d,
    at: [f64; 2],
    (height, on_floor): (f64, bool),
    held: f32,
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
            (*shift == 0.0 || kind(q, PLACE_ROOM_M) == Some(on_floor) || inside_rim(k, q))
                && reaches(p, &[s + held / 2.0 + 0.012], margin, None)
                && reaches(p, &[place_look_z(s, held)[1]], margin, Some((map, pose)))
                && over([p[0], p[1], place_look_z(s, held)[1]], 0.0)
                    .is_some_and(|steps| steps_clear(map, pose, &steps, ARM_CLEARANCE_M))
        })
}

/// The grasp point's best and lowest heights (base frame) for looking at a place on a surface at `surface`
/// (base frame) with a cube of edge `held` in the hand: clear of it, and never lower than
/// [`PLACE_LOOK_M`] and [`PLACE_LOOK_MIN_M`] above the floor, since the map's height of a surface is only a guess
/// (the base camera cannot see the top of a table it is close to).
fn place_look_z(surface: f32, held: f32) -> [f32; 2] {
    [
        (surface + held + LOOK_CLEAR_M).max(PLACE_LOOK_M - BASE_Z),
        (surface + held + MIN_LOOK_CLEAR_M).max(PLACE_LOOK_MIN_M - BASE_Z),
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
        Step::Arm(q) | Step::Via(q) => arm_clear(map, pose, q, clearance_m),
        Step::Grip(_) => true,
    })
}

/// Straight-line moves of the grasp point from `from` to `to` (hand down), in pieces short
/// enough that the joints' interpolation between them stays near the line; the last one
/// settles. `None` when a point on the way is out of reach.
fn line(from: [f32; 3], to: [f32; 3], yaw: f32) -> Option<Vec<Step>> {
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
        let q = top_down(p, yaw)?;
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
