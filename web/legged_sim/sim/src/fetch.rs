//! Fetching: the robot walks to where a thing is said to lie, finds it with the hand's depth camera,
//! takes it off the floor, brings it back and puts it down.
//!
//! It is told a place, not what lies there nor how large it is. What it knows comes from its sensors:
//! the camera, navigation's pose, the odometry, the joints, and how far the fingers close.

use crate::arm::{self, Arm, Pose};
use crate::camera::PIXEL_RAD;
use crate::nav::{self, Nav, Stand};
use crate::sim::{wrap, DT_S};
use rne_locomotion::go2_learning::SplitMix64;
use rne_locomotion::BaseState;
use rne_math::{Quat, Vec3};
use rne_nav::Pose2d;
use serde::Serialize;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// It looks for the thing this far around the place, in metres.
const AROUND_M: f64 = 0.6;
/// For what it dropped as it fell it looks this far ahead of itself all around, and this far around there, in metres.
const DROPPED_AHEAD_M: f64 = 0.9;
const DROPPED_M: f64 = 0.7;
/// It leaves navigation's way for a thing it sees no further away than this, in metres.
const NEAR_M: f64 = 1.7;
/// It stops so far before the place to look round, in metres.
const STOP_M: f64 = 0.8;
/// It is on a table if the map is so high this near to the place it was told, in metres, and looks so often, in seconds.
const TABLES_M: [f64; 2] = [0.15, 0.60];
const TOLD_M: f64 = 0.3;
const MAPS_S: f64 = 1.0;
/// It keeps to the place by the table that it chose if another is no further off than this, in metres.
const SAME_M: f64 = 0.4;
/// By navigation it gets this near to where it goes straight ahead to the table, in metres.
const ROUND_NEAR_M: f64 = 0.15;
/// If it is not there after so long, but the arm reaches, that will do, in seconds.
const STOPPED_S: f64 = 9.0;
/// It goes back from a table for so long at most, in seconds.
const BACK_S: f64 = 4.0;
/// It decides anew where to stand if the thing is so far from where it took it to be, in metres.
const MOVED_M: f64 = 0.05;
/// Facing further from where it is to than this it turns first, in radians, for so long at most, in seconds.
const TURNS_RAD: f64 = 0.4;
const TURN_S: f64 = 8.0;
/// The map has a table's height at most so far off, in metres, and this many points of it tell better.
const BLUR_M: f64 = 0.12;
const TABLE_POINTS: usize = 150;
/// It looks onto a table with the hand so high above the body's middle, which is so high above the floor, in metres.
const HIGH_M: f64 = 0.52;
const STANDS_M: f64 = 0.335;
/// A thing this near to where another was put is that one, in metres.
const OTHER_M: f64 = 0.2;
/// Tracking it, it looks this far around where it was, in metres.
const TRACK_M: f64 = 0.2;
/// It stands so that the thing is this far ahead of the body's middle, in metres; and how far off
/// that, ahead and to the side, will do.
pub const AHEAD_M: f64 = 0.43;
const OFF_M: [f64; 2] = [0.03, 0.05];
/// A thing worth taking is no wider and no higher than this, in metres.
const MOST_M: f64 = 0.17;
/// The widest it takes, in metres: the open hand is 8 cm wide.
const WIDEST_M: f64 = 0.072;
/// The grip point goes this far below the top, and at least so far above the floor, in metres.
const DEEP_M: f64 = 0.020;
const LOW_M: f64 = 0.032;
/// From so far above it comes straight down, and so far it lifts the thing.
const ABOVE_M: f64 = 0.10;
/// On its way down to a thing the open hand has come against something if it is so much higher than it ought to be by
/// now, in metres, or once it has been sent all the way down. That is the thing itself if it is still so far too high.
const BUMPS_M: [f64; 2] = [0.012, 0.005];
/// It is all the way down once it has been sent this near to there for so long, in metres and seconds.
const DOWN_M: f64 = 0.005;
const DOWN_S: f64 = 0.15;
const ON_TOP_M: f64 = 0.015;
/// Fingers closer together than this hold nothing, in metres.
const EMPTY_M: f64 = 0.006;
/// How fast it sets it down, in m/s; how much deeper it tries than the floor should be, and how far the
/// hand must lag behind for the floor to be felt, in metres.
const SET_M_S: f64 = 0.10;
const DEEPER_M: f64 = 0.05;
const FEEL_M: f64 = 0.005;
/// Beside what is too high for a thing nothing is taken for one up to so far off, in metres and in cells of so many, for
/// its side may slope. What reaches further out is, if it is so much lower and something so near to its middle is so high.
const BESIDE_M: f64 = 0.01;
const BESIDE_CELLS: i32 = 3;
const LOWER_M: f64 = 0.03;
/// But its side is flat: what stands out from that so far is of something else, in metres, and how much more for the
/// square of each metre away. A side leans no more than this, and has so many points or more over such a width
/// and height.
const OUT_M: [f64; 2] = [0.012, 0.004];
const SIDE_LEAN: f64 = 0.35;
const SIDE_POINTS: usize = 40;
const SIDE_M: [f64; 2] = [0.12, 0.03];
const MOST_SIDES: usize = 4;
/// It faces what the map has so near to a thing on the floor, in metres, so as not to walk into it.
const NEXT_TO_M: f64 = 0.20;
const AGAINST_M: f64 = 0.10;
/// The fingers go down beside a thing up to so far from the grip point where they close, and half as wide as the first
/// across that; the hand over it is half as wide as the second. All in metres.
const FINGERS_M: f64 = 0.058;
const HALF_M: [f64; 2] = [0.016, 0.026];
/// The widest it takes so, and the narrowest, in metres.
const SPAN_M: [f64; 2] = [0.010, 0.074];
/// Where the fingers have no room it first draws the thing away from what it lies against: with closed fingers so far
/// behind its middle and so far below its top, so far and so fast, and so often at most. In metres and m/s.
const BEHIND_TOP_M: f64 = 0.018;
const INTO_M: f64 = 0.012;
const DRAW_M: f64 = 0.10;
const DRAW_M_S: f64 = 0.10;
const MOST_DRAWS: u32 = 3;
/// Pressing on it it goes so far deeper than it gets, in metres; and the longest that all of this takes, in seconds.
const PRESS_M: f64 = 0.006;
const DRAW_S: f64 = 5.0;
/// It feels for the floor from so far above where it should be, in metres, and compares with the lag over
/// this long before, in seconds.
const FLOOR_M: f64 = 0.025;
const SWAY_S: f64 = 0.2;
/// Where navigation finds no way it waits so long, in seconds, for it to clear, so often.
const WAIT_S: f64 = 4.0;
const MOST_WAITS: u32 = 4;
/// Told which way to face, it first goes so far behind the place, in metres, and is there this near.
const BEHIND_M: f64 = 0.95;
const BEHIND_NEAR_M: f64 = 0.2;
/// It sets it down where it is if the last bit of the way takes longer than this.
const LAST_BIT_S: f64 = 15.0;
/// The LiDAR's returns this near the hand's axis are of the thing in it, in metres.
const HELD_M: f64 = 0.10;
/// Attempts after which it gives up.
const MOST_TRIES: u32 = 4;
/// Falls after which an errand is over.
pub const MOST_FALLS: u32 = 3;
/// How long it turns on the spot to look for the thing, in seconds, and how fast, in rad/s.
const LOOK_ROUND: [f64; 2] = [11.0, 0.65];
/// Before that it looks at the place on a table for so long, in seconds.
const LOOK_S: f64 = 5.0;
/// Seen so often on the floor against the table meanwhile, it is the thing if there is none on the table.
const BELOW_TIMES: usize = 5;
/// It gives up walking up to a thing after so long, and after not seeing it for so long.
const APPROACH_S: f64 = 25.0;
const UNSEEN_S: f64 = 3.0;
/// Someone in its way may keep it from getting on for so long in a stage, in seconds, until it counts.
const YIELD_S: f64 = 20.0;
/// Someone who has stood in its way for so long may not get past it. It steps back to so far from them, in metres, at
/// so many m/s, and stands there for so long.
const STANDS_OFF_S: f64 = 4.0;
const GIVES_WAY_M: f64 = 1.6;
const STEP_BACK_M_S: f64 = 0.2;
const GIVES_WAY_S: f64 = 2.0;
/// Pictures put together to measure it.
const PICTURES: usize = 3;

/// What it is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Stage {
    /// On its way to the place, by navigation.
    Going,
    /// Turning on the spot there, looking.
    Searching,
    /// On its way around a table to where the arm reaches the thing on it.
    Rounding,
    /// Walking up to the thing it sees.
    Approaching,
    /// Looking at it from above.
    Measuring,
    /// The open hand goes over it, and then down.
    Reaching,
    /// The closed fingers draw it away from what it lies against.
    Drawing,
    /// The hand is around it.
    Lowering,
    /// The fingers close.
    Closing,
    /// Up from the floor.
    Lifting,
    /// On its way back with it.
    Returning,
    /// Putting it down: over the floor, on the floor, letting go, and up again.
    Placing,
    /// Down to the floor with it.
    Setting,
    /// The fingers open.
    Releasing,
    /// The hand goes up, and then back.
    Leaving,
    /// See [`Outcome`].
    Over,
}

/// How it ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Outcome {
    /// It put the thing down where it was to.
    Brought,
    /// It saw nothing there that it could take.
    NotFound,
    /// The thing is wider than the hand opens.
    TooWide,
    /// It got nowhere near the place, or not all the way back with the thing, and put it down there.
    NoWay,
    /// It did not get hold of it, or lost it, too often.
    Lost,
    /// It fell too often.
    Fell,
    /// Your own program gave up.
    GaveUp,
}

/// What it measured of a thing.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Size {
    /// Across, the narrow way, and the other, in metres.
    pub width_m: f64,
    /// See `width_m`.
    pub length_m: f64,
    /// Above the floor, in metres.
    pub height_m: f64,
}

/// What the sensors tell at one step.
pub struct Senses<'a> {
    /// Simulated time, in seconds.
    pub time_s: f64,
    /// Navigation's pose on its map, and what it is doing.
    pub pose: Pose2d,
    /// See `pose`.
    pub nav: nav::State,
    /// Its map.
    pub map: &'a Nav,
    /// The body by the odometry.
    pub body: &'a BaseState,
    /// Height of the floor under the feet there.
    pub floor_m: f64,
    /// How wide the fingers stand open.
    pub gap_m: f64,
    /// How much higher the hand is than it was sent.
    pub lag_m: f64,
    /// Where the grip point is from the body, and how much higher than with nothing in its way, in metres.
    pub stopped: (Vec3, f64),
    /// The camera's points in the body's frame, when there is a new picture.
    pub picture: Option<&'a [Vec3]>,
}

impl Senses<'_> {
    fn to_body(&self, at: Vec3) -> Vec3 {
        self.body.rotation.conjugate() * (at - self.body.position_m)
    }

    /// The same without the body's lean: ahead, left and up of its middle.
    fn to_level(&self, at: Vec3) -> Vec3 {
        Quat::from_rotation_z(-self.body.heading_rad()) * (at - self.body.position_m)
    }

    /// A place on the map, on the floor in the odometry's frame.
    fn off_map(&self, [x, y]: [f64; 2]) -> Vec3 {
        let level = self.pose.inverse_transform_point(Vec3::new(x, y, 0.0));
        let at = self.body.position_m + Quat::from_rotation_z(self.body.heading_rad()) * level;
        Vec3::new(at.x, at.y, self.floor_m)
    }

    fn on_map(&self, at: Vec3) -> [f64; 2] {
        let level = self.to_level(at);
        let at = self.pose.transform_point(Vec3::new(level.x, level.y, 0.0));
        [at.x, at.y]
    }

    fn away_m(&self, at: Vec3) -> f64 {
        (at - self.body.position_m).truncate().length()
    }
}

/// How the body is to move.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Go {
    /// By navigation to a place on its map.
    To([f64; 2]),
    /// Forward and left in m/s, turning left in rad/s; all zero stands.
    Walk([f64; 3]),
}

/// How it takes a thing, in the odometry's frame.
#[derive(Clone, Copy, Debug)]
struct Grasp {
    at: Vec3,
    /// The direction the fingers close along.
    closing_rad: f64,
    /// How far the hand points down from forward, if it reaches so.
    pitch_rad: f64,
}

/// The nearer to straight down, the better.
const PITCHES_RAD: [f64; 4] = [FRAC_PI_2, 1.4, 1.25, 1.1];
/// Beside something high it leans away from that, but not so far that the fingertips come against it.
const LEANS_RAD: [f64; 2] = [1.4, 1.25];
const DRAW_LEAN_RAD: f64 = 1.1;
/// And to the far side of a table's edge.
const FLATTER_RAD: [f64; 2] = [0.95, 0.8];

/// Something it saw lying around after it had dropped what it held.
#[derive(Clone, Copy, Debug)]
struct Lead {
    /// In the odometry's frame, as [`Found`] has it.
    at: Vec3,
    against: Option<Vec3>,
    /// How often it saw it.
    times: usize,
}

/// One errand.
pub struct Fetch {
    /// Where the thing is said to lie, and where it goes, on the map.
    near: [f64; 2],
    home: [f64; 2],
    /// Which way it faces there on the map, if that matters, and whether it is in line.
    facing_rad: Option<f64>,
    in_line: bool,
    /// How high the table is on which the thing stands, if it does, in metres, and where it goes to take it.
    table_m: Option<f64>,
    /// The same as the camera sees it.
    top_m: Option<f64>,
    /// It fell down, or is not to be seen on the table: it is only looked for on the floor.
    on_floor: bool,
    /// It was not on the table where it should be.
    off_table: bool,
    stand: Option<Stand>,
    /// The way on the map from what it sees to something high that it lies against, if it does; and that by which it has
    /// chosen where to stand.
    beside_rad: Option<f64>,
    faces_rad: Option<f64>,
    /// When it last looked on the map for a table.
    mapped_s: f64,
    /// It fell with the thing in its hand, which lies somewhere around: it has yet to look for it.
    dropped: bool,
    /// It fell just as it had let go of the thing, which may well stand where it was to be.
    let_go: bool,
    /// How long it has stood for someone in its way in this stage, which does not count, in seconds.
    yielded_s: f64,
    /// For how long it has stood so since it last walked on, and until when it gives way.
    stood_s: f64,
    gives_way_until_s: f64,
    /// Where it saw something then in the odometry's frame, and how often: the nearest last once it has looked all around.
    leads: Vec<Lead>,
    /// The same of what lies on the floor against the table on which it looks for the thing.
    below: Vec<Lead>,
    /// Where other things stand on the map, which it leaves there.
    others: Vec<[f64; 2]>,
    stage: Stage,
    since_s: f64,
    /// When the arm got to where it was sent in this stage.
    there_s: Option<f64>,
    /// Where it sees the thing, in the odometry's frame, since when, and how often in a row.
    at: Vec3,
    seen_s: f64,
    sightings: usize,
    /// What it sees while it measures.
    points: Vec<Vec3>,
    pictures: usize,
    grasp: Option<Grasp>,
    /// The way to what the thing lies against while it draws it away from that, and how often it has.
    draws: Option<Vec3>,
    drew: u32,
    /// Its fingers came down on the thing: it goes up from there and looks at it anew.
    on_top: bool,
    /// Since when the hand has been sent all the way down to the thing.
    down_s: Option<f64>,
    size: Option<Size>,
    /// Height of the grip above the floor while it holds the thing.
    held_m: f64,
    /// How far down the hand pointed as it took it: so the thing stands upright again.
    held_rad: f64,
    /// How far the hand lagged before it went down with the thing.
    lag_m: f64,
    tries: u32,
    falls: u32,
    waits: u32,
    wait_until_s: f64,
    /// How it will have ended once the thing is down.
    ends: Outcome,
    outcome: Option<Outcome>,
}

impl Fetch {
    /// What lies near `near` is to come to `home`, both on navigation's map.
    pub fn new(near: [f64; 2], home: [f64; 2], time_s: f64) -> Self {
        Self {
            near,
            home,
            facing_rad: None,
            in_line: false,
            table_m: None,
            top_m: None,
            on_floor: false,
            off_table: false,
            stand: None,
            beside_rad: None,
            faces_rad: None,
            mapped_s: f64::NEG_INFINITY,
            dropped: false,
            let_go: false,
            yielded_s: 0.0,
            stood_s: 0.0,
            gives_way_until_s: 0.0,
            leads: Vec::new(),
            below: Vec::new(),
            others: Vec::new(),
            stage: Stage::Going,
            since_s: time_s,
            there_s: None,
            at: Vec3::ZERO,
            seen_s: time_s,
            sightings: 0,
            points: Vec::new(),
            pictures: 0,
            grasp: None,
            draws: None,
            drew: 0,
            on_top: false,
            down_s: None,
            size: None,
            held_m: 0.0,
            held_rad: FRAC_PI_2,
            lag_m: 0.0,
            tries: 0,
            falls: 0,
            waits: 0,
            wait_until_s: time_s,
            ends: Outcome::Brought,
            outcome: None,
        }
    }

    /// It is to face this way on the map as it puts the thing down, and to leave alone what stands at `others`.
    pub fn in_row(mut self, facing_rad: f64, others: Vec<[f64; 2]>) -> Self {
        self.facing_rad = Some(facing_rad);
        self.others = others;
        self
    }

    /// Where on the map the thing was last, as far as it knows.
    pub fn near(&self) -> [f64; 2] {
        self.near
    }

    /// What it is doing.
    pub fn stage(&self) -> Stage {
        self.stage
    }

    /// How it ended, once it is over.
    pub fn outcome(&self) -> Option<Outcome> {
        self.outcome
    }

    /// What it measured of the thing.
    pub fn size(&self) -> Option<Size> {
        self.size
    }

    /// Attempts at taking it that failed.
    pub fn tries(&self) -> u32 {
        self.tries
    }

    /// Whether it needs the camera now.
    pub fn looks(&self) -> bool {
        matches!(
            self.stage,
            Stage::Going | Stage::Searching | Stage::Approaching | Stage::Measuring
        )
    }

    /// Whether a point in the body's frame is of the thing in the hand, which is at `grip_m` there.
    pub fn is_held(&self, point: Vec3, grip_m: Vec3) -> bool {
        let off = point - grip_m;
        self.held() && off.truncate().length() < HELD_M && off.z.abs() < 0.06 + self.held_m
    }

    /// It stands again after a fall at `at` on the map, its fingers `gap_m` open: what it held it still
    /// holds, or it lies there.
    pub fn fell(&mut self, at: [f64; 2], gap_m: f64, time_s: f64) {
        if self.outcome.is_some() {
            return;
        }
        self.falls += 1;
        if self.held() && gap_m > EMPTY_M {
            self.enter(Stage::Returning, time_s);
        } else {
            // It may have thrown over what it was just letting go of.
            let lets_go = matches!(self.stage, Stage::Releasing | Stage::Leaving);
            if self.held() || lets_go {
                self.near = at;
                self.only_floor();
                self.dropped = true;
                self.let_go = lets_go;
                self.leads.clear();
                self.below.clear();
            }
            self.enter(
                if self.dropped {
                    Stage::Searching
                } else {
                    Stage::Going
                },
                time_s,
            );
        }
        if self.falls >= MOST_FALLS {
            self.end(Outcome::Fell, time_s);
        }
    }

    /// Whether it holds the thing, as far as it knows.
    fn held(&self) -> bool {
        matches!(
            self.stage,
            Stage::Lifting | Stage::Returning | Stage::Placing | Stage::Setting
        )
    }

    fn enter(&mut self, stage: Stage, time_s: f64) {
        self.stage = stage;
        self.in_line = false;
        self.since_s = time_s;
        self.there_s = None;
        self.down_s = None;
        self.yielded_s = 0.0;
        self.seen_s = time_s;
        self.sightings = 0;
        self.points.clear();
        self.pictures = 0;
    }

    fn end(&mut self, outcome: Outcome, time_s: f64) {
        self.outcome = Some(outcome);
        self.enter(Stage::Over, time_s);
    }

    /// Whether it waits once more for a way to clear.
    fn waits(&mut self, time_s: f64) -> bool {
        let again = self.waits < MOST_WAITS;
        if again {
            self.waits += 1;
            self.wait_until_s = time_s + WAIT_S;
            self.since_s = self.wait_until_s;
        }
        again
    }

    /// Takes in what stands or lies ahead of it on the floor.
    fn look_for_dropped(&mut self, senses: &Senses) {
        let Some(points) = senses.picture else {
            return;
        };
        let body = senses.body;
        let ahead = Quat::from_rotation_z(body.heading_rad()) * Vec3::X * DROPPED_AHEAD_M;
        let around = body.position_m + ahead;
        let points = in_odometry(senses, points);
        let eye = body.position_m;
        let found =
            [false, true].map(|beside| find(&points, around, DROPPED_M, eye, &[], None, beside));
        for Found {
            middle: at,
            against,
            ..
        } in found.into_iter().flatten()
        {
            take_in(&mut self.leads, at, against);
        }
    }

    /// Now that it knows where it is, leaves out what it has brought, and what it saw only once.
    fn sort_leads(&mut self, senses: &Senses) {
        let others: Vec<Vec3> = self.others.iter().map(|at| senses.off_map(*at)).collect();
        let mut leads = std::mem::take(&mut self.leads);
        leads.retain(|lead| {
            let near_m = other_m(lead.against.is_some());
            let is_near = |other: &Vec3| (*other - lead.at).truncate().length() < near_m;
            let stands =
                (lead.against).is_none_or(|way| self.stand_before(senses, lead.at, way).is_some());
            lead.times > 1 && stands && !others.iter().any(is_near)
        });
        // Seen both ways it lies against something.
        let beside: Vec<Vec3> = (leads.iter().filter(|lead| lead.against.is_some()))
            .map(|lead| lead.at)
            .collect();
        leads.retain(|lead| {
            let is_near = |at: &Vec3| (*at - lead.at).truncate().length() < TRACK_M;
            lead.against.is_some() || !beside.iter().any(is_near)
        });
        // What stands by itself first.
        let after = |lead: &Lead| (lead.against.is_some(), senses.away_m(lead.at));
        leads.sort_by(|a, b| after(b).partial_cmp(&after(a)).unwrap_or(Ordering::Equal));
        self.leads = leads;
    }

    /// Another attempt from `stage` on, or the end.
    fn again(&mut self, stage: Stage, time_s: f64) {
        if !self.leads.is_empty() && matches!(stage, Stage::Going | Stage::Approaching) {
            // It was not that one.
            self.enter(Stage::Searching, time_s);
            return;
        }
        self.tries += 1;
        if self.tries >= MOST_TRIES {
            self.end(Outcome::Lost, time_s);
        } else {
            self.enter(stage, time_s);
        }
    }

    /// Takes in the sensors, sends the arm, and says where the body goes. Where it steers by itself it stands while
    /// someone is in its way, as navigation does.
    pub fn step(&mut self, senses: &Senses, arm: &mut Arm) -> Go {
        let go = self.act(senses, arm);
        self.let_pass(go, senses.map, senses.time_s)
    }

    /// Stands where going on would take it into someone, and steps back if they do not get past it either.
    pub(crate) fn let_pass(&mut self, go: Go, map: &Nav, now_s: f64) -> Go {
        let Go::Walk([ahead, left, turn]) = go else {
            return go;
        };
        let blocked = [ahead, left] != [0.0; 2] && map.walks_into([ahead, left]);
        if !blocked && now_s >= self.gives_way_until_s {
            self.stood_s = 0.0;
            return go;
        }
        if self.yielded_s < YIELD_S {
            self.yielded_s += DT_S;
            self.stood_s += DT_S;
            self.since_s += DT_S;
            self.seen_s += DT_S;
            if self.stood_s > STANDS_OFF_S
                && (map.nearest_mover_m() < GIVES_WAY_M || map.comes_against([ahead, left]))
                && map.may_step_back(STEP_BACK_M_S)
            {
                self.gives_way_until_s = now_s + GIVES_WAY_S;
                return Go::Walk([-STEP_BACK_M_S, 0.0, 0.0]);
            }
        }
        Go::Walk([0.0, 0.0, turn])
    }

    fn act(&mut self, senses: &Senses, arm: &mut Arm) -> Go {
        let now_s = senses.time_s;
        let for_s = now_s - self.since_s;
        if arm.is_there() {
            self.there_s.get_or_insert(now_s);
        } else {
            self.there_s = None;
        }
        // How long the arm has been where it was sent; at first it has not been sent.
        let there_s = self
            .there_s
            .map_or(0.0, |from_s| now_s - from_s)
            .min(for_s - 0.02);
        if now_s < self.wait_until_s {
            return STAND;
        }
        match self.stage {
            Stage::Going => {
                let place = senses.off_map(self.near);
                let away_m = senses.away_m(place);
                self.look_for_table(senses);
                arm.go(if away_m < NEAR_M + AROUND_M {
                    self.looking(1.0)
                } else {
                    arm::STOWED
                });
                arm.open(0.0);
                if self.sees(senses, place, AROUND_M) && senses.away_m(self.at) < NEAR_M {
                    self.go_up(senses);
                } else if self.stand.map_or(away_m < STOP_M, |stand| {
                    senses.away_m(senses.off_map(stand.behind())) < ROUND_NEAR_M
                }) {
                    self.enter(Stage::Searching, now_s);
                } else if for_s > 0.5 {
                    match senses.nav {
                        nav::State::Idle | nav::State::Walking => {}
                        _ if away_m < NEAR_M => self.enter(Stage::Searching, now_s),
                        _ if self.waits(now_s) => return STAND,
                        _ => self.end(Outcome::NoWay, now_s),
                    }
                }
                Go::To(self.stand.map_or(self.near, |stand| stand.behind()))
            }
            Stage::Searching => {
                let place = senses.off_map(self.near);
                self.look_for_table(senses);
                arm.go(
                    if self.table_m.is_some() && (0.5 * LOOK_S..LOOK_S).contains(&for_s) {
                        // Not on the table: it may lie right below.
                        looking(senses.to_level(place).x)
                    } else {
                        self.looking(0.9)
                    },
                );
                if self.dropped {
                    self.look_for_dropped(senses);
                    if for_s > LOOK_ROUND[0] {
                        self.dropped = false;
                        self.near = [senses.pose.x_m, senses.pose.y_m];
                        self.sort_leads(senses);
                        self.enter(Stage::Searching, now_s);
                        if self.leads.is_empty() && self.let_go {
                            self.near = self.home;
                            self.enter(Stage::Going, now_s);
                        }
                        self.let_go = false;
                    }
                } else if let Some(lead) = self.leads.pop() {
                    self.at = lead.at;
                    self.beside_rad = lead.against.map(|way| to_map_rad(senses, way));
                    self.go_up(senses);
                } else if self.sees(senses, place, AROUND_M) {
                    self.go_up(senses);
                } else if let Some(lead) = self.lead_below(senses, place, for_s) {
                    // Nothing on the table, but that.
                    self.only_floor();
                    self.off_table = true;
                    self.leads.push(lead);
                } else if self.table_m.is_some() && for_s > LOOK_S + LOOK_ROUND[0] {
                    // It may have fallen off.
                    self.only_floor();
                    self.off_table = true;
                    self.enter(Stage::Searching, now_s);
                } else if self.table_m.is_none() && for_s > LOOK_ROUND[0] {
                    self.end(Outcome::NotFound, now_s);
                }
                if self.table_m.is_some() && for_s < LOOK_S {
                    let level = senses.to_level(place);
                    let turn = (1.5 * level.y.atan2(level.x)).clamp(-0.6, 0.6);
                    return Go::Walk([0.0, 0.0, turn]);
                }
                Go::Walk([0.0, 0.0, LOOK_ROUND[1]])
            }
            Stage::Rounding => self.round(senses, arm),
            Stage::Approaching => self.approach(senses, arm),
            Stage::Measuring => {
                let level = senses.to_level(self.at);
                let over = |up_m: f64| {
                    let up = self.surface_m(senses) - senses.body.position_m.z + up_m;
                    arm::reach(Vec3::new(level.x - 0.05, level.y, up), 1.35, 0.0)
                };
                let least_m = if self.table_m.is_some() { 0.24 } else { 0.34 };
                match [0.34, 0.29, least_m].into_iter().find_map(over) {
                    Some(pose) => arm.go(pose),
                    None => self.again(Stage::Approaching, now_s),
                }
                if let Some(points) = senses.picture.filter(|_| there_s > 0.4) {
                    let points = self.on_surface(senses, in_odometry(senses, points));
                    self.points.extend(points);
                    self.pictures += 1;
                    if self.pictures >= PICTURES {
                        self.measure(senses);
                    }
                }
                STAND
            }
            Stage::Reaching
            | Stage::Drawing
            | Stage::Lowering
            | Stage::Closing
            | Stage::Lifting => {
                self.take(senses, arm, there_s);
                STAND
            }
            Stage::Returning => {
                if self.table_m.is_some() {
                    arm.go_gently(carrying_at(self.held_rad));
                } else {
                    arm.go(carrying());
                }
                if senses.gap_m < EMPTY_M {
                    // It lies somewhere behind.
                    self.near = [senses.pose.x_m, senses.pose.y_m];
                    self.again(Stage::Going, now_s);
                    STAND
                } else if let Some(back) = self.back_away(senses) {
                    back
                } else {
                    self.bring(senses)
                }
            }
            Stage::Placing | Stage::Setting | Stage::Releasing | Stage::Leaving => {
                self.put_down(senses, arm, there_s);
                STAND
            }
            Stage::Over => STAND,
        }
    }

    /// Whether the last pictures show a thing within `radius_m` of `around`; it is then at
    /// [`Self::at`].
    fn sees(&mut self, senses: &Senses, around: Vec3, radius_m: f64) -> bool {
        let Some(points) = senses.picture else {
            return false;
        };
        let points = in_odometry(senses, points);
        self.see_table(senses, &points, around);
        let points = self.on_surface(senses, points);
        let others: Vec<Vec3> = self.others.iter().map(|at| senses.off_map(*at)).collect();
        let eye = senses.body.position_m;
        let found = find(
            &points,
            around,
            radius_m,
            eye,
            &others,
            self.table_m.map(|_| self.surface_m(senses)),
            false,
        )
        .filter(|found| {
            // Looking on the floor by a table: not the table.
            let raised = || senses.map.raised_m(senses.on_map(found.middle), 0.1);
            !self.off_table || raised().is_none()
        })
        .or_else(|| {
            let looks = self.stage == Stage::Searching || self.faces_rad.is_some();
            (self.table_m.is_none() && looks)
                .then(|| self.find_beside(senses, &points, around, radius_m, &others))?
        })
        .filter(|found| {
            self.sightings == 0 || (found.middle - self.at).truncate().length() < TRACK_M
        });
        match found {
            Some(found) => {
                self.beside_rad = found.against.map(|way| to_map_rad(senses, way));
                self.at = found.middle;
                self.seen_s = senses.time_s;
                self.sightings += 1;
            }
            None => self.sightings = 0,
        }
        self.sightings >= 2
    }

    /// What lies there against something high.
    fn find_beside(
        &self,
        senses: &Senses,
        points: &[Vec3],
        around: Vec3,
        radius_m: f64,
        others: &[Vec3],
    ) -> Option<Found> {
        let eye = senses.body.position_m;
        // Of someone's shoe before their leg the map has nothing.
        find(points, around, radius_m, eye, others, None, true).filter(|found| {
            let way = found.against.unwrap_or(Vec3::ZERO);
            self.stand_before(senses, found.middle, way).is_some()
        })
    }

    /// While it looks for the thing on a table: what lies on the floor against that.
    fn look_beside(&mut self, senses: &Senses, place: Vec3) {
        let Some(points) = senses.picture else {
            return;
        };
        let points = in_odometry(senses, points);
        let others: Vec<Vec3> = self.others.iter().map(|at| senses.off_map(*at)).collect();
        if let Some(found) = self.find_beside(senses, &points, place, AROUND_M, &others) {
            take_in(&mut self.below, found.middle, found.against);
        }
    }

    /// Once it has looked at the table for a while: what it has seen most often on the floor against that.
    fn lead_below(&mut self, senses: &Senses, place: Vec3, for_s: f64) -> Option<Lead> {
        self.table_m?;
        self.look_beside(senses, place);
        if for_s < LOOK_S {
            return None;
        }
        let most = (self.below.iter().enumerate()).max_by_key(|(_, lead)| lead.times)?;
        let (index, times) = (most.0, most.1.times);
        (times >= BELOW_TIMES).then(|| self.below.swap_remove(index))
    }

    /// Where to stand before something at `at` that lies against something high, which is `way` from there and on the map.
    fn stand_before(&self, senses: &Senses, at: Vec3, way: Vec3) -> Option<Stand> {
        // The map may not have all of it yet.
        let is_high = |m: f64| (senses.map.raised_m(senses.on_map(at + way * m), 0.1)).is_some();
        if !is_high(AGAINST_M) && !is_high(1.5 * AGAINST_M) {
            return None;
        }
        (senses.map).stand_facing(senses.on_map(at), to_map_rad(senses, way))
    }

    /// Where to stand to take what is at `at` on the map, from a table or from beside something high.
    fn stand_for(&self, senses: &Senses, at: [f64; 2]) -> Option<Stand> {
        match self.faces_rad {
            Some(facing_rad) => senses.map.stand_facing(at, facing_rad),
            None => senses.map.stand_by(at),
        }
    }

    fn only_floor(&mut self) {
        (self.table_m, self.stand, self.on_floor) = (None, None, true);
    }

    fn maps_again(&mut self, senses: &Senses) -> bool {
        let again = senses.time_s - self.mapped_s >= MAPS_S;
        if again {
            self.mapped_s = senses.time_s;
        }
        again
    }

    /// Finds out from the map whether the place is on a table, and where to stand by it.
    fn look_for_table(&mut self, senses: &Senses) {
        if self.on_floor || !self.maps_again(senses) {
            return;
        }
        let raised = senses.map.raised_m(self.near, TOLD_M);
        self.table_m = raised.filter(|m| (TABLES_M[0]..TABLES_M[1]).contains(m));
        self.stand = self.table_m.and_then(|_| {
            let is_same = |new: &Stand| {
                let [old, new] = [self.stand?, *new].map(|stand| stand.behind());
                ((old[0] - new[0]).hypot(old[1] - new[1]) < SAME_M).then_some(self.stand?)
            };
            let new = senses.map.stand_by(self.near)?;
            Some(is_same(&new).unwrap_or(new))
        });
    }

    /// It sees the thing: on the floor it walks up to it, to a table it goes from the side where the arm reaches it.
    fn go_up(&mut self, senses: &Senses) {
        self.stand = None;
        if self.table_m.is_none() {
            let at = senses.on_map(self.at);
            // From further off there seems to be a gap between it and what it lies against.
            let has_room = |way: &f64| senses.map.stand_facing(at, *way).is_some();
            let mapped = || senses.map.way_to_raised_rad(at, NEXT_TO_M);
            self.faces_rad = self.beside_rad.or_else(|| mapped().filter(has_room));
        } else {
            self.faces_rad = None;
        }
        if self.table_m.is_some() || self.faces_rad.is_some() {
            self.stand = self.stand_for(senses, senses.on_map(self.at));
            if self.stand.is_some() {
                self.enter(Stage::Rounding, senses.time_s);
                return;
            }
            if self.faces_rad.take().is_some() {
                // No room there: it may see it better, or something else.
                self.enter(Stage::Searching, senses.time_s);
                return;
            }
            // Out of the arm's reach from everywhere.
            self.end(Outcome::NoWay, senses.time_s);
            return;
        }
        self.enter(Stage::Approaching, senses.time_s);
    }

    /// Now that it sees where on the table the thing is: whether it has to go there from another side.
    fn stands_wrong(&mut self, senses: &Senses) -> bool {
        let Some(old) = self.stand else {
            return false;
        };
        let at = senses.on_map(self.at);
        // Nearer it does not turn back any more.
        let is_far = senses.away_m(self.at) > old.ahead_m + 0.5 * old.behind_m;
        let blocked = is_far && self.maps_again(senses) && !senses.map.has_room(&old);
        if !blocked && (at[0] - old.at[0]).hypot(at[1] - old.at[1]) < MOVED_M {
            return false;
        }
        let Some(new) = self.stand_for(senses, at) else {
            return false;
        };
        self.stand = Some(new);
        wrap(new.facing_rad - old.facing_rad).abs() > TURNS_RAD
    }

    fn round(&mut self, senses: &Senses, arm: &mut Arm) -> Go {
        let now_s = senses.time_s;
        arm.go(self.looking(1.0));
        let Some(stand) = self.stand else {
            self.enter(Stage::Going, now_s);
            return STAND;
        };
        if self.maps_again(senses) && !senses.map.has_room(&stand) {
            // By now it has seen more of the table.
            if let Some(stand) = self.stand_for(senses, stand.at) {
                self.stand = Some(stand);
                self.since_s = now_s;
                return STAND;
            }
        }
        let behind = stand.behind();
        let away_m = (behind[0] - senses.pose.x_m).hypot(behind[1] - senses.pose.y_m);
        let walks = now_s - self.since_s < 0.5
            || matches!(senses.nav, nav::State::Idle | nav::State::Walking);
        if walks && away_m > ROUND_NEAR_M {
            return Go::To(behind);
        }
        if away_m > NEAR_M {
            if !self.waits(now_s) {
                self.end(Outcome::NoWay, now_s);
            }
            return STAND;
        }
        let at = senses.off_map(stand.at);
        self.enter(Stage::Approaching, now_s);
        self.at = Vec3::new(at.x, at.y, self.surface_m(senses));
        STAND
    }

    /// How high the table is as the camera sees it, for the map blurs its edges: where most points are.
    fn see_table(&mut self, senses: &Senses, points: &[Vec3], around: Vec3) {
        const BAND_M: f64 = 0.02;
        let Some(table_m) = self.table_m else {
            self.top_m = None;
            return;
        };
        let mapped = senses.floor_m + table_m;
        let heights: Vec<f64> = points
            .iter()
            .filter(|at| (**at - around).truncate().length() < AROUND_M)
            .map(|at| at.z)
            .filter(|z| (z - mapped).abs() < BLUR_M)
            .collect();
        let near = |z: f64| {
            heights
                .iter()
                .copied()
                .filter(move |at| (at - z).abs() < BAND_M)
        };
        let steps = (2.0 * BLUR_M / BAND_M).round() as i32;
        let most = (0..=steps)
            .map(|step| mapped - BLUR_M + BAND_M * f64::from(step))
            .map(|z| (near(z).count(), z))
            .max_by_key(|(count, _)| *count);
        if let Some((count, z)) = most.filter(|(count, _)| *count > TABLE_POINTS) {
            let top_m = near(z).sum::<f64>() / count as f64 - senses.floor_m;
            // Far more of the table than of the thing is to be seen, but not from close above.
            if self.stage != Stage::Approaching || self.top_m.is_none() {
                self.top_m = Some(top_m);
            }
        }
    }

    /// The height of what the thing stands on, in the odometry's frame.
    fn surface_m(&self, senses: &Senses) -> f64 {
        senses.floor_m
            + self
                .table_m
                .map_or(0.0, |table_m| self.top_m.unwrap_or(table_m))
    }

    /// Of the points those on the table and just above it, if the thing is on one.
    fn on_surface(&self, senses: &Senses, mut points: Vec<Vec3>) -> Vec<Vec3> {
        if self.table_m.is_some() {
            let surface_m = self.surface_m(senses);
            points.retain(|at| (-0.04..MOST_M + 0.05).contains(&(at.z - surface_m)));
        }
        points
    }

    /// See [`looking`]; onto a table from higher up.
    fn looking(&self, ahead_m: f64) -> Pose {
        let Some(table_m) = self.table_m else {
            return looking(ahead_m);
        };
        // As far back as the shoulder turns.
        (0..8)
            .find_map(|further| {
                let hand = Vec3::new(0.24 + 0.04 * f64::from(further), 0.0, HIGH_M);
                let down_m = HIGH_M + STANDS_M - table_m;
                let pitch = down_m.atan2(ahead_m.max(0.3) - hand.x).clamp(0.3, 1.45);
                let pitch = (pitch / 0.1).round() * 0.1;
                arm::reach(hand, pitch, 0.0)
            })
            .unwrap_or(looking(ahead_m))
    }

    fn approach(&mut self, senses: &Senses, arm: &mut Arm) -> Go {
        let now_s = senses.time_s;
        arm.go(self.looking(senses.to_level(self.at).x));
        arm.open(0.0);
        let around = self.at;
        let sees = self.sees(senses, around, TRACK_M);
        self.at = Vec3::new(self.at.x, self.at.y, self.surface_m(senses));
        if sees && self.stands_wrong(senses) {
            self.enter(Stage::Rounding, now_s);
            return STAND;
        }
        let turns = |stand: Stand| wrap(stand.facing_rad - senses.pose.yaw_rad).abs() > TURNS_RAD;
        if self.stand.is_some_and(turns) && now_s - self.since_s < TURN_S {
            // It does not look there yet.
            self.seen_s = now_s;
        }
        if now_s - self.seen_s > UNSEEN_S || now_s - self.since_s > APPROACH_S {
            self.near = senses.on_map(self.at);
            self.again(Stage::Going, now_s);
            return STAND;
        }
        let go = match &self.stand {
            Some(stand) => walk_to(senses, self.at, stand),
            None => walk_up(senses, self.at),
        };
        // Its head may stand against the table before it is quite there.
        let reaches = |stand: &Stand| {
            let level = senses.to_level(self.at);
            now_s - self.since_s > STOPPED_S
                && level.x < stand.ahead_m + 0.12
                && level.x < nav::REACH_M[1]
                && level.y.abs() < 0.12
        };
        let go = go.filter(|_| !self.stand.as_ref().is_some_and(reaches));
        match go {
            None if now_s - self.seen_s < 0.5 => {
                self.enter(Stage::Measuring, now_s);
                STAND
            }
            go => go.unwrap_or(STAND),
        }
    }

    /// Straight back from the table first, as it came: so near to it navigation finds no way.
    fn back_away(&mut self, senses: &Senses) -> Option<Go> {
        let stand = self.stand?;
        let away_m = senses.away_m(senses.off_map(stand.at));
        if away_m < stand.ahead_m + stand.behind_m && senses.time_s - self.since_s < BACK_S {
            return Some(Go::Walk([-0.2, 0.0, 0.0]));
        }
        self.stand = None;
        self.enter(Stage::Returning, senses.time_s);
        None
    }

    /// Back with it: by navigation, and the last bit so that the place is where the arm reaches.
    fn bring(&mut self, senses: &Senses) -> Go {
        let now_s = senses.time_s;
        if let Some(facing_rad) = self.facing_rad.filter(|_| !self.in_line) {
            let (sin, cos) = facing_rad.sin_cos();
            let behind = [self.home[0] - BEHIND_M * cos, self.home[1] - BEHIND_M * sin];
            let walks = now_s - self.since_s < 0.5
                || matches!(senses.nav, nav::State::Idle | nav::State::Walking);
            if walks && senses.away_m(senses.off_map(behind)) > BEHIND_NEAR_M {
                return Go::To(behind);
            }
            // If there is no way there, it goes to the place from where it can.
            self.in_line = true;
            self.since_s = now_s;
            (self.sightings, self.seen_s) = (0, now_s);
        }
        let place = senses.off_map(self.home);
        if self.in_line && self.sightings == 0 {
            // It turns to the place first: turning while it walks it would step on the others.
            let level = senses.to_level(place);
            let bearing = level.y.atan2(level.x);
            if bearing.abs() > 0.2 && now_s - self.seen_s < LAST_BIT_S {
                return Go::Walk([0.0, 0.0, (1.5 * bearing).clamp(-0.6, 0.6)]);
            }
        }
        let last_m = if self.sightings > 0 || self.facing_rad.is_some() {
            1.2
        } else {
            STOP_M
        };
        if senses.away_m(place) < last_m {
            if self.sightings == 0 {
                self.sightings = 1;
                self.seen_s = now_s;
            }
            return walk_up(senses, place)
                .filter(|_| now_s - self.seen_s < LAST_BIT_S)
                .unwrap_or_else(|| {
                    self.enter(Stage::Placing, now_s);
                    STAND
                });
        }
        self.sightings = 0;
        if now_s - self.since_s > 0.5
            && !matches!(senses.nav, nav::State::Idle | nav::State::Walking)
        {
            if senses.nav != nav::State::Arrived {
                if self.waits(now_s) {
                    return STAND;
                }
                self.ends = Outcome::NoWay;
            }
            self.enter(Stage::Placing, now_s);
        }
        Go::To(self.home)
    }

    /// From the points gathered: how to take the thing.
    fn measure(&mut self, senses: &Senses) {
        let now_s = senses.time_s;
        let eye = senses.body.position_m;
        let table_m = self.table_m.map(|_| self.surface_m(senses));
        let look = |beside| find(&self.points, self.at, 0.12, eye, &[], table_m, beside);
        let found = look(false).or_else(|| look(true).filter(|_| self.faces_rad.is_some()));
        let Some(mut found) = found else {
            self.again(Stage::Approaching, now_s);
            return;
        };
        let mut top = top_of(&found);
        let mut draws = None;
        if self.table_m.is_none() && (found.against.is_some() || top.width_m > WIDEST_M) {
            // Something is beside it: where there is room for the fingers.
            if let Some(held) = hold_of(&found) {
                found.top_m = held.middle.z;
                top = held;
            } else {
                draws = found.against.filter(|_| self.drew < MOST_DRAWS);
            }
        }
        self.draws = draws;
        self.size = Some(Size {
            width_m: top.width_m,
            length_m: top.length_m,
            height_m: found.top_m - found.floor_m,
        });
        if top.width_m > WIDEST_M && draws.is_none() {
            self.end(Outcome::TooWide, now_s);
            return;
        }
        let height = (found.top_m - DEEP_M).max(found.floor_m + LOW_M);
        let at = Vec3::new(top.middle.x, top.middle.y, height);
        // A hand that does not point straight down closes level only to its sides; a round thing would
        // turn between fingers that close at a slant.
        let closing_rad = if self.table_m.is_some() && top.round {
            let from = senses.to_body(at) - arm::SHOULDER_M;
            senses.body.heading_rad() + from.y.atan2(from.x) + FRAC_PI_2
        } else {
            top.across_rad
        };
        let mut grasp = Grasp {
            at,
            closing_rad,
            pitch_rad: FRAC_PI_2,
        };
        if let Some(way) = draws {
            let at = top.middle + way * BEHIND_TOP_M;
            grasp.at = at.with_z(found.top_m - INTO_M + arm::TIP_M);
            grasp.closing_rad = way.y.atan2(way.x);
        }
        self.held_m = height - found.floor_m;
        self.at = grasp.at;
        // From a table the same all the way up.
        let on_table = self.table_m.is_some();
        let flatter = FLATTER_RAD.into_iter().filter(|_| on_table);
        let leans = LEANS_RAD.into_iter().filter(|_| found.against.is_some());
        let more = draws.map(|_| DRAW_LEAN_RAD).into_iter();
        let pitch = (more.chain(leans).chain(PITCHES_RAD).chain(flatter)).find(|pitch_rad| {
            let grasp = Grasp {
                pitch_rad: *pitch_rad,
                ..grasp
            };
            [0.0, ABOVE_M].iter().all(|up| {
                over(senses, &grasp, *up).is_some_and(|pose| {
                    !on_table || (hand_down_rad(pose) - pitch_rad).abs() < 1.0e-6
                })
            })
        });
        if let Some(pitch_rad) = pitch {
            self.grasp = Some(Grasp { pitch_rad, ..grasp });
            self.on_top = false;
            self.enter(Stage::Reaching, now_s);
        } else {
            self.again(Stage::Approaching, now_s);
        }
    }

    /// Over it, down, closing, and up.
    fn take(&mut self, senses: &Senses, arm: &mut Arm, there_s: f64) {
        let now_s = senses.time_s;
        let Some(grasp) = self.grasp else {
            self.again(Stage::Approaching, now_s);
            return;
        };
        // How far it has drawn the thing so far.
        let drawn_m = match (self.stage, self.down_s) {
            (Stage::Drawing, Some(down_s)) => DRAW_M_S * (now_s - down_s - DOWN_S).max(0.0),
            _ => 0.0,
        };
        let up = match self.stage {
            Stage::Reaching | Stage::Lifting => ABOVE_M,
            _ if drawn_m > DRAW_M => ABOVE_M,
            _ => 0.0,
        };
        arm.open(match self.stage {
            Stage::Reaching | Stage::Lowering if self.draws.is_none() => arm::OPEN_M,
            _ => 0.0,
        });
        let drawn = self.draws.unwrap_or_default() * -drawn_m.min(DRAW_M);
        // The body sways, the thing does not.
        let hand = Grasp {
            at: grasp.at + drawn,
            ..grasp
        };
        if let Some(pose) = over(senses, &hand, up) {
            if (arm.sent() - arm::grip(&pose)).length() < DOWN_M {
                self.down_s.get_or_insert(now_s);
            }
            arm.go(pose);
        }
        let done = there_s > 0.3 || now_s - self.since_s > 4.0;
        let is_down = self.down_s.is_some_and(|down_s| now_s - down_s > DOWN_S);
        let (grip, stopped_m) = senses.stopped;
        let bumps = stopped_m > BUMPS_M[usize::from(is_down)];
        match self.stage {
            Stage::Reaching if self.on_top && there_s > 0.0 => {
                self.on_top = false;
                self.again(Stage::Approaching, now_s);
            }
            Stage::Reaching if done && now_s - self.since_s > 0.6 => {
                let draws = self.draws.is_some();
                let next = if draws {
                    Stage::Drawing
                } else {
                    Stage::Lowering
                };
                self.enter(next, now_s)
            }
            Stage::Drawing => {
                let is_over = drawn_m > DRAW_M + 0.5 * DRAW_M_S && done;
                if is_over || drawn_m > 2.0 * DRAW_M || now_s - self.since_s > DRAW_S {
                    self.drew += 1;
                    self.enter(Stage::Approaching, now_s);
                } else if bumps && drawn_m == 0.0 {
                    // It presses on it, but not so hard that it pushes itself away.
                    let is_at = senses.body.position_m + senses.body.rotation * grip;
                    self.grasp = Some(Grasp {
                        at: grasp.at.with_z(grasp.at.z.max(is_at.z - PRESS_M)),
                        ..grasp
                    });
                }
            }
            Stage::Lowering if bumps => {
                let is_at = senses.body.position_m + senses.body.rotation * grip;
                if is_at.z - grasp.at.z > ON_TOP_M {
                    self.on_top = true;
                    self.enter(Stage::Reaching, now_s);
                } else {
                    // The floor: it takes it from there, and does not push itself away.
                    self.grasp = Some(Grasp {
                        at: Vec3::new(grasp.at.x, grasp.at.y, is_at.z),
                        ..grasp
                    });
                    self.enter(Stage::Closing, now_s);
                }
            }
            Stage::Lowering if done => self.enter(Stage::Closing, now_s),
            Stage::Closing if now_s - self.since_s > 0.8 => {
                self.held_rad = if self.table_m.is_some() {
                    grasp.pitch_rad
                } else {
                    FRAC_PI_2
                };
                self.enter(Stage::Lifting, now_s)
            }
            Stage::Lifting if done => {
                if senses.gap_m > EMPTY_M {
                    self.leads.clear();
                    self.enter(Stage::Returning, now_s);
                } else {
                    self.again(Stage::Approaching, now_s);
                }
            }
            _ => {}
        }
    }

    /// Over the floor, down, letting go, and up.
    fn put_down(&mut self, senses: &Senses, arm: &mut Arm, there_s: f64) {
        let now_s = senses.time_s;
        let for_s = now_s - self.since_s;
        let goes = matches!(self.stage, Stage::Placing | Stage::Setting);
        let grasp = match self.grasp.filter(|_| !goes) {
            // Letting go the hand stays where it is, and then goes straight up.
            Some(grasp) => grasp,
            None => {
                let ahead = Quat::from_rotation_z(senses.body.heading_rad()) * Vec3::X * AHEAD_M;
                // Down until it feels the floor under the thing: the arm lags behind where it is sent.
                let up = if self.stage == Stage::Setting {
                    (ABOVE_M - SET_M_S * for_s).max(-DEEPER_M)
                } else {
                    ABOVE_M
                };
                let at = senses.body.position_m + ahead;
                Grasp {
                    at: Vec3::new(at.x, at.y, senses.floor_m + self.held_m + up),
                    closing_rad: senses.body.heading_rad() + FRAC_PI_2,
                    pitch_rad: self.held_rad,
                }
            }
        };
        let up = if self.stage == Stage::Leaving {
            ABOVE_M
        } else {
            0.0
        };
        if let Some(pose) = over(senses, &grasp, up) {
            arm.go(pose);
        }
        let done = there_s > 0.3 || for_s > 4.0;
        match self.stage {
            Stage::Placing if done && for_s > 1.0 => {
                self.enter(Stage::Setting, now_s);
                self.lag_m = senses.lag_m;
            }
            // Higher up it is the body's sway.
            Stage::Setting if ABOVE_M - SET_M_S * for_s > FLOOR_M => {
                self.lag_m += (senses.lag_m - self.lag_m) * (DT_S / SWAY_S);
            }
            Stage::Setting if senses.lag_m - self.lag_m > FEEL_M || for_s > 4.0 => {
                self.grasp = Some(Grasp {
                    at: grasp.at + Vec3::Z * senses.lag_m,
                    ..grasp
                });
                self.enter(Stage::Releasing, now_s)
            }
            Stage::Releasing => {
                arm.open(arm::OPEN_M);
                if for_s > 0.6 {
                    self.enter(Stage::Leaving, now_s);
                }
            }
            Stage::Leaving if done => {
                arm.go(arm::STOWED);
                arm.open(0.0);
                self.end(self.ends, now_s);
            }
            _ => {}
        }
    }
}

/// Walks so that `at` gets to [`AHEAD_M`] before the body; `None` once it is.
fn walk_up(senses: &Senses, at: Vec3) -> Option<Go> {
    let level = senses.to_level(at);
    let off = [level.x - AHEAD_M, level.y];
    if off[0].abs() < OFF_M[0] && off[1].abs() < OFF_M[1] {
        return None;
    }
    let far = level.x.hypot(level.y);
    let bearing = level.y.atan2(level.x);
    let turn = (1.5 * bearing).clamp(-0.6, 0.6);
    if far > 0.7 && bearing.abs() > 0.5 {
        return Some(Go::Walk([0.0, 0.0, turn]));
    }
    let left = if far > 0.7 {
        0.0
    } else {
        off[1].clamp(-0.1, 0.1)
    };
    Some(Go::Walk([(1.2 * off[0]).clamp(-0.15, 0.35), left, turn]))
}

/// Walks to where it is to stand before `at` on a table: it turns there first, and then goes ahead.
fn walk_to(senses: &Senses, at: Vec3, stand: &Stand) -> Option<Go> {
    let turn = wrap(stand.facing_rad - senses.pose.yaw_rad);
    let level = senses.to_level(at);
    // The place seen from the body as it faces there.
    let (sin, cos) = turn.sin_cos();
    let ahead_m = level.x * cos + level.y * sin - stand.ahead_m;
    let left_m = level.y * cos - level.x * sin;
    if ahead_m.abs() < OFF_M[0] && left_m.abs() < OFF_M[1] && turn.abs() < 0.12 {
        return None;
    }
    let turns = (1.5 * turn).clamp(-0.6, 0.6);
    if turn.abs() > TURNS_RAD {
        return Some(Go::Walk([0.0, 0.0, turns]));
    }
    // To the side first, so that it does not come against the table's corner.
    let ahead = if left_m.abs() > 0.12 {
        0.0
    } else {
        1.2 * ahead_m
    };
    Some(Go::Walk([
        ahead.clamp(-0.15, 0.25),
        (1.5 * left_m).clamp(-0.12, 0.12),
        turns,
    ]))
}

const STAND: Go = Go::Walk([0.0; 3]);

/// The hand high before the head, the camera on the floor `ahead_m` before the body's middle.
fn looking(ahead_m: f64) -> Pose {
    const RAISED: [f64; 2] = [-1.55, 2.3];
    const EYE_M: [f64; 2] = [0.34, 0.58];
    let pitch = EYE_M[1].atan2(ahead_m.max(0.3) - EYE_M[0]).clamp(0.5, 1.45);
    // In steps, so that the arm gets there.
    let pitch = (pitch / 0.1).round() * 0.1;
    [
        0.0,
        RAISED[0],
        RAISED[1],
        pitch - RAISED[0] - RAISED[1],
        0.0,
    ]
}

/// Holding something before the head, above what the LiDAR sees.
pub fn carrying() -> Pose {
    carrying_at(FRAC_PI_2)
}

fn carrying_at(pitch_rad: f64) -> Pose {
    arm::reach(Vec3::new(0.32, 0.0, 0.42), pitch_rad, 0.0).unwrap_or(arm::STOWED)
}

/// The pose with the hand `up_m` above a grasp, pointing down, or as nearly as it reaches.
fn over(senses: &Senses, grasp: &Grasp, up_m: f64) -> Option<Pose> {
    let at = senses.to_body(grasp.at + Vec3::Z * up_m);
    let closing = wrap(grasp.closing_rad - senses.body.heading_rad());
    let roll = arm::roll_for(at, closing);
    std::iter::once(grasp.pitch_rad)
        .chain(PITCHES_RAD)
        .find_map(|pitch| arm::reach(at, pitch, roll))
}

fn hand_down_rad(pose: Pose) -> f64 {
    pose[1] + pose[2] + pose[3]
}

/// Something has been seen at `at`, once more or for the first time.
fn take_in(leads: &mut Vec<Lead>, at: Vec3, against: Option<Vec3>) {
    let is_same = |lead: &&mut Lead| {
        (lead.at - at).truncate().length() < TRACK_M && lead.against.is_some() == against.is_some()
    };
    let times = 1;
    match leads.iter_mut().find(is_same) {
        Some(lead) => {
            *lead = Lead {
                at,
                against,
                times: lead.times + 1,
            }
        }
        None => leads.push(Lead { at, against, times }),
    }
}

fn in_odometry(senses: &Senses, points: &[Vec3]) -> Vec<Vec3> {
    let body = senses.body;
    points
        .iter()
        .map(|at| body.position_m + body.rotation * *at)
        .collect()
}

/// The direction on the map of one in the odometry's frame.
fn to_map_rad(senses: &Senses, way: Vec3) -> f64 {
    way.y.atan2(way.x) - senses.body.heading_rad() + senses.pose.yaw_rad
}

/// Something standing by itself on the floor.
#[derive(Clone, Debug)]
struct Found {
    /// Of its points from above, at the floor's height.
    middle: Vec3,
    floor_m: f64,
    top_m: f64,
    points: Vec<Vec3>,
    /// The way to something high that it lies against.
    against: Option<Vec3>,
    /// The points of that, and what is close beside them.
    beside: Vec<Vec3>,
}

/// Points this far above the floor are not of it, in metres, and how much more for the square of each
/// metre away.
const OFF_FLOOR_M: [f64; 2] = [0.010, 0.003];
/// Points of the floor, and of a thing, that it takes.
const FLOOR_POINTS: usize = 40;
const LEAST_POINTS: usize = 5;
/// Points so far below a thing's highest still are of its top, in metres.
const TOP_M: f64 = 0.010;

/// The table is this near to where the map has it, up or down, in metres.
const TABLE_OFF_M: f64 = 0.03;

/// The thing nearest to `around`, at most `radius_m` away, seen from near `eye`; none of `others`. It stands on the
/// floor, or on a table about `table_m` high. `beside`: only what lies against something high, which is not a part of it.
fn find(
    points: &[Vec3],
    around: Vec3,
    radius_m: f64,
    eye: Vec3,
    others: &[Vec3],
    table_m: Option<f64>,
    beside: bool,
) -> Option<Found> {
    let off = |at: Vec3| (at - around).truncate().length();
    let near: Vec<Vec3> = points
        .iter()
        .copied()
        .filter(|at| off(*at) < radius_m + 0.3)
        .collect();
    let floor = match table_m {
        // From close above there may be more to see of the thing's top than of the table.
        Some(table_m) => {
            let low = |at: &Vec3| (at.z - table_m).abs() < TABLE_OFF_M;
            let low: Vec<Vec3> = near.iter().copied().filter(low).collect();
            floor_of(&low, around)?
        }
        None => floor_of(&near, around)?,
    };
    let height =
        |at: Vec3| at.z - (floor[0] + floor[1] * (at.x - around.x) + floor[2] * (at.y - around.y));
    let away = |at: Vec3| (at - eye).length();
    let mut left: Vec<Vec3> = near
        .into_iter()
        .filter(|at| height(*at) > OFF_FLOOR_M[0] + OFF_FLOOR_M[1] * away(*at).powi(2))
        .collect();
    let tall: Vec<Vec3> = (left.iter().copied())
        .filter(|at| beside && height(*at) > MOST_M)
        .collect();
    let mut out = Vec::new();
    if beside {
        let cell = |at: &Vec3| [at.x, at.y].map(|along| (along / BESIDE_M).floor() as i32);
        let cells: BTreeSet<[i32; 2]> = tall.iter().map(cell).collect();
        let is_by = |cells: &BTreeSet<[i32; 2]>, at: &Vec3| {
            let [x, y] = cell(at);
            let around = |at: i32| at - BESIDE_CELLS..=at + BESIDE_CELLS;
            around(x).any(|x| around(y).any(|y| cells.contains(&[x, y])))
        };
        let sides: Vec<(Side, BTreeSet<[i32; 2]>)> = (sides_of(&tall, eye).into_iter())
            .map(|(side, of_it)| (side, of_it.iter().map(cell).collect()))
            .collect();
        (out, left) = left.into_iter().partition(|at| {
            if !is_by(&cells, at) {
                return false;
            }
            let least_m = OUT_M[0] + OUT_M[1] * away(*at).powi(2);
            let mut stands_out = false;
            for (side, _) in sides.iter().filter(|(_, cells)| is_by(cells, at)) {
                let out_m = side.out_m(*at);
                if out_m.abs() < least_m {
                    return true;
                }
                stands_out |= out_m > 0.0;
            }
            !stands_out || height(*at) > MOST_M
        });
    }
    let mut best: Option<Found> = None;
    while let Some(first) = left.pop() {
        // What hangs together with it.
        let mut group = vec![first];
        let mut next = 0;
        while next < group.len() {
            let from = group[next];
            let link = (2.2 * PIXEL_RAD * away(from)).max(0.012);
            next += 1;
            left.retain(|at| {
                let joins = (*at - from).length() < link;
                if joins {
                    group.push(*at);
                }
                !joins
            });
        }
        let top = group.iter().map(|at| height(*at)).fold(0.0, f64::max);
        let (low, high) = group.iter().fold(
            (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY)),
            |(low, high), at| (low.min(*at), high.max(*at)),
        );
        let middle = (low + high) * 0.5;
        if group.len() < LEAST_POINTS
            || top > if beside { MOST_M - LOWER_M } else { MOST_M }
            || (high - low).truncate().max_element() > MOST_M
            || off(middle) > radius_m
            || others
                .iter()
                .any(|at| (*at - middle).truncate().length() < other_m(beside))
            || best
                .as_ref()
                .is_some_and(|best| off(best.middle) < off(middle))
        {
            continue;
        }
        let against = way_to(&tall, middle);
        if beside && against.is_none() {
            continue;
        }
        let floor_m = middle.z - height(middle);
        // The middle of what is near the highest point, for that is one of the noise.
        let mut heights: Vec<f64> = (group.iter().map(|at| height(*at)))
            .filter(|height| *height > top - TOP_M)
            .collect();
        heights.sort_by(f64::total_cmp);
        let top = heights[heights.len() / 2];
        best = Some(Found {
            middle: Vec3::new(middle.x, middle.y, floor_m),
            floor_m,
            top_m: floor_m + top,
            points: group,
            against,
            beside: Vec::new(),
        });
    }
    best.map(|best| Found {
        beside: out,
        ..best
    })
}

/// A flat side of something high.
#[derive(Clone, Copy, Debug)]
struct Side {
    /// Towards where it is seen from.
    normal: Vec3,
    at: Vec3,
}

impl Side {
    /// How far something stands out from it.
    fn out_m(&self, at: Vec3) -> f64 {
        (at - self.at).dot(self.normal)
    }

    /// Through three points, if it is steep.
    fn through([a, b, c]: [Vec3; 3], eye: Vec3) -> Option<Self> {
        let normal = (b - a).cross(c - a);
        if normal.length() < 1.0e-4 {
            return None;
        }
        let normal = normal.normalize();
        let normal = normal * (eye - a).dot(normal).signum();
        (normal.z.abs() < SIDE_LEAN).then_some(Self { normal, at: a })
    }

    /// The one that fits `points` best, which are near this one.
    fn fitted(&self, points: &[Vec3]) -> Option<Self> {
        let middle = points.iter().copied().sum::<Vec3>() / points.len() as f64;
        let along = Vec3::Z.cross(self.normal).normalize();
        let up = self.normal.cross(along);
        // Out over along and up.
        let (mut aa, mut au, mut uu, mut ao, mut uo) = (1.0e-6, 0.0, 1.0e-6, 0.0, 0.0);
        for at in points {
            let off = *at - middle;
            let (a, u, o) = (off.dot(along), off.dot(up), off.dot(self.normal));
            aa += a * a;
            au += a * u;
            uu += u * u;
            ao += a * o;
            uo += u * o;
        }
        let of = aa * uu - au * au;
        let (by_a, by_u) = ((ao * uu - uo * au) / of, (uo * aa - ao * au) / of);
        let normal = (self.normal - along * by_a - up * by_u).normalize();
        (normal.z.abs() < SIDE_LEAN).then_some(Self { normal, at: middle })
    }
}

/// The flat sides among the points of what is high, seen from near `eye`, each with its points: first that with most.
fn sides_of(tall: &[Vec3], eye: Vec3) -> Vec<(Side, Vec<Vec3>)> {
    const TRIES: u64 = 80;
    const SAMPLE: usize = 300;
    const UP_M: f64 = 0.02;
    let is_on = |side: &Side, at: &Vec3| {
        side.out_m(*at).abs() < 0.5 * (OUT_M[0] + OUT_M[1] * (*at - eye).length_squared())
    };
    let mut picks = SplitMix64(1);
    // Not its top, of which there may be far more to see: close by a side goes on higher up.
    let cell = |at: &Vec3| [at.x, at.y].map(|along| (along / UP_M).floor() as i32);
    let mut highest = BTreeMap::new();
    for at in tall {
        let high = highest.entry(cell(at)).or_insert(at.z);
        *high = at.z.max(*high);
    }
    let goes_on = |at: &Vec3| {
        let [x, y] = cell(at);
        let higher = |x, y| (highest.get(&[x, y])).is_some_and(|high| *high > at.z + UP_M);
        (x - 1..=x + 1).any(|x| (y - 1..=y + 1).any(|y| higher(x, y)))
    };
    let mut left: Vec<Vec3> = tall.iter().copied().filter(goes_on).collect();
    let mut sides = Vec::new();
    while sides.len() < MOST_SIDES && left.len() >= SIDE_POINTS {
        let some: Vec<Vec3> = (left.iter().copied())
            .step_by(left.len().div_ceil(SAMPLE))
            .collect();
        let count = |side: &Side| some.iter().filter(|at| is_on(side, at)).count();
        let best = (0..TRIES)
            .filter_map(|_| {
                let pick = [(); 3].map(|()| left[(picks.uniform() * left.len() as f64) as usize]);
                let side = Side::through(pick, eye)?;
                Some((count(&side), side))
            })
            .max_by_key(|(count, _)| *count);
        let Some((_, side)) = best else {
            break;
        };
        let near: Vec<Vec3> = (left.iter().copied())
            .filter(|at| is_on(&side, at))
            .collect();
        let side = side.fitted(&near).unwrap_or(side);
        let (of_it, others): (Vec<Vec3>, Vec<Vec3>) =
            left.into_iter().partition(|at| is_on(&side, at));
        left = others;
        if of_it.len() < SIDE_POINTS {
            break;
        }
        let along = Vec3::Z.cross(side.normal).normalize();
        let range_m = |over: Vec3| {
            let along = || of_it.iter().map(|at| at.dot(over));
            along().fold(f64::NEG_INFINITY, f64::max) - along().fold(f64::INFINITY, f64::min)
        };
        // Through the edge of a top go planes that lean in every way.
        if range_m(along) > SIDE_M[0] && range_m(Vec3::Z) > SIDE_M[1] {
            sides.push((side, of_it));
        }
    }
    sides
}

/// How near another thing has to be to where something is seen to be that; what stands in the row lies against nothing.
fn other_m(beside: bool) -> f64 {
    if beside {
        0.5 * OTHER_M
    } else {
        OTHER_M
    }
}

/// The way from `middle` to the nearest of something high.
fn way_to(tall: &[Vec3], middle: Vec3) -> Option<Vec3> {
    let sum: Vec3 = tall
        .iter()
        .map(|at| (*at - middle).truncate().extend(0.0))
        .filter(|off| off.length() < AGAINST_M)
        // The nearest count most.
        .map(|off| off / off.length().max(0.01).powi(5))
        .sum();
    (sum.length() > 0.0).then(|| sum.normalize())
}

/// The floor around a place as a plane: its height there, and its rise along x and y.
fn floor_of(points: &[Vec3], around: Vec3) -> Option<[f64; 3]> {
    const BAND_M: f64 = 0.02;
    // The height that most points have.
    let mut bands = BTreeMap::new();
    for at in points {
        *bands.entry((at.z / BAND_M).round() as i64).or_insert(0) += 1;
    }
    let (band, _) = bands
        .iter()
        .max_by_key(|(band, count)| (**count, std::cmp::Reverse(**band)))?;
    let mut floor = [*band as f64 * BAND_M, 0.0, 0.0];
    for _ in 0..4 {
        let (mut a, mut b, mut n) = ([[0.0; 3]; 3], [0.0; 3], 0);
        for at in points {
            let row = [1.0, at.x - around.x, at.y - around.y];
            let is = floor[0] + floor[1] * row[1] + floor[2] * row[2];
            if (at.z - is).abs() > 0.012 {
                continue;
            }
            for (a, (b, left)) in a.iter_mut().zip(b.iter_mut().zip(row)) {
                for (a, right) in a.iter_mut().zip(row) {
                    *a += left * right;
                }
                *b += left * at.z;
            }
            n += 1;
        }
        if n < FLOOR_POINTS {
            return None;
        }
        // A little hold on level where the points lie in one line.
        a[1][1] += 1.0e-3;
        a[2][2] += 1.0e-3;
        floor = crate::sight::solve(a, b)?;
    }
    Some(floor)
}

/// The widest of something round is less than this many times its narrowest. In the camera's pictures it is up to 1.04, and at
/// least 1.14 of a square, whose corners partly count as noise.
const ROUND: f64 = 1.1;

/// The upper part of a thing from above.
#[derive(Clone)]
struct Top {
    middle: Vec3,
    width_m: f64,
    length_m: f64,
    /// The direction across the narrow side.
    across_rad: f64,
    /// As wide from everywhere.
    round: bool,
}

/// The smallest box around the upper part of a thing.
fn top_of(found: &Found) -> Top {
    const PART_M: f64 = 0.02;
    let upper: Vec<Vec3> = found
        .points
        .iter()
        .copied()
        .filter(|at| at.z > found.top_m - PART_M)
        .collect();
    // Without the odd point far out by noise.
    let span = |angle: f64| {
        let along = Vec3::new(angle.cos(), angle.sin(), 0.0);
        let mut values: Vec<f64> = upper.iter().map(|at| at.dot(along)).collect();
        values.sort_by(f64::total_cmp);
        let skip = values.len() / 50;
        [values[skip], values[values.len() - 1 - skip]]
    };
    let mut best: Option<(f64, Top)> = None;
    let mut widest_m = 0.0_f64;
    for step in 0..45 {
        let angle = PI * f64::from(step) / 45.0;
        let [a, b] = [span(angle), span(angle + FRAC_PI_2)];
        let (width, length) = (a[1] - a[0], b[1] - b[0]);
        let area = width * length;
        widest_m = widest_m.max(width);
        if width <= length && best.as_ref().is_none_or(|(least, _)| area < *least) {
            let [u, v] = [0.5 * (a[0] + a[1]), 0.5 * (b[0] + b[1])];
            let (sin, cos) = angle.sin_cos();
            let middle = Vec3::new(u * cos - v * sin, u * sin + v * cos, found.top_m);
            let top = Top {
                middle,
                width_m: width,
                length_m: length,
                across_rad: angle % TAU,
                round: false,
            };
            best = Some((area, top));
        }
    }
    best.map_or(
        Top {
            middle: found.middle,
            width_m: 0.0,
            length_m: 0.0,
            across_rad: 0.0,
            round: false,
        },
        |(_, top)| Top {
            round: widest_m < ROUND * top.width_m,
            ..top
        },
    )
}

/// Where the fingers have room on both sides of what it found, which may be several things that touch each other, and the
/// hand beside what is high: in the middle of where that is so furthest.
fn hold_of(found: &Found) -> Option<Top> {
    const STEP_M: f64 = 0.005;
    const GAP_M: f64 = 0.012;
    // Over so many rows, in all about as wide as a finger, each side slants no more than this, in metres.
    const FLAT_ROWS: usize = 5;
    const SLANT_M: f64 = 0.008;
    let mut best: Option<(usize, Top)> = None;
    for step in 0..45 {
        let angle = PI * f64::from(step) / 45.0;
        let (sin, cos) = angle.sin_cos();
        // Along the way that the fingers close, across it, and up.
        let turned = |at: &Vec3| [at.x * cos + at.y * sin, at.y * cos - at.x * sin, at.z];
        let [points, beside] =
            [&found.points, &found.beside].map(|all| all.iter().map(turned).collect::<Vec<_>>());
        let across = points.iter().map(|at| at[1]);
        let (from, to) = across.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), v| {
            (low.min(v), high.max(v))
        });
        let mut run: Vec<([f64; 2], Top)> = Vec::new();
        for row in 0..=((to - from) / STEP_M) as usize {
            let v = from + STEP_M * row as f64;
            let mut strip: Vec<[f64; 3]> = (points.iter().copied())
                .filter(|at| (at[1] - v).abs() < HALF_M[0])
                .collect();
            strip.sort_by(|a, b| a[0].total_cmp(&b[0]));
            let held = strip
                .chunk_by(|a, b| b[0] - a[0] < GAP_M)
                .filter(|part| part.len() > 4 * LEAST_POINTS)
                .find_map(|part| {
                    // Without the odd point far out by noise.
                    let skip = part.len() / 50;
                    let [a, b] = [part[skip][0], part[part.len() - 1 - skip][0]];
                    let (u, width_m) = (0.5 * (a + b), b - a);
                    let mut heights: Vec<f64> = part.iter().map(|at| at[2]).collect();
                    heights.sort_by(f64::total_cmp);
                    let top_m = heights[heights.len() - 1 - heights.len() / 50];
                    let grip_m = (top_m - DEEP_M).max(found.floor_m + LOW_M);
                    let is_in = |at: &[f64; 3], along_m: f64, half_m: f64| {
                        (at[0] - u).abs() < along_m && (at[1] - v).abs() < half_m
                    };
                    let is_free = (SPAN_M[0]..SPAN_M[1]).contains(&width_m)
                        && !strip.iter().any(|at| {
                            is_in(at, FINGERS_M, HALF_M[0])
                                && !(part[0][0]..=part[part.len() - 1][0]).contains(&at[0])
                        })
                        && !beside.iter().any(|at| {
                            // Some of it is the near side of the thing itself.
                            let is_out = (at[0] - u).abs() > 0.5 * width_m + 0.004;
                            let is_tall = at[2] - found.floor_m > MOST_M;
                            is_out && is_in(at, FINGERS_M, HALF_M[0])
                                || is_tall && is_in(at, FINGERS_M, HALF_M[1])
                        })
                        && !points.iter().any(|at| {
                            is_in(at, FINGERS_M, HALF_M[1]) && at[2] > grip_m + arm::TIP_M
                        });
                    is_free.then(|| {
                        let middle = Vec3::new(u * cos - v * sin, u * sin + v * cos, top_m);
                        let top = Top {
                            middle,
                            width_m,
                            length_m: to - from,
                            across_rad: angle,
                            round: false,
                        };
                        ([u, width_m], top)
                    })
                });
            let goes_on = match (&held, run.last()) {
                (Some(([u, width_m], _)), Some(([u0, width0_m], _))) => {
                    // Its sides run on: from a corner the fingers would slip.
                    let is_straight = run.iter().rev().nth(FLAT_ROWS - 2).is_none_or(|run| {
                        let [u0, width0_m] = run.0;
                        let (off, wider) = (u - u0, 0.5 * (width_m - width0_m));
                        (off - wider).abs().max((off + wider).abs()) < SLANT_M
                    });
                    is_straight
                        && (u - u0).abs() < STEP_M
                        && (width_m - width0_m).abs() < 2.0 * STEP_M
                }
                _ => false,
            };
            if !goes_on {
                run.clear();
            }
            let Some(held) = held else {
                continue;
            };
            run.push(held);
            if run.len() >= FLAT_ROWS && best.as_ref().is_none_or(|(most, _)| run.len() > *most) {
                best = Some((run.len(), run[run.len() / 2].1.clone()));
            }
        }
    }
    best.map(|(_, top)| top)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A floor sloping by `rise` with a box on it, as seen from above.
    fn scene(rise: f64, half: [f64; 2], height: f64, turned: f64) -> Vec<Vec3> {
        let (sin, cos) = turned.sin_cos();
        let mut points = Vec::new();
        for i in -80..80 {
            for j in -80..80 {
                let (x, y) = (f64::from(i) * 0.005, f64::from(j) * 0.005);
                let (u, v) = (cos * x + sin * y, cos * y - sin * x);
                let on = u.abs() < half[0] && v.abs() < half[1];
                points.push(Vec3::new(x, y, rise * x + if on { height } else { 0.0 }));
            }
        }
        points
    }

    #[test]
    fn it_can_carry_and_reach_the_floor() {
        assert_ne!(carrying(), arm::STOWED);
        for up in [0.0, ABOVE_M] {
            let at = Vec3::new(AHEAD_M, 0.0, -0.33 + LOW_M + up);
            assert!(arm::reach(at, FRAC_PI_2, 0.0).is_some());
        }
    }

    #[test]
    fn finds_a_thing_that_hides_most_of_its_table() {
        let mut points = scene(0.0, [0.03, 0.03], 0.10, 0.4);
        points.retain(|at| at.truncate().length() < 0.045);
        let eye = Vec3::new(0.0, 0.0, 0.5);
        let find = |table_m| find(&points, Vec3::ZERO, 0.12, eye, &[], table_m, false);
        assert!(find(None).is_none());
        let found = find(Some(0.01)).unwrap();
        assert!(
            (found.top_m - found.floor_m - 0.10).abs() < 0.01,
            "{found:?}"
        );
        // A square one has to be held across its sides, and a round one can be from anywhere.
        assert!(!top_of(&found).round);
        let mut round = found;
        round.points = (0..900)
            .map(|i| {
                // Evenly over a disc.
                let (away, angle) = (0.03 * (f64::from(i) / 900.0).sqrt(), 2.4 * f64::from(i));
                Vec3::new(away * angle.cos(), away * angle.sin(), round.top_m)
            })
            .collect();
        assert!(top_of(&round).round);
    }

    /// A floor as seen from above, its height by the place.
    fn seen(height_m: impl Fn(f64, f64) -> f64) -> Vec<Vec3> {
        // Closer together along x, where things are steep.
        (-200..200)
            .flat_map(|i| (-50..50).map(move |j| [f64::from(i) * 0.0015, f64::from(j) * 0.005]))
            .map(|[x, y]| Vec3::new(x, y, height_m(x, y)))
            .collect()
    }

    /// The top of a round thing that lies along y, its middle at `x_m`.
    fn lying(x: f64, y: f64, x_m: f64, radius_m: f64, half_m: f64) -> f64 {
        let off = x - x_m;
        if off.abs() < radius_m && y.abs() < half_m {
            radius_m + (radius_m * radius_m - off * off).sqrt()
        } else {
            0.0
        }
    }

    #[test]
    fn what_lies_against_a_box_is_not_a_part_of_it() {
        // The box's side slopes a little, as the map's do.
        let side = |x: f64| ((x - 0.03) * 6.0).clamp(0.0, 0.25);
        let eye = Vec3::new(-0.2, 0.0, 0.5);
        let find = |points: &[Vec3], beside| find(points, Vec3::ZERO, 0.2, eye, &[], None, beside);
        let jar = seen(|x, y| lying(x, y, 0.0, 0.03, 0.035).max(side(x)));
        assert!(find(&jar, false).is_none());
        let found = find(&jar, true).unwrap();
        assert!(found.middle.length() < 0.02, "{}", found.middle);
        let way = found.against.unwrap();
        assert!(way.x > 0.95, "{way}");
        // The fingers go down at its ends.
        let held = hold_of(&found).unwrap();
        assert!(held.across_rad.sin() > 0.95, "{}", held.across_rad);
        assert!((held.width_m - 0.07).abs() < 0.01, "{}", held.width_m);
        assert!(held.middle.truncate().length() < 0.02, "{}", held.middle);
        // A can is too long for that, and its corners are no hold.
        let can = seen(|x, y| lying(x, y, 0.0, 0.033, 0.0575).max(side(x)));
        assert!(hold_of(&find(&can, true).unwrap()).is_none());
        // The box alone is nothing to take.
        let alone = seen(|x, _| side(x));
        assert!(find(&alone, false).is_none() && find(&alone, true).is_none());
    }

    #[test]
    fn a_narrow_thing_stands_out_from_the_side_of_a_box() {
        // Nearly all of it is as near to the box's top as the side itself.
        let side = |x: f64| ((x - 0.03) * 6.0).clamp(0.0, 0.25);
        let stands = |x: f64, y: f64| -> f64 {
            let on = (0.0..0.03).contains(&x) && y.abs() < 0.03;
            if on {
                0.05
            } else {
                0.0
            }
        };
        let points = seen(|x, y| stands(x, y).max(side(x)));
        let eye = Vec3::new(-0.2, 0.0, 0.5);
        let found = find(&points, Vec3::ZERO, 0.2, eye, &[], None, true).unwrap();
        let top = top_of(&found);
        assert!((top.width_m - 0.03).abs() < 0.006, "{}", top.width_m);
        assert!((top.middle.x - 0.015).abs() < 0.004, "{}", top.middle);
        // The side goes on below as it is above.
        let tall: Vec<Vec3> = (points.into_iter()).filter(|at| at.z > MOST_M).collect();
        let sides = sides_of(&tall, eye);
        let out_m = sides[0].0.out_m(Vec3::new(0.04, 0.1, side(0.04)));
        assert!(out_m.abs() < 0.002, "{out_m}");
        assert!(sides[0].0.normal.x < -0.95, "{:?}", sides[0].0);
    }

    #[test]
    fn takes_one_of_two_that_lie_against_each_other() {
        // A can and a jar.
        let points =
            seen(|x, y| lying(x, y, -0.033, 0.033, 0.0575).max(lying(x, y, 0.03, 0.03, 0.035)));
        let eye = Vec3::new(-0.2, 0.0, 0.5);
        let found = find(&points, Vec3::ZERO, 0.2, eye, &[], None, false).unwrap();
        assert!(top_of(&found).width_m > WIDEST_M);
        let held = hold_of(&found).unwrap();
        // The jar by its ends: the can is too long for that, and across them there is no room between them.
        assert!((held.width_m - 0.07).abs() < 0.01, "{}", held.width_m);
        assert!(held.across_rad.sin() > 0.95, "{}", held.across_rad);
        assert!((0.015..0.05).contains(&held.middle.x), "{}", held.middle);
    }

    #[test]
    fn finds_and_measures_what_stands_on_a_sloping_floor() {
        let points = scene(0.05, [0.02, 0.035], 0.10, 0.5);
        let eye = Vec3::new(0.0, 0.0, 0.5);
        let found = find(
            &points,
            Vec3::new(0.05, 0.0, 0.0),
            0.2,
            eye,
            &[],
            None,
            false,
        )
        .unwrap();
        assert!(found.middle.length() < 0.01, "{}", found.middle);
        let top = top_of(&found);
        assert!((top.width_m - 0.04).abs() < 0.008, "{}", top.width_m);
        assert!((top.length_m - 0.07).abs() < 0.008, "{}", top.length_m);
        assert!((top.across_rad - 0.5).abs() < 0.08, "{}", top.across_rad);
        assert!((found.top_m - found.floor_m - 0.10).abs() < 0.006);
        // Too far from where it looks, too large, or nothing at all.
        assert!(find(
            &points,
            Vec3::new(0.3, 0.0, 0.0),
            0.2,
            eye,
            &[],
            None,
            false
        )
        .is_none());
        assert!(find(
            &scene(0.0, [0.1, 0.1], 0.1, 0.0),
            Vec3::ZERO,
            0.2,
            eye,
            &[],
            None,
            false
        )
        .is_none());
        assert!(find(
            &scene(0.0, [0.02, 0.02], 0.0, 0.0),
            Vec3::ZERO,
            0.2,
            eye,
            &[],
            None,
            false
        )
        .is_none());
    }
}
