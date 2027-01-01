//! A Unitree Go2 on a course: RNE's hard-contact quadruped simulation, its feedback trot, the
//! commands and pushes, and what became of the walk.

use crate::arm::{self, Arm};
use crate::camera::{self, Camera};
use crate::course::{self, Kind};
use crate::fetch::{self, Fetch, Go};
use crate::get_up::{self, GetUp, Progress};
use crate::lidar::{self, Lidar};
use crate::nav::{self, Nav};
use crate::own::{self, Frame, ImuSample, MotorCommand, Reply, Sensors};
use crate::own_nav::{self, OwnNav};
use crate::people::{People, Place, MAX_PEOPLE};
use crate::round::{self, Round};
use crate::sight::{self, Sight};
use crate::things::{self, Clutter, Item, ITEMS};
use crate::tidy::Tidy;
use rne_locomotion::{
    go2_learning::{collision_spheres, terrain_height_m, SplitMix64},
    BodySphere, GroundFeedback, JointCommand, LocomotionError, Quadruped, QuadrupedTerrainSim,
    SimStep, TerrainSimConfig, ThingState, TrotController, TrotParams, VelocityCommand,
};
use rne_math::{Quat, Vec3};
use rne_nav::Pose2d;
use rne_physics::ColliderShape;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

/// Physics and control step, in seconds.
pub const DT_S: f64 = 0.002;
/// Most the command may ask for: forward and sideways in m/s, turning in rad/s.
pub const MAX_COMMAND: [f64; 3] = [1.0, 0.4, 1.0];
/// How fast the command that reaches the gait follows the one asked for, per second.
const COMMAND_RATE: [f64; 3] = [1.0, 0.8, 2.0];
/// How long a push lasts, in seconds.
const PUSH_S: f64 = 0.1;
/// It has fallen when it leans further than this, or its body is this close to the ground.
const FALLEN_TILT_RAD: f64 = 1.0;
const FALLEN_HEIGHT_M: f64 = 0.12;
/// How close to the edge of the course its middle may come, in metres.
const EDGE_M: f64 = 0.6;
/// Where a thing is said to stand may be so far off, in metres.
const TOLD_OFF_M: f64 = 0.2;
/// The same on a course with navigation, in the walls or the hedge around it.
const IN_WALL_M: f64 = 0.2;
/// It stands still at the start of a run for this long, in seconds.
const SETTLE_S: f64 = 0.5;
/// Having got up on a slope of the field, or beside a step there, its feet stand so much further out to
/// each side and its body is so much lower, in metres: it mostly fell over sideways again.
const FIELD_BRACE_M: [f64; 2] = [0.02, 0.04];
/// It does so for so long after it got up, in seconds: later it is where it chose to go.
const BRACE_S: f64 = 20.0;
/// Joint gains while it walks (N·m/rad, N·m·s/rad), and damping alone once it has fallen.
const GAINS: [f64; 2] = [100.0, 3.0];
const LIMP_GAINS: [f64; 2] = [0.0, 2.0];
/// Time constant of the measured speed shown, in seconds: about one gait cycle.
const SPEED_TAU_S: f64 = 0.36;
/// The built-in gait starts to step when its body is moved faster than this while it stands.
const CATCH_SPEED_M_S: f64 = 0.1;
const GRAVITY_M_S2: f64 = 9.81;
/// Time constant of the floor's height under the feet, in seconds.
const FLOOR_TAU_S: f64 = 0.1;
/// It is set on its feet across no higher step than this, in metres.
const STAND_STEP_M: f64 = 0.17;
/// On the field, if it can, where nothing is so much higher or lower than its middle, in metres.
const STAND_LEVEL_M: f64 = 0.12;
/// Your own gait has so long to get up, in seconds. It is up once the body leans less than this, is
/// so high and hardly moves for so long.
const OWN_GET_UP_S: f64 = 20.0;
const UP_TILT_RAD: f64 = 0.45;
const UP_HEIGHT_M: f64 = 0.2;
const UP_SPEEDS: [f64; 2] = [0.15, 0.6];
const UP_FOR_S: f64 = 0.4;
/// It is thrown down where nothing around it is higher than this, in metres.
const FALL_STEP_M: f64 = 0.28;
/// What is inside the ground or a wall comes out of it no faster than this, in m/s.
const RECOVERY_M_S: f64 = 1.0;
/// An edge of the robot longer than this touches the ground at points so far apart, in metres.
const LONG_EDGE_M: f64 = 0.15;
const POINT_EVERY_M: f64 = 0.1;
/// Leg prefixes, in the order everything per leg is given in.
pub const LEGS: [&str; 4] = ["FL", "FR", "RL", "RR"];

/// What a run is made of. The same options give the same run.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct Options {
    /// The course.
    pub course: Kind,
    /// How hard it is, in the course's own unit ([`Kind::levels`]); the usual level if absent.
    pub level: Option<f64>,
    /// Shapes the bumps of [`Kind::Rough`], and the noise of the sensors your own gait gets.
    pub seed: u64,
    /// Coulomb friction between the robot and the ground.
    pub friction: f64,
    /// Where it starts, off the usual place: forward and left in m, and turned left in rad.
    pub start: [f64; 3],
    /// How many people walk around in the house, up to [`MAX_PEOPLE`].
    pub people: usize,
    /// Whether it carries the arm. In the house there are then things for it to fetch.
    pub arm: bool,
    /// Whether these stand on low tables instead of on the floor.
    pub tables: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            course: Kind::Flat,
            level: None,
            seed: 1,
            friction: 0.8,
            start: [0.0; 3],
            people: 0,
            arm: false,
            tables: false,
        }
    }
}

/// Where the run stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    /// On its feet.
    Up,
    /// Fallen; its joints only damp until [`Sim::get_up`] or [`Sim::stand_up`].
    Fallen,
    /// On its way from the ground to its feet, by its own motors.
    GettingUp,
    /// It walked off the side or the end of the course, and the simulation stands still.
    Left,
}

/// One leg's part of [`Status`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Foot {
    /// Whether the foot pressed on the ground during the last step.
    pub down: bool,
    /// Ground reaction force on it in the locomotion frame, in N, averaged since the last frame.
    pub force_n: [f64; 3],
}

/// Everything the page shows besides the poses.
#[derive(Clone, Debug, Serialize)]
pub struct Status {
    /// Simulated time, in seconds.
    pub time_s: f64,
    /// See [`Phase`].
    pub phase: Phase,
    /// Whether it steps, or stands on four feet.
    pub stepping: bool,
    /// Whether [`Sim::walk_course`] steers.
    pub on_course: bool,
    /// How long the walk over the course took, once it crossed the finish line.
    pub finished_s: Option<f64>,
    /// Falls so far.
    pub falls: u32,
    /// How often it could not get up by itself and was set on its feet.
    pub placed: u32,
    /// Where the people are.
    pub people: Vec<Place>,
    /// How often it has walked into one.
    pub person_bumps: u32,
    /// Body position in the locomotion frame, in metres.
    pub position_m: [f64; 3],
    /// Heading from the course's direction, in radians, positive to the left.
    pub heading_rad: f64,
    /// Height of the body above the ground below it, in metres.
    pub height_m: f64,
    /// Lean from upright, in radians.
    pub tilt_rad: f64,
    /// The command the gait follows now: forward, left (m/s) and turning left (rad/s).
    pub command: [f64; 3],
    /// The same, measured and averaged over about a gait cycle.
    pub measured: [f64; 3],
    /// Highest share of its torque limit any joint used since the last frame.
    pub torque_share: f64,
    /// Front left, front right, rear left, rear right.
    pub feet: [Foot; 4],
    /// Your own gait's estimate of its forward and left speed, if it gives one.
    pub estimate: Option<[f64; 2]>,
    /// Navigation, on a course that has it.
    pub nav: Option<NavStatus>,
    /// The round it is on or was on last.
    pub round: Option<Round>,
    /// What it tidies up, or tidied up last.
    pub tidy: Option<Tidy>,
    /// The arm, if it carries one.
    pub arm: Option<ArmStatus>,
}

/// What the arm is doing.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ArmStatus {
    /// How wide the fingers stand open, in metres.
    pub gap_m: f64,
    /// How hard they press on something, in N, both together.
    pub grip_n: f64,
    /// Which of the things the fingers hold, by the truth.
    pub holds: Option<usize>,
    /// What it fetches, or fetched last.
    pub fetch: Option<FetchStatus>,
}

/// How far an errand has got.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct FetchStatus {
    /// See [`fetch::Stage`]. Your own program may say in `note` what it does.
    pub stage: Option<fetch::Stage>,
    /// See `stage`.
    pub note: Option<String>,
    /// See [`fetch::Outcome`].
    pub outcome: Option<fetch::Outcome>,
    /// Where the thing was said to lie, and where it goes, on the course.
    pub from_m: [f64; 2],
    /// See `from_m`.
    pub to_m: [f64; 2],
    /// What it measured.
    pub size: Option<fetch::Size>,
    /// Attempts at taking it that failed.
    pub tries: u32,
    /// How long it took, once it is over, in seconds.
    pub took_s: Option<f64>,
    /// The thing it brought, and how far from where it was to go it ended, by the truth.
    pub brought: Option<(usize, f64)>,
}

/// What navigation is doing, in the world's frame, which it does not know itself.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct NavStatus {
    /// See [`nav::State`].
    pub state: nav::State,
    /// Where it takes itself to be: x and y in metres, and the heading in radians. Your own navigation may not say.
    pub pose: Option<[f64; 3]>,
    /// Distance from there to where it is, in metres.
    pub error_m: Option<f64>,
    /// Where it is to go.
    pub goal: Option<[f64; 2]>,
    /// Why your own navigation gave up.
    pub reason: Option<String>,
}

/// How well it has walked since [`Sim::begin_tally`], by the truth, while it was on its feet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Tally {
    /// Simulated time, in seconds.
    pub time_s: f64,
    /// Way of the body over the ground without its sway, in metres.
    pub distance_m: f64,
    /// Work the motors put in, in J: their mechanical power where it is positive.
    pub work_j: f64,
    /// That work per weight and distance (the mechanical cost of transport), once it has moved.
    pub cost: Option<f64>,
    /// Root mean square of the measured speed's difference from the command, in m/s.
    pub speed_error_m_s: f64,
    /// The same for turning, in rad/s.
    pub turn_error_rad_s: f64,
}

/// The simulation.
pub struct Sim {
    go2: Arc<Quadruped>,
    plant: QuadrupedTerrainSim,
    /// It is set on its feet where the ground is this level, in metres, if there is such a place.
    stand_level_m: f64,
    course: Kind,
    trot: TrotController,
    /// Kinematic links drawn: the body, then hip, thigh, calf and foot of each leg.
    drawn: Vec<usize>,
    time_s: f64,
    settle_until_s: f64,
    phase: Phase,
    stepping: bool,
    wanted: [f64; 3],
    command: [f64; 3],
    measured: [f64; 3],
    /// Speed and start time of a walk over the whole course.
    walk: Option<(f64, f64)>,
    finished_s: Option<f64>,
    falls: u32,
    placed: u32,
    /// While it gets up.
    getting_up: Option<Rising>,
    /// The joints' angles as it got up, until the gait has taken over from them.
    risen: Option<Vec<f64>>,
    /// Body-frame push in N, and when it ends.
    push: Option<(Vec3, f64)>,
    impulses: [Vec3; 4],
    down: [bool; 4],
    since_frame_s: f64,
    torque_share: f64,
    /// Sums for [`Tally`]: its errors are squares times seconds here.
    tally: Tally,
    /// Your own gait, if it walks the robot.
    own: Option<Own>,
    senses: Senses,
    /// Whether the gait looks at the ground ahead.
    looks: bool,
    /// Where [`Self::walk_course`] ends, on a course with navigation.
    goal_m: Option<[f64; 2]>,
    pilot: Option<Pilot>,
    round: Option<Round>,
    tidy: Option<Tidy>,
    fallen_at_s: f64,
    people: People,
    seed: u64,
    resets: u32,
    carrier: Option<Carrier>,
}

/// The arm's side of a run.
struct Carrier {
    arm: Arm,
    camera: Camera,
    /// The things around, in the plant's order.
    items: Vec<Item>,
    /// When the camera takes the next picture.
    picture_s: f64,
    /// Height of the floor under the feet in the odometry's frame.
    floor_m: f64,
    /// What the camera saw last, in the locomotion frame, while it looks.
    picture: Vec<Vec3>,
    /// What each finger pressed with in the last step, and on which thing.
    touch: [Option<(usize, f64)>; 2],
    errand: Option<Errand>,
}

/// A thing to fetch.
struct Errand {
    does: Does,
    speed: f64,
    from_s: f64,
    from_m: [f64; 2],
    to_m: [f64; 2],
    took_s: Option<f64>,
    brought: Option<(usize, f64)>,
}

/// Who runs an errand.
enum Does {
    BuiltIn(Box<Fetch>),
    /// Your own program, told the two places on its map. It fell so often, and how it ended.
    Own {
        places: [[f64; 2]; 2],
        row: Option<own_nav::Row>,
        falls: u32,
        outcome: Option<fetch::Outcome>,
    },
}

impl Errand {
    fn built_in(&self) -> Option<&Fetch> {
        match &self.does {
            Does::BuiltIn(fetch) => Some(fetch),
            Does::Own { .. } => None,
        }
    }

    fn outcome(&self) -> Option<fetch::Outcome> {
        match &self.does {
            Does::BuiltIn(fetch) => fetch.outcome(),
            Does::Own { outcome, .. } => *outcome,
        }
    }

    /// The built-in one looks when it needs to, your own always.
    fn looks(&self) -> bool {
        self.built_in().is_none_or(Fetch::looks)
    }
}

impl Carrier {
    /// The thing both fingers press on.
    fn holds(&self) -> Option<usize> {
        match self.touch {
            [Some((left, _)), Some((right, _))] if left == right => Some(left),
            _ => None,
        }
    }

    fn is_busy(&self) -> bool {
        self.errand.as_ref().is_some_and(|e| e.took_s.is_none())
    }

    /// Ends the errand: what it holds it keeps, off the floor.
    fn leave(&mut self) {
        if self.is_busy() {
            self.errand = None;
            self.picture.clear();
        }
        self.arm.open(0.0);
        self.rest();
    }

    /// The arm goes to how it walks.
    fn rest(&mut self) {
        self.arm.go(if self.holds().is_some() {
            fetch::carrying()
        } else {
            arm::STOWED
        });
    }
}

/// The built-in gait's and navigation's sensors.
struct Senses {
    lidar: Lidar,
    sensors: Sensors,
    /// The body's motion and the ground near the feet, for the gait.
    sight: Sight,
}

/// Navigation's side of a run.
struct Pilot {
    nav: Navigator,
    /// Where the map's origin is in the world.
    map: Pose2d,
    /// Whether it steers.
    drives: bool,
}

impl Pilot {
    /// A place of the course on the map.
    fn on_map(&self, [x, y]: [f64; 2]) -> [f64; 2] {
        let at = self.map.inverse_transform_point(Vec3::new(x, y, 0.0));
        [at.x, at.y]
    }

    /// Tells your own navigation where on the course it goes after the goal.
    fn set_later(&mut self, places_m: Vec<[f64; 2]>) {
        let later = places_m.into_iter().map(|at| self.on_map(at)).collect();
        if let Navigator::Own(nav) = &mut self.nav {
            nav.set_later(later);
        }
    }
}

/// Who navigates.
pub enum Navigator {
    /// RNE's.
    BuiltIn(Box<Nav>),
    /// Your own program.
    Own(Box<OwnNav>),
}

impl Navigator {
    fn set_goal(&mut self, goal: Option<[f64; 2]>, speed_m_s: f64) {
        match self {
            Self::BuiltIn(nav) => nav.set_goal(goal, speed_m_s),
            Self::Own(nav) => nav.set_goal(goal, speed_m_s),
        }
    }

    fn tumble(&mut self, imu: &ImuSample) {
        match self {
            Self::BuiltIn(nav) => nav.tumble(imu),
            Self::Own(nav) => nav.tumble(imu),
        }
    }

    fn throw(&mut self, from: Quat, to: Quat) {
        match self {
            Self::BuiltIn(nav) => nav.throw(from, to),
            Self::Own(nav) => nav.throw(from, to),
        }
    }

    fn stand_again(&mut self, attitude: Quat) {
        match self {
            Self::BuiltIn(nav) => nav.stand_again(attitude),
            Self::Own(nav) => nav.stand_again(attitude),
        }
    }

    fn reason(&self) -> Option<&str> {
        match self {
            Self::BuiltIn(_) => None,
            Self::Own(nav) => nav.reason(),
        }
    }

    fn command(&self) -> [f64; 3] {
        match self {
            Self::BuiltIn(nav) => nav.command(),
            Self::Own(nav) => nav.command(),
        }
    }

    fn state(&self) -> nav::State {
        match self {
            Self::BuiltIn(nav) => nav.state(),
            Self::Own(nav) => nav.state(),
        }
    }

    fn goal(&self) -> Option<[f64; 2]> {
        match self {
            Self::BuiltIn(nav) => nav.goal(),
            Self::Own(nav) => nav.goal(),
        }
    }

    fn pose(&self) -> Option<Pose2d> {
        match self {
            Self::BuiltIn(nav) => Some(nav.pose()),
            Self::Own(nav) => nav.pose(),
        }
    }

    /// See [`Nav::path`].
    pub fn path(&self) -> &[Pose2d] {
        match self {
            Self::BuiltIn(nav) => nav.path(),
            Self::Own(nav) => nav.path(),
        }
    }

    /// See [`Nav::points`].
    pub fn points(&self) -> &[Vec3] {
        match self {
            Self::BuiltIn(nav) => nav.points(),
            Self::Own(nav) => nav.points(),
        }
    }

    /// See [`Nav::picture`].
    pub fn picture(&self) -> Vec<u8> {
        match self {
            Self::BuiltIn(nav) => nav.picture(),
            Self::Own(nav) => nav.picture().to_vec(),
        }
    }
}

/// Your own gait's side of a run.
struct Own {
    sensors: Sensors,
    /// Whether it also gets the robot up after a fall.
    gets_up: bool,
    motors: Option<MotorCommand>,
    estimate: Option<[f64; 2]>,
    /// Joint torques and foot forces of the last step.
    tau: [f64; 12],
    foot_force: [f64; 4],
    /// When it is next shown the ground.
    look_s: f64,
}

/// How it gets up.
struct Rising {
    /// The built-in way, or `None` if your own gait does it.
    built_in: Option<GetUp>,
    from_s: f64,
    /// Since when it has stood, for your own gait.
    stands_from_s: Option<f64>,
}

impl Sim {
    /// A Go2 standing at the start of the course.
    pub fn new(options: &Options) -> Result<Self, LocomotionError> {
        let go2 = Arc::new(if options.arm {
            arm::robot()?
        } else {
            Quadruped::go2()?
        });
        let level = options.level.unwrap_or(options.course.levels()[1]);
        let (terrain, tables) = if options.tables && options.arm && options.course == Kind::House {
            course::house_with_tables(level, options.seed)
        } else {
            (
                course::terrain(options.course, level, options.seed),
                Vec::new(),
            )
        };
        let config = TerrainSimConfig {
            step_time_s: DT_S,
            position_gain_nm_rad: GAINS[0],
            velocity_gain_nm_s_rad: GAINS[1],
            friction_coefficient: options.friction,
            ..TerrainSimConfig::default()
        };
        let mut plant = QuadrupedTerrainSim::new(go2.clone(), terrain, config)?;
        let mut touching = contact_points(&go2)?;
        if options.arm {
            let rest = arm::rest_of_it(&go2, &touching)?;
            let arm = arm::body_points(&go2)?;
            plant.set_self_contacts(arm.clone(), rest)?;
            touching.extend(arm);
            plant.set_grip_points(arm::grip_points(&go2)?)?;
        }
        plant.set_body_spheres(touching)?;
        let mut items = Vec::new();
        if options.arm && options.course == Kind::House {
            items.extend(ITEMS);
            let places = if tables.is_empty() {
                things::places(plant.terrain(), options.seed)
            } else {
                things::places_on(plant.terrain(), &tables, options.seed)
            };
            for (item, (at, heading_rad)) in items.iter().zip(places) {
                let up = Vec3::Z * item.half_height_m();
                plant.add_thing(item.thing, at + up, heading_rad)?;
            }
        }
        let carrier = if options.arm {
            Some(Carrier {
                arm: Arm::new(&go2)?,
                camera: Camera::new(options.seed),
                items,
                picture_s: 0.0,
                floor_m: 0.0,
                picture: Vec::new(),
                touch: [None; 2],
                errand: None,
            })
        } else {
            None
        };
        plant.set_recovery_speed_m_s(RECOVERY_M_S)?;
        let [forward, left, turn] = options.start;
        plant.reset_standing(course::START_X_M + forward, left, turn)?;
        let links = go2.model().kinematic();
        let index = |name: String| {
            links
                .link_entity_by_name(&name)
                .and_then(|entity| links.link_index(entity))
                .ok_or(LocomotionError::MissingLink(name))
        };
        let mut drawn = vec![index("base".to_owned())?];
        for leg in LEGS {
            for part in ["hip", "thigh", "calf", "foot"] {
                drawn.push(index(format!("{leg}_{part}"))?);
            }
        }
        if options.arm {
            for name in arm::LINKS {
                drawn.push(index(name.to_owned())?);
            }
        }
        let senses = Senses {
            lidar: Lidar::new(plant.terrain(), options.seed).expect("a course is a height field"),
            sensors: Sensors::new(options.seed ^ 0x4e41_5600, &plant.base_state()),
            sight: Sight::new(&go2, in_leg_order(&go2, plant.joint_positions_rad())),
        };
        // The field has steep sides on which it would fall at once.
        let stand_level_m = if options.course == Kind::Field {
            STAND_LEVEL_M
        } else {
            f64::INFINITY
        };
        let count = if options.course == Kind::House {
            options.people.min(MAX_PEOPLE)
        } else {
            0
        };
        let at = plant.base_state().position_m;
        let people = People::new(plant.terrain(), count, options.seed, [at.x, at.y]);
        let mut sim = Self {
            go2,
            stand_level_m,
            plant,
            course: options.course,
            trot: TrotController::new(gait_params(options.course)),
            drawn,
            time_s: 0.0,
            settle_until_s: SETTLE_S,
            phase: Phase::Up,
            stepping: false,
            wanted: [0.0; 3],
            command: [0.0; 3],
            measured: [0.0; 3],
            walk: None,
            finished_s: None,
            falls: 0,
            placed: 0,
            getting_up: None,
            risen: None,
            push: None,
            impulses: [Vec3::ZERO; 4],
            down: [true; 4],
            since_frame_s: 0.0,
            torque_share: 0.0,
            tally: Tally::default(),
            own: None,
            senses,
            looks: true,
            goal_m: None,
            pilot: None,
            round: None,
            tidy: None,
            fallen_at_s: 0.0,
            people,
            seed: options.seed,
            resets: 0,
            carrier,
        };
        sim.goal_m = options.course.goal_m();
        sim.pilot = sim.goal_m.map(|_| sim.pilot(None));
        Ok(sim)
    }

    /// Navigation that starts with an empty map, where the robot is now.
    /// `own`: your own, and whether it fetches.
    fn pilot(&self, own: Option<bool>) -> Pilot {
        let state = self.plant.base_state();
        let q = in_leg_order(&self.go2, self.plant.joint_positions_rad());
        Pilot {
            nav: if let Some(fetches) = own {
                Navigator::Own(Box::new(OwnNav::new(&self.go2, q, fetches)))
            } else {
                Navigator::BuiltIn(Box::new(Nav::new(&self.go2, q)))
            },
            map: pose(&state),
            drives: false,
        }
    }

    /// Sends it to (`x`, `y`) of the course at `speed` m/s, by its own navigation. False on a
    /// course without.
    pub fn go_to(&mut self, goal_m: [f64; 2], speed: f64) -> bool {
        if self.phase != Phase::Up || !self.steer_to(goal_m, &[], speed) {
            return false;
        }
        self.round = None;
        self.leave_errand();
        true
    }

    /// Sends the robot with the arm to fetch what lies near `from_m` to `to_m`, or to before its feet as
    /// it stands now, both on the course, at `speed` m/s: see [`Fetch`]. Your own navigation gets it as a task if it takes it.
    /// False without the arm or a navigation that fetches, and while it is not on its feet.
    pub fn fetch(&mut self, from_m: [f64; 2], to_m: Option<[f64; 2]>, speed: f64) -> bool {
        let to_m = to_m.unwrap_or_else(|| {
            let state = self.plant.base_state();
            let (sin, cos) = state.heading_rad().sin_cos();
            let at = state.position_m;
            [at.x + fetch::AHEAD_M * cos, at.y + fetch::AHEAD_M * sin]
        });
        if !from_m.iter().chain(&to_m).all(|v| v.is_finite()) || !self.can_fetch() {
            return false;
        }
        self.tidy = None;
        self.begin_errand(from_m, to_m, None, speed);
        true
    }

    fn can_fetch(&self) -> bool {
        self.phase == Phase::Up
            && self.own.is_none()
            && self.carrier.is_some()
            && self.pilot.as_ref().is_some_and(|pilot| match &pilot.nav {
                Navigator::BuiltIn(_) => true,
                Navigator::Own(nav) => nav.fetches(),
            })
    }

    /// Starts one errand, in place of what it does now.
    fn begin_errand(
        &mut self,
        from_m: [f64; 2],
        to_m: [f64; 2],
        row: Option<own_nav::Row>,
        speed: f64,
    ) {
        self.walk = None;
        self.round = None;
        self.end_pilot();
        let [speed, ..] = clamp_command([speed, 0.0, 0.0]);
        let (Some(pilot), Some(carrier)) = (&mut self.pilot, &mut self.carrier) else {
            return;
        };
        let places = [from_m, to_m].map(|place| pilot.on_map(place));
        let does = match &mut pilot.nav {
            Navigator::BuiltIn(nav) => {
                let mut fetch = Fetch::new(places[0], places[1], self.time_s);
                if let Some(row) = &row {
                    fetch = fetch.in_row(row.facing_rad, row.done.clone());
                }
                let done = row.iter().flat_map(|row| &row.done).map(|at| (*at, 0.0));
                let others = row.iter().flat_map(|row| &row.others);
                nav.set_avoided(done.chain(others.map(|at| (*at, TOLD_OFF_M))).collect());
                Does::BuiltIn(Box::new(fetch))
            }
            Navigator::Own(nav) => {
                nav.set_fetch(places[0], places[1], speed);
                if let Some(row) = &row {
                    nav.set_row(row.clone());
                }
                pilot.drives = true;
                Does::Own {
                    places,
                    row,
                    falls: 0,
                    outcome: None,
                }
            }
        };
        carrier.errand = Some(Errand {
            does,
            speed,
            from_s: self.time_s,
            from_m,
            to_m,
            took_s: None,
            brought: None,
        });
    }

    /// Sends the robot with the arm to fetch what stands near each of `places_m`, and to put all of it in a row with its middle at
    /// `at_m`, on the course; see [`Tidy`]. False where [`Self::fetch`] is, and where there is no room for the row.
    pub fn tidy(&mut self, places_m: &[[f64; 2]], at_m: [f64; 2], speed: f64) -> bool {
        let robot = self.plant.base_state().position_m;
        let holds = self.carrier.as_ref().and_then(Carrier::holds);
        let taken: Vec<_> = (0..self.plant.thing_count())
            .filter(|i| Some(*i) != holds)
            .filter_map(|i| Some(self.plant.thing(i)?.1.position_m))
            .map(|at| [at.x, at.y])
            .collect();
        let tidy = Tidy::new(
            places_m,
            at_m,
            [robot.x, robot.y],
            &taken,
            self.plant.terrain(),
            speed,
            self.time_s,
        );
        let Some(tidy) = tidy.filter(|_| self.can_fetch()) else {
            return false;
        };
        self.leave_errand();
        self.tidy = Some(tidy);
        self.tidy_on()
    }

    /// Sends it for the next thing to tidy up, if there is one.
    fn tidy_on(&mut self) -> bool {
        let (Some(tidy), Some(pilot)) = (&mut self.tidy, &self.pilot) else {
            return false;
        };
        let Some(job) = tidy.next(self.time_s) else {
            return false;
        };
        let (from_m, to_m) = (job.from_m, job.to_m);
        let row = own_nav::Row {
            facing_rad: wrap(tidy.facing_rad - pilot.map.yaw_rad),
            done: tidy.done().map(|at| pilot.on_map(at)).collect(),
            others: tidy.others().map(|at| pilot.on_map(at)).collect(),
        };
        let speed = tidy.speed;
        self.begin_errand(from_m, to_m, Some(row), speed);
        true
    }

    fn leave_errand(&mut self) {
        self.tidy = None;
        if let Some(Navigator::BuiltIn(nav)) = self.pilot.as_mut().map(|pilot| &mut pilot.nav) {
            nav.set_avoided(Vec::new());
        }
        if let Some(carrier) = &mut self.carrier {
            carrier.leave();
        }
    }

    /// What the hand's camera saw last, in the locomotion frame; empty while it does not look.
    pub fn hand_points(&self) -> &[Vec3] {
        self.carrier
            .as_ref()
            .map_or(&[], |carrier| &carrier.picture)
    }

    /// The things around: what they are, and where, in the locomotion frame.
    pub fn things(&self) -> impl Iterator<Item = (&Item, ThingState)> + '_ {
        let items = self.carrier.iter().flat_map(|carrier| &carrier.items);
        items
            .enumerate()
            .filter_map(|(i, item)| Some((item, self.plant.thing(i)?.1)))
    }

    /// Puts one of the things around somewhere else: its middle at `position_m` in the locomotion frame, turned by
    /// `rotation`.
    pub fn place_thing(
        &mut self,
        index: usize,
        position_m: Vec3,
        rotation: Quat,
    ) -> Result<(), LocomotionError> {
        self.plant.place_thing(index, position_m, rotation)
    }

    /// Gives navigation a goal, and the places after it.
    fn steer_to(&mut self, goal_m: [f64; 2], later: &[[f64; 2]], speed: f64) -> bool {
        let Some(pilot) = &mut self.pilot else {
            return false;
        };
        let [speed, ..] = clamp_command([speed, 0.0, 0.0]);
        if !goal_m.iter().all(|v| v.is_finite()) {
            return false;
        }
        pilot.nav.set_goal(Some(pilot.on_map(goal_m)), speed);
        pilot.set_later(later.to_vec());
        pilot.drives = true;
        self.walk = None;
        true
    }

    /// Sends it to `places_m`, x and y on the course, one after the other at `speed` m/s; see
    /// [`Round`]. False on a course without navigation, and for places that are none.
    pub fn go_round(&mut self, places_m: &[[f64; 2]], speed: f64) -> bool {
        if self.pilot.is_none() || self.phase != Phase::Up {
            return false;
        }
        self.leave_errand();
        self.round = Round::new(places_m, speed);
        self.go_on()
    }

    /// Adds a place to the end of the round it is on, even while it lies on the ground, or starts one.
    pub fn add_place(&mut self, place_m: [f64; 2], speed: f64) -> bool {
        let Some(round) = self.round.as_mut().filter(|round| !round.is_over()) else {
            return self.go_round(&[place_m], speed);
        };
        if !round.add(place_m) {
            return false;
        }
        let later = round.left().skip(1).collect();
        if let Some(pilot) = &mut self.pilot {
            pilot.set_later(later);
        }
        true
    }

    /// Sends it to the next place of its round, if there is one.
    fn go_on(&mut self) -> bool {
        let Some(round) = &self.round else {
            return false;
        };
        let speed = round.speed;
        let left: Vec<_> = round.left().collect();
        match left.split_first() {
            Some((next, later)) => self.steer_to(*next, later, speed),
            None => false,
        }
    }

    /// Hands navigation to your own program, or back to the built-in one, either with an empty map
    /// that starts here. It `fetches` too if it takes that task. False on a course without.
    pub fn set_own_nav(&mut self, own: bool, fetches: bool) -> bool {
        self.walk = None;
        self.round = None;
        self.leave_errand();
        self.wanted = [0.0; 3];
        if self.pilot.is_none() {
            return false;
        }
        self.pilot = Some(self.pilot(own.then_some(fetches)));
        true
    }

    /// What your own navigation is told now, the bytes of its arrays, and the IMU samples since
    /// the last call. `None` while the built-in one navigates, after a fall, off the course, and
    /// when no time has passed.
    pub fn own_nav_frame(&mut self) -> Option<(own_nav::Info, Vec<u8>, Vec<ImuSample>)> {
        let arm = self.carrier.as_ref().map(|carrier| {
            let joints = self.plant.joint_positions_rad();
            let q = carrier.arm.pose(joints);
            own_nav::ArmInfo {
                q,
                hand: arm::grip(&q).to_array(),
                sent: carrier.arm.sent().to_array(),
                gap_m: carrier.arm.gap_m(joints),
                moving: false,
                reachable: true,
                depth_row: None,
            }
        });
        match (self.phase, self.pilot.as_mut().map(|pilot| &mut pilot.nav)) {
            (Phase::Up, Some(Navigator::Own(nav))) => nav.frame(self.command, self.resets, arm),
            _ => None,
        }
    }

    /// Your own navigation's answer, which holds until the next.
    pub fn own_nav_reply(&mut self, reply: own_nav::Reply) -> Result<(), String> {
        match self.pilot.as_mut().map(|pilot| &mut pilot.nav) {
            Some(Navigator::Own(nav)) => nav.reply(reply),
            _ => Ok(()),
        }
    }

    /// Ends what navigation is doing.
    fn end_pilot(&mut self) {
        if let Some(pilot) = &mut self.pilot {
            pilot.nav.set_goal(None, 0.0);
            pilot.drives = false;
        }
    }

    /// The navigator, on a course that has one, and where its map's origin is in the world.
    pub fn nav(&self) -> Option<(&Navigator, Pose2d)> {
        self.pilot.as_ref().map(|pilot| (&pilot.nav, pilot.map))
    }

    /// Asks the gait for forward and sideways (left) speed in m/s and turning (left) in rad/s, and
    /// ends a walk over the course. All zero makes it stand.
    pub fn drive(&mut self, command: [f64; 3]) {
        self.walk = None;
        self.round = None;
        self.leave_errand();
        self.end_pilot();
        self.wanted = clamp_command(command);
    }

    /// Walks from here to the finish line at `speed` m/s, steering back to the course's middle;
    /// in the house and on the field, to [`Kind::goal_m`], by its own navigation.
    pub fn walk_course(&mut self, speed: f64) {
        let [speed, ..] = clamp_command([speed, 0.0, 0.0]);
        self.finished_s = None;
        if let Some(goal_m) = self.goal_m {
            self.go_to(goal_m, speed);
        }
        self.walk = Some((speed, self.time_s));
    }

    /// Pushes the body for 0.1 s with `impulse_n_s` along its own forward and left directions.
    pub fn push(&mut self, impulse_n_s: [f64; 2]) {
        let force = Vec3::new(impulse_n_s[0], impulse_n_s[1], 0.0) / PUSH_S;
        if force.is_finite() {
            self.push = Some((force, self.time_s + PUSH_S));
        }
    }

    /// Sets the friction with the ground.
    pub fn set_friction(&mut self, friction: f64) -> Result<(), LocomotionError> {
        self.plant.set_friction_coefficient(friction)
    }

    /// Changes the gait: the stride's period in seconds and how high the feet lift, in metres.
    pub fn set_gait(&mut self, period_s: f64, lift_m: f64) {
        if period_s.is_finite() && lift_m.is_finite() {
            self.trot = TrotController::new(TrotParams {
                period_s: period_s.clamp(0.24, 0.6),
                swing_height_m: lift_m.clamp(0.02, 0.15),
                ..gait_params(self.course)
            });
        }
    }

    /// Whether the gait looks at the ground ahead, by the LiDAR, or only feels it. Your own gait is
    /// shown it or not.
    pub fn set_looks(&mut self, looks: bool) {
        self.looks = looks;
    }

    /// Hands the motors to your own gait, or back to the built-in one. `gets_up` is whether your own
    /// also gets the robot up after a fall; otherwise the built-in motion does.
    pub fn set_own(&mut self, own: bool, gets_up: bool) -> Result<(), LocomotionError> {
        if own {
            self.leave_errand();
        }
        self.own = own.then(|| Own {
            sensors: Sensors::new(self.seed, &self.plant.base_state()),
            gets_up,
            motors: None,
            estimate: None,
            tau: [0.0; 12],
            foot_force: [0.0; 4],
            look_s: self.time_s,
        });
        if self.phase == Phase::Up {
            self.plant.set_pd_gains(GAINS[0], GAINS[1])?;
        } else if self.phase == Phase::GettingUp {
            self.lie()?;
            self.get_up()?;
        }
        self.trot.reset();
        self.stepping = false;
        Ok(())
    }

    /// What your own gait is told now, the bytes of its arrays, and the IMU samples since the last
    /// call. `None` while the built-in one walks, and while there is nothing to control: after a fall, unless
    /// it also gets up, or off the course.
    pub fn own_frame(&mut self) -> Option<(Frame, Vec<u8>, Vec<ImuSample>)> {
        let own = self.own.as_mut()?;
        let gets_up = self.phase == Phase::GettingUp && own.gets_up;
        if self.phase != Phase::Up && !gets_up {
            return None;
        }
        let state = [
            self.plant.joint_positions_rad(),
            self.plant.joint_velocities_rad_s(),
        ]
        .map(|values| in_leg_order(&self.go2, values));
        let mut frame = Frame::new(
            &mut own.sensors,
            self.command,
            self.resets,
            [state[0], state[1], own.tau],
            own.foot_force,
        );
        frame.getting_up = gets_up;
        let mut bytes = Vec::new();
        if self.looks && self.time_s > own.look_s - 0.5 * DT_S {
            own.look_s = self.time_s + own::GROUND.period_s;
            let (array, heights) = own::GROUND.look(&self.senses.sight);
            frame.arrays.push(array);
            bytes = heights;
        }
        Some((frame, bytes, own.sensors.take_samples()))
    }

    /// Your own gait's answer, which holds until the next.
    pub fn own_reply(&mut self, reply: &Reply) -> Result<(), String> {
        let motors = reply.motors()?;
        let phase = self.phase;
        let controls =
            |own: &&mut Own| phase == Phase::Up || phase == Phase::GettingUp && own.gets_up;
        if let Some(own) = self.own.as_mut().filter(controls) {
            own.motors = motors;
            own.estimate = reply.velocity;
            let set = match motors {
                Some(MotorCommand { kp, kd, .. }) => self.plant.set_joint_pd_gains(
                    &from_leg_order(&self.go2, kp),
                    &from_leg_order(&self.go2, kd),
                ),
                None if phase == Phase::Up => self.plant.set_pd_gains(GAINS[0], GAINS[1]),
                None => self.plant.set_pd_gains(LIMP_GAINS[0], LIMP_GAINS[1]),
            };
            set.map_err(|error| error.to_string())?;
        }
        Ok(())
    }

    /// Sets it on its feet where it is, or as near as there is room, facing the same way. On a
    /// round it goes on.
    pub fn stand_up(&mut self) -> Result<(), LocomotionError> {
        if self.phase == Phase::Left {
            return Ok(());
        }
        let state = self.plant.base_state();
        let at = state.position_m;
        let [x, y] = room_to_stand(
            self.plant.terrain(),
            [at.x, at.y],
            state.heading_rad(),
            self.stand_level_m,
        );
        self.plant.reset_standing(x, y, state.heading_rad())?;
        let stands = if self.course == Kind::Field {
            Some(self.lean_with_the_ground()?)
        } else {
            None
        };
        if let Some(carrier) = &mut self.carrier {
            carrier.arm.reset();
        }
        let state = self.plant.base_state();
        self.senses.sensors.reset(&state);
        if let Some(own) = &mut self.own {
            own.sensors.reset(&state);
            own.motors = None;
        }
        if self.phase != Phase::GettingUp {
            self.walk = None;
            self.wanted = [0.0; 3];
        }
        self.is_up(false)?;
        self.risen = stands;
        Ok(())
    }

    /// Leans the robot that was set on its feet as the ground under them does, so that all four stand on
    /// it, and its weight above them. The joints' angles then.
    fn lean_with_the_ground(&mut self) -> Result<Vec<f64>, LocomotionError> {
        let state = self.plant.base_state();
        let mut q = self.plant.q().to_vec();
        let heading = Quat::from_rotation_z(state.heading_rad());
        let heights = self.go2.legs().map(|leg| {
            let at = state.position_m + heading * leg.stand_foot_m;
            terrain_height_m(self.plant.terrain(), at.x, at.y)
        });
        // Front left, front right, hind left, hind right.
        let [fl, fr, hl, hr] = heights;
        let feet = self.go2.legs().map(|leg| leg.stand_foot_m);
        // How much the ground rises per metre ahead, and to the left.
        let ahead = (fl + fr - hl - hr) / (feet[0].x + feet[1].x - feet[2].x - feet[3].x);
        let left = (fl + hl - fr - hr) / (feet[0].y + feet[2].y - feet[1].y - feet[3].y);
        q[4] = -ahead.atan();
        q[3] = (left * q[4].cos()).atan();
        let up = (Quat::from_rotation_y(q[4]) * Quat::from_rotation_x(q[3])).conjugate() * Vec3::Z;
        let legs = get_up::standing(&self.go2, self.trot.params(), up, false);
        let base = q.len() - self.go2.actuated_count();
        for (leg, angles) in self.go2.legs().iter().zip(legs) {
            for (joint, angle) in leg.joints.into_iter().zip(angles) {
                q[base + joint] = angle;
            }
        }
        let lowest_m = self
            .go2
            .foot_contacts(self.plant.terrain(), &q, 0.0)?
            .iter()
            .map(|contact| contact.gap_m)
            .fold(f64::INFINITY, f64::min);
        q[2] += 0.005 - lowest_m;
        self.plant.set_state(&q, &vec![0.0; q.len()])?;
        Ok(q.split_off(base))
    }

    /// Starts to get up from a fall by its own motors, facing where it then faces. What it is asked
    /// meanwhile it does afterwards, and on a round it goes on. If it cannot, it is set on its feet.
    pub fn get_up(&mut self) -> Result<(), LocomotionError> {
        if self.phase != Phase::Fallen {
            return Ok(());
        }
        self.phase = Phase::GettingUp;
        let own = self.own.as_ref().is_some_and(|own| own.gets_up);
        let q = in_leg_order(&self.go2, self.plant.joint_positions_rad());
        self.getting_up = Some(Rising {
            built_in: (!own).then(|| GetUp::new(q, *self.trot.params())),
            from_s: self.time_s,
            stands_from_s: None,
        });
        if let Some(own) = self.own.as_mut().filter(|own| own.gets_up) {
            own.motors = None;
            own.sensors.take_samples();
            return Ok(());
        }
        self.plant.set_pd_gains(GAINS[0], GAINS[1])
    }

    /// It stands on its feet again, by its `own_power` or put there.
    fn is_up(&mut self, own_power: bool) -> Result<(), LocomotionError> {
        let rising = self.getting_up.take();
        let motion = rising.as_ref().and_then(|rising| rising.built_in.as_ref());
        self.risen = motion
            .filter(|_| own_power)
            .map(|motion| from_leg_order(&self.go2, motion.targets()));
        let by_own = rising.is_some_and(|rising| rising.built_in.is_none())
            && self.own.as_ref().is_some_and(|own| own.motors.is_some());
        if !by_own {
            self.plant.set_pd_gains(GAINS[0], GAINS[1])?;
        }
        self.trot.reset_on_feet();
        self.phase = Phase::Up;
        self.stepping = false;
        (self.command, self.measured) = ([0.0; 3], [0.0; 3]);
        self.settle_until_s = self.time_s + SETTLE_S;
        self.resets += 1;
        // Lying down it lost its place.
        let q = in_leg_order(&self.go2, self.plant.joint_positions_rad());
        let [x, y, z, w] = self.senses.sensors.attitude();
        let attitude = Quat::from_xyzw(x, y, z, w);
        self.senses.sight = Sight::new(&self.go2, q);
        self.senses.sight.lean(attitude);
        if let Some(pilot) = &mut self.pilot {
            pilot.nav.stand_again(attitude);
        }
        if let Some(own) = &mut self.own {
            own.sensors.take_samples();
            if !by_own {
                own.motors = None;
            }
            own.estimate = None;
            own.look_s = self.time_s;
        }
        if self.round.is_some() {
            self.go_on();
        }
        if let Some(carrier) = &mut self.carrier {
            carrier.rest();
        }
        self.errand_after_fall();
        Ok(())
    }

    /// It stands again and goes on with its errand.
    fn errand_after_fall(&mut self) {
        let (Some(carrier), Some(pilot)) = (&mut self.carrier, &mut self.pilot) else {
            return;
        };
        let gap_m = carrier.arm.gap_m(self.plant.joint_positions_rad());
        let Some(errand) = carrier.errand.as_mut().filter(|e| e.took_s.is_none()) else {
            return;
        };
        match (&mut errand.does, &mut pilot.nav) {
            (Does::BuiltIn(fetch), nav) => {
                if let Some(here) = nav.pose() {
                    fetch.fell([here.x_m, here.y_m], gap_m, self.time_s);
                }
            }
            (
                Does::Own {
                    places,
                    row,
                    falls,
                    outcome,
                },
                Navigator::Own(nav),
            ) => {
                *falls += 1;
                if *falls < fetch::MOST_FALLS {
                    nav.set_fetch(places[0], places[1], errand.speed);
                    if let Some(row) = row {
                        nav.set_row(row.clone());
                    }
                    pilot.drives = true;
                } else {
                    *outcome = Some(fetch::Outcome::Fell);
                }
            }
            _ => {}
        }
    }

    /// It lies on the ground, its joints limp.
    fn lie(&mut self) -> Result<(), LocomotionError> {
        self.phase = Phase::Fallen;
        self.getting_up = None;
        self.fallen_at_s = self.time_s;
        self.stepping = false;
        if let Some(carrier) = &mut self.carrier {
            carrier.arm.go(arm::LYING);
        }
        self.plant.set_pd_gains(LIMP_GAINS[0], LIMP_GAINS[1])
    }

    /// Throws it down where it is: it drops, limp and turned any way that `seed` tells.
    pub fn throw_down(&mut self, seed: u64) -> Result<(), LocomotionError> {
        if self.phase == Phase::Left {
            return Ok(());
        }
        let stood = self.plant.base_state().rotation;
        let mut chance = SplitMix64(seed ^ 0x4641_4c4c_0001);
        let mut within = |most: f64| (2.0 * chance.uniform() - 1.0) * most;
        let mut q = self.plant.q().to_vec();
        // Where it has room, so that no part of it starts in a wall.
        let [x, y] = room_to_fall(self.plant.terrain(), [q[0], q[1]]);
        (q[0], q[1]) = (x, y);
        q[2] = terrain_height_m(self.plant.terrain(), x, y) + 0.45;
        q[3] = within(PI);
        q[4] = within(0.6);
        for leg in self.go2.legs() {
            let [hip, thigh, calf] = leg.joints;
            q[6 + hip] = within(0.5);
            q[6 + thigh] = 0.8 + within(0.8);
            q[6 + calf] = -1.8 + within(0.8);
        }
        let mut rates = vec![0.0; q.len()];
        rates[3] = within(3.0);
        rates[4] = within(1.5);
        self.plant.set_state(&q, &rates)?;
        if let Some(pilot) = &mut self.pilot {
            pilot.nav.throw(stood, self.plant.base_state().rotation);
        }
        self.senses.sensors.reset(&self.plant.base_state());
        if let Some(own) = &mut self.own {
            own.sensors.reset(&self.plant.base_state());
        }
        self.falls_down([q[0], q[1]])
    }

    /// It has fallen at `at`.
    fn falls_down(&mut self, at: [f64; 2]) -> Result<(), LocomotionError> {
        self.falls += 1;
        if let Some(round) = &mut self.round {
            let believed = self.pilot.as_ref().and_then(|pilot| {
                let pose = pilot.map.compose(pilot.nav.pose()?);
                Some([pose.x_m, pose.y_m])
            });
            round.fell(at, believed);
        }
        self.walk = None;
        self.end_pilot();
        (self.wanted, self.command) = ([0.0; 3], [0.0; 3]);
        self.lie()
    }

    /// Runs for `steps` steps of [`DT_S`].
    pub fn step(&mut self, steps: usize) -> Result<(), LocomotionError> {
        for _ in 0..steps {
            if self.phase == Phase::Left {
                break;
            }
            self.step_once()?;
        }
        Ok(())
    }

    fn step_once(&mut self) -> Result<(), LocomotionError> {
        let state = self.plant.base_state();
        if let Some(pilot) = self.pilot.as_ref().filter(|pilot| pilot.drives) {
            self.wanted = clamp_command(pilot.nav.command());
        } else if let Some((speed, _)) = self.walk {
            // Aims at a point on the middle line 1.5 m ahead.
            let aim = (-state.position_m.y).atan2(1.5);
            self.wanted = clamp_command([speed, 0.0, 2.0 * wrap(aim - state.heading_rad())]);
        }
        let mut joints = if self.phase != Phase::Up {
            self.lying_joints()
        } else {
            // The built-in gait knows of the body what its sensors tell.
            let felt = match self.own {
                Some(_) => state,
                None => self.senses.sight.state(),
            };
            self.gait(&felt)
        };
        let push = match self.push {
            Some((force, until_s)) if self.time_s < until_s => {
                Quat::from_rotation_z(state.heading_rad()) * force
            }
            _ => {
                self.push = None;
                Vec3::ZERO
            }
        };
        let at = state.position_m;
        self.people.step(self.plant.terrain(), [at.x, at.y]);
        let push = push + self.people.push_back(&state);
        if let Some(carrier) = &mut self.carrier {
            // By the lean that the sensors tell.
            let lean = self.senses.sight.state().tilt();
            let [mut kp, mut kd] = self.plant.joint_pd_gains();
            joints.feedforward_nm.resize(self.go2.actuated_count(), 0.0);
            let angles = self.plant.joint_positions_rad();
            carrier
                .arm
                .drive(lean, &mut joints, [&mut kp, &mut kd], angles);
            self.plant.set_joint_pd_gains(&kp, &kd)?;
        }
        let step = self.plant.step(&joints, push)?;
        if let Some(carrier) = &mut self.carrier {
            carrier.touch = [None; 2];
            for touch in &step.touches {
                if let Some(finger) = carrier.arm.finger(touch.link) {
                    let force = &mut carrier.touch[finger].get_or_insert((touch.thing, 0.0)).1;
                    *force += touch.impulse_n_s.length() / DT_S;
                }
            }
        }
        self.time_s += DT_S;
        self.since_frame_s += DT_S;
        if let Some(own) = &mut self.own {
            own.sensors.sample(&self.plant.base_state(), self.time_s);
            own.tau = in_leg_order(&self.go2, &step.actuator_torques);
            own.foot_force =
                std::array::from_fn(|leg| step.outcomes[leg].impulse_world_n_s.length() / DT_S);
        }
        if self.phase == Phase::Up {
            let state = self.plant.base_state();
            let [q, dq] = [
                self.plant.joint_positions_rad(),
                self.plant.joint_velocities_rad_s(),
            ]
            .map(|values| in_leg_order(&self.go2, values));
            let forces =
                std::array::from_fn(|leg| step.outcomes[leg].impulse_world_n_s.length() / DT_S);
            let Senses {
                lidar,
                sensors,
                sight,
            } = &mut self.senses;
            sensors.sample(&state, self.time_s);
            let frame = Frame::new(sensors, self.command, 0, [q, dq, [0.0; 12]], forces);
            let mut returns = Vec::new();
            let hidden = self.carrier.as_ref().map(|carrier| {
                let pose = carrier.arm.pose(self.plant.joint_positions_rad());
                let [elbow, wrist] = arm::elbow_and_wrist(&pose);
                [arm::FOOT_M, arm::SHOULDER_M, elbow, wrist]
            });
            let clutter = clutter(&self.plant);
            let reach_m = if self.pilot.is_some() {
                lidar::RANGE_M[1]
            } else {
                sight::REACH_M
            };
            if self.pilot.is_some() || self.looks {
                let people = &self.people;
                lidar.step(
                    &state,
                    people,
                    &clutter,
                    hidden.as_ref(),
                    reach_m,
                    &mut returns,
                );
                if let Some(carrier) = self.carrier.as_ref().filter(|c| c.is_busy()) {
                    let grip = arm::grip(&carrier.arm.pose(self.plant.joint_positions_rad()));
                    if let Some(fetch) = carrier.errand.as_ref().and_then(Errand::built_in) {
                        returns.retain(|at| !fetch.is_held(*at, grip));
                    }
                }
            }
            for imu in sensors.take_samples() {
                let seen = if self.looks { &returns[..] } else { &[] };
                sight.step(&self.go2, &frame, &imu, seen, DT_S);
                match self.pilot.as_mut().map(|pilot| &mut pilot.nav) {
                    Some(Navigator::BuiltIn(nav)) => {
                        nav.step(&self.go2, &frame, &imu, &returns, DT_S);
                    }
                    Some(Navigator::Own(nav)) => nav.step(&self.go2, &frame, &imu, &returns),
                    None => {}
                }
            }
        }
        if self.phase != Phase::Up {
            self.feel_lying(&step)?;
        } else {
            self.run_errand();
        }
        for leg in 0..4 {
            self.impulses[leg] += step.outcomes[leg].impulse_world_n_s;
            self.down[leg] = step.foot_loaded(leg);
        }
        for (torque, limit) in step.actuator_torques.iter().zip(self.go2.effort_limits()) {
            self.torque_share = self.torque_share.max(torque.abs() / limit);
        }
        if self.phase == Phase::Up {
            let rates = self.plant.joint_velocities_rad_s();
            let power = step.actuator_torques.iter().zip(rates);
            self.tally.work_j += power.map(|(t, rate)| (t * rate).max(0.0)).sum::<f64>() * DT_S;
        }
        self.judge()
    }

    /// Lets the errand go on by what the sensors tell.
    fn run_errand(&mut self) {
        let (Some(carrier), Some(pilot)) = (&mut self.carrier, &mut self.pilot) else {
            return;
        };
        let Some(errand) = carrier.errand.as_mut().filter(|e| e.took_s.is_none()) else {
            return;
        };
        let joints = self.plant.joint_positions_rad();
        let picture = (errand.looks() && self.time_s >= carrier.picture_s).then(|| {
            carrier.picture_s = self.time_s + 1.0 / camera::RATE_HZ;
            let state = self.plant.base_state();
            let hand = arm::hand(&carrier.arm.pose(joints));
            let body = (state.position_m, state.rotation);
            let clutter = clutter(&self.plant);
            (carrier.camera).look(body, hand, &self.senses.lidar, &clutter)
        });
        if let Some(points) = &picture {
            let state = self.plant.base_state();
            let points = points.iter().flatten();
            carrier.picture.clear();
            (carrier.picture).extend(points.map(|at| state.position_m + state.rotation * *at));
        } else if !errand.looks() {
            carrier.picture.clear();
        }
        let (fetch, map) = match (&mut errand.does, &mut pilot.nav) {
            (Does::BuiltIn(fetch), Navigator::BuiltIn(nav)) => (fetch, &**nav),
            (Does::Own { outcome, .. }, Navigator::Own(nav)) => {
                if let Some(points) = picture {
                    let nowhere = Vec3::splat(f64::NAN);
                    let points = points.iter().map(|at| at.unwrap_or(nowhere).to_array());
                    nav.see(points.flatten().map(|value| value as f32).collect());
                }
                nav.move_arm(&mut carrier.arm);
                *outcome = outcome.or(match nav.state() {
                    nav::State::Arrived => Some(fetch::Outcome::Brought),
                    nav::State::Failed => Some(fetch::Outcome::GaveUp),
                    _ => None,
                });
                if errand.outcome().is_some() {
                    self.end_errand();
                }
                return;
            }
            _ => return,
        };
        let at = map.pose();
        let body = self.senses.sight.state();
        // The floor is where the feet stand.
        let stands = (0..4).filter(|leg| self.down[*leg]);
        let soles: Vec<f64> = stands
            .map(|leg| {
                let angles = self.go2.legs()[leg].joints.map(|joint| joints[joint]);
                let foot = self.go2.leg_forward_kinematics(leg, angles);
                (body.position_m + body.rotation * foot).z - self.go2.foot_radius_m()
            })
            .collect();
        if !soles.is_empty() {
            let mean = soles.iter().sum::<f64>() / soles.len() as f64;
            carrier.floor_m += (mean - carrier.floor_m) * (DT_S / FLOOR_TAU_S);
            if (mean - carrier.floor_m).abs() > 0.1 {
                carrier.floor_m = mean;
            }
        }
        let picture: Option<Vec<Vec3>> =
            picture.map(|points| points.into_iter().flatten().collect());
        let senses = fetch::Senses {
            time_s: self.time_s,
            pose: at,
            nav: map.state(),
            map,
            body: &body,
            steps: self.stepping,
            floor_m: carrier.floor_m,
            gap_m: carrier.arm.gap_m(joints),
            lag_m: carrier.arm.lag_m(joints),
            stopped: carrier.arm.stopped(joints),
            picture: picture.as_deref(),
        };
        match fetch.step(&senses, &mut carrier.arm) {
            Go::To(goal) => {
                if !pilot.drives || pilot.nav.goal() != Some(goal) {
                    pilot.nav.set_goal(Some(goal), errand.speed);
                    pilot.drives = true;
                }
            }
            Go::Walk(command) => {
                if pilot.drives {
                    pilot.nav.set_goal(None, 0.0);
                    pilot.drives = false;
                }
                self.wanted = clamp_command(command);
            }
        }
        if errand.outcome().is_some() {
            self.end_errand();
        }
    }

    /// The errand is over: how long it took and what it brought.
    fn end_errand(&mut self) {
        let Some(carrier) = &mut self.carrier else {
            return;
        };
        let holds = carrier.holds().is_some();
        let Some(errand) = &mut carrier.errand else {
            return;
        };
        errand.took_s = Some(self.time_s - errand.from_s);
        if errand.outcome() == Some(fetch::Outcome::Brought) {
            let [x, y] = errand.to_m;
            let places = (0..self.plant.thing_count()).filter_map(|i| {
                let at = self.plant.thing(i)?.1.position_m;
                Some((i, (at.x - x).hypot(at.y - y)))
            });
            errand.brought = places.min_by(|a, b| a.1.total_cmp(&b.1));
        }
        if errand.built_in().is_none() {
            // The arm is nobody's now.
            carrier.picture.clear();
            carrier.arm.open(0.0);
            carrier.arm.go(if holds {
                fetch::carrying()
            } else {
                arm::STOWED
            });
        }
        let (outcome, brought) = (errand.outcome(), errand.brought);
        // It may have lost the thing on the way.
        let near_m = errand
            .built_in()
            .zip(self.pilot.as_ref())
            .map(|(fetch, pilot)| {
                let [x, y] = fetch.near();
                let at = pilot.map.transform_point(Vec3::new(x, y, 0.0));
                [at.x, at.y]
            });
        if let (Some(tidy), Some(outcome)) = (&mut self.tidy, outcome) {
            tidy.take(outcome, brought, near_m);
            self.tidy_on();
        }
    }

    /// Starts [`Self::tally`] anew.
    pub fn begin_tally(&mut self) {
        self.tally = Tally::default();
    }

    /// See [`Tally`].
    pub fn tally(&self) -> Tally {
        let sums = self.tally;
        let mean = |sum: f64| (sum / sums.time_s.max(DT_S)).sqrt();
        let weight_n = self.go2.mass_kg() * GRAVITY_M_S2;
        Tally {
            cost: (sums.distance_m > 0.5).then(|| sums.work_j / (weight_n * sums.distance_m)),
            speed_error_m_s: mean(sums.speed_error_m_s),
            turn_error_rad_s: mean(sums.turn_error_rad_s),
            ..sums
        }
    }

    /// What the motors do while it lies or gets up.
    fn lying_joints(&self) -> JointCommand {
        let own = self.own.as_ref().and_then(|own| own.motors);
        match (&self.getting_up, own) {
            (
                Some(Rising {
                    built_in: Some(motion),
                    ..
                }),
                _,
            ) => JointCommand::positions(from_leg_order(&self.go2, motion.targets())),
            (Some(_), Some(motors)) => self.commanded(motors),
            _ => JointCommand::positions(self.plant.joint_positions_rad().to_vec()),
        }
    }

    /// Your own gait's command for the motors.
    fn commanded(&self, motors: MotorCommand) -> JointCommand {
        JointCommand {
            positions_rad: from_leg_order(&self.go2, motors.q),
            velocities_rad_s: from_leg_order(&self.go2, motors.dq),
            feedforward_nm: from_leg_order(&self.go2, motors.tau),
        }
    }

    /// Takes in the sensors after a step that ended while it lay or got up.
    fn feel_lying(&mut self, step: &SimStep) -> Result<(), LocomotionError> {
        let state = self.plant.base_state();
        let sensors = &mut self.senses.sensors;
        sensors.sample(&state, self.time_s);
        let samples = sensors.take_samples();
        if let Some(pilot) = &mut self.pilot {
            for imu in &samples {
                pilot.nav.tumble(imu);
            }
        }
        let Some(rising) = &mut self.getting_up else {
            return Ok(());
        };
        let (up, gave_up) = if let Some(motion) = &mut rising.built_in {
            let [q, dq] = [
                self.plant.joint_positions_rad(),
                self.plant.joint_velocities_rad_s(),
            ]
            .map(|values| in_leg_order(&self.go2, values));
            let forces =
                std::array::from_fn(|leg| step.outcomes[leg].impulse_world_n_s.length() / DT_S);
            let frame = Frame::new(sensors, [0.0; 3], 0, [q, dq, [0.0; 12]], forces);
            let turning = samples.last().map_or(Vec3::ZERO, |imu| imu.gyro_rad_s);
            let progress = motion.step(&self.go2, &frame, turning, DT_S);
            (progress == Progress::Up, progress == Progress::GaveUp)
        } else {
            let stands = state.tilt_rad() < UP_TILT_RAD
                && self.plant.base_clearance_m()? > UP_HEIGHT_M
                && state.linear_velocity_m_s.length() < UP_SPEEDS[0]
                && state.angular_velocity_rad_s.length() < UP_SPEEDS[1];
            let from_s = *rising.stands_from_s.get_or_insert(self.time_s);
            if !stands {
                rising.stands_from_s = None;
            }
            (
                stands && self.time_s - from_s >= UP_FOR_S,
                self.time_s - rising.from_s >= OWN_GET_UP_S,
            )
        };
        if up {
            self.is_up(true)
        } else if gave_up {
            self.placed += 1;
            self.stand_up()
        } else {
            Ok(())
        }
    }

    fn gait(&mut self, state: &rne_locomotion::BaseState) -> JointCommand {
        for ((command, wanted), rate) in self.command.iter_mut().zip(self.wanted).zip(COMMAND_RATE)
        {
            *command += (wanted - *command).clamp(-rate * DT_S, rate * DT_S);
        }
        let asked = self.wanted != [0.0; 3] || self.command != [0.0; 3];
        // Standing, a push moves the body: it catches itself by stepping.
        let pushed = state.level_linear_velocity_m_s().length() > CATCH_SPEED_M_S;
        if self.time_s < self.settle_until_s {
            self.command = [0.0; 3];
        } else if self.own.is_some() {
            self.stepping = asked;
        } else if !self.stepping && (asked || pushed) {
            self.stepping = true;
            // Having got up it may stand on a slope; it starts, and mostly stops, on level ground.
            if self.course == Kind::Field && self.falls > 0 {
                self.trot.step_off();
            } else {
                self.trot.reset();
            }
        } else if self.stepping && !asked {
            // Stops when a pair of feet has just come down and it no longer moves.
            let half = (self.trot.phase() * 2.0).fract();
            let speed = self.measured[0].hypot(self.measured[1]);
            self.stepping =
                half > 2.0 * DT_S / self.trot.params().period_s || speed > 0.1 || pushed;
        }
        if let Some(own) = &self.own {
            return match own.motors {
                Some(motors) => self.commanded(motors),
                None => self.trot.stand_targets(&self.go2, state),
            };
        }
        let feedback = GroundFeedback {
            joint_positions_rad: self.plant.joint_positions_rad(),
            loaded: self.down,
        };
        if !self.stepping {
            let mut stand = self.trot.stand_on_ground(&self.go2, state, &feedback, DT_S);
            // From the pose it got up in, not at a jump: that would tip it on uneven ground.
            let left = (self.settle_until_s - self.time_s) / SETTLE_S;
            if let Some(risen) = self.risen.as_ref().filter(|_| left > 0.0) {
                for (angle, from) in stand.positions_rad.iter_mut().zip(risen) {
                    *angle += (from - *angle) * left;
                }
                for torque in &mut stand.feedforward_nm {
                    *torque *= 1.0 - left;
                }
            }
            return stand;
        }
        let [forward_m_s, lateral_m_s, yaw_rate_rad_s] = self.command;
        let command = VelocityCommand {
            forward_m_s,
            lateral_m_s,
            yaw_rate_rad_s,
        };
        if self.looks {
            let seen = |x: f64, y: f64| self.senses.sight.height_m(x, y);
            return self
                .trot
                .update_on_seen_ground(&self.go2, state, &feedback, &seen, &command, DT_S);
        }
        self.trot
            .update_on_ground(&self.go2, state, &feedback, &command, DT_S)
    }

    /// After a step: the speed shown, and whether it fell, left or finished.
    fn judge(&mut self) -> Result<(), LocomotionError> {
        let state = self.plant.base_state();
        let level = state.level_linear_velocity_m_s();
        let now = [level.x, level.y, state.angular_velocity_rad_s.z];
        for (mean, now) in self.measured.iter_mut().zip(now) {
            *mean += (now - *mean) * DT_S / SPEED_TAU_S;
        }
        if self.phase == Phase::Up {
            let [forward, left, turn] = std::array::from_fn(|i| self.measured[i] - self.command[i]);
            let tally = &mut self.tally;
            tally.time_s += DT_S;
            tally.distance_m += self.measured[0].hypot(self.measured[1]) * DT_S;
            tally.speed_error_m_s += (forward * forward + left * left) * DT_S;
            tally.turn_error_rad_s += turn * turn * DT_S;
        }
        let at = state.position_m;
        // The house has walls around it, and the field a hedge: beside one it is still inside.
        let edge_m = if self.pilot.is_some() {
            IN_WALL_M
        } else {
            EDGE_M
        };
        let [half_x, half_y] = course::SIZE_M.map(|size| 0.5 * size - edge_m);
        if at.x.abs() > half_x || at.y.abs() > half_y {
            self.phase = Phase::Left;
            self.walk = None;
            return Ok(());
        }
        if self.phase == Phase::Up
            && (state.tilt_rad() > FALLEN_TILT_RAD
                || self.plant.base_clearance_m()? < FALLEN_HEIGHT_M)
        {
            self.falls_down([at.x, at.y])?;
        }
        if self.phase == Phase::Fallen {
            let lain_s = self.time_s - self.fallen_at_s;
            let errand = self.carrier.as_ref().is_some_and(Carrier::is_busy);
            if (self.round.is_some() || errand) && lain_s >= round::GET_UP_AFTER_S {
                self.get_up()?;
            }
        }
        if self.phase != Phase::Up {
            return Ok(());
        }
        if let (Some(round), Some(pilot)) = (&mut self.round, &self.pilot) {
            let nav = &pilot.nav;
            if !round.is_over() && round.take(nav.state(), nav.reason(), [at.x, at.y]) {
                self.go_on();
            }
        }
        let state = self.pilot.as_ref().map(|pilot| pilot.nav.state());
        if matches!(
            state,
            Some(nav::State::NoWay | nav::State::Stuck | nav::State::Failed)
        ) {
            self.walk = None;
        }
        if let Some((_, from_s)) = self.walk {
            let arrived = state.map_or(at.x > course::FINISH_X_M, |s| s == nav::State::Arrived);
            if arrived {
                self.finished_s = Some(self.time_s - from_s);
                self.walk = None;
                self.wanted = [0.0; 3];
            }
        }
        Ok(())
    }

    /// The state for the page, averaging forces and torques since the last call.
    pub fn status(&mut self) -> Result<Status, LocomotionError> {
        let state = self.plant.base_state();
        let span_s = std::mem::take(&mut self.since_frame_s);
        let impulses = std::mem::take(&mut self.impulses);
        let feet = std::array::from_fn(|leg| Foot {
            down: self.down[leg],
            force_n: if span_s > 0.0 {
                (impulses[leg] / span_s).to_array()
            } else {
                [0.0; 3]
            },
        });
        Ok(Status {
            time_s: self.time_s,
            phase: self.phase,
            stepping: self.stepping,
            on_course: self.walk.is_some(),
            finished_s: self.finished_s,
            falls: self.falls,
            placed: self.placed,
            people: self.people.places(),
            person_bumps: self.people.touches(),
            position_m: state.position_m.to_array(),
            heading_rad: state.heading_rad(),
            height_m: self.plant.base_clearance_m()?,
            tilt_rad: state.tilt_rad(),
            command: self.command,
            measured: self.measured,
            torque_share: std::mem::take(&mut self.torque_share),
            feet,
            estimate: self.own.as_ref().and_then(|own| own.estimate),
            nav: self.pilot.as_ref().map(|pilot| {
                let believed = pilot.nav.pose().map(|pose| pilot.map.compose(pose));
                let at = state.position_m;
                let error_m = believed.map(|pose| (pose.x_m - at.x).hypot(pose.y_m - at.y));
                let goal = pilot.nav.goal().map(|[x, y]| {
                    let goal = pilot.map.transform_point(Vec3::new(x, y, 0.0));
                    [goal.x, goal.y]
                });
                NavStatus {
                    state: pilot.nav.state(),
                    pose: believed.map(|pose| [pose.x_m, pose.y_m, pose.yaw_rad]),
                    error_m,
                    goal,
                    reason: pilot.nav.reason().map(str::to_owned),
                }
            }),
            round: self.round.clone(),
            tidy: self.tidy.clone(),
            arm: self.carrier.as_ref().map(|carrier| ArmStatus {
                gap_m: carrier.arm.gap_m(self.plant.joint_positions_rad()),
                grip_n: carrier.touch.iter().flatten().map(|(_, n)| n).sum(),
                holds: carrier.holds(),
                fetch: carrier.errand.as_ref().map(|errand| FetchStatus {
                    stage: errand.built_in().map(Fetch::stage),
                    note: self.pilot.as_ref().and_then(|pilot| match &pilot.nav {
                        Navigator::Own(nav) if errand.built_in().is_none() => {
                            nav.note().map(str::to_owned)
                        }
                        _ => None,
                    }),
                    outcome: errand.outcome(),
                    from_m: errand.from_m,
                    to_m: errand.to_m,
                    size: errand.built_in().and_then(Fetch::size),
                    tries: errand.built_in().map_or(0, Fetch::tries),
                    took_s: errand.took_s,
                    brought: errand.brought,
                }),
            }),
        })
    }

    /// Seven numbers per drawn link: its position in metres and its orientation as x, y, z, w, for
    /// the body and then the hip, thigh, calf and foot of each of [`LEGS`], and the arm's
    /// [`arm::LINKS`] if it carries one.
    pub fn poses(&self) -> Result<Vec<f32>, LocomotionError> {
        let kinematics = self
            .go2
            .model()
            .kinematic()
            .forward_kinematics(self.plant.q())?;
        let mut poses = Vec::with_capacity(self.drawn.len() * 7);
        for &link in &self.drawn {
            let pose = kinematics.transforms()[link];
            let (p, r) = (pose.translation, pose.rotation);
            poses.extend([p.x, p.y, p.z, r.x, r.y, r.z, r.w].map(|value| value as f32));
        }
        Ok(poses)
    }

    /// Whether it carries the arm.
    pub fn has_arm(&self) -> bool {
        self.carrier.is_some()
    }

    /// The robot in the simulation.
    pub fn plant(&self) -> &QuadrupedTerrainSim {
        &self.plant
    }
}

/// Position and heading of a body in `state`.
fn pose(state: &rne_locomotion::BaseState) -> Pose2d {
    Pose2d::new(state.position_m.x, state.position_m.y, state.heading_rad())
}

/// `at`, or the nearest place around it where a robot with that heading has its feet on no wall
/// or box, nor beside a drop: on stairs at most. If there is one where nothing under it is `level_m`
/// higher or lower than its middle, it is that.
fn room_to_stand(
    terrain: &ColliderShape,
    at: [f64; 2],
    heading_rad: f64,
    level_m: f64,
) -> [f64; 2] {
    let (sin, cos) = heading_rad.sin_cos();
    let is_free = |[x, y]: [f64; 2], most_m: f64| {
        let height_m = |i: i32, j: i32| {
            let (u, v) = (f64::from(i) * 0.12, f64::from(j) * 0.12);
            terrain_height_m(terrain, x + cos * u - sin * v, y + sin * u + cos * v)
        };
        let middle_m = height_m(0, 0);
        (-3..=3).all(|i| {
            (-2..=2).all(|j| {
                let here_m = height_m(i, j);
                (here_m - middle_m).abs() < most_m
                    && (i == 3 || (height_m(i + 1, j) - here_m).abs() < STAND_STEP_M)
                    && (j == 2 || (height_m(i, j + 1) - here_m).abs() < STAND_STEP_M)
            })
        })
    };
    let first = |most_m| around(at).find(|&place| is_free(place, most_m));
    first(level_m)
        .or_else(|| first(f64::INFINITY))
        .unwrap_or(at)
}

/// `at`, or the nearest place around it with no wall or box within the reach of the legs.
fn room_to_fall(terrain: &ColliderShape, at: [f64; 2]) -> [f64; 2] {
    let is_free = |[x, y]: [f64; 2]| {
        let here_m = terrain_height_m(terrain, x, y);
        [0.25, 0.4, 0.55].iter().all(|r| {
            (0..24).all(|k| {
                let (sin, cos) = (f64::from(k) * TAU / 24.0).sin_cos();
                terrain_height_m(terrain, x + r * cos, y + r * sin) - here_m < FALL_STEP_M
            })
        })
    };
    around(at).find(|&place| is_free(place)).unwrap_or(at)
}

/// `at` and places around it, up to 60 cm away, the nearest first.
fn around(at: [f64; 2]) -> impl Iterator<Item = [f64; 2]> {
    (0..=12).flat_map(move |ring| {
        (0..16).map(move |k| {
            let (sin, cos) = (f64::from(k) * TAU / 16.0).sin_cos();
            let r = f64::from(ring) * 0.05;
            [at[0] + r * cos, at[1] + r * sin]
        })
    })
}

/// Where the robot touches the ground besides its feet: [`collision_spheres`], whose boxes are only
/// their corners, and points along the boxes' long edges, or the corner of a wall would come in
/// between them.
fn contact_points(go2: &Quadruped) -> Result<Vec<BodySphere>, LocomotionError> {
    let mut points = collision_spheres(go2)?;
    let corners: Vec<_> = points
        .iter()
        .filter(|p| p.radius_m == 0.0)
        .copied()
        .collect();
    for box_corners in corners.chunks(8) {
        for (i, a) in box_corners.iter().enumerate() {
            for b in &box_corners[i + 1..] {
                let along = b.center_local_m - a.center_local_m;
                let is_edge = along.to_array().iter().filter(|d| d.abs() > 1.0e-9).count() == 1;
                if is_edge && along.length() > LONG_EDGE_M {
                    let parts = (along.length() / POINT_EVERY_M).ceil();
                    points.extend((1..parts as usize).map(|k| BodySphere {
                        center_local_m: a.center_local_m + along * (k as f64 / parts),
                        ..*a
                    }));
                }
            }
        }
    }
    Ok(points)
}

/// The things around, as the sensors' rays meet them.
fn clutter(plant: &QuadrupedTerrainSim) -> Clutter {
    let things = (0..plant.thing_count()).filter_map(|i| plant.thing(i));
    Clutter::new(things.map(|(thing, at)| (thing.shape, at)).collect())
}

/// The built-in gait's tuning.
fn gait_params(course: Kind) -> TrotParams {
    let [brace_wider_m, brace_lower_m] = if course == Kind::Field {
        FIELD_BRACE_M
    } else {
        [0.0; 2]
    };
    TrotParams {
        brace_wider_m,
        brace_lower_m,
        brace_s: BRACE_S,
        swing_height_m: 0.10,
        raibert_gain_s: 0.08,
        attitude_gain: 0.0,
        ..TrotParams::default()
    }
}

/// Joint values in the order of [`LEGS`], hip, thigh and calf, from the model's order.
fn in_leg_order(go2: &Quadruped, values: &[f64]) -> [f64; 12] {
    std::array::from_fn(|i| values[go2.legs()[i / 3].joints[i % 3]])
}

/// The reverse of [`in_leg_order`].
fn from_leg_order(go2: &Quadruped, values: [f64; 12]) -> Vec<f64> {
    let mut ordered = vec![0.0; go2.actuated_count()];
    for (i, value) in values.into_iter().enumerate() {
        ordered[go2.legs()[i / 3].joints[i % 3]] = value;
    }
    ordered
}

fn clamp_command(command: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| {
        if command[i].is_finite() {
            command[i].clamp(-MAX_COMMAND[i], MAX_COMMAND[i])
        } else {
            0.0
        }
    })
}

/// `angle` within half a turn of zero.
pub(crate) fn wrap(angle: f64) -> f64 {
    let (sin, cos) = angle.sin_cos();
    sin.atan2(cos)
}
