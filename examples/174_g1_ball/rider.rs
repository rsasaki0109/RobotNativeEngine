//! The robot on the ball: what its motors are to do.

use crate::ball::{self, Ball, Patch, RADIUS_M};
use crate::course::{Course, Goal};
use crate::gait::{Gait, Swing, STEP_S};
use crate::load::{self, Grip, Load};
use crate::off::{leaning, Off, Way};
use crate::plan::{self, Along, Line, Plan, Stand, KNOTS, KNOT_S};
use crate::pose::{self, Place};
use g1_parkour::plant::{upright, Plant, State, CONTROL_HZ, PHYSICS_STEPS};
use g1_parkour::vault::{add_contact_shapes, Guard, GUARDS, HANDS};
use g1_parkour::walk::{hold_rotation, soles, FEET, GRAVITY_M_S2, SOLE, SOLE_MIDDLE};
use rne_ecs::Entity;
use rne_math::{Mat3, Quat, Vec3};
use rne_wbc::{
    ComTask, ContactPoint, FrameReference, FrameTask, MovingSupport, PostureTask, SupportTask,
    WholeBodyConfig, WholeBodyController, WholeBodyProblem,
};
use std::f64::consts::PI;
use std::fmt::Write as _;
use std::path::PathBuf;

const ROBOT_KG: f64 = 34.13;
const WEIGHT_N: f64 = ROBOT_KG * GRAVITY_M_S2;
/// From one posture to the next that it crouches through, and how many.
const DEEPER_M: f64 = 0.05;
const CROUCHES: usize = 8;
/// How far before the chest it holds a box.
const HOLDS_AHEAD_M: f64 = 0.35;
/// Center of mass over the top of the ball.
pub(crate) const TALL_M: f64 = 0.64;
/// It goes for its height as if it missed it by this at most: one that stretches
/// fast after it was pressed down flies off the ball.
const MISSES_M: f64 = 0.04;
/// Control steps from one plan to the next.
const PLAN_EVERY: u64 = 5;
/// How far the push of the feet must pass the ball's foot for each m/s^2.
const PUSH: f64 = 1.4 * ball::MASS_KG * RADIUS_M / WEIGHT_N;
/// Where the feet like to stand, to the side of the ball's top, in radians.
const OUT_RAD: f64 = 0.207;
/// Least way of a landing foot from the ball's top to the side, and how far
/// outward of its home and how far ahead and behind it may land.
const NEAR_M: f64 = 0.05;
const OUTWARD_M: f64 = 0.089;
const AHEAD_M: f64 = 0.11;
/// How far from the middle of a sole the plan lets the push go: behind and
/// ahead, where the ankle's motor is soon at its limit, and to the sides.
const SOLE_LENGTH_M: [f64; 2] = [0.056, 0.025];
const SOLE_WIDTH_M: [f64; 2] = [0.0287; 2];
/// How far the feet are turned outward, in radians.
const TOES_RAD: f64 = 0.03;
/// Least way between the middles of the soles, to the side, in a swing.
const APART_M: f64 = 0.10;
/// How far ahead of its home a foot lands, in steps' time of riding.
const LEAD: f64 = 0.40;
/// A swinging foot is lifted, and led outward past the other.
const LIFT_M: f64 = 0.03;
const BOW_M: f64 = 0.029;
/// How fast a foot goes on down that should have landed.
const SINKS_M_S: f64 = 0.2;
/// How fast what the ball does not do of what it is asked to is learned, and
/// the most of it.
const LEARNS_S_INV: f64 = 1.18;
const LEARNED_M_S2: f64 = 1.7;
/// How fast the feet come back to where they bear the body, and the ball to the
/// speed for it.
const RETURNS_S_INV: f64 = 8.0;
const STOPS_S_INV: f64 = 15.0;
/// How a standing foot is kept from sliding on the ball, and on it.
const SLIDING_S_INV: f64 = 40.0;
const LIFTING_S_INV2: f64 = 200.0;
const FRICTION: f64 = 0.7;

/// How far from the ball's middle the middle of a sole is that stands on it
/// with its four corners. The sole's middle is inside the ball then: as deep as
/// a flat foot sinks into a soft one.
fn sole_reach() -> f64 {
    let [long, wide] = [0.5 * (SOLE[2].x - SOLE[0].x), 0.5 * (SOLE[0].y + SOLE[2].y)];
    (RADIUS_M * RADIUS_M - long * long - wide * wide).sqrt()
}

/// A foot on the ball in the direction `up` from its middle, turned by `yaw`.
fn on_ball(middle: Vec3, up: Vec3, yaw: f64) -> Place {
    let lean = Quat::from_rotation_arc(Vec3::Y, up);
    Place {
        sole: middle + up * sole_reach(),
        rotation: lean * Quat::from_rotation_y(yaw) * upright(),
    }
}

/// Shins as slim as they are above the ankles, where they come close to the
/// ball.
fn slim(guard: Guard) -> Guard {
    let (link, _, _) = guard;
    if link.contains("knee") {
        (link, [0.064, 0.046, 0.30], [0.010, 0.0, -0.15])
    } else {
        guard
    }
}

/// A box that stands somewhere: its mass, its middle, and how it is turned.
pub(crate) type Stands = (f64, Vec3, f64);

/// The robot, the ball, and things that only stand there: by name, middle,
/// and size.
fn scene(robot: &str, posts: &[(String, Vec3, Vec3)], load: Option<Stands>) -> String {
    let mut text = format!(
        "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 174\n\n[ground]\nenabled = true\n\n\
         [[robots]]\npath = \"{robot}\"\n"
    );
    let round = format!("{{ shape = \"sphere\", radius_m = {RADIUS_M}");
    let mut object = |name: &str, at: Vec3, body: &str, shape: &str| {
        write!(
            text,
            "\n[[objects]]\nname = \"{name}\"\ntranslation_m = [{}, {}, {}]\n{body}\
             visual = {shape}, color_rgba = [0.8, 0.8, 0.8, 1.0] }}\n\
             collision = {shape} }}\nfriction = 1.0\n",
            at.x, at.y, at.z
        )
        .expect("write to a string");
    };
    let rolls = format!("body_type = \"dynamic\"\nmass_kg = {}\n", ball::MASS_KG);
    object(ball::NAME, Vec3::Y * RADIUS_M, &rolls, &round);
    if let Some((kg, middle, yaw)) = load {
        let size = load::SIZE_M;
        let shape = format!(
            "{{ shape = \"box\", size_m = [{}, {}, {}]",
            size.x, size.y, size.z
        );
        let falls = format!(
            "body_type = \"dynamic\"\nmass_kg = {kg}\nrotation_rpy_rad = [0.0, {yaw}, 0.0]\n"
        );
        object(load::NAME, middle, &falls, &shape);
    }
    for (name, middle, size) in posts {
        let shape = format!(
            "{{ shape = \"box\", size_m = [{}, {}, {}]",
            size.x, size.y, size.z
        );
        object(name, *middle, "", &shape);
    }
    text
}

/// What the robot is to do in one control step.
struct Act {
    /// Acceleration of the ball.
    roll: Vec3,
    /// Heading, and how fast it changes.
    yaw: f64,
    turning: f64,
    /// Where the foot in the air is to land, from the ball's middle.
    landing: Place,
    swing: Option<Swing>,
    /// Part of its full load that each foot may bear.
    loads: [f64; 2],
    /// Acceleration of the body upward, and pitch of the trunk and its rate, if
    /// it is to leave.
    leaves: Option<(f64, (f64, f64))>,
}

/// A robot on a ball.
#[allow(missing_debug_implementations)] // It holds a whole simulation.
pub(crate) struct Rider {
    pub(crate) plant: Plant,
    ball: Entity,
    /// How high its own center of mass is, without a box, and how fast it rises.
    own: [f64; 2],
    /// Its hold on the box, if it has one.
    pub(crate) grip: Option<Grip>,
    patch: Patch,
    controller: WholeBodyController,
    /// Joint angles of the posture it begins in.
    stand: Vec<f64>,
    /// The same, for each `DEEPER_M` that it crouches.
    crouched: Vec<Vec<f64>>,
    gait: Gait,
    steps: u64,
    /// Which step lifted a foot, from where on the ball, and how it was turned.
    lifted: Option<(i64, Vec3, Quat)>,
    memory: [Vec<f64>; 2],
    /// The plan: the ball's acceleration, and where the next foot lands.
    roll: Vec3,
    landing: Vec3,
    /// What the ball does besides what it is asked to, and its last speed.
    drag: Vec3,
    before: Option<Vec3>,
    /// When and how to get off the ball, if ever, and what it does for that.
    pub(crate) leaves: Option<(f64, Way)>,
    pub(crate) off: Option<Off>,
}

impl Rider {
    /// A robot that stands on the ball at the origin and begins to step at a
    /// time, and open hands if there is a box, that stands
    /// somewhere.
    pub(crate) fn new(
        posts: &[(String, Vec3, Vec3)],
        steps_from_s: f64,
        load: Option<Stands>,
    ) -> Self {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let robot = root.join("assets/robots/unitree_g1_ball.rne.robot.toml");
        let dir = root.join("target/g1-ball");
        std::fs::create_dir_all(&dir).expect("a place for the scene");
        // Several may be loaded at a time.
        let thread = format!("{:?}", std::thread::current().id());
        let thread: String = thread.chars().filter(char::is_ascii_digit).collect();
        let file = dir.join(format!("{}-{thread}.rne.scene.toml", std::process::id()));
        std::fs::write(&file, scene(&robot.display().to_string(), posts, load))
            .expect("write the scene");
        let mut plant = Plant::load(&file);
        std::fs::remove_file(&file).expect("remove the scene");
        for name in FEET {
            assert!(plant.sim.set_named_collider_friction(name, 1.0));
        }
        add_contact_shapes(&mut plant, &GUARDS.map(slim));
        let mut named = |wanted: &str| {
            let world = plant.sim.world_mut();
            let mut names = world.query::<(Entity, &rne_ecs::Name)>();
            let found = names.iter(world).find(|(_, name)| name.0 == wanted);
            found.map(|found| found.0)
        };
        let ball = named(ball::NAME).expect("ball");
        let entity = named(load::NAME);
        // Moments are put on links only.
        let link = rne_robot::Link {
            robot: ball,
            name: ball::NAME.into(),
        };
        plant.sim.world_mut().entity_mut(ball).insert(link);
        // Pose it high above everything, then set it down.
        plant.displace(0, Vec3::Y * 5.0);
        plant.step_slack();
        let middle = Ball::see(&plant, ball).middle;
        let feet = [-OUT_RAD, OUT_RAD].map(|out| {
            on_ball(
                middle,
                Vec3::new(0.0, out.cos(), out.sin()),
                -TOES_RAD * out.signum(),
            )
        });
        let com = middle + Vec3::Y * (RADIUS_M + TALL_M);
        let hold = |open_m: f64, deep_m: f64| {
            let apart_m = load::SIZE_M.z + 2.0 * open_m;
            let hold = load.map(|_| (apart_m, HOLDS_AHEAD_M));
            pose::stand(&plant.bodies[0], feet, com - Vec3::Y * deep_m, hold)
        };
        let (q, closed) = (hold(load::OPENS_M, 0.0), hold(0.0, 0.0));
        let crouches = 0..load.map_or(0, |_| CROUCHES);
        let crouched = crouches
            .map(|k| hold(0.0, k as f64 * DEEPER_M)[6..].to_vec())
            .collect();
        let names = plant.bodies[0].joints.clone();
        let angles = q[6..].iter().copied();
        let set: Vec<(&str, f64)> = names.iter().map(String::as_str).zip(angles).collect();
        assert!(plant.sim.set_joint_positions(&set));
        let now = plant.state(0);
        let above = Vec3::Y * 0.001;
        let there = Vec3::new(q[0], q[1], q[2]) + above;
        plant.displace(0, there - Vec3::new(now.q[0], now.q[1], now.q[2]));
        let grip = load.zip(entity).map(|((_, middle, _), entity)| {
            let body = &plant.bodies[0];
            let state = body.state_at(closed.clone(), vec![0.0; closed.len()]);
            let torso = state.motions[body.link_index("torso_link")].world_transform;
            let palms = [0, 1].map(|hand| {
                let pose = state.motions[body.link_index(HANDS[hand])].world_transform;
                pose.translation + pose.rotation * load::palm(hand)
            });
            for hand in HANDS {
                assert!(plant.sim.set_named_collider_friction(hand, 1.0));
            }
            let held = palms.map(|palm| palm - torso.translation);
            Grip::new(entity, held, palms[0].y - middle.y)
        });
        let limits = plant.bodies[0].torque_limit_nm.clone();
        Self {
            controller: WholeBodyController::new(WholeBodyConfig {
                com_weight: 970.0,
                posture_weight: 1.0,
                torque_limits_nm: Some(limits),
                enforce_torque_limits: true,
                enforce_contact_cones: true,
                force_regularization: 1.0e-3,
                ..WholeBodyConfig::default()
            }),
            plant,
            ball,
            grip,
            own: [0.0; 2],
            patch: Patch::default(),
            stand: closed[6..].to_vec(),
            crouched,
            gait: Gait::new(steps_from_s),
            steps: 0,
            lifted: None,
            memory: Default::default(),
            roll: Vec3::ZERO,
            landing: Vec3::Y,
            drag: Vec3::ZERO,
            before: None,
            leaves: None,
            off: None,
        }
    }

    pub(crate) fn seconds(&self) -> f64 {
        self.steps as f64 / CONTROL_HZ
    }

    pub(crate) fn ball(&self) -> Ball {
        Ball::see(&self.plant, self.ball)
    }

    /// Rides on for one control step, and says how it stands before it and
    /// which foot is in the air.
    pub(crate) fn step(&mut self, course: &Course) -> (State, Ball, Option<Swing>) {
        let t = self.seconds();
        let mut state = self.plant.state(0);
        self.own = [state.com.y, state.com_velocity.y];
        if let Some(grip) = &mut self.grip {
            let load = Load::see(&self.plant, grip.entity, grip.kg);
            grip.feel(t, &self.plant.bodies[0], &state, &load, course.at(t).yaw);
            if grip.has() {
                state = load.with(state, ROBOT_KG);
            }
        }
        let ball = self.ball();
        let touching = FEET.map(|foot| self.plant.touching(&[foot]));
        if let Some(torque) = self.leave(&state, &ball, touching, course, t) {
            self.push(ball, torque);
            return (state, ball, None);
        }
        let swing = self.gait.at(t, touching);
        if swing.is_none() && touching == [true; 2] {
            let ready =
                |(from_s, way): (f64, Way)| t > from_s && way.may_go(&state, &ball, &course.at(t));
            if self.leaves.is_some_and(ready) {
                self.off = Some(Off::Topple {
                    from_m: self
                        .leaves
                        .map_or(0.0, |(_, way)| way.gone_m(&state, &ball, &course.at(t))),
                    since: None,
                });
            }
        }
        if let Some(before) = self.before {
            // It was asked for the roll less the drag, so that what is missing
            // to the roll is the error of the drag.
            let did = (ball.velocity - before) * CONTROL_HZ;
            self.drag += (did - self.roll) * (LEARNS_S_INV / CONTROL_HZ);
            self.drag.y = 0.0;
            self.drag = self.drag.clamp_length_max(LEARNED_M_S2);
        }
        self.before = Some(ball.velocity);
        if self.steps.is_multiple_of(PLAN_EVERY) {
            self.look_ahead(&state, &ball, swing, course);
        }
        let goal = course.at(t);
        let lands_in = swing.map_or(0.0, |swing| (1.0 - swing.done) * swing.seconds);
        // Its heading is right in the middle of its time on the ball.
        let yaw = course.at(t + lands_in + 0.6 * STEP_S).yaw;
        let toes = swing.map_or(
            0.0,
            |swing| if swing.foot == 0 { TOES_RAD } else { -TOES_RAD },
        );
        let act = Act {
            roll: self.roll - self.drag,
            yaw: goal.yaw,
            turning: (course.at(t + 0.01).yaw - goal.yaw) / 0.01,
            landing: on_ball(Vec3::ZERO, self.landing, yaw + toes),
            swing,
            loads: self.gait.loads(),
            leaves: None,
        };
        let torque = self.torque(&state, &ball, &act);
        self.push(ball, torque);
        (state, ball, swing)
    }

    /// Gives the motors their torques for a control step.
    fn push(&mut self, ball: Ball, torque: Vec<f64>) {
        // A wrench lasts for one physics step only.
        let hold = self.patch.hold(ball.spin.y, 1.0 / CONTROL_HZ) * PHYSICS_STEPS as f64;
        assert!(self.plant.sim.apply_named_link_wrench(
            ball::NAME,
            ball.middle,
            Vec3::ZERO,
            Vec3::Y * hold
        ));
        self.plant.step(&[torque]);
        self.steps += 1;
    }

    /// Torques to get off the ball, if it is at that.
    fn leave(
        &mut self,
        state: &State,
        ball: &Ball,
        touching: [bool; 2],
        course: &Course,
        t: f64,
    ) -> Option<Vec<f64>> {
        let (_, way) = self.leaves?;
        if let Some(Off::Topple {
            since: Some(at), ..
        }) = self.off
        {
            if t - at > way.stretch_s {
                let body = &self.plant.bodies[0];
                self.off = Some(Off::air(&way, body, state, ball, t));
            }
        }
        let feet = soles(&self.plant.bodies[0], state);
        match self.off.as_mut()? {
            Off::Topple { from_m, since } => {
                let goal = course.at(t);
                let ahead = Quat::from_rotation_y(goal.yaw) * Vec3::X;
                let over = state.com - ball.middle;
                let gone_m = way.gone_m(state, ball, &goal);
                if gone_m > way.topples_m {
                    since.get_or_insert(t);
                }
                let (mut kick, mut eases) = (0.0, STOPS_S_INV);
                let (up, lean) = if let Some(at) = *since {
                    (kick, eases) = (way.kicks_m_s / way.stretch_s, 0.0);
                    // Faster by as much each moment that it is in time.
                    let left = (way.stretch_s - (t - at)).max(0.03);
                    ((way.up_m_s - state.com_velocity.y) / left, way.lean(t - at))
                } else {
                    let high = ball.middle.y + RADIUS_M + TALL_M - way.deep_m - state.com.y;
                    let part = (gone_m - *from_m) / (way.topples_m - *from_m).max(0.01);
                    let part = part.clamp(0.0, 1.0);
                    let lean = way.lean_rad * part * part * (3.0 - 2.0 * part);
                    (100.0 * high - 20.0 * state.com_velocity.y, (lean, 0.0))
                };
                // The feet bear the body without turning it while they are on
                // the line from the foot of the ball to it. They go ahead over
                // the ball as fast as it rolls.
                let part = 2.0 * RADIUS_M / state.com.y;
                let middle = (feet[0] + feet[1]) * 0.5 - ball.middle;
                let astray = middle - over * part - ahead * way.before_m;
                let follows = (state.com_velocity - ball.velocity) * part;
                let faster = follows - astray * RETURNS_S_INV - ball.velocity;
                let act = Act {
                    roll: Vec3::new(faster.x, 0.0, faster.z) * eases - ahead * kick,
                    yaw: goal.yaw,
                    turning: 0.0,
                    landing: on_ball(Vec3::ZERO, Vec3::Y, goal.yaw),
                    swing: None,
                    loads: [1.0; 2],
                    leaves: Some((up, lean)),
                };
                Some(self.torque(state, ball, &act))
            }
            Off::Air { jump, walker, .. } => {
                let touching = touching.contains(&true);
                let body = &self.plant.bodies[0];
                Some(jump.control(walker, body, touching, state, t).0)
            }
        }
    }

    /// Joint angles of the posture that it is to be near when it crouches.
    fn posture(&self, deep_m: f64) -> Vec<f64> {
        let at = (deep_m / DEEPER_M).max(0.0);
        let k = (at as usize).min(CROUCHES - 2);
        let [Some(less), Some(more)] = [k, k + 1].map(|k| self.crouched.get(k)) else {
            return self.stand.clone();
        };
        let part = (at - k as f64).min(1.0);
        let between = less.iter().zip(more).map(|(a, b)| a + (b - a) * part);
        between.collect()
    }

    /// Pushes the robot's chest for the next control step.
    pub(crate) fn shove(&mut self, force_n: Vec3) {
        let at = self.chest();
        let force = force_n * PHYSICS_STEPS as f64;
        let sim = &mut self.plant.sim;
        assert!(sim.apply_named_link_wrench("torso_link", at, force, Vec3::ZERO));
    }

    /// Where it is shoved.
    pub(crate) fn chest(&self) -> Vec3 {
        let torso = self.plant.sim.named_link_position_m("torso_link");
        torso.expect("torso") + Vec3::Y * 0.15
    }

    /// Plans the ball's way and the next landing, along and across the heading
    /// that the robot is to have now.
    fn look_ahead(&mut self, state: &State, ball: &Ball, swing: Option<Swing>, course: &Course) {
        let t = self.seconds();
        let goals: Vec<Goal> = (0..=KNOTS)
            .map(|knot| course.at(t + knot as f64 * KNOT_S))
            .collect();
        let facing = goals[0].yaw;
        let into = Quat::from_rotation_y(-facing);
        let soles = soles(&self.plant.bodies[0], state).map(|sole| into * (sole - ball.middle));
        let stands = self.gait.stands(swing);
        let out = sole_reach() * OUT_RAD.sin();
        let height = ball.middle.y + soles[0].y.max(soles[1].y);
        let seen = [state.com, state.com_velocity, ball.middle, ball.velocity].map(|v| into * v);
        let mut roll = Vec3::ZERO;
        let mut landing = into * self.landing * sole_reach();
        for (line, axis) in [0, 2].into_iter().enumerate() {
            let across = axis == 2;
            let along = Along {
                body: seen[0][axis],
                body_v: seen[1][axis],
                ball: seen[2][axis],
                ball_v: seen[3][axis],
            };
            let fixed = Line {
                ease: GRAVITY_M_S2 / state.com.y,
                share: height / state.com.y,
                push: PUSH,
                sole_m: [SOLE_LENGTH_M, SOLE_WIDTH_M][line],
                reach_m: if across {
                    [out - NEAR_M, OUTWARD_M]
                } else {
                    [AHEAD_M; 2]
                },
                beside: across,
            };
            let place = |stand: &Stand| {
                let then = &goals[stand.from.min(KNOTS)];
                let aside = Vec3::Z * if stand.foot == 0 { -out } else { out };
                let rides = (into * then.velocity)[axis];
                Stand {
                    now: stand.now.map(|_| soles[stand.foot][axis]),
                    home: (Quat::from_rotation_y(then.yaw - facing) * aside)[axis],
                    lead: if across { -rides * LEAD * STEP_S } else { 0.0 },
                    ..*stand
                }
            };
            let stands: Vec<Stand> = stands.iter().map(place).collect();
            let goal: Vec<(f64, f64)> = goals
                .iter()
                .map(|goal| ((into * goal.ball)[axis], (into * goal.velocity)[axis]))
                .collect();
            let plan: Plan = plan::plan(&fixed, &along, &stands, &goal, &mut self.memory[line]);
            roll[axis] = plan.roll;
            if let Some(at) = plan.landing {
                landing[axis] = at;
            }
        }
        self.roll = into.inverse() * roll;
        let aside = Vec3::new(landing.x, 0.0, landing.z);
        let aside = aside.clamp_length_max(0.9 * sole_reach());
        let up = (sole_reach().powi(2) - aside.length_squared()).sqrt();
        self.landing = into.inverse() * (aside + Vec3::Y * up).normalize();
    }

    /// The way of a foot through the air, around the ball.
    fn swing_task(&mut self, state: &State, ball: &Ball, act: &Act, swing: Swing) -> FrameTask {
        let body = &self.plant.bodies[0];
        let name = FEET[swing.foot];
        let motion = &state.motions[body.link_index(name)];
        let pose = motion.world_transform;
        let lifted = self.lifted.filter(|lifted| lifted.0 == swing.number);
        let (number, from, from_turn) = lifted.unwrap_or_else(|| {
            let sole = pose.translation + pose.rotation * SOLE_MIDDLE;
            (swing.number, sole - ball.middle, pose.rotation)
        });
        self.lifted = Some((number, from, from_turn));
        let to = act.landing;
        let round = Quat::from_rotation_arc(from.normalize(), to.sole.normalize());
        let round = round.to_scaled_axis();
        let outward = if swing.foot == 0 { -BOW_M } else { BOW_M };
        let out = Quat::from_rotation_y(act.yaw) * Vec3::Z * outward.signum();
        let aside = out * outward.abs();
        let ease = |u: f64| u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
        let path = |u: f64| {
            let s = ease(u);
            let hump = (PI * u).sin().powi(2);
            let far = from.length() * (1.0 - s) + to.sole.length() * s + LIFT_M * hump;
            Quat::from_scaled_axis(round * s) * from.normalize() * far + aside * hump
        };
        let u = swing.done;
        let e = 1.0e-3;
        let mid = u.clamp(e, 1.0 - e);
        let (ahead, behind) = (path(mid + e), path(mid - e));
        let speed = (ahead - behind) / (2.0 * e * swing.seconds);
        let bend = (ahead + behind - path(mid) * 2.0) / (e * swing.seconds).powi(2);
        let turn = to.rotation * from_turn.inverse();
        let turn = if turn.w < 0.0 { -turn } else { turn }.to_scaled_axis();
        let down = -to.sole.normalize() * SINKS_M_S;
        let late = swing.late_s > 0.0;
        let turning = 30.0 * (u * (1.0 - u)).powi(2) / swing.seconds;
        // Kept beside the foot that stands, whatever that does.
        let place = ball.middle + path(u) + down * swing.late_s;
        let other = &state.motions[body.link_index(FEET[1 - swing.foot])].world_transform;
        let other = other.translation + other.rotation * SOLE_MIDDLE;
        let short = (APART_M - (place - other).dot(out)).max(0.0);
        let reference = FrameReference {
            position_m: place + out * short,
            velocity_m_s: ball.velocity + if late { down } else { speed },
            acceleration_m_s2: act.roll + if late { Vec3::ZERO } else { bend },
            rotation: Quat::from_scaled_axis(turn * ease(u)) * from_turn,
            angular_velocity_rad_s: turn * turning,
        };
        let (gain, weight) = (900.0, 2.5e3);
        let damping = 2.0 * f64::sqrt(gain);
        let link = body.link(name);
        FrameTask::track(link, SOLE_MIDDLE, motion, &reference, gain, damping, weight)
    }

    /// Torques that push the ball as planned, with the body upright.
    fn torque(&mut self, state: &State, ball: &Ball, act: &Act) -> Vec<f64> {
        let mut frames: Vec<FrameTask> = act
            .swing
            .map(|swing| self.swing_task(state, ball, act, swing))
            .into_iter()
            .collect();
        let body = &self.plant.bodies[0];
        let mut contacts = Vec::new();
        let mut places = Vec::new();
        let mut drift = Vec::new();
        let mut most = Vec::new();
        for (foot, name) in FEET.into_iter().enumerate() {
            if act.swing.is_some_and(|swing| swing.foot == foot) {
                continue;
            }
            let motion = &state.motions[body.link_index(name)];
            for corner in SOLE {
                let arm = motion.world_transform.rotation * corner;
                let at = motion.world_transform.translation + arm;
                let turning = motion.angular_velocity_world_rad_s.cross(arm);
                let sliding = motion.linear_velocity_world_m_s + turning - ball.skin_velocity(at);
                let out = at - ball.middle;
                let gap = out.length() - RADIUS_M;
                contacts.push(ContactPoint::with_normal(
                    body.link(name),
                    corner,
                    FRICTION,
                    out,
                ));
                drift.push(
                    ball.skin_drift(at)
                        - sliding * SLIDING_S_INV
                        - out.normalize() * (gap * LIFTING_S_INV2),
                );
                places.push(at);
                most.push(
                    act.loads[foot] * if act.leaves.is_some() { 1.2 } else { 0.75 } * WEIGHT_N,
                );
            }
        }
        let on_ball = places.len();
        let mut load = None;
        if let Some(grip) = &self.grip {
            let t = self.seconds();
            let seen = Load::see(&self.plant, grip.entity, grip.kg);
            frames.extend(grip.tasks(body, state, &seen, t, act.yaw, act.turning));
            load = grip.has().then_some(seen);
        }
        if let Some(load) = &load {
            for touch in load.touches(body, state) {
                contacts.push(touch.point);
                places.push(touch.at);
                drift.push(touch.drift);
                most.push(touch.most_n);
            }
        }
        let count = places.len();
        let mobility: Vec<Mat3> = (0..count * count)
            .map(|pair| match ((pair / count), (pair % count), &load) {
                (at, from, _) if at < on_ball && from < on_ball => {
                    ball.mobility(places[at], places[from])
                }
                (at, from, Some(load)) if at >= on_ball && from >= on_ball => {
                    load.mobility(places[at], places[from])
                }
                _ => Mat3::ZERO,
            })
            .collect();
        let pushes = |(k, from): (usize, &Vec3)| {
            if k < on_ball {
                ball.push(*from)
            } else {
                Mat3::ZERO
            }
        };
        let per_force: Vec<Mat3> = places.iter().enumerate().map(pushes).collect();
        let support = MovingSupport {
            drift_m_s2: &drift,
            mobility: &mobility,
            task: Some(SupportTask {
                per_force: &per_force,
                acceleration_m_s2: act.roll,
                weight: 4.8e3,
            }),
        };
        // The body falls away from the push of the feet.
        let mut falls = state.com - ball.middle - act.roll * PUSH;
        falls *= GRAVITY_M_S2 / state.com.y;
        let (crouch, sinking) = self
            .grip
            .map_or((0.0, 0.0), |grip| grip.crouch(self.seconds()));
        let high = ball.middle.y + RADIUS_M + TALL_M - crouch - self.own[0];
        let high = high.clamp(-MISSES_M, MISSES_M);
        falls.y = 100.0 * high - 20.0 * (sinking + self.own[1]);
        if let Some((up, _)) = act.leaves {
            falls.y = up;
        }
        let com = ComTask {
            desired_position_m: state.com,
            desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: falls,
            position_gain_s_inv2: 0.0,
            velocity_gain_s_inv: 0.0,
        };
        let (lean, faster) = act.leaves.map_or((0.0, 0.0), |(_, lean)| lean);
        let facing = leaning(act.yaw, lean) * upright();
        let turning = Vec3::Y * act.turning - Quat::from_rotation_y(act.yaw) * Vec3::Z * faster;
        frames.extend([0, body.link_index("torso_link")].map(|link| {
            let motion = &state.motions[link];
            hold_rotation(body, link, motion, facing, turning, 200.0, 160.0)
        }));
        let posture = PostureTask {
            desired_joint_positions: self.posture(crouch),
            desired_joint_velocities: None,
            desired_joint_accelerations: None,
            position_gain_s_inv2: 60.0,
            velocity_gain_s_inv: 15.0,
        };
        let problem = WholeBodyProblem {
            contacts: &contacts,
            com: Some(&com),
            posture: Some(&posture),
            frames: &frames,
            joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
            support: Some(&support),
            normal_force_limits_n: Some(&most),
            ..WholeBodyProblem::default()
        };
        let torque = self
            .controller
            .solve_problem(&body.model, &state.q, &state.qd, &problem)
            .expect("a robot on a ball")
            .joint_torque_nm;
        if let Some(grip) = &mut self.grip {
            grip.borne_kg = load.map(|_| load::borne_kg(body, state, &torque));
        }
        torque
    }
}
