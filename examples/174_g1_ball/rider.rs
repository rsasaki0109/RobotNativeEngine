//! Balancing on the ball.

use crate::ball::{self, Ball, RADIUS_M};
use crate::plan::{self, Along, Line, Stand};
use crate::pose::{self, Place};
use g1_parkour::plant::{upright, Plant, State, CONTROL_HZ, PHYSICS_STEPS};
use g1_parkour::walk::{hold_rotation, FEET, GRAVITY_M_S2, SOLE, SOLE_MIDDLE};
use rne_ecs::Entity;
use rne_math::{Mat3, Quat, Vec3};
use rne_wbc::{
    ComTask, ContactPoint, FrameReference, FrameTask, MovingSupport, PostureTask, SupportTask, WholeBodyConfig,
    WholeBodyController, WholeBodyProblem,
};
use std::path::PathBuf;

/// What the robot weighs.
const G1_KG: f64 = 34.0;

/// How far beside the ball's foot the robot must push for each m/s^2 of it.
const PUSH: f64 = 1.4 * ball::MASS_KG * RADIUS_M / (G1_KG * GRAVITY_M_S2);

pub(crate) fn ev(name: &str, or: f64) -> f64 {
    std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(or)
}

fn scene(robot: &str) -> String {
    let r = RADIUS_M;
    let shape = format!("{{ shape = \"sphere\", radius_m = {r}");
    format!(
        "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 174\n\n[ground]\nenabled = true\n\n\
         [[robots]]\npath = \"{robot}\"\n\n[[objects]]\nname = \"{}\"\n\
         translation_m = [0.0, {r}, 0.0]\nbody_type = \"dynamic\"\nmass_kg = {}\n\
         visual = {shape}, color_rgba = [0.8, 0.8, 0.8, 1.0] }}\ncollision = {shape} }}\nfriction = 1.0\n",
        ball::NAME, ball::MASS_KG
    )
}

/// How far from the ball's middle the middle of a sole is that stands on it
/// with its four corners.
fn sole_reach() -> f64 {
    (RADIUS_M * RADIUS_M - 0.085 * 0.085 - 0.0275 * 0.0275_f64).sqrt()
}

/// A foot on the ball, `out` to the right of the top and `ahead` of it, in
/// radians, facing `yaw`.
fn on_ball(middle: Vec3, up: Vec3, yaw: f64) -> Place {
    let facing = Quat::from_rotation_y(yaw);
    let lean = Quat::from_rotation_arc(Vec3::Y, up);
    Place { sole: middle + up * sole_reach(), rotation: lean * facing * upright() }
}

/// Stepping on the spot of the ball: which foot is in the air, and how far.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Swing { foot: usize, u: f64, seconds: f64, number: i64, late: f64 }

/// Which feet stand, by the clock: a step is `step_s`, and both feet stand
/// for `double` of it, half at its begin and half at its end.
pub(crate) struct Gait { begin: f64, step_s: f64, double: f64 }

impl Gait {
    /// When step `number` lifts its foot, and when it lands.
    fn span(&self, number: i64) -> (f64, f64) {
        let start = self.begin + number as f64 * self.step_s;
        let d = 0.5 * self.double * self.step_s;
        (start + d, start + self.step_s - d)
    }
    fn at(&self, t: f64) -> Option<Swing> {
        let number = ((t - self.begin) / self.step_s).floor() as i64;
        if number < 0 { return None; }
        let (up, down) = self.span(number);
        (up <= t && t < down).then(|| Swing { foot: (number % 2) as usize, u: (t - up) / (down - up), seconds: down - up, number, late: 0.0 })
    }
}

/// The way to go: along +x, out to the side by `aside_m` and back.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Course { begin_s: f64, seconds: f64, far_m: f64, aside_m: f64 }

/// Where the ball is to be, how fast, and which way the robot faces.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Goal { ball: Vec3, velocity: Vec3, yaw: f64 }

impl Course {
    fn at(&self, t: f64) -> Goal {
        let wave = std::f64::consts::TAU;
        let u = ((t - self.begin_s) / self.seconds).clamp(0.0, 1.0);
        // Speeds up over the first part and slows down over the last.
        let ramp = ev("RAMP", 0.25);
        let gone = |x: f64| x * x * x * (1.0 - 0.5 * x) * ramp;
        let fast = |x: f64| x * x * (3.0 - 2.0 * x);
        let (done, rate) = if u < ramp { (gone(u / ramp), fast(u / ramp)) }
            else if u > 1.0 - ramp { (1.0 - ramp - gone((1.0 - u) / ramp), fast((1.0 - u) / ramp)) }
            else { (u - 0.5 * ramp, 1.0) };
        let (done, rate) = (done / (1.0 - ramp), rate / (1.0 - ramp) / self.seconds);
        // x is not quite the length gone, but nearly in step with it.
        let slope = 0.5 * wave * self.aside_m * (wave * done).sin();
        let way = Vec3::new(self.far_m, 0.0, slope);
        let side = 0.5 * self.aside_m * (1.0 - (wave * done).cos());
        Goal {
            ball: Vec3::new(self.far_m * done, 0.0, side),
            velocity: way * rate,
            yaw: if self.far_m > 0.0 { -slope.atan2(self.far_m) } else { 0.0 },
        }
    }
}

pub(crate) struct Rider {
    liftoff: Option<(i64, Vec3, Quat)>,
    pub(crate) plant: Plant,
    stand: Vec<f64>,
    ball: Entity,
    controller: WholeBodyController,
}

impl Rider {
    pub(crate) fn new() -> Self {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let robot = root.join("assets/robots/unitree_g1_ball.rne.robot.toml");
        let dir = root.join("target/g1-ball");
        std::fs::create_dir_all(&dir).expect("dir");
        let file = dir.join(format!("{}.rne.scene.toml", std::process::id()));
        std::fs::write(&file, scene(&robot.display().to_string())).expect("scene");
        let mut plant = Plant::load(&file);
        std::fs::remove_file(&file).expect("remove");
        if ev("DUMP", 0.0) > 0.0 {
            for e in plant.sim.world().iter_entities() {
                let n = e.get::<rne_ecs::Name>().map(|n| n.0.clone()).unwrap_or_default();
                if let Some(c) = e.get::<rne_physics::Collider>() { println!("{n}: {c:?} {:?}", e.contains::<rne_physics::RigidBody>()); }
            }
        }
        for name in FEET {
            assert!(plant.sim.set_named_collider_friction(name, 1.0));
        }
        let ball = plant.sim.world().iter_entities()
            .find(|e| e.get::<rne_ecs::Name>().is_some_and(|n| n.0 == ball::NAME))
            .expect("ball").id();
        // Moments can be put on links only.
        plant.sim.world_mut().entity_mut(ball).insert(rne_robot::Link { robot: ball, name: ball::NAME.into() });
        // Pose it high above everything, then set it down.
        plant.displace(0, Vec3::Y * 5.0);
        plant.step_slack();
        let middle = Ball::see(&plant, ball).middle;
        let out = ev("OUT", 0.17);
        let feet = [-out, out].map(|out| on_ball(middle, Vec3::new(0.0, out.cos(), out.sin()), 0.0));
        let com = middle + Vec3::Y * (RADIUS_M + ev("H", 0.64));
        let q = pose::stand(&plant.bodies[0], feet, com, 0.0);
        let names = plant.bodies[0].joints.clone();
        let set: Vec<(&str, f64)> = names.iter().map(String::as_str).zip(q[6..].iter().copied()).collect();
        for (n, a) in &set { if n.contains("left") && !n.contains("should") { eprint!("{n} {a:.2}  "); } }
        eprintln!();
        assert!(plant.sim.set_joint_positions(&set));
        let now = plant.state(0);
        plant.displace(0, Vec3::new(q[0], q[1] + 0.001, q[2]) - Vec3::new(now.q[0], now.q[1], now.q[2]));
        let limits = plant.bodies[0].torque_limit_nm.clone();
        Self {
            controller: WholeBodyController::new(WholeBodyConfig {
                com_weight: ev("WCOM", 5.0e2),
                posture_weight: 1.0,
                torque_limits_nm: Some(limits),
                enforce_torque_limits: true,
                enforce_contact_cones: true,
                force_regularization: ev("FREG", 1.0e-3),
                ..WholeBodyConfig::default()
            }),
            plant,
            ball,
            liftoff: None,
            stand: q[6..].to_vec(),
        }
    }

    pub(crate) fn torque(&mut self, state: &State, ball: &Ball, roll: Vec3, facing: (f64, f64), land: Place, swing: Option<Swing>, shares: [f64; 2]) -> (Vec<f64>, Vec3, bool) {
        let body = &self.plant.bodies[0];
        let height = state.com.y;
        let ease = GRAVITY_M_S2 / height;
        let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
        let mut push = flat(state.com - ball.middle - roll * PUSH) * ease;
        let tall = ball.middle.y + RADIUS_M + ev("H", 0.64);
        push.y = 100.0 * (tall - height) - 20.0 * state.com_velocity.y;
        let com = ComTask {
            desired_position_m: state.com, desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: push, position_gain_s_inv2: 0.0, velocity_gain_s_inv: 0.0,
        };
        let mut contacts = Vec::new();
        let mut places = Vec::new();
        let mut drift = Vec::new();
        let mut caps = Vec::new();
        let mut frames = Vec::new();
        for (foot, name) in FEET.into_iter().enumerate() {
            let motion = &state.motions[body.link_index(name)];
            if let Some(swing) = swing.filter(|swing| swing.foot == foot) {
                let pose = motion.world_transform;
                let (_, from, from_turn) = match self.liftoff {
                    Some(liftoff) if liftoff.0 == swing.number => liftoff,
                    _ => {
                        let sole = pose.translation + pose.rotation * SOLE_MIDDLE;
                        let new = (swing.number, sole - ball.middle, pose.rotation);
                        self.liftoff = Some(new);
                        new
                    }
                };
                let to = land;
                let u = swing.u;
                let lift = ev("LIFT", 0.045);
                let ease_in = |u: f64| u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
                // Around the ball, not through it.
                let round = Quat::from_rotation_arc(from.normalize(), to.sole.normalize()).to_scaled_axis();
                // And clear of the foot that stands.
                let aside = Quat::from_rotation_y(facing.0) * Vec3::Z * if foot == 0 { -ev("BOW", 0.02) } else { ev("BOW", 0.02) };
                let path = |u: f64| {
                    let u = u.clamp(0.0, 1.0);
                    let s = ease_in(u);
                    let far = from.length() * (1.0 - s) + to.sole.length() * s + lift * (std::f64::consts::PI * u).sin().powi(2);
                    Quat::from_scaled_axis(round * s) * from.normalize() * far + aside * (std::f64::consts::PI * u).sin().powi(2)
                };
                let e = 1.0e-3;
                let mid = u.clamp(e, 1.0 - e);
                let (s, ds) = (ease_in(u), 30.0 * u * u * (1.0 - u) * (1.0 - u) / swing.seconds);
                let speed = (path(mid + e) - path(mid - e)) / (2.0 * e) / swing.seconds;
                let pull = (path(mid + e) + path(mid - e) - path(mid) * 2.0) / (e * e) / swing.seconds / swing.seconds;
                let down = -to.sole.normalize() * ev("DOWN", 0.2);
                let late = swing.late > 0.0;
                let turn = to.rotation * from_turn.inverse();
                let turn = (if turn.w < 0.0 { -turn } else { turn }).to_scaled_axis();
                let reference = FrameReference {
                    position_m: ball.middle + path(u) + down * swing.late,
                    velocity_m_s: ball.velocity + if late { down } else { speed },
                    acceleration_m_s2: roll + if late { Vec3::ZERO } else { pull },
                    rotation: Quat::from_scaled_axis(turn * s) * from_turn,
                    angular_velocity_rad_s: turn * ds,
                };
                frames.push(FrameTask::track(body.link(name), SOLE_MIDDLE, motion, &reference, ev("KF", 900.0), 2.0 * ev("KF", 900.0).sqrt(), ev("WF", 1.0e3)));
                continue;
            }
            for corner in SOLE {
                let arm = motion.world_transform.rotation * corner;
                let at = motion.world_transform.translation + arm;
                let velocity = motion.linear_velocity_world_m_s + motion.angular_velocity_world_rad_s.cross(arm);
                contacts.push(ContactPoint::with_normal(body.link(name), corner, 0.7, at - ball.middle));
                let up = (at - ball.middle).normalize();
                let gap = (at - ball.middle).length() - RADIUS_M;
                drift.push(ball.skin_drift(at) - (velocity - ball.skin_velocity(at)) * ev("KS", 40.0) - up * (gap * ev("KG", 200.0)));
                places.push(at);
                caps.push(shares[foot] * ev("CAP", 1.5) * 335.0 * 0.5 * (1.0 - (gap - 0.001) / ev("GAP", 99.0)).clamp(0.02, 1.0));
            }
        }
        let mobility: Vec<Mat3> = places.iter().flat_map(|at| places.iter().map(move |from| ball.mobility(*at, *from))).collect();
        let per_force: Vec<Mat3> = places.iter().map(|from| ball.push(*from)).collect();
        let support = MovingSupport {
            drift_m_s2: &drift, mobility: &mobility,
            task: Some(SupportTask { per_force: &per_force, acceleration_m_s2: roll, weight: ev("WB", 1.0e3) }),
        };
        let torso = body.link_index("torso_link");
        frames.extend([0, torso].map(|link| hold_rotation(body, link, &state.motions[link], Quat::from_rotation_y(facing.0) * upright(), Vec3::Y * facing.1, 200.0, ev("WT", 5.0e2))));
        let posture = PostureTask {
            desired_joint_positions: self.stand.clone(),
            desired_joint_velocities: None, desired_joint_accelerations: None,
            position_gain_s_inv2: 60.0, velocity_gain_s_inv: 15.0,
        };
        let solution = self.controller.solve_problem(&body.model, &state.q, &state.qd, &WholeBodyProblem {
            contacts: &contacts, com: Some(&com), posture: Some(&posture), frames: &frames,
            joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
            support: Some(&support), normal_force_limits_n: Some(&caps), ..WholeBodyProblem::default()
        }).expect("solve");
        let mut pushed = Vec3::ZERO;
        for (p, f) in per_force.iter().zip(&solution.contact_forces_world_n) { pushed += *p * *f; }
        if ev("PRED", 0.0) > 0.0 {
            let f = |k: usize| { let v: Vec3 = solution.contact_forces_world_n[k..k + 4].iter().copied().sum(); v.to_array().map(|x| x.round()) };
            print!("asked {:?} pred {:?} com {:?} F {:?} {:?} ", roll.to_array().map(|x| (x * 100.0).round() / 100.0), pushed.to_array().map(|x| (x * 100.0).round() / 100.0),
                solution.com_acceleration_m_s2.to_array().map(|x| (x * 100.0).round() / 100.0), f(0), if places.len() > 4 { f(4) } else { [0.0; 3] });
        }
        (solution.joint_torque_nm, roll, solution.torque_saturated)
    }
}


/// Feet by the clock, and as they touch.
struct Feet {
    /// Number of the step whose foot has landed.
    landed: i64,
    /// When a foot last came down.
    came: [f64; 2],
}

pub(crate) fn try_out() {
    let mut rider = Rider::new();
    let end = (ev("END", 20.0) * CONTROL_HZ) as u64;
    let shove = Vec3::new(ev("VX", 0.0), 0.0, ev("VZ", 0.0));
    let gait = Gait { begin: ev("BEGIN", 1.0), step_s: ev("STEP", 0.22), double: ev("DOUBLE", 0.4) };
    let mut feet = Feet { landed: -1, came: [-9.0; 2] };
    let mut warm = [Vec::new(), Vec::new()];
    let mut roll = Vec3::ZERO;
    let mut film = std::env::var("FILM").ok().map(|_| crate::film::Recorder::default());
    let (mut worst, mut close, mut slid, mut far) = (0.0_f64, 9.0_f64, 0.0_f64, 0.0_f64);
    let mut land = [0.0; 2];
    let mut land_world = Vec3::ZERO;
    let mut broken = [0.0; 2];
    let reach = sole_reach();
    let out_m = reach * ev("OUT", 0.17).sin();
    let course = Course { begin_s: ev("GO", 4.0), seconds: ev("SECS", 10.0), far_m: ev("FAR", 0.0), aside_m: ev("ASIDE", 0.0) };
    let mut patch = ball::Patch::default();
    let (mut drag, mut before, mut wanted) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
    let (mut astray, mut turned) = (0.0_f64, 0.0_f64);
    for k in 0..end {
        let state = rider.plant.state(0);
        let ball = Ball::see(&rider.plant, rider.ball);
        let t = k as f64 / CONTROL_HZ;
        // The step now, held on for a foot that is late, cut for an early one.
        let number = ((t - gait.begin) / gait.step_s).floor() as i64;
        let mut swing = gait.at(t);
        if number >= 0 && feet.landed < number {
            let (up, down) = gait.span(number);
            let touching = rider.plant.touching(&[FEET[(number % 2) as usize]]);
            if t > up + ev("EARLY", 0.5) * (down - up) && touching { feet.landed = number; feet.came[(number % 2) as usize] = t; }
            else if t >= down { swing = Some(Swing { foot: (number % 2) as usize, u: 1.0, seconds: down - up, number, late: t - down }); }
        }
        if swing.is_some_and(|s| s.number <= feet.landed) { swing = None; }
        let soles = g1_parkour::walk::soles(&rider.plant.bodies[0], &state).map(|s| s - ball.middle);
        if k % ev("EVERY", 10.0) as u64 == 0 {
            // When each foot stands in the time to come.
            let knot = |time: f64| ((time - t) / plan::KNOT_S).round().max(0.0) as usize;
            let mut stands: Vec<(usize, usize, usize, bool)> = Vec::new();
            for foot in 0..2 {
                let mut from = Some((0, true));
                if swing.is_some_and(|s| s.foot == foot) { from = None; }
                for n in number.max(0)..number.max(0) + 12 {
                    if (n % 2) as usize != foot || n <= feet.landed { continue; }
                    let (up, down) = gait.span(n);
                    if let Some((begin, now)) = from { let until = knot(up); if until > begin { stands.push((foot, begin, until, now)); } }
                    let begin = knot(down).max(usize::from(from.is_none() || n > number));
                    if begin >= plan::KNOTS { from = None; break; }
                    from = Some((begin, false));
                }
                if let Some((begin, now)) = from { stands.push((foot, begin, 999, now)); }
            }
            stands.sort_by_key(|s| s.1);
            let ease = GRAVITY_M_S2 / state.com.y;
            let height = ball.middle.y + soles.iter().map(|s| s.y).fold(0.0, f64::max);
            // All of it as seen by the robot, facing where it is to face now.
            let facing = course.at(t).yaw;
            let into = Quat::from_rotation_y(-facing);
            let goals: Vec<Goal> = (0..=plan::KNOTS).map(|i| course.at(t + i as f64 * plan::KNOT_S)).collect();
            let mut ask = Vec3::ZERO;
            for axis in [0, 2] {
                let a = axis / 2;
                let now = Along { com: (into * state.com)[axis], com_v: (into * state.com_velocity)[axis], ball: (into * ball.middle)[axis], ball_v: (into * ball.velocity)[axis] };
                let line = Line {
                    ease, share: height / state.com.y, push: PUSH,
                    half: if a == 0 { ev("HX", 0.06) } else { ev("HZ", 0.018) },
                    reach: if a == 0 { [ev("RX", 0.1); 2] } else { [(out_m - ev("NEAR", 0.042)).max(0.0), ev("RZ", 0.04)] }, beside: a == 1,
                };
                let goal: Vec<(f64, f64)> = goals.iter().map(|g| ((into * g.ball)[axis], (into * g.velocity)[axis])).collect();
                let list: Vec<Stand> = stands.iter().map(|s| Stand { foot: s.0, from: s.1, until: s.2, now: s.3.then(|| (into * soles[s.0])[axis]),
                    lead: if a == 0 { 0.0 } else { -(into * goals[s.1.min(plan::KNOTS)].velocity)[axis] * ev("LEAD", 0.6) * gait.step_s },
                    home: (Quat::from_rotation_y(goals[s.1.min(plan::KNOTS)].yaw - facing) * Vec3::Z * if s.0 == 0 { -out_m } else { out_m })[axis] }).collect();
                let (u, lands, off) = plan::plan(&line, &now, &list, &goal, &mut warm[a]);
                ask[axis] = u;
                broken[a] = off;
                if let Some(first) = lands.first() { land[a] = *first; }
            }
            roll = into.inverse() * ask;
            land_world = into.inverse() * Vec3::new(land[0], 0.0, land[1]);
        }
        // What the ball did not do of what it was asked to, over a while.
        if k > 0 {
            let did = (ball.velocity - before) * CONTROL_HZ;
            drag += (did - wanted) * (ev("KD", 1.0) / CONTROL_HZ);
            drag.y = 0.0;
            drag = drag.clamp_length_max(ev("DMAX", 2.0));
        }
        before = ball.velocity;
        wanted = roll;
        let asked = roll - drag;
        let share = |foot: usize| {
            let mut most: f64 = ((t - feet.came[foot]) / ev("LOAD", 0.025)).clamp(0.05, 1.0);
            for n in [number, number + 1] {
                if n >= 0 && n > feet.landed && (n % 2) as usize == foot { let (up, _) = gait.span(n); if up > t { most = most.min((up - t) / ev("LOAD", 0.025)); } }
            }
            most.max(0.02)
        };
        let up = land_world;
        let up = (up + Vec3::Y * (reach * reach - up.length_squared()).max(0.01).sqrt()) / reach;
        let goal = course.at(t);
        let until = swing.map_or(0.0, |s| (1.0 - s.u) * s.seconds);
        let place = on_ball(Vec3::ZERO, up, course.at(t + until + 0.6 * gait.step_s).yaw);
        let turning = (course.at(t + 0.01).yaw - goal.yaw) / 0.01;
        let (torque, _, sat) = rider.torque(&state, &ball, asked, (goal.yaw, turning), place, swing, [share(0), share(1)]);
        if k as f64 % ev("LOG", 250.0) == 0.0 {
            let mm = |v: Vec3| v.to_array().map(|x| (x * 1000.0).round() as i64);
            println!("{t:.2} com {:?} v {:?} ball {:?} v {:?} want {:?} feet {:?} land {:?} broken {:.3} {:.3} yaw {:.1} spin {:.2} sat {sat} {:?}",
                mm(state.com), mm(state.com_velocity), mm(ball.middle), mm(ball.velocity), mm(roll), soles.map(mm), land.map(|x| (x * 1000.0).round()), broken[0], broken[1], state.q[4].to_degrees(), ball.spin.y, swing.map(|s| (s.foot, (s.u * 100.0).round(), s.late)));
        }
        if ev("HF", 0.0) > 0.0 && k as f64 % ev("LOG", 250.0) == 0.0 {
            let f = Quat::from_rotation_y(-goal.yaw);
            let mm = |v: Vec3| [v.x, v.z].map(|x| (x * 1000.0).round() as i64);
            println!("{t:.2} psi {:.0} rate {:.2} err {:?} v {:?} of {:?} com-ball {:?} comv {:?} feet {:?} {:?} land {:?} ask {:?} drag {:?} brk {:.3} {:.3} {:?}", goal.yaw.to_degrees(), turning, mm(f * (ball.middle - goal.ball)), mm(f * ball.velocity), mm(f * goal.velocity), mm(f * (state.com - ball.middle)), mm(f * state.com_velocity), mm(f * soles[0]), mm(f * soles[1]), land.map(|x| (x * 1000.0).round() as i64), mm(f * roll), mm(f * drag), broken[0], broken[1], swing.map(|s| s.foot));
        }
        if ev("SLIP", 0.0) > 0.0 && k as f64 % ev("LOG", 250.0) == 0.0 {
            let mm = |v: Vec3| v.to_array().map(|x| (x * 1000.0).round() as i64);
            let floor = ball.velocity + ball.spin.cross(Vec3::Y * -RADIUS_M);
            print!("   floor slip {:?}", mm(floor));
            for name in FEET {
                let m = &state.motions[rider.plant.bodies[0].link_index(name)];
                let arm = m.world_transform.rotation * SOLE_MIDDLE;
                let at = m.world_transform.translation + arm;
                let v = m.linear_velocity_world_m_s + m.angular_velocity_world_rad_s.cross(arm) - ball.skin_velocity(at);
                let gaps = SOLE.map(|c| ((m.world_transform.translation + m.world_transform.rotation * c - ball.middle).length() - RADIUS_M) * 1000.0).map(|x| x.round() as i64);
                print!(" | {name:.5} slip {:?} turn {:.1} gaps {gaps:?}", mm(v), m.angular_velocity_world_rad_s.y - ball.spin.y);
            }
            println!();
        }
        if state.com.y < 0.8 || !state.com.y.is_finite() { println!("fell at {t:.2}"); return; }
        if (ev("AT", 3.0)..ev("AT", 3.0) + ev("FOR", 0.15)).contains(&t) && shove != Vec3::ZERO {
            assert!(rider.plant.sim.apply_named_link_wrench("torso_link", state.motions[rider.plant.bodies[0].link_index("torso_link")].world_transform.translation + Vec3::Y * 0.15, shove * PHYSICS_STEPS as f64, Vec3::ZERO), "shove");
        }
        let miss = (ball.middle - goal.ball - Vec3::Y * RADIUS_M).length();
        if t > course.begin_s + course.seconds + 1.0 { worst = worst.max(miss); } else { astray = astray.max(miss); }
        let facing = Quat::from_rotation_y(-goal.yaw);
        turned = turned.max((state.q[4] - goal.yaw).abs());
        // A wrench lasts for one of the physics steps only.
        let hold = patch.hold(ball.spin.y, 1.0 / CONTROL_HZ);
        assert!(rider.plant.sim.apply_named_link_wrench(ball::NAME, ball.middle, Vec3::ZERO, Vec3::Y * hold * PHYSICS_STEPS as f64), "patch");
        let apart = facing * (soles[1] - soles[0]);
        if t > 0.5 && apart.x.abs() < 0.17 { close = close.min(apart.z); }
        far = far.max((facing * soles[0]).x.abs()).max((facing * soles[1]).x.abs());
        for (foot, name) in FEET.iter().enumerate() {
            if swing.is_some_and(|s| s.foot == foot) || !rider.plant.touching(&[name]) { continue; }
            let m = &state.motions[rider.plant.bodies[0].link_index(name)];
            let arm = m.world_transform.rotation * SOLE_MIDDLE;
            slid += (m.linear_velocity_world_m_s + m.angular_velocity_world_rad_s.cross(arm) - ball.skin_velocity(m.world_transform.translation + arm)).length() / CONTROL_HZ;
        }
        if let Some(film) = &mut film {
            let at = state.motions[rider.plant.bodies[0].link_index("torso_link")].world_transform.translation + Vec3::Y * 0.15;
            let shows = shove != Vec3::ZERO && (ev("AT", 3.0)..ev("AT", 3.0) + 0.5).contains(&t);
            let pose = rider.plant.sim.named_transform(ball::NAME).expect("ball");
            film.record(&rider.plant, rne_math::Transform3 { translation: pose.translation, rotation: pose.rotation, scale: Vec3::ONE }, shows.then_some((at, shove)));
        }
        rider.plant.step(&[torque]);
    }
    if let (Some(film), Ok(dir)) = (&film, std::env::var("FILM")) {
        film.render(std::path::Path::new(&dir), (1280, 720), ev("SKIP", 1.0) as usize).expect("film");
    }
    println!("stood off {:.0} mm, close {:.0} mm, slip {:.0} mm, ahead {:.0} mm, astray {:.0} mm, turned {:.1} deg", worst * 1000.0, close * 1000.0, slid * 1000.0, far * 1000.0, astray * 1000.0, turned.to_degrees());
}
