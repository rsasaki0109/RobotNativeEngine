//! Balancing on the ball.

use crate::ball::{self, Ball, RADIUS_M};
use crate::pose::{self, Place};
use g1_parkour::plant::{upright, Plant, State, CONTROL_HZ};
use g1_parkour::walk::{hold_rotation, stand_angle, FEET, GRAVITY_M_S2, SOLE, SOLE_MIDDLE};
use rne_ecs::Entity;
use rne_math::{Mat3, Quat, Vec3};
use rne_wbc::{
    ComTask, ContactPoint, MovingSupport, PostureTask, SupportTask, WholeBodyConfig,
    WholeBodyController, WholeBodyProblem,
};
use std::path::PathBuf;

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
fn on_ball(middle: Vec3, ahead: f64, out: f64, yaw: f64) -> Place {
    let facing = Quat::from_rotation_y(yaw);
    let up = facing * Vec3::new(ahead.sin(), 1.0, out.sin()).normalize();
    let lean = Quat::from_rotation_arc(Vec3::Y, up);
    Place { sole: middle + up * sole_reach(), rotation: lean * facing * upright() }
}

pub(crate) struct Rider {
    pub(crate) plant: Plant,
    ball: Entity,
    controller: WholeBodyController,
}

impl Rider {
    pub(crate) fn new() -> Self {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let robot = root.join("assets/robots/unitree_g1_fused.rne.robot.toml");
        let dir = root.join("target/g1-ball");
        std::fs::create_dir_all(&dir).expect("dir");
        let file = dir.join(format!("{}.rne.scene.toml", std::process::id()));
        std::fs::write(&file, scene(&robot.display().to_string())).expect("scene");
        let mut plant = Plant::load(&file);
        std::fs::remove_file(&file).expect("remove");
        for name in FEET {
            assert!(plant.sim.set_named_collider_friction(name, 1.0));
        }
        let ball = plant.sim.world().iter_entities()
            .find(|e| e.get::<rne_ecs::Name>().is_some_and(|n| n.0 == ball::NAME))
            .expect("ball").id();
        // Pose it high above everything, then set it down.
        plant.displace(0, Vec3::Y * 5.0);
        plant.step_slack();
        let middle = Ball::see(&plant, ball).middle;
        let out = ev("OUT", 0.24);
        let feet = [on_ball(middle, 0.0, -out, 0.0), on_ball(middle, 0.0, out, 0.0)];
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
                com_weight: ev("WCOM", 1.0e2),
                posture_weight: 1.0,
                torque_limits_nm: Some(limits),
                enforce_torque_limits: true,
                enforce_contact_cones: true,
                force_regularization: ev("FREG", 1.0e-3),
                ..WholeBodyConfig::default()
            }),
            plant,
            ball,
        }
    }

    pub(crate) fn torque(&mut self, state: &State, ball: &Ball) -> (Vec<f64>, Vec3, bool) {
        let body = &self.plant.bodies[0];
        let height = state.com.y;
        let ease = GRAVITY_M_S2 / height;
        // The ball under the body, as a pendulum that stands on its middle.
        let p = ev("P", 3.0);
        let gains = [p.powi(4) / ease + 6.0 * p * p + ease, 4.0 * p.powi(3) / ease + 4.0 * p,
            -6.0 * p * p - ease, -4.0 * p];
        let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
        let roll = flat(state.com) * gains[0] + flat(state.com_velocity) * gains[1]
            + flat(ball.middle) * gains[2] + flat(ball.velocity) * gains[3];
        let mut push = flat(state.com - ball.middle) * ease;
        let tall = ball.middle.y + RADIUS_M + ev("H", 0.64);
        push.y = 100.0 * (tall - height) - 20.0 * state.com_velocity.y;
        let com = ComTask {
            desired_position_m: state.com, desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: push, position_gain_s_inv2: 0.0, velocity_gain_s_inv: 0.0,
        };
        let mut contacts = Vec::new();
        let mut places = Vec::new();
        let mut drift = Vec::new();
        for name in FEET {
            let motion = &state.motions[body.link_index(name)];
            for corner in SOLE {
                let arm = motion.world_transform.rotation * corner;
                let at = motion.world_transform.translation + arm;
                let velocity = motion.linear_velocity_world_m_s + motion.angular_velocity_world_rad_s.cross(arm);
                contacts.push(ContactPoint::with_normal(body.link(name), corner, 0.7, at - ball.middle));
                drift.push(ball.skin_drift(at) - (velocity - ball.skin_velocity(at)) * ev("KS", 20.0));
                places.push(at);
            }
        }
        let mobility: Vec<Mat3> = places.iter().flat_map(|at| places.iter().map(move |from| ball.mobility(*at, *from))).collect();
        let per_force: Vec<Mat3> = places.iter().map(|from| ball.push(*from)).collect();
        let support = MovingSupport {
            drift_m_s2: &drift, mobility: &mobility,
            task: Some(SupportTask { per_force: &per_force, acceleration_m_s2: roll, weight: ev("WB", 1.0e3) }),
        };
        let torso = body.link_index("torso_link");
        let frames = [0, torso].map(|link| hold_rotation(body, link, &state.motions[link], upright(), Vec3::ZERO, 200.0, ev("WT", 3.0e2)));
        let posture = PostureTask {
            desired_joint_positions: body.joints.iter().map(|n| stand_angle(n)).collect(),
            desired_joint_velocities: None, desired_joint_accelerations: None,
            position_gain_s_inv2: 60.0, velocity_gain_s_inv: 15.0,
        };
        let solution = self.controller.solve_problem(&body.model, &state.q, &state.qd, &WholeBodyProblem {
            contacts: &contacts, com: Some(&com), posture: Some(&posture), frames: &frames,
            joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
            support: Some(&support), ..WholeBodyProblem::default()
        }).expect("solve");
        (solution.joint_torque_nm, roll, solution.torque_saturated)
    }
}

pub(crate) fn try_out() {
    let mut rider = Rider::new();
    let end = (ev("END", 20.0) * CONTROL_HZ) as u64;
    let shove = Vec3::new(ev("VX", 0.0), 0.0, ev("VZ", 0.0));
    for k in 0..end {
        let state = rider.plant.state(0);
        let ball = Ball::see(&rider.plant, rider.ball);
        let (torque, roll, sat) = rider.torque(&state, &ball);
        if k as f64 % ev("LOG", 250.0) == 0.0 {
            let mm = |v: Vec3| v.to_array().map(|x| (x * 1000.0).round());
            let feet = g1_parkour::walk::soles(&rider.plant.bodies[0], &state).map(|s| mm(s - ball.middle));
            println!("{:.2} com {:?} v {:?} ball {:?} v {:?} want {:?} feet {:?} yaw {:.1} spin {:.2} sat {sat}", k as f64 / CONTROL_HZ,
                mm(state.com), mm(state.com_velocity), mm(ball.middle), mm(ball.velocity), mm(roll), feet, state.q[4].to_degrees(), ball.spin.y);
        }
        if state.com.y < 0.8 { println!("fell at {:.2}", k as f64 / CONTROL_HZ); return; }
        let t = k as f64 / CONTROL_HZ;
        if (3.0..3.0 + ev("FOR", 0.15)).contains(&t) && shove != Vec3::ZERO {
            assert!(rider.plant.sim.apply_named_link_wrench("torso_link", state.motions[rider.plant.bodies[0].link_index("torso_link")].world_transform.translation + Vec3::Y * 0.15, shove, Vec3::ZERO), "shove");
        }
        rider.plant.step(&[torque]);
        let _ = SOLE_MIDDLE;
    }
    println!("stood");
}
