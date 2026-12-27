//! Standing: both soles stay where they are on the floor and the center of
//! mass over the middle between them, whatever the hand does.

use g1_parkour::walk::{Foothold, Step, WalkPlan};
use rne_dynamics::{center_of_mass, com_jacobian, link_motions, ArticulatedModel};
use rne_ecs::Entity;
use rne_math::{Quat, Transform3, Vec3};
use rne_wbc::{
    ComTask, ContactPoint, FrameReference, FrameTask, PostureTask, WholeBodyConfig,
    WholeBodyController, WholeBodyProblem,
};

/// Coordinates of the free base, before those of the joints: its place, then
/// its roll, pitch and yaw in the model's sense.
pub(crate) const BASE: usize = 6;
/// Height of the pelvis it stands with when nothing asks otherwise.
pub(crate) const PELVIS_M: f64 = 0.72;
/// Links of the feet, and the middle and corners of a sole in their frame.
const FEET: [&str; 2] = ["left_ankle_roll_link", "right_ankle_roll_link"];
pub(crate) const SOLE: Vec3 = Vec3::new(0.035, 0.0, -0.035);
const CORNERS: [Vec3; 4] = [
    Vec3::new(-0.05, 0.025, -0.035),
    Vec3::new(-0.05, -0.025, -0.035),
    Vec3::new(0.12, 0.03, -0.035),
    Vec3::new(0.12, -0.03, -0.035),
];
/// Where the feet stand: their links' x and distance from the middle.
const FOOT_M: [f64; 2] = [-0.02, 0.12];
const FRICTION: f64 = 0.7;
/// How far and how much to the side the body goes with a step, and turns.
const STRIDE_M: f64 = 0.2;
const SIDESTEP_M: f64 = 0.06;
const TURN_RAD: f64 = 0.15;

/// A posture and how it changes, in the model's coordinates.
#[derive(Clone, Debug)]
pub(crate) struct Moving {
    pub(crate) q: Vec<f64>,
    pub(crate) qd: Vec<f64>,
}

/// The base's speed in its own frame, from the rates of its coordinates.
pub(crate) fn base_twist(base: &[f64], rates: &[f64]) -> [f64; BASE] {
    let axes = turning_axes(base);
    let spin = axes[0] * rates[3] + axes[1] * rates[4] + axes[2] * rates[5];
    let turned = Quat::from_rotation_z(base[5])
        * Quat::from_rotation_y(base[4])
        * Quat::from_rotation_x(base[3])
        * upright();
    let into = turned.inverse();
    let (along, about) = (into * Vec3::new(rates[0], rates[1], rates[2]), into * spin);
    [along.x, along.y, along.z, about.x, about.y, about.z]
}

/// What the base's roll, pitch and yaw turn it about.
fn turning_axes(q: &[f64]) -> [Vec3; 3] {
    let yaw = Quat::from_rotation_z(q[5]);
    [
        yaw * Quat::from_rotation_y(q[4]) * Vec3::X,
        yaw * Vec3::Y,
        Vec3::Z,
    ]
}

/// Which way a foot points, to the left of straight ahead.
pub(crate) fn heading(foot: Quat) -> f64 {
    let ahead = foot * Vec3::X;
    (-ahead.z).atan2(ahead.x)
}

/// Two feet on the floor.
#[derive(Clone, Debug)]
pub(crate) struct Stance {
    links: [Entity; 2],
    /// Where they stand.
    at: [Transform3; 2],
    controller: WholeBodyController,
}

/// The links stand z-up; the world is y-up.
pub(crate) fn upright() -> Quat {
    Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2)
}

/// The base's roll, pitch and yaw for a turn away from upright.
pub(crate) fn tilt_angles(tilt: Quat) -> [f64; 3] {
    let (x, y, z) = (tilt * Vec3::X, tilt * Vec3::Y, tilt * Vec3::Z);
    [
        y.z.atan2(z.z),
        (-x.z).clamp(-1.0, 1.0).asin(),
        x.y.atan2(x.x),
    ]
}

/// The turn that takes one rotation to another, as a small rotation vector.
pub(crate) fn turn(from: Quat, to: Quat) -> Vec3 {
    let mut turn = to * from.inverse();
    if turn.w < 0.0 {
        turn = -turn;
    }
    Vec3::new(turn.x, turn.y, turn.z) * 2.0
}

impl Stance {
    pub(crate) fn new(model: &ArticulatedModel, torque_nm: Vec<f64>) -> Self {
        let kinematic = model.kinematic();
        let links = FEET.map(|name| kinematic.link_entity_by_name(name).expect(name));
        let [ahead, apart] = FOOT_M;
        let at = [-apart, apart].map(|across| {
            Transform3::from_translation_rotation(Vec3::new(ahead, -SOLE.z, across), upright())
        });
        Self {
            links,
            at,
            controller: WholeBodyController::new(WholeBodyConfig {
                com_weight: 1.0e3,
                torque_limits_nm: Some(torque_nm),
                enforce_torque_limits: true,
                enforce_contact_cones: true,
                force_regularization: 1.0e-3,
                ..WholeBodyConfig::default()
            }),
        }
    }

    /// Middle between the soles.
    fn middle(&self) -> Vec3 {
        let [left, right] = self.at.map(|foot| foot.translation + foot.rotation * SOLE);
        (left + right) * 0.5
    }

    /// What is wrong with a posture, and how each coordinate changes it: twelve
    /// rows for the feet and two for the center of mass.
    pub(crate) fn rows(&self, model: &ArticulatedModel, q: &[f64]) -> Vec<(f64, Vec<f64>)> {
        let kinematic = model.kinematic();
        let state = kinematic.forward_kinematics(q).expect("kinematics");
        let mut rows = Vec::with_capacity(14);
        for (link, at) in self.links.iter().zip(&self.at) {
            let now = state.link_transform(*link).expect("foot");
            let off = at.translation - now.translation;
            let spin = turn(now.rotation, at.rotation);
            let jacobian = kinematic.jacobian(q, *link, Vec3::ZERO).expect("jacobian");
            for (row, off) in [off.x, off.y, off.z, spin.x, spin.y, spin.z]
                .into_iter()
                .enumerate()
            {
                rows.push((off, (0..q.len()).map(|k| jacobian.get(row, k)).collect()));
            }
        }
        let mass = center_of_mass(model, q).expect("center of mass");
        let moves = com_jacobian(model, q).expect("jacobian");
        let off = self.middle() - mass;
        let arm = mass - Vec3::new(q[0], q[1], q[2]);
        let axes = turning_axes(q);
        for (row, axis, off) in [(0, Vec3::X, off.x), (2, Vec3::Z, off.z)] {
            let mut line: Vec<f64> = (0..q.len()).map(|k| moves.get(row, k)).collect();
            // The model's own base columns are for a twist in the base's frame.
            line[..3].copy_from_slice(&axis.to_array());
            for (k, about) in axes.iter().enumerate() {
                line[3 + k] = about.cross(arm).dot(axis);
            }
            rows.push((off, line));
        }
        rows
    }

    /// Torques that carry the robot along a planned posture, in the joints'
    /// order: every joint, the pelvis and the center of mass are driven back
    /// to the plan with what the soles can bear.
    pub(crate) fn balance(
        &self,
        model: &ArticulatedModel,
        now: &Moving,
        plan: &Moving,
    ) -> Vec<f64> {
        let motions = link_motions(model, &now.q, &now.qd).expect("motions");
        let aim = link_motions(model, &plan.q, &plan.qd).expect("motions");
        let contacts: Vec<ContactPoint> = self
            .links
            .iter()
            .flat_map(|link| CORNERS.map(|corner| ContactPoint::new(*link, SOLE + (corner - SOLE) * crate::room::envf("SPOLY", 1.0), FRICTION)))
            .collect();
        let along = com_jacobian(model, &plan.q).expect("com jacobian");
        let along = [0, 1, 2].map(|axis| -> f64 {
            let speeds = plan.qd.iter().enumerate();
            speeds.map(|(dof, qd)| along.get(axis, dof) * qd).sum()
        });
        let drift = Vec3::new(along[0], along[1], along[2]);
        let com = ComTask {
            desired_position_m: center_of_mass(model, &plan.q).expect("center of mass"),
            desired_velocity_m_s: drift,
            ..ComTask::hold(Vec3::ZERO)
        };
        let posture = PostureTask {
            desired_joint_positions: plan.q[BASE..].to_vec(),
            desired_joint_velocities: Some(plan.qd[BASE..].to_vec()),
            desired_joint_accelerations: None,
            position_gain_s_inv2: 100.0,
            velocity_gain_s_inv: 20.0,
        };
        let level = FrameReference {
            position_m: Vec3::ZERO,
            velocity_m_s: Vec3::ZERO,
            acceleration_m_s2: Vec3::ZERO,
            rotation: aim[0].world_transform.rotation,
            angular_velocity_rad_s: aim[0].angular_velocity_world_rad_s,
        };
        let pelvis = model.link_entity(0).expect("pelvis");
        let pelvis = FrameTask::track(pelvis, Vec3::ZERO, &motions[0], &level, 200.0, 28.0, 300.0)
            .orientation_only();
        let problem = WholeBodyProblem {
            contacts: &contacts,
            com: Some(&com),
            posture: Some(&posture),
            frames: &[pelvis],
            contact_velocity_gain_s_inv: 20.0,
            ..WholeBodyProblem::default()
        };
        let solved = self
            .controller
            .solve_problem(model, &now.q, &now.qd, &problem);
        solved.expect("whole-body solve").joint_torque_nm
    }

    /// Links of the feet.
    pub(crate) fn links(&self) -> [Entity; 2] {
        self.links
    }

    /// The feet and where they stand.
    pub(crate) fn feet(&self) -> [(&'static str, Transform3); 2] {
        [0, 1].map(|side| (FEET[side], self.at[side]))
    }

    /// Takes the feet to stand level about here.
    pub(crate) fn stand_on(&mut self, feet: [Transform3; 2]) {
        self.at = feet.map(|foot| {
            let at = foot.translation;
            let turned = Quat::from_rotation_y(heading(foot.rotation));
            Transform3::from_translation_rotation(at, turned * upright())
        });
    }

    /// Steps from here to stand about a place, given by the middle between the
    /// soles and the heading to the left, with the center of mass so high.
    pub(crate) fn walk(&self, height_m: f64, (to, last): (Vec3, f64)) -> WalkPlan {
        let mut from = self.middle();
        from.y = 0.0;
        let feet = self.at.map(|foot| Foothold {
            sole: foot.translation + foot.rotation * SOLE,
            yaw: heading(foot.rotation),
        });
        let first = 0.5 * (feet[0].yaw + feet[1].yaw);
        let aside = |yaw: f64| Quat::from_rotation_y(yaw) * Vec3::Z;
        let count = ((to - from).length() / STRIDE_M)
            .max((to - from).dot(aside(last)).abs() / SIDESTEP_M)
            .max((last - first).abs() / TURN_RAD)
            .ceil()
            .max(1.0) as usize;
        // The foot on the side it goes to is the first.
        let lead = usize::from((to - from).dot(aside(first)) > 0.0);
        let steps = (1..=count + 1).map(|k| {
            let part = (k as f64 / count as f64).min(1.0);
            let foot = (lead + k + 1) % 2;
            let yaw = first + (last - first) * part;
            let side = if foot == 0 { -FOOT_M[1] } else { FOOT_M[1] };
            Step {
                foot,
                to: Foothold {
                    sole: from.lerp(to, part) + aside(yaw) * side,
                    yaw,
                },
                double_s: crate::room::envf("DBL", 0.16),
                swing_s: crate::room::envf("SWG", 0.5),
                lift_m: crate::room::envf("LIFT", 0.07),
                wait: crate::room::envf("WAIT", 0.25),
            }
        });
        WalkPlan::new(feet, height_m, steps.collect(), 0.6)
    }

    /// The pelvis's coordinates: turned by `tilt`, it is where the joints have
    /// it over the feet.
    pub(crate) fn pelvis(
        &self,
        model: &ArticulatedModel,
        tilt: [f64; 3],
        joints: &[f64],
    ) -> [f64; BASE] {
        let mut q = vec![0.0; 3];
        q.extend(tilt);
        q.extend_from_slice(joints);
        let state = model.kinematic().forward_kinematics(&q);
        let state = state.expect("kinematics");
        let mut mean = Vec3::ZERO;
        for (link, at) in self.links.iter().zip(&self.at) {
            let foot = state.link_transform(*link).expect("foot");
            mean += (at.translation - foot.translation) * 0.5;
        }
        [mean.x, mean.y, mean.z, tilt[0], tilt[1], tilt[2]]
    }
}
