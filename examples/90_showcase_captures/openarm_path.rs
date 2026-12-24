//! Cartesian arm paths and gravity feed-forward for the OpenArm showcase.
//!
//! Every waypoint says where the point between the fingertips is and which way
//! the gripper faces. The gripper moves between waypoints in a straight line on
//! a smooth time profile, and every control step is solved by damped least
//! squares, warm-started from the step before, with the arm's spare degree of
//! freedom pulled toward a posture with the elbow hanging beside the body.
//!
//! The facing is interpolated as yaw and pitch, never as a general rotation, so
//! the fingers stay level and what they hold stays upright all the way.

use anyhow::{Context, Result};
use rne_ai::UrdfSceneSim;
use rne_ecs::Entity;
use rne_math::{Quat, Vec3};
use rne_physics::{RigidBody, RigidBodyInertia};
use rne_robot::{KinematicModel, Robot};
use std::f64::consts::PI;

/// The seven arm joints solved here; the two finger joints follow the waypoints.
pub(crate) const ARM_JOINTS: usize = 7;

/// How far the grip point, between the fingertips, is from the gripper link's
/// origin along the direction the gripper faces. A cylinder centred there sits
/// in the hooks of both fingers.
const GRIP_DEPTH_M: f64 = 0.145;

const GRAVITY_M_S2: f64 = 9.81;

/// Where one gripper is at `step`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Waypoint {
    pub(crate) step: u64,
    /// The point between the fingertips, in the world.
    pub(crate) grip_m: [f64; 3],
    /// Facing: 0 is straight out over the bench (+z), positive turns toward +x.
    pub(crate) yaw_rad: f64,
    /// Opening of each finger from closed.
    pub(crate) finger_rad: f64,
}

/// Both grippers face this far below level.
const PITCH_RAD: f64 = -0.10;

impl Waypoint {
    /// The gripper link's pose: it faces along its own -z, its x is up, and the
    /// fingers open along its y, which stays level.
    fn pose(grip: Vec3, yaw_rad: f64) -> GripperPose {
        // Half a turn about x + y puts the link's x up, its y along +x and its -z
        // along +z.
        let level = Quat::from_axis_angle(Vec3::new(1.0, 1.0, 0.0).normalize(), PI);
        let turn = Quat::from_rotation_y(yaw_rad) * Quat::from_rotation_x(-PITCH_RAD);
        GripperPose {
            position: grip - turn * Vec3::Z * GRIP_DEPTH_M,
            rotation: (turn * level).normalize(),
        }
    }
}

/// One arm's kinematics, gripper link and preferred posture.
pub(crate) struct ArmSolver {
    model: KinematicModel,
    gripper: Entity,
    limits: Vec<(f64, f64)>,
    rest: [f64; ARM_JOINTS],
    /// Every link's entity, mass and centre of mass in the link's frame.
    masses: Vec<(Entity, f64, Vec3)>,
}

/// A gripper pose: position and orientation in the world.
#[derive(Clone, Copy, Debug)]
pub(crate) struct GripperPose {
    pub(crate) position: Vec3,
    pub(crate) rotation: Quat,
}

impl ArmSolver {
    /// The solver for the robot named `robot_name`, driving `gripper_link`,
    /// preferring `rest` in its null space.
    pub(crate) fn new(
        sim: &UrdfSceneSim,
        robot_name: &str,
        gripper_link: &str,
        rest: [f64; ARM_JOINTS],
    ) -> Result<Self> {
        let robot = sim
            .world()
            .iter_entities()
            .find_map(|entity| {
                entity
                    .get::<Robot>()
                    .filter(|robot| robot.model_name == robot_name)
                    .map(|_| entity.id())
            })
            .with_context(|| format!("no robot {robot_name}"))?;
        let model = KinematicModel::from_robot(sim.world(), robot)
            .with_context(|| format!("kinematic model of {robot_name}"))?;
        let gripper = model
            .link_entity_by_name(gripper_link)
            .with_context(|| format!("no link {gripper_link}"))?;
        let limits = model
            .joint_limits()
            .iter()
            .take(ARM_JOINTS)
            .map(|limit| (limit.lower, limit.upper))
            .collect();
        let masses = (0..model.link_count())
            .filter_map(|index| {
                let entity = model.link_entity(index)?;
                let body = sim.world().get::<RigidBody>(entity)?;
                let inertia = sim.world().get::<RigidBodyInertia>(entity)?;
                Some((entity, body.mass_kg, inertia.center_of_mass_local_m))
            })
            .collect();
        Ok(Self {
            model,
            gripper,
            limits,
            rest,
            masses,
        })
    }

    /// The effort each joint of the arm needs to hold it still at `pose`. The
    /// fingers' own weight is left out.
    pub(crate) fn gravity_effort_nm(&self, pose: &[f64; 9]) -> Result<[f64; 9]> {
        let q = self.full(&std::array::from_fn(|joint| pose[joint]));
        let mut effort = [0.0; 9];
        for &(link, mass_kg, com) in &self.masses {
            let jacobian = self.model.jacobian(&q, link, com)?;
            for (joint, value) in effort.iter_mut().take(ARM_JOINTS).enumerate() {
                *value += jacobian.get(1, joint) * mass_kg * GRAVITY_M_S2;
            }
        }
        Ok(effort)
    }

    fn full(&self, q: &[f64; ARM_JOINTS]) -> Vec<f64> {
        let mut full = vec![0.0; self.model.dof()];
        full[..ARM_JOINTS].copy_from_slice(q);
        full
    }

    /// The gripper pose at joint positions `q`.
    pub(crate) fn gripper_pose(&self, q: &[f64; ARM_JOINTS]) -> Result<GripperPose> {
        let fk = self.model.forward_kinematics(&self.full(q))?;
        let transform = fk
            .link_transform(self.gripper)
            .context("gripper transform")?;
        Ok(GripperPose {
            position: transform.translation,
            rotation: transform.rotation,
        })
    }

    /// Joint positions that put the gripper at `target`, starting from `seed`.
    pub(crate) fn solve(
        &self,
        target: GripperPose,
        seed: [f64; ARM_JOINTS],
    ) -> Result<[f64; ARM_JOINTS]> {
        const DAMPING: f64 = 0.02;
        const POSTURE_GAIN: f64 = 0.08;
        const ORIENTATION_WEIGHT: f64 = 0.4;
        let mut q = seed;
        for _ in 0..40 {
            let current = self.gripper_pose(&q)?;
            let position_error = target.position - current.position;
            let rotation_error = rotation_vector(target.rotation * current.rotation.conjugate());
            let error = [
                position_error.x,
                position_error.y,
                position_error.z,
                ORIENTATION_WEIGHT * rotation_error.x,
                ORIENTATION_WEIGHT * rotation_error.y,
                ORIENTATION_WEIGHT * rotation_error.z,
            ];
            if position_error.length() < 2e-4 && rotation_error.length() < 2e-3 {
                break;
            }
            let jacobian = self
                .model
                .jacobian(&self.full(&q), self.gripper, Vec3::ZERO)?;
            // J: 6 x 7, angular rows weighted like the error.
            let j: [[f64; ARM_JOINTS]; 6] = std::array::from_fn(|row| {
                let weight = if row < 3 { 1.0 } else { ORIENTATION_WEIGHT };
                std::array::from_fn(|col| weight * jacobian.get(row, col))
            });
            // A = J J^T + damping^2 I, and J+ = J^T A^-1.
            let a: [[f64; 6]; 6] = std::array::from_fn(|r| {
                std::array::from_fn(|c| {
                    let dot: f64 = (0..ARM_JOINTS).map(|k| j[r][k] * j[c][k]).sum();
                    dot + if r == c { DAMPING * DAMPING } else { 0.0 }
                })
            });
            let y = solve6(a, error).context("singular IK system")?;
            let primary: [f64; ARM_JOINTS] =
                std::array::from_fn(|k| (0..6).map(|r| j[r][k] * y[r]).sum());
            // Null-space pull toward the rest posture: (I - J+ J) (rest - q).
            let pull: [f64; ARM_JOINTS] =
                std::array::from_fn(|k| POSTURE_GAIN * (self.rest[k] - q[k]));
            let j_pull: [f64; 6] =
                std::array::from_fn(|r| (0..ARM_JOINTS).map(|k| j[r][k] * pull[k]).sum());
            let z = solve6(a, j_pull).context("singular IK system")?;
            for k in 0..ARM_JOINTS {
                let projected: f64 = (0..6).map(|r| j[r][k] * z[r]).sum();
                let (lower, upper) = self.limits[k];
                q[k] = (q[k] + primary[k] + pull[k] - projected).clamp(lower, upper);
            }
        }
        Ok(q)
    }
}

/// The rotation vector (axis times angle) of a unit quaternion, taking the
/// short way round.
fn rotation_vector(rotation: Quat) -> Vec3 {
    let rotation = if rotation.w < 0.0 {
        -rotation
    } else {
        rotation
    };
    let (axis, angle) = rotation.to_axis_angle();
    axis * angle
}

/// Solves a 6x6 linear system by Gaussian elimination with partial pivoting.
fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for column in 0..6 {
        let pivot =
            (column..6).max_by(|x, y| a[*x][column].abs().total_cmp(&a[*y][column].abs()))?;
        if a[pivot][column].abs() < 1e-12 {
            return None;
        }
        a.swap(column, pivot);
        b.swap(column, pivot);
        for row in column + 1..6 {
            let factor = a[row][column] / a[column][column];
            let pivot_row = a[column];
            for (k, value) in a[row].iter_mut().enumerate().skip(column) {
                *value -= factor * pivot_row[k];
            }
            b[row] -= factor * b[column];
        }
    }
    let mut x = [0.0; 6];
    for row in (0..6).rev() {
        let rest: f64 = (row + 1..6).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - rest) / a[row][row];
    }
    Some(x)
}

/// Every step's nine joint targets for one arm. `finger_sign` is the direction
/// in which this arm's finger joints open. Fails if a waypoint is out of reach.
pub(crate) fn plan_arm(
    solver: &ArmSolver,
    waypoints: &[Waypoint],
    steps: u64,
    finger_sign: f64,
    ease: impl Fn(f64) -> f64,
) -> Result<Vec<[f64; 9]>> {
    let mut q = solver.rest;
    let mut plan = Vec::with_capacity(steps as usize + 1);
    for step in 0..=steps {
        let next = waypoints
            .iter()
            .position(|waypoint| step <= waypoint.step)
            .unwrap_or(waypoints.len() - 1);
        let (start, end) = (waypoints[next.saturating_sub(1)], waypoints[next]);
        let alpha = if end.step > start.step {
            ease((step.saturating_sub(start.step)) as f64 / (end.step - start.step) as f64)
        } else {
            1.0
        };
        let blend = |from: f64, to: f64| from + (to - from) * alpha;
        let grip = Vec3::from_array(std::array::from_fn(|axis| {
            blend(start.grip_m[axis], end.grip_m[axis])
        }));
        let target = Waypoint::pose(grip, blend(start.yaw_rad, end.yaw_rad));
        // The first solve starts from the rest posture, not from a neighbour.
        for _ in 0..if step == 0 { 10 } else { 1 } {
            q = solver.solve(target, q)?;
        }
        let miss_m = (solver.gripper_pose(&q)?.position - target.position).length();
        anyhow::ensure!(
            miss_m < 2e-3,
            "OpenArm step {step}: grip point {grip} is {miss_m:.4} m out of reach"
        );
        let finger = finger_sign * blend(start.finger_rad, end.finger_rad);
        plan.push(std::array::from_fn(|joint| {
            if joint < ARM_JOINTS {
                q[joint]
            } else {
                finger
            }
        }));
    }
    Ok(plan)
}
