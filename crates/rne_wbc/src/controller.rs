//! The weighted inverse-dynamics whole-body controller.

use crate::contact::{ContactPoint, FrictionCone};
use rne_dynamics::{
    center_of_mass, com_jacobian, link_motions, mass_matrix, non_linear_effects, ArticulatedModel,
    DenseMatrix, DynamicsError, LinkMotion,
};
use rne_ecs::Entity;
use rne_math::{Mat3, Quat, Vec3};
use thiserror::Error;

/// Error returned while building or solving a whole-body control problem.
#[derive(Clone, Debug, PartialEq, Error)]
pub enum WbcError {
    /// The underlying dynamics evaluation failed.
    #[error(transparent)]
    Dynamics(#[from] DynamicsError),
    /// The underlying kinematics evaluation failed.
    #[error(transparent)]
    Kinematics(#[from] rne_robot::KinematicsError),
    /// Whole-body control currently requires the six floating-base degrees of
    /// freedom.
    #[error("whole-body control requires a floating-base model")]
    RequiresFloatingBase,
    /// No contact points were provided.
    #[error("whole-body control requires at least one contact point")]
    NoContacts,
    /// A contact referenced a link that is not part of the model.
    #[error("contact link {0:?} is not part of the articulated model")]
    UnknownContactLink(Entity),
    /// Torque limits did not match the number of actuated joints.
    #[error("expected {expected} torque limits but received {provided}")]
    TorqueLimitDimension {
        /// Number of actuated joints.
        expected: usize,
        /// Number of limits provided.
        provided: usize,
    },
    /// A posture task did not match the number of actuated joints.
    #[error("posture task expects {expected} joints but the model has {provided}")]
    PostureDimension {
        /// Number of actuated joints.
        expected: usize,
        /// Number of joint targets provided.
        provided: usize,
    },
    /// A contact point or task value was invalid.
    #[error("whole-body control input is invalid: {0}")]
    InvalidInput(&'static str),
    /// The weighted normal equations were singular.
    #[error("weighted normal equations are singular")]
    SingularSystem,
}

/// Weights for the whole-body control least-squares problem.
#[derive(Clone, Debug, PartialEq)]
pub struct WholeBodyConfig {
    /// Weight on the floating-base equations of motion.
    pub dynamics_weight: f64,
    /// Weight on the contact no-slip rows.
    pub contact_weight: f64,
    /// Weight on the center-of-mass task.
    pub com_weight: f64,
    /// Weight on the posture task.
    pub posture_weight: f64,
    /// Weight on the base-attitude task.
    pub angular_weight: f64,
    /// Weight on an optional feed-forward joint torque reference.
    pub torque_reference_weight: f64,
    /// Tikhonov weight on the contact forces (pulls them toward zero).
    pub force_regularization: f64,
    /// Tikhonov weight on the joint accelerations (pulls them toward zero).
    pub acceleration_regularization: f64,
    /// Small diagonal added to the normal equations for numerical rank.
    pub solver_regularization: f64,
    /// Optional symmetric joint torque limit per actuated joint, in N·m.
    pub torque_limits_nm: Option<Vec<f64>>,
    /// When true, the torque limits are enforced *inside* the solve (a box on
    /// the joint torques) so the controller returns the best feasible
    /// compromise. When false (the default) the unconstrained solution is
    /// clipped afterward, preserving the historical behavior.
    pub enforce_torque_limits: bool,
    /// When true, every contact force is constrained *inside* the solve to an
    /// inscribed four-sided friction pyramid (non-negative normal force,
    /// tangential force within `friction_coefficient / sqrt(2)` per axis at
    /// worst), so the returned torques never rely on a contact pulling on the
    /// ground. When false (the default) the forces are solved unconstrained and
    /// projected onto the friction cones afterwards, preserving the historical
    /// behavior. Flat-footed contacts (several points on one sole) need this:
    /// the unconstrained solve readily puts the center of pressure outside the
    /// sole.
    pub enforce_contact_cones: bool,
}

impl Default for WholeBodyConfig {
    fn default() -> Self {
        Self {
            dynamics_weight: 1.0e6,
            contact_weight: 1.0e6,
            com_weight: 1.0e2,
            posture_weight: 1.0,
            angular_weight: 1.0e4,
            torque_reference_weight: 1.0e3,
            force_regularization: 1.0e-4,
            acceleration_regularization: 1.0e-4,
            solver_regularization: 1.0e-9,
            torque_limits_nm: None,
            enforce_torque_limits: false,
            enforce_contact_cones: false,
        }
    }
}

/// Center-of-mass tracking task.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ComTask {
    /// Desired center-of-mass position in world coordinates, in meters.
    pub desired_position_m: Vec3,
    /// Desired center-of-mass velocity in world coordinates, in m/s.
    pub desired_velocity_m_s: Vec3,
    /// Feed-forward center-of-mass acceleration in world coordinates, in m/s².
    pub desired_acceleration_m_s2: Vec3,
    /// Position feedback gain in inverse seconds squared.
    pub position_gain_s_inv2: f64,
    /// Velocity feedback gain in inverse seconds.
    pub velocity_gain_s_inv: f64,
}

impl ComTask {
    /// Holds the center of mass at `position_m` with critical-style gains.
    pub fn hold(position_m: Vec3) -> Self {
        Self {
            desired_position_m: position_m,
            desired_velocity_m_s: Vec3::ZERO,
            desired_acceleration_m_s2: Vec3::ZERO,
            position_gain_s_inv2: 100.0,
            velocity_gain_s_inv: 20.0,
        }
    }
}

/// Joint-space posture task pulling the actuated joints toward a target.
#[derive(Clone, Debug, PartialEq)]
pub struct PostureTask {
    /// Desired actuated joint positions in degrees of freedom order, in rad or m.
    pub desired_joint_positions: Vec<f64>,
    /// Optional desired joint velocities, for an acceleration-level tracking law.
    pub desired_joint_velocities: Option<Vec<f64>>,
    /// Optional desired joint accelerations, for an acceleration-level tracking
    /// law. Supplying a reference trajectory's acceleration keeps the task in
    /// the solve's null space instead of letting it drift.
    pub desired_joint_accelerations: Option<Vec<f64>>,
    /// Position feedback gain in inverse seconds squared.
    pub position_gain_s_inv2: f64,
    /// Velocity feedback gain in inverse seconds.
    pub velocity_gain_s_inv: f64,
}

/// Base-orientation task commanding the floating-base angular acceleration.
///
/// The three rows set the base angular acceleration in the base body frame, so
/// a leveling controller can drive the body upright during a maneuver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BaseAttitudeTask {
    /// Desired base angular acceleration in the base body frame, in rad/s².
    pub desired_angular_acceleration_rad_s2: Vec3,
}

/// Task on the motion of a point of one link, such as a swinging foot, a hand
/// or the trunk.
///
/// The solve drives the point's linear and the link's angular acceleration
/// toward these values, in world coordinates. The `Jdot * qd` term is accounted
/// for, so the values are the accelerations wanted, feedback included;
/// [`FrameTask::track`] builds them from a reference motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameTask {
    /// Link the task acts on.
    pub link: Entity,
    /// Point in the link frame, in meters.
    pub point_local_m: Vec3,
    /// Desired linear acceleration of the point, in m/s²; `None` leaves it free.
    pub linear_acceleration_m_s2: Option<Vec3>,
    /// Desired angular acceleration of the link, in rad/s²; `None` leaves it free.
    pub angular_acceleration_rad_s2: Option<Vec3>,
    /// Weight on the linear rows.
    pub linear_weight: f64,
    /// Weight on the angular rows.
    pub angular_weight: f64,
}

/// Reference motion of a link frame, in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameReference {
    /// Position of the tracked point, in meters.
    pub position_m: Vec3,
    /// Velocity of the tracked point, in m/s.
    pub velocity_m_s: Vec3,
    /// Acceleration of the tracked point, in m/s².
    pub acceleration_m_s2: Vec3,
    /// Orientation of the link.
    pub rotation: Quat,
    /// Angular velocity of the link, in rad/s.
    pub angular_velocity_rad_s: Vec3,
}

impl FrameTask {
    /// Tracks `reference` with a proportional-derivative law on the measured
    /// `motion` of the link. Both parts use the same gains and weight.
    pub fn track(
        link: Entity,
        point_local_m: Vec3,
        motion: &LinkMotion,
        reference: &FrameReference,
        position_gain_s_inv2: f64,
        velocity_gain_s_inv: f64,
        weight: f64,
    ) -> Self {
        let pose = motion.world_transform;
        let lever = pose.rotation * point_local_m;
        let omega = motion.angular_velocity_world_rad_s;
        let position = pose.translation + lever;
        let velocity = motion.linear_velocity_world_m_s + omega.cross(lever);
        let turn = reference.rotation * pose.rotation.inverse();
        let turn = if turn.w < 0.0 { -turn } else { turn };
        Self {
            link,
            point_local_m,
            linear_acceleration_m_s2: Some(
                reference.acceleration_m_s2
                    + (reference.position_m - position) * position_gain_s_inv2
                    + (reference.velocity_m_s - velocity) * velocity_gain_s_inv,
            ),
            angular_acceleration_rad_s2: Some(
                turn.to_scaled_axis() * position_gain_s_inv2
                    + (reference.angular_velocity_rad_s - omega) * velocity_gain_s_inv,
            ),
            linear_weight: weight,
            angular_weight: weight,
        }
    }

    /// Leaves the link's orientation free.
    #[must_use]
    pub fn position_only(mut self) -> Self {
        self.angular_acceleration_rad_s2 = None;
        self
    }

    /// Leaves the point's position free.
    #[must_use]
    pub fn orientation_only(mut self) -> Self {
        self.linear_acceleration_m_s2 = None;
        self
    }
}

/// A support that moves when the robot pushes it, such as a ball it stands on.
///
/// The material of the support at contact `i` accelerates by
/// `drift_m_s2[i] + sum_j mobility[i * n + j] * force_j`, where `force_j` is
/// the force on the robot at contact `j`, in world coordinates, and `n` the
/// number of contacts.
#[derive(Clone, Copy, Debug)]
pub struct MovingSupport<'a> {
    /// Acceleration at each contact without any force from the robot, in m/s².
    pub drift_m_s2: &'a [Vec3],
    /// What a newton at contact `j` adds at contact `i`, row by row, in 1/kg.
    pub mobility: &'a [Mat3],
    /// What is asked of the support itself.
    pub task: Option<SupportTask<'a>>,
}

impl MovingSupport<'_> {
    /// How the support accelerates at a contact under these forces on the robot.
    fn acceleration(&self, contact: usize, forces_n: &[Vec3]) -> Vec3 {
        let row = &self.mobility[contact * forces_n.len()..];
        let pairs = row.iter().zip(forces_n);
        pairs.fold(self.drift_m_s2[contact], |sum, (mobility, force)| {
            sum + *mobility * *force
        })
    }

    fn is_valid(&self, contacts: usize) -> bool {
        self.drift_m_s2.len() == contacts
            && self.mobility.len() == contacts * contacts
            && self.drift_m_s2.iter().all(|drift| drift.is_finite())
            && self.mobility.iter().all(|mobility| mobility.is_finite())
            && self.task.is_none_or(|task| {
                task.per_force.len() == contacts
                    && task.per_force.iter().all(|part| part.is_finite())
                    && task.acceleration_m_s2.is_finite()
                    && task.weight.is_finite()
                    && task.weight >= 0.0
            })
    }
}

/// An acceleration of the support that the contact forces are to bring about.
#[derive(Clone, Copy, Debug)]
pub struct SupportTask<'a> {
    /// What a newton at each contact adds to it, in 1/kg.
    pub per_force: &'a [Mat3],
    /// The acceleration wanted of the forces, in m/s².
    pub acceleration_m_s2: Vec3,
    /// Weight of the task.
    pub weight: f64,
}

/// Everything one solve is asked to do. An empty `contacts` is a flight phase:
/// the base then follows gravity and only the joints and the momentum they
/// exchange with it can be shaped.
#[derive(Clone, Copy, Debug, Default)]
pub struct WholeBodyProblem<'a> {
    /// Active point contacts.
    pub contacts: &'a [ContactPoint],
    /// Center-of-mass task.
    pub com: Option<&'a ComTask>,
    /// Base angular-acceleration task.
    pub base_attitude: Option<&'a BaseAttitudeTask>,
    /// Joint posture task.
    pub posture: Option<&'a PostureTask>,
    /// Tasks on link frames.
    pub frames: &'a [FrameTask],
    /// Per-joint feed-forward torque reference.
    pub torque_reference_nm: Option<&'a [f64]>,
    /// Factor on the posture weight of each actuated joint; all 1 when absent.
    pub posture_joint_factors: Option<&'a [f64]>,
    /// Lowest and highest acceleration of each actuated joint, held inside the
    /// solve; see [`joint_limit_accelerations`].
    pub joint_acceleration_bounds_rad_s2: Option<&'a [(f64, f64)]>,
    /// Rate at which a moving contact point is brought to rest, in 1/s. With
    /// the default of zero a contact is only kept from accelerating, and one
    /// that slides keeps sliding.
    pub contact_velocity_gain_s_inv: f64,
    /// How what the contacts are on moves; at rest when absent.
    pub support: Option<&'a MovingSupport<'a>>,
    /// Most normal force of each contact, in newtons, to load and unload a foot
    /// smoothly. Needs [`WholeBodyConfig::enforce_contact_cones`].
    pub normal_force_limits_n: Option<&'a [f64]>,
}

/// Result of one whole-body control solve.
#[derive(Clone, Debug, PartialEq)]
pub struct WholeBodySolution {
    /// Solved generalized accelerations, in degrees of freedom order.
    pub joint_acceleration: Vec<f64>,
    /// Friction-projected world-frame contact forces, in newtons.
    pub contact_forces_world_n: Vec<Vec3>,
    /// Required actuated joint torques, in N·m or N.
    pub joint_torque_nm: Vec<f64>,
    /// Residual of the floating-base equations of motion, in N and N·m.
    pub base_wrench_residual: [f64; 6],
    /// Point-acceleration residual at each contact, in m/s².
    pub contact_acceleration_residual_m_s2: Vec<f64>,
    /// Realized center-of-mass acceleration, in m/s².
    pub com_acceleration_m_s2: Vec3,
    /// Whether any joint torque was clipped by the configured limit.
    pub torque_saturated: bool,
}

/// Weighted inverse-dynamics whole-body controller.
#[derive(Clone, Debug, PartialEq)]
pub struct WholeBodyController {
    config: WholeBodyConfig,
}

impl WholeBodyController {
    /// Creates a controller with the given weights.
    pub fn new(config: WholeBodyConfig) -> Self {
        Self { config }
    }

    /// The controller weights.
    pub fn config(&self) -> &WholeBodyConfig {
        &self.config
    }

    /// Solves for joint accelerations, contact forces, and joint torques.
    ///
    /// `contacts` are the active point contacts. `com_task` and `posture_task`
    /// are optional; at least one task plus the dynamics and contact rows make
    /// the problem well-posed.
    #[allow(clippy::too_many_arguments)]
    // Index feeds multiple parallel arrays/matrix slots keyed by the same position; an iterator adapter would obscure the indexing.
    #[allow(clippy::needless_range_loop)]
    pub fn solve(
        &self,
        model: &ArticulatedModel,
        q: &[f64],
        qd: &[f64],
        contacts: &[ContactPoint],
        com_task: Option<&ComTask>,
        base_attitude_task: Option<&BaseAttitudeTask>,
        posture_task: Option<&PostureTask>,
    ) -> Result<WholeBodySolution, WbcError> {
        self.solve_with_torque_reference(
            model,
            q,
            qd,
            contacts,
            com_task,
            base_attitude_task,
            posture_task,
            None,
        )
    }

    /// [`Self::solve`] with an optional per-joint feed-forward torque
    /// reference, such as a trajectory-plan torque.
    #[allow(clippy::too_many_arguments)]
    // Index feeds multiple parallel arrays/matrix slots keyed by the same position; an iterator adapter would obscure the indexing.
    #[allow(clippy::needless_range_loop)]
    pub fn solve_with_torque_reference(
        &self,
        model: &ArticulatedModel,
        q: &[f64],
        qd: &[f64],
        contacts: &[ContactPoint],
        com_task: Option<&ComTask>,
        base_attitude_task: Option<&BaseAttitudeTask>,
        posture_task: Option<&PostureTask>,
        torque_reference_nm: Option<&[f64]>,
    ) -> Result<WholeBodySolution, WbcError> {
        if model.base_dof() == 6 && contacts.is_empty() {
            return Err(WbcError::NoContacts);
        }
        self.solve_problem(
            model,
            q,
            qd,
            &WholeBodyProblem {
                contacts,
                com: com_task,
                base_attitude: base_attitude_task,
                posture: posture_task,
                frames: &[],
                torque_reference_nm,
                posture_joint_factors: None,
                joint_acceleration_bounds_rad_s2: None,
                contact_velocity_gain_s_inv: 0.0,
                support: None,
                normal_force_limits_n: None,
            },
        )
    }

    /// Solves a [`WholeBodyProblem`]: every task [`Self::solve`] takes plus
    /// tasks on link frames, with or without contacts.
    // Index feeds multiple parallel arrays/matrix slots keyed by the same position; an iterator adapter would obscure the indexing.
    #[allow(clippy::needless_range_loop)]
    #[allow(clippy::too_many_lines)] // TODO(cleanup): split; the rows share one set of kinematics
    pub fn solve_problem(
        &self,
        model: &ArticulatedModel,
        q: &[f64],
        qd: &[f64],
        problem: &WholeBodyProblem<'_>,
    ) -> Result<WholeBodySolution, WbcError> {
        let WholeBodyProblem {
            contacts,
            com: com_task,
            base_attitude: base_attitude_task,
            posture: posture_task,
            frames,
            torque_reference_nm,
            posture_joint_factors,
            joint_acceleration_bounds_rad_s2,
            contact_velocity_gain_s_inv,
            support,
            normal_force_limits_n,
        } = *problem;
        if model.base_dof() != 6 {
            return Err(WbcError::RequiresFloatingBase);
        }
        if q.iter().chain(qd).any(|value| !value.is_finite()) {
            return Err(WbcError::InvalidInput("configuration is not finite"));
        }

        let nv = model.nv();
        let nj = nv - model.base_dof();
        if let Some(limits) = &self.config.torque_limits_nm {
            if limits.len() != nj {
                return Err(WbcError::TorqueLimitDimension {
                    expected: nj,
                    provided: limits.len(),
                });
            }
        }
        if let Some(posture) = posture_task {
            if posture.desired_joint_positions.len() != nj {
                return Err(WbcError::PostureDimension {
                    expected: nj,
                    provided: posture.desired_joint_positions.len(),
                });
            }
        }
        if let Some(factors) = posture_joint_factors {
            if factors.len() != nj || factors.iter().any(|f| !f.is_finite() || *f < 0.0) {
                return Err(WbcError::InvalidInput(
                    "posture factors must be one non-negative number per joint",
                ));
            }
        }
        if let Some(bounds) = joint_acceleration_bounds_rad_s2 {
            if bounds.len() != nj
                || bounds.iter().any(|(low, high)| {
                    !matches!(
                        low.partial_cmp(high),
                        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
                    )
                })
            {
                return Err(WbcError::InvalidInput(
                    "joint acceleration bounds must be one ordered pair per joint",
                ));
            }
        }
        if contacts.iter().any(|contact| !contact.is_valid()) {
            return Err(WbcError::InvalidInput("a contact point is invalid"));
        }
        if support.is_some_and(|support| !support.is_valid(contacts.len())) {
            return Err(WbcError::InvalidInput(
                "a moving support must be finite and cover every contact",
            ));
        }

        if normal_force_limits_n.is_some_and(|limits| {
            limits.len() != contacts.len()
                || limits.iter().any(|limit| limit.is_nan() || *limit < 0.0)
        }) {
            return Err(WbcError::InvalidInput(
                "normal force limits must be one non-negative number per contact",
            ));
        }

        let mass = mass_matrix(model, q)?;
        let bias = non_linear_effects(model, q, qd)?;
        let motions = link_motions(model, q, qd)?;
        let com = center_of_mass(model, q)?;
        let com_jacobian = com_jacobian(model, q)?;
        let kinematics = model.kinematic().forward_kinematics(q)?;

        // Contact Jacobians, point bias accelerations, and cones.
        let mut contact_jacobians: Vec<Vec<Vec<f64>>> = Vec::with_capacity(contacts.len());
        let mut contact_bias: Vec<Vec3> = Vec::with_capacity(contacts.len());
        let mut cones: Vec<FrictionCone> = Vec::with_capacity(contacts.len());
        for contact in contacts {
            let link_index = model
                .kinematic()
                .link_index(contact.link)
                .ok_or(WbcError::UnknownContactLink(contact.link))?;
            let jacobian = rne_dynamics::frame_jacobian_at(
                model,
                &kinematics,
                q,
                contact.link,
                contact.point_local_m,
            )?;
            let mut rows = vec![vec![0.0; nv]; 3];
            for (row, values) in rows.iter_mut().enumerate() {
                for (column, value) in values.iter_mut().enumerate() {
                    *value = jacobian.get(row, column);
                }
            }
            contact_jacobians.push(rows);
            contact_bias
                .push(motions[link_index].point_bias_acceleration_m_s2(contact.point_local_m));
            cones.push(FrictionCone::from_contact(contact));
        }

        let cols = nv + 3 * contacts.len();
        let mut rows: Vec<Vec<f64>> = Vec::new();
        let mut rhs: Vec<f64> = Vec::new();

        // Floating-base equations of motion: M_base qdd - sum J_c^T f = -h_base.
        let dynamics_scale = self.config.dynamics_weight.sqrt();
        for row in 0..6 {
            let mut coefficients = vec![0.0; cols];
            for column in 0..nv {
                coefficients[column] = mass.get(row, column);
            }
            for (contact, jacobian) in contact_jacobians.iter().enumerate() {
                for component in 0..3 {
                    coefficients[nv + 3 * contact + component] = -jacobian[component][row];
                }
            }
            push_row(
                &mut rows,
                &mut rhs,
                coefficients,
                -bias[row],
                dynamics_scale,
            );
        }

        // Contact no-slip: J_c qdd = -bias_c - gain * J_c qd.
        let contact_scale = self.config.contact_weight.sqrt();
        for (contact, jacobian) in contact_jacobians.iter().enumerate() {
            for component in 0..3 {
                let mut coefficients = vec![0.0; cols];
                coefficients[..nv].copy_from_slice(&jacobian[component]);
                let sliding: f64 = jacobian[component].iter().zip(qd).map(|(j, v)| j * v).sum();
                let mut target = -contact_bias[contact].to_array()[component]
                    - contact_velocity_gain_s_inv * sliding;
                if let Some(support) = support {
                    target += support.drift_m_s2[contact].to_array()[component];
                    let from = contact * contacts.len();
                    let row = &support.mobility[from..from + contacts.len()];
                    for (other, mobility) in row.iter().enumerate() {
                        for (axis, along) in mobility.row(component).to_array().iter().enumerate() {
                            coefficients[nv + 3 * other + axis] = -along;
                        }
                    }
                }
                push_row(&mut rows, &mut rhs, coefficients, target, contact_scale);
            }
        }

        // What the forces are to do to a moving support.
        if let Some(task) = support.and_then(|support| support.task) {
            for component in 0..3 {
                let mut coefficients = vec![0.0; cols];
                for (contact, per_force) in task.per_force.iter().enumerate() {
                    let row = per_force.row(component).to_array();
                    coefficients[nv + 3 * contact..nv + 3 * contact + 3].copy_from_slice(&row);
                }
                let target = task.acceleration_m_s2.to_array()[component];
                push_row(
                    &mut rows,
                    &mut rhs,
                    coefficients,
                    target,
                    task.weight.sqrt(),
                );
            }
        }

        // Center-of-mass task.
        if let Some(task) = com_task {
            let com_velocity = mat_vec(&com_jacobian, qd);
            let desired = task.desired_acceleration_m_s2
                + (task.desired_position_m - com) * task.position_gain_s_inv2
                + (task.desired_velocity_m_s - com_velocity) * task.velocity_gain_s_inv;
            let com_bias = com_bias_acceleration(model, &motions);
            let desired = desired.to_array();
            let com_bias = com_bias.to_array();
            let scale = self.config.com_weight.sqrt();
            for component in 0..3 {
                let mut coefficients = vec![0.0; cols];
                for column in 0..nv {
                    coefficients[column] = com_jacobian.get(component, column);
                }
                let target = desired[component] - com_bias[component];
                push_row(&mut rows, &mut rhs, coefficients, target, scale);
            }
        }

        // Link-frame tasks: J qdd = desired - Jdot qd.
        for task in frames {
            let link_index =
                model
                    .kinematic()
                    .link_index(task.link)
                    .ok_or(WbcError::InvalidInput(
                        "a frame task link is not in the model",
                    ))?;
            let jacobian = rne_dynamics::frame_jacobian_at(
                model,
                &kinematics,
                q,
                task.link,
                task.point_local_m,
            )?;
            let motion = &motions[link_index];
            let parts = [
                (
                    task.linear_acceleration_m_s2,
                    motion.point_bias_acceleration_m_s2(task.point_local_m),
                    task.linear_weight,
                ),
                (
                    task.angular_acceleration_rad_s2,
                    motion.angular_acceleration_world_rad_s2,
                    task.angular_weight,
                ),
            ];
            for (part, (desired, drift, weight)) in parts.into_iter().enumerate() {
                let Some(desired) = desired else { continue };
                if !desired.is_finite() || !weight.is_finite() || weight < 0.0 {
                    return Err(WbcError::InvalidInput("a frame task is invalid"));
                }
                let target = (desired - drift).to_array();
                for component in 0..3 {
                    let mut coefficients = vec![0.0; cols];
                    for column in 0..nv {
                        coefficients[column] = jacobian.get(3 * part + component, column);
                    }
                    push_row(
                        &mut rows,
                        &mut rhs,
                        coefficients,
                        target[component],
                        weight.sqrt(),
                    );
                }
            }
        }

        // Base attitude task: command the base angular acceleration.
        if let Some(task) = base_attitude_task {
            let scale = self.config.angular_weight.sqrt();
            let desired = task.desired_angular_acceleration_rad_s2.to_array();
            for component in 0..3 {
                let mut coefficients = vec![0.0; cols];
                coefficients[3 + component] = 1.0;
                push_row(&mut rows, &mut rhs, coefficients, desired[component], scale);
            }
        }

        // Joint posture task.
        if let Some(task) = posture_task {
            let scale = self.config.posture_weight.sqrt();
            for joint in 0..nj {
                let dof = model.base_dof() + joint;
                let acceleration = task
                    .desired_joint_accelerations
                    .as_ref()
                    .map(|values| values[joint])
                    .unwrap_or(0.0);
                let velocity_target = task
                    .desired_joint_velocities
                    .as_ref()
                    .map(|values| values[joint])
                    .unwrap_or(0.0);
                let target = acceleration
                    + task.position_gain_s_inv2 * (task.desired_joint_positions[joint] - q[dof])
                    + task.velocity_gain_s_inv * (velocity_target - qd[dof]);
                let mut coefficients = vec![0.0; cols];
                coefficients[dof] = 1.0;
                let factor = posture_joint_factors.map_or(1.0, |factors| factors[joint]);
                push_row(
                    &mut rows,
                    &mut rhs,
                    coefficients,
                    target,
                    scale * factor.sqrt(),
                );
            }
        }

        // Feed-forward joint torque reference, for example a trajectory-plan
        // torque. `tau_j = (M qdd + h - J^T f)_j`, so the row is
        // `M_j qdd - J^T_j f = reference_j - h_j`.
        if let Some(reference) = torque_reference_nm {
            assert_eq!(reference.len(), nj);
            let scale = self.config.torque_reference_weight.sqrt();
            for joint in 0..nj {
                let row = model.base_dof() + joint;
                let mut coefficients = vec![0.0; cols];
                for column in 0..nv {
                    coefficients[column] = mass.get(row, column);
                }
                for (contact, jacobian) in contact_jacobians.iter().enumerate() {
                    for component in 0..3 {
                        coefficients[nv + 3 * contact + component] -= jacobian[component][row];
                    }
                }
                push_row(
                    &mut rows,
                    &mut rhs,
                    coefficients,
                    reference[joint] - bias[row],
                    scale,
                );
            }
        }

        // Tikhonov regularization.
        let force_scale = self.config.force_regularization.sqrt();
        for contact in 0..contacts.len() {
            for component in 0..3 {
                let mut coefficients = vec![0.0; cols];
                coefficients[nv + 3 * contact + component] = 1.0;
                push_row(&mut rows, &mut rhs, coefficients, 0.0, force_scale);
            }
        }
        let acceleration_scale = self.config.acceleration_regularization.sqrt();
        for column in 0..nv {
            let mut coefficients = vec![0.0; cols];
            coefficients[column] = 1.0;
            push_row(&mut rows, &mut rhs, coefficients, 0.0, acceleration_scale);
        }

        // Solve. With actuated joint torque limits the torques join the
        // unknowns and are box-constrained inside the solve, so the solver
        // returns the best *feasible* compromise instead of clipping the
        // unconstrained torques afterward (which distorts the whole motion).
        let nj = nv - model.base_dof();
        let enforce_torques = matches!(
            &self.config.torque_limits_nm,
            Some(limits) if self.config.enforce_torque_limits && limits.len() == nj
        );
        let mut total_cols = cols;
        if enforce_torques {
            total_cols = cols + nj;
            for row in &mut rows {
                row.resize(total_cols, 0.0);
            }
            // tau_j = (M qdd + h - J^T f)_j  ->  M_j qdd - J^T_j f - tau_j = -h_j
            // Weighted like the dynamics rows so the box actually bounds the
            // joint torques instead of a decoupled slack variable.
            let tau_scale = self.config.dynamics_weight.sqrt();
            for j in 0..nj {
                let r = model.base_dof() + j;
                let mut row = vec![0.0; total_cols];
                for column in 0..nv {
                    row[column] = mass.get(r, column) * tau_scale;
                }
                for (contact, jacobian) in contact_jacobians.iter().enumerate() {
                    for component in 0..3 {
                        row[nv + 3 * contact + component] -= jacobian[component][r] * tau_scale;
                    }
                }
                row[cols + j] = -tau_scale;
                rows.push(row);
                rhs.push(-bias[r] * tau_scale);
            }
        }
        // With contact cones enforced, each 3D force becomes non-negative
        // weights on the four edges of its friction pyramid: f = E lambda.
        let pyramids: Option<Vec<[Vec3; 4]>> = self
            .config
            .enforce_contact_cones
            .then(|| cones.iter().map(FrictionCone::pyramid_edges).collect());
        let force_cols = if pyramids.is_some() { 4 } else { 3 } * contacts.len();
        if let Some(edges) = &pyramids {
            let new_cols = total_cols + contacts.len();
            for row in &mut rows {
                let mut out = Vec::with_capacity(new_cols);
                out.extend_from_slice(&row[..nv]);
                for (contact, contact_edges) in edges.iter().enumerate() {
                    let block = &row[nv + 3 * contact..nv + 3 * contact + 3];
                    for edge in contact_edges {
                        out.push(block[0] * edge.x + block[1] * edge.y + block[2] * edge.z);
                    }
                }
                out.extend_from_slice(&row[cols..]);
                *row = out;
            }
            total_cols = new_cols;
        }
        let mut lower = vec![f64::NEG_INFINITY; total_cols];
        let mut upper = vec![f64::INFINITY; total_cols];
        if let Some(edges) = &pyramids {
            for value in &mut lower[nv..nv + force_cols] {
                *value = 0.0;
            }
            for (contact, limit) in normal_force_limits_n.into_iter().flatten().enumerate() {
                let normal = contacts[contact].normal_world.normalize();
                for (k, edge) in edges[contact].iter().enumerate() {
                    upper[nv + 4 * contact + k] = 0.25 * limit / edge.dot(normal);
                }
            }
        }
        if enforce_torques {
            if let Some(limits) = &self.config.torque_limits_nm {
                for (j, limit) in limits.iter().enumerate() {
                    lower[nv + force_cols + j] = -limit.abs();
                    upper[nv + force_cols + j] = limit.abs();
                }
            }
        }
        if let Some(bounds) = joint_acceleration_bounds_rad_s2 {
            for (joint, (low, high)) in bounds.iter().enumerate() {
                lower[model.base_dof() + joint] = *low;
                upper[model.base_dof() + joint] = *high;
            }
        }
        let torque_from_solve = enforce_torques;
        let solution = if enforce_torques
            || pyramids.is_some()
            || joint_acceleration_bounds_rad_s2.is_some()
        {
            solve_bounded_least_squares(
                &rows,
                &rhs,
                total_cols,
                &lower,
                &upper,
                self.config.solver_regularization,
            )
        } else {
            solve_least_squares(&rows, &rhs, total_cols, self.config.solver_regularization)
        }
        .ok_or(WbcError::SingularSystem)?;
        let joint_acceleration = solution[..nv].to_vec();
        let mut contact_forces_world_n = Vec::with_capacity(contacts.len());
        for (contact, cone) in cones.iter().enumerate() {
            let force = match &pyramids {
                Some(edges) => edges[contact]
                    .iter()
                    .enumerate()
                    .fold(Vec3::ZERO, |sum, (k, edge)| {
                        sum + *edge * solution[nv + 4 * contact + k]
                    }),
                None => Vec3::new(
                    solution[nv + 3 * contact],
                    solution[nv + 3 * contact + 1],
                    solution[nv + 3 * contact + 2],
                ),
            };
            contact_forces_world_n.push(cone.project(force));
        }

        // Recover the generalized force S^T tau = M qdd + h - sum J_c^T f.
        let mut generalized: Vec<f64> = (0..nv)
            .map(|row| {
                (0..nv)
                    .map(|column| mass.get(row, column) * joint_acceleration[column])
                    .sum::<f64>()
                    + bias[row]
            })
            .collect();
        for (contact, jacobian) in contact_jacobians.iter().enumerate() {
            let force = contact_forces_world_n[contact];
            for row in 0..nv {
                generalized[row] -= jacobian[0][row] * force.x
                    + jacobian[1][row] * force.y
                    + jacobian[2][row] * force.z;
            }
        }
        let mut base_wrench_residual = [0.0; 6];
        base_wrench_residual.copy_from_slice(&generalized[..6]);
        let mut joint_torque_nm = if torque_from_solve {
            solution[nv + force_cols..nv + force_cols + nj].to_vec()
        } else {
            generalized[model.base_dof()..].to_vec()
        };
        let mut torque_saturated = false;
        if let Some(limits) = &self.config.torque_limits_nm {
            for (torque, limit) in joint_torque_nm.iter_mut().zip(limits) {
                if !torque_from_solve {
                    let limited = torque.clamp(-limit, *limit);
                    if (limited - *torque).abs() > 1.0e-12 {
                        torque_saturated = true;
                    }
                    *torque = limited;
                } else if torque.abs() >= *limit - 1.0e-9 {
                    torque_saturated = true;
                }
            }
        }

        let mut contact_acceleration_residual_m_s2 = Vec::with_capacity(contacts.len());
        for (contact, jacobian) in contact_jacobians.iter().enumerate() {
            let mut squared = 0.0;
            let moved = support.map_or(Vec3::ZERO, |support| {
                support.acceleration(contact, &contact_forces_world_n)
            });
            for component in 0..3 {
                let acceleration = (0..nv)
                    .map(|column| jacobian[component][column] * joint_acceleration[column])
                    .sum::<f64>()
                    + contact_bias[contact].to_array()[component]
                    - moved.to_array()[component];
                squared += acceleration * acceleration;
            }
            contact_acceleration_residual_m_s2.push(squared.sqrt());
        }

        let com_acceleration_m_s2_tmp =
            mat_vec(&com_jacobian, &joint_acceleration) + com_bias_acceleration(model, &motions);

        Ok(WholeBodySolution {
            joint_acceleration,
            contact_forces_world_n,
            joint_torque_nm,
            base_wrench_residual,
            contact_acceleration_residual_m_s2,
            com_acceleration_m_s2: com_acceleration_m_s2_tmp,
            torque_saturated,
        })
    }
}

/// Range of a joint, in radians (or meters) and per second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointRange {
    /// Lowest position.
    pub lower: f64,
    /// Highest position.
    pub upper: f64,
    /// Highest speed either way.
    pub speed: f64,
}

/// Acceleration bounds that keep each joint in its range.
///
/// A joint may move toward an end no faster than `approach_s_inv` times the
/// distance left (nor than its top speed), and is brought back to that speed
/// at the rate `correct_s_inv`. A joint already past an end is driven back.
pub fn joint_limit_accelerations(
    ranges: &[JointRange],
    positions: &[f64],
    velocities: &[f64],
    approach_s_inv: f64,
    correct_s_inv: f64,
) -> Vec<(f64, f64)> {
    ranges
        .iter()
        .zip(positions)
        .zip(velocities)
        .map(|((range, position), velocity)| {
            let speed = range.speed.abs();
            let down = (approach_s_inv * (range.lower - position)).clamp(-speed, speed);
            let up = (approach_s_inv * (range.upper - position)).clamp(-speed, speed);
            (
                correct_s_inv * (down - velocity),
                correct_s_inv * (up.max(down) - velocity),
            )
        })
        .collect()
}

fn com_bias_acceleration(model: &ArticulatedModel, motions: &[LinkMotion]) -> Vec3 {
    let mut total_mass = 0.0;
    let mut weighted = Vec3::ZERO;
    for (index, motion) in motions.iter().enumerate() {
        let Some(inertia) = model.link_inertia(index) else {
            continue;
        };
        if inertia.mass_kg == 0.0 {
            continue;
        }
        weighted += motion.point_bias_acceleration_m_s2(inertia.center_of_mass_m) * inertia.mass_kg;
        total_mass += inertia.mass_kg;
    }
    if total_mass > 0.0 {
        weighted / total_mass
    } else {
        Vec3::ZERO
    }
}

fn mat_vec(jacobian: &DenseMatrix, vector: &[f64]) -> Vec3 {
    let mut out = Vec3::ZERO;
    for row in 0..3 {
        let value: f64 = (0..jacobian.cols())
            .map(|column| jacobian.get(row, column) * vector[column])
            .sum();
        match row {
            0 => out.x = value,
            1 => out.y = value,
            _ => out.z = value,
        }
    }
    out
}

fn push_row(
    rows: &mut Vec<Vec<f64>>,
    rhs: &mut Vec<f64>,
    coefficients: Vec<f64>,
    target: f64,
    scale: f64,
) {
    rows.push(
        coefficients
            .into_iter()
            .map(|value| value * scale)
            .collect(),
    );
    rhs.push(target * scale);
}

fn solve_least_squares(
    rows: &[Vec<f64>],
    rhs: &[f64],
    cols: usize,
    regularization: f64,
) -> Option<Vec<f64>> {
    let mut column_norm = vec![0.0; cols];
    for row in rows {
        for (column, value) in row.iter().enumerate() {
            column_norm[column] += value * value;
        }
    }
    let column_scale: Vec<f64> = column_norm
        .iter()
        .map(|value| {
            let norm = value.sqrt();
            if norm > 1.0e-12 {
                norm
            } else {
                1.0
            }
        })
        .collect();

    let mut normal = DenseMatrix::zeros(cols, cols);
    let mut normal_rhs = vec![0.0; cols];
    for (row, target) in rows.iter().zip(rhs) {
        let scaled: Vec<f64> = row
            .iter()
            .zip(&column_scale)
            .map(|(value, scale)| value * scale)
            .collect();
        for i in 0..cols {
            if scaled[i] == 0.0 {
                continue;
            }
            normal_rhs[i] += scaled[i] * target;
            for j in i..cols {
                normal.set(i, j, normal.get(i, j) + scaled[i] * scaled[j]);
            }
        }
    }
    for i in 0..cols {
        for j in 0..i {
            normal.set(i, j, normal.get(j, i));
        }
        normal.set(i, i, normal.get(i, i) + regularization);
    }
    let scaled_solution = normal.solve(&normal_rhs)?;
    Some(
        scaled_solution
            .iter()
            .zip(&column_scale)
            .map(|(value, scale)| value * scale)
            .collect(),
    )
}

/// Box-constrained linear least squares with symmetric bounds
/// `-limits[i] <= x[box_start + i] <= limits[i]`; see
/// [`solve_bounded_least_squares`].
#[cfg(test)]
fn solve_box_least_squares(
    rows: &[Vec<f64>],
    rhs: &[f64],
    cols: usize,
    box_start: usize,
    limits: &[f64],
    regularization: f64,
) -> Option<Vec<f64>> {
    let mut lower = vec![f64::NEG_INFINITY; cols];
    let mut upper = vec![f64::INFINITY; cols];
    for (i, limit) in limits.iter().enumerate() {
        lower[box_start + i] = -limit.abs();
        upper[box_start + i] = limit.abs();
    }
    solve_bounded_least_squares(rows, rhs, cols, &lower, &upper, regularization)
}

/// Bounded linear least squares: minimizes `||A x - b||^2 + regularization *
/// ||x||^2` subject to `lower <= x <= upper` (infinite entries leave a side
/// free).
///
/// A primal active-set method on the column-equilibrated normal equations: it
/// starts from the unconstrained optimum clamped to the bounds, solves the free
/// coordinates exactly with the bounded ones held, steps to the first bound it
/// meets, and releases a held coordinate whose multiplier has the wrong sign,
/// until the KKT conditions hold. It is exact (up to round-off) whether or not
/// bounds are active, deterministic, and needs no external solver. The earlier
/// zero-started coordinate descent stalled on whole-body systems (dynamics rows
/// weighted 1e6 next to tasks weighted 1e2): a standing biped came back
/// carrying a third of its weight.
#[allow(clippy::needless_range_loop)]
fn solve_bounded_least_squares(
    rows: &[Vec<f64>],
    rhs: &[f64],
    cols: usize,
    lower: &[f64],
    upper: &[f64],
    regularization: f64,
) -> Option<Vec<f64>> {
    const MAX_ITERATIONS: usize = 1000;
    let mut column_norm = vec![0.0; cols];
    for row in rows {
        for (column, value) in row.iter().enumerate() {
            column_norm[column] += value * value;
        }
    }
    let column_scale: Vec<f64> = column_norm
        .iter()
        .map(|value| {
            let norm = value.sqrt();
            if norm > 1.0e-12 {
                norm
            } else {
                1.0
            }
        })
        .collect();
    // Normal equations in scaled variables x' = D^-1 x: H = A'^T A' + reg I,
    // g = A'^T b with A' = A D.
    let mut h = vec![vec![0.0; cols]; cols];
    let mut g = vec![0.0; cols];
    for (row, target) in rows.iter().zip(rhs) {
        let scaled: Vec<f64> = row
            .iter()
            .zip(&column_scale)
            .map(|(value, scale)| value / scale)
            .collect();
        for i in 0..cols {
            if scaled[i] == 0.0 {
                continue;
            }
            g[i] += scaled[i] * target;
            for j in i..cols {
                h[i][j] += scaled[i] * scaled[j];
            }
        }
    }
    for i in 0..cols {
        for j in 0..i {
            h[i][j] = h[j][i];
        }
        h[i][i] += regularization;
    }
    let lo: Vec<f64> = (0..cols).map(|i| lower[i] * column_scale[i]).collect();
    let hi: Vec<f64> = (0..cols).map(|i| upper[i] * column_scale[i]).collect();

    if let Some(x) = pivot_bounds(&h, &g, &lo, &hi) {
        return Some(
            x.iter()
                .zip(&column_scale)
                .map(|(value, scale)| value / scale)
                .collect(),
        );
    }

    // Feasible start and its active set.
    let mut x: Vec<f64> = match solve_spd(&h, &g) {
        Some(free) => free
            .iter()
            .enumerate()
            .map(|(i, value)| value.clamp(lo[i], hi[i]))
            .collect(),
        None => (0..cols).map(|i| 0.0_f64.clamp(lo[i], hi[i])).collect(),
    };
    let mut held: Vec<bool> = (0..cols).map(|i| x[i] <= lo[i] || x[i] >= hi[i]).collect();

    for _ in 0..MAX_ITERATIONS {
        // Solve the free coordinates with the held ones fixed.
        let free: Vec<usize> = (0..cols).filter(|&i| !held[i]).collect();
        let mut reduced = vec![vec![0.0; free.len()]; free.len()];
        let mut reduced_rhs = vec![0.0; free.len()];
        for (a, &i) in free.iter().enumerate() {
            reduced_rhs[a] = g[i]
                - (0..cols)
                    .filter(|&j| held[j])
                    .map(|j| h[i][j] * x[j])
                    .sum::<f64>();
            for (b, &j) in free.iter().enumerate() {
                reduced[a][b] = h[i][j];
            }
        }
        let target = solve_spd(&reduced, &reduced_rhs)?;
        // Longest step toward the target that stays feasible.
        let mut step = 1.0_f64;
        let mut blocking = None;
        for (a, &i) in free.iter().enumerate() {
            let delta = target[a] - x[i];
            let limit = if delta < 0.0 {
                (lo[i] - x[i]) / delta
            } else if delta > 0.0 {
                (hi[i] - x[i]) / delta
            } else {
                f64::INFINITY
            };
            if limit < step {
                step = limit.max(0.0);
                blocking = Some(i);
            }
        }
        for (a, &i) in free.iter().enumerate() {
            x[i] += step * (target[a] - x[i]);
        }
        if let Some(i) = blocking {
            x[i] = if (x[i] - lo[i]).abs() <= (x[i] - hi[i]).abs() {
                lo[i]
            } else {
                hi[i]
            };
            held[i] = true;
            continue;
        }
        // At the optimum of the free coordinates: release the held coordinate
        // whose gradient points into the feasible region the most.
        let mut release = None;
        let mut worst = 1.0e-12;
        for i in 0..cols {
            if !held[i] {
                continue;
            }
            // Gradient of 0.5 x'Hx - g'x.
            let gradient = (0..cols).map(|j| h[i][j] * x[j]).sum::<f64>() - g[i];
            let violation = if x[i] <= lo[i] { -gradient } else { gradient };
            if violation > worst {
                worst = violation;
                release = Some(i);
            }
        }
        match release {
            Some(i) => held[i] = false,
            None => break,
        }
    }
    Some(
        x.iter()
            .zip(&column_scale)
            .map(|(value, scale)| value / scale)
            .collect(),
    )
}

/// Minimizes `0.5 x'Hx - g'x` in the box by block principal pivoting: every
/// coordinate on the wrong side of its condition changes sides at once, which
/// settles in a few solves where moving one at a time takes dozens. The
/// minimum is unique, so which path finds it does not matter. Returns `None`
/// when the number of wrong coordinates stops falling; the caller then goes
/// one coordinate at a time, which always ends.
#[allow(clippy::needless_range_loop)]
fn pivot_bounds(h: &[Vec<f64>], g: &[f64], lo: &[f64], hi: &[f64]) -> Option<Vec<f64>> {
    const PATIENCE: usize = 6;
    const TOLERANCE: f64 = 1.0e-12;
    #[derive(Clone, Copy, PartialEq)]
    enum Side {
        Free,
        Low,
        High,
    }
    let cols = g.len();
    let mut side = vec![Side::Free; cols];
    let mut x = vec![0.0; cols];
    let mut fewest = usize::MAX;
    let mut stalled = 0;
    while stalled < PATIENCE {
        let free: Vec<usize> = (0..cols).filter(|&i| side[i] == Side::Free).collect();
        let held: Vec<usize> = (0..cols).filter(|&i| side[i] != Side::Free).collect();
        for &i in &held {
            x[i] = if side[i] == Side::Low { lo[i] } else { hi[i] };
        }
        let reduced: Vec<Vec<f64>> = free
            .iter()
            .map(|&i| free.iter().map(|&j| h[i][j]).collect())
            .collect();
        let rhs: Vec<f64> = free
            .iter()
            .map(|&i| g[i] - held.iter().map(|&j| h[i][j] * x[j]).sum::<f64>())
            .collect();
        for (&i, value) in free.iter().zip(solve_spd(&reduced, &rhs)?) {
            x[i] = value;
        }
        let mut wrong = 0;
        for i in 0..cols {
            let next = match side[i] {
                Side::Free if x[i] < lo[i] - TOLERANCE * lo[i].abs() => Side::Low,
                Side::Free if x[i] > hi[i] + TOLERANCE * hi[i].abs() => Side::High,
                Side::Free => Side::Free,
                at => {
                    let gradient = (0..cols).map(|j| h[i][j] * x[j]).sum::<f64>() - g[i];
                    let outward = if at == Side::Low { -gradient } else { gradient };
                    if outward > TOLERANCE {
                        Side::Free
                    } else {
                        at
                    }
                }
            };
            if next != side[i] {
                side[i] = next;
                wrong += 1;
            }
        }
        if wrong == 0 {
            for i in 0..cols {
                x[i] = x[i].clamp(lo[i], hi[i]);
            }
            return Some(x);
        }
        if wrong < fewest {
            fewest = wrong;
            stalled = 0;
        } else {
            stalled += 1;
        }
    }
    None
}

/// Solves a small symmetric positive-definite system by Cholesky factorization.
fn solve_spd(matrix: &[Vec<f64>], rhs: &[f64]) -> Option<Vec<f64>> {
    let n = rhs.len();
    // Upper factor by rows, each update running along contiguous memory.
    let mut u: Vec<f64> = matrix.iter().flatten().copied().collect();
    let mut x = rhs.to_vec();
    for k in 0..n {
        let (done, below) = u.split_at_mut((k + 1) * n);
        let row = &mut done[k * n..];
        if row[k].is_nan() || row[k] <= 0.0 {
            return None;
        }
        let scale = 1.0 / row[k].sqrt();
        for value in &mut row[k..] {
            *value *= scale;
        }
        x[k] *= scale;
        for (offset, target) in below.chunks_exact_mut(n).enumerate() {
            let i = k + 1 + offset;
            let factor = row[i];
            if factor == 0.0 {
                continue;
            }
            for (value, along) in target[i..].iter_mut().zip(&row[i..]) {
                *value -= factor * along;
            }
            x[i] -= factor * x[k];
        }
    }
    for i in (0..n).rev() {
        let row = &u[i * n..(i + 1) * n];
        let known: f64 = row[i + 1..]
            .iter()
            .zip(&x[i + 1..])
            .map(|(a, b)| a * b)
            .sum();
        x[i] = (x[i] - known) / row[i];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use rne_ecs::{spawn_named, World};
    use rne_physics::{RigidBody, RigidBodyInertia};
    use rne_robot::{FloatingBase, Link, Robot, RobotId};
    use rne_world::Transform3;

    #[test]
    fn box_solver_converges_across_a_wide_scale_spread() {
        // Columns separated by three orders of magnitude, like the joint-torque
        // variables next to the acceleration variables. The old steepest-descent
        // step stalled here and left the boxed coordinate at zero.
        let rows = vec![vec![1.0e-3, 0.0], vec![0.0, 1.0], vec![1.0e-3, 1.0]];
        let rhs = vec![2.0e-3, 3.0, 4.0];
        let solution = solve_box_least_squares(&rows, &rhs, 2, 1, &[1.0], 1.0e-12).unwrap();
        // The box sits on x[1]: the unconstrained optimum there is far above 1,
        // so it clips to 1, and x[0] must then reach its own clipped optimum.
        assert_relative_eq!(solution[1], 1.0, epsilon = 1.0e-9);
        assert_relative_eq!(solution[0], 1501.0, epsilon = 1.0e-3);
        let residual = |x: &[f64]| {
            rows.iter()
                .zip(&rhs)
                .map(|(row, target)| (row[0] * x[0] + row[1] * x[1] - target).powi(2))
                .sum::<f64>()
        };
        assert!(
            residual(&solution) < 0.5 * residual(&[0.0, 0.0]),
            "residual {}",
            residual(&solution)
        );
    }

    #[test]
    fn block_pivoting_meets_the_optimality_conditions() {
        let mut seed = 5_u64;
        let mut random = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 33) as f64 / f64::from(1_u32 << 30) - 1.0
        };
        let mut settled = 0;
        for _ in 0..50 {
            let n = 12;
            let a: Vec<Vec<f64>> = (0..n + 4)
                .map(|_| (0..n).map(|_| random()).collect())
                .collect();
            let h: Vec<Vec<f64>> = (0..n)
                .map(|i| {
                    (0..n)
                        .map(|j| {
                            a.iter().map(|row| row[i] * row[j]).sum::<f64>()
                                + if i == j { 0.1 } else { 0.0 }
                        })
                        .collect()
                })
                .collect();
            let g: Vec<f64> = (0..n).map(|_| 5.0 * random()).collect();
            let (lo, hi) = (vec![-0.3; n], vec![0.5; n]);
            let Some(x) = pivot_bounds(&h, &g, &lo, &hi) else {
                continue;
            };
            settled += 1;
            for i in 0..n {
                let gradient = (0..n).map(|j| h[i][j] * x[j]).sum::<f64>() - g[i];
                if x[i] <= lo[i] {
                    assert!(gradient >= -1.0e-9);
                } else if x[i] >= hi[i] {
                    assert!(gradient <= 1.0e-9);
                } else {
                    assert!(gradient.abs() < 1.0e-9, "{gradient}");
                }
            }
        }
        assert!(settled > 40, "{settled} of 50");
    }

    #[test]
    fn box_solver_respects_and_releases_the_box() {
        // Independent rows: unconstrained x = (3, 10); the box on x[1] clips it.
        let rows = vec![vec![1.0, 0.0], vec![0.0, 1.0]];
        let rhs = vec![3.0, 10.0];
        let clipped = solve_box_least_squares(&rows, &rhs, 2, 1, &[2.0], 1.0e-9).unwrap();
        assert_relative_eq!(clipped[0], 3.0, epsilon = 1.0e-6);
        assert_relative_eq!(clipped[1], 2.0, epsilon = 1.0e-6);

        let released = solve_box_least_squares(&rows, &rhs, 2, 1, &[100.0], 1.0e-9).unwrap();
        assert_relative_eq!(released[0], 3.0, epsilon = 1.0e-6);
        assert_relative_eq!(released[1], 10.0, epsilon = 1.0e-6);
    }

    fn floating_body() -> (World, ArticulatedModel, Entity) {
        let mut world = World::new();
        let robot = spawn_named(&mut world, "body");
        let base = spawn_named(&mut world, "base");
        world.entity_mut(robot).insert(Robot {
            robot_id: RobotId::new_v4(),
            model_name: "floating_body".into(),
            base_link: base,
        });
        world.entity_mut(base).insert((
            Link {
                robot,
                name: "base".into(),
            },
            Transform3::IDENTITY,
            FloatingBase,
            RigidBody {
                mass_kg: 3.0,
                ..RigidBody::default()
            },
            RigidBodyInertia {
                center_of_mass_local_m: Vec3::ZERO,
                ixx_kg_m2: 0.1,
                ixy_kg_m2: 0.0,
                ixz_kg_m2: 0.0,
                iyy_kg_m2: 0.1,
                iyz_kg_m2: 0.0,
                izz_kg_m2: 0.1,
            },
        ));
        let model = ArticulatedModel::from_robot(&world, robot).expect("model");
        (world, model, base)
    }

    #[test]
    fn standing_body_supports_its_weight() {
        let (_world, model, base) = floating_body();
        let contacts = vec![
            ContactPoint::new(base, Vec3::new(0.1, -0.2, 0.0), 0.8),
            ContactPoint::new(base, Vec3::new(-0.1, -0.2, 0.0), 0.8),
        ];
        let controller = WholeBodyController::new(WholeBodyConfig::default());
        let solution = controller
            .solve(
                &model,
                &[0.0; 6],
                &[0.0; 6],
                &contacts,
                Some(&ComTask::hold(Vec3::ZERO)),
                None,
                None,
            )
            .expect("solve");

        let total_vertical: f64 = solution
            .contact_forces_world_n
            .iter()
            .map(|force| force.y)
            .sum();
        assert_relative_eq!(total_vertical, 3.0 * 9.81, epsilon = 0.5);
        assert!(solution
            .contact_forces_world_n
            .iter()
            .all(|force| force.y > 0.0));
        let residual = solution
            .base_wrench_residual
            .iter()
            .map(|value| value * value)
            .sum::<f64>()
            .sqrt();
        assert!(residual < 0.5, "base wrench residual {residual}");
        assert!(solution
            .contact_acceleration_residual_m_s2
            .iter()
            .all(|value| *value < 1.0e-3));
        assert!(solution.com_acceleration_m_s2.length() < 1.0e-2);
        assert!(!solution.torque_saturated);
    }

    #[test]
    fn solve_is_deterministic() {
        let (_world, model, base) = floating_body();
        let contacts = vec![ContactPoint::new(base, Vec3::new(0.1, -0.2, 0.0), 0.8)];
        let controller = WholeBodyController::new(WholeBodyConfig::default());
        let first = controller
            .solve(
                &model,
                &[0.0; 6],
                &[0.0; 6],
                &contacts,
                Some(&ComTask::hold(Vec3::ZERO)),
                None,
                None,
            )
            .expect("solve");
        let second = controller
            .solve(
                &model,
                &[0.0; 6],
                &[0.0; 6],
                &contacts,
                Some(&ComTask::hold(Vec3::ZERO)),
                None,
                None,
            )
            .expect("solve");
        assert_eq!(first, second);
    }

    #[test]
    fn rejects_fixed_base_and_empty_contacts() {
        let (_world, model, base) = floating_body();
        let controller = WholeBodyController::new(WholeBodyConfig::default());
        assert_eq!(
            controller.solve(&model, &[0.0; 6], &[0.0; 6], &[], None, None, None),
            Err(WbcError::NoContacts)
        );
        let contacts = vec![ContactPoint::new(base, Vec3::ZERO, 0.8)];
        let bad_limits = WholeBodyConfig {
            torque_limits_nm: Some(vec![1.0]),
            ..WholeBodyConfig::default()
        };
        let controller = WholeBodyController::new(bad_limits);
        assert!(matches!(
            controller.solve(&model, &[0.0; 6], &[0.0; 6], &contacts, None, None, None),
            Err(WbcError::TorqueLimitDimension { .. })
        ));
    }

    #[test]
    fn bounded_solver_is_exact_when_no_bound_is_active() {
        // Rows weighted like a whole-body solve: a 1e6 "dynamics" row next to
        // 1e2 "task" rows. Zero-started coordinate descent stalled here.
        let w_dyn = 1.0e3;
        let rows = vec![
            vec![w_dyn, w_dyn, -w_dyn],
            vec![10.0, 0.0, 0.0],
            vec![0.0, 10.0, 0.0],
            vec![0.0, 0.0, 1.0e-2],
        ];
        let rhs = vec![9.81 * w_dyn, 10.0, 20.0, 0.0];
        let free = solve_least_squares(&rows, &rhs, 3, 1.0e-12).unwrap();
        let lower = vec![f64::NEG_INFINITY, f64::NEG_INFINITY, -1.0e6];
        let upper = vec![f64::INFINITY, f64::INFINITY, 1.0e6];
        let bounded = solve_bounded_least_squares(&rows, &rhs, 3, &lower, &upper, 1.0e-12).unwrap();
        for (a, b) in free.iter().zip(&bounded) {
            assert_relative_eq!(a, b, epsilon = 1.0e-6, max_relative = 1.0e-6);
        }
    }

    #[test]
    fn pyramid_edges_lie_on_the_cone() {
        let cone = FrictionCone {
            normal: Vec3::Z,
            coefficient: 0.5,
        };
        for edge in cone.pyramid_edges() {
            assert_relative_eq!(edge.dot(Vec3::Z), 1.0, epsilon = 1.0e-12);
            let tangential = (edge - Vec3::Z).length();
            assert_relative_eq!(tangential, 0.5, epsilon = 1.0e-12);
            assert!(cone.contains(edge * 3.0));
        }
    }

    #[test]
    fn enforced_cones_keep_every_contact_pushing() {
        // Two contacts 0.2 m apart and a commanded pitch acceleration that
        // pushing contacts can deliver (with friction) but that the
        // minimum-norm unconstrained solve makes with one contact pulling.
        const SPIN: f64 = 40.0;
        let (_world, model, base) = floating_body();
        let contacts = vec![
            ContactPoint::new(base, Vec3::new(0.1, -0.2, 0.0), 0.8),
            ContactPoint::new(base, Vec3::new(-0.1, -0.2, 0.0), 0.8),
        ];
        let spin = BaseAttitudeTask {
            desired_angular_acceleration_rad_s2: Vec3::new(0.0, 0.0, SPIN),
        };
        let solve = |enforce: bool| {
            WholeBodyController::new(WholeBodyConfig {
                enforce_contact_cones: enforce,
                ..WholeBodyConfig::default()
            })
            .solve(
                &model,
                &[0.0; 6],
                &[0.0; 6],
                &contacts,
                Some(&ComTask::hold(Vec3::ZERO)),
                Some(&spin),
                None,
            )
            .expect("solve")
        };
        // Unconstrained: the generalized force balance uses a pulling contact,
        // visible as a base-wrench residual once forces are projected.
        let free = solve(false);
        let free_residual: f64 = free
            .base_wrench_residual
            .iter()
            .map(|v| v * v)
            .sum::<f64>()
            .sqrt();
        let constrained = solve(true);
        assert!(constrained
            .contact_forces_world_n
            .iter()
            .all(|force| force.y >= -1.0e-9));
        let residual: f64 = constrained
            .base_wrench_residual
            .iter()
            .map(|v| v * v)
            .sum::<f64>()
            .sqrt();
        // Consistent with the forces it returns: no hidden pulling contact.
        assert!(residual < 1.0e-6, "residual {residual}");
        assert!(free_residual > 1.0, "free residual {free_residual}");
        // It still supports the weight.
        let vertical: f64 = constrained.contact_forces_world_n.iter().map(|f| f.y).sum();
        assert!(vertical > 0.5 * 3.0 * 9.81);
    }

    #[test]
    fn enforced_cones_match_the_free_solve_when_inactive() {
        let (_world, model, base) = floating_body();
        let contacts = vec![
            ContactPoint::new(base, Vec3::new(0.1, -0.2, 0.0), 0.8),
            ContactPoint::new(base, Vec3::new(-0.1, -0.2, 0.0), 0.8),
        ];
        let solve = |enforce: bool| {
            WholeBodyController::new(WholeBodyConfig {
                enforce_contact_cones: enforce,
                ..WholeBodyConfig::default()
            })
            .solve(
                &model,
                &[0.0; 6],
                &[0.0; 6],
                &contacts,
                Some(&ComTask::hold(Vec3::ZERO)),
                None,
                None,
            )
            .expect("solve")
        };
        let (free, constrained) = (solve(false), solve(true));
        for (a, b) in free
            .contact_forces_world_n
            .iter()
            .zip(&constrained.contact_forces_world_n)
        {
            // The squeeze between the two contacts is free in the dynamics and
            // only weakly regularized, so compare the supporting components.
            assert!((a.y - b.y).abs() < 1.0e-3, "{a:?} vs {b:?}");
        }
    }

    /// A body carrying one arm on a hinge about its x axis.
    fn floating_arm() -> (World, ArticulatedModel, Entity) {
        let (mut world, _, base) = floating_body();
        let robot = world.get::<Link>(base).expect("link").robot;
        let arm = spawn_named(&mut world, "arm");
        let hinge = spawn_named(&mut world, "hinge");
        world.entity_mut(arm).insert((
            Link {
                robot,
                name: "arm".into(),
            },
            Transform3::from_translation_rotation(
                Vec3::new(0.0, 0.1, 0.0),
                Transform3::IDENTITY.rotation,
            ),
            RigidBody {
                mass_kg: 0.5,
                ..RigidBody::default()
            },
            RigidBodyInertia {
                center_of_mass_local_m: Vec3::new(0.0, 0.15, 0.0),
                ixx_kg_m2: 0.01,
                ixy_kg_m2: 0.0,
                ixz_kg_m2: 0.0,
                iyy_kg_m2: 0.01,
                iyz_kg_m2: 0.0,
                izz_kg_m2: 0.01,
            },
        ));
        world.entity_mut(hinge).insert(rne_robot::Joint {
            robot,
            kind: rne_robot::JointKind::Revolute,
            parent_link: base,
            child_link: arm,
            limits: rne_robot::JointLimits {
                lower: -3.0,
                upper: 3.0,
                max_velocity: 10.0,
                max_effort: 50.0,
            },
            axis: Vec3::X,
            position: 0.0,
            velocity: 0.0,
        });
        let model = ArticulatedModel::from_robot(&world, robot).expect("model");
        assert_eq!(model.nv(), 7);
        (world, model, arm)
    }

    #[test]
    fn a_robot_in_the_air_falls_while_a_frame_task_turns_its_arm() {
        let (_world, model, arm) = floating_arm();
        let q = [0.0, 1.0, 0.0, 0.2, 0.1, 0.0, 0.4];
        let qd = [0.3, -0.2, 0.1, 0.5, -0.4, 0.6, 1.5];
        let wanted = Vec3::new(3.0, 0.0, 0.0);
        let task = FrameTask {
            link: arm,
            point_local_m: Vec3::ZERO,
            linear_acceleration_m_s2: None,
            angular_acceleration_rad_s2: Some(wanted),
            linear_weight: 0.0,
            angular_weight: 1.0e2,
        };
        let solution = WholeBodyController::new(WholeBodyConfig::default())
            .solve_problem(
                &model,
                &q,
                &qd,
                &WholeBodyProblem {
                    frames: &[task],
                    ..WholeBodyProblem::default()
                },
            )
            .expect("solve");
        let fall = solution.com_acceleration_m_s2 - Vec3::new(0.0, -9.81, 0.0);
        assert!(fall.length() < 1.0e-4, "{fall:?}");
        // The task is met by moving the joint, not by a wrench from nowhere.
        let jacobian = rne_dynamics::frame_jacobian(&model, &q, arm, Vec3::ZERO).expect("jacobian");
        let drift = link_motions(&model, &q, &qd).expect("motions")[1]
            .angular_acceleration_world_rad_s2
            .x;
        let turned: f64 = (0..7)
            .map(|dof| jacobian.get(3, dof) * solution.joint_acceleration[dof])
            .sum();
        assert!(
            (turned + drift - wanted.x).abs() < 0.05,
            "{}",
            turned + drift
        );
    }

    #[test]
    fn a_sliding_contact_is_brought_to_rest_at_the_gain_asked_for() {
        let (_world, model, arm) = floating_arm();
        let q = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.4];
        let mut qd = [0.0; 7];
        qd[0] = 0.2;
        let contacts = [ContactPoint::new(arm, Vec3::ZERO, 1.0)];
        for gain in [0.0, 30.0] {
            let solution = WholeBodyController::new(WholeBodyConfig::default())
                .solve_problem(
                    &model,
                    &q,
                    &qd,
                    &WholeBodyProblem {
                        contacts: &contacts,
                        contact_velocity_gain_s_inv: gain,
                        ..WholeBodyProblem::default()
                    },
                )
                .expect("solve");
            let jacobian =
                rne_dynamics::frame_jacobian(&model, &q, arm, Vec3::ZERO).expect("jacobian");
            let row = |values: &[f64]| -> f64 {
                (0..7).map(|dof| jacobian.get(0, dof) * values[dof]).sum()
            };
            let (slid, braked) = (row(&qd), row(&solution.joint_acceleration));
            assert!(slid > 0.1);
            assert!(
                (braked + gain * slid).abs() < 0.05,
                "{braked} against {slid}"
            );
        }
    }

    /// A cart of 2 kg without friction under a contact.
    fn on_a_cart(
        task: Option<SupportTask<'_>>,
        limits: Option<&[f64]>,
    ) -> (WholeBodySolution, Vec3) {
        let (_world, model, arm) = floating_arm();
        let q = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.4];
        let config = WholeBodyConfig {
            enforce_contact_cones: true,
            ..WholeBodyConfig::default()
        };
        // It goes along x and z only.
        let mobility = [Mat3::from_diagonal(Vec3::new(-0.5, 0.0, -0.5))];
        let solution = WholeBodyController::new(config)
            .solve_problem(
                &model,
                &q,
                &[0.0; 7],
                &WholeBodyProblem {
                    contacts: &[ContactPoint::new(arm, Vec3::ZERO, 1.0)],
                    support: Some(&MovingSupport {
                        drift_m_s2: &[Vec3::Z * 0.3],
                        mobility: &mobility,
                        task,
                    }),
                    normal_force_limits_n: limits,
                    ..WholeBodyProblem::default()
                },
            )
            .expect("solve");
        let jacobian = rne_dynamics::frame_jacobian(&model, &q, arm, Vec3::ZERO).expect("jacobian");
        let row = |axis: usize| -> f64 {
            (0..7)
                .map(|dof| jacobian.get(axis, dof) * solution.joint_acceleration[dof])
                .sum()
        };
        let moved = Vec3::new(row(0), row(1), row(2));
        (solution, moved)
    }

    #[test]
    fn a_contact_goes_along_with_a_cart_that_it_pushes() {
        let per_force = [Mat3::from_diagonal(Vec3::new(-0.5, 0.0, -0.5))];
        let task = SupportTask {
            per_force: &per_force,
            acceleration_m_s2: Vec3::Z * 0.8,
            weight: 1.0e4,
        };
        let (solution, moved) = on_a_cart(Some(task), None);
        let force = solution.contact_forces_world_n[0];
        assert!((force.z + 1.6).abs() < 0.05, "{force}");
        let cart = Vec3::new(-0.5 * force.x, 0.0, 0.3 - 0.5 * force.z);
        assert!((moved - cart).length() < 0.02, "{moved} against {cart}");
    }

    #[test]
    fn a_contact_pushes_no_harder_than_it_may() {
        let (free, _) = on_a_cart(None, None);
        let (held, _) = on_a_cart(None, Some(&[4.0]));
        assert!(free.contact_forces_world_n[0].y > 5.0, "{free:?}");
        let force = held.contact_forces_world_n[0].y;
        assert!((0.0..4.0 + 1.0e-6).contains(&force), "{force}");
    }

    #[test]
    fn joint_acceleration_bounds_hold_inside_the_solve() {
        let (_world, model, _) = floating_arm();
        let posture = PostureTask {
            desired_joint_positions: vec![2.0],
            desired_joint_velocities: None,
            desired_joint_accelerations: None,
            position_gain_s_inv2: 400.0,
            velocity_gain_s_inv: 0.0,
        };
        let range = JointRange {
            lower: -1.0,
            upper: 0.5,
            speed: 10.0,
        };
        let q = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.45];
        let qd = [0.0; 7];
        let bounds = joint_limit_accelerations(&[range], &q[6..], &qd[6..], 20.0, 50.0);
        assert_relative_eq!(bounds[0].1, 50.0, epsilon = 1.0e-9);
        let solution = WholeBodyController::new(WholeBodyConfig::default())
            .solve_problem(
                &model,
                &q,
                &qd,
                &WholeBodyProblem {
                    posture: Some(&posture),
                    joint_acceleration_bounds_rad_s2: Some(&bounds),
                    ..WholeBodyProblem::default()
                },
            )
            .expect("solve");
        assert_relative_eq!(solution.joint_acceleration[6], 50.0, epsilon = 1.0e-6);
        // Past an end the joint is driven back.
        let past = joint_limit_accelerations(&[range], &[0.6], &[0.0], 20.0, 50.0);
        assert!(past[0].1 < 0.0);
    }
}
