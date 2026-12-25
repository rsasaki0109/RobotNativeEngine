//! Articulated-body algorithm (ABA) forward dynamics.
//!
//! [`aba`] computes `qdd = M(q)⁻¹ (tau - C(q, qd) qd - g(q))` in `O(n)` by
//! Featherstone's three recursive passes, without forming or factoring the
//! mass matrix. It produces the same result as
//! [`crate::forward_dynamics`] (the dense `O(n³)` solve) to round-off, and it
//! is the forward pass a simulation loop runs every step.
//!
//! The conventions match [`crate::rnea`]: motion vectors are `[linear;
//! angular]`, a floating base's generalized velocity and acceleration are its
//! body-frame twist and twist derivative, and gravity enters as a fictitious
//! base acceleration.

use crate::algorithms::{
    body_joint_dof, inertia_matrices, mat6_transpose, validate, xup_transforms, DenseMatrix,
};
use crate::model::{ArticulatedModel, DynamicsError};
use crate::spatial::{
    add6, cross_force, cross_motion, dot6, mat3_mul_vec, mat3_transpose, mat6_add, mat6_mul,
    mat6_mul_vec, mat6_transpose_mul_vec, rotation_matrix, scale6, Mat6, SpatialVec,
};

/// Smallest articulated inertia `Sᵀ Iᴬ S` accepted for a joint.
const MIN_JOINT_INERTIA: f64 = 1.0e-12;

/// Forward dynamics by the articulated-body algorithm.
///
/// Returns the generalized acceleration for configuration `q`, velocity `qd`,
/// and generalized force `tau` (including floating-base wrench rows, in the
/// base body frame). Fails with [`DynamicsError::SingularMassMatrix`] when a
/// joint drives a subtree with no inertia, where the dense mass matrix would
/// be singular as well.
#[allow(clippy::needless_range_loop)]
pub fn aba(
    model: &ArticulatedModel,
    q: &[f64],
    qd: &[f64],
    tau: &[f64],
) -> Result<Vec<f64>, DynamicsError> {
    validate(model, q, "q")?;
    validate(model, qd, "qd")?;
    validate(model, tau, "tau")?;

    let kinematics = model.kinematic.forward_kinematics(q)?;
    let transforms = kinematics.transforms();
    let xup = xup_transforms(model, transforms);
    let inertia = inertia_matrices(model);
    let link_count = model.bodies.len();
    let floating = model.base_dof() == 6;

    let base_rotation = rotation_matrix(transforms[0].rotation);
    let gravity_body = mat3_mul_vec(&mat3_transpose(&base_rotation), model.gravity_m_s2);

    // Pass 1: link velocities, velocity-product accelerations, bias forces.
    let mut velocity: Vec<SpatialVec> = vec![[0.0; 6]; link_count];
    let mut bias_acceleration: Vec<SpatialVec> = vec![[0.0; 6]; link_count];
    let mut articulated_inertia: Vec<Mat6> = inertia.clone();
    let mut articulated_bias: Vec<SpatialVec> = vec![[0.0; 6]; link_count];
    let (base_velocity, base_acceleration) = model.base_motion.body_frame(transforms[0].rotation);
    if floating {
        velocity[0] = [qd[0], qd[1], qd[2], qd[3], qd[4], qd[5]];
    } else {
        velocity[0] = base_velocity;
    }
    for index in 0..link_count {
        if let Some(parent) = model.bodies[index].parent {
            let mut link_velocity = mat6_mul_vec(&xup[index], &velocity[parent]);
            if let Some(dof) = body_joint_dof(model, index) {
                let joint_velocity = scale6(&model.dofs[dof].s, qd[dof]);
                link_velocity = add6(&link_velocity, &joint_velocity);
                bias_acceleration[index] = cross_motion(&link_velocity, &joint_velocity);
            }
            velocity[index] = link_velocity;
        }
        let momentum = mat6_mul_vec(&inertia[index], &velocity[index]);
        articulated_bias[index] = cross_force(&velocity[index], &momentum);
    }

    // Pass 2: articulated inertias and bias forces, leaves to root.
    let mut joint_u: Vec<SpatialVec> = vec![[0.0; 6]; link_count];
    let mut joint_d = vec![0.0; link_count];
    let mut joint_force = vec![0.0; link_count];
    for index in (1..link_count).rev() {
        let parent = model.bodies[index]
            .parent
            .expect("non-root link has a parent");
        let mut passed_inertia = articulated_inertia[index];
        let mut passed_bias = add6(
            &articulated_bias[index],
            &mat6_mul_vec(&articulated_inertia[index], &bias_acceleration[index]),
        );
        if let Some(dof) = body_joint_dof(model, index) {
            let subspace = model.dofs[dof].s;
            let u_vec = mat6_mul_vec(&articulated_inertia[index], &subspace);
            let d = dot6(&subspace, &u_vec) + model.dofs[dof].armature;
            if d.is_nan() || d <= MIN_JOINT_INERTIA {
                return Err(DynamicsError::SingularMassMatrix);
            }
            let force = tau[dof] - dot6(&subspace, &articulated_bias[index]);
            for row in 0..6 {
                for col in 0..6 {
                    passed_inertia[row][col] -= u_vec[row] * u_vec[col] / d;
                }
            }
            passed_bias = add6(
                &articulated_bias[index],
                &mat6_mul_vec(&passed_inertia, &bias_acceleration[index]),
            );
            passed_bias = add6(&passed_bias, &scale6(&u_vec, force / d));
            joint_u[index] = u_vec;
            joint_d[index] = d;
            joint_force[index] = force;
        }
        let transpose = mat6_transpose(&xup[index]);
        articulated_inertia[parent] = mat6_add(
            &articulated_inertia[parent],
            &mat6_mul(&transpose, &mat6_mul(&passed_inertia, &xup[index])),
        );
        articulated_bias[parent] = add6(
            &articulated_bias[parent],
            &mat6_transpose_mul_vec(&xup[index], &passed_bias),
        );
    }

    // Pass 3: accelerations, root to leaves. Gravity is a base acceleration.
    let mut qdd = vec![0.0; model.nv()];
    let mut acceleration: Vec<SpatialVec> = vec![[0.0; 6]; link_count];
    if floating {
        let mut root = DenseMatrix::zeros(6, 6);
        for row in 0..6 {
            for col in 0..6 {
                root.set(row, col, articulated_inertia[0][row][col]);
            }
        }
        let rhs: Vec<f64> = (0..6).map(|k| tau[k] - articulated_bias[0][k]).collect();
        let base = root.solve(&rhs).ok_or(DynamicsError::SingularMassMatrix)?;
        acceleration[0].copy_from_slice(&base);
        qdd[..6].copy_from_slice(&base);
        for k in 0..3 {
            qdd[k] += gravity_body[k];
        }
    } else {
        acceleration[0] = base_acceleration;
        for k in 0..3 {
            acceleration[0][k] -= gravity_body[k];
        }
    }
    for index in 1..link_count {
        let parent = model.bodies[index]
            .parent
            .expect("non-root link has a parent");
        let mut link_acceleration = add6(
            &mat6_mul_vec(&xup[index], &acceleration[parent]),
            &bias_acceleration[index],
        );
        if let Some(dof) = body_joint_dof(model, index) {
            let value =
                (joint_force[index] - dot6(&joint_u[index], &link_acceleration)) / joint_d[index];
            qdd[dof] = value;
            link_acceleration = add6(&link_acceleration, &scale6(&model.dofs[dof].s, value));
        }
        acceleration[index] = link_acceleration;
    }
    Ok(qdd)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::forward_dynamics;
    use crate::test_models::{branching_tree, Lcg};

    fn assert_matches_dense(model: &ArticulatedModel, seed: u64) {
        let mut rng = Lcg(seed);
        let nv = model.nv();
        for _ in 0..20 {
            let mut q: Vec<f64> = (0..nv).map(|_| rng.next()).collect();
            if model.base_dof() == 6 {
                // Keep pitch away from the roll-pitch-yaw singularity.
                q[4] *= 0.5;
            }
            let qd: Vec<f64> = (0..nv).map(|_| 2.0 * rng.next()).collect();
            let tau: Vec<f64> = (0..nv).map(|_| 5.0 * rng.next()).collect();
            let fast = aba(model, &q, &qd, &tau).expect("aba");
            let dense = forward_dynamics(model, &q, &qd, &tau).expect("dense");
            let scale = dense.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
            for (a, b) in fast.iter().zip(&dense) {
                assert!(
                    (a - b).abs() <= 1.0e-9 * scale,
                    "aba {fast:?}\ndense {dense:?}"
                );
            }
        }
    }

    #[test]
    fn aba_matches_dense_forward_dynamics_on_a_fixed_tree() {
        let model = branching_tree(false, 3);
        assert_eq!(model.base_dof(), 0);
        assert_matches_dense(&model, 17);
    }

    #[test]
    fn aba_matches_dense_forward_dynamics_on_a_floating_tree() {
        let model = branching_tree(true, 5);
        assert_eq!(model.base_dof(), 6);
        assert_matches_dense(&model, 29);
    }

    #[test]
    fn a_tumbling_tree_in_free_fall_has_its_center_of_mass_fall_at_gravity() {
        use crate::{com_jacobian, link_motions};
        use rne_math::Vec3;
        let model = branching_tree(true, 7);
        let nv = model.nv();
        let mut rng = Lcg(53);
        for _ in 0..20 {
            let mut q: Vec<f64> = (0..nv).map(|_| rng.next()).collect();
            q[4] *= 0.5;
            let qd: Vec<f64> = (0..nv).map(|_| 4.0 * rng.next()).collect();
            // Joint torques are internal: they cannot move the center of mass.
            let mut tau: Vec<f64> = (0..nv).map(|_| 5.0 * rng.next()).collect();
            tau[..6].fill(0.0);
            let qdd = aba(&model, &q, &qd, &tau).expect("aba");
            let jacobian = com_jacobian(&model, &q).expect("jacobian");
            let motions = link_motions(&model, &q, &qd).expect("motions");
            let (mut mass, mut acceleration) = (0.0, Vec3::ZERO);
            for (index, motion) in motions.iter().enumerate() {
                if let Some(inertia) = model.link_inertia(index) {
                    acceleration += motion.point_bias_acceleration_m_s2(inertia.center_of_mass_m)
                        * inertia.mass_kg;
                    mass += inertia.mass_kg;
                }
            }
            acceleration /= mass;
            for (axis, gravity) in model.gravity_m_s2.to_array().into_iter().enumerate() {
                let driven: f64 = (0..nv).map(|dof| jacobian.get(axis, dof) * qdd[dof]).sum();
                let total = acceleration.to_array()[axis] + driven;
                assert!(
                    (total - gravity).abs() < 1.0e-8,
                    "{total} against {gravity}"
                );
            }
        }
    }

    #[test]
    fn a_moving_fixed_base_drives_the_tree_like_a_floating_base_in_that_motion() {
        use crate::{rnea, BaseMotion};
        use rne_math::Vec3;
        let floating = branching_tree(true, 7);
        let mut fixed = branching_tree(false, 7);
        let mut rng = Lcg(41);
        let joints = fixed.nv();
        let mut q: Vec<f64> = (0..6 + joints).map(|_| rng.next()).collect();
        q[4] *= 0.5;
        let qd: Vec<f64> = (0..6 + joints).map(|_| 2.0 * rng.next()).collect();
        let qdd: Vec<f64> = (0..6 + joints).map(|_| 3.0 * rng.next()).collect();
        // The fixed base stands where the floating one is and moves as it
        // does: its body-frame twist `qd[..6]` and twist rate `qdd[..6]`.
        let base = floating
            .kinematic()
            .forward_kinematics(&q)
            .expect("fk")
            .transforms()[0];
        fixed.set_fixed_base_pose(base);
        let vec3 = |values: &[f64]| Vec3::new(values[0], values[1], values[2]);
        let (velocity, angular) = (vec3(&qd[0..3]), vec3(&qd[3..6]));
        let rotation = base.rotation;
        fixed.set_fixed_base_motion(BaseMotion {
            linear_velocity_m_s: rotation * velocity,
            angular_velocity_rad_s: rotation * angular,
            linear_acceleration_m_s2: rotation * (vec3(&qdd[0..3]) + angular.cross(velocity)),
            angular_acceleration_rad_s2: rotation * vec3(&qdd[3..6]),
        });
        let expected = rnea(&floating, &q, &qd, &qdd).expect("floating rnea");
        let tau = rnea(&fixed, &q[6..], &qd[6..], &qdd[6..]).expect("fixed rnea");
        let scale = expected.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
        for (a, b) in tau.iter().zip(&expected[6..]) {
            assert!((a - b).abs() <= 1.0e-9 * scale, "{tau:?}\n{expected:?}");
        }
        // ABA inverts it, and agrees with the dense path, under the motion.
        let back = aba(&fixed, &q[6..], &qd[6..], &tau).expect("aba");
        for (a, b) in back.iter().zip(&qdd[6..]) {
            assert!((a - b).abs() <= 1.0e-9 * scale, "{back:?}");
        }
        assert_matches_dense(&fixed, 43);
        // A floating base ignores a prescribed motion.
        let mut free = floating.clone();
        free.set_fixed_base_motion(fixed.fixed_base_motion());
        assert_eq!(free.fixed_base_motion(), BaseMotion::default());
    }

    #[test]
    #[allow(clippy::needless_range_loop)]
    fn armature_adds_to_each_joint_in_every_algorithm() {
        for floating in [false, true] {
            let mut model = branching_tree(floating, 5);
            let base = model.base_dof();
            let nv = model.nv();
            let mut rng = Lcg(29);
            let q: Vec<f64> = (0..nv).map(|_| 0.5 * rng.next()).collect();
            let qd: Vec<f64> = (0..nv).map(|_| rng.next()).collect();
            let qdd: Vec<f64> = (0..nv).map(|_| 3.0 * rng.next()).collect();
            let bare = crate::mass_matrix(&model, &q).expect("mass");
            let bare_tau = crate::rnea(&model, &q, &qd, &qdd).expect("rnea");
            let armature: Vec<f64> = (0..nv)
                .map(|dof| {
                    if dof < base {
                        0.0
                    } else {
                        0.01 * (1 + dof) as f64
                    }
                })
                .collect();
            for dof in base..nv {
                model
                    .set_joint_armature(dof, armature[dof])
                    .expect("armature");
            }
            // The mass matrix gains the armature on its diagonal, and only there.
            let mass = crate::mass_matrix(&model, &q).expect("mass");
            for row in 0..nv {
                for col in 0..nv {
                    let added = if row == col { armature[row] } else { 0.0 };
                    let difference = mass.get(row, col) - bare.get(row, col);
                    assert!((difference - added).abs() < 1e-12, "{row} {col}");
                }
            }
            // Inverse dynamics gains armature times acceleration, and the
            // forward algorithms invert it.
            let tau = crate::rnea(&model, &q, &qd, &qdd).expect("rnea");
            for dof in 0..nv {
                let added = armature[dof] * qdd[dof];
                assert!((tau[dof] - bare_tau[dof] - added).abs() < 1e-9, "{dof}");
            }
            let back = aba(&model, &q, &qd, &tau).expect("aba");
            for (a, b) in back.iter().zip(&qdd) {
                assert!((a - b).abs() < 1e-8, "{back:?} {qdd:?}");
            }
            assert_matches_dense(&model, 31);
        }
        let mut model = branching_tree(true, 5);
        assert!(model.set_joint_armature(0, 0.1).is_err());
        assert!(model.set_joint_armature(model.nv(), 0.1).is_err());
        assert!(model.set_joint_armature(6, -0.1).is_err());
        assert_eq!(model.joint_armature(6), 0.0);
    }

    #[test]
    fn aba_rejects_wrong_lengths() {
        let model = branching_tree(false, 3);
        assert!(matches!(
            aba(&model, &[0.0], &[0.0], &[0.0]),
            Err(DynamicsError::DimensionMismatch { .. })
        ));
    }
}
