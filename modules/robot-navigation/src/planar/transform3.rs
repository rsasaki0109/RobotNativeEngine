//! Rigid transforms with scale, as used by the transform tree.
//!
//! Ported from `rne_math::Transform3` (ADR 037) so `robot_navigation` needs no
//! RNE crate.

use glam::{DMat4 as Mat4, DQuat as Quat, DVec3 as Vec3};
use serde::{Deserialize, Serialize};

/// Local transform with translation, rotation, and scale.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Transform3 {
    /// Translation in meters.
    pub translation: Vec3,
    /// Rotation as a unit quaternion.
    pub rotation: Quat,
    /// Non-uniform scale.
    pub scale: Vec3,
}

impl Transform3 {
    /// Identity transform.
    pub const IDENTITY: Self = Self {
        translation: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        scale: Vec3::ONE,
    };

    /// Creates a transform from translation and rotation.
    pub fn from_translation_rotation(translation: Vec3, rotation: Quat) -> Self {
        Self {
            translation,
            rotation,
            scale: Vec3::ONE,
        }
    }

    /// Converts the transform to a 4x4 matrix.
    pub fn to_matrix(&self) -> Mat4 {
        Mat4::from_scale_rotation_translation(self.scale, self.rotation, self.translation)
    }

    /// Composes this transform with another (`self * rhs`).
    pub fn mul_transform(&self, rhs: &Self) -> Self {
        Self {
            translation: self.translation + self.rotation * (self.scale * rhs.translation),
            rotation: self.rotation * rhs.rotation,
            scale: self.scale * rhs.scale,
        }
    }

    /// Returns the inverse transform.
    pub fn inverse(&self) -> Self {
        let inv_rotation = self.rotation.conjugate();
        let inv_scale = Vec3::new(1.0 / self.scale.x, 1.0 / self.scale.y, 1.0 / self.scale.z);
        let inv_translation = inv_rotation * (-(inv_scale * self.translation));

        Self {
            translation: inv_translation,
            rotation: inv_rotation,
            scale: inv_scale,
        }
    }

    /// Transforms a point by this transform.
    pub fn transform_point(&self, point: Vec3) -> Vec3 {
        self.translation + self.rotation * (self.scale * point)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inverse_undoes_the_transform() {
        // Exact for uniform scale; with non-uniform scale and a rotation a
        // TRS transform has no exact TRS inverse (as in `rne_math`).
        let t = Transform3 {
            translation: Vec3::new(1.0, -2.0, 0.5),
            rotation: Quat::from_rotation_z(0.7),
            scale: Vec3::splat(2.0),
        };
        let p = Vec3::new(0.3, 0.4, -1.0);
        let back = t.inverse().transform_point(t.transform_point(p));
        assert!(back.abs_diff_eq(p, 1e-12));
        assert!(t
            .to_matrix()
            .transform_point3(p)
            .abs_diff_eq(t.transform_point(p), 1e-12));
    }
}
