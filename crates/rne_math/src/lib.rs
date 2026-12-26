//! Spatial math and explicit units for Robot Native Engine.

#![deny(missing_docs)]

pub mod transform;
pub mod units;

pub use glam::{DMat3, DMat4, DQuat, DVec3};
pub use transform::{y_up_euler_rad, yaw_rad, Pose3, Transform3, Velocity3};
pub use units::{Hertz, Meters, Radians, Seconds};

/// Three-dimensional vector using double precision.
pub type Vec3 = DVec3;

/// Unit quaternion using double precision.
pub type Quat = DQuat;

/// Three-by-three matrix using double precision.
pub type Mat3 = DMat3;

/// Four-by-four matrix using double precision.
pub type Mat4 = DMat4;
