//! Whole-body control of simulated legged robots: the G1 walking over
//! footholds and jumping between them, and the Go2 trotting.
//!
//! Everything a robot does here comes out of joint torques, solved at 500 Hz
//! by [`rne_wbc::WholeBodyController`] and held to the motors' limits.

mod catch;
pub mod estimate;
pub mod felt;
pub mod jump;
pub mod plant;
pub mod senses;
pub mod stage;
pub mod trot;
pub mod vault;
pub mod walk;
