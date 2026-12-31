//! Humanoid Party: small games for the Unitree G1 in simulation, to play, to
//! learn, and to watch.
//!
//! [`play`] is what a game is to whoever plays it, [`games`] the games, and
//! [`players`] some who play: hand-made ones, and one that plans in any model
//! of the world.

pub mod arena;
#[cfg(feature = "film")]
pub mod film;
pub mod games;
pub mod legs;
pub mod look;
pub mod play;
pub mod players;
pub mod serve;
