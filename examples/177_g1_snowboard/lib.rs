//! The Unitree G1 on a snowboard: the slope, the snow under the board, and the
//! rider, who follows the course on its own or goes where a player sends it.

pub mod course;
#[cfg(feature = "film")]
pub mod film;
mod fly;
pub mod look;
mod pose;
pub mod ride;
pub mod rider;
pub mod snow;
mod tumble;
