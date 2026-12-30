//! The board, and how snow holds it.
//!
//! The snow gives way under the board's edges like a stiff spring. Along an
//! edge the board glides; across it the snow holds as hard as the edge is
//! tilted into it. The edges are cut in like a real board's, so that one that
//! is tilted runs in a circle.

use crate::course::Course;
use rne_math::{Quat, Vec3};

pub(crate) const LENGTH_M: f64 = 1.16;
pub(crate) const WIDTH_M: f64 = 0.25;
pub(crate) const MASS_KG: f64 = 4.0;
/// Radius of the circle that the edges are cut to.
pub(crate) const SIDECUT_M: f64 = 20.0;
/// Of the whole board, for all places where the snow holds it together.
const STIFFNESS_N_M: f64 = 4.0e4;
/// Much of it: snow gives way for good, it does not throw the board back.
const DAMPING_NS_M: f64 = 4000.0;
/// Resistance to sliding sideways, up to what the snow bears.
const SIDEWAYS_NS_M: f64 = 4000.0;
/// What a flat board has of it, as a share of the load.
const FLAT_GRIP: f64 = 0.10;
pub(crate) const GLIDE: f64 = 0.04;
const STATIONS: usize = 9;

/// Where the board is: its middle at the base, `x` to the nose, `y` up and `z`
/// to the toes.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Board {
    pub(crate) at: Vec3,
    pub(crate) turned: Quat,
    pub(crate) velocity: Vec3,
    pub(crate) spin: Vec3,
}

/// Force at the middle of the board, and moment about it.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Hold {
    pub(crate) force: Vec3,
    pub(crate) moment: Vec3,
    /// Part of it that is across the snow, and into it.
    pub(crate) load: f64,
}

pub(crate) fn hold(board: &Board, course: &Course) -> Hold {
    let mut hold = Hold::default();
    let count = (2 * STATIONS) as f64;
    for side in [-1.0, 1.0] {
        for station in 0..STATIONS {
            let along = LENGTH_M * (station as f64 / (STATIONS - 1) as f64 - 0.5);
            let arm = board.turned * Vec3::new(along, 0.0, 0.5 * side * WIDTH_M);
            let at = board.at + arm;
            let (height, normal) = (course.height(at.x), course.normal(at.x));
            let depth = (height - at.y) * normal.y;
            if depth <= 0.0 {
                continue;
            }
            let velocity = board.velocity + board.spin.cross(arm);
            let sinks = -velocity.dot(normal);
            let press = STIFFNESS_N_M * depth + DAMPING_NS_M * (depth / 0.004).min(1.0) * sinks;
            let press = press.max(0.0) / count;
            // The edge there, on the snow; the board bends to lie along it.
            let nose = board.turned * Vec3::X;
            let up = board.turned * Vec3::Y;
            let ahead = (nose - normal * nose.dot(normal)).normalize();
            let aside = ahead.cross(normal);
            let tilt = up.dot(aside).atan2(up.dot(normal)) * side;
            let bend = side * along / (SIDECUT_M * tilt.cos().max(0.3));
            let edge = (ahead + aside * bend).normalize();
            let across = edge.cross(normal);
            let grip = FLAT_GRIP + tilt.clamp(0.0, 1.2).tan();
            let slip = velocity.dot(across);
            let holds = (SIDEWAYS_NS_M / count * slip).clamp(-grip * press, grip * press);
            let glides = GLIDE * press * (velocity.dot(edge) / 0.1).tanh();
            let force = normal * press - across * holds - edge * glides;
            hold.force += force;
            hold.moment += arm.cross(force);
            hold.load += press;
        }
    }
    hold
}
