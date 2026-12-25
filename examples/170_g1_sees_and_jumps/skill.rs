//! How to jump any gap: each number of a [`Style`] as a plane over how far
//! and how high the jump goes.

use g1_parkour::jump::Style;

/// Jumps the robot can make: how far, from feet to feet, and how high.
pub(crate) const FAR_M: [f64; 2] = [0.45, 0.92];
pub(crate) const UP_M: [f64; 2] = [-0.30, 0.20];

/// For each number of a [`Style`], its value for a level jump of 65 cm, and
/// its change for 20 cm further and for 20 cm higher. These are the planes
/// through the three jumps of example 167, each of which a search had found,
/// with half their slope over the distance, in which those three differ
/// little.
const PLANES: [[f64; 3]; Style::COUNT] = [
    [0.466, -0.020, -0.012],
    [0.592, -0.004, 0.013],
    [0.738, 0.115, -0.025],
    [-0.192, 0.061, -0.042],
    [3.310, 0.379, -0.168],
    [-1.315, -0.172, 0.047],
    [1.702, -0.099, -0.046],
    [0.399, 0.001, -0.001],
    [0.004, 0.000, 0.038],
    [0.124, 0.005, 0.001],
    [-2.360, -0.008, 0.022],
    [-0.342, -0.998, -0.256],
    [1.267, 0.048, 0.164],
    [0.471, -0.033, -0.006],
    [0.417, 0.107, -0.022],
];

/// How to jump `far_m` on and `up_m` up.
pub(crate) fn style(far_m: f64, up_m: f64) -> Style {
    let (far, up) = ((far_m - 0.65) / 0.20, up_m / 0.20);
    Style::from_array(PLANES.map(|[middle, further, higher]| middle + further * far + higher * up))
}
