//! How to jump any gap: each number of a [`Style`] as a plane over how far
//! and how high the jump goes.

use g1_parkour::jump::Style;
use g1_parkour::vault::VaultStyle;

/// Jumps the robot can make: how far, from feet to feet, and how high.
pub const FAR_M: [f64; 2] = [0.45, 0.92];
pub const UP_M: [f64; 2] = [-0.30, 0.20];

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
pub fn style(far_m: f64, up_m: f64) -> Style {
    let (far, up) = ((far_m - 0.65) / 0.20, up_m / 0.20);
    Style::from_array(PLANES.map(|[middle, further, higher]| middle + further * far + higher * up))
}

/// How to vault walls of these heights, found one after the other with
/// `--search` of example 171.
const VAULTS: [(f64, [f64; VaultStyle::COUNT]); 1] = [(
    0.42,
    [
        0.080, 0.526, 0.457, 1.112, 0.616, 1.651, 1.864, 0.945, 3.835, 2.139, 0.775, -0.304, 0.165,
        -1.601, 0.105, -2.445, 2.779, 0.083, 0.07, 0.143, 0.2, -0.477,
    ],
)];

/// How to vault a wall `high_m` over the floor: between the two next to it.
pub fn vault_style(high_m: f64) -> VaultStyle {
    let above = VAULTS.partition_point(|(height, _)| *height < high_m);
    let (low, high) = (
        &VAULTS[above.saturating_sub(1)],
        &VAULTS[above.min(VAULTS.len() - 1)],
    );
    let share = if high.0 > low.0 {
        (high_m - low.0) / (high.0 - low.0)
    } else {
        0.0
    };
    VaultStyle::from_array(std::array::from_fn(|k| {
        low.1[k] + (high.1[k] - low.1[k]) * share
    }))
}
