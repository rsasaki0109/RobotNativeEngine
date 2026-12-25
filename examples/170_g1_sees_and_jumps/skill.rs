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
const VAULTS: [(f64, [f64; VaultStyle::COUNT]); 4] = [
    (
        0.36,
        [
            0.0855, 0.5565, 0.4539, 1.3169, 0.6233, 1.6648, 1.9279, 1.0308, 3.9174, 2.1073, 0.9072,
            -0.4358, 0.1636, -1.6682, 0.0876, -2.3475, 2.7394, 0.0770, 0.0990, 0.1358, 0.1794,
            -0.7148,
        ],
    ),
    (
        0.39,
        [
            0.0780, 0.5189, 0.4572, 1.1808, 0.6196, 1.6201, 1.9626, 0.9741, 3.6462, 2.1145, 0.7924,
            -0.3524, 0.1449, -1.5908, 0.1027, -2.4588, 2.7864, 0.0879, 0.0862, 0.1424, 0.3392,
            -0.3335,
        ],
    ),
    (
        0.42,
        [
            0.0774, 0.5199, 0.4537, 1.1257, 0.6187, 1.6475, 1.8868, 0.9320, 3.5368, 2.0912, 0.7648,
            -0.5753, 0.1367, -1.5741, 0.1016, -2.4940, 2.7803, 0.0906, 0.0711, 0.1466, 0.2756,
            -0.3939,
        ],
    ),
    (
        0.45,
        [
            0.0821, 0.5245, 0.4626, 1.1368, 0.6249, 1.7930, 2.1547, 0.9649, 3.5578, 2.0743, 0.9467,
            -0.7279, 0.1508, -1.6122, 0.1039, -2.4844, 2.5984, 0.0414, 0.0618, 0.1366, 0.2382,
            -0.6147,
        ],
    ),
];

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
