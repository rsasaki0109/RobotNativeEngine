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
            0.0851, 0.5524, 0.4534, 1.3177, 0.6226, 1.6870, 1.9326, 1.0407, 3.9282, 2.1094, 0.9343,
            -0.2068, 0.1588, -1.6759, 0.0895, -2.3316, 2.7313, 0.0802, 0.0971, 0.1330, 0.1829,
            -0.7306,
        ],
    ),
    (
        0.39,
        [
            0.0776, 0.5148, 0.4567, 1.1816, 0.6189, 1.6423, 1.9673, 0.9840, 3.6570, 2.1166, 0.8195,
            -0.1234, 0.1401, -1.5985, 0.1046, -2.4429, 2.7783, 0.0911, 0.0843, 0.1396, 0.3427,
            -0.3493,
        ],
    ),
    (
        0.42,
        [
            0.0770, 0.5158, 0.4532, 1.1265, 0.6180, 1.6697, 1.8915, 0.9419, 3.5476, 2.0933, 0.7919,
            -0.3463, 0.1319, -1.5818, 0.1035, -2.4781, 2.7722, 0.0938, 0.0692, 0.1438, 0.2791,
            -0.4097,
        ],
    ),
    (
        0.45,
        [
            0.0817, 0.5204, 0.4621, 1.1376, 0.6242, 1.8152, 2.1594, 0.9748, 3.5686, 2.0764, 0.9738,
            -0.4989, 0.1460, -1.6199, 0.1058, -2.4685, 2.5903, 0.0446, 0.0599, 0.1338, 0.2417,
            -0.6305,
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
