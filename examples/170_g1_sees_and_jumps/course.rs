//! Platforms in a row over water, different for every seed: gaps to step
//! over and gaps to jump, up and down, and platforms that are no use.

use g1_parkour::stage::Look;
use g1_stepping_stones::field::Stone;
use rne_core::DeterministicRng;
use rne_math::Vec3;

/// Height of the first deck over the water.
pub(crate) const DECK_M: f64 = 0.8;
pub(crate) const START_X_M: f64 = -1.2;
/// The last deck begins once the course is this long.
const LONG_M: f64 = 4.6;
/// Gaps to jump and to step over, and how high they go. A jump goes from the
/// middles of the feet to the middles of the feet, some 30 cm more than this.
const JUMP_M: [f64; 2] = [0.30, 0.52];
const JUMP_UP_M: [f64; 2] = [-0.25, 0.17];
const STEP_M: [f64; 2] = [0.05, 0.10];
const STEP_UP_M: [f64; 2] = [-0.07, 0.07];
/// Heights of the platforms over the water.
const HEIGHTS_M: [f64; 2] = [0.55, 1.05];

/// The platforms and decks of one seed.
#[derive(Clone, Debug)]
pub(crate) struct Course {
    pub(crate) blocks: Vec<Stone>,
    pub(crate) goal_x_m: f64,
    /// Gaps that are too wide or too high to step over.
    pub(crate) jumps: usize,
}

fn block(name: String, x: [f64; 2], z: f64, top: f64, [high, wide]: [f64; 2], look: Look) -> Stone {
    Stone {
        name,
        top: Vec3::new(0.5 * (x[0] + x[1]), top, z),
        size: Vec3::new(x[1] - x[0], high, wide),
        yaw_rad: 0.0,
        lean_rad: [0.0; 2],
        look,
    }
}

impl Course {
    pub(crate) fn new(seed: u64) -> Self {
        let mut dice = DeterministicRng::new(seed);
        let mut between = |range: [f64; 2]| dice.uniform_f64(range[0], range[1]);
        let mut blocks = vec![block(
            "start_deck".into(),
            [START_X_M - 0.6, 0.0],
            0.0,
            DECK_M,
            [DECK_M, 1.7],
            Look::Deck,
        )];
        let (mut x, mut top, mut lane) = (0.0, DECK_M, 0.0_f64);
        let mut jumps = 0;
        for row in 0.. {
            // The first two gaps are one of each kind.
            let far = match row {
                0 => true,
                1 => false,
                _ => between([0.0, 1.0]) < 0.6,
            };
            let (gap, up) = if far {
                (JUMP_M, JUMP_UP_M)
            } else {
                (STEP_M, STEP_UP_M)
            };
            let (gap, up) = (between(gap), between(up));
            jumps += usize::from(far);
            x += gap;
            let last = x > LONG_M;
            // At a limit it goes the other way.
            top = if (HEIGHTS_M[0]..HEIGHTS_M[1]).contains(&(top + up)) {
                top + up
            } else {
                top - 0.5 * up
            };
            if last {
                blocks.push(block(
                    "goal_deck".into(),
                    [x, x + 1.4],
                    0.0,
                    top,
                    [top, 1.7],
                    Look::Deck,
                ));
                return Self {
                    blocks,
                    goal_x_m: x + 0.6,
                    jumps,
                };
            }
            let ends = [x, x + between([0.45, 0.85])];
            lane = (lane + between([-0.12, 0.12])).clamp(-0.3, 0.3);
            let look = if far { Look::Island } else { Look::Post };
            let alone = between([0.0, 1.0]) < 0.4;
            let wide = if alone { 0.95 } else { 0.56 };
            blocks.push(block(
                format!("platform_{row}"),
                ends,
                lane,
                top,
                [top, wide],
                look,
            ));
            if !alone {
                // Beside it one that leans, where there is more room.
                let side = if lane > 0.0 { -1.0 } else { 1.0 };
                let mut other = block(
                    format!("leaning_{row}"),
                    ends,
                    lane + side * (0.5 * wide + 0.10 + 0.22),
                    top + between([-0.05, 0.02]),
                    [top - 0.1, 0.44],
                    Look::Gate,
                );
                let lean = between([0.18, 0.32]);
                other.lean_rad = [side * lean, between([-0.15, 0.15])];
                blocks.push(other);
            }
            x = ends[1];
        }
        unreachable!("the rows end with the goal deck")
    }
}
