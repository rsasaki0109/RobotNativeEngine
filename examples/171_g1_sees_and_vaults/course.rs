//! Platforms and walls in a row over water, different for every seed.

use g1_parkour::stage::Look;
use g1_stepping_stones::field::Stone;
use rne_core::DeterministicRng;
use rne_math::Vec3;

/// Height of the first deck over the water, and where the robot starts on it.
pub(crate) const DECK_M: f64 = 0.8;
pub(crate) const START_X_M: f64 = -1.2;
/// Gaps to jump and to step over, and how far up or down they go.
const JUMP_M: [f64; 2] = [0.30, 0.50];
const JUMP_UP_M: [f64; 2] = [-0.22, 0.16];
const STEP_M: [f64; 2] = [0.05, 0.10];
const STEP_UP_M: [f64; 2] = [-0.06, 0.06];
/// How high and how thick the walls are.
pub(crate) const HIGH_M: [f64; 2] = [0.36, 0.45];
pub(crate) const THICK_M: [f64; 2] = [0.12, 0.20];
/// Heights of the platforms over the water.
const HEIGHTS_M: [f64; 2] = [0.6, 1.0];

/// What comes next on a course.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Row {
    /// A gap to step over, and one to jump.
    Step,
    Jump,
    /// A wall on a platform behind a gap to step over.
    Wall,
}

/// The platforms, walls and decks of one seed.
#[derive(Clone, Debug)]
pub(crate) struct Course {
    pub(crate) blocks: Vec<Stone>,
    pub(crate) goal_x_m: f64,
    pub(crate) rows: Vec<Row>,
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
        // Two walls, two jumps and a step, in any order.
        let mut rows = vec![Row::Wall, Row::Wall, Row::Jump, Row::Jump, Row::Step];
        for k in (1..rows.len()).rev() {
            rows.swap(k, dice.uniform_usize(k + 1));
        }
        let mut between = |range: [f64; 2]| dice.uniform_f64(range[0], range[1]);
        let deck = [DECK_M, 1.7];
        let start = [START_X_M - 0.6, 0.0];
        let mut blocks = vec![block(
            "start_deck".into(),
            start,
            0.0,
            DECK_M,
            deck,
            Look::Deck,
        )];
        let (mut x, mut top, mut lane) = (0.0, DECK_M, 0.0_f64);
        for (index, row) in rows.iter().enumerate() {
            let (gap, up) = match row {
                Row::Jump => (JUMP_M, JUMP_UP_M),
                _ => (STEP_M, STEP_UP_M),
            };
            let (gap, up) = (between(gap), between(up));
            // At a limit it goes the other way.
            let inside = (HEIGHTS_M[0]..HEIGHTS_M[1]).contains(&(top + up));
            top += if inside { up } else { -0.5 * up };
            lane = (lane + between([-0.1, 0.1])).clamp(-0.25, 0.25);
            x += gap;
            let (long, look) = match row {
                Row::Step => (between([0.5, 0.8]), Look::Post),
                Row::Jump => (between([0.5, 0.9]), Look::Island),
                Row::Wall => (between([2.0, 2.3]), Look::Deck),
            };
            let name = format!("platform_{index}");
            blocks.push(block(name, [x, x + long], lane, top, [top, 1.1], look));
            if *row == Row::Wall {
                let (high, thick) = (between(HIGH_M), between(THICK_M));
                let near = x + between([0.85, 1.0]);
                let ends = [near, near + thick];
                let name = format!("wall_{index}");
                blocks.push(block(name, ends, lane, top + high, [high, 1.0], Look::Gate));
            }
            x += long;
        }
        x += between(STEP_M);
        let end = [x, x + 1.4];
        blocks.push(block(
            "goal_deck".into(),
            end,
            0.0,
            top,
            [top, 1.7],
            Look::Deck,
        ));
        Self {
            blocks,
            goal_x_m: x + 0.6,
            rows,
        }
    }

    pub(crate) fn count(&self, row: Row) -> usize {
        self.rows.iter().filter(|other| **other == row).count()
    }
}
