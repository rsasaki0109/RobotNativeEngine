//! The course: blocks over water, and the moves that cross them.

use g1_parkour::jump::Style;
use g1_parkour::stage::{objects_toml, Block, Look};
use g1_parkour::vault::VaultStyle;
use g1_parkour::walk::Foothold;
use rne_math::Vec3;

/// Height of the start deck over the water.
pub(crate) const DECK_M: f64 = 0.8;
/// Half the distance between the feet, standing. +z is the robot's right.
const HALF_STANCE_M: f64 = 0.1185;

/// How each of the three jumps is made, found with `--search 1`, `2` and `3`.
const STYLES: [[f64; Style::COUNT]; 3] = [
    [
        0.443, 0.587, 0.875, -0.120, 3.758, -1.519, 1.585, 0.400, 0.005, 0.130, -2.370, -1.523,
        1.324, 0.432, 0.543,
    ],
    [
        0.456, 0.604, 0.714, -0.231, 3.152, -1.270, 1.663, 0.398, 0.039, 0.125, -2.340, -0.555,
        1.414, 0.466, 0.395,
    ],
    [
        0.476, 0.570, 0.820, -0.106, 3.707, -1.451, 1.733, 0.400, -0.053, 0.124, -2.397, -0.341,
        1.040, 0.468, 0.491,
    ],
];

/// How the vault is made, found with `--search 4`.
const VAULT: [f64; VaultStyle::COUNT] = [
    0.080, 0.526, 0.457, 1.112, 0.616, 1.651, 1.864, 0.945, 3.835, 2.139, 0.775, -0.304, 0.165,
    -1.601, 0.105, -2.445, 2.779, 0.083, 0.07, 0.143, 0.2, -0.477,
];

/// One foot put somewhere.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pace {
    /// 0 is the left foot, 1 the right.
    pub(crate) foot: usize,
    pub(crate) to: Foothold,
}

#[derive(Clone, Debug)]
pub(crate) enum Move {
    Walk {
        name: &'static str,
        paces: Vec<Pace>,
    },
    Jump {
        name: &'static str,
        to: [Foothold; 2],
        style: Style,
    },
    /// Over a block, by the hands.
    Vault {
        name: &'static str,
        hands: [Vec3; 2],
        to: [Foothold; 2],
        clear_x_m: f64,
        style: VaultStyle,
    },
    /// Put the right hand on the button.
    Press { button: Vec3 },
}

pub(crate) struct Course {
    pub(crate) blocks: Vec<Block>,
    pub(crate) start: [Foothold; 2],
    pub(crate) moves: Vec<Move>,
}

fn at(x: f64, y: f64, z: f64) -> Foothold {
    Foothold {
        sole: Vec3::new(x, y, z),
        yaw: 0.0,
    }
}

/// Both feet side by side.
pub(crate) fn pair(x: f64, y: f64) -> [Foothold; 2] {
    [at(x, y, -HALF_STANCE_M), at(x, y, HALF_STANCE_M)]
}

/// Six uneven posts for one foot each, and the paces over them and onto the
/// deck behind, feet together at its far edge.
fn posts() -> (Vec<Block>, Vec<Pace>) {
    let (mut blocks, mut paces) = (Vec::new(), Vec::new());
    for (k, rise) in [0.0, 0.04, 0.08, 0.12, 0.08, 0.03].into_iter().enumerate() {
        let foot = k % 2;
        let x = 0.42 + 0.30 * k as f64;
        let z = if foot == 0 { -0.13 } else { 0.13 };
        let top = DECK_M + rise;
        let ends = [x - 0.14, x + 0.14];
        blocks.push(Block::new(
            format!("post_{k}"),
            Look::Post,
            ends,
            z,
            top,
            [top, 0.20],
        ));
        paces.push(Pace {
            foot,
            to: at(x, top, z),
        });
    }
    for (foot, x) in [(0, 2.22), (1, 2.50), (0, 2.72), (1, 2.72)] {
        paces.push(Pace {
            foot,
            to: pair(x, DECK_M)[foot],
        });
    }
    (blocks, paces)
}

impl Course {
    pub(crate) fn build() -> Self {
        let mut blocks = Vec::new();
        let mut moves = Vec::new();
        let start = pair(0.0, DECK_M);
        blocks.push(Block::new(
            "start_deck",
            Look::Deck,
            [-0.9, 0.24],
            0.0,
            DECK_M,
            [0.16, 1.6],
        ));

        let (posts, paces) = posts();
        blocks.extend(posts);
        moves.push(Move::Walk {
            name: "stepping posts",
            paces,
        });
        blocks.push(Block::new(
            "second_deck",
            Look::Deck,
            [2.06, 2.84],
            0.0,
            DECK_M,
            [0.16, 1.3],
        ));

        // Three jumps: across, up, and down.
        let (upper, lower) = (DECK_M + 0.18, DECK_M - 0.12);
        blocks.push(Block::new(
            "island",
            Look::Island,
            [3.30, 3.73],
            0.0,
            DECK_M,
            [DECK_M, 0.9],
        ));
        blocks.push(Block::new(
            "upper_island",
            Look::Island,
            [4.02, 4.39],
            0.0,
            upper,
            [upper, 0.9],
        ));
        blocks.push(Block::new(
            "lower_deck",
            Look::Deck,
            [4.80, 5.58],
            0.0,
            lower,
            [0.16, 1.3],
        ));
        for (jump, (name, x, y)) in [
            ("leap", 3.54, DECK_M),
            ("jump up", 4.24, upper),
            ("jump down", 4.98, lower),
        ]
        .into_iter()
        .enumerate()
        {
            moves.push(Move::Jump {
                name,
                to: pair(x, y),
                style: Style::from_array(STYLES[jump]),
            });
        }

        // A beam 22 cm wide, one foot in front of the other.
        blocks.push(Block::new(
            "beam",
            Look::Beam,
            [5.62, 7.12],
            0.0,
            lower,
            [0.12, 0.22],
        ));
        blocks.push(Block::new(
            "last_deck",
            Look::Deck,
            [7.16, 10.06],
            0.0,
            lower,
            [0.16, 1.6],
        ));
        let mut paces = Vec::new();
        let narrow = 0.062;
        for (k, (x, half)) in [
            (5.22, 0.10),
            (5.46, 0.08),
            (5.72, narrow),
            (5.98, narrow),
            (6.24, narrow),
            (6.50, narrow),
            (6.76, narrow),
            (7.02, narrow),
            (7.30, 0.09),
            (7.56, HALF_STANCE_M),
            (7.80, HALF_STANCE_M),
            (7.80, HALF_STANCE_M),
        ]
        .into_iter()
        .enumerate()
        {
            let foot = k % 2;
            let z = if foot == 0 { -half } else { half };
            paces.push(Pace {
                foot,
                to: at(x, lower, z),
            });
        }
        moves.push(Move::Walk {
            name: "beam",
            paces,
        });
        // A block to go over with the hands.
        let wall = lower + 0.42;
        blocks.push(Block::new(
            "vault_block",
            Look::Island,
            [8.30, 8.46],
            0.0,
            wall,
            [0.42, 0.9],
        ));
        moves.push(Move::Vault {
            name: "vault",
            hands: [-0.27, 0.27].map(|z| Vec3::new(8.38, wall, z)),
            to: pair(8.82, lower),
            clear_x_m: 8.46 + 0.03,
            style: VaultStyle::from_array(VAULT),
        });
        let onward = [(0, 9.04), (1, 9.24), (0, 9.40), (1, 9.40)].map(|(foot, x)| Pace {
            foot,
            to: pair(x, lower)[foot],
        });
        blocks.push(Block::new(
            "pedestal",
            Look::Pedestal,
            [9.66, 9.90],
            0.13,
            lower + 0.86,
            [0.86, 0.24],
        ));
        moves.push(Move::Walk {
            name: "to the button",
            paces: onward.to_vec(),
        });
        moves.push(Move::Press {
            button: Vec3::new(9.75, lower + 0.90, 0.13),
        });

        Self {
            blocks,
            start,
            moves,
        }
    }

    /// The scene file these blocks make.
    pub(crate) fn scene_toml(&self) -> String {
        let mut text = String::from(
            "# Written by `cargo run -p g1_parkour --example 167_g1_parkour -- --write-scene`.\n\
             [world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 167\n\n\
             # The ground is the bottom of the pool.\n[ground]\nenabled = true\n\n\
             [[robots]]\npath = \"../robots/unitree_g1_fused.rne.robot.toml\"\n",
        );
        text.push_str(&objects_toml(&self.blocks));
        text
    }
}
