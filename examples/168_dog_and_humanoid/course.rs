//! Two lanes over water: posts and buttons for the humanoid, a narrow way and
//! a floor plate for the dog.

use g1_parkour::stage::{objects_toml, Block, Look};
use g1_parkour::walk::Foothold;
use rne_math::Vec3;

/// Height of the decks over the water.
pub(crate) const DECK_M: f64 = 0.8;
/// How far the gates and posts sink.
pub(crate) const SINK_M: f64 = 0.86;
/// Middle of the dog's lane; +z is the robots' right.
pub(crate) const DOG_LANE_M: f64 = 1.15;
/// Where the dog holds the plate down, and half of the plate's side.
pub(crate) const PLATE_X_M: f64 = 3.16;
pub(crate) const PLATE_HALF_M: f64 = 0.26;
const HALF_STANCE_M: f64 = 0.1185;

/// Things that move together when something is pressed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Part {
    /// The gate that the first button lowers.
    FirstGate = 0,
    /// The posts that rise while the plate is held down.
    Posts = 1,
    /// The gate that the second button lowers.
    LastGate = 2,
}

/// One foot put somewhere: 0 is the left one.
pub(crate) type Pace = (usize, Foothold);

pub(crate) struct Course {
    pub(crate) fixed: Vec<Block>,
    pub(crate) moving: Vec<(Part, Block)>,
    pub(crate) buttons: [Vec3; 2],
    /// To the first button, over the posts to the second, and to the finish.
    pub(crate) paces: [Vec<Pace>; 3],
}

pub(crate) fn foothold(foot: usize, x: f64, top: f64) -> Foothold {
    let side = if foot == 0 { -1.0 } else { 1.0 };
    Foothold {
        sole: Vec3::new(x, top, side * HALF_STANCE_M),
        yaw: 0.0,
    }
}

impl Course {
    pub(crate) fn build() -> Self {
        let deck = |name: &str, x, z: [f64; 2]| {
            let (middle, wide) = (0.5 * (z[0] + z[1]), z[1] - z[0]);
            Block::new(name, Look::Deck, x, middle, DECK_M, [0.16, wide])
        };
        let mut fixed = vec![
            deck("start_deck", [-1.3, 0.5], [-0.6, 1.65]),
            deck("humanoid_deck", [2.34, 3.62], [-0.6, 0.6]),
            deck("dog_deck", [2.68, 3.62], [0.65, 1.65]),
            deck("finish_deck", [3.66, 5.3], [-0.6, 1.65]),
        ];
        // The dog's way, over a low hump of slabs.
        for (k, rise) in [0.0, 0.05, 0.10, 0.05, 0.0].into_iter().enumerate() {
            let x = 0.5 + 0.436 * k as f64;
            fixed.push(Block::new(
                format!("slab_{k}"),
                Look::Beam,
                [x, x + 0.436],
                DOG_LANE_M,
                DECK_M + rise,
                [0.10 + rise, 0.50],
            ));
        }
        // Buttons, beside the humanoid's way.
        let buttons = [0.28, 3.28].map(|x| Vec3::new(x, DECK_M + 0.90, 0.40));
        for (k, button) in buttons.iter().enumerate() {
            fixed.push(Block::new(
                format!("pedestal_{k}"),
                Look::Pedestal,
                [button.x - 0.10, button.x + 0.10],
                button.z,
                DECK_M + 0.86,
                [0.86, 0.20],
            ));
        }
        let gate = |name: &str, x: f64| {
            Block::new(
                name,
                Look::Gate,
                [x - 0.03, x + 0.03],
                DOG_LANE_M,
                DECK_M + 0.62,
                [0.62, 0.96],
            )
        };
        let mut moving = vec![
            (Part::FirstGate, gate("first_gate", 0.44)),
            (Part::LastGate, gate("last_gate", 3.72)),
        ];
        let mut crossing = vec![
            (0, foothold(0, 0.20, DECK_M)),
            (1, foothold(1, 0.38, DECK_M)),
        ];
        for (k, rise) in [0.0, 0.04, 0.08, 0.08, 0.04, 0.0].into_iter().enumerate() {
            let foot = k % 2;
            let x = 0.67 + 0.30 * k as f64;
            let top = DECK_M + rise;
            let to = foothold(foot, x, top);
            let ends = [x - 0.14, x + 0.14];
            moving.push((
                Part::Posts,
                Block::new(
                    format!("post_{k}"),
                    Look::Post,
                    ends,
                    to.sole.z,
                    top,
                    [top, 0.20],
                ),
            ));
            crossing.push((foot, to));
        }
        let walk = |steps: &[f64]| -> Vec<Pace> {
            steps
                .iter()
                .enumerate()
                .map(|(k, x)| (k % 2, foothold(k % 2, *x, DECK_M)))
                .collect()
        };
        crossing.extend(walk(&[2.47, 2.75, 3.0, 3.0]));
        Self {
            fixed,
            moving,
            buttons,
            paces: [
                walk(&[-0.55, -0.27, 0.0, 0.0]),
                crossing,
                walk(&[3.2, 3.48, 3.76, 4.04, 4.32, 4.32]),
            ],
        }
    }

    /// Height of the dog's ground at a place. Toes are kept off the edges by
    /// counting the higher slab from a little before it.
    pub(crate) fn dog_ground(&self, x: f64, z: f64) -> f64 {
        self.fixed
            .iter()
            .filter(|block| block.look != Look::Pedestal && block.holds(x, z, -0.03))
            .map(|block| block.top.y)
            .fold(DECK_M, f64::max)
    }

    pub(crate) fn scene_toml(&self) -> String {
        let mut text = String::from(
            "# Written by `cargo run -p dog_and_humanoid --example 168_dog_and_humanoid -- --write-scene`.\n\
             [world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 168\n\n\
             # The ground is the bottom of the pool.\n[ground]\nenabled = true\n\n\
             [[robots]]\npath = \"../robots/unitree_g1_fused.rne.robot.toml\"\n\n\
             [[robots]]\npath = \"../robots/unitree_go2_fused.rne.robot.toml\"\n",
        );
        text.push_str(&objects_toml(&self.fixed));
        let moving: Vec<Block> = self.moving.iter().map(|(_, block)| block.clone()).collect();
        text.push_str(&objects_toml(&moving));
        text
    }
}
