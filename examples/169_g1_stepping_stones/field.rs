//! A field of stones between two decks, different for every seed.

use g1_parkour::stage::Look;
use rne_core::DeterministicRng;
use rne_math::{Quat, Vec3};
use std::fmt::Write as _;

/// Height of the decks over the water.
pub(crate) const DECK_M: f64 = 0.8;
/// Where the robot starts, and where it is to go.
pub(crate) const START_X_M: f64 = -1.5;
pub(crate) const GOAL_X_M: f64 = 3.9;
/// Ends of the field.
const FIELD_M: [f64; 2] = [0.0, 3.3];

/// A box, by the middle of its top.
#[derive(Clone, Debug)]
pub(crate) struct Stone {
    pub(crate) name: String,
    pub(crate) top: Vec3,
    pub(crate) size: Vec3,
    pub(crate) yaw_rad: f64,
    /// Lean about its own x and z axes, after the turn.
    pub(crate) lean_rad: [f64; 2],
    pub(crate) look: Look,
}

impl Stone {
    pub(crate) fn rotation(&self) -> Quat {
        Quat::from_rotation_y(self.yaw_rad)
            * Quat::from_rotation_x(self.lean_rad[0])
            * Quat::from_rotation_z(self.lean_rad[1])
    }

    /// Height of its top under `(x, z)`, and how far that is from the nearest
    /// edge (negative outside).
    pub(crate) fn under(&self, x: f64, z: f64) -> (f64, f64) {
        let turn = self.rotation();
        let up = turn * Vec3::Y;
        let off = Vec3::new(x - self.top.x, 0.0, z - self.top.z);
        let y = -(off.dot(up)) / up.y;
        let local = turn.inverse() * Vec3::new(off.x, y, off.z);
        let room = (0.5 * self.size.x - local.x.abs()).min(0.5 * self.size.z - local.z.abs());
        (self.top.y + y, room)
    }

    fn corners(&self, grow_m: f64) -> [Vec3; 4] {
        let turn = Quat::from_rotation_y(self.yaw_rad);
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, z)| {
            let local = Vec3::new(
                x * (0.5 * self.size.x + grow_m),
                0.0,
                z * (0.5 * self.size.z + grow_m),
            );
            Vec3::new(self.top.x, 0.0, self.top.z) + turn * local
        })
    }

    /// Whether two stones, each grown by `gap_m / 2`, overlap seen from above.
    fn meets(&self, other: &Self, gap_m: f64) -> bool {
        let (a, b) = (self.corners(0.5 * gap_m), other.corners(0.5 * gap_m));
        let reach = |corners: &[Vec3; 4], axis: Vec3| {
            corners
                .iter()
                .map(|corner| corner.dot(axis))
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), at| {
                    (low.min(at), high.max(at))
                })
        };
        [self.yaw_rad, other.yaw_rad].into_iter().all(|yaw| {
            [Vec3::X, Vec3::Z].into_iter().all(|axis| {
                let axis = Quat::from_rotation_y(yaw) * axis;
                let (a, b) = (reach(&a, axis), reach(&b, axis));
                a.0 <= b.1 && b.0 <= a.1
            })
        })
    }
}

/// The stones and decks of one seed.
#[derive(Clone, Debug)]
pub(crate) struct Field {
    pub(crate) seed: u64,
    pub(crate) stones: Vec<Stone>,
}

impl Field {
    /// Lays stones that a walk can use from one deck to the other, and among
    /// them stones to be avoided: leaning ones, and ones too small for a foot.
    pub(crate) fn new(seed: u64) -> Self {
        // A walk may drift into its own stones; then lay another.
        let mut dice = DeterministicRng::new(seed);
        let mut stones = loop {
            if let Some(stones) = way(&mut dice) {
                break stones;
            }
        };
        // The far deck begins within a step of the last stone of the way.
        let last = stones.last().expect("a way");
        let far = last.corners(0.02).map(|corner| corner.x);
        let far = far.into_iter().fold(f64::NEG_INFINITY, f64::max);
        let way = stones.clone();
        for _ in 0..400 {
            let stone = distraction(&mut dice, stones.len());
            let clear = stone.corners(0.05).iter().all(|corner| corner.x < far);
            let clear = clear && !blocks(&stone, &way);
            if clear && stones.iter().all(|other| !stone.meets(other, 0.03)) {
                stones.push(stone);
            }
        }
        let deck = |name: &str, x: [f64; 2]| Stone {
            name: name.into(),
            top: Vec3::new(0.5 * (x[0] + x[1]), DECK_M, 0.0),
            size: Vec3::new(x[1] - x[0], DECK_M, 1.7),
            yaw_rad: 0.0,
            lean_rad: [0.0; 2],
            look: Look::Deck,
        };
        stones.push(deck("start_deck", [START_X_M - 0.6, FIELD_M[0]]));
        stones.push(deck("goal_deck", [far, GOAL_X_M + 0.6]));
        Self { seed, stones }
    }

    /// The scene file, with the robot from this repository.
    pub(crate) fn scene_toml(&self, robot: &str) -> String {
        let mut text = format!(
            "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = {}\n\n[ground]\nenabled = true\n\n\
             [[robots]]\npath = \"{robot}\"\n",
            self.seed
        );
        for stone in &self.stones {
            let middle = stone.top - stone.rotation() * (Vec3::Y * (0.5 * stone.size.y));
            let (roll, pitch, yaw) = roll_pitch_yaw(stone.rotation());
            let size = stone.size;
            let shape = format!(
                "{{ shape = \"box\", size_m = [{:.4}, {:.4}, {:.4}]",
                size.x, size.y, size.z
            );
            write!(
                text,
                "\n[[objects]]\nname = \"{}\"\ntranslation_m = [{:.4}, {:.4}, {:.4}]\n\
                 rotation_rpy_rad = [{roll:.5}, {pitch:.5}, {yaw:.5}]\n\
                 visual = {shape}, color_rgba = [0.8, 0.8, 0.8, 1.0] }}\ncollision = {shape} }}\nfriction = 1.0\n",
                stone.name, middle.x, middle.y, middle.z
            )
            .expect("write to a string");
        }
        text
    }

    /// Height of the ground a foot at `(x, z)` rests on and its distance from
    /// the edge of the stone.
    pub(crate) fn under(&self, x: f64, z: f64) -> Option<(f64, f64, &Stone)> {
        self.stones
            .iter()
            .map(|stone| {
                let (y, room) = stone.under(x, z);
                (y, room, stone)
            })
            .filter(|(_, room, _)| *room > 0.0)
            .max_by(|a, b| a.0.total_cmp(&b.0))
    }
}

impl Field {
    /// Room to the edge at `(x, z)` on the best of the stones that are about
    /// this high there.
    pub(crate) fn room(&self, x: f64, z: f64, height_m: f64) -> f64 {
        self.stones
            .iter()
            .map(|stone| stone.under(x, z))
            .filter(|(y, _)| (y - height_m).abs() < 0.03)
            .map(|(_, room)| room)
            .fold(f64::NEG_INFINITY, f64::max)
    }
}

/// Stones for the left and right foot in turn, with uneven steps between.
fn way(dice: &mut DeterministicRng) -> Option<Vec<Stone>> {
    let mut stones: Vec<Stone> = Vec::new();
    let mut foot = dice.uniform_usize(2);
    let mut x = FIELD_M[0] + 0.18;
    let mut middle = dice.uniform_f64(-0.2, 0.2);
    let mut height = DECK_M;
    while x < FIELD_M[1] - 0.17 {
        let side = if foot == 0 { -1.0 } else { 1.0 };
        height = (height + dice.uniform_f64(-0.06, 0.06)).clamp(DECK_M - 0.08, DECK_M + 0.08);
        let z = middle + side * dice.uniform_f64(0.10, 0.14);
        let size = [dice.uniform_f64(0.27, 0.33), dice.uniform_f64(0.18, 0.23)];
        let stone = Stone {
            name: format!("stone_{}", stones.len()),
            top: Vec3::new(x, height, z),
            size: Vec3::new(size[0], height, size[1]),
            yaw_rad: dice.uniform_f64(-0.3, 0.3),
            lean_rad: [0.0; 2],
            look: Look::Post,
        };
        if stones.iter().any(|other| stone.meets(other, 0.01)) {
            return None;
        }
        stones.push(stone);
        x += dice.uniform_f64(0.26, 0.35);
        middle = (middle + dice.uniform_f64(-0.04, 0.04)).clamp(-0.35, 0.35);
        foot = 1 - foot;
    }
    Some(stones)
}

/// Whether a stone stands up in the way of a foot going from one stone of the
/// `way` to its next but one.
fn blocks(stone: &Stone, way: &[Stone]) -> bool {
    /// What a foot can easily step over.
    const EASY_M: f64 = 0.05;
    way.windows(3).any(|three| {
        let (from, to) = (three[0].top, three[2].top);
        (0..=12).any(|k| {
            let at = from.lerp(to, f64::from(k) / 12.0);
            [-0.1, -0.05, 0.0, 0.05, 0.1].into_iter().any(|dx| {
                [-0.06, 0.0, 0.06].into_iter().any(|dz| {
                    let (height, room) = stone.under(at.x + dx, at.z + dz);
                    room > 0.0 && height > from.y.max(to.y) + EASY_M
                })
            })
        })
    })
}

fn distraction(dice: &mut DeterministicRng, index: usize) -> Stone {
    let x = dice.uniform_f64(FIELD_M[0] + 0.2, FIELD_M[1] - 0.2);
    let z = dice.uniform_f64(-0.75, 0.75);
    let height = DECK_M + dice.uniform_f64(-0.12, 0.12);
    let small = dice.uniform_usize(3) == 0;
    let (size, lean_rad) = if small {
        (
            [dice.uniform_f64(0.09, 0.14), dice.uniform_f64(0.09, 0.14)],
            [0.0; 2],
        )
    } else {
        let mut lean = || {
            let much = dice.uniform_f64(0.2, 0.4);
            if dice.uniform_usize(2) == 0 {
                much
            } else {
                -much
            }
        };
        let lean = [lean(), lean() * 0.5];
        (
            [dice.uniform_f64(0.22, 0.32), dice.uniform_f64(0.18, 0.26)],
            lean,
        )
    };
    Stone {
        name: format!("stone_{index}"),
        top: Vec3::new(x, height, z),
        size: Vec3::new(size[0], height, size[1]),
        yaw_rad: dice.uniform_f64(-0.5, 0.5),
        lean_rad,
        look: if small { Look::Island } else { Look::Gate },
    }
}

/// Angles with `rotation = Rz(yaw) Ry(pitch) Rx(roll)`.
fn roll_pitch_yaw(rotation: Quat) -> (f64, f64, f64) {
    let (x, y, z) = (rotation * Vec3::X, rotation * Vec3::Y, rotation * Vec3::Z);
    (
        y.z.atan2(z.z),
        (-x.z).clamp(-1.0, 1.0).asin(),
        x.y.atan2(x.x),
    )
}
