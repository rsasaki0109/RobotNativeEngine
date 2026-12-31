//! Obstacle race: gaps to jump and walls to vault on the way to the finish,
//! against the clock.

use crate::arena::{self, pair, Thing, HALF_STANCE_M};
use crate::games::stones::{beside, block, on_ground, thing};
use crate::legs::Legs;
use crate::look::Scenery;
use crate::play::{channel, is_down, Event, Outcome, Rules, Series, Spec, TICKS};
use g1_parkour::jump::JumpGoal;
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::scene::Look;
use g1_sees_and_jumps::skill::{self, FAR_M};
use g1_sees_and_jumps::wall::{Wall, HIGH_M, THICK_M};
use g1_stepping_stones::field::Stone;
use rne_core::DeterministicRng;
use rne_math::Vec3;

/// The hurdles and hands take finer steps than the other games.
const PHYSICS: arena::Physics = arena::Physics {
    steps: 4,
    iterations: 3,
};
const DECK_M: f64 = 0.8;
const WIDE_M: f64 = 1.6;
const OBSTACLES: usize = 4;
/// Obstacles that it sees ahead.
pub const SEEN: usize = 2;
const LIMIT_S: f64 = 60.0;
/// Longest step on the way.
pub const STEP_M: f64 = 0.26;
/// From the middle of the feet to where a gap may begin, and from where it
/// may end.
pub const TOES_M: f64 = 0.12;
pub const HEELS_M: f64 = 0.14;
/// How far from its middle a wall can be vaulted.
pub const VAULTS_M: [f64; 2] = [0.53, 0.63];

/// The vault that the robot knows fails now and then on thicker walls: with 18
/// cm and more, at 39 to 41 cm high, it falls.
const THICKEST_M: f64 = 0.16;

/// Something in the way.
#[derive(Clone, Copy, Debug)]
struct Obstacle {
    wall: bool,
    /// Where it begins and ends.
    x: [f64; 2],
    /// How high a wall is, or how much higher it goes on.
    high_m: f64,
    level_m: f64,
}

struct Race {
    plant: Plant,
    legs: Legs,
    blocks: Vec<Stone>,
    obstacles: Vec<Obstacle>,
    goal_x: f64,
    passed: usize,
    furthest_m: f64,
    t: f64,
    down: bool,
    arrived: bool,
    events: Vec<Event>,
}

/// Lays out a course: which obstacles in which order, and how large.
pub fn layout(seed: u64) -> Box<dyn Rules> {
    let mut dice = DeterministicRng::new(seed ^ 0x2ace);
    let mut blocks: Vec<Stone> = Vec::new();
    let mut obstacles = Vec::new();
    let mut top = DECK_M;
    let mut deck_from = -0.8;
    let mut x = dice.uniform_f64(0.9, 1.2);
    let first = dice.uniform_usize(2);
    let deck = |blocks: &mut Vec<Stone>, from: f64, to: f64, top: f64| {
        blocks.push(stone(
            format!("deck_{}", blocks.len()),
            [from, to],
            top,
            0.25,
            Look::Deck,
        ));
    };
    for k in 0..OBSTACLES {
        if (k + first).is_multiple_of(2) {
            let far = dice.uniform_f64(0.55, 0.85);
            let up = dice.uniform_f64(-0.12, 0.12);
            let gap = far - TOES_M - HEELS_M;
            deck(&mut blocks, deck_from, x, top);
            obstacles.push(Obstacle {
                wall: false,
                x: [x, x + gap],
                high_m: up,
                level_m: top,
            });
            top += up;
            x += gap;
            deck_from = x;
        } else {
            let high = dice.uniform_f64(HIGH_M[0] + 0.02, HIGH_M[1] - 0.02);
            let thick = dice.uniform_f64(THICK_M[0] + 0.02, THICKEST_M);
            blocks.push(stone(
                format!("wall_{k}"),
                [x, x + thick],
                top + high,
                high,
                Look::Gate,
            ));
            obstacles.push(Obstacle {
                wall: true,
                x: [x, x + thick],
                high_m: high,
                level_m: top,
            });
            x += thick + 0.4;
        }
        x += dice.uniform_f64(1.2, 1.6);
    }
    deck(&mut blocks, deck_from, x + 0.9, top);
    let feet = pair(0.0, DECK_M, 0.0);
    let things: Vec<Thing> = blocks.iter().map(thing).collect();
    let plant = arena::stage(&things, feet, PHYSICS);
    Box::new(Race {
        legs: Legs::new(&plant, feet),
        plant,
        blocks,
        obstacles,
        goal_x: x,
        passed: 0,
        furthest_m: 0.0,
        t: 0.0,
        down: false,
        arrived: false,
        events: Vec::new(),
    })
}

fn stone(name: String, x: [f64; 2], top: f64, thick: f64, look: Look) -> Stone {
    Stone {
        name,
        top: Vec3::new(0.5 * (x[0] + x[1]), top, 0.0),
        size: Vec3::new(x[1] - x[0], thick, WIDE_M),
        yaw_rad: 0.0,
        lean_rad: [0.0; 2],
        look,
    }
}

impl Race {
    fn middle(&self) -> Vec3 {
        (self.legs.stance[0].sole + self.legs.stance[1].sole) * 0.5
    }

    fn quick(&self) -> f64 {
        100.0 * (1.0 - self.t / LIMIT_S).max(0.0)
    }

    fn leap(&mut self, state: &State, numbers: &[f64]) {
        let at = self.middle();
        if numbers[1] > 0.5 {
            let far = FAR_M[0] + (FAR_M[1] - FAR_M[0]) * numbers[2];
            let to = on_ground(&self.blocks, at.x + far, 0.0, at.y).sole;
            let goal = JumpGoal {
                to: pair(to.x, to.y, 0.0),
                clear_x_m: None,
                style: skill::style(far, (to.y - at.y).clamp(-0.3, 0.2)),
            };
            self.legs.jump(&self.plant, state, goal);
        } else if numbers[3] > 0.5 {
            let ahead = |wall: &&Obstacle| {
                let middle = 0.5 * (wall.x[0] + wall.x[1]);
                wall.wall && (0.45..0.75).contains(&(middle - at.x))
            };
            if let Some(wall) = self.obstacles.iter().find(ahead) {
                let wall = Wall {
                    near_x_m: wall.x[0],
                    far_x_m: wall.x[1],
                    top_m: wall.level_m + wall.high_m,
                    from: self.legs.stance,
                };
                self.legs.vault(&self.plant, state, wall.goal());
            }
        }
    }
}

impl Rules for Race {
    fn about(&self) -> Spec {
        let mut observation = vec![
            channel("goal_ahead", "m", 0.0, 10.0),
            channel("may_step", "", 0.0, 1.0),
            channel("may_leap", "", 0.0, 1.0),
            channel("feet_apart_ahead", "m", -0.5, 0.5),
        ];
        for k in 0..SEEN {
            for (what, unit, low, high) in [
                ("is_wall", "", 0.0, 1.0),
                ("ahead", "m", 0.0, 3.0),
                ("long", "m", 0.0, 1.0),
                ("up", "m", -0.2, 0.5),
            ] {
                observation.push(channel(format!("next_{k}_{what}"), unit, low, high));
            }
        }
        Spec {
            id: "race",
            title: "Obstacle Race",
            series: Series::Party,
            goal: "Jump the gaps, vault the walls, and be quick to the finish.",
            scoring: "25 points for each obstacle, and up to 100 for being quick",
            won_when: "it stands at the finish",
            lost_when: "it falls",
            observation,
            skill: vec![
                channel("step_ahead", "m", 0.0, STEP_M),
                channel("jump", "", 0.0, 1.0),
                channel("jump_far", "", 0.0, 1.0),
                channel("vault", "", 0.0, 1.0),
            ],
            joints: Vec::new(),
            limit_s: LIMIT_S,
        }
    }

    fn plant(&self) -> &Plant {
        &self.plant
    }

    fn see(&self, _: &State) -> Vec<f64> {
        let at = self.middle();
        let foot = self.legs.next_foot();
        let stance = &self.legs.stance;
        let ahead = stance[0].sole.x.max(stance[1].sole.x);
        let mut seen = vec![
            self.goal_x - at.x,
            f64::from(u8::from(self.legs.step_is_due(TICKS))),
            f64::from(u8::from(self.legs.at_rest())),
            stance[1 - foot].sole.x - stance[foot].sole.x,
        ];
        let next = self.obstacles.iter().filter(|other| other.x[1] > ahead);
        let next: Vec<&Obstacle> = next.take(SEEN).collect();
        for k in 0..SEEN {
            match next.get(k) {
                Some(other) => seen.extend([
                    f64::from(u8::from(other.wall)),
                    other.x[0] - ahead,
                    other.x[1] - other.x[0],
                    other.high_m,
                ]),
                None => seen.extend([0.0, 9.0, 0.0, 0.0]),
            }
        }
        seen
    }

    fn skill(&mut self, state: &State, numbers: &[f64]) -> Vec<f64> {
        if self.legs.at_rest() && (numbers[1] > 0.5 || numbers[3] > 0.5) {
            self.leap(state, numbers);
        } else if self.legs.may_step() {
            let foot = self.legs.next_foot();
            let stand = self.legs.stance[1 - foot];
            let behind = stand.sole.x - self.legs.stance[foot].sole.x;
            let ahead = numbers[0];
            // With nothing asked, the foot behind comes up beside the other.
            if ahead > 0.02 || behind > 0.02 {
                let side = |foot: usize| {
                    if foot == 0 {
                        -HALF_STANCE_M
                    } else {
                        HALF_STANCE_M
                    }
                };
                let on = |x: f64, foot: usize, or: f64| on_ground(&self.blocks, x, side(foot), or);
                let to = on(stand.sole.x + ahead, foot, stand.sole.y);
                let next = on(beside(to, foot, 0.0).0, 1 - foot, to.sole.y);
                self.legs.step(&self.plant, state, to, &[next]);
            }
        }
        self.legs.control(&self.plant, state, Vec::new())
    }

    fn go_on(&mut self, state: &State, torque_nm: Vec<f64>) {
        arena::tick(&mut self.plant, torque_nm, PHYSICS);
        self.t += 1.0 / CONTROL_HZ;
        let level = self
            .obstacles
            .iter()
            .filter(|other| other.x[0] < state.com.x)
            .map(|other| other.level_m + if other.wall { 0.0 } else { other.high_m })
            .next_back()
            .unwrap_or(DECK_M);
        if is_down(state, level - 0.15) {
            if !self.down {
                self.down = true;
                self.legs.lie();
            }
            return;
        }
        self.furthest_m = self.furthest_m.max(state.com.x.min(self.goal_x));
        let behind = self.middle().x;
        if !self.legs.leaps()
            && self.passed < OBSTACLES
            && behind > self.obstacles[self.passed].x[1]
        {
            let text = if self.obstacles[self.passed].wall {
                "Vault!"
            } else {
                "Jump!"
            };
            self.passed += 1;
            self.events.push(Event {
                at_s: self.t,
                text: text.into(),
                points: 25.0,
            });
        }
        if behind > self.goal_x - 0.15 && self.legs.at_rest() && !self.arrived {
            self.arrived = true;
            self.events.push(Event {
                at_s: self.t,
                text: format!("Finish! {:.1} s", self.t),
                points: self.quick(),
            });
        }
    }

    fn score(&self) -> f64 {
        25.0 * self.passed as f64 + if self.arrived { self.quick() } else { 0.0 }
    }

    fn worth(&self) -> f64 {
        self.score() / 25.0 + self.furthest_m
    }

    fn outcome(&self) -> Outcome {
        if self.down {
            Outcome::Lost("fell")
        } else if self.arrived {
            Outcome::Won
        } else {
            Outcome::Playing
        }
    }

    fn events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.events)
    }

    fn scenery(&self) -> Scenery {
        let state = self.plant.state(0);
        Scenery {
            blocks: self.blocks.iter().map(block).collect(),
            moving: Vec::new(),
            follow: Vec3::new(state.com.x, DECK_M + 0.55, 0.0),
            shot: (Vec3::new(0.7, 0.85, 2.7), Vec3::new(0.25, 0.0, 0.0)),
            ..Scenery::default()
        }
    }
}
