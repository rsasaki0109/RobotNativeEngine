//! Bar jump: a bar sweeps around low over the deck, faster every time, and
//! the robot jumps over it.

use crate::arena::{self, pair, Kind, Shape, Thing};
use crate::legs::Legs;
use crate::look::{self, Scenery};
use crate::play::{channel, is_down, Event, Outcome, Rules, Series, Spec};
use g1_parkour::jump::{Jump, JumpGoal, Style};
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::scene::{Block, Look};
use g1_parkour::walk::{soles, Walker, FEET};
use rne_core::DeterministicRng;
use rne_math::{Quat, Vec3};
use std::f64::consts::TAU;

const PHYSICS: arena::Physics = arena::Physics {
    steps: 2,
    iterations: 2,
};
const DECK_M: f64 = 0.8;
/// The post that the bar turns around, to the robot's left.
const POST: Vec3 = Vec3::new(0.0, DECK_M, -1.5);
const BAR_M: Vec3 = Vec3::new(0.05, 0.05, 2.5);
/// Middle of the bar over the deck.
const HIGH_M: f64 = 0.085;
/// Time of the first round and of the fastest.
const ROUND_S: [f64; 2] = [4.4, 2.5];
const ROUNDS: usize = 10;
const POINTS: f64 = 10.0;

/// A jump on the spot, found with [`judge`].
pub const HOP: [f64; Style::COUNT] = [
    0.4592, 0.5913, 0.4615, -0.0586, 1.1054, -1.2221, 1.8729, 0.5440, -0.0003, 0.1148, -2.3225,
    -0.2413, 0.9178, 0.4628, 0.6555,
];

/// How good a way to jump on the spot is, from two jumps in a row: how long
/// both soles are over the bar, how near it comes to rest to where it began,
/// and how upright.
pub fn judge(style: [f64; Style::COUNT]) -> f64 {
    let feet = pair(0.0, DECK_M, 0.0);
    let deck = Thing::block("deck", Vec3::Y * DECK_M, Vec3::new(4.0, 0.2, 4.0));
    let mut plant = arena::stage(&[deck], feet, PHYSICS);
    let walker = Walker::new(&plant.bodies[0]);
    let mut worth = 0.0;
    let mut stance = feet;
    for _ in 0..2 {
        let goal = JumpGoal {
            to: feet,
            clear_x_m: None,
            style: Style::from_array(style),
        };
        let mut jump = Jump::new(&plant.state(0), stance, goal);
        let (mut t, mut over_s, mut leans) = (0.0, 0.0, 0.0_f64);
        while !jump.done(t) {
            let state = plant.state(0);
            let body = &plant.bodies[0];
            let soles = soles(body, &state);
            let up = state.motions[walker.torso].world_transform.rotation * Vec3::Z;
            if is_down(&state, DECK_M) || t > 5.0 {
                return worth - 5.0 + t;
            }
            leans = leans.max((up.angle_between(Vec3::Y) - 0.8).max(0.0));
            if soles[0].y.min(soles[1].y) > DECK_M + HIGH_M + 0.10 {
                over_s += 1.0 / CONTROL_HZ;
            }
            let torque = jump
                .control(&walker, body, plant.touching(&FEET), &state, t)
                .0;
            arena::tick(&mut plant, torque, PHYSICS);
            t += 1.0 / CONTROL_HZ;
        }
        let state = plant.state(0);
        let now = soles(&plant.bodies[0], &state);
        let off = [0, 1].map(|k| (now[k] - feet[k].sole).length());
        let rocks = state.com_velocity.length();
        worth += 10.0 * over_s - 4.0 * (off[0] + off[1]) - leans - 2.0 * rocks - 0.5 * t;
        stance = g1_parkour::walk::standing_on(&plant.bodies[0], &state, feet);
    }
    worth
}

struct Bar {
    plant: Plant,
    legs: Legs,
    /// Angle left until the bar is at the robot, and how fast it shrinks.
    left_rad: f64,
    rate_rad_s: f64,
    /// Seconds of each round.
    rounds: Vec<f64>,
    round: usize,
    clean: usize,
    touched: bool,
    t: f64,
    down: bool,
    events: Vec<Event>,
}

/// Lays it out: each seed has its own rhythm.
pub fn layout(seed: u64) -> Box<dyn Rules> {
    let mut dice = DeterministicRng::new(seed ^ 0x0ba2);
    let rounds: Vec<f64> = (0..=ROUNDS)
        .map(|k| {
            let u = k as f64 / (ROUNDS - 1) as f64;
            let even = ROUND_S[0] + (ROUND_S[1] - ROUND_S[0]) * u.min(1.0);
            (even * dice.uniform_f64(0.92, 1.12)).max(ROUND_S[1])
        })
        .collect();
    let feet = pair(0.0, DECK_M, 0.0);
    let things = [
        Thing::block(
            "deck",
            Vec3::new(0.0, DECK_M, -0.6),
            Vec3::new(4.2, 0.2, 4.4),
        ),
        Thing {
            name: "bar".into(),
            shape: Shape::Box(BAR_M),
            at: Vec3::new(0.0, DECK_M + HIGH_M, -30.0),
            turned: Quat::IDENTITY,
            kind: Kind::Driven,
            grip: (0.3, 0.0),
        },
    ];
    let plant = arena::stage(&things, feet, PHYSICS);
    let mut bar = Bar {
        legs: Legs::new(&plant, feet),
        plant,
        left_rad: TAU * 0.9,
        rate_rad_s: TAU / rounds[0],
        rounds,
        round: 0,
        clean: 0,
        touched: false,
        t: 0.0,
        down: false,
        events: Vec::new(),
    };
    bar.lead();
    Box::new(bar)
}

impl Bar {
    fn turned(&self) -> Quat {
        Quat::from_rotation_y(self.left_rad)
    }

    fn lead(&mut self) {
        let turned = self.turned();
        let at = POST + Vec3::Y * HIGH_M + turned * Vec3::Z * (0.5 * BAR_M.z);
        arena::drive(&mut self.plant, "bar", at, turned);
    }

    /// The bar has gone by.
    fn next_round(&mut self) {
        let (text, points) = if self.touched {
            ("Touched!".to_string(), 0.0)
        } else {
            self.clean += 1;
            (format!("Clean x{}", self.clean), POINTS)
        };
        self.events.push(Event {
            at_s: self.t,
            text,
            points,
        });
        self.touched = false;
        self.round += 1;
        self.left_rad += TAU;
        self.rate_rad_s = TAU / self.rounds[self.round];
    }
}

impl Rules for Bar {
    fn about(&self) -> Spec {
        Spec {
            id: "bar",
            title: "Bar Jump",
            series: Series::Party,
            goal: "Jump over the bar that sweeps around, ten times, as it gets faster.",
            scoring: "10 points for each round without touching the bar",
            won_when: "still standing after ten rounds",
            lost_when: "it falls, or leaves the deck",
            observation: vec![
                channel("bar_time_left", "s", 0.0, 5.0),
                channel("bar_angle_left", "rad", 0.0, TAU),
                channel("bar_rate", "rad/s", 0.0, 3.0),
                channel("bar_top", "m", 0.0, 0.3),
                channel("lowest_sole", "m", 0.0, 0.5),
                channel("may_jump", "", 0.0, 1.0),
                channel("rounds_left", "", 0.0, ROUNDS as f64),
            ],
            skill: vec![channel("jump", "", 0.0, 1.0)],
            joints: Vec::new(),
            limit_s: 60.0,
        }
    }

    fn plant(&self) -> &Plant {
        &self.plant
    }

    fn see(&self, state: &State) -> Vec<f64> {
        let soles = soles(&self.plant.bodies[0], state);
        vec![
            self.left_rad / self.rate_rad_s,
            self.left_rad,
            self.rate_rad_s,
            HIGH_M + 0.5 * BAR_M.y,
            soles[0].y.min(soles[1].y) - DECK_M,
            f64::from(u8::from(self.legs.at_rest())),
            (ROUNDS - self.round) as f64,
        ]
    }

    fn skill(&mut self, state: &State, numbers: &[f64]) -> Vec<f64> {
        if numbers[0] > 0.5 && self.legs.at_rest() {
            // Back to where it began, a little at a time.
            let at = (self.legs.stance[0].sole + self.legs.stance[1].sole) * 0.5;
            let to = at - (at - Vec3::Y * at.y).clamp_length_max(0.12);
            let goal = JumpGoal {
                to: pair(to.x, DECK_M, to.z),
                clear_x_m: None,
                style: Style::from_array(HOP),
            };
            self.legs.jump(&self.plant, state, goal);
        }
        self.legs.control(&self.plant, state, Vec::new())
    }

    fn go_on(&mut self, state: &State, torque_nm: Vec<f64>) {
        let torque = [torque_nm];
        for _ in 0..PHYSICS.steps {
            self.left_rad -= self.rate_rad_s / (CONTROL_HZ * PHYSICS.steps as f64);
            self.lead();
            self.plant.step_parts(&torque, 1);
        }
        self.t += 1.0 / CONTROL_HZ;
        self.touched |= !self.plant.sim.named_body_contact_loads("bar").is_empty();
        // Past the heels.
        if self.left_rad < -0.25 {
            self.next_round();
        }
        if is_down(state, DECK_M) && !self.down {
            self.down = true;
            self.legs.lie();
        }
    }

    fn score(&self) -> f64 {
        self.clean as f64 * POINTS
    }

    fn worth(&self) -> f64 {
        self.clean as f64
    }

    fn outcome(&self) -> Outcome {
        if self.down {
            Outcome::Lost("fell")
        } else if self.round >= ROUNDS {
            Outcome::Won
        } else {
            Outcome::Playing
        }
    }

    fn events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.events)
    }

    fn scenery(&self) -> Scenery {
        let deck = Block::new("deck", Look::Deck, [-2.1, 2.1], -0.6, DECK_M, [0.2, 4.4]);
        let (bar, _) = arena::motion(&self.plant, "bar");
        Scenery {
            blocks: vec![deck],
            moving: vec![
                look::cuboid(bar.translation, bar.rotation, BAR_M, [1.0, 0.15, 0.1], 1.5),
                look::cuboid(
                    POST + Vec3::Y * 0.12,
                    Quat::IDENTITY,
                    Vec3::new(0.16, 0.24, 0.16),
                    [0.95, 0.75, 0.1],
                    0.4,
                ),
            ],
            follow: Vec3::new(0.0, DECK_M + 0.55, -0.3),
            shot: (Vec3::new(2.4, 0.9, 2.6), Vec3::ZERO),
            ..Scenery::default()
        }
    }
}
