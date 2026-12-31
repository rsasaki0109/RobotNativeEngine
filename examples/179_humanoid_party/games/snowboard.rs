//! Snowboard: down a slope through gates, for coins and round the trees, then
//! over two jumps, and over the second one with a flip for those who dare.
//!
//! The player says where to head and whether to flip. The balance on the
//! board is the skill's.

use crate::look::{self, Scenery};
use crate::play::{channel, Event, Outcome, Rules, Series, Spec};
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_snowboard::course::Course;
use g1_snowboard::ride::{PLAYER_HEADS_RAD, PLAYER_M};
use g1_snowboard::rider::{Guide, Rider};
use rne_core::DeterministicRng;
use rne_math::Vec3;

/// Constraint iterations of the physics: few, so that a phone keeps up.
const ITERATIONS: usize = 2;
const FINISH_M: f64 = 320.0;
const GATES: usize = 4;
/// The least that the middle of a gate is beside that of the slope: more than half
/// of its width, so that nobody gets through without a turn.
const NEAR_M: f64 = 1.25;
const GATE_WIDE_M: f64 = 2.4;
/// How near the board or the body must come to take a coin, and to hit a tree.
const TAKES_M: f64 = 0.8;
const HITS_M: f64 = 0.45;
const TREES: usize = 6;
/// Gates, trees and coins that it sees ahead.
const SEEN: usize = 2;
/// What is not there is seen this far ahead.
const FAR_M: f64 = 60.0;
const LIMIT_S: f64 = 60.0;

struct Snowboard {
    course: Course,
    rider: Rider,
    gates: Vec<(f64, f64)>,
    coins: Vec<(f64, f64)>,
    taken: Vec<bool>,
    trees: Vec<(f64, f64)>,
    passed: usize,
    points: f64,
    furthest_m: f64,
    /// Lips that it has left, and what the last jump was so far: how high,
    /// how far around.
    jumps: usize,
    flying: bool,
    air_s: f64,
    turned_rad: f64,
    trunk: Option<Vec3>,
    t: f64,
    crashed: Option<&'static str>,
    arrived: bool,
    events: Vec<Event>,
}

/// Lays out gates from side to side, coins between them, and trees beside.
pub fn layout(seed: u64) -> Box<dyn Rules> {
    let mut dice = DeterministicRng::new(seed ^ 0x5e0);
    let course = Course::whole();
    let mut gates = Vec::new();
    let mut side = if dice.uniform_usize(2) == 0 {
        1.0
    } else {
        -1.0
    };
    for k in 0..GATES {
        let x = 22.0 + 19.0 * k as f64 + dice.uniform_f64(-1.0, 1.0);
        gates.push((x, side * dice.uniform_f64(NEAR_M, NEAR_M + 0.3)));
        side = -side;
    }
    // Three coins on the way to each gate, a little beside it.
    let mut coins = Vec::new();
    let mut before = (8.0, 0.0);
    for gate in &gates {
        let bulge = dice.uniform_f64(-0.5, 0.5);
        for u in [0.35, 0.55, 0.75] {
            let x = before.0 + (gate.0 - before.0) * u;
            let z = before.1 + (gate.1 - before.1) * u + bulge * 4.0 * u * (1.0 - u);
            coins.push((x, z));
        }
        before = *gate;
    }
    // Trees where nobody has to go, but may come.
    let trees = (0..TREES)
        .map(|k| {
            let gate = gates[k % GATES];
            let aside = if gate.1 > 0.0 { -1.0 } else { 1.0 };
            let away = dice.uniform_f64(4.5, 6.0);
            (gate.0 + dice.uniform_f64(-3.0, 3.0), gate.1 + aside * away)
        })
        .collect();
    let mut rider = Rider::new(&course, ITERATIONS);
    rider.guide = Guide::Player {
        steer: 0.0,
        flip: false,
    };
    Box::new(Snowboard {
        course,
        rider,
        gates,
        taken: vec![false; coins.len()],
        coins,
        trees,
        passed: 0,
        points: 0.0,
        furthest_m: 0.0,
        jumps: 0,
        flying: false,
        air_s: 0.0,
        turned_rad: 0.0,
        trunk: None,
        t: 0.0,
        crashed: None,
        arrived: false,
        events: Vec::new(),
    })
}

impl Snowboard {
    fn cheer(&mut self, text: impl Into<String>, points: f64) {
        self.points += points;
        self.events.push(Event {
            at_s: self.t,
            text: text.into(),
            points,
        });
    }

    /// Of a list, the next ones ahead: how far ahead and how far aside.
    fn ahead(places: &[(f64, f64)], at: Vec3, count: usize) -> Vec<f64> {
        let mut near: Vec<&(f64, f64)> = places.iter().filter(|place| place.0 > at.x).collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut seen: Vec<f64> = near
            .iter()
            .take(count)
            .flat_map(|place| [(place.0 - at.x).min(FAR_M), place.1 - at.z])
            .collect();
        while seen.len() < 2 * count {
            seen.extend([FAR_M, 0.0]);
        }
        seen
    }

    /// Follows a jump from the lip until it rides on.
    fn watch_jump(&mut self, state: &State, x: f64) {
        let torso = self.rider.plant.bodies[0].link_index("torso_link");
        let trunk = state.motions[torso].world_transform.rotation * Vec3::Z;
        let before = self.trunk.replace(trunk).unwrap_or(trunk);
        // It begins to swing before the lip.
        let next = self.course.to_lip(x);
        let near = next.is_some_and(|(_, left_m)| left_m < 6.0);
        if self.flying || near {
            self.turned_rad += (before.x * trunk.y - before.y * trunk.x)
                .atan2(before.x * trunk.x + before.y * trunk.y);
        }
        let past = self.course.lips_m.iter().filter(|lip| **lip < x).count();
        if past > self.jumps {
            self.jumps = past;
            self.flying = true;
            self.air_s = 0.0;
        }
        if !self.flying {
            return;
        }
        let lip = self.course.lips_m[self.jumps - 1];
        if !self.rider.on_snow() {
            self.air_s += 1.0 / CONTROL_HZ;
        }
        // Only what it rides away from counts.
        if x > lip + 26.0 {
            self.flying = false;
            let air = (10.0 * self.air_s).round();
            self.cheer(format!("Air {:.1} s", self.air_s), air);
            let turns = (self.turned_rad.to_degrees() / 360.0).round();
            if turns >= 1.0 {
                self.cheer("BACKFLIP!", 50.0 * turns);
            }
            self.turned_rad = 0.0;
        }
    }
}

impl Rules for Snowboard {
    fn about(&self) -> Spec {
        let mut observation = vec![
            channel("speed", "m/s", 0.0, 20.0),
            channel("heads_aside", "rad", -0.8, 0.8),
            channel("from_middle", "m", -10.0, 10.0),
            channel("lip_ahead", "m", 0.0, FAR_M),
            channel("in_air", "", 0.0, 1.0),
            channel("may_steer", "", 0.0, 1.0),
            channel("finish_ahead", "m", 0.0, FINISH_M),
        ];
        for (what, count) in [("gate", SEEN), ("coin", SEEN), ("tree", SEEN)] {
            for k in 0..count {
                observation.push(channel(format!("{what}_{k}_ahead"), "m", 0.0, FAR_M));
                observation.push(channel(format!("{what}_{k}_aside"), "m", -15.0, 15.0));
            }
        }
        Spec {
            id: "snowboard",
            title: "Snowboard",
            series: Series::Party,
            goal: "Ride down through the gates, take the coins, and fly over both jumps.",
            scoring: "10 for a gate, 2 for a coin, 10 for each second in the air, 50 for a flip \
                      and up to 30 for being quick",
            won_when: "it reaches the finish on its board",
            lost_when: "it falls or hits a tree",
            observation,
            skill: vec![
                channel("steer", "", -1.0, 1.0),
                channel("flip", "", 0.0, 1.0),
            ],
            joints: Vec::new(),
            limit_s: LIMIT_S,
        }
    }

    fn plant(&self) -> &Plant {
        &self.rider.plant
    }

    fn see(&self, _: &State) -> Vec<f64> {
        let board = self.rider.board();
        let velocity = board.velocity;
        let lip = self.course.to_lip(board.at.x);
        let mut seen = vec![
            velocity.length(),
            velocity.z.atan2(velocity.x.max(0.1)),
            board.at.z,
            lip.map_or(FAR_M, |(_, left_m)| left_m.min(FAR_M)),
            f64::from(u8::from(!self.rider.on_snow())),
            f64::from(u8::from((PLAYER_M.0..PLAYER_M.1).contains(&board.at.x))),
            (FINISH_M - board.at.x).max(0.0),
        ];
        let left: Vec<(f64, f64)> = self
            .coins
            .iter()
            .zip(&self.taken)
            .filter(|(_, taken)| !**taken)
            .map(|(coin, _)| *coin)
            .collect();
        for places in [&self.gates, &left, &self.trees] {
            seen.extend(Self::ahead(places, board.at, SEEN));
        }
        seen
    }

    fn skill(&mut self, state: &State, numbers: &[f64]) -> Vec<f64> {
        self.rider.guide = Guide::Player {
            steer: numbers[0],
            flip: numbers[1] > 0.5,
        };
        self.rider.torques(state, &self.course)
    }

    fn go_on(&mut self, state: &State, torque_nm: Vec<f64>) {
        let before = self.rider.board().at;
        self.rider.go_on(state, &self.course, torque_nm, 0.0);
        self.t += 1.0 / CONTROL_HZ;
        let state = self.rider.plant.state(0);
        let board = self.rider.board();
        let at = board.at;
        if self.rider.fallen(&state, &board, &self.course) {
            self.rider.down = true;
            self.crashed = self.crashed.or(Some("fell"));
            return;
        }
        self.furthest_m = self.furthest_m.max(at.x.min(FINISH_M));
        while self.passed < GATES && at.x >= self.gates[self.passed].0 {
            let (x, z) = self.gates[self.passed];
            self.passed += 1;
            let u = ((x - before.x) / (at.x - before.x).max(1.0e-6)).clamp(0.0, 1.0);
            if (before.z + (at.z - before.z) * u - z).abs() < 0.5 * GATE_WIDE_M {
                self.cheer("Gate!", 10.0);
            }
        }
        let near = |place: &(f64, f64), within: f64| {
            let to = |point: Vec3| (place.0 - point.x).hypot(place.1 - point.z);
            to(at).min(to(state.com)) < within
        };
        for k in 0..self.coins.len() {
            if !self.taken[k] && near(&self.coins[k], TAKES_M) {
                self.taken[k] = true;
                self.cheer("Coin", 2.0);
            }
        }
        if self.trees.iter().any(|tree| near(tree, HITS_M)) {
            self.rider.down = true;
            self.crashed = Some("hit a tree");
            return;
        }
        self.watch_jump(&state, at.x);
        if at.x >= FINISH_M && !self.arrived {
            self.arrived = true;
            let quick = (30.0 * (1.0 - (self.t - 30.0) / 20.0)).clamp(0.0, 30.0);
            self.cheer(format!("Finish! {:.1} s", self.t), quick.round());
        }
    }

    fn score(&self) -> f64 {
        self.points
    }

    fn worth(&self) -> f64 {
        10.0 * self.furthest_m / FINISH_M + 0.1 * self.points
    }

    fn outcome(&self) -> Outcome {
        if let Some(why) = self.crashed {
            Outcome::Lost(why)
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
        let on = |(x, z): (f64, f64), up: f64| Vec3::new(x, self.course.height(x) + up, z);
        let mut still = Vec::new();
        for (k, gate) in self.gates.iter().enumerate() {
            still.push(look::gate(on(*gate, 0.0), GATE_WIDE_M, k % 2 == 0));
        }
        let trees: Vec<_> = self
            .trees
            .iter()
            .map(|tree| (on(*tree, 0.0), 2.6))
            .collect();
        still.extend(g1_snowboard::look::trees(&trees));
        let left: Vec<Vec3> = self
            .coins
            .iter()
            .zip(&self.taken)
            .filter(|(_, taken)| !**taken)
            .map(|(coin, _)| on(*coin, 0.6))
            .collect();
        let board = self.rider.board();
        let mut moving = g1_snowboard::look::deck(&board).to_vec();
        if !left.is_empty() {
            moving.push(look::coins(&left, 3.0 * self.t));
        }
        let state = self.rider.plant.state(0);
        let x = board.at.x;
        let jumps = |lip: &f64| (-14.0..34.0).contains(&(x - lip));
        // From behind through the gates, and from the side over the jumps.
        let shot = if self.course.lips_m.iter().any(jumps) {
            (Vec3::new(1.2, 0.3, 5.4), Vec3::ZERO)
        } else if x < PLAYER_M.1 {
            (Vec3::new(-4.6, 1.5, 0.6), Vec3::new(1.5, 0.0, 0.0))
        } else {
            (Vec3::new(4.3, 0.6, 2.7), Vec3::new(0.0, -0.1, 0.0))
        };
        Scenery {
            still,
            slope: Some(self.course.clone()),
            moving,
            follow: state.com + state.com_velocity * 0.21,
            shot,
            ..Scenery::default()
        }
    }
}

/// Which way to steer so as to head this far aside.
pub fn steer_to(heads_rad: f64) -> f64 {
    (heads_rad / PLAYER_HEADS_RAD).clamp(-1.0, 1.0)
}
