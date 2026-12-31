//! Stepping stones: across the water on uneven stones, some of them too
//! small or too slanted, one foot after the other.

use crate::arena::{self, Kind, Shape, Thing, HALF_STANCE_M};
use crate::legs::Legs;
use crate::look::Scenery;
use crate::play::{channel, is_down, Event, Outcome, Rules, Series, Spec, TICKS};
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::scene::Block;
use g1_parkour::walk::Foothold;
use g1_stepping_stones::field::{under, Field, Stone, DECK_M, GOAL_X_M, START_X_M};
use rne_math::Vec3;

const PHYSICS: arena::Physics = arena::Physics {
    steps: 2,
    iterations: 4,
};
/// Stones that it sees ahead of the foot it stands on.
pub const SEEN: usize = 14;
/// Numbers for each: where its middle is, how high, how long and wide, and how
/// slanted.
pub const EACH: usize = 6;
/// Longest step, and furthest in and out from beside the other foot.
pub const STEP_M: f64 = 0.45;
pub const ASIDE_M: [f64; 2] = [-0.12, 0.12];
const LIMIT_S: f64 = 40.0;

struct Stones {
    plant: Plant,
    legs: Legs,
    stones: Vec<Stone>,
    t: f64,
    furthest_m: f64,
    steps: usize,
    down: bool,
    arrived: bool,
    events: Vec<Event>,
}

/// A field of stones, another for each seed.
pub fn layout(seed: u64) -> Box<dyn Rules> {
    let stones = Field::new(seed).stones;
    let things: Vec<Thing> = stones.iter().map(thing).collect();
    let feet = arena::pair(START_X_M + 1.0, DECK_M, 0.0);
    let plant = arena::stage(&things, feet, PHYSICS);
    Box::new(Stones {
        legs: Legs::new(&plant, feet),
        plant,
        stones,
        t: 0.0,
        furthest_m: START_X_M + 1.0,
        steps: 0,
        down: false,
        arrived: false,
        events: Vec::new(),
    })
}

/// A stone as a thing on the stage.
pub fn thing(stone: &Stone) -> Thing {
    let turned = stone.rotation();
    Thing {
        name: stone.name.clone(),
        shape: Shape::Box(stone.size),
        at: stone.top - turned * (Vec3::Y * (0.5 * stone.size.y)),
        turned,
        kind: Kind::Fixed,
        grip: (1.0, 0.0),
    }
}

/// A foot set down here, on whatever is there.
pub fn on_ground(stones: &[Stone], x: f64, z: f64, otherwise_m: f64) -> Foothold {
    let y = under(stones, x, z).map_or(otherwise_m, |(height, _, _)| height);
    Foothold {
        sole: Vec3::new(x, y, z),
        yaw: 0.0,
    }
}

/// The step after this one as far as is known: as long again, or beside.
pub fn beside(at: Foothold, foot: usize, ahead_m: f64) -> (f64, f64) {
    let side = if foot == 0 { 1.0 } else { -1.0 };
    (at.sole.x + ahead_m, at.sole.z + side * 2.0 * HALF_STANCE_M)
}

impl Rules for Stones {
    fn about(&self) -> Spec {
        let mut observation = vec![
            channel("goal_ahead", "m", 0.0, 5.0),
            channel("next_foot_right", "", 0.0, 1.0),
            channel("may_step", "", 0.0, 1.0),
            channel("other_foot_ahead", "m", -0.5, 0.5),
            channel("line_aside", "m", -1.0, 1.0),
        ];
        for k in 0..SEEN {
            for (what, unit, low, high) in [
                ("ahead", "m", -0.5, 1.5),
                ("aside", "m", -1.0, 1.0),
                ("up", "m", -0.3, 0.3),
                ("long", "m", 0.0, 4.0),
                ("wide", "m", 0.0, 2.0),
                ("slant", "rad", 0.0, 0.5),
            ] {
                observation.push(channel(format!("stone_{k}_{what}"), unit, low, high));
            }
        }
        Spec {
            id: "stones",
            title: "Stepping Stones",
            series: Series::Party,
            goal: "Cross the water on the stones, one foot after the other.",
            scoring: "10 points for each meter, and up to 50 for being quick",
            won_when: "both feet on the far deck",
            lost_when: "it falls into the water",
            observation,
            skill: vec![
                channel("step_ahead", "m", 0.0, STEP_M),
                channel("step_aside", "m", ASIDE_M[0], ASIDE_M[1]),
            ],
            joints: Vec::new(),
            limit_s: LIMIT_S,
        }
    }

    fn plant(&self) -> &Plant {
        &self.plant
    }

    fn see(&self, _: &State) -> Vec<f64> {
        let foot = self.legs.next_foot();
        let stand = self.legs.stance[1 - foot].sole;
        let side = if foot == 0 { -1.0 } else { 1.0 };
        let mut seen = vec![
            GOAL_X_M - stand.x,
            foot as f64,
            f64::from(u8::from(self.legs.step_is_due(TICKS))),
            self.legs.stance[foot].sole.x - stand.x,
            stand.z + side * HALF_STANCE_M,
        ];
        // The nearest to where the foot goes by itself.
        let usual = stand + Vec3::new(0.28, 0.0, side * 2.0 * HALF_STANCE_M);
        let mut near: Vec<(f64, &Stone)> = self
            .stones
            .iter()
            .map(|stone| {
                let away = Vec3::new(
                    ((stone.top.x - usual.x).abs() - 0.5 * stone.size.x).max(0.0),
                    0.0,
                    ((stone.top.z - usual.z).abs() - 0.5 * stone.size.z).max(0.0),
                );
                (away.length(), stone)
            })
            .collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        for k in 0..SEEN {
            match near.get(k) {
                Some((_, stone)) => {
                    let to = stone.top - stand;
                    seen.extend([
                        to.x,
                        // Outward from the foot that stands.
                        to.z * side,
                        to.y,
                        stone.size.x,
                        stone.size.z,
                        stone.lean_rad[0].hypot(stone.lean_rad[1]),
                    ]);
                }
                None => seen.extend([0.0; EACH]),
            }
        }
        seen
    }

    fn skill(&mut self, state: &State, numbers: &[f64]) -> Vec<f64> {
        let (ahead, aside) = (numbers[0], numbers[1]);
        if ahead > 0.04 && self.legs.may_step() {
            let foot = self.legs.next_foot();
            let side = if foot == 0 { -1.0 } else { 1.0 };
            let stand = self.legs.stance[1 - foot];
            let (x, z) = beside(stand, 1 - foot, ahead);
            let to = on_ground(&self.stones, x, z + side * aside, stand.sole.y);
            // It is taken to go on to the stone nearest a usual step, and
            // then to stop.
            let next = self.likely(to, foot, 0.25);
            let last = self.likely(next, 1 - foot, 0.1);
            self.legs.step(&self.plant, state, to, &[next, last]);
            self.steps += 1;
        }
        self.legs.control(&self.plant, state, Vec::new())
    }

    fn go_on(&mut self, state: &State, torque_nm: Vec<f64>) {
        arena::tick(&mut self.plant, torque_nm, PHYSICS);
        self.t += 1.0 / CONTROL_HZ;
        if state.com.y < DECK_M + 0.23 || is_down(state, DECK_M - 0.12) {
            if !self.down {
                self.down = true;
                self.legs.lie();
                self.events.push(Event {
                    at_s: self.t,
                    text: "Splash!".into(),
                    points: 0.0,
                });
            }
        } else {
            self.furthest_m = self.furthest_m.max(state.com.x.min(GOAL_X_M));
        }
        let there = self
            .legs
            .stance
            .iter()
            .all(|foot| foot.sole.x > GOAL_X_M - 0.45);
        if there && self.legs.at_rest() && !self.arrived && !self.down {
            self.arrived = true;
            self.events.push(Event {
                at_s: self.t,
                text: "Across!".into(),
                points: self.quick(),
            });
        }
    }

    fn score(&self) -> f64 {
        10.0 * (self.furthest_m - START_X_M - 1.0) + if self.arrived { self.quick() } else { 0.0 }
    }

    fn worth(&self) -> f64 {
        self.score() / 10.0
    }

    fn outcome(&self) -> Outcome {
        if self.down {
            Outcome::Lost("fell into the water")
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
            blocks: Vec::new(),
            moving: g1_stepping_stones::film::field_items(&self.stones),
            follow: Vec3::new(state.com.x, DECK_M + 0.5, 0.0),
            shot: (Vec3::new(1.6, 0.9, 2.3), Vec3::new(0.2, 0.0, 0.0)),
            ..Scenery::default()
        }
    }
}

impl Stones {
    /// The place near a usual step from `at` that has most room.
    fn likely(&self, at: Foothold, foot: usize, ahead_m: f64) -> Foothold {
        let (x, z) = beside(at, foot, ahead_m);
        let mut best = (f64::INFINITY, on_ground(&self.stones, x, z, at.sole.y));
        for i in -5..=5 {
            for j in -4..=4 {
                let (dx, dz) = (0.03 * f64::from(i), 0.03 * f64::from(j));
                let Some((height, room, stone)) = under(&self.stones, x + dx, z + dz) else {
                    continue;
                };
                let slant = stone.lean_rad[0].hypot(stone.lean_rad[1]);
                let cost = dx.hypot(dz) + 4.0 * (0.09 - room).max(0.0) + slant;
                if cost < best.0 {
                    let sole = Vec3::new(x + dx, height, z + dz);
                    best = (cost, Foothold { sole, yaw: 0.0 });
                }
            }
        }
        best.1
    }

    fn quick(&self) -> f64 {
        50.0 * (1.0 - self.t / LIMIT_S).max(0.0)
    }
}

/// Blocks of the film for stones that stand level.
pub fn block(stone: &Stone) -> Block {
    Block {
        name: stone.name.clone(),
        top: stone.top,
        size: stone.size,
        look: stone.look,
    }
}
