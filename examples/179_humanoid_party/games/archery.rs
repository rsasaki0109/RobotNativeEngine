//! Archery: five arrows at targets near and far, in a wind that turns.
//!
//! The arrow flies the way it lies between the two hands when it is let go,
//! so how still the robot stands and how well its arms follow the aim is part
//! of the shot. In the air it has weight and drag against the wind.

use crate::arena::{self, pair, Thing};
use crate::legs::Legs;
use crate::look::{self, Scenery};
use crate::play::{channel, is_down, Event, Outcome, Rules, Series, Spec};
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::scene::{Block, Look};
use g1_parkour::walk::{smooth, GRAVITY_M_S2};
use rne_core::DeterministicRng;
use rne_math::{Quat, Vec3};
use rne_wbc::{FrameReference, FrameTask};
use std::f64::consts::TAU;

const PHYSICS: arena::Physics = arena::Physics {
    steps: 2,
    iterations: 2,
};
const DECK_M: f64 = 0.8;
const ARROWS: usize = 5;
/// Bow hand and string hand.
const HANDS: [&str; 2] = [
    "left_wrist_roll_rubber_hand",
    "right_wrist_roll_rubber_hand",
];
/// Where a hand holds, in its own frame.
const PALM: Vec3 = Vec3::new(0.12, 0.0, 0.0);
/// Between the hands with the string drawn, and let go.
const DRAWN_M: f64 = 0.36;
const LOOSE_M: f64 = 0.16;
/// The bow hand from the middle of the feet.
const BOW: Vec3 = Vec3::new(0.40, 1.02, -0.06);
/// How long it takes to draw, and to look after an arrow.
const DRAWS_S: f64 = 1.0;
const LOOKS_S: f64 = 1.0;
/// An arrow: how fast it leaves, its mass, and drag over mass.
pub const SPEED_M_S: f64 = 24.0;
const ARROW_KG: f64 = 0.03;
pub const DRAG_1_M: f64 = 0.012;
/// The kick of the bow lasts so long.
const KICK_S: f64 = 0.01;
/// Limits of the aim.
const ASIDE_RAD: f64 = 0.35;
const UP_RAD: [f64; 2] = [-0.15, 0.35];
const RADIUS_M: f64 = 0.5;
const WON_AT: f64 = 30.0;

/// A target for one arrow.
#[derive(Clone, Copy, Debug)]
struct Target {
    middle: Vec3,
    /// It swings to and fro so far and so often.
    swing_m: f64,
    swings_hz: f64,
    wind: Vec3,
}

impl Target {
    fn at(&self, t: f64) -> (Vec3, Vec3) {
        let w = TAU * self.swings_hz;
        (
            self.middle + Vec3::Z * (self.swing_m * (w * t).sin()),
            Vec3::Z * (self.swing_m * w * (w * t).cos()),
        )
    }
}

#[derive(Clone, Copy, Debug)]
struct Arrow {
    at: Vec3,
    velocity: Vec3,
    since: f64,
}

#[derive(Clone, Copy, Debug)]
enum Phase {
    Draws {
        since: f64,
    },
    Aims,
    Flies(Arrow),
    /// It stuck there, off the middle of the target or nowhere.
    Stuck {
        since: f64,
    },
}

struct Archery {
    plant: Plant,
    legs: Legs,
    targets: Vec<Target>,
    shot: usize,
    phase: Phase,
    aim: [f64; 2],
    kicks: Option<(f64, Vec3)>,
    /// Where arrows stuck: which target, off its middle, and which way.
    stuck: Vec<(usize, Vec3, Vec3)>,
    trail: Vec<Vec3>,
    points: f64,
    t: f64,
    down: bool,
    events: Vec<Event>,
}

/// Lays it out: targets and winds of a seed, the last two of them moving.
pub fn layout(seed: u64) -> Box<dyn Rules> {
    let mut dice = DeterministicRng::new(seed ^ 0xa2c4);
    let targets = (0..ARROWS)
        .map(|k| {
            let far = dice.uniform_f64(6.0, 9.0) + 1.5 * k as f64;
            let moves = k + 2 >= ARROWS;
            Target {
                middle: Vec3::new(
                    far,
                    DECK_M + dice.uniform_f64(0.8, 1.8),
                    dice.uniform_f64(-0.16, 0.16) * far,
                ),
                swing_m: if moves { 0.8 } else { 0.0 },
                swings_hz: dice.uniform_f64(0.12, 0.2),
                wind: Vec3::new(
                    dice.uniform_f64(-2.0, 2.0),
                    0.0,
                    dice.uniform_f64(-6.0, 6.0),
                ),
            }
        })
        .collect();
    let feet = pair(0.0, DECK_M, 0.0);
    let deck = Thing::block(
        "deck",
        Vec3::new(0.0, DECK_M, 0.0),
        Vec3::new(2.0, 0.2, 2.0),
    );
    let plant = arena::stage(&[deck], feet, PHYSICS);
    Box::new(Archery {
        legs: Legs::new(&plant, feet),
        plant,
        targets,
        shot: 0,
        phase: Phase::Draws { since: 0.0 },
        aim: [0.0; 2],
        kicks: None,
        stuck: Vec::new(),
        trail: Vec::new(),
        points: 0.0,
        t: 0.0,
        down: false,
        events: Vec::new(),
    })
}

/// The way an aim points: aside to the right, and up.
fn way([aside, up]: [f64; 2]) -> Vec3 {
    Vec3::new(up.cos() * aside.cos(), up.sin(), up.cos() * aside.sin())
}

impl Archery {
    fn palms(&self, state: &State) -> [Vec3; 2] {
        HANDS.map(|hand| {
            let pose = state.motions[self.plant.bodies[0].link_index(hand)].world_transform;
            pose.translation + pose.rotation * PALM
        })
    }

    /// The way the arrow lies.
    fn lies(&self, state: &State) -> Vec3 {
        let [bow, string] = self.palms(state);
        (bow - string).normalize()
    }

    fn arms(&self, state: &State) -> Vec<FrameTask> {
        let drawn = match self.phase {
            Phase::Draws { since } => smooth((self.t - since) / DRAWS_S),
            Phase::Aims => 1.0,
            _ => 0.0,
        };
        let way = way(self.aim);
        // The bow swings with the aim around the shoulder.
        let shoulder = Vec3::new(0.0, BOW.y, BOW.z);
        let bow = Vec3::Y * DECK_M + shoulder + way * BOW.x;
        let string = bow - way * (LOOSE_M + (DRAWN_M - LOOSE_M) * drawn);
        let body = &self.plant.bodies[0];
        let mut tasks = Vec::new();
        for (hand, at) in HANDS.into_iter().zip([bow, string]) {
            let reference = FrameReference {
                position_m: at,
                velocity_m_s: Vec3::ZERO,
                acceleration_m_s2: Vec3::ZERO,
                rotation: Quat::IDENTITY,
                angular_velocity_rad_s: Vec3::ZERO,
            };
            let motion = &state.motions[body.link_index(hand)];
            tasks.push(
                FrameTask::track(
                    body.link(hand),
                    PALM,
                    motion,
                    &reference,
                    400.0,
                    40.0,
                    3.0e2,
                )
                .position_only(),
            );
        }
        tasks
    }

    fn target(&self) -> &Target {
        &self.targets[self.shot.min(ARROWS - 1)]
    }

    fn fly(&mut self, mut arrow: Arrow) {
        let h = 1.0 / CONTROL_HZ;
        let target = *self.target();
        let through_air = arrow.velocity - target.wind;
        let pull = -Vec3::Y * GRAVITY_M_S2 - through_air * (DRAG_1_M * through_air.length());
        let before = arrow.at;
        arrow.velocity += pull * h;
        arrow.at += arrow.velocity * h;
        if (self.t / 0.012) as u64 != ((self.t - h) / 0.012) as u64 {
            self.trail.push(arrow.at);
        }
        let (middle, _) = target.at(self.t);
        self.phase = Phase::Flies(arrow);
        let gone = arrow.at.y < -1.0 || self.t - arrow.since > 3.0;
        let through = before.x < middle.x && arrow.at.x >= middle.x;
        if !through && !gone {
            return;
        }
        let mut points = 0.0;
        if through {
            let share = (middle.x - before.x) / (arrow.at.x - before.x);
            let off = before.lerp(arrow.at, share) - middle;
            points = (10.0 * (1.0 - off.length() / RADIUS_M)).ceil().max(0.0);
            if points > 0.0 {
                let into = arrow.velocity.normalize();
                self.stuck.push((self.shot, off, into));
            }
        }
        let text = match points as u32 {
            10 => "BULLSEYE!".to_string(),
            0 => "Miss".into(),
            points => format!("{points} points"),
        };
        self.points += points;
        self.events.push(Event {
            at_s: self.t,
            text,
            points,
        });
        self.phase = Phase::Stuck { since: self.t };
    }
}

impl Rules for Archery {
    fn about(&self) -> Spec {
        Spec {
            id: "archery",
            title: "Archery",
            series: Series::Sports,
            goal: "Hit five targets with five arrows, whatever the wind.",
            scoring: "1 to 10 points an arrow, by how near the middle it hits",
            won_when: "30 points or more with five arrows",
            lost_when: "it falls",
            observation: vec![
                channel("may_loose", "", 0.0, 1.0),
                channel("arrows_left", "", 0.0, ARROWS as f64),
                channel("target_ahead", "m", 5.0, 16.0),
                channel("target_up", "m", -1.0, 1.0),
                channel("target_aside", "m", -4.0, 4.0),
                channel("target_moves_aside", "m/s", -1.0, 1.0),
                channel("wind_ahead", "m/s", -6.0, 6.0),
                channel("wind_aside", "m/s", -6.0, 6.0),
                channel("arrow_points_aside", "rad", -ASIDE_RAD, ASIDE_RAD),
                channel("arrow_points_up", "rad", UP_RAD[0], UP_RAD[1]),
            ],
            skill: vec![
                channel("aim_aside", "rad", -ASIDE_RAD, ASIDE_RAD),
                channel("aim_up", "rad", UP_RAD[0], UP_RAD[1]),
                channel("loose", "", 0.0, 1.0),
            ],
            joints: Vec::new(),
            limit_s: 40.0,
        }
    }

    fn plant(&self) -> &Plant {
        &self.plant
    }

    fn see(&self, state: &State) -> Vec<f64> {
        let target = self.target();
        let (at, velocity) = target.at(self.t);
        let to = at - self.palms(state)[0];
        let lies = self.lies(state);
        vec![
            f64::from(u8::from(matches!(self.phase, Phase::Aims))),
            (ARROWS - self.shot) as f64,
            to.x,
            to.y,
            to.z,
            velocity.z,
            target.wind.x,
            target.wind.z,
            lies.z.atan2(lies.x),
            lies.y.asin(),
        ]
    }

    fn skill(&mut self, state: &State, numbers: &[f64]) -> Vec<f64> {
        // The aim moves no faster than arms can follow.
        for (aim, wanted) in self.aim.iter_mut().zip(numbers) {
            let most = 1.0 / CONTROL_HZ;
            *aim += ((wanted - *aim) * 8.0 / CONTROL_HZ).clamp(-most, most);
        }
        if numbers[2] > 0.5 && matches!(self.phase, Phase::Aims) {
            let velocity = self.lies(state) * SPEED_M_S;
            self.trail.clear();
            self.kicks = Some((self.t, -velocity * (ARROW_KG / KICK_S)));
            self.phase = Phase::Flies(Arrow {
                at: self.palms(state)[0],
                velocity,
                since: self.t,
            });
        }
        let arms = self.arms(state);
        self.legs.control(&self.plant, state, arms)
    }

    fn go_on(&mut self, state: &State, torque_nm: Vec<f64>) {
        let torque = [torque_nm];
        for _ in 0..PHYSICS.steps {
            if let Some((since, force)) = self.kicks {
                if self.t - since < KICK_S {
                    let at = self.palms(state)[0];
                    let sim = &mut self.plant.sim;
                    sim.apply_named_link_wrench(HANDS[0], at, force, Vec3::ZERO);
                }
            }
            self.plant.step_parts(&torque, 1);
        }
        self.t += 1.0 / CONTROL_HZ;
        match self.phase {
            Phase::Draws { since } if self.t - since > DRAWS_S => self.phase = Phase::Aims,
            Phase::Flies(arrow) => self.fly(arrow),
            Phase::Stuck { since } if self.t - since > LOOKS_S => {
                self.shot += 1;
                self.phase = Phase::Draws { since: self.t };
            }
            _ => {}
        }
        if is_down(state, DECK_M) && !self.down {
            self.down = true;
            self.legs.lie();
        }
    }

    fn score(&self) -> f64 {
        self.points
    }

    fn worth(&self) -> f64 {
        self.points / 5.0
    }

    fn outcome(&self) -> Outcome {
        if self.down {
            Outcome::Lost("fell")
        } else if self.shot >= ARROWS {
            if self.points >= WON_AT {
                Outcome::Won
            } else {
                Outcome::Over
            }
        } else {
            Outcome::Playing
        }
    }

    fn events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.events)
    }

    fn scenery(&self) -> Scenery {
        let state = self.plant.state(0);
        let deck = Block::new("deck", Look::Deck, [-1.0, 1.0], 0.0, DECK_M, [0.2, 2.0]);
        let (middle, _) = self.target().at(self.t);
        let mut moving = look::target(middle, RADIUS_M);
        for (_, off, way) in self.stuck.iter().filter(|(shot, _, _)| *shot == self.shot) {
            moving.push(look::arrow(middle + *off, *way));
        }
        let [bow, string] = self.palms(&state);
        moving.extend(look::bow(
            bow,
            string,
            matches!(self.phase, Phase::Aims | Phase::Draws { .. }),
        ));
        let mut follow = Vec3::new(0.2, DECK_M + 0.75, 0.0);
        let mut shot = (Vec3::new(-1.7, 0.6, 1.3), Vec3::new(1.6, 0.1, 0.0));
        match self.phase {
            Phase::Flies(arrow) => {
                moving.push(look::arrow(arrow.at, arrow.velocity.normalize()));
                follow = arrow.at;
                shot = (Vec3::new(-1.4, 0.3, 0.6), Vec3::new(1.0, 0.0, 0.0));
            }
            Phase::Stuck { .. } => {
                follow = middle;
                shot = (Vec3::new(-1.6, 0.3, 0.7), Vec3::ZERO);
            }
            _ => {}
        }
        if !self.trail.is_empty() && !matches!(self.phase, Phase::Draws { .. } | Phase::Aims) {
            for at in &self.trail {
                moving.push(look::ball(*at, 0.012, [1.0, 0.8, 0.2], 2.0));
            }
        }
        Scenery {
            blocks: vec![deck],
            moving,
            follow,
            shot,
            ..Scenery::default()
        }
    }
}
