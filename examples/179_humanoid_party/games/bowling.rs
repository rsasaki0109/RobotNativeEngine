//! Bowling: the robot swings a ball at the end of its arm and lets go of it
//! toward ten pins.
//!
//! The rubber hand cannot grip. A spring holds the ball at the fingertips
//! until it is let go, and pulls on the hand as much as on the ball: its
//! weight and its swing are the robot's to bear.

use crate::arena::{self, pair, Kind, Shape, Thing};
use crate::legs::Legs;
use crate::look::{self, Scenery};
use crate::play::{channel, is_down, Event, Outcome, Rules, Series, Spec};
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::scene::{Block, Look};
use g1_parkour::walk::smooth;
use rne_core::DeterministicRng;
use rne_math::{Quat, Vec3};

const PHYSICS: arena::Physics = arena::Physics {
    steps: 2,
    iterations: 2,
};
const DECK_M: f64 = 0.8;
const BALL_M: f64 = 0.11;
const BALL_KG: f64 = 1.0;
const PIN_M: Vec3 = Vec3::new(0.075, 0.30, 0.075);
const PIN_KG: f64 = 0.15;
const PINS: usize = 10;
/// Between pins of a row, and half as far again between rows.
const SPREAD_M: f64 = 0.24;
const LANE_M: f64 = 1.1;
/// Frames of two balls.
const FRAMES: usize = 3;
const HAND: &str = "right_wrist_roll_rubber_hand";
const SHOULDER: &str = "right_shoulder_pitch_link";
/// Where the ball sits, from the hand along the arm.
const HOLDS_AT: Vec3 = Vec3::new(0.25 + BALL_M, 0.0, 0.0);
const SPRING_N_M: f64 = 1500.0;
const DAMPER_NS_M: f64 = 60.0;
/// The swing: angles from straight down, forward positive, and the time of
/// its parts.
const FRONT_RAD: f64 = 0.35;
const BACK_RAD: f64 = -0.95;
const BACK_S: f64 = 1.3;
/// It begins with a step of the left foot, and bowls from there.
const BEHIND_M: f64 = -0.14;
const LUNGE_M: f64 = 0.28;
/// Swung straight, the ball goes so far to the right.
const VEERS_RAD: f64 = 0.155;
/// How far the arm hangs away from the leg, and the elbow of a straight arm.
const OUT_RAD: f64 = 0.35;
const STRAIGHT_RAD: f64 = 1.45;
const LETS_GO_RAD: f64 = 0.12;
const AFTER_S: f64 = 0.45;
/// Speed of the swing at the bottom, slowest and fastest.
const SWING_RAD_S: [f64; 2] = [4.0, 8.0];
/// Aim, to either side.
const AIM_RAD: f64 = 0.15;
/// How long a ball may roll, and how long pins may take to settle after it.
const ROLLS_S: f64 = 5.0;
const SETTLES_S: f64 = 1.3;
const WON_AT: f64 = 24.0;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// The ball in hand.
    Ready,
    /// Since then, at this speed.
    Swings {
        since: f64,
        rate: f64,
    },
    /// The ball is on its way; the arm goes on from this angle and rate.
    Rolls {
        since: f64,
        rate: f64,
    },
    Settles {
        since: f64,
    },
}

struct Bowling {
    plant: Plant,
    legs: Legs,
    phase: Phase,
    aim: f64,
    rate: f64,
    lane_z: f64,
    pins_at: Vec<Vec3>,
    standing: [bool; PINS],
    frame: usize,
    second: bool,
    points: f64,
    t: f64,
    down: bool,
    events: Vec<Event>,
}

/// Lays it out: how far the pins are and how far aside is different for every
/// seed.
pub fn layout(seed: u64) -> Box<dyn Rules> {
    let mut dice = DeterministicRng::new(seed ^ 0xb0ff);
    let far = dice.uniform_f64(4.0, 5.2);
    let aside = dice.uniform_f64(-0.12, 0.12);
    let lane_z = 0.42;
    let mut pins_at = Vec::new();
    for row in 0..4 {
        for k in 0..=row {
            pins_at.push(Vec3::new(
                far + 0.87 * SPREAD_M * f64::from(row),
                DECK_M + 0.5 * PIN_M.y,
                lane_z + aside + SPREAD_M * (f64::from(k) - 0.5 * f64::from(row)),
            ));
        }
    }
    let feet = pair(BEHIND_M, DECK_M, 0.0);
    let mut things = vec![
        Thing::block(
            "deck",
            Vec3::new(-0.45, DECK_M, 0.0),
            Vec3::new(1.3, 0.2, 2.4),
        ),
        Thing::block(
            "lane",
            Vec3::new(0.2 + 0.5 * (far + 0.8), DECK_M, lane_z),
            Vec3::new(far + 0.8, 0.2, LANE_M),
        ),
        Thing {
            name: "ball".into(),
            shape: Shape::Ball(BALL_M),
            at: Vec3::new(0.3, DECK_M + 0.4, 0.3),
            turned: Quat::IDENTITY,
            kind: Kind::Loose(BALL_KG),
            grip: (0.25, 0.1),
        },
    ];
    for thing in &mut things[..2] {
        thing.grip = (0.8, 0.0);
    }
    for (k, at) in pins_at.iter().enumerate() {
        things.push(Thing {
            name: format!("pin{k}"),
            shape: Shape::Box(PIN_M),
            at: *at,
            turned: Quat::IDENTITY,
            kind: Kind::Loose(PIN_KG),
            grip: (0.4, 0.3),
        });
    }
    let plant = arena::stage(&things, feet, PHYSICS);
    let mut game = Bowling {
        legs: Legs::new(&plant, feet),
        plant,
        phase: Phase::Ready,
        aim: 0.0,
        rate: 0.0,
        lane_z,
        pins_at,
        standing: [true; PINS],
        frame: 0,
        second: false,
        points: 0.0,
        t: 0.0,
        down: false,
        events: Vec::new(),
    };
    let state = game.plant.state(0);
    let mut ahead = feet[0];
    ahead.sole.x += LUNGE_M;
    game.legs.step(&game.plant, &state, ahead, &[]);
    game.take_ball();
    Box::new(game)
}

impl Bowling {
    /// Where the spring holds the ball, and how that place moves.
    fn grip(&self, state: &State) -> (Vec3, Vec3) {
        let hand = state.motions[self.plant.bodies[0].link_index(HAND)];
        let lever = hand.world_transform.rotation * HOLDS_AT;
        (
            hand.world_transform.translation + lever,
            hand.linear_velocity_world_m_s + hand.angular_velocity_world_rad_s.cross(lever),
        )
    }

    fn take_ball(&mut self) {
        let (at, velocity) = self.grip(&self.plant.state(0));
        arena::put(&mut self.plant, "ball", at, velocity);
    }

    fn holds(&self) -> bool {
        matches!(self.phase, Phase::Ready | Phase::Swings { .. })
    }

    /// Angle of the arm from straight down, and its rate and acceleration.
    fn swing(&self) -> (f64, f64, f64) {
        match self.phase {
            Phase::Ready => (FRONT_RAD, 0.0, 0.0),
            Phase::Swings { since, rate } => {
                let t = self.t - since;
                let from_front = BACK_RAD - FRONT_RAD;
                if t < BACK_S {
                    let h = 1e-3;
                    let at = |t: f64| FRONT_RAD + from_front * smooth(t / BACK_S);
                    (
                        at(t),
                        (at(t + h) - at(t - h)) / (2.0 * h),
                        (at(t + h) + at(t - h) - 2.0 * at(t)) / (h * h),
                    )
                } else {
                    // Evenly faster until it lets go.
                    let gain = rate * rate / (2.0 * (LETS_GO_RAD - BACK_RAD));
                    let t = t - BACK_S;
                    (BACK_RAD + 0.5 * gain * t * t, gain * t, gain)
                }
            }
            Phase::Rolls { since, rate } => {
                let t = (self.t - since).min(AFTER_S);
                let slows = rate / AFTER_S;
                (
                    LETS_GO_RAD + rate * t - 0.5 * slows * t * t,
                    rate - slows * t,
                    -slows,
                )
            }
            Phase::Settles { since } => {
                let from = LETS_GO_RAD + 0.5 * self.rate * AFTER_S;
                let u = (self.t - since) / SETTLES_S;
                (from + (FRONT_RAD - from) * smooth(u.min(1.0)), 0.0, 0.0)
            }
        }
    }
}

impl Bowling {
    /// Swings the arm at the shoulder, a little away from the leg it passes,
    /// and across for the aim.
    fn lead_arm(&mut self) {
        let body = &self.plant.bodies[0];
        let (angle, rate, gain) = self.swing();
        let aim = self.aim - VEERS_RAD;
        self.legs.walker.led = vec![
            (body.joint(SHOULDER), [-angle, -rate, -gain]),
            (
                body.joint("right_shoulder_roll_link"),
                [-OUT_RAD - aim * angle, -aim * rate, -aim * gain],
            ),
            (body.joint("right_shoulder_yaw_link"), [0.0; 3]),
            (body.joint("right_elbow_link"), [STRAIGHT_RAD, 0.0, 0.0]),
        ];
    }

    /// Adds what the arm's joints need to carry the ball and to swing it: the
    /// controller knows of no ball.
    fn bear_ball(&self, state: &State, torque_nm: &mut [f64]) {
        let body = &self.plant.bodies[0];
        let place = |link: &str| state.motions[body.link_index(link)].world_transform;
        let ball = self.grip(state).0;
        let arm = ball - place(SHOULDER).translation;
        let (_, rate, gain) = self.swing();
        // Forward and up is positive, about +z.
        let speeds_up = Vec3::Z.cross(arm) * gain - Vec3::new(arm.x, arm.y, 0.0) * (rate * rate);
        let force = (speeds_up + Vec3::Y * 9.81) * BALL_KG;
        for (link, axis) in [
            (SHOULDER, Vec3::Y),
            ("right_shoulder_roll_link", Vec3::X),
            ("right_shoulder_yaw_link", Vec3::Z),
            ("right_elbow_link", Vec3::Y),
            (HAND, Vec3::X),
        ] {
            let at = place(link);
            let needs = (at.rotation * axis).dot((ball - at.translation).cross(force));
            torque_nm[body.joint(link)] += needs;
        }
    }

    fn count(&mut self) -> usize {
        let mut fell = 0;
        for (k, stands) in self.standing.iter_mut().enumerate() {
            let (pose, _) = arena::motion(&self.plant, &format!("pin{k}"));
            let up = (pose.rotation * Vec3::Y).y > 0.9;
            if *stands && !(up && pose.translation.y > DECK_M + 0.4 * PIN_M.y) {
                *stands = false;
                fell += 1;
            }
        }
        fell
    }

    /// Pins that still stand go back to their places, or all of them.
    fn set_pins(&mut self, all: bool) {
        if all {
            self.standing = [true; PINS];
        }
        for k in 0..PINS {
            let at = if self.standing[k] {
                self.pins_at[k]
            } else {
                Vec3::new(-20.0 - k as f64, -20.0, 0.0)
            };
            let name = format!("pin{k}");
            arena::hold(&mut self.plant, &name, !self.standing[k]);
            arena::put(&mut self.plant, &name, at, Vec3::ZERO);
        }
    }

    fn end_throw(&mut self) {
        let fell = self.count();
        let left = self.standing.iter().filter(|stands| **stands).count();
        let mut points = fell as f64;
        let text = if left == 0 && !self.second {
            points += 10.0;
            "STRIKE!".into()
        } else if left == 0 {
            points += 5.0;
            "Spare!".into()
        } else if fell == 0 {
            "Miss".into()
        } else {
            format!("{fell} pins")
        };
        self.points += points;
        self.events.push(Event {
            at_s: self.t,
            text,
            points,
        });
        let over = self.second || left == 0;
        self.second = !over;
        if over {
            self.frame += 1;
        }
        self.set_pins(over);
        self.phase = Phase::Ready;
        self.take_ball();
    }
}

impl Rules for Bowling {
    fn about(&self) -> Spec {
        let mut observation = vec![
            channel("may_throw", "", 0.0, 1.0),
            channel("frames_left", "", 0.0, FRAMES as f64),
            channel("second_ball", "", 0.0, 1.0),
            channel("ball_ahead", "m", -1.0, 7.0),
            channel("ball_aside", "m", -1.0, 1.0),
            channel("ball_speed", "m/s", 0.0, 6.0),
        ];
        for k in 0..PINS {
            observation.push(channel(format!("pin_{k}_stands"), "", 0.0, 1.0));
            observation.push(channel(format!("pin_{k}_ahead"), "m", 0.0, 7.0));
            observation.push(channel(format!("pin_{k}_aside"), "m", -1.0, 1.0));
        }
        Spec {
            id: "bowling",
            title: "Bowling",
            series: Series::Sports,
            goal: "Knock over ten pins with a ball, in three frames of two balls.",
            scoring: "a point for each pin, 10 more for a strike and 5 for a spare",
            won_when: "24 points or more after three frames",
            lost_when: "it falls",
            observation,
            skill: vec![
                channel("aim_aside", "rad", -AIM_RAD, AIM_RAD),
                channel("speed", "", 0.0, 1.0),
                channel("throw", "", 0.0, 1.0),
            ],
            joints: Vec::new(),
            limit_s: 90.0,
        }
    }

    fn plant(&self) -> &Plant {
        &self.plant
    }

    fn see(&self, _: &State) -> Vec<f64> {
        let (ball, velocity) = arena::motion(&self.plant, "ball");
        let mut seen = vec![
            f64::from(u8::from(self.phase == Phase::Ready && self.legs.at_rest())),
            (FRAMES - self.frame) as f64,
            f64::from(u8::from(self.second)),
            ball.translation.x,
            ball.translation.z,
            velocity.length(),
        ];
        for (stands, at) in self.standing.iter().zip(&self.pins_at) {
            seen.extend([f64::from(u8::from(*stands)), at.x, at.z]);
        }
        seen
    }

    fn skill(&mut self, state: &State, numbers: &[f64]) -> Vec<f64> {
        if self.phase == Phase::Ready {
            self.aim = numbers[0];
            if numbers[2] > 0.5 && self.legs.at_rest() {
                let rate = SWING_RAD_S[0] + (SWING_RAD_S[1] - SWING_RAD_S[0]) * numbers[1];
                self.rate = rate;
                self.phase = Phase::Swings {
                    since: self.t,
                    rate,
                };
            }
        }
        self.lead_arm();
        let mut torque_nm = self.legs.control(&self.plant, state, Vec::new());
        if self.holds() {
            self.bear_ball(state, &mut torque_nm);
        }
        torque_nm
    }

    fn go_on(&mut self, state: &State, torque_nm: Vec<f64>) {
        let torque = [torque_nm];
        for _ in 0..PHYSICS.steps {
            if self.holds() {
                let (at, velocity) = {
                    // The hand moves on within the control step.
                    let pose = self.plant.sim.named_transform(HAND).expect("the hand");
                    let (_, velocity) = self.grip(state);
                    (pose.translation + pose.rotation * HOLDS_AT, velocity)
                };
                let (ball, moves) = arena::motion(&self.plant, "ball");
                let force = (at - ball.translation) * SPRING_N_M + (velocity - moves) * DAMPER_NS_M;
                let sim = &mut self.plant.sim;
                assert!(sim.apply_named_link_wrench("ball", ball.translation, force, Vec3::ZERO));
                assert!(sim.apply_named_link_wrench(HAND, at, -force, Vec3::ZERO));
            }
            self.plant.step_parts(&torque, 1);
        }
        self.t += 1.0 / CONTROL_HZ;
        match self.phase {
            Phase::Swings { rate, .. } if self.swing().0 >= LETS_GO_RAD && self.swing().1 > 0.0 => {
                self.phase = Phase::Rolls {
                    since: self.t,
                    rate,
                };
            }
            Phase::Rolls { since, .. } => {
                let (ball, _) = arena::motion(&self.plant, "ball");
                if self.t - since > ROLLS_S || ball.translation.y < DECK_M - 0.3 {
                    self.phase = Phase::Settles { since: self.t };
                }
            }
            Phase::Settles { since } if self.t - since > SETTLES_S => self.end_throw(),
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
        self.points / 10.0
    }

    fn outcome(&self) -> Outcome {
        if self.down {
            Outcome::Lost("fell")
        } else if self.frame >= FRAMES {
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
        let far = self.pins_at[0].x;
        let z = self.lane_z;
        let blocks = vec![
            Block::new("deck", Look::Deck, [-1.1, 0.2], 0.0, DECK_M, [0.2, 2.4]),
            Block::new(
                "lane",
                Look::Beam,
                [0.2, far + 1.0],
                z,
                DECK_M,
                [0.2, LANE_M],
            ),
        ];
        let (ball, _) = arena::motion(&self.plant, "ball");
        let mut moving = vec![look::ball(ball.translation, BALL_M, [0.1, 0.35, 1.0], 0.5)];
        for k in 0..PINS {
            let (pin, _) = arena::motion(&self.plant, &format!("pin{k}"));
            if pin.translation.y > -3.0 {
                moving.extend(look::pin(pin, PIN_M));
            }
        }
        // Follows the ball down the lane.
        let along = if matches!(self.phase, Phase::Rolls { .. } | Phase::Settles { .. }) {
            ball.translation.x.clamp(0.3, far - 0.6)
        } else {
            0.3
        };
        Scenery {
            blocks,
            moving,
            follow: Vec3::new(along, DECK_M + 0.45, 0.1),
            shot: (Vec3::new(-0.6, 0.85, 2.3), Vec3::new(0.7, -0.1, 0.0)),
            ..Scenery::default()
        }
    }
}
