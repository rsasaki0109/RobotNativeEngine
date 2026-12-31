//! What every game has in common, for whoever plays it: a person, a hand-made
//! controller, a learned policy, or a planner on a learned model of the world.
//!
//! A game is a list of named numbers to see, one of three ways to act, a
//! reward, a score, and how it ends. The same seed and the same actions give
//! the same game, so that one can be recorded, repeated and planned in.

use crate::arena::{self, JOINTS};
use g1_parkour::plant::{upright, Plant, State, CONTROL_HZ};
use rne_ai::{Episode, EpisodeStep};
use rne_math::Vec3;
use serde::Serialize;

/// How often a player with skills or joints acts.
pub const PLAY_HZ: f64 = 50.0;
/// Control steps for which a choice of skills or joints holds.
pub const TICKS: usize = (CONTROL_HZ / PLAY_HZ) as usize;
/// What a win and a failure are worth beside the score.
const WON: f64 = 5.0;
const LOST: f64 = -5.0;
/// Cost of a second with every motor at its limit.
const EFFORT: f64 = 0.05;

/// One number that is seen or decided, and its usual range.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Channel {
    /// What it is.
    pub name: String,
    /// Its unit, or empty for a share or a yes and no.
    pub unit: &'static str,
    /// Least usual value; for an action, the least there is.
    pub low: f64,
    /// Greatest usual value; for an action, the greatest there is.
    pub high: f64,
}

/// A channel.
pub fn channel(name: impl Into<String>, unit: &'static str, low: f64, high: f64) -> Channel {
    Channel {
        name: name.into(),
        unit,
        low,
        high,
    }
}

/// Where a game belongs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Series {
    /// Humanoid Party: short, and fun to fail at.
    Party,
    /// Humanoid Sports: for the record.
    Sports,
}

/// What a game is.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Spec {
    /// Where it belongs.
    pub series: Series,
    /// Short name, as in `--game`.
    pub id: &'static str,
    /// Name to show.
    pub title: &'static str,
    /// What to do, in a sentence.
    pub goal: &'static str,
    /// What the reward and the score go up with.
    pub scoring: &'static str,
    /// What counts as won.
    pub won_when: &'static str,
    /// What counts as failed.
    pub lost_when: &'static str,
    /// What is seen: first the robot, the same in every game, then the game.
    pub observation: Vec<Channel>,
    /// The few numbers that play it by the built-in skills.
    pub skill: Vec<Channel>,
    /// Joints, in the order of the other two ways to act.
    pub joints: Vec<String>,
    /// Longest that it takes.
    pub limit_s: f64,
}

/// A way to act. The three can be mixed within a game.
#[derive(Clone, Debug, PartialEq)]
pub enum Action {
    /// Numbers for the game's skill, each within its [`Channel`]; whole-body
    /// control does the rest. Holds for 1/50 s.
    Skill(Vec<f64>),
    /// Where each joint is to go, from -1 to 1 around standing; springs and
    /// dampers pull it there. Holds for 1/50 s.
    Joints(Vec<f64>),
    /// Torque of each joint in N·m. Holds for one control step, 1/500 s.
    Torques(Vec<f64>),
}

/// How a game stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case", tag = "end", content = "why")]
pub enum Outcome {
    /// Goes on.
    Playing,
    /// Won.
    Won,
    /// Failed, and why.
    Lost(&'static str),
    /// Time is up or no tries are left, without a win.
    Over,
}

/// Something to cheer at: a strike, a clean jump, a fall.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Event {
    /// When.
    pub at_s: f64,
    /// What to show.
    pub text: String,
    /// Points that it brought.
    pub points: f64,
}

/// What came of an action.
#[derive(Clone, Debug, PartialEq)]
pub struct Turn {
    /// As in [`Spec::observation`].
    pub observation: Vec<f64>,
    /// Growth of the game's worth, less effort, and more or less at the end.
    pub reward: f64,
    /// Points so far.
    pub score: f64,
    /// How it stands.
    pub outcome: Outcome,
    /// What happened in this step.
    pub events: Vec<Event>,
}

/// The rules of one game, and its world. [`Match`] plays by them.
pub trait Rules {
    /// What the game is, without the part that all games share.
    fn about(&self) -> Spec;
    /// The world.
    fn plant(&self) -> &Plant;
    /// What the player sees of the game.
    fn see(&self, state: &State) -> Vec<f64>;
    /// Torques that do what the skill's numbers say.
    fn skill(&mut self, state: &State, numbers: &[f64]) -> Vec<f64>;
    /// One control step of the world and of the game with these torques.
    fn go_on(&mut self, state: &State, torque_nm: Vec<f64>);
    /// Points so far.
    fn score(&self) -> f64;
    /// What the game is worth as it stands: the score and what leads to it.
    /// The reward is its growth, which leaves the best way to play as it is.
    fn worth(&self) -> f64;
    /// How it stands.
    fn outcome(&self) -> Outcome;
    /// Hands over what has happened since the last call.
    fn events(&mut self) -> Vec<Event>;
    /// How it looks.
    fn scenery(&self) -> crate::film::Scenery;
}

/// Lays a game out for a seed.
pub type Layout = fn(u64) -> Box<dyn Rules>;

/// A game being played.
#[allow(missing_debug_implementations)] // It holds a whole simulation.
pub struct Match {
    layout: Layout,
    seed: u64,
    rules: Box<dyn Rules>,
    spec: Spec,
    ticks: u64,
    steps: u64,
    episodes: u32,
    worth: f64,
    ended: Outcome,
}

impl Match {
    /// Lays out the game for a seed.
    pub fn new(layout: Layout, seed: u64) -> Self {
        let rules = layout(seed);
        let mut spec = rules.about();
        let mut observation = arena::body_channels(&rules.plant().bodies[0].joints);
        observation.append(&mut spec.observation);
        spec.observation = observation;
        spec.joints.clone_from(&rules.plant().bodies[0].joints);
        Self {
            layout,
            seed,
            worth: rules.worth(),
            rules,
            spec,
            ticks: 0,
            steps: 0,
            episodes: 0,
            ended: Outcome::Playing,
        }
    }

    /// What the game is.
    pub fn spec(&self) -> &Spec {
        &self.spec
    }

    /// The rules and the world, to look at.
    pub fn rules(&self) -> &dyn Rules {
        &*self.rules
    }

    /// Seconds played.
    pub fn time_s(&self) -> f64 {
        self.ticks as f64 / CONTROL_HZ
    }

    /// How it stands.
    pub fn outcome(&self) -> Outcome {
        self.ended
    }

    /// Lays out the game anew for a seed, and gives what is seen first.
    pub fn restart(&mut self, seed: u64) -> Vec<f64> {
        let episodes = self.episodes + 1;
        *self = Self::new(self.layout, seed);
        self.episodes = episodes;
        self.see()
    }

    /// What the player sees now.
    pub fn see(&self) -> Vec<f64> {
        let state = self.rules.plant().state(0);
        let mut seen = arena::body_sight(&state);
        seen.extend(self.rules.see(&state));
        for value in &mut seen {
            if !value.is_finite() {
                *value = 0.0;
            }
        }
        seen
    }

    /// Plays on by one action. After the end nothing changes any more.
    ///
    /// # Panics
    ///
    /// When the action has not as many numbers as the [`Spec`] says.
    pub fn play(&mut self, action: &Action) -> Turn {
        self.play_with(action, |_| {})
    }

    /// The same, showing the match after every control step.
    ///
    /// # Panics
    ///
    /// When the action has not as many numbers as the [`Spec`] says.
    pub fn play_with(&mut self, action: &Action, mut shown: impl FnMut(&Self)) -> Turn {
        let (given, wanted, ticks) = match action {
            Action::Skill(numbers) => (numbers.len(), self.spec.skill.len(), TICKS),
            Action::Joints(numbers) => (numbers.len(), JOINTS, TICKS),
            Action::Torques(numbers) => (numbers.len(), JOINTS, 1),
        };
        assert_eq!(given, wanted, "numbers in an action");
        let mut effort = 0.0;
        let went_on = self.ended == Outcome::Playing;
        for _ in 0..ticks {
            if self.ended != Outcome::Playing {
                break;
            }
            let state = self.rules.plant().state(0);
            let mut torque = match action {
                Action::Skill(numbers) => {
                    let within: Vec<f64> = numbers
                        .iter()
                        .zip(&self.spec.skill)
                        .map(|(value, channel)| {
                            let value = if value.is_finite() { *value } else { 0.0 };
                            value.clamp(channel.low, channel.high)
                        })
                        .collect();
                    self.rules.skill(&state, &within)
                }
                Action::Joints(numbers) => {
                    arena::springs(&self.rules.plant().bodies[0], &state, numbers)
                }
                Action::Torques(numbers) => numbers.clone(),
            };
            let limits = &self.rules.plant().bodies[0].torque_limit_nm;
            for (torque, limit) in torque.iter_mut().zip(limits) {
                if !torque.is_finite() {
                    *torque = 0.0;
                }
                *torque = torque.clamp(-limit, *limit);
                effort += (*torque / limit).powi(2) / (JOINTS as f64 * CONTROL_HZ);
            }
            self.rules.go_on(&state, torque);
            self.ticks += 1;
            self.ended = self.rules.outcome();
            if self.ended == Outcome::Playing && self.time_s() >= self.spec.limit_s {
                self.ended = Outcome::Over;
            }
            shown(self);
        }
        self.steps += 1;
        let worth = self.rules.worth();
        let mut reward = worth - self.worth - EFFORT * effort;
        if went_on {
            // It ends only once.
            reward += match self.ended {
                Outcome::Won => WON,
                Outcome::Lost(_) => LOST,
                _ => 0.0,
            };
        }
        self.worth = worth;
        Turn {
            observation: self.see(),
            reward,
            score: self.rules.score(),
            outcome: self.ended,
            events: self.rules.events(),
        }
    }

    fn told(&self, turn: Turn) -> EpisodeStep<Vec<f64>> {
        EpisodeStep {
            observation: turn.observation,
            reward: turn.reward,
            terminated: matches!(turn.outcome, Outcome::Won | Outcome::Lost(_)),
            truncated: turn.outcome == Outcome::Over,
        }
    }
}

/// The engine's own interface for learning. Every reset takes the next seed.
impl Episode for Match {
    type Observation = Vec<f64>;
    type Action = Action;

    fn reset(&mut self) -> EpisodeStep<Vec<f64>> {
        let observation = self.restart(self.seed + 1);
        EpisodeStep {
            observation,
            reward: 0.0,
            terminated: false,
            truncated: false,
        }
    }

    fn step(&mut self, action: Action) -> EpisodeStep<Vec<f64>> {
        let turn = self.play(&action);
        self.told(turn)
    }

    fn episode_index(&self) -> u32 {
        self.episodes
    }

    fn step_in_episode(&self) -> u64 {
        self.steps
    }
}

/// Whether the robot has gone down, on ground at this height.
pub fn is_down(state: &State, ground_m: f64) -> bool {
    let up = state.motions[0].world_transform.rotation * upright().inverse() * Vec3::Y;
    !state.com.is_finite() || state.com.y < ground_m + 0.35 || up.y < 0.3
}
