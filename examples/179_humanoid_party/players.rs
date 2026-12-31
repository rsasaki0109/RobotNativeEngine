//! Some who play. All see only what the [`Spec`] lists: a player that learns
//! has no less to go by.

use crate::games::archery::{DRAG_1_M, SPEED_M_S};
use crate::games::race::{HEELS_M, SEEN, STEP_M, TOES_M, VAULTS_M};
use crate::games::snowboard::steer_to;
use crate::games::stones;
use crate::play::{Action, Channel, Match, Outcome, Spec, Turn};
use g1_parkour::walk::GRAVITY_M_S2;
use g1_sees_and_jumps::skill::FAR_M;
use rne_core::DeterministicRng;

/// Whoever plays: a controller, a learned policy, a planner, a person.
pub trait Player {
    /// A game begins.
    fn begin(&mut self, _spec: &Spec) {}
    /// What to do, seeing this.
    fn act(&mut self, seen: &[f64]) -> Action;
    /// What came of it, for those who learn.
    fn learn(&mut self, _turn: &Turn) {}
}

/// Plays a game to its end, showing every control step; gives the last turn
/// and the sum of the rewards.
pub fn play(
    game: &mut Match,
    player: &mut dyn Player,
    mut shown: impl FnMut(&Match),
) -> (Turn, f64) {
    player.begin(game.spec());
    let mut seen = game.see();
    let mut total = 0.0;
    loop {
        let action = player.act(&seen);
        let turn = game.play_with(&action, &mut shown);
        total += turn.reward;
        player.learn(&turn);
        if turn.outcome != Outcome::Playing {
            return (turn, total);
        }
        seen = turn.observation;
    }
}

/// Where the numbers of a game are, by name.
#[derive(Clone, Debug, Default)]
struct Names(Vec<String>);

impl Names {
    fn of(channels: &[Channel]) -> Self {
        Self(
            channels
                .iter()
                .map(|channel| channel.name.clone())
                .collect(),
        )
    }

    fn at(&self, name: &str) -> usize {
        self.0
            .iter()
            .position(|known| known == name)
            .unwrap_or_else(|| panic!("nothing seen is called {name}"))
    }
}

/// Does what a hand-made rule says, one for each game.
#[derive(Clone, Debug, Default)]
pub struct Coach {
    game: String,
    names: Names,
}

impl Player for Coach {
    fn begin(&mut self, spec: &Spec) {
        self.game = spec.id.into();
        self.names = Names::of(&spec.observation);
    }

    fn act(&mut self, seen: &[f64]) -> Action {
        let names = &self.names;
        let see = |name: &str| seen[names.at(name)];
        Action::Skill(match self.game.as_str() {
            "bar" => vec![f64::from(u8::from(see("bar_time_left") < BAR_LEAD_S))],
            "stones" => stepping(&seen[names.at("goal_ahead")..]),
            "bowling" => bowl(&seen[names.at("may_throw")..]),
            "archery" => shoot([
                see("target_ahead"),
                see("target_up"),
                see("target_aside"),
                see("target_moves_aside"),
                see("wind_ahead"),
                see("wind_aside"),
                see("arrow_points_aside"),
                see("arrow_points_up"),
            ]),
            "snowboard" => ride(&seen[names.at("speed")..]),
            "race" => race(&seen[names.at("goal_ahead")..]),
            other => panic!("no rule for {other}"),
        })
    }
}

/// From the word to jump until the feet are highest.
const BAR_LEAD_S: f64 = 0.94;

/// Where to step: of all places that the foot can reach, the one that is best
/// together with the best that the other foot can reach from there.
fn stepping(seen: &[f64]) -> Vec<f64> {
    if seen[2] < 0.5 {
        return vec![0.0, 0.0];
    }
    let stones: Vec<Stone> = seen[5..]
        .chunks(stones::EACH)
        .filter(|s| s[3] > 0.0)
        .map(|s| Stone {
            at: [s[0], s[1], s[2]],
            half: [0.5 * s[3], 0.5 * s[4]],
            slant: s[5],
        })
        .collect();
    let first = places(&stones, [0.0; 3], 1.0, seen[4], 16);
    let mut best = (f64::INFINITY, [0.0, 0.0]);
    for place in first {
        // From there the other foot goes, to the other side.
        let after = places(&stones, place.at, -1.0, seen[4], 8);
        let on = after.iter().map(|next| next.cost).fold(6.0, f64::min);
        let cost = place.cost + 0.8 * on;
        if cost < best.0 {
            best = (cost, place.step);
        }
    }
    best.1.to_vec()
}

struct Stone {
    /// Middle of the top from the standing foot: ahead, to the side of the
    /// foot that moves, and up.
    at: [f64; 3],
    half: [f64; 2],
    slant: f64,
}

struct Place {
    step: [f64; 2],
    at: [f64; 3],
    cost: f64,
}

/// Every place to put a foot, from another at `from`, and what it costs.
fn places(stones: &[Stone], from: [f64; 3], side: f64, line: f64, fine: i32) -> Vec<Place> {
    use stones::{ASIDE_M, STEP_M};
    let mut found = Vec::new();
    for i in 1..=2 * fine {
        let ahead = STEP_M * f64::from(i) / f64::from(2 * fine);
        for j in 0..=fine {
            let aside = ASIDE_M[0] + (ASIDE_M[1] - ASIDE_M[0]) * f64::from(j) / f64::from(fine);
            let x = from[0] + ahead;
            let z = from[1] + side * (0.237 + aside);
            // Half a foot is much longer than wide.
            let room = |stone: &&Stone| {
                let long = stone.half[0] - (x - stone.at[0]).abs();
                let wide = stone.half[1] - (z - stone.at[1]).abs() + 0.05;
                long.min(wide)
            };
            let on = stones
                .iter()
                .filter(|stone| room(stone) > 0.0)
                .max_by(|a, b| a.at[2].total_cmp(&b.at[2]));
            let Some(on) = on else { continue };
            let cost = 60.0 * (0.10 - room(&on)).max(0.0)
                + 20.0 * (ahead - 0.28).powi(2)
                + 30.0 * (aside + 0.5 * side * line).powi(2)
                + 40.0 * on.slant
                + 3.0 * (on.at[2] - from[2]).abs();
            found.push(Place {
                step: [ahead, aside],
                at: [x, z, on.at[2]],
                cost,
            });
        }
    }
    found
}

/// Along the line that passes near most of the pins that stand; at all ten a
/// little beside the first.
fn bowl(seen: &[f64]) -> Vec<f64> {
    /// Where the ball leaves the hand.
    const FROM: [f64; 2] = [0.3, 0.42];
    /// How near a ball must pass to hit a pin, and how near to send it far.
    const HITS_M: f64 = 0.14;
    const POCKET_M: f64 = -0.06;
    let standing: Vec<&[f64]> = seen[6..].chunks(3).filter(|pin| pin[0] > 0.5).collect();
    if standing.len() == 10 {
        let first = standing[0];
        let aim = ((first[2] + POCKET_M - FROM[1]) / (first[1] - FROM[0])).atan();
        return vec![aim, 1.0, 1.0];
    }
    let near = |aim: f64| -> f64 {
        let past = |pin: &&[f64]| pin[2] - FROM[1] - aim.tan() * (pin[1] - FROM[0]);
        standing
            .iter()
            .map(|pin| (-(past(pin) / HITS_M).powi(4)).exp())
            .sum()
    };
    let aim = (-60..=60)
        .map(|k| f64::from(k) * 0.0025)
        .max_by(|a, b| near(*a).total_cmp(&near(*b)))
        .unwrap_or(0.0);
    vec![aim, 0.8, 1.0]
}

/// At the gate after the one that is too near to change anything, or to the
/// middle of the slope; and a flip.
fn ride(seen: &[f64]) -> Vec<f64> {
    /// So long it takes the board to come around.
    const LATE_S: f64 = 1.3;
    let (speed, heads, middle) = (seen[0], seen[1], seen[2]);
    let gates = [[seen[7], seen[8]], [seen[9], seen[10]]];
    let (on, over) = (speed * heads.cos() * LATE_S, speed * heads.sin() * LATE_S);
    let next = gates
        .into_iter()
        .find(|gate| gate[0] > on + 3.0 && gate[0] < 59.0)
        .unwrap_or([on + 15.0, -middle]);
    vec![steer_to((next[1] - over).atan2(next[0] - on)), 1.0]
}

/// Tries aims in its head until the arrow would hit.
fn shoot(seen: [f64; 8]) -> Vec<f64> {
    let [ahead, up, aside, moves, wind_ahead, wind_aside, points_aside, points_up] = seen;
    let (mut yaw, mut pitch) = (aside.atan2(ahead), up.atan2(ahead));
    for _ in 0..6 {
        let (mut at, mut t) = ([0.0_f64; 3], 0.0);
        let mut v = [
            SPEED_M_S * pitch.cos() * yaw.cos(),
            SPEED_M_S * pitch.sin(),
            SPEED_M_S * pitch.cos() * yaw.sin(),
        ];
        while at[0] < ahead && t < 3.0 {
            let air = [v[0] - wind_ahead, v[1], v[2] - wind_aside];
            let fast = DRAG_1_M * air.iter().map(|a| a * a).sum::<f64>().sqrt();
            for k in 0..3 {
                let falls = if k == 1 { GRAVITY_M_S2 } else { 0.0 };
                v[k] -= (air[k] * fast + falls) * 0.002;
                at[k] += v[k] * 0.002;
            }
            t += 0.002;
        }
        yaw += (aside + moves * t - at[2]) / ahead;
        pitch += (up - at[1]) / ahead;
    }
    let off = (points_aside - yaw).hypot(points_up - pitch);
    // The hands follow a little off: it aims so much past.
    vec![
        yaw + (yaw - points_aside).clamp(-0.05, 0.05),
        pitch + (pitch - points_up).clamp(-0.05, 0.05),
        f64::from(u8::from(off < 0.012)),
    ]
}

/// Steps up to what is in the way, and over it.
fn race(seen: &[f64]) -> Vec<f64> {
    let (may_leap, apart) = (seen[2] > 0.5, seen[3].abs());
    let next = &seen[4..4 + 4 * SEEN];
    let (wall, ahead, long) = (next[0] > 0.5, next[1], next[2]);
    // How far the feet still go before they stop.
    let left = if ahead > 8.0 {
        seen[0]
    } else if wall {
        ahead + 0.5 * long - 0.5 * (VAULTS_M[0] + VAULTS_M[1])
    } else {
        ahead - TOES_M - 0.01
    };
    let mut skill = vec![0.0; 4];
    if left > 0.035 {
        skill[0] = left.min(STEP_M).min(0.24);
    } else if may_leap && apart < 0.03 && ahead < 8.0 {
        if wall {
            skill[3] = 1.0;
        } else {
            let far = ahead + long + HEELS_M + 0.02;
            skill[1] = 1.0;
            skill[2] = ((far - FAR_M[0]) / (FAR_M[1] - FAR_M[0])).clamp(0.0, 1.0);
        }
    }
    skill
}

/// Anything, at random, each choice for a while.
#[derive(Clone, Debug)]
pub struct Dice {
    rng: DeterministicRng,
    joints: bool,
    ranges: Vec<[f64; 2]>,
    now: Vec<f64>,
    left: usize,
}

impl Dice {
    /// With skills, or with joint targets.
    pub fn new(seed: u64, joints: bool) -> Self {
        Self {
            rng: DeterministicRng::new(seed),
            joints,
            ranges: Vec::new(),
            now: Vec::new(),
            left: 0,
        }
    }
}

impl Player for Dice {
    fn begin(&mut self, spec: &Spec) {
        self.ranges = if self.joints {
            vec![[-1.0, 1.0]; spec.joints.len()]
        } else {
            spec.skill.iter().map(|c| [c.low, c.high]).collect()
        };
        self.left = 0;
    }

    fn act(&mut self, _: &[f64]) -> Action {
        if self.left == 0 {
            let rng = &mut self.rng;
            self.now = self
                .ranges
                .iter()
                .map(|[low, high]| rng.uniform_f64(*low, *high))
                .collect();
            self.left = 1 + rng.uniform_usize(40);
        }
        self.left -= 1;
        if self.joints {
            Action::Joints(self.now.clone())
        } else {
            Action::Skill(self.now.clone())
        }
    }
}

/// A model of a game's world: what is seen next, the reward, and whether that
/// is the end. It may be learned from recorded games, or be the game itself.
pub trait WorldModel {
    /// What it keeps in mind between steps.
    type Mind: Clone;
    /// Takes in what is seen.
    fn see(&mut self, seen: &[f64]) -> Self::Mind;
    /// Imagines one step on.
    fn imagine(&self, mind: &mut Self::Mind, skill: &[f64]) -> (f64, bool);
}

/// Plays by a world model: imagines many ways to go on, keeps the best and
/// tries around them (the cross-entropy method).
#[derive(Clone, Debug)]
pub struct Dreamer<M> {
    /// The model it dreams in.
    pub model: M,
    /// How many steps ahead, and each choice holds for how many.
    pub ahead: usize,
    /// See above.
    pub holds: usize,
    /// Ways tried in each round, and rounds.
    pub tries: usize,
    /// See above.
    pub rounds: usize,
    rng: DeterministicRng,
    ranges: Vec<[f64; 2]>,
}

impl<M: WorldModel> Dreamer<M> {
    /// Looks one second ahead.
    pub fn new(model: M, seed: u64) -> Self {
        Self {
            model,
            ahead: 50,
            holds: 10,
            tries: 64,
            rounds: 4,
            rng: DeterministicRng::new(seed),
            ranges: Vec::new(),
        }
    }

    /// The best way it can think of from here: a choice for each stretch.
    pub fn dream(&mut self, seen: &[f64]) -> Vec<f64> {
        let mind = self.model.see(seen);
        let size = self.ranges.len();
        let count = self.ahead.div_ceil(self.holds) * size;
        let range = |k: usize| self.ranges[k % size];
        let mut middle: Vec<f64> = (0..count)
            .map(|k| 0.5 * (range(k)[0] + range(k)[1]))
            .collect();
        let mut spread: Vec<f64> = (0..count)
            .map(|k| 0.5 * (range(k)[1] - range(k)[0]))
            .collect();
        let mut best = (f64::NEG_INFINITY, middle.clone());
        for _ in 0..self.rounds {
            let mut ways: Vec<(f64, Vec<f64>)> = Vec::with_capacity(self.tries);
            for _ in 0..self.tries {
                let mut way = Vec::with_capacity(count);
                for k in 0..count {
                    // Between even and normal.
                    let u = (0..3).map(|_| self.rng.uniform_f64(-1.0, 1.0)).sum::<f64>() / 1.7;
                    let [low, high] = range(k);
                    way.push((middle[k] + spread[k] * u).clamp(low, high));
                }
                let mut mind = mind.clone();
                let mut worth = 0.0;
                for step in 0..self.ahead {
                    let from = step / self.holds * size;
                    let (reward, over) = self.model.imagine(&mut mind, &way[from..from + size]);
                    worth += reward;
                    if over {
                        break;
                    }
                }
                ways.push((worth, way));
            }
            ways.sort_by(|a, b| b.0.total_cmp(&a.0));
            if ways[0].0 > best.0 {
                best = ways[0].clone();
            }
            let elite = &ways[..(self.tries / 8).max(2)];
            let share = elite.len() as f64;
            for k in 0..count {
                middle[k] = elite.iter().map(|(_, way)| way[k]).sum::<f64>() / share;
                let off = elite.iter().map(|(_, way)| (way[k] - middle[k]).powi(2));
                spread[k] = (off.sum::<f64>() / share).sqrt();
            }
        }
        best.1[..size].to_vec()
    }
}

impl<M: WorldModel> Player for Dreamer<M> {
    fn begin(&mut self, spec: &Spec) {
        self.ranges = spec.skill.iter().map(|c| [c.low, c.high]).collect();
    }

    fn act(&mut self, seen: &[f64]) -> Action {
        Action::Skill(self.dream(seen))
    }
}
