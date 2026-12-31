//! Every game can be played and won, by whoever plays, the same way each time.

use humanoid_party::games::{layout, GAMES};
use humanoid_party::play::{Action, Match, Outcome, Turn};
use humanoid_party::players::{play, Coach, Dice, Dreamer, Player, WorldModel};
use humanoid_party::serve::serve;

fn game(name: &str, seed: u64) -> Match {
    Match::new(layout(name).expect("a game"), seed)
}

fn coach_wins(name: &str, seed: u64) -> Turn {
    let (turn, reward) = play(&mut game(name, seed), &mut Coach::default(), |_| {});
    assert_eq!(turn.outcome, Outcome::Won, "{name}: {} points", turn.score);
    assert!(reward > 5.0, "{name}: reward {reward}");
    turn
}

#[test]
fn the_coach_jumps_over_the_bar_ten_times() {
    assert_eq!(coach_wins("bar", 0).score, 100.0);
}

#[test]
fn the_coach_crosses_the_stones() {
    coach_wins("stones", 0);
}

#[test]
fn the_coach_wins_at_bowling() {
    coach_wins("bowling", 1);
}

#[test]
fn the_coach_hits_the_targets() {
    coach_wins("archery", 0);
}

#[test]
fn the_coach_finishes_the_race() {
    coach_wins("race", 1);
}

#[test]
fn the_coach_rides_down_with_a_flip() {
    assert!(coach_wins("snowboard", 0).score > 100.0);
}

#[test]
fn every_game_says_what_it_is() {
    for (name, layout) in GAMES {
        let game = Match::new(layout, 5);
        let spec = game.spec();
        assert_eq!(spec.id, name);
        assert_eq!(spec.observation.len(), game.see().len(), "{name}");
        assert_eq!(spec.joints.len(), 23, "{name}");
        assert!(!spec.skill.is_empty(), "{name}");
        for channel in spec.observation.iter().chain(&spec.skill) {
            assert!(channel.low < channel.high, "{name}: {}", channel.name);
        }
        for text in [spec.goal, spec.scoring, spec.won_when, spec.lost_when] {
            assert!(!text.is_empty(), "{name}");
        }
    }
}

#[test]
fn the_same_actions_give_the_same_game() {
    for (name, layout) in GAMES {
        let run = || {
            let mut game = Match::new(layout, 7);
            let mut dice = Dice::new(3, false);
            dice.begin(game.spec());
            let mut seen = game.see();
            let mut turns = Vec::new();
            for _ in 0..40 {
                let turn = game.play(&dice.act(&seen));
                seen.clone_from(&turn.observation);
                turns.push(turn);
            }
            turns
        };
        assert_eq!(run(), run(), "{name}");
    }
}

#[test]
fn joints_and_torques_play_too_and_after_the_end_nothing_changes() {
    for (name, layout) in GAMES {
        let mut game = Match::new(layout, 0);
        // Standing still with springs, for one step.
        let turn = game.play(&Action::Joints(vec![0.0; 23]));
        assert_eq!(turn.outcome, Outcome::Playing, "{name}");
        assert!((game.time_s() - 0.02).abs() < 1.0e-9, "{name}");
        // Without torques it falls.
        let mut last = game.play(&Action::Torques(vec![0.0; 23]));
        assert!((game.time_s() - 0.022).abs() < 1.0e-9, "{name}");
        for _ in 0..3000 {
            if last.outcome != Outcome::Playing {
                break;
            }
            last = game.play(&Action::Torques(vec![f64::NAN; 23]));
        }
        assert!(matches!(last.outcome, Outcome::Lost(_)), "{name}: {last:?}");
        assert!(last.reward < -4.0, "{name}");
        let after = game.play(&Action::Joints(vec![0.0; 23]));
        assert_eq!((after.reward, after.outcome), (0.0, last.outcome), "{name}");
    }
}

/// A small world model of the bar, by hand: it comes nearer at its rate, and
/// after a jump the feet are high for a moment. It knows no robot.
struct BarInMind;

#[derive(Clone)]
struct BarMind {
    left_s: f64,
    /// Since it began to jump.
    jumps_s: Option<f64>,
}

impl WorldModel for BarInMind {
    type Mind = BarMind;

    fn see(&mut self, seen: &[f64]) -> BarMind {
        let game = &seen[seen.len() - 7..];
        BarMind {
            left_s: game[0],
            // In the middle of a jump there is nothing left to decide.
            jumps_s: (game[5] < 0.5).then_some(0.9),
        }
    }

    fn imagine(&self, mind: &mut BarMind, skill: &[f64]) -> (f64, bool) {
        const STEP_S: f64 = 0.02;
        // Wanting to jump costs a little, so that it waits when nothing comes.
        let reward = -0.02 * skill[0];
        if mind.jumps_s.is_none() && skill[0] > 0.5 {
            mind.jumps_s = Some(0.0);
        }
        mind.jumps_s = mind.jumps_s.map(|since| since + STEP_S);
        mind.left_s -= STEP_S;
        if mind.left_s > 0.0 {
            return (reward, false);
        }
        // How well in the middle of its time up the bar passes.
        let off = mind.jumps_s.map_or(1.0, |since| (since - 0.93).abs());
        (
            reward + if off < 0.1 { 1.0 - 15.0 * off } else { -5.0 },
            true,
        )
    }
}

#[test]
fn a_planner_with_a_world_model_plays_by_the_same_interface() {
    let mut dreamer = Dreamer::new(BarInMind, 1);
    // To wait for the moment it has to try out many ways.
    dreamer.ahead = 55;
    dreamer.holds = 5;
    dreamer.tries = 256;
    dreamer.rounds = 6;
    let (turn, _) = play(&mut game("bar", 2), &mut dreamer, |_| {});
    assert_eq!(turn.outcome, Outcome::Won, "{} points", turn.score);
}

#[test]
fn other_programs_play_line_by_line() {
    let asked = r#"{"do":"play","skill":[1]}
{"do":"start","game":"bar","seed":2}
{"do":"play","skill":[0.0]}
{"do":"play","skill":[0.0, 1.0]}
{"do":"start","game":"chess"}
{"do":"games"}
"#;
    let mut told = Vec::new();
    serve(asked.as_bytes(), &mut told).expect("serve");
    let told = String::from_utf8(told).expect("text");
    let lines: Vec<serde_json::Value> = told
        .lines()
        .map(|line| serde_json::from_str(line).expect("json"))
        .collect();
    assert_eq!(lines.len(), 6);
    for wrong in [0, 3, 4] {
        assert!(lines[wrong]["error"].is_string(), "{}", lines[wrong]);
    }
    assert_eq!(lines[1]["spec"]["id"], "bar");
    assert_eq!(lines[2]["outcome"]["end"], "playing");
    assert_eq!(
        lines[2]["seen"].as_array().map(Vec::len),
        lines[1]["spec"]["observation"].as_array().map(Vec::len)
    );
    assert_eq!(lines[5]["games"].as_array().map(Vec::len), Some(6));
}
