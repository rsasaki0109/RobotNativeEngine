//! The games for programs in other languages: a line of JSON in, a line out.
//!
//! ```text
//! {"do":"games"}
//! {"do":"start","game":"bar","seed":3}
//! {"do":"play","skill":[1.0]}          or "joints":[...] or "torques":[...]
//! ```

use crate::games::{self, GAMES};
use crate::play::{Action, Match};
use serde::Deserialize;
use serde_json::{json, Value};
use std::io::{BufRead, Write};

#[derive(Debug, Deserialize)]
#[serde(tag = "do", rename_all = "snake_case")]
enum Ask {
    Games,
    Start {
        game: String,
        #[serde(default)]
        seed: u64,
    },
    Play {
        skill: Option<Vec<f64>>,
        joints: Option<Vec<f64>>,
        torques: Option<Vec<f64>>,
    },
}

fn answer(game: &mut Option<Match>, line: &str) -> Result<Value, String> {
    let ask: Ask = serde_json::from_str(line).map_err(|error| error.to_string())?;
    match ask {
        Ask::Games => {
            let specs: Vec<_> = GAMES
                .iter()
                .map(|(_, layout)| Match::new(*layout, 0).spec().clone())
                .collect();
            Ok(json!({ "games": specs }))
        }
        Ask::Start { game: name, seed } => {
            let layout = games::layout(&name).ok_or_else(|| format!("no game called {name}"))?;
            let new = game.insert(Match::new(layout, seed));
            Ok(json!({ "spec": new.spec(), "seen": new.see() }))
        }
        Ask::Play {
            skill,
            joints,
            torques,
        } => {
            let game = game.as_mut().ok_or("no game was started")?;
            let action = match (skill, joints, torques) {
                (Some(numbers), None, None) => Action::Skill(numbers),
                (None, Some(numbers), None) => Action::Joints(numbers),
                (None, None, Some(numbers)) => Action::Torques(numbers),
                _ => return Err("one of skill, joints and torques is needed".into()),
            };
            let (given, wanted) = match &action {
                Action::Skill(numbers) => (numbers.len(), game.spec().skill.len()),
                Action::Joints(numbers) | Action::Torques(numbers) => {
                    (numbers.len(), game.spec().joints.len())
                }
            };
            if given != wanted {
                return Err(format!("{given} numbers instead of {wanted}"));
            }
            let turn = game.play(&action);
            Ok(json!({
                "seen": turn.observation,
                "reward": turn.reward,
                "score": turn.score,
                "outcome": turn.outcome,
                "events": turn.events,
                "time_s": game.time_s(),
            }))
        }
    }
}

/// Answers line by line until the input ends. What cannot be understood is
/// answered with an `error`.
///
/// # Errors
///
/// When reading or writing fails.
pub fn serve(input: impl BufRead, mut output: impl Write) -> std::io::Result<()> {
    let mut game = None;
    for line in input.lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let reply = answer(&mut game, &line).unwrap_or_else(|error| json!({ "error": error }));
        writeln!(output, "{reply}")?;
        output.flush()?;
    }
    Ok(())
}
