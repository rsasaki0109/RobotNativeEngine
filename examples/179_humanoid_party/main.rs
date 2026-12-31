//! Humanoid Party and Humanoid Sports: small games for the Unitree G1.
//!
//! ```text
//! cargo run --release -p humanoid_party --example 179_humanoid_party
//! cargo run --release -p humanoid_party --example 179_humanoid_party -- --game bar --film
//! ```
//!
//! Without more it plays every game with the hand-made player and prints how
//! that went. `--game NAME` picks one, `--seed N` its layout, `--seeds N` plays
//! so many layouts, `--player coach|dice|joints` says who plays. `--film`
//! writes frames to `target/humanoid-party/NAME`, `--gif` a small GIF there,
//! and `--still N` a single frame. `--serve` answers other programs on
//! standard input and output, as `python/humanoid_party.py` does.

use g1_sees_and_jumps::trial::every;
use humanoid_party::film::Camera;
use humanoid_party::games::{bar, GAMES};
use humanoid_party::play::{Event, Match, Outcome, Turn};
use humanoid_party::players::{self, Coach, Dice, Player};
use rne_core::DeterministicRng;
use std::path::PathBuf;
use std::process::ExitCode;

struct Cheers<'a> {
    player: &'a mut dyn Player,
    events: Vec<Event>,
}

impl Player for Cheers<'_> {
    fn begin(&mut self, spec: &humanoid_party::play::Spec) {
        self.player.begin(spec);
    }
    fn act(&mut self, seen: &[f64]) -> humanoid_party::play::Action {
        self.player.act(seen)
    }
    fn learn(&mut self, turn: &Turn) {
        self.events.extend(turn.events.iter().cloned());
        self.player.learn(turn);
    }
}

/// Looks for a better jump on the spot around the one there is.
fn search_hop(rounds: u64) {
    const TRIES: usize = 32;
    let mut rng = DeterministicRng::new(178);
    let mut middle = bar::HOP;
    let mut spread = [
        0.03, 0.01, 0.25, 0.15, 1.0, 0.2, 0.2, 0.04, 0.02, 0.02, 0.4, 0.4, 0.1, 0.03, 0.15,
    ];
    let mut best = (bar::judge(middle), middle);
    println!("from {:.2}", best.0);
    for round in 0..rounds {
        let ways: Vec<_> = (0..TRIES)
            .map(|_| {
                std::array::from_fn(|k| {
                    let u: f64 = (0..3).map(|_| rng.uniform_f64(-1.0, 1.0)).sum();
                    middle[k] + spread[k] * u
                })
            })
            .collect();
        let worth = every(TRIES, |k| bar::judge(ways[k]));
        let mut order: Vec<usize> = (0..TRIES).collect();
        order.sort_by(|a, b| worth[*b].total_cmp(&worth[*a]));
        if worth[order[0]] > best.0 {
            best = (worth[order[0]], ways[order[0]]);
        }
        let elite = &order[..6];
        for k in 0..middle.len() {
            let mean = elite.iter().map(|i| ways[*i][k]).sum::<f64>() / 6.0;
            let off = elite.iter().map(|i| (ways[*i][k] - mean).powi(2));
            spread[k] = (0.6 * (off.sum::<f64>() / 6.0).sqrt() + 0.35 * spread[k]).max(1e-3);
            middle[k] = 0.3 * middle[k] + 0.4 * mean + 0.3 * best.1[k];
        }
        println!("{round}: {:.2} {:.4?}", best.0, best.1);
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let has = |name: &str| args.iter().any(|arg| arg == name);
    let value = |name: &str| {
        let at = args.iter().position(|arg| arg == name)?;
        args.get(at + 1).cloned()
    };
    let number = |name: &str| value(name).and_then(|text| text.parse::<u64>().ok());
    if has("--serve") {
        let served = humanoid_party::serve::serve(std::io::stdin().lock(), std::io::stdout());
        return if served.is_ok() {
            ExitCode::SUCCESS
        } else {
            ExitCode::FAILURE
        };
    }
    if let Some(rounds) = number("--search-hop") {
        search_hop(rounds);
        return ExitCode::SUCCESS;
    }
    let wanted = value("--game");
    let first = number("--seed").unwrap_or(0);
    let seeds: Vec<u64> = (first..first + number("--seeds").unwrap_or(1)).collect();
    let films = has("--film") || has("--gif") || has("--still");
    let mut known = false;
    for (name, layout) in GAMES {
        if wanted.as_ref().is_some_and(|wanted| wanted != name) {
            continue;
        }
        known = true;
        let who = value("--player").unwrap_or_else(|| "coach".into());
        let results = every(seeds.len(), |k| {
            let seed = seeds[k];
            let mut player: Box<dyn Player> = match who.as_str() {
                "dice" => Box::new(Dice::new(seed, false)),
                "joints" => Box::new(Dice::new(seed, true)),
                _ => Box::<Coach>::default(),
            };
            let mut cheers = Cheers {
                player: &mut *player,
                events: Vec::new(),
            };
            let mut game = Match::new(layout, seed);
            let mut camera = Camera::new(films);
            let (turn, reward) = players::play(&mut game, &mut cheers, |game| {
                if films {
                    camera.look(game);
                }
            });
            (turn, reward, game.time_s(), cheers.events, camera)
        });
        let mut won = 0;
        let mut points = 0.0;
        for (seed, (turn, reward, time_s, events, _)) in seeds.iter().zip(&results) {
            won += usize::from(turn.outcome == Outcome::Won);
            points += turn.score;
            println!(
                "{name} seed {seed}: {:?}, {:.0} points, reward {reward:.1}, {time_s:.1} s",
                turn.outcome, turn.score
            );
            if seeds.len() == 1 {
                for event in events {
                    println!(
                        "  {:5.1} s  {} (+{:.0})",
                        event.at_s, event.text, event.points
                    );
                }
            }
        }
        let count = seeds.len() as f64;
        println!(
            "{name}: won {won} of {count}, {:.1} points each",
            points / count
        );
        if films {
            let folder = PathBuf::from("target/humanoid-party").join(name);
            let gif = has("--gif").then(|| folder.with_extension("gif"));
            let still = number("--still").map(|still| still as usize);
            if let Err(error) = results[0].4.develop(&folder, gif, still) {
                eprintln!("no film: {error}");
                return ExitCode::FAILURE;
            }
            println!("filmed in {}", folder.display());
        }
    }
    if known {
        ExitCode::SUCCESS
    } else {
        eprintln!("no such game; there are {:?}", GAMES.map(|(name, _)| name));
        ExitCode::FAILURE
    }
}
