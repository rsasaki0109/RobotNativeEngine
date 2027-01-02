//! Pictures of a mandarin harvest to train robots with: the view of a camera on
//! a hand that picks fruit, cuts its stalk and puts it into a crate. Light is
//! followed path by path, and every picture comes with what is true in it.
//!
//! ```text
//! cargo run --release -p mandarin_harvest --example 181_mandarin_harvest -- --smoke
//! cargo run --release -p mandarin_harvest --example 181_mandarin_harvest -- --dataset target/mandarins --seed 1 --episodes 4
//! cargo run --release -p mandarin_harvest --example 181_mandarin_harvest -- --film
//! ```
//!
//! Each seed grows other trees and throws the dice for the light, the ground,
//! the wind and how full the crate is. `--dataset` writes color, depth, fruit
//! numbers and classes of every frame, and `episode.json` with the poses of the
//! camera, the opening of the hand, the boxes of the fruits, how much of each
//! shows, and where the stalk is to be cut. The world is y-up and in meters; the
//! camera looks along its -z with y up, while points given from the camera are
//! right, down and ahead. `--picks`, `--hz`, `--samples` and
//! `--width` change how much there is of it, and `--stills 12` keeps that many
//! single frames by chance, with the camera off its path, in place of the take. `--film`
//! writes frames of two takes, with their labels beside them, to `target/mandarin-harvest`.
//!
//! `--weather rain` or `snow` lets rain or light snow fall on the same tree. Both fall
//! through the leaves, none lands on the lens, and fruit in the crates has no snow on it.
//! `--serve` lends the hand to another program: it asks on its input, line by line, for
//! pictures or for a grip, and gets them on its output. `pick_by_eye.py` picks that way
//! with color pictures alone, and `--dataset DIR --replay REPORT.json` renders what it did.
//! With `--arm` the hand it lends is on an OpenArm v2.0 of true size, which rides with its
//! crate on a deck that drives and lifts: the hand only gets where the arm does. Twigs and
//! fruits are then bodies that bend, swing and press back, and the hand holds a fruit with
//! friction. The arm stops at wood of 4 mm and more, and where another fruit or a twig
//! presses back with more than 5 N.
//! `--outside` renders a replay from a stand beside the tree, `--near` from next to the fruit.

mod arm;
mod episode;
mod eye;
mod form;
mod grove;
mod hand;
mod judge;
mod labels;
mod limb;
mod paint;
mod pick;
mod pile;
mod swing;
mod tree;
mod truck;
mod weather;
mod work;

use episode::{Episode, Setting, Sky};
use grove::Class;
use labels::{sheet, write_color, write_frame, write_png, Labels, DEPTH_STEP_M};
use paint::Ground;
use pile::INNER_M;
use rne_math::{Mat3, Quat, Transform3, Vec3};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use weather::Weather;

/// Runs jobs `0..count` on all processors, and gives what they found in order.
fn all<T: Send>(count: usize, job: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let next = std::sync::atomic::AtomicUsize::new(0);
    let done = std::sync::Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..std::thread::available_parallelism().map_or(1, usize::from) {
            scope.spawn(|| loop {
                let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if k >= count {
                    break;
                }
                let found = job(k);
                done.lock().expect("no job fails").push((k, found));
            });
        }
    });
    let mut done = done.into_inner().expect("no job fails");
    done.sort_by_key(|(k, _)| *k);
    done.into_iter().map(|(_, found)| found).collect()
}

/// The number after an option, or `other`.
fn option<T: std::str::FromStr>(args: &[String], name: &str, other: T) -> T {
    args.iter()
        .position(|arg| arg == name)
        .and_then(|k| args.get(k + 1))
        .and_then(|value| value.parse().ok())
        .unwrap_or(other)
}

/// `--weather rain` or `snow`; dry without it.
fn weather(args: &[String]) -> Weather {
    let name: String = option(args, "--weather", String::from("dry"));
    Weather::named(&name).expect("the weather is dry, rain or snow")
}

fn about(episode: &Episode, size: [u32; 2], frames: Vec<Value>) -> Value {
    let setting = &episode.setting;
    let names = |(class, name): (Class, &str)| (name.to_string(), json!(class as u8));
    json!({
        "seed": setting.seed,
        "ground": setting.ground.name(),
        "sky": setting.sky.name(),
        "weather": setting.weather.name(),
        "sun_up_rad": setting.sun_up,
        "sun_right_rad": setting.sun_right,
        "arm": setting.arm,
        "wind_rad": setting.wind_rad,
        "exposure": setting.exposure,
        "size_px": size,
        "depth_step_m": DEPTH_STEP_M,
        "classes": Class::ALL.into_iter().map(names).collect::<serde_json::Map<_, _>>(),
        "struck": episode.picks.iter().map(|pick| pick.struck).collect::<Vec<_>>(),
        "picks": episode.picks.iter().map(|pick| pick.fruit + 1).collect::<Vec<_>>(),
        "frames": frames,
    })
}

/// A camera at `at` that looks at `to`.
fn looking(at: Vec3, to: Vec3) -> Transform3 {
    let back = (at - to).normalize();
    let right = Vec3::Y.cross(back).normalize();
    Transform3 {
        translation: at,
        rotation: Quat::from_mat3(&Mat3::from_cols(right, back.cross(right), back)),
        scale: Vec3::ONE,
    }
}

/// A camera that stands near the place where the hand is farthest in the tree.
fn near(episode: &Episode) -> Transform3 {
    let hands = episode.frames.iter().map(|frame| frame.moment.stand.pose());
    let deepest = hands.min_by(|a, b| a.translation.z.total_cmp(&b.translation.z));
    let to = deepest.map_or(Vec3::Y, |hand| hand.transform_point(hand::GRIP));
    let to = to + Vec3::new(0.0, 0.02, 0.06);
    looking(to + Vec3::new(0.46, 0.16, 0.42), to)
}

/// A camera that stands where it has the arm and the crate in view as they pick.
fn beside(episode: &Episode) -> Transform3 {
    let shoulders = episode.frames.iter().filter_map(|frame| frame.arm);
    let nearest = shoulders.min_by(|a, b| a.shoulder.z.total_cmp(&b.shoulder.z));
    let to = nearest.map_or(Vec3::new(0.0, 1.2, 1.0), |arm| arm.shoulder);
    let to = to + Vec3::new(-0.05, -0.17, -0.12);
    looking(to + Vec3::new(1.15, 0.55, 1.35), to)
}

/// Writes takes with everything that is known about them.
fn dataset(folder: &Path, args: &[String]) {
    let wide: u32 = option(args, "--width", 640);
    let size = [wide, wide * 9 / 16];
    let (first, count) = (option(args, "--seed", 1), option(args, "--episodes", 1));
    let (picks, hz) = (option(args, "--picks", 1), option(args, "--hz", 10.0));
    let (samples, stills) = (option(args, "--samples", 16), option(args, "--stills", 0));
    for seed in first..first + count {
        let replayed: String = option(args, "--replay", String::new());
        let mut episode = if replayed.is_empty() {
            Episode::act(Setting::of(seed).under(weather(args)), picks, hz)
        } else {
            let text = std::fs::read_to_string(replayed).expect("read what was done");
            eye::replay(&text, hz)
        };
        if args.iter().any(|arg| arg == "--outside") {
            episode.view = Some(beside(&episode));
        } else if args.iter().any(|arg| arg == "--near") {
            episode.view = Some(near(&episode));
        }
        if stills > 0 {
            episode.scatter(stills);
        }
        let folder = folder.join(format!("episode-{seed:05}"));
        std::fs::create_dir_all(&folder).expect("create a folder");
        let frames = all(episode.frames.len(), |k| {
            let shot = episode.shoot(k, size, samples);
            if episode.view.is_some() {
                write_color(&folder, &format!("{k:04}"), &shot);
                return Value::Null;
            }
            let labels = Labels::of(&episode, &episode.frames[k], &shot);
            write_frame(&folder, &format!("{k:04}"), &shot, &labels);
            labels.json(&episode.frames[k], &shot)
        });
        let text = serde_json::to_string(&about(&episode, size, frames)).expect("numbers");
        std::fs::write(folder.join("episode.json"), text).expect("write the labels");
        println!("{}: {} frames", folder.display(), episode.frames.len());
    }
}

/// The two takes of the film.
fn shown() -> [Setting; 2] {
    let take = Setting {
        seed: 7,
        ground: Ground::DryGrass,
        sky: Sky::Clear,
        weather: Weather::Dry,
        sun_up: 0.84,
        sun_right: 0.59,
        wind_rad: 0.03,
        exposure: 1.0,
        crated: 190,
        arm: false,
    };
    [
        take,
        Setting {
            seed: 11,
            ground: Ground::WhiteSheet,
            sky: Sky::Cloudy,
            crated: 130,
            exposure: 1.3,
            ..take
        },
    ]
}

fn film(args: &[String]) {
    let folder = PathBuf::from("target/mandarin-harvest");
    std::fs::create_dir_all(&folder).expect("create a folder");
    let (hz, samples) = (option(args, "--hz", 20.0), option(args, "--samples", 8));
    let mut first = 0;
    for setting in shown() {
        let episode = Episode::act(setting, 1, hz);
        all(episode.frames.len(), |k| {
            let path = folder.join(format!("frame-{:04}.png", first + k));
            // Goes on where it was stopped.
            if path.exists() {
                return;
            }
            let shot = episode.shoot(k, [640, 360], samples);
            let labels = Labels::of(&episode, &episode.frames[k], &shot);
            let (size, data) = sheet(&shot, &labels);
            let half = path.with_extension("part");
            write_png(&half, size, &data);
            std::fs::rename(half, path).expect("name a frame");
        });
        first += episode.frames.len();
    }
    println!("{first} frames in {}", folder.display());
}

/// Plays a take and checks that fruit gets from the tree into the crate, and
/// that the labels say so.
fn smoke() {
    let episode = Episode::act(shown()[0], 2, 10.0);
    assert_eq!(episode.picks.len(), 2);
    let frames = &episode.frames;
    let end = &frames[frames.len() - 1];
    assert_eq!(end.gone.len(), 2);
    assert_eq!(end.lying.len(), end.before + 2);
    for fruit in &end.lying {
        let at = fruit.place.translation;
        assert!(at.y > 0.0 && at.y < INNER_M.y, "{fruit:?}");
        assert!(at.x.abs() < 0.5 * INNER_M.x && at.z.abs() < 0.5 * INNER_M.z);
    }
    let cut = frames.iter().position(|frame| frame.moment.cut);
    let cut = cut.expect("the stalk is cut");
    assert!(episode.off_grip_m(&frames[cut]) < 1.0e-6);
    let sizes = all(3, |n| {
        let k = [0, cut - 6, cut + 20][n];
        let shot = episode.shoot(k, [160, 90], 2);
        let labels = Labels::of(&episode, &frames[k], &shot);
        let target = frames[k].target as u32 + 1;
        let label = labels.fruits.iter().find(|label| label.number == target);
        let label = label.expect("the target is in the picture");
        println!(
            "frame {k}: {} fruits, the target shows by {:.0} % at {:.2} m, cut at {:?}",
            labels.fruits.len(),
            100.0 * label.shows,
            label.middle_m[2],
            labels.cut,
        );
        assert_eq!(labels.cut.is_some(), k < cut);
        assert_eq!(labels.cut, label.cut);
        label.pixels
    });
    assert!(sizes[1] > 10 * sizes[0], "{sizes:?}");
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let has = |name: &str| args.iter().any(|arg| arg == name);
    if has("--dataset") {
        let folder: PathBuf = option(&args, "--dataset", PathBuf::from("target/mandarins"));
        dataset(&folder, &args);
    } else if has("--serve") {
        let wide: u32 = option(&args, "--width", 384);
        let setting = Setting {
            arm: has("--arm"),
            ..Setting::of(option(&args, "--seed", 1)).under(weather(&args))
        };
        eye::serve(
            setting,
            [wide, wide * 9 / 16],
            option(&args, "--samples", 6),
        );
    } else if has("--film") {
        film(&args);
    } else {
        smoke();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tree::{foliage, Pushing, Tree};

    #[test]
    fn the_same_seed_grows_the_same_tree() {
        let (a, b, other) = (Tree::grow(3), Tree::grow(3), Tree::grow(4));
        assert_eq!(a.wood, b.wood);
        assert_eq!(a.fruits.len(), b.fruits.len());
        assert_ne!(a.wood, other.wood);
        assert!(a.fruits.len() > 60, "{}", a.fruits.len());
    }

    #[test]
    fn leaves_make_way() {
        let tree = Tree::grow(3);
        let from = tree.fruits[0].at;
        let line = (from, from + Vec3::Z * 0.4, 0.05);
        let inside = |pushing: &Pushing| {
            let mesh = foliage(&tree.leaves, from, 0.0, 0.0, pushing);
            let deep = mesh.positions.iter().filter(|p| {
                let p = Vec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
                limb::distance(p, line.0, line.1).0 < 0.03
            });
            deep.count()
        };
        let (before, after) = (inside(&Pushing::default()), inside(&Pushing(vec![line])));
        assert!(after * 3 < before, "{after} of {before}");
    }

    #[test]
    fn a_hand_comes_to_most_fruits_past_the_twigs() {
        let struck: Vec<usize> = all(12, |k| {
            pick::plan(&Tree::grow(k as u64 + 1), 2)
                .iter()
                .map(|pick| pick.struck)
                .collect::<Vec<_>>()
        })
        .concat();
        println!("{struck:?}");
        assert_eq!(struck.len(), 24);
        assert!(
            struck.iter().filter(|n| **n == 0).count() > 12,
            "{struck:?}"
        );
    }

    #[test]
    fn a_planned_grip_holds_and_a_bad_one_does_not() {
        let tree = Tree::grow(3);
        let fruit = &tree.fruits[0];
        for dip in [0.1, 0.2, 0.32] {
            let hand = pick::Stand::holding(fruit.at, 0.1, dip);
            let verdict = judge::Verdict::of(&tree, &[], &hand).expect("a fruit");
            println!("{verdict:?}");
            for (along, axis) in [("side", Vec3::X), ("up", Vec3::Y), ("back", Vec3::Z)] {
                let goes: Vec<i32> = (-24..=24)
                    .filter(|mm| {
                        let mut hand = hand;
                        hand.at += hand.rotation() * axis * (f64::from(*mm) * 0.001);
                        judge::Verdict::of(&tree, &[], &hand)
                            .is_some_and(|v| v.outcome().holds && !v.hurts())
                    })
                    .collect();
                println!("  {along}: {:?} to {:?} mm", goes.first(), goes.last());
                assert!(goes.contains(&0), "{dip} {along}");
                assert!(goes.len() < 49, "{dip} {along}");
            }
        }
    }

    #[test]
    fn stills_are_the_same_for_the_same_seed_and_mostly_before_the_cut() {
        let still = || {
            let mut episode = Episode::act(shown()[1], 1, 4.0);
            episode.scatter(40);
            episode.frames
        };
        let (frames, again) = (still(), still());
        assert_eq!(frames.len(), 40);
        for (a, b) in frames.iter().zip(&again) {
            assert_eq!(a.moment.stand.at, b.moment.stand.at);
        }
        assert!(frames.iter().filter(|frame| !frame.moment.cut).count() > 20);
    }

    #[test]
    fn it_rains_or_snows_only_when_it_is_told_to() {
        let count = |weather: Weather| {
            let episode = Episode::act(shown()[0].under(weather), 1, 1.0);
            let of = || {
                let shot = episode.shoot(2, [160, 90], 2);
                Labels::of(&episode, &episode.frames[2], &shot).classes
            };
            let classes = of();
            assert_eq!(classes, of(), "{weather:?}");
            let fallen = classes.iter().filter(|c| **c == Class::Weather as u8);
            fallen.count()
        };
        let [dry, rain, snow] = [Weather::Dry, Weather::Rain, Weather::Snow].map(count);
        println!("{rain} pixels of rain, {snow} of snow");
        assert_eq!(dry, 0);
        assert!(rain > 0 && snow > 50, "{rain} {snow}");
    }

    #[test]
    fn a_report_is_played_again() {
        let tree = Tree::grow(3);
        let fruit = &tree.fruits[0];
        let grip = pick::Stand::holding(fruit.at, 0.1, 0.2);
        let way = |back: f64| {
            let at = grip.at + grip.rotation() * Vec3::Z * back;
            [at.x, at.y, at.z, grip.turn, grip.dip]
        };
        let told = |grips: bool| {
            let tries = json!([{ "ways": [way(0.4), way(0.1), way(0.0)], "grips": grips }]);
            let report = json!({ "seed": 3, "weather": "snow", "tries": tries });
            eye::replay(&report.to_string(), 5.0)
        };
        let (picked, turned) = (told(true), told(false));
        assert_eq!(picked.setting.weather, Weather::Snow);
        let last = |episode: &Episode| {
            let end = &episode.frames[episode.frames.len() - 1];
            (end.gone.clone(), end.lying.len() - end.before)
        };
        assert_eq!(last(&picked), (vec![picked.picks[0].fruit], 1));
        assert_eq!(last(&turned), (vec![], 0));
    }

    #[test]
    fn fruit_gets_into_the_crate() {
        smoke();
    }
}
