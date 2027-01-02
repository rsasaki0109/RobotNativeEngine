//! A cart with an arm harvests ripe trusses of cherry tomatoes in the greenhouse of
//! example 182, with nothing but the color pictures of the camera on its hand: it holds
//! the stalk of a truss, cuts it, and lays the truss into a tray. Trusses swing as they
//! are carried, and give way to hand and arm.
//!
//! ```text
//! cargo run --release -p truss_harvest --example 183_truss_harvest -- --smoke
//! cargo run --release -p truss_harvest --example 183_truss_harvest -- --dataset target/trusses --seed 1001 --houses 2 --stills 40
//! python3 examples/183_truss_harvest/pick_trusses.py target/release/examples/183_truss_harvest MODEL.pt target/reports --seeds 2001
//! cargo run --release -p truss_harvest --example 183_truss_harvest -- --replay target/reports/house-02001.json --film target/truss-film
//! ```
//!
//! The world is y-up and in meters, the aisle goes along z, and the row that is picked is
//! on the side of +x.

mod arm;
mod eye;
mod farm;
#[path = "../181_mandarin_harvest/form.rs"]
#[allow(dead_code)] // Other examples need more of it.
mod form;
#[path = "../182_growing_crop/growth.rs"]
#[allow(dead_code)]
mod growth;
mod hand;
#[path = "../182_growing_crop/house.rs"]
#[allow(dead_code)]
mod house;
mod job;
#[path = "../181_mandarin_harvest/limb.rs"]
mod limb;
#[path = "../181_mandarin_harvest/paint.rs"]
#[allow(dead_code)]
mod paint;
#[path = "../182_growing_crop/plant.rs"]
#[allow(dead_code)]
mod plant;
#[path = "../182_growing_crop/scene.rs"]
#[allow(dead_code)]
mod scene;
#[path = "../181_mandarin_harvest/truck.rs"]
#[allow(dead_code)]
mod truck;
mod vine;

use arm::AHEAD;
use farm::{hold_at, Farm, Rig, Setting, ZONE};
use form::Chance;
use hand::{Stand, OPEN_M};
use job::Job;
use rne_math::Vec3;
use serde_json::{json, Value};
use std::io::BufWriter;
use std::path::{Path, PathBuf};

/// The value after an option, or `other`.
fn option<T: std::str::FromStr>(args: &[String], name: &str, other: T) -> T {
    args.iter()
        .position(|arg| arg == name)
        .and_then(|k| args.get(k + 1))
        .and_then(|value| value.parse().ok())
        .unwrap_or(other)
}

fn write_picture(path: &Path, shot: &farm::Shot) -> std::io::Result<()> {
    let size = [shot.camera.width, shot.camera.height];
    let file = BufWriter::new(std::fs::File::create(path)?);
    let mut encoder = png::Encoder::new(file, size[0], size[1]);
    encoder.set_color(png::ColorType::Rgb);
    let mut writer = encoder.write_header()?;
    let colors = shot.output.color.rgba8.chunks_exact(4);
    let rgb: Vec<u8> = colors.flat_map(|p| [p[0], p[1], p[2]]).collect();
    Ok(writer.write_image_data(&rgb)?)
}

/// Somewhere a hand may look from: into the row, or on its way to a truss.
fn still(farm: &Farm, chance: &mut Chance) -> (Stand, bool, Option<usize>) {
    let ripe: Vec<usize> = (0..farm.vines.len())
        .filter(|k| farm.vines[*k].ripe())
        .collect();
    if chance.is(0.35) || ripe.is_empty() {
        let stand = Stand {
            at: Vec3::new(
                chance.within(0.05, 0.25),
                chance.within(0.8, 1.25),
                chance.within(ZONE[0], ZONE[1]),
            ),
            turn: AHEAD + chance.within(-0.3, 0.3),
            dip: chance.within(-0.1, 0.35),
        };
        return (stand, false, None);
    }
    // Trusses that are not ripe are to be known as well.
    let k = if chance.is(0.85) {
        ripe[chance.one_of(ripe.len())]
    } else {
        chance.one_of(farm.vines.len())
    };
    let back = chance.within(0.02, 0.36);
    let grip = Stand::holding(
        hold_at(&farm.vines[k]),
        AHEAD + chance.within(-0.6, 0.6),
        chance.within(-0.1, 0.35),
    );
    let wide = 0.02 + 0.3 * back;
    let by = Vec3::new(chance.within(-wide, wide), chance.within(-wide, wide), back);
    (grip.moved(grip.rotation() * by), back < 0.2, Some(k))
}

/// Writes pictures with what is true in them, for a network to learn from.
fn dataset(folder: &Path, args: &[String]) -> std::io::Result<()> {
    let wide: u32 = option(args, "--width", 384);
    let (first, houses) = (option(args, "--seed", 1001), option(args, "--houses", 1));
    let (stills, samples) = (option(args, "--stills", 30), option(args, "--samples", 6));
    for seed in first..first + houses {
        let farm = Farm::new(Setting::of(seed));
        let mut chance = Chance::new(seed, 62);
        let folder = folder.join(format!("episode-{seed:05}"));
        std::fs::create_dir_all(&folder)?;
        let trusses = farm.now();
        let mut frames = Vec::new();
        for k in 0..stills {
            let (stand, open, target) = still(&farm, &mut chance);
            let rig = Rig {
                arm: None,
                stand,
                half_gap_m: if open { OPEN_M } else { 0.0015 },
                blades_m: OPEN_M,
            };
            let take = ([wide, wide * 9 / 16], samples, seed << 16 ^ k);
            let shot = farm.shoot(&rig, &trusses, None, take);
            write_picture(&folder.join(format!("rgb-{k:04}.png")), &shot)?;
            frames.push(farm.labels(&shot, target));
        }
        let text = serde_json::to_string(&json!({ "seed": seed, "frames": frames }))?;
        std::fs::write(folder.join("episode.json"), text)?;
        println!("{}", folder.display());
    }
    Ok(())
}

/// Plays a harvest again and writes what one sees from the aisle as `frame-*.png`, and
/// through the camera of the hand as `hand-*.png`.
fn film(folder: &Path, replay: &Path, args: &[String]) -> std::io::Result<()> {
    let told: Value = serde_json::from_str(&std::fs::read_to_string(replay)?)?;
    let hz = option(args, "--hz", 10.0);
    let (from, until) = (option(args, "--from", 0.0), option(args, "--until", 1.0e9));
    let (wide, samples) = (option(args, "--width", 640), option(args, "--samples", 8));
    let farm = Farm::new(Setting::of(told["seed"].as_u64().unwrap_or(1)));
    let mut lent = eye::Lent::new(farm, Job::new(Some(hz)), [384, 216], 1);
    for asked in told["asked"].as_array().into_iter().flatten() {
        if lent.job.time_s < until {
            lent.answer(asked, false);
        }
    }
    std::fs::create_dir_all(folder)?;
    let grown: Vec<plant::Truss> = lent.farm.vines.iter().map(|v| v.truss.clone()).collect();
    let mut lines = String::new();
    let mut eye = 0.0;
    for (k, snap) in lent.job.film.iter().enumerate() {
        let shoulder = snap.rig.arm.map_or(Vec3::ZERO, |arm| arm.shoulder);
        // The onlooker follows the cart slowly.
        eye += if k == 0 {
            shoulder.z
        } else {
            (shoulder.z - eye) * 1.5 / hz
        };
        let time_s = k as f64 / hz;
        if !(from..until).contains(&time_s) {
            continue;
        }
        let mut trusses = grown.clone();
        for (n, truss) in &snap.moved {
            trusses[*n].clone_from(truss);
        }
        let at = Vec3::new(-0.30, 1.42, eye + 1.45);
        let view = scene::looking(at, Vec3::new(0.34, 0.72, eye + 0.05));
        let high = |wide: u32| [wide, wide * 9 / 16];
        let name = |what: &str| folder.join(format!("{what}-{k:05}.png"));
        let seen = Some((view, 50.0));
        let take = (high(wide), samples, k as u64);
        write_picture(
            &name("frame"),
            &lent.farm.shoot(&snap.rig, &trusses, seen, take),
        )?;
        let take = ([384, 216], samples.min(4), k as u64);
        write_picture(
            &name("hand"),
            &lent.farm.shoot(&snap.rig, &trusses, None, take),
        )?;
        lines += &format!(
            "{}\n",
            json!({"frame": k, "time_s": time_s, "doing": snap.doing})
        );
    }
    std::fs::write(folder.join("film.jsonl"), lines)
}

/// What there is to harvest, and how a truss hangs.
fn smoke(seed: u64) {
    let farm = Farm::new(Setting::of(seed));
    let ripe = farm.vines.iter().filter(|vine| vine.ripe());
    let (count, kg) = ripe.fold((0, 0.0), |(n, kg), vine| (n + 1, kg + vine.kg()));
    println!(
        "day {}: {count} of {} trusses beside the aisle are ripe, {kg:.2} kg",
        farm.setting.day,
        farm.vines.len()
    );
}

/// Goes for every ripe truss by where it truly is: what arm and hand can do at best.
fn by_truth(farm: Farm, most: usize) -> Value {
    let words = |s: &Stand| json!([s.at.x, s.at.y, s.at.z, s.turn, s.dip]);
    let ripe: Vec<usize> = (0..farm.vines.len())
        .filter(|k| farm.vines[*k].ripe() && job::in_zone(hold_at(&farm.vines[*k]).z))
        .collect();
    let seed = farm.setting.seed;
    let mut lent = eye::Lent::new(farm, Job::new(None), [384, 216], 6);
    let (mut asked, mut came) = (Vec::new(), Vec::new());
    let mut ask = |lent: &mut eye::Lent, what: Value| {
        let (answer, _) = lent.answer(&what, false);
        asked.push(what);
        answer
    };
    for k in ripe.into_iter().take(most) {
        let at = hold_at(&lent.farm.vines[k]);
        let look = Stand {
            at: Vec3::new(0.16, at.y + 0.26, at.z),
            turn: AHEAD,
            dip: 0.15,
        };
        let answer = ask(&mut lent, json!({ "look": words(&look) }));
        let way = [
            (0.0, 0.1),
            (0.3, 0.1),
            (-0.3, 0.1),
            (0.0, 0.25),
            (0.45, 0.2),
            (-0.45, 0.2),
        ]
        .into_iter()
        .map(|(turn, dip)| {
            let grip = Stand::holding(at, AHEAD + turn, dip);
            let near = grip.moved(grip.rotation() * Vec3::new(0.0, 0.015, 0.16));
            [near, grip]
        })
        .find(|ways| lent.job.can(ways));
        let Some([near, grip]) = way else {
            println!("{k} {at:.2?} looked {} and cannot", answer["reached"]);
            continue;
        };
        let way = json!({"look": words(&near), "open": true, "then": [words(&grip)]});
        let answer = ask(&mut lent, way);
        if answer["touched"].is_string() {
            println!("{k} {at:.2?} ran into {}", answer["touched"]);
            ask(&mut lent, json!({ "leave": true }));
            continue;
        }
        let answer = ask(&mut lent, json!({ "grip": words(&grip) }));
        came.push(answer["truth"].clone());
        let t = &answer["truth"];
        println!(
            "{k} {at:.2?} {:.1} s cut {} tray {} also {} holds {:.1} others {:.1} own {:.1}",
            lent.job.time_s,
            t["cut"],
            t["in_tray"],
            t["also_cut"],
            t["jaws_held_n"].as_f64().unwrap_or(0.0),
            t["others_pressed_n"].as_f64().unwrap_or(0.0),
            t["own_pressed_n"].as_f64().unwrap_or(0.0)
        );
    }
    json!({ "seed": seed, "asked": asked, "came": came })
}

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let seed = option(&args, "--seed", 2001);
    let given = |name: &str| {
        let folder: String = option(&args, name, String::new());
        (!folder.is_empty()).then(|| PathBuf::from(folder))
    };
    if let Some(folder) = given("--dataset") {
        return dataset(&folder, &args);
    }
    if let (Some(folder), Some(replay)) = (given("--film"), given("--replay")) {
        return film(&folder, &replay, &args);
    }
    if args.iter().any(|arg| arg == "--serve") {
        let wide: u32 = option(&args, "--width", 384);
        let farm = Farm::new(Setting::of(seed));
        let size = [wide, wide * 9 / 16];
        let mut lent = eye::Lent::new(farm, Job::new(None), size, option(&args, "--samples", 6));
        return lent.serve();
    }
    if args.iter().any(|arg| arg == "--truth") {
        let told = by_truth(Farm::new(Setting::of(seed)), option(&args, "--most", 100));
        let report = given("--report");
        return report.map_or(Ok(()), |file| std::fs::write(file, told.to_string()));
    }
    smoke(seed);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vine::{run, Tray};

    fn no_tray() -> Tray {
        Tray {
            floor: Vec3::new(0.0, -50.0, 0.0),
            size: Vec3::splat(0.1),
            speed: Vec3::ZERO,
        }
    }

    #[test]
    fn a_truss_hangs_as_it_grew_and_swings_back_when_it_is_pushed() {
        let mut farm = Farm::new(Setting::of(5));
        let ripe = (0..farm.vines.len()).find(|k| farm.vines[*k].ripe());
        let mut vines = vec![farm.vines.swap_remove(ripe.expect("a ripe one"))];
        let grown = vines[0].at.clone();
        vines[0].wake();
        run(&mut vines, &[], &no_tray(), 4000);
        let off = |vine: &vine::Vine| {
            let moved = vine.at.iter().zip(&grown).map(|(a, b)| (*a - *b).length());
            moved.fold(0.0, f64::max)
        };
        assert!(off(&vines[0]) < 1.0e-6, "{}", off(&vines[0]));
        // Every point of its lower part is a centimeter aside.
        for p in &mut vines[0].at[10..] {
            p.z += 0.01;
        }
        vines[0].wake();
        let (mut other_side, tip) = (0.0_f64, vines[0].points() - 1);
        for _ in 0..30 {
            run(&mut vines, &[], &no_tray(), 2000);
            other_side = other_side.min((vines[0].at[tip] - grown[tip]).z);
        }
        assert!(other_side < -0.005, "{other_side}");
        assert!(off(&vines[0]) < 0.006, "{}", off(&vines[0]));
    }

    /// With the true place of its stalk, a truss is cut, carried and laid down, and what
    /// holds it takes its weight and no more than friction gives.
    #[test]
    fn the_arm_cuts_ripe_trusses_and_lays_them_into_the_tray() {
        let told = by_truth(Farm::new(Setting::of(2002)), 3);
        let came = told["came"].as_array().expect("trusses");
        assert_eq!(came.len(), 3);
        for truth in came {
            assert!(truth["ripe"] == true && truth["in_tray"] == true, "{truth}");
            let holds = truth["jaws_held_n"].as_f64().expect("a force");
            assert!((1.5..10.0).contains(&holds), "{holds}");
        }
    }
}
