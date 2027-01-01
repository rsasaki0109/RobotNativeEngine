//! Lends the hand to a program that has only the camera: it says where the hand
//! goes, gets color pictures back, and feels whether it holds something. What
//! was true goes into the same answers under `truth`, to keep score with.

use crate::episode::{shoot, Episode, Frame, Setting};
use crate::grove::Grove;
use crate::judge::Verdict;
use crate::pick::{Moment, Phase, Pick, Stand};
use crate::pile::Pile;
use crate::weather::Weather;
use rne_math::Vec3;
use serde_json::{json, Value};
use std::io::{BufRead, Write};

/// Takes a stand from `[x, y, z, turn, dip]`.
fn stand(value: &Value) -> Option<Stand> {
    let x: Vec<f64> = value.as_array()?.iter().filter_map(Value::as_f64).collect();
    let [x, y, z, turn, dip] = x[..] else {
        return None;
    };
    Some(Stand {
        at: Vec3::new(x, y, z),
        turn,
        dip,
    })
}

fn told(verdict: Option<&Verdict>) -> Value {
    let Some(v) = verdict else {
        return Value::Null;
    };
    json!({
        "fruit": v.fruit + 1,
        "off_m": v.off_m.to_array(),
        "between_fingers": v.holds,
        "stub_m": v.stub_m,
        "blade_in_peel_m": v.peel_m,
        "hurts": v.hurts(),
        "struck_twigs": v.struck.twigs,
        "thickest_twig_m": 2.0 * v.struck.thickest_m,
        "struck_fruits": v.struck.fruits,
    })
}

/// Answers a line of JSON with a line of JSON, until there are no more.
/// `{"look": stand, "time_s": t, "blades_rad": b}` also gets the picture, three
/// bytes a pixel, after its line; `{"grip": stand}` closes the hand there.
pub(crate) fn serve(setting: Setting, size: [u32; 2], samples: u32) {
    let grove = Grove::new(&setting);
    let lying = Pile::new(setting.seed, setting.crated).lying();
    let mut gone = Vec::new();
    let (mut looks, mut out) = (0_u64, std::io::stdout().lock());
    for line in std::io::stdin().lock().lines() {
        let line = line.expect("read a line");
        let asked: Value = serde_json::from_str(&line).expect("a line of JSON");
        let number = |name: &str, other: f64| asked[name].as_f64().unwrap_or(other);
        if let Some(stand) = stand(&asked["look"]) {
            let now = Frame {
                time_s: number("time_s", 0.0),
                moment: Moment {
                    stand,
                    half_gap_m: crate::hand::OPEN_M,
                    blades_rad: number("blades_rad", 0.02),
                    phase: Phase::Look,
                    cut: false,
                    let_go: false,
                },
                target: 0,
                gone: gone.clone(),
                crated: Vec::new(),
                held: None,
                before: lying.len(),
                lying: lying.clone(),
            };
            let light = setting.light(samples, setting.seed ^ looks << 20);
            looks += 1;
            let shot = shoot(&grove, &now, light, size);
            let rgb: Vec<u8> = shot
                .output
                .color
                .rgba8
                .chunks_exact(4)
                .flat_map(|p| [p[0], p[1], p[2]])
                .collect();
            writeln!(out, "{}", json!({ "size_px": size })).expect("answer");
            out.write_all(&rgb).expect("answer");
        } else {
            let stand = stand(&asked["grip"]).expect("a stand to look or to grip from");
            let verdict = Verdict::of(&grove.tree, &gone, &stand);
            let came = verdict.map(|verdict| verdict.outcome());
            if let Some(came) = came.filter(|came| came.cuts) {
                gone.push(came.fruit);
            }
            let holds = came.is_some_and(|came| came.holds);
            let answer = json!({ "holds": holds, "truth": told(verdict.as_ref()) });
            writeln!(out, "{answer}").expect("answer");
        }
        out.flush().expect("answer");
    }
}

/// Plays again what such a program did: `{"seed": n, "weather": name, "tries": [{"ways":
/// [stand, ...], "grips": bool}, ...]}`, the last stand being where it grips.
pub(crate) fn replay(text: &str, frames_hz: f64) -> Episode {
    let told: Value = serde_json::from_str(text).expect("JSON");
    let weather = told["weather"].as_str().and_then(Weather::named);
    let setting =
        Setting::of(told["seed"].as_u64().expect("a seed")).under(weather.unwrap_or(Weather::Dry));
    let grove = Grove::new(&setting);
    let tries = told["tries"].as_array().expect("tries");
    let ways = |k: usize| -> Vec<Stand> {
        let ways = tries[k]["ways"].as_array().expect("ways");
        ways.iter().filter_map(stand).collect()
    };
    let (mut gone, mut crated, mut picks) = (Vec::new(), 0, Vec::new());
    for k in 0..tries.len() {
        let along = ways(k);
        let grip = along.last().expect("a stand");
        let grips = tries[k]["grips"].as_bool() == Some(true);
        let verdict = Verdict::of(&grove.tree, &gone, grip).filter(|_| grips);
        let came = verdict.map(|verdict| verdict.outcome());
        let next = if k + 1 < tries.len() {
            ways(k + 1)
        } else {
            ways(k)
        }[0];
        picks.push(Pick::along(
            &grove.tree,
            &along,
            (came, grips),
            next,
            crated,
        ));
        if let Some(came) = came.filter(|came| came.cuts) {
            gone.push(came.fruit);
            crated += usize::from(came.holds);
        }
    }
    Episode::play(setting, grove, picks, frames_hz)
}
