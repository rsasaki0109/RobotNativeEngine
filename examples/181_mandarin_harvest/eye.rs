//! Lends the hand to a program that has only the camera: it says where the hand
//! goes, gets color pictures back, and feels whether it holds something. What
//! was true goes into the same answers under `truth`, to keep score with.

use crate::arm::{station, Ride};
use crate::episode::{shoot, Episode, Frame, Setting};
use crate::grove::Grove;
use crate::hand::GRIP;
use crate::judge::Verdict;
use crate::pick::{Moment, Outcome, Phase, Pick, Stand, Way, STEP_S};
use crate::pile::Pile;
use crate::tree::Tree;
use crate::weather::Weather;
use crate::work::{even, Work};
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

/// A deck drives this fast.
const DRIVE_M_S: f64 = 0.35;

/// Words for a stand.
fn words(stand: &Stand) -> Value {
    json!([stand.at.x, stand.at.y, stand.at.z, stand.turn, stand.dip])
}

/// The arm between the program and the hand: it goes where it is told if it can,
/// and stops where something presses on it or does not give way.
struct Rider(Work);

impl Rider {
    /// Goes back to look at the tree from here.
    fn begin(&mut self, tree: &Tree, stand: Stand) -> Value {
        let way = |shoulder: Vec3| Way {
            stand,
            took_s: STEP_S,
            shoulder: Some(shoulder),
            open: false,
        };
        // Where the arm gets to from where it is, or else anywhere.
        let comes = |shoulder: Vec3| self.0.comes(tree, way(shoulder));
        let found = station(None, &[stand], 0, None, comes);
        let found = found.or_else(|| station(None, &[stand], 0, None, |_| true));
        let Some(shoulder) = found else {
            return json!({ "reached": false });
        };
        let way = way(shoulder);
        let struck = self.0.begin(tree, way).map(|(_, what)| what);
        json!({
            "reached": true, "shoulder": shoulder.to_array(), "took_s": STEP_S,
            "struck_before": struck,
        })
    }

    /// The way to this stand with the shoulder there at the end.
    fn way_to(&self, stand: Stand, shoulder: Vec3, open: bool) -> Way {
        let last = self.0.ways[self.0.ways.len() - 1];
        let far = last.shoulder.map_or(0.0, |at| (at - shoulder).length());
        Way {
            stand,
            took_s: even((1.9 * far / DRIVE_M_S).max(STEP_S)),
            shoulder: Some(shoulder),
            open,
        }
    }

    /// Where the shoulder is to be for these stands, so that the arm can also bring
    /// a fruit into the crate and come back.
    fn station(&self, tree: &Tree, ahead: &[Stand]) -> Option<Vec3> {
        let done = &self.0.ways;
        let (first, last) = (done.first()?, done.last()?);
        let now = last.shoulder.filter(|_| done.len() > 1);
        let came = Outcome {
            fruit: 0,
            cuts: true,
            holds: true,
            struck: 0,
        };
        let home = first.shoulder.map(|at| (first.stand, at));
        let crated = self.0.crated_before();
        station(now, ahead, crated, home, |shoulder| {
            let mut ways = done.clone();
            ways.push(self.way_to(ahead[0], shoulder, false));
            ways.extend(ahead[1..].iter().map(|stand| Way {
                stand: *stand,
                took_s: STEP_S,
                shoulder: Some(shoulder),
                open: false,
            }));
            let pick = Pick::along(tree, &ways, (Some(came), true), ways[0], crated);
            Ride::of(&pick, self.0.from, pick.long_s).is_some()
        })
    }

    /// Goes on to this stand, and is to go to these afterwards.
    fn go(&mut self, tree: &Tree, (stand, open): (Stand, bool), then: &[Stand]) -> Value {
        let ahead: Vec<Stand> = std::iter::once(stand).chain(then.iter().copied()).collect();
        let Some(shoulder) = self.station(tree, &ahead) else {
            return json!({ "reached": false });
        };
        let way = self.way_to(stand, shoulder, open);
        let bump = self.0.go(tree, way, true);
        let way = self.0.ways[self.0.ways.len() - 1];
        let mut answer = json!({
            "reached": true, "took_s": way.took_s, "open": open,
            "shoulder": way.shoulder.map(|at| at.to_array()),
        });
        let grip = ahead[ahead.len() - 1].pose().transform_point(GRIP);
        if let Some((k, at, moved_m)) = self.0.swing.nearest(tree, grip) {
            answer["truth"] = json!({
                "fruit": k + 1, "off_m": (at - grip).length(), "moved_m": moved_m,
            });
        }
        if let Some((_, what)) = bump {
            answer["touched"] = json!(what);
            answer["stopped"] = words(&way.stand);
        }
        answer
    }

    /// Closes the hand, or not, and comes back.
    fn end(&mut self, tree: &Tree, grips: bool) -> Value {
        let crated = self.0.crated.len();
        let struck = self.0.end(tree, grips).map(|(_, what)| what);
        let (swing, felt) = (&self.0.swing, self.0.swing.felt);
        let mut truth = told(swing.before_grip.as_ref());
        if grips && truth.is_object() {
            let at_cut = swing.at_cut.as_ref();
            truth["stub_m"] = json!(at_cut.and_then(|v| v.stub_m));
            truth["blade_in_peel_m"] = json!(at_cut.map(|v| v.peel_m));
            truth["hurts"] = json!(at_cut.is_some_and(Verdict::hurts));
            truth["between_fingers"] = json!(at_cut.is_some_and(|v| v.holds));
            truth["cut_off"] = json!(self.0.has_cut());
        }
        json!({
            "holds": self.0.crated.len() > crated,
            "struck_back": struck,
            "truth": truth,
            "felt": {
                "other_fruit_n": felt.fruit_n, "twig_n": felt.twig_n, "strain": felt.strain,
                "grip_n": felt.grip_n, "squeezed_m": felt.squeezed_m,
            },
        })
    }
}

/// Lends the hand to a program.
struct Lent {
    setting: Setting,
    grove: Grove,
    gone: Vec<usize>,
    lying: Vec<crate::pile::Lying>,
    looks: u64,
    rider: Option<Rider>,
    size: [u32; 2],
    samples: u32,
}

impl Lent {
    /// What the camera sees from here.
    fn picture(&mut self, stand: Stand, time_s: f64, blades_rad: f64) -> Vec<u8> {
        let arm = self.rider.as_ref().map(|rider| &rider.0);
        let lying = arm.map_or_else(|| self.lying.clone(), |work| work.pile.lying());
        let now = Frame {
            time_s,
            moment: Moment {
                stand,
                half_gap_m: crate::hand::OPEN_M,
                blades_rad,
                phase: Phase::Look,
                cut: false,
                let_go: false,
            },
            arm: None,
            bent: arm.map(|work| work.swing.bent()),
            target: 0,
            gone: arm.map_or_else(|| self.gone.clone(), |work| work.swing.gone.clone()),
            crated: arm.map_or_else(Vec::new, |work| work.crated.clone()),
            held: None,
            before: arm.map_or(lying.len(), |work| work.before),
            lying,
        };
        let light = self
            .setting
            .light(self.samples, self.setting.seed ^ self.looks << 20);
        self.looks += 1;
        let shot = shoot(&self.grove, &now, light, self.size, None);
        let colors = shot.output.color.rgba8.chunks_exact(4);
        colors.flat_map(|p| [p[0], p[1], p[2]]).collect()
    }

    /// Closes the hand here.
    fn grip(&mut self, stand: Stand) -> Value {
        if let Some(rider) = &mut self.rider {
            let mut answer = rider.go(&self.grove.tree, (stand, true), &[]);
            if answer["reached"] == false || answer["touched"].is_string() {
                answer["holds"] = json!(false);
                return answer;
            }
            let came = rider.end(&self.grove.tree, true);
            for (name, value) in came.as_object().into_iter().flatten() {
                answer[name] = value.clone();
            }
            return answer;
        }
        let verdict = Verdict::of(&self.grove.tree, &self.gone, &stand);
        let came = verdict.map(|verdict| verdict.outcome());
        if let Some(came) = came.filter(|came| came.cuts) {
            self.gone.push(came.fruit);
        }
        json!({
            "holds": came.is_some_and(|came| came.holds),
            "truth": told(verdict.as_ref()),
        })
    }

    /// What is to be told, and the picture if one was asked for.
    fn answer(&mut self, asked: &Value) -> (Value, Vec<u8>) {
        let number = |name: &str, other: f64| asked[name].as_f64().unwrap_or(other);
        let all = |value: &Value| -> Vec<Stand> {
            value
                .as_array()
                .map_or_else(Vec::new, |ways| ways.iter().filter_map(stand).collect())
        };
        if asked["can"].is_array() {
            let can = self.rider.as_ref().is_none_or(|rider| {
                rider
                    .station(&self.grove.tree, &all(&asked["can"]))
                    .is_some()
            });
            return (json!({ "can": can }), Vec::new());
        }
        if asked["leave"].is_boolean() {
            let tree = &self.grove.tree;
            let rider = self.rider.as_mut();
            let answer = rider.map_or_else(|| json!({}), |rider| rider.end(tree, false));
            return (answer, Vec::new());
        }
        let Some(at) = stand(&asked["look"]) else {
            let at = stand(&asked["grip"]).expect("a stand to look or to grip from");
            return (self.grip(at), Vec::new());
        };
        let then = all(&asked["then"]);
        let tree = &self.grove.tree;
        let mut answer = match &mut self.rider {
            Some(rider) if then.is_empty() => rider.begin(tree, at),
            Some(rider) => rider.go(tree, (at, number("blades_rad", 0.0) > 0.1), &then),
            None => json!({ "reached": true }),
        };
        if answer["reached"] == false || answer["touched"].is_string() {
            return (answer, Vec::new());
        }
        answer["size_px"] = json!(self.size);
        let rgb = self.picture(at, number("time_s", 0.0), number("blades_rad", 0.02));
        (answer, rgb)
    }
}

/// Answers a line of JSON with a line of JSON, until there are no more.
///
/// `{"look": stand, "time_s": t, "blades_rad": b}` also gets the picture, three
/// bytes a pixel, after its line, if the answer has a `size_px`; `{"grip": stand}`
/// closes the hand there. With an arm, `"then": [stand, ...]` says where the hand is
/// to go afterwards, without it a look is the first of a new try; `{"leave": true}`
/// gives a try up, and `{"can": [stand, ...]}` asks whether the arm gets there.
pub(crate) fn serve(setting: Setting, size: [u32; 2], samples: u32) {
    let mut lent = Lent {
        grove: Grove::new(&setting),
        gone: Vec::new(),
        lying: Pile::new(setting.seed, setting.crated).lying(),
        looks: 0,
        rider: setting.arm.then(|| Rider(Work::new(&setting, None))),
        setting,
        size,
        samples,
    };
    let mut out = std::io::stdout().lock();
    for line in std::io::stdin().lock().lines() {
        let line = line.expect("read a line");
        let asked: Value = serde_json::from_str(&line).expect("a line of JSON");
        let (answer, rgb) = lent.answer(&asked);
        writeln!(out, "{answer}").expect("answer");
        out.write_all(&rgb).expect("answer");
        out.flush().expect("answer");
    }
}

/// Plays again what such a program did: `{"seed": n, "weather": name, "tries": [{"ways":
/// [stand, ...], "grips": bool}, ...]}`, the last stand being where it grips. With
/// `"arm": true` each try also has the `shoulders` and `took_s` of its ways, and whether
/// the blades were `open`.
pub(crate) fn replay(text: &str, frames_hz: f64) -> Episode {
    let told: Value = serde_json::from_str(text).expect("JSON");
    let weather = told["weather"].as_str().and_then(Weather::named);
    let setting = Setting {
        arm: told["arm"].as_bool() == Some(true),
        ..Setting::of(told["seed"].as_u64().expect("a seed"))
    };
    let setting = setting.under(weather.unwrap_or(Weather::Dry));
    let grove = Grove::new(&setting);
    let tries = told["tries"].as_array().expect("tries");
    let ways = |k: usize| -> Vec<Way> {
        let ways = tries[k]["ways"].as_array().expect("ways");
        let shoulder = |n: usize| {
            let at = tries[k]["shoulders"][n].as_array()?;
            let at: Vec<f64> = at.iter().filter_map(Value::as_f64).collect();
            Some(Vec3::from_slice(&at))
        };
        let ways = ways.iter().filter_map(stand).enumerate();
        ways.map(|(n, stand)| Way {
            stand,
            took_s: tries[k]["took_s"][n].as_f64().unwrap_or(STEP_S),
            shoulder: shoulder(n),
            open: tries[k]["open"][n].as_bool() == Some(true),
        })
        .collect()
    };
    let grips = |k: usize| tries[k]["grips"].as_bool() == Some(true);
    if setting.arm {
        let mut work = Work::new(&setting, Some(frames_hz));
        for k in 0..tries.len() {
            let along = ways(k);
            work.begin(&grove.tree, along[0]);
            for way in &along[1..] {
                work.go(&grove.tree, *way, false);
            }
            work.end(&grove.tree, grips(k));
        }
        if let Some(way) = work.ways.first().copied() {
            work.begin(&grove.tree, way);
        }
        return Episode {
            setting,
            grove,
            picks: work.picks,
            frames: work.frames,
            view: None,
        };
    }
    let (mut gone, mut crated, mut picks) = (Vec::new(), 0, Vec::new());
    for k in 0..tries.len() {
        let along = ways(k);
        let grip = along.last().expect("a stand").stand;
        let grips = grips(k);
        let verdict = Verdict::of(&grove.tree, &gone, &grip).filter(|_| grips);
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
