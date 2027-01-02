//! Lends the hand to a program that has only the camera: it says where the hand
//! goes, gets color pictures back, and feels whether it holds something. What
//! was true goes into the same answers under `truth`, to keep score with.

use crate::arm::{station, Follow, Ride};
use crate::episode::{shoot, Episode, Frame, Setting};
use crate::grove::Grove;
use crate::judge::Verdict;
use crate::pick::{Moment, Outcome, Phase, Pick, Stand, Way, STEP_S};
use crate::pile::Pile;
use crate::tree::Tree;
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

/// A deck drives this fast.
const DRIVE_M_S: f64 = 0.35;

/// What the hand has done since it began to look for a fruit.
type Done = (Vec<Way>, Option<Outcome>, bool);

/// The arm between the program and the hand: it goes where it is told if it can,
/// and stops where it touches something that does not give way.
struct Rider {
    ways: Vec<Way>,
    /// The joints as it began.
    from: Option<Follow>,
    crated: usize,
    /// What it did last, which ends where the next begins.
    before: Option<(Done, usize)>,
}

impl Rider {
    fn words(stand: &Stand) -> Value {
        json!([stand.at.x, stand.at.y, stand.at.z, stand.turn, stand.dip])
    }

    /// Where it began, with the shoulder there.
    fn home(&self) -> Option<(Stand, Vec3)> {
        let way = self.ways.first()?;
        Some((way.stand, way.shoulder?))
    }

    /// Goes back to look at the tree from here.
    fn begin(&mut self, tree: &Tree, stand: Stand) -> Value {
        let Some(shoulder) = station(None, &[stand], 0, None, |_| true) else {
            return json!({ "reached": false });
        };
        let way = Way {
            stand,
            took_s: STEP_S,
            shoulder: Some(shoulder),
        };
        if let Some(((ways, outcome, grips), crated)) = self.before.take() {
            let pick = Pick::along(tree, &ways, (outcome, grips), way, crated);
            self.from = Ride::of(&pick, self.from, pick.long_s).map(|ride| ride.end);
        }
        self.ways = vec![way];
        json!({ "reached": true, "shoulder": shoulder.to_array(), "took_s": STEP_S })
    }

    /// The way to this stand with the shoulder there at the end.
    fn way_to(&self, stand: Stand, shoulder: Vec3) -> Way {
        let last = self.ways[self.ways.len() - 1];
        let far = last.shoulder.map_or(0.0, |at| (at - shoulder).length());
        Way {
            stand,
            took_s: (1.9 * far / DRIVE_M_S).max(STEP_S),
            shoulder: Some(shoulder),
        }
    }

    /// Where the shoulder is to be for these stands, so that the arm can also bring
    /// a fruit into the crate and come back.
    fn station(&self, tree: &Tree, ahead: &[Stand]) -> Option<Vec3> {
        let last = self.ways.last()?;
        let now = last.shoulder.filter(|_| self.ways.len() > 1);
        let came = Outcome {
            fruit: 0,
            cuts: true,
            holds: true,
            struck: 0,
        };
        station(now, ahead, self.crated, self.home(), |shoulder| {
            let mut ways = self.ways.clone();
            ways.push(self.way_to(ahead[0], shoulder));
            ways.extend(ahead[1..].iter().map(|stand| Way {
                stand: *stand,
                took_s: STEP_S,
                shoulder: Some(shoulder),
            }));
            let pick = Pick::along(tree, &ways, (Some(came), true), ways[0], self.crated);
            Ride::of(&pick, self.from, pick.long_s).is_some()
        })
    }

    /// Goes on to this stand, and is to go to these afterwards.
    fn go(&mut self, tree: &Tree, gone: &[usize], stand: Stand, then: &[Stand]) -> Value {
        let no = json!({ "reached": false });
        let ahead: Vec<Stand> = std::iter::once(stand).chain(then.iter().copied()).collect();
        let Some(shoulder) = self.station(tree, &ahead) else {
            return no;
        };
        let way = self.way_to(stand, shoulder);
        let begins = 0.4 + self.ways[1..].iter().map(|way| way.took_s).sum::<f64>();
        let ends = begins + way.took_s;
        self.ways.push(way);
        let pick = Pick::along(tree, &self.ways, (None, false), self.ways[0], self.crated);
        let Some(ride) = Ride::of(&pick, self.from, ends) else {
            self.ways.pop();
            return no;
        };
        // The fruit it is after is where the hand is to grip in the end.
        let grip = ahead[ahead.len() - 1]
            .pose()
            .transform_point(crate::hand::GRIP);
        let after = (0..tree.fruits.len()).min_by(|a, b| {
            let far = |k: &usize| (tree.fruits[*k].at - grip).length();
            far(a).total_cmp(&far(b))
        });
        let after = after.filter(|k| (tree.fruits[*k].at - grip).length() < 0.07);
        let bump = ride.bump(&pick, [begins, ends], tree, gone, after);
        if let Some((time_s, what)) = bump {
            let at = pick.at(time_s).stand;
            let stopped = Way {
                stand: at,
                took_s: (time_s - begins).max(0.1),
                shoulder: pick.shoulder(time_s),
            };
            *self.ways.last_mut().expect("it was put there") = stopped;
            return json!({
                "reached": true, "touched": what.name(), "stopped": Self::words(&at),
                "shoulder": stopped.shoulder.map(|at| at.to_array()), "took_s": stopped.took_s,
            });
        }
        json!({ "reached": true, "shoulder": shoulder.to_array(), "took_s": way.took_s })
    }

    /// What it touches as it comes back with what it has, and how long after the grip.
    fn returns(
        &self,
        tree: &Tree,
        gone: &[usize],
        (outcome, grips): (Option<Outcome>, bool),
    ) -> Option<Value> {
        let next = self.ways[0];
        let pick = Pick::along(tree, &self.ways, (outcome, grips), next, self.crated);
        let Some(ride) = Ride::of(&pick, self.from, pick.long_s) else {
            return Some(json!("the arm is stuck"));
        };
        let ended_s = 0.4 + self.ways[1..].iter().map(|way| way.took_s).sum::<f64>();
        // It stands where it touched something, and gets away from there.
        let from_s = if grips {
            pick.closes_s() + 0.5
        } else {
            ended_s + 0.2
        };
        let after = outcome.map(|came| came.fruit);
        let (time_s, what) = ride.bump(&pick, [from_s, pick.long_s], tree, gone, after)?;
        Some(json!([what.name(), time_s - ended_s]))
    }

    /// This is over: the hand goes back.
    fn end(&mut self, outcome: Option<Outcome>, grips: bool) {
        self.before = Some(((self.ways.clone(), outcome, grips), self.crated));
        self.crated += usize::from(outcome.is_some_and(|came| came.holds));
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
            target: 0,
            gone: self.gone.clone(),
            crated: Vec::new(),
            held: None,
            before: self.lying.len(),
            lying: self.lying.clone(),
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
        let mut answer = json!({});
        if let Some(rider) = &mut self.rider {
            answer = rider.go(&self.grove.tree, &self.gone, stand, &[]);
            if answer["reached"] == false || answer["touched"].is_string() {
                answer["holds"] = json!(false);
                return answer;
            }
        }
        let verdict = Verdict::of(&self.grove.tree, &self.gone, &stand);
        let came = verdict.map(|verdict| verdict.outcome());
        if let Some(rider) = &mut self.rider {
            answer["struck_back"] =
                json!(rider.returns(&self.grove.tree, &self.gone, (came, true)));
            rider.end(came, true);
        }
        if let Some(came) = came.filter(|came| came.cuts) {
            self.gone.push(came.fruit);
        }
        answer["holds"] = json!(came.is_some_and(|came| came.holds));
        answer["truth"] = told(verdict.as_ref());
        answer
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
            let struck = self.rider.as_mut().and_then(|rider| {
                let struck = rider.returns(&self.grove.tree, &self.gone, (None, false));
                rider.end(None, false);
                struck
            });
            return (json!({ "struck_back": struck }), Vec::new());
        }
        let Some(at) = stand(&asked["look"]) else {
            let at = stand(&asked["grip"]).expect("a stand to look or to grip from");
            return (self.grip(at), Vec::new());
        };
        let then = all(&asked["then"]);
        let tree = &self.grove.tree;
        let mut answer = match &mut self.rider {
            Some(rider) if then.is_empty() => rider.begin(tree, at),
            Some(rider) => rider.go(tree, &self.gone, at, &then),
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
        rider: setting.arm.then(|| Rider {
            ways: Vec::new(),
            from: None,
            crated: 0,
            before: None,
        }),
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
/// `"arm": true` each try also has the `shoulders` and `took_s` of its ways.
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
        })
        .collect()
    };
    let (mut gone, mut crated, mut picks) = (Vec::new(), 0, Vec::new());
    for k in 0..tries.len() {
        let along = ways(k);
        let grip = along.last().expect("a stand").stand;
        let grips = tries[k]["grips"].as_bool() == Some(true);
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
