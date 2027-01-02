//! Lends the arm to a program that has only the camera: it says where the hand goes,
//! gets color pictures back, and feels whether it holds something. What was true goes
//! into the same answers under `truth`, to keep score with.

use crate::farm::{hold_at, off_hold, Farm, Shot};
use crate::hand::Stand;
use crate::job::{in_zone, Came, Job};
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

fn told(came: &Came) -> Value {
    json!({
        "truss": came.truss.map(|k| k + 1),
        "ripe": came.ripe,
        "red": came.red,
        "off_m": came.off_m.map(|off| off.to_array()),
        "cut": came.cut,
        "also_cut": came.also_cut,
        "in_tray": came.in_tray,
        "jaws_held_n": came.holds_n,
        "others_pressed_n": came.pressed_n,
        "own_pressed_n": came.own_pressed_n,
    })
}

/// How many ripe trusses hang where the cart gets to.
fn ripe(farm: &Farm) -> usize {
    let there = farm.vines.iter().filter(|v| v.hangs() && v.ripe());
    there.filter(|v| in_zone(hold_at(v).z)).count()
}

/// The arm, and who asks.
#[allow(missing_debug_implementations)] // Pictures and meshes.
pub(crate) struct Lent {
    pub(crate) farm: Box<Farm>,
    pub(crate) job: Job,
    size: [u32; 2],
    samples: u32,
    looks: u64,
    ripe: usize,
}

impl Lent {
    pub(crate) fn new(farm: Farm, job: Job, size: [u32; 2], samples: u32) -> Self {
        Self {
            ripe: ripe(&farm),
            farm: Box::new(farm),
            job,
            size,
            samples,
            looks: 0,
        }
    }

    fn picture(&mut self, stand: Stand) -> Shot {
        self.looks += 1;
        let seed = self.farm.setting.seed ^ self.looks << 20;
        let rig = self.job.rig(stand);
        let take = (self.size, self.samples, seed);
        self.farm.shoot(&rig, &self.farm.now(), None, take)
    }

    /// What is to be told, and the picture if `draws` and one was asked for.
    pub(crate) fn answer(&mut self, asked: &Value, draws: bool) -> (Value, Vec<u8>) {
        let all = |value: &Value| -> Vec<Stand> {
            let ways = value.as_array();
            ways.map_or_else(Vec::new, |ways| ways.iter().filter_map(stand).collect())
        };
        if asked["can"].is_array() {
            let can = self.job.can(&all(&asked["can"]));
            return (json!({ "can": can }), Vec::new());
        }
        if asked["rest"].is_boolean() {
            let left = ripe(&self.farm);
            return (
                json!({"ripe_at_first": self.ripe, "ripe_left": left}),
                Vec::new(),
            );
        }
        if asked["leave"].is_boolean() {
            self.job.leave(&mut self.farm);
            let pressed_n = self.job.taken_pressed_n();
            return (json!({ "others_pressed_n": pressed_n }), Vec::new());
        }
        let grips = asked["grip"].is_array();
        let Some(at) = stand(&asked[if grips { "grip" } else { "look" }]) else {
            return (json!({ "error": "no stand" }), Vec::new());
        };
        let then = all(&asked["then"]);
        let (reached, touched) = if then.is_empty() && !grips {
            (self.job.begin(&mut self.farm, at), None)
        } else {
            let open = grips || asked["open"] == true;
            self.job.go(&mut self.farm, at, open, &then)
        };
        let mut answer = json!({ "reached": reached, "time_s": self.job.time_s });
        if let Some(what) = touched {
            answer["touched"] = json!(what);
        }
        if !reached || touched.is_some() {
            return (answer, Vec::new());
        }
        if grips {
            let near = self.nearest(&at);
            let came = self.job.grip(&mut self.farm);
            // The jaws feel a stalk between them, and the arm feels its weight.
            answer["holds"] = json!(came.cut);
            answer["truth"] = told(&came);
            answer["truth"]["nearest"] = near;
            answer["time_s"] = json!(self.job.time_s);
            return (answer, Vec::new());
        }
        if !draws {
            return (answer, Vec::new());
        }
        answer["size_px"] = json!(self.size);
        let shot = self.picture(at);
        let colors = shot.output.color.rgba8.chunks_exact(4);
        (answer, colors.flat_map(|p| [p[0], p[1], p[2]]).collect())
    }

    /// The red truss nearest to the grip, and how far off it is.
    fn nearest(&self, at: &Stand) -> Value {
        let ripe = self.farm.vines.iter().enumerate();
        let ripe = ripe.filter(|(_, vine)| vine.hangs() && vine.red());
        ripe.map(|(k, vine)| (k, off_hold(vine, at)))
            .min_by(|a, b| a.1.length().total_cmp(&b.1.length()))
            .map_or(
                Value::Null,
                |(k, off)| json!({"truss": k + 1, "off_m": off.to_array()}),
            )
    }

    /// Answers a line of JSON with a line of JSON, until there are no more.
    ///
    /// `{"look": stand}` begins a try, and gets the picture, three bytes a pixel, after
    /// its line, if the answer has a `size_px`. `{"look": stand, "open": true, "then":
    /// [stand, ...]}` goes on from there and is to go to the others afterwards; `{"grip":
    /// stand}` closes the jaws there and lays what it holds into the tray; `{"leave":
    /// true}` gives a try up, and `{"can": [stand, ...]}` asks whether the arm gets there.
    /// `{"rest": true}` tells how many ripe trusses there were and are.
    pub(crate) fn serve(&mut self) -> std::io::Result<()> {
        let (input, mut output) = (std::io::stdin().lock(), std::io::stdout().lock());
        for line in input.lines() {
            let asked: Value = serde_json::from_str(&line?)?;
            let (answer, rgb) = self.answer(&asked, true);
            writeln!(output, "{answer}")?;
            output.write_all(&rgb)?;
            output.flush()?;
        }
        Ok(())
    }
}
