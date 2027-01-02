//! The greenhouse a week after the last harvest, with the trusses that the cart gets to
//! set apart from the rest, and pictures of it.

use crate::arm::{Posed, DECK_M, TRAY, TRAY_M};
use crate::form::{Chance, Form};
use crate::hand::{hand, Stand, CUT_UP_M, GRIP};
use crate::limb::Thick;
use crate::plant::{body, stem_line, trusses, Truss};
use crate::scene::{daylight, prepare, Class, Crop, Thing};
use crate::truck::Model;
use crate::vine::Vine;
use rne_math::{Transform3, Vec3};
use rne_render::Camera;
use rne_render_cpu::{CpuRenderOutput, PathTracer, PreparedScene};
use serde_json::{json, Value};
use std::sync::Arc;

/// Days without a harvest.
const WEEK: usize = 7;
/// The cart works from here to there.
pub(crate) const ZONE: [f64; 2] = [-3.6, 0.6];
/// Ripe trusses further from the camera than this need not be found.
const COUNTS_M: f64 = 1.0;
/// Plants with their wire here face the aisle.
const WIRE_X: f64 = 0.47;

/// The seed's greenhouse, its day and its light.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Setting {
    pub(crate) seed: u64,
    pub(crate) day: usize,
    pub(crate) light: (f64, f64),
}

impl Setting {
    pub(crate) fn of(seed: u64) -> Self {
        let mut chance = Chance::new(seed, 61);
        Self {
            seed,
            day: 86 + chance.one_of(30),
            light: (chance.within(0.25, 0.75), chance.within(0.0, 0.9)),
        }
    }
}

/// Everything, still and moving.
#[allow(missing_debug_implementations)] // Pictures and meshes.
pub(crate) struct Farm {
    pub(crate) setting: Setting,
    crop: Crop,
    /// Trusses beside the aisle.
    pub(crate) vines: Vec<Vine>,
    /// Those further away, which the camera may see.
    others: Vec<Vine>,
    pub(crate) stems: Vec<Thick>,
    base: Arc<PreparedScene>,
    /// What the items of the base are, and of which truss, from one; `vines` come first.
    what: Vec<(Class, u32)>,
    model: Model,
}

/// The cart and the hand at an instant.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Rig {
    pub(crate) arm: Option<Posed>,
    pub(crate) stand: Stand,
    pub(crate) half_gap_m: f64,
    pub(crate) blades_m: f64,
}

/// What a camera saw.
#[allow(missing_debug_implementations)] // Mostly pixels.
pub(crate) struct Shot {
    pub(crate) camera: Camera,
    pub(crate) view: Transform3,
    pub(crate) output: CpuRenderOutput,
    pub(crate) what: Vec<(Class, u32)>,
}

/// Where a truss is best held: a little before its first fruit.
pub(crate) fn hold_at(vine: &Vine) -> Vec3 {
    let first = vine.truss.hung.iter().map(|h| h.on).min().unwrap_or(4);
    let n = vine.points();
    let mut up = 0.0;
    let mut k = first.clamp(1, n - 1);
    while k > 1 && up < 0.021 {
        up += (vine.at[k] - vine.at[k - 1]).length();
        k -= 1;
    }
    vine.at[k]
}

/// The cart below the arm, from its shoulder: painted, and bright.
fn cart(shoulder: Vec3) -> [Form; 3] {
    let [mut paint, mut steel, mut tray] = [Form::default(), Form::default(), Form::default()];
    let top = -DECK_M;
    let foot = 0.10 - shoulder.y;
    let (w, near, far) = (0.27, -0.36, 0.76);
    let x = -shoulder.x;
    let block = |form: &mut Form, a: [f64; 3], b: [f64; 3]| {
        form.block(
            shoulder + Vec3::from_array(a),
            shoulder + Vec3::from_array(b),
        );
    };
    block(
        &mut paint,
        [x - w, top - 0.035, near],
        [x + w, top - 0.010, far],
    );
    block(&mut paint, [x - w, foot, near], [x + w, foot + 0.05, far]);
    let post = crate::arm::mount() * Vec3::new(0.0, 0.168, 0.0);
    block(
        &mut paint,
        [post.x - 0.045, top - 0.01, post.z - 0.045],
        [post.x + 0.045, 0.05, post.z + 0.045],
    );
    let rise = top - 0.035 - foot - 0.05;
    for side in [-1.0, 1.0] {
        for (a, b) in [(-0.3, 0.3), (0.3, -0.3)] {
            let at =
                |z: f64, y: f64| shoulder + Vec3::new(x + side * 0.22, foot + 0.05 + y, 0.2 + z);
            steel.tube(&[(at(a, 0.0), 0.013), (at(b, rise), 0.013)], 8);
        }
        for z in [near + 0.12, far - 0.12] {
            let at = |t: f64| Vec3::new(side * 0.27 + t, 0.187, shoulder.z + z);
            steel.tube(
                &[
                    (at(-0.03), 0.01),
                    (at(-0.03), 0.06),
                    (at(0.02), 0.05),
                    (at(0.02), 0.07),
                    (at(0.03), 0.07),
                    (at(0.03), 0.01),
                ],
                20,
            );
        }
    }
    let (m, h) = (TRAY, TRAY_M / 2.0);
    let wall = 0.008;
    block(
        &mut tray,
        [m.x - h.x, m.y - wall, m.z - h.z],
        [m.x + h.x, m.y, m.z + h.z],
    );
    for s in [-1.0, 1.0] {
        let (a, b) = (s * h.x, s * (h.x + wall));
        block(
            &mut tray,
            [m.x + a.min(b), m.y - wall, m.z - h.z - wall],
            [m.x + a.max(b), m.y + TRAY_M.y, m.z + h.z + wall],
        );
        let (a, b) = (s * h.z, s * (h.z + wall));
        block(
            &mut tray,
            [m.x - h.x, m.y - wall, m.z + a.min(b)],
            [m.x + h.x, m.y + TRAY_M.y, m.z + a.max(b)],
        );
    }
    [paint, steel, tray]
}

impl Farm {
    /// Grows it, and sets trusses in reach of the aisle apart.
    pub(crate) fn new(setting: Setting) -> Self {
        let mut crop = Crop::new(setting.seed, setting.day);
        crop.grow_to(setting.day - WEEK);
        for plant in &mut crop.plants {
            plant.left_alone = true;
        }
        crop.grow_to(setting.day);
        let (mut vines, mut others) = (Vec::new(), Vec::new());
        let (mut stems, mut things) = (Vec::new(), Vec::new());
        let mut far: Vec<(u32, Truss)> = Vec::new();
        for (k, (plant, spot)) in crop.plants.iter().zip(&crop.spots).enumerate() {
            let (number, x) = (k as u32 + 1, spot.foot.x + spot.aside);
            // Its stem is laid down along the row, and its top is elsewhere.
            let line = stem_line(plant, spot);
            let z = line[line.len() - 1].0.z;
            let close = (ZONE[0] - 1.0..ZONE[1] + 1.0).contains(&z);
            let fine = match x {
                _ if !close => usize::from((ZONE[0] - 3.0..ZONE[1] + 3.0).contains(&z)),
                x if (x - WIRE_X).abs() < 0.1 => 2,
                x => usize::from(x.abs() < 2.5),
            };
            let parts = body(plant, spot, &crop.shapes, fine);
            things.extend(parts.into_iter().map(|part| crop.thing(part, number)));
            if x > 0.0 && x < 1.3 {
                let ends = line.windows(2).step_by(2).filter(|p| p[0].0.y < 2.2);
                stems.extend(ends.map(|p| (p[0].0, p[1].0 + (p[1].0 - p[0].0), p[0].1)));
            }
            for truss in trusses(plant, spot) {
                let low = truss.stalk[0].y < 1.75;
                if close && low && (x - WIRE_X).abs() < 0.1 {
                    vines.push(Vine::new(number, truss));
                } else if close && x > 0.0 && x < 3.0 {
                    others.push(Vine::new(number, truss));
                } else {
                    far.push((number, truss));
                }
            }
        }
        let mut what: Vec<(Class, u32)> = crop.still.iter().map(|t| (t.class, 0)).collect();
        what.extend(things.iter().map(|t| (t.class, 0)));
        let count = vines.len() as u32;
        let beside = others.iter().zip(count + 1..);
        let beside = beside.map(|(vine, id)| (vine.plant, &vine.truss, id, 1));
        for (plant, truss, id, fine) in beside.chain(far.iter().map(|(p, t)| (*p, t, 0, 0))) {
            let mut parts = Vec::new();
            truss.draw(&mut parts, &crop.shapes, fine);
            for part in parts {
                let thing = crop.thing(part, plant);
                what.push((thing.class, id));
                things.push(thing);
            }
        }
        let all: Vec<Thing> = crop.still.iter().cloned().chain(things).collect();
        let base = Arc::new(prepare(None, &all));
        Self {
            setting,
            crop,
            vines,
            others,
            stems,
            base,
            what,
            model: Model::load(),
        }
    }

    /// The trusses beside the aisle as things to see, finer near `eye`.
    fn hanging(&self, eye: Vec3, trusses: &[Truss], what: &mut Vec<(Class, u32)>) -> Vec<Thing> {
        let mut things = Vec::new();
        for (k, truss) in trusses.iter().enumerate() {
            let mut parts = Vec::new();
            let middle = truss.stalk[truss.stalk.len() / 2];
            let fine = if (middle - eye).length() < 0.75 { 2 } else { 1 };
            truss.draw(&mut parts, &self.crop.shapes, fine);
            for part in parts {
                let thing = self.crop.thing(part, self.vines[k].plant);
                what.push((thing.class, k as u32 + 1));
                things.push(thing);
            }
        }
        for vine in self.vines.iter().filter(|vine| vine.stub.len() > 1) {
            let mut form = Form::default();
            let points: Vec<(Vec3, f64)> = vine.stub.iter().map(|p| (*p, 0.002)).collect();
            form.tube(&points, 8);
            what.push((Class::Stem, 0));
            things.push(Thing::new(form, [0.18, 0.29, 0.07], Class::Stem).rough(0.6, 0.0));
        }
        things
    }

    fn rig(&self, rig: &Rig) -> Vec<Thing> {
        let [plastic, pads, steel] = hand(rig.half_gap_m, rig.blades_m);
        let pose = rig.stand.pose();
        let of = |mesh, at, color| Thing::of(mesh, at, color, Class::House);
        let mut things = vec![
            of(Arc::new(plastic), pose, [0.035, 0.037, 0.042]).rough(0.45, 0.0),
            of(Arc::new(pads), pose, [0.55, 0.56, 0.55]).rough(0.8, 0.0),
            of(Arc::new(steel), pose, [0.72, 0.73, 0.75]).rough(0.25, 0.9),
        ];
        if let Some(arm) = &rig.arm {
            for (mesh, at, color) in self.model.placed(arm) {
                things.push(of(mesh, at, color).rough(0.4, 0.1));
            }
            let [paint, steel, tray] = cart(arm.shoulder);
            things.push(Thing::new(paint, [0.05, 0.16, 0.30], Class::House).rough(0.45, 0.0));
            things.push(Thing::new(steel, [0.5, 0.51, 0.53], Class::House).rough(0.35, 0.7));
            things.push(Thing::new(tray, [0.10, 0.11, 0.12], Class::House).rough(0.6, 0.0));
        }
        things
    }

    /// Takes a picture from `view`, or from the camera of the hand.
    pub(crate) fn shoot(
        &self,
        rig: &Rig,
        trusses: &[Truss],
        view: Option<(Transform3, f64)>,
        (size, samples, seed): ([u32; 2], u32, u64),
    ) -> Shot {
        let mut what = self.what.clone();
        let (view, wide) = view.unwrap_or((rig.stand.pose(), 60.0));
        let mut things = self.hanging(view.translation, trusses, &mut what);
        things.extend(self.rig(rig));
        what.resize(self.what.len() + things.len(), (Class::House, 0));
        let first = self.what.len();
        let mut prepared = prepare(Some(self.base.clone()), &things);
        prepared.shine_through(|item| things[item - first].through);
        let mut camera = Camera::new(size[0], size[1], wide.to_radians());
        camera.near_m = 0.01;
        camera.far_m = 60.0;
        let mut light = daylight(self.setting.light, samples, seed);
        light.focus_m = 0.6;
        let output = PathTracer::new(light).render(&camera, &view, &prepared);
        Shot {
            camera,
            view,
            output,
            what,
        }
    }

    /// The trusses as they are now.
    pub(crate) fn now(&self) -> Vec<Truss> {
        self.vines.iter().map(Vine::now).collect()
    }

    /// Which red trusses a picture shows, and where to hold them.
    pub(crate) fn labels(&self, shot: &Shot, target: Option<usize>) -> Value {
        let size = [shot.camera.width, shot.camera.height];
        let f = 0.5 * f64::from(size[1]) / (0.5 * shot.camera.fov_y_rad).tan();
        let back = shot.view.inverse();
        let on_picture = |p: Vec3| {
            let p = back.transform_point(p);
            let deep = -p.z;
            let u = 0.5 * f64::from(size[0]) + f * p.x / deep.max(1.0e-3);
            let v = 0.5 * f64::from(size[1]) - f * p.y / deep.max(1.0e-3);
            (u, v, deep)
        };
        // Left, top, right, low and pixels of every truss.
        let mut boxes = vec![[u32::MAX, u32::MAX, 0, 0, 0]; self.vines.len() + self.others.len()];
        for (k, item) in shot.output.item_ids.iter().enumerate() {
            let Some((class, id)) = shot.what.get(*item as usize) else {
                continue;
            };
            if *id == 0 || !matches!(class, Class::Green | Class::Turning | Class::Ripe) {
                continue;
            }
            let (x, y) = (k as u32 % size[0], k as u32 / size[0]);
            let b = &mut boxes[*id as usize - 1];
            *b = [
                b[0].min(x),
                b[1].min(y),
                b[2].max(x + 1),
                b[3].max(y + 1),
                b[4] + 1,
            ];
        }
        let mut told = Vec::new();
        for (k, vine) in self.vines.iter().chain(&self.others).enumerate() {
            let [left, top, right, low, pixels] = boxes[k];
            if pixels < 12 || !vine.red() {
                continue;
            }
            // How much of it nothing hides.
            let mut whole = vec![false; (size[0] * size[1]) as usize];
            for at in &vine.at[vine.points()..] {
                let (u, v, deep) = on_picture(*at);
                let r = f * 0.0135 / deep.max(0.02);
                let clip = |x: f64, most: u32| x.clamp(0.0, f64::from(most)) as u32;
                for y in clip(v - r, size[1])..clip(v + r + 1.0, size[1]) {
                    for x in clip(u - r, size[0])..clip(u + r + 1.0, size[0]) {
                        let off = (f64::from(x) + 0.5 - u).hypot(f64::from(y) + 0.5 - v);
                        whole[(y * size[0] + x) as usize] |= deep > 0.02 && off < r;
                    }
                }
            }
            let whole = whole.iter().filter(|w| **w).count().max(1);
            let (u, v, deep) = on_picture(hold_at(vine));
            // Neither right nor wrong: those that are about to be ripe, and far ones.
            let counts = vine.ripe() && deep < COUNTS_M;
            let seen = vine.hangs()
                && deep < COUNTS_M
                && (-1..=1).any(|dy| {
                    (-1..=1).any(|dx| {
                        let (x, y) = (u as i64 + dx, v as i64 + dy);
                        let inside = (0..i64::from(size[0])).contains(&x)
                            && (0..i64::from(size[1])).contains(&y);
                        let pixel = (y * i64::from(size[0]) + x) as usize;
                        inside && {
                            let item = shot.output.item_ids[pixel] as usize;
                            let there = shot.what.get(item);
                            let depth = f64::from(shot.output.depth.depth_m[pixel]);
                            there == Some(&(Class::Truss, k as u32 + 1))
                                && (depth - deep).abs() < 0.02
                        }
                    })
                });
            told.push(json!({
                "number": k + 1,
                "box_px": [left, top, right, low],
                "shows": if counts { f64::from(pixels) / whole as f64 } else { 0.0 },
                "cut": (deep > 0.05 && vine.hangs())
                    .then(|| json!({"px": [u, v], "depth_m": deep, "seen": seen})),
            }));
        }
        json!({
            "camera": {"fx_px": f},
            "target": target.map_or(0, |k| k + 1),
            "fruits": told,
        })
    }
}

/// How far the blades are from where they should be, seen from the hand.
pub(crate) fn off_hold(vine: &Vine, stand: &Stand) -> Vec3 {
    stand.pose().inverse().transform_point(hold_at(vine)) - GRIP
}

/// Where the stalk of a truss goes through a level of the hand, this far above the grip:
/// the point before it, and the place as the hand sees it.
pub(crate) fn crosses(vine: &Vine, stand: &Stand, up_m: f64) -> Option<(usize, Vec3)> {
    let back = stand.pose().inverse();
    let at: Vec<Vec3> = vine.at[vine.from()..vine.points()]
        .iter()
        .map(|p| back.transform_point(*p))
        .collect();
    let high = GRIP.y + up_m;
    at.windows(2).enumerate().find_map(|(k, pair)| {
        let (a, b) = (pair[0], pair[1]);
        let goes = (a.y - high) * (b.y - high) <= 0.0 && a.y != b.y;
        goes.then(|| (k + vine.from(), a.lerp(b, (high - a.y) / (b.y - a.y))))
    })
}

pub(crate) const BLADES_UP_M: f64 = CUT_UP_M;
