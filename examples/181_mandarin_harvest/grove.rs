//! Everything that is seen: trees, ground, wall, crates and hand.

use crate::arm::{crate_on, limbs, Posed};
use crate::episode::{Frame, Setting};
use crate::form::{Chance, Form};
use crate::hand::{hand, GRIP};
use crate::paint::{self, Ground};
use crate::pick::{crate_pose, Moment, CRATE, CRATE_TURN};
use crate::pile::{INNER_M, WALL_M};
use crate::tree::{foliage, on_foliage, Fruit, Leaf, Pushing, Tree, FLATNESS};
use crate::truck::{neck, truck, Model};
use crate::weather::{beads, cap, Weather};
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{
    ImageFrame, PbrMaterial, RenderScene, RenderSceneItem, TriangleMesh, VisualShape,
};
use rne_render_cpu::PreparedScene;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

/// What a thing is, for the labels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum Class {
    Sky = 0,
    Ground = 1,
    Wall = 2,
    Branch = 3,
    Leaf = 4,
    Fruit = 5,
    Stalk = 6,
    Crate = 7,
    Cart = 8,
    Hand = 9,
    /// Rain and snow in the air, and snow that lies on something.
    Weather = 10,
    Arm = 11,
}

impl Class {
    pub(crate) const ALL: [(Self, &'static str); 12] = [
        (Self::Sky, "sky"),
        (Self::Ground, "ground"),
        (Self::Wall, "wall"),
        (Self::Branch, "branch"),
        (Self::Leaf, "leaf"),
        (Self::Fruit, "fruit"),
        (Self::Stalk, "stalk"),
        (Self::Crate, "crate"),
        (Self::Cart, "cart"),
        (Self::Hand, "hand"),
        (Self::Weather, "weather"),
        (Self::Arm, "arm"),
    ];
}

/// A thing in the scene with its labels.
#[derive(Clone, Debug)]
pub(crate) struct Thing {
    pub(crate) item: RenderSceneItem,
    pub(crate) class: Class,
    /// Number of the fruit, or that its stalk belongs to; zero for others.
    pub(crate) number: u32,
    /// Share of light that shines through.
    pub(crate) through: f32,
}

/// A fruit in the scene, for the labels.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Seen {
    pub(crate) number: u32,
    pub(crate) at: Transform3,
    pub(crate) radius_m: f64,
}

struct Surfaces {
    leaves: [Arc<ImageFrame>; 2],
    peel: [Arc<ImageFrame>; 2],
    bark: Arc<ImageFrame>,
    milled: Arc<ImageFrame>,
}

/// A grove that stands still but for its leaves, and what is done in it.
#[allow(missing_debug_implementations)] // Pictures and meshes.
pub(crate) struct Grove {
    pub(crate) tree: Tree,
    wind: f64,
    weather: Weather,
    seed: u64,
    surfaces: Surfaces,
    /// What never moves, and the same made ready for the renderer.
    pub(crate) still: Vec<Thing>,
    pub(crate) prepared: Arc<PreparedScene>,
    balls: [Arc<TriangleMesh>; 3],
    star: Arc<TriangleMesh>,
    /// Water and snow on a fruit.
    beads: Arc<TriangleMesh>,
    cap: Arc<TriangleMesh>,
    crate_mesh: Arc<TriangleMesh>,
    /// How the arm is drawn, if there is one.
    model: Option<Model>,
    /// Trees further away, with their fruits.
    others: Vec<Seen>,
}

fn thing(mesh: Arc<TriangleMesh>, place: Transform3, color: [f32; 3], class: Class) -> Thing {
    Thing {
        item: RenderSceneItem {
            transform: place,
            shape: VisualShape::DynamicMesh,
            color_rgba: [color[0], color[1], color[2], 1.0],
            mesh: Some(mesh),
            base_color_texture: None,
            material: PbrMaterial::new([1.0; 4], 0.7, 0.0, [0.0; 3]),
        },
        class,
        number: 0,
        through: 0.0,
    }
}

impl Thing {
    fn painted(mut self, picture: &Arc<ImageFrame>) -> Self {
        self.item.base_color_texture = Some(picture.clone());
        self
    }

    fn bumpy(mut self, bumps: &Arc<ImageFrame>, strength: f32) -> Self {
        self.item.material.normal_texture = Some(bumps.clone());
        self.item.material.normal_strength = strength;
        self
    }

    fn rough(mut self, roughness: f32, metallic: f32) -> Self {
        self.item.material.roughness = roughness;
        self.item.material.metallic = metallic;
        self
    }

    /// Dark and shiny with water, if it is not so already.
    fn wet(mut self) -> Self {
        let dark = match self.class {
            Class::Ground | Class::Wall => 0.55,
            Class::Branch => 0.65,
            _ => 0.9,
        };
        let material = &mut self.item.material;
        if material.roughness > 0.06 && self.class != Class::Weather {
            material.roughness *= if self.class == Class::Ground {
                0.6
            } else {
                0.5
            };
            for c in &mut self.item.color_rgba[..3] {
                *c *= dark;
            }
        }
        self
    }

    fn shines(mut self, through: f32) -> Self {
        self.through = through;
        self
    }

    fn numbered(mut self, number: u32) -> Self {
        self.number = number;
        self
    }
}

fn place(at: Vec3, turn: Quat) -> Transform3 {
    Transform3 {
        translation: at,
        rotation: turn,
        scale: Vec3::ONE,
    }
}

fn sized(at: Vec3, turn: Quat, size: f64) -> Transform3 {
    Transform3 {
        scale: Vec3::splat(size),
        ..place(at, turn)
    }
}

/// A mandarin of radius one: flat, dented at the stalk and below.
fn mandarin(rows: usize) -> TriangleMesh {
    let mut form = Form::default();
    form.ball(rows, |n| {
        let round = 1.0 / (n.x * n.x + n.z * n.z + (n.y / FLATNESS).powi(2)).sqrt();
        let side = 1.0 - n.y.abs();
        let dent = 0.07 * (-side * side / 0.004).exp() + 0.05 * (-side * side / 0.03).exp();
        let around = n.z.atan2(n.x);
        let ribs = 0.006 * (9.0 * around).sin() * (-side / 0.25).exp();
        round * (1.0 - dent + ribs)
    });
    form.finish()
}

/// The green star under the stalk, for a fruit of radius one.
fn star() -> TriangleMesh {
    let mut form = Form::default();
    form.net(4, 21, |row, column| {
        let turn = TAU * column as f64 / 20.0;
        let tip = 0.5 + 0.5 * (5.0 * turn).cos();
        let r = row as f64 / 3.0 * (0.075 + 0.085 * tip * tip);
        let y = FLATNESS * 0.935 + 0.012 - 0.25 * r * r + 0.15 * r;
        let normal = Vec3::new(0.3 * turn.cos(), 1.0, 0.3 * turn.sin()).normalize();
        (
            Vec3::new(r * turn.cos(), y, r * turn.sin()),
            normal,
            [0.1, 0.1],
        )
    });
    form.finish()
}

/// A crate, the middle of its floor inside at the origin. Its walls are
/// pierced.
fn pierced_crate() -> TriangleMesh {
    let mut form = Form::default();
    let half = INNER_M * 0.5;
    let t = WALL_M * 0.5;
    // Bars along `u` and up (or along `v`) of a wall, as boxes.
    let mut grid = |long: f64, high: f64, put: &dyn Fn(f64, f64, f64) -> Vec3| {
        let mut bar = |u0: f64, u1: f64, v0: f64, v1: f64| {
            let (a, b) = (put(u0, v0, 0.0), put(u1, v1, t));
            form.block(a.min(b), a.max(b));
        };
        let columns = (long / 0.036).round() as usize;
        let rows = ((high - 0.05) / 0.042).round() as usize;
        let (wide, tall) = (long / columns as f64, (high - 0.05) / rows as f64);
        for row in 0..=rows {
            let v = row as f64 * tall;
            let top = if row == rows { high } else { v + 0.013 };
            bar(0.0, long, v, top);
        }
        for column in 0..=columns {
            let u = column as f64 * wide;
            bar((u - 0.005).max(0.0), (u + 0.005).min(long), 0.0, high);
        }
    };
    let (x, y, z) = (half.x, INNER_M.y, half.z);
    grid(2.0 * x, y, &|u, v, w| Vec3::new(u - x, v, z + w));
    grid(2.0 * x, y, &|u, v, w| Vec3::new(u - x, v, -z - w));
    grid(2.0 * z, y, &|u, v, w| Vec3::new(x + w, v, u - z));
    grid(2.0 * z, y, &|u, v, w| Vec3::new(-x - w, v, u - z));
    grid(2.0 * x, 2.0 * z, &|u, v, w| Vec3::new(u - x, -w, v - z));
    // The rim, and ribs at the corners.
    let out = 0.016;
    for (low, high) in [
        (
            Vec3::new(-x - out, y - 0.02, z),
            Vec3::new(x + out, y, z + out),
        ),
        (
            Vec3::new(-x - out, y - 0.02, -z - out),
            Vec3::new(x + out, y, -z),
        ),
        (Vec3::new(x, y - 0.02, -z), Vec3::new(x + out, y, z)),
        (Vec3::new(-x - out, y - 0.02, -z), Vec3::new(-x, y, z)),
    ] {
        form.block(low, high);
    }
    for (sx, sz) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
        let (a, b) = (
            Vec3::new(sx * x, -t, sz * z),
            Vec3::new(sx * (x + out), y, sz * (z + out)),
        );
        form.block(a.min(b), a.max(b));
    }
    form.finish()
}

/// The ground, a little uneven, and what lies and grows on it.
fn ground(kind: Ground, seed: u64, snow: bool) -> Vec<Thing> {
    let mut chance = Chance::new(seed, 3);
    let high = |x: f64, z: f64| {
        let wave = (1.3 * x + 0.7).sin() * (1.1 * z).cos() + 0.5 * (3.1 * x - 2.3 * z).sin();
        let fold = if kind == Ground::WhiteSheet {
            0.25 * (9.0 * x + 4.0 * (1.5 * z).sin()).sin()
        } else {
            0.5 * (7.0 * x).sin() * (8.0 * z).cos()
        };
        0.018 * wave + 0.014 * fold
    };
    let often = if snow { 0.15 } else { 0.6 };
    let mut form = Form::default();
    form.net(200, 200, |row, column| {
        let (x, z) = (column as f64 * 0.1 - 10.0, row as f64 * 0.1 - 13.0);
        let d = 0.01;
        let normal = Vec3::new(
            high(x - d, z) - high(x + d, z),
            2.0 * d,
            high(x, z - d) - high(x, z + d),
        );
        (
            Vec3::new(x, high(x, z), z),
            normal.normalize(),
            [x * often, z * often],
        )
    });
    let soil = thing(
        Arc::new(form.finish()),
        Transform3::IDENTITY,
        [1.0; 3],
        Class::Ground,
    );
    let mut things = vec![soil.painted(&paint::ground(kind, snow)).rough(0.9, 0.0)];
    let blades = match kind {
        Ground::DryGrass => [34_000, 22_000, 5_000],
        Ground::Earth => [4_000, 3_000, 9_000],
        Ground::WhiteSheet => [500, 500, 0],
    };
    let colors = [[0.50, 0.38, 0.20], [0.27, 0.19, 0.09], [0.10, 0.17, 0.035]];
    for (count, color) in blades.into_iter().zip(colors) {
        let mut form = Form::default();
        for _ in 0..count {
            let (x, z) = (chance.within(-3.5, 3.5), chance.within(-3.0, 3.6));
            let turn = chance.within(0.0, TAU);
            let (long, rise) = (chance.within(0.04, 0.16), chance.within(0.05, 0.9));
            let way = Vec3::new(turn.cos(), 0.0, turn.sin());
            let side = Vec3::new(-turn.sin(), 0.0, turn.cos()) * chance.within(0.0008, 0.002);
            let root = Vec3::new(x, high(x, z) - 0.002, z);
            let curl = chance.within(-0.4, 0.4);
            form.net(4, 2, |row, column| {
                let t = row as f64 / 3.0;
                let bow = way * (t * long) + side * (curl * t * t * 20.0);
                let up = Vec3::Y * (long * rise * t * (1.0 - 0.55 * t));
                let edge = side * ((column as f64 * 2.0 - 1.0) * (1.0 - 0.8 * t));
                (root + bow + up + edge, Vec3::Y, [0.5, t])
            });
        }
        if count > 0 {
            let grass = thing(
                Arc::new(form.finish()),
                Transform3::IDENTITY,
                color,
                Class::Ground,
            );
            things.push(grass.shines(0.25).rough(0.6, 0.0));
        }
    }
    things
}

/// A dry stone wall behind the trees.
fn wall(seed: u64) -> Thing {
    let mut chance = Chance::new(seed, 4);
    let mut form = Form::default();
    for row in 0..4 {
        let mut x = -6.0 + 0.13 * f64::from(row);
        while x < 6.0 {
            let wide = chance.within(0.11, 0.21);
            let lumps = [chance.direction(), chance.direction(), chance.direction()];
            let middle = Vec3::new(
                x + wide,
                0.12 + 0.235 * f64::from(row),
                -3.6 + chance.within(-0.05, 0.05),
            );
            let mut stone = Form::default();
            stone.ball(12, |n| {
                // Flattened by planes: a broken stone and not a ball.
                let size = Vec3::new(wide * 1.06, 0.135, 0.2);
                let near = (n.x / size.x).powi(4) + (n.y / size.y).powi(4) + (n.z / size.z).powi(4);
                let bump: f64 = lumps.iter().map(|l| 0.05 * (4.0 * l.dot(n)).sin()).sum();
                near.powf(-0.25) * (1.0 + bump)
            });
            let stone = stone.finish();
            form.take_in(&stone, middle);
            x += 2.0 * wide;
        }
    }
    thing(
        Arc::new(form.finish()),
        Transform3::IDENTITY,
        [1.0; 3],
        Class::Wall,
    )
    .painted(&paint::stone())
    .rough(0.9, 0.0)
}

fn cart() -> Vec<Thing> {
    let mut bed = Form::default();
    let top = CRATE.y - WALL_M * 0.5;
    bed.block(
        Vec3::new(-0.36, top - 0.03, -0.72),
        Vec3::new(0.36, top, 0.42),
    );
    for x in [-0.36, 0.34] {
        bed.block(
            Vec3::new(x, top, -0.72),
            Vec3::new(x + 0.02, top + 0.03, 0.42),
        );
    }
    for (x, z) in [(-0.3, -0.5), (0.3, -0.5), (-0.3, 0.25), (0.3, 0.25)] {
        bed.tube(
            &[
                (Vec3::new(x, top, z), 0.018),
                (Vec3::new(x, 0.16, z), 0.018),
            ],
            10,
        );
    }
    let mut wheels = Form::default();
    for (x, z) in [(-0.33, -0.5), (0.33, -0.5), (-0.33, 0.25), (0.33, 0.25)] {
        let at = |w: f64| Vec3::new(x + w, 0.17, z);
        wheels.tube(
            &[
                (at(-0.04), 0.01),
                (at(-0.04), 0.14),
                (at(-0.02), 0.17),
                (at(0.02), 0.17),
                (at(0.04), 0.14),
                (at(0.04), 0.01),
            ],
            24,
        );
    }
    let at = place(
        Vec3::new(CRATE.x, 0.0, CRATE.z),
        Quat::from_rotation_y(CRATE_TURN),
    );
    vec![
        thing(Arc::new(bed.finish()), at, [0.20, 0.25, 0.32], Class::Cart).rough(0.45, 0.3),
        thing(
            Arc::new(wheels.finish()),
            at,
            [0.03, 0.03, 0.03],
            Class::Cart,
        ),
    ]
}

/// Fresh snow, and rain before a gray sky.
const SNOW: [f32; 3] = [0.86, 0.88, 0.92];

/// Number of the first fruit of the other trees, and of those in the crates.
const AWAY: u32 = 1000;
const YELLOW: [f32; 3] = [0.74, 0.40, 0.008];
pub(crate) const CRATED: u32 = 5000;
const CRATED_TOO: u32 = 6000;

impl Grove {
    pub(crate) fn new(setting: &Setting) -> Self {
        let (seed, weather) = (setting.seed, setting.weather);
        let surfaces = Surfaces {
            leaves: paint::leaves(),
            peel: paint::peel(),
            bark: paint::bark(),
            milled: paint::milled(),
        };
        let mut still = ground(setting.ground, seed, weather == Weather::Snow);
        still.push(wall(seed));
        if !setting.arm {
            still.extend(cart());
        }
        let mut grove = Self {
            tree: Tree::grow(seed),
            wind: setting.wind_rad,
            weather,
            seed,
            surfaces,
            still,
            prepared: Arc::new(PreparedScene::for_paths(&RenderScene::new())),
            balls: [8, 14, 28].map(|rows| Arc::new(mandarin(rows))),
            star: Arc::new(star()),
            beads: Arc::new(beads()),
            cap: Arc::new(cap()),
            others: Vec::new(),
            model: setting.arm.then(Model::load),
            crate_mesh: Arc::new(pierced_crate()),
        };
        let mut own = vec![grove.stiff(&grove.tree, Transform3::IDENTITY)];
        if !setting.arm {
            own.extend(grove.twigs(&grove.tree, Transform3::IDENTITY));
        }
        grove.still.extend(own);
        grove.plant_others(seed);
        if !setting.arm {
            let stand = crate_pose();
            let beside = stand.mul_transform(&place(Vec3::new(0.0, 0.0, -0.40), Quat::IDENTITY));
            let crates = [(stand, YELLOW), (beside, [0.02, 0.10, 0.34])];
            let crates = crates.map(|(at, color)| grove.empty_crate(at, color));
            grove.still.extend(crates);
        }
        if weather == Weather::Rain {
            grove.still = grove.still.into_iter().map(Thing::wet).collect();
        }
        let mut prepared = PreparedScene::for_paths(&scene(&grove.still));
        prepared.shine_through(|item| grove.still[item].through);
        grove.prepared = Arc::new(prepared);
        grove
    }

    fn empty_crate(&self, at: Transform3, color: [f32; 3]) -> Thing {
        thing(self.crate_mesh.clone(), at, color, Class::Crate)
            .rough(0.38, 0.0)
            .shines(0.06)
    }

    /// The deck with its arm and its crate, and what is between arm and hand.
    fn machine(&self, arm: &Posed, eye: Transform3) -> Vec<Thing> {
        let on_ground = Vec3::new(arm.shoulder.x, 0.0, arm.shoulder.z);
        let at = place(on_ground, Quat::IDENTITY);
        let [frame, steel, wheels] = truck(arm.shoulder.y).map(Arc::new);
        let mut things = vec![
            thing(frame, at, [0.05, 0.16, 0.11], Class::Cart).rough(0.45, 0.2),
            thing(steel, at, [0.35, 0.36, 0.38], Class::Cart).rough(0.4, 0.9),
            thing(wheels, at, [0.02, 0.02, 0.022], Class::Cart).rough(0.8, 0.0),
            self.empty_crate(crate_on(arm.shoulder), YELLOW),
            thing(Arc::new(neck()), eye, [0.03, 0.03, 0.034], Class::Hand).rough(0.5, 0.0),
        ];
        let links = self.model.iter().flat_map(|model| model.placed(arm));
        things.extend(
            links.map(|(mesh, at, color)| thing(mesh, at, color, Class::Arm).rough(0.42, 0.1)),
        );
        things
    }

    fn bark(&self, mesh: Arc<TriangleMesh>, at: Transform3) -> Thing {
        thing(mesh, at, [1.0; 3], Class::Branch)
            .painted(&self.surfaces.bark)
            .rough(0.85, 0.0)
    }

    /// Wood that does not bend.
    fn stiff(&self, tree: &Tree, at: Transform3) -> Thing {
        self.bark(tree.wood.clone(), at)
    }

    /// Twigs that do, if something pushes them.
    fn twigs(&self, tree: &Tree, at: Transform3) -> [Thing; 2] {
        let [old, green] = tree.draw_twigs().map(Arc::new);
        [
            self.bark(old, at),
            thing(green, at, [0.16, 0.24, 0.05], Class::Branch).rough(0.5, 0.0),
        ]
    }

    fn leafy(&self, mesh: TriangleMesh, at: Transform3) -> Thing {
        thing(Arc::new(mesh), at, [1.0; 3], Class::Leaf)
            .painted(&self.surfaces.leaves[0])
            .bumpy(&self.surfaces.leaves[1], 1.0)
            .rough(0.36, 0.0)
            .shines(0.38)
    }

    /// The same few trees again, turned, in rows to the sides and behind.
    fn plant_others(&mut self, seed: u64) {
        let kinds = [Tree::grow(seed ^ 0x51), Tree::grow(seed ^ 0xA3)];
        let calm = Pushing::default();
        let drawn = kinds.each_ref().map(|tree| {
            let far = Vec3::new(50.0, 0.0, 0.0);
            let leaves = foliage(&tree.leaves, far, 0.0, 0.0, &calm);
            let mut things = vec![self.stiff(tree, Transform3::IDENTITY)];
            things.extend(self.twigs(tree, Transform3::IDENTITY));
            things.push(self.leafy(leaves, Transform3::IDENTITY));
            things.extend(self.on_leaves(&tree.leaves, far, 0.0, &calm));
            things
        });
        let spots = [
            [-2.5, 0.1],
            [2.55, -0.2],
            [-1.3, -1.95],
            [1.25, -2.0],
            [-3.9, -2.1],
            [3.9, -1.9],
            [-5.0, 0.0],
            [5.0, 0.0],
        ];
        let mut number = AWAY;
        for (k, [x, z]) in spots.into_iter().enumerate() {
            let at = place(
                Vec3::new(x, 0.0, z),
                Quat::from_rotation_y(1.9 * k as f64 + 0.4),
            );
            for part in &drawn[k % 2] {
                let mut part = part.clone();
                part.item.transform = at;
                self.still.push(part);
            }
            for fruit in &kinds[k % 2].fruits {
                let middle = at.transform_point(fruit.at);
                let turn = Quat::from_rotation_y(fruit.turn);
                let things = self.fruit(
                    (number, 0),
                    fruit.radius_m,
                    fruit.tint,
                    place(middle, turn),
                    None,
                );
                self.still.extend(things);
                self.still
                    .extend(self.on_fruit((number, false), fruit, place(middle, turn)));
                self.others.push(Seen {
                    number,
                    at: place(middle, turn),
                    radius_m: fruit.radius_m,
                });
                number += 1;
            }
        }
    }

    /// What the weather leaves on leaves and on a fruit that hangs.
    fn on_leaves(
        &self,
        leaves: &[Leaf],
        eye: Vec3,
        time_s: f64,
        pushing: &Pushing,
    ) -> Option<Thing> {
        let mesh = on_foliage(self.weather, leaves, eye, (time_s, self.wind), pushing)?;
        let mesh = Arc::new(mesh);
        Some(if self.weather == Weather::Snow {
            thing(mesh, Transform3::IDENTITY, SNOW, Class::Weather).rough(0.9, 0.0)
        } else {
            thing(mesh, Transform3::IDENTITY, [0.055, 0.10, 0.02], Class::Leaf).rough(0.05, 0.0)
        })
    }

    fn on_fruit(
        &self,
        (number, near): (u32, bool),
        fruit: &Fruit,
        at: Transform3,
    ) -> Option<Thing> {
        let size = sized(at.translation, at.rotation, fruit.radius_m);
        match self.weather {
            Weather::Snow => {
                Some(thing(self.cap.clone(), size, SNOW, Class::Weather).rough(0.9, 0.0))
            }
            Weather::Rain if near => Some(
                thing(self.beads.clone(), size, [0.72, 0.15, 0.006], Class::Fruit)
                    .rough(0.05, 0.0)
                    .numbered(number),
            ),
            _ => None,
        }
    }

    /// A fruit with its star, and the stalk that is on it, as points from its
    /// middle.
    fn fruit(
        &self,
        (number, fine): (u32, usize),
        radius_m: f64,
        tint: [f32; 3],
        at: Transform3,
        stalk: Option<&[Vec3]>,
    ) -> Vec<Thing> {
        let size = sized(at.translation, at.rotation, radius_m);
        let peel = thing(self.balls[fine].clone(), size, tint, Class::Fruit)
            .painted(&self.surfaces.peel[0])
            .bumpy(&self.surfaces.peel[1], 1.0)
            .rough(0.40, 0.0)
            .numbered(number);
        let star =
            thing(self.star.clone(), size, [0.16, 0.22, 0.05], Class::Fruit).numbered(number);
        let mut things = vec![peel, star];
        if let Some(points) = stalk {
            things.push(self.stalk(number, points, at));
        }
        things
    }

    fn stalk(&self, number: u32, points: &[Vec3], at: Transform3) -> Thing {
        let count = points.len();
        let drawn: Vec<(Vec3, f64)> = points
            .iter()
            .enumerate()
            .map(|(k, p)| (*p, if k + 1 == count { 0.0022 } else { 0.0017 }))
            .collect();
        let mut form = Form::default();
        form.tube(&drawn, 8);
        thing(
            Arc::new(form.finish()),
            at,
            [0.15, 0.25, 0.05],
            Class::Stalk,
        )
        .rough(0.45, 0.0)
        .numbered(number)
    }

    /// The stump of a cut stalk, from the middle of its fruit.
    fn stump(fruit: &Fruit) -> Vec<Vec3> {
        vec![fruit.cut() - fruit.at, fruit.top() - fruit.at]
    }

    /// What moves, as it is at an instant, and every fruit that there is to see
    /// from `view`.
    pub(crate) fn now(&self, tree: &Tree, frame: &Frame, view: Vec3) -> (Vec<Thing>, Vec<Seen>) {
        let (moment, time_s) = (&frame.moment, frame.time_s);
        let eye = moment.stand.pose();
        let mut pushing = Pushing(vec![
            (
                eye.transform_point(Vec3::new(0.0, 0.0, -0.03)),
                eye.transform_point(Vec3::Z * 0.1),
                0.045,
            ),
            (
                eye.transform_point(GRIP),
                eye.transform_point(Vec3::new(0.0, -0.06, 0.05)),
                0.050,
            ),
        ]);
        for (a, b, r) in frame
            .arm
            .iter()
            .flat_map(|arm| limbs(arm.shoulder, &arm.joints))
        {
            pushing.0.push((a, b, r + 0.01));
        }
        let leaves = foliage(&tree.leaves, view, time_s, self.wind, &pushing);
        let mut things = vec![self.leafy(leaves, Transform3::IDENTITY)];
        if frame.arm.is_some() {
            things.extend(self.twigs(tree, Transform3::IDENTITY));
        }
        things.extend(self.on_leaves(&tree.leaves, view, time_s, &pushing));
        if let Some(mesh) = self.weather.falling(self.seed, time_s, view) {
            let drawn = thing(Arc::new(mesh), Transform3::IDENTITY, SNOW, Class::Weather);
            things.push(drawn.shines(0.5).rough(0.5, 0.0));
        }
        let mut seen = self.others.clone();
        // How finely a fruit is to be drawn here.
        let fine = |at: Vec3| {
            let far = (at - view).length();
            usize::from(far < 1.2) + usize::from(far < 0.3)
        };
        for (k, fruit) in tree.fruits.iter().enumerate() {
            let number = k as u32 + 1;
            if frame.gone.contains(&k) {
                // What is left of its stalk.
                let mut rest: Vec<Vec3> = fruit.stalk.clone();
                let up = fruit.lean * Vec3::Y;
                while rest
                    .last()
                    .is_some_and(|p| (*p - fruit.cut()).dot(up) < 0.001)
                {
                    rest.pop();
                }
                rest.push(fruit.cut() + fruit.lean * Vec3::Y * 0.0008);
                things.push(self.stalk(number, &rest, Transform3::IDENTITY));
                continue;
            }
            let at = place(fruit.at, fruit.rotation());
            let fine = fine(fruit.at);
            things.extend(self.fruit((number, fine), fruit.radius_m, fruit.tint, at, None));
            things.push(self.stalk(number, &fruit.stalk, Transform3::IDENTITY));
            things.extend(self.on_fruit((number, fine > 0), fruit, at));
            seen.push(Seen {
                number,
                at,
                radius_m: fruit.radius_m,
            });
        }
        if let Some((k, at)) = frame.held {
            let fruit = &self.tree.fruits[k];
            let number = k as u32 + 1;
            let stump = Self::stump(fruit);
            things.extend(self.fruit((number, 2), fruit.radius_m, fruit.tint, at, Some(&stump)));
            things.extend(self.on_fruit((number, true), fruit, at));
            seen.push(Seen {
                number,
                at,
                radius_m: fruit.radius_m,
            });
        }
        let stand = frame
            .arm
            .map_or_else(crate_pose, |arm| crate_on(arm.shoulder));
        let beside = stand.mul_transform(&place(
            Vec3::new(0.0, 0.0, -0.40),
            Quat::from_rotation_y(PI),
        ));
        let crates = [(CRATED, stand), (CRATED_TOO, beside)];
        let count = if frame.arm.is_some() { 1 } else { 2 };
        for (first, crate_at) in crates.into_iter().take(count) {
            for (k, fruit) in frame.lying.iter().enumerate() {
                // The ones picked have their number from the tree, and are in
                // one crate only.
                let number = match k.checked_sub(frame.before) {
                    None => first + k as u32,
                    Some(_) if first != CRATED => continue,
                    Some(later) => frame.crated[later] as u32 + 1,
                };
                let at = crate_at.mul_transform(&fruit.place);
                let fine = fine(at.translation);
                things.extend(self.fruit((number, fine), fruit.radius_m, fruit.tint, at, None));
                seen.push(Seen {
                    number,
                    at,
                    radius_m: fruit.radius_m,
                });
            }
        }
        things.extend(self.hand(moment, eye));
        things.extend(frame.arm.iter().flat_map(|arm| self.machine(arm, eye)));
        if self.weather == Weather::Rain {
            things = things.into_iter().map(Thing::wet).collect();
        }
        (things, seen)
    }

    fn hand(&self, moment: &Moment, eye: Transform3) -> Vec<Thing> {
        let parts = hand(moment.half_gap_m, moment.blades_rad);
        vec![
            thing(
                Arc::new(parts.plastic),
                eye,
                [0.022, 0.023, 0.026],
                Class::Hand,
            )
            .rough(0.5, 0.0),
            thing(Arc::new(parts.pads), eye, [0.72, 0.73, 0.74], Class::Hand).rough(0.6, 0.0),
            thing(Arc::new(parts.steel), eye, [0.42, 0.43, 0.45], Class::Hand)
                .bumpy(&self.surfaces.milled, 1.0)
                .rough(0.38, 1.0),
        ]
    }
}

/// The things as a scene, in order.
pub(crate) fn scene(things: &[Thing]) -> RenderScene {
    let mut scene = RenderScene::new();
    scene.items = things.iter().map(|thing| thing.item.clone()).collect();
    scene
}
