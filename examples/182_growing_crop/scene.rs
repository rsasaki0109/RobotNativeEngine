//! The crop in its house as a scene, pictures of it, and what is true in them.

use crate::form::{Chance, Form};
use crate::growth::{spring, Day, Plant, TURNS_RED};
use crate::house::{house, spots};
use crate::paint::{bumps, mid_vein, mix, picture, rough, side_vein, times};
use crate::plant::{parts, Kind, Part, Shapes, Spot};
use rne_math::{Mat3, Quat, Transform3, Vec3};
use rne_render::{
    Camera, ImageFrame, PbrMaterial, RenderScene, RenderSceneItem, TriangleMesh, VisualShape,
};
use rne_render_cpu::{CpuRenderOutput, PathTracer, PathTracerConfig, PreparedScene};
use std::sync::Arc;

/// What a thing is, for the labels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum Class {
    Sky = 0,
    House = 1,
    Floor = 2,
    Gutter = 3,
    String = 4,
    Stem = 5,
    Leaf = 6,
    Truss = 7,
    Flower = 8,
    /// Fruits that are still green, that turn, and that are ripe.
    Green = 9,
    Turning = 10,
    Ripe = 11,
}

impl Class {
    pub(crate) const ALL: [(Self, &'static str, [u8; 3]); 12] = [
        (Self::Sky, "sky", [22, 24, 28]),
        (Self::House, "house", [70, 74, 82]),
        (Self::Floor, "floor", [44, 47, 54]),
        (Self::Gutter, "gutter", [110, 104, 92]),
        (Self::String, "string", [150, 150, 160]),
        (Self::Stem, "stem", [64, 140, 220]),
        (Self::Leaf, "leaf", [76, 175, 80]),
        (Self::Truss, "truss", [170, 110, 220]),
        (Self::Flower, "flower", [250, 225, 60]),
        (Self::Green, "green fruit", [150, 235, 190]),
        (Self::Turning, "turning fruit", [255, 150, 40]),
        (Self::Ripe, "ripe fruit", [235, 45, 45]),
    ];
}

impl Class {
    /// The color that stands for it.
    pub(crate) fn color(self) -> [u8; 3] {
        Self::ALL[self as usize].2
    }
}

/// A thing in the scene with what it is.
#[derive(Clone, Debug)]
pub(crate) struct Thing {
    item: RenderSceneItem,
    pub(crate) class: Class,
    /// Number of the plant that it is a part of, from one.
    pub(crate) plant: u32,
    pub(crate) through: f32,
}

impl Thing {
    pub(crate) fn of(
        mesh: Arc<TriangleMesh>,
        at: Transform3,
        color: [f32; 3],
        class: Class,
    ) -> Self {
        Self {
            item: RenderSceneItem {
                transform: at,
                shape: VisualShape::DynamicMesh,
                color_rgba: [color[0], color[1], color[2], 1.0],
                mesh: Some(mesh),
                base_color_texture: None,
                material: PbrMaterial::new([1.0; 4], 0.7, 0.0, [0.0; 3]),
            },
            class,
            plant: 0,
            through: 0.0,
        }
    }

    pub(crate) fn new(form: Form, color: [f32; 3], class: Class) -> Self {
        Self::of(Arc::new(form.finish()), Transform3::IDENTITY, color, class)
    }

    pub(crate) fn painted(mut self, picture: &Arc<ImageFrame>) -> Self {
        self.item.base_color_texture = Some(picture.clone());
        self
    }

    fn bumpy(mut self, bumps: &Arc<ImageFrame>) -> Self {
        self.item.material.normal_texture = Some(bumps.clone());
        self.item.material.normal_strength = 1.0;
        self
    }

    pub(crate) fn rough(mut self, roughness: f32, metallic: f32) -> Self {
        self.item.material.roughness = roughness;
        self.item.material.metallic = metallic;
        self
    }

    pub(crate) fn shines(mut self, through: f32) -> Self {
        self.through = through;
        self
    }
}

/// What the camera saw.
#[allow(missing_debug_implementations)] // Mostly pixels.
pub(crate) struct Shot {
    pub(crate) camera: Camera,
    pub(crate) view: Transform3,
    pub(crate) output: CpuRenderOutput,
    /// What each item of the picture is, and of which plant.
    pub(crate) what: Vec<(Class, u32)>,
}

/// A house full of plants that grow.
#[allow(missing_debug_implementations)] // Pictures and meshes.
pub(crate) struct Crop {
    seed: u64,
    pub(crate) spots: Vec<Spot>,
    pub(crate) plants: Vec<Plant>,
    chances: Vec<Chance>,
    days: Vec<Day>,
    pub(crate) day: usize,
    pub(crate) shapes: Shapes,
    leaf: [Arc<ImageFrame>; 2],
    pub(crate) still: Vec<Thing>,
    prepared: Arc<PreparedScene>,
}

/// The mean of the crop on a day.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Mean {
    pub(crate) day: usize,
    pub(crate) nodes: f64,
    pub(crate) leaves: f64,
    pub(crate) lai: f64,
    pub(crate) flowers: f64,
    pub(crate) fruits: f64,
    pub(crate) ripe: f64,
    pub(crate) picked_kg_m2: f64,
}

fn leaf_pictures() -> [Arc<ImageFrame>; 2] {
    let across = |u: f64| 2.0 * u - 1.0;
    let color = |u: f64, v: f64| {
        let base = times([66.0, 104.0, 40.0], 1.0 + 0.30 * rough(u, v, 10, 4, 40));
        let pale = mix(base, [150.0, 176.0, 92.0], 0.6);
        let veined = mix(base, pale, 0.55 * side_vein(across(u), v, 40));
        mix(veined, [160.0, 182.0, 104.0], 0.8 * mid_vein(across(u), v))
    };
    let height = |u: f64, v: f64| {
        0.006 * rough(u, v, 14, 3, 7)
            - 0.010 * side_vein(across(u), v, 40)
            - 0.012 * mid_vein(across(u), v)
    };
    [picture(512, 512, color), bumps(512, 512, height)]
}

/// The skin of a fruit on its way: green, paler, orange, red.
fn skin(ripe: f64) -> [f32; 3] {
    let steps = [
        (0.0, [0.10, 0.20, 0.03]),
        (0.6, [0.17, 0.27, 0.06]),
        (TURNS_RED, [0.36, 0.36, 0.10]),
        (0.91, [0.62, 0.26, 0.03]),
        (0.97, [0.62, 0.075, 0.012]),
        (1.1, [0.50, 0.018, 0.008]),
    ];
    let next = steps
        .iter()
        .position(|(at, _)| *at > ripe)
        .unwrap_or(steps.len() - 1)
        .max(1);
    let (a, b) = (steps[next - 1], steps[next]);
    let color = mix(a.1, b.1, (ripe - a.0) / (b.0 - a.0));
    color.map(|c| c as f32)
}

pub(crate) fn prepare(base: Option<Arc<PreparedScene>>, things: &[Thing]) -> PreparedScene {
    let mut scene = RenderScene::new();
    scene.items = things.iter().map(|thing| thing.item.clone()).collect();
    match base {
        None => {
            let mut made = PreparedScene::for_paths(&scene);
            made.shine_through(|item| things[item].through);
            made
        }
        Some(base) => PreparedScene::upon(base, &scene),
    }
}

/// A camera at `at` that looks at `to`.
pub(crate) fn looking(at: Vec3, to: Vec3) -> Transform3 {
    let back = (at - to).normalize();
    let right = Vec3::Y.cross(back).normalize();
    Transform3 {
        translation: at,
        rotation: Quat::from_mat3(&Mat3::from_cols(right, back.cross(right), back)),
        scale: Vec3::ONE,
    }
}

/// Light with the sun this high, in parts of a half turn from east, and this much of the
/// sky under clouds.
pub(crate) fn daylight((sun, clouds): (f64, f64), samples: u32, seed: u64) -> PathTracerConfig {
    let turn = std::f64::consts::PI * sun;
    let (x, up) = (-turn.cos(), turn.sin());
    let clear = (1.0 - clouds) as f32;
    let mixed = |a: [f32; 3], b: [f32; 3]| [0, 1, 2].map(|k| a[k] * clear + b[k] * (1.0 - clear));
    let low = (1.0 - up.max(0.0)) as f32;
    PathTracerConfig {
        samples,
        bounces: 5,
        sun_direction: [x as f32, (0.85 * up) as f32, 0.45],
        sun_rgb: [4.4, 4.0 - 0.9 * low, 3.3 - 1.9 * low].map(|c| c * clear),
        sun_radius_rad: 0.02,
        zenith_rgb: mixed([0.26, 0.44, 0.82], [1.7, 1.76, 1.84]),
        horizon_rgb: mixed([0.75, 0.88, 1.05], [1.5, 1.56, 1.62]),
        exposure: 1.0,
        lens_radius_m: 0.0008,
        focus_m: 2.0,
        seed,
        threads: 0,
        ..PathTracerConfig::default()
    }
}

impl Crop {
    pub(crate) fn new(seed: u64, days: usize) -> Self {
        let spots = spots(seed);
        let mut chances: Vec<Chance> = spots
            .iter()
            .map(|spot| Chance::new(spot.seed, 41))
            .collect();
        let plants = chances.iter_mut().map(Plant::young).collect();
        let still = house(&spots);
        let prepared = Arc::new(prepare(None, &still));
        Self {
            seed,
            spots,
            plants,
            chances,
            days: spring(&mut Chance::new(seed, 42), days),
            day: 0,
            shapes: Shapes::new(),
            leaf: leaf_pictures(),
            still,
            prepared,
        }
    }

    /// Lets the crop grow until this day.
    pub(crate) fn grow_to(&mut self, day: usize) {
        for day in &self.days[self.day.min(day)..day] {
            for (plant, chance) in self.plants.iter_mut().zip(&mut self.chances) {
                plant.live(day, chance);
            }
        }
        self.day = self.day.max(day);
    }

    pub(crate) fn mean(&self) -> Mean {
        let count = self.plants.len() as f64;
        let of = |what: &dyn Fn(&Plant) -> f64| self.plants.iter().map(what).sum::<f64>() / count;
        Mean {
            day: self.day,
            nodes: of(&|p| p.nodes),
            leaves: of(&|p| p.leaves_m2.iter().filter(|a| **a > 0.0).count() as f64),
            lai: of(&|p| p.lai()),
            flowers: of(&|p| p.fruits.iter().filter(|f| f.flowers()).count() as f64),
            fruits: of(&|p| p.fruits.iter().filter(|f| !f.flowers()).count() as f64),
            ripe: of(&|p| p.fruits.iter().filter(|f| f.ripe >= 1.0).count() as f64),
            picked_kg_m2: of(&|p| p.picked_g_m2) / 1000.0,
        }
    }

    pub(crate) fn thing(&self, part: Part, plant: u32) -> Thing {
        let Part { kind, mesh, at } = part;
        let mut thing = match kind {
            Kind::Stem => Thing::of(mesh, at, [0.20, 0.30, 0.09], Class::Stem).rough(0.6, 0.0),
            Kind::Truss => Thing::of(mesh, at, [0.18, 0.29, 0.07], Class::Truss).rough(0.6, 0.0),
            Kind::Calyx => Thing::of(mesh, at, [0.13, 0.24, 0.05], Class::Truss).rough(0.6, 0.0),
            Kind::Flower => Thing::of(mesh, at, [0.85, 0.66, 0.03], Class::Flower)
                .rough(0.6, 0.0)
                .shines(0.3),
            Kind::Leaf => Thing::of(mesh, at, [1.0; 3], Class::Leaf)
                .painted(&self.leaf[0])
                .bumpy(&self.leaf[1])
                .rough(0.5, 0.0)
                .shines(0.40),
            Kind::Fruit(ripe) => {
                let class = if ripe < TURNS_RED {
                    Class::Green
                } else if ripe < 1.0 {
                    Class::Turning
                } else {
                    Class::Ripe
                };
                Thing::of(mesh, at, skin(ripe), class).rough(0.22, 0.0)
            }
        };
        thing.plant = plant;
        thing
    }

    /// All plants, finer near `eye`.
    pub(crate) fn things(&self, eye: Vec3) -> Vec<Thing> {
        let mut all = Vec::new();
        for (k, (plant, spot)) in self.plants.iter().zip(&self.spots).enumerate() {
            let off = eye - spot.foot;
            let far = off.x.hypot(off.z);
            let fine = if far < 1.3 { 2 } else { usize::from(far < 4.5) };
            let parts = parts(plant, spot, &self.shapes, fine);
            all.extend(parts.into_iter().map(|part| self.thing(part, k as u32 + 1)));
        }
        all
    }

    /// Takes a picture with the sun this high, in parts of a half turn from east, and
    /// this much of the sky under clouds.
    pub(crate) fn shoot(
        &self,
        view: Transform3,
        size: [u32; 2],
        samples: u32,
        (sun, clouds): (f64, f64),
    ) -> Shot {
        let things = self.things(view.translation);
        let first = self.still.len();
        let mut prepared = prepare(Some(self.prepared.clone()), &things);
        prepared.shine_through(|item| things[item - first].through);
        let mut camera = Camera::new(size[0], size[1], 58.0_f64.to_radians());
        camera.near_m = 0.01;
        camera.far_m = 60.0;
        let seed = self.seed ^ (self.day as u64) << 24;
        let config = daylight((sun, clouds), samples, seed);
        let output = PathTracer::new(config).render(&camera, &view, &prepared);
        let what = self
            .still
            .iter()
            .chain(&things)
            .map(|thing| (thing.class, thing.plant))
            .collect();
        Shot {
            camera,
            view,
            output,
            what,
        }
    }
}
