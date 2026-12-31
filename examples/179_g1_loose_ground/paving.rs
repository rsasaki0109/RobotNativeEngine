//! Level paving with loose slabs that rock and slick ones, from a seed.

use g1_parkour::plant::Plant;
use g1_rough_ground::walk_over::{Ground, LOW_M};
use rne_core::DeterministicRng;
use rne_ecs::Name;
use rne_math::{Quat, Transform3, Vec3};
use rne_physics::{Collider, ColliderShape, PhysicsMaterial, RigidBody, RigidBodyType};
use rne_render::{PbrMaterial, RenderSceneItem, VisualShape};
use rne_world::Transform3 as Place;

const FROM_M: f64 = -1.2;
const TO_M: f64 = 12.2;
const WIDTH_M: f64 = 2.4;
/// The stretch with the slabs, their thickness and the gaps between them.
const PAVED_M: [f64; 2] = [1.0, 10.6];
const THICK_M: f64 = 0.06;
const GAP_M: f64 = 0.008;
const DENSITY_KG_M3: f64 = 2300.0;
/// Half of the stub that a loose slab rests on.
const STUB_M: f64 = 0.05;
/// Friction of a sole on the others.
const GRIP: f64 = 0.9;

/// How much of it is not to be trusted.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Kind {
    pub(crate) seed: u64,
    /// Share of loose slabs, and how far their edges can go down.
    pub(crate) loose: f64,
    pub(crate) rocks_m: f64,
    /// Share of slick slabs, and the friction of a sole on them.
    pub(crate) slick: f64,
    pub(crate) grip: f64,
    /// Whether the loose ones are in the first half and the slick ones in the
    /// second, or all of them anywhere.
    pub(crate) apart: bool,
}

/// A slab by the middle of its top.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Slab {
    pub(crate) top: Vec3,
    pub(crate) size: Vec3,
    pub(crate) loose: bool,
    pub(crate) grip: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct Paving {
    kind: Kind,
    pub(crate) slabs: Vec<Slab>,
}

impl Paving {
    pub(crate) fn new(kind: Kind) -> Self {
        let mut dice = DeterministicRng::new(kind.seed);
        let mut any = |low: f64, high: f64| dice.uniform_f64(low, high);
        let mut slabs = Vec::new();
        let mut add = |x: [f64; 2], z: [f64; 2], loose: bool, grip: f64| {
            slabs.push(Slab {
                top: Vec3::new(0.5 * (x[0] + x[1]), LOW_M, 0.5 * (z[0] + z[1])),
                size: Vec3::new(x[1] - x[0], THICK_M, z[1] - z[0]),
                loose,
                grip,
            });
        };
        let half = 0.5 * WIDTH_M;
        add([FROM_M, PAVED_M[0]], [-half, half], false, GRIP);
        let mut x = PAVED_M[0];
        while x < PAVED_M[1] - 1e-9 {
            let mut long = any(0.32, 0.45);
            if PAVED_M[1] - x - long < 0.32 {
                long = PAVED_M[1] - x;
            }
            let mut z = -half;
            while z < half - 1e-9 {
                let mut wide = any(0.32, 0.45);
                if half - z - wide < 0.32 {
                    wide = half - z;
                }
                let first = x < 0.5 * (PAVED_M[0] + PAVED_M[1]);
                let loose = any(0.0, 1.0) < kind.loose && (first || !kind.apart);
                let slick = any(0.0, 1.0) < kind.slick && !(first && kind.apart);
                add(
                    [x, x + long],
                    [z, z + wide],
                    loose,
                    if slick { kind.grip } else { GRIP },
                );
                z += wide;
            }
            x += long;
        }
        add([PAVED_M[1], TO_M], [-half, half], false, GRIP);
        Self { kind, slabs }
    }
}

impl Paving {
    /// What all of it stands on: its middle and size.
    fn bed(&self) -> (Vec3, Vec3) {
        let high = LOW_M - THICK_M - self.kind.rocks_m;
        let long = TO_M - FROM_M;
        (
            Vec3::new(FROM_M + 0.5 * long, 0.5 * high, 0.0),
            Vec3::new(long, high, WIDTH_M),
        )
    }

    /// The size of a slab. The firm ones reach down to the bed.
    fn size(&self, slab: &Slab) -> Vec3 {
        let down = if slab.loose { 0.0 } else { self.kind.rocks_m };
        slab.size + Vec3::new(-GAP_M, down, -GAP_M)
    }
}

/// A box as drawn.
fn cuboid(at: Transform3, size: Vec3, colour: [f32; 3], rough: f32) -> RenderSceneItem {
    let [r, g, b] = colour;
    RenderSceneItem {
        shape: VisualShape::Box { size_m: size },
        transform: Transform3 {
            // The box drawn is one across.
            scale: size,
            ..at
        },
        color_rgba: [r, g, b, 1.0],
        mesh: None,
        base_color_texture: None,
        material: PbrMaterial::new([r, g, b, 1.0], rough, 0.0, [0.0; 3]),
    }
}

impl Ground for Paving {
    fn seed(&self) -> u64 {
        self.kind.seed
    }
    fn told_m(&self) -> f64 {
        1.2
    }
    fn soles_friction(&self) -> f64 {
        0.0
    }

    fn at(&self, x: f64, z: f64) -> Option<(Vec3, Vec3)> {
        (x > FROM_M && x < TO_M && z.abs() < 0.5 * WIDTH_M)
            .then(|| (Vec3::new(x, LOW_M, z), Vec3::Y))
    }

    fn drawn_now(&self, plant: &Plant) -> Vec<RenderSceneItem> {
        let mut items = vec![cuboid(
            Transform3::from_translation_rotation(self.bed().0, Quat::IDENTITY),
            self.bed().1,
            [0.30, 0.29, 0.28],
            0.95,
        )];
        for (k, slab) in self.slabs.iter().enumerate() {
            let at = plant
                .sim
                .named_transform(&format!("slab_{k}"))
                .expect("slab");
            let shade = [0.92, 1.0, 0.96][k % 3];
            let (colour, rough) = if slab.grip < GRIP {
                ([0.45, 0.72, 0.95], 0.15)
            } else if slab.loose {
                ([0.78, 0.50, 0.28], 0.9)
            } else {
                ([0.55, 0.54, 0.52], 0.9)
            };
            let at = Transform3::from_translation_rotation(at.translation, at.rotation);
            items.push(cuboid(
                at,
                self.size(slab),
                colour.map(|c| shade * c),
                rough,
            ));
        }
        items
    }

    fn lay(&self, plant: &mut Plant) {
        let mut put = |name: String, at: Vec3, size: Vec3, mass_kg: Option<f64>, friction: f64| {
            let body_type = if mass_kg.is_some() {
                RigidBodyType::Dynamic
            } else {
                RigidBodyType::Fixed
            };
            plant.sim.world_mut().spawn((
                Name(name),
                Place::from_translation_rotation(at, Quat::IDENTITY),
                RigidBody {
                    body_type,
                    mass_kg: mass_kg.unwrap_or(1.0),
                    ..RigidBody::default()
                },
                Collider {
                    shape: ColliderShape::Cuboid {
                        half_extents_m: size * 0.5,
                    },
                    material: PhysicsMaterial {
                        friction: friction as f32,
                        restitution: 0.0,
                    },
                    ..Collider::default()
                },
            ));
        };
        let (at, size) = self.bed();
        put("bed".into(), at, size, None, 1.0);
        let under = size.y;
        for (k, slab) in self.slabs.iter().enumerate() {
            let size = self.size(slab);
            let at = slab.top - Vec3::Y * 0.5 * size.y;
            // The soles have none of their own: a contact has the mean.
            let friction = 2.0 * slab.grip;
            let mass_kg = DENSITY_KG_M3 * size.x * size.y * size.z;
            put(
                format!("slab_{k}"),
                at,
                size,
                slab.loose.then_some(mass_kg),
                friction,
            );
            if slab.loose {
                let stub = Vec3::new(2.0 * STUB_M, self.kind.rocks_m, 2.0 * STUB_M);
                let at = Vec3::new(at.x, under + 0.5 * stub.y, at.z);
                put(format!("stub_{k}"), at, stub, None, 1.0);
            }
        }
    }
}
