//! Slabs of different heights with stairs between them, from a seed.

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
const SUNK_M: f64 = 0.3;

/// How uneven, and how high each of the stairs is.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Kind {
    pub(crate) seed: u64,
    /// Heights of the slabs lie within this much, from the lowest to the highest.
    pub(crate) uneven_m: f64,
    pub(crate) stair_m: f64,
    /// The share of the slabs that have sunk out of reach.
    pub(crate) sunk: f64,
}

/// A block by the middle of its level top.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Block {
    pub(crate) top: Vec3,
    pub(crate) size: Vec3,
}

#[derive(Clone, Debug)]
pub(crate) struct Blocks {
    seed: u64,
    pub(crate) blocks: Vec<Block>,
}

impl Blocks {
    pub(crate) fn new(kind: Kind) -> Self {
        let mut dice = DeterministicRng::new(kind.seed);
        let mut any = |low: f64, high: f64| dice.uniform_f64(low, high);
        let mut blocks = Vec::new();
        let mut add = |x: [f64; 2], z: [f64; 2], top: f64| {
            blocks.push(Block {
                top: Vec3::new(0.5 * (x[0] + x[1]), LOW_M + top, 0.5 * (z[0] + z[1])),
                size: Vec3::new(x[1] - x[0], LOW_M + top, z[1] - z[0]),
            });
        };
        let half = 0.5 * WIDTH_M;
        let whole = [-half, half];
        let mut slabs =
            |from: f64, to: f64, level: f64, add: &mut dyn FnMut([f64; 2], [f64; 2], f64)| {
                let mut x = from;
                while x < to - 1e-9 {
                    let mut long = any(0.30, 0.45);
                    if to - x - long < 0.30 {
                        long = to - x;
                    }
                    let mut z = -half;
                    while z < half - 1e-9 {
                        let mut wide = any(0.25, 0.45);
                        if half - z - wide < 0.25 {
                            wide = half - z;
                        }
                        add([x, x + long], [z, z + wide], {
                            let sunk = any(0.0, 1.0) < kind.sunk;
                            level + any(-0.5, 0.5) * kind.uneven_m - if sunk { SUNK_M } else { 0.0 }
                        });
                        z += wide;
                    }
                    x += long;
                }
            };
        add([FROM_M, 1.0], whole, 0.0);
        slabs(1.0, 4.4, 0.0, &mut add);
        let deep = 0.32;
        for k in 1..=3 {
            let up = kind.stair_m * f64::from(k);
            let on = deep * f64::from(k - 1);
            if k < 3 {
                add([4.4 + on, 4.4 + on + deep], whole, up);
                add([7.0 - on - deep, 7.0 - on], whole, up);
            } else {
                add([4.4 + on, 7.0 - on], whole, up);
            }
        }
        slabs(7.0, 10.6, 0.0, &mut add);
        add([10.6, TO_M], whole, 0.0);
        Self {
            seed: kind.seed,
            blocks,
        }
    }
}

impl Blocks {
    pub(crate) fn drawn(&self) -> Vec<RenderSceneItem> {
        self.blocks
            .iter()
            .enumerate()
            .map(|(k, block)| {
                // Light and dark by turns, to tell one from the next.
                let shade = [0.50, 0.62, 0.56][k % 3];
                let colour = [shade, 0.97 * shade, 0.9 * shade, 1.0];
                RenderSceneItem {
                    shape: VisualShape::Box { size_m: block.size },
                    transform: Transform3 {
                        translation: block.top - Vec3::Y * 0.5 * block.size.y,
                        rotation: Quat::IDENTITY,
                        // The box drawn is one across.
                        scale: block.size,
                    },
                    color_rgba: colour,
                    mesh: None,
                    base_color_texture: None,
                    material: PbrMaterial::new(colour, 0.9, 0.0, [0.0; 3]),
                }
            })
            .collect()
    }
}

impl Ground for Blocks {
    fn seed(&self) -> u64 {
        self.seed
    }

    fn told_m(&self) -> f64 {
        1.2
    }

    fn at(&self, x: f64, z: f64) -> Option<(Vec3, Vec3)> {
        self.blocks
            .iter()
            .find(|block| {
                let off = Vec3::new(x, 0.0, z) - block.top;
                off.x.abs() <= 0.5 * block.size.x && off.z.abs() <= 0.5 * block.size.z
            })
            .map(|block| (Vec3::new(x, block.top.y, z), Vec3::Y))
    }

    fn lay(&self, plant: &mut Plant) {
        for (k, block) in self.blocks.iter().enumerate() {
            plant.sim.world_mut().spawn((
                Name(format!("block_{k}")),
                Place::from_translation_rotation(
                    block.top - Vec3::Y * 0.5 * block.size.y,
                    Quat::IDENTITY,
                ),
                RigidBody {
                    body_type: RigidBodyType::Fixed,
                    ..RigidBody::default()
                },
                Collider {
                    shape: ColliderShape::Cuboid {
                        half_extents_m: block.size * 0.5,
                    },
                    material: PhysicsMaterial {
                        friction: 1.0,
                        restitution: 0.0,
                    },
                    ..Collider::default()
                },
            ));
        }
    }
}
