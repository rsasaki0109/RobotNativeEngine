//! Fruit in a crate, as the physics lets it fall and roll.

use crate::form::Chance;
use crate::tree::FLATNESS;
use rne_core::SimDuration;
use rne_ecs::{Entity, World};
use rne_math::{Quat, Transform3, Vec3};
use rne_physics::{
    Collider, ColliderShape, PhysicsBackend, PhysicsMaterial, PhysicsWorldDesc, PhysicsWorldId,
    RigidBody, RigidBodyType,
};
use rne_physics_rapier::RapierBackend;
use rne_world::Transform3 as Place;

/// Inner size of a crate; walls and floor are this thick.
pub(crate) const INNER_M: Vec3 = Vec3::new(0.48, 0.29, 0.33);
pub(crate) const WALL_M: f64 = 0.012;
const STEPS_HZ: f64 = 250.0;

/// A fruit in the crate.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Lying {
    pub(crate) radius_m: f64,
    pub(crate) tint: [f32; 3],
    pub(crate) place: Transform3,
}

/// A crate, its middle on its floor at the origin, and the fruit in it.
#[allow(missing_debug_implementations)] // It holds a whole physics world.
pub(crate) struct Pile {
    world: World,
    backend: RapierBackend,
    id: PhysicsWorldId,
    fruits: Vec<(Entity, f64, [f32; 3])>,
}

/// A mandarin's hull: flatter than a ball.
fn hull(radius_m: f64) -> ColliderShape {
    let count = 40;
    let points: Vec<Vec3> = (0..count)
        .map(|k| {
            let y = 1.0 - 2.0 * (f64::from(k) + 0.5) / f64::from(count);
            let (r, turn) = ((1.0 - y * y).sqrt(), 2.399_963 * f64::from(k));
            Vec3::new(r * turn.cos(), y * FLATNESS, r * turn.sin()) * radius_m
        })
        .collect();
    ColliderShape::ConvexHull {
        points: points.into(),
    }
}

impl Pile {
    /// Throws this many fruits into the crate and waits for them to lie.
    ///
    /// # Panics
    ///
    /// When the physics refuses the scene.
    pub(crate) fn new(seed: u64, count: usize) -> Self {
        let mut backend = RapierBackend::new();
        let id = backend
            .create_world(PhysicsWorldDesc::default())
            .expect("a physics world");
        let mut pile = Self {
            world: World::new(),
            backend,
            id,
            fruits: Vec::new(),
        };
        let half = INNER_M * 0.5;
        let w = 0.05;
        for (middle, size) in [
            (
                Vec3::new(0.0, -w, 0.0),
                Vec3::new(half.x + w, w, half.z + w),
            ),
            (
                Vec3::new(half.x + w, 0.5, 0.0),
                Vec3::new(w, 0.5, half.z + w),
            ),
            (
                Vec3::new(-half.x - w, 0.5, 0.0),
                Vec3::new(w, 0.5, half.z + w),
            ),
            (Vec3::new(0.0, 0.5, half.z + w), Vec3::new(half.x, 0.5, w)),
            (Vec3::new(0.0, 0.5, -half.z - w), Vec3::new(half.x, 0.5, w)),
        ] {
            let shape = ColliderShape::Cuboid {
                half_extents_m: size,
            };
            pile.add(
                shape,
                RigidBodyType::Fixed,
                middle,
                Quat::IDENTITY,
                Vec3::ZERO,
                0.0,
            );
        }
        let mut chance = Chance::new(seed, 2);
        for k in 0..count {
            let (layer, slot) = (k / 28, k % 28);
            let jitter = chance.direction() * 0.003;
            let at = Vec3::new(
                (slot % 7) as f64 * 0.066 - 0.198,
                0.05 + layer as f64 * 0.062,
                (slot / 7) as f64 * 0.072 - 0.108,
            );
            let turn = Quat::from_axis_angle(chance.direction(), chance.within(0.0, 3.1));
            let bright = chance.within(0.82, 1.06) as f32;
            let tint = [bright, bright * chance.within(0.92, 1.08) as f32, bright];
            pile.put(
                chance.within(0.025, 0.032),
                tint,
                at + jitter,
                turn,
                Vec3::ZERO,
            );
        }
        pile.run(3.0);
        pile
    }

    fn add(
        &mut self,
        shape: ColliderShape,
        body_type: RigidBodyType,
        at: Vec3,
        turn: Quat,
        speed: Vec3,
        mass_kg: f64,
    ) -> Entity {
        let material = PhysicsMaterial {
            friction: 0.5,
            restitution: 0.1,
        };
        self.world
            .spawn((
                RigidBody {
                    body_type,
                    mass_kg,
                    linear_velocity_m_s: speed,
                    ..RigidBody::default()
                },
                Collider {
                    shape,
                    material,
                    ..Collider::default()
                },
                Place::from_translation_rotation(at, turn),
            ))
            .id()
    }

    /// Lets a fruit go here.
    pub(crate) fn put(&mut self, radius_m: f64, tint: [f32; 3], at: Vec3, turn: Quat, speed: Vec3) {
        // As heavy as water, less the air under the peel.
        let mass_kg = 870.0 * 4.0 / 3.0 * std::f64::consts::PI * radius_m.powi(3) * FLATNESS;
        let body = self.add(
            hull(radius_m),
            RigidBodyType::Dynamic,
            at,
            turn,
            speed,
            mass_kg,
        );
        self.fruits.push((body, radius_m, tint));
    }

    /// Lets time pass.
    ///
    /// # Panics
    ///
    /// When the physics fails.
    pub(crate) fn run(&mut self, time_s: f64) {
        let dt = SimDuration::from_ticks((1.0e9 / STEPS_HZ) as u64);
        for _ in 0..(time_s * STEPS_HZ).round() as usize {
            self.backend
                .sync_from_ecs(&mut self.world, self.id)
                .expect("bodies");
            self.backend.step(self.id, dt).expect("a step");
            self.backend
                .sync_to_ecs(&mut self.world, self.id)
                .expect("poses");
        }
    }

    /// Where the fruits are, in the order they came.
    pub(crate) fn lying(&self) -> Vec<Lying> {
        let place = |body: Entity| {
            self.world
                .get::<Place>(body)
                .map_or(Transform3::IDENTITY, |place| Transform3 {
                    translation: place.translation,
                    rotation: place.rotation,
                    scale: Vec3::ONE,
                })
        };
        self.fruits
            .iter()
            .map(|(body, radius_m, tint)| Lying {
                radius_m: *radius_m,
                tint: *tint,
                place: place(*body),
            })
            .collect()
    }
}
