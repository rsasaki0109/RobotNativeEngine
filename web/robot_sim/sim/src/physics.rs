//! The Rapier world: rigid bodies, colliders, joints and the step, plus what
//! the page needs to draw them (each collider's shape and colour).
//!
//! The world is Z-up and in metres; the floor is the plane z = 0. Colliders
//! belong to one of four collision groups: the building and furniture
//! ([`ENV`]), loose objects that can be pushed or picked up ([`OBJECT`]),
//! people ([`PERSON`]), and the robot ([`ROBOT`]). The robot does not collide
//! with itself, and its sensors do not see it.

use crate::look::{color_at, Look};
use rapier3d::prelude::*;
use serde::Serialize;

/// The building and its furniture.
pub const ENV: Group = Group::GROUP_1;
/// Loose objects: boxes that can be pushed and things that can be picked up.
pub const OBJECT: Group = Group::GROUP_2;
/// The robot's links.
pub const ROBOT: Group = Group::GROUP_3;
/// People walking around.
pub const PERSON: Group = Group::GROUP_4;
/// All that the robot's sensors see.
pub const VISIBLE: Group = ENV.union(OBJECT).union(PERSON);

/// Physics steps per second.
pub const STEP_HZ: f64 = 200.0;

/// Rolling resistance: how fast a lying cylinder's spin about its axis would slow down if nothing
/// else held it. Rolling on the floor it is a third of that, about 0.2 m/s² for a can.
const ROLLING_RAD_S2: Real = 20.0;
/// A cylinder lies when its axis goes up less steeply than this (the sine).
const LYING: Real = 0.5;

/// A colour as 0xRRGGBB, kept in each collider's user data for drawing.
pub type Rgb = u32;

/// The Rapier sets and pipeline of one world.
pub struct Physics {
    pub bodies: RigidBodySet,
    pub colliders: ColliderSet,
    pub impulse_joints: ImpulseJointSet,
    pub multibody_joints: MultibodyJointSet,
    pub query: QueryPipeline,
    islands: IslandManager,
    broad_phase: DefaultBroadPhase,
    narrow_phase: NarrowPhase,
    ccd: CCDSolver,
    pipeline: PhysicsPipeline,
    params: IntegrationParameters,
    gravity: Vector<Real>,
    /// The bodies that are cylinders about their z axis.
    cylinders: Vec<RigidBodyHandle>,
    /// Every body to draw, in the order of [`Physics::poses`].
    drawn: Vec<Drawn>,
}

struct Drawn {
    body: RigidBodyHandle,
    name: String,
}

impl Default for Physics {
    fn default() -> Self {
        Self::new()
    }
}

impl Physics {
    pub fn new() -> Self {
        let params = IntegrationParameters {
            dt: (1.0 / STEP_HZ) as Real,
            // Stiffer contacts than the default 30 Hz: a light object squeezed by the gripper
            // otherwise sinks millimetres into the fingers (the contact spring scales with mass).
            contact_natural_frequency: 60.0,
            ..IntegrationParameters::default()
        };
        Self {
            bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            query: QueryPipeline::new(),
            islands: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::new(),
            ccd: CCDSolver::new(),
            pipeline: PhysicsPipeline::new(),
            params,
            gravity: vector![0.0, 0.0, -9.81],
            cylinders: Vec::new(),
            drawn: Vec::new(),
        }
    }

    /// Adds a body with its colliders (each with a colour) and draws it under `name`.
    pub fn add(
        &mut self,
        name: &str,
        body: RigidBody,
        colliders: Vec<(ColliderBuilder, Rgb)>,
    ) -> RigidBodyHandle {
        let plain = |rgb| Look::plain(rgb).pack([0.0; 3]);
        let colliders = (colliders.into_iter()).map(|(c, rgb)| (c, plain(rgb)));
        self.add_with_looks(name, body, colliders.collect())
    }

    /// The same, each collider with its packed [`Look`].
    pub(crate) fn add_with_looks(
        &mut self,
        name: &str,
        body: RigidBody,
        colliders: Vec<(ColliderBuilder, u128)>,
    ) -> RigidBodyHandle {
        let handle = self.bodies.insert(body);
        for (builder, look) in colliders {
            self.colliders.insert_with_parent(
                builder.user_data(look).build(),
                handle,
                &mut self.bodies,
            );
        }
        self.drawn.push(Drawn {
            body: handle,
            name: name.to_string(),
        });
        handle
    }

    /// Has the rolling of `body`, a cylinder about its z axis, slowed down where it lies.
    pub(crate) fn slow_rolling(&mut self, body: RigidBodyHandle) {
        self.cylinders.push(body);
    }

    /// Rolling resistance, which Rapier has none of. Without it a cylinder lying on the floor rolls off by
    /// itself and never stops: Rapier keeps a contact until the body has turned by a degree, and so
    /// long it moves away backwards with the surface, and the floor pushes the cylinder on.
    fn resist_rolling(&mut self) {
        let most = ROLLING_RAD_S2 * self.params.dt;
        for &handle in &self.cylinders {
            let body = &mut self.bodies[handle];
            let axis = body.rotation() * Vector::z();
            if body.is_sleeping() || axis.z.abs() > LYING {
                continue;
            }
            let spin = body.angvel().dot(&axis);
            let angvel = body.angvel() - axis * spin.clamp(-most, most);
            body.set_angvel(angvel, false);
        }
    }

    /// Advances one step.
    pub fn step(&mut self) {
        self.resist_rolling();
        self.pipeline.step(
            &self.gravity,
            &self.params,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.ccd,
            Some(&mut self.query),
            &(),
            &(),
        );
    }

    /// Refreshes the query pipeline without stepping (after building the world).
    pub fn update_queries(&mut self) {
        self.query.update(&self.colliders);
    }

    /// The distance along a ray to the first collider in `groups`, up to `max_m`.
    pub fn cast(
        &self,
        origin: Point<Real>,
        dir: Vector<Real>,
        max_m: Real,
        groups: Group,
    ) -> Option<(ColliderHandle, Real)> {
        let filter = QueryFilter::new().groups(InteractionGroups::new(Group::ALL, groups));
        self.query.cast_ray(
            &self.bodies,
            &self.colliders,
            &Ray::new(origin, dir),
            max_m,
            true,
            filter,
        )
    }

    /// The same, with the colour of what it hits there, and which way its surface faces.
    pub(crate) fn cast_color(
        &self,
        origin: Point<Real>,
        dir: Vector<Real>,
        max_m: Real,
        groups: Group,
    ) -> Option<(Real, Rgb, [f32; 3])> {
        let filter = QueryFilter::new().groups(InteractionGroups::new(Group::ALL, groups));
        let ray = Ray::new(origin, dir);
        let (c, hit) = (self.query).cast_ray_and_get_normal(
            &self.bodies,
            &self.colliders,
            &ray,
            max_m,
            true,
            filter,
        )?;
        let collider = &self.colliders[c];
        let mut p = ray.point_at(hit.time_of_impact);
        if let Some(body) = collider.parent() {
            p = self.bodies[body].position().inverse_transform_point(&p);
        }
        let n = hit.normal;
        let rgb = color_at(collider.user_data, [p.x, p.y, p.z]);
        Some((hit.time_of_impact, rgb, [n.x, n.y, n.z]))
    }

    /// Whether any collider of `body` touches a collider in `groups`.
    pub fn touches(&self, body: RigidBodyHandle, groups: Group) -> bool {
        let Some(rb) = self.bodies.get(body) else {
            return false;
        };
        rb.colliders().iter().any(|&c| {
            self.narrow_phase.contact_pairs_with(c).any(|pair| {
                let other = if pair.collider1 == c {
                    pair.collider2
                } else {
                    pair.collider1
                };
                pair.has_any_active_contact
                    && self
                        .colliders
                        .get(other)
                        .is_some_and(|o| o.collision_groups().memberships.intersects(groups))
            })
        })
    }

    /// The colliders touching `body`'s colliders, with any active contact.
    pub fn contacts_of(&self, body: RigidBodyHandle) -> Vec<ColliderHandle> {
        let Some(rb) = self.bodies.get(body) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for &c in rb.colliders() {
            for pair in self.narrow_phase.contact_pairs_with(c) {
                if pair.has_any_active_contact {
                    out.push(if pair.collider1 == c {
                        pair.collider2
                    } else {
                        pair.collider1
                    });
                }
            }
        }
        out
    }

    /// What the page draws: every body's colliders, in body order.
    pub fn scene(&self) -> Vec<BodyView> {
        self.drawn
            .iter()
            .map(|d| {
                let rb = &self.bodies[d.body];
                let parts = rb
                    .colliders()
                    .iter()
                    .filter_map(|&c| {
                        let collider = &self.colliders[c];
                        let pose = collider.position_wrt_parent().copied().unwrap_or_default();
                        let shape = collider.shape();
                        let (kind, size) = if let Some(b) = shape.as_cuboid() {
                            (
                                "box",
                                vec![b.half_extents.x, b.half_extents.y, b.half_extents.z],
                            )
                        } else if let Some(cy) = shape.as_cylinder() {
                            ("cylinder", vec![cy.radius, cy.half_height])
                        } else if let Some(ball) = shape.as_ball() {
                            ("ball", vec![ball.radius])
                        } else if let Some(cap) = shape.as_capsule() {
                            ("capsule", vec![cap.radius, cap.half_height()])
                        } else {
                            return None;
                        };
                        let q = pose.rotation;
                        Some(PartView {
                            kind,
                            size,
                            pos: [pose.translation.x, pose.translation.y, pose.translation.z],
                            quat: [q.i, q.j, q.k, q.w],
                            color: collider.user_data as u32 & 0xff_ffff,
                        })
                    })
                    .collect();
                BodyView {
                    name: d.name.clone(),
                    dynamic: !rb.is_fixed(),
                    parts,
                }
            })
            .collect()
    }

    /// Every drawn body's pose as x, y, z, qx, qy, qz, qw, in [`Physics::scene`] order.
    pub fn poses(&self) -> Vec<f32> {
        let mut out = Vec::with_capacity(self.drawn.len() * 7);
        for d in &self.drawn {
            let p = self.bodies[d.body].position();
            let q = p.rotation;
            out.extend_from_slice(&[
                p.translation.x,
                p.translation.y,
                p.translation.z,
                q.i,
                q.j,
                q.k,
                q.w,
            ]);
        }
        out
    }
}

/// One body as the page draws it.
#[derive(Debug, Serialize)]
pub struct BodyView {
    pub name: String,
    pub dynamic: bool,
    pub parts: Vec<PartView>,
}

/// One collider of a body: `box` (half extents), `cylinder` (radius, half height, along the
/// part's y axis), `ball` (radius) or `capsule` (radius, half height, along y).
#[derive(Debug, Serialize)]
pub struct PartView {
    pub kind: &'static str,
    pub size: Vec<f32>,
    pub pos: [f32; 3],
    pub quat: [f32; 4],
    pub color: Rgb,
}

/// A box collider with half extents, at a position in its body.
pub fn cuboid(half: [f32; 3], at: [f32; 3]) -> ColliderBuilder {
    ColliderBuilder::cuboid(half[0], half[1], half[2]).translation(vector![at[0], at[1], at[2]])
}

/// A cylinder standing along z, at a position in its body.
pub fn upright_cylinder(radius: f32, half_height: f32, at: [f32; 3]) -> ColliderBuilder {
    ColliderBuilder::cylinder(half_height, radius).position(Isometry::new(
        vector![at[0], at[1], at[2]],
        vector![std::f32::consts::FRAC_PI_2, 0.0, 0.0],
    ))
}

/// Collision groups: a member of `member`, colliding with everything but the robot when it is
/// the robot, else with everything.
pub fn groups(member: Group) -> InteractionGroups {
    if member == ROBOT {
        InteractionGroups::new(ROBOT, VISIBLE)
    } else {
        InteractionGroups::new(member, Group::ALL)
    }
}
