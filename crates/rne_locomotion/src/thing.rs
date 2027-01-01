//! Loose rigid things that the robot can touch, push, grip and carry.

use crate::quadruped::{sphere_terrain_gap, LocomotionError, GRAVITY_M_S2};
use rne_dynamics::{ArticulatedModel, ContactAnchor, ContactPoint, CoupledBody, CoupledContact};
use rne_ecs::{Entity, World};
use rne_math::{Quat, Vec3};
use rne_physics::ColliderShape;
use rne_robot::{FloatingBase, Robot};
use rne_urdf_import::{parse_urdf_document, spawn_urdf_document_with_config, UrdfSpawnConfig};
use std::f64::consts::TAU;

/// The shape of a [`Thing`], about its middle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ThingShape {
    /// A box.
    Box {
        /// Half its sides, in meters.
        half_m: Vec3,
    },
    /// A cylinder along z.
    Cylinder {
        /// Radius, in meters.
        radius_m: f64,
        /// Half its height, in meters.
        half_height_m: f64,
    },
}

/// A solid thing of even density.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thing {
    /// Its shape.
    pub shape: ThingShape,
    /// Mass, in kilograms.
    pub mass_kg: f64,
    /// Coulomb friction coefficient on the terrain.
    pub ground_friction: f64,
    /// Coulomb friction coefficient on the robot.
    pub robot_friction: f64,
}

/// Where a thing is and how it moves, in the locomotion frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThingState {
    /// Its middle, in meters.
    pub position_m: Vec3,
    /// Its rotation from its own frame.
    pub rotation: Quat,
    /// Velocity of its middle, in meters per second.
    pub linear_velocity_m_s: Vec3,
    /// Turning rate, in radians per second.
    pub angular_velocity_rad_s: Vec3,
}

/// Points around each end of a cylinder that can touch the terrain.
const RIM_POINTS: usize = 8;
/// A thing and the terrain join a step's contacts when they are this close, and a thing and the
/// robot: farther than anything moves in a step.
pub(crate) const MARGIN_M: f64 = 0.01;
const TOUCH_M: f64 = 0.003;
/// A thing rests once it has been slower than this for so long, in m/s, rad/s and s.
const REST_SPEEDS: [f64; 2] = [0.01, 0.1];
const REST_FOR_S: f64 = 0.25;

impl ThingShape {
    fn is_valid(&self) -> bool {
        let sizes = match *self {
            Self::Box { half_m } => half_m.to_array(),
            Self::Cylinder {
                radius_m,
                half_height_m,
            } => [radius_m, radius_m, half_height_m],
        };
        sizes.iter().all(|size| size.is_finite() && *size > 0.0)
    }

    /// The radius of the ball about its middle that holds it, in meters.
    pub fn bounding_radius_m(&self) -> f64 {
        match *self {
            Self::Box { half_m } => half_m.length(),
            Self::Cylinder {
                radius_m,
                half_height_m,
            } => radius_m.hypot(half_height_m),
        }
    }

    /// The distance of `point_m`, in the thing's frame, from its surface (negative inside) and the
    /// unit normal of the surface there.
    pub fn distance_m(&self, point_m: Vec3) -> (f64, Vec3) {
        let sign = |value: f64| if value < 0.0 { -1.0 } else { 1.0 };
        match *self {
            Self::Box { half_m } => {
                let over = point_m.abs() - half_m;
                let out = over.max(Vec3::ZERO);
                let signs = Vec3::new(sign(point_m.x), sign(point_m.y), sign(point_m.z));
                let far = out.length();
                if far > 1.0e-9 {
                    return (far, out * signs / far);
                }
                let deepest = over.x.max(over.y).max(over.z);
                let axis = if over.x == deepest {
                    Vec3::X
                } else if over.y == deepest {
                    Vec3::Y
                } else {
                    Vec3::Z
                };
                (deepest, axis * signs)
            }
            Self::Cylinder {
                radius_m,
                half_height_m,
            } => {
                let across = Vec3::new(point_m.x, point_m.y, 0.0);
                let round = if across.length() > 1.0e-9 {
                    across.normalize()
                } else {
                    Vec3::X
                };
                let cap = Vec3::Z * sign(point_m.z);
                let over = [across.length() - radius_m, point_m.z.abs() - half_height_m];
                let far = over[0].max(0.0).hypot(over[1].max(0.0));
                if far > 1.0e-9 {
                    let out = round * over[0].max(0.0) + cap * over[1].max(0.0);
                    (far, out / far)
                } else if over[0] > over[1] {
                    (over[0], round)
                } else {
                    (over[1], cap)
                }
            }
        }
    }

    /// The points of it that can touch the terrain, in its frame.
    fn corners(&self) -> Vec<Vec3> {
        match *self {
            Self::Box { half_m } => (0..8)
                .map(|corner| {
                    let sign = |bit: usize| if corner & bit == 0 { -1.0 } else { 1.0 };
                    half_m * Vec3::new(sign(1), sign(2), sign(4))
                })
                .collect(),
            Self::Cylinder {
                radius_m,
                half_height_m,
            } => (0..2 * RIM_POINTS)
                .map(|i| {
                    let (sin, cos) = (TAU * (i / 2) as f64 / RIM_POINTS as f64).sin_cos();
                    let z = if i % 2 == 0 { -1.0 } else { 1.0 };
                    Vec3::new(radius_m * cos, radius_m * sin, half_height_m * z)
                })
                .collect(),
        }
    }

    /// The points of it that can touch another thing, in its frame: no further apart than half its size.
    fn skin(&self) -> Vec<Vec3> {
        let sides = [-1.0, 0.0, 1.0];
        match *self {
            Self::Box { half_m } => (0..27)
                .filter(|i| *i != 13)
                .map(|i| half_m * Vec3::new(sides[i % 3], sides[i / 3 % 3], sides[i / 9]))
                .collect(),
            Self::Cylinder {
                radius_m,
                half_height_m,
            } => {
                let rings = (0..3 * RIM_POINTS).map(|i| {
                    let (sin, cos) = (TAU * (i / 3) as f64 / RIM_POINTS as f64).sin_cos();
                    Vec3::new(radius_m * cos, radius_m * sin, half_height_m * sides[i % 3])
                });
                rings
                    .chain([-1.0, 1.0].map(|side| Vec3::Z * half_height_m * side))
                    .collect()
            }
        }
    }

    /// Moments of inertia about its middle, in kg·m².
    fn inertia_kg_m2(&self, mass_kg: f64) -> Vec3 {
        match *self {
            Self::Box { half_m } => {
                let sq = half_m * half_m;
                Vec3::new(sq.y + sq.z, sq.x + sq.z, sq.x + sq.y) * (mass_kg / 3.0)
            }
            Self::Cylinder {
                radius_m,
                half_height_m,
            } => {
                let round = radius_m * radius_m;
                let side = mass_kg * (round / 4.0 + half_height_m * half_height_m / 3.0);
                Vec3::new(side, side, mass_kg * round / 2.0)
            }
        }
    }
}

/// A thing in a simulation: its model, state, and whether it rests.
#[derive(Clone, Debug)]
pub(crate) struct Loose {
    pub thing: Thing,
    pub model: ArticulatedModel,
    link: Entity,
    corners: Vec<Vec3>,
    skin: Vec<Vec3>,
    pub q: Vec<f64>,
    pub qd: Vec<f64>,
    still_s: f64,
}

impl Loose {
    pub(crate) fn new(
        thing: Thing,
        position_m: Vec3,
        heading_rad: f64,
    ) -> Result<Self, LocomotionError> {
        let positive = |value: f64| value.is_finite() && value > 0.0;
        let friction = |value: f64| value.is_finite() && value >= 0.0;
        if !thing.shape.is_valid()
            || !positive(thing.mass_kg)
            || !friction(thing.ground_friction)
            || !friction(thing.robot_friction)
            || !position_m.is_finite()
            || !heading_rad.is_finite()
        {
            return Err(LocomotionError::InvalidInput("thing"));
        }
        let (model, link) = free_body(&thing)?;
        Ok(Self {
            corners: thing.shape.corners(),
            skin: thing.shape.skin(),
            thing,
            model,
            link,
            q: vec![
                position_m.x,
                position_m.y,
                position_m.z,
                0.0,
                0.0,
                heading_rad,
            ],
            qd: vec![0.0; 6],
            still_s: 0.0,
        })
    }

    pub(crate) fn state(&self) -> ThingState {
        let [x, y, z, roll, pitch, yaw] = std::array::from_fn(|i| self.q[i]);
        let rotation =
            Quat::from_rotation_z(yaw) * Quat::from_rotation_y(pitch) * Quat::from_rotation_x(roll);
        ThingState {
            position_m: Vec3::new(x, y, z),
            rotation,
            linear_velocity_m_s: rotation * Vec3::new(self.qd[0], self.qd[1], self.qd[2]),
            angular_velocity_rad_s: rotation * Vec3::new(self.qd[3], self.qd[4], self.qd[5]),
        }
    }

    /// Puts it there, turned so, at rest until the next step.
    pub(crate) fn place(
        &mut self,
        position_m: Vec3,
        rotation: Quat,
    ) -> Result<(), LocomotionError> {
        if !position_m.is_finite() || !rotation.is_finite() || !rotation.is_normalized() {
            return Err(LocomotionError::InvalidInput("place of a thing"));
        }
        let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| rotation * axis);
        let angles = [
            y.z.atan2(z.z),
            (-x.z).clamp(-1.0, 1.0).asin(),
            x.y.atan2(x.x),
        ];
        self.q = position_m.to_array().into_iter().chain(angles).collect();
        self.qd = vec![0.0; 6];
        self.still_s = 0.0;
        Ok(())
    }

    pub(crate) fn rests(&self) -> bool {
        self.still_s >= REST_FOR_S
    }

    /// Takes in the state after a step of `dt_s`; held things do not come to rest.
    pub(crate) fn moved(&mut self, q: Vec<f64>, qd: Vec<f64>, touched: bool, dt_s: f64) {
        (self.q, self.qd) = (q, qd);
        let speed = |i: usize| Vec3::new(self.qd[i], self.qd[i + 1], self.qd[i + 2]).length();
        if touched || speed(0) > REST_SPEEDS[0] || speed(3) > REST_SPEEDS[1] {
            self.still_s = 0.0;
        } else {
            self.still_s += dt_s;
            if self.rests() {
                self.qd.fill(0.0);
            }
        }
    }

    /// Its contacts with the terrain, each with its corner's number.
    pub(crate) fn on_terrain(
        &self,
        terrain: &ColliderShape,
    ) -> Result<Vec<(usize, ContactPoint)>, LocomotionError> {
        let state = self.state();
        let mut contacts = Vec::new();
        for (i, corner) in self.corners.iter().enumerate() {
            let at = state.position_m + state.rotation * *corner;
            let (gap_m, normal_world) = sphere_terrain_gap(terrain, at, 0.0)?;
            if gap_m <= MARGIN_M {
                contacts.push((
                    i,
                    ContactPoint {
                        link: self.link,
                        point_local_m: *corner,
                        normal_world,
                        gap_m,
                        friction_coefficient: self.thing.ground_friction,
                    },
                ));
            }
        }
        Ok(contacts)
    }

    /// It alone as a body of a coupled step, with no force on it but its weight.
    pub(crate) fn body(&self) -> CoupledBody<'_> {
        CoupledBody {
            model: &self.model,
            q: &self.q,
            qd: &self.qd,
            tau: &[0.0; 6],
            pd: None,
        }
    }

    /// The contacts of its skin with another thing, each with its point's number. `bodies` are its number and the
    /// other's.
    pub(crate) fn on_thing(
        &self,
        bodies: [usize; 2],
        other: &Self,
    ) -> Vec<(usize, CoupledContact)> {
        let [is, to] = [self, other].map(Self::state);
        let [own_m, other_m] = [self, other].map(|loose| loose.thing.shape.bounding_radius_m());
        if (is.position_m - to.position_m).length() > own_m + other_m + TOUCH_M {
            return Vec::new();
        }
        let friction_coefficient = self.thing.ground_friction.min(other.thing.ground_friction);
        let touch = |(i, point): (usize, &Vec3)| {
            let at = is.position_m + is.rotation * *point;
            let local = to.rotation.conjugate() * (at - to.position_m);
            let (gap_m, normal) = other.thing.shape.distance_m(local);
            (gap_m <= TOUCH_M).then(|| {
                let contact = CoupledContact {
                    a: ContactAnchor {
                        body: bodies[0],
                        link: self.link,
                        point_local_m: *point,
                    },
                    b: Some(ContactAnchor {
                        body: bodies[1],
                        link: other.link,
                        point_local_m: local - normal * gap_m,
                    }),
                    normal_world: to.rotation * normal,
                    gap_m,
                    friction_coefficient,
                };
                (i, contact)
            })
        };
        self.skin.iter().enumerate().filter_map(touch).collect()
    }

    /// The contact of a robot's sphere around `center_m` with it, if it is that near. `anchor` makes
    /// the robot's side of the contact from its point in the locomotion frame.
    pub(crate) fn against(
        &self,
        state: &ThingState,
        body: usize,
        center_m: Vec3,
        radius_m: f64,
        anchor: impl Fn(Vec3) -> ContactAnchor,
    ) -> Option<CoupledContact> {
        let local = state.rotation.conjugate() * (center_m - state.position_m);
        if local.length() > self.thing.shape.bounding_radius_m() + radius_m + TOUCH_M {
            return None;
        }
        let (distance, normal) = self.thing.shape.distance_m(local);
        let gap_m = distance - radius_m;
        (gap_m <= TOUCH_M).then(|| {
            let normal_world = state.rotation * normal;
            CoupledContact {
                a: anchor(center_m - normal_world * radius_m),
                b: Some(ContactAnchor {
                    body,
                    link: self.link,
                    point_local_m: local - normal * distance,
                }),
                normal_world,
                gap_m,
                friction_coefficient: self.thing.robot_friction,
            }
        })
    }
}

/// A model of one free body.
fn free_body(thing: &Thing) -> Result<(ArticulatedModel, Entity), LocomotionError> {
    let inertia = thing.shape.inertia_kg_m2(thing.mass_kg);
    let urdf = format!(
        r#"<robot name="thing"><link name="thing"><inertial><mass value="{:e}"/><inertia ixx="{:e}" ixy="0" ixz="0" iyy="{:e}" iyz="0" izz="{:e}"/></inertial></link></robot>"#,
        thing.mass_kg, inertia.x, inertia.y, inertia.z
    );
    let failed = |error: &dyn std::fmt::Display| LocomotionError::Urdf(error.to_string());
    let document = parse_urdf_document(&urdf).map_err(|error| failed(&error))?;
    let mut world = World::new();
    let config = UrdfSpawnConfig {
        attach_colliders: false,
        attach_mesh_colliders: false,
        self_collisions: false,
        use_declared_inertial_masses: true,
        ..UrdfSpawnConfig::default()
    };
    let spawned = spawn_urdf_document_with_config(&mut world, &document, config)
        .map_err(|error| failed(&error))?;
    let link = world
        .get::<Robot>(spawned.robot)
        .ok_or_else(|| failed(&"a thing without a link"))?
        .base_link;
    world.entity_mut(link).insert(FloatingBase);
    let model = ArticulatedModel::from_robot_with_gravity(&world, spawned.robot, GRAVITY_M_S2)?;
    if model.nv() != 6 {
        return Err(LocomotionError::FixedBase);
    }
    Ok((model, link))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rne_dynamics::{contact_step, ContactStepConfig};

    #[test]
    fn distances_are_from_the_nearest_face_edge_or_rim() {
        let near = |(is, normal): (f64, Vec3), distance: f64, expected: Vec3| {
            assert!((is - distance).abs() < 1.0e-12, "{is}");
            assert!((normal - expected).length() < 1.0e-12, "{normal}");
        };
        let block = ThingShape::Box {
            half_m: Vec3::new(0.1, 0.2, 0.3),
        };
        near(block.distance_m(Vec3::new(0.15, 0.0, 0.1)), 0.05, Vec3::X);
        near(
            block.distance_m(Vec3::new(0.0, -0.19, 0.0)),
            -0.01,
            -Vec3::Y,
        );
        let edge = Vec3::new(0.0, 0.6, 0.8);
        near(block.distance_m(Vec3::new(0.0, 0.23, 0.34)), 0.05, edge);
        let can = ThingShape::Cylinder {
            radius_m: 0.1,
            half_height_m: 0.2,
        };
        near(can.distance_m(Vec3::new(0.0, 0.12, 0.0)), 0.02, Vec3::Y);
        near(can.distance_m(Vec3::new(0.01, 0.0, -0.19)), -0.01, -Vec3::Z);
        near(can.distance_m(Vec3::new(0.0, 0.13, 0.24)), 0.05, edge);
    }

    /// Tipped over it lies on its side, where the angles of its state are singular.
    #[test]
    fn a_can_falls_over_and_lies_on_its_side() {
        let floor = ColliderShape::HeightField {
            nrows: 2,
            ncols: 2,
            heights_m: vec![0.0; 4].into(),
            scale: Vec3::new(4.0, 1.0, 4.0),
        };
        let can = Thing {
            shape: ThingShape::Cylinder {
                radius_m: 0.03,
                half_height_m: 0.06,
            },
            mass_kg: 0.3,
            ground_friction: 0.5,
            robot_friction: 0.8,
        };
        let mut loose = Loose::new(can, Vec3::Z * 0.08, 0.0).expect("thing");
        loose.q[4] = 0.7;
        for _ in 0..2500 {
            let contacts: Vec<_> = (loose.on_terrain(&floor).expect("contacts"))
                .into_iter()
                .map(|(_, contact)| contact)
                .collect();
            let config = ContactStepConfig::default();
            let step = contact_step(
                &loose.model,
                &loose.q,
                &loose.qd,
                &[0.0; 6],
                &contacts,
                None,
                &config,
                None,
            )
            .expect("step");
            loose.moved(step.q, step.qd, false, config.step_time_s);
        }
        let state = loose.state();
        assert!(loose.rests(), "{state:?}");
        assert!((state.rotation * Vec3::Z).z.abs() < 0.02);
        assert!((state.position_m.z - 0.029).abs() < 0.002, "{state:?}");
    }
}
