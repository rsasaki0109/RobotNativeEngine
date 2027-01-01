//! Hard-contact quadruped simulation over a height-field terrain.

use crate::quadruped::{
    sphere_terrain_gap, terrain_surface, BaseState, LocomotionError, Quadruped,
};
use crate::thing::{Loose, Thing, ThingState};
use rne_dynamics::{
    contact_frame, contact_step, contact_step_coupled, contact_step_with_kinematics, ContactAnchor,
    ContactOutcome, ContactPoint, ContactStep, ContactStepConfig, CoupledBody, CoupledContact,
    JointPdControl,
};
use rne_ecs::Entity;
use rne_math::{Quat, Vec3};
use rne_physics::ColliderShape;
use rne_robot::ForwardKinematics;
use std::sync::Arc;

/// Settings of [`QuadrupedTerrainSim`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainSimConfig {
    /// Step size, in seconds.
    pub step_time_s: f64,
    /// Joint PD stiffness, in N·m per radian.
    pub position_gain_nm_rad: f64,
    /// Joint PD damping, in N·m·s per radian.
    pub velocity_gain_nm_s_rad: f64,
    /// Foot-terrain Coulomb friction coefficient.
    pub friction_coefficient: f64,
    /// Contact step settings; its `step_time_s` is replaced by
    /// [`Self::step_time_s`].
    pub contact: ContactStepConfig,
}

impl Default for TerrainSimConfig {
    fn default() -> Self {
        Self {
            step_time_s: 0.002,
            position_gain_nm_rad: 100.0,
            velocity_gain_nm_s_rad: 3.0,
            friction_coefficient: 0.8,
            contact: ContactStepConfig::default(),
        }
    }
}

/// Actuator command for one step.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JointCommand {
    /// PD position target of each actuated joint, in radians.
    pub positions_rad: Vec<f64>,
    /// PD velocity target of each actuated joint, in radians per second
    /// (empty for zero).
    pub velocities_rad_s: Vec<f64>,
    /// Feed-forward torque of each actuated joint, in N·m (empty for none).
    pub feedforward_nm: Vec<f64>,
}

impl JointCommand {
    /// A pure position command.
    pub fn positions(positions_rad: Vec<f64>) -> Self {
        Self {
            positions_rad,
            velocities_rad_s: Vec::new(),
            feedforward_nm: Vec::new(),
        }
    }
}

/// Result of one [`QuadrupedTerrainSim::step`].
#[derive(Clone, Debug, PartialEq)]
pub struct SimStep {
    /// Foot contacts that entered the step, in leg order.
    pub contacts: Vec<ContactPoint>,
    /// Their resolved impulses and states.
    pub outcomes: Vec<ContactOutcome>,
    /// Torque applied to each actuated joint, in N·m.
    pub actuator_torques: Vec<f64>,
    /// Number of actuators held at their effort limit.
    pub saturated_joints: usize,
    /// Gauss-Seidel sweeps the contact solver used.
    pub solver_iterations: usize,
    /// Whether the contact solver converged.
    pub solver_converged: bool,
    /// The robot's contacts with things.
    pub touches: Vec<ThingTouch>,
    /// How many contacts between the robot's own links ([`QuadrupedTerrainSim::set_self_contacts`]) carried an impulse.
    pub self_touches: usize,
}

impl SimStep {
    /// Smallest foot-terrain gap entering the step, in meters (negative when
    /// a foot penetrates).
    pub fn deepest_gap_m(&self) -> f64 {
        self.contacts
            .iter()
            .map(|contact| contact.gap_m)
            .fold(f64::INFINITY, f64::min)
    }

    /// Whether leg `leg`'s foot carried a contact impulse.
    pub fn foot_loaded(&self, leg: usize) -> bool {
        self.outcomes
            .get(leg)
            .is_some_and(|outcome| outcome.impulse_world_n_s.length() > 0.0)
    }
}

/// A quadruped stepping over a Y-up height-field terrain.
///
/// The state lives in the Z-up locomotion frame (see the crate docs). Each
/// [`Self::step`] places one sphere contact per foot on the terrain, applies
/// implicit joint PD toward the given targets within the actuators' effort
/// limits, and advances the floating-base model with
/// [`rne_dynamics::contact_step`], warm-starting the contact solver from the
/// previous step.
#[derive(Clone, Debug)]
pub struct QuadrupedTerrainSim {
    quadruped: Arc<Quadruped>,
    terrain: ColliderShape,
    config: TerrainSimConfig,
    q: Vec<f64>,
    qd: Vec<f64>,
    warm: Option<Vec<[f64; 3]>>,
    time_s: f64,
    body_spheres: Vec<BodySphere>,
    /// Kinematic link index of each body sphere.
    body_sphere_links: Vec<usize>,
    /// The robot's spheres that touch its others, each with its link's index.
    self_spheres: [Vec<(BodySphere, usize)>; 2],
    /// Bounds of the terrain: see [`TerrainBounds`].
    terrain_bounds: TerrainBounds,
    /// Each actuated joint's own stiffness and damping, in place of the
    /// configuration's: see [`Self::set_joint_pd_gains`].
    joint_gains: Option<[Vec<f64>; 2]>,
    /// See [`Self::set_recovery_speed_m_s`].
    recovery_speed_m_s: f64,
    /// See [`Self::set_grip_points`].
    grip_points: Vec<(BodySphere, usize)>,
    things: Vec<Loose>,
    /// Impulses of the last step's contacts of things, in their contact frames, by the contact.
    thing_warm: Vec<(ThingContactKey, [f64; 3])>,
}

/// A contact of a thing: its number, what it is against, and which of its points or the robot's it is.
type ThingContactKey = (usize, Against, usize);

/// What a thing touches.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Against {
    Terrain,
    Robot,
    /// Another one, by its number.
    Thing(usize),
}

/// A robot's step with the things that it touches.
struct TouchedStep {
    robot: ContactStep,
    solver: (usize, bool),
    on_robot: Vec<ThingTouch>,
    on_itself: usize,
    /// The things that were stepped with it.
    held: Vec<usize>,
}

/// How much a robot's and a thing's surfaces give where they touch
/// ([`rne_dynamics::ContactSolverConfig::regularization`]): rigid ones would turn about the two points
/// of the pads that happen to press. And how exactly, and for how many sweeps, such a step is
/// solved; the next one starts from its result.
const SOFTNESS: f64 = 0.03;
const TOUCH_TOLERANCE_M_S: f64 = 1.0e-5;
const TOUCH_SWEEPS: usize = 60;
/// Contacts of a link this much further from a thing than its nearest are not on the same face.
const FACE_M: f64 = 0.001;

/// A contact between the robot and a thing during a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThingTouch {
    /// The thing's number, in the order of [`QuadrupedTerrainSim::add_thing`].
    pub thing: usize,
    /// The robot's link.
    pub link: Entity,
    /// Impulse on the robot in the locomotion frame, in N·s.
    pub impulse_n_s: Vec3,
}

/// The highest point of a height field, in the locomotion frame's z, and the
/// least vertical component of its surface normal. A point `d` above the
/// highest point lies at least `d` times that component from the surface's
/// tangent plane anywhere below it, so a body sphere that far above the
/// terrain cannot touch it this step and needs no terrain query.
#[derive(Clone, Copy, Debug, PartialEq)]
struct TerrainBounds {
    top_m: f64,
    min_normal_z: f64,
}

impl TerrainBounds {
    /// Bounds that never skip a query, for a terrain that is not a valid
    /// height field (whose queries then fail as before).
    const NONE: Self = Self {
        top_m: f64::INFINITY,
        min_normal_z: 0.0,
    };

    fn of(terrain: &ColliderShape) -> Self {
        let ColliderShape::HeightField {
            nrows,
            ncols,
            heights_m,
            scale,
        } = terrain
        else {
            return Self::NONE;
        };
        let (rows, columns) = (*nrows as usize, *ncols as usize);
        if rows < 2 || columns < 2 || heights_m.len() != rows * columns {
            return Self::NONE;
        }
        let at = |row: usize, column: usize| heights_m[row * columns + column] * scale.y;
        let top_m = (0..rows * columns)
            .map(|index| heights_m[index] * scale.y)
            .fold(f64::NEG_INFINITY, f64::max);
        // The surface's slopes blend its cell edges' slopes, so the steepest
        // edges bound them.
        let (dx, dz) = (scale.x / (columns - 1) as f64, scale.z / (rows - 1) as f64);
        let mut slope_x: f64 = 0.0;
        let mut slope_z: f64 = 0.0;
        for row in 0..rows {
            for column in 0..columns {
                if column + 1 < columns {
                    slope_x = slope_x.max(((at(row, column + 1) - at(row, column)) / dx).abs());
                }
                if row + 1 < rows {
                    slope_z = slope_z.max(((at(row + 1, column) - at(row, column)) / dz).abs());
                }
            }
        }
        let min_normal_z = 1.0 / (1.0 + slope_x * slope_x + slope_z * slope_z).sqrt();
        if top_m.is_finite() && min_normal_z.is_finite() {
            Self {
                top_m,
                min_normal_z,
            }
        } else {
            Self::NONE
        }
    }

    /// Whether a sphere centered at height `z_m` lies further than `margin_m`
    /// from the terrain everywhere.
    fn clears(&self, z_m: f64, radius_m: f64, margin_m: f64) -> bool {
        let above = z_m - self.top_m;
        above > 0.0 && above * self.min_normal_z - radius_m > margin_m
    }
}

/// A collision sphere fixed to a link of the robot, besides the feet: a knee,
/// a shin or a body corner that can touch the terrain. A zero radius makes it
/// a point, such as a box's corner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodySphere {
    /// Kinematic link the sphere moves with.
    pub link: Entity,
    /// Sphere center in the link frame, in meters.
    pub center_local_m: Vec3,
    /// Sphere radius, in meters.
    pub radius_m: f64,
}

/// A body sphere joins a step's contacts when it is this close to the terrain.
const BODY_CONTACT_MARGIN_M: f64 = 0.01;

impl QuadrupedTerrainSim {
    /// Creates a simulation standing at the locomotion-frame origin.
    pub fn new(
        quadruped: Arc<Quadruped>,
        terrain: ColliderShape,
        config: TerrainSimConfig,
    ) -> Result<Self, LocomotionError> {
        let valid = config.step_time_s.is_finite()
            && config.step_time_s > 0.0
            && config.position_gain_nm_rad.is_finite()
            && config.position_gain_nm_rad >= 0.0
            && config.velocity_gain_nm_s_rad.is_finite()
            && config.velocity_gain_nm_s_rad >= 0.0
            && config.friction_coefficient.is_finite()
            && config.friction_coefficient >= 0.0;
        if !valid {
            return Err(LocomotionError::InvalidInput("terrain sim config"));
        }
        let nv = quadruped.model().nv();
        let mut sim = Self {
            quadruped,
            terrain,
            config,
            q: vec![0.0; nv],
            qd: vec![0.0; nv],
            warm: None,
            time_s: 0.0,
            body_spheres: Vec::new(),
            body_sphere_links: Vec::new(),
            self_spheres: [Vec::new(), Vec::new()],
            terrain_bounds: TerrainBounds::NONE,
            joint_gains: None,
            recovery_speed_m_s: f64::INFINITY,
            grip_points: Vec::new(),
            things: Vec::new(),
            thing_warm: Vec::new(),
        };
        sim.terrain_bounds = TerrainBounds::of(&sim.terrain);
        sim.reset_standing(0.0, 0.0, 0.0)?;
        Ok(sim)
    }

    /// Puts the robot at rest in its stand pose above locomotion-frame
    /// `(x, y)`, facing `heading_rad`, with its lowest foot 5 mm above the
    /// terrain, and resets the clock.
    pub fn reset_standing(
        &mut self,
        x_m: f64,
        y_m: f64,
        heading_rad: f64,
    ) -> Result<(), LocomotionError> {
        if !(x_m.is_finite() && y_m.is_finite() && heading_rad.is_finite()) {
            return Err(LocomotionError::InvalidInput("reset pose"));
        }
        let model = self.quadruped.model();
        let base = model.base_dof();
        let mut q = vec![0.0; model.nv()];
        q[0] = x_m;
        q[1] = y_m;
        q[5] = heading_rad;
        q[base..].copy_from_slice(self.quadruped.stand_pose_rad());
        let lowest = self
            .quadruped
            .foot_contacts(&self.terrain, &q, self.config.friction_coefficient)?
            .iter()
            .map(|contact| contact.gap_m)
            .fold(f64::INFINITY, f64::min);
        q[2] = 0.005 - lowest;
        self.q = q;
        self.qd = vec![0.0; model.nv()];
        self.warm = None;
        self.time_s = 0.0;
        Ok(())
    }

    /// Sets the joint PD gains the step integrates implicitly: stiffness
    /// in N·m per radian, damping in N·m·s per radian. The same for every
    /// joint, and in place of any [`Self::set_joint_pd_gains`].
    pub fn set_pd_gains(
        &mut self,
        position_gain_nm_rad: f64,
        velocity_gain_nm_s_rad: f64,
    ) -> Result<(), LocomotionError> {
        if !(position_gain_nm_rad.is_finite()
            && position_gain_nm_rad >= 0.0
            && velocity_gain_nm_s_rad.is_finite()
            && velocity_gain_nm_s_rad >= 0.0)
        {
            return Err(LocomotionError::InvalidInput("PD gains"));
        }
        self.config.position_gain_nm_rad = position_gain_nm_rad;
        self.config.velocity_gain_nm_s_rad = velocity_gain_nm_s_rad;
        self.joint_gains = None;
        Ok(())
    }

    /// [`Self::set_pd_gains`] with a stiffness and a damping of its own for
    /// each actuated joint, until the next [`Self::set_pd_gains`].
    pub fn set_joint_pd_gains(
        &mut self,
        position_gains_nm_rad: &[f64],
        velocity_gains_nm_s_rad: &[f64],
    ) -> Result<(), LocomotionError> {
        let actuated = self.quadruped.actuated_count();
        let valid = |gains: &[f64]| {
            gains.len() == actuated && gains.iter().all(|gain| gain.is_finite() && *gain >= 0.0)
        };
        if !valid(position_gains_nm_rad) || !valid(velocity_gains_nm_s_rad) {
            return Err(LocomotionError::InvalidInput("joint PD gains"));
        }
        self.joint_gains = Some([
            position_gains_nm_rad.to_vec(),
            velocity_gains_nm_s_rad.to_vec(),
        ]);
        Ok(())
    }

    /// Each actuated joint's stiffness and damping now.
    pub fn joint_pd_gains(&self) -> [Vec<f64>; 2] {
        self.joint_gains.clone().unwrap_or_else(|| {
            let actuated = self.quadruped.actuated_count();
            [
                vec![self.config.position_gain_nm_rad; actuated],
                vec![self.config.velocity_gain_nm_s_rad; actuated],
            ]
        })
    }

    /// Sets the integration step, in seconds.
    ///
    /// # Errors
    ///
    /// [`LocomotionError::InvalidInput`] unless `step_time_s` is finite and
    /// positive.
    pub fn set_step_time_s(&mut self, step_time_s: f64) -> Result<(), LocomotionError> {
        if !(step_time_s.is_finite() && step_time_s > 0.0) {
            return Err(LocomotionError::InvalidInput("step time"));
        }
        self.config.step_time_s = step_time_s;
        Ok(())
    }

    /// Gives every actuated joint the rotor inertia `armature` (kg·m²):
    /// see [`Quadruped::set_joint_armature`]. The simulated quadruped is
    /// copied if it is shared.
    pub fn set_joint_armature(&mut self, armature: f64) -> Result<(), LocomotionError> {
        Arc::make_mut(&mut self.quadruped).set_joint_armature(armature)
    }

    /// Sets the foot- and body-terrain Coulomb friction coefficient.
    pub fn set_friction_coefficient(&mut self, friction: f64) -> Result<(), LocomotionError> {
        if !(friction.is_finite() && friction >= 0.0) {
            return Err(LocomotionError::InvalidInput("friction coefficient"));
        }
        self.config.friction_coefficient = friction;
        Ok(())
    }

    /// Pushes a foot or body sphere that is inside the terrain out of it no
    /// faster than this, in meters per second; without a limit by default.
    ///
    /// A sphere feels a steep face only once its center is over it, and is then
    /// a whole radius deep. Driven out at the usual share of that depth per
    /// step, a robot whose head touches a wall leaves it at several meters per
    /// second.
    ///
    /// # Errors
    ///
    /// [`LocomotionError::InvalidInput`] unless `speed_m_s` is positive.
    pub fn set_recovery_speed_m_s(&mut self, speed_m_s: f64) -> Result<(), LocomotionError> {
        if speed_m_s.is_nan() || speed_m_s <= 0.0 {
            return Err(LocomotionError::InvalidInput("recovery speed"));
        }
        self.recovery_speed_m_s = speed_m_s;
        Ok(())
    }

    /// Lets `spheres` touch the terrain besides the feet. Each step adds a
    /// contact for every sphere within 1 cm of the terrain, after the feet,
    /// so a robot that kneels or falls lands on its knees or body instead of
    /// sinking through the ground. None by default. A sphere too far above
    /// the terrain's highest point to come within 1 cm, given the terrain's
    /// steepest slope, costs no terrain query, so spheres on the body and the
    /// upper legs cost little while they are clear of the ground.
    pub fn set_body_spheres(&mut self, spheres: Vec<BodySphere>) -> Result<(), LocomotionError> {
        self.body_sphere_links = self.links_of(&spheres)?;
        self.body_spheres = spheres;
        Ok(())
    }

    /// Lets each of the robot's `moving` spheres touch each of its `still` ones: an arm the body that it is on. They
    /// need not be those of [`Self::set_body_spheres`]. A robot whose spheres are all apart steps exactly as if there were
    /// none. None by default.
    ///
    /// # Errors
    ///
    /// [`LocomotionError::InvalidInput`] for a link that the robot does not have, or a place or radius that makes no sense.
    pub fn set_self_contacts(
        &mut self,
        moving: Vec<BodySphere>,
        still: Vec<BodySphere>,
    ) -> Result<(), LocomotionError> {
        let links = [self.links_of(&moving)?, self.links_of(&still)?];
        let [moving_links, still_links] = links;
        self.self_spheres = [
            moving.into_iter().zip(moving_links).collect(),
            still.into_iter().zip(still_links).collect(),
        ];
        Ok(())
    }

    /// The contacts between the spheres of [`Self::set_self_contacts`], none deeper than `deepest_m`.
    fn on_itself(&self, kinematics: &ForwardKinematics, deepest_m: f64) -> Vec<CoupledContact> {
        let placed = |(sphere, link): &(BodySphere, usize)| {
            let frame = kinematics.transforms()[*link];
            (
                *sphere,
                *link,
                frame.translation + frame.rotation * sphere.center_local_m,
            )
        };
        let [moving, still] = &self.self_spheres;
        let still: Vec<_> = still.iter().map(placed).collect();
        let mut contacts = Vec::new();
        for (sphere, link, center) in moving.iter().map(placed) {
            for (other, other_link, other_center) in &still {
                let off = center - *other_center;
                let apart = off.length();
                let gap_m = apart - sphere.radius_m - other.radius_m;
                if gap_m > BODY_CONTACT_MARGIN_M || apart < 1.0e-9 {
                    continue;
                }
                let normal = off / apart;
                let anchor = |link: usize, entity: Entity, point: Vec3| {
                    let frame = kinematics.transforms()[link];
                    ContactAnchor {
                        body: 0,
                        link: entity,
                        point_local_m: frame.rotation.conjugate() * (point - frame.translation),
                    }
                };
                contacts.push(CoupledContact {
                    a: anchor(link, sphere.link, center - normal * sphere.radius_m),
                    b: Some(anchor(
                        *other_link,
                        other.link,
                        *other_center + normal * other.radius_m,
                    )),
                    normal_world: normal,
                    gap_m: gap_m.max(-deepest_m),
                    friction_coefficient: self.config.friction_coefficient,
                });
            }
        }
        contacts
    }

    /// The kinematic link of each sphere.
    fn links_of(&self, spheres: &[BodySphere]) -> Result<Vec<usize>, LocomotionError> {
        let links = self.quadruped.model().kinematic();
        spheres
            .iter()
            .map(|sphere| {
                links
                    .link_index(sphere.link)
                    .filter(|_| {
                        sphere.center_local_m.is_finite()
                            && sphere.radius_m.is_finite()
                            && sphere.radius_m >= 0.0
                    })
                    .ok_or(LocomotionError::InvalidInput("body sphere"))
            })
            .collect()
    }

    /// Lets `points` touch things, but not the terrain, besides the feet and
    /// [`Self::set_body_spheres`]: a gripper's pads as a few points each. A thing's own corners do
    /// not touch the robot, so the points lie closer together than the smallest thing is wide.
    pub fn set_grip_points(&mut self, points: Vec<BodySphere>) -> Result<(), LocomotionError> {
        let links = self.links_of(&points)?;
        self.grip_points = points.into_iter().zip(links).collect();
        Ok(())
    }

    /// Adds a loose thing, upright, with its middle at `position_m` in the locomotion frame, and
    /// returns its number.
    ///
    /// It moves by gravity and by its contacts with the terrain and with the robot's feet, body
    /// spheres and [`Self::set_grip_points`], which are solved together with the robot's own: what
    /// the robot holds, it holds by friction, and carries. Things touch each other where points on
    /// the one's surface meet the other's. One that lies still away from the robot costs next to
    /// nothing. A robot that touches none steps exactly as if there were none.
    ///
    /// # Errors
    ///
    /// [`LocomotionError::InvalidInput`] for a size, mass, friction or place that makes no sense.
    pub fn add_thing(
        &mut self,
        thing: Thing,
        position_m: Vec3,
        heading_rad: f64,
    ) -> Result<usize, LocomotionError> {
        self.things
            .push(Loose::new(thing, position_m, heading_rad)?);
        Ok(self.things.len() - 1)
    }

    /// What thing `index` is, and its state.
    pub fn thing(&self, index: usize) -> Option<(Thing, ThingState)> {
        self.things
            .get(index)
            .map(|loose| (loose.thing, loose.state()))
    }

    /// Puts thing `index` with its middle at `position_m` in the locomotion frame, turned by `rotation`, at rest.
    ///
    /// # Errors
    ///
    /// [`LocomotionError::InvalidInput`] if there is no such thing, or for a place that makes no sense.
    pub fn place_thing(
        &mut self,
        index: usize,
        position_m: Vec3,
        rotation: Quat,
    ) -> Result<(), LocomotionError> {
        self.things
            .get_mut(index)
            .ok_or(LocomotionError::InvalidInput("number of a thing"))?
            .place(position_m, rotation)
    }

    /// Number of things added.
    pub fn thing_count(&self) -> usize {
        self.things.len()
    }

    /// Spheres besides the feet that can touch the terrain.
    pub fn body_spheres(&self) -> &[BodySphere] {
        &self.body_spheres
    }

    /// Puts the robot in configuration `q` (`(x, y, z, roll, pitch, yaw,
    /// joints…)` in the locomotion frame) with generalized velocity `qd` (base
    /// body twist, then joint rates), clears the contact warm start, and resets
    /// the clock. Use it to start from a pose other than the stand pose, such
    /// as a policy's default pose held above the ground.
    pub fn set_state(&mut self, q: &[f64], qd: &[f64]) -> Result<(), LocomotionError> {
        let nv = self.quadruped.model().nv();
        if q.len() != nv || qd.len() != nv {
            return Err(LocomotionError::InvalidInput(
                "one value per generalized coordinate",
            ));
        }
        if q.iter().chain(qd).any(|value| !value.is_finite()) {
            return Err(LocomotionError::InvalidInput("finite state"));
        }
        self.q = q.to_vec();
        self.qd = qd.to_vec();
        self.warm = None;
        self.time_s = 0.0;
        Ok(())
    }

    /// Advances one step under `command`, with an extra `base_force_n`
    /// (locomotion frame, through the base origin) held over the step.
    pub fn step(
        &mut self,
        command: &JointCommand,
        base_force_n: Vec3,
    ) -> Result<SimStep, LocomotionError> {
        self.step_bounded(command, base_force_n, &[])
    }

    /// [`Self::step`] with each actuated joint's torque, feed-forward plus
    /// PD, held within `torque_bounds_nm` (lowest, highest; N·m) as well as
    /// its effort limit: see [`JointPdControl::torque_bounds`]. Empty
    /// bounds leave the effort limits alone.
    pub fn step_bounded(
        &mut self,
        command: &JointCommand,
        base_force_n: Vec3,
        torque_bounds_nm: &[[f64; 2]],
    ) -> Result<SimStep, LocomotionError> {
        let model = self.quadruped.model();
        let base = model.base_dof();
        let actuated = self.quadruped.actuated_count();
        let optional = |values: &[f64]| values.is_empty() || values.len() == actuated;
        if command.positions_rad.len() != actuated
            || !optional(&command.velocities_rad_s)
            || !optional(&command.feedforward_nm)
            || !(torque_bounds_nm.is_empty() || torque_bounds_nm.len() == actuated)
        {
            return Err(LocomotionError::InvalidInput(
                "one value per actuated joint",
            ));
        }
        if !base_force_n.is_finite() {
            return Err(LocomotionError::InvalidInput("base force"));
        }
        // One forward-kinematics pass places the contacts and serves the step.
        let kinematics = model.kinematic().forward_kinematics(&self.q)?;
        let mut contacts = self.quadruped.foot_contacts_from(
            &kinematics,
            &self.terrain,
            self.config.friction_coefficient,
        )?;
        let feet = contacts.len();
        self.append_body_contacts(&kinematics, &mut contacts)?;
        let mut tau = vec![0.0; model.nv()];
        let rotation = self.base_state().rotation;
        let body_force = rotation.conjugate() * base_force_n;
        tau[..3].copy_from_slice(&[body_force.x, body_force.y, body_force.z]);
        for (slot, torque) in tau[base..].iter_mut().zip(&command.feedforward_nm) {
            *slot = *torque;
        }
        let [position_gains, velocity_gains] = self.joint_pd_gains();
        let pd = JointPdControl {
            position_gains,
            velocity_gains,
            target_positions: command.positions_rad.clone(),
            target_velocities: if command.velocities_rad_s.is_empty() {
                vec![0.0; actuated]
            } else {
                command.velocities_rad_s.clone()
            },
            effort_limits: Vec::new(),
            torque_bounds: torque_bounds_nm.to_vec(),
        };
        let config = ContactStepConfig {
            step_time_s: self.config.step_time_s,
            ..self.config.contact
        };
        // The contact step drives a contact out at a share of its depth, so a
        // limit on the speed is one on the depth.
        let deepest_m = self.recovery_speed_m_s * config.step_time_s / config.penetration_recovery;
        let limited: Option<Vec<ContactPoint>> = contacts
            .iter()
            .any(|contact| contact.gap_m < -deepest_m)
            .then(|| {
                let mut limited = contacts.clone();
                for contact in &mut limited {
                    contact.gap_m = contact.gap_m.max(-deepest_m);
                }
                limited
            });
        // The feet warm-start from the previous step; body contacts come and
        // go, so they start cold.
        let warm = self.warm.as_ref().map(|feet_warm| {
            let mut warm = feet_warm.clone();
            warm.resize(contacts.len(), [0.0; 3]);
            warm
        });
        let robot_contacts = limited.as_ref().unwrap_or(&contacts);
        let near = self.things_near(&kinematics);
        let together = self.things_together();
        let itself = self.on_itself(&kinematics, deepest_m);
        let touched = if near.is_empty() && itself.is_empty() {
            let robot = contact_step_with_kinematics(
                model,
                &kinematics,
                &self.q,
                &self.qd,
                &tau,
                robot_contacts,
                Some(&pd),
                &config,
                warm.as_deref(),
            )?;
            self.thing_warm.clear();
            TouchedStep {
                solver: (robot.solver_iterations, robot.solver_converged),
                robot,
                on_robot: Vec::new(),
                on_itself: 0,
                held: Vec::new(),
            }
        } else {
            self.step_touching(
                near,
                &together,
                (robot_contacts, &itself),
                warm,
                (&tau, &pd),
                &config,
            )?
        };
        self.step_untouched(&touched.held, together, &config)?;
        let step = touched.robot;
        self.warm = Some(
            step.contacts
                .iter()
                .zip(&contacts)
                .take(feet)
                .map(|(outcome, contact)| {
                    in_contact_frame(contact.normal_world, outcome.impulse_world_n_s)
                })
                .collect(),
        );
        self.q = step.q;
        self.qd = step.qd;
        self.time_s += self.config.step_time_s;
        Ok(SimStep {
            contacts,
            outcomes: step.contacts,
            actuator_torques: step.actuator_torques,
            saturated_joints: step.saturated_joints.len(),
            solver_iterations: touched.solver.0,
            solver_converged: touched.solver.1,
            touches: touched.on_robot,
            self_touches: touched.on_itself,
        })
    }

    /// The robot's contacts with things, by the thing.
    fn things_near(
        &self,
        kinematics: &ForwardKinematics,
    ) -> Vec<(ThingContactKey, CoupledContact)> {
        let mut near = Vec::new();
        if self.things.is_empty() {
            return near;
        }
        let feet = self.quadruped.foot_spheres();
        let points = feet
            .iter()
            .map(|(sphere, link)| (sphere, *link))
            .chain(
                self.body_spheres
                    .iter()
                    .zip(self.body_sphere_links.iter().copied()),
            )
            .chain(
                self.grip_points
                    .iter()
                    .map(|(sphere, link)| (sphere, *link)),
            );
        let states: Vec<_> = self.things.iter().map(Loose::state).collect();
        for (i, (sphere, link)) in points.enumerate() {
            let frame = kinematics.transforms()[link];
            let center = frame.translation + frame.rotation * sphere.center_local_m;
            for (index, (loose, state)) in self.things.iter().zip(&states).enumerate() {
                let anchor = |point: Vec3| ContactAnchor {
                    body: 0,
                    link: sphere.link,
                    point_local_m: frame.rotation.conjugate() * (point - frame.translation),
                };
                // Its number among the step's bodies follows once all are known.
                if let Some(contact) = loose.against(state, index, center, sphere.radius_m, anchor)
                {
                    near.push(((index, Against::Robot, i), contact));
                }
            }
        }
        outermost(near, kinematics)
    }

    /// The contacts of the things with each other, where not both rest; the bodies are their numbers.
    fn things_together(&self) -> Vec<(ThingContactKey, CoupledContact)> {
        let mut contacts = Vec::new();
        for (i, one) in self.things.iter().enumerate() {
            for (k, other) in self.things.iter().enumerate() {
                if i != k && !(one.rests() && other.rests()) {
                    let on_other = one.on_thing([i, k], other).into_iter();
                    contacts.extend(
                        on_other.map(|(point, contact)| ((i, Against::Thing(k), point), contact)),
                    );
                }
            }
        }
        contacts
    }

    /// Steps the robot together with the things that `near` touches, and those that touch them.
    /// Its motors get the torques and the joint control of the pair.
    fn step_touching(
        &mut self,
        mut near: Vec<(ThingContactKey, CoupledContact)>,
        together: &[(ThingContactKey, CoupledContact)],
        (robot_contacts, itself): (&[ContactPoint], &[CoupledContact]),
        warm: Option<Vec<[f64; 3]>>,
        (tau, pd): (&[f64], &JointPdControl),
        config: &ContactStepConfig,
    ) -> Result<TouchedStep, LocomotionError> {
        let mut held: Vec<usize> = near.iter().map(|((index, ..), _)| *index).collect();
        held.sort_unstable();
        held.dedup();
        while let Some(also) = together.iter().find_map(|((one, other, _), _)| {
            let Against::Thing(other) = *other else {
                return None;
            };
            match [one, &other].map(|index| held.contains(index)) {
                [true, false] => Some(other),
                [false, true] => Some(*one),
                _ => None,
            }
        }) {
            held.push(also);
        }
        for (body, &index) in held.iter().enumerate() {
            let own = near.iter_mut().filter(|((thing, ..), _)| *thing == index);
            for anchor in own.filter_map(|(_, contact)| contact.b.as_mut()) {
                anchor.body = body + 1;
            }
            for (corner, contact) in self.things[index].on_terrain(&self.terrain)? {
                near.push((
                    (index, Against::Terrain, corner),
                    on_world(body + 1, &contact),
                ));
            }
        }
        near.extend(among(&held, together, 1));
        let mut contacts: Vec<_> = robot_contacts.iter().map(|c| on_world(0, c)).collect();
        contacts.extend(itself);
        contacts.extend(near.iter().map(|(_, contact)| *contact));
        let mut seed = warm.unwrap_or_else(|| vec![[0.0; 3]; robot_contacts.len()]);
        seed.resize(robot_contacts.len() + itself.len(), [0.0; 3]);
        seed.extend(near.iter().map(|(key, _)| {
            let before = self.thing_warm.iter().find(|(warm, _)| warm == key);
            before.map_or([0.0; 3], |(_, impulse)| *impulse)
        }));
        let mut bodies = vec![CoupledBody {
            model: self.quadruped.model(),
            q: &self.q,
            qd: &self.qd,
            tau,
            pd: Some(pd),
        }];
        bodies.extend(held.iter().map(|&index| self.things[index].body()));
        let config = &soft(config);
        let step = contact_step_coupled(&bodies, &contacts, config, Some(&seed))?;
        let (on_robots, rest) = step.contacts.split_at(robot_contacts.len());
        let (on_itself, on_things) = rest.split_at(itself.len());
        self.thing_warm = near
            .iter()
            .zip(on_things)
            .map(|((key, contact), outcome)| {
                let impulse = in_contact_frame(contact.normal_world, outcome.impulse_world_n_s);
                (*key, impulse)
            })
            .collect();
        let on_robot = near
            .iter()
            .zip(on_things)
            .filter(|(((_, against, _), _), _)| *against == Against::Robot)
            .map(|(((thing, ..), contact), outcome)| ThingTouch {
                thing: *thing,
                link: contact.a.link,
                impulse_n_s: outcome.impulse_world_n_s,
            })
            .collect();
        let mut moved = step.bodies.into_iter();
        let mut robot = moved
            .next()
            .ok_or(LocomotionError::InvalidInput("coupled step"))?;
        robot.contacts = on_robots.to_vec();
        for (&index, body) in held.iter().zip(moved) {
            self.things[index].moved(body.q, body.qd, true, config.step_time_s);
        }
        Ok(TouchedStep {
            robot,
            solver: (step.solver_iterations, step.solver_converged),
            on_robot,
            on_itself: (on_itself.iter())
                .filter(|contact| contact.impulse_world_n_s != Vec3::ZERO)
                .count(),
            held,
        })
    }

    /// Steps the things that are not `held` and do not rest: those that touch each other together.
    fn step_untouched(
        &mut self,
        held: &[usize],
        mut together: Vec<(ThingContactKey, CoupledContact)>,
        config: &ContactStepConfig,
    ) -> Result<(), LocomotionError> {
        together.retain(|((one, ..), _)| !held.contains(one));
        let mut group: Vec<usize> = Vec::new();
        for ((one, other, _), _) in &together {
            let other = match other {
                Against::Thing(other) => Some(*other),
                _ => None,
            };
            group.extend(other.into_iter().chain([*one]));
        }
        group.sort_unstable();
        group.dedup();
        if !group.is_empty() {
            let mut contacts = among(&group, &together, 0);
            for (body, &index) in group.iter().enumerate() {
                for (corner, contact) in self.things[index].on_terrain(&self.terrain)? {
                    let key = (index, Against::Terrain, corner);
                    contacts.push((key, on_world(body, &contact)));
                }
            }
            let contacts: Vec<_> = contacts.into_iter().map(|(_, contact)| contact).collect();
            let bodies: Vec<_> = (group.iter())
                .map(|&index| self.things[index].body())
                .collect();
            let step = contact_step_coupled(&bodies, &contacts, &soft(config), None)?;
            for (&index, body) in group.iter().zip(step.bodies) {
                self.things[index].moved(body.q, body.qd, false, config.step_time_s);
            }
        }
        for (index, loose) in self.things.iter_mut().enumerate() {
            if loose.rests() || held.contains(&index) || group.contains(&index) {
                continue;
            }
            let contacts: Vec<_> = loose.on_terrain(&self.terrain)?;
            let contacts: Vec<_> = contacts.into_iter().map(|(_, contact)| contact).collect();
            let step = contact_step(
                &loose.model,
                &loose.q,
                &loose.qd,
                &[0.0; 6],
                &contacts,
                None,
                config,
                None,
            )?;
            loose.moved(step.q, step.qd, false, config.step_time_s);
        }
        Ok(())
    }

    /// The simulated quadruped.
    pub fn quadruped(&self) -> &Arc<Quadruped> {
        &self.quadruped
    }

    /// The Y-up terrain height field.
    pub fn terrain(&self) -> &ColliderShape {
        &self.terrain
    }

    /// Simulation settings.
    pub fn config(&self) -> &TerrainSimConfig {
        &self.config
    }

    /// Configuration `(x, y, z, roll, pitch, yaw, joints…)` in the locomotion
    /// frame.
    pub fn q(&self) -> &[f64] {
        &self.q
    }

    /// Generalized velocity (base body twist, then joint rates).
    pub fn qd(&self) -> &[f64] {
        &self.qd
    }

    /// Actuated joint angles, in radians.
    pub fn joint_positions_rad(&self) -> &[f64] {
        &self.q[self.quadruped.model().base_dof()..]
    }

    /// Actuated joint rates, in radians per second.
    pub fn joint_velocities_rad_s(&self) -> &[f64] {
        &self.qd[self.quadruped.model().base_dof()..]
    }

    /// Simulated time since the last reset, in seconds.
    pub fn time_s(&self) -> f64 {
        self.time_s
    }

    /// Base pose and velocity.
    pub fn base_state(&self) -> BaseState {
        self.quadruped.base_state(&self.q, &self.qd)
    }

    /// Height of the base origin above the terrain beneath it, in meters.
    pub fn base_clearance_m(&self) -> Result<f64, LocomotionError> {
        let (height, _) = terrain_surface(&self.terrain, self.q[0], self.q[1])?;
        Ok(self.q[2] - height)
    }

    /// Appends a contact for each body sphere near the terrain.
    fn append_body_contacts(
        &self,
        kinematics: &ForwardKinematics,
        contacts: &mut Vec<ContactPoint>,
    ) -> Result<(), LocomotionError> {
        for (sphere, &index) in self.body_spheres.iter().zip(&self.body_sphere_links) {
            let frame = kinematics.transforms()[index];
            let center = frame.translation + frame.rotation * sphere.center_local_m;
            if self
                .terrain_bounds
                .clears(center.z, sphere.radius_m, BODY_CONTACT_MARGIN_M)
            {
                continue;
            }
            let (gap, normal) = sphere_terrain_gap(&self.terrain, center, sphere.radius_m)?;
            if gap > BODY_CONTACT_MARGIN_M {
                continue;
            }
            let point = center - normal * sphere.radius_m;
            contacts.push(ContactPoint {
                link: sphere.link,
                point_local_m: frame.rotation.conjugate() * (point - frame.translation),
                normal_world: normal,
                gap_m: gap,
                friction_coefficient: self.config.friction_coefficient,
            });
        }
        Ok(())
    }
}

/// The settings for a step with things: see [`SOFTNESS`].
fn soft(config: &ContactStepConfig) -> ContactStepConfig {
    let mut config = *config;
    config.solver.regularization = SOFTNESS;
    config.solver.velocity_tolerance_m_s = TOUCH_TOLERANCE_M_S;
    config.solver.max_iterations = TOUCH_SWEEPS;
    config
}

/// Of the contacts between things those among `group`, whose bodies are numbered in its order from `first` on.
fn among(
    group: &[usize],
    together: &[(ThingContactKey, CoupledContact)],
    first: usize,
) -> Vec<(ThingContactKey, CoupledContact)> {
    let body = |index: usize| Some(first + group.iter().position(|&one| one == index)?);
    let numbered = |(key, contact): &(ThingContactKey, CoupledContact)| {
        let mut contact = *contact;
        contact.a.body = body(contact.a.body)?;
        let other = contact.b.as_mut()?;
        other.body = body(other.body)?;
        Some((*key, contact))
    };
    together.iter().filter_map(numbered).collect()
}

/// Of each link's contacts with each thing the outermost ones on its face: up to four hold as much
/// as all of them.
fn outermost(
    near: Vec<(ThingContactKey, CoupledContact)>,
    kinematics: &ForwardKinematics,
) -> Vec<(ThingContactKey, CoupledContact)> {
    let mut groups: Vec<(usize, Entity, Vec<usize>)> = Vec::new();
    for (i, ((thing, ..), contact)) in near.iter().enumerate() {
        let link = contact.a.link;
        match groups
            .iter_mut()
            .find(|(t, l, _)| (*t, *l) == (*thing, link))
        {
            Some((.., members)) => members.push(i),
            None => groups.push((*thing, link, vec![i])),
        }
    }
    let mut keeps = vec![false; near.len()];
    for (_, link, members) in groups {
        if members.len() <= 4 {
            members.iter().for_each(|&i| keeps[i] = true);
            continue;
        }
        let nearest = members
            .iter()
            .map(|&i| near[i].1.gap_m)
            .fold(f64::INFINITY, f64::min);
        let close: Vec<usize> = members
            .into_iter()
            .filter(|&i| near[i].1.gap_m <= nearest + FACE_M)
            .collect();
        // The face's two directions in the link's frame.
        let turned = kinematics
            .link_transform(link)
            .map_or(Quat::IDENTITY, |frame| frame.rotation.conjugate());
        let normal = (turned * near[close[0]].1.normal_world).abs();
        let [u, v] = if normal.x >= normal.y && normal.x >= normal.z {
            [Vec3::Y, Vec3::Z]
        } else if normal.y >= normal.z {
            [Vec3::X, Vec3::Z]
        } else {
            [Vec3::X, Vec3::Y]
        };
        for corner in [u + v, u - v, v - u, -u - v] {
            let along = |i: usize| near[i].1.a.point_local_m.dot(corner);
            let furthest = close.iter().copied().reduce(|best, i| {
                if along(i) > along(best) + 1.0e-6 {
                    i
                } else {
                    best
                }
            });
            if let Some(i) = furthest {
                keeps[i] = true;
            }
        }
    }
    near.into_iter()
        .zip(keeps)
        .filter_map(|(contact, keep)| keep.then_some(contact))
        .collect()
}

/// A contact of body `body` of a coupled step with the terrain.
fn on_world(body: usize, contact: &ContactPoint) -> CoupledContact {
    CoupledContact {
        a: ContactAnchor {
            body,
            link: contact.link,
            point_local_m: contact.point_local_m,
        },
        b: None,
        normal_world: contact.normal_world,
        gap_m: contact.gap_m,
        friction_coefficient: contact.friction_coefficient,
    }
}

/// An impulse along the axes of the contact's frame.
fn in_contact_frame(normal_world: Vec3, impulse_n_s: Vec3) -> [f64; 3] {
    contact_frame(normal_world).map(|axis| impulse_n_s.dot(axis))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rne_physics::FractalTerrain;

    fn flat_terrain() -> ColliderShape {
        FractalTerrain {
            size_x_m: 4.0,
            size_z_m: 4.0,
            columns: 41,
            rows: 41,
            amplitude_m: 0.0,
            ..FractalTerrain::default()
        }
        .height_field(1)
        .expect("terrain")
    }

    fn standing() -> (Arc<Quadruped>, QuadrupedTerrainSim) {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let sim =
            QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), TerrainSimConfig::default())
                .expect("sim");
        (go2, sim)
    }

    const BLOCK: Thing = Thing {
        shape: crate::ThingShape::Box {
            half_m: Vec3::new(0.03, 0.04, 0.05),
        },
        mass_kg: 0.3,
        ground_friction: 0.5,
        robot_friction: 0.8,
    };

    #[test]
    fn a_dropped_thing_comes_to_rest_and_changes_nothing_for_a_robot_away_from_it() {
        let (go2, mut alone) = standing();
        let (_, mut sim) = standing();
        let can = Thing {
            shape: crate::ThingShape::Cylinder {
                radius_m: 0.03,
                half_height_m: 0.06,
            },
            ..BLOCK
        };
        let places = [(BLOCK, 0.05), (can, 0.06)];
        for (i, (thing, half_height_m)) in places.into_iter().enumerate() {
            let at = Vec3::new(1.0, 0.3 * i as f64, half_height_m + 0.03);
            assert_eq!(sim.add_thing(thing, at, 0.4).expect("thing"), i);
        }
        let command = JointCommand::positions(go2.stand_pose_rad().to_vec());
        for _ in 0..500 {
            alone.step(&command, Vec3::ZERO).expect("step");
            let step = sim.step(&command, Vec3::ZERO).expect("step");
            assert!(step.touches.is_empty());
        }
        assert_eq!((alone.q(), alone.qd()), (sim.q(), sim.qd()));
        for (i, (_, half_height_m)) in places.into_iter().enumerate() {
            let (_, state) = sim.thing(i).expect("thing");
            assert!((state.position_m.z - half_height_m).abs() < 1.0e-3);
            assert!((state.rotation * Vec3::Z).z > 0.9999);
            assert_eq!(state.linear_velocity_m_s, Vec3::ZERO);
        }
        // Put down on its side it stays so.
        let lies = Quat::from_rotation_z(0.7) * Quat::from_rotation_x(std::f64::consts::FRAC_PI_2);
        sim.place_thing(0, Vec3::new(1.0, -0.5, 0.041), lies)
            .expect("place");
        for _ in 0..200 {
            sim.step(&command, Vec3::ZERO).expect("step");
        }
        let (_, state) = sim.thing(0).expect("thing");
        assert!(
            state.rotation.angle_between(lies) < 0.01,
            "{}",
            state.rotation
        );
        assert!(sim.place_thing(7, Vec3::ZERO, lies).is_err());
        assert!(sim.place_thing(0, Vec3::ZERO, lies * 2.0).is_err());
        let nothing = Thing {
            mass_kg: 0.0,
            ..BLOCK
        };
        assert!(sim.add_thing(nothing, Vec3::ZERO, 0.0).is_err());
    }

    #[test]
    fn things_touch_each_other() {
        let (go2, mut sim) = standing();
        let can = Thing {
            shape: crate::ThingShape::Cylinder {
                radius_m: 0.03,
                half_height_m: 0.06,
            },
            ..BLOCK
        };
        // One falls onto another, and two that stand in each other part.
        let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        for (thing, at) in [
            (BLOCK, at(1.0, 0.5, 0.051)),
            (BLOCK, at(1.0, 0.5, 0.17)),
            (can, at(1.0, -0.5, 0.061)),
            (can, at(1.055, -0.5, 0.061)),
        ] {
            sim.add_thing(thing, at, 0.0).expect("thing");
        }
        let command = JointCommand::positions(go2.stand_pose_rad().to_vec());
        for _ in 0..1000 {
            let step = sim.step(&command, Vec3::ZERO).expect("step");
            assert!(step.touches.is_empty());
        }
        let states: Vec<_> = (0..4).map(|i| sim.thing(i).expect("thing").1).collect();
        assert!(
            (states[0].position_m.z - 0.05).abs() < 2.0e-3,
            "{:?}",
            states[0]
        );
        assert!(
            (states[1].position_m.z - 0.15).abs() < 4.0e-3,
            "{:?}",
            states[1]
        );
        let apart_m = (states[3].position_m - states[2].position_m).length();
        assert!((0.058..0.070).contains(&apart_m), "{apart_m}");
        for state in states {
            assert!((state.rotation * Vec3::Z).z > 0.999, "{state:?}");
            assert_eq!(state.linear_velocity_m_s, Vec3::ZERO);
        }
    }

    #[test]
    fn a_thing_on_the_back_is_carried_and_weighs_on_the_feet() {
        let (go2, mut sim) = standing();
        // A tray on the body, of points that touch things only.
        let body = go2.model().kinematic().base_link();
        let tray = |x: f64, y: f64| BodySphere {
            link: body,
            center_local_m: Vec3::new(x, y, 0.08),
            radius_m: 0.0,
        };
        let points = [-0.02, 0.0, 0.02].map(|x| [-0.03, 0.0, 0.03].map(|y| tray(x, y)));
        sim.set_grip_points(points.concat()).expect("points");
        let up = Vec3::Z * (0.08 + 0.05);
        sim.add_thing(BLOCK, sim.base_state().position_m + up, 0.0)
            .expect("thing");
        let command = JointCommand::positions(go2.stand_pose_rad().to_vec());
        let mut carried_n = 0.0;
        for i in 0..1000 {
            let step = sim.step(&command, Vec3::ZERO).expect("step");
            // The face's corners only, not all nine points.
            assert!(step.touches.len() <= 4);
            if i >= 500 {
                let down: f64 = step.touches.iter().map(|touch| -touch.impulse_n_s.z).sum();
                carried_n += down / 0.002 / 500.0;
                assert!(step.touches.iter().all(|touch| touch.link == body));
            }
        }
        assert!((carried_n - 0.3 * 9.81).abs() < 0.05, "{carried_n} N");
        let (_, state) = sim.thing(0).expect("thing");
        let off = state.position_m - sim.base_state().position_m - up;
        assert!(off.length() < 0.01, "{off}");
    }

    #[test]
    fn joint_gains_are_each_joints_own_until_reset() {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let mut sim =
            QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), TerrainSimConfig::default())
                .expect("sim");
        let command = JointCommand::positions(go2.stand_pose_rad().to_vec());
        let limp_joints = go2.legs()[1].joints;
        let mut kp = vec![100.0; 12];
        let mut kd = vec![3.0; 12];
        for joint in limp_joints {
            kp[joint] = 0.0;
            kd[joint] = 0.0;
        }
        sim.set_joint_pd_gains(&kp, &kd).expect("gains");
        let torques = sim
            .step(&command, Vec3::ZERO)
            .expect("step")
            .actuator_torques;
        for (joint, torque) in torques.iter().enumerate() {
            assert_eq!(*torque == 0.0, limp_joints.contains(&joint), "{torques:?}");
        }
        sim.set_pd_gains(100.0, 3.0).expect("gains");
        let torques = sim
            .step(&command, Vec3::ZERO)
            .expect("step")
            .actuator_torques;
        assert!(torques.iter().all(|torque| *torque != 0.0), "{torques:?}");

        for (kp, kd) in [
            (vec![1.0; 11], vec![1.0; 12]),
            (vec![1.0; 12], vec![-1.0; 12]),
        ] {
            assert!(sim.set_joint_pd_gains(&kp, &kd).is_err());
        }
    }

    #[test]
    fn body_spheres_hold_a_limp_robot_off_the_floor() {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        // No PD: the legs give way and the body drops.
        let limp = TerrainSimConfig {
            position_gain_nm_rad: 0.0,
            velocity_gain_nm_s_rad: 0.0,
            ..TerrainSimConfig::default()
        };
        let base = go2
            .model()
            .kinematic()
            .link_entity_by_name("base")
            .expect("base link");
        let belly = BodySphere {
            link: base,
            center_local_m: Vec3::ZERO,
            radius_m: 0.06,
        };
        let command = JointCommand::positions(go2.stand_pose_rad().to_vec());
        let lowest = |spheres: Vec<BodySphere>| {
            let mut sim = QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), limp).expect("sim");
            sim.set_body_spheres(spheres).expect("spheres");
            let mut lowest = f64::INFINITY;
            let mut body_contacts = 0;
            for _ in 0..1000 {
                let step = sim.step(&command, Vec3::ZERO).expect("step");
                body_contacts = body_contacts.max(step.contacts.len() - 4);
                lowest = lowest.min(sim.base_clearance_m().expect("clearance"));
            }
            (lowest, body_contacts)
        };
        let (sunk, none) = lowest(Vec::new());
        assert!(sunk < 0.0, "without spheres the body sinks: {sunk}");
        assert_eq!(none, 0);
        let (held, touching) = lowest(vec![belly]);
        assert!(held > 0.05, "the belly sphere holds the body up: {held}");
        assert_eq!(touching, 1);

        let mut sim = QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), limp).expect("sim");
        for bad in [
            BodySphere {
                radius_m: -0.01,
                ..belly
            },
            BodySphere {
                center_local_m: Vec3::new(f64::NAN, 0.0, 0.0),
                ..belly
            },
            BodySphere {
                link: Entity::PLACEHOLDER,
                ..belly
            },
        ] {
            assert!(sim.set_body_spheres(vec![bad]).is_err());
        }
        assert!(sim.body_spheres().is_empty());
    }

    #[test]
    fn a_robot_s_legs_do_not_pass_through_each_other() {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let knee = |leg: usize| BodySphere {
            link: go2.legs()[leg].foot_link,
            center_local_m: Vec3::ZERO,
            radius_m: 0.03,
        };
        // In the air, the front legs swing in across each other.
        let mut pose = go2.stand_pose_rad().to_vec();
        for (leg, inwards) in [(0, -0.9), (1, 0.9)] {
            pose[go2.legs()[leg].joints[0]] = inwards;
        }
        let command = JointCommand::positions(pose);
        let run = |touches: bool| {
            let config = TerrainSimConfig::default();
            let mut sim =
                QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), config).expect("sim");
            if touches {
                sim.set_self_contacts(vec![knee(0)], vec![knee(1)])
                    .expect("spheres");
            }
            let mut q = sim.q().to_vec();
            q[2] += 3.0;
            sim.set_state(&q, &vec![0.0; q.len()]).expect("state");
            let (mut nearest, mut touched, mut drift) = (f64::INFINITY, 0, 0.0);
            for _ in 0..(0.5 / config.step_time_s) as usize {
                touched += sim.step(&command, Vec3::ZERO).expect("step").self_touches;
                let kinematics = (go2.model().kinematic())
                    .forward_kinematics(sim.q())
                    .expect("kinematics");
                let at = |leg: usize| {
                    let link = kinematics.link_transform(go2.legs()[leg].foot_link);
                    link.expect("foot").translation
                };
                nearest = nearest.min((at(0) - at(1)).length());
                let off = sim.base_state().position_m;
                drift = (off.x - q[0]).hypot(off.y - q[1]).max(drift);
            }
            (nearest, touched, drift)
        };
        let (through, none, _) = run(false);
        assert!(through < 0.05, "without contacts they meet: {through}");
        assert_eq!(none, 0);
        let (apart, touched, drift) = run(true);
        assert!(apart > 0.057, "{apart}");
        assert!(touched > 0);
        // What it does to itself does not move it.
        assert!(drift < 0.05, "{drift}");

        let mut sim =
            QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), TerrainSimConfig::default())
                .expect("sim");
        let bad = BodySphere {
            radius_m: -0.01,
            ..knee(0)
        };
        assert!(sim.set_self_contacts(vec![knee(1)], vec![bad]).is_err());
    }

    #[test]
    fn a_robot_inside_the_ground_leaves_it_no_faster_than_the_limit() {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let command = JointCommand::positions(go2.stand_pose_rad().to_vec());
        let fastest = |limit_m_s: Option<f64>| {
            let config = TerrainSimConfig::default();
            let mut sim =
                QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), config).expect("sim");
            if let Some(limit) = limit_m_s {
                sim.set_recovery_speed_m_s(limit).expect("limit");
            }
            // 4 cm into the ground.
            let mut q = sim.q().to_vec();
            q[2] -= 0.04;
            sim.set_state(&q, &vec![0.0; q.len()]).expect("state");
            let first = sim.step(&command, Vec3::ZERO).expect("step");
            assert!(first.deepest_gap_m() < -0.03, "{}", first.deepest_gap_m());
            let mut fastest: f64 = 0.0;
            for _ in 0..500 {
                sim.step(&command, Vec3::ZERO).expect("step");
                fastest = fastest.max(sim.base_state().linear_velocity_m_s.z);
            }
            assert!(sim.base_clearance_m().expect("clearance") > 0.25);
            fastest
        };
        let (free, limited) = (fastest(None), fastest(Some(0.5)));
        assert!(free > 0.8 && limited < 0.6, "{free} {limited}");
        let mut sim =
            QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), TerrainSimConfig::default())
                .expect("sim");
        assert!(sim.set_recovery_speed_m_s(0.0).is_err());
        assert!(sim.set_recovery_speed_m_s(f64::NAN).is_err());
    }

    #[test]
    fn terrain_bounds_bound_every_surface_query() {
        let terrain = FractalTerrain {
            size_x_m: 6.0,
            size_z_m: 6.0,
            columns: 61,
            rows: 61,
            amplitude_m: 0.08,
            ..FractalTerrain::default()
        }
        .height_field(3)
        .expect("terrain");
        let bounds = TerrainBounds::of(&terrain);
        assert!(bounds.top_m > 0.0 && bounds.top_m < 0.2, "{bounds:?}");
        assert!(
            bounds.min_normal_z > 0.5 && bounds.min_normal_z < 1.0,
            "{bounds:?}"
        );
        let (mut highest, mut flattest) = (f64::NEG_INFINITY, f64::INFINITY);
        for i in 0..200 {
            for j in 0..200 {
                let (x, y) = (-2.99 + 0.03 * i as f64, -2.99 + 0.03 * j as f64);
                let (height, normal) = terrain_surface(&terrain, x, y).expect("on the terrain");
                highest = highest.max(height);
                flattest = flattest.min(normal.z);
            }
        }
        assert!(highest <= bounds.top_m && bounds.top_m - highest < 0.01);
        assert!(flattest >= bounds.min_normal_z);
        let flat = TerrainBounds::of(&flat_terrain());
        assert_eq!((flat.top_m, flat.min_normal_z), (0.0, 1.0));
        assert!(flat.clears(0.031, 0.02, 0.01) && !flat.clears(0.029, 0.02, 0.01));
        let none = TerrainBounds::of(&ColliderShape::Sphere { radius_m: 1.0 });
        assert!(!none.clears(1.0e9, 0.0, 0.0));
    }

    #[test]
    fn skipping_spheres_above_the_terrain_changes_no_step() {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let terrain = FractalTerrain {
            size_x_m: 4.0,
            size_z_m: 4.0,
            columns: 41,
            rows: 41,
            amplitude_m: 0.05,
            ..FractalTerrain::default()
        }
        .height_field(5)
        .expect("terrain");
        let limp = TerrainSimConfig {
            position_gain_nm_rad: 0.0,
            velocity_gain_nm_s_rad: 0.0,
            ..TerrainSimConfig::default()
        };
        let links = go2.model().kinematic();
        let link = |name: &str| links.link_entity_by_name(name).expect("link");
        // A belly, corner points and knees, so the collapse lands on some.
        let mut spheres = vec![BodySphere {
            link: link("base"),
            center_local_m: Vec3::ZERO,
            radius_m: 0.05,
        }];
        for (x, y) in [(0.19, 0.05), (0.19, -0.05), (-0.19, 0.05), (-0.19, -0.05)] {
            spheres.push(BodySphere {
                link: link("base"),
                center_local_m: Vec3::new(x, y, -0.057),
                radius_m: 0.0,
            });
        }
        for leg in ["FL", "FR", "RL", "RR"] {
            spheres.push(BodySphere {
                link: link(&format!("{leg}_calf")),
                center_local_m: Vec3::ZERO,
                radius_m: 0.017,
            });
        }
        let command = JointCommand::positions(go2.stand_pose_rad().to_vec());
        let run = |bounds: Option<TerrainBounds>| {
            let mut sim =
                QuadrupedTerrainSim::new(go2.clone(), terrain.clone(), limp).expect("sim");
            sim.set_body_spheres(spheres.clone()).expect("spheres");
            if let Some(bounds) = bounds {
                sim.terrain_bounds = bounds;
            }
            let mut body_contacts = 0;
            for _ in 0..600 {
                let step = sim.step(&command, Vec3::ZERO).expect("step");
                body_contacts += step.contacts.len() - 4;
            }
            (sim.q().to_vec(), sim.qd().to_vec(), body_contacts)
        };
        let skipping = run(None);
        let querying = run(Some(TerrainBounds::NONE));
        assert!(skipping.2 > 0, "the body lands on its spheres");
        assert_eq!(skipping, querying);
    }

    #[test]
    fn set_state_places_the_robot_and_rejects_bad_states() {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let mut sim =
            QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), TerrainSimConfig::default())
                .expect("sim");
        let targets = JointCommand::positions(go2.stand_pose_rad().to_vec());
        sim.step(&targets, Vec3::ZERO).expect("step");
        let nv = go2.model().nv();
        let mut q = vec![0.0; nv];
        q[0] = 0.4;
        q[2] = 0.36;
        q[5] = 0.3;
        for (slot, angle) in q[6..].iter_mut().zip(go2.stand_pose_rad()) {
            *slot = angle + 0.1;
        }
        let mut qd = vec![0.0; nv];
        qd[0] = 0.2;
        sim.set_state(&q, &qd).expect("set state");
        assert_eq!(sim.q(), q.as_slice());
        assert_eq!(sim.qd(), qd.as_slice());
        assert_eq!(sim.time_s(), 0.0);
        let state = sim.base_state();
        assert!((state.position_m - Vec3::new(0.4, 0.0, 0.36)).length() < 1e-12);
        assert!((state.heading_rad() - 0.3).abs() < 1e-12);
        // Released above the ground, it falls and lands on its feet.
        for _ in 0..500 {
            sim.step(&targets, Vec3::ZERO).expect("step");
        }
        assert!(sim.base_clearance_m().expect("clearance") > 0.25);
        assert!(sim.set_state(&q[1..], &qd).is_err());
        assert!(sim.set_state(&q, &qd[1..]).is_err());
        let mut bad = q.clone();
        bad[3] = f64::NAN;
        assert!(sim.set_state(&bad, &qd).is_err());
        // A rejected state leaves the last one in place.
        assert_eq!(sim.q().len(), nv);
        assert!(sim.q().iter().all(|value| value.is_finite()));
    }

    #[test]
    fn go2_stands_on_flat_ground_and_carries_its_weight() {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let mut sim =
            QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), TerrainSimConfig::default())
                .expect("sim");
        let targets = JointCommand::positions(go2.stand_pose_rad().to_vec());
        let mut last = None;
        for _ in 0..1000 {
            last = Some(sim.step(&targets, Vec3::ZERO).expect("step"));
        }
        let last = last.expect("stepped");
        let mass: f64 = (0..go2.model().link_count())
            .filter_map(|index| go2.model().link_inertia(index))
            .map(|inertia| inertia.mass_kg)
            .sum();
        let support: f64 = last
            .outcomes
            .iter()
            .map(|outcome| outcome.impulse_world_n_s.z / sim.config().step_time_s)
            .sum();
        assert!(
            (support - 9.81 * mass).abs() < 0.02 * 9.81 * mass,
            "{support}"
        );
        assert!((0..4).all(|leg| last.foot_loaded(leg)));
        let state = sim.base_state();
        // Joint PD alone lets the off-center body settle a few mrad nose-up.
        assert!(state.tilt_rad() < 0.02);
        assert!(state.linear_velocity_m_s.length() < 0.02);
        assert!(sim.base_clearance_m().expect("clearance") > 0.25);
    }

    #[test]
    fn a_base_force_pushes_the_robot_along_the_locomotion_frame() {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let config = TerrainSimConfig {
            friction_coefficient: 0.0,
            ..TerrainSimConfig::default()
        };
        let mut sim = QuadrupedTerrainSim::new(go2.clone(), flat_terrain(), config).expect("sim");
        let targets = JointCommand::positions(go2.stand_pose_rad().to_vec());
        for _ in 0..100 {
            sim.step(&targets, Vec3::new(0.0, 20.0, 0.0)).expect("step");
        }
        let velocity = sim.base_state().linear_velocity_m_s;
        assert!(
            velocity.y > 0.1 && velocity.x.abs() < 0.1 * velocity.y,
            "{velocity}"
        );
    }
}
