//! The robot: the arms' and the waist's motors as springs with a torque limit,
//! the legs' giving the torques that keep the balance, and its hands moved along
//! straight lines.

use crate::estimate::Estimate;
use crate::motion::{Motion, MOVED, PER_HAND};
use crate::room::{frame_names, Room, Shove, DRAWERS, ROLL, SHOVE_S, TABLE_M};
use crate::senses::Senses;
use crate::sight::{Limb, Seen};
use crate::stance::{
    base_twist, heading, tilt_angles, turn, upright, Moving, Stance, BASE, PELVIS_M,
};
use crate::touch::{Steps, Touch};
use g1_parkour::plant::Body;
use g1_parkour::walk::{stand_angle, Walker};
use rne_ai::{UrdfJointPositionTarget, UrdfSceneSim};
use rne_core::{SimDuration, SimTime};
use rne_dynamics::{center_of_mass, gravity_torque, DenseMatrix};
use rne_ecs::Entity;
use rne_math::{Mat4, Quat, Transform3, Vec3};
use rne_physics::{CollisionGroups, JointActuation, RevoluteJointArmature, RigidBody};
use rne_robot::{Joint, Robot};
use std::path::Path;
use std::rc::Rc;

/// Control rate, with one physics step each.
pub(crate) const CONTROL_HZ: f64 = 500.0;
/// Iterations of the physics solver; with 4 the feet slowly turn on the floor.
const SOLVER_PASSES: usize = 8;
/// Control steps for which the legs keep their torques.
const BALANCE_EVERY: u64 = 2;

/// Its hands, by their index here.
pub(crate) const RIGHT: usize = 0;
pub(crate) const LEFT: usize = 1;
const SIDES: [&str; 2] = ["right", "left"];
/// A hand's palm; its x points to the fingers, and the right one's y out of
/// the palm.
const PALMS: [&str; 2] = ["right_hand_palm_link", "left_hand_palm_link"];
/// From the last joint of a finger to its pad.
const PAD_M: f64 = 0.040;
/// How far the asked angles may be shifted against a steady error.
const TRIM_RAD: f64 = 0.02;
/// Joints of the waist, and how freely they help the hands.
const WAIST: [(&str, f64); 3] = [
    ("waist_yaw_link", 0.05),
    ("waist_roll_link", 0.01),
    ("torso_link", 0.01),
];
/// Joints of the right arm, and the posture they drift to where the hand leaves
/// them free; the left arm's is its mirror image.
const ARM: [(&str, f64); 7] = [
    ("shoulder_pitch_link", 0.1),
    ("shoulder_roll_link", -0.9),
    ("shoulder_yaw_link", 0.0),
    ("elbow_link", 0.6),
    ("wrist_roll_link", 0.0),
    ("wrist_pitch_link", 0.0),
    ("wrist_yaw_link", 0.0),
];
/// Joints of the legs, that carry it.
const LEGS: [&str; 12] = [
    "left_hip_pitch_link",
    "left_hip_roll_link",
    "left_hip_yaw_link",
    "left_knee_link",
    "left_ankle_pitch_link",
    "left_ankle_roll_link",
    "right_hip_pitch_link",
    "right_hip_roll_link",
    "right_hip_yaw_link",
    "right_knee_link",
    "right_ankle_pitch_link",
    "right_ankle_roll_link",
];
/// How freely the pelvis moves and turns.
const PELVIS: [f64; BASE] = [0.3, 0.002, 0.3, 0.002, 0.01, 0.025];
/// How far the knees bend where nothing asks otherwise: a stretched leg
/// carries nothing sideways and does not bend again.
const KNEE_RAD: f64 = 0.5;
/// How much more they bend, and how much lower the pelvis goes, when the hand is
/// at the second height or below it; from the first on they begin to.
const STOOP: (f64, f64) = (0.8, 0.10);
const STOOPS_M: [f64; 2] = [0.95, 0.72];
/// How far they stay bent wherever the hand has to go: straight ones cannot
/// keep the balance.
const BENT_RAD: f64 = 0.3;
/// A hand that goes no farther stays.
const STILL_M: f64 = 0.004;
/// How slowly the arm follows the chest's drift.
const DRIFTS_S: f64 = 0.5;
/// How far the other joints of the legs stay from their ends.
const SPARE_RAD: f64 = 0.1;
/// More than any ankle turns.
const ANY_RAD: f64 = 3.0;
/// How far any joint is asked to turn in a control step.
const STEP_RAD: f64 = 0.01;
/// Where it is shoved: the link, and how high over its origin.
const CHEST: &str = "torso_link";
const CHEST_M: f64 = 0.15;
const PELVIS_LINK: &str = "pelvis";
/// How far an arm swings for a step, in radians per meter.
const SWING: f64 = 1.2;
/// How much lower the center of mass goes to walk: a leg that is bent more
/// reaches farther to catch the body.
const LOWER_M: f64 = 0.035;
/// How long the arms take to go down or up.
const LOWERS_S: f64 = 1.2;
/// How often a foot in the air is sent elsewhere to catch the body, by how
/// much at least, and how far it stays from the other.
const CATCH_EVERY: usize = 25;
const CATCH_M: f64 = 0.01;
const APART_M: f64 = 0.16;
/// How near to its asked angle a motor of the upper body holds its joint.
const HELD_RAD: f64 = 0.003;
/// How fast a standing foot that rocks is brought to rest, in 1/s.
const STEADIES_S_INV: f64 = 20.0;
/// How much further from the body than in example 167's walk: the hands are
/// wide.
const WIDE: f64 = 2.2;
const CAMERA: &str = "d435_link";
/// Joints of a hand's fingers: thumb, middle and index.
const FINGERS: [&str; 7] = [
    "hand_thumb_0_link",
    "hand_thumb_1_link",
    "hand_thumb_2_link",
    "hand_middle_0_link",
    "hand_middle_1_link",
    "hand_index_0_link",
    "hand_index_1_link",
];

/// Place and pitch of the right palm after the first walk; the left one is as
/// far on the other side.
const READY: (Vec3, f64) = (Vec3::new(0.24, TABLE_M + 0.22, 0.22), 0.17);

/// Shape of the hand: the thumb's two bends and the fingers' two.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Grip {
    pub(crate) thumb: [f64; 2],
    pub(crate) fingers: [f64; 2],
}

/// How a hand is to be: where, and its shape.
pub(crate) type Hand = (Reach, Grip);

impl Grip {
    /// Where the pads of the fingertips are in the palm's frame.
    pub(crate) fn fingertips(&self) -> Vec3 {
        let [first, second] = self.fingers;
        let along = |angle: f64| Vec3::new(angle.cos(), angle.sin(), 0.0);
        Vec3::new(0.0777, -0.0016, 0.0) + along(first) * 0.0458 + along(first + second) * PAD_M
    }

    /// Where the pad of the thumb is in the palm's frame.
    pub(crate) fn thumb_tip(&self) -> Vec3 {
        let [first, second] = self.thumb;
        let along = |angle: f64| Vec3::new(-angle.sin(), angle.cos(), 0.0);
        Vec3::new(0.023, 0.0193, 0.0) + along(first) * 0.0458 + along(first + second) * PAD_M
    }
}

/// Where a hand should be: a point of it, given in the right palm's frame, at a
/// place, the palm down and the fingers pitched below level.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Reach {
    pub(crate) point: Vec3,
    pub(crate) at: Vec3,
    pub(crate) pitch: f64,
    /// How far the fingers point outward from straight ahead, in radians.
    pub(crate) turn: f64,
}

impl Reach {
    fn rotation(side: usize, pitch: f64, turn: f64) -> Quat {
        // From the link's z-up frame to palm down in the y-up world; the left
        // palm's y points out of its back.
        let (out, over) = if side == RIGHT {
            (-1.0, std::f64::consts::PI)
        } else {
            (1.0, 0.0)
        };
        Quat::from_rotation_y(out * turn)
            * Quat::from_rotation_z(-pitch)
            * Quat::from_rotation_x(over)
    }

    /// Where the palm is then.
    fn palm(&self, side: usize) -> Vec3 {
        let point = Vec3::new(self.point.x, mirror(side) * self.point.y, self.point.z);
        self.at - Self::rotation(side, self.pitch, self.turn) * point
    }
}

/// The sign of what is the other way round on the left.
fn mirror(side: usize) -> f64 {
    if side == RIGHT {
        1.0
    } else {
        -1.0
    }
}

/// Where a hand is, its pitch and its turn outward.
type Held = (Vec3, f64, f64);

/// Largest errors of the pelvis's place, tilt and speed as the robot took them
/// to be; its place is reckoned anew after each walk.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Lost {
    pub(crate) place_m: f64,
    pub(crate) tilt_rad: f64,
    pub(crate) speed_m_s: f64,
}

/// The robot in its room.
#[allow(missing_debug_implementations)] // It holds a whole simulation.
pub(crate) struct Arm {
    pub(crate) sim: UrdfSceneSim,
    body: Body,
    joints: Vec<String>,
    stiffness: Vec<f64>,
    damping: Vec<f64>,
    range: Vec<(f64, f64)>,
    stance: Stance,
    /// Coordinates that move the hand and keep the balance, how freely, and
    /// where they drift to.
    free: Vec<(usize, f64, Option<f64>)>,
    fingers: [Vec<usize>; 2],
    palms: [Entity; 2],
    /// The pelvis's place and the joint angles asked for, and the hands.
    pub(crate) q: Vec<f64>,
    hands: [Held; 2],
    /// Where the waist turns the head to, as far as the hand lets it, in
    /// radians to the left; reached by the end of the next motion.
    pub(crate) gaze: f64,
    /// The same for how far the waist leans it forward.
    pub(crate) lean: f64,
    /// The angles that bring the hands to where they work; until the first walk
    /// they hang down.
    ready: Vec<f64>,
    is_hanging: bool,
    /// It stands where it works. Until then it stands straight, to walk well.
    pub(crate) is_at_work: bool,
    /// The hands' motions under way.
    motion: Option<Motion>,
    /// Largest distance of the asked hand from the wanted one, in meters.
    pub(crate) missed_m: f64,
    /// Where the chest is taken to be, from where the asked posture has it.
    adrift: Transform3,
    /// The robot's own frame, in which all else here is told, in the world's:
    /// level, on the floor between the feet.
    pub(crate) home: Transform3,
    /// How far it walked.
    pub(crate) walked_m: f64,
    /// Largest distance of where the body was about to tip to from the plan.
    pub(crate) off_m: f64,
    /// How wrong it was about its own pelvis.
    pub(crate) lost: Lost,
    senses: Senses,
    estimate: Estimate,
    /// The pelvis's center of mass in its link.
    lever: Vec3,
    /// What pushes it on the way.
    shoves: [Shove; 3],
    /// Torques the motors of the legs were last given, by joint.
    given: Vec<f64>,
    /// The feet that stand, by the plan.
    planted: [bool; 2],
    /// Where they really stood when the robot stopped, in the world.
    stood: [Vec3; 2],
    is_walking: bool,
    pub(crate) steps: u64,
    /// Control steps at whose end an arm pressed on the rest of the robot.
    pub(crate) touched: u64,
    /// How far a foot got from where it stood at first, in meters.
    pub(crate) slipped_m: f64,
    /// The robot's last look, for the film.
    pub(crate) seen: Option<Rc<Seen>>,
    /// Links of the right arm and hand, of the left ones, and all others of the
    /// robot.
    own: [Vec<Entity>; 3],
    /// What the asked angles are shifted by, against a steady error.
    trim: Vec<f64>,
}

/// Stiffness and damping of a joint's motor.
fn gains(link: &str) -> (f64, f64) {
    if link.contains("_hand_") {
        (3.0, 0.06)
    } else if link.contains("wrist") {
        (120.0, 2.5)
    } else if link.contains("shoulder") || link.contains("elbow") {
        (500.0, 14.0)
    } else {
        (1500.0, 60.0)
    }
}

/// How far a joint is asked to turn, less than it could. A leg gives way to
/// what pushes on it: at the end of an ankle the heel would come up.
fn asked_range(link: &str, lower: f64, upper: f64) -> (f64, f64) {
    if link.contains("knee") {
        (BENT_RAD, upper)
    } else if LEGS.contains(&link) {
        (lower + SPARE_RAD, upper - SPARE_RAD)
    } else {
        (lower, upper)
    }
}

/// Lets the walk take the ankles to their ends. A sole that tips over the edge
/// of a board does so; holding the ankle off from there, before all else, would
/// cost the balance, and the ankle's own stop does it anyway.
fn free_ankles(body: &mut Body) {
    for (joint, range) in body.joints.iter().zip(&mut body.ranges) {
        if joint.contains("ankle") {
            (range.lower, range.upper) = (-ANY_RAD, ANY_RAD);
        }
    }
}

/// Angle of a joint of an arm that hangs down.
fn hanging_angle(link: &str) -> f64 {
    let wide = if link.contains("shoulder_roll") {
        WIDE
    } else {
        1.0
    };
    wide * stand_angle(link)
}

/// Gives the joints their motors' rotors, in the simulation and in the robot's
/// own idea of itself.
fn give_rotors(sim: &mut UrdfSceneSim, body: &mut Body, joints: &[String]) {
    for (k, name) in joints.iter().enumerate() {
        let inertia_kg_m2 = rotor_kg_m2(name);
        let link = body.model.kinematic().link_entity_by_name(name);
        sim.world_mut()
            .entity_mut(link.expect("a link"))
            .insert(RevoluteJointArmature { inertia_kg_m2 });
        let set = body.model.set_joint_armature(BASE + k, inertia_kg_m2);
        set.expect("a joint");
    }
}

/// What the rotor of a joint's motor adds to its inertia through the gears;
/// a foot alone has a thirtieth of that about its long axis. About what
/// MuJoCo Menagerie's model of the robot has.
fn rotor_kg_m2(link: &str) -> f64 {
    if link.contains("_hand_") {
        0.0
    } else if link.contains("knee") || link.contains("hip_roll") {
        0.025
    } else if link.contains("hip") || link.contains("waist_yaw") {
        0.010
    } else if link.contains("ankle") || link.contains("waist") || link.contains("torso") {
        0.007
    } else {
        0.004
    }
}

/// Links read from URDF files share one collision group by default and would
/// pass through each other: the unit, the roll, the robot and its arms get
/// their own. An arm's first links overlap both of their neighbors.
fn keep_apart(sim: &mut UrdfSceneSim) {
    const BODY: u32 = 1;
    const UNIT: u32 = 1 << 1;
    const LOOSE: u32 = 1 << 2;
    const ARMS: [u32; 2] = [1 << 3, 1 << 4];
    let mut group = |name: &str, memberships: u32, apart: u32| {
        let filter = !apart;
        let groups = CollisionGroups {
            memberships,
            filter,
        };
        assert!(sim.set_named_collision_groups(name, groups), "{name}");
    };
    for name in frame_names() {
        group(&name, UNIT, UNIT);
    }
    for name in DRAWERS {
        group(name, UNIT, UNIT);
    }
    group(ROLL, LOOSE, LOOSE);
    for (side, own) in SIDES.iter().zip(ARMS) {
        for (name, _) in &ARM[..2] {
            group(&format!("{side}_{name}"), BODY, BODY | own);
        }
        for name in outer_links(side) {
            group(&name, own, own);
        }
    }
}

/// Links of an arm from its elbow's upper end on, and of its hand.
fn outer_links(side: &str) -> Vec<String> {
    let arm = ARM[2..].iter().map(|(name, _)| *name);
    let names = arm.chain(FINGERS).chain(["hand_palm_link"]);
    names.map(|name| format!("{side}_{name}")).collect()
}

/// Every imported joint has a motor that holds it still; the drawers' let go.
fn free_drawers(sim: &mut UrdfSceneSim) {
    for drawer in DRAWERS {
        assert!(sim.configure_named_position_motor(drawer, 0.0, 0.0, 1.0e-9));
    }
}

impl Arm {
    /// Loads a room, the feet about `start`; the knees are a little bent.
    pub(crate) fn load(scene: &Path, room: &Room, seed: u64) -> Self {
        let mut sim = UrdfSceneSim::from_scene_path_with_solver_iterations_and_fixed_delta(
            scene,
            SOLVER_PASSES,
            SimDuration::from_ticks((1.0e9 / CONTROL_HZ) as u64),
        )
        .expect("load the room");
        assert!(sim.set_contact_softness(120.0, 5.0));
        keep_apart(&mut sim);
        free_drawers(&mut sim);
        let mut robots: Vec<Entity> = sim
            .world()
            .iter_entities()
            .filter_map(|entity| entity.get::<Robot>().map(|_| entity.id()))
            .collect();
        robots.sort();
        let mut body = Body::read(&mut sim, robots[0]);
        let kinematic = body.model.kinematic();
        let mut joints = Vec::new();
        let mut torque_nm = Vec::new();
        let (mut stiffness, mut damping, mut range) = (Vec::new(), Vec::new(), Vec::new());
        for joint in kinematic.movable_joint_entities() {
            let child = kinematic.joint_child_link(joint).expect("child");
            let index = kinematic.link_index(child).expect("link");
            let name = kinematic.link_name(index).expect("name").to_string();
            let limits = sim.world().get::<Joint>(joint).expect("joint").limits;
            let (k, d) = gains(&name);
            torque_nm.push(if name.contains("_hand_") {
                100.0
            } else {
                limits.max_effort
            });
            range.push(asked_range(&name, limits.lower, limits.upper));
            stiffness.push(k);
            damping.push(d);
            if LEGS.contains(&name.as_str()) {
                assert!(sim.configure_named_revolute_effort_actuation(&name, limits.max_effort));
                joints.push(name);
                continue;
            }
            assert!(sim.configure_named_revolute_position_actuation(
                &name,
                k,
                d,
                limits.max_effort
            ));
            joints.push(name);
        }
        give_rotors(&mut sim, &mut body, &joints);
        let kinematic = body.model.kinematic();
        let find = |name: &str| BASE + joints.iter().position(|joint| joint == name).expect(name);
        let mut free: Vec<(usize, f64, Option<f64>)> = (0..BASE)
            .map(|k| {
                (
                    k,
                    PELVIS[k],
                    [None, Some(PELVIS_M), None][k.min(2)].or((k > 2).then_some(0.0)),
                )
            })
            .collect();
        free.extend(LEGS.iter().map(|name| {
            let rest = name.contains("knee").then_some(KNEE_RAD);
            (find(name), 1.0, rest)
        }));
        free.extend(WAIST.map(|(name, ease)| (find(name), ease, Some(0.0))));
        for (side, name) in SIDES.iter().enumerate() {
            free.extend(ARM.map(|(link, rest)| {
                let is_mirrored = ["roll", "yaw"].iter().any(|axis| link.contains(axis));
                let sign = if is_mirrored { mirror(side) } else { 1.0 };
                (find(&format!("{name}_{link}")), 1.0, Some(sign * rest))
            }));
        }
        let fingers =
            SIDES.map(|side| FINGERS.map(|name| find(&format!("{side}_{name}"))).to_vec());
        let mut q = vec![0.0; BASE + joints.len()];
        for (dof, _, rest) in &free {
            q[*dof] = rest.unwrap_or(0.0);
        }
        for side in ["left", "right"] {
            q[find(&format!("{side}_hip_pitch_link"))] = -0.35;
            q[find(&format!("{side}_knee_link"))] = 0.7;
            q[find(&format!("{side}_ankle_pitch_link"))] = -0.35;
        }
        let palms = PALMS.map(|palm| kinematic.link_entity_by_name(palm).expect(palm));
        for side in SIDES {
            for finger in &FINGERS[1..] {
                sim.set_named_collider_friction(&format!("{side}_{finger}"), 1.0);
            }
        }
        for foot in ["left_ankle_roll_link", "right_ankle_roll_link"] {
            assert!(sim.set_named_collider_friction(foot, 1.0));
        }
        let arms = SIDES.map(outer_links);
        let mut own = [Vec::new(), Vec::new(), Vec::new()];
        for name in (0..).map_while(|index| kinematic.link_name(index)) {
            let arm = arms
                .iter()
                .position(|arm| arm.iter().any(|link| link == name));
            own[arm.unwrap_or(2)].extend(kinematic.link_entity_by_name(name));
        }
        let trim = vec![0.0; free.len()];
        let torque_count = joints.len();
        let inertia = body.model.link_inertia(0).expect("pelvis");
        let lever = inertia.center_of_mass_m;
        let stance = Stance::new(&body.model, torque_nm.clone());
        body.torque_limit_nm = torque_nm;
        free_ankles(&mut body);
        let mut arm = Self {
            sim,
            body,
            home: room.start(),
            shoves: room.shoves,
            walked_m: 0.0,
            off_m: 0.0,
            lost: Lost::default(),
            senses: Senses::new(seed, joints.len()),
            estimate: Estimate::new(Transform3::IDENTITY, lever),
            lever,
            given: vec![0.0; torque_count],
            planted: [true; 2],
            stood: [Vec3::ZERO; 2],
            is_walking: false,
            joints,
            stiffness,
            damping,
            range,
            stance,
            free,
            fingers,
            palms,
            q,
            hands: [(Vec3::ZERO, 0.0, 0.0); 2],
            gaze: 0.0,
            lean: 0.0,
            ready: Vec::new(),
            is_hanging: false,
            is_at_work: false,
            motion: None,
            missed_m: 0.0,
            adrift: Transform3::default(),
            steps: 0,
            touched: 0,
            slipped_m: 0.0,
            seen: None,
            own,
            trim,
        };
        arm.make_ready();
        arm
    }

    /// Works out where the hands will begin, and lets them hang, before time
    /// starts.
    fn make_ready(&mut self) {
        let (at, pitch) = READY;
        self.hands = [1.0, -1.0].map(|side| (Vec3::new(at.x, at.y, side * at.z), pitch, 0.0));
        let ready =
            [RIGHT, LEFT].map(|side| (self.hands[side].0, Reach::rotation(side, pitch, 0.0)));
        for _ in 0..3000 {
            self.solve(ready);
        }
        self.ready = self.q.clone();
        self.is_hanging = true;
        for _ in 0..1000 {
            self.solve(ready);
        }
        self.missed_m = 0.0;
        let names = self.joints.iter().map(String::as_str);
        let start: Vec<(&str, f64)> = names.zip(self.q[BASE..].iter().copied()).collect();
        assert!(self.sim.set_joint_positions(&start));
        let turned = Quat::from_rotation_z(self.q[5])
            * Quat::from_rotation_y(self.q[4])
            * Quat::from_rotation_x(self.q[3]);
        assert!(self.sim.tilt_named_body_rad(
            PELVIS_LINK,
            (self.home.rotation * turned).to_scaled_axis().to_array()
        ));
        let place = self.home.rotation
            * (Vec3::new(self.q[0], self.q[1], self.q[2]) - self.place(PELVIS_LINK));
        assert!(self
            .sim
            .displace_named_body_m(PELVIS_LINK, place.to_array()));
        self.stood = self.soles_now();
        let pelvis = Vec3::new(self.q[0], self.q[1], self.q[2]);
        let pelvis = Transform3::from_translation_rotation(pelvis, turned * upright());
        self.estimate = Estimate::new(pelvis, self.lever);
        self.senses.angles.copy_from_slice(&self.q[BASE..]);
    }

    /// The palms' places and rotations at the asked angles.
    fn palms_asked(&self) -> [(Vec3, Quat); 2] {
        let state = self
            .body
            .model
            .kinematic()
            .forward_kinematics(&self.q)
            .expect("forward kinematics");
        self.palms.map(|palm| {
            let pose = state.link_transform(palm).expect("palm");
            (pose.translation, pose.rotation)
        })
    }

    /// Moves the asked posture toward poses of the palms, the feet staying
    /// where they are and the center of mass over them, and where that leaves
    /// it free toward its rest.
    fn solve(&mut self, wanted: [(Vec3, Quat); 2]) {
        let count = self.free.len();
        let mut rows = self.stance.rows(&self.body.model, &self.q);
        if !self.is_hanging {
            self.hand_rows(wanted, &mut rows);
        }
        let mut home: Vec<f64> = self
            .free
            .iter()
            .map(|(dof, _, rest)| {
                let name = dof.checked_sub(BASE).map(|joint| &self.joints[joint]);
                let name = name.filter(|name| self.is_hanging && !LEGS.contains(&name.as_str()));
                let name = name.filter(|name| SIDES.iter().any(|side| name.starts_with(side)));
                let rest = name.map_or(*rest, |name| Some(hanging_angle(name)));
                rest.map_or(0.0, |rest| 0.03 * (rest - self.q[*dof]))
            })
            .collect();
        let lines: Vec<Vec<f64>> = rows
            .iter()
            .map(|(_, line)| self.free.iter().map(|(dof, _, _)| line[*dof]).collect())
            .collect();
        let bounds: Vec<(f64, f64)> = self
            .free
            .iter()
            .map(|(dof, _, _)| {
                let range = dof.checked_sub(BASE).map(|joint| self.range[joint]);
                range.map_or((f64::MIN, f64::MAX), |(low, high)| {
                    (low + 0.02, high - 0.02)
                })
            })
            .collect();
        let mut eases: Vec<f64> = self.free.iter().map(|(_, ease, _)| *ease).collect();
        // A joint that would go past its end stays there, and the others do
        // without it.
        let mut steps = vec![0.0; count];
        for _ in 0..3 {
            let mut square = DenseMatrix::zeros(rows.len(), rows.len());
            let mut wanted = vec![0.0; rows.len()];
            for (row, line) in lines.iter().enumerate() {
                for (other, across) in lines.iter().enumerate() {
                    let sum: f64 = (0..count).map(|k| line[k] * eases[k] * across[k]).sum();
                    let give = if row < 12 { 1.0e-7 } else { 1.0e-5 };
                    square.set(row, other, sum + if row == other { give } else { 0.0 });
                }
                let already: f64 = line.iter().zip(&home).map(|(a, b)| a * b).sum();
                wanted[row] = rows[row].0 - already;
            }
            let solved = square.solve(&wanted).expect("solvable");
            for k in 0..count {
                let pull: f64 = lines.iter().zip(&solved).map(|(l, s)| l[k] * s).sum();
                steps[k] = home[k] + eases[k] * pull;
            }
            let most = steps
                .iter()
                .fold(STEP_RAD, |most, step| most.max(step.abs()));
            let mut ends = false;
            for k in 0..count {
                steps[k] *= STEP_RAD / most;
                let next = self.q[self.free[k].0] + steps[k];
                if eases[k] > 0.0 && !(bounds[k].0..=bounds[k].1).contains(&next) {
                    (eases[k], home[k], ends) = (0.0, 0.0, true);
                }
            }
            if !ends {
                break;
            }
        }
        for (k, (dof, _, _)) in self.free.iter().enumerate() {
            self.q[*dof] = (self.q[*dof] + steps[k]).clamp(bounds[k].0, bounds[k].1);
        }
        if !self.is_hanging {
            for ((palm, _), (at, _)) in self.palms_asked().iter().zip(wanted) {
                self.missed_m = self.missed_m.max(palm.distance(at));
            }
        }
    }

    /// What is wrong with where the palms are, and how each coordinate changes
    /// it.
    fn hand_rows(&self, wanted: [(Vec3, Quat); 2], rows: &mut Vec<(f64, Vec<f64>)>) {
        let kinematic = self.body.model.kinematic();
        let now = self.palms_asked();
        for ((palm, (place, turned)), (at, rotation)) in self.palms.iter().zip(now).zip(wanted) {
            let (off, spin) = (at - place, turn(turned, rotation));
            let jacobian = kinematic.jacobian(&self.q, *palm, Vec3::ZERO);
            let jacobian = jacobian.expect("jacobian");
            let off = [off.x, off.y, off.z, spin.x, spin.y, spin.z];
            for (row, off) in off.into_iter().enumerate() {
                let line = (0..self.q.len()).map(|k| jacobian.get(row, k));
                rows.push((off, line.collect()));
            }
        }
    }

    /// Feels its joints and the pelvis's motion, and works out from them where
    /// it is.
    fn feel(&mut self) {
        let real = self.joints.iter().map(|joint| {
            let speed = self.sim.named_joint_velocity(joint).expect("a joint");
            let angle = self.sim.named_joint_position(joint).expect("a joint");
            (angle, speed)
        });
        self.senses.feel_joints(real);
        let pelvis = self.body.model.link_entity(0).expect("pelvis");
        let now = SimTime::from_ticks(self.steps * (1.0e9 / CONTROL_HZ) as u64);
        let felt = self.senses.feel_motion(self.sim.world(), pelvis, now);
        self.estimate.go_on(
            felt.angular_velocity_rad_s,
            felt.linear_acceleration_m_s2,
            1.0 / CONTROL_HZ,
        );
        let kinematic = self.body.model.kinematic();
        let mut q = vec![0.0; BASE];
        q.extend_from_slice(&self.senses.angles);
        let state = kinematic.forward_kinematics(&q).expect("kinematics");
        let base = state.link_transform(pelvis).expect("pelvis");
        let into = base.rotation.inverse();
        let legs = self.stance.feet().map(|(name, _)| {
            let link = kinematic.link_entity_by_name(name).expect(name);
            let at = state.link_transform(link).expect(name);
            Transform3::from_translation_rotation(
                into * (at.translation - base.translation),
                into * at.rotation,
            )
        });
        self.estimate.stand(legs, self.planted);
    }

    /// Whether it lies on the floor.
    pub(crate) fn has_fallen(&self) -> bool {
        self.place(PELVIS_LINK).y < 0.5
    }

    /// How the whole robot moves, as it takes it to.
    fn moving(&self) -> Moving {
        let pose = self.estimate.pelvis();
        let mut q = pose.translation.to_array().to_vec();
        q.extend(tilt_angles(pose.rotation * upright().inverse()));
        q.extend_from_slice(&self.senses.angles);
        let twist = self.estimate.twist();
        let mut qd: Vec<f64> = twist.iter().flat_map(|part| part.to_array()).collect();
        qd.extend_from_slice(&self.senses.speeds);
        Moving { q, qd }
    }

    /// How the pelvis really moves: its place and rotation in the robot's
    /// frame, and its speed in its own.
    fn real_pelvis(&self) -> (Transform3, Vec3) {
        let pose = self.pose(PELVIS_LINK);
        let link = self.body.model.link_entity(0).expect("pelvis");
        let body = self.sim.world().get::<RigidBody>(link).expect("pelvis");
        let into = (self.home.rotation * pose.rotation).inverse();
        let turning = into * body.angular_velocity_rad_s;
        let speed = into * body.linear_velocity_m_s - turning.cross(self.lever);
        (pose, speed)
    }

    /// Gives the legs the torques that keep the balance along the asked motion.
    fn stand(&mut self, before: &[f64]) {
        let now = self.moving();
        let rates = self
            .q
            .iter()
            .zip(before)
            .map(|(q, was)| (q - was) * CONTROL_HZ);
        let mut qd: Vec<f64> = rates.collect();
        let base = base_twist(&self.q, &qd);
        qd[..BASE].copy_from_slice(&base);
        let plan = Moving {
            q: self.q.clone(),
            qd,
        };
        let torque = self.stance.balance(&self.body.model, &now, &plan);
        self.push(&torque);
    }

    /// Gives the legs their part of the torques of all joints.
    fn push(&mut self, torque: &[f64]) {
        for ((joint, effort_nm), kept) in self.joints.iter().zip(torque).zip(&mut self.given) {
            if !LEGS.contains(&joint.as_str()) {
                continue;
            }
            let link = self.body.model.kinematic().link_entity_by_name(joint);
            let mut link = self.sim.world_mut().entity_mut(link.expect("leg"));
            let mut actuation = link.get_mut::<JointActuation>().expect("a motor");
            if let JointActuation::RevoluteEffort {
                effort_nm: given,
                max_effort_nm,
            } = &mut *actuation
            {
                *given = effort_nm.clamp(-*max_effort_nm, *max_effort_nm);
                *kept = *given;
            }
        }
    }

    /// One control step: springs toward the asked angles, with the torque that
    /// holds the robot's own weight and follows the asked speed.
    fn step(&mut self, before: &[f64]) {
        for (k, (dof, _, _)) in self.free.iter().enumerate().skip(BASE + LEGS.len()) {
            let off = self.q[*dof] - self.senses.angles[*dof - BASE];
            self.trim[k] = (self.trim[k] + 0.03 * off).clamp(-TRIM_RAD, TRIM_RAD);
        }
        let weight = gravity_torque(&self.body.model, &self.q).expect("weight");
        let mut asked = self.q.clone();
        for ((dof, _, _), trim) in self.free.iter().zip(&self.trim) {
            asked[*dof] += trim;
        }
        let targets: Vec<UrdfJointPositionTarget<'_>> = (0..self.joints.len())
            .filter(|k| !LEGS.contains(&self.joints[*k].as_str()))
            .map(|k| {
                let speed = (self.q[BASE + k] - before[BASE + k]) * CONTROL_HZ;
                let lead = (weight[BASE + k] + self.damping[k] * speed) / self.stiffness[k];
                UrdfJointPositionTarget {
                    link_name: &self.joints[k],
                    position: asked[BASE + k] + lead,
                }
            })
            .collect();
        if let Some((at, force_n)) = self.shoved(SHOVE_S) {
            assert!(self
                .sim
                .apply_named_link_wrench(CHEST, at, force_n, Vec3::ZERO));
        }
        self.sim
            .step_joint_position_actuation_targets_substeps(&targets, 1)
            .expect("physics step");
        self.steps += 1;
        self.feel();
        self.keep_score();
    }

    /// Where and how it is shoved, or was less than `since_s` after a shove
    /// began, in the room's frame.
    pub(crate) fn shoved(&self, since_s: f64) -> Option<(Vec3, Vec3)> {
        let now = self.steps as f64 / CONTROL_HZ;
        let is_on = |shove: &&Shove| (shove.at_s..shove.at_s + since_s).contains(&now);
        let shove = self.shoves.iter().find(is_on)?;
        let chest = self.sim.named_transform(CHEST).expect(CHEST);
        let at = chest.translation + chest.rotation * Vec3::Z * CHEST_M;
        Some((at, shove.force_n))
    }

    /// Watches for what must not happen.
    fn keep_score(&mut self) {
        if !self.is_walking {
            for (foot, at) in self.soles_now().into_iter().zip(self.stood) {
                self.slipped_m = self.slipped_m.max(foot.distance(at));
            }
        }
        let (real, speed) = self.real_pelvis();
        let taken = self.estimate.pelvis();
        let off = real.translation - taken.translation;
        let lost = &mut self.lost;
        lost.place_m = lost.place_m.max(off.length());
        let tilt = (real.rotation * taken.rotation.inverse()).to_scaled_axis();
        lost.tilt_rad = lost.tilt_rad.max(tilt.x.hypot(tilt.z));
        lost.speed_m_s = lost.speed_m_s.max(speed.distance(self.estimate.twist()[0]));
        let points = self.sim.physics_contact_points().expect("contacts");
        let part = |link: Entity| self.own.iter().position(|part| part.contains(&link));
        if points.iter().any(|point| {
            let [a, b] = [point.entity_a, point.entity_b].map(part);
            a.is_some() && b.is_some() && a != b
        }) {
            self.touched += 1;
        }
    }

    /// Where the feet really are on the floor, in the world.
    fn soles_now(&self) -> [Vec3; 2] {
        self.stance.feet().map(|(name, _)| {
            let real = self.sim.named_transform(name).expect(name).translation;
            Vec3::new(real.x, 0.0, real.z)
        })
    }

    /// Keeps the score from where the robot takes itself to be: what it lost
    /// on a walk is not an error in where it sees something.
    fn start_anew(&mut self) {
        let real = self.sim.named_transform(PELVIS_LINK).expect("pelvis");
        let taken = self.estimate.pelvis();
        let turned = heading(real.rotation) - heading(taken.rotation);
        let rotation = Quat::from_rotation_y(turned);
        let mut place = real.translation - rotation * taken.translation;
        place.y = self.home.translation.y;
        self.home = Transform3::from_translation_rotation(place, rotation);
        self.stood = self.soles_now();
    }

    /// The legs' sense of touch, from now on.
    fn touch(&self) -> Touch {
        let legs = ["left", "right"].map(|side| {
            let joints = self.joints.iter().enumerate();
            let own =
                joints.filter(|(_, name)| LEGS.contains(&name.as_str()) && name.starts_with(side));
            own.map(|(k, _)| BASE + k).collect()
        });
        Touch::new(self.stance.links(), legs, &self.moving())
    }

    /// Walks to stand about a place, `watch`ing every step: the middle between
    /// the soles and the heading to the left. With room for it the arms go down on
    /// the way, and are up again at its end; they swing against the legs'.
    pub(crate) fn walk(&mut self, to: (Vec3, f64), has_room: bool, watch: &mut dyn FnMut(&Self)) {
        let mut plan = self.stance.walk(
            center_of_mass(&self.body.model, &self.q).expect("mass").y - LOWER_M,
            to,
        );
        let mut meant = plan.clone();
        let mut walker = Walker::new(&self.body);
        walker.steadies_s_inv = STEADIES_S_INV;
        let held = self.q.clone();
        let raised = if self.is_hanging { &self.ready } else { &held }.clone();
        let mut touch = self.touch();
        let mut steps = Steps::default();
        self.is_walking = true;
        for tick in 0..(plan.duration_s() * CONTROL_HZ) as usize {
            let now = self.moving();
            let floor = touch.feel(&self.body.model, &now, &self.given);
            let state = self.body.state_at(now.q, now.qd);
            let t = tick as f64 / CONTROL_HZ;
            let in_air = plan.foot_in_air(t);
            steps.feel(t, in_air, floor);
            self.planted = steps.steady(t);
            walker.down = Some(steps.down);
            let in_air = in_air.filter(|foot| !steps.down[*foot]);
            // An ankle alone cannot bring back a body that sways too far.
            if tick % CATCH_EVERY == 0 {
                if in_air.is_none() {
                    meant = plan.clone();
                } else if let Some(better) = meant.catching(&state, t, CATCH_M, APART_M) {
                    plan = better;
                }
            }
            // The arms go down to walk and come up again at the end.
            let mut part = (t.min(plan.duration_s() - t) / LOWERS_S).clamp(0.0, 1.0);
            if !has_room {
                part = 0.0;
            }
            let part = part * part * (3.0 - 2.0 * part);
            for (k, name) in self.joints.iter().enumerate() {
                if !LEGS.contains(&name.as_str()) {
                    let is_over = 2.0 * t > plan.duration_s();
                    let up = if is_over { &raised } else { &held }[BASE + k];
                    walker.posture[k] = up + (hanging_angle(name) - up) * part;
                }
            }
            // Each arm swings with the opposite leg.
            let [left, right] = walker.feet.map(|foot| state.motions[foot].world_transform);
            let ahead = Quat::from_rotation_y(heading(right.rotation)) * Vec3::X;
            let lead = SWING * (left.translation - right.translation).dot(ahead);
            let before = self.q.clone();
            self.q[..BASE].copy_from_slice(&state.q[..BASE]);
            for (k, name) in self.joints.iter().enumerate() {
                if LEGS.contains(&name.as_str()) {
                    self.q[BASE + k] = state.q[BASE + k];
                    continue;
                }
                let swing = match name.as_str() {
                    "left_shoulder_pitch_link" => lead,
                    "right_shoulder_pitch_link" => -lead,
                    _ => 0.0,
                };
                let asked = walker.posture[k] + swing;
                self.q[BASE + k] = asked;
                // The motors of the upper body hold it here, whatever the
                // legs would like it to do.
                self.body.ranges[k].lower = asked - HELD_RAD;
                self.body.ranges[k].upper = asked + HELD_RAD;
            }
            let (torque, trace) = walker.control(&self.body, &state, &plan, t);
            self.off_m = self.off_m.max(trace.off_plan_m);
            self.push(&torque);
            self.step(&before);
            watch(self);
        }
        self.is_walking = false;
        self.is_hanging = false;
        self.planted = [true; 2];
        self.walked_m += to.0.length();
        self.stance.stand_on(self.estimate.feet());
        self.start_anew();
        self.hold_here();
        self.motion = None;
    }

    /// The hands are to be where they are.
    fn hold_here(&mut self) {
        let palms = self.palms_asked();
        for (hand, (at, _)) in self.hands.iter_mut().zip(palms) {
            hand.0 = at;
        }
    }

    /// Tells everything in another frame from now on, given in the old one.
    pub(crate) fn reframe(&mut self, frame: Transform3) {
        let into = frame.rotation.inverse();
        let local = |at: Transform3| {
            Transform3::from_translation_rotation(
                into * (at.translation - frame.translation),
                into * at.rotation,
            )
        };
        let turned = Quat::from_rotation_z(self.q[5])
            * Quat::from_rotation_y(self.q[4])
            * Quat::from_rotation_x(self.q[3]);
        let base = local(Transform3::from_translation_rotation(
            Vec3::new(self.q[0], self.q[1], self.q[2]),
            turned,
        ));
        self.q[..3].copy_from_slice(&base.translation.to_array());
        self.q[3..BASE].copy_from_slice(&tilt_angles(base.rotation));
        self.estimate.reframe(frame);
        let feet = self.stance.feet().map(|(_, at)| local(at));
        self.stance.stand_on(feet);
        self.hold_here();
        self.motion = None;
        self.adrift = Transform3::default();
        self.home = Transform3::from_translation_rotation(
            self.home.translation + self.home.rotation * frame.translation,
            self.home.rotation * frame.rotation,
        );
    }

    /// Follows, slowly, how far the chest is from where the asked posture has
    /// it: the feet give a little, and the arm is to make up for it.
    fn drift(&mut self) {
        let kinematic = self.body.model.kinematic();
        let state = kinematic
            .forward_kinematics(&self.q)
            .expect("forward kinematics");
        let chest = kinematic.link_entity_by_name(CHEST).expect("chest");
        let asked = state.link_transform(chest).expect("chest");
        let real = self.measured(&[CHEST])[0];
        let turned = real.rotation * asked.rotation.inverse();
        let off = real.translation - turned * asked.translation;
        let part = 1.0 / (DRIFTS_S * CONTROL_HZ);
        self.adrift.rotation = self.adrift.rotation.slerp(turned, part);
        self.adrift.translation = self.adrift.translation.lerp(off, part);
    }

    /// Lets the knees do their part when the hand goes low: with the hips alone a
    /// leg would be stretched, and then it cannot keep the balance.
    fn stoop(&mut self, hand_m: f64) {
        let [from, to] = STOOPS_M;
        let part = if self.is_at_work {
            ((from - hand_m) / (from - to)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.free[1].2 = Some(PELVIS_M - STOOP.1 * part);
        for (name, free) in LEGS.iter().zip(&mut self.free[BASE..]) {
            if name.contains("knee") {
                free.2 = Some(KNEE_RAD + STOOP.0 * part);
            }
        }
    }

    /// What moves in a motion, as it is asked to be now.
    fn moved(&self) -> [f64; MOVED] {
        let waist = BASE + LEGS.len();
        let mut moved = [0.0; MOVED];
        for (side, moved) in moved.chunks_exact_mut(PER_HAND).take(2).enumerate() {
            let (at, pitch, aside) = self.hands[side];
            moved[..5].copy_from_slice(&[at.x, at.y, at.z, pitch, aside]);
            for (moved, dof) in moved[5..].iter_mut().zip(&self.fingers[side]) {
                *moved = self.q[*dof];
            }
        }
        for (moved, joint) in moved[2 * PER_HAND..].iter_mut().zip([0, 2]) {
            *moved = self.free[waist + joint].2.unwrap_or(0.0);
        }
        moved
    }

    /// Moves the hands on straight lines and the fingers with them, `watch`ing
    /// every step; one that is not told to go anywhere stays. It returns a little
    /// before the hands come to rest, which they do along with the next motion;
    /// only the fingers are waited for.
    pub(crate) fn go(
        &mut self,
        hands: [Option<Hand>; 2],
        seconds: f64,
        watch: &mut dyn FnMut(&Self),
    ) {
        let mut motion = self.motion.take().unwrap_or(Motion::at(self.moved()));
        let mut aim = motion.to;
        let (mut shifts, mut grips) = (false, false);
        for (side, hand) in hands.iter().enumerate() {
            let Some((reach, grip)) = hand else {
                continue;
            };
            let to = reach.palm(side);
            let ([thumb, bent], [first, second]) = (grip.thumb, grip.fingers);
            let of = side * PER_HAND;
            let was = motion.to;
            aim[of..of + 5].copy_from_slice(&[to.x, to.y, to.z, reach.pitch, reach.turn]);
            let joints = [0.0, thumb, bent, first, second, first, second];
            for (aim, joint) in aim[of + 5..].iter_mut().zip(joints) {
                *aim = mirror(side) * joint;
            }
            shifts |= (of..of + 3).any(|k| (aim[k] - was[k]).abs() >= STILL_M);
            grips |= (of + 5..of + PER_HAND).any(|k| (aim[k] - was[k]).abs() > HELD_RAD);
            self.hands[side] = (to, reach.pitch, reach.turn);
        }
        aim[2 * PER_HAND..].copy_from_slice(&[self.gaze, self.lean]);
        let steps = (seconds * CONTROL_HZ).ceil() as usize;
        let waist = BASE + LEGS.len();
        for _ in 0..motion.aim(aim, steps, grips && !shifts) {
            let before = self.q.clone();
            let now = motion.next();
            self.free[waist].2 = Some(now[2 * PER_HAND]);
            self.free[waist + 2].2 = Some(now[2 * PER_HAND + 1]);
            self.stoop(now[1].min(now[PER_HAND + 1]));
            self.drift();
            let back = self.adrift.rotation.inverse();
            self.solve([RIGHT, LEFT].map(|side| {
                let hand = &now[side * PER_HAND..];
                let at = Vec3::new(hand[0], hand[1], hand[2]) - self.adrift.translation;
                (back * at, back * Reach::rotation(side, hand[3], hand[4]))
            }));
            for (side, fingers) in self.fingers.iter().enumerate() {
                for (dof, angle) in fingers.iter().zip(&now[side * PER_HAND + 5..]) {
                    self.q[*dof] = *angle;
                }
            }
            if self.steps.is_multiple_of(BALANCE_EVERY) {
                self.stand(&before);
            }
            self.step(&before);
            watch(self);
        }
        self.motion = Some(motion);
    }

    /// Where a link really is.
    fn pose(&self, link: &str) -> Transform3 {
        let real = self.sim.named_transform(link).expect(link);
        let into = self.home.rotation.inverse();
        Transform3::from_translation_rotation(
            into * (real.translation - self.home.translation),
            into * real.rotation,
        )
    }

    /// Where a link really is, for the score.
    pub(crate) fn place(&self, link: &str) -> Vec3 {
        self.pose(link).translation
    }

    /// Which way a drawer really goes in, for the score.
    pub(crate) fn ahead(&self, drawer: &str) -> Vec3 {
        self.pose(drawer).rotation * Vec3::X
    }

    /// Where the right palm is.
    pub(crate) fn palm(&self) -> Vec3 {
        self.place(PALMS[RIGHT])
    }

    /// Where links are, by the measured joint angles, an inertial sensor's tilt
    /// and heading, and the feet's places at the start.
    fn measured(&self, names: &[&str]) -> Vec<Transform3> {
        let kinematic = self.body.model.kinematic();
        let angles = &self.senses.angles;
        let pose = self.estimate.pelvis();
        let tilt = tilt_angles(pose.rotation * upright().inverse());
        let mut q = self.stance.pelvis(&self.body.model, tilt, angles).to_vec();
        q.extend_from_slice(angles);
        let state = kinematic.forward_kinematics(&q).expect("kinematics");
        names
            .iter()
            .map(|name| {
                let link = kinematic.link_entity_by_name(name).expect(name);
                let at = state.link_transform(link).expect(name);
                Transform3::from_translation_rotation(at.translation, at.rotation)
            })
            .collect()
    }

    /// The camera in the head, looking down its -z: where the robot takes it to
    /// be, and where it is in the world.
    pub(crate) fn camera(&self) -> [Transform3; 2] {
        let axes = Mat4::from_cols(
            (-Vec3::Y).extend(0.0),
            Vec3::Z.extend(0.0),
            (-Vec3::X).extend(0.0),
            Vec3::ZERO.extend(1.0),
        );
        let real = self.sim.named_transform(CAMERA).expect("camera");
        let real = Transform3::from_translation_rotation(real.translation, real.rotation);
        [self.measured(&[CAMERA])[0], real].map(|mut at| {
            at.rotation *= Quat::from_mat4(&axes);
            at
        })
    }

    /// The robot's own arms and hands, a little thicker than they are.
    pub(crate) fn outline(&self) -> Vec<Limb> {
        let mut limbs = Vec::new();
        for side in ["left", "right"] {
            let parts = [
                "shoulder_yaw_link",
                "elbow_link",
                "wrist_roll_link",
                "wrist_yaw_link",
                "hand_palm_link",
                "hand_thumb_1_link",
                "hand_thumb_2_link",
                "hand_middle_0_link",
                "hand_middle_1_link",
                "hand_index_0_link",
                "hand_index_1_link",
            ]
            .map(|part| format!("{side}_{part}"));
            let at = self.measured(&parts.each_ref().map(String::as_str));
            let mut limb = |from: Vec3, to: Vec3, thick_m: f64| {
                limbs.push(Limb {
                    ends: [from, to],
                    thick_m,
                });
            };
            for k in 0..4 {
                limb(at[k].translation, at[k + 1].translation, 0.07);
            }
            let palm = at[4];
            limb(
                palm.translation,
                palm.translation + palm.rotation * Vec3::X * 0.09,
                0.06,
            );
            let out = if side == "left" { -Vec3::Y } else { Vec3::Y };
            for (first, along) in [(5, out), (7, Vec3::X), (9, Vec3::X)] {
                let [near, far] = [at[first], at[first + 1]];
                let tip = far.translation + far.rotation * along * PAD_M;
                limb(near.translation, far.translation, 0.028);
                limb(far.translation, tip, 0.024);
            }
        }
        limbs
    }
}

pub(crate) fn ev(name: &str, or: f64) -> f64 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(or)
}
