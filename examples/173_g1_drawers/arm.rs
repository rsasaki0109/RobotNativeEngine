//! The robot: the arms' and the waist's motors as springs with a torque limit,
//! the legs' giving the torques that keep the balance, and its right hand moved
//! along straight lines.

use crate::estimate::Estimate;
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

/// The hand's palm; its x points to the fingers, its y out of the palm.
const PALM: &str = "right_hand_palm_link";
/// From the last joint of a finger to its pad.
const PAD_M: f64 = 0.040;
/// How far the asked angles may be shifted against a steady error.
const TRIM_RAD: f64 = 0.02;
/// Joints that move it, waist first, and how freely.
const CHAIN: [(&str, f64); 10] = [
    ("waist_yaw_link", 0.05),
    ("waist_roll_link", 0.01),
    ("torso_link", 0.01),
    ("right_shoulder_pitch_link", 1.0),
    ("right_shoulder_roll_link", 1.0),
    ("right_shoulder_yaw_link", 1.0),
    ("right_elbow_link", 1.0),
    ("right_wrist_roll_link", 1.0),
    ("right_wrist_pitch_link", 1.0),
    ("right_wrist_yaw_link", 1.0),
];
/// The posture they drift to where the hand leaves them free.
const REST: [f64; 10] = [0.0, 0.0, 0.0, 0.1, -0.5, 0.0, 0.6, 0.0, 0.0, 0.0];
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
const KNEE_RAD: f64 = 0.8;
/// How far they stay bent wherever the hand has to go: straight ones cannot
/// keep the balance.
const BENT_RAD: f64 = 0.3;
/// How far any joint is asked to turn in a control step.
const STEP_RAD: f64 = 0.01;
/// Where it is shoved: the link, and how high over its origin.
const CHEST: &str = "torso_link";
const CHEST_M: f64 = 0.15;
const PELVIS_LINK: &str = "pelvis";
/// How far an arm swings for a step, in radians per meter.
const SWING: f64 = 1.2;
/// How long the arms take to go down or up.
const LOWERS_S: f64 = 1.2;
/// How often a foot in the air is sent elsewhere to catch the body, by how
/// much at least, and how far it stays from the other.
const CATCH_EVERY: usize = 25;
const CATCH_M: f64 = 0.01;
const APART_M: f64 = 0.16;
/// How near to its asked angle a motor of the upper body holds its joint.
const HELD_RAD: f64 = 0.003;
/// How much further from the body than in example 167's walk: the hands are
/// wide.
const WIDE: f64 = 2.2;
const CAMERA: &str = "d435_link";
/// Joints of the fingers: thumb, middle and index.
const FINGERS: [&str; 7] = [
    "right_hand_thumb_0_link",
    "right_hand_thumb_1_link",
    "right_hand_thumb_2_link",
    "right_hand_middle_0_link",
    "right_hand_middle_1_link",
    "right_hand_index_0_link",
    "right_hand_index_1_link",
];

/// Place and pitch of the palm at the start.
const READY: (Vec3, f64) = (Vec3::new(0.24, TABLE_M + 0.22, 0.22), 0.17);

/// Shape of the hand: the thumb's two bends and the fingers' two.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Grip {
    pub(crate) thumb: [f64; 2],
    pub(crate) fingers: [f64; 2],
}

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

/// Where the hand should be: a point of it, given in the palm's frame, at a
/// place, the palm down and the fingers pitched below level.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Reach {
    pub(crate) point: Vec3,
    pub(crate) at: Vec3,
    pub(crate) pitch: f64,
    /// How far the fingers point to the right of straight ahead, in radians.
    pub(crate) turn: f64,
}

impl Reach {
    fn rotation(pitch: f64, turn: f64) -> Quat {
        // From the link's z-up frame to palm down in the y-up world.
        Quat::from_rotation_y(-turn)
            * Quat::from_rotation_z(-pitch)
            * Quat::from_rotation_x(std::f64::consts::PI)
    }
}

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
    fingers: Vec<usize>,
    palm: Entity,
    /// The pelvis's place and the joint angles asked for, and the hand's
    /// place and pitch.
    pub(crate) q: Vec<f64>,
    pub(crate) hand: (Vec3, f64, f64),
    /// Where the waist turns the head to, as far as the hand lets it, in
    /// radians to the left; reached by the end of the next motion.
    pub(crate) gaze: f64,
    /// The same for how far the waist leans it forward.
    pub(crate) lean: f64,
    /// Largest distance of the asked hand from the wanted one, in meters.
    pub(crate) missed_m: f64,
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
    /// Control steps at whose end the right arm pressed on the rest of the
    /// robot.
    pub(crate) touched: u64,
    /// How far a foot got from where it stood at first, in meters.
    pub(crate) slipped_m: f64,
    /// The robot's last look, for the film.
    pub(crate) seen: Option<Rc<Seen>>,
    /// Links of the right arm and hand, and all others of the robot.
    own: [Vec<Entity>; 2],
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
/// pass through each other: the unit, the roll, the robot and its right arm
/// get their own. The arm's first links overlap both of its neighbors.
fn keep_apart(sim: &mut UrdfSceneSim) {
    const BODY: u32 = 1;
    const UNIT: u32 = 1 << 1;
    const LOOSE: u32 = 1 << 2;
    const ARM: u32 = 1 << 3;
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
    for name in ["right_shoulder_pitch_link", "right_shoulder_roll_link"] {
        group(name, BODY, BODY | ARM);
    }
    for (name, _) in &CHAIN[5..] {
        group(name, ARM, ARM);
    }
    for name in FINGERS.iter().chain(&[PALM]) {
        group(name, ARM, ARM);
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
        for drawer in DRAWERS {
            // Every imported joint has a motor that holds it still.
            assert!(sim.configure_named_position_motor(drawer, 0.0, 0.0, 1.0e-9));
        }
        let mut robots: Vec<Entity> = sim
            .world()
            .iter_entities()
            .filter_map(|entity| entity.get::<Robot>().map(|_| entity.id()))
            .collect();
        robots.sort();
        let mut body = Body::read(&mut sim, robots[0]);
        let kinematic = body.model.kinematic();
        let mut joints = Vec::new();
        let mut rotors = Vec::new();
        let mut torque_nm = Vec::new();
        let (mut stiffness, mut damping, mut range) = (Vec::new(), Vec::new(), Vec::new());
        for joint in kinematic.movable_joint_entities() {
            let child = kinematic.joint_child_link(joint).expect("child");
            let index = kinematic.link_index(child).expect("link");
            let name = kinematic.link_name(index).expect("name").to_string();
            let limits = sim.world().get::<Joint>(joint).expect("joint").limits;
            rotors.push(rotor_kg_m2(&name) * crate::room::envf("ARMA", 1.0));
            sim.world_mut()
                .entity_mut(child)
                .insert(RevoluteJointArmature {
                    inertia_kg_m2: *rotors.last().unwrap(),
                });
            let (k, d) = gains(&name);
            torque_nm.push(if name.contains("_hand_") {
                100.0
            } else {
                limits.max_effort
            });
            let bent = if name.contains("knee") { BENT_RAD } else { f64::MIN };
            range.push((limits.lower.max(bent), limits.upper));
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
        for (k, rotor) in rotors.iter().enumerate() {
            let set = body.model.set_joint_armature(BASE + k, *rotor);
            set.expect("a joint");
        }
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
        let chain = CHAIN.iter().zip(REST);
        free.extend(chain.map(|((name, ease), rest)| (find(name), *ease, Some(rest))));
        let fingers = FINGERS.iter().map(|name| find(name)).collect();
        let mut q = vec![0.0; BASE + joints.len()];
        for (dof, _, rest) in &free {
            q[*dof] = rest.unwrap_or(0.0);
        }
        for (name, angle) in [
            ("left_shoulder_pitch_link", 0.6),
            ("left_shoulder_roll_link", 0.25),
            ("left_elbow_link", 0.9),
        ] {
            q[find(name)] = angle;
        }
        for side in ["left", "right"] {
            q[find(&format!("{side}_hip_pitch_link"))] = -0.35;
            q[find(&format!("{side}_knee_link"))] = 0.7;
            q[find(&format!("{side}_ankle_pitch_link"))] = -0.35;
        }
        let palm = kinematic.link_entity_by_name(PALM).expect("palm");
        for finger in [
            "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1",
        ] {
            let link = format!("right_hand_{finger}_link");
            sim.set_named_collider_friction(&link, 1.0);
        }
        for foot in ["left_ankle_roll_link", "right_ankle_roll_link"] {
            assert!(sim.set_named_collider_friction(foot, 1.0));
        }
        let in_arm = |name: &str| {
            let mut arm = CHAIN[5..].iter().map(|(link, _)| *link).chain(FINGERS);
            name == PALM || arm.any(|link| link == name)
        };
        let links = (0..).map_while(|index| kinematic.link_name(index));
        let (hand, rest): (Vec<&str>, Vec<&str>) = links.partition(|name| in_arm(name));
        let own = [hand, rest].map(|names| {
            let entities = names.iter();
            entities
                .filter_map(|name| kinematic.link_entity_by_name(name))
                .collect()
        });
        let trim = vec![0.0; free.len()];
        let torque_count = joints.len();
        let inertia = body.model.link_inertia(0).expect("pelvis");
        let lever = inertia.center_of_mass_m;
        let stance = Stance::new(&body.model, torque_nm.clone());
        body.torque_limit_nm = torque_nm;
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
            palm,
            q,
            hand: (Vec3::ZERO, 0.0, 0.0),
            gaze: 0.0,
            lean: 0.0,
            missed_m: 0.0,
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

    /// Puts the hand where the errand begins, before time starts.
    fn make_ready(&mut self) {
        self.hand = (READY.0, READY.1, 0.0);
        for _ in 0..3000 {
            self.solve(READY.0, Reach::rotation(READY.1, 0.0));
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

    /// Palm's place and rotation at the asked angles.
    fn palm_asked(&self) -> (Vec3, Quat) {
        let state = self
            .body
            .model
            .kinematic()
            .forward_kinematics(&self.q)
            .expect("forward kinematics");
        let pose = state.link_transform(self.palm).expect("palm");
        (pose.translation, pose.rotation)
    }

    /// Moves the asked posture toward a pose of the palm, the feet staying
    /// where they are and the center of mass over them, and where that leaves
    /// it free toward its rest.
    fn solve(&mut self, at: Vec3, rotation: Quat) {
        let count = self.free.len();
        let mut rows = self.stance.rows(&self.body.model, &self.q);
        let (place, turned) = self.palm_asked();
        let (off, spin) = (at - place, turn(turned, rotation));
        let kinematic = self.body.model.kinematic();
        let jacobian = kinematic
            .jacobian(&self.q, self.palm, Vec3::ZERO)
            .expect("jacobian");
        for (row, off) in [off.x, off.y, off.z, spin.x, spin.y, spin.z]
            .into_iter()
            .enumerate()
        {
            let line = (0..self.q.len()).map(|k| jacobian.get(row, k));
            rows.push((off, line.collect()));
        }
        let mut home: Vec<f64> = self
            .free
            .iter()
            .map(|(dof, _, rest)| rest.map_or(0.0, |rest| 0.03 * (rest - self.q[*dof])))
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
                range.map_or((f64::MIN, f64::MAX), |(low, high)| (low + 0.02, high - 0.02))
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
            let most = steps.iter().fold(STEP_RAD, |most, step| most.max(step.abs()));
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
        self.missed_m = self.missed_m.max(self.palm_asked().0.distance(at));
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
        let now = self.steps as f64 / CONTROL_HZ;
        for shove in self.shoves {
            if (shove.at_s..shove.at_s + SHOVE_S).contains(&now) {
                let chest = self.sim.named_transform(CHEST).expect(CHEST);
                let at = chest.translation + chest.rotation * Vec3::Z * CHEST_M;
                assert!(self
                    .sim
                    .apply_named_link_wrench(CHEST, at, shove.force_n, Vec3::ZERO));
            }
        }
        self.sim
            .step_joint_position_actuation_targets_substeps(&targets, 1)
            .expect("physics step");
        self.steps += 1;
        self.feel();
        self.keep_score();
        if std::env::var("LOGW").is_ok() && !self.is_walking && self.steps % 50 == 0 {
            let (real, _) = self.real_pelvis();
            let soles = self.soles_now();
            let mid = (soles[0] + soles[1]) * 0.5;
            let mass = rne_dynamics::center_of_mass(&self.body.model, &self.moving().q).unwrap();
            let up = real.rotation * upright().inverse() * Vec3::Y;
            let most = LEGS.iter().map(|n| { let k = self.joints.iter().position(|j| j == n).unwrap(); (self.given[k].abs() as i32, self.senses.angles[k]) }).collect::<Vec<_>>();
            eprintln!("S {:.2} up [{:.3} {:.3}] mass-mid [{:.0} {:.0}] soles y {:.0} {:.0} hand {:.0?} legs {:.2?}", self.steps as f64 / CONTROL_HZ, up.x, up.z, (mass.x - mid.x) * 1e3, (mass.z - mid.z) * 1e3, soles[0].y * 1e3, soles[1].y * 1e3, (self.palm() * 1e3).to_array(), most);
        }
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
        let [arm, body] = &self.own;
        let own = |a: Entity, b: Entity| arm.contains(&a) && body.contains(&b);
        if points
            .iter()
            .any(|p| own(p.entity_a, p.entity_b) || own(p.entity_b, p.entity_a))
        {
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

    fn dbg_floor(&self, felt: [f64; 2]) {
        if std::env::var("LOG").is_err() { return; }
        let pts = self.sim.physics_contact_points().unwrap();
        let real = self.stance.links().map(|e| pts.iter().filter(|p| p.entity_a == e || p.entity_b == e).map(|p| p.normal_force_n).sum::<f64>());
        let ys = self.stance.feet().map(|(n, _)| { let a = self.pose(n); ((a.translation + a.rotation * crate::stance::SOLE).y * 1e3).round() });
        let es = self.estimate.feet().map(|a| ((a.translation + a.rotation * crate::stance::SOLE).y * 1e3).round());
        eprintln!("SOLES real {ys:?} est {es:?}");
        eprintln!("FLOOR {:.3} {:?} real {:.0} {:.0} felt {:.0} {:.0}", self.steps as f64 / CONTROL_HZ, self.planted.map(u8::from), real[0], real[1], felt[0], felt[1]);
    }

    /// The legs' sense of touch, from now on.
    fn touch(&self) -> Touch {
        let legs = ["left", "right"].map(|side| {
            let joints = self.joints.iter().enumerate();
            let own = joints.filter(|(_, name)| {
                LEGS.contains(&name.as_str()) && name.starts_with(side)
            });
            own.map(|(k, _)| BASE + k).collect()
        });
        Touch::new(self.stance.links(), legs, &self.moving())
    }

    /// Walks to stand about a place, `watch`ing every step: the middle between
    /// the soles and the heading to the left. With room for it the arms go down on
    /// the way, and are up again at its end; they swing against the legs'.
    pub(crate) fn walk(&mut self, to: (Vec3, f64), has_room: bool, watch: &mut dyn FnMut(&Self)) {
        let mut plan = self.stance.walk(
            center_of_mass(&self.body.model, &self.q).expect("mass").y,
            to,
        );
        let mut meant = plan.clone();
        let mut walker = Walker::new(&self.body);
        let held = self.q.clone();
        let mut touch = self.touch();
        let mut steps = Steps::default();
        self.is_walking = true;
        for tick in 0..(plan.duration_s() * CONTROL_HZ) as usize {
            let now = self.moving();
            let floor = touch.feel(&self.body.model, &now, &self.given);
            self.dbg_floor(floor);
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
                if CHAIN.iter().any(|(chain, _)| chain == name) || name.starts_with("left") {
                    let held = held[BASE + k];
                    let wide = if name.contains("shoulder_roll") {
                        WIDE
                    } else {
                        1.0
                    };
                    walker.posture[k] = held + (wide * stand_angle(name) - held) * part;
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
            let win = crate::room::envf("AT", 1e9);
            if self.steps as f64 / CONTROL_HZ > win && (self.steps as f64 / CONTROL_HZ) < win + 0.08 {
                let side = crate::room::envf("SIDE", 0.0) as usize;
                let (name, _) = self.stance.feet()[side];
                let e = self.stance.links()[side];
                let at = self.sim.named_transform(name).unwrap();
                let into = at.rotation.inverse();
                let pts: Vec<String> = self.sim.physics_contact_points().unwrap().iter().filter(|p| p.entity_a == e || p.entity_b == e).map(|p| {
                    let l = (into * (p.point_world_m - at.translation)) * 1e3;
                    let n = p.normal_a_to_b * if p.entity_b == e { 1.0 } else { -1.0 };
                    format!("[{:.0} {:.0} {:.0}] n({:.2} {:.2} {:.2}) {:.0}N", l.x, l.y, l.z, n.x, n.y, n.z, p.normal_force_n)
                }).collect();
                let tq: Vec<String> = self.joints.iter().enumerate().filter(|(_, n)| LEGS.contains(&n.as_str()) && n.starts_with(["left", "right"][side])).map(|(k, n)| format!("{}{:.0}({:.1})", &n[n.find('_').unwrap() + 1..n.len() - 5], torque[k], self.senses.speeds[k])).collect();
                eprintln!("P {:.3} {:?} | {}", self.steps as f64 / CONTROL_HZ, pts, tq.join(" "));
            }
            if std::env::var("LOG").is_ok() && tick % 10 == 0 {
                let pts = self.sim.physics_contact_points().unwrap();
                let n = self.stance.feet().map(|(n, _)| {
                    let e = self.body.model.kinematic().link_entity_by_name(n).unwrap();
                    let f: f64 = pts.iter().filter(|p| p.entity_a == e || p.entity_b == e).map(|p| p.normal_force_n).sum();
                    let at = self.pose(n);
                    let tl = tilt_angles(at.rotation * upright().inverse());
                    let mm = |v: f64| (v * 1e3).round() as i64;
                    let sole = at.translation + at.rotation * crate::stance::SOLE;
                    (f.round() as i64, [mm(sole.x), mm(sole.y), mm(sole.z)], [mm(tl[0]), mm(tl[2])])
                });
                let (real, speed) = self.real_pelvis();
                let e = self.estimate.pelvis();
                let tw = (real.rotation * e.rotation.inverse()).to_scaled_axis() * 1e3;
                let dv = (speed - self.estimate.twist()[0]) * 1e3;
                eprintln!("W {t:.2} air {in_air:?} down {:?} off {:.0}mm L {:?} R {:?} err tilt {:.0} {:.0} v {:.0} {:.0} felt {:.0?} y {:.0}", steps.down.map(u8::from), trace.off_plan_m * 1e3, n[0], n[1], tw.x, tw.z, dv.x, dv.y, floor, (real.translation.y - e.translation.y) * 1e3);
            }
            self.push(&torque);
            self.step(&before);
            watch(self);
        }
        self.is_walking = false;
        self.planted = [true; 2];
        self.walked_m += to.0.length();
        self.stance.stand_on(self.estimate.feet());
        self.start_anew();
        self.hand.0 = self.palm_asked().0;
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
        self.hand.0 = self.palm_asked().0;
        self.home = Transform3::from_translation_rotation(
            self.home.translation + self.home.rotation * frame.translation,
            self.home.rotation * frame.rotation,
        );
    }

    /// Moves the hand on a straight line and the fingers with it, `watch`ing
    /// every step.
    pub(crate) fn go(
        &mut self,
        reach: Reach,
        grip: Grip,
        seconds: f64,
        watch: &mut dyn FnMut(&Self),
    ) {
        let (from, pitch, aside) = self.hand;
        let to = reach.at - Reach::rotation(reach.pitch, reach.turn) * reach.point;
        let first: Vec<f64> = self.fingers.iter().map(|dof| self.q[*dof]).collect();
        let shape = [
            0.0,
            grip.thumb[0],
            grip.thumb[1],
            grip.fingers[0],
            grip.fingers[1],
            grip.fingers[0],
            grip.fingers[1],
        ];
        let waist = BASE + LEGS.len();
        let gaze = self.free[waist].2.unwrap_or(0.0);
        let lean = self.free[waist + 2].2.unwrap_or(0.0);
        let steps = (seconds * CONTROL_HZ).ceil() as usize;
        for step in 1..=steps {
            let part = step as f64 / steps as f64;
            let part = part * part * (3.0 - 2.0 * part);
            let before = self.q.clone();
            self.free[waist].2 = Some(gaze + (self.gaze - gaze) * part);
            self.free[waist + 2].2 = Some(lean + (self.lean - lean) * part);
            let now = Reach::rotation(
                pitch + (reach.pitch - pitch) * part,
                aside + (reach.turn - aside) * part,
            );
            self.solve(from.lerp(to, part), now);
            for (k, dof) in self.fingers.clone().into_iter().enumerate() {
                self.q[dof] = first[k] + (shape[k] - first[k]) * part;
            }
            if self.steps.is_multiple_of(BALANCE_EVERY) {
                self.stand(&before);
            }
            self.step(&before);
            watch(self);
        }
        self.hand = (to, reach.pitch, reach.turn);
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

    /// Where the palm is.
    pub(crate) fn palm(&self) -> Vec3 {
        self.place(PALM)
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
