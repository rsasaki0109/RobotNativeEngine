//! The robot: its motors as springs with a torque limit, and its right hand
//! moved along straight lines.

use crate::room::{frame_names, DRAWERS, ROLL};
use crate::sight::{Limb, Seen};
use rne_ai::{UrdfJointPositionTarget, UrdfSceneSim};
use rne_core::SimDuration;
use rne_dynamics::{gravity_torque, ArticulatedModel, DenseMatrix};
use rne_ecs::Entity;
use rne_math::{Mat4, Quat, Transform3, Vec3};
use rne_physics::CollisionGroups;
use rne_robot::{Joint, Robot};
use std::path::Path;
use std::rc::Rc;

/// Control rate, and physics steps per control step.
pub(crate) const CONTROL_HZ: f64 = 250.0;
const PHYSICS_STEPS: usize = 4;

/// The hand's palm; its x points to the fingers, its y out of the palm.
const PALM: &str = "right_hand_palm_link";
/// From the last joint of a finger to its pad.
const PAD_M: f64 = 0.040;
/// How far the asked angles may be shifted against a steady error.
const TRIM_RAD: f64 = 0.02;
/// Joints that move it, waist first, and how freely.
const CHAIN: [(&str, f64); 10] = [
    ("waist_yaw_link", 0.15),
    ("waist_roll_link", 0.01),
    ("torso_link", 0.1),
    ("right_shoulder_pitch_link", 1.0),
    ("right_shoulder_roll_link", 1.0),
    ("right_shoulder_yaw_link", 1.0),
    ("right_elbow_link", 1.0),
    ("right_wrist_roll_link", 1.0),
    ("right_wrist_pitch_link", 1.0),
    ("right_wrist_yaw_link", 1.0),
];
/// The posture they drift to where the hand leaves them free.
const REST: [f64; 10] = [0.0, 0.0, 0.1, 0.1, -0.5, 0.0, 0.6, 0.0, 0.0, 0.0];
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
const READY: (Vec3, f64) = (Vec3::new(0.24, 0.90, 0.22), 0.17);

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
}

impl Reach {
    fn rotation(pitch: f64) -> Quat {
        // From the link's z-up frame to palm down in the y-up world.
        Quat::from_rotation_z(-pitch) * Quat::from_rotation_x(std::f64::consts::PI)
    }
}

/// The robot in its room.
#[allow(missing_debug_implementations)] // It holds a whole simulation.
pub(crate) struct Arm {
    pub(crate) sim: UrdfSceneSim,
    model: ArticulatedModel,
    joints: Vec<String>,
    stiffness: Vec<f64>,
    damping: Vec<f64>,
    range: Vec<(f64, f64)>,
    chain: Vec<usize>,
    fingers: Vec<usize>,
    palm: Entity,
    /// Joint angles asked for, and the hand's place and pitch.
    pub(crate) q: Vec<f64>,
    pub(crate) hand: (Vec3, f64),
    /// Largest distance of the asked hand from the wanted one, in meters.
    pub(crate) missed_m: f64,
    pub(crate) steps: u64,
    /// Control steps at whose end the right arm pressed on the rest of the
    /// robot.
    pub(crate) touched: u64,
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
    } else if link.contains("waist") || link == "torso_link" {
        (1500.0, 60.0)
    } else if link.contains("shoulder") || link.contains("elbow") {
        (500.0, 14.0)
    } else {
        (300.0, 10.0)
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
    /// Loads a room; the arms hang and the knees are a little bent.
    pub(crate) fn load(scene: &Path) -> Self {
        let mut sim = UrdfSceneSim::from_scene_path_with_solver_iterations_and_fixed_delta(
            scene,
            4,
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
        let model = ArticulatedModel::from_robot(sim.world(), robots[0]).expect("the G1");
        let kinematic = model.kinematic();
        let mut joints = Vec::new();
        let (mut stiffness, mut damping, mut range) = (Vec::new(), Vec::new(), Vec::new());
        for joint in kinematic.movable_joint_entities() {
            let child = kinematic.joint_child_link(joint).expect("child");
            let index = kinematic.link_index(child).expect("link");
            let name = kinematic.link_name(index).expect("name").to_string();
            let limits = sim.world().get::<Joint>(joint).expect("joint").limits;
            let (k, d) = gains(&name);
            assert!(sim.configure_named_revolute_position_actuation(
                &name,
                k,
                d,
                limits.max_effort
            ));
            joints.push(name);
            stiffness.push(k);
            damping.push(d);
            range.push((limits.lower, limits.upper));
        }
        let find = |name: &str| joints.iter().position(|joint| joint == name).expect(name);
        let chain: Vec<usize> = CHAIN.iter().map(|(name, _)| find(name)).collect();
        let fingers = FINGERS.iter().map(|name| find(name)).collect();
        let mut q = vec![0.0; joints.len()];
        for (dof, rest) in chain.iter().zip(REST) {
            q[*dof] = rest;
        }
        for (name, angle) in [
            ("left_shoulder_pitch_link", 0.2),
            ("left_shoulder_roll_link", 0.25),
            ("left_elbow_link", 0.9),
        ] {
            q[find(name)] = angle;
        }
        for side in ["left", "right"] {
            q[find(&format!("{side}_hip_pitch_link"))] = -0.2;
            q[find(&format!("{side}_knee_link"))] = 0.42;
            q[find(&format!("{side}_ankle_pitch_link"))] = -0.23;
        }
        let palm = kinematic.link_entity_by_name(PALM).expect("palm");
        for finger in [
            "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1",
        ] {
            let link = format!("right_hand_{finger}_link");
            sim.set_named_collider_friction(&link, 1.0);
        }
        let in_arm = |name: &str| {
            let mut arm = CHAIN[5..].iter().map(|(link, _)| *link).chain(FINGERS);
            name == PALM || arm.any(|link| link == name)
        };
        let links = (0..).map_while(|index| kinematic.link_name(index));
        let (hand, body): (Vec<&str>, Vec<&str>) = links.partition(|name| in_arm(name));
        let own = [hand, body].map(|names| {
            let entities = names.iter();
            entities
                .filter_map(|name| kinematic.link_entity_by_name(name))
                .collect()
        });
        let mut arm = Self {
            sim,
            model,
            joints,
            stiffness,
            damping,
            range,
            chain,
            fingers,
            palm,
            q,
            hand: (Vec3::ZERO, 0.0),
            missed_m: 0.0,
            steps: 0,
            touched: 0,
            seen: None,
            own,
            trim: vec![0.0; CHAIN.len()],
        };
        arm.make_ready();
        arm
    }

    /// Puts the hand where the errand begins, before time starts.
    fn make_ready(&mut self) {
        self.hand = READY;
        for _ in 0..200 {
            self.solve(READY.0, Reach::rotation(READY.1));
        }
        self.missed_m = 0.0;
        let names = self.joints.iter().map(String::as_str);
        let start: Vec<(&str, f64)> = names.zip(self.q.iter().copied()).collect();
        assert!(self.sim.set_joint_positions(&start));
    }

    /// Palm's place and rotation at the asked angles.
    fn palm_asked(&self) -> (Vec3, Quat) {
        let state = self
            .model
            .kinematic()
            .forward_kinematics(&self.q)
            .expect("forward kinematics");
        let pose = state.link_transform(self.palm).expect("palm");
        (pose.translation, pose.rotation)
    }

    /// Moves the asked joints of waist and arm toward a pose of the palm, and
    /// where that leaves them free toward their rest.
    fn solve(&mut self, at: Vec3, rotation: Quat) {
        for _ in 0..3 {
            let (place, turned) = self.palm_asked();
            let off = at - place;
            let mut turn = rotation * turned.inverse();
            if turn.w < 0.0 {
                turn = -turn;
            }
            let spin = Vec3::new(turn.x, turn.y, turn.z) * 2.0;
            let error = [off.x, off.y, off.z, spin.x, spin.y, spin.z];
            let jacobian = self
                .model
                .kinematic()
                .jacobian(&self.q, self.palm, Vec3::ZERO)
                .expect("jacobian");
            let column = |row: usize, k: usize| jacobian.get(row, self.chain[k]);
            let home: Vec<f64> = (0..CHAIN.len())
                .map(|k| 0.02 * (REST[k] - self.q[self.chain[k]]))
                .collect();
            let mut square = DenseMatrix::zeros(6, 6);
            let mut wanted = [0.0; 6];
            for row in 0..6 {
                for other in 0..6 {
                    let sum: f64 = (0..CHAIN.len())
                        .map(|k| column(row, k) * CHAIN[k].1 * column(other, k))
                        .sum();
                    square.set(row, other, sum + if row == other { 1.0e-5 } else { 0.0 });
                }
                let already: f64 = (0..CHAIN.len()).map(|k| column(row, k) * home[k]).sum();
                wanted[row] = error[row] - already;
            }
            let solved = square.solve(&wanted).expect("solvable");
            for k in 0..CHAIN.len() {
                let pull: f64 = (0..6).map(|row| column(row, k) * solved[row]).sum();
                let step = (home[k] + CHAIN[k].1 * pull).clamp(-0.05, 0.05);
                let dof = self.chain[k];
                let (lower, upper) = self.range[dof];
                self.q[dof] = (self.q[dof] + step).clamp(lower + 0.02, upper - 0.02);
            }
        }
        self.missed_m = self.missed_m.max(self.palm_asked().0.distance(at));
    }

    /// One control step: springs toward the asked angles, with the torque that
    /// holds the robot's own weight and follows the asked speed.
    fn step(&mut self, before: &[f64]) {
        for (k, dof) in self.chain.iter().enumerate() {
            let real = self.sim.named_joint_position(&self.joints[*dof]);
            let off = self.q[*dof] - real.expect("a joint");
            self.trim[k] = (self.trim[k] + 0.03 * off).clamp(-TRIM_RAD, TRIM_RAD);
        }
        let weight = gravity_torque(&self.model, &self.q).expect("weight");
        let mut asked = self.q.clone();
        for (dof, trim) in self.chain.iter().zip(&self.trim) {
            asked[*dof] += trim;
        }
        let targets: Vec<UrdfJointPositionTarget<'_>> = (0..self.joints.len())
            .map(|k| {
                let speed = (self.q[k] - before[k]) * CONTROL_HZ;
                let lead = (weight[k] + self.damping[k] * speed) / self.stiffness[k];
                UrdfJointPositionTarget {
                    link_name: &self.joints[k],
                    position: asked[k] + lead,
                }
            })
            .collect();
        self.sim
            .step_joint_position_actuation_targets_substeps(&targets, PHYSICS_STEPS)
            .expect("physics step");
        self.steps += 1;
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

    /// Moves the hand on a straight line and the fingers with it, `watch`ing
    /// every step.
    pub(crate) fn go(
        &mut self,
        reach: Reach,
        grip: Grip,
        seconds: f64,
        watch: &mut dyn FnMut(&Self),
    ) {
        let (from, pitch) = self.hand;
        let to = reach.at - Reach::rotation(reach.pitch) * reach.point;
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
        let steps = (seconds * CONTROL_HZ).ceil() as usize;
        for step in 1..=steps {
            let part = step as f64 / steps as f64;
            let part = part * part * (3.0 - 2.0 * part);
            let before = self.q.clone();
            let now = pitch + (reach.pitch - pitch) * part;
            self.solve(from.lerp(to, part), Reach::rotation(now));
            for (k, dof) in self.fingers.clone().into_iter().enumerate() {
                self.q[dof] = first[k] + (shape[k] - first[k]) * part;
            }
            self.step(&before);
            watch(self);
        }
        self.hand = (to, reach.pitch);
    }

    /// Where a link really is, for the film and the score.
    pub(crate) fn place(&self, link: &str) -> Vec3 {
        self.sim.named_transform(link).expect(link).translation
    }

    /// Where the palm is.
    pub(crate) fn palm(&self) -> Vec3 {
        self.place(PALM)
    }

    /// Where links are, by the measured joint angles.
    fn measured(&self, names: &[&str]) -> Vec<Transform3> {
        let kinematic = self.model.kinematic();
        let angles = self.joints.iter();
        let angles: Vec<f64> = angles
            .map(|joint| self.sim.named_joint_position(joint).expect("a joint"))
            .collect();
        let state = kinematic.forward_kinematics(&angles).expect("kinematics");
        names
            .iter()
            .map(|name| {
                let link = kinematic.link_entity_by_name(name).expect(name);
                let at = state.link_transform(link).expect(name);
                Transform3::from_translation_rotation(at.translation, at.rotation)
            })
            .collect()
    }

    /// The camera in the head, looking down its -z.
    pub(crate) fn camera(&self) -> Transform3 {
        let mut at = self.measured(&["d435_link"])[0];
        let axes = Mat4::from_cols(
            (-Vec3::Y).extend(0.0),
            Vec3::Z.extend(0.0),
            (-Vec3::X).extend(0.0),
            Vec3::ZERO.extend(1.0),
        );
        at.rotation *= Quat::from_mat4(&axes);
        at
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
