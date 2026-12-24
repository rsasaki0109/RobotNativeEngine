//! The mobile manipulator as one Rapier multibody: a differential-drive base on two motored
//! wheels and two frictionless casters, a five-joint arm on a turret, and a parallel gripper.
//!
//! Every joint is driven by a motor through the physics: the wheels by velocity motors limited
//! in torque, the arm joints by position motors whose setpoints move at a limited speed, and
//! the fingers by force-limited motors. What they squeeze is held by the friction of their pads,
//! which [`crate::pads`] models.

use crate::arm::{FORE_M, LIMITS, SHOULDER_UP_M, STOW, TURRET_AT, UPPER_M, WRIST_M};
use crate::physics::{cuboid, groups, upright_cylinder, Physics, ROBOT};
use rapier3d::prelude::*;

/// Wheel radius and the distance between the wheels' contact lines.
pub const WHEEL_R: f32 = 0.08;
pub const TRACK_M: f32 = 0.44;
/// The chassis centre's height above the floor when standing.
pub const BASE_Z: f32 = 0.13;
/// The radius of a circle around the base, arm stowed, for planning.
pub const FOOTPRINT_R: f32 = 0.33;
/// Half the base's length and its width over the wheels.
pub const HALF_SIZE: [f32; 2] = [0.245, 0.241];
/// The 2D LiDAR's position in the chassis frame.
pub const LIDAR_AT: [f32; 3] = [-0.12, 0.0, 0.17];
/// The depth camera's position in the chassis frame and its downward tilt.
pub const CAMERA_AT: [f32; 3] = [0.2, 0.0, 0.16];
pub const CAMERA_TILT: f32 = 0.25;

/// Wheel motor torque limit, N m, and the most wheel speed asked for, rad/s.
const WHEEL_TORQUE: f32 = 12.0;
const WHEEL_MAX_RAD_S: f32 = 14.0;
/// Fastest an arm setpoint moves, rad/s.
pub const ARM_RATE: f32 = 1.2;
/// Arm position motors (turret, shoulder, elbow, wrist pitch, wrist roll): stiffness (the
/// motors are acceleration-based, so per unit of the joint's inertia; critically damped) and
/// torque limits, N m.
const ARM_STIFFNESS: [f32; 5] = [2400.0, 3600.0, 2800.0, 2000.0, 1200.0];
const ARM_TORQUE: [f32; 5] = [40.0, 80.0, 50.0, 20.0, 8.0];
/// Each finger's open position (inner face from the centre line is this minus its half
/// thickness), its closing speed and the force it squeezes with.
const FINGER_OPEN_M: f32 = 0.05;
const FINGER_MIN_M: f32 = 0.008;
const FINGER_HALF_T: f32 = 0.006;
/// The gap between the open fingers.
pub const MAX_GAP_M: f32 = 2.0 * (FINGER_OPEN_M - FINGER_HALF_T);
const FINGER_SPEED: f32 = 0.06;
const FINGER_FORCE: f32 = 40.0;
/// Newtons per m/s of finger speed error (the motor is force-based: its force is physical).
const FINGER_GAIN: f32 = 400.0;
/// The fingers are geared together, as in a real parallel gripper: each corrects a difference
/// between their openings at this rate, 1/s. Left to themselves, two equal forces hold an
/// object just as well anywhere between them, and it drifts until a finger is at its stop.
const FINGER_GEARING: f32 = 20.0;

const BODY: u32 = 0xe8eaed;
const TRIM: u32 = 0x2b2f36;
const ACCENT: u32 = 0xf08a24;
const TIRE: u32 = 0x1b1d20;

/// The robot's bodies, joints and motor setpoints.
pub struct Robot {
    pub chassis: RigidBodyHandle,
    pub wheels: [RigidBodyHandle; 2],
    /// Turret, upper arm, forearm, wrist, hand.
    pub links: [RigidBodyHandle; 5],
    pub fingers: [RigidBodyHandle; 2],
    wheel_joints: [MultibodyJointHandle; 2],
    arm_joints: [MultibodyJointHandle; 5],
    finger_joints: [MultibodyJointHandle; 2],
    /// Joint axes in their parent's frame, for reading angles back.
    arm_axes: [Vector<Real>; 5],
    /// Arm setpoints now and where they are going, radians.
    setpoint: [f32; 5],
    goal: [f32; 5],
    gripper_closed: bool,
}

impl Robot {
    /// Builds the robot standing at (x, y) facing `yaw`.
    pub fn build(physics: &mut Physics, x: f32, y: f32, yaw: f32) -> Self {
        let g = groups(ROBOT);
        let at = Isometry::new(vector![x, y, BASE_Z], vector![0.0, 0.0, yaw]);
        let chassis = physics.add(
            "robot base",
            RigidBodyBuilder::dynamic().position(at).build(),
            vec![
                (cuboid([0.24, 0.19, 0.05], [0.0, 0.0, 0.0]).mass(16.0), BODY),
                (
                    cuboid([0.245, 0.195, 0.008], [0.0, 0.0, 0.05]).mass(0.2),
                    TRIM,
                ),
                (
                    ColliderBuilder::ball(0.04)
                        .translation(vector![0.18, 0.0, -0.09])
                        .mass(0.2)
                        .friction(0.0)
                        .friction_combine_rule(CoefficientCombineRule::Min),
                    TRIM,
                ),
                (
                    ColliderBuilder::ball(0.04)
                        .translation(vector![-0.18, 0.0, -0.09])
                        .mass(0.2)
                        .friction(0.0)
                        .friction_combine_rule(CoefficientCombineRule::Min),
                    TRIM,
                ),
                (
                    cuboid([0.02, 0.02, 0.05], [LIDAR_AT[0], 0.0, 0.1]).mass(0.1),
                    TRIM,
                ),
                (upright_cylinder(0.045, 0.025, LIDAR_AT).mass(0.3), TRIM),
                (cuboid([0.02, 0.06, 0.02], CAMERA_AT).mass(0.1), TRIM),
            ]
            .into_iter()
            .map(|(c, rgb)| (c.collision_groups(g), rgb))
            .collect(),
        );

        let wheel = |physics: &mut Physics, side: f32, name: &str| {
            let pos = at * Isometry::translation(0.0, side * TRACK_M / 2.0, WHEEL_R - BASE_Z);
            physics.add(
                name,
                RigidBodyBuilder::dynamic().position(pos).build(),
                vec![
                    (
                        ColliderBuilder::cylinder(0.02, WHEEL_R)
                            .mass(1.0)
                            .friction(1.2)
                            .collision_groups(g),
                        TIRE,
                    ),
                    (
                        ColliderBuilder::cylinder(0.021, 0.04)
                            .mass(0.01)
                            .collision_groups(g)
                            .sensor(true),
                        ACCENT,
                    ),
                ],
            )
        };
        let wheel_l = wheel(physics, 1.0, "robot wheel left");
        let wheel_r = wheel(physics, -1.0, "robot wheel right");

        // The arm, in its zero pose: every link pointing forward along the chassis x axis.
        let shoulder = TURRET_AT[2] + SHOULDER_UP_M;
        let link_at = |dx: f32, dz: f32| at * Isometry::translation(dx, 0.0, dz);
        let turret = physics.add(
            "robot turret",
            RigidBodyBuilder::dynamic()
                .position(link_at(TURRET_AT[0], TURRET_AT[2]))
                .build(),
            vec![
                (
                    upright_cylinder(0.07, 0.02, [0.0, 0.0, 0.02])
                        .mass(0.6)
                        .collision_groups(g),
                    TRIM,
                ),
                (
                    cuboid([0.045, 0.045, 0.15], [0.0, 0.0, 0.17])
                        .mass(0.8)
                        .collision_groups(g),
                    BODY,
                ),
            ],
        );
        let x0 = TURRET_AT[0];
        let upper = physics.add(
            "robot upper arm",
            RigidBodyBuilder::dynamic()
                .position(link_at(x0, shoulder))
                .build(),
            vec![
                (
                    cuboid([UPPER_M / 2.0, 0.035, 0.035], [UPPER_M / 2.0, 0.0, 0.0])
                        .mass(1.0)
                        .collision_groups(g),
                    BODY,
                ),
                (
                    ColliderBuilder::cylinder(0.045, 0.045)
                        .mass(0.1)
                        .collision_groups(g)
                        .sensor(true),
                    ACCENT,
                ),
            ],
        );
        let fore = physics.add(
            "robot forearm",
            RigidBodyBuilder::dynamic()
                .position(link_at(x0 + UPPER_M, shoulder))
                .build(),
            vec![
                (
                    cuboid([FORE_M / 2.0, 0.028, 0.028], [FORE_M / 2.0, 0.0, 0.0])
                        .mass(0.6)
                        .collision_groups(g),
                    BODY,
                ),
                (
                    ColliderBuilder::cylinder(0.04, 0.04)
                        .mass(0.05)
                        .collision_groups(g)
                        .sensor(true),
                    ACCENT,
                ),
            ],
        );
        let wrist = physics.add(
            "robot wrist",
            RigidBodyBuilder::dynamic()
                .position(link_at(x0 + UPPER_M + FORE_M, shoulder))
                .build(),
            vec![(
                cuboid([WRIST_M / 2.0, 0.03, 0.03], [WRIST_M / 2.0, 0.0, 0.0])
                    .mass(0.15)
                    .collision_groups(g),
                TRIM,
            )],
        );
        let hand_x = x0 + UPPER_M + FORE_M + WRIST_M;
        let hand = physics.add(
            "robot hand",
            RigidBodyBuilder::dynamic()
                .position(link_at(hand_x, shoulder))
                .build(),
            vec![(
                cuboid([0.03, 0.06, 0.022], [0.03, 0.0, 0.0])
                    .mass(0.25)
                    .collision_groups(g),
                TRIM,
            )],
        );
        // The fingers start open; the finger's local origin is on the hand's centre plane.
        let finger_len = 0.06;
        let finger = |physics: &mut Physics, side: f32, name: &str| {
            physics.add(
                name,
                RigidBodyBuilder::dynamic()
                    .position(
                        at * Isometry::translation(hand_x + 0.06, side * FINGER_OPEN_M, shoulder),
                    )
                    .build(),
                vec![(
                    cuboid(
                        [finger_len / 2.0, FINGER_HALF_T, 0.02],
                        [finger_len / 2.0, 0.0, 0.0],
                    )
                    .mass(0.05)
                    // Their pads' friction is modelled in `crate::pads`.
                    .friction(0.0)
                    .friction_combine_rule(CoefficientCombineRule::Min)
                    .collision_groups(g),
                    ACCENT,
                )],
            )
        };
        let finger_l = finger(physics, 1.0, "robot finger left");
        let finger_r = finger(physics, -1.0, "robot finger right");

        let mb = &mut physics.multibody_joints;
        let mut join = |parent, child, joint: GenericJoint| {
            mb.insert(parent, child, joint, true).expect("tree")
        };
        let wheel_joint = |side: f32| {
            RevoluteJointBuilder::new(Vector::y_axis())
                .local_anchor1(point![0.0, side * TRACK_M / 2.0, WHEEL_R - BASE_Z])
                .motor_velocity(0.0, 40.0)
                .motor_max_force(WHEEL_TORQUE)
                .contacts_enabled(false)
                .build()
                .into()
        };
        let wheel_joints = [
            join(chassis, wheel_l, wheel_joint(1.0)),
            join(chassis, wheel_r, wheel_joint(-1.0)),
        ];
        let arm_axes = [
            Vector::z(),
            Vector::y(),
            Vector::y(),
            Vector::y(),
            Vector::x(),
        ];
        let anchors = [
            point![TURRET_AT[0], TURRET_AT[1], TURRET_AT[2]],
            point![0.0, 0.0, SHOULDER_UP_M],
            point![UPPER_M, 0.0, 0.0],
            point![FORE_M, 0.0, 0.0],
            point![WRIST_M, 0.0, 0.0],
        ];
        let parents = [chassis, turret, upper, fore, wrist];
        let children = [turret, upper, fore, wrist, hand];
        let mut arm_joints = Vec::new();
        for i in 0..5 {
            let joint: GenericJoint =
                RevoluteJointBuilder::new(UnitVector::new_normalize(arm_axes[i]))
                    .local_anchor1(anchors[i])
                    .limits(LIMITS[i])
                    .motor_position(STOW[i], ARM_STIFFNESS[i], 2.0 * ARM_STIFFNESS[i].sqrt())
                    .motor_max_force(ARM_TORQUE[i])
                    .contacts_enabled(false)
                    .build()
                    .into();
            arm_joints.push(join(parents[i], children[i], joint));
        }
        let finger_joint = |side: f32| -> GenericJoint {
            PrismaticJointBuilder::new(UnitVector::new_normalize(vector![0.0, side, 0.0]))
                .local_anchor1(point![0.06, 0.0, 0.0])
                .limits([FINGER_MIN_M, FINGER_OPEN_M])
                .motor_model(MotorModel::ForceBased)
                .motor_velocity(FINGER_SPEED, FINGER_GAIN)
                .motor_max_force(FINGER_FORCE)
                .contacts_enabled(false)
                .build()
                .into()
        };
        let finger_joints = [
            join(hand, finger_l, finger_joint(1.0)),
            join(hand, finger_r, finger_joint(-1.0)),
        ];

        let mut robot = Self {
            chassis,
            wheels: [wheel_l, wheel_r],
            links: [turret, upper, fore, wrist, hand],
            fingers: [finger_l, finger_r],
            wheel_joints,
            arm_joints: arm_joints.try_into().expect("five"),
            finger_joints,
            arm_axes,
            setpoint: [0.0; 5],
            goal: STOW,
            gripper_closed: false,
        };
        robot.snap_arm(physics, STOW);
        robot
    }

    /// Puts the arm at `q` and opens the fingers at once (only while building: the joints start
    /// at zero, every link pointing forward).
    fn snap_arm(&mut self, physics: &mut Physics, q: [f32; 5]) {
        self.setpoint = q;
        self.goal = q;
        let moves = self
            .arm_joints
            .iter()
            .zip(q)
            .chain(self.finger_joints.iter().map(|j| (j, FINGER_OPEN_M)));
        for (joint, value) in moves {
            if let Some((mb, link)) = physics.multibody_joints.get_mut(*joint) {
                mb.link_mut(link)
                    .unwrap()
                    .joint
                    .apply_displacement(&[value]);
            }
        }
        if let Some((mb, _)) = physics.multibody_joints.get_mut(self.arm_joints[0]) {
            mb.forward_kinematics(&physics.bodies, true);
            mb.update_rigid_bodies(&mut physics.bodies, false);
        }
        self.apply_arm(physics);
    }

    /// Sets the wheel speeds from a base velocity command (m/s, rad/s).
    pub fn drive(&mut self, physics: &mut Physics, v: f32, w: f32) {
        let l = ((v - w * TRACK_M / 2.0) / WHEEL_R).clamp(-WHEEL_MAX_RAD_S, WHEEL_MAX_RAD_S);
        let r = ((v + w * TRACK_M / 2.0) / WHEEL_R).clamp(-WHEEL_MAX_RAD_S, WHEEL_MAX_RAD_S);
        for (joint, speed) in self.wheel_joints.iter().zip([l, r]) {
            if let Some((mb, link)) = physics.multibody_joints.get_mut(*joint) {
                // A wheel's joint axis is +y; spinning about +y rolls it forward along +x.
                mb.link_mut(link).unwrap().joint.data.set_motor_velocity(
                    JointAxis::AngX,
                    speed,
                    40.0,
                );
            }
        }
        physics.bodies[self.chassis].wake_up(true);
    }

    /// Where the arm is going.
    pub fn set_arm_goal(&mut self, q: [f32; 5]) {
        for i in 0..5 {
            self.goal[i] = q[i].clamp(LIMITS[i][0], LIMITS[i][1]);
        }
    }

    pub fn arm_goal(&self) -> [f32; 5] {
        self.goal
    }

    /// Whether the arm's setpoints have reached the goal.
    pub fn arm_settled(&self) -> bool {
        self.setpoint
            .iter()
            .zip(self.goal.iter())
            .all(|(a, b)| (a - b).abs() < 1e-4)
    }

    pub fn set_gripper(&mut self, closed: bool) {
        self.gripper_closed = closed;
    }

    pub fn gripper_closed(&self) -> bool {
        self.gripper_closed
    }

    /// Moves the arm setpoints towards the goal by one step and updates every motor.
    pub fn update(&mut self, physics: &mut Physics, dt: f32) {
        for i in 0..5 {
            let delta = (self.goal[i] - self.setpoint[i]).clamp(-ARM_RATE * dt, ARM_RATE * dt);
            self.setpoint[i] += delta;
        }
        self.apply_arm(physics);
    }

    fn apply_arm(&mut self, physics: &mut Physics) {
        for ((joint, setpoint), k) in self.arm_joints.iter().zip(self.setpoint).zip(ARM_STIFFNESS) {
            if let Some((mb, link)) = physics.multibody_joints.get_mut(*joint) {
                mb.link_mut(link).unwrap().joint.data.set_motor_position(
                    JointAxis::AngX,
                    setpoint,
                    k,
                    2.0 * k.sqrt(),
                );
            }
        }
        let speed = if self.gripper_closed {
            -FINGER_SPEED
        } else {
            FINGER_SPEED
        };
        let [left, right] = self.finger_openings(physics);
        let gearing = FINGER_GEARING * (left - right);
        for (joint, speed) in self
            .finger_joints
            .into_iter()
            .zip([speed - gearing, speed + gearing])
        {
            if let Some((mb, link)) = physics.multibody_joints.get_mut(joint) {
                mb.link_mut(link).unwrap().joint.data.set_motor_velocity(
                    JointAxis::LinX,
                    speed,
                    FINGER_GAIN,
                );
            }
        }
        physics.bodies[self.chassis].wake_up(true);
    }

    /// The arm's joint angles read back from the bodies, radians.
    pub fn arm_angles(&self, physics: &Physics) -> [f32; 5] {
        let parents = [
            self.chassis,
            self.links[0],
            self.links[1],
            self.links[2],
            self.links[3],
        ];
        let mut q = [0.0; 5];
        for i in 0..5 {
            let p = physics.bodies[parents[i]].rotation();
            let c = physics.bodies[self.links[i]].rotation();
            let rel = p.inverse() * c;
            let axis = self.arm_axes[i];
            q[i] = 2.0 * rel.imag().dot(&axis).atan2(rel.w);
            q[i] = (q[i] + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU)
                - std::f32::consts::PI;
        }
        q
    }

    /// The gap between the fingers' inner faces, metres.
    pub fn gripper_gap(&self, physics: &Physics) -> f32 {
        let [left, right] = self.finger_openings(physics);
        left + right - 2.0 * FINGER_HALF_T
    }

    /// How far the left and the right finger are from the hand's centre plane, metres.
    fn finger_openings(&self, physics: &Physics) -> [f32; 2] {
        let hand = physics.bodies[self.links[4]].position();
        let y = |finger: RigidBodyHandle| {
            hand.inv_mul(physics.bodies[finger].position())
                .translation
                .y
        };
        [y(self.fingers[0]), -y(self.fingers[1])]
    }

    /// Whether both fingers touch `item`.
    pub fn squeezes(&self, physics: &Physics, item: RigidBodyHandle) -> bool {
        let contacts = physics.contacts_of(item);
        self.fingers.iter().all(|&finger| {
            let side = physics.bodies[finger].colliders();
            contacts.iter().any(|c| side.contains(c))
        })
    }

    /// The grasp point between the fingers, world frame.
    pub fn grasp_point(&self, physics: &Physics) -> Point<Real> {
        physics.bodies[self.links[4]].position() * point![0.06 + 0.04, 0.0, 0.0]
    }

    /// The chassis pose.
    pub fn base_pose(&self, physics: &Physics) -> Isometry<Real> {
        *physics.bodies[self.chassis].position()
    }

    /// Wheel spin rates relative to the chassis (forward positive), rad/s.
    pub fn wheel_rates(&self, physics: &Physics) -> [f32; 2] {
        let chassis = &physics.bodies[self.chassis];
        let axis = chassis.rotation() * Vector::y();
        let mut out = [0.0; 2];
        for (i, w) in self.wheels.iter().enumerate() {
            let rel = physics.bodies[*w].angvel() - chassis.angvel();
            // Rolling forward (+x) spins the wheel about +y.
            out[i] = rel.dot(&axis);
        }
        out
    }

    /// The robot's bodies, for telling its contacts apart from the world's.
    pub fn bodies(&self) -> Vec<RigidBodyHandle> {
        let mut out = vec![self.chassis];
        out.extend(self.wheels);
        out.extend(self.links);
        out.extend(self.fingers);
        out
    }
}
