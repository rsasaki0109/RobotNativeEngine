//! The arm on the robot's back: five joints and a two-finger gripper
//! (`assets/robots/go2_description/go2_arm.rne.urdf`).
//!
//! All places are in the body's frame: x forward, y left, z up, from the middle of the body. A
//! pitch is how far a link points down from forward.

use crate::sim::DT_S;
use rne_locomotion::{BodySphere, JointCommand, LocomotionError, Quadruped, QuadrupedSpec};
use rne_math::{Quat, Vec3};
use std::f64::consts::{FRAC_PI_2, PI};

const URDF: &str = include_str!("../../../../assets/robots/go2_description/go2_arm.rne.urdf");

/// Yaw, shoulder, elbow, wrist, roll, then the fingers.
const JOINTS: [&str; 7] = [
    "arm_yaw_joint",
    "arm_shoulder_joint",
    "arm_elbow_joint",
    "arm_wrist_joint",
    "arm_roll_joint",
    "arm_finger_left_joint",
    "arm_finger_right_joint",
];
/// Links with their own look on the page.
pub const LINKS: [&str; 8] = [
    "arm_mount",
    "arm_yaw",
    "arm_upper",
    "arm_fore",
    "arm_wrist",
    "arm_hand",
    "arm_finger_left",
    "arm_finger_right",
];
const FINGERS: [&str; 2] = ["arm_finger_left", "arm_finger_right"];

/// The shoulder joint, on the yaw axis.
pub const SHOULDER_M: Vec3 = Vec3::new(0.05, 0.0, 0.197);
/// Where its foot stands on the back.
pub const FOOT_M: Vec3 = Vec3::new(0.05, 0.0, 0.057);
/// Length of the upper arm, and of the forearm.
const LINK_M: f64 = 0.28;
/// From the wrist joint to the hand's frame, and on to the point between the finger pads.
const WRIST_M: f64 = 0.06;
const GRIP_M: f64 = 0.075;
const HAND_M: f64 = WRIST_M + GRIP_M;
/// The pads reach so far past the grip point, and the palm is so far before it.
pub const TIP_M: f64 = 0.025;
/// Joint limits, in rad.
const LIMITS: [[f64; 2]; 5] = [
    [-2.0, 2.0],
    [-1.8, 1.6],
    [-2.7, 2.7],
    [-1.9, 1.9],
    [-2.0, 2.0],
];
/// Each finger opens so far, in metres.
pub const OPEN_M: f64 = 0.04;

/// Gains of the arm's joints (N·m/rad, N·m·s/rad) and the fingers' (N/m, N·s/m).
const ARM_GAINS: [f64; 2] = [300.0, 12.0];
const FINGER_GAINS: [f64; 2] = [2000.0, 40.0];
/// How hard each finger squeezes, in N.
const SQUEEZE_N: f64 = 25.0;
/// How fast the joints turn at most, in rad/s, and the fingers move, in m/s.
const RATE_RAD_S: f64 = 1.6;
const FINGER_M_S: f64 = 0.1;
/// The share of that rate at which it carries something away from a table.
const GENTLE: f64 = 0.4;
/// Masses of the upper arm, the forearm, and the wrist with the hand and fingers, in kg.
const MASSES_KG: [f64; 3] = [0.35, 0.25, 0.36];
/// The hand's middle of mass from the wrist joint, in metres.
const HAND_MASS_M: f64 = 0.075;
const GRAVITY_M_S2: f64 = 9.81;

/// A pose: yaw, shoulder, elbow, wrist and roll, in rad.
pub type Pose = [f64; 5];

/// Folded behind the LiDAR and over it, the hand forward: how it walks.
pub const STOWED: Pose = [0.0, -1.75, 2.6, -0.85, 0.0];

/// Before the head: how it lies and gets up. To roll over it swings its legs over its back, where the folded arm is.
pub const LYING: Pose = [0.0, -0.4, 1.5, -0.6, 0.0];

/// The Go2 with the arm on, folded.
pub fn robot() -> Result<Quadruped, LocomotionError> {
    let mut robot = Quadruped::new(&QuadrupedSpec {
        urdf: URDF.to_owned(),
        ..QuadrupedSpec::go2()
    })?;
    for (name, angle) in JOINTS.iter().zip(STOWED) {
        robot.set_stand_joint(name, angle)?;
    }
    Ok(robot)
}

/// The joint angles that bring the point between the pads to `grip_m`, the hand pointing down by
/// `pitch_rad` from forward and rolled by `roll_rad`; `None` out of reach.
pub fn reach(grip_m: Vec3, pitch_rad: f64, roll_rad: f64) -> Option<Pose> {
    let from = grip_m - SHOULDER_M;
    let yaw = from.y.atan2(from.x);
    let (sin, cos) = pitch_rad.sin_cos();
    let along = from.x.hypot(from.y) - HAND_M * cos;
    let down = -from.z - HAND_M * sin;
    let far = along.hypot(down);
    if !(0.05..=2.0 * LINK_M).contains(&far) {
        return None;
    }
    let elbow = 2.0 * (far / (2.0 * LINK_M)).acos();
    let shoulder = down.atan2(along) - 0.5 * elbow;
    let pose = [yaw, shoulder, elbow, pitch_rad - shoulder - elbow, roll_rad];
    let holds = |(angle, [low, high]): (&f64, [f64; 2])| (low..=high).contains(angle);
    pose.iter().zip(LIMITS).all(holds).then_some(pose)
}

/// `pose` with each joint within its limits.
pub fn within_limits(pose: Pose) -> Pose {
    std::array::from_fn(|i| pose[i].clamp(LIMITS[i][0], LIMITS[i][1]))
}

/// What your own program is told of the arm once.
pub fn about() -> serde_json::Value {
    serde_json::json!({
        "joints": JOINTS[..5],
        "limits_rad": LIMITS,
        "max_joint_rad_s": RATE_RAD_S,
        "shoulder": SHOULDER_M.to_array(),
        "upper_arm_m": LINK_M,
        "forearm_m": LINK_M,
        "hand_m": HAND_M,
        "stowed": STOWED,
        "carry": crate::fetch::carrying(),
        "max_gap_m": 2.0 * OPEN_M,
        "fingers_past_hand_m": TIP_M,
        "finger_force_n": SQUEEZE_N,
        "camera": crate::camera::about(),
    })
}

/// The roll that closes the fingers along the horizontal direction `closing_rad` (from forward, to
/// the left) for a hand pointing straight down at `grip_m`: the nearest of the two that do.
pub fn roll_for(grip_m: Vec3, closing_rad: f64) -> f64 {
    let yaw = (grip_m.y - SHOULDER_M.y).atan2(grip_m.x - SHOULDER_M.x);
    let roll = yaw + FRAC_PI_2 - closing_rad;
    roll - PI * (roll / PI).round()
}

/// The hand's frame for a pose: where its joint is, and its rotation: x to where it points, y the
/// way the left finger opens.
pub fn hand(pose: &Pose) -> (Vec3, Quat) {
    let [yaw, shoulder, elbow, wrist, roll] = *pose;
    let turn = Quat::from_rotation_z(yaw);
    let to = |pitch: f64| turn * Vec3::new(pitch.cos(), 0.0, -pitch.sin());
    let pitch = shoulder + elbow + wrist;
    let at = SHOULDER_M + (to(shoulder) + to(shoulder + elbow)) * LINK_M + to(pitch) * WRIST_M;
    let rotation = turn * Quat::from_rotation_y(pitch) * Quat::from_rotation_x(roll);
    (at, rotation)
}

/// The point between the pads for a pose.
pub fn grip(pose: &Pose) -> Vec3 {
    let (at, rotation) = hand(pose);
    at + rotation * Vec3::X * GRIP_M
}

/// The elbow and the wrist for a pose, for what the arm hides from the LiDAR.
pub fn elbow_and_wrist(pose: &Pose) -> [Vec3; 2] {
    let turn = Quat::from_rotation_z(pose[0]);
    let to = |pitch: f64| turn * Vec3::new(pitch.cos(), 0.0, -pitch.sin());
    let elbow = SHOULDER_M + to(pose[1]) * LINK_M;
    [elbow, elbow + to(pose[1] + pose[2]) * LINK_M]
}

/// The arm's motors.
pub struct Arm {
    joints: [usize; 7],
    fingers: [rne_ecs::Entity; 2],
    /// Where the joints are sent now, and where they end.
    now: Pose,
    to: Pose,
    /// Where the joints ought to be by now with nothing in their way: the damping holds them back.
    free: Pose,
    /// The share of the most rate at which it turns.
    pace: f64,
    open_m: [f64; 2],
}

impl Arm {
    /// Of a [`robot`], folded and with its fingers closed.
    pub fn new(robot: &Quadruped) -> Result<Self, LocomotionError> {
        let mut joints = [0; 7];
        for (joint, name) in joints.iter_mut().zip(JOINTS) {
            *joint = robot
                .joint_index(name)
                .ok_or_else(|| LocomotionError::MissingJoint(name.to_owned()))?;
        }
        Ok(Self {
            joints,
            fingers: [link(robot, FINGERS[0])?, link(robot, FINGERS[1])?],
            now: STOWED,
            to: STOWED,
            free: STOWED,
            pace: 1.0,
            open_m: [0.0; 2],
        })
    }

    /// Sends it to a pose; the joints that have less far to go turn slower, and all arrive together.
    pub fn go(&mut self, pose: Pose) {
        (self.to, self.pace) = (pose, 1.0);
    }

    /// The same, but slower, so that what it holds does not swing.
    pub fn go_gently(&mut self, pose: Pose) {
        (self.to, self.pace) = (pose, GENTLE);
    }

    /// Opens the fingers so far each, in metres; at 0 they close and squeeze.
    pub fn open(&mut self, open_m: f64) {
        self.open_m[1] = open_m.clamp(0.0, OPEN_M);
    }

    /// It is folded, its fingers closed, at once.
    pub fn reset(&mut self) {
        (self.now, self.to, self.open_m) = (STOWED, STOWED, [0.0; 2]);
        self.pace = 1.0;
    }

    /// Whether the motors are sent to where [`Self::go`] ends.
    pub fn is_there(&self) -> bool {
        self.now == self.to
    }

    /// The angles of its joints, measured.
    pub fn pose(&self, joint_positions_rad: &[f64]) -> Pose {
        std::array::from_fn(|i| joint_positions_rad[self.joints[i]])
    }

    /// How wide the fingers stand open, in metres, measured.
    pub fn gap_m(&self, joint_positions_rad: &[f64]) -> f64 {
        joint_positions_rad[self.joints[5]] + joint_positions_rad[self.joints[6]]
    }

    /// How much higher the point between the pads is than where the motors are sent, in metres.
    pub fn lag_m(&self, joint_positions_rad: &[f64]) -> f64 {
        grip(&self.pose(joint_positions_rad)).z - grip(&self.now).z
    }

    /// Where the point between the pads is, and how much higher than it ought to be by now with nothing in
    /// its way, in metres: it has come down on something.
    pub fn stopped(&self, joint_positions_rad: &[f64]) -> (Vec3, f64) {
        let is_at = grip(&self.pose(joint_positions_rad));
        (is_at, is_at.z - grip(&self.free).z)
    }

    /// The point between the pads where the motors are sent now.
    pub fn sent(&self) -> Vec3 {
        grip(&self.now)
    }

    /// Which finger a link is, left first.
    pub fn finger(&self, link: rne_ecs::Entity) -> Option<usize> {
        self.fingers.iter().position(|finger| *finger == link)
    }

    /// Adds the arm's part to a command and to the gains of all joints, and moves on by a step. `lean` is the body's rotation from level.
    pub fn drive(
        &mut self,
        lean: Quat,
        command: &mut JointCommand,
        gains: [&mut [f64]; 2],
        joint_positions_rad: &[f64],
    ) {
        let most = (0..5)
            .map(|i| (self.to[i] - self.now[i]).abs())
            .fold(0.0, f64::max);
        let share = (self.pace * RATE_RAD_S * DT_S / most.max(1.0e-9)).min(1.0);
        for (now, to) in self.now.iter_mut().zip(self.to) {
            *now = if share < 1.0 {
                *now + (to - *now) * share
            } else {
                to
            };
        }
        for (free, now) in self.free.iter_mut().zip(self.now) {
            *free += (now - *free) * (DT_S * ARM_GAINS[0] / ARM_GAINS[1]);
        }
        let step = (self.open_m[1] - self.open_m[0]).clamp(-FINGER_M_S * DT_S, FINGER_M_S * DT_S);
        self.open_m[0] += step;
        let holds = weight_torques(&self.now, lean);
        for (i, &joint) in self.joints.iter().enumerate() {
            let [kp, kd] = if i < 5 { ARM_GAINS } else { FINGER_GAINS };
            gains[0][joint] = kp;
            gains[1][joint] = kd;
            // A gear joins the fingers: closing, they squeeze as far as what is between them allows,
            // the one as far as the other.
            let [position, force] = if i < 5 {
                [self.now[i], holds[i]]
            } else if self.open_m == [0.0; 2] {
                [0.5 * self.gap_m(joint_positions_rad), -SQUEEZE_N]
            } else {
                [self.open_m[0], 0.0]
            };
            command.positions_rad[joint] = position;
            command.feedforward_nm[joint] = force;
        }
    }
}

/// The torques that hold the arm's own weight.
fn weight_torques(pose: &Pose, lean: Quat) -> [f64; 5] {
    let down = lean.conjugate() * Vec3::new(0.0, 0.0, -GRAVITY_M_S2);
    let turn = Quat::from_rotation_z(pose[0]);
    let axis = turn * Vec3::Y;
    let to = |pitch: f64| turn * Vec3::new(pitch.cos(), 0.0, -pitch.sin());
    let pitches = [pose[1], pose[1] + pose[2], pose[1] + pose[2] + pose[3]];
    let elbow = to(pitches[0]) * LINK_M;
    let wrist = elbow + to(pitches[1]) * LINK_M;
    let at = [
        elbow * 0.5,
        0.5 * (elbow + wrist),
        wrist + to(pitches[2]) * HAND_MASS_M,
    ];
    let mut torques = [0.0; 5];
    for (i, joint) in [Vec3::ZERO, elbow, wrist].into_iter().enumerate() {
        for k in i..3 {
            torques[i + 1] -= (at[k] - joint).cross(down * MASSES_KG[k]).dot(axis);
        }
    }
    for (at, mass) in at.into_iter().zip(MASSES_KG) {
        torques[0] -= at.cross(down * mass).z;
    }
    torques
}

fn link(robot: &Quadruped, name: &str) -> Result<rne_ecs::Entity, LocomotionError> {
    (robot.model().kinematic())
        .link_entity_by_name(name)
        .ok_or_else(|| LocomotionError::MissingLink(name.to_owned()))
}

/// Points of the arm that touch the ground as the body's do: along the upper arm and the forearm, and
/// the corners of the hand and the fingertips.
pub fn body_points(robot: &Quadruped) -> Result<Vec<BodySphere>, LocomotionError> {
    let mut points = Vec::new();
    let mut add = |name: &str, at: Vec3, radius_m: f64| {
        points.push(BodySphere {
            link: link(robot, name)?,
            center_local_m: at,
            radius_m,
        });
        Ok::<_, LocomotionError>(())
    };
    for x in [0.0, 0.07, 0.14, 0.21, 0.28] {
        add("arm_upper", Vec3::X * x, 0.03)?;
        add("arm_fore", Vec3::X * x, 0.025)?;
    }
    for (y, z) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
        add("arm_hand", Vec3::new(0.05, 0.05 * y, 0.025 * z), 0.0)?;
    }
    for (name, side) in FINGERS.into_iter().zip([1.0, -1.0]) {
        for z in [-0.015, 0.015] {
            add(name, Vec3::new(0.05, 0.012 * side, z), 0.0)?;
        }
    }
    Ok(points)
}

/// The rest of the robot as the arm meets it: of `touching`, which touch the ground, those that are round, and rows of
/// spheres along the body and the thighs, of which that has only the corners.
pub fn rest_of_it(
    robot: &Quadruped,
    touching: &[BodySphere],
) -> Result<Vec<BodySphere>, LocomotionError> {
    let mut spheres: Vec<_> = (touching.iter().filter(|sphere| sphere.radius_m > 0.0))
        .copied()
        .collect();
    for x in [-0.13, -0.065, 0.0, 0.065, 0.13] {
        spheres.push(BodySphere {
            link: link(robot, "base")?,
            center_local_m: Vec3::X * x,
            radius_m: 0.057,
        });
    }
    for leg in ["FL", "FR", "RL", "RR"] {
        for z in [-0.04, -0.08, -0.12, -0.16, -0.20] {
            spheres.push(BodySphere {
                link: link(robot, &format!("{leg}_thigh"))?,
                center_local_m: Vec3::Z * z,
                radius_m: 0.017,
            });
        }
    }
    Ok(spheres)
}

/// The finger pads, and the palm between them.
pub fn grip_points(robot: &Quadruped) -> Result<Vec<BodySphere>, LocomotionError> {
    let mut points = Vec::new();
    for name in FINGERS {
        for x in [0.005, 0.02, 0.035, 0.05] {
            for z in [-0.015, 0.0, 0.015] {
                points.push(BodySphere {
                    link: link(robot, name)?,
                    center_local_m: Vec3::new(x, 0.0, z),
                    radius_m: 0.0,
                });
            }
        }
    }
    // Not only its corners: the top of a round thing would fit in between.
    for y in [-0.025, 0.0, 0.025] {
        for z in [-0.02, 0.0, 0.02] {
            points.push(BodySphere {
                link: link(robot, "arm_hand")?,
                center_local_m: Vec3::new(0.05, y, z),
                radius_m: 0.0,
            });
        }
    }
    Ok(points)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reach_and_grip_agree() {
        for at in [
            Vec3::new(0.45, 0.1, -0.28),
            Vec3::new(0.40, -0.12, -0.10),
            Vec3::new(0.35, 0.0, 0.40),
        ] {
            for pitch in [FRAC_PI_2, 1.2] {
                let Some(pose) = reach(at, pitch, 0.4) else {
                    continue;
                };
                assert!((grip(&pose) - at).length() < 1.0e-9);
            }
        }
        assert!(reach(Vec3::new(0.45, 0.1, -0.28), FRAC_PI_2, 0.0).is_some());
        assert!(reach(Vec3::new(1.2, 0.0, 0.0), 0.0, 0.0).is_none());
    }

    #[test]
    fn the_fingers_close_along_what_is_asked() {
        let at = Vec3::new(0.42, 0.12, -0.28);
        for closing in [-1.2, 0.0, 0.7, 1.5] {
            let pose = reach(at, FRAC_PI_2, roll_for(at, closing)).expect("in reach");
            let across = hand(&pose).1 * Vec3::Y;
            let along = Vec3::new(closing.cos(), closing.sin(), 0.0);
            assert!(across.dot(along).abs() > 0.999, "{across} {closing}");
        }
    }

    #[test]
    fn the_model_has_the_arm_where_the_formulas_say() {
        let robot = robot().expect("robot");
        let mut q = vec![0.0; robot.model().nv()];
        let pose = [0.3, -0.4, 1.2, 0.5, 0.7];
        for (name, angle) in JOINTS.iter().zip(pose) {
            q[6 + robot.joint_index(name).expect("joint")] = angle;
        }
        let frames = robot
            .model()
            .kinematic()
            .forward_kinematics(&q)
            .expect("fk");
        let index = robot
            .model()
            .kinematic()
            .link_index(link(&robot, "arm_hand").expect("hand"))
            .expect("index");
        let is = frames.transforms()[index];
        let (at, rotation) = hand(&pose);
        assert!(
            (is.translation - at).length() < 1.0e-6,
            "{} {at}",
            is.translation
        );
        assert!((is.rotation * Vec3::Y - rotation * Vec3::Y).length() < 1.0e-6);
        assert!((robot.mass_kg() - 17.5).abs() < 0.2, "{}", robot.mass_kg());
    }

    /// How far the arm's spheres are from the rest of the robot, in metres, in `pose`.
    fn apart_m(robot: &Quadruped, pose: Pose) -> f64 {
        let links = robot.model().kinematic();
        let mut q = vec![0.0; robot.model().nv()];
        for (slot, angle) in q[6..].iter_mut().zip(robot.stand_pose_rad()) {
            *slot = *angle;
        }
        for (name, angle) in JOINTS.iter().zip(pose) {
            q[6 + robot.joint_index(name).expect("joint")] = angle;
        }
        let frames = links.forward_kinematics(&q).expect("fk");
        let at = |sphere: &BodySphere| {
            let frame = frames.link_transform(sphere.link).expect("link");
            frame.translation + frame.rotation * sphere.center_local_m
        };
        let touching = rne_locomotion::go2_learning::collision_spheres(robot).expect("spheres");
        let rest = rest_of_it(robot, &touching).expect("spheres");
        let arm = body_points(robot).expect("points");
        let gaps = arm.iter().flat_map(|a| {
            let gap = |b: &BodySphere| (at(a) - at(b)).length() - a.radius_m - b.radius_m;
            rest.iter().map(gap).collect::<Vec<_>>()
        });
        gaps.fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn to_the_floor_it_goes_past_the_head_on_either_side_and_not_straight_ahead() {
        use crate::nav::FLOOR_AT_M;
        let robot = robot().expect("robot");
        let down = |ahead_m: f64, left_m: f64| {
            let poses = (0..=10).filter_map(|up| {
                let at = Vec3::new(ahead_m, left_m, -0.303 + 0.01 * f64::from(up));
                [FRAC_PI_2, 1.4, 1.25, 1.1]
                    .into_iter()
                    .find_map(|pitch| reach(at, pitch, 0.0))
            });
            let gaps: Vec<f64> = poses.map(|pose| apart_m(&robot, pose)).collect();
            assert_eq!(gaps.len(), 11, "{ahead_m} {left_m}: out of reach");
            gaps.into_iter().fold(f64::INFINITY, f64::min)
        };
        for side in [-1.0, 1.0] {
            for [ahead, left] in [[0.0, 0.0], [-0.03, -0.03], [-0.03, 0.03], [0.03, -0.03]] {
                let least = down(FLOOR_AT_M[0] + ahead, side * (FLOOR_AT_M[1] + left));
                assert!(least > 0.0, "{side} {ahead} {left}: {least}");
            }
        }
        assert!(down(0.43, 0.0) < -0.01);
        for pose in [STOWED, LYING, crate::fetch::carrying()] {
            assert!(apart_m(&robot, pose) > 0.01);
        }
    }

    #[test]
    fn the_top_of_a_jar_does_not_fit_between_the_points_of_the_palm() {
        const JAR_RADIUS_M: f64 = 0.03;
        let robot = robot().expect("robot");
        let palm = link(&robot, "arm_hand").expect("hand");
        let points = grip_points(&robot).expect("points");
        let points: Vec<_> = points.iter().filter(|point| point.link == palm).collect();
        for y in [-0.012, 0.0, 0.012] {
            for z in [-0.01, 0.0, 0.01] {
                let middle = Vec3::new(0.05, y, z);
                let nearest = points
                    .iter()
                    .map(|point| (point.center_local_m - middle).length())
                    .fold(f64::INFINITY, f64::min);
                assert!(nearest < 0.6 * JAR_RADIUS_M, "{middle}: {nearest}");
            }
        }
    }

    #[test]
    fn it_feels_what_the_hand_comes_down_on_and_not_the_way_down() {
        let robot = robot().expect("robot");
        // The hand goes down 10 cm, and from `stops_m` on something is in its way. How far off it seems at most.
        let most_m = |x_m: f64, stops_m: f64| {
            let mut arm = Arm::new(&robot).expect("arm");
            let n = robot.model().nv();
            let mut is = vec![0.0; n];
            let to = |z: f64| reach(Vec3::new(x_m, 0.0, z), 1.35, 0.0).expect("in reach");
            let mut most = 0.0_f64;
            for step in 0..1500 {
                arm.go(to(if step < 1000 { 0.0 } else { -0.1 }));
                let mut command = JointCommand::positions(is.clone());
                command.feedforward_nm = vec![0.0; n];
                let (mut kp, mut kd) = (vec![0.0; n], vec![0.0; n]);
                arm.drive(Quat::IDENTITY, &mut command, [&mut kp, &mut kd], &is);
                let before = arm.pose(&is);
                for joint in &arm.joints[..5] {
                    // What holds the motors back is their damping.
                    let rate =
                        kp[*joint] / kd[*joint] * (command.positions_rad[*joint] - is[*joint]);
                    is[*joint] += rate * DT_S;
                }
                if step >= 1000 && grip(&arm.pose(&is)).z < -stops_m {
                    for (joint, angle) in arm.joints.iter().zip(before) {
                        is[*joint] = angle;
                    }
                }
                if step >= 1000 {
                    most = most.max(arm.stopped(&is).1);
                }
            }
            most
        };
        for x_m in [0.45, 0.6] {
            assert!(most_m(x_m, 1.0) < 0.002, "{}", most_m(x_m, 1.0));
            assert!(most_m(x_m, 0.05) > 0.03, "{}", most_m(x_m, 0.05));
        }
    }
}
