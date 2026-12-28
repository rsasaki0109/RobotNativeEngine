//! A vault: a jump with the legs, both hands down on a block, the legs drawn
//! up and over between the arms while the hands carry the body, and a
//! landing on the far side.

use crate::jump::{
    apart_factor, keep_legs_apart, pull_legs_in, quintic, rise, tip_from, Jump, JumpGoal, Style,
    ANKLE_RAD,
};
use crate::plant::{upright, Body, Plant, State, CONTROL_HZ};
use crate::walk::{
    hold_rotation, smooth, standing_on, Foothold, Trace, Walker, FEET, FRICTION, GRAVITY_M_S2, SOLE,
};
use rne_math::{Quat, Vec3};
use rne_physics::CollisionGroups;
use rne_wbc::{
    ComTask, ContactPoint, FrameReference, FrameTask, PostureTask, WholeBodyConfig,
    WholeBodyController, WholeBodyProblem,
};

/// A link with the size and the middle of a box on it that must stay clear.
pub type Guard = (&'static str, [f64; 3], [f64; 3]);

pub const HANDS: [&str; 2] = [
    "left_wrist_roll_rubber_hand",
    "right_wrist_roll_rubber_hand",
];
/// Links that have no business touching a block, and a box around each: its
/// size and middle in the link's frame, from the link's mesh.
pub const GUARDS: [Guard; 7] = [
    ("left_knee_link", [0.09, 0.07, 0.32], [0.01, 0.0, -0.14]),
    ("right_knee_link", [0.09, 0.07, 0.32], [0.01, 0.0, -0.14]),
    ("left_hip_yaw_link", [0.10, 0.08, 0.20], [-0.03, 0.0, -0.11]),
    (
        "right_hip_yaw_link",
        [0.10, 0.08, 0.20],
        [-0.03, 0.0, -0.11],
    ),
    ("left_elbow_link", [0.13, 0.06, 0.07], [0.035, 0.0, -0.007]),
    ("right_elbow_link", [0.13, 0.06, 0.07], [0.035, 0.0, -0.007]),
    ("torso_link", [0.15, 0.21, 0.31], [0.0, 0.0, 0.145]),
];
/// The stiff rubber hand: the far end of its box, and half its width.
const HAND_END_M: f64 = 0.25;
const HAND_HALF_WIDTH_M: f64 = 0.03;
/// Lower and upper side of the hand's box.
const HAND_SIDES_M: [f64; 2] = [-0.025, 0.035];
/// How far fore and aft of its middle the sole can press.
const SOLE_REACH_M: f64 = 0.08;
/// How fast the hands come down on the block.
const LANDING_M_S: f64 = 0.3;
/// A hand this close to the block pushes.
const BEARING_M: f64 = 0.02;
/// The hands let go when they are further than this from the shoulders, a
/// little more than the arms reach.
const ARM_M: f64 = 0.56;
/// Bend of the elbows that keeps the hands above the block until they are to
/// come down.
const READY_ELBOW_RAD: f64 = 0.8;
/// How fast the hands bring the body to the speed asked for and stop it from
/// sinking, and how hard at most.
const CARRY_S_INV: f64 = 12.0;
const CARRY_M_S2: f64 = 5.0;
/// How long the trunk takes to come up while the hands carry.
const RAISING_S: f64 = 0.33;

/// Gives the hands, and the links that must stay clear, something to touch
/// with. The robot's description has contact shapes only on its feet.
///
/// # Panics
///
/// When a link is missing or has a collider already.
pub fn add_contact_shapes(plant: &mut Plant, guards: &[Guard]) {
    for hand in HANDS {
        let size = [
            0.09,
            2.0 * HAND_HALF_WIDTH_M,
            HAND_SIDES_M[1] - HAND_SIDES_M[0],
        ];
        let middle = [
            HAND_END_M - 0.045,
            0.0,
            0.5 * (HAND_SIDES_M[0] + HAND_SIDES_M[1]),
        ];
        assert!(plant.sim.add_named_box_contact_proxy_at(hand, size, middle));
    }
    for (link, size, middle) in guards {
        assert!(plant
            .sim
            .add_named_box_contact_proxy_at(link, *size, *middle));
    }
    // Like the feet, they pass through the rest of the robot.
    let body = &plant.bodies[0];
    let own = body.link(FEET[0]);
    let shapes: Vec<_> = guards
        .iter()
        .map(|(link, _, _)| *link)
        .chain(HANDS)
        .map(|link| body.link(link))
        .collect();
    let world = plant.sim.world_mut();
    let groups = *world
        .get::<CollisionGroups>(own)
        .expect("the feet's groups");
    for shape in shapes {
        world.entity_mut(shape).insert(groups);
    }
}

/// Whether the robot touches anything with a link other than its hands and feet.
pub fn bumping(plant: &Plant) -> Option<&'static str> {
    GUARDS
        .iter()
        .map(|(link, _, _)| *link)
        .find(|link| plant.touching(&[link]))
}

/// How a vault is made; found by search in simulation. The center of mass is
/// measured from the middle of the feet at the start.
#[derive(Clone, Copy, Debug)]
pub struct VaultStyle {
    /// Center of mass, its forward speed and the trunk's pitch before the push.
    pub set_ahead_m: f64,
    pub set_m_s: f64,
    pub set_m: f64,
    pub set_lean_rad: f64,
    /// Center of mass, its velocity and the trunk's pitch and rate as the feet
    /// leave.
    pub off_m: f64,
    pub forward_m_s: f64,
    pub up_m_s: f64,
    pub off_lean_rad: f64,
    pub straighten_rad_s: f64,
    /// Time of the push, against its length over the speed it ends with.
    pub slowness: f64,
    /// Share of the weight the hands are to carry, their forward push, and how
    /// far past them the body is when they let go.
    pub support: f64,
    pub pull_m_s2: f64,
    pub past_m: f64,
    /// Shoulder pitch in the push, and how long after it the hands are down.
    pub arm_rad: f64,
    pub plant_s: f64,
    /// Drawn-up hips and knees.
    pub hip_rad: f64,
    pub knee_rad: f64,
    /// As in [`Style`], from when the hands let go.
    pub tuck: f64,
    pub reach_m: f64,
    pub give_m: f64,
    pub air_lean_rad: f64,
    pub landing_arm_rad: f64,
}

impl VaultStyle {
    pub const COUNT: usize = 22;

    pub fn to_array(self) -> [f64; Self::COUNT] {
        [
            self.set_ahead_m,
            self.set_m_s,
            self.set_m,
            self.set_lean_rad,
            self.off_m,
            self.forward_m_s,
            self.up_m_s,
            self.off_lean_rad,
            self.straighten_rad_s,
            self.slowness,
            self.support,
            self.pull_m_s2,
            self.past_m,
            self.arm_rad,
            self.plant_s,
            self.hip_rad,
            self.knee_rad,
            self.tuck,
            self.reach_m,
            self.give_m,
            self.air_lean_rad,
            self.landing_arm_rad,
        ]
    }

    pub const fn from_array(v: [f64; Self::COUNT]) -> Self {
        Self {
            set_ahead_m: v[0],
            set_m_s: v[1],
            set_m: v[2],
            set_lean_rad: v[3],
            off_m: v[4],
            forward_m_s: v[5],
            up_m_s: v[6],
            off_lean_rad: v[7],
            straighten_rad_s: v[8],
            slowness: v[9],
            support: v[10],
            pull_m_s2: v[11],
            past_m: v[12],
            arm_rad: v[13],
            plant_s: v[14],
            hip_rad: v[15],
            knee_rad: v[16],
            tuck: v[17],
            reach_m: v[18],
            give_m: v[19],
            air_lean_rad: v[20],
            landing_arm_rad: v[21],
        }
    }

    fn thrust_s(self) -> f64 {
        self.slowness * (self.off_m - self.set_m).max(0.05) / self.up_m_s
    }

    /// How the landing jump goes on from here.
    fn air(self) -> Style {
        Style {
            crouch_m: self.set_m,
            takeoff_m: self.off_m,
            lean_rad: self.set_lean_rad,
            takeoff_lean_rad: self.air_lean_rad,
            straighten_rad_s: 0.0,
            hip_rad: self.hip_rad,
            knee_rad: self.knee_rad,
            tuck: self.tuck,
            reach_m: self.reach_m,
            give_m: self.give_m,
            arm_rad: 0.2,
            landing_arm_rad: self.landing_arm_rad,
            drive: 1.0,
            flight_s: 0.0,
            split: 0.0,
        }
    }
}

/// How the hands bring the body over, by how it moves.
#[derive(Clone, Copy, Debug)]
pub struct Carry {
    /// Forward speed to come to. Nor does the body sink on the way.
    pub speed_m_s: f64,
    /// How long the trunk takes to come up.
    pub raise_s: f64,
    /// Angle of the ankles that keeps the toes off the block.
    pub ankle_rad: f64,
    /// Height of the center of mass over the ground when the feet are to be
    /// down. A low one gives the legs time to reach.
    pub landing_m: f64,
}

/// Where a vault goes: the hands' places on the block, left and right, and the
/// feet's behind it.
#[derive(Clone, Copy, Debug)]
pub struct VaultGoal {
    pub hands: [Vec3; 2],
    pub to: [Foothold; 2],
    /// Where the soles are past the block.
    pub clear_x_m: f64,
    /// Without it the hands pull and lift as the style says, whatever the
    /// speed.
    pub carry: Option<Carry>,
    pub style: VaultStyle,
}

#[derive(Clone, Copy, Debug)]
#[allow(clippy::large_enum_variant)] // One of these exists at a time.
enum Phase {
    Crouch,
    /// The feet push. Center of mass and its forward
    /// speed at the start.
    Thrust {
        since: f64,
        com: Vec3,
        moving: f64,
    },
    /// The hands come down on the block and carry. Their places and
    /// velocities at the start.
    Support {
        since: f64,
        hands: [(Vec3, Vec3); 2],
    },
    /// Hands off.
    Air(Jump),
}

#[derive(Clone, Copy, Debug)]
pub struct Vault {
    goal: VaultGoal,
    stand: Vec3,
    com: Vec3,
    phase: Phase,
}

fn hand_end(body: &Body, state: &State, hand: usize) -> Vec3 {
    let pose = state.motions[body.link_index(HANDS[hand])].world_transform;
    pose.translation + pose.rotation * (Vec3::X * HAND_END_M)
}

/// Limits the torque of the wrists to what brings a free hand to the motor's
/// top speed within a control step. The hands are light, and the control
/// counts on the block a little before they touch it.
fn hold_wrists(body: &Body, state: &State, torque: &mut [f64]) {
    let mass = rne_dynamics::mass_matrix(&body.model, &state.q).expect("mass matrix");
    for hand in HANDS {
        let dof = body.joint(hand);
        let (moving, top) = (state.qd[6 + dof], body.ranges[dof].speed);
        let per_speed = mass.get(6 + dof, 6 + dof) * CONTROL_HZ;
        torque[dof] = torque[dof].clamp(
            (-top - moving).min(0.0) * per_speed,
            (top - moving).max(0.0) * per_speed,
        );
    }
}

impl Vault {
    const CROUCH_S: f64 = 0.7;
    /// The hands bear no longer than this.
    const SUPPORT_S: f64 = 0.6;

    pub fn new(body: &Body, state: &State, meant: [Foothold; 2], goal: VaultGoal) -> Self {
        let feet = standing_on(body, state, meant);
        Self {
            goal,
            stand: (feet[0].sole + feet[1].sole) * 0.5,
            com: state.com,
            phase: Phase::Crouch,
        }
    }

    /// Whether the hands are to bear on the block.
    pub fn on_hands(&self) -> bool {
        matches!(self.phase, Phase::Support { .. })
    }

    /// Whether the feet are off the ground.
    pub fn airborne(&self) -> bool {
        match self.phase {
            Phase::Support { .. } => true,
            Phase::Air(jump) => jump.airborne(),
            _ => false,
        }
    }

    pub fn done(&self, t: f64) -> bool {
        matches!(self.phase, Phase::Air(jump) if jump.done(t))
    }

    /// See [`Jump::tipping_m`].
    pub fn tipping_m(&self, state: &State, t: f64) -> f64 {
        match self.phase {
            Phase::Air(jump) => jump.tipping_m(state, t),
            _ => 0.0,
        }
    }

    fn advance(&mut self, body: &Body, state: &State, t: f64) {
        let style = self.goal.style;
        match self.phase {
            Phase::Crouch if t >= Self::CROUCH_S => {
                self.phase = Phase::Thrust {
                    since: t,
                    com: state.com,
                    moving: state.com_velocity.x,
                };
            }
            Phase::Thrust { since, .. } if t - since >= style.thrust_s() => {
                let hands = [0, 1].map(|hand| {
                    let motion = &state.motions[body.link_index(HANDS[hand])];
                    let arm = motion.world_transform.rotation * (Vec3::X * HAND_END_M);
                    let moving = motion.linear_velocity_world_m_s
                        + motion.angular_velocity_world_rad_s.cross(arm);
                    (motion.world_transform.translation + arm, moving)
                });
                self.phase = Phase::Support { since: t, hands };
            }
            Phase::Support { since, .. } => {
                let hands = (self.goal.hands[0] + self.goal.hands[1]) * 0.5;
                let stretched = ["left", "right"].iter().enumerate().any(|(hand, side)| {
                    let shoulder = body.link_index(&format!("{side}_shoulder_roll_link"));
                    let shoulder = state.motions[shoulder].world_transform.translation;
                    (hand_end(body, state, hand) - shoulder).length() > ARM_M
                });
                let over = state.com.x - hands.x > style.past_m;
                if over || (stretched && state.com.x > hands.x - 0.1) || t - since > Self::SUPPORT_S
                {
                    let goal = JumpGoal {
                        to: self.goal.to,
                        clear_x_m: Some(self.goal.clear_x_m),
                        style: style.air(),
                    };
                    self.phase = Phase::Air(Jump::falling(state, goal, self.goal.carry, t));
                }
            }
            _ => {}
        }
    }

    /// The lower edge of the end of each hand that bears, and tasks that bring
    /// the others down.
    fn bear(
        &self,
        body: &Body,
        state: &State,
        from: &[(Vec3, Vec3); 2],
        into: f64,
        contacts: &mut Vec<ContactPoint>,
        frames: &mut Vec<FrameTask>,
    ) {
        // The middle of the lower edge of each hand's end, off its place.
        let ends = [0, 1].map(|hand| {
            let pose = state.motions[body.link_index(HANDS[hand])].world_transform;
            let up = (pose.rotation * Vec3::Z).y > 0.0;
            let end = Vec3::new(HAND_END_M, 0.0, HAND_SIDES_M[usize::from(!up)]);
            let off = pose.translation + pose.rotation * end - self.goal.hands[hand];
            (end, off)
        });
        // Close is enough: it is the push that brings them down for good. One
        // hand alone would twist the body.
        let down = ends
            .iter()
            .all(|(_, off)| off.y < BEARING_M && off.x.hypot(off.z) < 0.10);
        for (hand, name) in HANDS.into_iter().enumerate() {
            let link = body.link(name);
            let (end, _) = ends[hand];
            if down {
                contacts.push(ContactPoint::new(link, end, FRICTION));
                continue;
            }
            let (place, moving) = from[hand];
            let (rest, last) = (Vec3::ZERO, self.goal.style.plant_s);
            let onto = self.goal.hands[hand] - Vec3::Y * 0.01;
            let fall = Vec3::Y * -LANDING_M_S;
            let (p, v, a) = quintic(place, moving, onto, fall, rest, last, into);
            let reference = FrameReference {
                position_m: p,
                velocity_m_s: v,
                acceleration_m_s2: a,
                rotation: Quat::IDENTITY,
                angular_velocity_rad_s: Vec3::ZERO,
            };
            let motion = &state.motions[body.link_index(name)];
            frames.push(
                FrameTask::track(link, end, motion, &reference, 900.0, 50.0, 1.0e3).position_only(),
            );
        }
    }

    /// Joint targets, the legs drawn up while the hands carry, and how much
    /// each joint's target matters.
    fn posture(
        &self,
        walker: &Walker,
        body: &Body,
        state: &State,
        t: f64,
    ) -> (PostureTask, Vec<f64>) {
        let style = self.goal.style;
        let mut angles = walker.posture.clone();
        let mut accelerations = vec![0.0; angles.len()];
        let mut factors = vec![1.0; angles.len()];
        for side in ["left", "right"] {
            // The arms are held out ahead, higher than the block.
            let u = smooth(t / Self::CROUCH_S);
            let shoulder = body.joint(&format!("{side}_shoulder_pitch_link"));
            angles[shoulder] += (style.arm_rad - angles[shoulder]) * u;
            let elbow = body.joint(&format!("{side}_elbow_link"));
            angles[elbow] += (READY_ELBOW_RAD - angles[elbow]) * u;
        }
        if self.on_hands() {
            let ankle = self.goal.carry.map_or(ANKLE_RAD, |carry| carry.ankle_rad);
            let legs = [style.hip_rad, style.knee_rad, ankle];
            pull_legs_in(body, state, legs, &mut angles, &mut accelerations);
            keep_legs_apart(body, state, &angles, &mut accelerations);
            factors = body.joints.iter().map(|name| apart_factor(name)).collect();
        }
        let task = PostureTask {
            desired_joint_positions: angles,
            desired_joint_velocities: None,
            desired_joint_accelerations: Some(accelerations),
            position_gain_s_inv2: 100.0,
            velocity_gain_s_inv: 20.0,
        };
        (task, factors)
    }

    /// Torques at `t` since the vault began. `touching` tells whether a foot
    /// touches anything.
    pub fn control(
        &mut self,
        walker: &Walker,
        body: &Body,
        touching: bool,
        state: &State,
        t: f64,
    ) -> (Vec<f64>, Trace) {
        self.advance(body, state, t);
        if let Phase::Air(jump) = &mut self.phase {
            return jump.control(walker, body, touching, state, t);
        }
        let style = self.goal.style;
        let rest = Vec3::ZERO;
        let at = |ahead: f64, height: f64| self.stand + Vec3::new(ahead, height, 0.0);
        let track = |(p, v, a): (Vec3, Vec3, Vec3)| {
            a + (p - state.com) * 150.0 + (v - state.com_velocity) * 24.0
        };
        let soles = || -> Vec<ContactPoint> {
            FEET.iter()
                .flat_map(|foot| {
                    SOLE.map(|point| ContactPoint::new(body.link(foot), point, FRICTION))
                })
                .collect()
        };
        let mut frames = Vec::new();
        let (push, contacts, lean, leaning, drawn) = match self.phase {
            Phase::Crouch => {
                let set = at(style.set_ahead_m, style.set_m);
                let moving = Vec3::X * style.set_m_s;
                let way = quintic(self.com, rest, set, moving, rest, Self::CROUCH_S, t);
                let lean = style.set_lean_rad * smooth(t / Self::CROUCH_S);
                (track(way), soles(), lean, 0.0, false)
            }
            Phase::Thrust { since, com, moving } => {
                // As a jump does, tip over the feet while they push.
                let into = t - since;
                let (air, up, last) = (style.air(), style.up_m_s, style.thrust_s());
                let tipping = |from, at| tip_from(from, &air, up, last, at);
                // The pressure stays where it brings the speed asked for.
                let coasting = moving * tipping((0.0, 1.0), last).1;
                let lever = (style.forward_m_s - coasting) / tipping((1.0, 0.0), last).1;
                let pressure = (com.x - lever - self.stand.x).clamp(-SOLE_REACH_M, SOLE_REACH_M);
                let pressure = self.stand.x + pressure;
                let (px, vx, ax) = tipping((com.x - pressure, moving), into);
                let (py, vy, ay) = rise(&air, up, last, into);
                let way = (
                    Vec3::new(pressure + px, self.stand.y + py, com.z),
                    Vec3::new(vx, vy, 0.0),
                    Vec3::new(ax, ay, 0.0),
                );
                let (trunk, rate, _) = quintic(
                    Vec3::X * style.set_lean_rad,
                    rest,
                    Vec3::X * style.off_lean_rad,
                    Vec3::X * -style.straighten_rad_s,
                    rest,
                    style.thrust_s(),
                    into,
                );
                (track(way), soles(), trunk.x, rate.x, false)
            }
            Phase::Support { since, hands } => {
                // The trunk comes up from flat as the body goes over.
                let raise_s = self.goal.carry.map_or(RAISING_S, |carry| carry.raise_s);
                let u = smooth((t - since) / raise_s);
                let lean = style.off_lean_rad + (style.air_lean_rad - style.off_lean_rad) * u;
                let sink = (style.support - 1.0) * GRAVITY_M_S2;
                let push = self
                    .goal
                    .carry
                    .map_or(Vec3::new(style.pull_m_s2, sink, 0.0), |carry| {
                        let hurry = (carry.speed_m_s - state.com_velocity.x) * CARRY_S_INV;
                        // Nor does the body sink before it is over.
                        let hold = -state.com_velocity.y * CARRY_S_INV;
                        Vec3::new(
                            hurry.clamp(-CARRY_M_S2, CARRY_M_S2),
                            hold.clamp(sink, sink.max(CARRY_M_S2)),
                            0.0,
                        )
                    });
                let mut contacts = Vec::new();
                self.bear(body, state, &hands, t - since, &mut contacts, &mut frames);
                (push, contacts, lean, 0.0, true)
            }
            Phase::Air(_) => unreachable!("handled above"),
        };
        let com = ComTask {
            desired_position_m: state.com,
            desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: push,
            position_gain_s_inv2: 0.0,
            velocity_gain_s_inv: 0.0,
        };
        let facing = Quat::from_rotation_z(-lean) * upright();
        for link in [0, walker.torso] {
            frames.push(hold_rotation(
                body,
                link,
                &state.motions[link],
                facing,
                Vec3::Z * -leaning,
                200.0,
                if drawn { 1.0e2 } else { 3.0e2 },
            ));
        }
        let (posture, factors) = self.posture(walker, body, state, t);
        // On the hands, where the body goes matters more than anything else,
        // and no hand is to bear all of it.
        let on_hands = drawn.then(|| {
            WholeBodyController::new(WholeBodyConfig {
                com_weight: 1.0e4,
                force_regularization: 0.1,
                ..walker.controller.config().clone()
            })
        });
        let solution = on_hands
            .as_ref()
            .unwrap_or(&walker.controller)
            .solve_problem(
                &body.model,
                &state.q,
                &state.qd,
                &WholeBodyProblem {
                    contacts: &contacts,
                    com: (!contacts.is_empty()).then_some(&com),
                    posture: Some(&posture),
                    posture_joint_factors: Some(&factors),
                    frames: &frames,
                    joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
                    contact_velocity_gain_s_inv: 30.0,
                    ..WholeBodyProblem::default()
                },
            )
            .expect("whole-body solve");
        let mut torque = solution.joint_torque_nm;
        if drawn {
            hold_wrists(body, state, &mut torque);
        }
        (
            torque,
            Trace {
                off_plan_m: 0.0,
                saturated: solution.torque_saturated,
            },
        )
    }
}
