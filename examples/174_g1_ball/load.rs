//! A box between the hands: nothing holds it but their squeeze.
//!
//! To the whole-body controller it is something that the hands push and that
//! moves when they do, as the ball is under the feet. That its own weight pulls
//! it down makes the hands squeeze as hard as the friction they count on needs.
//! The arms have too few joints to lower the box and keep it level: the robot
//! crouches to set it down.

use g1_parkour::plant::{upright, Body, Plant, State};
use g1_parkour::vault::HANDS;
use g1_parkour::walk::GRAVITY_M_S2;
use rne_ecs::Entity;
use rne_math::{Mat3, Quat, Vec3};
use rne_physics::RigidBody;
use rne_wbc::{ContactPoint, FrameReference, FrameTask};

pub(crate) const NAME: &str = "box";
/// Its length ahead, height, and width between the hands.
pub(crate) const SIZE_M: Vec3 = Vec3::new(0.20, 0.15, 0.26);
/// Middle of a palm on its hand, but for the side, and how far to the side the
/// face of the hand is.
const PALM: Vec3 = Vec3::new(0.205, 0.0, 0.005);
const FACE_M: f64 = 0.03;
/// Half the length and height of the patch where a hand touches the box.
const PATCH_M: [f64; 2] = [0.035, 0.025];
/// Friction that the grip counts on; hands and box have 1.
const FRICTION: f64 = 0.4;
/// How a hand is kept from sliding on the box, and at it.
const SLIDING_S_INV: f64 = 40.0;
const PARTING_S_INV2: f64 = 200.0;
/// Most force of a hand on the box.
const MOST_N: f64 = 200.0;

/// The palm of a hand, on the hand.
pub(crate) fn palm(hand: usize) -> Vec3 {
    PALM + Vec3::Y * if hand == 0 { -FACE_M } else { FACE_M }
}

/// How fast the box is set down.
const LOWERS_M_S: f64 = 0.06;
/// It stands when it is so much higher than it should be by then.
const BORNE_M: f64 = 0.015;
/// How long the robot takes to rise again.
const RISES_S: f64 = 1.2;
/// How far the hands open when it stands, and in how long.
const OPENS_M: f64 = 0.09;
pub(crate) const OPENS_S: f64 = 0.5;

/// The robot's hold on the box.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Grip {
    pub(crate) entity: Entity,
    /// Where the palms are before the chest while they carry it.
    pub(crate) held: [Vec3; 2],
    /// When it is to be set down, and when it was.
    pub(crate) lowers_from_s: f64,
    pub(crate) let_go_s: Option<f64>,
    /// How high it was before it was set down.
    pub(crate) from_m: Option<f64>,
}

/// From 0 to 1 and how fast, for as much of the time.
fn ease(u: f64) -> (f64, f64) {
    let u = u.clamp(0.0, 1.0);
    (u * u * (3.0 - 2.0 * u), 6.0 * u * (1.0 - u))
}

impl Grip {
    /// Notices when something bears the box, `high_m` over the floor, and lets
    /// go of it.
    pub(crate) fn feel(&mut self, t: f64, high_m: f64) {
        if t < self.lowers_from_s || self.let_go_s.is_some() {
            return;
        }
        let from = *self.from_m.get_or_insert(high_m);
        if high_m - (from - self.crouch(t).0) > BORNE_M {
            self.let_go_s = Some(t);
        }
    }

    /// How far the robot is to crouch to set the box down, and how fast.
    pub(crate) fn crouch(&self, t: f64) -> (f64, f64) {
        let down = |t: f64| (t - self.lowers_from_s).max(0.0) * LOWERS_M_S;
        match self.let_go_s {
            None if t > self.lowers_from_s => (down(t), LOWERS_M_S),
            None => (0.0, 0.0),
            // The hands open first.
            Some(at) => {
                let (up, rising) = ease((t - at - OPENS_S) / RISES_S);
                (down(at) * (1.0 - up), -down(at) * rising / RISES_S)
            }
        }
    }

    /// Where the palms are to be from the chest, and how they are to move.
    fn palms(&self, t: f64) -> [(Vec3, Vec3); 2] {
        let since = self.let_go_s.map_or(0.0, |at| t - at);
        let (apart, parting) = ease(since / OPENS_S);
        [0, 1].map(|hand| {
            let out = Vec3::Z * if hand == 0 { -OPENS_M } else { OPENS_M };
            (self.held[hand] + out * apart, out * (parting / OPENS_S))
        })
    }

    /// Keeps the hands level and where they are to be before the chest.
    pub(crate) fn tasks(
        &self,
        body: &Body,
        state: &State,
        t: f64,
        yaw: f64,
        turning: f64,
    ) -> [FrameTask; 2] {
        let facing = Quat::from_rotation_y(yaw);
        let torso = &state.motions[body.link_index("torso_link")];
        let palms = self.palms(t);
        [0, 1].map(|hand| {
            let motion = &state.motions[body.link_index(HANDS[hand])];
            let (before, moving) = (facing * palms[hand].0, facing * palms[hand].1);
            let reference = FrameReference {
                position_m: torso.world_transform.translation + before,
                velocity_m_s: torso.linear_velocity_world_m_s
                    + (Vec3::Y * turning).cross(before)
                    + moving,
                acceleration_m_s2: Vec3::ZERO,
                rotation: facing * upright(),
                angular_velocity_rad_s: Vec3::Y * turning,
            };
            FrameTask::track(
                body.link(HANDS[hand]),
                palm(hand),
                motion,
                &reference,
                100.0,
                20.0,
                100.0,
            )
        })
    }
}

/// The box as it moves now.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Load {
    mass_kg: f64,
    pub(crate) middle: Vec3,
    pub(crate) rotation: Quat,
    velocity: Vec3,
    spin: Vec3,
}

/// A place where a hand pushes the box.
pub(crate) struct Touch {
    pub(crate) point: ContactPoint,
    pub(crate) at: Vec3,
    pub(crate) drift: Vec3,
    pub(crate) most_n: f64,
}

fn skew(a: Vec3) -> Mat3 {
    Mat3::from_cols(a.cross(Vec3::X), a.cross(Vec3::Y), a.cross(Vec3::Z))
}

impl Load {
    pub(crate) fn see(plant: &Plant, entity: Entity) -> Self {
        let body = plant.sim.world().get::<RigidBody>(entity).expect("box");
        let pose = plant.sim.named_transform(NAME).expect("box");
        Self {
            mass_kg: body.mass_kg,
            middle: pose.translation,
            rotation: pose.rotation,
            velocity: body.linear_velocity_m_s,
            spin: body.angular_velocity_rad_s,
        }
    }

    /// The robot's state with its center of mass that of both.
    pub(crate) fn with(&self, mut state: State, robot_kg: f64) -> State {
        let share = self.mass_kg / (robot_kg + self.mass_kg);
        state.com = state.com.lerp(self.middle, share);
        state.com_velocity = state.com_velocity.lerp(self.velocity, share);
        state
    }

    /// What a force on the robot at place `from` does to the box at `at`.
    pub(crate) fn mobility(&self, at: Vec3, from: Vec3) -> Mat3 {
        let square = SIZE_M * SIZE_M;
        let about = Vec3::new(
            square.y + square.z,
            square.x + square.z,
            square.x + square.y,
        );
        let ease = Vec3::ONE / (about * (self.mass_kg / 12.0));
        let turn = Mat3::from_quat(self.rotation);
        let ease = turn * Mat3::from_diagonal(ease) * turn.transpose();
        skew(at - self.middle) * ease * skew(from - self.middle)
            + Mat3::from_diagonal(Vec3::splat(-1.0 / self.mass_kg))
    }

    /// Where both hands push it.
    pub(crate) fn touches(&self, body: &Body, state: &State) -> Vec<Touch> {
        let mut touches = Vec::new();
        for (hand, name) in HANDS.into_iter().enumerate() {
            let motion = &state.motions[body.link_index(name)];
            let pose = motion.world_transform;
            let side = if hand == 0 { -1.0 } else { 1.0 };
            let out = self.rotation * Vec3::Z * side;
            // Where the palm's middle is on the face of the box.
            let palm_at = pose.translation + pose.rotation * palm(hand);
            let on = self.rotation.inverse() * (palm_at - self.middle);
            for (x, y) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)] {
                let on = Vec3::new(
                    on.x + x * PATCH_M[0],
                    on.y + y * PATCH_M[1],
                    side * 0.5 * SIZE_M.z,
                );
                let at = self.middle + self.rotation * on;
                let arm = at - pose.translation;
                let local = pose.rotation.inverse() * arm;
                let gap = local.y * side - FACE_M;
                let moves = motion.linear_velocity_world_m_s
                    + motion.angular_velocity_world_rad_s.cross(arm);
                let turned = self.rotation * on;
                let sliding = moves - self.velocity - self.spin.cross(turned);
                touches.push(Touch {
                    point: ContactPoint::with_normal(body.link(name), local, FRICTION, out),
                    at,
                    drift: Vec3::Y * -GRAVITY_M_S2 + self.spin.cross(self.spin.cross(turned))
                        - sliding * SLIDING_S_INV
                        - out * (gap * PARTING_S_INV2),
                    most_n: 0.25 * MOST_N,
                });
            }
        }
        touches
    }
}
