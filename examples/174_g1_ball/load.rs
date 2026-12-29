//! A box between the hands: nothing holds it but their squeeze.
//!
//! To the whole-body controller it is something that the hands push and that
//! moves when they do, as the ball is under the feet. That its own weight pulls
//! it down makes the hands squeeze as hard as the friction they count on needs.
//! The arms have too few joints to lower the box and keep it level: the robot
//! crouches to take it and to set it down. Nobody says what it weighs: the hands
//! bear more and more until it leaves the table, and from then on the arms' motors
//! tell it.

use crate::pose::arm;
use g1_parkour::plant::{upright, Body, Plant, State, CONTROL_HZ};
use g1_parkour::vault::HANDS;
use g1_parkour::walk::GRAVITY_M_S2;
use rne_dynamics::{frame_jacobian, gravity_torque, DenseMatrix};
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
const LOWERS_M_S: f64 = 0.08;
/// Something bears it when it is so much higher than it should be by then, and
/// that is the table when it is no higher than this over where it should stand.
const BORNE_M: f64 = 0.015;
const STANDS_M: f64 = 0.015;
/// Farther to the side of there it is lifted again.
const ASTRAY_M: f64 = 0.03;
/// How long the robot takes to crouch or to rise again at least, and for each
/// metre.
const RISES_S: f64 = 1.2;
const RISES_S_M: f64 = 12.0;

fn rises_s(deep_m: f64) -> f64 {
    RISES_S.max(RISES_S_M * deep_m)
}

/// How far the hands open when it stands, and in how long.
pub(crate) const OPENS_M: f64 = 0.09;
pub(crate) const OPENS_S: f64 = 0.5;
/// How long after it lets go the robot begins to rise.
const PARTS_S: f64 = 0.25;

/// How fast hands that should have the box go on inward, how far at most, and
/// how near they are when they have it.
const PRESSES_M_S: f64 = 0.08;
const PRESSES_M: f64 = 0.06;
const TOUCHES_M: f64 = 0.014;
/// How fast the robot crouches more or less to have its palms as high as the
/// box's middle, and how near to that they must be to take it.
const LEVELS_S_INV: f64 = 2.0;
const LEVEL_M: f64 = 0.012;
/// How fast the hands bear more until the box leaves the table or they bear so
/// much that rising will lift it, how high tells the first, and what they bear at
/// most.
const BEARS_KG_S: f64 = 4.0;
const LEAVES_M: f64 = 0.006;
const ENOUGH_KG: f64 = 3.0;
const MOST_KG: f64 = 5.0;
/// Over how long what the arms' motors do tells the weight, and how high the box
/// must be over the table for that.
const WEIGHS_S: f64 = 1.0;
const CLEAR_M: f64 = 0.02;
/// As light as the box may be to the controller, whatever it weighs.
const LEAST_KG: f64 = 0.5;

/// The robot's hold on the box.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Grip {
    pub(crate) entity: Entity,
    /// Where the palms are before the chest while they carry it.
    pub(crate) held: [Vec3; 2],
    /// How far the robot crouches to take it, when the hands close, when they
    /// have it, and how far from `held` that was.
    pub(crate) low_m: f64,
    pub(crate) closes_from_s: f64,
    pub(crate) taken_s: Option<f64>,
    off: Vec3,
    /// What the box seems to weigh, how high it was on the table, and when it
    /// left that.
    pub(crate) kg: f64,
    rested_m: f64,
    pub(crate) lifted_s: Option<f64>,
    /// Whether it was well over the table since, and what the arms' motors bear
    /// now.
    clear: bool,
    pub(crate) borne_kg: Option<f64>,
    /// When it is to be set down, and when it was.
    pub(crate) lowers_from_s: f64,
    pub(crate) let_go_s: Option<f64>,
    /// Where it is to stand, and whether it goes there however far off it is.
    pub(crate) place: Vec3,
    pub(crate) at_last: bool,
    /// How high it was before it was set down, how far the robot has crouched for
    /// that, and how fast it does.
    from_m: Option<f64>,
    down_m: f64,
    sinks_m_s: f64,
}

/// From 0 to 1 and how fast, for as much of the time.
fn ease(u: f64) -> (f64, f64) {
    let u = u.clamp(0.0, 1.0);
    (u * u * (3.0 - 2.0 * u), 6.0 * u * (1.0 - u))
}

impl Grip {
    /// A hold on the box that is yet to be taken, `low_m` under where it is
    /// carried.
    pub(crate) fn new(entity: Entity, held: [Vec3; 2], low_m: f64) -> Self {
        Self {
            entity,
            held,
            low_m,
            closes_from_s: f64::INFINITY,
            taken_s: None,
            off: Vec3::ZERO,
            kg: 0.0,
            rested_m: 0.0,
            lifted_s: None,
            clear: false,
            borne_kg: None,
            lowers_from_s: f64::INFINITY,
            let_go_s: None,
            place: Vec3::ZERO,
            at_last: false,
            from_m: None,
            down_m: 0.0,
            sinks_m_s: 0.0,
        }
    }

    /// Whether the hands have the box.
    pub(crate) fn has(&self) -> bool {
        self.taken_s.is_some() && self.let_go_s.is_none()
    }

    /// Finds out what the box weighs: what the hands bear when it leaves the
    /// table, and then what the arms' motors do.
    fn weigh(&mut self, t: f64, load: &Load) {
        let risen = load.middle.y - self.rested_m;
        if self.lifted_s.is_none() {
            self.kg += BEARS_KG_S / CONTROL_HZ;
            if risen > LEAVES_M || self.kg > ENOUGH_KG {
                self.lifted_s = Some(t);
            }
        }
        // While the table bears a part, the motors do not tell the whole.
        self.clear |= risen > CLEAR_M;
        let free = self.clear && t < self.lowers_from_s;
        if let Some(borne) = self.borne_kg.filter(|_| free) {
            self.kg += (borne - self.kg) / (WEIGHS_S * CONTROL_HZ);
        }
        self.kg = self.kg.clamp(0.0, MOST_KG);
    }

    /// Notices when both hands are at the box, and later when something bears
    /// it, to let go of it.
    pub(crate) fn feel(&mut self, t: f64, body: &Body, state: &State, load: &Load, yaw: f64) {
        if self.taken_s.is_none() && t > self.closes_from_s {
            let palms = [0, 1].map(|hand| load.palm_at(body, state, hand));
            let near = |hand: usize| {
                let side = if hand == 0 { -1.0 } else { 1.0 };
                palms[hand].z * side - 0.5 * SIZE_M.z < TOUCHES_M
            };
            let high_m = 0.5 * (palms[0].y + palms[1].y);
            self.low_m += LEVELS_S_INV * high_m / CONTROL_HZ;
            if near(0) && near(1) && high_m.abs() < LEVEL_M {
                let torso = &state.motions[body.link_index("torso_link")].world_transform;
                let turn = Quat::from_rotation_y(-yaw);
                let middle = load.middle + load.rotation * ((palms[0] + palms[1]) * 0.5);
                self.taken_s = Some(t);
                self.rested_m = load.middle.y;
                self.off =
                    turn * (middle - torso.translation) - (self.held[0] + self.held[1]) * 0.5;
            }
        }
        if !self.has() {
            return;
        }
        self.weigh(t, load);
        if t < self.lowers_from_s {
            return;
        }
        self.lower(t, load);
    }

    /// Goes on to set the box down, and lets go of it when it stands; lifts it
    /// again if it came down too far from its place.
    fn lower(&mut self, t: f64, load: &Load) {
        let from = *self.from_m.get_or_insert(load.middle.y);
        let off = load.middle - self.place;
        let astray = off.x.hypot(off.z) > ASTRAY_M && !self.at_last;
        let borne = load.middle.y - (from - self.down_m) > BORNE_M;
        if self.sinks_m_s < 0.0 || (borne && astray) {
            self.sinks_m_s = -LOWERS_M_S;
            if self.down_m <= 0.0 {
                (self.down_m, self.sinks_m_s) = (0.0, 0.0);
                self.from_m = None;
                self.lowers_from_s = f64::INFINITY;
            }
        } else if borne && off.y < STANDS_M {
            self.let_go_s = Some(t);
            self.sinks_m_s = 0.0;
        } else {
            // It waits for a box that was thrown up.
            self.sinks_m_s = if borne { 0.0 } else { LOWERS_M_S };
        }
        self.down_m += self.sinks_m_s / CONTROL_HZ;
    }

    /// How far the robot is to crouch to take the box or to set it down, and
    /// how fast.
    pub(crate) fn crouch(&self, t: f64) -> (f64, f64) {
        if t < self.lowers_from_s {
            let seconds = rises_s(self.low_m);
            let (down, sinking) = ease((t - self.closes_from_s) / seconds + 1.0);
            let lifted = self.lifted_s.unwrap_or(f64::INFINITY);
            let (up, rising) = ease((t - lifted) / seconds);
            return (
                self.low_m * (down - up),
                self.low_m * (sinking - rising) / seconds,
            );
        }
        let down = self.down_m;
        self.let_go_s.map_or((down, self.sinks_m_s), |at| {
            // The hands let go first.
            let seconds = rises_s(down);
            let (up, rising) = ease((t - at - PARTS_S) / seconds);
            (down * (1.0 - up), -down * rising / seconds)
        })
    }

    /// When the robot stands upright again after it let go of the box.
    pub(crate) fn upright_s(&self) -> Option<f64> {
        let risen = PARTS_S + rises_s(self.down_m);
        self.let_go_s.map(|at| at + risen)
    }

    /// Where the palms are to be from the chest, and how they are to move.
    fn palms(&self, t: f64) -> [(Vec3, Vec3); 2] {
        let (apart, parting) = match (self.taken_s, self.let_go_s) {
            (None, _) => (1.0, 0.0),
            (_, None) => (0.0, 0.0),
            (_, Some(at)) => ease((t - at) / OPENS_S),
        };
        let since = self.lifted_s.map_or(0.0, |at| t - at);
        let (home, homing) = ease(since / RISES_S);
        [0, 1].map(|hand| {
            let out = Vec3::Z * if hand == 0 { -OPENS_M } else { OPENS_M };
            (
                self.held[hand] + self.off * (1.0 - home) + out * apart,
                out * (parting / OPENS_S) - self.off * (homing / RISES_S),
            )
        })
    }

    /// Keeps the hands level and where they are to be before the chest.
    pub(crate) fn tasks(
        &self,
        body: &Body,
        state: &State,
        load: &Load,
        t: f64,
        yaw: f64,
        turning: f64,
    ) -> [FrameTask; 2] {
        let facing = Quat::from_rotation_y(yaw);
        let torso = &state.motions[body.link_index("torso_link")];
        let palms = self.palms(t);
        // Closing hands go for the box, wherever it is before the chest.
        let closing = match self.taken_s {
            None => ease((t - self.closes_from_s) / OPENS_S),
            Some(_) => (0.0, 0.0),
        };
        [0, 1].map(|hand| {
            let motion = &state.motions[body.link_index(HANDS[hand])];
            let (before, moving) = (facing * palms[hand].0, facing * palms[hand].1);
            let mut position_m = torso.world_transform.translation + before;
            let mut velocity_m_s =
                torso.linear_velocity_world_m_s + (Vec3::Y * turning).cross(before) + moving;
            if closing.0 > 0.0 {
                let side = if hand == 0 { -1.0 } else { 1.0 };
                let late = (t - self.closes_from_s - OPENS_S).max(0.0);
                let inside = (PRESSES_M_S * late).min(PRESSES_M);
                let face = Vec3::Z * (side * (0.5 * SIZE_M.z - inside));
                let to = load.middle + load.rotation * face;
                velocity_m_s =
                    velocity_m_s * (1.0 - closing.0) + (to - position_m) * (closing.1 / OPENS_S);
                position_m = position_m.lerp(to, closing.0);
            }
            let reference = FrameReference {
                position_m,
                velocity_m_s,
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
    /// What it seems to weigh, and to resist being moved with.
    kg: f64,
    inert_kg: f64,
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
    pub(crate) fn see(plant: &Plant, entity: Entity, kg: f64) -> Self {
        let body = plant.sim.world().get::<RigidBody>(entity).expect("box");
        let pose = plant.sim.named_transform(NAME).expect("box");
        Self {
            kg,
            inert_kg: kg.max(LEAST_KG),
            middle: pose.translation,
            rotation: pose.rotation,
            velocity: body.linear_velocity_m_s,
            spin: body.angular_velocity_rad_s,
        }
    }

    /// The robot's state with its center of mass that of both.
    pub(crate) fn with(&self, mut state: State, robot_kg: f64) -> State {
        let share = self.kg / (robot_kg + self.kg);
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
        let ease = Vec3::ONE / (about * (self.inert_kg / 12.0));
        let turn = Mat3::from_quat(self.rotation);
        let ease = turn * Mat3::from_diagonal(ease) * turn.transpose();
        skew(at - self.middle) * ease * skew(from - self.middle)
            + Mat3::from_diagonal(Vec3::splat(-1.0 / self.inert_kg))
    }

    /// Where a palm is on the box.
    fn palm_at(&self, body: &Body, state: &State, hand: usize) -> Vec3 {
        let pose = state.motions[body.link_index(HANDS[hand])].world_transform;
        let at = pose.translation + pose.rotation * palm(hand);
        self.rotation.inverse() * (at - self.middle)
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
            let on = self.palm_at(body, state, hand);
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
                    drift: Vec3::Y * (-GRAVITY_M_S2 * self.kg / self.inert_kg)
                        + self.spin.cross(self.spin.cross(turned))
                        - sliding * SLIDING_S_INV
                        - out * (gap * PARTING_S_INV2),
                    most_n: 0.25 * MOST_N,
                });
            }
        }
        touches
    }
}

/// The mass that the arms bear with their hands: what their motors do more than
/// for the arms alone, if nothing speeds up.
pub(crate) fn borne_kg(body: &Body, state: &State, torque_nm: &[f64]) -> f64 {
    let alone = gravity_torque(&body.model, &state.q).expect("gravity");
    let up = |(hand, side): (usize, &str)| {
        let link = body.link(HANDS[hand]);
        let reach = frame_jacobian(&body.model, &state.q, link, palm(hand)).expect("a hand");
        let arm = arm(body, side);
        let mut square = DenseMatrix::zeros(3, 3);
        let mut pull = [0.0; 3];
        for dof in arm {
            for (row, pull) in pull.iter_mut().enumerate() {
                let to = reach.get(row, dof);
                *pull += to * (torque_nm[dof - 6] - alone[dof]);
                for other in 0..3 {
                    square.set(
                        row,
                        other,
                        square.get(row, other) + to * reach.get(other, dof),
                    );
                }
            }
        }
        square.solve(&pull).map_or(0.0, |force| force[1])
    };
    ["left", "right"]
        .into_iter()
        .enumerate()
        .map(up)
        .sum::<f64>()
        / GRAVITY_M_S2
}
