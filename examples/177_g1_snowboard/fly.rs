//! In the air: no force from outside but its weight and the wind. It moves its
//! legs and the board against its trunk, and turns as fast as it left the
//! snow; how much it tucks decides how far around it gets.

use crate::course::Course;
use crate::pose;
use crate::rider::{facing, Rider, STANCE_M, THICK_M, THINKS_HZ};
use crate::snow::{self, Board, WIDTH_M};
use g1_parkour::plant::{Body, State};
use g1_parkour::walk::{hold_rotation, FEET, GRAVITY_M_S2, SOLE_MIDDLE};
use rne_math::{Mat3, Vec3};
use rne_wbc::{
    ContactPoint, FrameReference, FrameTask, MovingSupport, PostureTask, WholeBodyProblem,
};

/// How a jump is flown.
struct Manner {
    /// So long before the landing the legs stretch out for it.
    opens_s: f64,
    /// How far behind the center of mass the board is to be.
    behind_m: f64,
    /// How stiffly the board is put under it, and what that counts for.
    gain: f64,
    weight: f64,
}

const STRAIGHT: Manner = Manner {
    opens_s: 0.35,
    behind_m: 0.0,
    gain: 120.0,
    weight: 200.0,
};
const FLIP: Manner = Manner {
    opens_s: 0.164,
    behind_m: 0.061,
    gain: 366.0,
    weight: 1000.0,
};
/// Height of the center of mass over the soles in a flip: tucked and
/// stretched.
const TUCK_M: (f64, f64) = (0.4, 0.66);
/// How high the center of mass is over the snow when it lands.
const LANDS_M: f64 = 0.6;
/// What the landing itself still turns it.
const SHORT_RAD: f64 = 0.314;
/// How far forward the trunk bends when it is tucked all the way: with the
/// knees at the chest it cannot sit up straight.
const BENDS: f64 = 0.132;
/// How stiffly the trunk is held, and what that counts for.
const TRUNK: (f64, f64) = (144.0, 44.4);

/// Where the board comes down, how fast, and when. The center of mass tells,
/// since the board itself goes around it.
fn comes_down(state: &State, course: &Course) -> (Vec3, Vec3, f64) {
    const STEP_S: f64 = 0.005;
    let (mut at, mut velocity, mut left_s) = (state.com, state.com_velocity, 0.0);
    while (at.y - course.height(at.x)) * course.normal(at.x).y > LANDS_M && left_s < 3.0 {
        velocity += Vec3::NEG_Y * GRAVITY_M_S2 * STEP_S;
        at += velocity * STEP_S;
        left_s += STEP_S;
    }
    (at - course.normal(at.x) * LANDS_M, velocity, left_s)
}

/// How the board is to be turned, and how fast.
struct Attitude {
    ahead: Vec3,
    normal: Vec3,
    aside: Vec3,
    spin: Vec3,
}

impl Rider {
    /// The torques while it is in the air.
    pub(crate) fn fly(
        &mut self,
        state: &State,
        board: &Board,
        course: &Course,
    ) -> Option<Vec<f64>> {
        let gravity = Vec3::NEG_Y * GRAVITY_M_S2;
        let manner = if self.flips { FLIP } else { STRAIGHT };
        let (at, velocity, left_s) = comes_down(state, course);
        // The board as it is to lie on the snow there, along the way it goes.
        let normal = course.normal(at.x);
        let nose = board.turned * Vec3::X;
        let along = velocity - normal * velocity.dot(normal);
        let along = if along.dot(nose) < 0.0 { -along } else { along };
        let ahead = along.normalize();
        let mut hold = Attitude {
            ahead,
            normal,
            aside: ahead.cross(normal),
            spin: Vec3::ZERO,
        };
        let opens = left_s <= manner.opens_s;
        if self.flips {
            hold = self.flip(state, board, course, (normal, velocity, left_s));
        }
        let body = &self.plant.bodies[0];
        let mut frames = Vec::new();
        for (name, along) in FEET.iter().zip([STANCE_M, -STANCE_M]) {
            let link = body.link_index(name);
            let tall = if opens { 0.63 } else { self.tall };
            let under = hold.ahead * (along + manner.behind_m) - hold.normal * (tall - THICK_M);
            let mut task = FrameTask::track(
                body.model.link_entity(link).expect("link"),
                SOLE_MIDDLE,
                &state.motions[link],
                &FrameReference {
                    position_m: state.com + under,
                    velocity_m_s: state.com_velocity + hold.spin.cross(under),
                    acceleration_m_s2: gravity + hold.spin.cross(hold.spin.cross(under)),
                    rotation: facing(hold.aside, hold.normal),
                    angular_velocity_rad_s: hold.spin,
                },
                manner.gain,
                2.0 * manner.gain.sqrt(),
                200.0,
            );
            task.linear_weight = manner.weight;
            frames.push(task);
        }
        // The trunk stays upright, or in the plane of the flip.
        let torso = body.link_index("torso_link");
        let motion = &state.motions[torso];
        let front = motion.world_transform.rotation * Vec3::X;
        let whirls = motion.angular_velocity_world_rad_s;
        let mut up = Vec3::Y;
        if left_s < manner.opens_s {
            up = up.lerp(hold.normal, 0.5).normalize();
        }
        let mut around = up * whirls.dot(up);
        if self.flips {
            let now = motion.world_transform.rotation * Vec3::Z;
            let tucks = if opens { 0.0 } else { (0.62 - self.tall) / 0.2 };
            let bends = BENDS * tucks.clamp(0.0, 1.0);
            up = (now - hold.aside * now.dot(hold.aside)).normalize();
            up = (up + hold.aside * bends).normalize();
            around += hold.aside * whirls.dot(hold.aside);
        }
        // It faces the side that the feet point to: the waist alone would let it
        // twist around.
        let toes = board.turned * Vec3::Z;
        let faces = (toes - up * toes.dot(up)).normalize();
        frames.push(hold_rotation(
            body,
            torso,
            motion,
            facing(faces, up),
            around,
            TRUNK.0,
            TRUNK.1,
        ));
        // It comes down looking to where it looks now, and in no turn.
        let looks = hold.normal.cross(front);
        self.looks = (looks - hold.normal * looks.dot(hold.normal)).normalize();
        self.share = 0.0;
        let factor = |name: &String| if pose::of_leg(name) { 0.05 } else { 1.0 };
        let factors: Vec<f64> = body.joints.iter().map(factor).collect();
        let mut arms = self.stand.clone();
        if self.flips && left_s > 0.3 {
            for (angle, name) in arms.iter_mut().zip(&body.joints) {
                *angle = pose::tucked(name).unwrap_or(*angle);
            }
        }
        let posture = PostureTask {
            desired_joint_positions: arms,
            desired_joint_velocities: None,
            desired_joint_accelerations: None,
            position_gain_s_inv2: 80.0,
            velocity_gain_s_inv: 16.0,
        };
        let carried = Carried::new(state, board, body);
        let support = MovingSupport {
            drift_m_s2: &carried.drift,
            mobility: &carried.mobility,
            task: None,
        };
        let problem = WholeBodyProblem {
            contacts: &carried.contacts,
            posture: Some(&posture),
            frames: &frames,
            support: Some(&support),
            posture_joint_factors: Some(&factors),
            joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
            ..WholeBodyProblem::default()
        };
        self.flier
            .solve_problem(&body.model, &state.q, &state.qd, &problem)
            .ok()
            .map(|solution| solution.joint_torque_nm)
    }

    /// Over backwards, in the plane that it flies in: the board goes around
    /// with the trunk, as fast as the momentum allows, until it opens.
    fn flip(
        &mut self,
        state: &State,
        board: &Board,
        course: &Course,
        (normal, velocity, left_s): (Vec3, Vec3, f64),
    ) -> Attitude {
        let torso = self.plant.bodies[0].link_index("torso_link");
        let nose = board.turned * Vec3::X;
        let forth = Vec3::new(velocity.x, 0.0, velocity.z).normalize();
        let axis = forth.cross(Vec3::Y);
        self.spun += board.spin.dot(axis) / THINKS_HZ;
        let lands = -(normal.dot(forth) / normal.y).atan();
        let far = std::f64::consts::TAU + lands - self.spun - SHORT_RAD;
        let (momentum, inertia) = self.whirl(state, board, axis);
        let up = state.motions[torso].world_transform.rotation * Vec3::Z;
        let own = nose.y.atan2(nose.dot(forth));
        let mut angle = (-up.dot(forth)).atan2(up.y);
        let mut spin = Vec3::ZERO;
        if left_s > FLIP.opens_s {
            // Tucked just so much that it comes around in time.
            let needs = momentum * left_s.max(0.05) / far.max(0.05);
            self.tall = (self.tall + (needs - inertia) / THINKS_HZ).clamp(TUCK_M.0, TUCK_M.1);
            spin = axis * (momentum / inertia);
        } else {
            angle = lands;
        }
        if course.past_lip(board.at.x, 0.6) {
            // The tail still lies on the snow: it would push the wrong way.
            angle = own;
            spin = Vec3::ZERO;
            self.tall = 0.56;
        }
        let by = (angle - own).sin().atan2((angle - own).cos());
        let by = by.clamp(-0.6, 0.6) + own;
        let ahead = forth * by.cos() + Vec3::Y * by.sin();
        Attitude {
            ahead,
            normal: axis.cross(ahead),
            aside: axis,
            spin,
        }
    }
}

/// The board as something that hangs from the feet.
struct Carried {
    contacts: Vec<ContactPoint>,
    drift: Vec<Vec3>,
    mobility: Vec<Mat3>,
}

impl Carried {
    fn new(state: &State, board: &Board, body: &Body) -> Self {
        let turned = board.turned;
        let (mut contacts, mut arms) = (Vec::new(), Vec::new());
        for (name, along) in FEET.iter().zip([STANCE_M, -STANCE_M]) {
            let pose = state.motions[body.link_index(name)].world_transform;
            for (x, z) in [(-0.06, -0.05), (-0.06, 0.05), (0.06, -0.05), (0.06, 0.05)] {
                let arm = turned * Vec3::new(along + x, THICK_M, z);
                let local = pose.rotation.inverse() * (board.at + arm - pose.translation);
                let link = body.link(name);
                contacts.push(ContactPoint::with_normal(
                    link,
                    local,
                    1.0,
                    turned * Vec3::Y,
                ));
                arms.push(arm);
            }
        }
        let axes = Mat3::from_quat(turned);
        let (long, wide) = (snow::LENGTH_M.powi(2), WIDTH_M.powi(2));
        let inertia = Vec3::new(wide, long + wide, long) * (snow::MASS_KG / 12.0);
        let eases = axes * Mat3::from_diagonal(inertia.recip()) * axes.transpose();
        let mut mobility = Vec::new();
        for arm in &arms {
            for other in &arms {
                let column =
                    |axis: Vec3| -(axis / snow::MASS_KG + (eases * other.cross(axis)).cross(*arm));
                mobility.push(Mat3::from_cols(
                    column(Vec3::X),
                    column(Vec3::Y),
                    column(Vec3::Z),
                ));
            }
        }
        let gravity = Vec3::NEG_Y * GRAVITY_M_S2;
        let drift = arms
            .iter()
            .map(|arm| gravity + board.spin.cross(board.spin.cross(*arm)))
            .collect();
        Self {
            contacts,
            drift,
            mobility,
        }
    }
}
