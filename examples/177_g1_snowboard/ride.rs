//! On the snow: turns, balance, and the swing that starts a flip.
//!
//! The board cannot be pushed sideways or turned at will. It is tilted, and
//! then runs in a circle; the robot leans into that circle as far as it needs
//! to, and it balances with where on the board's width it stands.

use crate::course::Course;
use crate::pose;
use crate::rider::{facing, Guide, Rider, STANCE_M, TALL_M, THINKS_HZ};
use crate::snow::{self, Board, SIDECUT_M, WIDTH_M};
use g1_parkour::plant::{Body, State};
use g1_parkour::walk::{hold_rotation, FEET, GRAVITY_M_S2};
use rne_math::{Mat3, Quat, Vec3};
use rne_wbc::{ComTask, ContactPoint, MovingSupport, PostureTask, SupportTask, WholeBodyProblem};

/// Where it turns to and fro, and how far across the slope it then heads.
const TURNS_M: (f64, f64) = (8.0, 88.0);
const HEADS_RAD: f64 = 0.25;
/// Of the tightest turn that its edges are cut for.
const TURN_SHARE: f64 = 0.75;
/// How far across the slope a player can head, where it can steer, and how far
/// from the middle of the slope it is turned back. The way to the jumps it
/// goes straight, whatever the player says: it needs all of that to come to
/// rest over its board.
pub const PLAYER_HEADS_RAD: f64 = 0.28;
pub const PLAYER_M: (f64, f64) = (6.0, 94.0);
const EDGE_M: f64 = 7.0;
const FADES_M: f64 = 14.0;
/// Time to go over from one turn to the next.
const TURN_S: f64 = 0.5;
/// So many control steps after the first landing the edges are put in only so
/// far beyond what the balance needs at rest.
const CATCHES: u64 = 300;
const CAREFUL_RAD: f64 = 0.08;
/// The part of the board's width that it stands on for sure.
const EDGE_SHARE: f64 = 0.8;
/// What the robot weighs.
const BODY_KG: f64 = 34.0;
/// How long the drag of the snow on the board is smoothed.
const FEELS_S: f64 = 0.03;
/// What it counts for that the board goes along with the body.
const FOLLOWS: f64 = 1000.0;
/// How many times harder than by its weight alone the board is to turn on the
/// snow, which holds its edge.
const HOLDS: f64 = 5.0;
/// What the trunk's attitude counts for: as it rides, and in the swing of a flip.
const TRUNK: (f64, f64) = (200.0, 182.0);
/// How stiffly the trunk comes up from a flip, what that counts for, and for so
/// many control steps after the landing.
const RISES: (f64, f64, u64) = (115.0, 315.0, 250);
/// Angular momentum with which it leaves the lip of a straight jump: forward,
/// so that it comes down along the slope.
const NODS: f64 = -3.165;
/// How far the trunk leans forward before a flip and back at its start, from
/// when on, and the time for the swing.
const LEANS_RAD: (f64, f64) = (0.595, 0.697);
const LEAN_FROM_S: f64 = 1.2;
const SWING_S: f64 = 0.353;
/// How far before the board's middle the weight is to be, at speed: like a dart
/// it then follows its nose.
const BEFORE_M: f64 = 0.065;
/// The angular momentum to leave the lip with for a flip, and how much less it
/// is each second before that, in N m s and N m.
const WHIRL: (f64, f64) = (17.54, 43.0);

/// The directions on the snow, and the board and the body in them.
struct Stand {
    gravity: Vec3,
    /// Out of the snow, along the board, and across it.
    normal: Vec3,
    ahead: Vec3,
    aside: Vec3,
    /// Of the board, about its length.
    tilt: f64,
    speed: f64,
    /// Of the center of mass from the board, across it and above it.
    c: f64,
    dc: f64,
    tall: f64,
    moves: Vec3,
    /// What presses it to the snow, as an acceleration.
    press: f64,
}

impl Stand {
    fn new(state: &State, board: &Board, course: &Course) -> Self {
        let gravity = Vec3::NEG_Y * GRAVITY_M_S2;
        let normal = course.normal(board.at.x);
        let nose = board.turned * Vec3::X;
        let ahead = (nose - normal * nose.dot(normal)).normalize();
        let aside = ahead.cross(normal);
        let up = board.turned * Vec3::Y;
        let over = state.com - board.at;
        let moves = state.com_velocity - board.velocity;
        Self {
            gravity,
            normal,
            ahead,
            aside,
            tilt: up.dot(aside).atan2(up.dot(normal)),
            speed: board.velocity.dot(ahead).max(0.0),
            c: over.dot(aside),
            dc: moves.dot(aside),
            tall: over.dot(normal).max(0.3),
            moves,
            press: -gravity.dot(normal)
                + course.curve(board.at.x) * board.velocity.length_squared(),
        }
    }
}

/// How the board is to be held.
struct Hold {
    /// Its tilt about its length.
    edge: f64,
    /// Where across it the robot presses.
    push: f64,
    /// Where across it the center of mass is to be.
    lean: f64,
    /// How fast its turning is to grow.
    turns: f64,
    /// How the snow slows it.
    drags: f64,
}

impl Rider {
    /// The torques while the snow holds it.
    pub(crate) fn ride(
        &mut self,
        state: &State,
        board: &Board,
        course: &Course,
    ) -> Option<Vec<f64>> {
        let stand = Stand::new(state, board, course);
        let Stand {
            normal,
            ahead,
            aside,
            speed,
            tall,
            ..
        } = stand;
        let snow = snow::hold(board, course);
        let feels = snow.force.dot(ahead) / snow::MASS_KG;
        self.feels += (feels - self.feels) / (FEELS_S * THINKS_HZ);
        let mut hold = self.steer(&stand, board, course);
        hold.drags = self.feels;
        let bends = course.curve(board.at.x) * speed;
        let body = &self.plant.bodies[0];
        // The board and with it the feet.
        let base = Quat::from_mat3(&Mat3::from_cols(ahead, normal, aside));
        let turned = base * Quat::from_rotation_x(hold.edge);
        let rate = normal * board.spin.dot(normal) + aside * bends;
        let mut frames = Vec::new();
        for name in FEET {
            let gain: f64 = 900.0;
            let rate = rate + normal * (hold.turns / (2.0 * gain.sqrt()));
            let link = body.link_index(name);
            let foot = facing(turned * Vec3::Z, turned * Vec3::Y);
            let motion = &state.motions[link];
            frames.push(hold_rotation(body, link, motion, foot, rate, gain, 1.0e3));
        }
        // The trunk stands on the board and looks to its side. It is slow to
        // follow, since the board's turns are not its own.
        let stands = (normal * tall + aside * hold.lean * 0.5).normalize();
        if self.looks == Vec3::ZERO {
            self.looks = ahead;
        }
        let follows = (ahead - self.looks) / 0.2;
        self.looks = (self.looks + follows / THINKS_HZ).normalize();
        let rate = self.looks.cross(follows) + aside * bends;
        let trunk = facing(self.looks.cross(normal), stands);
        let next = course.to_lip(board.at.x);
        let high = next.filter(|(lip, _)| course.flips.contains(lip));
        let high_s = high.map_or(f64::INFINITY, |(_, left_m)| left_m / speed.max(1.0));
        match self.guide {
            Guide::Course => self.flips = high.is_some(),
            Guide::Player { flip, .. } => {
                if high_s > LEAN_FROM_S {
                    self.flips = flip && high.is_some();
                }
            }
        }
        self.spun = (board.turned * Vec3::X).y.asin();
        self.tall = 0.56;
        let left_s = if self.flips { high_s } else { f64::INFINITY };
        let (mut tips, mut tipping, mut tipped) = tip(left_s);
        let lip_s = next.map_or(f64::INFINITY, |(_, left_m)| left_m / speed.max(1.0));
        if !self.flips && lip_s < SWING_S {
            // Just so much forward that it comes down along the slope.
            let (has, inertia) = self.whirl(state, board, aside);
            let t = SWING_S - lip_s;
            tipped = NODS / inertia / SWING_S;
            tips = 0.5 * tipped * t * t;
            tipping = tipped * t + 6.0 * (NODS * t / SWING_S - has) / inertia;
        }
        if left_s < SWING_S {
            // More or less of a swing, so that it turns as fast as planned.
            let (has, inertia) = self.whirl(state, board, aside);
            tipping += 6.0 * (WHIRL.0 - WHIRL.1 * left_s - has) / inertia;
        }
        let after = next.is_none();
        let fresh = after && self.rides < RISES.2;
        for (link, share) in [(0, 0.4), (body.link_index("torso_link"), 1.0)] {
            let gain: f64 = if fresh { RISES.0 } else { 150.0 };
            let trunk = Quat::from_axis_angle(aside, tips * share) * trunk;
            let leads = tipping + tipped / (2.0 * gain.sqrt());
            let rate = rate + aside * (share * leads);
            let weight = if fresh {
                RISES.1
            } else if tips == 0.0 {
                TRUNK.0
            } else {
                TRUNK.1
            };
            let motion = &state.motions[link];
            frames.push(hold_rotation(body, link, motion, trunk, rate, gain, weight));
        }
        let mut ground = Ground::new(&stand, &hold, board, course, state, body);
        let shift = Shift {
            back_m: -BEFORE_M * ((speed - 2.0) / 6.0).clamp(0.0, 1.0),
            gains: if after { (12.0, 4.0) } else { (20.0, 5.0) },
        };
        // The board is to go as the body does, and to come back under it.
        let wanted = carries(&stand, &hold, state, board, &shift).dot(ahead);
        let back = (glide(&stand, board) - wanted) * BODY_KG / snow::MASS_KG;
        ground.follows = glide(&stand, board) + back - ground.glides;
        let com = ComTask {
            desired_position_m: state.com,
            desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: carries(&stand, &hold, state, board, &shift),
            position_gain_s_inv2: 0.0,
            velocity_gain_s_inv: 0.0,
        };
        let factor = |name: &String| pose::keeps(name);
        let factors: Vec<f64> = body.joints.iter().map(factor).collect();
        let posture = PostureTask {
            desired_joint_positions: self.stand.clone(),
            desired_joint_velocities: None,
            desired_joint_accelerations: None,
            position_gain_s_inv2: 60.0,
            velocity_gain_s_inv: 15.0,
        };
        let support = MovingSupport {
            drift_m_s2: &ground.drift,
            mobility: &ground.mobility,
            task: Some(SupportTask {
                per_force: &ground.along,
                acceleration_m_s2: ahead * ground.follows,
                weight: FOLLOWS,
            }),
        };
        let problem = WholeBodyProblem {
            contacts: &ground.contacts,
            com: Some(&com),
            posture: Some(&posture),
            frames: &frames,
            support: Some(&support),
            posture_joint_factors: Some(&factors),
            joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
            ..WholeBodyProblem::default()
        };
        self.controller
            .solve_problem(&body.model, &state.q, &state.qd, &problem)
            .ok()
            .map(|solution| solution.joint_torque_nm)
    }

    /// How to hold the board so that it goes where it is to go, and stays
    /// under the robot.
    fn steer(&mut self, stand: &Stand, board: &Board, course: &Course) -> Hold {
        let Stand {
            gravity,
            normal,
            aside,
            tilt,
            speed,
            c,
            dc,
            tall,
            press,
            ..
        } = *stand;
        // Turns to and fro, each until it heads far enough across the slope.
        let velocity = board.velocity;
        let carve = (speed * speed / SIDECUT_M).max(0.01);
        let heads = velocity.z.atan2(velocity.x.max(0.1));
        // Straight down.
        let straight =
            (-heads * speed / carve).clamp(-0.9, 0.9) * f64::from(u8::from(board.at.x > 3.0));
        let wanted = if let Guide::Player { steer, .. } = self.guide {
            // It heads as far across as it is told, but comes back from the
            // edge of the slope.
            let out = (board.at.z.abs() - EDGE_M).max(0.0) * board.at.z.signum() * 0.1;
            // Less and less of it toward the end, so that it comes out straight.
            let left = ((PLAYER_M.1 - board.at.x) / FADES_M).clamp(0.0, 1.0);
            let to = steer.clamp(-1.0, 1.0) * PLAYER_HEADS_RAD * left - out;
            if (PLAYER_M.0..PLAYER_M.1).contains(&board.at.x) {
                (3.0 * (to - heads) * speed / carve).clamp(-TURN_SHARE, TURN_SHARE)
            } else {
                straight
            }
        } else if board.at.x > TURNS_M.0 && board.at.x < TURNS_M.1 {
            if self.aim == 0.0 {
                self.aim = 1.0;
            }
            // Sooner on the side where it already is.
            let far = HEADS_RAD - 0.05 * board.at.z * self.aim;
            if heads * self.aim > far {
                self.aim = -self.aim;
                self.turned += 1;
            }
            self.aim * TURN_SHARE
        } else {
            straight
        };
        self.share += (wanted - self.share) / (TURN_S * THINKS_HZ);
        let turn = self.share * carve;
        let half = 0.5 * WIDTH_M;
        let lean = tall * (turn - gravity.dot(aside)) / press + self.share * half * EDGE_SHARE;
        // What is to push it back sideways: first by where it presses on the
        // flat board, and beyond that by the turn of a tilted one.
        let falls = gravity.dot(aside) + press * c / tall;
        let needs = falls + 40.0 * (c - lean) + 18.0 * dc;
        let u = needs / (press * half * EDGE_SHARE / tall + carve);
        let mut edge = 0.08 * u.clamp(-1.0, 1.0);
        if u.abs() > 1.0 {
            // Right after the first landing a steep edge would catch. After the
            // last, with the flip still in the body, it needs all of it.
            let most = if self.rides < CATCHES && course.to_lip(board.at.x).is_some() {
                CAREFUL_RAD
            } else {
                0.272
            };
            edge += u.signum() * (1.0 / u.abs()).acos().min(most);
        }
        // Enough of it for the snow to hold.
        edge += (falls / press).atan();
        let edge = edge.clamp(-1.0, 1.0);
        let push = half * EDGE_SHARE * u.clamp(-1.0, 1.0) + (edge - tilt);
        // Where it slides aside, the board is turned back to where it goes.
        let slides = (-velocity.dot(aside)).atan2(speed.max(1.0));
        // It turns as the course asks and, in part, as the balance does.
        let turn = turn + 0.45 * (u.clamp(-1.0, 1.0) * carve - turn);
        let turns = 60.0 * slides - 14.0 * (board.spin.dot(normal) + turn / speed.max(1.0));
        Hold {
            edge,
            push: push.clamp(-half * 1.3, half * 1.3),
            lean,
            drags: 0.0,
            turns: if speed > 1.0 {
                turns.clamp(-30.0, 30.0)
            } else {
                0.0
            },
        }
    }
}

/// What the feet stand on: a board that glides, turns and carries.
struct Ground {
    contacts: Vec<ContactPoint>,
    drift: Vec<Vec3>,
    mobility: Vec<Mat3>,
    /// What a newton at each contact adds to the board's glide, how it glides
    /// without any, and what the forces are to add.
    along: Vec<Mat3>,
    glides: f64,
    follows: f64,
}

impl Ground {
    fn new(
        stand: &Stand,
        hold: &Hold,
        board: &Board,
        course: &Course,
        state: &State,
        body: &Body,
    ) -> Self {
        let Stand {
            normal,
            ahead,
            aside,
            speed,
            ..
        } = *stand;
        // What the snow does to the light board.
        let glide = stand.gravity.dot(ahead) + hold.drags;
        let bend = aside * (speed * board.spin.dot(normal))
            + normal * (course.curve(board.at.x) * board.velocity.length_squared());
        let grip = 0.3 + stand.tilt.abs().tan();
        let mut contacts = Vec::new();
        let mut drift = Vec::new();
        let mut arms = Vec::new();
        for (name, along) in FEET.iter().zip([STANCE_M, -STANCE_M]) {
            let pose = state.motions[body.link_index(name)].world_transform;
            for by in [-0.06, 0.06] {
                let arm = board.turned * Vec3::new(along + by, 0.0, hold.push);
                let local = pose.rotation.inverse() * (board.at + arm - pose.translation);
                contacts.push(ContactPoint::with_normal(
                    body.link(name),
                    local,
                    grip,
                    normal,
                ));
                arms.push(arm);
                drift.push(bend + ahead * glide + board.spin.cross(board.spin.cross(arm)));
            }
        }
        // It gives way along itself, and the feet turn it about the normal;
        // the snow holds the rest.
        let light = Mat3::from_cols(ahead * ahead.x, ahead * ahead.y, ahead * ahead.z)
            * (-1.0 / snow::MASS_KG);
        let inertia = HOLDS * snow::MASS_KG / 12.0 * (snow::LENGTH_M.powi(2) + WIDTH_M.powi(2));
        let mut mobility = Vec::new();
        for arm in &arms {
            for other in &arms {
                let column = |axis: Vec3| {
                    let spins = normal * (normal.dot(other.cross(axis)) / inertia);
                    light * axis - spins.cross(*arm)
                };
                mobility.push(Mat3::from_cols(
                    column(Vec3::X),
                    column(Vec3::Y),
                    column(Vec3::Z),
                ));
            }
        }
        Self {
            contacts,
            drift,
            mobility,
            along: vec![light; arms.len()],
            glides: glide,
            follows: 0.0,
        }
    }
}

/// Acceleration of the board along itself.
fn glide(stand: &Stand, board: &Board) -> f64 {
    stand.gravity.dot(stand.ahead)
        - board.velocity.dot(stand.ahead).signum() * snow::GLIDE * stand.press
}

/// Where along the board the center of mass is to be.
struct Shift {
    /// So far behind its middle, and how fast that grows.
    back_m: f64,
    /// How stiffly, and how damped.
    gains: (f64, f64),
}

/// Acceleration that the center of mass is to have.
fn carries(stand: &Stand, hold: &Hold, state: &State, board: &Board, shift: &Shift) -> Vec3 {
    let Stand {
        gravity,
        normal,
        ahead,
        aside,
        c,
        tall,
        moves,
        press,
        ..
    } = *stand;
    // The legs give way in a landing, and then stretch slowly.
    let length = (tall * tall + c * c).sqrt();
    let out = (normal * tall + aside * c) / length;
    let rises = (5.0 * (TALL_M - length)).clamp(-1.0, 0.4);
    let grows = (14.0 * (rises - moves.dot(out))).clamp(-6.0, 20.0);
    let fore = (state.com - board.at).dot(ahead);
    let (stiff, damps) = shift.gains;
    let back = stiff * (fore + shift.back_m) + damps * moves.dot(ahead);
    // Along the board nothing holds: the light board gives way to the body, not
    // the body to the board, and the two go down the slope together.
    let shares = snow::MASS_KG / (snow::MASS_KG + BODY_KG);
    ahead * (glide(stand, board) - back * shares)
        + aside * (gravity.dot(aside) + press * (c - hold.push) / tall)
        + normal * (press + gravity.dot(normal))
        + out * grows
}

/// How far the trunk leans back so long before the lip where a flip starts,
/// how fast, and how much faster it gets.
fn tip(left_s: f64) -> (f64, f64, f64) {
    let (fore, back) = LEANS_RAD;
    if left_s > LEAN_FROM_S {
        return (0.0, 0.0, 0.0);
    }
    if left_s > SWING_S {
        let long = LEAN_FROM_S - SWING_S;
        let u = (LEAN_FROM_S - left_s) / long;
        let rate = 6.0 * u * (1.0 - u) / long;
        return (-fore * u * u * (3.0 - 2.0 * u), -fore * rate, 0.0);
    }
    let grows = 2.0 * (fore + back) / (SWING_S * SWING_S);
    let t = SWING_S - left_s;
    (0.5 * grows * t * t - fore, grows * t, grows)
}
