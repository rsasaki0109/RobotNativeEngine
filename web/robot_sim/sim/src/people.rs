//! People walking around, each along a route of its own: kinematic bodies that the
//! robot's sensors see (the LiDAR only their legs) and that push aside what they walk into.
//!
//! A person stops for the robot, or for another person, right ahead, and turns back when the way
//! stays blocked. So a robot that stands still is not walked into: a contact is the robot's doing.

use crate::physics::{groups, Physics, Rgb, PERSON, STEP_HZ};
use crate::sensors::{wrap, Noise};
use rapier3d::prelude::*;

/// At most this many walk around.
pub const MAX_PEOPLE: usize = 3;

const TROUSERS: Rgb = 0x37415a;
const SKIN: Rgb = 0xc99a76;
const SHIRTS: [Rgb; MAX_PEOPLE] = [0x7a3f6b, 0x4f7f7a, 0xa8703a];

const LEG_R: f32 = 0.07;
const LEG_APART: f64 = 0.11;
const STRIDE_M: f64 = 0.7;
const SWING_M: f64 = 0.2;
/// Standing, the feet are together, and get there and back this fast (m/s).
const FEET_M_S: f64 = 0.8;
const SPEED_M_S: [f64; 2] = [0.55, 0.8];
const ACCEL: f64 = 1.5;
/// Walking on again after a stop, once this fast.
const WALKING_M_S: f64 = 0.2;
const TURN_RAD_S: f64 = 3.0;
/// The next point of the route is headed for from this close to the last.
const CORNER_M: f64 = 0.25;
/// Someone nearer than this, centre to centre, and ahead is in the way.
const ROBOT_M: f64 = 0.95;
const PERSON_M: f64 = 0.9;
/// Nobody squeezes past a robot this near.
const TOUCH_M: f64 = 0.55;
/// Blocked this long, a person turns back.
const PATIENCE_S: [f64; 2] = [2.0, 4.0];
/// Nobody starts nearer than this to the robot or to each other.
const START_CLEAR_M: f64 = 2.0;

/// Round all three rooms, and up and down the living room: world x, y.
const ROUND: &[[f64; 2]] = &[
    [3.3, 1.9],
    [4.3, 2.05],
    [5.7, 2.0],
    [6.5, 1.5],
    [7.5, 1.5],
    [8.1, 2.6],
    [7.6, 3.4],
    [7.6, 4.45],
    [8.7, 4.6],
    [8.8, 6.4],
    [5.9, 6.4],
    [5.5, 5.95],
    [4.4, 5.95],
    [3.4, 5.6],
];
const UP_AND_DOWN: &[[f64; 2]] = &[
    [1.0, 1.6],
    [3.0, 1.0],
    [3.5, 2.4],
    [3.3, 5.0],
    [2.4, 6.6],
    [1.4, 6.8],
    [2.4, 6.6],
    [3.3, 5.0],
    [3.5, 2.4],
    [3.0, 1.0],
];
/// Each person's route, a loop, and whether it is walked the other way round.
pub type Route = (&'static [[f64; 2]], bool);
pub const APARTMENT_ROUTES: &[Route] = &[(ROUND, false), (UP_AND_DOWN, false), (ROUND, true)];

struct Person {
    torso: RigidBodyHandle,
    legs: [RigidBodyHandle; 2],
    route: &'static [[f64; 2]],
    next: usize,
    backwards: bool,
    at: [f64; 2],
    yaw: f64,
    pace: f64,
    speed: f64,
    walked_m: f64,
    /// How far the feet swing to and fro at the moment.
    swing_m: f64,
    blocked_s: f64,
    patience_s: f64,
}

/// Everyone walking around.
pub struct People {
    people: Vec<Person>,
    noise: Noise,
}

impl People {
    /// Puts `count` people, each somewhere on one of `routes`, away from the robot at `robot`.
    pub fn new(
        physics: &mut Physics,
        routes: &'static [Route],
        count: usize,
        seed: u64,
        robot: [f64; 2],
    ) -> Self {
        // Their own random numbers: the sensors' noise is the same with and without them.
        let mut noise = Noise::new(seed ^ 0x7065_6f70_6c65);
        let mut people: Vec<Person> = Vec::new();
        for (k, &(route, backwards)) in routes.iter().enumerate().take(count) {
            // The clearest of a few tries.
            let mut best = (f64::MIN, 0, [0.0, 0.0]);
            for _ in 0..40 {
                let from = ((noise.uniform() * route.len() as f64) as usize).min(route.len() - 1);
                let (a, b) = (route[from], route[(from + 1) % route.len()]);
                let t = noise.uniform();
                let at = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                let clear = (people.iter().map(|p| p.at))
                    .chain([robot])
                    .map(|p| distance(p, at))
                    .fold(START_CLEAR_M, f64::min);
                if clear > best.0 {
                    best = (clear, from, at);
                }
            }
            let (_, from, at) = best;
            let next = if backwards {
                from
            } else {
                (from + 1) % route.len()
            };
            let yaw = (route[next][1] - at[1]).atan2(route[next][0] - at[0]);
            let body = || RigidBodyBuilder::kinematic_position_based().build();
            let g = groups(PERSON);
            let leg = || {
                vec![(
                    upright_capsule(LEG_R, 0.36, 0.45).collision_groups(g),
                    TROUSERS,
                )]
            };
            let torso = vec![
                (
                    upright_capsule(0.17, 0.24, 1.08).collision_groups(g),
                    SHIRTS[k],
                ),
                (
                    ColliderBuilder::ball(0.11)
                        .translation(vector![0.0, 0.0, 1.6])
                        .collision_groups(g),
                    SKIN,
                ),
            ];
            let n = k + 1;
            let person = Person {
                torso: physics.add(&format!("person {n}"), body(), torso),
                legs: [
                    physics.add(&format!("person {n} left leg"), body(), leg()),
                    physics.add(&format!("person {n} right leg"), body(), leg()),
                ],
                route,
                next,
                backwards,
                at,
                yaw,
                pace: between(SPEED_M_S, &mut noise),
                speed: 0.0,
                walked_m: 0.0,
                swing_m: 0.0,
                blocked_s: 0.0,
                patience_s: between(PATIENCE_S, &mut noise),
            };
            for (body, pose) in person.poses() {
                physics.bodies[body].set_position(pose, true);
            }
            people.push(person);
        }
        Self { people, noise }
    }

    /// Where everyone stands: world x, y.
    pub fn positions(&self) -> Vec<[f64; 2]> {
        self.people.iter().map(|p| p.at).collect()
    }

    /// Moves everyone on by one physics step; the bodies follow in that step.
    pub fn step(&mut self, physics: &mut Physics, robot: [f64; 2]) {
        let dt = 1.0 / STEP_HZ;
        for k in 0..self.people.len() {
            let others = self.positions();
            let p = &mut self.people[k];
            let ahead = |q: [f64; 2], reach: f64, cos: f64| {
                let (dx, dy) = (q[0] - p.at[0], q[1] - p.at[1]);
                let d = dx.hypot(dy);
                d < reach && dx * p.yaw.cos() + dy * p.yaw.sin() > cos * d
            };
            let blocked = ahead(robot, ROBOT_M, 0.3)
                || ahead(robot, TOUCH_M, 0.0)
                || (others.iter().enumerate()).any(|(i, &q)| i != k && ahead(q, PERSON_M, 0.3));
            if blocked {
                p.blocked_s += dt;
                if p.blocked_s > p.patience_s {
                    p.blocked_s = 0.0;
                    p.patience_s = between(PATIENCE_S, &mut self.noise);
                    p.backwards = !p.backwards;
                    p.advance();
                }
            } else if p.speed > WALKING_M_S {
                // Not before: with the robot right at the edge of too near, the way is clear for
                // a moment again and again.
                p.blocked_s = 0.0;
            }
            let to = p.route[p.next];
            if distance(to, p.at) < CORNER_M {
                p.advance();
            }
            let to = p.route[p.next];
            let off = wrap((to[1] - p.at[1]).atan2(to[0] - p.at[0]) - p.yaw);
            p.yaw = wrap(p.yaw + off.clamp(-TURN_RAD_S * dt, TURN_RAD_S * dt));
            // Slower round corners; on the spot when it is behind.
            let wanted = if blocked {
                0.0
            } else {
                p.pace * off.cos().max(0.0)
            };
            // Stops at once, sets off gently.
            p.speed = wanted.min(p.speed + ACCEL * dt);
            p.at[0] += p.speed * dt * p.yaw.cos();
            p.at[1] += p.speed * dt * p.yaw.sin();
            p.walked_m += p.speed * dt;
            let swing = SWING_M * (p.speed / p.pace).min(1.0);
            p.swing_m += (swing - p.swing_m).clamp(-FEET_M_S * dt, FEET_M_S * dt);
            for (body, pose) in p.poses() {
                physics.bodies[body].set_next_kinematic_position(pose);
            }
        }
    }
}

impl Person {
    fn advance(&mut self) {
        let n = self.route.len();
        self.next = (self.next + if self.backwards { n - 1 } else { 1 }) % n;
    }

    /// The poses of the torso and the legs, which swing with the way walked.
    fn poses(&self) -> [(RigidBodyHandle, Isometry<Real>); 3] {
        let swing = self.swing_m * (self.walked_m * std::f64::consts::PI / STRIDE_M).sin();
        let place = |ahead: f64, left: f64| {
            let (s, c) = self.yaw.sin_cos();
            Isometry::new(
                vector![
                    (self.at[0] + ahead * c - left * s) as f32,
                    (self.at[1] + ahead * s + left * c) as f32,
                    0.0
                ],
                vector![0.0, 0.0, self.yaw as f32],
            )
        };
        [
            (self.torso, place(0.0, 0.0)),
            (self.legs[0], place(swing, LEG_APART)),
            (self.legs[1], place(-swing, -LEG_APART)),
        ]
    }
}

/// A capsule standing at height `z`; its own axis is y, as the page draws them.
fn upright_capsule(radius: f32, half_height: f32, z: f32) -> ColliderBuilder {
    ColliderBuilder::capsule_y(half_height, radius).position(Isometry::new(
        vector![0.0, 0.0, z],
        vector![std::f32::consts::FRAC_PI_2, 0.0, 0.0],
    ))
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn between(range: [f64; 2], noise: &mut Noise) -> f64 {
    range[0] + noise.uniform() * (range[1] - range[0])
}
