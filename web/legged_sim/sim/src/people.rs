//! People walking around the house, each along a route of its own. The robot is not told of them: the
//! LiDAR sees them, and whoever walks into one is pushed back.
//!
//! A person stops for the robot, or for another person, right ahead, and turns back when the way
//! stays blocked. So a robot that stands still is not walked into: a contact is the robot's doing.

use crate::sim::DT_S;
use rne_locomotion::{
    go2_learning::{terrain_height_m, SplitMix64},
    BaseState,
};
use rne_math::Vec3;
use rne_physics::ColliderShape;
use serde::Serialize;
use std::f64::consts::PI;

/// At most this many walk around.
pub const MAX_PEOPLE: usize = 3;

const LEG_RADIUS_M: f64 = 0.07;
const LEG_M: f64 = 0.85;
const LEG_APART_M: f64 = 0.11;
const TORSO_RADIUS_M: f64 = 0.17;
const TORSO_M: [f64; 2] = [0.85, 1.48];
const HEAD_RADIUS_M: f64 = 0.11;
const HEAD_M: f64 = 1.6;
/// Everything of a person is this near to its middle.
const REACH_M: f64 = 0.4;
const STRIDE_M: f64 = 0.7;
const SWING_M: f64 = 0.2;
const SPEED_M_S: [f64; 2] = [0.55, 0.8];
const ACCEL_M_S2: f64 = 1.5;
/// How fast the body follows the ground up and down stairs.
const CLIMB_M_S: f64 = 0.6;
/// Walking on again after a stop, once this fast.
const WALKING_M_S: f64 = 0.2;
const TURN_RAD_S: f64 = 3.0;
/// The next point of the route is headed for from this close to the last.
const CORNER_M: f64 = 0.25;
/// Someone nearer than this, centre to centre, and ahead is in the way.
const ROBOT_M: f64 = 1.1;
const PERSON_M: f64 = 0.9;
/// Blocked this long, a person turns back.
const PATIENCE_S: [f64; 2] = [2.0, 4.0];
/// Nobody starts nearer than this to the robot or to each other.
const START_CLEAR_M: f64 = 2.0;
/// Half the robot's length and width, and how it is pushed back per metre it is inside someone.
const ROBOT_HALF_M: [f64; 2] = [0.36, 0.17];
const STIFFNESS_N_M: f64 = 4000.0;
const MOST_FORCE_N: f64 = 150.0;

/// The routes, each a loop: around the hall, through both rooms upstairs, and up the stairs and
/// down the ramp. x and y on the course.
const ROUTES: [&[[f64; 2]]; MAX_PEOPLE] = [
    &[[-4.3, -0.4], [-4.3, 2.6], [-0.7, 2.6], [-0.7, -0.4]],
    &[
        [4.2, 2.8],
        [4.2, -0.4],
        [5.6, 0.0],
        [7.0, 0.0],
        [8.6, -2.6],
        [8.6, 0.6],
        [7.2, 1.6],
        [7.0, 0.0],
        [5.6, 0.0],
        [5.4, 2.8],
    ],
    &[[-0.7, 2.3], [3.8, 2.3], [3.8, -2.6], [-0.6, -2.6]],
];

/// Where a person is, for the page.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Place {
    /// The middle, at the height of the ground, in metres.
    pub position_m: [f64; 3],
    /// Where it faces, in radians.
    pub heading_rad: f64,
    /// The soles of the left and the right leg, in metres.
    pub soles_m: [[f64; 3]; 2],
}

struct Person {
    route: &'static [[f64; 2]],
    next: usize,
    backwards: bool,
    at: [f64; 2],
    height_m: f64,
    heading_rad: f64,
    pace_m_s: f64,
    speed_m_s: f64,
    walked_m: f64,
    blocked_s: f64,
    patience_s: f64,
    soles: [Vec3; 2],
    touching: bool,
}

/// Everyone walking around.
pub struct People {
    people: Vec<Person>,
    random: SplitMix64,
    touches: u32,
}

impl People {
    /// Puts `count` people on `terrain`, each somewhere on its route, away from the robot.
    pub fn new(terrain: &ColliderShape, count: usize, seed: u64, robot: [f64; 2]) -> Self {
        // Their own random numbers: the sensors' noise is the same with and without them.
        let mut random = SplitMix64(seed ^ 0x5045_4f50_4c45_0001);
        let mut people: Vec<Person> = Vec::new();
        for route in ROUTES.into_iter().take(count) {
            // The clearest of a few tries.
            let mut best = (f64::MIN, 0, [0.0; 2]);
            for _ in 0..40 {
                let from = ((random.uniform() * route.len() as f64) as usize).min(route.len() - 1);
                let (a, b) = (route[from], route[(from + 1) % route.len()]);
                let t = random.uniform();
                let at = [0, 1].map(|i| a[i] + t * (b[i] - a[i]));
                let others = people.iter().map(|person| person.at);
                let clear = others
                    .chain([robot])
                    .map(|other| distance(other, at))
                    .fold(START_CLEAR_M, f64::min);
                if clear > best.0 {
                    best = (clear, from, at);
                }
            }
            let (_, from, at) = best;
            let backwards = random.uniform() < 0.5;
            let next = if backwards {
                from
            } else {
                (from + 1) % route.len()
            };
            let mut person = Person {
                route,
                next,
                backwards,
                at,
                height_m: terrain_height_m(terrain, at[0], at[1]),
                heading_rad: (route[next][1] - at[1]).atan2(route[next][0] - at[0]),
                pace_m_s: between(SPEED_M_S, &mut random),
                speed_m_s: 0.0,
                walked_m: 0.0,
                blocked_s: 0.0,
                patience_s: between(PATIENCE_S, &mut random),
                soles: [Vec3::ZERO; 2],
                touching: false,
            };
            person.stand(terrain);
            people.push(person);
        }
        Self {
            people,
            random,
            touches: 0,
        }
    }

    /// Whether nobody is there.
    pub fn is_empty(&self) -> bool {
        self.people.is_empty()
    }

    /// Where everyone is.
    pub fn places(&self) -> Vec<Place> {
        let place = |person: &Person| Place {
            position_m: [person.at[0], person.at[1], person.height_m],
            heading_rad: person.heading_rad,
            soles_m: person.soles.map(|sole| sole.to_array()),
        };
        self.people.iter().map(place).collect()
    }

    /// How often the robot has walked into someone; each time counts once until they part.
    pub fn touches(&self) -> u32 {
        self.touches
    }

    /// Moves everyone on by one physics step.
    pub fn step(&mut self, terrain: &ColliderShape, robot: [f64; 2]) {
        for k in 0..self.people.len() {
            let others = [0, 1, 2].map(|i| self.people.get(i).filter(|_| i != k).map(|p| p.at));
            let person = &mut self.people[k];
            let (sin, cos) = person.heading_rad.sin_cos();
            let ahead = |other: [f64; 2], reach_m: f64| {
                let (x, y) = (other[0] - person.at[0], other[1] - person.at[1]);
                let away = x.hypot(y);
                away < reach_m && x * cos + y * sin > 0.3 * away
            };
            let blocked = ahead(robot, ROBOT_M)
                || others
                    .into_iter()
                    .flatten()
                    .any(|other| ahead(other, PERSON_M));
            if blocked {
                person.blocked_s += DT_S;
                if person.blocked_s > person.patience_s {
                    person.blocked_s = 0.0;
                    person.patience_s = between(PATIENCE_S, &mut self.random);
                    person.backwards = !person.backwards;
                    person.advance();
                }
            } else if person.speed_m_s > WALKING_M_S {
                // Not before: with the robot right at the edge of too near, the way is clear for
                // a moment again and again.
                person.blocked_s = 0.0;
            }
            if distance(person.route[person.next], person.at) < CORNER_M {
                person.advance();
            }
            let to = person.route[person.next];
            let toward = (to[1] - person.at[1]).atan2(to[0] - person.at[0]);
            let off = wrap(toward - person.heading_rad);
            let turn = off.clamp(-TURN_RAD_S * DT_S, TURN_RAD_S * DT_S);
            person.heading_rad = wrap(person.heading_rad + turn);
            // Slower round corners; on the spot when it is behind. Stops at once, sets off gently.
            let wanted = if blocked {
                0.0
            } else {
                person.pace_m_s * off.cos().max(0.0)
            };
            person.speed_m_s = wanted.min(person.speed_m_s + ACCEL_M_S2 * DT_S);
            let moved = person.speed_m_s * DT_S;
            let (sin, cos) = person.heading_rad.sin_cos();
            person.at = [person.at[0] + moved * cos, person.at[1] + moved * sin];
            person.walked_m += moved;
            person.stand(terrain);
            let ground = 0.5 * (person.soles[0].z + person.soles[1].z);
            person.height_m +=
                (ground - person.height_m).clamp(-CLIMB_M_S * DT_S, CLIMB_M_S * DT_S);
        }
    }

    /// The force that pushes a robot in `state` back out of whom it walks into, in N.
    pub fn push_back(&mut self, state: &BaseState) -> Vec3 {
        let (sin, cos) = state.heading_rad().sin_cos();
        let mut force = Vec3::ZERO;
        for person in &mut self.people {
            let mut touching = false;
            for sole in person.soles {
                let off = sole - state.position_m;
                // Not one a floor above or below.
                if !(-1.0..0.5).contains(&off.z) {
                    continue;
                }
                let at = [off.x * cos + off.y * sin, off.y * cos - off.x * sin];
                let nearest = [0, 1].map(|i| at[i].clamp(-ROBOT_HALF_M[i], ROBOT_HALF_M[i]));
                let gap = [at[0] - nearest[0], at[1] - nearest[1]];
                let away = gap[0].hypot(gap[1]);
                if away >= LEG_RADIUS_M {
                    continue;
                }
                touching = true;
                // Away from the leg; from one inside the outline, away from it to the side.
                let back = if away > 1.0e-6 {
                    [-gap[0] / away, -gap[1] / away]
                } else {
                    [0.0, -at[1].signum()]
                };
                let strength = (STIFFNESS_N_M * (LEG_RADIUS_M - away)).min(MOST_FORCE_N);
                force += strength
                    * Vec3::new(
                        back[0] * cos - back[1] * sin,
                        back[0] * sin + back[1] * cos,
                        0.0,
                    );
            }
            self.touches += u32::from(touching && !person.touching);
            person.touching = touching;
        }
        force.clamp_length_max(MOST_FORCE_N)
    }

    /// Distance along the unit `direction` to the first person it meets.
    pub fn cast(&self, from: Vec3, direction: Vec3) -> Option<f64> {
        let flat = direction.x.hypot(direction.y);
        let mut nearest = f64::INFINITY;
        for person in &self.people {
            let (x, y) = (person.at[0] - from.x, person.at[1] - from.y);
            // Past everything of this person, or away from it.
            if (x * direction.y - y * direction.x).abs() > REACH_M * flat
                || x * direction.x + y * direction.y < -REACH_M
            {
                continue;
            }
            for sole in person.soles {
                let hit = upright(from, direction, sole, LEG_RADIUS_M, [0.0, LEG_M]);
                nearest = nearest.min(hit);
            }
            let middle = Vec3::new(person.at[0], person.at[1], person.height_m);
            nearest = nearest.min(upright(from, direction, middle, TORSO_RADIUS_M, TORSO_M));
            nearest = nearest.min(ball(from, direction, middle + HEAD_M * Vec3::Z));
        }
        nearest.is_finite().then_some(nearest)
    }
}

impl Person {
    fn advance(&mut self) {
        let n = self.route.len();
        self.next = (self.next + if self.backwards { n - 1 } else { 1 }) % n;
    }

    /// Puts the legs, which swing with the way walked, on the ground.
    fn stand(&mut self, terrain: &ColliderShape) {
        let swing = SWING_M * (self.walked_m * PI / STRIDE_M).sin();
        let (sin, cos) = self.heading_rad.sin_cos();
        self.soles = [(swing, LEG_APART_M), (-swing, -LEG_APART_M)].map(|(ahead, left)| {
            let x = self.at[0] + ahead * cos - left * sin;
            let y = self.at[1] + ahead * sin + left * cos;
            Vec3::new(x, y, terrain_height_m(terrain, x, y))
        });
    }
}

/// Distance along a ray to the side of an upright cylinder over `foot`, or infinity.
fn upright(from: Vec3, direction: Vec3, foot: Vec3, radius_m: f64, z_m: [f64; 2]) -> f64 {
    let (x, y) = (from.x - foot.x, from.y - foot.y);
    let a = direction.x * direction.x + direction.y * direction.y;
    let b = x * direction.x + y * direction.y;
    let inside = b * b - a * (x * x + y * y - radius_m * radius_m);
    if inside < 0.0 || a < 1.0e-12 {
        return f64::INFINITY;
    }
    // From below, the far side may be the one it meets.
    for t in [(-b - inside.sqrt()) / a, (-b + inside.sqrt()) / a] {
        let z = from.z + direction.z * t - foot.z;
        if t > 0.0 && (z_m[0]..z_m[1]).contains(&z) {
            return t;
        }
    }
    f64::INFINITY
}

/// Distance along a ray to a head, or infinity.
fn ball(from: Vec3, direction: Vec3, middle: Vec3) -> f64 {
    let off = from - middle;
    let b = off.dot(direction);
    let inside = b * b - off.length_squared() + HEAD_RADIUS_M * HEAD_RADIUS_M;
    let t = -b - inside.max(0.0).sqrt();
    if inside < 0.0 || t < 0.0 {
        f64::INFINITY
    } else {
        t
    }
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn between(range: [f64; 2], random: &mut SplitMix64) -> f64 {
    range[0] + random.uniform() * (range[1] - range[0])
}

fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::course::{terrain, Kind};

    const FAR: [f64; 2] = [-8.0, 0.0];

    #[test]
    fn they_walk_on_the_ground_clear_of_the_house_and_of_each_other() {
        for seed in 1..=8 {
            let terrain = terrain(Kind::House, 10.0, seed);
            let mut people = People::new(&terrain, 3, seed, FAR);
            let start = people.places();
            let mut furthest = [0.0_f64; 3];
            for step in 0..30_000 {
                people.step(&terrain, FAR);
                if step % 50 > 0 {
                    continue;
                }
                let places = people.places();
                for (i, place) in places.iter().enumerate() {
                    let [x, y, z] = place.position_m;
                    furthest[i] = furthest[i].max(distance(
                        [x, y],
                        [start[i].position_m[0], start[i].position_m[1]],
                    ));
                    // Shoulders and feet clear of walls and boxes: no ground much above the feet.
                    for around in 0..8 {
                        let (sin, cos) = (f64::from(around) * PI / 4.0).sin_cos();
                        let ground = terrain_height_m(&terrain, x + 0.17 * cos, y + 0.17 * sin);
                        assert!(ground < z + 0.21, "seed {seed}: {i} at {x} {y}");
                    }
                    for other in &places[..i] {
                        let [ox, oy, _] = other.position_m;
                        assert!(distance([x, y], [ox, oy]) > 0.4, "seed {seed}: at {x} {y}");
                    }
                }
            }
            assert!(furthest.iter().all(|far| *far > 2.0), "{furthest:?}");
        }
    }

    #[test]
    fn a_robot_that_stands_is_not_walked_into_and_one_that_walks_is_pushed_back() {
        let terrain = terrain(Kind::House, 6.0, 1);
        // Right on the way around the hall.
        let robot = [-2.5, 2.6];
        let mut people = People::new(&terrain, 1, 1, robot);
        let state = |[x, y]: [f64; 2]| BaseState {
            position_m: Vec3::new(x, y, 0.3),
            rotation: rne_math::Quat::IDENTITY,
            linear_velocity_m_s: Vec3::ZERO,
            angular_velocity_rad_s: Vec3::ZERO,
        };
        let mut nearest = f64::INFINITY;
        for _ in 0..60_000 {
            people.step(&terrain, robot);
            nearest = nearest.min(distance(people.people[0].at, robot));
            assert_eq!(people.push_back(&state(robot)), Vec3::ZERO);
        }
        assert!(
            (0.8..1.2).contains(&nearest) && people.touches() == 0,
            "{nearest}"
        );
        // From behind the left leg, for as long as it takes to count once.
        let leg = people.people[0].soles[0];
        for _ in 0..3 {
            let force = people.push_back(&state([leg.x - 0.4, leg.y]));
            assert!(
                force.x < -50.0 && force.length() <= MOST_FORCE_N + 1.0e-9,
                "{force}"
            );
        }
        assert_eq!(people.touches(), 1);
        assert_eq!(people.push_back(&state(robot)), Vec3::ZERO);
        people.push_back(&state([leg.x + 0.4, leg.y]));
        assert_eq!(people.touches(), 2);
    }

    #[test]
    fn rays_meet_legs_torso_and_head() {
        let terrain = terrain(Kind::House, 6.0, 1);
        let people = People::new(&terrain, 1, 3, FAR);
        let person = &people.people[0];
        let [x, y] = person.at;
        let toward = |z: f64, radius_m: f64, at: Vec3| {
            let from = Vec3::new(at.x - 2.0, at.y, z);
            let range = people.cast(from, Vec3::X).unwrap();
            assert!((range - (2.0 - radius_m)).abs() < 1.0e-6, "{range} at {z}");
        };
        let floor = person.height_m;
        toward(floor + 1.2, TORSO_RADIUS_M, Vec3::new(x, y, 0.0));
        toward(floor + HEAD_M, HEAD_RADIUS_M, Vec3::new(x, y, 0.0));
        let from = Vec3::new(x - 2.0, y, floor + 1.9);
        assert_eq!(people.cast(from, Vec3::X), None);
        // Behind the ray's start there is nobody.
        let from = Vec3::new(x + 2.0, y, floor + 1.2);
        assert_eq!(people.cast(from, Vec3::X), None);
        let leg = person.soles[0];
        let away = Vec3::new(person.heading_rad.sin(), -person.heading_rad.cos(), 0.0);
        let range = people.cast(leg - 2.0 * away + 0.4 * Vec3::Z, away).unwrap();
        assert!((range - (2.0 - LEG_RADIUS_M)).abs() < 1.0e-6, "{range}");
    }
}
