//! Small things on the floors of the house, for the robot with the arm to fetch.

use crate::course::{self, Block};
use rne_locomotion::go2_learning::{terrain_height_m, SplitMix64};
use rne_locomotion::{Thing, ThingShape, ThingState};
use rne_math::Vec3;
use rne_physics::ColliderShape;
use std::f64::consts::TAU;

/// One kind of thing.
#[derive(Clone, Copy, Debug)]
pub struct Item {
    /// Its name.
    pub name: &'static str,
    /// Its color, as 0xRRGGBB.
    pub color: u32,
    /// What it is in the physics.
    pub thing: Thing,
}

impl Item {
    /// Half its height, in metres.
    pub fn half_height_m(&self) -> f64 {
        match self.thing.shape {
            ThingShape::Box { half_m } => half_m.z,
            ThingShape::Cylinder { half_height_m, .. } => half_height_m,
        }
    }
}

const GROUND_FRICTION: f64 = 0.5;
/// Of the rubber pads on it.
const PAD_FRICTION: f64 = 0.8;

const fn item(name: &'static str, color: u32, shape: ThingShape, mass_kg: f64) -> Item {
    Item {
        name,
        color,
        thing: Thing {
            shape,
            mass_kg,
            ground_friction: GROUND_FRICTION,
            robot_friction: PAD_FRICTION,
        },
    }
}

const fn cylinder(radius_m: f64, half_height_m: f64) -> ThingShape {
    ThingShape::Cylinder {
        radius_m,
        half_height_m,
    }
}

const fn cuboid(x: f64, y: f64, z: f64) -> ThingShape {
    ThingShape::Box {
        half_m: Vec3::new(x, y, z),
    }
}

/// What lies around: a full can, a small carton, a wooden block and a jar.
pub const ITEMS: [Item; 4] = [
    item("can", 0xd6_3a_2f, cylinder(0.033, 0.0575), 0.35),
    item("carton", 0x2f_7f_d6, cuboid(0.019, 0.031, 0.055), 0.20),
    item("block", 0xe0_a8_3c, cuboid(0.022, 0.022, 0.022), 0.06),
    item("jar", 0x3f_a0_5a, cylinder(0.030, 0.035), 0.25),
];

/// The parts of the house where they stand, one each: least and greatest x and y.
const ZONES: [[f64; 4]; 4] = [
    [-8.6, -5.8, -3.0, 3.0],
    [-4.2, -0.4, -3.0, 3.0],
    [4.0, 5.7, -3.0, 3.0],
    [6.9, 9.0, -3.0, 3.0],
];
/// The floor around one is level so far, and nothing stands within so far, in metres.
const LEVEL_M: f64 = 0.3;
const FREE_M: f64 = 0.55;
/// And it is this far from where the robot starts and from the ways through the doors.
const CLEAR_M: f64 = 0.9;
const WAYS_M: [[f64; 2]; 3] = [[-5.0, 1.55], [6.3, 0.0], [1.0, 2.5]];

/// Where each of [`ITEMS`] stands in the house: the middle of its foot, and how it is turned.
pub fn places(terrain: &ColliderShape, seed: u64) -> Vec<(Vec3, f64)> {
    let mut chance = SplitMix64(seed ^ 0x5448_494e_4700_0001);
    let mut zones = ZONES;
    for i in (1..zones.len()).rev() {
        zones.swap(i, (chance.uniform() * (i + 1) as f64) as usize % (i + 1));
    }
    zones
        .into_iter()
        .map(|[x0, x1, y0, y1]| {
            let mut at = [0.5 * (x0 + x1), 0.5 * (y0 + y1)];
            for _ in 0..400 {
                let place = [
                    x0 + (x1 - x0) * chance.uniform(),
                    y0 + (y1 - y0) * chance.uniform(),
                ];
                if has_room(terrain, place) {
                    at = place;
                    break;
                }
            }
            let z = terrain_height_m(terrain, at[0], at[1]);
            (Vec3::new(at[0], at[1], z), TAU * chance.uniform())
        })
        .collect()
}

/// So far from the edge of a table a thing's middle is, in metres.
const EDGE_M: [f64; 2] = [0.06, 0.14];
/// And the floor before that edge is level and free so far, in metres, and so far to the sides.
const BEFORE_M: f64 = 1.0;
const BESIDE_M: f64 = 0.3;

/// Where each of [`ITEMS`] stands with one on each of the `tables`: near an edge that the robot can walk up to.
pub fn places_on(terrain: &ColliderShape, tables: &[Block], seed: u64) -> Vec<(Vec3, f64)> {
    let mut chance = SplitMix64(seed ^ 0x5448_494e_4700_0002);
    let mut tables = tables.to_vec();
    for i in (1..tables.len()).rev() {
        tables.swap(i, (chance.uniform() * (i + 1) as f64) as usize % (i + 1));
    }
    let mut on = |table: &Block| {
        let mut place = table.at_m;
        for _ in 0..400 {
            let side = (chance.uniform() * 4.0) as usize % 4;
            let (out, way) = (side / 2, if side.is_multiple_of(2) { 1.0 } else { -1.0 });
            let inset = EDGE_M[0] + (EDGE_M[1] - EDGE_M[0]) * chance.uniform();
            let along = (2.0 * chance.uniform() - 1.0) * (table.half_m[1 - out] - EDGE_M[1]);
            place[out] = table.at_m[out] + way * (table.half_m[out] - inset);
            place[1 - out] = table.at_m[1 - out] + along;
            let floor = |before: f64, beside: f64| {
                let mut at = place;
                at[out] += way * (inset + before);
                at[1 - out] += beside;
                terrain_height_m(terrain, at[0], at[1])
            };
            let here = terrain_height_m(terrain, place[0], place[1]) - table.height_m;
            let is_free = (1..=10).all(|k| {
                [-1.0, 0.0, 1.0].iter().all(|beside| {
                    let before = 0.05 + (BEFORE_M - 0.05) * f64::from(k) / 10.0;
                    (floor(before, beside * BESIDE_M) - here).abs() < 1.0e-6
                })
            });
            if is_free {
                break;
            }
        }
        let z = terrain_height_m(terrain, place[0], place[1]);
        (Vec3::new(place[0], place[1], z), TAU * chance.uniform())
    };
    tables.iter().map(&mut on).collect()
}

fn has_room(terrain: &ColliderShape, [x, y]: [f64; 2]) -> bool {
    let here = terrain_height_m(terrain, x, y);
    let mut kept = WAYS_M.to_vec();
    kept.push([course::START_X_M, 0.0]);
    let within = |radius: f64, most: f64| {
        (0..24).all(|k| {
            let (sin, cos) = (f64::from(k) * TAU / 24.0).sin_cos();
            let at = terrain_height_m(terrain, x + radius * cos, y + radius * sin);
            (at - here).abs() < most
        })
    };
    kept.iter().all(|at| (x - at[0]).hypot(y - at[1]) > CLEAR_M)
        && [0.1, 0.2, LEVEL_M].iter().all(|r| within(*r, 1.0e-6))
        && [0.42, FREE_M].iter().all(|r| within(*r, 0.05))
}

/// Things as rays see them.
#[derive(Clone, Debug, Default)]
pub struct Clutter {
    things: Vec<(ThingShape, ThingState)>,
}

impl Clutter {
    /// Of these things.
    pub fn new(things: Vec<(ThingShape, ThingState)>) -> Self {
        Self { things }
    }

    /// Distance along the unit `direction` to the first of them within `reach_m`.
    pub fn cast(&self, from: Vec3, direction: Vec3, reach_m: f64) -> Option<f64> {
        self.things
            .iter()
            .filter_map(|(shape, state)| {
                let to = state.position_m - from;
                let along = to.dot(direction);
                let radius = shape.bounding_radius_m();
                if along < -radius || (to - direction * along).length_squared() > radius * radius {
                    return None;
                }
                let turned = state.rotation.conjugate();
                hit(shape, turned * -to, turned * direction)
            })
            .filter(|range| *range < reach_m)
            .min_by(f64::total_cmp)
    }
}

/// Where a ray enters a shape, in the shape's frame.
fn hit(shape: &ThingShape, from: Vec3, along: Vec3) -> Option<f64> {
    let slab = |from: f64, along: f64, half: f64| {
        if along.abs() < 1.0e-12 {
            return (from.abs() <= half).then_some([f64::NEG_INFINITY, f64::INFINITY]);
        }
        let [a, b] = [(-half - from) / along, (half - from) / along];
        Some([a.min(b), a.max(b)])
    };
    let spans = match *shape {
        ThingShape::Box { half_m } => [
            slab(from.x, along.x, half_m.x)?,
            slab(from.y, along.y, half_m.y)?,
            slab(from.z, along.z, half_m.z)?,
        ],
        ThingShape::Cylinder {
            radius_m,
            half_height_m,
        } => {
            let ends = slab(from.z, along.z, half_height_m)?;
            let a = along.x * along.x + along.y * along.y;
            let b = from.x * along.x + from.y * along.y;
            let c = from.x * from.x + from.y * from.y - radius_m * radius_m;
            let round = if a < 1.0e-12 {
                (c <= 0.0).then_some([f64::NEG_INFINITY, f64::INFINITY])?
            } else {
                let root = b * b - a * c;
                let root = (root >= 0.0).then(|| root.sqrt())?;
                [(-b - root) / a, (-b + root) / a]
            };
            [ends, round, round]
        }
    };
    let enters = spans.iter().map(|span| span[0]).fold(0.0, f64::max);
    let leaves = spans
        .iter()
        .map(|span| span[1])
        .fold(f64::INFINITY, f64::min);
    (enters <= leaves && enters > 0.0).then_some(enters)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::course::{terrain, Kind};
    use rne_math::Quat;

    #[test]
    fn rays_end_on_their_faces() {
        let at = |shape, rotation| {
            let state = ThingState {
                position_m: Vec3::new(1.0, 0.0, 0.05),
                rotation,
                linear_velocity_m_s: Vec3::ZERO,
                angular_velocity_rad_s: Vec3::ZERO,
            };
            Clutter::new(vec![(shape, state)])
        };
        let near = |range: Option<f64>, expected: f64| {
            assert!((range.unwrap() - expected).abs() < 1.0e-9, "{range:?}");
        };
        let from = Vec3::new(0.0, 0.0, 0.05);
        let can = at(ITEMS[0].thing.shape, Quat::IDENTITY);
        near(can.cast(from, Vec3::X, 5.0), 1.0 - 0.033);
        near(
            can.cast(Vec3::new(1.0, 0.0, 1.0), -Vec3::Z, 5.0),
            0.95 - 0.0575,
        );
        assert_eq!(can.cast(from, Vec3::X, 0.9), None);
        assert_eq!(can.cast(from, -Vec3::X, 5.0), None);
        assert_eq!(can.cast(Vec3::new(0.0, 0.04, 0.05), Vec3::X, 5.0), None);
        // On its side, across the ray.
        let lies = at(
            ITEMS[1].thing.shape,
            Quat::from_rotation_x(std::f64::consts::FRAC_PI_2),
        );
        near(lies.cast(from, Vec3::X, 5.0), 1.0 - 0.019);
    }

    #[test]
    fn on_tables_they_stand_where_the_robot_can_walk_up_to_them() {
        for seed in 1..=40 {
            let (house, tables) = course::house_with_tables(6.0, seed);
            let places = places_on(&house, &tables, seed);
            assert_eq!(places.len(), ITEMS.len());
            for (at, _) in places {
                let on = tables.iter().find(|table| {
                    let off = |i: usize, v: f64| table.half_m[i] - (v - table.at_m[i]).abs();
                    off(0, at.x).min(off(1, at.y)) > 0.05
                });
                let table = on.expect("on a table");
                assert!(at.z > table.height_m - 1.0e-9, "seed {seed}: {at}");
            }
        }
    }

    #[test]
    fn they_stand_on_open_floor() {
        for seed in 1..=40 {
            let house = terrain(Kind::House, 6.0, seed);
            let places = places(&house, seed);
            assert_eq!(places.len(), ITEMS.len());
            for (at, _) in places {
                assert!(has_room(&house, [at.x, at.y]), "seed {seed}: {at}");
            }
        }
    }
}
