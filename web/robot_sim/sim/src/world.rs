//! The places the robot can be in, and the apartment: three rooms, furniture, and loose objects, as fixed and dynamic Rapier bodies.
//!
//! The plan is 10 × 8 m (x right, y up, z up from the floor). A wall at x = 5 splits the living
//! room (west) from the kitchen (north-east) and the bedroom (south-east), which a wall at y = 4
//! separates; each doorway is 1.1 m wide. Table tops stand above the LiDAR's plane, so the
//! robot's 2D scan sees only their legs, as on a real robot.

use crate::detect::{Model, Pose};
use crate::people::{Route, APARTMENT_ROUTES};
use crate::physics::{cuboid, groups, upright_cylinder, Physics, Rgb, ENV, OBJECT};
use crate::things::Things;
use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};

/// Where the robot is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Place {
    #[default]
    Apartment,
    /// See [`crate::office`].
    Office,
}

const WALL_T: f32 = 0.1;
const WALL_H: f32 = 1.0;

const FLOOR: Rgb = 0x8a7660;
const WALL: Rgb = 0xd8d3ca;
pub(crate) const WOOD: Rgb = 0x9a6b44;
pub(crate) const DARK_WOOD: Rgb = 0x5e4330;
pub(crate) const FABRIC: Rgb = 0x50647a;
pub(crate) const WHITE: Rgb = 0xe8e6e0;
pub(crate) const METAL: Rgb = 0x8d9399;
pub(crate) const CARDBOARD: Rgb = 0xb88a55;

/// Something the robot can pick up: its name and body.
#[derive(Clone, Debug)]
pub struct Item {
    pub name: String,
    pub body: RigidBodyHandle,
    /// Edge length of a cube, metres; none for a thing the robot has to measure.
    pub size_m: Option<f32>,
    /// Its height as it was put there, metres.
    pub height_m: f32,
    /// Its main colour.
    pub rgb: Rgb,
    /// What the robot knows of its kind, to tell it apart.
    pub model: Model,
    /// Static friction between it and the finger pads.
    pub grip: f32,
    /// Squeezed harder than this, in N, it is crushed; and whether it has been.
    pub crush_n: Option<f32>,
    pub crushed: bool,
}

/// A surface something can be put on: a name, the rectangle of its top and its height.
#[derive(Clone, Debug, Serialize)]
pub struct Surface {
    pub name: String,
    pub min: [f32; 2],
    pub max: [f32; 2],
    pub height_m: f32,
}

/// The built world's handles that the rest of the simulation needs.
pub struct World {
    pub items: Vec<Item>,
    pub surfaces: Vec<Surface>,
    /// The plan's extent, from 0: x and y.
    pub size_m: [f32; 2],
    /// Where the robot starts unless told otherwise: x, y, yaw.
    pub start: [f64; 3],
    /// Where people walk.
    pub routes: &'static [Route],
}

/// Builds `place` into `physics`, with `things` to pick up; `seed` moves and sizes those that are
/// not cubes.
pub fn build(physics: &mut Physics, place: Place, things: Things, seed: u64) -> World {
    let mut world = match place {
        Place::Apartment => apartment(physics),
        Place::Office => crate::office::build(physics),
    };
    world.items = match (things, place) {
        (Things::Household, _) => crate::things::build(physics, place, seed),
        (Things::Cubes, Place::Apartment) => vec![
            item(physics, "red cube", [1.75, 3.35], 0.42, 0xd23c32),
            item(physics, "blue cube", [2.2, 3.8], 0.42, 0x2f6bd6),
            item(physics, "green cube", [7.5, 5.2], 0.74, 0x2fa84f),
            item(physics, "yellow cube", [6.2, 2.3], 0.0, 0xe2b31b),
        ],
        (Things::Cubes, Place::Office) => vec![
            item(physics, "red cube", [11.7, 7.6], 0.42, 0xd23c32),
            item(physics, "blue cube", [12.25, 7.85], 0.42, 0x2f6bd6),
            item(physics, "green cube", [1.25, 0.5], 0.74, 0x2fa84f),
            item(physics, "yellow cube", [6.1, 1.9], 0.0, 0xe2b31b),
        ],
    };
    physics.update_queries();
    world
}

fn apartment(physics: &mut Physics) -> World {
    let size_m = [10.0, 8.0];
    floor_and_walls(
        physics,
        ["floor", "walls"],
        size_m,
        &[
            // x = 5 with doorways at y 1.5–2.6 (bedroom) and 5.4–6.5 (kitchen).
            [5.0, 0.0, 5.0, 1.5],
            [5.0, 2.6, 5.0, 5.4],
            [5.0, 6.5, 5.0, 8.0],
            // y = 4 from x = 5 with a doorway at x 7.0–8.1.
            [5.0, 4.0, 7.0, 4.0],
            [8.1, 4.0, 10.0, 4.0],
        ],
    );
    let mut surfaces = Vec::new();

    // Living room.
    fixed(
        physics,
        "sofa",
        &[
            (cuboid([0.42, 1.0, 0.22], [0.52, 3.6, 0.22]), FABRIC),
            (cuboid([0.12, 1.0, 0.25], [0.22, 3.6, 0.65]), FABRIC),
            (cuboid([0.42, 0.1, 0.3], [0.52, 2.5, 0.3]), FABRIC),
            (cuboid([0.42, 0.1, 0.3], [0.52, 4.7, 0.3]), FABRIC),
        ],
    );
    surfaces.push(table(
        physics,
        "coffee table",
        [1.5, 3.05],
        [2.5, 4.15],
        0.42,
        true,
    ));
    fixed(
        physics,
        "bookshelf",
        &[(cuboid([0.5, 0.17, 0.8], [1.2, 7.78, 0.8]), DARK_WOOD)],
    );
    fixed(
        physics,
        "side table",
        &[(upright_cylinder(0.25, 0.28, [0.55, 5.4, 0.28]), WOOD)],
    );
    fixed(
        physics,
        "tv stand",
        &[
            (cuboid([0.2, 0.8, 0.25], [4.7, 3.6, 0.25]), DARK_WOOD),
            (cuboid([0.03, 0.6, 0.35], [4.75, 3.6, 0.85]), 0x202428),
        ],
    );
    fixed(
        physics,
        "plant",
        &[
            (upright_cylinder(0.18, 0.2, [4.55, 7.5, 0.2]), 0x7a4b2a),
            (
                ColliderBuilder::ball(0.3).translation(vector![4.55, 7.5, 0.65]),
                0x3f7a3a,
            ),
        ],
    );

    // Kitchen.
    fixed(
        physics,
        "counter",
        &[(cuboid([1.8, 0.3, 0.45], [7.7, 7.6, 0.45]), WHITE)],
    );
    fixed(
        physics,
        "fridge",
        &[(cuboid([0.35, 0.35, 0.9], [9.5, 7.5, 0.9]), METAL)],
    );
    surfaces.push(table(
        physics,
        "dining table",
        [6.4, 5.0],
        [7.8, 5.85],
        0.74,
        false,
    ));
    chair(physics, "chair 1", [6.8, 4.55], 0.0);
    chair(
        physics,
        "chair 2",
        [8.15, 5.42],
        std::f32::consts::FRAC_PI_2,
    );

    // Bedroom.
    fixed(
        physics,
        "bed",
        &[
            (cuboid([0.95, 0.75, 0.25], [8.95, 1.0, 0.25]), WHITE),
            (cuboid([0.05, 0.75, 0.45], [9.85, 1.0, 0.45]), DARK_WOOD),
        ],
    );
    fixed(
        physics,
        "wardrobe",
        &[(cuboid([0.6, 0.3, 0.95], [5.75, 0.4, 0.95]), WOOD)],
    );
    surfaces.push(table(physics, "desk", [8.8, 3.1], [9.9, 3.9], 0.72, true));
    dynamic(
        physics,
        "cardboard box",
        [7.2, 2.4, 0.2],
        0.4,
        0.2,
        1.5,
        CARDBOARD,
    );

    World {
        items: Vec::new(),
        surfaces,
        size_m,
        start: [1.4, 1.2, 0.3],
        routes: APARTMENT_ROUTES,
    }
}

/// The floor and the walls, under `names`: around the plan, and `inner`, each as
/// (x0, y0, x1, y1) along its centre line.
pub(crate) fn floor_and_walls(
    physics: &mut Physics,
    names: [&str; 2],
    [w, d]: [f32; 2],
    inner: &[[f32; 4]],
) {
    physics.add(
        names[0],
        RigidBodyBuilder::fixed().build(),
        vec![(
            cuboid(
                [w / 2.0 + 0.5, d / 2.0 + 0.5, 0.05],
                [w / 2.0, d / 2.0, -0.05],
            )
            .collision_groups(groups(ENV))
            .friction(1.0),
            FLOOR,
        )],
    );
    let h = WALL_H / 2.0;
    let t = WALL_T / 2.0;
    let mut walls = vec![
        [0.0, 0.0, w, 0.0],
        [0.0, d, w, d],
        [0.0, 0.0, 0.0, d],
        [w, 0.0, w, d],
    ];
    walls.extend_from_slice(inner);
    let colliders = walls
        .iter()
        .map(|&[x0, y0, x1, y1]| {
            let half = if x0 == x1 {
                [t, (y1 - y0).abs() / 2.0 + t, h]
            } else {
                [(x1 - x0).abs() / 2.0 + t, t, h]
            };
            (
                cuboid(half, [(x0 + x1) / 2.0, (y0 + y1) / 2.0, h]).collision_groups(groups(ENV)),
                WALL,
            )
        })
        .collect();
    physics.add(names[1], RigidBodyBuilder::fixed().build(), colliders);
}

pub(crate) fn fixed(physics: &mut Physics, name: &str, parts: &[(ColliderBuilder, Rgb)]) {
    let parts = parts
        .iter()
        .map(|(c, rgb)| (c.clone().collision_groups(groups(ENV)).friction(0.8), *rgb))
        .collect();
    physics.add(name, RigidBodyBuilder::fixed().build(), parts);
}

/// A table: a top 4 cm thick at `height_m` over legs at its corners, or a solid block when
/// `solid` (a low coffee table or a desk with drawers).
pub(crate) fn table(
    physics: &mut Physics,
    name: &str,
    min: [f32; 2],
    max: [f32; 2],
    height_m: f32,
    solid: bool,
) -> Surface {
    let c = [(min[0] + max[0]) / 2.0, (min[1] + max[1]) / 2.0];
    let half = [(max[0] - min[0]) / 2.0, (max[1] - min[1]) / 2.0];
    let mut parts = vec![(
        cuboid([half[0], half[1], 0.02], [c[0], c[1], height_m - 0.02]),
        WOOD,
    )];
    if solid {
        let inset = 0.06;
        let body_h = (height_m - 0.04) / 2.0;
        parts.push((
            cuboid(
                [half[0] - inset, half[1] - inset, body_h],
                [c[0], c[1], body_h],
            ),
            DARK_WOOD,
        ));
    } else {
        let leg_h = (height_m - 0.04) / 2.0;
        for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
            parts.push((
                upright_cylinder(
                    0.025,
                    leg_h,
                    [
                        c[0] + sx * (half[0] - 0.06),
                        c[1] + sy * (half[1] - 0.06),
                        leg_h,
                    ],
                ),
                DARK_WOOD,
            ));
        }
    }
    fixed(physics, name, &parts);
    Surface {
        name: name.to_string(),
        min,
        max,
        height_m,
    }
}

/// A chair facing `yaw` (0: its back to the south): a seat at 0.45 m on four thin legs.
pub(crate) fn chair(physics: &mut Physics, name: &str, at: [f32; 2], yaw: f32) {
    let mut parts = vec![(cuboid([0.21, 0.21, 0.02], [0.0, 0.0, 0.45]), WOOD)];
    for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
        parts.push((
            upright_cylinder(0.015, 0.215, [sx * 0.18, sy * 0.18, 0.215]),
            DARK_WOOD,
        ));
    }
    parts.push((cuboid([0.21, 0.02, 0.22], [0.0, -0.2, 0.69]), WOOD));
    let parts: Vec<_> = parts
        .into_iter()
        .map(|(c, rgb)| (c.collision_groups(groups(ENV)).friction(0.8), rgb))
        .collect();
    physics.add(
        name,
        RigidBodyBuilder::fixed()
            .translation(vector![at[0], at[1], 0.0])
            .rotation(vector![0.0, 0.0, yaw])
            .build(),
        parts,
    );
}

/// A loose box that the robot can push.
pub(crate) fn dynamic(
    physics: &mut Physics,
    name: &str,
    at: [f32; 3],
    size_xy: f32,
    half_h: f32,
    mass: f32,
    rgb: Rgb,
) {
    physics.add(
        name,
        RigidBodyBuilder::dynamic()
            .translation(vector![at[0], at[1], at[2]])
            .build(),
        vec![(
            ColliderBuilder::cuboid(size_xy / 2.0, size_xy / 2.0, half_h)
                .mass(mass)
                .friction(0.6)
                .collision_groups(groups(OBJECT)),
            rgb,
        )],
    );
}

/// A 5 cm cube of 200 g resting on a surface at `height_m`.
fn item(physics: &mut Physics, name: &str, at: [f32; 2], height_m: f32, rgb: Rgb) -> Item {
    let size = 0.05;
    let body = physics.add(
        name,
        RigidBodyBuilder::dynamic()
            .translation(vector![at[0], at[1], height_m + size / 2.0 + 0.001])
            .ccd_enabled(true)
            .build(),
        vec![(
            ColliderBuilder::cuboid(size / 2.0, size / 2.0, size / 2.0)
                .mass(0.1)
                .friction(0.9)
                .collision_groups(groups(OBJECT)),
            rgb,
        )],
    );
    Item {
        name: name.to_string(),
        body,
        size_m: Some(size),
        height_m: size,
        rgb,
        model: Model {
            above: Vec::new(),
            colors: vec![(rgb, 1.0)],
            poses: vec![Pose {
                high: [0.9 * size, 1.1 * size],
                across: [0.9 * size, 1.5 * size],
            }],
        },
        grip: 0.9,
        crush_n: None,
        crushed: false,
    }
}
