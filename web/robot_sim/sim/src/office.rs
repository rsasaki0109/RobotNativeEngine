//! The office: three rooms alike along a corridor, a meeting room, cubicles, a store at the end of
//! a passage hardly wider than the robot turns, and a break room.
//!
//! The plan is 14 × 10 m. The corridor runs along the whole of it at y 4.2 to 5.8, with the rooms
//! alike and the meeting room to the south. The body names start with `office`: unlike the
//! apartment's they have no models, and the page draws their shapes.

use crate::physics::{cuboid, upright_cylinder, Physics, Rgb};
use crate::world::{
    chair, dynamic, fixed, floor_and_walls, item, table, World, CARDBOARD, DARK_WOOD, FABRIC,
    METAL, WHITE, WOOD,
};

const PANEL: Rgb = 0x6f8296;
const LEAVES: Rgb = 0x3f7a3a;

pub const SIZE_M: [f32; 2] = [14.0, 10.0];

/// Along the corridor to the break room, around the cubicles, and between two rooms. They keep to
/// the north side of the corridor, which leaves the robot room to pass.
pub const ROUTES: &[crate::people::Route] = &[
    (
        &[
            [0.8, 5.33],
            [11.85, 5.33],
            [12.05, 5.9],
            [12.05, 6.7],
            [12.05, 5.9],
            [11.85, 5.33],
        ],
        false,
    ),
    (
        &[
            [3.0, 5.33],
            [3.0, 6.5],
            [2.37, 7.2],
            [2.37, 8.7],
            [3.0, 9.1],
            [3.63, 8.7],
            [3.63, 7.2],
            [3.0, 6.5],
            [3.0, 5.33],
            [4.8, 5.33],
            [5.2, 4.9],
            [5.2, 3.2],
            [5.2, 4.9],
            [4.8, 5.33],
        ],
        false,
    ),
    (
        &[
            [8.7, 2.4],
            [8.7, 4.9],
            [9.2, 5.33],
            [11.6, 5.33],
            [12.25, 4.9],
            [12.25, 3.5],
            [12.25, 4.9],
            [11.6, 5.33],
            [9.2, 5.33],
            [8.7, 4.9],
        ],
        false,
    ),
];

/// Builds the office into `physics`.
pub fn build(physics: &mut Physics) -> World {
    floor_and_walls(
        physics,
        ["office floor", "office walls"],
        SIZE_M,
        &[
            // South of the corridor: a doorway of 1 m to each room.
            [0.0, 4.2, 1.2, 4.2],
            [2.2, 4.2, 4.7, 4.2],
            [5.7, 4.2, 8.2, 4.2],
            [9.2, 4.2, 11.7, 4.2],
            [12.8, 4.2, 14.0, 4.2],
            [3.5, 0.0, 3.5, 4.2],
            [7.0, 0.0, 7.0, 4.2],
            [10.5, 0.0, 10.5, 4.2],
            // North of it: the cubicles, the passage to the store, and the break room.
            [0.0, 5.8, 2.4, 5.8],
            [3.6, 5.8, 6.0, 5.8],
            [7.1, 5.8, 11.5, 5.8],
            [12.6, 5.8, 14.0, 5.8],
            [6.0, 5.8, 6.0, 10.0],
            [7.1, 5.8, 7.1, 8.6],
            [7.1, 9.7, 7.1, 10.0],
            [10.0, 5.8, 10.0, 10.0],
        ],
    );
    let mut surfaces = Vec::new();
    for (k, x) in [0.0, 3.5, 7.0].into_iter().enumerate() {
        let n = k + 1;
        surfaces.push(table(
            physics,
            &format!("office desk {n}"),
            [x + 1.0, 0.1],
            [x + 2.5, 0.8],
            0.74,
            false,
        ));
        chair(
            physics,
            &format!("office chair {n}"),
            [x + 1.75, 1.15],
            std::f32::consts::PI,
        );
        fixed(
            physics,
            &format!("office cabinet {n}"),
            &[(cuboid([0.2, 0.5, 0.6], [x + 3.2, 3.0, 0.6]), METAL)],
        );
    }

    // Meeting room.
    surfaces.push(table(
        physics,
        "office meeting table",
        [11.6, 1.2],
        [13.0, 2.6],
        0.74,
        false,
    ));
    let quarter = std::f32::consts::FRAC_PI_2;
    for (k, (at, yaw)) in [
        ([12.3, 0.95], 0.0),
        ([12.3, 2.85], 2.0 * quarter),
        ([11.35, 1.9], -quarter),
        ([13.25, 1.9], quarter),
    ]
    .into_iter()
    .enumerate()
    {
        chair(physics, &format!("office meeting chair {}", k + 1), at, yaw);
    }

    // Cubicles between panels; the western one is a dead end.
    fixed(
        physics,
        "office panels",
        &[
            (cuboid([0.03, 0.95, 0.6], [1.9, 7.95, 0.6]), PANEL),
            (cuboid([0.03, 0.95, 0.6], [4.1, 7.95, 0.6]), PANEL),
            (cuboid([0.95, 0.03, 0.6], [0.95, 8.9, 0.6]), PANEL),
        ],
    );
    surfaces.push(table(
        physics,
        "office cubicle desk 1",
        [0.1, 7.3],
        [0.8, 8.7],
        0.74,
        false,
    ));
    surfaces.push(table(
        physics,
        "office cubicle desk 2",
        [5.2, 7.3],
        [5.9, 8.7],
        0.74,
        false,
    ));
    chair(physics, "office cubicle chair 1", [1.1, 8.1], -quarter);
    chair(physics, "office cubicle chair 2", [4.9, 8.1], quarter);
    fixed(
        physics,
        "office plant",
        &[
            (upright_cylinder(0.18, 0.2, [3.0, 8.0, 0.2]), DARK_WOOD),
            (upright_cylinder(0.16, 0.4, [3.0, 8.0, 0.8]), LEAVES),
        ],
    );
    fixed(
        physics,
        "office printer",
        &[(cuboid([0.3, 0.2, 0.5], [3.0, 9.74, 0.5]), WHITE)],
    );

    // Store.
    fixed(
        physics,
        "office shelves",
        &[
            (cuboid([0.2, 0.9, 0.8], [8.5, 7.3, 0.8]), WOOD),
            (cuboid([0.2, 1.8, 0.8], [9.75, 7.8, 0.8]), WOOD),
        ],
    );

    // Break room.
    fixed(
        physics,
        "office sofa",
        &[
            (cuboid([1.0, 0.35, 0.21], [12.0, 9.55, 0.21]), FABRIC),
            (cuboid([1.0, 0.1, 0.2], [12.0, 9.82, 0.6]), FABRIC),
        ],
    );
    surfaces.push(table(
        physics,
        "office low table",
        [11.4, 7.4],
        [12.6, 8.1],
        0.42,
        true,
    ));
    fixed(
        physics,
        "office counter",
        &[(cuboid([0.25, 1.0, 0.45], [13.7, 7.5, 0.45]), WHITE)],
    );
    // On the way in the corridor, but not across it.
    dynamic(
        physics,
        "office box",
        [10.3, 4.42, 0.2],
        0.4,
        0.2,
        1.5,
        CARDBOARD,
    );

    let items = vec![
        item(physics, "red cube", [11.7, 7.6], 0.42, 0xd23c32),
        item(physics, "blue cube", [12.25, 7.85], 0.42, 0x2f6bd6),
        item(physics, "green cube", [1.25, 0.5], 0.74, 0x2fa84f),
        item(physics, "yellow cube", [6.1, 1.9], 0.0, 0xe2b31b),
    ];
    World {
        items,
        surfaces,
        size_m: SIZE_M,
        start: [1.0, 5.0, 0.0],
        routes: ROUTES,
    }
}
