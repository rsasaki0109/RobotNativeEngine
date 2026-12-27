//! The table, the drawer unit and the roll of tape, as files the simulator
//! loads.

use rne_core::DeterministicRng;
use rne_math::{Quat, Transform3, Vec3};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

/// Height of the table.
pub(crate) const TABLE_M: f64 = 0.60;
/// From one drawer to the next, and the outside of the unit, deep and wide.
pub(crate) const PITCH_M: f64 = 0.12;
const DEEP_M: f64 = 0.26;
pub(crate) const WIDE_M: f64 = 0.24;
const BOARD_M: f64 = 0.008;
/// A drawer's front, how far its bar stands off it, and how far it opens.
const FRONT_M: f64 = 0.09;
const FRONT_THICK_M: f64 = 0.008;
pub(crate) const BAR_M: f64 = 0.042;
pub(crate) const BAR_HALF_M: f64 = 0.005;
/// How long the bar is.
pub(crate) const LONG_M: f64 = 0.13;
pub(crate) const OPENS_M: f64 = 0.23;
/// Top of a drawer's floor over the middle of its front.
pub(crate) const FLOOR_M: f64 = -0.038;
/// The roll of tape.
pub(crate) const ROLL_M: f64 = 0.042;
pub(crate) const HOLE_M: f64 = 0.032;
pub(crate) const TALL_M: f64 = 0.048;
const ROLL_KG: f64 = 0.12;
const SIDES: usize = 16;

/// Boards on the floor, 2 to 10 mm thick, and how wide they are.
const BOARDS: usize = 3;
const BOARD_WIDE_M: f64 = 0.3;
/// Where the way of the boards ends: the heels come to stand 0.1 m from here.
const LAST_BOARD_M: f64 = -0.35;

/// How far from square to the table the unit may stand.
const ASKEW_RAD: f64 = 0.25;

/// Links of the drawers, lowest first.
pub(crate) const DRAWERS: [&str; 3] = ["drawer_bottom", "drawer_middle", "drawer_top"];
/// Link of the roll.
pub(crate) const ROLL: &str = "tape_roll";

/// A shove from the side, front or back.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Shove {
    /// When it begins; it lasts [`SHOVE_S`].
    pub(crate) at_s: f64,
    pub(crate) force_n: Vec3,
}

/// How long a shove lasts, and how hard it is.
pub(crate) const SHOVE_S: f64 = 0.15;
const SHOVE_N: f64 = 20.0;

/// Where things stand at the start.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Room {
    /// Face of the closed drawers, and the middle of the unit across.
    pub(crate) unit: [f64; 2],
    /// How far the unit is turned to the left on the table.
    pub(crate) turned: f64,
    /// The roll in the middle drawer, back from the front's face and across
    /// from the unit's middle.
    pub(crate) roll: [f64; 2],
    /// Where the robot starts, and its heading to the left.
    pub(crate) robot: [f64; 3],
    /// Thin boards on the floor: where, and how thick.
    pub(crate) boards: [[f64; 3]; BOARDS],
    /// Shoves against the chest.
    pub(crate) shoves: [Shove; 3],
}

impl Room {
    /// The room of a seed: the unit and the roll moved about.
    pub(crate) fn new(seed: u64) -> Self {
        let mut dice = DeterministicRng::new(173 + seed);
        let mut about = |middle: f64, by: f64| middle + dice.uniform_f64(-by, by);
        let unit = [about(0.52, 0.03), about(0.18, 0.06)];
        let roll = [about(0.062, 0.006), about(0.0, 0.04)];
        let robot = [about(-1.35, 0.15), about(0.0, 0.5), about(0.0, 0.4)];
        // Along the way, but not where the robot starts nor where it works.
        let boards = std::array::from_fn(|k| {
            let part = (k as f64 + 0.5) / BOARDS as f64;
            let from = robot[0] + 0.35 + 0.5 * BOARD_WIDE_M;
            [
                from + (LAST_BOARD_M - from) * part,
                robot[1] * (1.0 - part) + about(0.0, 0.2),
                about(0.006, 0.004),
            ]
        });
        // On the first walk, on the second, and at work.
        let shoves = [(4.0, 2.0), (10.7, 1.0), (32.0, 14.0)].map(|(middle, by)| {
            let toward = Quat::from_rotation_y(about(0.0, std::f64::consts::PI));
            Shove {
                at_s: about(middle, by),
                force_n: toward * Vec3::X * SHOVE_N,
            }
        });
        // As someone put it down.
        let turned = about(0.0, ASKEW_RAD);
        Self {
            unit,
            turned,
            roll,
            robot,
            boards,
            shoves,
        }
    }

    /// The robot's own frame at the start.
    pub(crate) fn start(&self) -> Transform3 {
        let [x, z, heading] = self.robot;
        Transform3::from_translation_rotation(Vec3::new(x, 0.0, z), Quat::from_rotation_y(heading))
    }

    /// Height of the middle of a drawer's front.
    pub(crate) fn drawer_m(drawer: usize) -> f64 {
        TABLE_M + PITCH_M * (drawer as f64 + 0.5)
    }

    /// Writes the files of this room to a directory and returns the scene's.
    pub(crate) fn write(&self, dir: &Path) -> std::io::Result<PathBuf> {
        std::fs::create_dir_all(dir)?;
        let assets = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets");
        let g1 = assets.join("robots/g1_description/g1_29dof_with_hand.rne.visual.urdf");
        std::fs::write(dir.join("unit.urdf"), unit_urdf())?;
        std::fs::write(dir.join("roll.urdf"), roll_urdf())?;
        let [face, across] = self.unit;
        let foot = Vec3::new(face, TABLE_M, across);
        let turned = Quat::from_rotation_y(self.turned);
        let up = Self::drawer_m(1) - TABLE_M + FLOOR_M + 0.5 * TALL_M + 0.001;
        let roll = foot + turned * Vec3::new(self.roll[0], up, self.roll[1]);
        let robots = [
            (
                "g1",
                g1.display().to_string(),
                "dynamic",
                Vec3::Y * 0.82,
                0.0,
            ),
            ("unit", "unit.urdf".into(), "fixed", foot, self.turned),
            ("roll", "roll.urdf".into(), "dynamic", roll, self.turned),
        ];
        let mut scene =
            String::from("[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\n\n[ground]\nenabled = true\n");
        for (name, urdf, base, at, turned) in robots {
            let file = format!("{name}.rne.robot.toml");
            let text = format!(
                "kind = \"urdf\"\nmodel_name = \"{name}\"\n\n[urdf]\npath = \"{urdf}\"\n\
                 base_body_type = \"{base}\"\n\
                 initial_translation_m = [{:.5}, {:.5}, {:.5}]\n\
                 initial_rotation_rpy = [-1.5707963267948966, {turned:.6}, 0.0]\n\
                 articulation = true\nmultibody = true\nself_collisions = false\n\
                 use_declared_inertial_masses = true\npreserve_collision_parts = true\n\
                 convex_mesh_collisions = true\nuse_joint_origin_rpy = true\nweld_fixed_children = true\n",
                at.x, at.y, at.z
            );
            std::fs::write(dir.join(&file), text)?;
            write!(scene, "\n[[robots]]\npath = \"{file}\"\n").expect("write to a string");
        }
        let mut stand = |name: &str, at: Vec3, turned: f64, size: Vec3| {
            let shape = format!(
                "shape = \"box\", size_m = [{:.4}, {:.4}, {:.4}]",
                size.x, size.y, size.z
            );
            write!(
                scene,
                "\n[[objects]]\nname = \"{name}\"\nfriction = 0.8\n\
                 translation_m = [{:.5}, {:.5}, {:.5}]\n\
                 rotation_rpy_rad = [0.0, {turned:.6}, 0.0]\n\
                 visual = {{ {shape}, color_rgba = [0.86, 0.88, 0.90, 1.0] }}\n\
                 collision = {{ {shape} }}\n",
                at.x, at.y, at.z
            )
            .expect("write to a string");
        };
        let table = Vec3::new(0.68, TABLE_M - 0.02, 0.1);
        stand("table", table, 0.0, Vec3::new(0.8, 0.04, 1.3));
        for (name, (at, size)) in frame_names().iter().zip(frame()) {
            stand(name, foot + turned * at, self.turned, size);
        }
        for (k, [x, z, thick]) in self.boards.iter().enumerate() {
            let at = Vec3::new(*x, 0.5 * thick, *z);
            stand(
                &format!("board_{k}"),
                at,
                0.0,
                Vec3::new(BOARD_WIDE_M, *thick, BOARD_WIDE_M),
            );
        }
        let path = dir.join("room.rne.scene.toml");
        std::fs::write(&path, scene)?;
        Ok(path)
    }
}

/// A link of boxes: middle, size and color of each.
fn link(name: &str, mass_kg: f64, boxes: &[([f64; 3], [f64; 3], f64, &str)]) -> String {
    let mut text = format!(
        "  <link name=\"{name}\">\n    <inertial><mass value=\"{mass_kg}\"/>\
         <inertia ixx=\"{0}\" ixy=\"0\" ixz=\"0\" iyy=\"{0}\" iyz=\"0\" izz=\"{0}\"/></inertial>\n",
        mass_kg * 0.0025
    );
    for (at, size, turn, color) in boxes {
        for part in ["visual", "collision"] {
            write!(
                text,
                "    <{part}><origin xyz=\"{:.5} {:.5} {:.5}\" rpy=\"0 0 {turn:.6}\"/>\
                 <geometry><box size=\"{:.5} {:.5} {:.5}\"/></geometry>",
                at[0], at[1], at[2], size[0], size[1], size[2]
            )
            .expect("write to a string");
            if part == "visual" {
                write!(
                    text,
                    "<material name=\"{}\"><color rgba=\"{color} 1\"/></material>",
                    color.replace(' ', "_")
                )
                .expect("write to a string");
            }
            writeln!(text, "</{part}>").expect("write to a string");
        }
    }
    text + "  </link>\n"
}

/// The table top.
pub(crate) const WHITE: [f64; 3] = [0.86, 0.88, 0.90];
/// Clear plastic.
pub(crate) const CLEAR: [f64; 3] = [0.55, 0.70, 0.80];
const DARK: &str = "0.10 0.11 0.13";
const PINK: &str = "0.86 0.16 0.34";

/// Boards and posts around the drawers: middle and size, in the world's axes
/// from under the middle of the closed fronts.
fn frame() -> Vec<(Vec3, Vec3)> {
    let middle = 0.5 * DEEP_M + FRONT_THICK_M;
    let tall = PITCH_M * DRAWERS.len() as f64;
    let mut boards = Vec::new();
    for level in 0..=DRAWERS.len() {
        let up = (PITCH_M * level as f64).max(0.5 * BOARD_M);
        boards.push((
            Vec3::new(middle, up, 0.0),
            Vec3::new(DEEP_M, BOARD_M, WIDE_M),
        ));
    }
    for side in [-1.0, 1.0] {
        for x in [FRONT_THICK_M + 0.012, FRONT_THICK_M + DEEP_M - 0.012] {
            boards.push((
                Vec3::new(x, 0.5 * tall, side * 0.5 * (WIDE_M - BOARD_M)),
                Vec3::new(0.024, tall, BOARD_M),
            ));
        }
    }
    boards
}

/// Names of the boards and posts.
pub(crate) fn frame_names() -> Vec<String> {
    (0..frame().len()).map(|k| format!("frame_{k}")).collect()
}

/// Three drawers that slide on a bare rail; its origin is under the middle of
/// the closed fronts.
fn unit_urdf() -> String {
    let mut text = String::from("<?xml version=\"1.0\"?>\n<robot name=\"unit\">\n");
    let clear = CLEAR.map(|part| part.to_string()).join(" ");
    let clear = clear.as_str();
    text += &link("rail", 4.0, &[]);
    let (inside, deep) = (WIDE_M - 2.0 * BOARD_M - 0.008, DEEP_M - 0.02);
    let back = FRONT_THICK_M + 0.5 * deep;
    for (level, name) in DRAWERS.iter().enumerate() {
        let wall = 0.05;
        let up = FLOOR_M + 0.5 * wall;
        let mut parts = vec![
            (
                [0.5 * FRONT_THICK_M, 0.0, 0.0],
                [FRONT_THICK_M, WIDE_M - 0.006, FRONT_M],
                0.0,
                clear,
            ),
            (
                [back, 0.0, FLOOR_M - 0.003],
                [deep, inside, 0.006],
                0.0,
                clear,
            ),
            (
                [FRONT_THICK_M + deep, 0.0, up],
                [0.004, inside, wall],
                0.0,
                clear,
            ),
            (
                [-BAR_M, 0.0, 0.0],
                [2.0 * BAR_HALF_M, LONG_M, 2.0 * BAR_HALF_M],
                0.0,
                DARK,
            ),
        ];
        for side in [-1.0, 1.0] {
            parts.push((
                [back, side * 0.5 * inside, up],
                [deep, 0.004, wall],
                0.0,
                clear,
            ));
            parts.push((
                [-0.5 * BAR_M, side * 0.06, 0.0],
                [BAR_M, 0.01, 2.0 * BAR_HALF_M],
                0.0,
                DARK,
            ));
        }
        text += &link(name, 0.5, &parts);
        write!(
            text,
            "  <joint name=\"{name}_slide\" type=\"prismatic\">\n    \
             <origin xyz=\"0 0 {:.4}\"/><parent link=\"rail\"/><child link=\"{name}\"/>\n    \
             <axis xyz=\"-1 0 0\"/><limit lower=\"0\" upper=\"{OPENS_M}\" effort=\"0\" velocity=\"3\"/>\n    \
             <dynamics damping=\"4.0\" friction=\"1.5\"/>\n  </joint>\n",
            PITCH_M * (level as f64 + 0.5)
        )
        .expect("write to a string");
    }
    text + "</robot>\n"
}

/// A ring of flat staves.
fn roll_urdf() -> String {
    let (middle, thick) = (0.5 * (ROLL_M + HOLE_M), ROLL_M - HOLE_M);
    let turn = std::f64::consts::TAU / SIDES as f64;
    let along = 2.0 * ROLL_M * (0.5 * turn).tan();
    let staves: Vec<_> = (0..SIDES)
        .map(|k| {
            let at = turn * k as f64;
            (
                [middle * at.cos(), middle * at.sin(), 0.0],
                [thick, along, TALL_M],
                at,
                PINK,
            )
        })
        .collect();
    format!(
        "<?xml version=\"1.0\"?>\n<robot name=\"roll\">\n{}</robot>\n",
        link(ROLL, ROLL_KG, &staves)
    )
}
