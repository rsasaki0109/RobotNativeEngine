//! How the games look, and filming them.

use crate::play::Match;
use g1_parkour::plant::CONTROL_HZ;
use g1_parkour::stage::{render_film, Block, Finish, Mesh, Recorder, FILM_HZ};
use g1_snowboard::course::Course;
use g1_snowboard::film::{render, Cut};
use rne_math::{Quat, Vec3};
use rne_render::RenderSceneItem;
use rne_world::Transform3;
use std::path::{Path, PathBuf};

/// What is to be drawn beside the robot, and from where.
#[derive(Clone, Debug, Default)]
pub struct Scenery {
    /// What stays in place.
    pub blocks: Vec<Block>,
    /// More that stays in place, and the slope if it is all on snow.
    pub still: Vec<RenderSceneItem>,
    /// The slope that it is played on, instead of the arena.
    pub slope: Option<Course>,
    /// What moves.
    pub moving: Vec<RenderSceneItem>,
    /// What the camera follows.
    pub follow: Vec3,
    /// Eye and focus from there.
    pub shot: (Vec3, Vec3),
}

fn finish(colour: [f32; 3], glow: f32) -> Finish {
    Finish::light(colour, glow)
}

/// A box by its middle.
pub fn cuboid(at: Vec3, turned: Quat, size: Vec3, colour: [f32; 3], glow: f32) -> RenderSceneItem {
    let mut mesh = Mesh::default();
    mesh.cuboid(at, turned, size * 0.5);
    mesh.item(finish(colour, glow))
}

/// A ball.
pub fn ball(at: Vec3, radius_m: f64, colour: [f32; 3], glow: f32) -> RenderSceneItem {
    const ROWS: usize = 10;
    let mut mesh = Mesh::default();
    let on = |row: usize, column: usize| {
        let down = std::f64::consts::PI * row as f64 / ROWS as f64;
        let around = std::f64::consts::PI * column as f64 / ROWS as f64;
        Vec3::new(
            down.sin() * around.cos(),
            down.cos(),
            down.sin() * around.sin(),
        )
    };
    for row in 0..ROWS {
        for column in 0..2 * ROWS {
            let corners = [
                on(row, column),
                on(row, column + 1),
                on(row + 1, column + 1),
                on(row + 1, column),
            ];
            let out = (corners[0] + corners[1] + corners[2] + corners[3]).normalize();
            mesh.quad(
                corners.map(|corner| at + corner * radius_m),
                out,
                [[0.0; 2]; 4],
            );
        }
    }
    mesh.item(finish(colour, glow))
}

/// A bowling pin: white, with a red band.
pub fn pin(pose: Transform3, size: Vec3) -> [RenderSceneItem; 2] {
    let part = |from: f64, to: f64, wide: f64, mesh: &mut Mesh| {
        let middle = Vec3::Y * (size.y * (0.5 * (from + to) - 0.5));
        let half = Vec3::new(wide * size.x, (to - from) * size.y, wide * size.z) * 0.5;
        mesh.cuboid(
            pose.translation + pose.rotation * middle,
            pose.rotation,
            half,
        );
    };
    let (mut white, mut red) = (Mesh::default(), Mesh::default());
    for (from, to, wide) in [(0.0, 0.5, 1.0), (0.5, 0.66, 0.8), (0.74, 1.0, 0.7)] {
        part(from, to, wide, &mut white);
    }
    part(0.66, 0.74, 0.62, &mut red);
    [
        white.item(finish([0.95, 0.95, 0.92], 0.25)),
        red.item(finish([0.9, 0.05, 0.05], 0.6)),
    ]
}

/// Rings facing the archer.
pub fn target(middle: Vec3, radius_m: f64) -> Vec<RenderSceneItem> {
    const RINGS: [[f32; 3]; 5] = [
        [0.95, 0.95, 0.95],
        [0.05, 0.05, 0.06],
        [0.05, 0.35, 0.95],
        [0.95, 0.08, 0.08],
        [1.0, 0.85, 0.05],
    ];
    RINGS
        .iter()
        .enumerate()
        .map(|(ring, colour)| {
            let outer = radius_m * (1.0 - 0.2 * ring as f64);
            let mut mesh = Mesh::default();
            let on = |k: usize| {
                let turn = std::f64::consts::TAU * k as f64 / 40.0;
                middle + Vec3::new(-0.004 * ring as f64, outer * turn.sin(), outer * turn.cos())
            };
            for k in 0..40 {
                let centre = middle - Vec3::X * (0.004 * ring as f64);
                mesh.quad(
                    [centre, on(k), on(k + 1), centre],
                    Vec3::NEG_X,
                    [[0.0; 2]; 4],
                );
                mesh.quad(
                    [centre, on(k + 1), on(k), centre],
                    Vec3::NEG_X,
                    [[0.0; 2]; 4],
                );
            }
            mesh.item(finish(*colour, 0.5))
        })
        .collect()
}

/// An arrow with its tip here.
pub fn arrow(tip: Vec3, way: Vec3) -> RenderSceneItem {
    const LONG_M: f64 = 0.6;
    let turned = Quat::from_rotation_arc(Vec3::X, way);
    let mut mesh = Mesh::default();
    mesh.cuboid(
        tip - way * (0.5 * LONG_M),
        turned,
        Vec3::new(0.5 * LONG_M, 0.006, 0.006),
    );
    for half in [Vec3::new(0.05, 0.03, 0.002), Vec3::new(0.05, 0.002, 0.03)] {
        mesh.cuboid(tip - way * (LONG_M - 0.05), turned, half);
    }
    mesh.item(finish([1.0, 0.45, 0.05], 1.2))
}

/// The bow in one hand and its string in the other, with an arrow on it.
pub fn bow(grip: Vec3, string: Vec3, loaded: bool) -> Vec<RenderSceneItem> {
    let way = (grip - string).normalize();
    let side = Vec3::Y.cross(way).normalize();
    let up = way.cross(side);
    let (mut wood, mut line) = (Mesh::default(), Mesh::default());
    let rod = |mesh: &mut Mesh, a: Vec3, b: Vec3, thick: f64| {
        let along = b - a;
        mesh.cuboid(
            (a + b) * 0.5,
            Quat::from_rotation_arc(Vec3::X, along.normalize()),
            Vec3::new(0.5 * along.length(), thick, thick),
        );
    };
    let limb = |u: f64| grip + up * (0.55 * u) - way * (0.22 * u * u);
    for k in -5_i32..5 {
        let (a, b) = (f64::from(k) / 5.0, f64::from(k + 1) / 5.0);
        rod(&mut wood, limb(a), limb(b), 0.011);
    }
    for end in [-1.0, 1.0] {
        rod(&mut line, limb(end), string, 0.002);
    }
    let mut items = vec![
        wood.item(finish([0.75, 0.3, 0.08], 0.4)),
        line.item(finish([0.95, 0.95, 0.95], 0.8)),
    ];
    if loaded {
        items.push(arrow(string + way * 0.6, way));
    }
    items
}

/// A row of coins, seen from the side they are met from.
pub fn coins(places: &[Vec3], turn_rad: f64) -> RenderSceneItem {
    let mut mesh = Mesh::default();
    let turned = Quat::from_rotation_y(turn_rad);
    for at in places {
        // Three boxes make a disc of twelve corners.
        for k in 0..3 {
            let about = turned * Quat::from_rotation_x(f64::from(k) * std::f64::consts::FRAC_PI_6);
            mesh.cuboid(*at, about, Vec3::new(0.03, 0.2, 0.2));
        }
    }
    mesh.item(finish([1.0, 0.72, 0.05], 0.9))
}

/// A gate of two poles with a flag each, `wide_m` apart.
pub fn gate(foot: Vec3, wide_m: f64, red: bool) -> RenderSceneItem {
    let mut mesh = Mesh::default();
    for side in [-0.5, 0.5] {
        let pole = foot + Vec3::new(0.0, 0.8, side * wide_m);
        mesh.cuboid(pole, Quat::IDENTITY, Vec3::new(0.03, 0.8, 0.03));
        let flag = pole + Vec3::new(0.0, 0.5, side * 0.6);
        mesh.cuboid(flag, Quat::IDENTITY, Vec3::new(0.01, 0.25, 0.3));
    }
    let colour = if red {
        [0.95, 0.05, 0.08]
    } else {
        [0.05, 0.25, 0.95]
    };
    mesh.item(finish(colour, 0.5))
}

fn encode(frames: &Path, gif: &Path) -> std::io::Result<()> {
    let script = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/encode_gif.py");
    let status = std::process::Command::new("python3")
        .arg(script)
        .args([frames, gif])
        .args(["--fps", "12", "--colors", "128"])
        .status()?;
    if status.success() {
        Ok(())
    } else {
        Err(std::io::Error::other("encode_gif.py failed"))
    }
}

/// Films a match as it is played.
#[derive(Debug)]
pub struct Camera {
    recorder: Recorder,
    ticks: u64,
    fixed: Option<Scenery>,
}

impl Camera {
    /// Films only if `wanted`.
    pub fn new(wanted: bool) -> Self {
        Self {
            recorder: Recorder::new(wanted),
            ticks: 0,
            fixed: None,
        }
    }

    /// Call after every control step.
    pub fn look(&mut self, game: &Match) {
        let every = (CONTROL_HZ / FILM_HZ) as u64;
        self.ticks += 1;
        let mut scenery = if (self.ticks - 1).is_multiple_of(every) {
            game.rules().scenery()
        } else {
            Scenery::default()
        };
        let plant = game.rules().plant();
        if self.fixed.is_none() {
            self.fixed = Some(Scenery {
                blocks: std::mem::take(&mut scenery.blocks),
                still: std::mem::take(&mut scenery.still),
                slope: scenery.slope.take(),
                ..Scenery::default()
            });
        }
        self.recorder
            .record(plant, scenery.follow, scenery.shot, || scenery.moving);
    }

    /// Draws what was filmed as PNG files, and with a path a GIF.
    ///
    /// # Errors
    ///
    /// When there is no renderer or a file cannot be written.
    pub fn develop(
        &self,
        frames: &Path,
        gif: Option<PathBuf>,
        still: Option<usize>,
    ) -> std::io::Result<()> {
        let Some(fixed) = &self.fixed else {
            return Ok(());
        };
        let moments = &self.recorder.moments;
        let Some(course) = &fixed.slope else {
            return render_film(&fixed.blocks, moments, frames, gif, still);
        };
        let cut = Cut {
            small: gif.is_some(),
            from_s: 0.0,
            to_s: f64::INFINITY,
            still,
        };
        render(course, &fixed.still, moments, frames, &cut)?;
        if let (Some(gif), None) = (gif, still) {
            encode(frames, &gif)?;
        }
        Ok(())
    }
}
