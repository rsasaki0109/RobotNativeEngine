//! What a run looks like: a slope with trees on a clear day.

use crate::course::Course;
use crate::rider::{Rider, STANCE_M};
use crate::snow::{Board, LENGTH_M, SIDECUT_M, WIDTH_M};
use g1_parkour::plant::State;
use g1_parkour::stage::{write_png, Finish, Mesh, Moment, Recorder, FILM_HZ};
use rne_math::{Mat4, Quat, Transform3, Vec3};
use rne_render::{
    Camera, EnvironmentLighting, EnvironmentMap, RenderBackend, RenderScene, RenderSceneItem,
};
use rne_render_wgpu::{SunLight, WgpuRenderBackend};
use std::path::Path;
use std::sync::Arc;

/// How far the slope is drawn to each side, and where the trees begin.
const HALF_M: f64 = 150.0;
const TREES_M: f64 = 13.0;
/// The snow is drawn where the board rides in it, a little under where it
/// begins to hold.
const PRESSED_M: f64 = 0.015;
/// So many pieces of the track behind the board are drawn.
const TRACK: usize = 150;

/// Records a run.
#[derive(Debug)]
pub struct Film {
    /// What it has recorded.
    pub recorder: Recorder,
    board: RenderSceneItem,
    straps: RenderSceneItem,
    track: Vec<RenderSceneItem>,
    /// Both edges of the board, when they last were in the snow.
    edges: Option<[Vec3; 2]>,
    steps: u64,
}

impl Film {
    /// Records only if `wanted`.
    pub fn new(wanted: bool) -> Self {
        Self {
            recorder: Recorder::new(wanted),
            board: board(),
            straps: straps(),
            track: Vec::new(),
            edges: None,
            steps: 0,
        }
    }

    /// Call at every control step, with what presses the board to the snow.
    pub fn see(&mut self, course: &Course, rider: &Rider, state: &State, board: &Board, load: f64) {
        if self.steps.is_multiple_of(20) {
            let edge = |side: f64| {
                let at = board.at + board.turned * Vec3::new(0.0, 0.0, 0.5 * side * WIDTH_M);
                Vec3::new(at.x, course.height(at.x) + 0.003, at.z)
            };
            let now = (load > 0.0).then(|| [edge(-1.0), edge(1.0)]);
            if let (Some([a, b]), Some([c, d])) = (self.edges, now) {
                let mut mesh = Mesh::default();
                mesh.quad([a, b, d, c], course.normal(d.x), [[0.0; 2]; 4]);
                let blue = Finish::matte([0.30, 0.42, 0.62]);
                self.track.push(mesh.item(blue));
            }
            self.edges = now;
        }
        self.steps += 1;
        // The camera is late by a few frames; it aims ahead of the robot.
        let follow = state.com + state.com_velocity * 0.21;
        let x = board.at.x;
        let near = course
            .lips_m
            .iter()
            .any(|lip| (-14.0..34.0).contains(&(x - lip)));
        let shot = if near {
            (Vec3::new(1.2, 0.3, 5.4), Vec3::new(0.0, 0.0, 0.0))
        } else {
            (Vec3::new(4.3, 0.6, 2.7), Vec3::new(0.0, -0.1, 0.0))
        };
        let (deck, straps, track) = (&self.board, &self.straps, &self.track);
        self.recorder.record(&rider.plant, follow, shot, || {
            let mut items: Vec<_> = track.iter().rev().skip(1).take(TRACK).cloned().collect();
            items.extend([deck, straps].map(|part| placed(part, board)));
            items
        });
    }
}

fn placed(part: &RenderSceneItem, board: &Board) -> RenderSceneItem {
    let mut part = part.clone();
    part.transform = Transform3 {
        translation: board.at,
        rotation: board.turned,
        scale: Vec3::ONE,
    };
    part
}

/// The board and its bindings where they are now.
pub fn deck(at: &Board) -> [RenderSceneItem; 2] {
    [board(), straps()].map(|part| placed(&part, at))
}

/// The board with its ends bent up, narrow in the middle like its edges.
fn board() -> RenderSceneItem {
    const ENDS_M: f64 = 0.15;
    const PARTS: usize = 40;
    let long = 0.5 * LENGTH_M;
    let across = |part: usize| {
        let x = (long + ENDS_M) * (2.0 * part as f64 / PARTS as f64 - 1.0);
        let past = ((x.abs() - long) / ENDS_M).max(0.0);
        let half = if past > 0.0 {
            let widest = 0.5 * WIDTH_M + long * long / (2.0 * SIDECUT_M);
            widest * (1.0 - 0.97 * past.powi(3)).max(0.0).sqrt()
        } else {
            0.5 * WIDTH_M + x * x / (2.0 * SIDECUT_M)
        };
        (Vec3::new(x, 0.07 * past * past, 0.0), Vec3::Z * half)
    };
    let mut mesh = Mesh::default();
    let up = Vec3::Y * 0.012;
    for part in 0..PARTS {
        let ((a, wide), (b, next)) = (across(part), across(part + 1));
        let normal = (b - a).normalize();
        let normal = Vec3::new(-normal.y, normal.x, 0.0);
        let uv = [[0.0; 2]; 4];
        let top = [a - wide, a + wide, b + next, b - next];
        mesh.quad(top.map(|at| at + up), normal, uv);
        mesh.quad(top, -normal, uv);
        for side in [-1.0, 1.0] {
            let (from, to) = (a + wide * side, b + next * side);
            mesh.quad([from, to, to + up, from + up], Vec3::Z * side, uv);
        }
    }
    mesh.item(Finish::gloss([1.0, 0.16, 0.03]))
}

/// What holds the feet.
fn straps() -> RenderSceneItem {
    let mut mesh = Mesh::default();
    for along in [-STANCE_M, STANCE_M] {
        let middle = Vec3::new(along, 0.024, 0.0);
        mesh.cuboid(middle, Quat::IDENTITY, Vec3::new(0.05, 0.012, 0.11));
    }
    mesh.item(Finish::matte([0.03, 0.03, 0.04]))
}

/// Numbers for where trees stand, the same every time.
fn dice(k: usize) -> f64 {
    let mixed = (k as u64 + 1).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    let mixed = (mixed ^ (mixed >> 29)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    (mixed >> 40) as f64 / (1u64 << 24) as f64
}

/// The slope, groomed in the middle, with poles and trees at its sides.
fn slope(course: &Course) -> Vec<RenderSceneItem> {
    let mut snow = [(); 3].map(|()| Mesh::default());
    let mut lips = Mesh::default();
    let uv = [[0.0; 2]; 4];
    let mut rows: Vec<f64> = (-24..=480).map(f64::from).collect();
    rows.extend(&course.lips_m);
    rows.sort_by(f64::total_cmp);
    for (row, ends) in rows.windows(2).enumerate() {
        // Just this side of a lip, and just past it.
        let (from, to) = (ends[0] + 1.0e-6, ends[1] - 1.0e-6);
        if to <= from {
            continue;
        }
        for (k, z) in [-HALF_M, -TREES_M, -8.0, -4.0, 0.0, 4.0, 8.0, TREES_M]
            .iter()
            .enumerate()
        {
            let next = [-TREES_M, -8.0, -4.0, 0.0, 4.0, 8.0, TREES_M, HALF_M][k];
            let shade = match k {
                0 | 7 => 2,
                _ => (row / 4 + k) % 2,
            };
            let corner = |x: f64, z: f64| Vec3::new(x, course.height(x) - PRESSED_M, z);
            snow[shade].quad(
                [
                    corner(from, *z),
                    corner(from, next),
                    corner(to, next),
                    corner(to, *z),
                ],
                course.normal(0.5 * (from + to)),
                uv,
            );
        }
    }
    for lip in &course.lips_m {
        let (high, low) = (course.height(lip - 1.0e-6), course.height(lip + 1.0e-6));
        let corner = |y: f64, z: f64| Vec3::new(*lip, y, z);
        lips.quad(
            [
                corner(low, -HALF_M),
                corner(low, HALF_M),
                corner(high, HALF_M),
                corner(high, -HALF_M),
            ],
            Vec3::X,
            uv,
        );
    }
    let [light, dark, wild] = snow;
    let mut items = vec![
        light.item(Finish::matte([0.92, 0.95, 1.0])),
        dark.item(Finish::matte([0.80, 0.87, 0.97])),
        wild.item(Finish::matte([0.94, 0.96, 1.0])),
        lips.item(Finish::matte([0.10, 0.30, 0.85])),
    ];
    let mut poles = [(); 2].map(|()| Mesh::default());
    for k in 0..46 {
        for (side, mesh) in [-1.0, 1.0].into_iter().zip(&mut poles) {
            let x = 10.0 * f64::from(k) - 10.0;
            let at = Vec3::new(x, course.height(x) + 0.6, side * 9.5);
            mesh.cuboid(at, Quat::IDENTITY, Vec3::new(0.03, 0.6, 0.03));
            let flag = at + Vec3::new(-0.2, 0.45, 0.0);
            mesh.cuboid(flag, Quat::IDENTITY, Vec3::new(0.2, 0.13, 0.01));
        }
    }
    for (mesh, colour) in poles
        .into_iter()
        .zip([[0.05, 0.25, 0.9], [0.9, 0.05, 0.08]])
    {
        items.push(mesh.item(Finish::matte(colour)));
    }
    items.extend(forest(course));
    items
}

fn forest(course: &Course) -> [RenderSceneItem; 3] {
    let places: Vec<(Vec3, f64)> = (0..520)
        .map(|k| {
            let x = -20.0 + 480.0 * dice(3 * k);
            let side = if k % 2 == 0 { 1.0 } else { -1.0 };
            let z = side * (TREES_M + 1.5 + 34.0 * dice(3 * k + 1).powf(1.4));
            let tall = 2.6 + 3.6 * dice(3 * k + 2);
            (Vec3::new(x, course.height(x), z), tall)
        })
        .collect();
    trees(&places)
}

/// Snowy firs: where they stand and how tall they are.
pub fn trees(places: &[(Vec3, f64)]) -> [RenderSceneItem; 3] {
    const SIDES: usize = 7;
    let [mut trunks, mut green, mut white] = [(); 3].map(|()| Mesh::default());
    for &(foot, tall) in places {
        let trunk = Vec3::new(0.09, 0.12 * tall, 0.09);
        trunks.cuboid(foot + Vec3::Y * trunk.y, Quat::IDENTITY, trunk);
        for tier in 0..3 {
            let up = f64::from(tier);
            let low = foot + Vec3::Y * tall * (0.16 + 0.24 * up);
            let high = low + Vec3::Y * tall * 0.38;
            let wide = tall * (0.25 - 0.06 * up);
            for part in 0..SIDES {
                let round = |part: usize| {
                    let turn = std::f64::consts::TAU * part as f64 / SIDES as f64;
                    Vec3::new(turn.cos(), 0.0, turn.sin())
                };
                let (a, b) = (round(part), round(part + 1));
                let out = ((a + b) * 0.5 + Vec3::Y * 0.6).normalize();
                // Snow lies on the upper part of each tier.
                let ring = |mesh: &mut Mesh, from: f64, to: f64| {
                    let at =
                        |turn: Vec3, up: f64| low.lerp(high, up) + turn * wide * (1.0 - 0.96 * up);
                    mesh.quad(
                        [at(a, from), at(b, from), at(b, to), at(a, to)],
                        out,
                        [[0.0; 2]; 4],
                    );
                };
                ring(&mut green, 0.0, 0.62);
                ring(&mut white, 0.62, 1.0);
            }
        }
    }
    [
        trunks.item(Finish::matte([0.12, 0.07, 0.04])),
        green.item(Finish::matte([0.03, 0.12, 0.07])),
        white.item(Finish::matte([0.92, 0.95, 1.0])),
    ]
}

/// A clear sky over snowy mountains.
fn sky() -> EnvironmentLighting {
    const W: u32 = 1024;
    const H: u32 = 512;
    let mut rgba32f = Vec::with_capacity((W * H * 4) as usize);
    for row in 0..H {
        let up = (0.5 - (f64::from(row) + 0.5) / f64::from(H)) * std::f64::consts::PI;
        for column in 0..W {
            let turn = f64::from(column) / f64::from(W) * std::f64::consts::TAU;
            let jag = |times: f64, by: f64| (1.0 - (turn * times + by).sin().abs()).powf(1.3);
            let ridge =
                0.02 + 0.07 * jag(3.5, 0.4) + 0.035 * jag(9.5, 1.1) + 0.012 * jag(31.0, 0.2);
            let rgb = if up < 0.0 {
                // Down in the valley, hazier the nearer it is.
                let near = (-up * 2.0).min(1.0);
                [0.32 + 0.3 * near, 0.46 + 0.3 * near, 0.80 + 0.25 * near]
            } else if up < ridge {
                // Rock shows where it is low.
                let snow = (up / ridge + 0.35 * jag(57.0, 0.0)).clamp(0.0, 1.0);
                [0.32 + 0.75 * snow, 0.46 + 0.66 * snow, 0.80 + 0.45 * snow]
            } else {
                let high = (up / 1.2).min(1.0).sqrt();
                [0.55 - 0.50 * high, 0.95 - 0.70 * high, 1.70 - 0.45 * high]
            };
            rgba32f.extend(rgb.map(|v: f64| v as f32));
            rgba32f.push(1.0);
        }
    }
    EnvironmentLighting {
        map: Some(Arc::new(
            EnvironmentMap::from_rgba32f(W, H, rgba32f).expect("sky"),
        )),
        intensity: 1.0,
        diffuse_strength: 0.75,
        specular_strength: 0.4,
        rotation_rad: 0.0,
    }
}

/// Eye and focus at each moment. It glides after the robot and stays above
/// the snow.
fn views(course: &Course, moments: &[Moment]) -> Vec<Transform3> {
    let Some(first) = moments.first() else {
        return Vec::new();
    };
    let mut follow = first.follow;
    let (mut eye, mut focus) = first.shot;
    let glide = |moment: &Moment| {
        follow = follow.lerp(moment.follow, 0.16);
        eye = eye.lerp(moment.shot.0, 0.07);
        focus = focus.lerp(moment.shot.1, 0.07);
        let mut from = follow + eye;
        from.y = from.y.max(course.height(from.x) + 0.55);
        look_at(from, follow + focus)
    };
    moments.iter().map(glide).collect()
}

fn look_at(eye: Vec3, target: Vec3) -> Transform3 {
    let back = (eye - target).normalize();
    let right = Vec3::Y.cross(back).normalize();
    let up = back.cross(right);
    Transform3 {
        translation: eye,
        rotation: Quat::from_mat4(&Mat4::from_cols(
            right.extend(0.0),
            up.extend(0.0),
            back.extend(0.0),
            Vec3::ZERO.extend(1.0),
        )),
        scale: Vec3::ONE,
    }
}

/// Which frames to draw.
#[derive(Clone, Copy, Debug)]
pub struct Cut {
    /// Small, and every other one, for the GIF.
    pub small: bool,
    /// Seconds from where to where.
    pub from_s: f64,
    pub to_s: f64,
    /// Only this one.
    pub still: Option<usize>,
}

/// Draws the moments as PNG files, on the slope with `more` standing on it.
///
/// # Errors
///
/// When there is no renderer or a file cannot be written.
pub fn render(
    course: &Course,
    more: &[RenderSceneItem],
    moments: &[Moment],
    frames: &Path,
    cut: &Cut,
) -> std::io::Result<()> {
    if cut.still.is_none() && frames.exists() {
        std::fs::remove_dir_all(frames)?;
    }
    std::fs::create_dir_all(frames)?;
    let views = views(course, moments);
    let within = (cut.from_s * FILM_HZ) as usize..(cut.to_s * FILM_HZ) as usize;
    let shown: Vec<_> = moments
        .iter()
        .zip(views)
        .enumerate()
        .filter(|(k, _)| within.contains(k))
        .step_by(if cut.small { 2 } else { 1 })
        .map(|(_, shown)| shown)
        .enumerate()
        .filter(|(k, _)| cut.still.is_none_or(|wanted| wanted == *k))
        .collect();
    let mut slope = slope(course);
    slope.extend(more.iter().cloned());
    // Each part with a renderer of its own.
    let part = shown.len().div_ceil(4).max(1);
    std::thread::scope(|scope| {
        let parts: Vec<_> = shown
            .chunks(part)
            .map(|part| scope.spawn(|| draw(part, &slope, frames, cut.small)))
            .collect();
        parts
            .into_iter()
            .try_for_each(|part| part.join().expect("a thread that draws"))
    })
}

fn draw(
    shown: &[(usize, (&Moment, Transform3))],
    slope: &[RenderSceneItem],
    frames: &Path,
    small: bool,
) -> std::io::Result<()> {
    let mut backend = WgpuRenderBackend::new().map_err(std::io::Error::other)?;
    backend.set_environment(sky());
    let (width, height) = if small { (512, 288) } else { (1280, 720) };
    let mut camera = Camera::new(width, height, 0.72);
    camera.near_m = 0.1;
    camera.far_m = 260.0;
    for (index, (moment, view)) in shown {
        backend.set_sun(SunLight {
            direction: [0.35, 0.8, 0.5],
            ambient: 0.8,
            diffuse: 1.7,
            shadow_strength: 0.7,
            shadow_focus: Some((moment.follow.to_array(), 6.0)),
        });
        let mut scene = RenderScene::default();
        scene.items.extend(slope.iter().cloned());
        scene.items.extend(moment.items.iter().cloned());
        let output = backend
            .render_scene_camera(&camera, view, &scene, [0.3, 0.5, 0.8, 1.0])
            .map_err(std::io::Error::other)?;
        write_png(
            &frames.join(format!("frame-{index:03}.png")),
            &output.color.rgba8,
            (width, height),
        )?;
    }
    Ok(())
}
