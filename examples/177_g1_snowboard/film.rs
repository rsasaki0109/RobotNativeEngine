//! What a run looks like: a slope with trees on a clear day.

use crate::course::Course;
use crate::look::{board, placed, slope, straps};
use crate::rider::Rider;
use crate::snow::{Board, WIDTH_M};
use g1_parkour::plant::State;
use g1_parkour::stage::{write_png, Finish, Mesh, Moment, Recorder, FILM_HZ};
use rne_math::{Mat4, Quat, Transform3, Vec3};
use rne_render::{
    Camera, EnvironmentLighting, EnvironmentMap, RenderBackend, RenderScene, RenderSceneItem,
};
use rne_render_wgpu::{SunLight, WgpuRenderBackend};
use std::path::Path;
use std::sync::Arc;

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
