//! What the robot sees: a color and depth picture from the camera in its head,
//! the bars of the drawers and the roll of tape found in it.

use crate::arm::Arm;
use crate::film::furniture;
use crate::room::{Room, BAR_HALF_M, HOLE_M, LONG_M, ROLL_M, TABLE_M, TALL_M};
use rne_ai::build_visual_render_scene;
use rne_core::DeterministicRng;
use rne_math::{Transform3, Vec3};
use rne_render::{Camera, MeshRenderCache};
use rne_render_cpu::{CpuRayTracer, CpuRayTracerConfig};
use std::path::{Path, PathBuf};

/// The camera's picture: a RealSense D435's smallest depth mode, and its
/// height in degrees.
pub(crate) const SIZE: (u32, u32) = (424, 240);
const TALL_DEG: f64 = 58.0;
/// Distance of its two eyes, and how well it matches their pictures.
const EYES_M: f64 = 0.05;
const MATCH_PX: f64 = 0.08;

/// One look: what was found, in the world's frame.
#[derive(Clone, Debug, Default)]
pub(crate) struct Seen {
    /// The bars, lowest first: how far off, and their middle across if both
    /// ends were in sight.
    pub(crate) bars: [Option<(f64, Option<f64>)>; 3],
    /// Middle of the shut drawers' bars and which way they face away from the
    /// robot, as a heading to the left, from any distance.
    pub(crate) unit: Option<(Vec3, f64)>,
    /// Middle of the roll, when enough of it was in sight.
    pub(crate) roll: Option<Vec3>,
    /// Middle height of what was seen of the roll.
    pub(crate) pink_m: Option<f64>,
    /// The picture, and its pixels that were taken for a bar or the roll.
    pub(crate) picture: Vec<u8>,
    pub(crate) marked: Vec<usize>,
}

/// The camera and what is needed to simulate it.
#[derive(Debug)]
pub(crate) struct Eyes {
    meshes: MeshRenderCache,
    dice: DeterministicRng,
}

impl Eyes {
    pub(crate) fn new(seed: u64) -> Self {
        Self {
            meshes: MeshRenderCache::default(),
            dice: DeterministicRng::new(seed ^ 0xE7E5),
        }
    }

    /// Takes a picture and looks for the bars and the roll.
    pub(crate) fn look(&mut self, arm: &Arm) -> Seen {
        let mut scene = build_visual_render_scene(arm.sim.world());
        let roots: Vec<&Path> = arm
            .sim
            .mesh_package_roots()
            .iter()
            .map(PathBuf::as_path)
            .collect();
        self.meshes
            .resolve_scene(&mut scene, &roots)
            .expect("the robot's meshes");
        scene.items.extend(furniture());
        let mut camera = Camera::new(SIZE.0, SIZE.1, TALL_DEG.to_radians());
        camera.near_m = 0.05;
        camera.far_m = 10.0;
        // It sees from where the camera is, and reckons from where it takes
        // the camera to be.
        let [view, real] = arm.camera();
        let tracer = CpuRayTracer::new(CpuRayTracerConfig {
            samples_per_axis: 1,
            threads: 1,
            ..CpuRayTracerConfig::default()
        });
        let shot = tracer.render(&camera, &real, &scene, [0.05, 0.05, 0.05, 1.0]);
        let body = arm.outline();
        let focal = 0.5 * f64::from(SIZE.1) / (0.5 * TALL_DEG.to_radians()).tan();
        let (mut dark, mut pink, mut bars) = (Vec::new(), Vec::new(), Vec::new());
        for (pixel, depth) in shot.depth.depth_m.iter().enumerate() {
            let depth = f64::from(*depth);
            let depth = depth + self.normal() * depth * depth * MATCH_PX / (focal * EYES_M);
            let color = &shot.color.rgba8[4 * pixel..4 * pixel + 3];
            let [r, g, b] = [color[0], color[1], color[2]].map(f64::from);
            let is_pink = r > 1.6 * g && b > g;
            let is_dark = r.max(g).max(b) < 110.0;
            if !is_pink && !is_dark {
                continue;
            }
            let (column, row) = (pixel as u32 % SIZE.0, pixel as u32 / SIZE.0);
            let right = (f64::from(column) + 0.5 - 0.5 * f64::from(SIZE.0)) / focal;
            let up = (0.5 * f64::from(SIZE.1) - f64::from(row) - 0.5) / focal;
            let at = place(&view, Vec3::new(right, up, -1.0) * depth);
            // The bars are gray, unlike the wall.
            let is_bar = is_dark && r < 1.3 * b && at.y > TABLE_M && depth < 2.5;
            if is_bar && !body.iter().any(|part| part.holds(at)) {
                bars.push((pixel, at));
            }
            let near = (0.15..0.75).contains(&at.x) && at.z > -0.3 && at.y > TABLE_M + 0.005;
            if !near || body.iter().any(|part| part.holds(at)) {
                continue;
            }
            if is_pink { &mut pink } else { &mut dark }.push((pixel, at));
        }
        let mut seen = Seen {
            picture: shot.color.rgba8,
            ..Seen::default()
        };
        seen.find_unit(&bars);
        seen.find_bars(&dark);
        seen.find_roll(&pink);
        seen
    }

    /// A number spread like a bell of width one.
    fn normal(&mut self) -> f64 {
        let radius = (-2.0 * self.dice.uniform_f64(1.0e-12, 1.0).ln()).sqrt();
        radius * self.dice.uniform_f64(0.0, std::f64::consts::TAU).cos()
    }
}

fn place(view: &Transform3, point: Vec3) -> Vec3 {
    view.translation + view.rotation * point
}

/// The value that a part of all lie below.
fn quantile(values: impl Iterator<Item = f64>, part: f64) -> f64 {
    let mut values: Vec<f64> = values.collect();
    values.sort_by(f64::total_cmp);
    values[(part * (values.len() - 1) as f64).round() as usize]
}

/// A part of the robot's own body: a line and how thick it is.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Limb {
    pub(crate) ends: [Vec3; 2],
    pub(crate) thick_m: f64,
}

impl Limb {
    fn holds(&self, at: Vec3) -> bool {
        let along = self.ends[1] - self.ends[0];
        let part = (at - self.ends[0]).dot(along) / along.length_squared().max(1.0e-9);
        at.distance(self.ends[0] + along * part.clamp(0.0, 1.0)) < self.thick_m
    }
}

impl Seen {
    /// Where the unit is, by the points on its bars: they lie on one line, seen
    /// from above.
    fn find_unit(&mut self, points: &[(usize, Vec3)]) {
        let level: Vec<(usize, Vec3)> = points
            .iter()
            .copied()
            .filter(|(_, at)| (0..3).any(|drawer| (at.y - Room::drawer_m(drawer)).abs() < 0.02))
            .collect();
        if level.len() < 30 {
            return;
        }
        let mut middle = Vec3::new(
            quantile(level.iter().map(|(_, at)| at.x), 0.5),
            0.0,
            quantile(level.iter().map(|(_, at)| at.z), 0.5),
        );
        let mut heading = 0.0;
        for reach in [0.12, 0.09, 0.09] {
            let near: Vec<Vec3> = level
                .iter()
                .map(|(_, at)| Vec3::new(at.x, 0.0, at.z) - middle)
                .filter(|off| off.length() < reach)
                .collect();
            if near.len() < 30 {
                return;
            }
            let mean = near.iter().fold(Vec3::ZERO, |sum, off| sum + *off) / near.len() as f64;
            let [mut xx, mut xz, mut zz] = [0.0; 3];
            for off in &near {
                let (x, z) = (off.x - mean.x, off.z - mean.z);
                xx += x * x;
                xz += x * z;
                zz += z * z;
            }
            // The long way of the points is across.
            heading = 0.5 * (2.0 * xz).atan2(zz - xx);
            middle += mean;
        }
        let there = level
            .iter()
            .filter(|(_, at)| (at.x - middle.x).hypot(at.z - middle.z) < 0.09);
        self.marked.extend(there.map(|(pixel, _)| pixel));
        self.unit = Some((middle, heading));
    }

    /// Bars are dark, level with the middle of a drawer, and nearer than
    /// anything else that is dark there; their front is what is seen.
    fn find_bars(&mut self, dark: &[(usize, Vec3)]) {
        for (drawer, bar) in self.bars.iter_mut().enumerate() {
            let level: Vec<_> = dark
                .iter()
                .filter(|(_, at)| (at.y - Room::drawer_m(drawer)).abs() < 0.015)
                .collect();
            if level.len() < 25 {
                continue;
            }
            let near = quantile(level.iter().map(|(_, at)| at.x), 0.15);
            let front: Vec<_> = level
                .into_iter()
                .filter(|(_, at)| (at.x - near).abs() < 0.010)
                .collect();
            let across = |part| quantile(front.iter().map(|(_, at)| at.z), part);
            let (left, right) = (across(0.01), across(0.99));
            if front.len() < 25 || right - left < 0.03 {
                continue;
            }
            let whole = (right - left - LONG_M).abs() < 0.012;
            *bar = Some((
                quantile(front.iter().map(|(_, at)| at.x), 0.5) + BAR_HALF_M,
                whole.then_some(0.5 * (left + right)),
            ));
            self.marked.extend(front.iter().map(|(pixel, _)| pixel));
        }
    }

    /// The roll is pink; its axis is where the points lie best on its two
    /// walls or, on top, between them.
    fn find_roll(&mut self, pink: &[(usize, Vec3)]) {
        if pink.len() < 60 {
            return;
        }
        self.marked.extend(pink.iter().map(|(pixel, _)| pixel));
        self.pink_m = Some(quantile(pink.iter().map(|(_, at)| at.y), 0.5));
        let high = quantile(pink.iter().map(|(_, at)| at.y), 0.95);
        let top: Vec<_> = pink.iter().filter(|(_, at)| at.y > high - 0.008).collect();
        let top_m = quantile(top.iter().map(|(_, at)| at.y), 0.5);
        let miss = |x: f64, z: f64| {
            let each = pink.iter().map(|(_, at)| {
                let out = (at.x - x).hypot(at.z - z);
                let walls = (out - ROLL_M).abs().min((out - HOLE_M).abs());
                let off = if at.y > top_m - 0.004 && (HOLE_M..ROLL_M).contains(&out) {
                    0.0
                } else {
                    walls
                };
                off.min(0.01)
            });
            each.sum::<f64>() / pink.len() as f64
        };
        let start = |axis: fn(&Vec3) -> f64| quantile(pink.iter().map(|(_, at)| axis(at)), 0.5);
        let mut best = (start(|at| at.x), start(|at| at.z));
        let mut least = miss(best.0, best.1);
        for step in [0.008, 0.002, 0.0005] {
            let middle = best;
            for i in -7..=7 {
                for k in -7..=7 {
                    let (x, z) = (
                        middle.0 + step * f64::from(i),
                        middle.1 + step * f64::from(k),
                    );
                    let now = miss(x, z);
                    if now < least {
                        (best, least) = ((x, z), now);
                    }
                }
            }
        }
        if pink.len() >= 200 && least < 0.003 {
            self.roll = Some(Vec3::new(best.0, top_m - 0.5 * TALL_M, best.1));
        }
    }
}
