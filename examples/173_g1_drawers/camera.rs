//! The color and depth camera in the head, with what makes a real one hard to
//! use: clear plastic, holes, noise that hangs together, and changing light.

use crate::film::furniture;
use crate::glare::{Glare, Lamps};
use crate::room::CLEAR;
use rne_ai::{build_visual_render_scene, UrdfSceneSim};
use rne_core::DeterministicRng;
use rne_math::Transform3;
use rne_render::{Camera, MeshRenderCache};
use rne_render_cpu::{CpuRayTracer, CpuRayTracerConfig, CpuRenderOutput, PreparedScene};
use std::path::{Path, PathBuf};

/// The picture: a RealSense D435's smallest depth mode, and its height in
/// degrees.
pub(crate) const SIZE: (u32, u32) = (424, 240);
const WIDE: usize = SIZE.0 as usize;
const TALL: usize = SIZE.1 as usize;
const TALL_DEG: f64 = 58.0;
/// Distance of its two eyes, how well it matches their pictures, and the
/// nearest it can.
const EYES_M: f64 = 0.05;
const MATCH_PX: f64 = 0.08;
const NEAREST_M: f64 = 0.17;
/// Size of the patches that the matching errs in together.
const PATCH_PX: usize = 6;
/// Part of the light that passes a sheet of the plastic, and what the depth is
/// of there: nothing, mostly, or what is behind; the rest is the sheet's own.
const PASSES: f64 = 0.6;
const NOTHING: f64 = 0.55;
const BEHIND: f64 = 0.35;
/// Part of the pixels without depth at the edges of things and on dark ones.
const EDGE_HOLES: f64 = 0.5;
const DARK_HOLES: f64 = 0.12;
const HOLES: f64 = 0.01;
/// A step in depth that makes an edge, as part of the depth.
const EDGE: f64 = 0.03;
/// Part of the pixels where a lamp or window mirrored in a thing blinds the
/// camera that get the depth of the mirrored one; the others get none.
const MIRRORED: f64 = 0.15;
/// Noise of a color, of 255.
const GRAIN: f64 = 4.0;

/// A picture: colors, and depths where there are any.
#[derive(Clone, Debug, Default)]
pub(crate) struct Shot {
    pub(crate) rgba: Vec<u8>,
    pub(crate) depth_m: Vec<Option<f64>>,
}

/// The camera and the light in this room.
#[derive(Debug)]
pub(crate) struct HeadCamera {
    meshes: MeshRenderCache,
    dice: DeterministicRng,
    tracer: CpuRayTracer,
    lamps: Lamps,
}

/// Focal length in pixels.
pub(crate) fn focal_px() -> f64 {
    0.5 * f64::from(SIZE.1) / (0.5 * TALL_DEG.to_radians()).tan()
}

impl HeadCamera {
    pub(crate) fn new(seed: u64) -> Self {
        let mut dice = DeterministicRng::new(seed ^ 0xE7E5);
        // Lamps or daylight, from anywhere above, warm or cold.
        let strength = dice.uniform_f64(0.35, 1.2);
        let warm = dice.uniform_f64(-0.15, 0.15);
        let fill = dice.uniform_f64(0.7, 1.3);
        let color = |[r, g, b]: [f64; 3], by: f64| {
            [r * (1.0 + warm) * by, g * by, b * (1.0 - warm) * by].map(|part| part as f32)
        };
        let config = CpuRayTracerConfig {
            samples_per_axis: 1,
            threads: 1,
            sun_direction: [
                dice.uniform_f64(-0.8, 0.8) as f32,
                1.0,
                dice.uniform_f64(-0.8, 0.8) as f32,
            ],
            sun_rgb: color([1.0, 0.97, 0.94], strength),
            sky_rgb: color([0.38, 0.4, 0.42], fill),
            ground_rgb: color([0.17, 0.16, 0.15], fill),
            ..CpuRayTracerConfig::default()
        };
        Self {
            meshes: MeshRenderCache::default(),
            dice,
            tracer: CpuRayTracer::new(config),
            lamps: Lamps::new(seed),
        }
    }

    /// Takes a picture from a place.
    pub(crate) fn shoot(&mut self, sim: &UrdfSceneSim, view: &Transform3) -> Shot {
        let mut scene = build_visual_render_scene(sim.world());
        let roots = sim.mesh_package_roots();
        let roots: Vec<&Path> = roots.iter().map(PathBuf::as_path).collect();
        self.meshes
            .resolve_scene(&mut scene, &roots)
            .expect("the robot's meshes");
        scene.items.extend(furniture());
        let mut camera = Camera::new(SIZE.0, SIZE.1, TALL_DEG.to_radians());
        camera.near_m = 0.05;
        camera.far_m = 10.0;
        let is_clear: Vec<bool> = scene
            .items
            .iter()
            .map(|item| is_plastic(item.color_rgba))
            .collect();
        let mut prepared = PreparedScene::new(&scene);
        let mut shine = |hidden: &dyn Fn(usize) -> bool| {
            prepared.hide(hidden);
            let clear = [0.05, 0.05, 0.05, 1.0];
            let picture = self.tracer.render_prepared(&camera, view, &prepared, clear);
            let glare = self.lamps.glare(&picture, &scene.items, view);
            (picture, glare)
        };
        let (with, mirrored) = shine(&|_| false);
        // What lies behind the plastic is glossy too.
        let (without, behind) = shine(&|item| is_clear[item]);
        let plastic: Vec<bool> = with
            .item_ids
            .iter()
            .map(|item| is_clear.get(*item as usize).copied().unwrap_or(false))
            .collect();
        let glare: Vec<Glare> = mirrored
            .into_iter()
            .zip(behind)
            .zip(&plastic)
            .map(|((front, behind), plastic)| {
                if *plastic {
                    front.over(behind, PASSES)
                } else {
                    front
                }
            })
            .collect();
        let (rgba, blinded) = self.expose(&with, &without, &plastic, &glare);
        let depth_m = self.measure(&with, &without, &plastic, &rgba, &blinded);
        Shot { rgba, depth_m }
    }

    /// The colors, with the exposure the camera chooses and its noise, and how
    /// far what blinds it seems, where something does.
    fn expose(
        &mut self,
        with: &CpuRenderOutput,
        without: &CpuRenderOutput,
        plastic: &[bool],
        glare: &[Glare],
    ) -> (Vec<u8>, Vec<Option<f64>>) {
        let mut light: Vec<f64> = with
            .color
            .rgba8
            .iter()
            .zip(&without.color.rgba8)
            .enumerate()
            .map(|(at, (sheet, behind))| {
                let [sheet, behind] =
                    [sheet, behind].map(|part| (f64::from(*part) / 255.0).powf(2.2));
                let own = if plastic[at / 4] {
                    sheet + (behind - sheet) * PASSES
                } else {
                    sheet
                };
                own + glare[at / 4].light
            })
            .collect();
        let mean = light.iter().map(|part| part.min(1.0)).sum::<f64>() / light.len() as f64;
        let gain = (0.36 / mean).clamp(0.5, 2.5);
        // Where glare alone is all that the camera can count.
        let blinded = glare
            .iter()
            .map(|glare| (glare.light * gain > 1.0).then_some(glare.depth_m))
            .collect();
        for (at, part) in light.iter_mut().enumerate() {
            if at % 4 < 3 {
                *part = 255.0 * (*part * gain).powf(1.0 / 2.2) + GRAIN * self.normal();
            } else {
                *part = 255.0;
            }
        }
        let rgba = light
            .into_iter()
            .map(|part| part.clamp(0.0, 255.0) as u8)
            .collect();
        (rgba, blinded)
    }

    /// The depths that matching the two eyes' pictures gives.
    fn measure(
        &mut self,
        with: &CpuRenderOutput,
        without: &CpuRenderOutput,
        plastic: &[bool],
        rgba: &[u8],
        blinded: &[Option<f64>],
    ) -> Vec<Option<f64>> {
        let errs = self.patches();
        let through = self.patches();
        let shift = focal_px() * EYES_M;
        // What the light comes from.
        let mut real: Vec<Option<f64>> = Vec::with_capacity(WIDE * TALL);
        for pixel in 0..WIDE * TALL {
            let sheet = f64::from(with.depth.depth_m[pixel]);
            real.push(if let Some(lamp) = blinded[pixel] {
                let part = 1.0 / (1.0 + (-1.7 * through[pixel]).exp());
                (part < MIRRORED).then_some(lamp)
            } else if plastic[pixel] {
                // Patches spread like a bell to an even share.
                let part = 1.0 / (1.0 + (-1.7 * through[pixel]).exp());
                if part < NOTHING {
                    None
                } else if part < NOTHING + BEHIND {
                    Some(f64::from(without.depth.depth_m[pixel]))
                } else {
                    Some(sheet)
                }
            } else {
                Some(sheet)
            });
        }
        let hidden = hidden_from_other_eye(&real, shift);
        let mut out = vec![None; WIDE * TALL];
        for pixel in 0..WIDE * TALL {
            let Some(depth) = real[pixel] else {
                continue;
            };
            let (row, column) = (pixel / WIDE, pixel % WIDE);
            let around = [
                pixel - usize::from(column > 0),
                pixel + usize::from(column + 1 < WIDE),
                pixel - if row > 0 { WIDE } else { 0 },
                pixel + if row + 1 < TALL { WIDE } else { 0 },
            ];
            let step = around
                .iter()
                .filter_map(|other| real[*other])
                .find(|other| (other - depth).abs() > EDGE * depth);
            let is_dark = rgba[4 * pixel..4 * pixel + 3].iter().all(|part| *part < 90);
            let lost = self.dice.uniform_f64(0.0, 1.0);
            let holes = HOLES
                + if is_dark { DARK_HOLES } else { 0.0 }
                + if step.is_some() { EDGE_HOLES } else { 0.0 };
            if hidden[pixel] || lost < holes || !(NEAREST_M..8.0).contains(&depth) {
                continue;
            }
            // Some of the rest at an edge lies between the two.
            let depth = match step {
                Some(other) if lost > 0.8 => {
                    depth + (other - depth) * self.dice.uniform_f64(0.0, 1.0)
                }
                _ => depth,
            };
            let off_px = MATCH_PX * (0.8 * errs[pixel] + 0.6 * self.normal());
            out[pixel] = Some(depth + off_px * depth * depth / shift);
        }
        out
    }

    /// A number for each pixel, spread like a bell of about width one, that is
    /// much the same for its neighbors.
    fn patches(&mut self) -> Vec<f64> {
        let (wide, tall) = (WIDE / PATCH_PX + 2, TALL / PATCH_PX + 2);
        let knots: Vec<f64> = (0..wide * tall).map(|_| self.normal()).collect();
        (0..WIDE * TALL)
            .map(|pixel| {
                let [x, y] = [pixel % WIDE, pixel / WIDE].map(|at| at as f64 / PATCH_PX as f64);
                let (column, row) = (x as usize, y as usize);
                let (x, y) = (x.fract(), y.fract());
                let knot = |right: usize, down: usize| knots[(row + down) * wide + column + right];
                let weights = [(1.0 - x) * (1.0 - y), x * (1.0 - y), (1.0 - x) * y, x * y];
                let sum = weights[0] * knot(0, 0)
                    + weights[1] * knot(1, 0)
                    + weights[2] * knot(0, 1)
                    + weights[3] * knot(1, 1);
                sum / weights.iter().map(|part| part * part).sum::<f64>().sqrt()
            })
            .collect()
    }

    /// A number spread like a bell of width one.
    fn normal(&mut self) -> f64 {
        let radius = (-2.0 * self.dice.uniform_f64(1.0e-12, 1.0).ln()).sqrt();
        radius * self.dice.uniform_f64(0.0, std::f64::consts::TAU).cos()
    }
}

/// Whether a thing is of the drawers' clear plastic.
fn is_plastic(color: [f32; 4]) -> bool {
    color
        .iter()
        .zip(CLEAR)
        .all(|(a, b)| (f64::from(*a) - b).abs() < 1.0e-3)
}

/// Which pixels the other eye, to the right, does not see for something nearer.
fn hidden_from_other_eye(depth_m: &[Option<f64>], shift: f64) -> Vec<bool> {
    let mut hidden = vec![false; depth_m.len()];
    for row in 0..TALL {
        // From the right: what is seen there lands left of all before it.
        let mut leftmost = f64::INFINITY;
        for column in (0..WIDE).rev() {
            let Some(depth) = depth_m[row * WIDE + column] else {
                continue;
            };
            let lands = column as f64 - shift / depth;
            hidden[row * WIDE + column] = lands > leftmost - 0.5 || lands < 0.0;
            leftmost = leftmost.min(lands);
        }
    }
    hidden
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_near_thing_hides_a_strip_of_the_wall_on_its_left() {
        let mut depth_m = vec![Some(2.0); WIDE * TALL];
        depth_m[200..240].fill(Some(0.5));
        let shift = focal_px() * EYES_M;
        let hidden = hidden_from_other_eye(&depth_m, shift);
        let strip = shift / 0.5 - shift / 2.0;
        let count = (0..200).rev().take_while(|column| hidden[*column]).count();
        assert!((count as f64 - strip).abs() < 1.5, "{count} of {strip}");
        assert!(!hidden[200..WIDE].contains(&true));
    }
}
