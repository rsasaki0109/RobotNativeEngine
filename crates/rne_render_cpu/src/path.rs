//! Path tracing: light that bounces, a sun with soft shadows, leaves that let
//! light through, gloss, and a lens with a depth of field.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use glam::Vec3;
use rne_math::Transform3;
use rne_render::{Camera, DepthFrame, ImageFrame};

use crate::{linear_to_srgb, CpuRenderOutput, Hit, PreparedScene, BACKGROUND_ITEM};

/// Reflection of a surface that is not a metal, seen straight on.
const DIELECTRIC: f32 = 0.04;
/// Smoothest gloss; a mirror would be found by no ray toward the sun.
const SMOOTHEST: f32 = 0.08;
/// Brightest a path is after its first bounce, for no lone bright pixels.
const BRIGHTEST: f32 = 4.0;
/// Surfaces darker than this are not divided by their color to remove noise.
const DARKEST: f32 = 0.02;
/// Steps that fill a square evenly.
const PLANE: [f64; 2] = [0.754_877_666_247, 0.569_840_290_998];
/// A wavelet to remove noise with.
const KERNEL: [f32; 3] = [0.375, 0.25, 0.0625];

/// What [`PathTracer`] renders with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathTracerConfig {
    /// Light paths through each pixel.
    pub samples: u32,
    /// How often a path goes on after the first surface.
    pub bounces: u32,
    /// Direction toward the sun in world coordinates (need not be unit length).
    pub sun_direction: [f32; 3],
    /// Linear light of the sun on a surface that faces it.
    pub sun_rgb: [f32; 3],
    /// How large the sun is, as an angle from its middle: soft shadows.
    pub sun_radius_rad: f32,
    /// Linear light of the sky above, at the horizon, and below it.
    pub zenith_rgb: [f32; 3],
    /// See [`Self::zenith_rgb`].
    pub horizon_rgb: [f32; 3],
    /// See [`Self::zenith_rgb`].
    pub nadir_rgb: [f32; 3],
    /// What the light is multiplied by before it goes on the film.
    pub exposure: f32,
    /// Radius of the lens in meters; zero for a pinhole, all of it sharp.
    pub lens_radius_m: f32,
    /// How far away things are sharp.
    pub focus_m: f32,
    /// Rounds of noise removal, zero for none.
    pub denoise_passes: u32,
    /// Seed of the paths: another one gives other noise.
    pub seed: u64,
    /// Worker threads; `0` uses the available parallelism.
    pub threads: usize,
}

impl Default for PathTracerConfig {
    fn default() -> Self {
        Self {
            samples: 32,
            bounces: 3,
            sun_direction: [0.4, 1.0, 0.3],
            sun_rgb: [3.0, 2.8, 2.5],
            sun_radius_rad: 0.01,
            zenith_rgb: [0.25, 0.45, 0.9],
            horizon_rgb: [0.7, 0.8, 0.95],
            nadir_rgb: [0.2, 0.18, 0.15],
            exposure: 1.0,
            lens_radius_m: 0.0,
            focus_m: 1.0,
            denoise_passes: 4,
            seed: 0,
            threads: 0,
        }
    }
}

/// Renders a [`PreparedScene`] by following light paths. It is some hundred
/// times slower than [`crate::CpuRayTracer`] and looks much more like a photo.
/// The picture is the same whatever the number of threads.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PathTracer {
    /// Light and sampling.
    pub config: PathTracerConfig,
}

/// What the paths through a pixel have found, on average.
#[derive(Clone, Copy, Debug, Default)]
struct Pixel {
    light: Vec3,
    /// Color and facing of the first surface.
    albedo: Vec3,
    normal: Vec3,
    /// One over its distance.
    near: f32,
    /// How much the brightness is off.
    variance: f32,
    depth: f32,
    item: u32,
}

/// Numbers from zero to one that fill it evenly from sample to sample, and
/// differ from pixel to pixel.
struct Dice {
    state: u64,
    sample: u32,
    dimension: u32,
}

impl Dice {
    fn new(seed: u64, pixel: usize, sample: u32) -> Self {
        Self {
            state: mix(seed ^ (pixel as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)),
            sample,
            dimension: 0,
        }
    }

    fn next(&mut self) -> f32 {
        /// Fractions of the square roots of primes.
        const STEPS: [f64; 10] = [
            0.414_213_562_373,
            0.732_050_807_569,
            0.236_067_977_500,
            0.645_751_311_065,
            0.316_624_790_355,
            0.605_551_275_464,
            0.123_105_625_618,
            0.358_898_943_541,
            0.795_831_523_313,
            0.385_164_807_135,
        ];
        let dimension = self.dimension;
        self.dimension += 1;
        let shift = mix(self.state.wrapping_add(u64::from(dimension)));
        let value = if let Some(step) = STEPS.get(dimension as usize) {
            (shift >> 11) as f64 / (1_u64 << 53) as f64 + step * f64::from(self.sample)
        } else {
            (mix(shift ^ u64::from(self.sample)) >> 11) as f64 / (1_u64 << 53) as f64
        };
        (value.fract() as f32).min(0.999_999)
    }
}

fn mix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Two directions square to this one.
fn square_to(n: Vec3) -> (Vec3, Vec3) {
    n.any_orthonormal_pair()
}

/// A direction around `n`, more of them straight up.
fn cosine(n: Vec3, dice: &mut Dice) -> Vec3 {
    let (radius, angle) = (dice.next(), std::f32::consts::TAU * dice.next());
    let (a, b) = square_to(n);
    let r = radius.sqrt();
    (a * (r * angle.cos()) + b * (r * angle.sin()) + n * (1.0 - radius).sqrt()).normalize()
}

/// A surface as light finds it.
struct Surface {
    point: Vec3,
    /// Facing the path: as shaded, and as it really is.
    normal: Vec3,
    face: Vec3,
    diffuse: Vec3,
    /// What it reflects seen straight on, and how rough it is, squared.
    gloss: Vec3,
    alpha: f32,
    through: f32,
    emissive: Vec3,
}

impl Surface {
    /// Reflected light share by angle.
    fn fresnel(&self, cos: f32) -> Vec3 {
        self.gloss + (Vec3::ONE - self.gloss) * (1.0 - cos).clamp(0.0, 1.0).powi(5)
    }

    /// The gloss between two directions, times the cosine of `to`.
    fn shine(&self, from: Vec3, to: Vec3) -> Vec3 {
        let (cos_to, cos_from) = (self.normal.dot(to), self.normal.dot(from).max(1.0e-3));
        if cos_to <= 0.0 {
            return Vec3::ZERO;
        }
        let half = (from + to).normalize_or(self.normal);
        let a2 = self.alpha * self.alpha;
        let d = self.normal.dot(half).powi(2) * (a2 - 1.0) + 1.0;
        let spread = a2 / (std::f32::consts::PI * d * d);
        let root = |cos: f32| (a2 + (1.0 - a2) * cos * cos).sqrt();
        let shadow = 0.5 / (cos_to * root(cos_from) + cos_from * root(cos_to)).max(1.0e-6);
        self.fresnel(from.dot(half)) * (spread * shadow * cos_to)
    }
}

/// The camera and the light of one picture.
struct View<'a> {
    scene: &'a PreparedScene,
    config: PathTracerConfig,
    origin: Vec3,
    axes: [Vec3; 3],
    tan_half: [f32; 2],
    size: [usize; 2],
    near: f32,
    far: f32,
    sun: Vec3,
}

impl View<'_> {
    /// The ray through a point of the picture, in pixels; it goes one along the
    /// view for each unit of its length.
    fn direction(&self, x: f32, y: f32) -> Vec3 {
        let ndc_x = (x / self.size[0] as f32) * 2.0 - 1.0;
        let ndc_y = 1.0 - (y / self.size[1] as f32) * 2.0;
        self.axes[2]
            + self.axes[0] * (ndc_x * self.tan_half[0])
            + self.axes[1] * (ndc_y * self.tan_half[1])
    }

    fn sky(&self, dir: Vec3) -> Vec3 {
        let c = &self.config;
        let horizon = Vec3::from(c.horizon_rgb);
        let up = dir.y / dir.length();
        if up >= 0.0 {
            horizon.lerp(Vec3::from(c.zenith_rgb), up.sqrt())
        } else {
            horizon.lerp(Vec3::from(c.nadir_rgb), (-8.0 * up).min(1.0))
        }
    }

    fn surface(&self, origin: Vec3, dir: Vec3, hit: &Hit) -> Surface {
        let item = self.scene.item(hit.item);
        let mut albedo = item.tint;
        if let (Some(texture), Some(uv)) = (&item.texture, hit.uv) {
            albedo *= texture.sample(uv);
        }
        let (mut normal, mut face) = (hit.normal, hit.normal);
        if let Some(triangle) = self.scene.triangle(hit) {
            face = triangle.e1.cross(triangle.e2).normalize_or(hit.normal);
            if let (Some(bumps), Some(uv)) = (&item.bumps, hit.uv) {
                let [u1, u2] = [1, 2].map(|k| triangle.uv[k][0] - triangle.uv[0][0]);
                let along_u = |v1: f32, v2: f32| triangle.e1 * v2 - triangle.e2 * v1;
                let [v1, v2] = [1, 2].map(|k| triangle.uv[k][1] - triangle.uv[0][1]);
                let side = (u1 * v2 - u2 * v1).signum();
                let tangent = along_u(v1, v2) * side;
                let tangent = (tangent - normal * normal.dot(tangent)).normalize_or_zero();
                let other = normal.cross(tangent) * side;
                let bump = bumps.sample(uv) * 2.0 - Vec3::ONE;
                let tilt = (tangent * bump.x + other * bump.y) * item.bump_strength;
                normal = (normal * bump.z.max(0.1) + tilt).normalize_or(normal);
            }
        }
        if face.dot(dir) > 0.0 {
            face = -face;
        }
        if normal.dot(face) < 0.0 {
            normal = -normal;
        }
        if normal.dot(dir) > 0.0 {
            // Smooth shading at an edge: seen from behind, but still there.
            normal = (normal - dir * (normal.dot(dir) / dir.length_squared())).normalize_or(face);
        }
        Surface {
            point: origin + dir * hit.t,
            normal,
            face,
            diffuse: albedo * (1.0 - item.metallic),
            gloss: Vec3::splat(DIELECTRIC).lerp(albedo, item.metallic),
            alpha: item.roughness.max(SMOOTHEST).powi(2),
            through: item.translucency,
            emissive: item.emissive,
        }
    }

    /// Light of the sun that leaves the surface toward `from`.
    fn sunlight(&self, at: &Surface, from: Vec3, dice: &mut Dice) -> Vec3 {
        let (radius, angle) = (dice.next().sqrt(), std::f32::consts::TAU * dice.next());
        let (a, b) = square_to(self.sun);
        let r = radius * self.config.sun_radius_rad;
        let sun = (self.sun + (a * angle.cos() + b * angle.sin()) * r).normalize();
        let cos = at.normal.dot(sun);
        let front = at.face.dot(sun) > 0.0;
        let bright = if front {
            at.diffuse * ((1.0 - at.through) * cos.max(0.0))
                + at.shine(from, sun) * std::f32::consts::PI
        } else {
            at.diffuse * (at.through * (-cos).max(0.0))
        };
        if bright.max_element() <= 0.0 {
            return Vec3::ZERO;
        }
        let side = if front { at.face } else { -at.face };
        let start = at.point + side * self.step_off(at.point);
        if self.scene.occluded(start, sun, 0.0, 1.0e4) {
            return Vec3::ZERO;
        }
        bright * Vec3::from(self.config.sun_rgb)
    }

    /// How far from a surface a ray begins, not to hit it again.
    fn step_off(&self, point: Vec3) -> f32 {
        2.0e-5 * (1.0 + (point - self.origin).length()) + 2.0e-7 * point.abs().max_element()
    }

    /// Where the path goes on, and the share of its light.
    fn bounce(at: &Surface, from: Vec3, dice: &mut Dice) -> Option<(Vec3, Vec3)> {
        let shine = at.fresnel(at.normal.dot(from).max(0.0));
        let color = at.diffuse.max_element();
        let likely =
            (shine.max_element() / (shine.max_element() + color).max(1.0e-4)).clamp(0.1, 0.9);
        if dice.next() < likely {
            // A facet of the rough surface that reflects it.
            let (u, angle) = (dice.next(), std::f32::consts::TAU * dice.next());
            let a2 = at.alpha * at.alpha;
            let cos2 = (1.0 - u) / (1.0 + (a2 - 1.0) * u);
            let sin = (1.0 - cos2).max(0.0).sqrt();
            let (a, b) = square_to(at.normal);
            let half = a * (sin * angle.cos()) + b * (sin * angle.sin()) + at.normal * cos2.sqrt();
            let to = half * (2.0 * from.dot(half)) - from;
            if to.dot(at.face) <= 0.0 || from.dot(half) <= 0.0 {
                return None;
            }
            let chance = {
                let d = cos2 * (a2 - 1.0) + 1.0;
                a2 / (std::f32::consts::PI * d * d) * cos2.sqrt() / (4.0 * from.dot(half))
            };
            let share = at.shine(from, to) / (chance * likely).max(1.0e-6);
            return Some((to, share.min(Vec3::splat(4.0))));
        }
        let goes_through = dice.next() < at.through;
        let normal = if goes_through { -at.normal } else { at.normal };
        let to = cosine(normal, dice);
        if (to.dot(at.face) > 0.0) == goes_through {
            return None;
        }
        Some((to, at.diffuse * (Vec3::ONE - shine) / (1.0 - likely)))
    }

    fn pixel(&self, x: usize, y: usize, near: &mut Vec<u32>) -> Pixel {
        let mut sum = Pixel {
            depth: self.far,
            item: BACKGROUND_ITEM,
            ..Pixel::default()
        };
        let middle = self.direction(x as f32 + 0.5, y as f32 + 0.5);
        if let Some(hit) = self
            .scene
            .closest(self.origin, middle, self.near, self.far, near)
        {
            (sum.depth, sum.item) = (hit.t, hit.item);
        }
        let count = self.config.samples.max(1);
        let mut squares = 0.0;
        for sample in 0..count {
            let mut dice = Dice::new(self.config.seed, y * self.size[0] + x, sample);
            // The same places in every pixel: edges come out smooth.
            let [u, v] = PLANE.map(|step| ((f64::from(sample) + 0.5) * step).fract() as f32);
            let mut dir = self.direction(x as f32 + u, y as f32 + v);
            let mut origin = self.origin;
            let (r, angle) = (dice.next().sqrt(), std::f32::consts::TAU * dice.next());
            if self.config.lens_radius_m > 0.0 {
                let focus = origin + dir * self.config.focus_m;
                let r = r * self.config.lens_radius_m;
                origin += self.axes[0] * (r * angle.cos()) + self.axes[1] * (r * angle.sin());
                dir = (focus - origin) / self.config.focus_m;
            }
            let light = self.path(origin, dir, &mut dice, near, &mut sum);
            sum.light += light;
            squares += luminance(light).powi(2);
        }
        let share = 1.0 / count as f32;
        sum.light *= share;
        sum.albedo *= share;
        sum.normal *= share;
        sum.near *= share;
        let spread = (squares * share - luminance(sum.light).powi(2)).max(0.0);
        sum.variance = spread * share;
        sum
    }

    /// Follows one path and gives its light; notes what it meets first.
    fn path(
        &self,
        mut origin: Vec3,
        mut dir: Vec3,
        dice: &mut Dice,
        near: &mut Vec<u32>,
        first: &mut Pixel,
    ) -> Vec3 {
        let mut light = Vec3::ZERO;
        let mut share = Vec3::ONE;
        let mut from_m = self.near;
        for bounce in 0..=self.config.bounces {
            let Some(hit) = self.scene.closest(origin, dir, from_m, self.far, near) else {
                let sky = self.sky(dir);
                if bounce == 0 {
                    first.albedo += sky;
                }
                return light + share * sky;
            };
            let at = self.surface(origin, dir, &hit);
            let from = -dir.normalize();
            if bounce == 0 {
                first.albedo += at.diffuse + at.gloss;
                first.normal += at.normal;
                first.near += 1.0 / hit.t;
            }
            let found = share * (at.emissive + self.sunlight(&at, from, dice));
            light += if bounce == 0 {
                found
            } else {
                found.min(Vec3::splat(BRIGHTEST))
            };
            let Some((to, part)) = Self::bounce(&at, from, dice) else {
                break;
            };
            share *= part;
            if share.max_element() < 2.0e-3 {
                break;
            }
            let side = if to.dot(at.face) > 0.0 {
                at.face
            } else {
                -at.face
            };
            origin = at.point + side * self.step_off(at.point);
            dir = to;
            from_m = 0.0;
        }
        light
    }
}

fn luminance(c: Vec3) -> f32 {
    c.dot(Vec3::new(0.2126, 0.7152, 0.0722))
}

/// Does rows of pixels on worker threads: `row(y, its pixels)`.
fn rows(
    pixels: &mut [Pixel],
    width: usize,
    threads: usize,
    row: impl Fn(usize, &mut [Pixel]) + Sync,
) {
    let count = pixels.len() / width;
    let queue = Mutex::new(pixels.chunks_mut(width).map(Some).collect::<Vec<_>>());
    let next = AtomicUsize::new(0);
    let work = || loop {
        let y = next.fetch_add(1, Ordering::Relaxed);
        if y >= count {
            break;
        }
        let taken = queue
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)[y]
            .take();
        if let Some(pixels) = taken {
            row(y, pixels);
        }
    };
    std::thread::scope(|scope| {
        for _ in 0..threads.min(count) {
            scope.spawn(work);
        }
    });
}

/// The mean variance of a pixel and those next to it.
fn around(pixels: &[Pixel], width: usize, x: usize, y: usize) -> f32 {
    let height = pixels.len() / width;
    let (mut sum, mut count) = (0.0, 0.0);
    for v in y.saturating_sub(1)..(y + 2).min(height) {
        for pixel in &pixels[v * width..][x.saturating_sub(1)..(x + 2).min(width)] {
            sum += pixel.variance;
            count += 1.0;
        }
    }
    sum / count
}

/// One round of noise removal: each pixel takes up those `step` apart that
/// show the same surface, by what falls on it and not by its own color.
fn smooth(pixels: &mut [Pixel], width: usize, threads: usize, step: isize) {
    let was = pixels.to_vec();
    let height = (pixels.len() / width) as isize;
    let lit = |p: &Pixel| p.light / p.albedo.max(Vec3::splat(DARKEST));
    rows(pixels, width, threads, |y, row| {
        for (x, pixel) in row.iter_mut().enumerate() {
            let here = was[y * width + x];
            if here.near <= 0.0 {
                continue;
            }
            let bright = luminance(here.albedo).max(DARKEST);
            // Few paths may all miss the light: ask the neighbours how sure it is.
            let unsure = around(&was, width, x, y);
            let (light, off) = (luminance(lit(&here)), unsure.sqrt() / bright);
            let (mut sum, mut variance, mut total) = (Vec3::ZERO, 0.0, 0.0);
            for dy in -2..=2_isize {
                for dx in -2..=2_isize {
                    let (u, v) = (x as isize + dx * step, y as isize + dy * step);
                    if u < 0 || v < 0 || u >= width as isize || v >= height {
                        continue;
                    }
                    let there = was[v as usize * width + u as usize];
                    let other = lit(&there);
                    let far = (there.near - here.near).abs() / (0.03 * here.near * step as f32);
                    let turned = (there.normal - here.normal).length_squared() * 12.0;
                    let differs = (luminance(other) - light).abs() / (3.0 * off + 1.0e-3);
                    let dyed = (there.albedo - here.albedo).length_squared() / 0.02;
                    let weight = KERNEL[dx.unsigned_abs()]
                        * KERNEL[dy.unsigned_abs()]
                        * (-far - turned - differs - dyed).exp();
                    sum += other * weight;
                    variance += there.variance * weight * weight;
                    total += weight;
                }
            }
            pixel.light = sum / total * here.albedo.max(Vec3::splat(DARKEST));
            pixel.variance = variance / (total * total);
        }
    });
}

/// From light to film: bright things fade to white and are not cut off.
fn develop(light: Vec3) -> [u8; 4] {
    let x = light.max(Vec3::ZERO) * 0.6;
    let y = (x * (x * 2.51 + 0.03)) / (x * (x * 2.43 + 0.59) + 0.14);
    let q = |v: f32| (linear_to_srgb(v) * 255.0 + 0.5) as u8;
    [q(y.x), q(y.y), q(y.z), 255]
}

impl PathTracer {
    /// Creates a path tracer.
    pub fn new(config: PathTracerConfig) -> Self {
        Self { config }
    }

    /// Renders from a camera at `view` (looking down its local −Z, up +Y).
    /// Depth and item ids are those of the middle of each pixel, without the
    /// blur of the lens.
    pub fn render(
        &self,
        camera: &Camera,
        view: &Transform3,
        scene: &PreparedScene,
    ) -> CpuRenderOutput {
        let rotate = |v: rne_math::Vec3| crate::to_f32(view.rotation * v);
        let tan_half = (camera.fov_y_rad as f32 * 0.5).tan();
        let size = [camera.width as usize, camera.height as usize];
        let view = View {
            scene,
            config: self.config,
            origin: crate::to_f32(view.translation),
            axes: [
                rotate(rne_math::Vec3::X),
                rotate(rne_math::Vec3::Y),
                rotate(-rne_math::Vec3::Z),
            ],
            tan_half: [
                tan_half * camera.width as f32 / camera.height.max(1) as f32,
                tan_half,
            ],
            size,
            near: camera.near_m as f32,
            far: camera.far_m as f32,
            sun: Vec3::from(self.config.sun_direction).normalize_or(Vec3::Y),
        };
        let mut pixels = vec![Pixel::default(); size[0] * size[1]];
        if !pixels.is_empty() {
            let threads = match self.config.threads {
                0 => std::thread::available_parallelism().map_or(1, usize::from),
                threads => threads,
            };
            rows(&mut pixels, size[0], threads, |y, row| {
                let mut near = Vec::new();
                for (x, pixel) in row.iter_mut().enumerate() {
                    *pixel = view.pixel(x, y, &mut near);
                }
            });
            for pass in 0..self.config.denoise_passes {
                smooth(&mut pixels, size[0], threads, 1 << pass);
            }
        }
        let film = |pixel: &Pixel| develop(pixel.light * self.config.exposure);
        let (width, height) = (camera.width, camera.height);
        CpuRenderOutput {
            color: ImageFrame::from_rgba8(width, height, pixels.iter().flat_map(film).collect()),
            depth: DepthFrame::new(width, height, pixels.iter().map(|p| p.depth).collect()),
            item_ids: pixels.iter().map(|p| p.item).collect(),
        }
    }
}
