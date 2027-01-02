//! What is true in a picture: depth, what each pixel is, and which plant it belongs
//! to, as pictures and as points in space.

use crate::scene::{Class, Mean, Shot};
use rne_math::Vec3;
use serde_json::{json, Value};
use std::io::{BufWriter, Write};
use std::path::Path;

/// One step of a depth picture.
pub(crate) const DEPTH_STEP_M: f64 = 0.0005;

/// A point that a camera saw.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Point {
    pub(crate) at: Vec3,
    pub(crate) rgb: [u8; 3],
    pub(crate) class: Class,
    pub(crate) plant: u32,
}

/// Writes a picture of one, three or, as 16 bits, two bytes a pixel.
///
/// # Panics
///
/// When the file cannot be written.
fn write_png(path: &Path, size: [u32; 2], data: &[u8]) {
    let (color, depth) = match data.len() / (size[0] * size[1]) as usize {
        1 => (png::ColorType::Grayscale, png::BitDepth::Eight),
        2 => (png::ColorType::Grayscale, png::BitDepth::Sixteen),
        _ => (png::ColorType::Rgb, png::BitDepth::Eight),
    };
    let file = std::fs::File::create(path).expect("create a picture");
    let mut encoder = png::Encoder::new(BufWriter::new(file), size[0], size[1]);
    encoder.set_color(color);
    encoder.set_depth(depth);
    let mut writer = encoder.write_header().expect("a header");
    writer.write_image_data(data).expect("write a picture");
}

/// A color for a number, far from those of its neighbors.
fn by_number(n: u32) -> [u8; 3] {
    let turn = f64::from(n) * 0.618_033_988_75;
    let light = 0.55 + 0.45 * (f64::from(n) * 0.381).fract();
    [0.0, 1.0 / 3.0, 2.0 / 3.0].map(|shift| {
        let wave = 0.5 + 0.5 * (std::f64::consts::TAU * (turn + shift)).cos();
        (255.0 * light * (0.15 + 0.85 * wave)) as u8
    })
}

impl Shot {
    pub(crate) fn size(&self) -> [u32; 2] {
        [self.camera.width, self.camera.height]
    }

    /// What is at a pixel, the number of its plant, and that of the part.
    fn seen(&self, pixel: usize) -> (Class, u32, u32) {
        let item = self.output.item_ids[pixel];
        let (class, plant) = self
            .what
            .get(item as usize)
            .copied()
            .unwrap_or((Class::Sky, 0));
        (class, plant, if plant == 0 { 0 } else { item + 1 })
    }

    fn pixels(&self) -> usize {
        self.output.item_ids.len()
    }

    pub(crate) fn write_color(&self, path: &Path) {
        let rgba = self.output.color.rgba8.chunks_exact(4);
        write_png(
            path,
            self.size(),
            &rgba.flat_map(|p| [p[0], p[1], p[2]]).collect::<Vec<_>>(),
        );
    }

    /// Every class in its color, and every leaf, truss and fruit in one of its own.
    pub(crate) fn write_painted(&self, classes: &Path, parts: &Path) {
        let seen = || (0..self.pixels()).map(|k| self.seen(k));
        let class: Vec<u8> = seen().flat_map(|(class, ..)| class.color()).collect();
        let part: Vec<u8> = seen()
            .flat_map(|(class, _, part)| {
                if part == 0 {
                    class.color()
                } else {
                    by_number(part)
                }
            })
            .collect();
        write_png(classes, self.size(), &class);
        write_png(parts, self.size(), &part);
    }

    /// Color, depth, class, plant and part, each as a picture. Numbers of parts need
    /// three bytes, the largest first.
    pub(crate) fn write(&self, folder: &Path, name: &str) {
        let file = |kind: &str| folder.join(format!("{kind}-{name}.png"));
        self.write_color(&file("rgb"));
        let steps = |m: &f32| (f64::from(*m) / DEPTH_STEP_M).min(65535.0) as u16;
        let depth = self.output.depth.depth_m.iter().map(steps);
        write_png(
            &file("depth"),
            self.size(),
            &depth.flat_map(u16::to_be_bytes).collect::<Vec<_>>(),
        );
        let seen: Vec<_> = (0..self.pixels()).map(|k| self.seen(k)).collect();
        let class: Vec<u8> = seen.iter().map(|(class, ..)| *class as u8).collect();
        write_png(&file("class"), self.size(), &class);
        let plants = seen
            .iter()
            .flat_map(|(_, plant, _)| (*plant as u16).to_be_bytes());
        write_png(&file("plant"), self.size(), &plants.collect::<Vec<_>>());
        let parts = seen.iter().flat_map(|(_, _, part)| {
            let [_, a, b, c] = part.to_be_bytes();
            [a, b, c]
        });
        write_png(&file("part"), self.size(), &parts.collect::<Vec<_>>());
    }

    /// What goes with the pictures.
    pub(crate) fn json(&self, mean: &Mean) -> Value {
        let turn = self.view.rotation;
        let focal = 0.5 * f64::from(self.camera.height) / (0.5 * self.camera.fov_y_rad).tan();
        json!({
            "crop": mean.json(),
            "camera": {
                "at_m": self.view.translation.to_array(),
                "turn_xyzw": [turn.x, turn.y, turn.z, turn.w],
                "focal_px": focal,
                "size_px": self.size(),
            },
            "depth_step_m": DEPTH_STEP_M,
        })
    }

    /// Every pixel but the sky as a point in space.
    pub(crate) fn points(&self) -> Vec<Point> {
        let [wide, high] = self.size().map(f64::from);
        let tan = (0.5 * self.camera.fov_y_rad).tan();
        (0..self.pixels())
            .filter_map(|k| {
                let (class, plant, _) = self.seen(k);
                let (x, y) = (k % wide as usize, k / wide as usize);
                let depth = f64::from(self.output.depth.depth_m[k]);
                let across = (2.0 * (x as f64 + 0.5) / wide - 1.0) * tan * wide / high;
                let up = (1.0 - 2.0 * (y as f64 + 0.5) / high) * tan;
                let rgb = &self.output.color.rgba8[4 * k..];
                (class != Class::Sky).then(|| Point {
                    at: self
                        .view
                        .transform_point(Vec3::new(across, up, -1.0) * depth),
                    rgb: [rgb[0], rgb[1], rgb[2]],
                    class,
                    plant,
                })
            })
            .collect()
    }
}

impl Mean {
    pub(crate) fn json(&self) -> Value {
        json!({
            "day": self.day,
            "nodes": self.nodes,
            "leaves_per_plant": self.leaves,
            "leaf_area_index": self.lai,
            "flowers_per_plant": self.flowers,
            "fruits_per_plant": self.fruits,
            "ripe_per_plant": self.ripe,
            "picked_kg_m2": self.picked_kg_m2,
        })
    }
}

/// Writes points as a PLY file with color, class and plant.
pub(crate) fn write_ply(path: &Path, points: &[Point]) -> std::io::Result<()> {
    let mut out = BufWriter::new(std::fs::File::create(path)?);
    write!(
        out,
        "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\n\
         property float y\nproperty float z\nproperty uchar red\nproperty uchar green\n\
         property uchar blue\nproperty uchar class\nproperty ushort plant\nend_header\n",
        points.len()
    )?;
    for point in points {
        for x in point.at.to_array() {
            out.write_all(&(x as f32).to_le_bytes())?;
        }
        out.write_all(&point.rgb)?;
        out.write_all(&[point.class as u8])?;
        out.write_all(&(point.plant as u16).to_le_bytes())?;
    }
    out.flush()
}
