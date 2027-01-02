//! What is true in a picture: which fruit is where, how much of it shows, and
//! where its stalk is to be cut.

use crate::episode::{Episode, Frame, Shot};
use crate::grove::{Class, Seen};
use crate::tree::FLATNESS;
use rne_math::{Transform3, Vec3};
use rne_render_cpu::BACKGROUND_ITEM;
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::io::BufWriter;
use std::path::Path;

/// Fruits further away than this are not listed.
const LISTED_M: f64 = 4.0;
/// Nor are those with fewer pixels.
const LEAST_PIXELS: u32 = 12;
/// Depth is written in steps of this size.
pub(crate) const DEPTH_STEP_M: f64 = 0.0001;

/// A fruit in a picture.
#[derive(Clone, Debug)]
pub(crate) struct Label {
    pub(crate) number: u32,
    /// Left, top, right and bottom of what shows of it, the last two one past.
    pub(crate) box_px: [u32; 4],
    pub(crate) pixels: u32,
    /// Share of the fruit, as far as it is in the picture, that nothing hides.
    pub(crate) shows: f64,
    /// Its middle from the camera: right, down and ahead.
    pub(crate) middle_m: [f64; 3],
    /// Where to cut its stalk, if it hangs on the tree that is harvested.
    pub(crate) cut: Option<Cut>,
}

/// A place to cut: pixel, depth, and whether the camera sees it.
pub(crate) type Cut = ([f64; 2], f64, bool);

/// Everything known about a picture.
#[allow(missing_debug_implementations)] // Mostly pixels.
pub(crate) struct Labels {
    /// Fruit number and class of each pixel.
    pub(crate) numbers: Vec<u16>,
    pub(crate) classes: Vec<u8>,
    pub(crate) fruits: Vec<Label>,
    /// Where to cut the stalk of the target.
    pub(crate) cut: Option<Cut>,
}

/// A point from the camera: right, down and ahead.
fn from_camera(eye: &Transform3, at: Vec3) -> [f64; 3] {
    let p = eye.inverse().transform_point(at);
    [p.x, -p.y, -p.z]
}

/// Pixels to a unit of slope.
pub(crate) fn focal_px(shot: &Shot) -> f64 {
    0.5 * f64::from(shot.camera.height) / (0.5 * shot.camera.fov_y_rad).tan()
}

fn on_picture(shot: &Shot, [x, y, z]: [f64; 3]) -> [f64; 2] {
    let f = focal_px(shot);
    [
        0.5 * f64::from(shot.camera.width) + f * x / z,
        0.5 * f64::from(shot.camera.height) + f * y / z,
    ]
}

/// How many pixels a fruit would have with nothing before it.
fn whole(shot: &Shot, eye: &Transform3, seen: &Seen) -> u32 {
    let middle = from_camera(eye, seen.at.translation);
    let (f, [u, v]) = (focal_px(shot), on_picture(shot, middle));
    let reach = 1.15 * f * seen.radius_m / (middle[2] - seen.radius_m).max(0.01) + 1.0;
    let range = |at: f64, size: u32| {
        let clip = |x: f64| x.clamp(0.0, f64::from(size)) as u32;
        clip(at - reach)..clip(at + reach)
    };
    // Rays in the frame of the fruit, where it is a ball of radius one.
    let back = seen.at.rotation.inverse();
    let round = |v: Vec3| {
        let p = back * v;
        Vec3::new(p.x, p.y / FLATNESS, p.z) / seen.radius_m
    };
    let from = round(eye.translation - seen.at.translation);
    let mut count = 0;
    for y in range(v, shot.camera.height) {
        for x in range(u, shot.camera.width) {
            let right = (f64::from(x) + 0.5 - 0.5 * f64::from(shot.camera.width)) / f;
            let down = (f64::from(y) + 0.5 - 0.5 * f64::from(shot.camera.height)) / f;
            let way = round(eye.rotation * Vec3::new(right, -down, -1.0));
            let (a, b) = (way.length_squared(), from.dot(way));
            count += u32::from(b * b > a * (from.length_squared() - 1.0));
        }
    }
    count
}

impl Labels {
    /// Reads them off a shot.
    pub(crate) fn of(episode: &Episode, frame: &Frame, shot: &Shot) -> Self {
        let eye = frame.moment.stand.pose();
        let wide = shot.camera.width;
        let mut found: BTreeMap<u32, ([u32; 4], u32)> = BTreeMap::new();
        let (mut numbers, mut classes) = (Vec::new(), Vec::new());
        for (pixel, item) in (0_u32..).zip(&shot.output.item_ids) {
            let (mut class, mut number) = (Class::Sky, 0);
            if *item != BACKGROUND_ITEM {
                let still = &episode.grove.still;
                let item = *item as usize;
                let thing = still
                    .get(item)
                    .unwrap_or_else(|| &shot.things[item - still.len()]);
                (class, number) = (thing.class, thing.number);
            }
            numbers.push(number as u16);
            classes.push(class as u8);
            if class == Class::Fruit {
                let (x, y) = (pixel % wide, pixel / wide);
                let (b, count) = found.entry(number).or_insert(([x, y, x + 1, y + 1], 0));
                *b = [b[0].min(x), b[1].min(y), b[2].max(x + 1), b[3].max(y + 1)];
                *count += 1;
            }
        }
        let mut fruits = Vec::new();
        for (number, (box_px, pixels)) in found {
            let Some(seen) = shot.seen.iter().find(|seen| seen.number == number) else {
                continue;
            };
            let middle_m = from_camera(&eye, seen.at.translation);
            if pixels < LEAST_PIXELS || middle_m[2] > LISTED_M {
                continue;
            }
            let of = whole(shot, &eye, seen).max(pixels);
            fruits.push(Label {
                number,
                box_px,
                pixels,
                shows: f64::from(pixels) / f64::from(of),
                middle_m,
                cut: Self::cut(episode, frame, number, shot, &eye),
            });
        }
        Self {
            numbers,
            classes,
            fruits,
            cut: Self::cut(episode, frame, frame.target as u32 + 1, shot, &eye),
        }
    }

    fn cut(
        episode: &Episode,
        frame: &Frame,
        number: u32,
        shot: &Shot,
        eye: &Transform3,
    ) -> Option<Cut> {
        let index = (number as usize).checked_sub(1)?;
        let fruit = episode.grove.tree.fruits.get(index)?;
        if frame.gone.contains(&index) {
            return None;
        }
        let at = from_camera(eye, fruit.cut());
        let [u, v] = on_picture(shot, at);
        let inside = at[2] > 0.0
            && (0.0..f64::from(shot.camera.width)).contains(&u)
            && (0.0..f64::from(shot.camera.height)).contains(&v);
        inside.then(|| {
            let pixel = v as usize * shot.camera.width as usize + u as usize;
            let seen = f64::from(shot.output.depth.depth_m[pixel]);
            ([u, v], at[2], (seen - at[2]).abs() < 0.006)
        })
    }

    /// As it stands in the file of an episode.
    pub(crate) fn json(&self, frame: &Frame, shot: &Shot) -> Value {
        let eye = frame.moment.stand.pose();
        let f = focal_px(shot);
        let fruits: Vec<Value> = self
            .fruits
            .iter()
            .map(|label| {
                json!({
                    "number": label.number,
                    "box_px": label.box_px,
                    "pixels": label.pixels,
                    "shows": label.shows,
                    "middle_m": label.middle_m,
                    "cut": label.cut.map(cut_json),
                })
            })
            .collect();
        json!({
            "time_s": frame.time_s,
            "phase": frame.moment.phase.name(),
            "camera": {
                "fx_px": f,
                "fy_px": f,
                "cx_px": 0.5 * f64::from(shot.camera.width),
                "cy_px": 0.5 * f64::from(shot.camera.height),
                "position_m": eye.translation.to_array(),
                "rotation_xyzw": eye.rotation.to_array(),
            },
            "hand": {
                "gap_m": 2.0 * frame.moment.half_gap_m,
                "blades_rad": 2.0 * frame.moment.blades_rad,
                "holds": frame.held.map(|(k, _)| k + 1),
            },
            "target": frame.target + 1,
            "cut": self.cut.map(cut_json),
            "fruits": fruits,
        })
    }
}

fn cut_json((px, depth_m, seen): Cut) -> Value {
    json!({ "px": px, "depth_m": depth_m, "seen": seen })
}

/// Writes a picture with so many bytes a pixel.
///
/// # Panics
///
/// When the file cannot be written.
pub(crate) fn write_png(path: &Path, size: [u32; 2], data: &[u8]) {
    let each = data.len() / (size[0] * size[1]) as usize;
    let (color, depth) = match each {
        1 => (png::ColorType::Grayscale, png::BitDepth::Eight),
        2 => (png::ColorType::Grayscale, png::BitDepth::Sixteen),
        3 => (png::ColorType::Rgb, png::BitDepth::Eight),
        _ => (png::ColorType::Rgba, png::BitDepth::Eight),
    };
    let file = std::fs::File::create(path).expect("create a picture");
    let mut encoder = png::Encoder::new(BufWriter::new(file), size[0], size[1]);
    encoder.set_color(color);
    encoder.set_depth(depth);
    let mut writer = encoder.write_header().expect("a header");
    writer.write_image_data(data).expect("write a picture");
}

/// Writes the colors of a frame.
pub(crate) fn write_color(folder: &Path, name: &str, shot: &Shot) {
    let size = [shot.camera.width, shot.camera.height];
    let pixels = shot.output.color.rgba8.chunks_exact(4);
    let rgb: Vec<u8> = pixels.flat_map(|p| [p[0], p[1], p[2]]).collect();
    write_png(&folder.join(format!("rgb-{name}.png")), size, &rgb);
}

/// Writes the pictures of a frame: color, depth, fruit numbers, classes.
pub(crate) fn write_frame(folder: &Path, name: &str, shot: &Shot, labels: &Labels) {
    let size = [shot.camera.width, shot.camera.height];
    write_color(folder, name, shot);
    let steps = |m: &f32| (f64::from(*m) / DEPTH_STEP_M).min(65535.0) as u16;
    let depth = shot.output.depth.depth_m.iter().map(steps);
    let depth: Vec<u8> = depth.flat_map(u16::to_be_bytes).collect();
    let numbers: Vec<u8> = labels
        .numbers
        .iter()
        .flat_map(|n| n.to_be_bytes())
        .collect();
    for (kind, data) in [
        ("depth", &depth),
        ("fruit", &numbers),
        ("class", &labels.classes),
    ] {
        write_png(&folder.join(format!("{kind}-{name}.png")), size, data);
    }
}

/// Colors to look at the labels with.
fn paint(number: u16, class: u8) -> [u8; 3] {
    const CLASSES: [[u8; 3]; 12] = [
        [150, 190, 230],
        [120, 100, 75],
        [140, 140, 140],
        [110, 70, 40],
        [40, 90, 45],
        [255, 140, 0],
        [190, 255, 80],
        [200, 190, 60],
        [70, 80, 110],
        [60, 60, 70],
        [235, 240, 250],
        [170, 90, 160],
    ];
    if class != Class::Fruit as u8 {
        return CLASSES[class as usize];
    }
    let turn = f64::from(number) * 0.618_034;
    [0.0, 0.33, 0.67].map(|shift| {
        let wave = (std::f64::consts::TAU * (turn + shift)).cos();
        (165.0 + 90.0 * wave) as u8
    })
}

/// The picture with its depth and its labels beside it, three by two.
pub(crate) fn sheet(shot: &Shot, labels: &Labels) -> ([u32; 2], Vec<u8>) {
    let (w, h) = (shot.camera.width as usize, shot.camera.height as usize);
    let (half_w, half_h) = (w / 2, h / 2);
    let mut data = vec![0; (w + half_w) * h * 3];
    let mut put = |x: usize, y: usize, color: [u8; 3]| {
        let at = (y * (w + half_w) + x) * 3;
        data[at..at + 3].copy_from_slice(&color);
    };
    for y in 0..h {
        for x in 0..w {
            let p = &shot.output.color.rgba8[(y * w + x) * 4..];
            put(x, y, [p[0], p[1], p[2]]);
        }
    }
    for y in 0..half_h {
        for x in 0..half_w {
            let at = 2 * y * w + 2 * x;
            // Near is bright.
            let near = 0.12 / f64::from(shot.output.depth.depth_m[at]).max(0.05);
            let gray = 255.0 * near.min(1.0).powf(0.6);
            put(
                w + x,
                y,
                [gray, 0.9 * gray, 0.75 * gray + 30.0].map(|c| c as u8),
            );
            put(
                w + x,
                half_h + y,
                paint(labels.numbers[at], labels.classes[at]),
            );
        }
    }
    if let Some(([u, v], _, _)) = labels.cut {
        let (u, v) = (u as i64 / 2, v as i64 / 2);
        for k in -6..=6_i64 {
            for (x, y) in [(u + k, v), (u, v + k)] {
                if (0..half_w as i64).contains(&x) && (0..half_h as i64).contains(&y) {
                    put(w + x as usize, half_h + y as usize, [255, 30, 60]);
                }
            }
        }
    }
    ([(w + half_w) as u32, h as u32], data)
}
