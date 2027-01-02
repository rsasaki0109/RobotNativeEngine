//! Pictures of surfaces, worked out and not photographed: leaves, peel, bark,
//! ground. Each has a map of its color and some a map of its bumps.

use rne_render::ImageFrame;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

/// Leaves of this many looks side by side, and above each other.
pub(crate) const LEAF_LOOKS: [usize; 2] = [4, 2];

/// Smooth noise about zero, up to about one, that repeats after `period`.
pub(crate) fn noise(x: f64, y: f64, period: i64, seed: u64) -> f64 {
    let hash = |i: i64, j: i64| {
        let (i, j) = (i.rem_euclid(period) as u64, j.rem_euclid(period) as u64);
        let mut z =
            seed ^ i.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ j.wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
        z = (z ^ (z >> 29)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 32)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1_u64 << 53) as f64 * 2.0 - 1.0
    };
    let (i, j) = (x.floor(), y.floor());
    let ease = |t: f64| t * t * (3.0 - 2.0 * t);
    let (u, v) = (ease(x - i), ease(y - j));
    let (i, j) = (i as i64, j as i64);
    let low = hash(i, j) * (1.0 - u) + hash(i + 1, j) * u;
    let high = hash(i, j + 1) * (1.0 - u) + hash(i + 1, j + 1) * u;
    low * (1.0 - v) + high * v
}

/// Noise over noise, each finer; `cells` across the picture to begin with.
pub(crate) fn rough(u: f64, v: f64, cells: i64, layers: u32, seed: u64) -> f64 {
    let (mut sum, mut part, mut n) = (0.0, 0.5, cells);
    for layer in 0..layers {
        sum += part * noise(u * n as f64, v * n as f64, n, seed + u64::from(layer));
        part *= 0.5;
        n *= 2;
    }
    sum
}

pub(crate) fn mix(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    let t = t.clamp(0.0, 1.0);
    [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t)
}

pub(crate) fn times(a: [f64; 3], f: f64) -> [f64; 3] {
    a.map(|c| c * f)
}

/// A picture from a color for each `(u, v)`, `v` upward, in sRGB from 0 to 255.
pub(crate) fn picture(
    wide: usize,
    high: usize,
    color: impl Fn(f64, f64) -> [f64; 3],
) -> Arc<ImageFrame> {
    let mut rgba = Vec::with_capacity(wide * high * 4);
    for row in 0..high {
        for column in 0..wide {
            let (u, v) = (
                (column as f64 + 0.5) / wide as f64,
                1.0 - (row as f64 + 0.5) / high as f64,
            );
            rgba.extend(color(u, v).map(|c| c.clamp(0.0, 255.0) as u8));
            rgba.push(255);
        }
    }
    Arc::new(ImageFrame::from_rgba8(wide as u32, high as u32, rgba))
}

/// A map of bumps from a height for each `(u, v)`, in parts of the picture.
pub(crate) fn bumps(wide: usize, high: usize, height: impl Fn(f64, f64) -> f64) -> Arc<ImageFrame> {
    let (du, dv) = (0.5 / wide as f64, 0.5 / high as f64);
    picture(wide, high, |u, v| {
        let x = (height(u - du, v) - height(u + du, v)) / (2.0 * du);
        let y = (height(u, v - dv) - height(u, v + dv)) / (2.0 * dv);
        let long = (x * x + y * y + 1.0).sqrt();
        [x / long, y / long, 1.0 / long].map(|c| (c * 0.5 + 0.5) * 255.0 + 0.5)
    })
}

/// How close to a side vein, from 0 to 1; `across` goes from -1 to 1, `along`
/// from 0 at the stalk to 1 at the tip.
pub(crate) fn side_vein(across: f64, along: f64, seed: u64) -> f64 {
    let bent = along - 0.20 * across.abs() + 0.06 * across * across;
    let shift = if across > 0.0 { 0.5 } else { 0.0 };
    let wobble = 0.12 * noise(along * 6.0 + 3.0, across * 2.0 + 9.0, 64, seed);
    let phase = (bent * 9.0 + shift + wobble).rem_euclid(1.0);
    let off = (phase - 0.5).abs() * 2.0;
    (1.0 - (1.0 - off) / 0.13).max(0.0) * (1.0 - across.abs()).clamp(0.0, 0.5) * 2.0
}

pub(crate) fn mid_vein(across: f64, along: f64) -> f64 {
    (1.0 - across.abs() / (0.055 * (1.15 - along))).max(0.0)
}

/// Where in which leaf a point of the sheet of leaves is.
fn on_leaf(u: f64, v: f64) -> (usize, f64, f64) {
    let [wide, high] = LEAF_LOOKS;
    let (x, y) = (u * wide as f64, v * high as f64);
    let look = (y as usize).min(high - 1) * wide + (x as usize).min(wide - 1);
    (look, x.fract() * 2.0 - 1.0, y.fract())
}

/// The sheet of leaves: colors and bumps. The last look is a yellow leaf, the
/// one before it one that turns yellow.
pub(crate) fn leaves() -> [Arc<ImageFrame>; 2] {
    const LOOKS: [[f64; 3]; 8] = [
        [54.0, 84.0, 30.0],
        [62.0, 94.0, 32.0],
        [46.0, 74.0, 32.0],
        [76.0, 106.0, 34.0],
        [56.0, 88.0, 34.0],
        [96.0, 130.0, 42.0],
        [140.0, 152.0, 52.0],
        [206.0, 180.0, 62.0],
    ];
    let color = |u: f64, v: f64| {
        let (look, across, along) = on_leaf(u, v);
        let seed = 40 + look as u64;
        let base = times(LOOKS[look], 1.0 + 0.35 * rough(u, v, 24, 4, seed));
        let pale = mix(base, [150.0, 172.0, 84.0], 0.6);
        let veined = mix(base, pale, 0.45 * side_vein(across, along, seed));
        let ribbed = mix(veined, [158.0, 176.0, 92.0], 0.9 * mid_vein(across, along));
        // Small scars, and the edge a little lighter.
        let scar = noise(u * 190.0, v * 190.0, 190, seed + 9) > 0.88 && look % 3 != 1;
        let worn = if scar {
            mix(ribbed, [150.0, 138.0, 92.0], 0.5)
        } else {
            ribbed
        };
        mix(worn, pale, 0.6 * ((across.abs() - 0.9) * 10.0))
    };
    let height = |u: f64, v: f64| {
        let (look, across, along) = on_leaf(u, v);
        let seed = 40 + look as u64;
        let swell = 0.0009 * rough(u, v, 40, 3, 7);
        swell - 0.0011 * side_vein(across, along, seed) - 0.002 * mid_vein(across, along)
    };
    [picture(2048, 2048, color), bumps(2048, 2048, height)]
}

/// The peel of a mandarin, around and from bottom to top.
pub(crate) fn peel() -> [Arc<ImageFrame>; 2] {
    // Oil glands: small dents, as far apart near the poles as at the middle.
    let dents = |u: f64, v: f64| {
        let rows = 60.0;
        let row = (v * rows).floor();
        let mut deep: f64 = 0.0;
        for near in [row - 1.0, row, row + 1.0] {
            let around = (2.0 * rows * (PI * (near + 0.5) / rows).sin())
                .ceil()
                .max(3.0);
            let at = u * around + 0.5 * near;
            for cell in [at.floor() - 1.0, at.floor(), at.floor() + 1.0] {
                let wrapped = (cell - 0.5 * near).rem_euclid(around) * 7.3;
                let [a, b, c] = [3, 5, 8].map(|seed| noise(wrapped + 0.5, near + 0.5, 4096, seed));
                let (x, y) = (at - cell - 0.5 - 0.5 * a, v * rows - near - 0.5 - 0.5 * b);
                let size = 0.34 + 0.14 * c;
                deep = deep.max(1.0 - (x * x + y * y) / (size * size));
            }
        }
        deep
    };
    let color = |u: f64, v: f64| {
        let skin = [238.0, 112.0, 4.0];
        let patch = rough(u, v, 6, 4, 21);
        let ripe = mix(skin, [246.0, 134.0, 10.0], 0.5 + 1.2 * patch);
        let pitted = times(ripe, 1.0 - 0.14 * dents(u, v));
        let scab = rough(u, v, 32, 3, 33);
        let marked = mix(pitted, [170.0, 112.0, 52.0], (scab - 0.42) * 6.0);
        // Greener and paler where the stalk was.
        mix(marked, [206.0, 150.0, 30.0], (v - 0.94) * 9.0)
    };
    let height = |u: f64, v: f64| 0.0012 * rough(u, v, 24, 2, 5) - 0.0032 * dents(u, v).sqrt();
    [picture(1024, 512, color), bumps(1024, 512, height)]
}

/// Bark, in streaks along `v`.
pub(crate) fn bark() -> Arc<ImageFrame> {
    picture(256, 256, |u, v| {
        let streak = noise(u * 24.0, v * 6.0, 24, 3) * 0.5 + rough(u, v, 16, 4, 4);
        times(
            mix([112.0, 98.0, 80.0], [150.0, 142.0, 118.0], 0.5 + streak),
            0.9,
        )
    })
}

/// Ground seen from above.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Ground {
    /// Earth under dry grass.
    DryGrass,
    /// Bare earth with some green.
    Earth,
    /// A white sheet that throws light up into the tree.
    WhiteSheet,
}

impl Ground {
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::DryGrass => "dry grass",
            Self::Earth => "earth",
            Self::WhiteSheet => "white sheet",
        }
    }
}

/// With `snow` it is white in patches.
pub(crate) fn ground(kind: Ground, snow: bool) -> Arc<ImageFrame> {
    let [dark, light] = match kind {
        Ground::DryGrass => [[104.0, 84.0, 56.0], [176.0, 152.0, 108.0]],
        Ground::Earth => [[82.0, 62.0, 44.0], [138.0, 110.0, 80.0]],
        Ground::WhiteSheet => [[172.0, 174.0, 176.0], [214.0, 214.0, 211.0]],
    };
    // Snow in patches would show that the picture repeats: there it is larger.
    let (size, of) = if snow { (2048, 4) } else { (1024, 1) };
    picture(size, size, |u, v| {
        let fine = rough(u, v, 64 * of, 4, 11) + 0.6 * rough(u, v, 5 * of, 3, 12);
        let bare = mix(dark, light, 0.5 + 0.9 * fine);
        if !snow {
            return bare;
        }
        let lies = rough(u, v, 7 * of, 5, 51) + 0.35 * rough(u, v, 90 * of, 2, 52);
        mix(bare, [232.0, 236.0, 242.0], 0.55 + 4.0 * lies)
    })
}

/// Worn stone, and worn metal.
pub(crate) fn stone() -> Arc<ImageFrame> {
    picture(512, 512, |u, v| {
        let t = 0.5 + rough(u, v, 8, 6, 14);
        mix([118.0, 114.0, 106.0], [196.0, 192.0, 180.0], t)
    })
}

/// Lines of a milled surface, for metal.
pub(crate) fn milled() -> Arc<ImageFrame> {
    bumps(256, 256, |u, v| {
        0.00005 * noise(u * 90.0, v * 5.0, 256, 2) + 0.0006 * (TAU * v).sin() * 0.05
    })
}
