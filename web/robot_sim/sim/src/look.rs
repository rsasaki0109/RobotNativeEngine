//! What things look like to a camera: their colours and markings, the light on them, and what the
//! camera makes of it.
//!
//! Each collider carries its look in its `user_data`, so that a ray that hits it finds the colour
//! there. The camera then sees that colour lit from above, tinted by the lamps' colour and with
//! noise: no two pixels of one thing are quite the same.

use crate::physics::Rgb;
use crate::sensors::Noise;

/// Where a thing's second colour is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Marking {
    /// Nowhere.
    None,
    /// A band around the middle, and the rims and top of a can.
    Label,
    /// A band around the middle.
    Band,
    /// The top: the scouring side of a sponge.
    Top,
    /// A panel in the middle of each side.
    Panel,
    /// The curved line around a tennis ball.
    Seam,
    /// Both ends.
    Ends,
}

/// The colours of a thing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Look {
    pub rgb: Rgb,
    pub mark: Rgb,
    pub marking: Marking,
}

/// The metal of a can.
pub(crate) const TIN: Rgb = 0xb9bdc2;
const MARKINGS: [Marking; 7] = [
    Marking::None,
    Marking::Label,
    Marking::Band,
    Marking::Top,
    Marking::Panel,
    Marking::Seam,
    Marking::Ends,
];
/// Half sizes are kept in tenths of a millimetre.
const UNITS_PER_M: f32 = 10_000.0;

impl Look {
    pub const fn plain(rgb: Rgb) -> Self {
        Self {
            rgb,
            mark: rgb,
            marking: Marking::None,
        }
    }

    /// As a collider's `user_data`, for a thing of these half sizes about its body's middle.
    pub(crate) fn pack(self, half: [f32; 3]) -> u128 {
        let mut out = self.rgb as u128 | (self.mark as u128) << 24 | (self.marking as u128) << 48;
        for (i, h) in half.iter().enumerate() {
            out |= (((h * UNITS_PER_M) as u128) & 0xffff) << (56 + 16 * i);
        }
        out
    }

    /// All its colours, and about how much of what is seen of it is of each.
    pub fn colors(self) -> Vec<(Rgb, f32)> {
        let (rgb, mark) = (self.rgb, self.mark);
        match self.marking {
            Marking::None => vec![(rgb, 1.0)],
            Marking::Label => vec![(rgb, 0.64), (mark, 0.32), (TIN, 0.04)],
            Marking::Ends => vec![(rgb, 0.92), (mark, 0.08)],
            Marking::Top => vec![(rgb, 0.5), (mark, 0.5)],
            _ => vec![(rgb, 0.7), (mark, 0.3)],
        }
    }
}

impl Look {
    /// The same seen from right above, where that is another picture: a can's lid.
    pub fn above(self) -> Vec<(Rgb, f32)> {
        match self.marking {
            Marking::Label => vec![(TIN, 0.85), (self.rgb, 0.15)],
            Marking::Top => vec![(self.mark, 0.9), (self.rgb, 0.1)],
            _ => Vec::new(),
        }
    }
}

/// The colour at `p` of what a collider's `user_data` describes, in its body's frame.
pub(crate) fn color_at(packed: u128, p: [f32; 3]) -> Rgb {
    let rgb = (packed & 0xff_ffff) as Rgb;
    let mark = (packed >> 24 & 0xff_ffff) as Rgb;
    let marking = MARKINGS[(packed >> 48 & 0xff) as usize % MARKINGS.len()];
    let half = [56, 72, 88].map(|at| ((packed >> at & 0xffff) as f32 / UNITS_PER_M).max(1e-4));
    let [x, y, z] = [p[0] / half[0], p[1] / half[1], p[2] / half[2]];
    let marked = match marking {
        Marking::None => false,
        Marking::Label if z.abs() > 0.93 => return TIN,
        Marking::Label | Marking::Band => (-0.35..0.25).contains(&z),
        Marking::Top => z > 0.6,
        Marking::Panel => z.abs() < 0.5 && (x.abs() < 0.6 || x.abs() > 0.98) && y.abs() > 0.5,
        Marking::Seam => {
            let r = (x * x + y * y + z * z).sqrt().max(1e-4);
            (z / r - 0.45 * (2.0 * y.atan2(x)).sin()).abs() < 0.09
        }
        Marking::Ends => x.abs() > 0.9,
    };
    if marked {
        mark
    } else {
        rgb
    }
}

/// The light is from above and a little to one side.
const LIGHT: [f32; 3] = [0.30, 0.18, 0.937];
const AMBIENT: f32 = 0.58;
/// How much the lamps' colour differs from white, at most, and the exposure from the right one.
const TINT: f32 = 0.07;
const EXPOSURE: f32 = 0.1;
/// The noise of a pixel: of its brightness, and of each colour, out of 255.
const GRAIN: f32 = 0.02;
const PIXEL_SIGMA: f32 = 3.0;

/// The lamps of a run, and how the camera is set for them.
#[derive(Clone, Copy, Debug)]
pub struct Lamps {
    gain: [f32; 3],
}

impl Lamps {
    pub fn new(seed: u64) -> Self {
        let mut random = Noise::new(seed ^ 0x6c61_6d70);
        let mut within = |most: f32| (2.0 * random.uniform() as f32 - 1.0) * most;
        let light = 1.0 + within(EXPOSURE);
        Self {
            gain: [
                light * within(TINT).exp(),
                light,
                light * within(TINT).exp(),
            ],
        }
    }

    /// What the camera sees of colour `rgb` on a surface that faces `normal`, world frame.
    pub(crate) fn seen(&self, rgb: Rgb, normal: [f32; 3], noise: &mut Noise) -> Rgb {
        let facing: f32 = normal.iter().zip(LIGHT).map(|(n, l)| n * l).sum();
        let shade = AMBIENT + (1.0 - AMBIENT) * facing.max(0.0);
        let shade = shade * (1.0 + GRAIN * noise.gauss() as f32);
        let mut out = 0;
        for (i, gain) in self.gain.iter().enumerate() {
            let c = (rgb >> (16 - 8 * i) & 0xff) as f32;
            let c = c * gain * shade + PIXEL_SIGMA * noise.gauss() as f32;
            out = out << 8 | c.clamp(0.0, 255.0) as u32;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn markings_are_where_they_belong() {
        let half = [0.03, 0.03, 0.06];
        let look = |marking| {
            let look = Look {
                rgb: 0x112233,
                mark: 0x445566,
                marking,
            };
            move |p| color_at(look.pack(half), p)
        };
        let can = look(Marking::Label);
        assert_eq!(can([0.03, 0.0, 0.0]), 0x445566);
        assert_eq!(can([0.03, 0.0, 0.04]), 0x112233);
        assert_eq!(can([0.0, 0.0, 0.06]), TIN);
        assert_eq!(look(Marking::None)([0.0, 0.0, 0.06]), 0x112233);
        assert_eq!(look(Marking::Top)([0.0, 0.0, 0.06]), 0x445566);
        assert_eq!(look(Marking::Ends)([-0.029, 0.0, 0.0]), 0x445566);
    }

    #[test]
    fn light_from_above_makes_a_top_brighter_than_a_side() {
        let (lamps, mut noise) = (Lamps::new(1), Noise::new(1));
        let mut mean = |normal| {
            let seen = (0..200).map(|_| lamps.seen(0x808080, normal, &mut noise) >> 8 & 0xff);
            seen.sum::<u32>() as f32 / 200.0
        };
        let (top, side) = (mean([0.0, 0.0, 1.0]), mean([0.0, -1.0, 0.0]));
        assert!(top > 1.4 * side, "{top} {side}");
    }
}
