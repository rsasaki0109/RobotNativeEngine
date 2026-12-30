//! Household things to pick up, in place of the cubes: cans, bottles, boxes, a ball, each of its
//! own shape, weight and grip. Their sizes, places and turns differ from seed to seed, so the
//! robot has to measure what it is about to grasp.

use crate::detect::{Model, Pose};
use crate::look::{Look, Marking};
use crate::physics::{groups, upright_cylinder, Physics, Rgb, OBJECT};
use crate::sensors::Noise;
use crate::world::{Item, Place};
use rapier3d::prelude::*;
use std::f32::consts::FRAC_PI_2;

/// What there is to pick up.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Deserialize, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Things {
    /// Four cubes of a known size.
    #[default]
    Cubes,
    /// See [`crate::things`].
    Household,
}

/// The shape of a thing as it stands, metres.
#[derive(Clone, Copy, Debug)]
enum Form {
    /// Radius and height.
    Cylinder(f32, f32),
    /// Radius and height of the body, and of the neck on it.
    Bottle(f32, f32, f32, f32),
    /// Length, width and height.
    Block(f32, f32, f32),
    Ball(f32),
    /// Lying on its side, bent in the middle: radius and length along the bend.
    Bent(f32, f32),
}

struct Thing {
    name: &'static str,
    look: Look,
    form: Form,
    mass_kg: f32,
    /// Static friction between it and the finger pads.
    grip: f32,
    /// Squeezed harder than this, in N, it is crushed.
    crush_n: Option<f32>,
}

const CAN: Thing = Thing {
    name: "can",
    look: Look {
        rgb: 0xc8453b,
        mark: 0xf2ece0,
        marking: Marking::Label,
    },
    form: Form::Cylinder(0.031, 0.115),
    mass_kg: 0.35,
    grip: 0.5,
    crush_n: None,
};
const BOTTLE: Thing = Thing {
    name: "bottle",
    look: Look {
        rgb: 0x3f9fc4,
        mark: 0xf2f2ee,
        marking: Marking::Band,
    },
    form: Form::Bottle(0.031, 0.15, 0.014, 0.04),
    mass_kg: 0.5,
    grip: 0.4,
    crush_n: None,
};
const CUP: Thing = Thing {
    name: "cup",
    look: Look {
        rgb: 0x2b6f77,
        mark: 0xe9e4d4,
        marking: Marking::Band,
    },
    form: Form::Cylinder(0.033, 0.085),
    mass_kg: 0.28,
    grip: 0.55,
    crush_n: None,
};
const SNACK_BOX: Thing = Thing {
    name: "snack box",
    look: Look {
        rgb: 0xd98a2b,
        mark: 0xf3e3b4,
        marking: Marking::Panel,
    },
    form: Form::Block(0.10, 0.05, 0.15),
    mass_kg: 0.25,
    grip: 0.55,
    crush_n: Some(20.0),
};
const BALL: Thing = Thing {
    name: "ball",
    look: Look {
        rgb: 0xb9d432,
        mark: 0xf2f2ea,
        marking: Marking::Seam,
    },
    form: Form::Ball(0.031),
    mass_kg: 0.06,
    grip: 0.8,
    crush_n: None,
};
const SPONGE: Thing = Thing {
    name: "sponge",
    look: Look {
        rgb: 0xe6d04a,
        mark: 0x3f8a55,
        marking: Marking::Top,
    },
    form: Form::Block(0.10, 0.06, 0.032),
    mass_kg: 0.03,
    grip: 0.9,
    crush_n: None,
};
const BANANA: Thing = Thing {
    name: "banana",
    look: Look {
        rgb: 0xf0c419,
        mark: 0x5a4020,
        marking: Marking::Ends,
    },
    form: Form::Bent(0.017, 0.17),
    mass_kg: 0.12,
    grip: 0.6,
    crush_n: Some(18.0),
};
const PAPER_CUP: Thing = Thing {
    name: "paper cup",
    look: Look {
        rgb: 0xf4efe2,
        mark: 0x2f6b4a,
        marking: Marking::Band,
    },
    form: Form::Cylinder(0.035, 0.09),
    mass_kg: 0.02,
    grip: 0.5,
    crush_n: Some(8.0),
};

const CAP: Rgb = 0x1f4f9a;

/// How far each half of a bent thing is turned from straight.
const BEND_RAD: f32 = 0.35;
/// How much their sizes differ from the ones above, at most, as a share of them.
const SIZE_SHARE: f32 = 0.12;
/// What the robot knows of a kind's usual size is right to within this share.
const USUAL_SHARE: f32 = 0.18;
/// Nothing is wider than this across its narrow side: the open hand is 8.8 cm wide.
const WIDEST_M: f32 = 0.076;
/// How far from its usual place a thing stands, at most, along x and y.
const MOVED_M: f32 = 0.06;

/// Things, where the middle of each one's place is, and the height of the surface there.
type Layout = [(&'static Thing, [f32; 2], f32)];

const APARTMENT: &Layout = &[
    (&CAN, [1.72, 3.25], 0.42),
    (&PAPER_CUP, [2.28, 3.95], 0.42),
    (&SPONGE, [2.25, 3.25], 0.42),
    (&BOTTLE, [7.5, 5.2], 0.74),
    (&CUP, [6.75, 5.62], 0.74),
    (&BALL, [3.3, 1.7], 0.0),
    (&BANANA, [6.3, 2.2], 0.0),
    (&SNACK_BOX, [9.03, 3.45], 0.72),
];
const OFFICE: &Layout = &[
    (&CAN, [11.75, 7.6], 0.42),
    (&SPONGE, [12.25, 7.8], 0.42),
    (&PAPER_CUP, [1.35, 0.52], 0.74),
    (&BALL, [6.1, 1.9], 0.0),
];

/// Puts the things of `place` into `physics`, as `seed` has them.
pub(crate) fn build(physics: &mut Physics, place: Place, seed: u64) -> Vec<Item> {
    let layout = match place {
        Place::Apartment => APARTMENT,
        Place::Office => OFFICE,
    };
    let mut random = Noise::new(seed ^ 0x7468_696e_6773);
    let mut within = |most: f32| (2.0 * random.uniform() as f32 - 1.0) * most;
    (layout.iter())
        .map(|(thing, at, height_m)| {
            let wide = 1.0 + within(SIZE_SHARE);
            let high = 1.0 + within(SIZE_SHARE);
            let at = [at[0] + within(MOVED_M), at[1] + within(MOVED_M)];
            let yaw = within(std::f32::consts::PI);
            thing.put(physics, at, *height_m, yaw, [wide, high])
        })
        .collect()
}

impl Form {
    /// This shape `wide` times as wide and `high` times as high, but no wider than the hand takes.
    fn scaled(self, [wide, high]: [f32; 2]) -> Self {
        let width = |w: f32| (w * wide).min(WIDEST_M);
        match self {
            Self::Cylinder(r, h) => Self::Cylinder(width(2.0 * r) / 2.0, h * high),
            Self::Bottle(r, h, neck_r, neck_h) => {
                Self::Bottle(width(2.0 * r) / 2.0, h * high, neck_r, neck_h)
            }
            Self::Block(l, w, h) => Self::Block(l * wide, width(w), h * high),
            Self::Ball(r) => Self::Ball(width(2.0 * r) / 2.0),
            Self::Bent(r, l) => Self::Bent(r * wide, l * high),
        }
    }

    fn height_m(self) -> f32 {
        match self {
            Self::Cylinder(_, h) | Self::Block(_, _, h) => h,
            Self::Bottle(_, h, _, neck_h) => h + neck_h,
            Self::Ball(r) | Self::Bent(r, _) => 2.0 * r,
        }
    }

    /// Half its length, width and height.
    fn half(self) -> [f32; 3] {
        let high = self.height_m() / 2.0;
        match self {
            Self::Cylinder(r, _) | Self::Bottle(r, ..) => [r, r, high],
            Self::Block(l, w, _) => [l / 2.0, w / 2.0, high],
            Self::Ball(r) => [r; 3],
            Self::Bent(r, l) => [(l / 2.0 - r) * BEND_RAD.cos() + r, high, high],
        }
    }

    /// The ways a thing of about this shape lies, the usual one first.
    fn poses(self) -> Vec<Pose> {
        let about = |lo: f32, hi: f32| [lo * (1.0 - USUAL_SHARE), hi * (1.0 + USUAL_SHARE)];
        let pose = |high: [f32; 2], across: [f32; 2]| Pose {
            high: about(high[0], high[1]),
            across: about(across[0], across[1]),
        };
        let high = self.height_m();
        match self {
            Self::Cylinder(r, _) | Self::Bottle(r, ..) => vec![
                pose([high; 2], [1.7 * r, 2.0 * r]),
                pose([2.0 * r; 2], [1.7 * r, high.hypot(2.0 * r)]),
            ],
            Self::Block(l, w, h) => vec![
                pose([h; 2], [w, l.hypot(w)]),
                pose([w; 2], [l.min(h), l.hypot(h)]),
                pose([l; 2], [w.min(h), w.hypot(h)]),
            ],
            Self::Ball(r) => vec![pose([2.0 * r; 2], [1.7 * r, 2.0 * r])],
            Self::Bent(r, l) => vec![pose([2.0 * r; 2], [2.0 * r, l])],
        }
    }

    /// Its colliders about the middle of its height.
    fn parts(self) -> Vec<ColliderBuilder> {
        let half = self.height_m() / 2.0;
        match self {
            Self::Cylinder(r, h) => vec![upright_cylinder(r, h / 2.0, [0.0; 3])],
            Self::Bottle(r, h, neck_r, neck_h) => vec![
                upright_cylinder(r, h / 2.0, [0.0, 0.0, h / 2.0 - half]),
                upright_cylinder(neck_r, neck_h / 2.0, [0.0, 0.0, half - neck_h / 2.0]),
            ],
            Self::Block(l, w, h) => vec![ColliderBuilder::cuboid(l / 2.0, w / 2.0, h / 2.0)],
            Self::Ball(r) => vec![ColliderBuilder::ball(r)],
            Self::Bent(r, l) => {
                let half = l / 2.0 - r;
                let c = BEND_RAD.cos();
                [-1.0, 1.0]
                    .map(|side| {
                        ColliderBuilder::capsule_y(half / 2.0, r)
                            .translation(vector![side * half * c / 2.0, 0.0, 0.0])
                            .rotation(vector![0.0, 0.0, side * BEND_RAD + FRAC_PI_2])
                    })
                    .into()
            }
        }
    }
}

impl Thing {
    /// What the robot knows of its kind: the colours, and the usual size.
    fn model(&self) -> Model {
        let mut colors = self.look.colors();
        if matches!(self.form, Form::Bottle(..)) {
            colors.push((CAP, 0.08));
        }
        let above = match self.form {
            Form::Bottle(..) => vec![(CAP, 0.5), (self.look.rgb, 0.5)],
            _ => self.look.above(),
        };
        Model {
            colors,
            above,
            poses: self.form.poses(),
        }
    }

    fn put(
        &self,
        physics: &mut Physics,
        at: [f32; 2],
        on_m: f32,
        yaw: f32,
        size: [f32; 2],
    ) -> Item {
        let form = self.form.scaled(size);
        let height_m = form.height_m();
        let parts = form.parts();
        let shares = match form {
            // The neck of a bottle weighs little.
            Form::Bottle(..) => [0.95, 0.05],
            Form::Bent(..) => [0.5, 0.5],
            _ => [1.0, 0.0],
        };
        let round = !matches!(form, Form::Block(..));
        let look = self.look.pack(form.half());
        // A bottle's cap is all of its second colour.
        let looks = match form {
            Form::Bottle(..) => [look, Look::plain(CAP).pack([0.0; 3])],
            _ => [look; 2],
        };
        let body = physics.add_with_looks(
            self.name,
            RigidBodyBuilder::dynamic()
                .translation(vector![at[0], at[1], on_m + height_m / 2.0 + 0.001])
                .rotation(vector![0.0, 0.0, yaw])
                // Round things roll to a stop, as on carpet and cloth.
                .angular_damping(if round { 3.0 } else { 0.0 })
                .ccd_enabled(true)
                .build(),
            (parts.into_iter().zip(shares).zip(looks))
                .map(|((part, share), look)| {
                    let part = part.mass(self.mass_kg * share).friction(0.7);
                    (part.collision_groups(groups(OBJECT)), look)
                })
                .collect(),
        );
        if matches!(form, Form::Cylinder(..) | Form::Bottle(..)) {
            physics.slow_rolling(body);
        }
        Item {
            name: self.name.to_string(),
            body,
            size_m: None,
            height_m,
            rgb: self.look.rgb,
            model: self.model(),
            grip: self.grip,
            crush_n: self.crush_n,
            crushed: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn heights(place: Place, seed: u64) -> Vec<f32> {
        let mut physics = Physics::new();
        let items = build(&mut physics, place, seed);
        items.iter().map(|item| item.height_m).collect()
    }

    #[test]
    fn sizes_differ_from_seed_to_seed_and_all_fit_the_hand() {
        for place in [Place::Apartment, Place::Office] {
            assert_eq!(heights(place, 1), heights(place, 1));
            let (one, other) = (heights(place, 1), heights(place, 2));
            assert!(one.iter().zip(&other).all(|(a, b)| a != b));
        }
        let mut random = Noise::new(1);
        for (thing, ..) in APARTMENT.iter().cycle().take(200) {
            let mut within = |most: f32| (2.0 * random.uniform() as f32 - 1.0) * most;
            let size = [1.0 + within(SIZE_SHARE), 1.0 + within(SIZE_SHARE)];
            let narrow = match thing.form.scaled(size) {
                Form::Cylinder(r, _) | Form::Bottle(r, ..) | Form::Ball(r) | Form::Bent(r, _) => {
                    2.0 * r
                }
                Form::Block(a, b, _) => a.min(b),
            };
            assert!(narrow <= WIDEST_M + 1e-6, "{}: {narrow}", thing.name);
        }
    }
}
