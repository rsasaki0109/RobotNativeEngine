//! Traffic over the city block (`--movers`): cars and people going to and
//! fro along straight stretches of road, drawn in every camera frame but
//! not in the ground truth's static surface, so they are what a mapper
//! must not keep and a tracker must not follow. Where everything is at a
//! time is a function of the time alone, so a run is reproducible.
//!
//! With more than one drone ([`DroneLook`]), each camera sees the others
//! too.

use rne_math::{Quat, Transform3, Vec3};
use rne_render::{ImageFrame, PbrMaterial, RenderScene, RenderSceneItem, TriangleMesh};
use std::sync::Arc;

/// Cars and people placed, their lengths of road (m) and speeds (m/s).
const CARS: usize = 24;
const PEOPLE: usize = 60;
const CAR_ROAD_M: (f64, f64) = (25.0, 80.0);
const PERSON_ROAD_M: (f64, f64) = (8.0, 40.0);
const CAR_SPEED: (f64, f64) = (5.0, 10.0);
const PERSON_SPEED: (f64, f64) = (1.0, 1.6);
/// Body size (length, height, width) of a car and of a person (m).
const CAR_SIZE: (f64, f64, f64) = (4.4, 1.5, 1.8);
const PERSON_SIZE: (f64, f64, f64) = (0.45, 1.7, 0.35);
/// Nothing moves this close to a take-off pad (m).
const PAD_KEEP_M: f64 = 10.0;
/// Headings tried for a stretch of road.
const HEADINGS: usize = 16;

/// One car or person: the ground along its stretch every metre, its speed
/// and where in its round trip it starts, and its paint.
struct Mover {
    path: Vec<Vec3>,
    speed: f64,
    start_m: f64,
    car: bool,
    color: [f32; 4],
}

impl Mover {
    /// Position on the ground and heading (unit, horizontal) at `t_s`.
    fn at(&self, t_s: f64) -> (Vec3, Vec3) {
        let length = (self.path.len() - 1) as f64;
        let s = (self.start_m + self.speed * t_s).rem_euclid(2.0 * length);
        let (s, back) = if s > length {
            (2.0 * length - s, true)
        } else {
            (s, false)
        };
        let i = (s.floor() as usize).min(self.path.len() - 2);
        let (a, b) = (self.path[i], self.path[i + 1]);
        let p = a + (b - a) * (s - i as f64);
        let d = Vec3::new(b.x - a.x, 0.0, b.z - a.z).normalize_or_zero();
        (p, if back { -d } else { d })
    }
}

/// The traffic and the two bodies it is drawn with.
pub(crate) struct Movers {
    list: Vec<Mover>,
    car: RenderSceneItem,
    person: RenderSceneItem,
}

/// Deterministic xorshift in [0, 1).
struct Random(u64);

impl Random {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % 1_000_000) as f64 / 1_000_000.0
    }

    fn between(&mut self, (lo, hi): (f64, f64)) -> f64 {
        lo + (hi - lo) * self.next()
    }
}

impl Movers {
    /// Places the traffic on `road` (whether a ground point is road), on
    /// the ground `ground(x, z)`, where `clear(p)` (a body standing at
    /// ground point `p` touches nothing), away from the `pads`, within `half` of
    /// the centre.
    pub(crate) fn place(
        half: f64,
        pads: &[Vec3],
        road: impl Fn(f64, f64) -> bool,
        ground: impl Fn(f64, f64) -> f64,
        clear: impl Fn(Vec3) -> bool,
    ) -> Self {
        let mut random = Random(0x2545_f491_4f6c_dd1d);
        let mut list = Vec::new();
        let open = |x: f64, z: f64| {
            x.abs() < half
                && z.abs() < half
                && road(x, z)
                && pads
                    .iter()
                    .all(|pad| (x - pad.x).hypot(z - pad.z) > PAD_KEEP_M)
                && clear(Vec3::new(x, ground(x, z), z))
        };
        for car in [true, false] {
            let (want, (lo, hi)) = if car {
                (CARS, CAR_ROAD_M)
            } else {
                (PEOPLE, PERSON_ROAD_M)
            };
            let mut tries = 0;
            while list.iter().filter(|m: &&Mover| m.car == car).count() < want && tries < 4000 {
                tries += 1;
                let (x, z) = (random.between((-half, half)), random.between((-half, half)));
                if !open(x, z) {
                    continue;
                }
                // The longest straight stretch of road from here.
                let best = (0..HEADINGS)
                    .map(|h| {
                        let a = std::f64::consts::TAU * h as f64 / HEADINGS as f64;
                        let (dx, dz) = (a.cos(), a.sin());
                        let mut n = 0;
                        while (n as f64) < hi
                            && open(x + dx * (n + 1) as f64, z + dz * (n + 1) as f64)
                        {
                            n += 1;
                        }
                        (n, dx, dz)
                    })
                    .max_by_key(|s| s.0)
                    .unwrap_or((0, 0.0, 0.0));
                if (best.0 as f64) < lo {
                    continue;
                }
                let path = (0..=best.0)
                    .map(|k| {
                        let (px, pz) = (x + best.1 * k as f64, z + best.2 * k as f64);
                        Vec3::new(px, ground(px, pz), pz)
                    })
                    .collect::<Vec<_>>();
                let speed = random.between(if car { CAR_SPEED } else { PERSON_SPEED });
                let start_m = random.between((0.0, 2.0 * best.0 as f64));
                let shade = random.next() as f32;
                let color = if car {
                    // White, silver, black, red, blue.
                    [
                        [0.92, 0.92, 0.90, 1.0],
                        [0.62, 0.63, 0.66, 1.0],
                        [0.12, 0.12, 0.13, 1.0],
                        [0.70, 0.12, 0.10, 1.0],
                        [0.15, 0.25, 0.55, 1.0],
                    ][(shade * 5.0) as usize % 5]
                } else {
                    [0.3 + 0.6 * shade, 0.25 + 0.4 * (1.0 - shade), 0.3, 1.0]
                };
                list.push(Mover {
                    path,
                    speed,
                    start_m,
                    car,
                    color,
                });
            }
        }
        Self {
            list,
            car: body(CAR_SIZE, &car_paint()),
            person: body(PERSON_SIZE, &person_paint()),
        }
    }

    /// How many cars and people.
    pub(crate) fn count(&self) -> (usize, usize) {
        let cars = self.list.iter().filter(|m| m.car).count();
        (cars, self.list.len() - cars)
    }

    /// The traffic at `t_s` as draw items.
    pub(crate) fn items(&self, t_s: f64) -> impl Iterator<Item = RenderSceneItem> + '_ {
        self.list.iter().map(move |m| {
            let (p, d) = m.at(t_s);
            let mut item = if m.car {
                self.car.clone()
            } else {
                self.person.clone()
            };
            // The body's length runs along its x axis.
            let yaw = (-d.z).atan2(d.x);
            item.transform = Transform3::from_translation_rotation(p, Quat::from_rotation_y(yaw));
            item.material = PbrMaterial::new(m.color, 0.5, 0.0, [0.0; 3]);
            item
        })
    }
}

/// A drone as the other drones' cameras see it: a hub, two crossed arms
/// and a rotor at each arm's end, as wide as the body's radius says.
pub(crate) struct DroneLook {
    /// Each part, and where it sits on the body.
    parts: Vec<(RenderSceneItem, Transform3)>,
}

impl DroneLook {
    pub(crate) fn new(radius: f64) -> Self {
        let paint = drone_paint();
        let arm = 2.0 * radius * 0.9;
        let mut parts = vec![(
            body((0.5 * radius, 0.18 * radius, 0.5 * radius), &paint),
            Transform3::from_translation_rotation(
                Vec3::new(0.0, -0.09 * radius, 0.0),
                Quat::IDENTITY,
            ),
        )];
        for k in 0..2 {
            let yaw = std::f64::consts::FRAC_PI_4 + std::f64::consts::FRAC_PI_2 * f64::from(k);
            parts.push((
                body((arm, 0.06 * radius, 0.08 * radius), &paint),
                Transform3::from_translation_rotation(
                    Vec3::new(0.0, -0.03 * radius, 0.0),
                    Quat::from_rotation_y(yaw),
                ),
            ));
        }
        for k in 0..4 {
            let yaw = std::f64::consts::FRAC_PI_4 + std::f64::consts::FRAC_PI_2 * f64::from(k);
            let at = Quat::from_rotation_y(yaw) * Vec3::new(0.5 * arm, 0.03 * radius, 0.0);
            parts.push((
                body((0.5 * radius, 0.03 * radius, 0.5 * radius), &paint),
                Transform3::from_translation_rotation(at, Quat::from_rotation_y(yaw)),
            ));
        }
        Self { parts }
    }

    /// The drones at `poses` (body position and rotation) as draw items.
    pub(crate) fn items<'a>(
        &'a self,
        poses: &'a [(Vec3, Quat)],
    ) -> impl Iterator<Item = RenderSceneItem> + 'a {
        poses.iter().flat_map(move |&(p, q)| {
            let pose = Transform3::from_translation_rotation(p, q);
            self.parts.iter().map(move |(part, local)| {
                let mut item = part.clone();
                item.transform = pose.mul_transform(local);
                item
            })
        })
    }
}

/// A drone's paint: dark grey sides with a light band, an orange top.
fn drone_paint() -> ImageFrame {
    const W: u32 = 16;
    const H: u32 = 64;
    let rgba = (0..H)
        .flat_map(|y| {
            (0..W).flat_map(move |_| {
                let v = f64::from(y) / f64::from(H);
                if v >= 0.75 {
                    [240, 120, 20, 255]
                } else if (v - 0.35).abs() < 0.08 {
                    [200, 200, 200, 255]
                } else {
                    [40, 40, 45, 255]
                }
            })
        })
        .collect();
    ImageFrame::from_rgba8(W, H, rgba)
}

/// A box standing on its base, `size` (length along x, height, width
/// along z), the texture wrapped round its sides and over its top.
fn body((length, height, width): (f64, f64, f64), paint: &ImageFrame) -> RenderSceneItem {
    let (l, w) = (0.5 * length, 0.5 * width);
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut texcoords = Vec::new();
    let mut indices = Vec::new();
    let mut quad = |corners: [Vec3; 4], v: (f32, f32)| {
        let n = (corners[1] - corners[0])
            .cross(corners[2] - corners[0])
            .normalize_or_zero();
        let base = positions.len() as u32;
        for (c, u) in corners.iter().zip([0.0_f32, 1.0, 1.0, 0.0]) {
            positions.push([c.x as f32, c.y as f32, c.z as f32]);
            normals.push([n.x as f32, n.y as f32, n.z as f32]);
            let top = c.y > 0.0;
            texcoords.push([u, if top { v.0 } else { v.1 }]);
        }
        indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    };
    let h = height;
    let p = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    // Sides (the texture's lower three quarters, upright), then the top.
    quad(
        [p(-l, 0.0, w), p(l, 0.0, w), p(l, h, w), p(-l, h, w)],
        (0.0, 0.75),
    );
    quad(
        [p(l, 0.0, -w), p(-l, 0.0, -w), p(-l, h, -w), p(l, h, -w)],
        (0.0, 0.75),
    );
    quad(
        [p(l, 0.0, w), p(l, 0.0, -w), p(l, h, -w), p(l, h, w)],
        (0.0, 0.75),
    );
    quad(
        [p(-l, 0.0, -w), p(-l, 0.0, w), p(-l, h, w), p(-l, h, -w)],
        (0.0, 0.75),
    );
    let base = positions.len() as u32;
    for (c, uv) in [
        (p(-l, h, w), [0.0, 0.8]),
        (p(l, h, w), [1.0, 0.8]),
        (p(l, h, -w), [1.0, 1.0]),
        (p(-l, h, -w), [0.0, 1.0]),
    ] {
        positions.push([c.x as f32, c.y as f32, c.z as f32]);
        normals.push([0.0, 1.0, 0.0]);
        texcoords.push(uv);
    }
    indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    let mut item = RenderScene::item_from_dynamic_mesh(
        TriangleMesh {
            positions,
            normals,
            texcoords,
            indices,
            skinning: None,
        },
        [1.0; 4],
    );
    item.base_color_texture = Some(Arc::new(paint.clone()));
    item
}

/// A car's paint, white to be tinted: a dark window band with pillars over
/// the body, dark wheels at the bottom, the roof light (top of the image).
fn car_paint() -> ImageFrame {
    const W: u32 = 128;
    const H: u32 = 128;
    let rgba = (0..H)
        .flat_map(|y| {
            (0..W).flat_map(move |x| {
                let v = f64::from(y) / f64::from(H);
                let u = f64::from(x) / f64::from(W);
                let wheel =
                    v > 0.62 && v < 0.75 && ((u - 0.2).abs() < 0.09 || (u - 0.8).abs() < 0.09);
                let window = v > 0.08 && v < 0.32 && u > 0.12 && u < 0.88 && (u - 0.5).abs() > 0.02;
                let trim = (v - 0.45).abs() < 0.01;
                let g = if wheel {
                    20
                } else if window {
                    40 + ((u * 37.0).sin() * 10.0) as u8
                } else if trim {
                    90
                } else {
                    235
                };
                [g, g, g, 255]
            })
        })
        .collect();
    ImageFrame::from_rgba8(W, H, rgba)
}

/// A person: a shirt (tinted) over dark trousers and shoes, the head
/// skin-coloured.
fn person_paint() -> ImageFrame {
    const W: u32 = 32;
    const H: u32 = 64;
    let rgba = (0..H)
        .flat_map(|y| {
            (0..W).flat_map(move |_| {
                let v = f64::from(y) / f64::from(H);
                if v < 0.12 {
                    [205, 170, 140, 255]
                } else if v < 0.42 {
                    [235, 235, 235, 255]
                } else {
                    [45, 45, 55, 255]
                }
            })
        })
        .collect();
    ImageFrame::from_rgba8(W, H, rgba)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mover_goes_to_and_fro_on_its_road() {
        let m = Mover {
            path: (0..=10)
                .map(|k| Vec3::new(f64::from(k), 0.0, 0.0))
                .collect(),
            speed: 2.0,
            start_m: 0.0,
            car: true,
            color: [1.0; 4],
        };
        let (p, d) = m.at(2.5);
        assert!((p.x - 5.0).abs() < 1e-9 && d.x > 0.0);
        // Turned at the end: at 7.5 s it has gone 15 m, 5 m back.
        let (p, d) = m.at(7.5);
        assert!((p.x - 5.0).abs() < 1e-9 && d.x < 0.0);
        // Never off its road.
        for k in 0..400 {
            let (p, _) = m.at(f64::from(k) * 0.37);
            assert!((0.0..=10.0).contains(&p.x));
        }
    }

    #[test]
    fn traffic_keeps_to_the_road_and_off_the_pad() {
        let road = |x: f64, z: f64| z.abs() < 4.0 || x.abs() < 3.0;
        let movers = Movers::place(60.0, &[Vec3::ZERO], road, |_, _| 0.0, |_| true);
        let (cars, people) = movers.count();
        assert!(cars > 0 && people > 0, "{cars} cars, {people} people");
        for t in [0.0, 13.0, 77.0] {
            for item in movers.items(t) {
                let p = item.transform.translation;
                assert!(road(p.x, p.z), "off the road at {p:?}");
                assert!(p.x.hypot(p.z) > PAD_KEEP_M - 1e-9);
            }
        }
    }
}
