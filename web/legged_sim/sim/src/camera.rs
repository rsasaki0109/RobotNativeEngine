//! The depth camera on the arm's hand.

use crate::lidar::Lidar;
use crate::things::Clutter;
use rne_locomotion::go2_learning::SplitMix64;
use rne_math::{Quat, Vec3};

/// Where it sits in the hand's frame: beside the hand, on the side that is up when the hand points
/// forward. It looks where the hand points.
const MOUNT_M: Vec3 = Vec3::new(0.02, 0.0, 0.055);
/// Columns and rows of its picture, and the tangents of half its angles of view: 70 by 55 degrees.
pub const PIXELS: [usize; 2] = [96, 72];
const HALF_VIEW: [f64; 2] = [0.700, 0.521];
/// Nearest and furthest it measures, in metres.
const RANGE_M: [f64; 2] = [0.10, 3.0];
/// Standard deviation of a distance: in metres, and for the square of each metre away.
const NOISE_M: [f64; 2] = [0.0015, 0.002];
/// Pictures per second.
pub const RATE_HZ: f64 = 5.0;
/// The angle between two pixels, in rad.
pub const PIXEL_RAD: f64 = 2.0 * HALF_VIEW[0] / PIXELS[0] as f64;

/// The camera.
pub struct Camera {
    noise: SplitMix64,
}

impl Camera {
    /// With noise from `seed`.
    pub fn new(seed: u64) -> Self {
        Self {
            noise: SplitMix64(seed ^ 0x4341_4d45_5241_0001),
        }
    }

    /// The point that each pixel sees, row by row from the upper left, in the body's frame, with the hand at `hand` there. The body itself is at
    /// `body` in the world. The robot's own fingers and legs are left out.
    pub fn look(
        &mut self,
        body: (Vec3, Quat),
        hand: (Vec3, Quat),
        lidar: &Lidar,
        clutter: &Clutter,
    ) -> Vec<Option<Vec3>> {
        let eye = hand.0 + hand.1 * MOUNT_M;
        let from = body.0 + body.1 * eye;
        let mut points = Vec::with_capacity(PIXELS[0] * PIXELS[1]);
        for row in 0..PIXELS[1] {
            for column in 0..PIXELS[0] {
                let [u, v] = [(column, 0), (row, 1)].map(|(pixel, i)| {
                    HALF_VIEW[i] * (1.0 - 2.0 * (pixel as f64 + 0.5) / PIXELS[i] as f64)
                });
                let ray = hand.1 * Vec3::new(1.0, u, v).normalize();
                let along = body.1 * ray;
                let thing = clutter.cast(from, along, RANGE_M[1]);
                let ground = lidar.cast(from, along, thing.unwrap_or(RANGE_M[1]));
                let Some(range) = ground.or(thing) else {
                    points.push(None);
                    continue;
                };
                let sigma = NOISE_M[0] + NOISE_M[1] * range * range;
                let range = range + sigma * self.noise.normal();
                points.push((range > RANGE_M[0]).then(|| eye + ray * range));
            }
        }
        points
    }
}

/// What your own program is told of it.
pub fn about() -> serde_json::Value {
    let focal = |i: usize| PIXELS[i] as f64 / (2.0 * HALF_VIEW[i]);
    serde_json::json!({
        "width": PIXELS[0],
        "height": PIXELS[1],
        "fx": focal(0),
        "fy": focal(1),
        "range_m": RANGE_M,
        "range_noise_m": NOISE_M,
        "period_s": 1.0 / RATE_HZ,
        "on_hand": MOUNT_M.to_array(),
    })
}
