//! A spinning multi-beam LiDAR sampled from depth renders (example 165).
//!
//! A 3D Gaussian Splatting scene has no surfaces to ray-cast, but a splat renderer gives a
//! depth image. Four pinhole depth faces around the sensor (yaw 0, 90, 180 and 270 degrees, each
//! 90 x 90 degrees, square, principal point at the centre) cover every beam of a spinning LiDAR
//! whose elevations lie within +-45 degrees. Each beam reads the face it points into: the pixel
//! its direction falls in, whose depth (camera z) over the cosine to the face's axis is the
//! range.
//!
//! Sensor behaviour, as RNE asks of a sensor:
//! - **timestamp**: one sweep is taken at one pose, stamped with the simulation time of that
//!   pose (no motion within a sweep, no rolling shutter);
//! - **latency**: none, the sweep is available at its stamp;
//! - **noise**: zero-mean Gaussian range noise with [`SpinningLidar::range_noise_std_m`],
//!   from a seeded generator (the same seed gives the same sweep); returns outside
//!   `min_range_m ..= max_range_m` and beams whose pixel has no depth are dropped.

/// The beams of a spinning LiDAR and its range model.
#[derive(Debug, Clone, PartialEq)]
pub struct SpinningLidar {
    /// Beam elevations, radians above the sensor's horizontal plane (all within +-45 degrees).
    pub elevations_rad: Vec<f64>,
    /// Azimuth steps per revolution (each beam fires once per step).
    pub azimuth_steps: usize,
    /// Shortest return kept, metres.
    pub min_range_m: f64,
    /// Longest return kept, metres.
    pub max_range_m: f64,
    /// Standard deviation of the Gaussian range noise, metres.
    pub range_noise_std_m: f64,
}

impl SpinningLidar {
    /// A Velodyne HDL-64E-like sensor (the KITTI LiDAR): 64 beams evenly spread from +2.0 to
    /// -24.8 degrees, 0.2 degree azimuth steps, 1-120 m, no noise.
    pub fn hdl64e() -> Self {
        let (top, bottom) = (2.0_f64, -24.8_f64);
        Self {
            elevations_rad: (0..64)
                .map(|i| (top + (bottom - top) * f64::from(i) / 63.0).to_radians())
                .collect(),
            azimuth_steps: 1800,
            min_range_m: 1.0,
            max_range_m: 120.0,
            range_noise_std_m: 0.0,
        }
    }

    /// Unit direction of beam `elevation` at azimuth step `step`, in the sensor frame
    /// (x forward, y left, z up); azimuth 0 is +x, increasing towards +y.
    pub fn beam_direction(&self, elevation_rad: f64, step: usize) -> [f64; 3] {
        let azimuth = std::f64::consts::TAU * step as f64 / self.azimuth_steps as f64;
        let (se, ce) = elevation_rad.sin_cos();
        let (sa, ca) = azimuth.sin_cos();
        [ce * ca, ce * sa, se]
    }

    /// One sweep from four depth faces ([`face_from_sensor`] order), as points in the sensor
    /// frame (x forward, y left, z up), beam by beam within each azimuth step.
    pub fn sweep(&self, faces: &[DepthFace<'_>; 4], seed: u64) -> Vec<[f64; 3]> {
        let mut rng = SplitMix64(seed);
        let mut points = Vec::new();
        for step in 0..self.azimuth_steps {
            for &elevation in &self.elevations_rad {
                let d = self.beam_direction(elevation, step);
                let Some(range) = range_along(faces, d) else {
                    continue;
                };
                let noisy = range + self.range_noise_std_m * rng.normal();
                if (self.min_range_m..=self.max_range_m).contains(&noisy) {
                    points.push([d[0] * noisy, d[1] * noisy, d[2] * noisy]);
                }
            }
        }
        points
    }
}

/// A square pinhole depth image with a 90-degree field of view: focal length `size / 2`,
/// principal point at the centre, `depth_z_m` row by row (camera z, 0 where nothing is hit).
#[derive(Debug, Clone, Copy)]
pub struct DepthFace<'a> {
    /// Width and height, pixels.
    pub size: usize,
    /// `size * size` depths, metres.
    pub depth_z_m: &'a [f32],
}

/// Rotation from the sensor frame (x forward, y left, z up) to face `k`'s optical frame
/// (x right, y down, z forward), the face looking along azimuth `k * 90` degrees. Rows are
/// the face's right, down and forward axes in the sensor frame.
pub fn face_from_sensor(k: usize) -> [[f64; 3]; 3] {
    let yaw = std::f64::consts::FRAC_PI_2 * k as f64;
    let (s, c) = yaw.sin_cos();
    [[s, -c, 0.0], [0.0, 0.0, -1.0], [c, s, 0.0]]
}

/// Range along unit sensor-frame direction `d`: the face it points into most, the depth of
/// the pixel it falls in, over the cosine to that face's axis. `None` without a depth there.
pub fn range_along(faces: &[DepthFace<'_>; 4], d: [f64; 3]) -> Option<f64> {
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let (k, rot) = (0..4)
        .map(|k| (k, face_from_sensor(k)))
        .max_by(|a, b| dot(a.1[2], d).total_cmp(&dot(b.1[2], d)))?;
    let (x, y, z) = (dot(rot[0], d), dot(rot[1], d), dot(rot[2], d));
    if z <= 1e-9 {
        return None;
    }
    let face = &faces[k];
    let half = face.size as f64 / 2.0;
    // A face spans tangents -1 ..= 1: a beam on its edge (azimuth 45 degrees off its axis)
    // reads the edge pixel.
    let (tx, ty) = (x / z, y / z);
    if tx.abs() > 1.0 + 1e-9 || ty.abs() > 1.0 + 1e-9 {
        return None;
    }
    let last = (face.size - 1) as f64;
    let u = (half * tx + half).floor().clamp(0.0, last);
    let v = (half * ty + half).floor().clamp(0.0, last);
    let depth = f64::from(*face.depth_z_m.get(v as usize * face.size + u as usize)?);
    (depth > 0.0).then_some(depth / z)
}

/// SplitMix64 with Box-Muller normals: small, seeded and deterministic.
struct SplitMix64(u64);

impl SplitMix64 {
    fn next_f64(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        ((z >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    fn normal(&mut self) -> f64 {
        let (u1, u2) = (self.next_f64(), self.next_f64());
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Faces of a sensor at the centre of a square room whose walls are `half_m` away.
    fn room(size: usize, half_m: f32) -> Vec<f32> {
        vec![half_m; size * size]
    }

    #[test]
    fn a_square_room_comes_back_on_its_walls() {
        let size = 256;
        let wall = room(size, 5.0);
        let face = DepthFace {
            size,
            depth_z_m: &wall,
        };
        let lidar = SpinningLidar {
            azimuth_steps: 360,
            ..SpinningLidar::hdl64e()
        };
        let points = lidar.sweep(&[face; 4], 0);
        assert_eq!(points.len(), 64 * 360);
        for p in &points {
            // Every return lies on a wall: the larger of |x| and |y| is the wall's distance,
            // up to the pixel the beam falls in (a pixel spans 1/128 of the face's tangent).
            let on_wall = p[0].abs().max(p[1].abs());
            assert!((on_wall - 5.0).abs() < 5.0 * 2.0 / 128.0 + 1e-9, "{p:?}");
        }
    }

    #[test]
    fn beams_without_depth_return_nothing() {
        let size = 64;
        let empty = vec![0.0f32; size * size];
        let face = DepthFace {
            size,
            depth_z_m: &empty,
        };
        assert!(SpinningLidar::hdl64e().sweep(&[face; 4], 0).is_empty());
    }

    #[test]
    fn faces_look_along_their_azimuth() {
        for k in 0..4 {
            let f = face_from_sensor(k);
            let yaw = std::f64::consts::FRAC_PI_2 * k as f64;
            assert!((f[2][0] - yaw.cos()).abs() < 1e-12 && (f[2][1] - yaw.sin()).abs() < 1e-12);
            // Right-handed optical frame: right x down = forward.
            let cross = [
                f[0][1] * f[1][2] - f[0][2] * f[1][1],
                f[0][2] * f[1][0] - f[0][0] * f[1][2],
                f[0][0] * f[1][1] - f[0][1] * f[1][0],
            ];
            for i in 0..3 {
                assert!((cross[i] - f[2][i]).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn range_noise_is_seeded_and_of_the_given_size() {
        let size = 128;
        let wall = room(size, 10.0);
        let face = DepthFace {
            size,
            depth_z_m: &wall,
        };
        let lidar = SpinningLidar {
            elevations_rad: vec![0.0],
            azimuth_steps: 4000,
            range_noise_std_m: 0.05,
            ..SpinningLidar::hdl64e()
        };
        let a = lidar.sweep(&[face; 4], 7);
        assert_eq!(a, lidar.sweep(&[face; 4], 7));
        assert_ne!(a, lidar.sweep(&[face; 4], 8));
        let quiet = SpinningLidar {
            range_noise_std_m: 0.0,
            ..lidar.clone()
        }
        .sweep(&[face; 4], 7);
        let errors: Vec<f64> = a
            .iter()
            .zip(&quiet)
            .map(|(p, q)| p[0].hypot(p[1]) - q[0].hypot(q[1]))
            .collect();
        let n = errors.len() as f64;
        let mean = errors.iter().sum::<f64>() / n;
        let std = (errors.iter().map(|e| (e - mean).powi(2)).sum::<f64>() / n).sqrt();
        assert!(
            mean.abs() < 0.005 && (std - 0.05).abs() < 0.005,
            "{mean} {std}"
        );
    }
}
