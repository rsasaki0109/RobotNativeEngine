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
//!
//! **Ground from LiDAR data.** A splat's road is uneven by several centimetres, which a
//! beam at a grazing angle turns into large range errors (straight streaks across the street
//! instead of the real rings). [`SpinningLidar::sweep_with_ground`] takes the road from a
//! [`GroundHeightField`] (built from LiDAR scans or a LiDAR SLAM map of the place) instead: a
//! beam takes its ground hit when the splat gives none, when the ground comes first, or when
//! the splat's return lies less than [`GROUND_SNAP_M`] above the ground; everything standing
//! on the road keeps the splat's range.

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
    /// With a ground field, a splat return less than this far above the ground is taken as
    /// the road, metres ([`GROUND_SNAP_M`] by default).
    pub ground_snap_m: f64,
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
            ground_snap_m: GROUND_SNAP_M,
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
        self.sweep_with_ground(faces, None, seed)
    }

    /// [`Self::sweep`] with the road from `ground`: the height field and the sensor's pose in
    /// its frame (world <- sensor rotation, sensor centre; the field's z up).
    pub fn sweep_with_ground(
        &self,
        faces: &[DepthFace<'_>; 4],
        ground: Option<SensorOnGround<'_>>,
        seed: u64,
    ) -> Vec<[f64; 3]> {
        let mut rng = SplitMix64(seed);
        let mut points = Vec::new();
        for step in 0..self.azimuth_steps {
            for &elevation in &self.elevations_rad {
                let d = self.beam_direction(elevation, step);
                let splat = range_along(faces, d);
                let range = match ground {
                    Some((field, r_ws, centre)) => {
                        let dw = std::array::from_fn(|i| {
                            r_ws[i][0] * d[0] + r_ws[i][1] * d[1] + r_ws[i][2] * d[2]
                        });
                        field.combine_with_snap(
                            centre,
                            dw,
                            splat,
                            self.max_range_m,
                            self.ground_snap_m,
                        )
                    }
                    None => splat,
                };
                let Some(range) = range else {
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

/// A ground height field with the sensor's pose in its frame: the field, world <- sensor
/// rotation, sensor centre.
pub type SensorOnGround<'a> = (&'a GroundHeightField, &'a [[f64; 3]; 3], [f64; 3]);

/// A splat return less than this far above the ground is taken as the road, metres (the
/// default of [`SpinningLidar::ground_snap_m`]).
pub const GROUND_SNAP_M: f64 = 0.3;

/// Step of the ray march through a [`GroundHeightField`], metres.
pub const GROUND_STEP_M: f64 = 0.05;

/// A ground height grid in a z-up frame: `height_m[iy * nx + ix]` is the ground's z over the
/// cell `[x0_m + ix * cell_m, +cell_m) x [y0_m + iy * cell_m, +cell_m)`, NaN where unknown.
#[derive(Debug, Clone, PartialEq)]
pub struct GroundHeightField {
    pub x0_m: f64,
    pub y0_m: f64,
    pub cell_m: f64,
    pub nx: usize,
    pub ny: usize,
    pub height_m: Vec<f32>,
}

/// Magic of the `.grd` file [`GroundHeightField::read`] reads.
pub const GROUND_MAGIC: &[u8; 8] = b"RNEGRD1\0";

impl GroundHeightField {
    /// Ground height under `(x, y)`; `None` outside the grid or in an unknown cell.
    pub fn height_at(&self, x: f64, y: f64) -> Option<f64> {
        let fx = ((x - self.x0_m) / self.cell_m).floor();
        let fy = ((y - self.y0_m) / self.cell_m).floor();
        if fx < 0.0 || fy < 0.0 || fx >= self.nx as f64 || fy >= self.ny as f64 {
            return None;
        }
        let h = self.height_m[fy as usize * self.nx + fx as usize];
        h.is_finite().then_some(f64::from(h))
    }

    /// Range along unit world direction `dw` from `origin` to the first ray sample at or
    /// below the ground (marching [`GROUND_STEP_M`] from 1 m to `max_m`).
    pub fn ray_hit(&self, origin: [f64; 3], dw: [f64; 3], max_m: f64) -> Option<f64> {
        if dw[2] >= 0.0 {
            return None;
        }
        let steps = ((max_m - 1.0) / GROUND_STEP_M).ceil() as usize;
        (0..=steps)
            .map(|i| 1.0 + i as f64 * GROUND_STEP_M)
            .find(|&r| {
                let q = [
                    origin[0] + r * dw[0],
                    origin[1] + r * dw[1],
                    origin[2] + r * dw[2],
                ];
                self.height_at(q[0], q[1]).is_some_and(|h| q[2] <= h)
            })
    }

    /// One beam's range from the splat's `splat` and the ground: the ground hit when the
    /// splat has none, when the ground comes first, or when the splat's return lies less than
    /// [`GROUND_SNAP_M`] above the ground; otherwise the splat's.
    pub fn combine(
        &self,
        origin: [f64; 3],
        dw: [f64; 3],
        splat: Option<f64>,
        max_m: f64,
    ) -> Option<f64> {
        self.combine_with_snap(origin, dw, splat, max_m, GROUND_SNAP_M)
    }

    /// [`Self::combine`] with the snap height `snap_m` in place of [`GROUND_SNAP_M`].
    pub fn combine_with_snap(
        &self,
        origin: [f64; 3],
        dw: [f64; 3],
        splat: Option<f64>,
        max_m: f64,
        snap_m: f64,
    ) -> Option<f64> {
        let Some(ground) = self.ray_hit(origin, dw, max_m) else {
            return splat;
        };
        let Some(s) = splat else {
            return Some(ground);
        };
        let on_road = self
            .height_at(origin[0] + s * dw[0], origin[1] + s * dw[1])
            .is_some_and(|h| origin[2] + s * dw[2] - h < snap_m);
        Some(if ground < s || on_road { ground } else { s })
    }

    /// Reads a `.grd` file: [`GROUND_MAGIC`], u32 `nx`, u32 `ny`, f64 `x0_m`, `y0_m`,
    /// `cell_m`, then `nx * ny` f32 heights row by row, all little-endian.
    pub fn read(bytes: &[u8]) -> Result<Self, String> {
        let take = |at: usize, n: usize| -> Result<&[u8], String> {
            bytes
                .get(at..at + n)
                .ok_or_else(|| "ground file too short".to_string())
        };
        if take(0, 8)? != GROUND_MAGIC {
            return Err("not a ground height file (magic)".into());
        }
        let u32_at = |at| take(at, 4).map(|b| u32::from_le_bytes(b.try_into().unwrap()) as usize);
        let f64_at = |at| take(at, 8).map(|b| f64::from_le_bytes(b.try_into().unwrap()));
        let (nx, ny) = (u32_at(8)?, u32_at(12)?);
        let (x0_m, y0_m, cell_m) = (f64_at(16)?, f64_at(24)?, f64_at(32)?);
        if cell_m <= 0.0 {
            return Err("ground cell size must be positive".into());
        }
        let height_m = take(40, nx * ny * 4)?
            .chunks_exact(4)
            .map(|b| f32::from_le_bytes(b.try_into().unwrap()))
            .collect();
        Ok(Self {
            x0_m,
            y0_m,
            cell_m,
            nx,
            ny,
            height_m,
        })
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

    /// A flat field at z = -1.73 m around the origin, 0.25 m cells.
    fn flat_ground() -> GroundHeightField {
        GroundHeightField {
            x0_m: -100.0,
            y0_m: -100.0,
            cell_m: 0.25,
            nx: 800,
            ny: 800,
            height_m: vec![-1.73; 800 * 800],
        }
    }

    const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    #[test]
    fn ground_rings_come_back_at_height_over_sine() {
        // No splat depth at all: every downward beam returns the ground.
        let size = 64;
        let empty = vec![0.0f32; size * size];
        let face = DepthFace {
            size,
            depth_z_m: &empty,
        };
        let lidar = SpinningLidar {
            azimuth_steps: 90,
            ..SpinningLidar::hdl64e()
        };
        let field = flat_ground();
        let points = lidar.sweep_with_ground(&[face; 4], Some((&field, &IDENTITY, [0.0; 3])), 0);
        assert!(!points.is_empty());
        for p in &points {
            assert!((p[2] + 1.73).abs() <= GROUND_STEP_M, "{p:?}");
        }
    }

    #[test]
    fn objects_keep_the_splat_and_the_road_snaps_to_the_ground() {
        let field = flat_ground();
        // A beam 10 degrees down: the ground is 1.73 / sin(10 deg) = 9.96 m away.
        let e = (-10.0f64).to_radians();
        let d = [e.cos(), 0.0, e.sin()];
        let ground = field.ray_hit([0.0; 3], d, 120.0).unwrap();
        assert!((ground - 1.73 / 10f64.to_radians().sin()).abs() <= GROUND_STEP_M);
        // A wall 5 m away: kept.
        assert_eq!(field.combine([0.0; 3], d, Some(5.0), 120.0), Some(5.0));
        // A bumpy road return 0.5 m short of the ground (0.09 m above it): snapped.
        assert_eq!(
            field.combine([0.0; 3], d, Some(ground - 0.5), 120.0),
            Some(ground)
        );
        // Beyond the ground (the splat's road too low): the ground comes first.
        assert_eq!(
            field.combine([0.0; 3], d, Some(ground + 1.0), 120.0),
            Some(ground)
        );
        // Upward beams never meet the ground.
        assert_eq!(
            field.combine([0.0; 3], [0.0, 0.0, 1.0], Some(7.0), 120.0),
            Some(7.0)
        );
    }

    #[test]
    fn a_higher_snap_takes_low_objects_as_the_road() {
        let field = flat_ground();
        let e = (-10.0f64).to_radians();
        let d = [e.cos(), 0.0, e.sin()];
        let ground = field.ray_hit([0.0; 3], d, 120.0).unwrap();
        // 2.5 m short of the ground: 2.5 sin(10 deg) = 0.43 m above it.
        let low = Some(ground - 2.5);
        assert_eq!(field.combine([0.0; 3], d, low, 120.0), low);
        assert_eq!(
            field.combine_with_snap([0.0; 3], d, low, 120.0, 0.5),
            Some(ground)
        );
    }

    #[test]
    fn ground_file_round_trips() {
        let mut bytes = GROUND_MAGIC.to_vec();
        bytes.extend(2u32.to_le_bytes());
        bytes.extend(1u32.to_le_bytes());
        for v in [1.0f64, 2.0, 0.5] {
            bytes.extend(v.to_le_bytes());
        }
        bytes.extend(0.25f32.to_le_bytes());
        bytes.extend(f32::NAN.to_le_bytes());
        let field = GroundHeightField::read(&bytes).unwrap();
        assert_eq!(field.height_at(1.2, 2.1), Some(0.25));
        assert_eq!(field.height_at(1.7, 2.1), None);
        assert!(GroundHeightField::read(&bytes[..20]).is_err());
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
