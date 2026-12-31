//! Livox Mid-360 and IMU simulation for the browser LiDAR SLAM simulator (`web/lidar_sim`).
//!
//! A platform (a person walking with the sensor, a wheeled robot, a cart) drives through a static
//! world of boxes and vertical cylinders, or a triangle mesh, among people and vehicles that move
//! ([`movers`]; none by default). Every 0.1 s frame produces:
//!
//! * the Mid-360's points from `rne_sensor`'s fitted model ([`sample_livox_mid360`]: the
//!   non-repetitive firing pattern, range noise, detection threshold, near-range blanking and each
//!   return's own emission time over a moving sweep), in the `livox_ros_driver2` point layout
//!   (sensor frame, per-point absolute timestamps), exactly what a recorded bag holds;
//! * the IMU samples at 200 Hz in the same frame, acceleration in g as the Mid-360's built-in IMU
//!   reports it: central differences of the true poses (so they agree with them), plus seeded
//!   white noise and constant biases;
//! * the ground-truth pose at every IMU sample.
//!
//! The world is z-up (x forward at yaw 0, y left), in metres. `rne_sensor` works in RNE's y-up
//! world; this crate maps z-up `(x, y, z)` to y-up `(x, z, -y)` at the raycaster boundary.
//!
//! Timestamps: the IMU clock starts at [`START_SEC`]; frame `f` spans samples `20 f ..= 20 f + 20`
//! and is stamped at its first point. Latency: none; a frame is returned with every IMU sample up
//! to its end. Noise: seeded by `seed`, the same run gives the same data on every machine.

use std::f64::consts::TAU;

pub mod mesh;
pub mod movers;

use mesh::{MeshInput, Occupancy, TriMesh};
use movers::{Movers, MoversSpec, Platform};

use rne_ecs::{spawn_named, Entity, World};
use rne_math::{Quat, Vec3};
use rne_physics::{PhysicsError, PhysicsWorldId, RaycastHit, RaycastQuery};
use rne_sensor::{
    apply_lidar_interference, livox_mid360_spec, sample_livox_mid360, LidarInterference,
    LidarMaterial, LidarRaycaster, LidarScanWindow, LidarSpec, LidarSpoofMode, LidarSpoofSource,
    LidarSpoofer, LidarSweep, LivoxMid360Pattern, SensorNoiseKey, LIVOX_MID360_FRAME_PERIOD_S,
};
use rne_world::Transform3;
use serde::Deserialize;
use wasm_bindgen::prelude::*;

/// IMU sample rate, in hertz.
pub const IMU_RATE_HZ: u32 = 200;
/// IMU samples per LiDAR frame.
pub const IMU_PER_FRAME: usize = 20;
/// Seconds part of the first IMU sample's timestamp.
pub const START_SEC: i64 = 1_700_000_000;
/// Standard gravity, in m/s².
pub const GRAVITY_M_S2: f64 = 9.80665;
/// Bytes per point of [`LidarSim::cloud`]: `livox_ros_driver2`'s PointCloud2 layout.
pub const POINT_STEP: usize = 26;
/// The PointCloud2 fields of [`LidarSim::cloud`], as `[{name, offset, datatype, count}]`.
pub const CLOUD_FIELDS_JSON: &str = r#"[{"name":"x","offset":0,"datatype":7,"count":1},{"name":"y","offset":4,"datatype":7,"count":1},{"name":"z","offset":8,"datatype":7,"count":1},{"name":"intensity","offset":12,"datatype":7,"count":1},{"name":"tag","offset":16,"datatype":2,"count":1},{"name":"line","offset":17,"datatype":2,"count":1},{"name":"timestamp","offset":18,"datatype":8,"count":1}]"#;

const DT_S: f64 = 1.0 / IMU_RATE_HZ as f64;

/// A box, rotated by `yaw_rad` about the vertical through its centre.
#[derive(Clone, Debug, Deserialize)]
pub struct BoxSpec {
    /// Centre, in metres.
    pub center: [f64; 3],
    /// Edge lengths along the box's own x, y and z, in metres.
    pub size: [f64; 3],
    /// Rotation about z, in radians.
    #[serde(default)]
    pub yaw_rad: f64,
}

/// A vertical cylinder (a pillar, a tree trunk, a pole).
#[derive(Clone, Debug, Deserialize)]
pub struct CylinderSpec {
    /// Axis position (x, y), in metres.
    pub center: [f64; 2],
    /// Radius, in metres.
    pub radius_m: f64,
    /// Bottom and top heights, in metres.
    pub z_m: [f64; 2],
}

/// The static world.
#[derive(Clone, Debug, Default, Deserialize)]
pub struct SceneSpec {
    /// Boxes, floor included.
    #[serde(default)]
    pub boxes: Vec<BoxSpec>,
    /// Vertical cylinders.
    #[serde(default)]
    pub cylinders: Vec<CylinderSpec>,
}

/// A material of a mesh, for the LiDAR's intensities.
#[derive(Clone, Debug, Deserialize)]
#[serde(default)]
pub struct MeshMaterial {
    /// A name, for the entity (`mesh/<name>`).
    pub name: String,
    /// Fraction of the laser's energy reflected, 0 to 1.
    pub reflectivity: f64,
    /// Fraction transmitted, 0 to 1 (the simulator keeps the first return only).
    pub transmissivity: f64,
    /// Roughness, 0 (mirror-like) to 1 (diffuse).
    pub roughness: f64,
    /// Return multiplier of retroreflective sheeting (1 for a diffuse surface).
    pub retroreflective_gain: f64,
}

impl Default for MeshMaterial {
    fn default() -> Self {
        Self {
            name: String::new(),
            reflectivity: 0.5,
            transmissivity: 0.0,
            roughness: 0.8,
            retroreflective_gain: 1.0,
        }
    }
}

/// How the platform carries the sensor, and the sensors' noise.
#[derive(Clone, Debug, Deserialize)]
#[serde(default)]
pub struct Options {
    /// Start pose (x, y, yaw), in metres and radians.
    pub start: [f64; 3],
    /// Root seed of every random draw.
    pub seed: u64,
    /// Sensor height above z = 0 at rest, in metres.
    pub sensor_height_m: f64,
    /// Speed limit, in m/s.
    pub max_speed_m_s: f64,
    /// Forward acceleration limit, in m/s².
    pub max_accel_m_s2: f64,
    /// Turn-rate limit, in rad/s.
    pub max_yaw_rate_rad_s: f64,
    /// Turn-rate acceleration limit, in rad/s².
    pub max_yaw_accel_rad_s2: f64,
    /// Radius of the platform's footprint for collisions, in metres.
    pub radius_m: f64,
    /// Gait: vertical bob amplitude at full cadence, in metres (0 for a wheeled platform).
    pub bob_m: f64,
    /// Gait: roll sway amplitude, in radians.
    pub sway_rad: f64,
    /// Gait: pitch nod amplitude, in radians.
    pub nod_rad: f64,
    /// Gait: steps per second at `cadence_speed_m_s` and above.
    pub step_hz: f64,
    /// Speed at which the gait reaches its full amplitude and cadence, in m/s.
    pub cadence_speed_m_s: f64,
    /// Vibration: white jitter of the sensor's roll and pitch while moving, in radians (1σ at full
    /// speed, low-pass filtered), for a wheeled platform on a rough floor.
    pub vibration_rad: f64,
    /// Scales the IMU noise and biases (1: a MEMS IMU like the Mid-360's; 0: ideal).
    pub imu_noise_scale: f64,
    /// Overrides the LiDAR's range noise (1σ), in metres.
    pub range_noise_m: Option<f64>,
    /// The highest step the platform climbs or drops, in metres: lower obstacles are driven over,
    /// and the floor under it may change this much from one IMU sample to the next.
    pub max_step_m: f64,
    /// The steepest floor the platform stands on, in degrees; steeper surfaces are walls.
    pub max_slope_deg: f64,
    /// Whether the platform's roll and pitch follow the floor under its footprint (wheels, legs),
    /// rather than the sensor being held level (a person walking).
    pub tilt_with_floor: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            start: [0.0, 0.0, 0.0],
            seed: 1,
            sensor_height_m: 1.2,
            max_speed_m_s: 1.5,
            max_accel_m_s2: 1.0,
            max_yaw_rate_rad_s: 1.0,
            max_yaw_accel_rad_s2: 3.0,
            radius_m: 0.3,
            bob_m: 0.03,
            sway_rad: 1.5_f64.to_radians(),
            nod_rad: 1.0_f64.to_radians(),
            step_hz: 1.8,
            cadence_speed_m_s: 1.2,
            vibration_rad: 0.0,
            imu_noise_scale: 1.0,
            range_noise_m: None,
            max_step_m: 0.05,
            max_slope_deg: 30.0,
            tilt_with_floor: false,
        }
    }
}

/// The part of the scan the LiDAR reports: angles in its own frame (x forward, y left, z up).
/// The default is all of it.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default)]
pub struct WindowSpec {
    /// Middle of the azimuth span, in radians; positive is to the left.
    pub azimuth_rad: f64,
    /// Width of the azimuth span, in radians.
    pub azimuth_width_rad: f64,
    /// Lowest elevation, in radians.
    pub min_elevation_rad: f64,
    /// Highest elevation, in radians.
    pub max_elevation_rad: f64,
    /// Shortest range, in metres.
    pub min_range_m: f64,
    /// Longest range, in metres; the sensor's own if none.
    pub max_range_m: Option<f64>,
}

impl Default for WindowSpec {
    fn default() -> Self {
        let whole = LidarScanWindow::default();
        Self {
            azimuth_rad: 0.0,
            azimuth_width_rad: std::f64::consts::TAU,
            min_elevation_rad: whole.min_elevation_rad,
            max_elevation_rad: whole.max_elevation_rad,
            min_range_m: whole.min_range_m,
            max_range_m: whole.max_range_m,
        }
    }
}

impl WindowSpec {
    /// RNE measures azimuth to the right.
    fn to_rne(self) -> LidarScanWindow {
        let half = self.azimuth_width_rad.clamp(0.0, std::f64::consts::TAU) / 2.0;
        LidarScanWindow {
            min_azimuth_rad: -self.azimuth_rad - half,
            max_azimuth_rad: -self.azimuth_rad + half,
            min_elevation_rad: self.min_elevation_rad,
            max_elevation_rad: self.max_elevation_rad,
            min_range_m: self.min_range_m,
            max_range_m: self.max_range_m,
        }
    }
}

/// What a spoofer makes the LiDAR report.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SpoofMode {
    /// A panel that is not there, `value_m` from the LiDAR.
    Phantom,
    /// Nothing where there is something.
    Remove,
    /// The real returns, `value_m` farther away.
    Shift,
}

/// A spoofer that keeps pace with the platform, at the LiDAR's height.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
pub struct SpooferSpec {
    /// What it does.
    pub mode: SpoofMode,
    /// The phantom's distance from the LiDAR, or the shift, in metres.
    #[serde(default)]
    pub value_m: f64,
    /// Its direction from the platform's heading, in radians; positive is to the left.
    #[serde(default)]
    pub bearing_rad: f64,
    /// Its distance, in metres; closer where a wall or an obstacle is in the way.
    #[serde(default = "default_spoofer_distance_m")]
    pub distance_m: f64,
}

fn default_spoofer_distance_m() -> f64 {
    5.0
}

/// How far a spoofer keeps from what stands behind it, in metres.
const SPOOFER_CLEARANCE_M: f64 = 0.3;
/// Width and height of a phantom, in metres: about the back of a car.
const PHANTOM_SIZE_M: [f64; 2] = [1.8, 1.5];

// IMU noise at scale 1 (white noise per sample at 200 Hz, and constant bias 1σ).
const GYRO_NOISE_RAD_S: f64 = 0.002;
const GYRO_BIAS_RAD_S: f64 = 0.001;
const ACCEL_NOISE_M_S2: f64 = 0.02;
const ACCEL_BIAS_M_S2: f64 = 0.02;

/// One primitive of the world, in z-up.
#[derive(Clone, Copy, Debug)]
enum Shape {
    Box {
        center: [f64; 3],
        half: [f64; 3],
        cos: f64,
        sin: f64,
    },
    Cylinder {
        center: [f64; 2],
        radius: f64,
        z: [f64; 2],
    },
}

#[derive(Clone, Copy, Debug)]
struct Primitive {
    shape: Shape,
    entity: Entity,
    // Bounding sphere, for a cheap reject.
    bound_center: [f64; 3],
    bound_radius: f64,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

impl Primitive {
    /// Distance along the unit ray to the first surface, and the surface normal there (z-up).
    /// A ray that starts inside the primitive does not hit it.
    fn hit(&self, o: [f64; 3], d: [f64; 3], max_t: f64) -> Option<(f64, [f64; 3])> {
        let v = sub(self.bound_center, o);
        let tc = dot(v, d);
        let r = self.bound_radius;
        if tc < -r || tc - r > max_t || dot(v, v) - tc * tc > r * r {
            return None;
        }
        match self.shape {
            Shape::Box {
                center,
                half,
                cos,
                sin,
            } => {
                let rel = sub(o, center);
                // Into the box's frame: rotate by -yaw.
                let lo = [
                    cos * rel[0] + sin * rel[1],
                    -sin * rel[0] + cos * rel[1],
                    rel[2],
                ];
                let ld = [cos * d[0] + sin * d[1], -sin * d[0] + cos * d[1], d[2]];
                let mut t_near = 0.0_f64;
                let mut t_far = max_t;
                let mut normal = [0.0; 3];
                let mut entered = false;
                for axis in 0..3 {
                    if ld[axis].abs() < 1e-12 {
                        if lo[axis].abs() > half[axis] {
                            return None;
                        }
                        continue;
                    }
                    let mut t0 = (-half[axis] - lo[axis]) / ld[axis];
                    let mut t1 = (half[axis] - lo[axis]) / ld[axis];
                    let mut sign = -1.0;
                    if t0 > t1 {
                        std::mem::swap(&mut t0, &mut t1);
                        sign = 1.0;
                    }
                    if t0 > t_near {
                        t_near = t0;
                        normal = [0.0; 3];
                        normal[axis] = sign;
                        entered = true;
                    }
                    t_far = t_far.min(t1);
                    if t_near > t_far {
                        return None;
                    }
                }
                if !entered || t_near <= 0.0 {
                    return None;
                }
                // Back to the world: rotate by +yaw.
                let n = [
                    cos * normal[0] - sin * normal[1],
                    sin * normal[0] + cos * normal[1],
                    normal[2],
                ];
                Some((t_near, n))
            }
            Shape::Cylinder { center, radius, z } => {
                let ox = o[0] - center[0];
                let oy = o[1] - center[1];
                let inside_disc = ox * ox + oy * oy <= radius * radius;
                if inside_disc && o[2] >= z[0] && o[2] <= z[1] {
                    return None;
                }
                let mut best: Option<(f64, [f64; 3])> = None;
                let a = d[0] * d[0] + d[1] * d[1];
                if a > 1e-12 {
                    let b = 2.0 * (ox * d[0] + oy * d[1]);
                    let c = ox * ox + oy * oy - radius * radius;
                    let disc = b * b - 4.0 * a * c;
                    if disc >= 0.0 {
                        let t = (-b - disc.sqrt()) / (2.0 * a);
                        let hz = o[2] + t * d[2];
                        if t > 0.0 && t <= max_t && hz >= z[0] && hz <= z[1] {
                            let nx = (ox + t * d[0]) / radius;
                            let ny = (oy + t * d[1]) / radius;
                            best = Some((t, [nx, ny, 0.0]));
                        }
                    }
                }
                if d[2].abs() > 1e-12 {
                    for (cap, nz) in [(z[1], 1.0), (z[0], -1.0)] {
                        let t = (cap - o[2]) / d[2];
                        if t <= 0.0 || t > max_t || best.is_some_and(|(bt, _)| bt <= t) {
                            continue;
                        }
                        let px = ox + t * d[0];
                        let py = oy + t * d[1];
                        if px * px + py * py <= radius * radius {
                            best = Some((t, [0.0, 0.0, nz]));
                        }
                    }
                }
                best
            }
        }
    }

    /// Whether a disc of `radius` at (x, y) overlaps the primitive's footprint.
    fn footprint_overlaps(&self, x: f64, y: f64, radius: f64) -> bool {
        match self.shape {
            Shape::Box {
                center,
                half,
                cos,
                sin,
            } => {
                let rx = x - center[0];
                let ry = y - center[1];
                let lx = cos * rx + sin * ry;
                let ly = -sin * rx + cos * ry;
                let cx = lx.clamp(-half[0], half[0]);
                let cy = ly.clamp(-half[1], half[1]);
                (lx - cx).hypot(ly - cy) < radius
            }
            Shape::Cylinder {
                center, radius: r, ..
            } => (x - center[0]).hypot(y - center[1]) < r + radius,
        }
    }

    /// The footprint's bounding rectangle: min x, min y, max x, max y.
    fn footprint_bounds(&self) -> [f64; 4] {
        match self.shape {
            Shape::Box {
                center,
                half,
                cos,
                sin,
            } => {
                let ex = half[0] * cos.abs() + half[1] * sin.abs();
                let ey = half[0] * sin.abs() + half[1] * cos.abs();
                [
                    center[0] - ex,
                    center[1] - ey,
                    center[0] + ex,
                    center[1] + ey,
                ]
            }
            Shape::Cylinder { center, radius, .. } => [
                center[0] - radius,
                center[1] - radius,
                center[0] + radius,
                center[1] + radius,
            ],
        }
    }

    /// Lowest and highest z.
    fn z_range(&self) -> (f64, f64) {
        match self.shape {
            Shape::Box { center, half, .. } => (center[2] - half[2], center[2] + half[2]),
            Shape::Cylinder { z, .. } => (z[0], z[1]),
        }
    }
}

/// The world's primitives as a [`LidarRaycaster`] on RNE's y-up queries.
///
/// Primitives are binned by footprint in a uniform grid over x and y; a ray walks the grid cells it
/// crosses in order (2D DDA) and stops at the first cell that ends beyond its nearest hit. Large
/// primitives (a floor, a ceiling, the ground) are tested on every ray.
#[derive(Debug)]
struct SceneCaster {
    primitives: Vec<Primitive>,
    // Triangles of a model, if any: hit index `primitives.len() + triangle`.
    mesh: TriMesh,
    // The material of each triangle (by its index in the model), and each material's entity.
    triangle_materials: Vec<u16>,
    material_entities: Vec<Entity>,
    // People and vehicles, and the entity of each of their materials.
    movers: Movers,
    mover_entities: Vec<Entity>,
    // The highest point of the world, in metres.
    top_m: f64,
    always: Vec<u32>,
    grid: Vec<Vec<u32>>,
    origin: [f64; 2],
    cell_m: f64,
    dims: [usize; 2],
}

/// Grid cell edge, in metres.
const CELL_M: f64 = 2.0;
/// Primitives whose footprint covers more than this many cells are tested on every ray.
const ALWAYS_CELLS: f64 = 64.0;

impl SceneCaster {
    fn new(primitives: Vec<Primitive>) -> Self {
        let primitives_top = primitives
            .iter()
            .map(|p| p.z_range().1)
            .fold(0.0_f64, f64::max);
        let mut always = Vec::new();
        let mut binned = Vec::new();
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for (index, p) in primitives.iter().enumerate() {
            let b = p.footprint_bounds();
            if (b[2] - b[0]) * (b[3] - b[1]) > ALWAYS_CELLS * CELL_M * CELL_M {
                always.push(index as u32);
            } else {
                lo = [lo[0].min(b[0]), lo[1].min(b[1])];
                hi = [hi[0].max(b[2]), hi[1].max(b[3])];
                binned.push(index);
            }
        }
        if binned.is_empty() {
            lo = [0.0; 2];
            hi = [0.0; 2];
        }
        let dims = [
            (((hi[0] - lo[0]) / CELL_M).ceil() as usize).clamp(1, 1024),
            (((hi[1] - lo[1]) / CELL_M).ceil() as usize).clamp(1, 1024),
        ];
        let cell_m = ((hi[0] - lo[0]) / dims[0] as f64)
            .max((hi[1] - lo[1]) / dims[1] as f64)
            .max(CELL_M);
        let mut grid = vec![Vec::new(); dims[0] * dims[1]];
        for index in binned {
            let b = primitives[index].footprint_bounds();
            let cx0 = (((b[0] - lo[0]) / cell_m).floor().max(0.0) as usize).min(dims[0] - 1);
            let cy0 = (((b[1] - lo[1]) / cell_m).floor().max(0.0) as usize).min(dims[1] - 1);
            let cx1 = (((b[2] - lo[0]) / cell_m).floor().max(0.0) as usize).min(dims[0] - 1);
            let cy1 = (((b[3] - lo[1]) / cell_m).floor().max(0.0) as usize).min(dims[1] - 1);
            for cy in cy0..=cy1 {
                for cx in cx0..=cx1 {
                    grid[cy * dims[0] + cx].push(index as u32);
                }
            }
        }
        Self {
            primitives,
            mesh: TriMesh::default(),
            triangle_materials: Vec::new(),
            material_entities: Vec::new(),
            movers: Movers::default(),
            mover_entities: Vec::new(),
            top_m: primitives_top,
            always,
            grid,
            origin: lo,
            cell_m,
            dims,
        }
    }

    /// The nearest surface along the unit ray within `max_t`: distance, normal, and index (a
    /// primitive's, or the primitive count plus a model triangle's). Equal distances go to the
    /// lower index.
    fn nearest(&self, o: [f64; 3], d: [f64; 3], max_t: f64) -> Option<(f64, [f64; 3], u32)> {
        let best = self.nearest_primitive(o, d, max_t);
        let limit = best.map_or(max_t, |(t, _, _)| t);
        match self.mesh.nearest(o, d, limit) {
            // A primitive's index is always the lower: the model wins only when nearer.
            Some((t, n, _, triangle)) if best.is_none_or(|(bt, _, _)| t < bt) => {
                Some((t, n, self.primitives.len() as u32 + triangle))
            }
            _ => best,
        }
    }

    /// The entity hit at an index from [`SceneCaster::nearest`].
    fn entity(&self, index: u32) -> Entity {
        let index = index as usize;
        match self.primitives.get(index) {
            Some(p) => p.entity,
            None => {
                let material = self
                    .triangle_materials
                    .get(index - self.primitives.len())
                    .copied()
                    .unwrap_or(0);
                self.material_entities[material as usize]
            }
        }
    }

    /// The nearest primitive (not the model) along the ray: distance, normal, primitive index.
    fn nearest_primitive(
        &self,
        o: [f64; 3],
        d: [f64; 3],
        max_t: f64,
    ) -> Option<(f64, [f64; 3], u32)> {
        let mut best: Option<(f64, [f64; 3], u32)> = None;
        let mut limit = max_t;
        let test = |index: u32, best: &mut Option<(f64, [f64; 3], u32)>, limit: &mut f64| {
            if let Some((t, n)) = self.primitives[index as usize].hit(o, d, *limit) {
                // Equal distances: the lower index wins, whatever the visiting order.
                let better = match best {
                    None => true,
                    Some((bt, _, bi)) => t < *bt || (t == *bt && index < *bi),
                };
                if better {
                    *best = Some((t, n, index));
                    *limit = t;
                }
            }
        };
        for &index in &self.always {
            test(index, &mut best, &mut limit);
        }
        // The ray's span inside the grid's rectangle.
        let size = [
            self.dims[0] as f64 * self.cell_m,
            self.dims[1] as f64 * self.cell_m,
        ];
        let mut t0 = 0.0_f64;
        let mut t1 = limit;
        for axis in 0..2 {
            let lo = self.origin[axis];
            let hi = lo + size[axis];
            if d[axis].abs() < 1e-12 {
                if o[axis] < lo || o[axis] > hi {
                    return best;
                }
                continue;
            }
            let (mut a, mut b) = ((lo - o[axis]) / d[axis], (hi - o[axis]) / d[axis]);
            if a > b {
                std::mem::swap(&mut a, &mut b);
            }
            t0 = t0.max(a);
            t1 = t1.min(b);
        }
        if t0 > t1 {
            return best;
        }
        // 2D DDA from the entry point.
        let px = o[0] + d[0] * t0;
        let py = o[1] + d[1] * t0;
        let mut cx =
            (((px - self.origin[0]) / self.cell_m).floor().max(0.0) as usize).min(self.dims[0] - 1);
        let mut cy =
            (((py - self.origin[1]) / self.cell_m).floor().max(0.0) as usize).min(self.dims[1] - 1);
        let step = |dir: f64| if dir > 0.0 { 1_i64 } else { -1_i64 };
        let (sx, sy) = (step(d[0]), step(d[1]));
        let boundary = |c: usize, s: i64, origin: f64| {
            origin + (c as f64 + if s > 0 { 1.0 } else { 0.0 }) * self.cell_m
        };
        let mut t_max_x = if d[0].abs() < 1e-12 {
            f64::INFINITY
        } else {
            (boundary(cx, sx, self.origin[0]) - o[0]) / d[0]
        };
        let mut t_max_y = if d[1].abs() < 1e-12 {
            f64::INFINITY
        } else {
            (boundary(cy, sy, self.origin[1]) - o[1]) / d[1]
        };
        let t_dx = if d[0].abs() < 1e-12 {
            f64::INFINITY
        } else {
            self.cell_m / d[0].abs()
        };
        let t_dy = if d[1].abs() < 1e-12 {
            f64::INFINITY
        } else {
            self.cell_m / d[1].abs()
        };
        loop {
            for &index in &self.grid[cy * self.dims[0] + cx] {
                test(index, &mut best, &mut limit);
            }
            let cell_exit = t_max_x.min(t_max_y);
            if cell_exit >= limit || cell_exit > t1 {
                break;
            }
            if t_max_x < t_max_y {
                let next = cx as i64 + sx;
                if next < 0 || next >= self.dims[0] as i64 {
                    break;
                }
                cx = next as usize;
                t_max_x += t_dx;
            } else {
                let next = cy as i64 + sy;
                if next < 0 || next >= self.dims[1] as i64 {
                    break;
                }
                cy = next as usize;
                t_max_y += t_dy;
            }
        }
        best
    }

    /// Every hit, by brute force (the reference the grid is checked against).
    #[cfg(test)]
    fn nearest_brute(&self, o: [f64; 3], d: [f64; 3], max_t: f64) -> Option<(f64, u32)> {
        let mut best: Option<(f64, u32)> = None;
        for (index, p) in self.primitives.iter().enumerate() {
            if let Some((t, _)) = p.hit(o, d, max_t) {
                if best.is_none_or(|(bt, _)| t < bt) {
                    best = Some((t, index as u32));
                }
            }
        }
        best
    }
}

/// z-up to RNE's y-up.
fn to_y_up(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[2], -p[1])
}

/// RNE's y-up to z-up.
fn from_y_up(p: Vec3) -> [f64; 3] {
    [p.x, -p.z, p.y]
}

impl LidarRaycaster for SceneCaster {
    /// The nearest hit only: `rne_sensor`'s Mid-360 keeps one return per ray, and nothing in a
    /// scene comes closer to the sensor than the platform's radius, well beyond the 0.1 m blind
    /// zone where a nearer hit would be skipped.
    fn lidar_raycast(
        &self,
        world: PhysicsWorldId,
        query: RaycastQuery,
    ) -> Result<Vec<RaycastHit>, PhysicsError> {
        self.lidar_raycast_at(world, query, 0.0)
    }

    fn lidar_raycast_at(
        &self,
        _: PhysicsWorldId,
        query: RaycastQuery,
        time_s: f64,
    ) -> Result<Vec<RaycastHit>, PhysicsError> {
        let o = from_y_up(query.origin_m);
        let d = from_y_up(query.direction);
        let fixed = self
            .nearest(o, d, query.max_distance_m)
            .map(|(t, n, index)| (t, n, self.entity(index)));
        let moving = if self.movers.is_empty() {
            None
        } else {
            let limit = fixed.map_or(query.max_distance_m, |(t, _, _)| t);
            let fraction = (time_s / LIVOX_MID360_FRAME_PERIOD_S).clamp(0.0, 1.0);
            self.movers
                .nearest(o, d, limit, fraction)
                .map(|(t, n, material)| (t, n, self.mover_entities[material]))
        };
        Ok(moving
            .or(fixed)
            .map(|(t, n, entity)| RaycastHit {
                entity,
                point_m: query.origin_m + query.direction * t,
                normal: to_y_up(n),
                distance_m: t,
            })
            .into_iter()
            .collect())
    }
}

/// splitmix64 with Box-Muller: the IMU's deterministic noise.
#[derive(Debug)]
struct Noise(u64);

impl Noise {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn gaussian(&mut self) -> f64 {
        let u1 = ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        let u2 = ((self.next_u64() >> 11) as f64) / (1u64 << 53) as f64;
        (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
    }

    fn vec3(&mut self, sigma: f64) -> [f64; 3] {
        [
            sigma * self.gaussian(),
            sigma * self.gaussian(),
            sigma * self.gaussian(),
        ]
    }
}

/// The platform's planar state and gait phase at one IMU sample.
#[derive(Clone, Copy, Debug)]
struct State {
    x: f64,
    y: f64,
    yaw: f64,
    v: f64,
    w: f64,
    phase: f64,
    // Low-pass filtered vibration of roll and pitch.
    vib: [f64; 2],
    // The floor's height under the platform: as found, and low-pass filtered (a step is climbed
    // over a few samples, not in one).
    floor_raw: f64,
    floor: f64,
    // The floor's roll and pitch under the footprint (radians), low-pass filtered; 0 unless
    // tilt_with_floor.
    tilt: [f64; 2],
}

/// The least free height above a surface for [`Sim`] to take it for a floor, in metres.
const FLOOR_ROOM_M: f64 = 0.5;

/// How far a floor may be from the height a route gives for it, in metres.
const ROUTE_FLOOR_M: f64 = 0.15;

/// The slope (rise over run) of a surface with the unit normal `n` (z-up).
fn slope_of(n: [f64; 3]) -> f64 {
    n[0].hypot(n[1]) / n[2]
}

/// Share of the way a filtered floor height or tilt moves to its target per IMU sample (a time
/// constant of about 30 ms).
const FLOOR_ALPHA: f64 = 0.15;

/// A sensor pose in z-up: position and rotation (Livox frame: x forward, y left, z up).
#[derive(Clone, Copy, Debug)]
struct Pose {
    p: [f64; 3],
    q: Quat,
}

/// The simulation, independent of JavaScript.
#[derive(Debug)]
pub struct Sim {
    world: World,
    caster: SceneCaster,
    occupancy: Occupancy,
    // No floor under the start: the platform moves on z = 0 and ignores the floor.
    floorless: bool,
    spec: LidarSpec,
    pattern: LivoxMid360Pattern,
    options: Options,
    noise: Noise,
    gyro_bias: [f64; 3],
    accel_bias: [f64; 3],
    state: State,
    // Poses of samples 20 f - 1, 20 f and 20 f + 1 at the start of frame f.
    window: [Pose; 3],
    frame: u64,
    window_spec: Option<WindowSpec>,
    spoofers: Vec<SpooferSpec>,
    out: FrameOut,
}

/// What one frame produced.
#[derive(Clone, Debug, Default)]
pub struct FrameOut {
    /// First point's (the frame's) stamp, in nanoseconds.
    pub stamp_ns: i64,
    /// Points in [`POINT_STEP`]-byte records ([`CLOUD_FIELDS_JSON`]), by emission time.
    pub cloud: Vec<u8>,
    /// The same points in the world (z-up), x y z, for drawing.
    pub world_points: Vec<f32>,
    /// The world points as they would be without the scan window and the spoofers, to compare. Empty
    /// without either.
    pub plain_points: Vec<f32>,
    /// For each of the points, 1 if a spoofer made or moved it. Empty without spoofers.
    pub spoofed: Vec<u8>,
    /// IMU samples: sec, nsec, acceleration x y z (g), angular velocity x y z (rad/s); the order of
    /// RKO-LIO's `add_imu`.
    pub imu: Vec<f64>,
    /// Ground truth at each IMU sample: time (s since the start), x y z, qx qy qz qw.
    pub truth: Vec<f64>,
    /// Whether the platform ran into something this frame.
    pub collided: bool,
    /// The movers at the frame's end, 6 numbers each: x y z (the floor under its middle), heading
    /// (rad), distance travelled along its path (m), speed (m/s).
    pub movers: Vec<f64>,
}

impl Sim {
    /// A simulation of `scene` with `options`.
    pub fn new(scene: &SceneSpec, options: Options) -> Result<Self, String> {
        Self::new_with_mesh(scene, None, options)
    }

    /// A simulation of `scene` plus a triangle mesh (a model of the world, z-up, in metres) with
    /// its materials: the LiDAR sees both, and the platform cannot pass through the mesh's
    /// triangles between 5 cm above z = 0 and 0.3 m above the sensor.
    pub fn new_with_mesh(
        scene: &SceneSpec,
        mesh: Option<(&MeshInput, &[MeshMaterial])>,
        options: Options,
    ) -> Result<Self, String> {
        let mut world = World::new();
        let mut primitives = Vec::new();
        for (index, b) in scene.boxes.iter().enumerate() {
            if b.size.iter().any(|s| s.is_nan() || *s <= 0.0) {
                return Err(format!("box {index}: sizes must be positive"));
            }
            let half = [b.size[0] / 2.0, b.size[1] / 2.0, b.size[2] / 2.0];
            primitives.push(Primitive {
                shape: Shape::Box {
                    center: b.center,
                    half,
                    cos: b.yaw_rad.cos(),
                    sin: b.yaw_rad.sin(),
                },
                entity: spawn_named(&mut world, format!("box{index}")),
                bound_center: b.center,
                bound_radius: dot(half, half).sqrt(),
            });
        }
        for (index, c) in scene.cylinders.iter().enumerate() {
            if c.radius_m.is_nan() || c.radius_m <= 0.0 || c.z_m[1].is_nan() || c.z_m[1] <= c.z_m[0]
            {
                return Err(format!(
                    "cylinder {index}: needs a radius and z_m[1] > z_m[0]"
                ));
            }
            let half_h = (c.z_m[1] - c.z_m[0]) / 2.0;
            primitives.push(Primitive {
                shape: Shape::Cylinder {
                    center: c.center,
                    radius: c.radius_m,
                    z: c.z_m,
                },
                entity: spawn_named(&mut world, format!("cylinder{index}")),
                bound_center: [c.center[0], c.center[1], c.z_m[0] + half_h],
                bound_radius: c.radius_m.hypot(half_h),
            });
        }
        let mut spec = livox_mid360_spec();
        if let Some(sigma) = options.range_noise_m {
            spec.range_noise_stddev_m = sigma.max(0.0);
        }
        let mut noise = Noise(options.seed ^ 0xA5A5_5A5A_1234_5678);
        let scale = options.imu_noise_scale;
        let gyro_bias = noise.vec3(GYRO_BIAS_RAD_S * scale);
        let accel_bias = noise.vec3(ACCEL_BIAS_M_S2 * scale);
        let state = State {
            x: options.start[0],
            y: options.start[1],
            yaw: options.start[2],
            v: 0.0,
            w: 0.0,
            phase: 0.0,
            vib: [0.0; 2],
            floor_raw: 0.0,
            floor: 0.0,
            tilt: [0.0; 2],
        };
        let mut caster = SceneCaster::new(primitives);
        let mut occupancy = Occupancy::default();
        if let Some((input, materials)) = mesh {
            input.validate(materials.len())?;
            let tri_mesh = TriMesh::new(input);
            occupancy = Occupancy::new(&tri_mesh, options.max_slope_deg);
            caster.top_m = caster.top_m.max(tri_mesh.top_m());
            caster.mesh = tri_mesh;
            caster.triangle_materials = input.materials.clone();
            let defaults = [MeshMaterial::default()];
            let materials = if materials.is_empty() {
                &defaults[..]
            } else {
                materials
            };
            for (index, m) in materials.iter().enumerate() {
                let name = if m.name.is_empty() {
                    format!("material{index}")
                } else {
                    m.name.clone()
                };
                let entity = spawn_named(&mut world, format!("mesh/{name}"));
                let mut material =
                    LidarMaterial::new(m.reflectivity, m.transmissivity, m.roughness);
                material.retroreflective_gain = m.retroreflective_gain.max(0.0);
                world.entity_mut(entity).insert(material);
                caster.material_entities.push(entity);
            }
        }
        let mut sim = Self {
            world,
            caster,
            occupancy,
            floorless: false,
            spec,
            pattern: LivoxMid360Pattern::new(),
            options,
            noise,
            gyro_bias,
            accel_bias,
            state,
            window: [Pose {
                p: [0.0; 3],
                q: Quat::IDENTITY,
            }; 3],
            frame: 0,
            window_spec: None,
            spoofers: Vec::new(),
            out: FrameOut::default(),
        };
        // A world with no floor under the start (only obstacles) keeps the platform on z = 0.
        sim.floorless = sim.ground(state.x, state.y).is_none();
        let on = sim.ground(state.x, state.y).unwrap_or((0.0, 0.0));
        if sim.collides(state.x, state.y, on) {
            return Err("the start pose is inside an obstacle".into());
        }
        let floor = on.0;
        sim.state.floor_raw = floor;
        sim.state.floor = floor;
        sim.state.tilt = sim.floor_tilt(state.x, state.y, state.yaw, floor);
        let rest = sim.pose(&sim.state);
        // At rest before the start: samples -1, 0 and 1 are the same pose.
        sim.window = [rest; 3];
        Ok(sim)
    }

    /// Puts people and vehicles into the world (none by default), in place of any before. Call it
    /// before the first [`Sim::step`]: they start where their specs say.
    pub fn set_movers(&mut self, spec: &MoversSpec) -> Result<(), String> {
        let movers = Movers::new(spec, &|x, y, near| self.mover_floor(x, y, near))?;
        self.caster.mover_entities = movers
            .reflectivities
            .iter()
            .enumerate()
            .map(|(index, r)| {
                let entity = spawn_named(&mut self.world, format!("mover/material{index}"));
                let material = LidarMaterial::new(*r, 0.0, 0.8);
                self.world.entity_mut(entity).insert(material);
                entity
            })
            .collect();
        self.caster.movers = movers;
        self.out.movers = self.mover_states();
        Ok(())
    }

    /// Narrows what the LiDAR reports from the next frame on; `None` for all of it.
    pub fn set_window(&mut self, window: Option<WindowSpec>) {
        self.window_spec = window;
    }

    /// Puts spoofers around the platform from the next frame on, in place of any before.
    pub fn set_spoofers(&mut self, spoofers: Vec<SpooferSpec>) {
        self.spoofers = spoofers;
    }

    /// Where a spoofer is when the LiDAR is at `pose`, and what it does.
    fn spoof_source(&self, spec: &SpooferSpec, pose: &Pose) -> LidarSpoofSource {
        let forward = pose.q * Vec3::X;
        let yaw = forward.y.atan2(forward.x) + spec.bearing_rad;
        let direction = [yaw.cos(), yaw.sin(), 0.0];
        let mut distance_m = spec.distance_m.max(SPOOFER_CLEARANCE_M);
        if let Some(free) = self.raycast(pose.p, direction, distance_m + SPOOFER_CLEARANCE_M) {
            distance_m = (free - SPOOFER_CLEARANCE_M).max(free / 2.0);
        }
        let position = [
            pose.p[0] + direction[0] * distance_m,
            pose.p[1] + direction[1] * distance_m,
            pose.p[2],
        ];
        LidarSpoofSource {
            position_m: to_y_up(position),
            spoofer: LidarSpoofer {
                mode: match spec.mode {
                    SpoofMode::Phantom => LidarSpoofMode::Phantom {
                        offset_m: spec.value_m - distance_m,
                        width_m: PHANTOM_SIZE_M[0],
                        height_m: PHANTOM_SIZE_M[1],
                    },
                    SpoofMode::Remove => LidarSpoofMode::Remove,
                    SpoofMode::Shift => LidarSpoofMode::Shift {
                        offset_m: spec.value_m,
                    },
                },
                half_angle_rad: 30.0_f64.to_radians(),
                ..LidarSpoofer::default()
            },
            entity: None,
        }
    }

    /// The floor a mover stands on: within a step of `near`, or the lowest one.
    fn mover_floor(&self, x: f64, y: f64, near: Option<f64>) -> Option<f64> {
        match near {
            Some(z) => self.floor_within(x, y, z, 0.3),
            None => self.ground(x, y),
        }
        .map(|(z, _)| z)
    }

    fn mover_states(&self) -> Vec<f64> {
        let states = self.caster.movers.scanned();
        states
            .flat_map(|m| [m.p[0], m.p[1], m.p[2], m.yaw, m.travelled, m.speed])
            .collect()
    }

    /// Moves the people and vehicles on by one IMU sample.
    fn advance_movers(&mut self) {
        // Out of the caster while they look at the floor in it.
        let mut movers = std::mem::take(&mut self.caster.movers);
        movers.advance(DT_S, &|x, y, near| self.mover_floor(x, y, near));
        self.caster.movers = movers;
    }

    /// The platform's state now (x, y, yaw, speed, turn rate) at the end of the last frame.
    pub fn state(&self) -> [f64; 5] {
        let s = self.state;
        [s.x, s.y, s.yaw, s.v, s.w]
    }

    /// The last frame's output.
    pub fn output(&self) -> &FrameOut {
        &self.out
    }

    /// Distance along a ray from `origin` in `direction` (z-up) to the first surface of the world
    /// that stands still, if any within `max_m`.
    pub fn raycast(&self, origin: [f64; 3], direction: [f64; 3], max_m: f64) -> Option<f64> {
        let n = dot(direction, direction).sqrt();
        if n.is_nan() || n <= 0.0 {
            return None;
        }
        let d = [direction[0] / n, direction[1] / n, direction[2] / n];
        self.caster.nearest(origin, d, max_m).map(|(t, _, _)| t)
    }

    /// Whether the platform standing on the floor at height `floor` at (x, y) touches something:
    /// anything from a step above the floor to 0.3 m above the sensor. Lower steps are driven
    /// over and overhangs above passed under. `slope` is the floor's (rise over run): on a ramp the
    /// footprint's uphill side is that much higher, so the edge of the slab a ramp leads up to is
    /// not a step.
    fn collides(&self, x: f64, y: f64, (floor, slope): (f64, f64)) -> bool {
        let o = &self.options;
        let z0 = floor + o.max_step_m + o.radius_m * slope;
        let z1 = floor + o.sensor_height_m + 0.3;
        self.caster.primitives.iter().any(|p| {
            let (b0, b1) = p.z_range();
            b1 > z0 && b0 < z1 && p.footprint_overlaps(x, y, o.radius_m)
        }) || self.occupancy.blocks(x, y, o.radius_m, z0, z1)
    }

    /// Whether the platform's footprint at (x, y) would touch an obstacle, for checking a route:
    /// on the floor within [`ROUTE_FLOOR_M`] of the height `z`, or without one on the lowest floor
    /// there with room for it. With no such floor it is blocked.
    pub fn blocked(&self, x: f64, y: f64, z: Option<f64>) -> bool {
        match z {
            Some(z) => self.floor_within(x, y, z, ROUTE_FLOOR_M),
            None => self.ground(x, y),
        }
        .is_none_or(|floor| self.collides(x, y, floor))
    }

    /// The floor a step's height around `near` at (x, y): the first surface a ray down from a
    /// step above `near` meets within a step below it, if it is no steeper than the slope limit;
    /// with its slope (rise over run), as for the two below.
    fn floor_at(&self, x: f64, y: f64, near: f64) -> Option<(f64, f64)> {
        self.floor_within(x, y, near, self.options.max_step_m)
    }

    /// The first surface within `reach` above or below `near` at (x, y), looking down, if it is
    /// no steeper than the slope limit.
    fn floor_within(&self, x: f64, y: f64, near: f64, reach: f64) -> Option<(f64, f64)> {
        if self.floorless {
            return Some((0.0, 0.0));
        }
        let from = near + reach + 0.01;
        let (t, n, _) = self
            .caster
            .nearest([x, y, from], [0.0, 0.0, -1.0], 2.0 * reach + 0.02)?;
        (n[2] >= self.options.max_slope_deg.to_radians().cos()).then(|| (from - t, slope_of(n)))
    }

    /// The lowest floor at (x, y): the lowest surface down the vertical line that is no steeper
    /// than the slope limit and has at least [`FLOOR_ROOM_M`] free above it (the underside of a
    /// floor slab, which a mesh shows from both sides, has not). Where a run starts, and what a
    /// route is checked on (a deck or a mezzanine is reached by driving up to it, not chosen
    /// here).
    fn ground(&self, x: f64, y: f64) -> Option<(f64, f64)> {
        if self.floorless {
            return Some((0.0, 0.0));
        }
        let cos_slope = self.options.max_slope_deg.to_radians().cos();
        let mut z = self.caster.top_m + 1.0;
        let mut above = f64::INFINITY;
        let mut found = None;
        // Every surface down the vertical line, top first.
        for _ in 0..256 {
            let Some((t, n, _)) = self.caster.nearest([x, y, z], [0.0, 0.0, -1.0], 1e5) else {
                break;
            };
            let hit = z - t;
            if n[2] >= cos_slope && above - hit >= FLOOR_ROOM_M {
                found = Some((hit, slope_of(n)));
            }
            above = hit;
            z = hit - 1e-6;
        }
        found
    }

    /// The floor's roll and pitch under the footprint facing `yaw` at (x, y), from its height a
    /// radius ahead, behind, left and right (a point with no floor counts as level with the
    /// centre); zero unless the platform tilts with the floor.
    fn floor_tilt(&self, x: f64, y: f64, yaw: f64, floor: f64) -> [f64; 2] {
        if !self.options.tilt_with_floor {
            return [0.0; 2];
        }
        let r = self.options.radius_m;
        let (c, s) = (yaw.cos(), yaw.sin());
        // A radius away on the steepest floor allowed, the floor is that much higher or lower.
        let reach = self.options.max_step_m + r * self.options.max_slope_deg.to_radians().tan();
        let at = |fx: f64, fy: f64| {
            self.floor_within(x + c * fx - s * fy, y + s * fx + c * fy, floor, reach)
                .map_or(floor, |(f, _)| f)
        };
        let (front, back, left, right) = (at(r, 0.0), at(-r, 0.0), at(0.0, r), at(0.0, -r));
        // Nose up is a negative rotation about y; left side up a positive one about x.
        [
            ((left - right) / (2.0 * r)).atan(),
            -((front - back) / (2.0 * r)).atan(),
        ]
    }

    fn pose(&self, s: &State) -> Pose {
        let o = &self.options;
        let gait = if o.cadence_speed_m_s > 0.0 {
            (s.v.abs() / o.cadence_speed_m_s).min(1.0)
        } else {
            0.0
        };
        let z = s.floor + o.sensor_height_m + o.bob_m * gait * s.phase.sin();
        let roll = o.sway_rad * gait * (0.5 * s.phase).sin() + s.vib[0] + s.tilt[0];
        let pitch = o.nod_rad * gait * (s.phase + 0.6).sin() + s.vib[1] + s.tilt[1];
        let q = Quat::from_rotation_z(s.yaw)
            * Quat::from_rotation_y(pitch)
            * Quat::from_rotation_x(roll);
        Pose {
            p: [s.x, s.y, z],
            q,
        }
    }

    /// Advances one IMU sample under the command; returns whether it collided.
    fn advance(&mut self, v_cmd: f64, w_cmd: f64) -> bool {
        let o = self.options.clone();
        let s = self.state;
        let v_cmd = v_cmd.clamp(-o.max_speed_m_s, o.max_speed_m_s);
        let w_cmd = w_cmd.clamp(-o.max_yaw_rate_rad_s, o.max_yaw_rate_rad_s);
        let v = s.v + (v_cmd - s.v).clamp(-o.max_accel_m_s2 * DT_S, o.max_accel_m_s2 * DT_S);
        let w = s.w
            + (w_cmd - s.w).clamp(
                -o.max_yaw_accel_rad_s2 * DT_S,
                o.max_yaw_accel_rad_s2 * DT_S,
            );
        let mid_yaw = s.yaw + 0.5 * w * DT_S;
        let x = s.x + v * DT_S * mid_yaw.cos();
        let y = s.y + v * DT_S * mid_yaw.sin();
        let gait = if o.cadence_speed_m_s > 0.0 {
            (v.abs() / o.cadence_speed_m_s).min(1.0)
        } else {
            0.0
        };
        let phase = (s.phase + TAU * o.step_hz * gait * DT_S) % (2.0 * TAU);
        // Vibration: first-order low-pass (about 8 Hz) of white noise, scaled by speed.
        let alpha: f64 = 0.25;
        let level = o.vibration_rad * (v.abs() / o.max_speed_m_s.max(1e-6)).min(1.0) / alpha.sqrt();
        let vib = [
            (1.0 - alpha) * s.vib[0] + alpha * level * self.noise.gaussian(),
            (1.0 - alpha) * s.vib[1] + alpha * level * self.noise.gaussian(),
        ];
        // The floor where it would be: no floor within a step (a wall, a drop, a slope too steep)
        // stops it as an obstacle does.
        let floor = self.floor_at(x, y, s.floor_raw);
        let collided = floor.is_none_or(|f| self.collides(x, y, f))
            || self
                .caster
                .movers
                .block([s.x, s.y], [x, y], s.floor, o.radius_m);
        let yaw = s.yaw + w * DT_S;
        let (x, y, v, floor_raw) = if collided {
            (s.x, s.y, 0.0, s.floor_raw)
        } else {
            (x, y, v, floor.map_or(s.floor_raw, |(f, _)| f))
        };
        let tilt = self.floor_tilt(x, y, yaw, floor_raw);
        self.state = State {
            x,
            y,
            yaw,
            v,
            w,
            phase,
            vib,
            floor_raw,
            floor: s.floor + FLOOR_ALPHA * (floor_raw - s.floor),
            tilt: [
                s.tilt[0] + FLOOR_ALPHA * (tilt[0] - s.tilt[0]),
                s.tilt[1] + FLOOR_ALPHA * (tilt[1] - s.tilt[1]),
            ],
        };
        collided
    }

    /// The IMU reading at the middle of three consecutive poses, with noise: acceleration (g), then
    /// angular velocity (rad/s).
    fn imu_sample(&mut self, prev: &Pose, cur: &Pose, next: &Pose) -> [f64; 6] {
        let mut accel_world = [0.0; 3];
        for (i, a) in accel_world.iter_mut().enumerate() {
            *a = (next.p[i] - 2.0 * cur.p[i] + prev.p[i]) / (DT_S * DT_S);
        }
        accel_world[2] += GRAVITY_M_S2;
        let f = cur.q.inverse() * Vec3::new(accel_world[0], accel_world[1], accel_world[2]);
        let (axis, angle) = (prev.q.inverse() * next.q).to_axis_angle();
        let rate = axis * (angle / (2.0 * DT_S));
        let scale = self.options.imu_noise_scale;
        let gyro = [rate.x, rate.y, rate.z];
        let accel = [f.x, f.y, f.z];
        let mut out = [0.0; 6];
        for i in 0..3 {
            out[3 + i] =
                gyro[i] + scale * (self.gyro_bias[i] + GYRO_NOISE_RAD_S * self.noise.gaussian());
            out[i] = (accel[i]
                + scale * (self.accel_bias[i] + ACCEL_NOISE_M_S2 * self.noise.gaussian()))
                / GRAVITY_M_S2;
        }
        out
    }

    /// Runs one 0.1 s frame under the command (speed in m/s, turn rate in rad/s).
    pub fn step(&mut self, v_cmd: f64, w_cmd: f64) -> &FrameOut {
        let first = self.frame as i64 * IMU_PER_FRAME as i64;
        // Poses of samples first - 1 ..= first + 21.
        let mut poses = Vec::with_capacity(IMU_PER_FRAME + 3);
        poses.extend_from_slice(&self.window);
        let mut collided = false;
        let moving = !self.caster.movers.is_empty();
        if moving {
            let s = self.state;
            self.caster.movers.begin_scan();
            self.caster.movers.decide(&Platform {
                p: [s.x, s.y, s.floor],
                yaw: s.yaw,
                v: s.v,
                w: s.w,
                radius: self.options.radius_m,
            });
        }
        for sample in 0..IMU_PER_FRAME {
            collided |= self.advance(v_cmd, w_cmd);
            if moving {
                self.advance_movers();
                // The platform's state is a sample ahead of the scan (see `window`).
                if sample + 2 == IMU_PER_FRAME {
                    self.caster.movers.end_scan();
                }
            }
            let pose = self.pose(&self.state);
            poses.push(pose);
        }
        let mut imu = Vec::with_capacity((IMU_PER_FRAME + 1) * 8);
        let mut truth = Vec::with_capacity((IMU_PER_FRAME + 1) * 8);
        // Samples first + 1 ..= first + 20 (and sample 0 in the first frame); poses[j + 1] is
        // sample first + j.
        let from = if self.frame == 0 { 0 } else { 1 };
        for j in from..=IMU_PER_FRAME {
            let k = first + j as i64;
            let reading = self.imu_sample(&poses[j], &poses[j + 1], &poses[j + 2]);
            let ns = k * 1_000_000_000 / IMU_RATE_HZ as i64;
            imu.push((START_SEC + ns.div_euclid(1_000_000_000)) as f64);
            imu.push(ns.rem_euclid(1_000_000_000) as f64);
            imu.extend_from_slice(&reading);
            let pose = poses[j + 1];
            truth.push(ns as f64 * 1e-9);
            truth.extend_from_slice(&pose.p);
            truth.extend_from_slice(&[pose.q.x, pose.q.y, pose.q.z, pose.q.w]);
        }

        let to_rne = |pose: &Pose| {
            // The Livox frame maps to RNE's sensor frame (x forward, y up, z right) as z-up maps
            // to y-up, so the rotation is conjugated by that map.
            let c = Quat::from_rotation_x(-std::f64::consts::FRAC_PI_2);
            Transform3::from_translation_rotation(to_y_up(pose.p), c * pose.q * c.inverse())
        };
        let sweep = LidarSweep::new(to_rne(&poses[1]), to_rne(&poses[IMU_PER_FRAME + 1]));
        let noise_key = SensorNoiseKey::new(self.options.seed, self.spec.seed, 1, self.frame);
        let cloud = sample_livox_mid360(
            &self.caster,
            PhysicsWorldId::DEFAULT,
            &self.world,
            &sweep,
            &self.spec,
            &self.pattern,
            self.frame,
            None,
            noise_key,
        );
        let spoofed;
        let mut plain_points = Vec::new();
        let cloud = if self.window_spec.is_none() && self.spoofers.is_empty() {
            spoofed = Vec::new();
            cloud
        } else {
            plain_points.reserve(cloud.points_m.len() * 3);
            for point in &cloud.points_m {
                plain_points.extend(from_y_up(*point).map(|v| v as f32));
            }
            let middle = &poses[1 + IMU_PER_FRAME / 2];
            let sources: Vec<LidarSpoofSource> = self
                .spoofers
                .iter()
                .map(|spec| self.spoof_source(spec, middle))
                .collect();
            let out = apply_lidar_interference(
                &self.caster,
                PhysicsWorldId::DEFAULT,
                &sweep,
                &self.spec,
                &self.pattern.frame_rays(self.frame),
                &LidarInterference {
                    window: self.window_spec.map(WindowSpec::to_rne),
                    spoofers: &sources,
                },
                noise_key,
                cloud,
            );
            spoofed = out.spoofed;
            out.cloud
        };
        let stamp_ns = START_SEC * 1_000_000_000 + first * 1_000_000_000 / IMU_RATE_HZ as i64;
        let mut order: Vec<usize> = (0..cloud.points_m.len()).collect();
        let time_of = |i: usize| cloud.timestamps_s.get(i).copied().unwrap_or(0.0);
        order.sort_by(|&a, &b| time_of(a).total_cmp(&time_of(b)));
        let marks = if self.spoofers.is_empty() {
            Vec::new()
        } else {
            order.iter().map(|&i| u8::from(spoofed[i])).collect()
        };
        let mut bytes = Vec::with_capacity(order.len() * POINT_STEP);
        let mut world_points = Vec::with_capacity(order.len() * 3);
        for index in order {
            let world_point = cloud.points_m[index];
            let time_s = time_of(index);
            let pose = sweep.pose_at(time_s / LIVOX_MID360_FRAME_PERIOD_S);
            let local = pose.rotation.inverse() * (world_point - pose.translation);
            // RNE sensor frame (x forward, y up, z right) to the Livox frame.
            let livox = [local.x, -local.z, local.y];
            let intensity = cloud.intensities.get(index).copied().unwrap_or(0.0) as f32 * 100.0;
            let line = cloud.channel_indices.get(index).copied().unwrap_or(0) as u8;
            let stamp = stamp_ns as f64 + (time_s * 1e9).round();
            for value in livox {
                bytes.extend_from_slice(&(value as f32).to_le_bytes());
            }
            bytes.extend_from_slice(&intensity.to_le_bytes());
            bytes.push(0);
            bytes.push(line);
            bytes.extend_from_slice(&stamp.to_le_bytes());
            let w = from_y_up(world_point);
            world_points.extend_from_slice(&[w[0] as f32, w[1] as f32, w[2] as f32]);
        }
        self.window = [
            poses[IMU_PER_FRAME],
            poses[IMU_PER_FRAME + 1],
            poses[IMU_PER_FRAME + 2],
        ];
        self.frame += 1;
        self.out = FrameOut {
            stamp_ns,
            cloud: bytes,
            world_points,
            plain_points,
            spoofed: marks,
            imu,
            truth,
            collided,
            movers: self.mover_states(),
        };
        &self.out
    }
}

/// The simulation for JavaScript.
#[wasm_bindgen]
#[derive(Debug)]
pub struct LidarSim {
    sim: Sim,
}

#[wasm_bindgen]
impl LidarSim {
    /// A simulation of a scene (JSON [`SceneSpec`]) with options (JSON [`Options`]; `{}` for the
    /// defaults).
    #[wasm_bindgen(constructor)]
    pub fn new(scene_json: &str, options_json: &str) -> Result<LidarSim, JsError> {
        let scene: SceneSpec =
            serde_json::from_str(scene_json).map_err(|e| JsError::new(&format!("scene: {e}")))?;
        let options: Options = serde_json::from_str(options_json)
            .map_err(|e| JsError::new(&format!("options: {e}")))?;
        let sim = Sim::new(&scene, options).map_err(|e| JsError::new(&e))?;
        Ok(Self { sim })
    }

    /// A simulation of a scene plus a triangle mesh: vertex positions (x y z, z-up, metres),
    /// three indices per triangle, one material index per triangle (or none), and the materials
    /// (JSON `[MeshMaterial]`; `[]` for one default material).
    #[wasm_bindgen(js_name = withMesh)]
    pub fn with_mesh(
        scene_json: &str,
        options_json: &str,
        positions: Vec<f32>,
        indices: Vec<u32>,
        materials: Vec<u16>,
        materials_json: &str,
    ) -> Result<LidarSim, JsError> {
        let scene: SceneSpec =
            serde_json::from_str(scene_json).map_err(|e| JsError::new(&format!("scene: {e}")))?;
        let options: Options = serde_json::from_str(options_json)
            .map_err(|e| JsError::new(&format!("options: {e}")))?;
        let table: Vec<MeshMaterial> = serde_json::from_str(materials_json)
            .map_err(|e| JsError::new(&format!("materials: {e}")))?;
        let input = MeshInput {
            positions,
            indices,
            materials,
        };
        let sim = Sim::new_with_mesh(&scene, Some((&input, &table)), options)
            .map_err(|e| JsError::new(&e))?;
        Ok(Self { sim })
    }

    /// Puts people and vehicles into the world (JSON [`MoversSpec`]), before the first step.
    #[wasm_bindgen(js_name = setMovers)]
    pub fn set_movers(&mut self, movers_json: &str) -> Result<(), JsError> {
        let spec: MoversSpec =
            serde_json::from_str(movers_json).map_err(|e| JsError::new(&format!("movers: {e}")))?;
        self.sim.set_movers(&spec).map_err(|e| JsError::new(&e))
    }

    /// Narrows what the LiDAR reports from the next frame on (JSON [`WindowSpec`]; `null` for all
    /// of it).
    #[wasm_bindgen(js_name = setScanWindow)]
    pub fn set_scan_window(&mut self, window_json: &str) -> Result<(), JsError> {
        let window = serde_json::from_str(window_json)
            .map_err(|e| JsError::new(&format!("scan window: {e}")))?;
        self.sim.set_window(window);
        Ok(())
    }

    /// Puts spoofers around the platform from the next frame on (JSON `[SpooferSpec]`; `[]` for
    /// none).
    #[wasm_bindgen(js_name = setSpoofers)]
    pub fn set_spoofers(&mut self, spoofers_json: &str) -> Result<(), JsError> {
        let spoofers = serde_json::from_str(spoofers_json)
            .map_err(|e| JsError::new(&format!("spoofers: {e}")))?;
        self.sim.set_spoofers(spoofers);
        Ok(())
    }

    /// The last frame's points in the world as they would be without the scan window and the spoofers,
    /// x y z; empty without either.
    #[wasm_bindgen(js_name = plainPoints)]
    pub fn plain_points(&self) -> Vec<f32> {
        self.sim.out.plain_points.clone()
    }

    /// For each point of the last frame, 1 if a spoofer made or moved it; empty without spoofers.
    pub fn spoofed(&self) -> Vec<u8> {
        self.sim.out.spoofed.clone()
    }

    /// The movers at the end of the last frame, 6 numbers each: x y z (the floor under its
    /// middle), heading (rad), distance travelled along its path (m), speed (m/s).
    pub fn movers(&self) -> Vec<f64> {
        self.sim.out.movers.clone()
    }

    /// Whether the platform's footprint at (x, y) would touch an obstacle (for checking a route),
    /// on the floor at height z, or on the lowest floor when z is undefined.
    pub fn blocked(&self, x: f64, y: f64, z: Option<f64>) -> bool {
        self.sim.blocked(x, y, z)
    }

    /// Runs one 0.1 s frame under the command (speed in m/s, turn rate in rad/s).
    pub fn step(&mut self, v_cmd: f64, w_cmd: f64) {
        self.sim.step(v_cmd, w_cmd);
    }

    /// The last frame's stamp: seconds.
    #[wasm_bindgen(js_name = stampSec)]
    pub fn stamp_sec(&self) -> i32 {
        self.sim.out.stamp_ns.div_euclid(1_000_000_000) as i32
    }

    /// The last frame's stamp: nanoseconds within the second.
    #[wasm_bindgen(js_name = stampNsec)]
    pub fn stamp_nsec(&self) -> u32 {
        self.sim.out.stamp_ns.rem_euclid(1_000_000_000) as u32
    }

    /// The last frame's points in the `livox_ros_driver2` PointCloud2 layout.
    pub fn cloud(&self) -> Vec<u8> {
        self.sim.out.cloud.clone()
    }

    /// The last frame's points in the world (z-up), x y z.
    #[wasm_bindgen(js_name = worldPoints)]
    pub fn world_points(&self) -> Vec<f32> {
        self.sim.out.world_points.clone()
    }

    /// The last frame's IMU samples, 8 numbers each: sec, nsec, acceleration (g), angular velocity
    /// (rad/s).
    pub fn imu(&self) -> Vec<f64> {
        self.sim.out.imu.clone()
    }

    /// Ground truth at the last frame's IMU samples, 8 numbers each: time (s), x y z, qx qy qz qw.
    pub fn truth(&self) -> Vec<f64> {
        self.sim.out.truth.clone()
    }

    /// Whether the platform ran into something in the last frame.
    pub fn collided(&self) -> bool {
        self.sim.out.collided
    }

    /// The platform now: x, y, yaw, speed, turn rate.
    pub fn state(&self) -> Vec<f64> {
        self.sim.state().to_vec()
    }

    /// Distance from `origin` along `direction` (z-up, 3 numbers each) to the first surface of
    /// the world that stands still within `max_m`, or -1.
    pub fn raycast(&self, origin: &[f64], direction: &[f64], max_m: f64) -> f64 {
        if origin.len() != 3 || direction.len() != 3 {
            return -1.0;
        }
        self.sim
            .raycast(
                [origin[0], origin[1], origin[2]],
                [direction[0], direction[1], direction[2]],
                max_m,
            )
            .unwrap_or(-1.0)
    }

    /// The PointCloud2 fields of [`LidarSim::cloud`], JSON.
    #[wasm_bindgen(js_name = cloudFields)]
    pub fn cloud_fields() -> String {
        CLOUD_FIELDS_JSON.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A frame's points in the LiDAR's frame.
    fn points(out: &FrameOut) -> Vec<[f64; 3]> {
        out.cloud
            .chunks_exact(POINT_STEP)
            .map(|p| {
                [0, 4, 8].map(|at| f64::from(f32::from_le_bytes(p[at..at + 4].try_into().unwrap())))
            })
            .collect()
    }

    /// Both hold the same points, in whatever order.
    fn assert_same_places(a: &[f32], b: &[f32]) {
        let sorted = |points: &[f32]| {
            let mut out: Vec<[u32; 3]> = points
                .chunks_exact(3)
                .map(|p| [p[0], p[1], p[2]].map(f32::to_bits))
                .collect();
            out.sort_unstable();
            out
        };
        assert!(!a.is_empty());
        assert_eq!(sorted(a), sorted(b));
    }

    #[test]
    fn the_scan_window_changes_between_frames_and_leaves_no_trace() {
        let mut plain = Sim::new(&corridor(), Options::default()).unwrap();
        let mut sim = Sim::new(&corridor(), Options::default()).unwrap();
        plain.step(0.0, 0.0);
        sim.set_window(Some(WindowSpec {
            azimuth_rad: std::f64::consts::FRAC_PI_2,
            azimuth_width_rad: 1.0,
            max_range_m: Some(4.0),
            ..WindowSpec::default()
        }));
        let narrow = points(sim.step(0.0, 0.0));
        assert_same_places(&sim.output().plain_points, &plain.output().world_points);
        let full = points(plain.output());
        assert!(narrow.len() > 500 && narrow.len() < full.len() / 3);
        for p in &narrow {
            // Around the left, within 4 m.
            assert!((p[1].atan2(p[0]) - std::f64::consts::FRAC_PI_2).abs() <= 0.5 + 1e-3);
            assert!(dot(*p, *p).sqrt() <= 4.0 + 1e-3);
        }
        sim.set_window(None);
        assert_eq!(sim.step(0.0, 0.0).cloud, plain.step(0.0, 0.0).cloud);
    }

    #[test]
    fn a_spoofer_puts_a_phantom_ahead_and_marks_its_points() {
        let spoofer = |mode, value_m| {
            vec![SpooferSpec {
                mode,
                value_m,
                bearing_rad: 0.0,
                distance_m: 5.0,
            }]
        };
        let mut plain = Sim::new(&corridor(), Options::default()).unwrap();
        plain.step(0.0, 0.0);
        let mut sim = Sim::new(&corridor(), Options::default()).unwrap();
        sim.set_spoofers(spoofer(SpoofMode::Phantom, 4.0));
        let out = sim.step(0.0, 0.0).clone();
        let fake: Vec<[f64; 3]> = points(&out)
            .into_iter()
            .zip(&out.spoofed)
            .filter_map(|(p, mark)| (*mark == 1).then_some(p))
            .collect();
        assert_eq!(out.spoofed.len(), out.cloud.len() / POINT_STEP);
        assert_same_places(&out.plain_points, &plain.output().world_points);
        assert!(fake.len() > 100, "{}", fake.len());
        for p in &fake {
            assert!((p[0] - 4.0).abs() < 1e-3 && p[1].abs() < 0.91 && p[2].abs() < 0.76);
        }
        // The next frames without it are as if it had never been.
        sim.set_spoofers(Vec::new());
        assert_eq!(sim.step(0.0, 0.0).cloud, plain.step(0.0, 0.0).cloud);
        assert!(sim.output().spoofed.is_empty());
        assert!(sim.output().plain_points.is_empty());
        sim.set_spoofers(spoofer(SpoofMode::Remove, 0.0));
        assert!(sim.step(0.0, 0.0).cloud.len() < plain.step(0.0, 0.0).cloud.len());
        assert!(sim.output().spoofed.iter().all(|m| *m == 0));
    }

    /// A 6 m wide, 30 m long corridor along x with a floor, walls at y = ±3 and an end wall at
    /// x = 30, a pillar at (10, 2).
    fn corridor() -> SceneSpec {
        serde_json::from_str(
            r#"{"boxes": [
                {"center": [15, 0, -0.05], "size": [34, 10, 0.1]},
                {"center": [15, 3.1, 1.5], "size": [30, 0.2, 3]},
                {"center": [15, -3.1, 1.5], "size": [30, 0.2, 3]},
                {"center": [30.1, 0, 1.5], "size": [0.2, 6.4, 3]}],
              "cylinders": [{"center": [10, 2], "radius_m": 0.3, "z_m": [0, 3]}]}"#,
        )
        .unwrap()
    }

    fn options(start: [f64; 3]) -> Options {
        Options {
            start,
            ..Options::default()
        }
    }

    fn livox_points(out: &FrameOut) -> Vec<[f32; 3]> {
        out.cloud
            .chunks_exact(POINT_STEP)
            .map(|r| {
                let f = |i: usize| f32::from_le_bytes(r[i..i + 4].try_into().unwrap());
                [f(0), f(4), f(8)]
            })
            .collect()
    }

    #[test]
    fn raycasts_hit_boxes_rotated_boxes_and_cylinders() {
        let sim = Sim::new(&corridor(), options([2.0, 0.0, 0.0])).unwrap();
        // Up the corridor to the end wall, sideways to a wall, down to the floor.
        let t = sim
            .raycast([2.0, 0.0, 1.0], [1.0, 0.0, 0.0], 100.0)
            .unwrap();
        assert!((t - 28.0).abs() < 1e-9, "{t}");
        let t = sim
            .raycast([2.0, 0.0, 1.0], [0.0, 1.0, 0.0], 100.0)
            .unwrap();
        assert!((t - 3.0).abs() < 1e-9, "{t}");
        let t = sim
            .raycast([2.0, 0.0, 1.0], [0.0, 0.0, -1.0], 100.0)
            .unwrap();
        assert!((t - 1.0).abs() < 1e-9, "{t}");
        // The pillar's side, and its top from above.
        let t = sim
            .raycast([5.0, 2.0, 1.0], [1.0, 0.0, 0.0], 100.0)
            .unwrap();
        assert!((t - 4.7).abs() < 1e-9, "{t}");
        let t = sim
            .raycast([10.0, 2.0, 5.0], [0.0, 0.0, -1.0], 100.0)
            .unwrap();
        assert!((t - 2.0).abs() < 1e-9, "{t}");
        // A box turned 45 degrees: its corner points at the ray.
        let scene: SceneSpec = serde_json::from_str(
            r#"{"boxes": [{"center": [5, 0, 0], "size": [2, 2, 2], "yaw_rad": 0.7853981633974483}]}"#,
        )
        .unwrap();
        let sim = Sim::new(&scene, options([0.0, 0.0, 0.0])).unwrap();
        let t = sim
            .raycast([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 100.0)
            .unwrap();
        assert!((t - (5.0 - 2f64.sqrt())).abs() < 1e-9, "{t}");
        assert!(sim
            .raycast([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 100.0)
            .is_none());
    }

    #[test]
    fn the_scan_lands_on_the_walls_in_the_livox_frame() {
        // Facing +y (yaw 90 deg) at (15, 0), standing still: the +y wall (3 m) is ahead, the end
        // wall (x = 30, 15 m) to the right (Livox -y).
        let mut sim = Sim::new(
            &corridor(),
            options([15.0, 0.0, std::f64::consts::FRAC_PI_2]),
        )
        .unwrap();
        let mut points = Vec::new();
        for _ in 0..5 {
            points.extend(livox_points(sim.step(0.0, 0.0)));
        }
        let count = |keep: &dyn Fn(&[f32; 3]) -> bool| points.iter().filter(|p| keep(p)).count();
        let ahead = count(&|p| p[2] > -0.5 && (p[0] - 3.0).abs() < 0.05);
        let behind = count(&|p| p[2] > -0.5 && (p[0] + 3.0).abs() < 0.05);
        let right = count(&|p| p[2] > -0.5 && (p[1] + 15.0).abs() < 0.05);
        assert!(
            ahead > 1000 && behind > 1000 && right > 50,
            "{ahead} {behind} {right}"
        );
        // The floor is 1.2 m below the sensor: the lowest beam (-7 deg) reaches it about 10 m
        // out, along the corridor only. Nothing is beyond the walls or below the floor.
        let floor = count(&|p| (p[2] + 1.2).abs() < 0.05 && p[1].abs() > 9.0);
        assert!(floor > 0, "{floor}");
        assert_eq!(count(&|p| p[0].abs() > 3.1 || p[2] < -1.3), 0);
    }

    #[test]
    fn imu_at_rest_reads_gravity_and_moving_points_land_on_surfaces() {
        let opts = Options {
            imu_noise_scale: 0.0,
            ..options([2.0, 0.0, 0.0])
        };
        let mut sim = Sim::new(&corridor(), opts).unwrap();
        let out = sim.step(0.0, 0.0).clone();
        assert_eq!(out.imu.len(), 21 * 8);
        for s in out.imu.chunks_exact(8) {
            assert!(s[2].abs() < 1e-9 && s[3].abs() < 1e-9 && (s[4] - 1.0).abs() < 1e-9);
            assert!(s[5].abs() < 1e-9 && s[6].abs() < 1e-9 && s[7].abs() < 1e-9);
        }
        // Walk forward while turning: every return is on a surface of the world (its true
        // position, from the simulation, is on a wall, the floor or the pillar).
        for _ in 0..30 {
            sim.step(1.5, 0.2);
        }
        let out = sim.step(1.5, 0.2).clone();
        assert_eq!(out.imu.len(), 20 * 8);
        assert!(!out.collided);
        let mut off = 0;
        for p in out.world_points.chunks_exact(3) {
            let (x, y, z) = (p[0] as f64, p[1] as f64, p[2] as f64);
            let on_floor = z.abs() < 0.06;
            let on_wall = (y.abs() - 3.0).abs() < 0.06 || (x - 30.0).abs() < 0.06;
            let on_pillar =
                ((x - 10.0).hypot(y - 2.0) - 0.3).abs() < 0.06 || (z - 3.0).abs() < 0.06;
            if !(on_floor || on_wall || on_pillar) {
                off += 1;
            }
        }
        assert!(
            off * 1000 < out.world_points.len() / 3,
            "{off} off the surfaces"
        );
        // Moving at about 1.5 m/s: the truth advanced by 0.15 m over the frame.
        let first = &out.truth[0..8];
        let last = &out.truth[out.truth.len() - 8..];
        let moved = (last[1] - first[1]).hypot(last[2] - first[2]);
        assert!((moved - 0.15 * 19.0 / 20.0).abs() < 0.02, "{moved}");
    }

    #[test]
    fn imu_integrates_to_the_true_motion() {
        // Dead-reckon the noiseless IMU from the true initial state: after 3 s of walking with
        // a gait, the position stays within a few centimetres of the truth.
        let opts = Options {
            imu_noise_scale: 0.0,
            ..options([2.0, 0.0, 0.0])
        };
        let mut sim = Sim::new(&corridor(), opts).unwrap();
        let mut imu = Vec::new();
        let mut truth = Vec::new();
        for f in 0..30 {
            let out = sim.step(if f < 2 { 0.0 } else { 1.4 }, 0.3);
            imu.extend_from_slice(&out.imu);
            truth.extend_from_slice(&out.truth);
        }
        let n = imu.len() / 8;
        let pose_at = |k: usize| {
            let t = &truth[k * 8..k * 8 + 8];
            (
                Vec3::new(t[1], t[2], t[3]),
                Quat::from_xyzw(t[4], t[5], t[6], t[7]),
            )
        };
        let (mut p, mut q) = pose_at(0);
        let mut v = Vec3::ZERO;
        for k in 0..n - 1 {
            let s = &imu[k * 8..k * 8 + 8];
            let acc = Vec3::new(s[2], s[3], s[4]) * GRAVITY_M_S2;
            let gyro = Vec3::new(s[5], s[6], s[7]);
            let a = q * acc - Vec3::new(0.0, 0.0, GRAVITY_M_S2);
            // Central differences make this the exact discrete inverse (Störmer-Verlet).
            v += a * DT_S;
            p += v * DT_S;
            q = (q * Quat::from_scaled_axis(gyro * DT_S)).normalize();
        }
        let (p_true, q_true) = pose_at(n - 1);
        assert!((p - p_true).length() < 0.05, "{p} vs {p_true}");
        assert!(q.angle_between(q_true) < 0.01);
    }

    #[test]
    fn the_grid_finds_the_same_nearest_hit_as_brute_force() {
        // A field of random boxes and cylinders under a large floor, rays from random origins.
        let mut noise = Noise(7);
        let mut u = || (noise.next_u64() >> 11) as f64 / (1u64 << 53) as f64;
        let mut boxes = vec![BoxSpec {
            center: [0.0, 0.0, -0.05],
            size: [200.0, 200.0, 0.1],
            yaw_rad: 0.0,
        }];
        let mut cylinders = Vec::new();
        for _ in 0..150 {
            let (x, y) = (u() * 80.0 - 40.0, u() * 80.0 - 40.0);
            if u() < 0.6 {
                boxes.push(BoxSpec {
                    center: [x, y, u() * 3.0],
                    size: [0.2 + u() * 6.0, 0.2 + u() * 3.0, 0.2 + u() * 4.0],
                    yaw_rad: u() * 3.0,
                });
            } else {
                let z0 = u() * 2.0;
                cylinders.push(CylinderSpec {
                    center: [x, y],
                    radius_m: 0.1 + u() * 1.5,
                    z_m: [z0, z0 + 0.5 + u() * 4.0],
                });
            }
        }
        let scene = SceneSpec { boxes, cylinders };
        let sim = Sim::new(&scene, options([60.0, 60.0, 0.0])).unwrap();
        let mut checked = 0;
        for _ in 0..20_000 {
            let o = [u() * 120.0 - 60.0, u() * 120.0 - 60.0, u() * 4.0];
            let el = (u() - 0.3) * 1.4;
            let az = u() * TAU;
            let d = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
            let grid = sim.caster.nearest(o, d, 70.0).map(|(t, _, i)| (t, i));
            let brute = sim.caster.nearest_brute(o, d, 70.0);
            match (grid, brute) {
                (Some((tg, _)), Some((tb, _))) => assert!((tg - tb).abs() < 1e-9, "{tg} {tb}"),
                (None, None) => {}
                other => panic!("{other:?} from {o:?} along {d:?}"),
            }
            checked += grid.is_some() as usize;
        }
        assert!(checked > 5_000, "{checked}");
    }

    #[test]
    fn same_seed_same_data() {
        let run = || {
            let mut sim = Sim::new(&corridor(), options([2.0, 0.0, 0.0])).unwrap();
            let mut all = Vec::new();
            for _ in 0..5 {
                let out = sim.step(1.0, 0.1);
                all.extend_from_slice(&out.cloud);
                for v in &out.imu {
                    all.extend_from_slice(&v.to_le_bytes());
                }
            }
            all
        };
        assert_eq!(run(), run());
    }

    /// A yard with a box that drives past the start at 5 m/s, 4 m to its left.
    fn passing_van() -> (SceneSpec, MoversSpec) {
        let yard: SceneSpec =
            serde_json::from_str(r#"{"boxes":[{"center":[0,0,-0.05],"size":[80,80,0.1]}]}"#)
                .unwrap();
        let movers = serde_json::from_str(
            r#"{"shapes":{"van":{"half_length_m":1.0,"radius_m":1.0,"parts":[
                 {"type":"taper","z":[0.2,2.2],"x0":[-2,2],"y0":[-1,1],"x1":[-2,2],"y1":[-1,1]}]}},
               "movers":[{"shape":"van","path":[[-30,4],[30,4],[30,30],[-30,30]],
                          "start_m":24,"speed_m_s":5}]}"#,
        )
        .unwrap();
        (yard, movers)
    }

    #[test]
    fn a_mover_is_scanned_where_it_is_when_each_ray_leaves() {
        let (yard, spec) = passing_van();
        let mut sim = Sim::new(
            &yard,
            Options {
                range_noise_m: Some(0.0),
                ..options([0.0; 3])
            },
        )
        .unwrap();
        sim.set_movers(&spec).unwrap();
        assert_eq!(sim.output().movers.len(), 6);
        let mut from = sim.output().movers[0];
        let mut on_van = 0;
        let mut worst_still = 0.0_f64;
        for _ in 0..10 {
            let out = sim.step(0.0, 0.0).clone();
            let to = out.movers[0];
            assert!((to - from - 0.5).abs() < 0.03, "5 m/s: {}", to - from);
            for (k, p) in out.world_points.chunks_exact(3).enumerate() {
                let p = [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])];
                if p[2] < 0.1 {
                    continue;
                }
                let at = k * POINT_STEP + 18;
                let ns = f64::from_le_bytes(out.cloud[at..at + 8].try_into().unwrap());
                let f = (ns - out.stamp_ns as f64) * 1e-8;
                // How far outside the van it is, with the van at the ray's time and at the end.
                let off = |x: f64| {
                    let q = [(p[0] - x).abs() - 2.0, (p[1] - 4.0).abs() - 1.0];
                    q[0].max(q[1]).max(p[2] - 2.2).abs()
                };
                assert!(off(from + f * (to - from)) < 0.02, "{p:?} at {f}");
                worst_still = worst_still.max(off(to));
                on_van += 1;
            }
            from = to;
        }
        assert!(on_van > 3000, "{on_van} points on the van");
        assert!(worst_still > 0.3, "smeared over the frame: {worst_still}");
    }

    #[test]
    fn without_movers_nothing_changes_and_with_them_runs_repeat() {
        let run = |spec: Option<&MoversSpec>| {
            let mut sim = Sim::new(&corridor(), options([0.0; 3])).unwrap();
            if let Some(spec) = spec {
                sim.set_movers(spec).unwrap();
            }
            let mut all = Vec::new();
            for _ in 0..8 {
                let out = sim.step(1.0, 0.1);
                all.push((out.cloud.clone(), out.imu.clone(), out.movers.clone()));
            }
            all
        };
        let (_, mut spec) = passing_van();
        assert_eq!(run(None), run(Some(&MoversSpec::default())));
        spec.movers[0].path = vec![[8.0, 0.8], [14.0, 0.8]];
        spec.movers[0].start_m = 0.0;
        let with = run(Some(&spec));
        assert_eq!(with, run(Some(&spec)));
        assert_ne!(with[7].0, run(None)[7].0);
    }

    #[test]
    fn a_mover_stops_the_platform_which_can_back_away() {
        let (yard, mut spec) = passing_van();
        // It stands across the way.
        spec.movers[0].path = vec![[4.0, -10.0], [4.0, 10.0]];
        spec.movers[0].start_m = 10.0;
        spec.movers[0].speed_m_s = 0.0;
        let mut sim = Sim::new(&yard, options([0.0; 3])).unwrap();
        sim.set_movers(&spec).unwrap();
        for _ in 0..80 {
            sim.step(1.0, 0.0);
        }
        assert!(sim.output().collided);
        let x = sim.state()[0];
        // The van's near side is at x = 3.
        assert!((2.5..2.75).contains(&x), "{x}");
        for _ in 0..30 {
            sim.step(-1.0, 0.0);
        }
        assert!(!sim.output().collided && sim.state()[0] < x - 1.0);
    }

    #[test]
    fn walls_stop_the_platform() {
        let mut sim = Sim::new(&corridor(), options([27.0, 0.0, 0.0])).unwrap();
        let mut hit = false;
        for _ in 0..40 {
            hit |= sim.step(1.5, 0.0).collided;
        }
        assert!(hit);
        assert!(sim.state()[0] < 30.0 - 0.29);
    }
    /// The scene's boxes and cylinders as triangles (cylinders as `segments`-gons), all of
    /// material 0 except cylinders (material 1).
    fn triangulate(scene: &SceneSpec, segments: usize) -> MeshInput {
        let mut m = MeshInput::default();
        let quad = |m: &mut MeshInput, v: [[f64; 3]; 4], material: u16| {
            let base = (m.positions.len() / 3) as u32;
            for p in v {
                m.positions.extend(p.iter().map(|&c| c as f32));
            }
            m.indices
                .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
            m.materials.extend_from_slice(&[material, material]);
        };
        for b in &scene.boxes {
            let (c, s) = (b.yaw_rad.cos(), b.yaw_rad.sin());
            let h = [b.size[0] / 2.0, b.size[1] / 2.0, b.size[2] / 2.0];
            let corner = |i: usize| {
                let x = if i & 1 == 0 { -h[0] } else { h[0] };
                let y = if i & 2 == 0 { -h[1] } else { h[1] };
                let z = if i & 4 == 0 { -h[2] } else { h[2] };
                [
                    b.center[0] + c * x - s * y,
                    b.center[1] + s * x + c * y,
                    b.center[2] + z,
                ]
            };
            for face in [
                [0, 1, 3, 2],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 3, 7, 6],
                [0, 2, 6, 4],
                [1, 3, 7, 5],
            ] {
                quad(&mut m, face.map(corner), 0);
            }
        }
        for cyl in &scene.cylinders {
            let at = |k: usize, z: f64| {
                let a = TAU * k as f64 / segments as f64;
                [
                    cyl.center[0] + cyl.radius_m * a.cos(),
                    cyl.center[1] + cyl.radius_m * a.sin(),
                    z,
                ]
            };
            let (z0, z1) = (cyl.z_m[0], cyl.z_m[1]);
            for k in 0..segments {
                quad(
                    &mut m,
                    [at(k, z0), at(k + 1, z0), at(k + 1, z1), at(k, z1)],
                    1,
                );
                // The caps as fans of degenerate-free quads (centre, two rim points, centre).
                let centre0 = [cyl.center[0], cyl.center[1], z0];
                let centre1 = [cyl.center[0], cyl.center[1], z1];
                let base = (m.positions.len() / 3) as u32;
                for p in [
                    centre0,
                    at(k, z0),
                    at(k + 1, z0),
                    centre1,
                    at(k, z1),
                    at(k + 1, z1),
                ] {
                    m.positions.extend(p.iter().map(|&c| c as f32));
                }
                m.indices.extend_from_slice(&[
                    base,
                    base + 1,
                    base + 2,
                    base + 3,
                    base + 4,
                    base + 5,
                ]);
                m.materials.extend_from_slice(&[1, 1]);
            }
        }
        m
    }

    fn two_materials() -> Vec<MeshMaterial> {
        vec![
            MeshMaterial {
                name: "concrete".into(),
                reflectivity: 0.3,
                ..MeshMaterial::default()
            },
            MeshMaterial {
                name: "paint".into(),
                reflectivity: 0.9,
                ..MeshMaterial::default()
            },
        ]
    }

    #[test]
    fn a_triangulated_scene_casts_like_the_analytic_one() {
        let scene = corridor();
        let analytic = Sim::new(&scene, options([2.0, 0.0, 0.0])).unwrap();
        let mesh = triangulate(&scene, 96);
        let materials = two_materials();
        let meshed = Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&mesh, &materials)),
            options([2.0, 0.0, 0.0]),
        )
        .unwrap();
        let mut noise = Noise(3);
        let mut u = || (noise.next_u64() >> 11) as f64 / (1u64 << 53) as f64;
        let mut far = 0;
        let rays = 4000;
        for _ in 0..rays {
            let o = [1.0 + u() * 27.0, u() * 5.0 - 2.5, 0.2 + u() * 2.5];
            // Inside the pillar the analytic cylinder sees nothing and the mesh its inner side.
            if (o[0] - 10.0).hypot(o[1] - 2.0) < 0.35 {
                continue;
            }
            let (az, el) = (u() * TAU, (u() - 0.5) * 2.0);
            let d = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
            let a = analytic.raycast(o, d, 70.0);
            let b = meshed.raycast(o, d, 70.0);
            match (a, b) {
                (Some(a), Some(b)) => {
                    // Flat faces agree to f32 precision; the 96-gon pillar sits within 0.2 mm of
                    // the circle, and a grazing ray can slip past one or the other.
                    if (a - b).abs() > 1e-3 {
                        far += 1;
                    }
                }
                (None, None) => {}
                _ => far += 1,
            }
        }
        assert!(far * 1000 < rays * 3, "{far} of {rays} rays disagree");
    }

    #[test]
    fn a_mesh_blocks_the_platform_like_the_analytic_scene() {
        let scene = corridor();
        let analytic = Sim::new(&scene, options([2.0, 0.0, 0.0])).unwrap();
        let mesh = triangulate(&scene, 48);
        let meshed = Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&mesh, &two_materials())),
            options([2.0, 0.0, 0.0]),
        )
        .unwrap();
        // Agreement away from the obstacles' outlines: whole 0.1 m cells are occupied, so the
        // grid can grow an obstacle by up to a cell's diagonal.
        let mut wider = options([2.0, 0.0, 0.0]);
        wider.radius_m += mesh::OCCUPANCY_CELL_M * 2f64.sqrt();
        let wider = Sim::new(&scene, wider).unwrap();
        let mut noise = Noise(5);
        let mut u = || (noise.next_u64() >> 11) as f64 / (1u64 << 53) as f64;
        let mut checked = 0;
        for _ in 0..3000 {
            let (x, y) = (u() * 34.0 - 2.0, u() * 8.0 - 4.0);
            if wider.blocked(x, y, None) != analytic.blocked(x, y, None) {
                continue;
            }
            checked += 1;
            assert_eq!(
                meshed.blocked(x, y, None),
                analytic.blocked(x, y, None),
                "({x}, {y})"
            );
        }
        assert!(checked > 2000, "{checked}");
        // The floor is not an obstacle, nor is a beam overhead.
        let beam: SceneSpec = serde_json::from_str(
            r#"{"boxes": [{"center": [0, 0, -0.05], "size": [20, 20, 0.1]},
                          {"center": [5, 0, 2.5], "size": [0.3, 20, 0.3]}]}"#,
        )
        .unwrap();
        let sim = Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&triangulate(&beam, 8), &[])),
            options([0.0, 0.0, 0.0]),
        )
        .unwrap();
        assert!(!sim.blocked(5.0, 0.0, None));
        // A mesh wall stops the platform.
        let mut sim = Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&mesh, &two_materials())),
            options([27.0, 0.0, 0.0]),
        )
        .unwrap();
        let mut collided = false;
        for _ in 0..40 {
            collided |= sim.step(1.5, 0.0).collided;
        }
        assert!(collided);
        let x = sim.state()[0];
        assert!(x < 30.0 - 0.3 + 1e-9 && x > 29.0, "{x}");
    }

    #[test]
    fn mesh_materials_set_the_intensity_and_runs_repeat() {
        let scene = corridor();
        let mesh = triangulate(&scene, 48);
        let run = |materials: &[MeshMaterial]| {
            let mut sim = Sim::new_with_mesh(
                &SceneSpec::default(),
                Some((&mesh, materials)),
                options([5.0, 0.0, 0.0]),
            )
            .unwrap();
            sim.step(0.5, 0.1);
            sim.step(0.5, 0.1).clone()
        };
        let a = run(&two_materials());
        let b = run(&two_materials());
        assert_eq!(a.cloud, b.cloud);
        assert_eq!(a.imu, b.imu);
        assert!(!a.cloud.is_empty());
        let mean_intensity = |out: &FrameOut| {
            let v: Vec<f32> = out
                .cloud
                .chunks_exact(POINT_STEP)
                .map(|r| f32::from_le_bytes(r[12..16].try_into().unwrap()))
                .collect();
            v.iter().sum::<f32>() / v.len() as f32
        };
        let mut bright = two_materials();
        bright[0].reflectivity = 0.95;
        let c = run(&bright);
        assert!(
            mean_intensity(&c) > mean_intensity(&a) * 1.05,
            "{} vs {}",
            mean_intensity(&c),
            mean_intensity(&a)
        );
        // Bad meshes are refused.
        let mut bad = mesh.clone();
        bad.indices[0] = u32::MAX;
        assert!(Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&bad, &two_materials())),
            options([5.0, 0.0, 0.0])
        )
        .is_err());
        let mut bad = mesh.clone();
        bad.materials[0] = 7;
        assert!(Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&bad, &two_materials())),
            options([5.0, 0.0, 0.0])
        )
        .is_err());
    }

    /// A floor up to x = 5, a ramp rising `rise` m to x = 10, and a deck beyond, 6 m wide.
    fn ramp(rise: f64) -> MeshInput {
        let q = |x0: f64, z0: f64, x1: f64, z1: f64| {
            [[x0, -3.0, z0], [x1, -3.0, z1], [x1, 3.0, z1], [x0, 3.0, z0]]
        };
        let mut m = MeshInput::default();
        for v in [
            q(-5.0, 0.0, 5.0, 0.0),
            q(5.0, 0.0, 10.0, rise),
            q(10.0, rise, 30.0, rise),
        ] {
            let base = (m.positions.len() / 3) as u32;
            for p in v {
                m.positions.extend(p.iter().map(|&c| c as f32));
            }
            m.indices
                .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        }
        m
    }

    fn wheeled(start: [f64; 3]) -> Options {
        Options {
            start,
            sensor_height_m: 0.6,
            radius_m: 0.35,
            bob_m: 0.0,
            sway_rad: 0.0,
            nod_rad: 0.0,
            step_hz: 0.0,
            max_step_m: 0.05,
            tilt_with_floor: true,
            ..Options::default()
        }
    }

    /// x, z and pitch (radians, nose up negative) of the truth's samples while driving straight.
    fn drive_straight(sim: &mut Sim, seconds: f64, v: f64) -> Vec<[f64; 3]> {
        let mut out = Vec::new();
        for _ in 0..(seconds * 10.0) as usize {
            let frame = sim.step(v, 0.0);
            for s in frame.truth.chunks_exact(8) {
                out.push([s[1], s[3], 2.0 * s[5].atan2(s[7])]);
            }
        }
        out
    }

    #[test]
    fn a_wheeled_platform_climbs_a_ramp_tilted_with_it() {
        let rise = 5.0 * 10f64.to_radians().tan();
        let mesh = ramp(rise);
        let mut sim = Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&mesh, &[])),
            wheeled([0.0, 0.0, 0.0]),
        )
        .unwrap();
        let track = drive_straight(&mut sim, 20.0, 1.0);
        let end = track.last().unwrap();
        assert!(end[0] > 14.0, "{end:?}");
        assert!((end[1] - (rise + 0.6)).abs() < 1e-3, "{end:?}");
        assert!(end[2].abs() < 1e-3, "{end:?}");
        // On the ramp, a footprint's radius from either end: nose up by 10 degrees, and the
        // sensor at the ramp's height plus its own.
        let on_ramp: Vec<_> = track.iter().filter(|s| s[0] > 5.6 && s[0] < 9.4).collect();
        assert!(on_ramp.len() > 300);
        for s in on_ramp {
            assert!(
                (s[2] + 10f64.to_radians()).abs() < 0.2f64.to_radians(),
                "{s:?}"
            );
            let floor = (s[0] - 5.0) * 10f64.to_radians().tan();
            assert!((s[1] - 0.6 - floor).abs() < 0.03, "{s:?}");
        }
        // The IMU feels the pitch change at the foot of the ramp.
        let mut sim = Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&mesh, &[])),
            Options {
                imu_noise_scale: 0.0,
                ..wheeled([0.0, 0.0, 0.0])
            },
        )
        .unwrap();
        let mut peak: f64 = 0.0;
        for _ in 0..80 {
            let imu = sim.step(1.0, 0.0).imu.clone();
            for s in imu.chunks_exact(8) {
                peak = peak.max(s[6].abs());
            }
        }
        // 10 degrees over the footprint's 0.7 m at 1 m/s: about 0.25 rad/s.
        assert!(peak > 0.15 && peak < 0.4, "pitch rate peak {peak} rad/s");
    }

    #[test]
    fn a_slope_too_steep_or_a_step_too_high_stops_the_platform() {
        // 40 degrees: a wall.
        let mesh = ramp(5.0 * 40f64.to_radians().tan());
        let mut sim = Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&mesh, &[])),
            wheeled([0.0, 0.0, 0.0]),
        )
        .unwrap();
        let track = drive_straight(&mut sim, 10.0, 1.0);
        let end = track.last().unwrap();
        assert!(end[0] < 5.0 && end[0] > 4.5, "{end:?}");
        assert!(end[1].abs() - 0.6 < 1e-9 && end[2].abs() < 0.02, "{end:?}");
        // A 15 cm step: a person walks up it, a wheeled robot (5 cm steps) stops at it.
        let scene: SceneSpec = serde_json::from_str(
            r#"{"boxes": [{"center": [5, 0, -0.05], "size": [30, 10, 0.1]},
                          {"center": [12, 0, 0.075], "size": [8, 6, 0.15]}]}"#,
        )
        .unwrap();
        let mut walker = Sim::new(
            &scene,
            Options {
                start: [0.0, 0.0, 0.0],
                max_step_m: 0.2,
                ..Options::default()
            },
        )
        .unwrap();
        let track = drive_straight(&mut walker, 10.0, 1.2);
        let on_step = track.iter().find(|s| s[0] > 9.0).unwrap();
        assert!((on_step[1] - 1.2 - 0.15).abs() < 0.04, "{on_step:?}");
        assert!(
            on_step[2].abs() < 0.05,
            "a person keeps the sensor about level"
        );
        let mut robot = Sim::new(&scene, wheeled([0.0, 0.0, 0.0])).unwrap();
        let track = drive_straight(&mut robot, 10.0, 1.0);
        let end = track.last().unwrap();
        assert!((end[0] - (8.0 - 0.35)).abs() < 0.02, "{end:?}");
        assert!((end[1] - 0.6).abs() < 1e-9, "{end:?}");
    }

    #[test]
    fn a_ramp_leads_onto_the_slab_of_the_next_storey() {
        // A deck slab (a box) at the ramp's top, over a ground floor that goes on below it.
        let rise = 5.0 * 30f64.to_radians().tan() * 0.9;
        let mesh = ramp(rise);
        let scene = SceneSpec {
            boxes: vec![
                BoxSpec {
                    center: [10.0, 0.0, -0.05],
                    size: [60.0, 6.0, 0.1],
                    yaw_rad: 0.0,
                },
                BoxSpec {
                    center: [20.0, 0.0, rise - 0.15],
                    size: [20.0, 6.0, 0.3],
                    yaw_rad: 0.0,
                },
            ],
            cylinders: Vec::new(),
        };
        let mut robot =
            Sim::new_with_mesh(&scene, Some((&mesh, &[])), wheeled([0.0, 0.0, 0.0])).unwrap();
        // A route's height picks the storey; without one it is the lowest.
        for z in [Some(rise), Some(0.0), None] {
            assert!(!robot.blocked(20.0, 0.0, z), "{z:?}");
        }
        assert!(robot.blocked(20.0, 0.0, Some(1.0)), "no floor halfway up");
        for x in [5.0, 7.0, 9.7, 9.9, 10.0, 10.1] {
            let z = ((x - 5.0) / 5.0 * rise).clamp(0.0, rise);
            assert!(!robot.blocked(x, 0.0, Some(z)), "at x = {x}");
        }
        let track = drive_straight(&mut robot, 20.0, 1.0);
        let end = track.last().unwrap();
        assert!(end[0] > 15.0, "over the slab's edge: {end:?}");
        assert!((end[1] - rise - 0.6).abs() < 0.01, "{end:?}");
    }

    #[test]
    fn the_start_and_the_route_check_use_the_lowest_floor() {
        // On the deck, with nothing below it.
        let mesh = ramp(5.0 * 10f64.to_radians().tan());
        let robot = Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&mesh, &[])),
            wheeled([12.0, 0.0, 0.0]),
        )
        .unwrap();
        let rise = 5.0 * 10f64.to_radians().tan();
        assert!(
            (robot.state.floor - rise).abs() < 1e-6,
            "on the deck: nothing below it"
        );
        assert!(!robot.blocked(12.0, 0.0, None));
        assert!(robot.blocked(12.0, 5.0, None), "off the edge: no floor");
        // A low beam across the corridor blocks a person, not a robot passing under it.
        let beam: SceneSpec = serde_json::from_str(
            r#"{"boxes": [{"center": [0, 0, -0.05], "size": [20, 20, 0.1]},
                          {"center": [5, 0, 1.25], "size": [0.3, 20, 0.3]}]}"#,
        )
        .unwrap();
        let person = Sim::new(&beam, options([0.0, 0.0, 0.0])).unwrap();
        let robot = Sim::new(&beam, wheeled([0.0, 0.0, 0.0])).unwrap();
        assert!(person.blocked(5.0, 0.0, None));
        assert!(!robot.blocked(5.0, 0.0, None));
    }
}

#[cfg(test)]
mod bench {
    use super::*;

    #[test]
    #[ignore = "timing only: cargo test --release -- --ignored --nocapture"]
    fn time_a_frame() {
        let scene: SceneSpec = serde_json::from_str(
            r#"{"boxes": [
                {"center": [15, 0, -0.05], "size": [34, 10, 0.1]},
                {"center": [15, 0, 3.05], "size": [34, 10, 0.1]},
                {"center": [15, 3.1, 1.5], "size": [30, 0.2, 3]},
                {"center": [15, -3.1, 1.5], "size": [30, 0.2, 3]},
                {"center": [30.1, 0, 1.5], "size": [0.2, 6.4, 3]}]}"#,
        )
        .unwrap();
        let mut sim = Sim::new(
            &scene,
            Options {
                start: [2.0, 0.0, 0.0],
                ..Options::default()
            },
        )
        .unwrap();
        let t0 = std::time::Instant::now();
        for _ in 0..100 {
            sim.step(1.0, 0.1);
        }
        eprintln!("{:.2} ms/frame", t0.elapsed().as_secs_f64() * 10.0);
        let t0 = std::time::Instant::now();
        let mut hits = 0;
        for k in 0..2_000_000u64 {
            let az = k as f64 * 0.001;
            let el = (k % 59) as f64 * 0.01 - 0.12;
            let d = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
            hits += sim.caster.nearest([5.0, 0.5, 1.2], d, 70.0).is_some() as usize;
        }
        eprintln!(
            "{:.3} us/ray ({hits} hits)",
            t0.elapsed().as_secs_f64() / 2.0
        );
    }

    #[test]
    #[ignore = "timing only: cargo test --release -- --ignored --nocapture"]
    fn time_a_frame_in_a_mesh() {
        // About 200k triangles: a floor and ceiling of small tiles and 400 pillars of 64 sides.
        let mut m = MeshInput::default();
        let push = |m: &mut MeshInput, v: [[f64; 3]; 3]| {
            let base = (m.positions.len() / 3) as u32;
            for p in v {
                m.positions.extend(p.iter().map(|&c| c as f32));
            }
            m.indices.extend_from_slice(&[base, base + 1, base + 2]);
        };
        for z in [0.0, 4.0] {
            for i in 0..150 {
                for j in 0..150 {
                    let (x, y) = (i as f64 * 0.4 - 30.0, j as f64 * 0.4 - 30.0);
                    push(&mut m, [[x, y, z], [x + 0.4, y, z], [x + 0.4, y + 0.4, z]]);
                    push(&mut m, [[x, y, z], [x + 0.4, y + 0.4, z], [x, y + 0.4, z]]);
                }
            }
        }
        for i in 0..20 {
            for j in 0..20 {
                let c = [i as f64 * 3.0 - 28.5, j as f64 * 3.0 - 28.5];
                let at = |k: usize, z: f64| {
                    let a = TAU * k as f64 / 64.0;
                    [c[0] + 0.3 * a.cos(), c[1] + 0.3 * a.sin(), z]
                };
                for k in 0..64 {
                    push(&mut m, [at(k, 0.0), at(k + 1, 0.0), at(k + 1, 4.0)]);
                    push(&mut m, [at(k, 0.0), at(k + 1, 4.0), at(k, 4.0)]);
                }
            }
        }
        let t0 = std::time::Instant::now();
        let mut sim = Sim::new_with_mesh(
            &SceneSpec::default(),
            Some((&m, &[])),
            Options {
                start: [0.0, 0.0, 0.0],
                ..Options::default()
            },
        )
        .unwrap();
        eprintln!(
            "{} triangles, built in {:.0} ms",
            m.indices.len() / 3,
            t0.elapsed().as_secs_f64() * 1e3
        );
        let t0 = std::time::Instant::now();
        for _ in 0..50 {
            sim.step(1.0, 0.2);
        }
        eprintln!("{:.2} ms/frame", t0.elapsed().as_secs_f64() * 20.0);
    }
}
