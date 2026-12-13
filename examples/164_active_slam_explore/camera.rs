//! A forward camera that loses track in front of bare walls, for P4
//! (`docs/PLAN_ACTIVE_SLAM.md`): `--bare F` makes a fraction `F` of the world's
//! 4 m tiles bare, so walls there show a camera nothing to track, and
//! `--camera-aware` lets the explorer route around them.
//!
//! This stands in for a visual localizer. The camera tracks when enough of
//! its rays end on textured walls within its range; that is the truth the
//! runs are scored on. The robot does not know the texture beforehand: its
//! [`TextureBelief`] records what the camera has seen, and [`BeliefModel`]
//! scores a candidate pose by casting the same rays through the SLAM map
//! and looking up the walls they reach (an unseen wall counts as textured
//! with probability [`UNSEEN_PRIOR`]). A visloc-rs localizer's covariance
//! would replace the belief as another `rne_explore::Localizability`.

use crate::worlds::Scene;
use rne_explore::Localizability;
use rne_math::Vec3;
use rne_nav::{GridCoord, OccupancyGrid, Pose2d};
use rne_world::WorldRandom;

/// Camera field of view, range and rays.
pub(crate) const FOV_RAD: f64 = std::f64::consts::FRAC_PI_2;
pub(crate) const RANGE_M: f64 = 4.0;
const RAYS: usize = 31;
/// The camera tracks when at least this many rays end on texture.
pub(crate) const TRACK_MIN_RAYS: usize = 8;
/// Side of the tiles that are bare or textured.
const TILE_M: f64 = 4.0;
/// Chance an unseen wall is textured, for the belief.
pub(crate) const UNSEEN_PRIOR: f64 = 0.5;

/// Which tiles of the world are bare.
#[derive(Clone, Debug)]
pub(crate) struct Texture {
    x0: f64,
    z0: f64,
    columns: usize,
    bare: Vec<bool>,
}

impl Texture {
    /// Tiles over the scene's interior (plus a wall's width), each bare with
    /// probability `fraction`, from `seed`.
    pub(crate) fn generate(scene: &Scene, fraction: f64, seed: u64) -> Self {
        let (min_x, max_x, min_z, max_z) = scene.interior;
        let (x0, z0) = (min_x - 1.0, min_z - 1.0);
        let columns = ((max_x + 1.0 - x0) / TILE_M).ceil() as usize;
        let rows = ((max_z + 1.0 - z0) / TILE_M).ceil() as usize;
        let mut rng = WorldRandom::new(seed ^ 0xba2e_0f00_u64);
        let bare = (0..columns * rows)
            .map(|_| rng.uniform_f64(0.0, 1.0) < fraction)
            .collect();
        Self {
            x0,
            z0,
            columns,
            bare,
        }
    }

    /// Whether a wall point at world `(x, z)` shows texture.
    fn textured(&self, x: f64, z: f64) -> bool {
        let column = ((x - self.x0) / TILE_M).floor();
        let row = ((z - self.z0) / TILE_M).floor();
        if column < 0.0 || row < 0.0 || column as usize >= self.columns {
            return true;
        }
        let index = row as usize * self.columns + column as usize;
        !self.bare.get(index).copied().unwrap_or(false)
    }
}

/// The camera's rays from a world pose: `(x, z)` of each hit within range and
/// whether it is textured.
pub(crate) fn rays(scene: &Scene, texture: &Texture, pose: Pose2d) -> Vec<(f64, f64, bool)> {
    (0..RAYS)
        .filter_map(|i| {
            let angle = pose.yaw_rad - 0.5 * FOV_RAD + FOV_RAD * i as f64 / (RAYS - 1) as f64;
            let (dx, dz) = (angle.cos(), angle.sin());
            let t = scene
                .footprints
                .iter()
                .filter_map(|f| ray_box(pose.x_m, pose.y_m, dx, dz, f))
                .fold(f64::INFINITY, f64::min);
            (t <= RANGE_M).then(|| {
                let (x, z) = (pose.x_m + t * dx, pose.y_m + t * dz);
                (x, z, texture.textured(x, z))
            })
        })
        .collect()
}

/// Whether the camera at a world pose tracks.
pub(crate) fn tracks(hits: &[(f64, f64, bool)]) -> bool {
    hits.iter().filter(|h| h.2).count() >= TRACK_MIN_RAYS
}

/// Distance along a ray to an axis-aligned footprint (slab test), if hit.
fn ray_box(x: f64, z: f64, dx: f64, dz: f64, f: &crate::worlds::Footprint) -> Option<f64> {
    let slab = |origin: f64, direction: f64, centre: f64, half: f64| {
        if direction.abs() < 1.0e-12 {
            if (origin - centre).abs() <= half {
                (f64::NEG_INFINITY, f64::INFINITY)
            } else {
                (f64::INFINITY, f64::NEG_INFINITY)
            }
        } else {
            let a = (centre - half - origin) / direction;
            let b = (centre + half - origin) / direction;
            (a.min(b), a.max(b))
        }
    };
    let (x_in, x_out) = slab(x, dx, f.x, f.half_x);
    let (z_in, z_out) = slab(z, dz, f.z, f.half_z);
    let (t_in, t_out) = (x_in.max(z_in), x_out.min(z_out));
    (t_in <= t_out && t_out > 0.0).then_some(t_in.max(0.0))
}

/// What the camera has seen of each map cell: unseen, bare or textured.
#[derive(Clone, Debug)]
pub(crate) struct TextureBelief {
    width: usize,
    cells: Vec<Option<bool>>,
}

impl TextureBelief {
    pub(crate) fn new(grid: &OccupancyGrid) -> Self {
        Self {
            width: grid.width(),
            cells: vec![None; grid.width() * grid.height()],
        }
    }

    /// Records the camera's hits (world frame) on the map grid, moved into
    /// the map frame by the start pose. The truth is used to place them; at
    /// the SLAM error here (centimetres) that is the cell the estimate would
    /// give.
    pub(crate) fn observe(
        &mut self,
        grid: &OccupancyGrid,
        start: Pose2d,
        hits: &[(f64, f64, bool)],
    ) {
        let to_map = start.inverse();
        for &(x, z, textured) in hits {
            let p = to_map.transform_point(Vec3::new(x, z, 0.0));
            // Just inside the wall, where the map marks it occupied.
            if let Some(cell) = grid.world_to_grid(p) {
                if let Some(slot) = self.index(cell).and_then(|i| self.cells.get_mut(i)) {
                    *slot = Some(textured);
                }
            }
        }
    }

    fn index(&self, cell: GridCoord) -> Option<usize> {
        (cell.x >= 0 && cell.y >= 0).then(|| cell.y as usize * self.width + cell.x as usize)
    }

    /// Texture seen at or next to `cell`: the wall cell the map has and the
    /// one the camera hit can differ by a cell.
    fn seen_near(&self, cell: GridCoord) -> Option<bool> {
        let mut seen = None;
        for dy in -1..=1 {
            for dx in -1..=1 {
                let c = GridCoord {
                    x: cell.x + dx,
                    y: cell.y + dy,
                };
                match self
                    .index(c)
                    .and_then(|i| self.cells.get(i).copied().flatten())
                {
                    Some(true) => return Some(true),
                    Some(false) => seen = Some(false),
                    None => {}
                }
            }
        }
        seen
    }
}

/// The explorer's view of the camera: the belief over the current SLAM map.
pub(crate) struct BeliefModel<'a> {
    pub(crate) grid: &'a OccupancyGrid,
    pub(crate) belief: &'a TextureBelief,
}

impl Localizability for BeliefModel<'_> {
    /// Expected textured rays over the number needed to track: 1 or more
    /// when the camera would track.
    fn at(&self, pose: Pose2d) -> f64 {
        let step = self.grid.resolution_m();
        let mut expected = 0.0;
        for i in 0..RAYS {
            let angle = pose.yaw_rad - 0.5 * FOV_RAD + FOV_RAD * i as f64 / (RAYS - 1) as f64;
            let (dx, dy) = (angle.cos(), angle.sin());
            let mut t = step;
            while t <= RANGE_M {
                let p = Vec3::new(pose.x_m + t * dx, pose.y_m + t * dy, 0.0);
                let Some(cell) = self.grid.world_to_grid(p) else {
                    break;
                };
                if self.grid.is_occupied(cell) {
                    expected += match self.belief.seen_near(cell) {
                        Some(true) => 1.0,
                        Some(false) => 0.0,
                        None => UNSEEN_PRIOR,
                    };
                    break;
                }
                if !self.grid.is_known(cell) {
                    // Space not mapped yet: what lies behind is unknown.
                    expected += UNSEEN_PRIOR;
                    break;
                }
                t += step;
            }
        }
        expected / TRACK_MIN_RAYS as f64
    }
}

/// The camera over a run: the true texture, what the robot has seen of it,
/// and how often it lost track.
pub(crate) struct Tracker {
    texture: Texture,
    belief: TextureBelief,
    losses: usize,
    lost_steps: usize,
    was_tracking: bool,
}

impl Tracker {
    /// `fraction` of the scene's tiles bare, the seed taken from its name.
    pub(crate) fn new(scene: &Scene, fraction: f64, grid: &OccupancyGrid) -> Self {
        let seed = scene.name.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |h, b| {
            (h ^ u64::from(b)).wrapping_mul(0x1b3)
        });
        Self {
            texture: Texture::generate(scene, fraction, seed),
            belief: TextureBelief::new(grid),
            losses: 0,
            lost_steps: 0,
            was_tracking: true,
        }
    }

    /// One step at the true pose; on keyframes the belief learns what the
    /// camera saw.
    pub(crate) fn sense(
        &mut self,
        scene: &Scene,
        truth: Pose2d,
        keyframe: bool,
        grid: &OccupancyGrid,
        start: Pose2d,
    ) {
        let hits = rays(scene, &self.texture, truth);
        let tracking = tracks(&hits);
        if !tracking {
            self.lost_steps += 1;
            self.losses += usize::from(self.was_tracking);
        }
        self.was_tracking = tracking;
        if keyframe {
            self.belief.observe(grid, start, &hits);
        }
    }

    /// The explorer's model over the current map.
    pub(crate) fn model<'a>(&'a self, grid: &'a OccupancyGrid) -> BeliefModel<'a> {
        BeliefModel {
            grid,
            belief: &self.belief,
        }
    }

    /// Times track was lost, and the time spent lost.
    pub(crate) fn result(&self, dt: f64) -> (usize, f64) {
        (self.losses, self.lost_steps as f64 * dt)
    }
}

/// What the camera has seen (`--camera-map`): the LiDAR's returns within
/// the camera's field of view, integrated at the SLAM pose, so space counts
/// as explored only once the camera has looked at it. The explorer then
/// chooses frontiers of this map, which sends the robot to face every part
/// of the room: what a visual SLAM needs to map it.
pub(crate) struct CameraMap {
    pub(crate) grid: OccupancyGrid,
    /// The heading the robot is turning to after reaching a goal.
    look_yaw: Option<f64>,
    /// With a depth camera: cells an obstacle was ever seen in.
    solid: Vec<bool>,
}

impl CameraMap {
    pub(crate) fn new(like: &OccupancyGrid) -> Self {
        Self {
            grid: OccupancyGrid::new(
                like.width(),
                like.height(),
                like.resolution_m(),
                like.origin(),
            )
            .expect("camera map grid"),
            look_yaw: None,
            solid: Vec::new(),
        }
    }

    /// At a reached goal: turn to the heading, of eight, from which the
    /// camera would see the most unknown area.
    pub(crate) fn look_around(&mut self, at: Pose2d) {
        let sensor = rne_explore::SensorModel::camera(RANGE_M, FOV_RAD);
        self.look_yaw = (0..8)
            .map(|k| {
                let yaw = std::f64::consts::TAU * f64::from(k) / 8.0;
                let pose = Pose2d::new(at.x_m, at.y_m, yaw);
                (
                    yaw,
                    rne_explore::information_gain(&self.grid, pose, &sensor),
                )
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(yaw, _)| yaw);
    }

    /// Turns in place to `yaw` next.
    pub(crate) fn look_to(&mut self, yaw: f64) {
        self.look_yaw = Some(yaw);
    }

    /// While turning to look: the in-place turn command, or `None` once
    /// done (or not looking).
    pub(crate) fn look_command(&mut self, estimate: Pose2d) -> Option<(f64, f64)> {
        let target = self.look_yaw?;
        let error = (target - estimate.yaw_rad + std::f64::consts::PI)
            .rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        if error.abs() < 0.1 {
            self.look_yaw = None;
            return None;
        }
        Some((0.0, (2.0 * error).clamp(-1.0, 1.0)))
    }

    /// Integrates the beams of `scan` within the camera's field of view,
    /// with the sensor at `pose` (the base, the LiDAR at its centre).
    pub(crate) fn observe(
        &mut self,
        scan: &rne_nav::LaserScan2d,
        pose: Pose2d,
        config: &rne_nav::ScanIntegrationConfig,
    ) {
        let mut seen = scan.clone();
        for (i, range) in seen.ranges_m.iter_mut().enumerate() {
            let angle = scan.angle_min_rad + scan.angle_increment_rad * i as f64;
            let off = (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
                - std::f64::consts::PI;
            if off.abs() > 0.5 * FOV_RAD {
                *range = f64::NAN;
            }
        }
        rne_nav::integrate_scan(&mut self.grid, &seen, pose, config).expect("camera map update");
    }
}

impl CameraMap {
    /// Integrates a depth image (`visual.rs`) with the base at `pose`.
    /// Obstacle cells are remembered and never cleared again.
    pub(crate) fn observe_depth(&mut self, view: &crate::visual::DepthView, pose: Pose2d) {
        use rne_nav::grid::{DEFAULT_FREE_LOG_ODDS, DEFAULT_OCCUPIED_LOG_ODDS};
        let (c, s) = (pose.yaw_rad.cos(), pose.yaw_rad.sin());
        // Base frame (forward, right) to the map: right is +y at yaw 0.
        let world =
            |(x, z): (f64, f64)| Vec3::new(pose.x_m + x * c - z * s, pose.y_m + x * s + z * c, 0.0);
        let width = self.grid.width();
        if self.solid.len() != width * self.grid.height() {
            self.solid = vec![false; width * self.grid.height()];
        }
        let index = |cell: GridCoord| cell.y as usize * width + cell.x as usize;
        for &point in &view.obstacles {
            if let Some(cell) = self.grid.world_to_grid(world(point)) {
                self.solid[index(cell)] = true;
            }
        }
        let origin = Vec3::new(pose.x_m, pose.y_m, 0.0);
        for beam in &view.beams {
            let angle = pose.yaw_rad + beam.angle_rad;
            let end = Vec3::new(
                pose.x_m + beam.range_m * angle.cos(),
                pose.y_m + beam.range_m * angle.sin(),
                0.0,
            );
            let cells = self.grid.raycast(origin, end);
            let free = if beam.hit {
                cells.len().saturating_sub(1)
            } else {
                cells.len()
            };
            for cell in &cells[..free] {
                if !self.solid[index(*cell)] {
                    self.grid.apply_free(*cell, DEFAULT_FREE_LOG_ODDS);
                }
            }
        }
        for &point in &view.floor {
            if let Some(cell) = self.grid.world_to_grid(world(point)) {
                if !self.solid[index(cell)] {
                    self.grid.apply_free(cell, DEFAULT_FREE_LOG_ODDS);
                }
            }
        }
        for &point in &view.obstacles {
            if let Some(cell) = self.grid.world_to_grid(world(point)) {
                self.grid.apply_occupied(cell, DEFAULT_OCCUPIED_LOG_ODDS);
            }
        }
    }
}

/// The truth trajectory as a waypoint route for example 113
/// (`--route-out FILE`): a waypoint every 0.3 m, and a heading waypoint
/// where the robot turned in place by 0.5 rad or more, so 113 can drive the
/// same run with its camera and IMU and export it for visloc-rs. 113's
/// heading turns the other way round (`yaw` about +y), so it is negated.
pub(crate) struct RouteLog {
    points: Vec<(f64, f64, Option<f64>)>,
    last: Pose2d,
}

impl RouteLog {
    pub(crate) fn new(start: Pose2d) -> Self {
        Self {
            points: vec![(start.x_m, start.y_m, None)],
            last: start,
        }
    }

    pub(crate) fn record(&mut self, truth: Pose2d) {
        let moved = (truth.x_m - self.last.x_m).hypot(truth.y_m - self.last.y_m);
        let turned = (truth.yaw_rad - self.last.yaw_rad + std::f64::consts::PI)
            .rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        if moved >= 0.3 {
            self.points.push((truth.x_m, truth.y_m, None));
            self.last = truth;
        } else if moved < 0.1 && turned.abs() >= 0.5 {
            self.points
                .push((truth.x_m, truth.y_m, Some(-truth.yaw_rad)));
            self.last = truth;
        }
    }

    /// `x,z;x,z,yaw;...` for `RNE_WAYPOINTS`.
    pub(crate) fn write(&self, path: &std::path::Path) {
        let text: Vec<String> = self
            .points
            .iter()
            .map(|(x, z, yaw)| match yaw {
                Some(yaw) => format!("{x:.3},{z:.3},{yaw:.4}"),
                None => format!("{x:.3},{z:.3}"),
            })
            .collect();
        std::fs::write(path, text.join(";")).expect("write the route");
    }
}

/// Run state for a figure (`--dump DIR`, with `--camera-map`): every other
/// step, the camera map (`grid_N.bin`, one byte a cell: 0 unknown, 1 free,
/// 2 occupied), its frontiers, the goal and path (map frame), the true pose
/// (world), coverage and whether the robot is turning to look, as one JSON
/// line of `steps.jsonl`. `meta.json` holds the grid's shape and the start.
pub(crate) struct Dumper {
    dir: std::path::PathBuf,
    lines: String,
    count: usize,
}

impl Dumper {
    pub(crate) fn new(dir: &str, grid: &OccupancyGrid, start: Pose2d) -> Self {
        let dir = std::path::PathBuf::from(dir);
        std::fs::create_dir_all(&dir).expect("dump directory");
        let origin = grid.origin();
        std::fs::write(
            dir.join("meta.json"),
            format!(
                "{{\"width\":{},\"height\":{},\"resolution\":{},\"origin\":[{},{},{}],\"start\":[{},{},{}]}}",
                grid.width(),
                grid.height(),
                grid.resolution_m(),
                origin.x_m,
                origin.y_m,
                origin.yaw_rad,
                start.x_m,
                start.y_m,
                start.yaw_rad
            ),
        )
        .expect("write meta.json");
        Self {
            dir,
            lines: String::new(),
            count: 0,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn record(
        &mut self,
        time_s: f64,
        grid: &OccupancyGrid,
        truth: Pose2d,
        goal: Option<Pose2d>,
        path: Option<&rne_nav::Path2d>,
        coverage: f64,
        looking: bool,
    ) {
        let cells: Vec<u8> = (0..grid.height())
            .flat_map(|y| (0..grid.width()).map(move |x| (x, y)))
            .map(|(x, y)| {
                let c = GridCoord {
                    x: x as isize,
                    y: y as isize,
                };
                if grid.is_occupied(c) {
                    2
                } else if grid.is_known(c) {
                    1
                } else {
                    0
                }
            })
            .collect();
        std::fs::write(self.dir.join(format!("grid_{}.bin", self.count)), cells).expect("grid");
        let frontiers: Vec<String> = rne_explore::extract_frontiers(
            grid,
            &rne_explore::FrontierConfig {
                min_cluster_cells: 8,
            },
        )
        .iter()
        .flat_map(|f| f.cells.iter().map(|c| format!("[{},{}]", c.x, c.y)))
        .collect();
        let path: Vec<String> = path
            .map(|p| {
                p.waypoints()
                    .iter()
                    .map(|w| format!("[{:.3},{:.3}]", w.x_m, w.y_m))
                    .collect()
            })
            .unwrap_or_default();
        let goal = goal.map_or("null".to_string(), |g| {
            format!("[{:.3},{:.3}]", g.x_m, g.y_m)
        });
        self.lines.push_str(&format!(
            "{{\"t\":{time_s:.2},\"grid\":{},\"truth\":[{:.3},{:.3},{:.4}],\"goal\":{goal},\"path\":[{}],\"frontiers\":[{}],\"coverage\":{coverage:.4},\"looking\":{looking}}}\n",
            self.count,
            truth.x_m,
            truth.y_m,
            truth.yaw_rad,
            path.join(","),
            frontiers.join(",")
        ));
        self.count += 1;
    }

    pub(crate) fn finish(&self) {
        std::fs::write(self.dir.join("steps.jsonl"), &self.lines).expect("write steps.jsonl");
    }
}
