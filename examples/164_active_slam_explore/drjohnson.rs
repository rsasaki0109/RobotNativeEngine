//! `--world drjohnson`: the Dr Johnson room of example 113, its walls and
//! furniture taken from the 3DGS capture, for camera-based active SLAM
//! (`docs/PLAN_ACTIVE_SLAM.md` P4).
//!
//! The capture's Gaussians, in the RNE world frame of its splat manifest,
//! give a floor plan on a 5 cm grid:
//!
//! - **obstacle**: a cell with at least [`WALL_MIN_GAUSSIANS`] opaque
//!   Gaussians between 0.15 and 1.2 m up (a wall, a table, a cabinet),
//!   grown by one cell to close the gaps a sparse capture leaves;
//! - **floor**: within 0.15 m of an opaque Gaussian on the floor plane, so
//!   the robot stays where the capture saw floor (beyond it the capture,
//!   and its renders, end);
//! - the free space is the floor that is not an obstacle and is connected to
//!   the start. The cells round it become wall boxes for the LiDAR and for
//!   collisions.
//!
//! Example 113 renders the camera in the same scene, so a run explored here
//! can be rendered and fed to visloc-rs.

use crate::worlds::{Footprint, Scene};
use rne_math::{Quat, Vec3};
use rne_nav::Pose2d;
use std::collections::VecDeque;
use std::fs;
use std::path::{Path, PathBuf};

const CELL_M: f64 = 0.05;
/// Opaque Gaussians a cell needs to count as an obstacle.
const WALL_MIN_GAUSSIANS: usize = 2;
const WALL_BAND_M: (f64, f64) = (0.15, 1.2);
const FLOOR_BAND_M: (f64, f64) = (-0.15, 0.1);
/// Floor cells are grown by this many cells (0.15 m).
const FLOOR_GROW_CELLS: isize = 3;
const MIN_OPACITY: f64 = 0.5;
const BOX_HEIGHT_M: f64 = 1.0;
/// Where example 113's robot starts.
const START: (f64, f64) = (-2.2, -4.0);

fn manifest_path() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/environments/voxel51_drjohnson_3dgs/voxel51_drjohnson.rne.splat.toml")
}

/// A `key = [a, b, ...]` array from the manifest.
fn manifest_array(text: &str, key: &str) -> Vec<f64> {
    let line = text
        .lines()
        .find(|l| l.trim_start().starts_with(key))
        .unwrap_or_else(|| panic!("{key} in the splat manifest"));
    let inside = &line[line.find('[').expect("[") + 1..line.find(']').expect("]")];
    inside
        .split(',')
        .map(|v| v.trim().parse().expect("a number"))
        .collect()
}

/// Opaque Gaussian centres in the RNE world frame.
fn gaussians() -> Vec<Vec3> {
    let manifest = manifest_path();
    let text = fs::read_to_string(&manifest).expect("read the Dr Johnson splat manifest");
    let translation = manifest_array(&text, "translation_m");
    let q = manifest_array(&text, "rotation_xyzw");
    let rotation = Quat::from_xyzw(q[0], q[1], q[2], q[3]);
    let ply_name = text
        .lines()
        .find(|l| l.trim_start().starts_with("ply_path"))
        .and_then(|l| l.split('"').nth(1))
        .expect("ply_path");
    let bytes = fs::read(manifest.with_file_name(ply_name)).expect("read the Dr Johnson PLY");
    let header_end = bytes
        .windows(11)
        .position(|w| w == b"end_header\n")
        .expect("PLY header")
        + 11;
    let header = std::str::from_utf8(&bytes[..header_end]).expect("PLY header text");
    let count: usize = header
        .lines()
        .find_map(|l| l.strip_prefix("element vertex "))
        .and_then(|n| n.trim().parse().ok())
        .expect("vertex count");
    let properties: Vec<&str> = header
        .lines()
        .filter_map(|l| l.strip_prefix("property float "))
        .collect();
    let index = |name: &str| {
        properties
            .iter()
            .position(|p| *p == name)
            .unwrap_or_else(|| panic!("PLY property {name}"))
    };
    let (ix, iy, iz, io) = (index("x"), index("y"), index("z"), index("opacity"));
    let stride = properties.len() * 4;
    let float = |vertex: usize, property: usize| {
        let at = header_end + vertex * stride + property * 4;
        f64::from(f32::from_le_bytes(
            bytes[at..at + 4].try_into().expect("4 bytes"),
        ))
    };
    let translation = Vec3::new(translation[0], translation[1], translation[2]);
    (0..count)
        .filter(|&v| 1.0 / (1.0 + (-float(v, io)).exp()) > MIN_OPACITY)
        .map(|v| rotation * Vec3::new(float(v, ix), float(v, iy), float(v, iz)) + translation)
        .collect()
}

/// The room as a scene: wall boxes round the free floor.
pub(crate) fn scene() -> Scene {
    scene_from_points(
        "drjohnson",
        &gaussians(),
        (-7.0, 4.0, -9.0, 3.0),
        START,
        WALL_MIN_GAUSSIANS,
    )
}

/// A scene from points sampled on a captured or modelled interior (RNE
/// world, y up), over `bounds` `(x0, x1, z0, z1)`: a cell is an obstacle with
/// `wall_min` points 0.15-1.2 m up, floor with any point on the floor plane,
/// and free if floor, not an obstacle and connected to `start`.
pub(crate) fn scene_from_points(
    name: &str,
    points: &[Vec3],
    bounds: (f64, f64, f64, f64),
    start_xz: (f64, f64),
    wall_min: usize,
) -> Scene {
    let (x0, x1, z0, z1) = bounds;
    let width = ((x1 - x0) / CELL_M) as isize;
    let height = ((z1 - z0) / CELL_M) as isize;
    let cell = |x: f64, z: f64| {
        let (cx, cz) = (((x - x0) / CELL_M) as isize, ((z - z0) / CELL_M) as isize);
        (cx >= 0 && cz >= 0 && cx < width && cz < height).then_some((cx, cz))
    };
    let at = |cx: isize, cz: isize| (cz * width + cx) as usize;
    let n = (width * height) as usize;
    let mut wall_count = vec![0_usize; n];
    let mut floor_seen = vec![false; n];
    for p in points {
        if let Some((cx, cz)) = cell(p.x, p.z) {
            if p.y > WALL_BAND_M.0 && p.y < WALL_BAND_M.1 {
                wall_count[at(cx, cz)] += 1;
            } else if p.y > FLOOR_BAND_M.0 && p.y < FLOOR_BAND_M.1 {
                floor_seen[at(cx, cz)] = true;
            }
        }
    }
    let grow = |mask: &[bool], r: isize| {
        let mut out = vec![false; n];
        for cz in 0..height {
            for cx in 0..width {
                if !mask[at(cx, cz)] {
                    continue;
                }
                for dz in -r..=r {
                    for dx in -r..=r {
                        let (nx, nz) = (cx + dx, cz + dz);
                        if dx * dx + dz * dz <= r * r
                            && nx >= 0
                            && nz >= 0
                            && nx < width
                            && nz < height
                        {
                            out[at(nx, nz)] = true;
                        }
                    }
                }
            }
        }
        out
    };
    let wall = grow(
        &wall_count
            .iter()
            .map(|&c| c >= wall_min)
            .collect::<Vec<_>>(),
        1,
    );
    let floor = grow(&floor_seen, FLOOR_GROW_CELLS);
    // Free floor connected to the start.
    let mut free = vec![false; n];
    let start = cell(start_xz.0, start_xz.1).expect("start inside the grid");
    let mut queue = VecDeque::from([start]);
    free[at(start.0, start.1)] = true;
    while let Some((cx, cz)) = queue.pop_front() {
        for (dx, dz) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            let (nx, nz) = (cx + dx, cz + dz);
            if nx >= 0 && nz >= 0 && nx < width && nz < height {
                let i = at(nx, nz);
                if !free[i] && floor[i] && !wall[i] {
                    free[i] = true;
                    queue.push_back((nx, nz));
                }
            }
        }
    }
    // Boundary cells (not free, next to free), merged along rows into boxes.
    let boundary = |cx: isize, cz: isize| {
        !free[at(cx, cz)]
            && [
                (1, 0),
                (-1, 0),
                (0, 1),
                (0, -1),
                (1, 1),
                (-1, -1),
                (1, -1),
                (-1, 1),
            ]
            .iter()
            .any(|(dx, dz)| {
                let (nx, nz) = (cx + dx, cz + dz);
                nx >= 0 && nz >= 0 && nx < width && nz < height && free[at(nx, nz)]
            })
    };
    let mut footprints = Vec::new();
    let (mut min_x, mut max_x, mut min_z, mut max_z) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for cz in 0..height {
        let mut cx = 0;
        while cx < width {
            if free[at(cx, cz)] {
                let (x, z) = (
                    x0 + (cx as f64 + 0.5) * CELL_M,
                    z0 + (cz as f64 + 0.5) * CELL_M,
                );
                (min_x, max_x, min_z, max_z) =
                    (min_x.min(x), max_x.max(x), min_z.min(z), max_z.max(z));
            }
            if !boundary(cx, cz) {
                cx += 1;
                continue;
            }
            let run_start = cx;
            while cx < width && boundary(cx, cz) {
                cx += 1;
            }
            let (a, b) = (x0 + run_start as f64 * CELL_M, x0 + cx as f64 * CELL_M);
            let z = z0 + (cz as f64 + 0.5) * CELL_M;
            footprints.push(Footprint {
                x: 0.5 * (a + b),
                z,
                half_x: 0.5 * (b - a),
                half_z: 0.5 * CELL_M,
                height: BOX_HEIGHT_M,
            });
        }
    }
    Scene {
        name: name.to_string(),
        footprints,
        interior: (min_x, max_x, min_z, max_z),
        starts: vec![Pose2d::new(start_xz.0, start_xz.1, 0.0)],
        checkpoints: Vec::new(),
    }
}
