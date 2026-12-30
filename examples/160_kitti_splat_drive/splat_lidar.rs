//! A spinning LiDAR in a 3D Gaussian Splatting street (example 165).
//!
//! At each pose of a trajectory, four 90-degree pinhole depth faces around the sensor are
//! rendered from the splat by visloc-rs `gsplat_render_server --depth` and swept into a
//! Velodyne HDL-64E-like scan ([`kitti_splat_drive::spin_lidar`]: beams, range model, noise).
//!
//! ```text
//! --render-server BIN   visloc-rs gsplat_render_server
//! --ply PLY             the splat (its own z-up SLAM frame, metres)
//! --poses TUM           sensor poses in the splat's frame: `t x y z qx qy qz qw` per line,
//!                       the sensor's x forward, y left, z up (e.g. the KITTI Velodyne's)
//! --out DIR             one `NNNNNN.bin` per pose (KITTI format: f32 x y z intensity, the
//!                       intensity 0) and `times.txt`
//! [--face-size 512] [--noise-m 0.0] [--seed 0] [--azimuth-steps 1800]
//! [--ground GRD]        the road from a ground height field in the splat's frame
//!                       (`ground_field.py`, from LiDAR scans or a LiDAR SLAM map)
//! [--ground-snap 0.3]   with `--ground`: a splat return less than this many metres above the
//!                       ground is taken as the road
//! [--planar-depth]      each pixel's depth where its ray passes densest through the splat
//!                       (the server's `--planar-depth`) instead of the splat's centre depth
//! ```

use kitti_splat_drive::spin_lidar::{
    face_from_sensor, DepthFace, GroundHeightField, SpinningLidar,
};
use std::fs::{self, File};
use std::io::{BufWriter, Read, Write};
use std::path::PathBuf;
use std::process::{Command, Stdio};

fn main() {
    let server = arg("--render-server").expect("--render-server BIN");
    let ply = arg("--ply").expect("--ply PLY");
    let poses = fs::read_to_string(arg("--poses").expect("--poses TUM")).expect("poses file");
    let out = PathBuf::from(arg("--out").unwrap_or_else(|| "splat_lidar".into()));
    let size: usize = arg("--face-size").map_or(512, |v| v.parse().unwrap());
    let mut lidar = SpinningLidar::hdl64e();
    lidar.range_noise_std_m = arg("--noise-m").map_or(0.0, |v| v.parse().unwrap());
    if let Some(steps) = arg("--azimuth-steps") {
        lidar.azimuth_steps = steps.parse().unwrap();
    }
    lidar.ground_snap_m = arg("--ground-snap").map_or(lidar.ground_snap_m, |v| v.parse().unwrap());
    let seed: u64 = arg("--seed").map_or(0, |v| v.parse().unwrap());
    let planar_depth = std::env::args().any(|a| a == "--planar-depth");
    let ground = arg("--ground").map(|path| {
        GroundHeightField::read(&fs::read(&path).expect("ground file")).expect("ground file")
    });
    fs::create_dir_all(&out).expect("output directory");

    let half = size as f64 / 2.0;
    let camera = format!("PINHOLE {size} {size} {half} {half} {half} {half}");
    let mut command = Command::new(&server);
    command.args(["--ply", &ply, "--camera", &camera, "--depth"]);
    if planar_depth {
        command.arg("--planar-depth");
    }
    let mut child = command
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("start gsplat_render_server");
    let mut stdin = child.stdin.take().unwrap();
    let mut stdout = child.stdout.take().unwrap();
    let mut times = BufWriter::new(File::create(out.join("times.txt")).expect("times.txt"));

    let mut index = 0usize;
    for line in poses.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let v: Vec<f64> = line
            .split_whitespace()
            .map(|s| s.parse().expect("pose number"))
            .collect();
        assert!(
            v.len() == 8,
            "pose line wants `t x y z qx qy qz qw`: {line}"
        );
        let r_ws = rotation([v[4], v[5], v[6], v[7]]);
        let centre = [v[1], v[2], v[3]];
        let mut depths = Vec::with_capacity(4);
        for k in 0..4 {
            // face <- world = (face <- sensor)(sensor <- world).
            let r_cw = mul(&face_from_sensor(k), &transpose(&r_ws));
            let t = mul_v(&r_cw, &centre);
            let mut request = String::new();
            for row in &r_cw {
                for x in row {
                    request.push_str(&format!("{x:.9} "));
                }
            }
            request.push_str(&format!("{:.9} {:.9} {:.9}\n", -t[0], -t[1], -t[2]));
            stdin.write_all(request.as_bytes()).unwrap();
            stdin.flush().unwrap();
            let mut buf = vec![0u8; size * size * 7];
            stdout.read_exact(&mut buf).expect("render server reply");
            depths.push(
                buf[size * size * 3..]
                    .chunks_exact(4)
                    .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                    .collect::<Vec<f32>>(),
            );
        }
        let faces: [DepthFace<'_>; 4] = std::array::from_fn(|k| DepthFace {
            size,
            depth_z_m: &depths[k],
        });
        let points = lidar.sweep_with_ground(
            &faces,
            ground.as_ref().map(|g| (g, &r_ws, centre)),
            seed.wrapping_add(index as u64),
        );
        let mut scan =
            BufWriter::new(File::create(out.join(format!("{index:06}.bin"))).expect("scan file"));
        for p in &points {
            for x in [p[0] as f32, p[1] as f32, p[2] as f32, 0.0] {
                scan.write_all(&x.to_le_bytes()).unwrap();
            }
        }
        writeln!(times, "{:.9}", v[0]).unwrap();
        println!("scan {index:06}: {} points", points.len());
        index += 1;
    }
    drop(stdin);
    let _ = child.wait();
    println!("{index} scans in {}", out.display());
}

fn arg(name: &str) -> Option<String> {
    let mut args = std::env::args();
    while let Some(a) = args.next() {
        if a == name {
            return args.next();
        }
    }
    None
}

type M3 = [[f64; 3]; 3];

/// Rotation matrix of a unit quaternion (x, y, z, w).
fn rotation(q: [f64; 4]) -> M3 {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    let [x, y, z, w] = q.map(|c| c / n);
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

fn transpose(m: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}

fn mul(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

fn mul_v(m: &M3, v: &[f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| (0..3).map(|k| m[i][k] * v[k]).sum())
}
