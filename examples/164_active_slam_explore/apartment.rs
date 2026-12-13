//! `--world replicacad`: the ReplicaCAD apartment (Habitat's artist
//! re-creation of the Replica "FRL apartment", CC BY 4.0), a multi-room
//! interior for camera-based active SLAM (`docs/PLAN_ACTIVE_SLAM.md` P4).
//!
//! The stage is a textured glTF (`RNE_MESH_SCENE`, e.g. ReplicaCAD with
//! baked lighting, `stages_uncompressed/Baked_sc0_staging_00.glb`; it is not
//! committed). Its triangles are sampled every few centimetres and the
//! samples give the floor plan the same way the Dr Johnson capture's
//! Gaussians do (`drjohnson.rs`). The apartment is shifted by
//! [`APARTMENT_OFFSET`] so that its open living-room floor lands on example
//! 113's spawn, `(-2.2, -4.0)`; 113 renders the camera with the same shift.

use crate::drjohnson::scene_from_points;
use crate::worlds::Scene;
use rne_math::Vec3;
use std::path::Path;

/// Added to the apartment's coordinates (x, z) in both examples.
pub(crate) const APARTMENT_OFFSET: (f64, f64) = (-5.04, -5.20);
/// Triangle sample spacing.
const SAMPLE_M: f64 = 0.03;

/// Points on the stage's triangles, in the shifted world.
pub(crate) fn samples(path: &Path) -> Vec<Vec3> {
    let parts = rne_render::load_mesh_parts(path).expect("load the apartment glTF");
    let mut points = Vec::new();
    for part in parts {
        let p = &part.mesh.positions;
        for tri in part.mesh.indices.chunks_exact(3) {
            let [a, b, c] = [0, 1, 2].map(|k| {
                let v = p[tri[k] as usize];
                Vec3::new(
                    f64::from(v[0]) + APARTMENT_OFFSET.0,
                    f64::from(v[1]),
                    f64::from(v[2]) + APARTMENT_OFFSET.1,
                )
            });
            let n = (((b - a).length().max((c - a).length())) / SAMPLE_M)
                .ceil()
                .max(1.0) as usize;
            for i in 0..=n {
                for j in 0..=(n - i) {
                    let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                    points.push(a + (b - a) * u + (c - a) * v);
                }
            }
        }
    }
    points
}

/// The apartment as a scene.
pub(crate) fn scene() -> Scene {
    let path = std::env::var("RNE_MESH_SCENE")
        .expect("--world replicacad needs RNE_MESH_SCENE (a ReplicaCAD stage .glb)");
    scene_from_points(
        "replicacad",
        &samples(Path::new(&path)),
        (-9.0, 1.0, -11.0, 4.0),
        (-2.2, -4.0),
        1,
    )
}
