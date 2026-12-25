//! The coloured Go2 visuals must match the pinned URDF and its untextured meshes.

use std::collections::BTreeSet;
use std::fs;
use std::path::PathBuf;

use rne_render::{load_mesh_parts, load_stl, LoadedMeshPart, TriangleMesh};

const MESHES: [&str; 7] = [
    "base",
    "calf",
    "calf_mirror",
    "foot",
    "hip",
    "thigh",
    "thigh_mirror",
];

fn package() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/robots/go2_description")
}

fn parts(name: &str) -> Vec<LoadedMeshPart> {
    load_mesh_parts(&package().join(format!("glb/{name}.glb"))).expect("load Go2 GLB")
}

fn bounds<'a>(meshes: impl Iterator<Item = &'a TriangleMesh>) -> [[f32; 3]; 2] {
    let mut bounds = [[f32::MAX; 3], [f32::MIN; 3]];
    for position in meshes.flat_map(|mesh| &mesh.positions) {
        for axis in 0..3 {
            bounds[0][axis] = bounds[0][axis].min(position[axis]);
            bounds[1][axis] = bounds[1][axis].max(position[axis]);
        }
    }
    bounds
}

#[test]
fn visual_urdf_differs_from_the_pinned_one_only_in_mesh_paths() {
    let read = |name: &str| fs::read_to_string(package().join(name)).expect("read Go2 URDF");
    let mut expected = read("go2_description.rne.urdf");
    for name in MESHES {
        expected = expected.replace(&format!("/stl/{name}.stl"), &format!("/glb/{name}.glb"));
    }
    assert!(!expected.contains(".stl"));
    assert_eq!(read("go2_description.rne.visual.urdf"), expected);
}

#[test]
fn coloured_meshes_keep_the_geometry() {
    for name in MESHES {
        let stl = load_stl(&package().join(format!("stl/{name}.stl"))).expect("load Go2 STL");
        let parts = parts(name);
        let indices: usize = parts.iter().map(|part| part.mesh.indices.len()).sum();
        assert_eq!(indices, stl.indices.len(), "{name}: triangle count");
        let coloured = bounds(parts.iter().map(|part| &part.mesh));
        let plain = bounds(std::iter::once(&stl));
        for (a, b) in coloured.iter().flatten().zip(plain.iter().flatten()) {
            assert!((a - b).abs() < 1.0e-6, "{name}: bounds {a} against {b}");
        }
    }
}

#[test]
fn base_keeps_its_five_upstream_colours() {
    let colours: BTreeSet<[u32; 4]> = parts("base")
        .iter()
        .map(|part| {
            part.base_color_rgba
                .expect("a colour per part")
                .map(f32::to_bits)
        })
        .collect();
    assert_eq!(colours.len(), 5);
}

/// Position and normal of every corner, so that vertex sharing does not matter.
fn triangles(part: &LoadedMeshPart) -> Vec<[[f32; 6]; 3]> {
    let mesh = &part.mesh;
    let corner = |index: u32| {
        let ([x, y, z], [u, v, w]) = (mesh.positions[index as usize], mesh.normals[index as usize]);
        [x, y, z, u, v, w]
    };
    mesh.indices
        .chunks_exact(3)
        .map(|triangle| [0, 1, 2].map(|k| corner(triangle[k])))
        .collect()
}

#[test]
fn upstream_collada_loads_the_same_as_the_converted_mesh() {
    for name in MESHES {
        let upstream = load_mesh_parts(&package().join(format!("dae/{name}.dae"))).unwrap();
        let converted = parts(name);
        assert_eq!(upstream.len(), converted.len(), "{name}");
        for (a, b) in upstream.iter().zip(&converted) {
            assert_eq!(a.base_color_rgba, b.base_color_rgba, "{name}");
            let (a, b) = (triangles(a), triangles(b));
            assert_eq!(a.len(), b.len(), "{name}");
            let worst = a
                .iter()
                .flatten()
                .flatten()
                .zip(b.iter().flatten().flatten())
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f32::max);
            assert!(worst < 1.0e-5, "{name}: {worst}");
        }
    }
}
