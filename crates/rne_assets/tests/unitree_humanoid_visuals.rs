//! Check the humanoid finishes against the original meshes and robot descriptions.

use std::collections::BTreeSet;
use std::fs;
use std::path::PathBuf;

use rne_assets::load_robot_asset;
use rne_render::{load_mesh_parts, load_stl, TriangleMesh};

fn robots() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/robots")
}

#[test]
fn only_visual_mesh_paths_change() {
    for (package, source, descriptors, count) in [
        (
            "g1",
            "g1_23dof",
            &["g1", "g1_fixed", "g1_dynamic", "g1_backflip_probe"][..],
            29,
        ),
        ("g1", "g1_29dof_with_hand", &["g1_29dof_dex3_fixed"], 50),
        ("g1", "g1_12dof.rne", &["g1_12dof_walk_visual"], 27),
        (
            "g1",
            "g1_12dof_hulls.rne",
            &["g1_12dof_walk_self_collision"],
            27,
        ),
        ("h1", "h1.rne", &["h1_walk", "h1_walk_self_collision"], 21),
    ] {
        let folder = format!("{package}_description");
        let name = source.trim_end_matches(".rne");
        let derived = format!("{folder}/{name}.rne.visual.urdf");
        let original =
            fs::read_to_string(robots().join(format!("{folder}/{source}.urdf"))).unwrap();
        let mut expected = String::new();
        let mut references = 0;
        for chunk in original.split_inclusive("</visual>") {
            if let Some((prefix, visual)) = chunk.split_once("<visual>") {
                expected.push_str(prefix);
                expected.push_str("<visual>");
                let visual = visual
                    .replace("filename=\"meshes/", "filename=\"glb/")
                    .replace(".STL\"", ".glb\"");
                if let Some((_, path)) = visual.split_once("filename=\"") {
                    let path = path.split_once('"').unwrap().0;
                    assert!(
                        path.ends_with(".glb") && robots().join(&folder).join(path).is_file(),
                        "{path}"
                    );
                    references += 1;
                }
                expected.push_str(&visual);
            } else {
                expected.push_str(chunk);
            }
        }
        assert_eq!(references, count, "{source}");
        assert_eq!(
            fs::read_to_string(robots().join(&derived)).unwrap(),
            expected
        );
        for descriptor in descriptors {
            let path = robots().join(format!("unitree_{descriptor}.rne.robot.toml"));
            assert_eq!(load_robot_asset(&path).unwrap().urdf.unwrap().path, derived);
        }
    }
}

#[test]
fn native_walk_matches_the_embedded_scene_except_for_asset_paths() {
    for (directory, kind, from, to) in [
        (
            robots(),
            "robot",
            "g1_12dof.rne.urdf",
            "g1_12dof.rne.visual.urdf",
        ),
        (
            robots().join("../scenes"),
            "scene",
            "walk.rne.robot.toml",
            "walk_visual.rne.robot.toml",
        ),
    ] {
        let read = |suffix: &str| {
            fs::read_to_string(
                directory.join(format!("unitree_g1_12dof_walk{suffix}.rne.{kind}.toml")),
            )
            .unwrap()
        };
        assert_eq!(read("_visual"), read("").replace(from, to));
    }
}

// Sorting whole triangles allows material batching but preserves corner order,
// multiplicity, and every coordinate, which also pins bounds and winding.
fn triangles(mesh: &TriangleMesh) -> impl Iterator<Item = [[u32; 3]; 3]> + '_ {
    mesh.indices
        .chunks_exact(3)
        .map(|face| std::array::from_fn(|i| mesh.positions[face[i] as usize].map(f32::to_bits)))
}

#[test]
fn finishes_preserve_all_triangles_and_use_unit_normals() {
    for (robot, total) in [("g1", 758_012), ("h1", 282_924)] {
        let package = robots().join(format!("{robot}_description"));
        let mut palette = BTreeSet::new();
        let mut count = 0;
        for entry in fs::read_dir(package.join("meshes")).unwrap() {
            let source = entry.unwrap().path();
            let name = source.file_stem().unwrap().to_str().unwrap();
            let stl = load_stl(&source).unwrap();
            let parts = load_mesh_parts(&package.join(format!("glb/{name}.glb"))).unwrap();
            let mut plain = triangles(&stl).collect::<Vec<_>>();
            let mut colored = parts
                .iter()
                .flat_map(|part| triangles(&part.mesh))
                .collect::<Vec<_>>();
            plain.sort_unstable();
            colored.sort_unstable();
            assert!(plain == colored, "{robot}/{name}: geometry changed");
            count += plain.len();

            let mut finishes = BTreeSet::new();
            for part in parts {
                let [r, g, b, _] = part.base_color_rgba.unwrap();
                let pbr = part.material;
                assert!(finishes.insert([r, g, b, pbr.metallic, pbr.roughness].map(f32::to_bits)));
                for [x, y, z] in part.mesh.normals {
                    assert!((x * x + y * y + z * z - 1.0).abs() < 1.0e-6, "{name}");
                }
            }
            palette.extend(finishes);
        }
        assert_eq!(count, total);
        assert!((4..=8).contains(&palette.len()));
    }
}

#[test]
fn helmet_soles_and_finger_pads_have_distinct_finishes() {
    let parts = |name: &str| {
        load_mesh_parts(&robots().join(format!("g1_description/glb/{name}.glb"))).unwrap()
    };
    let head = parts("head_link");
    assert_eq!(head.len(), 1);
    assert!(head[0].material.roughness < 0.25);
    let helmet = &head[0].mesh;
    assert!(
        helmet.positions.len() < helmet.indices.len(),
        "expected smooth fans"
    );
    let torso = load_mesh_parts(&robots().join("h1_description/glb/torso_link.glb")).unwrap();
    assert_eq!(torso.len(), 1);
    assert!(torso[0].material.roughness < 0.25);
    for side in ["left", "right"] {
        let elbow =
            load_mesh_parts(&robots().join(format!("h1_description/glb/{side}_elbow_link.glb")))
                .unwrap();
        assert_eq!(elbow.len(), 2);
        assert!(elbow.iter().any(|part| part.material.roughness > 0.8));
        for tip in [
            "hand_index_1",
            "hand_middle_1",
            "hand_thumb_2",
            "ankle_roll",
        ] {
            let mesh = parts(&format!("{side}_{tip}_link"));
            assert!(mesh.len() >= 2);
            assert!(mesh.iter().any(|part| part.material.roughness > 0.8));
        }
    }
}
