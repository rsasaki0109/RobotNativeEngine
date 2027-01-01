use super::*;
use approx::assert_relative_eq;
use rne_math::{DQuat, Vec3 as DVec3};
use rne_render::{PbrMaterial, TriangleMesh};
use std::sync::Arc;

fn item(shape: VisualShape, translation: DVec3, color: [f32; 4]) -> RenderSceneItem {
    RenderScene::item_from_visual(
        rne_world::Transform3::from_translation_rotation(translation, DQuat::IDENTITY),
        shape,
        color,
        rne_world::Transform3::IDENTITY,
    )
}

/// A camera at the origin looking down −Z.
fn camera(width: u32, height: u32) -> Camera {
    Camera {
        width,
        height,
        fov_y_rad: 1.0,
        near_m: 0.05,
        far_m: 100.0,
    }
}

fn tracer(threads: usize) -> CpuRayTracer {
    CpuRayTracer::new(CpuRayTracerConfig {
        threads,
        ..CpuRayTracerConfig::default()
    })
}

fn center(output: &CpuRenderOutput) -> usize {
    let w = output.color.width as usize;
    let h = output.color.height as usize;
    (h / 2) * w + w / 2
}

#[test]
fn primitives_are_hit_at_their_true_depth() {
    for (shape, near_face_m) in [
        (
            VisualShape::Box {
                size_m: DVec3::new(1.0, 1.0, 2.0),
            },
            1.0,
        ),
        (VisualShape::Sphere { radius_m: 0.75 }, 0.75),
        // Along local Z, i.e. its cap faces the camera.
        (
            VisualShape::Cylinder {
                radius_m: 0.3,
                length_m: 1.2,
            },
            0.6,
        ),
    ] {
        let mut scene = RenderScene::new();
        scene
            .items
            .push(item(shape.clone(), DVec3::new(0.0, 0.0, -5.0), [1.0; 4]));
        let output = tracer(1).render(&camera(33, 33), &Transform3::IDENTITY, &scene, [0.0; 4]);
        let c = center(&output);
        assert_eq!(output.item_ids[c], 0, "{shape:?}");
        assert_relative_eq!(output.depth.depth_m[c], 5.0 - near_face_m, epsilon = 1e-4);
        // Corners see the background at the far plane.
        assert_eq!(output.item_ids[0], BACKGROUND_ITEM);
        assert_relative_eq!(output.depth.depth_m[0], 100.0);
    }
}

#[test]
fn depth_is_view_depth_not_ray_length() {
    // A wall facing the camera: every pixel has the same view depth.
    let mut scene = RenderScene::new();
    scene.items.push(item(
        VisualShape::Box {
            size_m: DVec3::new(50.0, 50.0, 0.1),
        },
        DVec3::new(0.0, 0.0, -4.05),
        [1.0; 4],
    ));
    let output = tracer(1).render(&camera(16, 12), &Transform3::IDENTITY, &scene, [0.0; 4]);
    for depth in &output.depth.depth_m {
        assert_relative_eq!(*depth, 4.0, epsilon = 1e-4);
    }
}

fn busy_scene() -> RenderScene {
    let mut scene = RenderScene::new();
    scene.items.push(item(
        VisualShape::Box {
            size_m: DVec3::new(20.0, 0.1, 20.0),
        },
        DVec3::new(0.0, -1.05, -6.0),
        [0.6, 0.6, 0.6, 1.0],
    ));
    for i in 0..6 {
        let x = -2.5 + f64::from(i);
        scene.items.push(item(
            VisualShape::Sphere { radius_m: 0.35 },
            DVec3::new(x, -0.3, -5.0 - 0.4 * f64::from(i)),
            [0.8, 0.2 + 0.1 * i as f32, 0.3, 1.0],
        ));
    }
    scene
}

#[test]
fn output_does_not_depend_on_the_number_of_threads() {
    let scene = busy_scene();
    let view = Transform3 {
        translation: DVec3::new(0.2, 0.5, 0.0),
        rotation: DQuat::from_rotation_x(-0.15),
        scale: DVec3::ONE,
    };
    let serial = tracer(1).render(&camera(97, 61), &view, &scene, [0.3, 0.4, 0.6, 1.0]);
    for threads in [2, 3, 8] {
        assert_eq!(
            tracer(threads).render(&camera(97, 61), &view, &scene, [0.3, 0.4, 0.6, 1.0]),
            serial
        );
    }
    assert!(serial.item_ids.contains(&3));
}

#[test]
fn sun_casts_a_shadow() {
    let mut scene = RenderScene::new();
    // Ground below the camera and a box hovering over part of it.
    scene.items.push(item(
        VisualShape::Box {
            size_m: DVec3::new(20.0, 0.1, 20.0),
        },
        DVec3::new(0.0, -2.0, -5.0),
        [1.0; 4],
    ));
    scene.items.push(item(
        VisualShape::Box {
            size_m: DVec3::new(2.0, 0.2, 2.0),
        },
        DVec3::new(0.0, 2.0, -5.0),
        [1.0; 4],
    ));
    let mut config = CpuRayTracerConfig {
        sun_direction: [0.0, 1.0, 0.0],
        samples_per_axis: 1,
        threads: 1,
        ..CpuRayTracerConfig::default()
    };
    // Look straight down from above the box's side.
    let view = Transform3 {
        translation: DVec3::new(0.0, 0.0, -5.0),
        rotation: DQuat::from_rotation_x(-std::f64::consts::FRAC_PI_2),
        scale: DVec3::ONE,
    };
    let lit = |config: CpuRayTracerConfig| {
        let output = CpuRayTracer::new(config).render(&camera(41, 41), &view, &scene, [0.0; 4]);
        let c = center(&output);
        assert_eq!(
            output.item_ids[c], 0,
            "the camera sees the ground under the box"
        );
        output.color.rgba8[c * 4]
    };
    let shadowed = lit(config);
    config.shadows = false;
    let unshadowed = lit(config);
    assert!(shadowed + 60 < unshadowed, "{shadowed} vs {unshadowed}");
}

#[test]
fn textured_mesh_shows_its_texture() {
    // A quad facing the camera, left half red and right half blue.
    let mesh = TriangleMesh {
        positions: vec![
            [-1.0, -1.0, 0.0],
            [1.0, -1.0, 0.0],
            [1.0, 1.0, 0.0],
            [-1.0, 1.0, 0.0],
        ],
        normals: vec![[0.0, 0.0, 1.0]; 4],
        texcoords: vec![[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]],
        indices: vec![0, 1, 2, 0, 2, 3],
        skinning: None,
    };
    let red = [255, 0, 0, 255];
    let blue = [0, 0, 255, 255];
    let texture = ImageFrame::from_rgba8(4, 1, [red, red, blue, blue].concat());
    let mut quad = RenderScene::item_from_dynamic_mesh(mesh, [1.0; 4]);
    quad.transform.translation = DVec3::new(0.0, 0.0, -3.0);
    quad.base_color_texture = Some(Arc::new(texture));
    quad.material = PbrMaterial {
        emissive_rgb: [0.0; 3],
        ..PbrMaterial::default()
    };
    let mut scene = RenderScene::new();
    scene.items.push(quad);
    let config = CpuRayTracerConfig {
        sun_direction: [0.0, 0.0, 1.0],
        threads: 1,
        ..CpuRayTracerConfig::default()
    };
    let output =
        CpuRayTracer::new(config).render(&camera(40, 40), &Transform3::IDENTITY, &scene, [0.0; 4]);
    let pixel = |x: usize, y: usize| &output.color.rgba8[(y * 40 + x) * 4..(y * 40 + x) * 4 + 3];
    let left = pixel(14, 20);
    let right = pixel(26, 20);
    assert!(left[0] > 150 && left[2] < 40, "left {left:?}");
    assert!(right[2] > 150 && right[0] < 40, "right {right:?}");
    let boxes = output.item_boxes(&[0, 7]);
    let [x0, y0, x1, y1] = boxes[0].expect("quad visible");
    assert!(x0 > 0 && y0 > 0 && x1 < 40 && y1 < 40 && x1 - x0 == y1 - y0);
    assert_eq!(boxes[1], None);
}

#[test]
fn render_backend_matches_render() {
    let scene = busy_scene();
    let mut backend = tracer(2);
    let pass = backend
        .render_scene_camera(
            &camera(32, 24),
            &Transform3::IDENTITY,
            &scene,
            [0.1, 0.2, 0.3, 1.0],
        )
        .unwrap();
    let direct = tracer(1).render(
        &camera(32, 24),
        &Transform3::IDENTITY,
        &scene,
        [0.1, 0.2, 0.3, 1.0],
    );
    assert_eq!(pass.color, direct.color);
    assert_eq!(pass.depth, direct.depth);
}

#[test]
fn textures_are_upright_in_every_mesh_format() {
    let directory = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../rne_render/tests/fixtures/textured_panel");
    for name in ["panel.obj", "panel.gltf", "panel.dae"] {
        let part = rne_render::load_mesh_parts(&directory.join(name))
            .unwrap()
            .remove(0);
        let mut item = RenderScene::item_from_dynamic_mesh(part.mesh, [1.0; 4]);
        item.transform.translation = DVec3::new(0.0, 0.0, -3.0);
        item.base_color_texture = part.base_color_texture.map(Arc::new);
        item.material = part.material;
        let mut scene = RenderScene::new();
        scene.items.push(item);
        let output = CpuRayTracer::new(CpuRayTracerConfig {
            threads: 1,
            ..CpuRayTracerConfig::default()
        })
        .render(&camera(40, 40), &Transform3::IDENTITY, &scene, [0.0; 4]);
        let pixel = |y: usize| &output.color.rgba8[(y * 40 + 20) * 4..(y * 40 + 20) * 4 + 3];
        let (above, below) = (pixel(14), pixel(26));
        assert!(above[0] > 60 && above[1] < 20, "{name}: above {above:?}");
        assert!(below[1] > 60 && below[0] < 20, "{name}: below {below:?}");
    }
}

fn assert_same(one: &CpuRenderOutput, other: &CpuRenderOutput) {
    assert_eq!(one.color.rgba8, other.color.rgba8);
    assert_eq!(one.depth.depth_m, other.depth.depth_m);
}

#[test]
fn hidden_items_are_as_if_not_there() {
    let scene = busy_scene();
    let (camera, view, clear) = (camera(64, 48), Transform3::IDENTITY, [0.1; 4]);
    let mut prepared = PreparedScene::new(&scene);
    prepared.hide(|item| item % 2 == 1);
    let hidden = tracer(1).render_prepared(&camera, &view, &prepared, clear);
    let mut fewer = scene.clone();
    let mut index = 0;
    fewer.items.retain(|_| {
        index += 1;
        index % 2 == 1
    });
    assert_same(&hidden, &tracer(1).render(&camera, &view, &fewer, clear));
    // Hiding is not for good.
    prepared.hide(|_| false);
    assert_same(
        &tracer(1).render_prepared(&camera, &view, &prepared, clear),
        &tracer(1).render(&camera, &view, &scene, clear),
    );
}

#[test]
fn of_faces_in_one_place_the_first_item_is_seen() {
    let mut scene = RenderScene::new();
    for index in 0..20 {
        let deep = 0.1 + 0.1 * f64::from(index % 5);
        scene.items.push(item(
            VisualShape::Box {
                size_m: DVec3::new(4.0, 4.0, deep),
            },
            DVec3::new(0.0, 0.0, -4.0 - 0.5 * deep),
            [1.0; 4],
        ));
    }
    let output = tracer(1).render(&camera(16, 12), &Transform3::IDENTITY, &scene, [0.0; 4]);
    let center = center(&output);
    let depth = output.depth.depth_m[center];
    let seen = output.item_ids[center];
    assert_relative_eq!(depth, 4.0, epsilon = 1e-4);
    // Alone, each of the items before it would have been seen farther away.
    for before in 0..seen as usize {
        let mut alone = PreparedScene::new(&scene);
        alone.hide(|item| item != before);
        let camera = camera(16, 12);
        let output = tracer(1).render_prepared(&camera, &Transform3::IDENTITY, &alone, [0.0; 4]);
        assert!(output.depth.depth_m[center] > depth);
    }
}

/// A path tracer under a sky that is the same all around, without a sun.
fn even_sky(samples: u32, threads: usize) -> PathTracer {
    PathTracer::new(PathTracerConfig {
        samples,
        bounces: 12,
        sun_rgb: [0.0; 3],
        zenith_rgb: [0.5; 3],
        horizon_rgb: [0.5; 3],
        nadir_rgb: [0.5; 3],
        denoise_passes: 0,
        threads,
        ..PathTracerConfig::default()
    })
}

fn mean(output: &CpuRenderOutput, item: u32) -> f32 {
    let pixels = output.color.rgba8.chunks_exact(4).zip(&output.item_ids);
    let of = pixels.filter(|(_, seen)| **seen == item);
    let values: Vec<f32> = of.map(|(pixel, _)| f32::from(pixel[1])).collect();
    values.iter().sum::<f32>() / values.len() as f32
}

#[test]
fn a_white_ball_vanishes_in_an_even_sky() {
    // It sends back all the light that it gets, or lets it through.
    // Each bounce loses a little, and light in the ball bounces often.
    for (through, loss) in [(0.0, 4.0), (0.5, 10.0)] {
        let mut scene = RenderScene::new();
        let shape = VisualShape::Sphere { radius_m: 1.0 };
        let mut ball = item(shape, DVec3::new(0.0, 0.0, -4.0), [1.0; 4]);
        ball.material.roughness = 1.0;
        scene.items.push(ball);
        let mut scene = PreparedScene::for_paths(&scene);
        scene.shine_through(|_| through);
        let output = even_sky(256, 0).render(&camera(24, 24), &Transform3::IDENTITY, &scene);
        let (ball, sky) = (mean(&output, 0), mean(&output, BACKGROUND_ITEM));
        assert!((ball - sky).abs() < loss, "{through}: {ball} before {sky}");
    }
}

#[test]
fn paths_do_not_depend_on_the_number_of_threads_but_on_the_seed() {
    let scene = PreparedScene::for_paths(&busy_scene());
    let render = |threads: usize, seed: u64| {
        let config = PathTracerConfig {
            samples: 2,
            threads,
            seed,
            ..PathTracerConfig::default()
        };
        PathTracer::new(config).render(&camera(48, 32), &Transform3::IDENTITY, &scene)
    };
    let one = render(1, 5);
    assert_same(&one, &render(3, 5));
    assert_ne!(one.color, render(1, 6).color);
}

#[test]
fn paths_see_the_same_things_as_rays() {
    let scene = busy_scene();
    let size = camera(64, 48);
    let rays = tracer(0).render(&size, &Transform3::IDENTITY, &scene, [0.0; 4]);
    let scene = PreparedScene::for_paths(&scene);
    let paths = even_sky(1, 0).render(&size, &Transform3::IDENTITY, &scene);
    assert_eq!(rays.item_ids, paths.item_ids);
    for (ray, path) in rays.depth.depth_m.iter().zip(&paths.depth.depth_m) {
        assert_relative_eq!(*ray, *path, epsilon = 1e-4);
    }
}

#[test]
fn a_leaf_shines_in_the_light_from_behind() {
    let mut scene = RenderScene::new();
    let size_m = DVec3::new(3.0, 3.0, 0.001);
    let mut leaf = item(
        VisualShape::Box { size_m },
        DVec3::new(0.0, 0.0, -4.0),
        [1.0; 4],
    );
    leaf.mesh = Some(Arc::new(TriangleMesh {
        positions: vec![[-1.0, -1.0, 0.0], [1.0, -1.0, 0.0], [0.0, 1.0, 0.0]],
        normals: vec![[0.0, 0.0, 1.0]; 3],
        texcoords: vec![[0.0; 2]; 3],
        indices: vec![0, 1, 2],
        skinning: None,
    }));
    leaf.shape = VisualShape::DynamicMesh;
    leaf.transform.scale = DVec3::ONE;
    scene.items.push(leaf);
    let tracer = PathTracer::new(PathTracerConfig {
        samples: 16,
        sun_direction: [0.0, 0.0, -1.0],
        zenith_rgb: [0.01; 3],
        horizon_rgb: [0.01; 3],
        nadir_rgb: [0.01; 3],
        ..PathTracerConfig::default()
    });
    let bright = |through: f32| {
        let mut scene = PreparedScene::for_paths(&scene);
        scene.shine_through(|_| through);
        let output = tracer.render(&camera(24, 24), &Transform3::IDENTITY, &scene);
        mean(&output, 0)
    };
    let (dark, lit) = (bright(0.0), bright(0.5));
    assert!(dark < 40.0 && lit > 150.0, "{dark} {lit}");
}

#[test]
fn a_scene_in_two_parts_looks_like_the_whole() {
    let whole = busy_scene();
    let (mut still, mut moves) = (RenderScene::new(), RenderScene::new());
    still.items = whole.items[..3].to_vec();
    moves.items = whole.items[3..].to_vec();
    let tracer = PathTracer::new(PathTracerConfig {
        samples: 2,
        ..PathTracerConfig::default()
    });
    let render = |mut scene: PreparedScene| {
        scene.hide(|item| item == 4);
        tracer.render(&camera(64, 48), &Transform3::IDENTITY, &scene)
    };
    let base = Arc::new(PreparedScene::for_paths(&still));
    let parts = render(PreparedScene::upon(base, &moves));
    assert_same(&parts, &render(PreparedScene::for_paths(&whole)));
    assert!(parts.item_ids.contains(&5) && !parts.item_ids.contains(&4));
}
