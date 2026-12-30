use super::*;
use clap::Parser;
use rne_physics::{Collider, RaycastQuery};
use std::fs;
use tempfile::TempDir;

#[derive(Parser)]
struct NewCli {
    #[command(flatten)]
    args: NewArgs,
}

#[derive(Parser)]
struct PreviewCli {
    #[command(flatten)]
    args: PreviewArgs,
}

fn new_project(args: &[&str]) -> Result<()> {
    new_command(&NewCli::parse_from([&["new"], args].concat()).args)
}

fn text(path: impl AsRef<Path>) -> &'static str {
    Box::leak(path.as_ref().to_str().unwrap().to_owned().into_boxed_str())
}

fn setup(project: &Path) -> EpisodeSetup {
    build_episode_setup(&project.join(SCENE_FILE), None, RunPhysicsBackend::Rapier).unwrap()
}

fn link_position(setup: &EpisodeSetup, name: &str) -> Vec3 {
    let links = link_entities(setup);
    let index = links.iter().position(|(_, link)| link == name).unwrap();
    link_positions(setup, &links)[index]
}

/// Drives the project's demo to its end and returns the base link's position.
fn drive(project: &Path) -> Vec3 {
    let mut run = RunStepper::new(&project.join(RUN_FILE)).unwrap();
    for _ in 0..run.manifest.clock.steps {
        run.step().unwrap();
    }
    link_position(&run.setup, "base_link")
}

/// An axis-aligned box as OBJ text, in the axes and units given.
fn obj_box(min: [f64; 3], max: [f64; 3]) -> String {
    let mut out = String::new();
    for corner in 0..8 {
        let pick = |axis: usize| {
            if corner >> axis & 1 == 0 {
                min[axis]
            } else {
                max[axis]
            }
        };
        let _ = writeln!(out, "v {} {} {}", pick(0), pick(1), pick(2));
    }
    for [a, b, c, d] in [
        [1, 3, 4, 2],
        [5, 6, 8, 7],
        [1, 2, 6, 5],
        [3, 7, 8, 4],
        [1, 5, 7, 3],
        [2, 4, 8, 6],
    ] {
        let _ = writeln!(out, "f {a} {b} {c}\nf {a} {c} {d}");
    }
    out
}

/// A ROS package holding an arm whose meshes are named by `package://`.
fn write_arm_package(root: &Path, visual: &str) -> PathBuf {
    let package = root.join("arm_description");
    fs::create_dir_all(package.join("urdf")).unwrap();
    fs::create_dir_all(package.join("meshes")).unwrap();
    fs::write(
        package.join("meshes/link.obj"),
        obj_box([-0.05, -0.05, 0.0], [0.05, 0.05, 0.3]),
    )
    .unwrap();
    fs::write(package.join("meshes/link.dae"), "<COLLADA/>").unwrap();
    let urdf = package.join("urdf/arm.urdf");
    fs::write(
        &urdf,
        format!(
            r#"<robot name="my arm">
  <link name="base"/>
  <link name="upper">
    <inertial><origin xyz="0 0 0.15"/><mass value="1"/>
      <inertia ixx="0.01" iyy="0.01" izz="0.002" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><mesh filename="{visual}"/></geometry></visual>
    <collision><geometry><mesh filename="package://arm_description/meshes/link.obj"/></geometry></collision>
  </link>
  <joint name="shoulder" type="revolute">
    <parent link="base"/><child link="upper"/><origin xyz="0 0 0.2"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="50" velocity="3"/>
  </joint>
</robot>"#
        ),
    )
    .unwrap();
    urdf
}

#[test]
fn starter_drives_level_pushes_the_box_and_stops_at_the_wall() {
    let dir = TempDir::new().unwrap();
    let project = dir.path().join("demo");
    new_project(&[text(&project)]).unwrap();
    let start = link_position(&setup(&project), "base_link");
    let end = drive(&project);
    // Wall face 2.45 m, box 0.2 m, half the robot 0.2 m.
    assert!((end.x - 2.05).abs() < 0.03, "stopped at {end}");
    assert!((end.y - start.y).abs() < 0.01, "tipped: {start} to {end}");
}

#[test]
fn new_keeps_what_is_already_there() {
    let dir = TempDir::new().unwrap();
    fs::write(dir.path().join("mine.txt"), "keep").unwrap();
    assert!(new_project(&[text(dir.path())]).is_err());
    assert_eq!(fs::read_dir(dir.path()).unwrap().count(), 1);
}

#[test]
fn imported_environment_mesh_stops_the_robot_and_lidar_rays() {
    let dir = TempDir::new().unwrap();
    // Millimetres and Z-up, as CAD exports are.
    let wall = dir.path().join("my wall.obj");
    fs::write(
        &wall,
        obj_box([1000.0, -2000.0, 0.0], [1100.0, 2000.0, 500.0]),
    )
    .unwrap();
    let project = dir.path().join("room");
    new_project(&[
        text(&project),
        "--environment",
        text(&wall),
        "--environment-up",
        "z",
        "--environment-scale",
        "0.001",
    ])
    .unwrap();
    let end = drive(&project);
    assert!((end.x - 0.8).abs() < 0.03, "stopped at {end}");

    let setup = setup(&project);
    let hits = setup
        .backend
        .raycast(
            setup.physics_world,
            RaycastQuery {
                origin_m: Vec3::new(0.5, 0.3, 1.5),
                direction: Vec3::X,
                max_distance_m: 5.0,
            },
        )
        .unwrap();
    assert!((hits[0].distance_m - 0.5).abs() < 1e-3, "{hits:?}");
}

#[test]
fn add_environment_refuses_a_taken_name_without_touching_the_scene() {
    let dir = TempDir::new().unwrap();
    let project = dir.path().join("demo");
    new_project(&[text(&project)]).unwrap();
    let mesh = dir.path().join("shelf.obj");
    fs::write(&mesh, obj_box([0.0; 3], [0.3; 3])).unwrap();
    let args = AddEnvironmentArgs {
        scene: project.join(SCENE_FILE),
        mesh,
        name: None,
        up: None,
        scale: 1.0,
        at: vec![0.0, 0.0, 2.0],
    };
    add_environment_command(&args).unwrap();
    let scene = fs::read_to_string(&args.scene).unwrap();
    assert!(scene.contains("path = \"environment/shelf/shelf.obj\""));
    assert!(add_environment_command(&args).is_err());
    assert_eq!(fs::read_to_string(&args.scene).unwrap(), scene);
}

#[test]
fn ros_package_becomes_a_self_contained_project() {
    let dir = TempDir::new().unwrap();
    let urdf = write_arm_package(dir.path(), "package://arm_description/meshes/link.obj");
    let project = dir.path().join("arm");
    new_project(&[text(&project), "--urdf", text(&urdf)]).unwrap();
    // The project must not depend on where the package was.
    fs::remove_dir_all(dir.path().join("arm_description")).unwrap();
    check_command(&project.join(SCENE_FILE)).unwrap();

    let setup = setup(&project);
    // The URDF's +Z is up, and the importer read the converted OBJ collision.
    let upper = link_position(&setup, "upper");
    assert!(upper.distance(Vec3::new(0.0, 0.2, 0.0)) < 1e-6, "{upper}");
    let hull = setup.world.iter_entities().any(|entity| {
        setup
            .world
            .get::<Link>(entity.id())
            .is_some_and(|link| link.name == "upper")
            && setup.world.get::<Collider>(entity.id()).is_some()
    });
    assert!(hull);
}

/// A 10 cm square in centimetres, `+Z` up, with a texture in a sibling directory.
fn write_collada_square(path: &Path) {
    let textures = path.parent().unwrap().with_file_name("textures");
    fs::create_dir_all(&textures).unwrap();
    // Two pixels: red above green, which nothing else in a starter project is.
    let png = fs::File::create(textures.join("grid.png")).unwrap();
    let mut encoder = png::Encoder::new(png, 1, 2);
    encoder.set_color(png::ColorType::Rgb);
    let mut writer = encoder.write_header().unwrap();
    writer.write_image_data(&[255, 0, 0, 0, 255, 0]).unwrap();
    writer.finish().unwrap();
    fs::write(
        path,
        r##"<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><unit name="centimeter" meter="0.01"/><up_axis>Z_UP</up_axis></asset>
<library_images><image id="grid"><init_from>../textures/grid.png</init_from></image>
  <image id="gone"><init_from>C:\work\gone.png</init_from></image></library_images>
<library_effects>
  <effect id="grid-fx"><profile_COMMON><technique sid="t"><phong><diffuse>
    <texture texture="grid" texcoord="UV"/></diffuse></phong></technique></profile_COMMON></effect>
  <effect id="gone-fx"><profile_COMMON><technique sid="t"><phong><diffuse>
    <texture texture="gone" texcoord="UV"/></diffuse></phong></technique></profile_COMMON></effect>
</library_effects>
<library_materials><material id="m"><instance_effect url="#grid-fx"/></material></library_materials>
<library_geometries><geometry id="g"><mesh>
  <source id="p"><float_array id="pa" count="12">0 0 0 10 0 0 10 0 10 0 0 10</float_array>
    <technique_common><accessor source="#pa" count="4" stride="3"/></technique_common></source>
  <source id="u"><float_array id="ua" count="8">0 0 1 0 1 1 0 1</float_array>
    <technique_common><accessor source="#ua" count="4" stride="2"/></technique_common></source>
  <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
  <triangles count="2" material="m"><input semantic="VERTEX" source="#v" offset="0"/>
    <input semantic="TEXCOORD" source="#u" offset="0"/><p>0 1 2 0 2 3</p></triangles>
</mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="s"><node><instance_geometry url="#g"/></node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#s"/></scene></COLLADA>"##,
    )
    .unwrap();
}

#[test]
fn collada_meshes_bring_their_textures_and_become_colliders() {
    let dir = TempDir::new().unwrap();
    let uri = "package://arm_description/meshes/link.dae";
    let urdf = write_arm_package(dir.path(), uri);
    write_collada_square(&dir.path().join("arm_description/meshes/link.dae"));
    let both = fs::read_to_string(&urdf)
        .unwrap()
        .replace("link.obj", "link.dae");
    let imported_dir = dir.path().join("imported");
    let imported = import_urdf(&both, &urdf, &[], &imported_dir).unwrap();
    assert_eq!(imported.warnings.len(), 1, "{:?}", imported.warnings);
    assert!(imported.warnings[0].contains("gone.png"));
    fs::remove_dir_all(dir.path().join("arm_description")).unwrap();

    let named: Vec<_> = roxmltree::Document::parse(&imported.xml)
        .unwrap()
        .descendants()
        .filter_map(|node| {
            node.attribute("filename")
                .map(|name| imported_dir.join(name))
        })
        .collect();
    let [visual, collision] = named.as_slice() else {
        panic!("{named:?}");
    };
    let parts = rne_render::load_mesh_parts(visual).unwrap();
    assert!(parts[0].base_color_texture.is_some());
    assert!(package::has_extension(collision, "stl"));
    let height = load_mesh(collision)
        .unwrap()
        .positions
        .iter()
        .map(|p| p[2])
        .fold(0.0, f32::max);
    assert!((height - 0.1).abs() < 1e-6, "{height}");
}

#[test]
fn collada_environment_stands_up_the_way_the_file_says() {
    let dir = TempDir::new().unwrap();
    let project = dir.path().join("demo");
    new_project(&[text(&project)]).unwrap();
    let mesh = dir.path().join("models/panel.dae");
    fs::create_dir_all(mesh.parent().unwrap()).unwrap();
    write_collada_square(&mesh);
    let mut args = AddEnvironmentArgs {
        scene: project.join(SCENE_FILE),
        mesh,
        name: None,
        up: None,
        scale: 1.0,
        at: vec![0.0, 0.0, 2.0],
    };
    add_environment_command(&args).unwrap();
    let bundle = rne_assets::load_scene_bundle(&args.scene).unwrap();
    let panel = bundle
        .scene
        .objects
        .iter()
        .find(|o| o.name == "panel")
        .unwrap();
    assert!((panel.rotation_rpy_rad[0] + FRAC_PI_2).abs() < 1e-9);

    let text = fs::read_to_string(&args.mesh).unwrap();
    fs::write(&args.mesh, text.replace("Z_UP", "X_UP")).unwrap();
    args.name = Some("other".into());
    let error = format!("{:#}", add_environment_command(&args).unwrap_err());
    assert!(error.contains("+X is up"), "{error}");
}

#[test]
fn preview_draws_a_collada_texture_the_right_way_up() {
    let dir = TempDir::new().unwrap();
    let project = dir.path().join("demo");
    new_project(&[text(&project)]).unwrap();
    let mesh = dir.path().join("models/panel.dae");
    fs::create_dir_all(mesh.parent().unwrap()).unwrap();
    write_collada_square(&mesh);
    let scene = project.join(SCENE_FILE);
    add_environment_command(&AddEnvironmentArgs {
        scene: scene.clone(),
        mesh,
        name: None,
        up: None,
        scale: 10.0,
        at: vec![-0.5, 0.0, -0.6],
    })
    .unwrap();
    let out = dir.path().join("picture.png");
    let cli = PreviewCli::parse_from([
        "preview",
        text(&scene),
        "-o",
        text(&out),
        "--width",
        "80",
        "--height",
        "60",
        "--azimuth-deg",
        "90",
        "--elevation-deg",
        "15",
        "--zoom-out",
        "3",
    ]);
    preview_command(&cli.args).unwrap();
    let decoder = png::Decoder::new(std::io::BufReader::new(fs::File::open(&out).unwrap()));
    let mut reader = decoder.read_info().unwrap();
    let mut pixels = vec![0; reader.output_buffer_size().unwrap()];
    reader.next_frame(&mut pixels).unwrap();
    // Mean image row of the pixels in which `channel` stands out.
    let mean_row = |channel: usize| {
        let rows: Vec<_> = pixels
            .chunks_exact(4)
            .enumerate()
            .filter(|(_, p)| (0..3).all(|c| c == channel || p[channel] > p[c].saturating_add(60)))
            .map(|(index, _)| index / 80)
            .collect();
        assert!(rows.len() > 50, "channel {channel}: {} pixels", rows.len());
        rows.iter().sum::<usize>() as f64 / rows.len() as f64
    };
    assert!(mean_row(0) + 5.0 < mean_row(1));
}

#[test]
fn unreadable_visual_mesh_is_replaced_by_the_collision_shape() {
    let dir = TempDir::new().unwrap();
    let urdf = write_arm_package(dir.path(), "package://arm_description/meshes/link.dae");
    let project = dir.path().join("arm");
    new_project(&[text(&project), "--urdf", text(&urdf)]).unwrap();
    let robot = fs::read_to_string(project.join("robot/robot.urdf")).unwrap();
    assert!(!robot.contains(".dae"));
    assert_eq!(robot.matches("<visual>").count(), 1);
    assert_eq!(robot.matches("link.stl").count(), 2);
}

#[test]
fn missing_meshes_are_all_named_and_nothing_is_left_behind() {
    let dir = TempDir::new().unwrap();
    let urdf = write_arm_package(dir.path(), "package://other/a.stl");
    fs::remove_file(dir.path().join("arm_description/meshes/link.obj")).unwrap();
    let project = dir.path().join("arm");
    let error = new_project(&[text(&project), "--urdf", text(&urdf)]).unwrap_err();
    let message = format!("{error:#}");
    assert!(message.contains("package://other/a.stl"), "{message}");
    assert!(message.contains("meshes/link.obj"), "{message}");
    assert!(message.contains("--package-root"), "{message}");
    assert!(!project.exists());
}

#[test]
fn files_mistaken_for_urdf_say_what_to_do() {
    let dir = TempDir::new().unwrap();
    for (name, content, hint) in [
        ("r.urdf.xacro", "<robot/>", "xacro "),
        ("r.xml", "<mujoco/>", "MJCF"),
        ("r.urdf", "<sdf/>", "<robot>"),
    ] {
        let source = dir.path().join(name);
        fs::write(&source, content).unwrap();
        let project = dir.path().join("p");
        let error = new_project(&[text(&project), "--urdf", text(&source)]).unwrap_err();
        assert!(format!("{error:#}").contains(hint), "{error:#}");
        assert!(!project.exists());
    }
}

#[test]
fn bolted_arm_is_kept_clear_of_the_floor_because_touching_it_diverges() {
    let dir = TempDir::new().unwrap();
    let project = dir.path().join("arm");
    let urdf = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/robots/so101/so101.urdf");
    // `new` runs the check, so this passes only at the height it chose.
    new_project(&[text(&project), "--urdf", text(&urdf)]).unwrap();

    let robot = project.join(ROBOT_FILE);
    let toml = fs::read_to_string(&robot).unwrap();
    let height = toml
        .lines()
        .find(|line| line.starts_with("initial_translation_m"))
        .unwrap();
    let lowered = toml.replace(height, "initial_translation_m = [0.0, -0.02, 0.0]");
    fs::write(&robot, lowered).unwrap();
    let error = check_command(&project.join(SCENE_FILE)).unwrap_err();
    assert!(format!("{error}").contains("check FAILED"), "{error:#}");
}

#[test]
fn lowest_point_covers_tilted_boxes_and_joint_order() {
    let robot = rne_urdf_import::parse_urdf(
        r#"<robot name="r"><link name="a"/><link name="b"/><link name="c">
          <collision><origin xyz="0 0 -0.1"/><geometry><sphere radius="0.05"/></geometry></collision>
        </link>
        <joint name="j2" type="revolute"><parent link="b"/><child link="c"/><origin xyz="0 0 -1"/>
          <limit lower="0" upper="1" effort="1" velocity="1"/></joint>
        <joint name="j1" type="fixed"><parent link="a"/><child link="b"/><origin xyz="0 0 0.5"/></joint>
        </robot>"#,
    )
    .unwrap();
    let up = rpy_to_quat(Vec3::from(UpAxis::Z.rotation_rpy_rad()));
    let lowest = lowest_points_m(&robot, Path::new("."), up, false);
    assert!((lowest.moving + 0.65).abs() < 1e-9, "{}", lowest.moving);
    assert!(lowest.base.is_infinite());
}

#[test]
fn preview_draws_stills_and_animations() {
    let dir = TempDir::new().unwrap();
    let project = dir.path().join("demo");
    new_project(&[text(&project)]).unwrap();
    for (input, frames) in [(SCENE_FILE, 1), (RUN_FILE, 50)] {
        let out = dir.path().join("out/picture.png");
        let cli = PreviewCli::parse_from([
            "preview",
            text(project.join(input)),
            "-o",
            text(&out),
            "--width",
            "64",
            "--height",
            "48",
        ]);
        preview_command(&cli.args).unwrap();
        let decoder = png::Decoder::new(std::io::BufReader::new(fs::File::open(&out).unwrap()));
        let mut reader = decoder.read_info().unwrap();
        let animated = reader
            .info()
            .animation_control()
            .map_or(1, |a| a.num_frames);
        assert_eq!(animated, frames);
        let mut pixels = vec![0; reader.output_buffer_size().unwrap()];
        reader.next_frame(&mut pixels).unwrap();
        // The robot's blue body is in view.
        assert!(pixels
            .chunks_exact(4)
            .any(|p| i32::from(p[2]) - i32::from(p[0]) > 60));
    }
}

#[test]
fn a_recording_from_scene_sim_is_drawn_as_it_happened() {
    let dir = TempDir::new().unwrap();
    let project = dir.path().join("demo");
    new_project(&[text(&project)]).unwrap();
    let mut sim =
        rne_ai::SceneSim::from_scene_path(&project.join(SCENE_FILE), None, 240.0).unwrap();
    sim.reset_and_record(None).unwrap();
    for (left, right, steps) in [(8.0, 8.0, 100), (2.0, 9.0, 260)] {
        sim.command_joints([
            (
                "left_wheel_joint",
                rne_ai::SceneJointCommand::Velocity(left),
            ),
            (
                "right_wheel_joint",
                rne_ai::SceneJointCommand::Velocity(right),
            ),
        ])
        .unwrap();
        for _ in 0..steps {
            sim.step().unwrap();
        }
    }
    let path = dir.path().join("episode.rne-recording");
    sim.recording().unwrap().write_json(&path).unwrap();
    let mut motion = stepper::RecordingStepper::new(&path).unwrap();
    while motion.advance().unwrap() {}
    assert_eq!(motion.end_error_m(), 0.0);

    let out = dir.path().join("episode.png");
    let cli = PreviewCli::parse_from([
        "preview",
        text(&path),
        "-o",
        text(&out),
        "--width",
        "64",
        "--height",
        "48",
    ]);
    preview_command(&cli.args).unwrap();
    let decoder = png::Decoder::new(std::io::BufReader::new(fs::File::open(&out).unwrap()));
    let reader = decoder.read_info().unwrap();
    assert_eq!(reader.info().animation_control().unwrap().num_frames, 15);
}

#[test]
fn wave_demo_moves_mimic_joints_with_their_leader() {
    let robot = rne_urdf_import::parse_urdf(
        r#"<robot name="g"><link name="a"/><link name="b"/><link name="c"/>
        <joint name="lead" type="prismatic"><parent link="a"/><child link="b"/>
          <limit lower="0" upper="0.04" effort="1" velocity="1"/></joint>
        <joint name="follow" type="prismatic"><parent link="a"/><child link="c"/>
          <limit lower="-0.04" upper="0" effort="1" velocity="1"/>
          <mimic joint="lead" multiplier="-1"/></joint></robot>"#,
    )
    .unwrap();
    let demo = demo_controller(&robot);
    assert!(demo.contains("position_rad = 0.0100"), "{demo}");
    assert!(demo.contains("position_rad = -0.0100"), "{demo}");
}

#[test]
fn starter_lidar_follows_the_robot_and_sees_through_it() {
    let dir = TempDir::new().unwrap();
    let project = dir.path().join("demo");
    new_project(&[text(&project)]).unwrap();
    // Level, 0.16 m up, and 0.08 m ahead of the base: the box's face is at 0.9 m.
    let report = lidar::report(&setup(&project));
    assert_eq!(report.len(), 1, "{report:?}");
    assert!(report[0].contains("0.16 m height"), "{report:?}");
    assert!(report[0].contains("nearest 0.82 m"), "{report:?}");

    let mut run = RunStepper::new(&project.join(RUN_FILE)).unwrap();
    for _ in 0..run.manifest.clock.steps {
        run.step().unwrap();
    }
    // The box is now against the robot's nose, 0.12 m ahead of the scanner,
    // and closer than that there is only the robot itself.
    let report = lidar::report(&run.setup);
    assert!(report[0].contains("nearest 0.1"), "{report:?}");
}

#[test]
fn lidar_is_mounted_level_on_a_y_up_model_and_a_wrong_link_is_named() {
    let dir = TempDir::new().unwrap();
    let urdf = dir.path().join("post.urdf");
    fs::write(
        &urdf,
        r#"<robot name="post"><link name="base"/><link name="laser_mount"/><link name="laser_link"/>
        <joint name="a" type="fixed"><parent link="base"/><child link="laser_mount"/>
          <origin xyz="0 0.5 0"/></joint>
        <joint name="b" type="fixed"><parent link="laser_mount"/><child link="laser_link"/>
          <origin xyz="0 0.1 0"/></joint></robot>"#,
    )
    .unwrap();
    let project = dir.path().join("post");
    new_project(&[text(&project), "--urdf", text(&urdf), "--up", "y"]).unwrap();
    let report = lidar::report(&setup(&project));
    assert_eq!(report.len(), 1, "{report:?}");
    assert!(report[0].contains("0.60 m height"), "{report:?}");

    let robot = project.join(ROBOT_FILE);
    let toml = fs::read_to_string(&robot).unwrap();
    assert!(toml.contains("mount_link = \"laser_link\""));
    fs::write(&robot, toml.replace("\"laser_link\"", "\"lazer\"")).unwrap();
    let error = check_command(&project.join(SCENE_FILE)).unwrap_err();
    let message = format!("{error:#}");
    assert!(message.contains("`lazer`"), "{message}");
    assert!(message.contains("laser_link"), "{message}");
}

#[test]
fn commented_lidar_section_works_once_uncommented() {
    let dir = TempDir::new().unwrap();
    let urdf = write_arm_package(dir.path(), "package://arm_description/meshes/link.obj");
    let project = dir.path().join("arm");
    new_project(&[text(&project), "--urdf", text(&urdf)]).unwrap();
    assert!(lidar::report(&setup(&project)).is_empty());
    let robot = project.join(ROBOT_FILE);
    let toml = fs::read_to_string(&robot).unwrap();
    let (before, section) = toml.split_once("# [lidar]").unwrap();
    let section = section.replace("\n# ", "\n");
    fs::write(&robot, format!("{before}[lidar]{section}")).unwrap();
    let report = lidar::report(&setup(&project));
    assert!(report[0].contains("0.20 m height"), "{report:?}");
}

/// Turns the starter's left wheel with the built-in velocity servo, which runs
/// through the same interface as a controller plugin of one's own.
fn plugin_run(project: &Path, joint: &str) -> PathBuf {
    let path = project.join("plugin.rne.run.toml");
    let manifest = format!(
        "version = 1\nscene = \"main.rne.scene.toml\"\n[clock]\nsteps = 1440\nhz = 240.0\n\
         [controller]\nkind = \"plugin\"\nplugin = \"velocity_servo\"\njoint = \"{joint}\"\n\
         target_rad = 9.0\ngain = 2.0\nmax_velocity_rad_s = 4.0\n"
    );
    fs::write(&path, manifest).expect("write run");
    path
}

/// Plays the run and returns the left wheel's measured angle and velocity,
/// which must agree with the poses of the links.
fn left_wheel_after(path: &Path) -> (f64, f64) {
    let mut run = RunStepper::new(path).unwrap();
    while run.advance().unwrap() {}
    let world = &run.setup.world;
    let wheel = crate::named_joint_entities(world, "left_wheel_joint").unwrap()[0];
    let (angle_rad, velocity_rad_s) = run.meter.state(wheel).unwrap();
    let joint = world.get::<rne_robot::Joint>(wheel).unwrap();
    let from_poses = crate::joint_meter::joint_coordinate(world, joint).unwrap();
    // The meter last looked before the final step.
    let since_rad = from_poses - angle_rad - velocity_rad_s / 240.0;
    let turns = since_rad / std::f64::consts::TAU;
    assert!(
        (turns - turns.round()).abs() < 1.0e-3,
        "{angle_rad} and {from_poses}"
    );
    (angle_rad, velocity_rad_s)
}

#[test]
fn plugin_runs_can_be_checked_and_drawn() {
    let root = TempDir::new().expect("temp dir");
    let project = root.path().join("sim");
    new_project(&[text(&project)]).expect("create starter");
    let path = plugin_run(&project, "left_wheel_joint");
    check_command(&path).expect("check a plugin run");

    // Only a controller that sees the wheel turn can stop it at its target.
    let (angle_rad, velocity_rad_s) = left_wheel_after(&path);
    assert!(
        (angle_rad - 9.0).abs() < 0.1,
        "stopped at {angle_rad:.2} rad"
    );
    assert!(
        velocity_rad_s.abs() < 0.2,
        "still turning at {velocity_rad_s:.2} rad/s"
    );

    let wrong = plugin_run(&project, "left_wheel");
    let error = format!("{:#}", check_command(&wrong).expect_err("unknown joint"));
    assert!(
        error.contains("left_wheel_joint, right_wheel_joint"),
        "{error}"
    );

    // Joints solved as constraints between free bodies follow slowly, but are
    // measured as well, past a full turn.
    let robot = project.join("robot.rne.robot.toml");
    let edited = fs::read_to_string(&robot).unwrap();
    let edited = edited.replace("multibody = true", "multibody = false");
    fs::write(&robot, edited).unwrap();
    let (angle_rad, _) = left_wheel_after(&plugin_run(&project, "left_wheel_joint"));
    assert!(angle_rad > 7.0, "turned {angle_rad:.2} rad");
}

#[test]
fn a_mesh_that_is_not_there_leaves_nothing_behind() {
    let root = TempDir::new().expect("temp dir");
    let project = root.path().join("sim");
    new_project(&[text(&project)]).expect("create starter");
    let args = AddEnvironmentArgs {
        scene: project.join(SCENE_FILE),
        mesh: root.path().join("room.glb"),
        name: None,
        up: None,
        scale: 1.0,
        at: vec![0.0; 3],
    };
    let error = add_environment(&args).expect_err("no such mesh");
    assert!(error.to_string().contains("was not found"), "{error}");
    assert!(!project.join("environment").exists());
}
