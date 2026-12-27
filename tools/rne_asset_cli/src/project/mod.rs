//! Onboarding commands: start a project, bring in a robot or an environment,
//! check that it simulates sensibly, and look at it without a GPU.

mod lidar;
mod package;
mod preview;
mod stepper;
#[cfg(test)]
mod tests;

pub(crate) use preview::{preview_command, PreviewArgs};

use crate::{build_episode_setup, EpisodeSetup};
use anyhow::{bail, ensure, Context as _, Result};
use clap::ValueEnum;
use package::{copy_mesh_file, import_urdf, read_urdf_source, safe_name};
use rne_assets::RunPhysicsBackend;
use rne_core::SimDuration;
use rne_math::{Hertz, Quat, Vec3};
use rne_physics::{PrismaticJointDesc, RevoluteJointDesc, RigidBody};
use rne_render::{load_mesh, read_collada_info, resolve_package_uri, ColladaUpAxis};
use rne_robot::{sync_all_joint_motors_from_actuators, Link};
use rne_urdf_import::{
    parse_urdf_document, rpy_to_quat, UrdfDocument, UrdfGeometry, UrdfJointType, UrdfRobot,
};
use rne_world::{world_transform_of, Transform3};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::f64::consts::FRAC_PI_2;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use stepper::{Motion as _, RunStepper};

const SCENE_FILE: &str = "main.rne.scene.toml";
const ROBOT_FILE: &str = "robot.rne.robot.toml";
const RUN_FILE: &str = "demo.rne.run.toml";
/// Rate the generated demo and `check` step at, in hertz.
const PROJECT_HZ: f64 = 240.0;
/// Simulated time `check` runs, in seconds.
const CHECK_S: f64 = 1.0;
/// Speed no link reaches in a second of holding still or falling over.
const EXPLOSION_SPEED_M_S: f64 = 30.0;
/// Movement in one step that means the authored pose does not satisfy the
/// joints or starts inside another body.
const FIRST_STEP_JUMP_M: f64 = 0.05;
/// Time a joint gets to reach its limits when it starts outside them, in seconds.
const SETTLE_S: f64 = 0.1;
/// Contact impulse in one step that only a broken contact produces, in N s.
const IMPOSSIBLE_IMPULSE_NS: f32 = 1.0e5;
/// Gap left between the floor and the moving links of a bolted-down robot. The
/// solver couples bodies up to 0.02 m apart, and a link that can only turn about
/// the vertical cannot yield to the floor, which makes the solver diverge.
const MOVING_LINK_CLEARANCE_M: f64 = 0.025;
/// Joint error `check` does not mention, in radians or metres.
const TRACKING_TOLERANCE: f64 = 0.05;

/// Vertical axis of a model file.
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub(crate) enum UpAxis {
    /// Y points up, as in the engine, glTF and most OBJ files.
    Y,
    /// Z points up, as in ROS, URDF and most CAD exports.
    Z,
}

impl UpAxis {
    /// Roll-pitch-yaw that turns the file's up axis into the engine's +Y.
    fn rotation_rpy_rad(self) -> [f64; 3] {
        match self {
            Self::Y => [0.0; 3],
            Self::Z => [-FRAC_PI_2, 0.0, 0.0],
        }
    }
}

/// How the robot's root link is held.
#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub(crate) enum BaseKind {
    /// Bolted to the world: arms and test stands.
    Fixed,
    /// Free to move and fall: wheeled, legged and flying robots.
    Mobile,
}

/// Arguments of `rne-asset new`.
#[derive(clap::Args, Debug)]
pub(crate) struct NewArgs {
    /// Project directory to create.
    directory: PathBuf,
    /// Your robot. Without it the project gets a two-wheeled starter robot.
    #[arg(long, value_name = "FILE")]
    urdf: Option<PathBuf>,
    /// Directory holding the ROS package(s) the URDF names (repeatable).
    #[arg(long, value_name = "DIR", requires = "urdf")]
    package_root: Vec<PathBuf>,
    /// Whether the base is bolted down or free. Guessed from the URDF if unset.
    #[arg(long, value_enum, requires = "urdf")]
    base: Option<BaseKind>,
    /// Up axis of the URDF.
    #[arg(long, value_enum, default_value = "z", requires = "urdf")]
    up: UpAxis,
    /// Your environment: a room, building or terrain mesh (STL, OBJ, glTF, COLLADA).
    #[arg(long, value_name = "FILE")]
    environment: Option<PathBuf>,
    /// Up axis of the environment mesh (default: what a COLLADA file says, z for STL, y otherwise).
    #[arg(long, value_enum, requires = "environment")]
    environment_up: Option<UpAxis>,
    /// Scale from the environment's units to metres (0.001 for millimetres).
    #[arg(long, default_value_t = 1.0, requires = "environment")]
    environment_scale: f64,
}

/// Arguments of `rne-asset add-environment`.
#[derive(clap::Args, Debug)]
pub(crate) struct AddEnvironmentArgs {
    /// Scene to add the environment to.
    scene: PathBuf,
    /// Room, building or terrain mesh (STL, OBJ, glTF, COLLADA).
    mesh: PathBuf,
    /// Object name in the scene (default: the file name).
    #[arg(long)]
    name: Option<String>,
    /// Up axis of the mesh (default: what a COLLADA file says, z for STL, y otherwise).
    #[arg(long, value_enum)]
    up: Option<UpAxis>,
    /// Scale from the mesh's units to metres (0.001 for millimetres).
    #[arg(long, default_value_t = 1.0)]
    scale: f64,
    /// Position of the mesh origin in metres.
    #[arg(long, num_args = 3, value_names = ["X", "Y", "Z"], allow_negative_numbers = true, default_values_t = [0.0, 0.0, 0.0])]
    at: Vec<f64>,
}

/// Creates a project directory and checks that it simulates.
pub(crate) fn new_command(args: &NewArgs) -> Result<()> {
    let directory = &args.directory;
    let existed = directory.exists();
    ensure!(
        !existed || (directory.is_dir() && fs::read_dir(directory)?.next().is_none()),
        "{} already exists and is not an empty directory",
        directory.display()
    );
    // Read the model before creating anything, so a wrong file leaves no trace.
    let urdf_text = args.urdf.as_deref().map(read_urdf_source).transpose()?;
    fs::create_dir_all(directory).with_context(|| format!("create {}", directory.display()))?;
    let written = write_project(args, urdf_text.as_deref());
    if written.is_err() && !existed {
        let _ = fs::remove_dir_all(directory);
    }
    written?;

    let scene = directory.join(SCENE_FILE);
    let run = directory.join(RUN_FILE);
    println!("created {}", directory.display());
    println!();
    // The files are written and worth keeping even if the model needs work, so
    // a failed check is reported with the next steps rather than undone.
    let checked = check_scene(&scene).and_then(|()| check_run(&run));
    println!();
    println!("next:");
    println!("  rne-asset preview {}   (one picture)", scene.display());
    println!(
        "  rne-asset preview {}    (the demo as an animation)",
        run.display()
    );
    println!("  rne-asset run     {}", run.display());
    println!(
        "  then read         {}",
        directory.join("README.md").display()
    );
    checked
}

fn write_project(args: &NewArgs, urdf_text: Option<&str>) -> Result<()> {
    let directory = &args.directory;
    let starter = args.urdf.is_none();
    let (robot_toml, run_controller) = match (&args.urdf, urdf_text) {
        (Some(source), Some(text)) => write_urdf_robot(args, source, text)?,
        _ => {
            let (robot_toml, _) = write_urdf_robot(args, Path::new("starter.urdf"), STARTER_URDF)?;
            (
                robot_toml,
                format!("{STARTER_CONTROLLER}{}", lidar::RUN_SECTION),
            )
        }
    };
    fs::write(directory.join(ROBOT_FILE), robot_toml)?;
    let mut scene = SCENE_HEADER.to_owned();
    if starter && args.environment.is_none() {
        scene.push_str(STARTER_WALL);
    }
    fs::write(directory.join(SCENE_FILE), scene)?;
    let steps = if starter { 1200 } else { 1440 };
    fs::write(
        directory.join(RUN_FILE),
        format!(
            "# Run with: rne-asset run {RUN_FILE}\n\
             version = 1\nscene = \"{SCENE_FILE}\"\nseed = 1\n\n\
             [clock]\nsteps = {steps}\nhz = {PROJECT_HZ:.1}\n\n{run_controller}\n\
             [output]\n# Runs twice and fails if the two runs differ.\ndeterminism_check = true\n\
             replay_path = \"out/demo.rne-replay\"\n"
        ),
    )?;
    fs::write(directory.join("README.md"), PROJECT_README)?;
    fs::write(directory.join(".gitignore"), "/out/\n*.png\n")?;
    if let Some(mesh) = &args.environment {
        add_environment(&AddEnvironmentArgs {
            scene: directory.join(SCENE_FILE),
            mesh: mesh.clone(),
            name: None,
            up: args.environment_up,
            scale: args.environment_scale,
            at: vec![0.0; 3],
        })?;
    }
    Ok(())
}

/// Imports the URDF and returns the robot asset and demo controller text.
fn write_urdf_robot(args: &NewArgs, source: &Path, text: &str) -> Result<(String, String)> {
    let robot_dir = args.directory.join("robot");
    fs::create_dir_all(&robot_dir)?;
    let imported = import_urdf(text, source, &args.package_root, &robot_dir)?;
    fs::write(robot_dir.join("robot.urdf"), &imported.xml)?;
    let document = parse_urdf_document(&imported.xml)
        .with_context(|| format!("parse URDF {}", source.display()))?;
    let robot = &document.robot;

    let (base, reason) = match args.base {
        Some(base) => (base, "set by --base"),
        None => guess_base(robot),
    };
    let rotation_rpy_rad = args.up.rotation_rpy_rad();
    let collision_mode = collision_mode(robot);
    let lowest = lowest_points_m(
        robot,
        &robot_dir,
        rpy_to_quat(Vec3::from(rotation_rpy_rad)),
        collision_mode != CONVEX_COLLISIONS,
    );
    // A free robot starts with its lowest point on the floor. A bolted one is
    // only lifted out of the floor: an arm drawn above it was drawn there.
    let height_m = match base {
        BaseKind::Mobile if lowest.is_finite() => 0.001 - lowest.any(),
        BaseKind::Fixed if lowest.is_finite() => (-lowest.base)
            .max(MOVING_LINK_CLEARANCE_M - lowest.moving)
            .max(0.0),
        _ => 0.0,
    };

    let moving = |kind: UrdfJointType| kind != UrdfJointType::Fixed;
    println!(
        "robot `{}`: {} links, {} moving joints, {} mesh files, {:.2} kg declared",
        robot.name,
        robot.links.len(),
        robot.joints.iter().filter(|j| moving(j.joint_type)).count(),
        imported.mesh_count,
        robot
            .links
            .iter()
            .filter_map(|link| link.inertial_mass_kg)
            .fold(0.0, |sum, mass_kg| sum + mass_kg),
    );
    let base_name = match base {
        BaseKind::Fixed => "fixed",
        BaseKind::Mobile => "dynamic",
    };
    println!(
        "  base: {} ({reason}); change with --base",
        if base == BaseKind::Fixed {
            "fixed"
        } else {
            "mobile"
        }
    );
    for warning in imported.warnings.iter().chain(&model_warnings(&document)) {
        println!("  warning: {warning}");
    }

    let model_name = safe_name(&robot.name);
    let [roll, pitch, yaw] = rotation_rpy_rad;
    let robot_toml = format!(
        "# Your robot. Every key is explained in docs/BRING_YOUR_ROBOT.md.\n\
         kind = \"urdf\"\nmodel_name = \"{model_name}\"\n\n\
         [urdf]\npath = \"robot/robot.urdf\"\n\
         # \"fixed\" bolts the root link to the world; \"dynamic\" lets it move and fall.\n\
         base_body_type = \"{base_name}\"\n\
         # Position of the root link in metres; +Y is up.\n\
         initial_translation_m = [0.0, {height_m:.4}, 0.0]\n\
         # Turns the URDF's up axis into the engine's +Y.\n\
         initial_rotation_rpy = [{roll:?}, {pitch:?}, {yaw:?}]\n\
         articulation = true\n\
         # Reduced-coordinate joints: links cannot drift apart and motors track well.\n\
         multibody = true\nweld_fixed_children = true\n\
         # Take joint frames and masses from the URDF, as other simulators do.\n\
         use_joint_origin_rpy = true\nuse_declared_inertial_masses = true\n\
         self_collisions = false\n{collision_mode}\n{}",
        lidar::robot_section(robot, args.up)
    );
    let mut run_sections = demo_controller(robot);
    run_sections.push_str(lidar::run_section(robot));
    Ok((robot_toml, run_sections))
}

const CONVEX_COLLISIONS: &str =
    "# Each collision mesh becomes its convex hull.\nconvex_mesh_collisions = true\n";

/// Convex hulls fit wheels and links far better than boxes, but the importer
/// takes them only where every mesh link has exactly one collision element.
fn collision_mode(robot: &UrdfRobot) -> &'static str {
    let is_mesh = |link: &rne_urdf_import::UrdfLink| {
        link.collisions
            .iter()
            .any(|element| matches!(element.geometry, UrdfGeometry::Mesh { .. }))
    };
    if !robot.links.iter().any(is_mesh) {
        "preserve_collision_parts = true\n"
    } else if robot
        .links
        .iter()
        .all(|link| !is_mesh(link) || link.collisions.len() == 1)
    {
        CONVEX_COLLISIONS
    } else {
        "# Each collision mesh becomes its bounding box; see docs/COLLISION_BAKE.md\n\
         # for a closer fit.\npreserve_collision_parts = true\n"
    }
}

fn guess_base(robot: &UrdfRobot) -> (BaseKind, &'static str) {
    if root_link(robot) == Some("world") {
        return (BaseKind::Fixed, "the root link is `world`");
    }
    let wheels = robot
        .joints
        .iter()
        .filter(|joint| joint.joint_type == UrdfJointType::Continuous)
        .filter(|joint| {
            root_link(robot) == Some(&joint.parent)
                || is_wheel(&joint.name)
                || is_wheel(&joint.child)
        })
        .count();
    if wheels >= 2 {
        return (BaseKind::Mobile, "guessed: it has wheels");
    }
    // Two or more limbs whose tips touch the ground make a legged robot, but
    // so does a two-armed torso; names are the only thing that tells them apart.
    let legs = robot
        .links
        .iter()
        .filter(|link| {
            let name = link.name.to_ascii_lowercase();
            ["foot", "ankle", "calf", "shank"]
                .iter()
                .any(|part| name.contains(part))
        })
        .count();
    if legs >= 2 {
        return (BaseKind::Mobile, "guessed: it has legs");
    }
    (BaseKind::Fixed, "guessed: no wheels or legs found")
}

fn is_wheel(name: &str) -> bool {
    name.to_ascii_lowercase().contains("wheel")
}

fn root_link(robot: &UrdfRobot) -> Option<&str> {
    let children: BTreeSet<&str> = robot.joints.iter().map(|j| j.child.as_str()).collect();
    robot
        .links
        .iter()
        .map(|link| link.name.as_str())
        .find(|name| !children.contains(name))
}

/// Gaps in the model that make it simulate differently from the real robot.
fn model_warnings(document: &UrdfDocument) -> Vec<String> {
    let robot = &document.robot;
    let mut warnings = Vec::new();
    let mut list = |names: Vec<&str>, message: &str| {
        if !names.is_empty() {
            let shown = names.iter().take(4).copied().collect::<Vec<_>>().join(", ");
            let more = match names.len() {
                0..=4 => String::new(),
                count => format!(" and {} more", count - 4),
            };
            warnings.push(format!("{message}: {shown}{more}"));
        }
    };
    list(
        robot
            .links
            .iter()
            .filter(|link| link.inertial_mass_kg.is_none())
            .filter(|link| !link.collisions.is_empty() || !link.visuals.is_empty())
            .map(|link| link.name.as_str())
            .collect(),
        "no <inertial>, so the engine's default mass is used (5 kg base, 1 kg other links)",
    );
    list(
        robot
            .joints
            .iter()
            .filter(|joint| {
                matches!(
                    joint.joint_type,
                    UrdfJointType::Revolute | UrdfJointType::Prismatic
                ) && joint.limit.is_none()
            })
            .map(|joint| joint.name.as_str())
            .collect(),
        "no <limit>, so these joints move freely",
    );
    list(
        robot
            .joints
            .iter()
            .filter(|joint| joint.mimic.is_some())
            .map(|joint| joint.name.as_str())
            .collect(),
        "<mimic> is not enforced by the physics; command these joints together with their leader",
    );
    list(
        robot
            .joints
            .iter()
            .filter(|joint| {
                joint
                    .limit
                    .is_some_and(|limit| limit.lower > 0.0 || limit.upper < 0.0)
            })
            .map(|joint| joint.name.as_str())
            .collect(),
        "zero is outside <limit>; joints start at zero, so these snap to the limit at once",
    );
    if robot.links.iter().all(|link| link.collisions.is_empty()) {
        warnings.push(
            "no <collision> geometry: the robot passes through the floor and obstacles".into(),
        );
    }
    warnings
}

/// Lowest world heights of collision geometry; infinite where there is none.
struct LowestPoints {
    /// Root link and everything fixed to it.
    base: f64,
    /// Links beyond at least one moving joint.
    moving: f64,
}

impl LowestPoints {
    fn any(&self) -> f64 {
        self.base.min(self.moving)
    }

    fn is_finite(&self) -> bool {
        self.any().is_finite()
    }
}

/// Lowest points of the robot with its root at the origin and every joint at zero.
fn lowest_points_m(
    robot: &UrdfRobot,
    robot_dir: &Path,
    base_rotation: Quat,
    meshes_as_boxes: bool,
) -> LowestPoints {
    let mut lowest = LowestPoints {
        base: f64::INFINITY,
        moving: f64::INFINITY,
    };
    let mut poses: HashMap<&str, (Vec3, Quat, bool)> = HashMap::new();
    if let Some(root) = root_link(robot) {
        poses.insert(root, (Vec3::ZERO, base_rotation, false));
    }
    // Joints may be listed in any order; each pass places at least one link.
    for _ in 0..robot.joints.len() {
        for joint in &robot.joints {
            if let Some(&(position, rotation, moves)) = poses.get(joint.parent.as_str()) {
                poses.entry(&joint.child).or_insert((
                    position + rotation * joint.origin_xyz,
                    rotation * rpy_to_quat(joint.origin_rpy),
                    moves || joint.joint_type != UrdfJointType::Fixed,
                ));
            }
        }
    }
    for link in &robot.links {
        let Some(&(link_position, link_rotation, moves)) = poses.get(link.name.as_str()) else {
            continue;
        };
        for element in &link.collisions {
            let position = link_position + link_rotation * element.origin_xyz;
            let rotation = link_rotation * rpy_to_quat(element.origin_rpy);
            // The world's up direction in the element's own frame.
            let up = rotation.inverse() * Vec3::Y;
            let below = match &element.geometry {
                UrdfGeometry::Box { size_m } => (up.abs() * *size_m).element_sum() * 0.5,
                UrdfGeometry::Sphere { radius_m } => *radius_m,
                UrdfGeometry::Cylinder { radius_m, length_m } => {
                    up.x.hypot(up.y) * radius_m + up.z.abs() * length_m * 0.5
                }
                UrdfGeometry::Mesh { path, scale } => {
                    let Ok(mesh) = load_mesh(&resolve_package_uri(path, robot_dir)) else {
                        continue;
                    };
                    let points = mesh
                        .positions
                        .iter()
                        .map(|p| Vec3::from(p.map(f64::from)) * *scale);
                    if meshes_as_boxes {
                        // A tilted box reaches lower than the mesh inside it.
                        let (min, max) = points.fold(
                            (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY)),
                            |(min, max), p| (min.min(p), max.max(p)),
                        );
                        let half = (max - min) * 0.5;
                        (up.abs() * half).element_sum() - ((min + max) * 0.5).dot(up)
                    } else {
                        points.map(|p| -p.dot(up)).fold(f64::NEG_INFINITY, f64::max)
                    }
                }
            };
            let bottom = position.y - below;
            let group = if moves {
                &mut lowest.moving
            } else {
                &mut lowest.base
            };
            *group = group.min(bottom);
        }
    }
    lowest
}

/// A slow wave through every joint, inside its limits, as the first motion.
fn demo_controller(robot: &UrdfRobot) -> String {
    let mut targets: BTreeMap<&str, (f64, f64, f64)> = BTreeMap::new();
    for joint in &robot.joints {
        let target = match joint.joint_type {
            UrdfJointType::Fixed => continue,
            UrdfJointType::Continuous => (0.0, 3.0, 0.0),
            UrdfJointType::Revolute | UrdfJointType::Prismatic => {
                let (lower, upper) = joint
                    .limit
                    .filter(|limit| limit.upper > limit.lower)
                    .map_or((-0.3, 0.3), |limit| (limit.lower, limit.upper));
                let cap = if joint.joint_type == UrdfJointType::Prismatic {
                    0.1
                } else {
                    0.3
                };
                let swing = (0.25 * (upper - lower)).min(cap);
                let rest = 0.0_f64.clamp(lower, upper);
                (rest, (rest + swing).min(upper), (rest - swing).max(lower))
            }
        };
        targets.insert(&joint.name, target);
    }
    for joint in &robot.joints {
        let Some(mimic) = &joint.mimic else { continue };
        if let Some(&(rest, high, low)) = targets.get(mimic.joint.as_str()) {
            let follow = |value: f64| value * mimic.multiplier + mimic.offset;
            targets.insert(&joint.name, (follow(rest), follow(high), follow(low)));
        }
    }
    if targets.is_empty() {
        return "[controller]\nkind = \"none\"\n".into();
    }
    let mut text = String::from(
        "# Each joint moves through these positions (radians, or metres if it slides).\n\
         [controller]\nkind = \"joint_trajectory\"\n",
    );
    for (name, (rest, high, low)) in targets {
        let _ = write!(
            text,
            "\n[[controller.joint_trajectories]]\njoint = {}\nwaypoints = [\n    \
             {{ t_s = 0.0, position_rad = {rest:.4} }},\n    \
             {{ t_s = 2.0, position_rad = {high:.4} }},\n    \
             {{ t_s = 4.0, position_rad = {low:.4} }},\n    \
             {{ t_s = 6.0, position_rad = {rest:.4} }},\n]\n",
            toml_string(name)
        );
    }
    text
}

fn toml_string(text: &str) -> String {
    serde_json::Value::from(text).to_string()
}

/// Copies an environment mesh next to a scene and adds it as a solid object.
pub(crate) fn add_environment_command(args: &AddEnvironmentArgs) -> Result<()> {
    add_environment(args)?;
    check_command(&args.scene)
}

/// The up axis a mesh file states, or else the usual one of its format.
fn default_up_axis(mesh: &Path) -> Result<UpAxis> {
    if package::has_extension(mesh, "dae") {
        return match read_collada_info(mesh)?.up_axis {
            ColladaUpAxis::Y => Ok(UpAxis::Y),
            ColladaUpAxis::Z => Ok(UpAxis::Z),
            ColladaUpAxis::X => bail!(
                "{} says +X is up, which is not supported. Export it with +Z up, or pass the up \
                 axis if the file is wrong about it.",
                mesh.display()
            ),
        };
    }
    Ok(if package::has_extension(mesh, "stl") {
        UpAxis::Z
    } else {
        UpAxis::Y
    })
}

fn add_environment(args: &AddEnvironmentArgs) -> Result<()> {
    ensure!(
        args.scale.is_finite() && args.scale > 0.0,
        "the environment scale must be greater than zero"
    );
    ensure!(
        args.at.iter().all(|value| value.is_finite()),
        "--at must be finite"
    );
    let bundle = rne_assets::load_scene_bundle(&args.scene)
        .with_context(|| format!("load scene {}", args.scene.display()))?;
    let name = safe_name(&args.name.clone().unwrap_or_else(|| {
        args.mesh
            .file_stem()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned()
    }));
    let scene_dir = args.scene.parent().unwrap_or_else(|| Path::new("."));
    let relative_dir = format!("environment/{name}");
    let taken = bundle.scene.objects.iter().any(|o| o.name == name)
        || bundle.scene.obstacles.iter().any(|o| o.name == name)
        || scene_dir.join(&relative_dir).exists();
    ensure!(
        !taken,
        "the scene already has `{name}`; choose another with --name"
    );
    let up = match args.up {
        Some(up) => up,
        None => default_up_axis(&args.mesh)?,
    };
    ensure!(
        args.mesh.is_file(),
        "environment mesh {} was not found",
        args.mesh.display()
    );
    let copied = copy_mesh_file(&args.mesh, &scene_dir.join(&relative_dir))
        .with_context(|| format!("import environment {}", args.mesh.display()))?;
    let mesh = copied.mesh;
    for warning in &copied.warnings {
        println!("  warning: {warning}");
    }
    let rpy = up.rotation_rpy_rad();
    let rotation = rpy_to_quat(Vec3::from(rpy));
    let offset = Vec3::new(args.at[0], args.at[1], args.at[2]);
    let mut min = Vec3::splat(f64::INFINITY);
    let mut max = Vec3::splat(f64::NEG_INFINITY);
    for position in &mesh.positions {
        let point = offset + rotation * (Vec3::from(position.map(f64::from)) * args.scale);
        min = min.min(point);
        max = max.max(point);
    }
    let size = max - min;
    println!(
        "environment `{name}`: {} triangles, {:.2} x {:.2} m on the ground, {:.2} m high, \
         from y = {:.2} m ({up:?}-up)",
        mesh.triangle_count(),
        size.x,
        size.z,
        size.y,
        min.y,
    );
    if size.max_element() > 2000.0 {
        println!("  warning: that is very large; for a mesh in millimetres use a scale of 0.001");
    } else if size.max_element() < 0.1 {
        println!("  warning: that is very small; is --scale right? The mesh should be in metres");
    }
    if min.y < -0.05 && bundle.scene.ground.enabled {
        println!(
            "  warning: parts lie below the scene's flat ground at y = 0. Raise the mesh, or set \
             `enabled = false` under [ground] if it has its own floor."
        );
    }
    let file_name = copied
        .path
        .file_name()
        .unwrap_or_default()
        .to_string_lossy();
    let block = format!(
        "\n# mesh_collision makes robots and LiDAR rays hit the mesh's own triangles.\n\
         [[objects]]\nname = \"{name}\"\ntranslation_m = [{:?}, {:?}, {:?}]\n\
         rotation_rpy_rad = [{:?}, {:?}, {:?}]\nmesh_collision = true\n\n\
         [objects.visual]\nshape = \"mesh\"\npath = \"{relative_dir}/{file_name}\"\n\
         scale = [{scale:?}, {scale:?}, {scale:?}]\n",
        args.at[0],
        args.at[1],
        args.at[2],
        rpy[0],
        rpy[1],
        rpy[2],
        scale = args.scale,
    );
    let mut scene_text = fs::read_to_string(&args.scene)?;
    if !scene_text.ends_with('\n') {
        scene_text.push('\n');
    }
    scene_text.push_str(&block);
    rne_assets::parse_scene_asset(&scene_text, &args.scene)
        .context("add the environment to the scene file")?;
    fs::write(&args.scene, scene_text)
        .with_context(|| format!("write scene {}", args.scene.display()))
}

pub(super) fn is_run_manifest_path(path: &Path) -> bool {
    path.file_name()
        .is_some_and(|name| name.to_string_lossy().ends_with(".rne.run.toml"))
}

/// Simulates a scene for a second with no commands, or a run to its end, and
/// fails on the ways a newly imported model usually breaks.
pub(crate) fn check_command(path: &Path) -> Result<()> {
    if is_run_manifest_path(path) {
        check_run(path)
    } else {
        check_scene(path)?;
        warn_unused_keys(path)
    }
}

/// Points out keys in a scene and its robot files, or in one robot file, that
/// nothing reads. Those are ignored, so a misspelt one is easy to miss.
pub(crate) fn warn_unused_keys(path: &Path) -> Result<()> {
    let mut files = Vec::new();
    if rne_assets::is_scene_asset_path(path) {
        files.push((path.to_owned(), true));
        let scene = rne_assets::load_scene_asset(path)?;
        let mut robots: Vec<_> = scene
            .robots
            .iter()
            .map(|robot| path.parent().unwrap_or(Path::new("")).join(&robot.path))
            .collect();
        robots.sort();
        robots.dedup();
        files.extend(robots.into_iter().map(|robot| (robot, false)));
    } else if rne_assets::is_robot_asset_path(path) {
        files.push((path.to_owned(), false));
    }
    for (file, is_scene) in files {
        let text = fs::read_to_string(&file).with_context(|| format!("read {}", file.display()))?;
        let unused = if is_scene {
            rne_assets::unused_scene_keys(&text, &file)?
        } else {
            rne_assets::unused_robot_keys(&text, &file)?
        };
        for key in unused {
            println!(
                "  warning: `{key}` in {} has no effect; is it misspelt or in the wrong section?",
                file.display()
            );
        }
    }
    Ok(())
}

fn check_scene(scene: &Path) -> Result<()> {
    let mut setup = build_episode_setup(scene, None, RunPhysicsBackend::Rapier)?;
    let lidar_report = lidar::report(&setup);
    let mut watch = MotionWatch::new(&setup, PROJECT_HZ);
    let dt = SimDuration::from_hertz(Hertz::new(PROJECT_HZ));
    for _ in 0..(CHECK_S * PROJECT_HZ).round() as usize {
        sync_all_joint_motors_from_actuators(&mut setup.world);
        setup
            .backend
            .step(&mut setup.world, setup.physics_world, dt)
            .map_err(|error| anyhow::anyhow!("physics step: {error}"))?;
        watch.observe(&setup)?;
    }
    let bodies = setup
        .world
        .iter_entities()
        .filter(|entity| setup.world.get::<RigidBody>(entity.id()).is_some())
        .count();
    println!(
        "check ok: {} robot(s), {bodies} bodies, stable for {CHECK_S:.0} s without commands",
        setup.robot_count
    );
    for line in lidar_report {
        println!("  {line}");
    }
    if let Some((drop_m, name)) = watch.largest_drop().filter(|(drop_m, _)| *drop_m > 0.05) {
        println!(
            "  note: link `{name}` sank {drop_m:.2} m. Joints only resist motion until a \
             controller holds them, so an arm sags and a legged robot folds."
        );
    }
    Ok(())
}

fn check_run(path: &Path) -> Result<()> {
    let mut run = RunStepper::new(path)?;
    let mut watch = MotionWatch::new(&run.setup, run.manifest.clock.hz);
    let mut worst: BTreeMap<String, f64> = BTreeMap::new();
    for _ in 0..run.manifest.clock.steps {
        let action = run.step()?;
        watch.observe(&run.setup)?;
        for (joint, error) in run.tracking_errors(&action) {
            let entry = worst.entry(joint).or_default();
            *entry = entry.max(error);
        }
    }
    println!(
        "check ok: stable for {:.1} s under the {:?} controller",
        run.time_s(),
        run.manifest.controller.kind
    );
    let mut lagging: Vec<_> = worst
        .iter()
        .filter(|(_, error)| **error > TRACKING_TOLERANCE)
        .collect();
    if !lagging.is_empty() {
        lagging.sort_by(|a, b| b.1.total_cmp(a.1));
        let shown = lagging
            .iter()
            .take(4)
            .map(|(joint, error)| format!("{joint} ({error:.2})"))
            .collect::<Vec<_>>()
            .join(", ");
        println!(
            "  note: {} of {} joints fell behind their targets, worst first: {shown}. \
             Contact, a joint limit, or an <limit effort> too small for the load does this.",
            lagging.len(),
            worst.len()
        );
    } else if !worst.is_empty() {
        println!(
            "  all {} joints stayed within {TRACKING_TOLERANCE} rad (m) of their targets",
            worst.len()
        );
    }
    warn_unused_keys(&run.scene)
}

/// Follows every link and fails when one moves impossibly.
struct MotionWatch {
    links: Vec<(rne_ecs::Entity, String)>,
    start: Vec<Vec3>,
    previous: Vec<Vec3>,
    /// Links below a joint whose zero position its limits forbid. The solver
    /// moves those joints to the limit at once, which is not a fault.
    outside_limits: bool,
    hz: f64,
    steps: u64,
}

impl MotionWatch {
    fn new(setup: &EpisodeSetup, hz: f64) -> Self {
        let links = link_entities(setup);
        let start = link_positions(setup, &links);
        let forbids_zero = |lower: Option<f64>, upper: Option<f64>| {
            lower.is_some_and(|value| value > 0.0) || upper.is_some_and(|value| value < 0.0)
        };
        let outside_limits = setup.world.iter_entities().any(|entity| {
            let world = &setup.world;
            world
                .get::<RevoluteJointDesc>(entity.id())
                .is_some_and(|joint| forbids_zero(joint.lower_rad, joint.upper_rad))
                || world
                    .get::<PrismaticJointDesc>(entity.id())
                    .is_some_and(|joint| forbids_zero(joint.lower_m, joint.upper_m))
        });
        Self {
            previous: start.clone(),
            links,
            start,
            outside_limits,
            hz,
            steps: 0,
        }
    }

    fn observe(&mut self, setup: &EpisodeSetup) -> Result<()> {
        self.steps += 1;
        let time_s = self.steps as f64 / self.hz;
        let positions = link_positions(setup, &self.links);
        let (mut worst_index, mut worst_m) = (0, 0.0);
        for (index, position) in positions.iter().enumerate() {
            ensure!(
                position.is_finite(),
                "check FAILED: link `{}` has no finite position after {time_s:.3} s. \
                 {EXPLOSION_HINT}",
                self.links[index].1
            );
            let moved_m = position.distance(self.previous[index]);
            if moved_m > worst_m {
                (worst_index, worst_m) = (index, moved_m);
            }
        }
        self.previous = positions;
        let name = self.links.get(worst_index).map_or("", |link| &link.1);
        if self.steps == 1 {
            ensure!(
                worst_m < FIRST_STEP_JUMP_M || self.outside_limits,
                "check FAILED: link `{name}` jumped {worst_m:.2} m in the first step. \
                 {EXPLOSION_HINT}"
            );
        } else if self.steps as f64 > SETTLE_S * self.hz || !self.outside_limits {
            ensure!(
                worst_m * self.hz < EXPLOSION_SPEED_M_S,
                "check FAILED: link `{name}` reached {:.0} m/s after {time_s:.3} s. \
                 {EXPLOSION_HINT}",
                worst_m * self.hz
            );
        }
        let impulse_ns = setup
            .backend
            .contacts(setup.physics_world)
            .map_err(|error| anyhow::anyhow!("query contacts: {error}"))
            .map(|contacts| crate::summarize_contacts(contacts).total_impulse_ns)?;
        ensure!(
            impulse_ns < IMPOSSIBLE_IMPULSE_NS,
            "check FAILED: contacts pushed with {impulse_ns:.0} N s in one step after \
             {time_s:.3} s. {EXPLOSION_HINT}"
        );
        Ok(())
    }

    fn largest_drop(&self) -> Option<(f64, &str)> {
        self.links
            .iter()
            .enumerate()
            .map(|(index, (_, name))| (self.start[index].y - self.previous[index].y, name.as_str()))
            .max_by(|a, b| a.0.total_cmp(&b.0))
    }
}

const EXPLOSION_HINT: &str = "Usual causes: links that overlap or start inside the environment \
     (move the robot with `initial_translation_m`), wrong <inertial> values, or meshes in \
     millimetres. See docs/BRING_YOUR_ROBOT.md#when-the-check-fails.";

/// Robot links in entity order, with their names.
fn link_entities(setup: &EpisodeSetup) -> Vec<(rne_ecs::Entity, String)> {
    let mut links: Vec<_> = setup
        .world
        .iter_entities()
        .filter_map(|entity| {
            let link = setup.world.get::<Link>(entity.id())?;
            Some((entity.id(), link.name.clone()))
        })
        .collect();
    links.sort_unstable();
    links
}

fn link_positions(setup: &EpisodeSetup, links: &[(rne_ecs::Entity, String)]) -> Vec<Vec3> {
    links
        .iter()
        .map(|(entity, _)| {
            let transform: Transform3 = world_transform_of(&setup.world, *entity);
            transform.translation
        })
        .collect()
}

const SCENE_HEADER: &str = "\
# The world: gravity, floor, robots and things around them. Metres, +Y up.
[world]
gravity_m_s2 = [0.0, -9.81, 0.0]
seed = 1

# A flat 40 x 40 m floor at y = 0.
[ground]
enabled = true

# Add another [[robots]] block for each robot.
[[robots]]
path = \"robot.rne.robot.toml\"
";

const STARTER_WALL: &str = "
# A wall. Boxes, spheres, capsules and meshes can be objects; `visual` is what
# you see and `collision` is what things bump into.
[[objects]]
name = \"wall\"
translation_m = [2.5, 0.25, 0.0]
visual = { shape = \"box\", size_m = [0.1, 0.5, 0.8], color_rgba = [0.55, 0.6, 0.68, 1.0] }
collision = { shape = \"box\", size_m = [0.1, 0.5, 0.8] }

# A light box to push around.
[[objects]]
name = \"box\"
translation_m = [1.0, 0.1, 0.0]
body_type = \"dynamic\"
mass_kg = 0.2
visual = { shape = \"box\", size_m = [0.2, 0.2, 0.2], color_rgba = [0.9, 0.5, 0.15, 1.0] }
collision = { shape = \"box\", size_m = [0.2, 0.2, 0.2] }
";

/// Drives straight into the box; the wheels' `position_rad` is an angle that
/// may keep growing, so a steady slope is a steady speed.
const STARTER_CONTROLLER: &str = "\
# Each joint moves in a straight line through these angles, so 40 rad in 5 s
# turns the wheels at 8 rad/s. Give the wheels different angles to steer.
[controller]
kind = \"joint_trajectory\"

[[controller.joint_trajectories]]
joint = \"left_wheel_joint\"
waypoints = [{ t_s = 0.0, position_rad = 0.0 }, { t_s = 5.0, position_rad = 40.0 }]

[[controller.joint_trajectories]]
joint = \"right_wheel_joint\"
waypoints = [{ t_s = 0.0, position_rad = 0.0 }, { t_s = 5.0, position_rad = 40.0 }]
";

/// A small two-wheeled robot in the ROS convention: +X forward, +Z up.
const STARTER_URDF: &str = r#"<?xml version="1.0"?>
<!-- A two-wheeled starter robot. Metres, kilograms, +X forward, +Z up.
     `rne-asset new` with the urdf option makes the same project from your own. -->
<robot name="starter">
  <material name="body"><color rgba="0.2 0.45 0.8 1"/></material>
  <material name="tire"><color rgba="0.12 0.12 0.13 1"/></material>
  <material name="light"><color rgba="0.9 0.9 0.92 1"/></material>

  <link name="base_link">
    <inertial>
      <mass value="4.0"/>
      <inertia ixx="0.023" iyy="0.057" izz="0.073" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual>
      <geometry><box size="0.4 0.24 0.1"/></geometry>
      <material name="body"/>
    </visual>
    <visual>
      <origin xyz="0.16 0 -0.048"/>
      <geometry><sphere radius="0.03"/></geometry>
      <material name="light"/>
    </visual>
    <visual>
      <origin xyz="-0.16 0 -0.048"/>
      <geometry><sphere radius="0.03"/></geometry>
      <material name="light"/>
    </visual>
    <collision>
      <geometry><box size="0.4 0.24 0.1"/></geometry>
    </collision>
    <!-- Skids that keep the body level, 2 mm above the floor. -->
    <collision>
      <origin xyz="0.16 0 -0.048"/>
      <geometry><sphere radius="0.03"/></geometry>
    </collision>
    <collision>
      <origin xyz="-0.16 0 -0.048"/>
      <geometry><sphere radius="0.03"/></geometry>
    </collision>
  </link>

  <!-- `rne-asset new` finds this link by its name and puts a LiDAR on it. -->
  <link name="lidar">
    <inertial>
      <mass value="0.2"/>
      <inertia ixx="0.0002" iyy="0.0002" izz="0.0003" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual>
      <geometry><cylinder radius="0.05" length="0.05"/></geometry>
      <material name="light"/>
    </visual>
  </link>
  <joint name="lidar_joint" type="fixed">
    <parent link="base_link"/>
    <child link="lidar"/>
    <origin xyz="0.08 0 0.075"/>
  </joint>

  <link name="left_wheel">
    <inertial>
      <mass value="0.5"/>
      <inertia ixx="0.0009" iyy="0.0016" izz="0.0009" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual>
      <origin rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.08" length="0.04"/></geometry>
      <material name="tire"/>
    </visual>
    <collision>
      <origin rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.08" length="0.04"/></geometry>
    </collision>
  </link>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="left_wheel"/>
    <origin xyz="0 0.15 0"/>
    <axis xyz="0 1 0"/>
    <limit effort="5" velocity="20"/>
  </joint>

  <link name="right_wheel">
    <inertial>
      <mass value="0.5"/>
      <inertia ixx="0.0009" iyy="0.0016" izz="0.0009" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual>
      <origin rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.08" length="0.04"/></geometry>
      <material name="tire"/>
    </visual>
    <collision>
      <origin rpy="1.5708 0 0"/>
      <geometry><cylinder radius="0.08" length="0.04"/></geometry>
    </collision>
  </link>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="right_wheel"/>
    <origin xyz="0 -0.15 0"/>
    <axis xyz="0 1 0"/>
    <limit effort="5" velocity="20"/>
  </joint>
</robot>
"#;

const PROJECT_README: &str = "\
# My RNE project

| File | What it is |
| --- | --- |
| `main.rne.scene.toml` | The world: floor, obstacles, environment, which robots |
| `robot.rne.robot.toml` | The robot: its model, start position and physics options |
| `demo.rne.run.toml` | One run: scene, length, controller, what to record |

In a source checkout, `rne-asset` is `cargo run --release -p rne_asset_cli --`.

```bash
rne-asset preview main.rne.scene.toml          # draw it to preview.png, no GPU needed
rne-asset check main.rne.scene.toml            # does it load and stay in one piece?
rne-asset run demo.rne.run.toml                # simulate headlessly, record a replay
rne-asset replay out/demo.rne-replay           # re-run the recording and compare every step
rne-asset add-environment main.rne.scene.toml room.glb
```

Run `check` again after each edit. The tutorial is `docs/GETTING_STARTED.md` in
the RobotNativeEngine repository.
";
