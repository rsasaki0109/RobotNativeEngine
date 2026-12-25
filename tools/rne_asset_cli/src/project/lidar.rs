//! LiDAR of an onboarding project: finding where it goes, and showing what it sees.

use super::{toml_string, UpAxis};
use crate::{EpisodeSetup, RunnerBackend};
use rne_math::Vec3;
use rne_sensor::{sample_lidar_at_entity, Sensor, SensorKind};
use rne_urdf_import::UrdfRobot;
use rne_world::world_transform_of;
use std::f64::consts::FRAC_PI_2;

/// Parts of a link name that mean a LiDAR sits there.
const LINK_NAME_HINTS: [&str; 8] = [
    "lidar", "laser", "velodyne", "livox", "hokuyo", "ouster", "mid360", "scan",
];

/// Records every scan of a run in its replay.
pub(super) const RUN_SECTION: &str = "
# Record what the LiDAR measures in the replay.
[[sensors]]
kind = \"lidar\"
";

/// Link that carries a LiDAR, by its name. The outermost one wins, because
/// `laser_mount` holds `laser`.
pub(super) fn lidar_link(robot: &UrdfRobot) -> Option<&str> {
    let named = |name: &str| {
        let name = name.to_ascii_lowercase();
        LINK_NAME_HINTS.iter().any(|hint| name.contains(hint))
    };
    robot
        .links
        .iter()
        .map(|link| link.name.as_str())
        .find(|link| {
            named(link)
                && !robot
                    .joints
                    .iter()
                    .any(|joint| joint.parent == *link && named(&joint.child))
        })
}

/// The robot file's `[lidar]` section, commented out when no link is named for one.
pub(super) fn robot_section(robot: &UrdfRobot, up: UpAxis) -> String {
    let link = lidar_link(robot);
    let mut section = String::from("[lidar]\n");
    match link {
        Some(link) => {
            println!("  lidar: on link `{link}`, found by its name; see [lidar] in the robot file");
            section.push_str(&format!("mount_link = {}\n", toml_string(link)));
            section.push_str("mount_offset_m = [0.0, 0.0, 0.0]\n");
        }
        // Without a link for it, somewhere above the root link's origin.
        None => section.push_str(match up {
            UpAxis::Z => "mount_offset_m = [0.0, 0.0, 0.2]\n",
            UpAxis::Y => "mount_offset_m = [0.0, 0.2, 0.0]\n",
        }),
    }
    if up == UpAxis::Y {
        section.push_str(&format!(
            "mount_rotation_rpy = [{:?}, 0.0, 0.0]\n",
            -FRAC_PI_2
        ));
    }
    section.push_str("ray_count = 360\nmax_range_m = 20.0\nupdate_rate_hz = 10.0\n");
    let intro = "# A LiDAR scanning around its link's up axis. For a 3D one add channel_count,\n\
                 # min_elevation_rad and max_elevation_rad.\n";
    if link.is_some() {
        return format!("{intro}{section}");
    }
    let commented: String = section.lines().map(|line| format!("# {line}\n")).collect();
    format!("{intro}# Remove the # below to switch it on; mount_link picks a link other than the root.\n{commented}")
}

/// The run file's `[[sensors]]` section, empty for a robot without a LiDAR.
pub(super) fn run_section(robot: &UrdfRobot) -> &'static str {
    lidar_link(robot).map_or("", |_| RUN_SECTION)
}

/// One LiDAR's view of the scene as it is now.
pub(super) struct Scan {
    pub(super) cloud: rne_data::PointCloud,
    origin: Vec3,
    /// Axis the scanner turns about, in the world.
    axis: Vec3,
    rays: u32,
    max_range_m: f64,
}

/// Scans with every enabled LiDAR, in entity order.
pub(super) fn scans(setup: &EpisodeSetup) -> Vec<Scan> {
    let mut lidars: Vec<_> = setup
        .world
        .iter_entities()
        .filter_map(|entity| {
            let sensor = setup.world.get::<Sensor>(entity.id())?;
            match &sensor.kind {
                SensorKind::Lidar(spec) if sensor.enabled => Some((entity.id(), *spec)),
                _ => None,
            }
        })
        .collect();
    lidars.sort_unstable_by_key(|(entity, _)| *entity);
    lidars
        .into_iter()
        .map(|(entity, spec)| {
            let pose = world_transform_of(&setup.world, entity);
            Scan {
                cloud: match &setup.backend {
                    RunnerBackend::Rapier(physics) => sample_lidar_at_entity(
                        physics,
                        setup.physics_world,
                        &setup.world,
                        entity,
                        &spec,
                    ),
                    RunnerBackend::Analytic(physics) => sample_lidar_at_entity(
                        physics,
                        setup.physics_world,
                        &setup.world,
                        entity,
                        &spec,
                    ),
                },
                origin: pose.translation + Vec3::Y * spec.height_offset_m,
                axis: pose.rotation * Vec3::Y,
                rays: spec.ray_count * u32::from(spec.channel_count.max(1)),
                max_range_m: spec.max_range_m,
            }
        })
        .collect()
}

/// What each LiDAR sees from the start pose, and signs of a wrong mount.
pub(super) fn report(setup: &EpisodeSetup) -> Vec<String> {
    let mut lines = Vec::new();
    for scan in scans(setup) {
        let nearest_m = scan
            .cloud
            .points_m
            .iter()
            .map(|point| point.distance(scan.origin))
            .fold(f64::INFINITY, f64::min);
        let height_m = scan.origin.y;
        if scan.cloud.points_m.is_empty() {
            lines.push(format!(
                "lidar at {height_m:.2} m height: nothing within {:.1} m",
                scan.max_range_m
            ));
        } else {
            lines.push(format!(
                "lidar at {height_m:.2} m height: {} of {} rays hit something, nearest {nearest_m:.2} m",
                scan.cloud.points_m.len(),
                scan.rays
            ));
        }
        if scan.axis.y < 0.7 {
            lines.push(
                "  note: it is not level. If that is not intended, turn it with \
                 `mount_rotation_rpy` under [lidar]."
                    .into(),
            );
        }
    }
    lines
}
