//! Robot asset schema and loading.

use crate::error::AssetError;
use rne_math::Vec3;
use rne_physics::RigidBodyType;
use rne_robot::{DiffDriveConfig, DiffDriveDriveMode};
use rne_urdf_import::{UrdfArticulationConfig, UrdfSpawnConfig};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::path::{Path, PathBuf};

/// Supported robot asset kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RobotKind {
    /// Built-in differential drive robot.
    DiffDrive,
    /// Robot imported from a URDF file.
    Urdf,
}

/// Parsed `.rne.robot.toml` asset.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotAsset {
    /// Robot kind tag.
    pub kind: RobotKind,
    /// Model name used when spawning entities.
    pub model_name: String,
    /// Diff-drive parameters when [`Self::kind`] is [`RobotKind::DiffDrive`].
    pub diff_drive: Option<DiffDriveRobotAsset>,
    /// URDF parameters when [`Self::kind`] is [`RobotKind::Urdf`].
    pub urdf: Option<UrdfRobotAsset>,
    /// Optional URDF visuals for diff-drive robots.
    pub visuals: Option<VisualsRobotAsset>,
    /// Optional `LiDAR` sensor, on the base link unless a URDF robot's file says
    /// `mount_link`. See `docs/BRING_YOUR_ROBOT.md` for the keys URDF robots add.
    pub lidar: Option<LidarRobotAsset>,
    /// Optional RGB camera mounted on an arm link.
    pub wrist_camera: Option<WristCameraRobotAsset>,
}

/// `LiDAR` section of a robot asset file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LidarRobotAsset {
    /// When false, no `LiDAR` entity is spawned even if this section is present.
    #[serde(default = "default_lidar_enabled")]
    pub enabled: bool,
    /// Number of rays per scan.
    #[serde(default = "default_lidar_ray_count")]
    pub ray_count: u32,
    /// Maximum range in meters.
    #[serde(default = "default_lidar_max_range_m")]
    pub max_range_m: f64,
    /// Sensor mount offset from the base link origin in meters.
    ///
    /// For a URDF robot this is in the axes of the mount link, usually +Z up, and an
    /// omitted offset means the link's origin.
    #[serde(default = "default_lidar_mount_offset_m")]
    pub mount_offset_m: [f64; 3],
    /// Sensor publish rate in hertz.
    #[serde(default = "default_lidar_update_rate_hz")]
    pub update_rate_hz: f64,
}

impl LidarRobotAsset {
    /// Converts this asset section into a [`rne_sensor::LidarSpec`].
    ///
    /// The spec has no height offset: [`Self::mount_offset`] belongs to the sensor's pose.
    pub fn to_spec(&self) -> rne_sensor::LidarSpec {
        rne_sensor::LidarSpec {
            ray_count: self.ray_count,
            max_range_m: self.max_range_m,
            // The mount pose already holds the height.
            height_offset_m: 0.0,
            ..rne_sensor::LidarSpec::default()
        }
    }

    /// Returns the mount offset as a vector.
    pub fn mount_offset(&self) -> Vec3 {
        vec3_from_array(self.mount_offset_m)
    }
}

/// Wrist / end-effector camera section of a robot asset file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WristCameraRobotAsset {
    /// When false, no camera entity is spawned even if this section is present.
    #[serde(default = "default_wrist_camera_enabled")]
    pub enabled: bool,
    /// URDF link name used as the camera mount parent.
    #[serde(default = "default_wrist_camera_mount_link")]
    pub mount_link: String,
    /// Sensor mount offset from the parent link origin in meters.
    #[serde(default = "default_wrist_camera_mount_offset_m")]
    pub mount_offset_m: [f64; 3],
    /// Output width in pixels.
    #[serde(default = "default_wrist_camera_width")]
    pub width: u32,
    /// Output height in pixels.
    #[serde(default = "default_wrist_camera_height")]
    pub height: u32,
    /// Vertical field of view in radians.
    #[serde(default = "default_wrist_camera_fov_y_rad")]
    pub fov_y_rad: f64,
    /// Sensor publish rate in hertz.
    #[serde(default = "default_wrist_camera_update_rate_hz")]
    pub update_rate_hz: f64,
}

impl WristCameraRobotAsset {
    /// Converts this asset section into a [`rne_sensor::CameraSpec`].
    pub fn to_spec(&self) -> rne_sensor::CameraSpec {
        rne_sensor::CameraSpec {
            width: self.width,
            height: self.height,
            fov_y_rad: self.fov_y_rad,
            seed: 0,
            ..rne_sensor::CameraSpec::default()
        }
    }

    /// Returns the mount offset as a vector.
    pub fn mount_offset(&self) -> Vec3 {
        vec3_from_array(self.mount_offset_m)
    }
}

fn default_wrist_camera_enabled() -> bool {
    true
}

fn default_wrist_camera_mount_link() -> String {
    "gripper_base_link".into()
}

fn default_wrist_camera_mount_offset_m() -> [f64; 3] {
    [0.05, 0.0, 0.0]
}

fn default_wrist_camera_width() -> u32 {
    64
}

fn default_wrist_camera_height() -> u32 {
    48
}

fn default_wrist_camera_fov_y_rad() -> f64 {
    std::f64::consts::FRAC_PI_4
}

fn default_wrist_camera_update_rate_hz() -> f64 {
    10.0
}

/// Optional URDF visuals attached to diff-drive link entities.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VisualsRobotAsset {
    /// Path to a URDF file containing visual geometry, relative to the robot asset directory unless absolute.
    pub urdf: String,
}

/// Diff-drive section of a robot asset file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DiffDriveRobotAsset {
    /// Wheel radius in meters.
    #[serde(default = "default_wheel_radius_m")]
    pub wheel_radius_m: f64,
    /// Track width in meters.
    #[serde(default = "default_track_width_m")]
    pub track_width_m: f64,
    /// Base link half extents in meters.
    #[serde(default = "default_base_half_extents_m")]
    pub base_half_extents_m: [f64; 3],
    /// Maximum wheel velocity in radians per second.
    #[serde(default = "default_max_wheel_velocity_rad_s")]
    pub max_wheel_velocity_rad_s: f64,
    /// Initial base translation in meters.
    #[serde(default = "default_initial_translation_m")]
    pub initial_translation_m: [f64; 3],
    /// Wheel actuation model used when spawning the robot.
    ///
    /// `kinematic` (the default) moves the base straight from the wheel commands and
    /// passes through fixed obstacles; `joint_driven` drives it with wheel motors so
    /// obstacles stop it.
    #[serde(default)]
    pub drive_mode: DiffDriveDriveMode,
}

/// URDF section of a robot asset file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UrdfRobotAsset {
    /// Path to the URDF file, relative to the robot asset directory unless absolute.
    pub path: String,
    /// Initial base translation in meters.
    #[serde(default = "default_initial_translation_m")]
    pub initial_translation_m: [f64; 3],
    /// Initial base rotation as roll-pitch-yaw in radians.
    #[serde(default = "default_initial_rotation_rpy")]
    pub initial_rotation_rpy: [f64; 3],
    /// Rigid-body type applied to the URDF base link.
    #[serde(default)]
    pub base_body_type: UrdfBaseBodyType,
    /// When true, Rapier revolute joints and velocity motors are attached.
    #[serde(default)]
    pub articulation: bool,
    /// When true, collision geometry from the URDF is spawned.
    #[serde(default = "default_true")]
    pub collisions: bool,
    /// When true, mesh collision geometry is approximated by AABB colliders.
    #[serde(default = "default_true")]
    pub mesh_collisions: bool,
    /// When true, links belonging to this robot collide with one another.
    #[serde(default = "default_true")]
    pub self_collisions: bool,
    /// When true, the backend uses reduced-coordinate multibody joints.
    #[serde(default)]
    pub multibody: bool,
    /// When true, positive URDF inertial masses, centres of mass, and complete
    /// inertia tensors override legacy link defaults when declared.
    #[serde(default)]
    pub use_declared_inertial_masses: bool,
    /// When true, revolute/prismatic joint frames carry the URDF joint-origin
    /// rotation so joint angle zero matches the authored pose. Defaults to
    /// false (legacy axis-aligned frames); OnShape-style URDFs with
    /// non-identity joint `rpy` (e.g. SO101) must opt in.
    #[serde(default)]
    pub use_joint_origin_rpy: bool,
    /// When true, links reachable only through fixed joints (for example a
    /// foot welded to the calf) join the physics multibody instead of becoming
    /// free rigid bodies. Defaults to false for bit-identical legacy behavior.
    #[serde(default)]
    pub weld_fixed_children: bool,
}

/// Unit-bearing passive-dynamics override for one URDF joint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct UrdfJointPassiveDynamicsAsset {
    /// URDF joint name receiving the override.
    pub joint: String,
    /// Revolute regularized-Coulomb transition velocity in radians per second.
    pub coulomb_transition_velocity_rad_s: Option<f64>,
    /// Prismatic regularized-Coulomb transition velocity in metres per second.
    pub coulomb_transition_velocity_m_s: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
struct UrdfRobotAssetExtensions {
    #[serde(default)]
    preserve_collision_parts: bool,
    #[serde(default)]
    convex_mesh_collisions: bool,
    #[serde(default = "default_true")]
    parent_child_collisions: bool,
    #[serde(default)]
    fuse_fixed_children: bool,
    #[serde(default)]
    joint_passive_dynamics: Vec<UrdfJointPassiveDynamicsAsset>,
}

#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
pub(crate) struct RobotAssetExtensions {
    #[serde(default)]
    urdf: Option<UrdfRobotAssetExtensions>,
    #[serde(default)]
    lidar: Option<UrdfLidarExtensions>,
}

/// `[lidar]` keys of a URDF robot beyond the public [`LidarRobotAsset`].
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
pub(crate) struct UrdfLidarExtensions {
    /// Link that carries the sensor; the robot's root link when omitted.
    pub(crate) mount_link: Option<String>,
    /// Sensor position in the link's own axes; its origin when omitted.
    pub(crate) mount_offset_m: Option<[f64; 3]>,
    /// Turns the sensor in the link's own axes; level about the link's +Z when omitted.
    pub(crate) mount_rotation_rpy: Option<[f64; 3]>,
    /// Elevation channels; one plane when omitted.
    pub(crate) channel_count: Option<u16>,
    /// Lowest channel's elevation.
    pub(crate) min_elevation_rad: Option<f64>,
    /// Highest channel's elevation.
    pub(crate) max_elevation_rad: Option<f64>,
    /// Closest measurable range.
    pub(crate) min_range_m: Option<f64>,
}

impl UrdfLidarExtensions {
    /// Names the first key that only URDF robots understand.
    fn urdf_only_key(&self) -> Option<&'static str> {
        [
            (self.mount_link.is_some(), "mount_link"),
            (self.mount_rotation_rpy.is_some(), "mount_rotation_rpy"),
            (self.channel_count.is_some(), "channel_count"),
            (self.min_elevation_rad.is_some(), "min_elevation_rad"),
            (self.max_elevation_rad.is_some(), "max_elevation_rad"),
            (self.min_range_m.is_some(), "min_range_m"),
        ]
        .into_iter()
        .find_map(|(set, key)| set.then_some(key))
    }

    /// The scan these keys and the public section describe.
    pub(crate) fn to_spec(&self, asset: &LidarRobotAsset) -> rne_sensor::LidarSpec {
        let defaults = rne_sensor::LidarSpec::default();
        rne_sensor::LidarSpec {
            channel_count: self.channel_count.unwrap_or(defaults.channel_count),
            min_elevation_rad: self.min_elevation_rad.unwrap_or(defaults.min_elevation_rad),
            max_elevation_rad: self.max_elevation_rad.unwrap_or(defaults.max_elevation_rad),
            min_range_m: self.min_range_m.unwrap_or(defaults.min_range_m),
            ..asset.to_spec()
        }
    }
}

/// Parses the `[lidar]` keys of a URDF robot without changing public asset structs.
pub(crate) fn parse_urdf_lidar_extensions(
    text: &str,
    path: &Path,
) -> Result<UrdfLidarExtensions, AssetError> {
    let extensions: RobotAssetExtensions = toml::from_str(text)
        .map_err(|error| AssetError::invalid(path.display().to_string(), error.to_string()))?;
    Ok(extensions.lidar.unwrap_or_default())
}

fn validate_lidar(asset: &RobotAsset, text: &str, path: &Path) -> Result<(), AssetError> {
    let Some(lidar) = &asset.lidar else {
        return Ok(());
    };
    let extensions = parse_urdf_lidar_extensions(text, path)?;
    let invalid = |message: String| {
        Err(AssetError::invalid(
            path.display().to_string(),
            format!("[lidar] {message}"),
        ))
    };
    if asset.kind != RobotKind::Urdf {
        return match extensions.urdf_only_key() {
            Some(key) => invalid(format!("{key} needs kind = \"urdf\"")),
            None => Ok(()),
        };
    }
    let spec = extensions.to_spec(lidar);
    let finite = |values: Option<[f64; 3]>| values.is_none_or(|v| v.iter().all(|x| x.is_finite()));
    if spec.ray_count == 0 || spec.channel_count == 0 {
        return invalid("ray_count and channel_count must be at least 1".into());
    }
    if !(spec.min_range_m >= 0.0
        && spec.max_range_m > spec.min_range_m
        && spec.max_range_m.is_finite())
    {
        return invalid("needs 0 <= min_range_m < max_range_m".into());
    }
    if !(lidar.update_rate_hz.is_finite() && lidar.update_rate_hz > 0.0) {
        return invalid("update_rate_hz must be above zero".into());
    }
    if !(spec.min_elevation_rad <= spec.max_elevation_rad
        && spec.min_elevation_rad.abs() <= std::f64::consts::FRAC_PI_2
        && spec.max_elevation_rad.abs() <= std::f64::consts::FRAC_PI_2)
    {
        return invalid(
            "elevations must lie between -pi/2 and pi/2 rad, the minimum below the maximum".into(),
        );
    }
    if !finite(extensions.mount_offset_m) || !finite(extensions.mount_rotation_rpy) {
        return invalid("mount_offset_m and mount_rotation_rpy must be finite".into());
    }
    Ok(())
}

/// Base rigid-body type for URDF robot assets.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UrdfBaseBodyType {
    /// Kinematic base (default URDF spawn).
    #[default]
    Kinematic,
    /// Fixed base.
    Fixed,
    /// Dynamic base (mobile platforms).
    Dynamic,
}

impl DiffDriveRobotAsset {
    /// Converts this asset section into a [`DiffDriveConfig`].
    pub fn to_config(&self, model_name: &str) -> DiffDriveConfig {
        DiffDriveConfig {
            model_name: model_name.to_string(),
            wheel_radius_m: self.wheel_radius_m,
            track_width_m: self.track_width_m,
            base_half_extents_m: vec3_from_array(self.base_half_extents_m),
            max_wheel_velocity_rad_s: self.max_wheel_velocity_rad_s,
            initial_translation_m: vec3_from_array(self.initial_translation_m),
            drive_mode: self.drive_mode,
        }
    }
}

impl UrdfRobotAsset {
    /// Resolves the URDF path relative to a base directory.
    pub fn resolve_path(&self, base_dir: &Path) -> PathBuf {
        resolve_asset_path(&self.path, base_dir)
    }

    /// Builds a URDF spawn configuration from this asset section.
    pub fn to_spawn_config(&self) -> UrdfSpawnConfig {
        UrdfSpawnConfig {
            base_body_type: self.base_body_type.into(),
            attach_colliders: self.collisions,
            attach_mesh_colliders: self.mesh_collisions,
            self_collisions: self.self_collisions,
            use_declared_inertial_masses: self.use_declared_inertial_masses,
            ..UrdfSpawnConfig::default()
        }
    }

    /// Builds an articulation configuration from this asset section.
    pub fn to_articulation_config(&self) -> UrdfArticulationConfig {
        UrdfArticulationConfig {
            base_body_type: self.base_body_type.into(),
            multibody: self.multibody,
            use_joint_origin_rpy: self.use_joint_origin_rpy,
            weld_fixed_children: self.weld_fixed_children,
            ..UrdfArticulationConfig::default()
        }
    }
}

impl From<UrdfBaseBodyType> for RigidBodyType {
    fn from(value: UrdfBaseBodyType) -> Self {
        match value {
            UrdfBaseBodyType::Kinematic => RigidBodyType::Kinematic,
            UrdfBaseBodyType::Fixed => RigidBodyType::Fixed,
            UrdfBaseBodyType::Dynamic => RigidBodyType::Dynamic,
        }
    }
}

impl VisualsRobotAsset {
    /// Resolves the visuals URDF path relative to a base directory.
    pub fn resolve_urdf_path(&self, base_dir: &Path) -> PathBuf {
        resolve_asset_path(&self.urdf, base_dir)
    }
}

fn resolve_asset_path(path: &str, base_dir: &Path) -> PathBuf {
    let path = Path::new(path);
    if path.is_absolute() {
        path.to_path_buf()
    } else {
        base_dir.join(path)
    }
}

/// Loads a robot asset from a `.rne.robot.toml` file.
pub fn load_robot_asset(path: &Path) -> Result<RobotAsset, AssetError> {
    let text = std::fs::read_to_string(path).map_err(|error| AssetError::Io {
        path: path.display().to_string(),
        message: error.to_string(),
    })?;
    parse_robot_asset(&text, path)
}

/// Loads the opt-in compound collision extension without changing public asset structs.
pub fn load_robot_asset_collision_parts(path: &Path) -> Result<bool, AssetError> {
    let text = std::fs::read_to_string(path).map_err(|error| AssetError::Io {
        path: path.display().to_string(),
        message: error.to_string(),
    })?;
    parse_robot_asset_collision_parts(&text, path)
}

/// Parses the optional `urdf.preserve_collision_parts` TOML extension.
///
/// The default is false. Existing public asset/spawn struct literals remain compatible.
pub fn parse_robot_asset_collision_parts(text: &str, path: &Path) -> Result<bool, AssetError> {
    let extensions: RobotAssetExtensions = toml::from_str(text)
        .map_err(|error| AssetError::invalid(path.display().to_string(), error.to_string()))?;
    Ok(extensions
        .urdf
        .is_some_and(|urdf| urdf.preserve_collision_parts))
}

/// Loads the opt-in single-mesh convex collision extension.
pub fn load_robot_asset_convex_collisions(path: &Path) -> Result<bool, AssetError> {
    let text = std::fs::read_to_string(path).map_err(|error| AssetError::Io {
        path: path.display().to_string(),
        message: error.to_string(),
    })?;
    parse_robot_asset_convex_collisions(&text, path)
}

/// Parses `urdf.convex_mesh_collisions` (default false) without changing public asset structs.
pub fn parse_robot_asset_convex_collisions(text: &str, path: &Path) -> Result<bool, AssetError> {
    let extensions: RobotAssetExtensions = toml::from_str(text)
        .map_err(|error| AssetError::invalid(path.display().to_string(), error.to_string()))?;
    Ok(extensions
        .urdf
        .is_some_and(|urdf| urdf.convex_mesh_collisions))
}

/// Parses `urdf.fuse_fixed_children` (default false) without changing public asset structs.
///
/// True moves every link that hangs from the articulated tree only by fixed
/// joints (a foot, a bumper) into its parent body with
/// [`rne_urdf_import::fuse_urdf_fixed_children`], as MuJoCo fuses static
/// bodies, instead of leaving it a free body or, with `weld_fixed_children`, a
/// zero-degree-of-freedom multibody link.
pub fn parse_robot_asset_fuse_fixed_children(text: &str, path: &Path) -> Result<bool, AssetError> {
    let extensions: RobotAssetExtensions = toml::from_str(text)
        .map_err(|error| AssetError::invalid(path.display().to_string(), error.to_string()))?;
    Ok(extensions.urdf.is_some_and(|urdf| urdf.fuse_fixed_children))
}

/// Parses `urdf.parent_child_collisions` (default true) without changing public asset structs.
///
/// False marks the child link of every URDF joint with
/// [`rne_physics::ParentCollisionExclusion`], so a link never collides with its
/// parent, as in MJCF, while `self_collisions` keeps the other pairs of links
/// colliding.
pub fn parse_robot_asset_parent_child_collisions(
    text: &str,
    path: &Path,
) -> Result<bool, AssetError> {
    let extensions: RobotAssetExtensions = toml::from_str(text)
        .map_err(|error| AssetError::invalid(path.display().to_string(), error.to_string()))?;
    Ok(extensions
        .urdf
        .is_none_or(|urdf| urdf.parent_child_collisions))
}

/// Loads validated passive-dynamics extensions retained in a robot asset TOML.
///
/// The extension is deliberately parsed separately from [`UrdfRobotAsset`] so
/// adding it does not break downstream code that constructs that public struct.
pub fn load_robot_asset_passive_dynamics(
    path: &Path,
) -> Result<Vec<UrdfJointPassiveDynamicsAsset>, AssetError> {
    let text = std::fs::read_to_string(path).map_err(|error| AssetError::Io {
        path: path.display().to_string(),
        message: error.to_string(),
    })?;
    parse_robot_asset_passive_dynamics(&text, path)
}

/// Parses and validates passive-dynamics extensions from robot asset TOML.
pub fn parse_robot_asset_passive_dynamics(
    text: &str,
    path: &Path,
) -> Result<Vec<UrdfJointPassiveDynamicsAsset>, AssetError> {
    let asset: RobotAsset = toml::from_str(text)
        .map_err(|error| AssetError::invalid(path.display().to_string(), error.to_string()))?;
    let extensions: RobotAssetExtensions = toml::from_str(text)
        .map_err(|error| AssetError::invalid(path.display().to_string(), error.to_string()))?;
    let overrides = extensions
        .urdf
        .map(|urdf| urdf.joint_passive_dynamics)
        .unwrap_or_default();
    validate_robot_asset_passive_dynamics(&asset, &overrides, path)?;
    Ok(overrides)
}

/// Parses robot asset TOML from memory.
pub fn parse_robot_asset(text: &str, path: &Path) -> Result<RobotAsset, AssetError> {
    let asset: RobotAsset = toml::from_str(text)
        .map_err(|error| AssetError::invalid(path.display().to_string(), error.to_string()))?;
    let asset = validate_robot_asset(&asset, path)?;
    parse_robot_asset_passive_dynamics(text, path)?;
    validate_lidar(&asset, text, path)?;
    Ok(asset)
}

fn validate_robot_asset(asset: &RobotAsset, path: &Path) -> Result<RobotAsset, AssetError> {
    let path = path.display().to_string();
    match asset.kind {
        RobotKind::DiffDrive if asset.diff_drive.is_none() => {
            return Err(AssetError::invalid(
                path,
                "diff_drive section is required when kind = \"diff_drive\"",
            ));
        }
        RobotKind::Urdf if asset.urdf.is_none() => {
            return Err(AssetError::invalid(
                path,
                "urdf section is required when kind = \"urdf\"",
            ));
        }
        RobotKind::DiffDrive if asset.urdf.is_some() => {
            return Err(AssetError::invalid(
                path,
                "urdf section is not allowed when kind = \"diff_drive\"",
            ));
        }
        RobotKind::Urdf if asset.diff_drive.is_some() => {
            return Err(AssetError::invalid(
                path,
                "diff_drive section is not allowed when kind = \"urdf\"",
            ));
        }
        RobotKind::Urdf if asset.visuals.is_some() => {
            return Err(AssetError::invalid(
                path,
                "visuals section is not allowed when kind = \"urdf\"",
            ));
        }
        _ => {}
    }

    Ok(asset.clone())
}

fn validate_robot_asset_passive_dynamics(
    asset: &RobotAsset,
    overrides: &[UrdfJointPassiveDynamicsAsset],
    path: &Path,
) -> Result<(), AssetError> {
    let path = path.display().to_string();
    if !overrides.is_empty() {
        let articulation = asset.urdf.as_ref().is_some_and(|urdf| urdf.articulation);
        if !articulation {
            return Err(AssetError::invalid(
                path,
                "URDF passive-dynamics overrides require articulation = true",
            ));
        }
        let mut joint_names = HashSet::new();
        for dynamics in overrides {
            let transitions = [
                dynamics.coulomb_transition_velocity_rad_s,
                dynamics.coulomb_transition_velocity_m_s,
            ];
            let transition_count = transitions.iter().filter(|value| value.is_some()).count();
            let transitions_valid = transitions
                .iter()
                .flatten()
                .all(|value| value.is_finite() && *value > 0.0);
            if dynamics.joint.is_empty()
                || !joint_names.insert(dynamics.joint.as_str())
                || transition_count != 1
                || !transitions_valid
            {
                return Err(AssetError::invalid(
                    path,
                    "each URDF passive-dynamics override requires a unique non-empty joint and exactly one finite positive transition velocity",
                ));
            }
        }
    }
    Ok(())
}

fn default_wheel_radius_m() -> f64 {
    0.1
}

fn default_track_width_m() -> f64 {
    0.45
}

fn default_base_half_extents_m() -> [f64; 3] {
    [0.25, 0.15, 0.2]
}

fn default_max_wheel_velocity_rad_s() -> f64 {
    10.0
}

fn default_initial_translation_m() -> [f64; 3] {
    [0.0, 0.25, 0.0]
}

fn default_initial_rotation_rpy() -> [f64; 3] {
    [0.0, 0.0, 0.0]
}

fn default_true() -> bool {
    true
}

fn default_lidar_enabled() -> bool {
    true
}

fn default_lidar_ray_count() -> u32 {
    120
}

fn default_lidar_max_range_m() -> f64 {
    15.0
}

fn default_lidar_mount_offset_m() -> [f64; 3] {
    [0.0, 0.2, 0.0]
}

fn default_lidar_update_rate_hz() -> f64 {
    10.0
}

fn vec3_from_array(values: [f64; 3]) -> Vec3 {
    Vec3::new(values[0], values[1], values[2])
}

#[cfg(test)]
mod tests {
    use super::*;

    const DIFF_DRIVE: &str = include_str!("../tests/fixtures/diff_drive.rne.robot.toml");
    const URDF: &str = include_str!("../tests/fixtures/diff_drive_urdf.rne.robot.toml");

    #[test]
    fn lidar_keys_are_checked_for_the_robot_kind() {
        let path = Path::new("robot.toml");
        let urdf = "kind = \"urdf\"\nmodel_name = \"r\"\n[urdf]\npath = \"r.urdf\"\n[lidar]\n";
        let drive = "kind = \"diff_drive\"\nmodel_name = \"r\"\n[diff_drive]\n[lidar]\n";
        parse_robot_asset(&format!("{urdf}mount_link = \"laser\""), path).unwrap();
        parse_robot_asset(&format!("{drive}ray_count = 10"), path).unwrap();
        for (text, key) in [
            (format!("{drive}mount_link = \"laser\""), "mount_link"),
            (format!("{urdf}channel_count = 0"), "channel_count"),
            (format!("{urdf}min_range_m = 30.0"), "min_range_m"),
            (format!("{urdf}update_rate_hz = 0.0"), "update_rate_hz"),
            (format!("{urdf}min_elevation_rad = 0.5"), "elevations"),
            (
                format!("{urdf}mount_offset_m = [nan, 0.0, 0.0]"),
                "mount_offset_m",
            ),
        ] {
            let error = parse_robot_asset(&text, path).unwrap_err().to_string();
            assert!(error.contains(key), "{error}");
        }
    }

    #[test]
    fn parse_diff_drive_robot_asset() {
        let asset = parse_robot_asset(DIFF_DRIVE, Path::new("test.toml")).unwrap();
        assert_eq!(asset.kind, RobotKind::DiffDrive);
        assert_eq!(asset.model_name, "diff_drive");
        assert!(asset.diff_drive.is_some());
        assert!(asset.lidar.is_none());
    }

    #[test]
    fn parse_robot_asset_with_lidar() {
        let text = r#"
kind = "diff_drive"
model_name = "diff_drive"

[diff_drive]

[lidar]
ray_count = 90
mount_offset_m = [0.0, 0.25, 0.0]
"#;
        let asset = parse_robot_asset(text, Path::new("test.toml")).unwrap();
        let lidar = asset.lidar.expect("lidar section");
        assert!(lidar.enabled);
        assert_eq!(lidar.ray_count, 90);
        assert_eq!(lidar.mount_offset_m, [0.0, 0.25, 0.0]);
    }

    #[test]
    fn parse_urdf_robot_asset_with_spawn_options() {
        let text = r#"
kind = "urdf"
model_name = "mm_mobile"

[urdf]
path = "mm_mobile.urdf"
base_body_type = "dynamic"
initial_translation_m = [0.0, 0.25, 0.0]
articulation = true
collisions = false
mesh_collisions = false
self_collisions = false
multibody = true

[[urdf.joint_passive_dynamics]]
joint = "joint5"
coulomb_transition_velocity_rad_s = 0.04
"#;
        let asset = parse_robot_asset(text, Path::new("test.toml")).unwrap();
        let urdf = asset.urdf.expect("urdf section");
        assert_eq!(urdf.base_body_type, UrdfBaseBodyType::Dynamic);
        assert!(urdf.articulation);
        assert!(!urdf.collisions);
        assert!(!urdf.mesh_collisions);
        assert!(!urdf.self_collisions);
        assert!(urdf.multibody);
        assert_eq!(urdf.initial_translation_m, [0.0, 0.25, 0.0]);
        let overrides = parse_robot_asset_passive_dynamics(text, Path::new("test.toml")).unwrap();
        assert_eq!(overrides.len(), 1);
        assert_eq!(overrides[0].coulomb_transition_velocity_rad_s, Some(0.04));
    }

    #[test]
    fn parse_urdf_robot_asset() {
        let asset = parse_robot_asset(URDF, Path::new("test.toml")).unwrap();
        assert_eq!(asset.kind, RobotKind::Urdf);
        let urdf = asset.urdf.unwrap();
        assert_eq!(urdf.path, "minimal_diff_drive.urdf");
        assert!(!urdf.articulation);
        assert!(urdf.collisions);
        assert!(urdf.mesh_collisions);
        assert!(!parse_robot_asset_collision_parts(URDF, Path::new("test.toml")).unwrap());
        assert!(urdf.self_collisions);
        assert!(!urdf.multibody);
        assert_eq!(urdf.base_body_type, UrdfBaseBodyType::Kinematic);
    }

    #[test]
    fn convex_geometry_extension_defaults_off_and_rejects_wrong_type() {
        assert!(!parse_robot_asset_convex_collisions(URDF, Path::new("test.toml")).unwrap());
        let text = format!("{URDF}\nconvex_mesh_collisions = true\n");
        parse_robot_asset(&text, Path::new("test.toml")).unwrap();
        assert!(parse_robot_asset_convex_collisions(&text, Path::new("test.toml")).unwrap());
        assert!(parse_robot_asset_convex_collisions(
            &text.replace("= true", "= 42"),
            Path::new("test.toml")
        )
        .is_err());
    }

    #[test]
    fn fuse_fixed_children_extension_defaults_off_and_rejects_wrong_type() {
        let path = Path::new("test.toml");
        assert!(!parse_robot_asset_fuse_fixed_children(URDF, path).unwrap());
        assert!(!parse_robot_asset_fuse_fixed_children("kind = \"urdf\"\n", path).unwrap());
        let text = format!("{URDF}\nfuse_fixed_children = true\n");
        parse_robot_asset(&text, path).unwrap();
        assert!(parse_robot_asset_fuse_fixed_children(&text, path).unwrap());
        assert!(
            parse_robot_asset_fuse_fixed_children(&text.replace("= true", "= 42"), path).is_err()
        );
    }

    #[test]
    fn parent_child_collision_extension_defaults_on_and_rejects_wrong_type() {
        let path = Path::new("test.toml");
        assert!(parse_robot_asset_parent_child_collisions(URDF, path).unwrap());
        assert!(parse_robot_asset_parent_child_collisions("kind = \"urdf\"\n", path).unwrap());
        let text = format!("{URDF}\nparent_child_collisions = false\n");
        parse_robot_asset(&text, path).unwrap();
        assert!(!parse_robot_asset_parent_child_collisions(&text, path).unwrap());
        assert!(
            parse_robot_asset_parent_child_collisions(&text.replace("= false", "= 42"), path)
                .is_err()
        );
    }

    #[test]
    fn compound_geometry_option_reaches_urdf_import() {
        let text = format!("{URDF}\npreserve_collision_parts = true\n");
        parse_robot_asset(&text, Path::new("test.toml")).unwrap();
        assert!(parse_robot_asset_collision_parts(&text, Path::new("test.toml")).unwrap());
        let bad = text.replace(
            "preserve_collision_parts = true",
            "preserve_collision_parts = 42",
        );
        assert!(parse_robot_asset(&bad, Path::new("test.toml")).is_err());
    }

    #[test]
    fn shipped_openarm_pair_uses_declared_inertial_masses() {
        let manifests = [
            include_str!("../../../assets/robots/openarm_v2_left.rne.robot.toml"),
            include_str!("../../../assets/robots/openarm_v2_right.rne.robot.toml"),
        ];

        for manifest in manifests {
            let asset = parse_robot_asset(manifest, Path::new("openarm.rne.robot.toml")).unwrap();
            let urdf = asset.urdf.expect("OpenArm URDF section");
            assert!(urdf.use_declared_inertial_masses);
            assert!(urdf.to_spawn_config().use_declared_inertial_masses);
        }
    }

    #[test]
    fn rejects_missing_diff_drive_section() {
        let text = r#"
kind = "diff_drive"
model_name = "diff_drive"
"#;
        let error = parse_robot_asset(text, Path::new("bad.toml")).unwrap_err();
        assert!(matches!(error, AssetError::Invalid { .. }));
    }

    #[test]
    fn rejects_invalid_urdf_passive_dynamics_override() {
        let text = r#"
kind = "urdf"
model_name = "arm"

[urdf]
path = "arm.urdf"

[[urdf.joint_passive_dynamics]]
joint = "joint5"
coulomb_transition_velocity_rad_s = 0.0
"#;
        let error = parse_robot_asset(text, Path::new("bad.toml")).unwrap_err();
        assert!(matches!(error, AssetError::Invalid { .. }));

        let mixed_units = text.replace(
            "coulomb_transition_velocity_rad_s = 0.0",
            "coulomb_transition_velocity_rad_s = 0.04\ncoulomb_transition_velocity_m_s = 0.02",
        );
        let error = parse_robot_asset(&mixed_units, Path::new("bad.toml")).unwrap_err();
        assert!(matches!(error, AssetError::Invalid { .. }));
    }
}
