//! Scene and robot asset formats for Robot Native Engine.

#![deny(missing_docs)]

pub mod error;
pub mod pipeline;
pub mod robot;
pub mod run;
pub mod scene;
pub mod spawn;
mod unused;
pub mod visual;

pub use error::AssetError;
pub use pipeline::{
    inspect_asset, is_robot_asset_path, is_scene_asset_path, load_scene_bundle, mesh_package_roots,
    parse_scene_bundle, parse_scene_bundle_with_sources, scene_dependency_paths, smoke_spawn_scene,
    validate_asset, validate_robot_references, validate_robot_references_with_sources,
    AssetHotReloader, AssetRevision, SceneAssetBundle, ValidatedAsset,
};
pub use robot::{
    load_robot_asset, load_robot_asset_collision_parts, load_robot_asset_convex_collisions,
    load_robot_asset_passive_dynamics, parse_robot_asset, parse_robot_asset_collision_parts,
    parse_robot_asset_convex_collisions, parse_robot_asset_fuse_fixed_children,
    parse_robot_asset_parent_child_collisions, parse_robot_asset_passive_dynamics, LidarRobotAsset,
    RobotAsset, RobotKind, UrdfJointPassiveDynamicsAsset, UrdfRobotAsset, VisualsRobotAsset,
    WristCameraRobotAsset,
};
pub use run::{
    load_run_manifest, parse_run_manifest, RunClock, RunController, RunControllerKind,
    RunJointTrajectory, RunManifest, RunOutput, RunPhysics, RunPhysicsBackend,
    RunPhysicsCapability, RunScenario, RunSensorKind, RunSensorSubscription, RunTrajectoryWaypoint,
    RUN_MANIFEST_VERSION,
};
pub use scene::{
    load_scene_asset, parse_scene_asset, parse_scene_mesh_collision_names, parse_scene_robots,
    SceneAsset, SceneCollisionAsset, SceneDeformableAsset, SceneDeformableMaterialAsset,
    SceneObjectAsset, SceneObstacleAsset, SceneTaskMarkerAsset, SceneVisualAsset,
};
pub use spawn::{
    load_and_spawn_scene, spawn_robot_asset, spawn_robot_asset_with_sources, spawn_scene,
    spawn_scene_bundle, spawn_scene_with_sources, LidarMountSpawned, RobotSensorMounts,
    SpawnSceneOptions, SpawnedRobot, SpawnedScene, UrdfSourceMap, WristCameraMountSpawned,
};
pub use unused::{unused_robot_keys, unused_scene_keys};
pub use visual::{
    load_visual_manifest, parse_visual_manifest, validate_visual_manifest, VisualBudget,
    VisualLink, VisualManifest, MM_MOBILE_LIFT_COORDINATE_SYSTEM, MM_MOBILE_LIFT_MODEL_NAME,
    MM_MOBILE_LIFT_REQUIRED_LINKS, MM_MOBILE_LIFT_VISUAL_MANIFEST_VERSION,
};
