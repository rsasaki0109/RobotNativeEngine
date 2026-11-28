//! Planar (2D) navigation: the classical stack ported from `rne_nav`.
//!
//! Ported (ADR 037) so that a robot that only needs a plane gets the full 2D
//! stack from this crate without depending on RNE. Behaviour and tests are
//! unchanged from the source; only `rne_math` types were replaced by `glam`
//! (`rne_math::Vec3` is `glam::DVec3`) and by [`Transform3`], ported here.
//! The ECS glue of `rne_nav` (components, resources, systems) is not ported.
//!
//! * Maps: [`OccupancyGrid`], [`TiledOccupancyGrid`], [`Costmap`] with
//!   [`VoxelLayer`], keepout and speed layers, [`ElevationMap`] and
//!   [`apply_terrain_layer`], [`merge_maps`], JSON map I/O.
//! * Sensing: [`LaserScan2d`] and point-cloud integration, [`TfBuffer`],
//!   [`EkfFusion`], [`NavSatTransform`], and a 2D [`ObstacleTracker`] with
//!   predictive command selection (`robot_foresight` has the 3D tracker).
//! * Planning and control: [`plan_path`], pure pursuit, [`DwaPlanner`],
//!   [`avoid_velocities`], behaviour trees, recovery behaviours, drive models,
//!   multi-robot [`TrafficCoordinator`].
//! * Buildings: multi-floor [`BuildingMap`] routing, elevators and call
//!   buttons, building description files.

pub mod avoidance;
pub mod behavior_tree;
pub mod building;
pub mod building_io;
pub mod call_button;
pub mod control;
pub mod coordination;
pub mod costmap;
pub mod drive;
pub mod dwa;
pub mod dynamic;
pub mod elevation;
pub mod elevator;
pub mod fusion;
pub mod grid;
pub mod layers;
pub mod map_io;
pub mod map_merge;
pub mod navsat;
pub mod path;
pub mod planner;
pub mod points;
pub mod pose2d;
pub mod recovery;
pub mod scan;
pub mod terrain;
pub mod tf;
pub mod tile;
pub mod transform3;

pub use avoidance::{avoid_velocities, rollout_collides, AvoidanceConfig, CircularObstacle};
pub use behavior_tree::{Action, BtContext, BtNode, BtStatus, Condition, Selector, Sequence};
pub use building::{
    plan_building_route, BuildingError, BuildingMap, BuildingRoute, Floor, FloorId, FloorPosition,
    FloorTransition, RouteCosts, RouteLeg, TransitionKind,
};
pub use building_io::{
    BuildingDescription, BuildingIoError, FloorEntry, TransitionEntry, RNE_BUILDING_FORMAT,
    RNE_BUILDING_VERSION,
};
pub use call_button::{
    ButtonContact, CallButton, CallButtonError, CallButtonSpec, CallButtonState,
};
pub use control::{pure_pursuit_follow, FollowResult, PurePursuitConfig, VelocityCommand2d};
pub use coordination::{TrafficConfig, TrafficCoordinator, TrafficError};
pub use costmap::{
    Costmap, CostmapConfig, COST_FREE, COST_INSCRIBED, COST_LETHAL, COST_NO_INFORMATION,
};
pub use drive::{
    AckermannDrive, DifferentialDrive, DriveActuation, DriveError, DriveFault, DriveKind,
    DriveLimits, DriveOutput, MecanumDrive, MobileBase, WheelSpeeds,
};
pub use dwa::{DwaConfig, DwaError, DwaOutcome, DwaPlanner};
pub use dynamic::{
    predictive_collision, select_predictive_command, Detection, DynamicError, ObstacleTracker,
    ObstacleTrackerConfig, PredictiveConfig, Track,
};
pub use elevation::{ElevationCell, ElevationConfig, ElevationMap, ElevationReport};
pub use elevator::{Elevator, ElevatorError, ElevatorSpec, ElevatorState};
pub use fusion::{
    map_from_odom, wrap_angle, EkfConfig, EkfFusion, FusionError, PoseWithCovariance2d,
};
pub use grid::{GridCoord, GridError, OccupancyGrid};
pub use layers::{KeepoutZone, SpeedFilter, SpeedLimitZone, VoxelConfig, VoxelLayer};
pub use map_io::{
    from_map_json, load_map, save_map, to_map_json, MapIoError, RNE_MAP_FORMAT, RNE_MAP_VERSION,
};
pub use map_merge::{merge_maps, MapMergeError};
pub use navsat::{NavSatError, NavSatTransform, EARTH_RADIUS_M};
pub use path::{ClosestPoint, Path2d, PathError};
pub use planner::{plan_path, GlobalPlannerConfig, PlanError};
pub use points::integrate_point_cloud;
pub use pose2d::Pose2d;
pub use recovery::{
    clear_costmap_around, RecoveryAction, RecoveryBehavior, RecoveryError, RecoveryOutcome,
    RecoverySequence, RecoveryStatus, CLEAR_LOG_ODDS,
};
pub use scan::{integrate_scan, LaserScan2d, ScanIntegrationConfig, ScanIntegrationReport};
pub use terrain::{apply_terrain_layer, TerrainConfig, TerrainReport};
pub use tf::{FrameId, StampedTransform, TfBuffer, TfError};
pub use tile::TiledOccupancyGrid;
pub use transform3::Transform3;
