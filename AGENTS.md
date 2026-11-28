# AGENTS.md

## Project

Robot Native Engine (RNE) is an open-source robot-native game engine.

Robots are not plugins. The core concepts are:

- World Entity
- Robot Entity
- Sensor Entity
- Actuator Entity
- Agent Entity
- Episode Entity

ROS2 is an adapter only. Do not add ROS2, rclrs, rclcpp, DDS, or ROS message dependencies to core crates.

## Repository Layout

- `crates/rne_core`: app, schedule, time, runner control, events, diagnostics
- `crates/rne_math`: vectors, transforms, units, spatial math
- `crates/rne_ecs`: ECS wrapper and shared entity conventions
- `crates/rne_world`: world entity, scene index, frame graph
- `crates/rne_robot`: robot/link/joint/actuator components and systems
- `crates/rne_dynamics`: backend-neutral articulated-body dynamics (CRBA mass matrix, recursive Newton-Euler inverse dynamics, O(n) articulated-body forward dynamics, floating base, center of mass and Jacobians, hard-contact time stepping with an exact friction cone, joint and effort limits, and implicit PD)
- `crates/rne_legged`: backend-neutral legged walking templates (LIPM/DCM, capture-point foot placement, ZMP preview control, footstep plans)
- `crates/rne_wbc`: backend-neutral whole-body control (weighted inverse dynamics, contact and friction handling, joint torque recovery)
- `crates/rne_oc`: backend-neutral multi-contact optimal control (DDP shooting solver, numerical dynamics derivatives, articulated dynamics adapter)
- `crates/rne_locomotion`: native legged locomotion on generated terrain (quadruped scene and leg kinematics, feedback trot, randomized terrain RL episodes)
- `crates/rne_physics`: physics backend traits only
- `crates/rne_physics_rapier`: Rapier implementation
- `crates/rne_physics_analytic`: deterministic collision-free analytic backend
- `crates/rne_physics_native`: native articulated backend on `rne_dynamics` hard-contact stepping
- `crates/rne_planning`: backend-neutral joint-space planning scene, kinematic goal constraints, planners, and planning pipeline
- `crates/rne_sensor`: sensor traits, specs, outputs, noise models
- `crates/rne_render`: render traits only
- `crates/rne_render_wgpu`: wgpu renderer
- `crates/rne_render_cpu`: deterministic multi-threaded CPU ray tracer (`RenderBackend` without a GPU; color, depth and item-id maps)
- `crates/rne_asset`: asset database and import pipeline
- `crates/rne_data`: typed DataBus, stream IDs, frame payloads
- `crates/rne_nav`: backend-neutral occupancy grids, costmaps, tiled maps, plan/control, multi-robot avoidance, and timestamped transform tree
- `crates/rne_slam`: deterministic 2D scan matching, online occupancy SLAM, Monte Carlo localization, and a GNSS-outdoors / LiDAR-indoors localization arbiter
- `crates/rne_explore`: active SLAM decisions (frontier clusters, reachability, information gain, goal selection with hysteresis); returns goals, does not plan, drive or estimate
- `modules/robot-foresight` (`robot_foresight`): forecasts of future world states (multimodal predicted agents with growing uncertainty; classical, learned and blended forecasters) the hybrid pipeline in which learned and classical proposers, refiners, critics and certifiers are interchangeable, and a detection tracker (ported from `rne_nav`)
- `modules/robot-navigation` (`robot_navigation`): 3D space-time navigation on `robot_foresight` (voxel maps, space-time A*, learned velocity policy proposer, forecast certifier) and, in `planar`, the whole non-ECS 2D stack ported from `rne_nav` (grids, costmaps and layers, A*, pure pursuit, DWA, avoidance, recovery, behaviour trees, EKF, NavSat, transform tree, map I/O, multi-floor buildings)
- `modules/robot-manipulation` (`robot_manipulation`): forecast-aware arm motion and grasp planning on `robot_foresight` (DH chains and IK, path-velocity decomposition, RRT-Connect, learned via-point prior, antipodal grasps, learned grasp scorer)
- `crates/rne_gnss`: ray-traced GNSS simulation (WGS-84 geodesy, GPS/Galileo/QZSS orbits and broadcast ephemerides, building occlusion against boxes or a BVH triangle mesh, multi-bounce reflections, knife-edge diffraction, dual-frequency code/carrier/Doppler observations, multi-antenna rigs, built-in SPP with RAIM)
- `crates/rne_ai`: agent, observation, action, reward, policy traits
- `crates/rne_accelerator_contract`: vendor-neutral manifest, runtime, and accelerator evidence readers
- `crates/rne_plugin`: plugin manifest and loading interfaces
- `crates/rne_traffic`: backend-neutral traffic semantics, topology, signals, and routing
- `crates/rne_plugin`: plugin manifest, controller-plugin boundary, dynamic loading of controller plugins through a versioned C ABI, and authoring scaffolds
- `crates/rne_plugin_example_velocity_servo`: minimal loadable controller plugin (shared library)
- `crates/rne_openscenario`: minimal OpenSCENARIO 1.0 scenario import (offline importer)
- `crates/rne_sdf`: minimal SDF model import (SDF → URDF, offline importer)
- `crates/rne_mjcf`: minimal MuJoCo MJCF model import (MJCF → URDF, offline importer)
- `crates/rne_sumo`: minimal SUMO `.net.xml` road-network import (offline importer → `.rne.traffic.json`)
- `crates/rne_traci`: minimal TraCI client for live SUMO co-simulation
- `adapters/ros2`: ROS2 adapter. ROS2 dependencies are allowed here only.
- `adapters/ssl`: RoboCup SSL simulation-protocol UDP adapter (protobuf). Keep core crates free of SSL protobuf.
- `adapters/gnsspp`: libgnss++ (C++20) adapter: SPP, RTK and moving-baseline RTK on `rne_gnss` observations. Keep core crates free of libgnss++ and C++.
- `adapters/hardware`: process-isolated hardware gateway adapters.
- `adapters/hardware/rne_hardware_gateway`: bounded TaskSpec-bound playback/shadow/HIL/live gateway contracts
- `examples`: runnable examples
- `tests`: integration, determinism, and golden tests
- `docs/adr`: architecture decision records

## Commands

Use these commands before submitting changes:

```bash
cargo fmt --all
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo run -p xtask -- ci-headless
cargo run -p xtask -- ci
```

For a single crate:

```bash
cargo test -p rne_core
cargo clippy -p rne_core --all-targets -- -D warnings
```

## Coding Rules

- Keep core crates ROS2-free.
- Do not introduce global mutable state.
- Do not use wall-clock time inside simulation logic. Use SimClock.
- Do not make rendering required for simulation tests.
- Do not put physics-engine-specific handles in rne_robot or rne_world.
- Do not expose Rapier, MuJoCo, PhysX, or Bullet types through rne_physics public traits.
- All public structs must derive Debug where reasonable.
- Public APIs must have rustdoc.
- All new components go in `components.rs`.
- All new systems go in `systems.rs`.
- All new resources go in `resources.rs`.
- All new events go in `events.rs`.
- Use explicit units in field names: `_m`, `_rad`, `_s`, `_hz`, `_nm`.
- Prefer small immutable data structs.
- Use `unsafe` only with a `// SAFETY:` explanation and a test covering the invariant.
- Any new plugin must include a manifest and a minimal example.
- Any new adapter must not change core types to fit the external system.
- Any new sensor must define timestamp behavior, latency behavior, and noise behavior.
- Any new actuator must define limits and failure behavior.
- Any new feature must include tests and a short docs update.
- Record changes as fragments in `changelog.d/<section>/<name>.md` (see `changelog.d/README.md`); do not edit `CHANGELOG.md`'s `[Unreleased]` section directly.

## Testing Requirements

For each feature, add at least one of:

- Unit test in the crate
- Integration test in `tests/integration`
- Determinism test in `tests/determinism`
- Golden serialization test in `tests/golden`
- Runnable example in `examples`

Simulation logic must be testable in headless mode.

## Determinism Requirements

- Use deterministic ordering for entity iteration where results are externally visible.
- Do not use random numbers without an explicit seed from WorldRandom.
- Replay tests must compare stable hashes of world state.
- Floating point comparisons must use crate-approved tolerances.

## Module Boundary Rules

Allowed dependencies:

- `rne_math` depends on no RNE crate.
- `rne_core` may depend on `rne_math`.
- `rne_ecs` may depend on `rne_core` and `rne_math`.
- `rne_world` may depend on `rne_ecs`, `rne_core`, `rne_math`.
- `rne_robot` may depend on `rne_world`, `rne_ecs`, `rne_math`, `rne_core`.
- `rne_physics` may depend on `rne_robot`, `rne_world`, `rne_ecs`, `rne_math`.
- `rne_dynamics` may depend on `rne_physics`, `rne_robot`, `rne_world`, `rne_ecs`, `rne_math`.
- `rne_legged` may depend on `rne_dynamics`, `rne_robot`, `rne_world`, `rne_ecs`, `rne_math`.
- `rne_wbc` may depend on `rne_dynamics`, `rne_robot`, `rne_world`, `rne_ecs`, `rne_math`.
- `rne_oc` may depend on `rne_dynamics`, `rne_robot`, `rne_world`, `rne_ecs`, `rne_math`.
- `rne_locomotion` may depend on `rne_dynamics`, `rne_physics`, `rne_ai`, `rne_urdf_import`, `rne_robot`, `rne_world`, `rne_ecs`, `rne_math`.
- `rne_physics_native` may depend on `rne_physics`, `rne_dynamics`, `rne_robot`, `rne_world`, `rne_ecs`, `rne_core`, `rne_math`.
- `rne_physics_rapier` may depend on `rne_physics` and Rapier.
- `rne_sensor` may depend on `rne_physics`, `rne_render`, `rne_data`.
- `rne_render_wgpu` may depend on `rne_render` and wgpu.
- `rne_render_cpu` may depend on `rne_render`, `rne_math`, `rne_core`, and glam.
- `rne_traffic` may depend on `rne_core`, `rne_ecs`, `rne_math`, and `rne_world`.
- `rne_nav` may depend on `rne_core`, `rne_ecs`, `rne_math`, and `rne_world`.
- `rne_planning` may depend on `rne_robot`, `rne_ecs`, and `rne_math`.
- `rne_slam` may depend on `rne_nav`, `rne_core`, `rne_ecs`, and `rne_math`.
- `rne_explore` may depend on `rne_nav`, `rne_slam`, `rne_core`, `rne_ecs`, and `rne_math`; not on a renderer, a physics backend, ROS 2 or visloc-rs.
- `rne_gnss` may depend on `rne_core` and `rne_math`.
- `robot_foresight` may depend on `glam`, `serde`, `serde_json` and `thiserror` only (no RNE crate), so it can move to its own repository unchanged.
- `robot_navigation` may depend on `robot_foresight`, `glam`, `serde`, `serde_json` and `thiserror` only; `robot_manipulation` on `robot_foresight`, `glam` and `serde` only.
- `rne_accelerator_contract` may depend on `rne_ai`; vendor runtime dependencies remain in adapters.
- Offline importers such as `rne_plateau` may depend on `rne_traffic`.
- `adapters/*` may depend on external ecosystems such as ROS2.

Forbidden:

- Core crates must not depend on `adapters/*`.
- Core crates must not depend on ROS2.
- `rne_robot` must not depend on Rapier, MuJoCo, PhysX, or Bullet.
- `rne_dynamics` must not depend on a physics backend, a renderer, ROS 2, or an
  external dynamics library (Pinocchio, RBDL, Crocoddyl); it builds on
  `rne_robot` and `rne_physics` model components without changing them.
- `rne_legged` must not depend on a renderer, physics backend, ROS 2, or an
  external planning/control stack; it provides deterministic template planners
  that a physics backend or policy layer can consume.
- `rne_wbc` must not depend on a renderer, physics backend, ROS 2, or an
  external control stack; it builds on `rne_dynamics` and `rne_robot` types
  without changing them.
- `rne_oc` must not depend on a renderer, physics backend, ROS 2, or an external
  optimal-control/dynamics library (Crocoddyl, Pinocchio, RBDL); it builds on
  `rne_dynamics` types without changing them.
- `rne_locomotion` must not depend on a renderer, physics backend, or ROS 2; it
  simulates with `rne_dynamics` directly.
- `rne_physics_native` must not depend on another physics engine, a renderer,
  or ROS 2.
- `rne_render_cpu` must not depend on a GPU API, a physics backend, or ROS 2.
- `rne_sensor` must not require a renderer unless the specific sensor is camera-like.
- `rne_traffic` must not depend on a renderer, physics backend, geospatial importer,
  robotics adapter, or external traffic simulator.
- `rne_nav` must not depend on a renderer, physics backend, ROS 2, or external
  navigation/SLAM stack; the ROS 2 adapter maps its types without changing them.
- `rne_planning` must not depend on a renderer, physics backend, ROS 2, or an
  external motion-planning library; it builds on `rne_robot` types without
  changing them.
- `rne_slam` must not depend on a renderer, physics backend, ROS 2, or external
  SLAM stack; it builds on `rne_nav` types without changing them.
- `robot_foresight`, `robot_navigation` and `robot_manipulation` must not
  depend on any RNE crate, a renderer, a physics backend, ROS 2 or Nav2, or a
  learning runtime; learned models enter through `robot_foresight::
  InferenceModel`, implemented in an adapter or example. RNE crates may
  depend on them, not the other way round.
- `rne_gnss` must not depend on a renderer, physics backend, ROS 2, or an
  external GNSS library; external solvers such as libgnss++ consume its
  observations through `adapters/gnsspp`, and consumers such as `rne_slam`
  take fixes through their own plain types.

## Pull Request Definition of Done

A PR is done when:

- Code is formatted.
- Clippy passes with `-D warnings`.
- Tests pass.
- New public APIs have rustdoc.
- Architecture docs are updated if boundaries changed.
- A runnable example or test demonstrates the behavior.
- No forbidden dependency was added.
