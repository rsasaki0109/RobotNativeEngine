<p align="center">
  <a href="docs/media/rne-montage.mp4">
    <picture>
      <source media="(prefers-reduced-motion: reduce)" srcset="docs/media/rne-montage.png">
      <img src="docs/media/rne-montage.webp" alt="Montage of RNE demos: a wall of twelve simulations running at once around the title, then quick cuts of cars racing upside down through a loop above a city, a Unitree G1 leaping over a parkour course and vaulting a wall on its hands, a racing drone clipping a turning bar and falling, a car knocking a sliding block off its mount, a G1 backflip, a G1 and a Go2 opening the way for each other, a Go2 turning a door knob, manipulation, LiDAR and visual SLAM, a G1 recovering from a kick, warehouse robots and GNSS ray tracing" width="900">
    </picture>
  </a>
  <br>
  <sub><a href="docs/media/rne-montage.mp4">Watch as MP4</a> · cut from the captures below and in <a href="docs/DEMOS.md">More demos</a>, some sped up or slowed · apartment: <a href="https://aihabitat.org/datasets/replica_cad/">ReplicaCAD</a>, CC BY 4.0</sub>
</p>

# Robot Native Engine

**Robots are not plugins.** RNE is a Rust game engine built around robots:
deterministic simulation, synthetic sensors, embodied AI and policy evaluation.

[![Release](https://img.shields.io/github/v/release/rsasaki0109/RobotNativeEngine?include_prereleases)](https://github.com/rsasaki0109/RobotNativeEngine/releases)
[![CI](https://github.com/rsasaki0109/RobotNativeEngine/actions/workflows/ci.yml/badge.svg)](https://github.com/rsasaki0109/RobotNativeEngine/actions/workflows/ci.yml)

<p align="center">
  <a href="https://rsasaki0109.github.io/RobotNativeEngine/"><b>Try it in your browser</b></a> ·
  <a href="#quickstart">Quickstart</a> ·
  <a href="docs/GETTING_STARTED.md">Getting started</a> ·
  <a href="#showcase">Showcase</a> ·
  <a href="docs/DEMOS.md">More demos</a> ·
  <a href="#documentation">Documentation</a>
</p>

- **Headless and replayable.** Fixed steps, explicit seeds and stable entity
  order: the same run gives the same digest. No renderer needed.
- **Robots, sensors, actuators, agents and episodes are entities** in the
  world, not add-ons to a scene graph.
- **Swappable backends.** Rapier or native articulated physics; wgpu or CPU
  ray-traced rendering, behind engine-neutral traits.
- **ROS 2 is an optional adapter,** never a core dependency.

## Quickstart

With Python 3.9 or newer on Linux, macOS or Windows. No Rust or GPU is needed for
these commands:

```bash
pip install rne_py                                # in a virtual environment

rne-asset new my_sim                              # a robot, a box and a wall
rne-asset preview my_sim/demo.rne.run.toml        # draw the run to preview.png
rne-asset run my_sim/demo.rne.run.toml            # simulate it and record a replay
```

<img src="docs/media/getting-started-starter.webp" alt="The starter project: a blue two-wheeled robot drives forward, pushes an orange box and stops when the box meets a wall" width="420">

To build from source instead, see [Install](docs/GETTING_STARTED.md#from-source).

[**Getting started**](docs/GETTING_STARTED.md) goes on from here: change the
scene, bring your robot and your room, write a controller, train a policy.

**Bring your own robot and environment** with one command. It copies the
meshes, puts the robot on the floor, checks that it simulates and says what is
missing from the model:

```bash
rne-asset new my_robot --urdf robot.urdf --environment room.glb
```

| I want to | Start here |
| --- | --- |
| Import my URDF, room or terrain, or fix one that breaks | [Bring your robot](docs/BRING_YOUR_ROBOT.md) |
| Move a robot by hand, with RGB, depth and LiDAR views (GPU) | [Robot workbench](docs/ROBOT_WORKBENCH.md): `cargo run --release --locked -p robot_workbench` |
| Write my own controller | [Getting started, step 6](docs/GETTING_STARTED.md#6-write-a-controller) |
| Train a policy in Python | [Getting started, step 7](docs/GETTING_STARTED.md#7-train-in-python) |
| Connect ROS 2 | [ROS 2](#ros-2) |
| Read working code | [Examples](examples/README.md) |

## Showcase

One demo per idea, rendered by wgpu from deterministic simulation or pinned
camera state. The gates and regeneration commands are in
[README showcase acceptance](docs/README_SHOWCASE.md).

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/media/kitti-splat-hero.png">
    <img src="docs/media/kitti-splat-hero.gif" alt="A real KITTI street rebuilt as 3D Gaussian Splatting from LiDAR SLAM poses and used as a driving simulator: added cars next to the real photo, a free look-around at a paused photo, a parked car cutting in front of the ego car under Intelligent Driver Model control, and a fast-forward over the whole 2.2 km drive with a LiDAR map minimap" width="900">
  </picture>
  <br><b>A real street as a driving simulator</b><br>
  <sub>A 2.2 km KITTI drive rebuilt as 3D Gaussian Splatting. The cars are movable splats: one cuts in, and the ego car brakes under the Intelligent Driver Model. KITTI is CC BY-NC-SA 3.0 (non-commercial); the data is not in the repository. <a href="docs/KITTI_SPLAT_DRIVE.md">how it is made</a> · <a href="examples/160_kitti_splat_drive/traffic.rs">source</a></sub>
</p>

<table>
  <tr>
    <td width="50%" align="center">
      <picture>
        <source media="(prefers-reduced-motion: reduce)" srcset="docs/media/house-mobile-manipulation.png">
        <img src="docs/media/house-mobile-manipulation.gif" alt="PBR mobile manipulator grasping, lifting, carrying, and placing an object in a real captured indoor 3DGS environment with live wrist RGB-D and a 2D task trace" width="460">
      </picture>
      <br><b>Grasping in a real captured room</b><br>
      <sub>A mobile manipulator picks, carries and places a block inside a photo-derived 3DGS interior, guided by its own wrist RGB-D. The block is locked to the gripper once both pads have closed on it, and the base cannot slip or tip. <a href="docs/media/house-mobile-manipulation.json">metadata</a> · <a href="examples/89_house_mobile_lift_hero/main.rs">source</a></sub>
    </td>
    <td width="50%" align="center">
      <picture>
        <source media="(prefers-reduced-motion: reduce)" srcset="docs/media/showcase-openarm.png">
        <img src="docs/media/showcase-openarm.gif" alt="Official OpenArm v2 bimanual robot picking up a canister, handing it to the other gripper, and standing it on a target pad under delayed joint-feedback control with live telemetry" width="460">
      </picture>
      <br><b>Two arms, one handover</b><br>
      <sub>OpenArm v2 passes a canister from hand to hand. Each grasp waits for real fingertip contact; from then on the canister is fixed to that hand until it lets go. The 960 steps replay exactly. <a href="docs/media/showcase-openarm.json">metadata</a> · <a href="examples/90_showcase_captures/openarm.rs">source</a></sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <picture>
        <source media="(prefers-reduced-motion: reduce)" srcset="docs/media/showcase-factory.png">
        <img src="docs/media/showcase-factory.gif" alt="Unitree G1 humanoid at a belt conveyor, lowering its right hand onto each part the belt stops in front of it, with a lamp stack turning green as each part is touched" width="460">
      </picture>
      <br><b>A humanoid on a moving line</b><br>
      <sub>Friction carries loose parts down a belt. The G1 rests its hand on each one, and the lamp turns green only on contact. It has the real G1's 34 kg and torque limits, and balances on its feet under whole-body control. <a href="docs/media/showcase-factory.json">metadata</a> · <a href="examples/90_showcase_captures/factory.rs">source</a></sub>
    </td>
    <td width="50%" align="center">
      <picture>
        <source media="(prefers-reduced-motion: reduce)" srcset="docs/media/showcase-go2-door.png">
        <img src="docs/media/showcase-go2-door.gif" alt="A Unitree Go2 with an arm on its back grips and turns a door knob, pushes the swing door open, walks through the doorway, walks around the open door and pushes it shut from the other side, with its Livox Mid-360 returns drawn coloured by height and a close-up of the gripper on the knob" width="460">
      </picture>
      <br><b>A quadruped that opens doors</b><br>
      <sub>The Go2 turns the knob, pushes through and shuts the door behind it, steering only on its own Mid-360 LiDAR. Once both fingers are on the knob it is fixed to the hand until it lets go. <a href="docs/media/showcase-go2-door.json">metadata</a> · <a href="docs/GO2_DOOR.md">details</a></sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <picture>
        <source media="(prefers-reduced-motion: reduce)" srcset="docs/media/showcase-uav.png">
        <img src="docs/media/showcase-uav.gif" alt="Controlled quadrotor flying over a PLATEAU city model with onboard RGB and depth camera views" width="460">
      </picture>
      <br><b>A drone through a city</b><br>
      <sub>A multirotor flies 56 m between imported PLATEAU buildings with synchronized onboard RGB-D and no collisions. <a href="docs/media/showcase-uav.json">metadata</a> · <a href="examples/46_plateau_drone_gif/main.rs">source</a></sub>
    </td>
    <td width="50%" align="center">
      <picture>
        <source media="(prefers-reduced-motion: reduce)" srcset="docs/media/warehouse-fleet.png">
        <img src="docs/media/warehouse-fleet.gif" alt="Forty warehouse robots sharing the aisles of one warehouse, with a panel of fleet status, completed tasks and rerouting around a closed aisle" width="460">
      </picture>
      <br><b>Forty robots, shared aisles</b><br>
      <sub>Forty AMRs take jobs, yield to each other and recharge, and replan when an aisle closes mid-run. <a href="docs/DEMOS.md#forty-amr-warehouse-fleet">details</a></sub>
    </td>
  </tr>
</table>

## What is inside

| Area | Highlights | More |
| --- | --- | --- |
| Humanoids | [G1 backflip](docs/media/unitree-g1-robosim-native-backflip.gif) with no assist forces, [a pretrained G1 policy](docs/media/g1-sim2sim.gif) walking within 0.02 m/s of its MuJoCo speed, [recovery from a kick](docs/media/kick-physical-g1.gif) | [demos](docs/DEMOS.md#g1-locomotion), [sim2sim](examples/144_g1_sim2sim/README.md), [kick](examples/139_kick_comparison/README.md) |
| Quadrupeds | Official Go2: model-based trot, torque control, [mapping and navigation on its own Mid-360](docs/media/go2-mid360-explore-chase.gif), rough terrain | [demos](docs/DEMOS.md#go2-locomotion), [docs](docs/GO2_LOCOMOTION.md) |
| Manipulation | [A two-handed drawer task held by friction alone](docs/media/g1-drawers.gif), grasps that lock on contact, joint-space motion planning, cable and cloth | [demos](docs/DEMOS.md#g1-manipulation-and-deformables), [planning](docs/DEMOS.md#native-motion-planning) |
| Navigation and SLAM | Costmaps, A*, DWA, AMCL, loop closure, [lifelong mapping](docs/media/lifelong-slam.gif), [active visual SLAM](docs/media/visual-slam-replicacad-tsdf.mp4) | [demos](docs/DEMOS.md#navigation-slam-and-multi-robot), [navigation](docs/NAVIGATION.md), [SLAM](docs/SLAM.md) |
| Fleets and logistics | [Forty AMRs](docs/media/warehouse-fleet.gif) sharing aisles, [forklifts riding lifts](docs/media/warehouse-logistics.gif) between floors | [demos](docs/DEMOS.md#forty-amr-warehouse-fleet), [multi-floor](docs/MULTI_FLOOR_NAVIGATION.md) |
| Vehicles and drones | Tire-limited dynamics, [a four-car race](docs/media/car-race.gif), [a four-drone race](docs/media/uav-race.gif) | [demos](docs/DEMOS.md#vehicle-dynamics-at-the-grip-limit), [docs](docs/VEHICLE_DYNAMICS.md) |
| Cities and GNSS | PLATEAU import, traffic, OpenSCENARIO and SUMO import, [ray-traced GNSS in Shibuya](docs/media/plateau-gnss-shibuya.gif) with RTK | [PLATEAU](docs/PLATEAU_IMPORT.md), [GNSS](docs/GNSS.md) |
| Sensors | LiDAR, RGB-D, IMU and GNSS with noise, latency and timestamps | [LiDAR](docs/LIDAR_SIMULATION.md), [camera](docs/CAMERA_SIMULATION.md), [IMU](docs/IMU_SIMULATION.md) |

These are simulation results; the linked pages give the measurements and the
limits. Forecast-aware planning now lives in
[its own repositories](docs/FORESIGHT.md), gathered by
[robot-stack](https://github.com/rsasaki0109/robot-stack).

## Try it in your browser

Nothing to install; the simulators run as WebAssembly on your machine.

<table>
  <tr>
    <td width="50%" align="center">
      <a href="https://rsasaki0109.github.io/RobotNativeEngine/g1/"><img src="docs/media/web-g1-playground.webp" alt="The G1 playground: a Unitree G1 standing in a workshop beside walking controls and a gallery of planning and control demos" width="440"></a>
      <br><b><a href="https://rsasaki0109.github.io/RobotNativeEngine/g1/">G1 playground</a></b><br>
      <sub>Pose a Unitree G1, walk it on a pretrained policy in real physics, and compare planners and controllers. <a href="web/rne_web_viewer/README.md">source</a></sub>
    </td>
    <td width="50%" align="center">
      <a href="https://rsasaki0109.github.io/RobotNativeEngine/robot_sim/"><img src="docs/media/web-robot-sim.webp" alt="The mobile manipulator simulator: a wheeled robot with an arm at a table in a furnished apartment" width="440"></a>
      <br><b><a href="https://rsasaki0109.github.io/RobotNativeEngine/robot_sim/">Mobile manipulator</a></b><br>
      <sub>A robot maps an apartment with its own sensors, explores, navigates, and picks things up by friction alone; or drives and grasps with your own program in Python. <a href="web/robot_sim/README.md">source</a></sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <a href="https://rsasaki0109.github.io/RobotNativeEngine/lidar_sim/"><img src="docs/media/web-lidar-sim.webp" alt="The LiDAR SLAM simulator: a simulated Livox Mid-360 scanning a warehouse aisle, with live odometry and SLAM errors" width="440"></a>
      <br><b><a href="https://rsasaki0109.github.io/RobotNativeEngine/lidar_sim/">LiDAR SLAM</a></b><br>
      <sub>A Livox Mid-360 and an IMU in an office, warehouse or campus, running <a href="https://github.com/rsasaki0109/lidar_slam">lidar_slam</a> against ground truth. <a href="web/lidar_sim/README.md">source</a></sub>
    </td>
    <td width="50%" align="center">
      <a href="https://rsasaki0109.github.io/RobotNativeEngine/vio_sim/"><img src="docs/media/web-vio-sim.webp" alt="The visual-inertial SLAM simulator: the phone camera's view of a living room, the estimated path in a wireframe of the room, and the position error" width="440"></a>
      <br><b><a href="https://rsasaki0109.github.io/RobotNativeEngine/vio_sim/">Visual-inertial SLAM</a></b><br>
      <sub>A phone camera and IMU with lens distortion, rolling shutter and failing lights, running <a href="https://github.com/rsasaki0109/visloc-rs">visloc-rs</a>. <a href="web/vio_sim/README.md">source</a></sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <a href="https://rsasaki0109.github.io/RobotNativeEngine/legged_sim/"><img src="docs/media/web-legged-sim.webp" alt="The legged robot simulator: a Unitree Go2 climbing stairs, with the ground forces on its feet" width="440"></a>
      <br><b><a href="https://rsasaki0109.github.io/RobotNativeEngine/legged_sim/">Legged robot</a></b><br>
      <sub>A Unitree Go2 walks over slopes, steps, stairs and bumps. Drive it, push it, change its gait and the ground, see where it falls, or walk it with your own program. <a href="web/legged_sim/README.md">source</a></sub>
    </td>
    <td width="50%"></td>
  </tr>
</table>

Both SLAM simulators can also run your own estimator over a
[local WebSocket](web/bridge/README.md).

## Python

`rne_py` loads your own scenes (`rne_py.SceneSim`, see
[Train in Python](docs/GETTING_STARTED.md#7-train-in-python)) and exposes native
environments for policy experiments. The wheel also installs the `rne-asset`
command (0.4.4 or newer):

```bash
pip install rne_py
# newest, from source (needs Rust): pip install ./crates/rne_py
# or: pip install "git+https://github.com/rsasaki0109/RobotNativeEngine#subdirectory=crates/rne_py"
```

For development:

```bash
python3 -m venv .venv
.venv/bin/pip install maturin
.venv/bin/maturin develop -m crates/rne_py/Cargo.toml
.venv/bin/python examples/04_python_policy/run.py
```

## ROS 2

The adapter lives apart from the core in [adapters/ros2](adapters/ros2); see the
[bridge README](adapters/ros2/rne_ros2_bridge/README.md) for setup.

## Architecture

The workspace is split by responsibility:

- `rne_core`/`rne_math`/`rne_ecs`/`rne_world`/`rne_robot`/`rne_sensor`/`rne_ai`/`rne_data`: schedules, ECS, spatial math, entity/robot control, sensors, learning interfaces, typed data streams.
- `rne_planning`/`rne_dynamics`/`rne_legged`/`rne_wbc`/`rne_locomotion`: backend-neutral joint-space planning, articulated dynamics, legged templates, whole-body control, and native legged locomotion.
- `rne_physics`/`rne_physics_rapier`/`rne_physics_native` and `rne_render`/`rne_render_wgpu`/`rne_render_cpu`: backend-neutral traits plus the Rapier, native articulated, wgpu, and CPU ray-tracing implementations.
- `rne_nav`/`rne_slam`/`rne_explore`/`rne_gnss`: navigation, SLAM, active exploration, and ray-traced GNSS.
- `rne_asset`/`rne_plugin`/`rne_traffic`: assets, plugin interfaces, backend-neutral traffic.
- `adapters/ros2`: ROS 2 integration; core crates remain ROS 2-free.

## Determinism and testing

Simulation uses `SimClock`, explicit seeds, stable entity ordering, and
replay digests; headless examples/tests never initialize a renderer; public
APIs use explicit units (`_m`, `_rad`, `_s`, `_hz`); physics backends never
leak engine-specific handles through core traits.

Standard checks:

```bash
cargo fmt --all
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo run -p xtask -- ci-headless
cargo run --locked -p xtask -- flagship
cargo run -p xtask -- ci
```

`xtask ci` is the complete local validation. Its long smoke gate splits into
`manipulator`, `locomotion`, `assets` and `media` partitions, e.g.
`cargo run -p xtask -- ci-smoke media`.

On GitHub, closing or merging a pull request stops the checks it still has running or
waiting. `xtask ci-lint` checks that every workflow for pull requests does so.

## Installed product proof

The native release archive includes a one-command installed product proof:

```bash
./bin/rne-flagship-proof flagship-proof --cross-backend \
  --measure-on "lab-workstation-a" --verify-installed-bundle .
```

It runs the same indoor TaskSpec through Rapier and bundled MuJoCo, verifies
both replays plus the Failure Capsule against `SHA256SUMS`, and writes a
SHA-256-bound report with no source checkout, renderer, or network needed.
Details: [flagship validation](docs/FLAGSHIP_VALIDATION_WORKFLOW.md).

Third-party plugins, physics backends, adapters, and external task
reproductions go through the fixed
[external evidence intake](docs/EXTERNAL_EVIDENCE_INTAKE.md); submission
never implies acceptance.

## Independent validation wanted

RNE remains below 1.0 until outside projects reproduce tasks and pass the
shipped conformance kits (native bundles include the tools; no source
checkout needed).

Only [v0.4.4 official
assets](https://github.com/rsasaki0109/RobotNativeEngine/releases/tag/v0.4.4) qualify;
if that page lacks the native archives and `SHA256SUMS` yet, prepare the
checklist but do not open an evidence issue (v0.1.0 does not qualify).

- [External project reproduction + Failure Capsule](https://github.com/rsasaki0109/RobotNativeEngine/issues/new?template=external-project-evidence.yml)
- [Installed flagship reproduction](https://github.com/rsasaki0109/RobotNativeEngine/issues/new?template=installed-flagship-reproduction.yml)
- [Third-party plugin conformance](https://github.com/rsasaki0109/RobotNativeEngine/issues/new?template=third-party-plugin-evidence.yml)
- [External physics/simulator/hardware/accelerator conformance](https://github.com/rsasaki0109/RobotNativeEngine/issues/new?template=external-system-evidence.yml)

See the [external evidence intake guide](docs/EXTERNAL_EVIDENCE_INTAKE.md).
Opening an issue is only the start of review: it does not imply acceptance;
in-repo reference implementations do not count as independent evidence.

## Documentation

- Start here: [getting started](docs/GETTING_STARTED.md) · [bring your robot and environment](docs/BRING_YOUR_ROBOT.md) · [robot workbench](docs/ROBOT_WORKBENCH.md)
- [Architecture](docs/architecture/000_overview.md) · [Roadmap](docs/ROADMAP.md) · [OSS parity](docs/OSS_PARITY.md) · [Plugin SDK](docs/PLUGIN_SDK.md) · [Browser viewer](web/rne_web_viewer/README.md)
- Conformance/readiness: [physics](docs/EXTERNAL_PHYSICS_BACKEND_CONFORMANCE.md) · [hardware](docs/HARDWARE_ADAPTER_CONFORMANCE.md) · [simulator](docs/EXTERNAL_SIMULATOR_ADAPTER_CONFORMANCE.md) · [OpenArm cross-sim](docs/OPENARM_CROSS_SIM_PROOF.md) · [compat corpus](docs/COMPATIBILITY_CORPUS.md) · [support](docs/SUPPORT.md) · [1.0 readiness](docs/ONE_ZERO_READINESS.md) · [flagship validation](docs/FLAGSHIP_VALIDATION_WORKFLOW.md)
- Indoor autonomy: [multi-floor navigation](docs/MULTI_FLOOR_NAVIGATION.md) · [foresight: space-time navigation and manipulation](docs/FORESIGHT.md)
- Physics: [height field terrain](docs/HEIGHT_FIELD_TERRAIN.md) · [collision bake](docs/COLLISION_BAKE.md) · [arm position control](docs/ARM_POSITION_CONTROL.md)
- Locomotion: [G1](docs/G1_LOCOMOTION.md)/[workbench](docs/G1_WORKBENCH_MISSION.md)/[splat bg](docs/G1_HEAD_SPLAT_BACKGROUND.md) · [Go2](docs/GO2_LOCOMOTION.md) · [frontier plan](docs/PLAN_LEGGED_LOCOMOTION_FRONTIER.md) · [sensors](docs/IMU_SIMULATION.md)
- Case studies: [Tsukuba](docs/TSUKUBA_CONFIRMATION_RUN.md)/[full](docs/TSUKUBA_FULL_RUN.md)/[3DGS bg](docs/TSUKUBA_3DGS_BACKGROUND.md) · [SSL 2v2](docs/SSL_SMALL_PITCH.md)/[adapter](docs/SSL_ADAPTER.md)
- Assets: [photoreal rendering](docs/PHOTOREAL_RENDERING.md) · [3D model briefs](docs/MODEL_BRIEFS.md)
- [More demos](docs/DEMOS.md) · [Examples](examples/README.md) · [Changelog](CHANGELOG.md)

## License

Licensed under either the [Apache License 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT), at your option.
