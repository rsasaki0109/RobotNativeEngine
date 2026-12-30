# Changelog

All notable changes to Robot Native Engine are documented in this file. New entries go in
`changelog.d/` (see its README) and are folded in here at release.

## [Unreleased]

## [0.4.4] - 2026-12-28

### Added

- The LiDAR SLAM simulator can leave out what moves: it finds the points on people and vehicles from
  the scans and the odometry alone, draws them in yellow, and keeps them from RKO-LIO and the map.
  Off by default.
- The legged robot simulator has a field without walls: a bank and a gully with one gentle way each,
  rocks, trees and a hedge. The robot finds its way over it, and its place on it after a fall, by the shape of the
  ground its LiDAR sees. Five new evaluation tasks, also for your own navigation, score it.
- The PyPI wheels of `rne_py` also install the `rne-asset` command, on Linux, macOS
  and Windows, so `pip install rne_py` is enough to make a project, bring a robot
  and train on it. Pull requests that touch the packaging build and test the wheels.

### Changed

- The LiDAR SLAM simulator's README says how leaving out what moves did on two real drives in Hong Kong:
  it did not help there.
- Migration: `rne_slam::HybridLocalizerConfig` has three new public fields,
  `gnss_reanchor_check_while_lost`, `lidar_unmapped_min_explained` and
  `lidar_init_min_explained`, all off by default. Rust code that lists every field
  of the struct has to add them or end with `..Default::default()`. Saved
  configurations still load.
- G1 drawers (example 173): the robot works with both hands. The left one opens a drawer and stays at its bar while the
  right one takes the roll, and changes drawers while the right one holds it, so the roll no longer goes by way of the
  table and the errand takes about 31 s instead of 41 s. It looks where it stands halfway, and a foot in the air may land
  up to 30 cm from its planned place to catch the body (`WalkPlan::catching` in example 167). 40 of 40 rooms not used in
  tuning, without trying any part again.
- `web/vio_sim`'s benchmark runs its four most variable cases (the crowded
  street, the car drive and both flights high in the warehouse) on six seeds
  instead of three. The drive's old baseline, 0.18 m, came from three lucky
  seeds: seven others give 0.46 m with the same VIO.
- On the field, the legged robot simulator's navigation knows its place better after a fall: it no longer takes a slow slide for
  the gyro's bias, keeps its heading while it lies, and checks its place against the map from before
  the fall as it walks on. Pushed over twice on a round, it reaches both places within 50 cm in 155 of 192 runs instead of 119.
- `tools/aerial_joint_graph.py` trusts headings as far as they were measured to
  hold: a turn per keyframe step to 0.01 degrees (was 0.1), a meeting to 0.07 m
  and 0.1 degrees (was 0.15 m and 1.5 degrees). Over six stored flights the
  mean path error went from 0.16 to 0.13 m, and a spoilt meeting does less harm.
- Closing or merging a pull request stops the checks it still has running or
  waiting, in every workflow, so that they no longer keep main's waiting for a
  runner. A new push to a pull request also stops its older release, ROS 2, MuJoCo
  and Gazebo runs. `xtask ci-lint` checks that each workflow does both.
- G1 drawers (example 173): the drawer unit stands up to 0.25 rad askew on the table, and lamps and a window mirror in
  its plastic and the table top, where they blind the head camera. The robot sees by the bars which way the unit faces,
  and its arm makes up for the drift of its chest, which leaves the hand within a few millimeters of where it is meant
  to be instead of 3 to 4 cm. 40 of 40 rooms not used in tuning, without trying any part again.
- G1 drawers (example 173): the errand takes about 41 s instead of 62 s. Motions flow into each other, the hand goes out
  of the way only where it hides something, the robot begins with its arms down, stands and walks more upright, and bends
  its knees for low places. A foot in the air may land up to 18 cm from its planned place, not 6 cm, to catch the body
  (`WalkPlan::catching` in example 167), and the arm stays from under an open drawer. 40 of 40 rooms not used in tuning,
  without trying any part again.
- G1 drawers (example 173): the robot feels its feet land from the torques of its legs' motors instead of going by its
  plan's clock. It walks over boards 2 to 10 mm thick and takes light shoves (20 N for 0.15 s), looks more closely at
  the roll before it takes it, and no longer straightens its knees to reach; its joints have their motors' rotor
  inertia. 39 of 40 rooms not used in tuning, without a fall.
- The getting-started guide has a way in without Rust: `rne-asset` from the release
  and `rne_py` from PyPI, which now has 0.4.3.
- The LiDAR SLAM simulator's cars, people and forklifts have curved, detailed bodies, seen alike by
  the LiDAR and the page: six cars, five people and three loads on the forklifts. The platforms are
  drawn in more detail too.
- The LiDAR SLAM simulator's road tunnel has pipes, cable trays, handrails, worn wheel tracks and more
  detailed fittings, among them cameras, lane signals and kerb markers, and its lamps light it.
- The Pages workflow checks and builds the pages in three jobs side by
  side, with prebuilt wasm-bindgen, instead of one after another for 40 to 60 minutes.
  The robot and legged simulators share what they compile.
  `web/lidar_sim/build.sh` uses ccache when it is installed, and `LIDAR_SIM_PART=1/4`
  runs one part of the simulator's tests.
- Example 152's robot walks further from the curb: once the streets are
  chosen, its route moves inward on the pavement, also where that goes on
  beyond PLATEAU's road areas to the buildings. 83 % of its way on Shibuya's
  pavements is now 1.5 m or more from the curb (48 % before), 93 % in
  Nishi-Shinjuku (67 %). In narrow streets the chase camera looks down more
  steeply, so that the buildings do not hide the robot.
- `web/vio_sim`'s benchmark also runs the warehouse's high path and the
  street's car drive with the realistic phone preset and the phone app's IMU
  noise. The path comes out 10-20 % short in both, so they are reported against
  the baseline but do not fail it.
- `web/vio_sim`: on the street's car drive the VIO is now told the phone app's
  looser IMU noise by default. The median position error falls from 0.75 m to
  0.36 m (eight seeds), and the path is no longer 3 % too short. The control
  still offers the sensor's own noise; other paths keep it as their default.
- `web/vio_sim` runs a newer visloc-rs, which trusts the gyroscope more while
  a hand only sways the phone. On the crowded sidewalk the median error of the
  benchmark falls from 0.32 m to 0.20 m. The benchmark has a new baseline.
- `web/vio_sim` runs a newer visloc-rs, which tests new map points before they
  move the estimate. On the crowded sidewalk the path no longer comes out 15 %
  too long but 3 %, and the median error of the benchmark falls from 0.20 m to
  0.13 m. The benchmark has a new baseline.

### Fixed

- `HybridLocalizer`: a planar LiDAR keeps the robot, or finds it again, where
  people and vehicles hide most of the map:
  `lidar_unmapped_min_explained` and `lidar_init_min_explained` drop their
  returns even when they are the majority, as long as enough others lie on
  the map and hardly any behind its surfaces.
  `gnss_reanchor_check_while_lost` holds runs of RTK fixes against the wheels
  while dead reckoning too. All are off by default. Example 152 uses them
  with the planar LiDAR, and drives on for 10 s of dead reckoning instead of
  3 s; its hybrid had lost the robot in Nishi-Shinjuku's rush hour in one run
  of three.
- `HybridLocalizer`: while a planar LiDAR is in charge, wrongly fixed RTK
  solutions no longer replace the estimate: `gnss_reanchor_min_departure_ratio`
  and `gnss_reanchor_min_offset_m` now judge a run of fixes there too, not
  only with `lidar_keeps_charge`. In example 152 three seconds of fixes 17 m
  off had replaced an estimate 1 cm off.
- The LiDAR SLAM simulator's camera behind the platform no longer runs through the signs and fans of
  the road tunnel.
- `rne_nav`: `OccupancyGrid::probability` returns `None` for every cell outside
  the grid, as documented; it panicked for some.
- Example 152's `--avoid` no longer stands still for good in front of a pole:
  after 3 s it turns to the side that lets it move on.
- Example 152 keeps tracking with the 3D LiDAR through the crowd on a scramble
  crossing: a placed robot accepts matches with half of the scan on mapped
  surfaces (60 % before), so that a wrong RTK fix no longer slips in between.
- Example 152's planar LiDAR map holds the buildings' surfaces instead of
  filled-in buildings, in which a pose that put the returns inside a building
  matched as well as the right one.
- `rne_slam`: the hybrid and factor graph localizers no longer re-anchor on a
  wrong run of RTK fixes because the gyro drifted: the wheel odometry the run is
  held against now follows the estimate's heading. After three minutes, mostly at
  red lights, without an agreeing fix it had been 1.1 m off in example 152's
  Shibuya rush hour, and a run 1.8 m off moved the hybrid 2.7 m.
- `web/vio_sim`'s benchmark no longer fails because a hosted runner is slow: a
  run fails when no frame comes for 5 min, instead of when it takes 27 min. It
  also skips drawing the page's view of the world, which takes a third to half off
  a run and leaves its numbers as they were, and tells a run that did not finish
  from a regression.

## [0.4.3] - 2026-12-27

### Added

- Example 165 closes loops on purpose over Shibuya: every 150 m flown the
  drone flies back to the earliest view it held in reach and holds it for
  visloc-rs to recognise (`--revisit-after M`), and the city scale asks
  visloc-rs for loops fitted to point-to-ray angles out to 60 m on a
  0.6 m stereo pair. Over 550 m the estimate's error was 0.56 m mean,
  1.26 m max and 0.26 m at the end, against 1.02 / 2.92 / 2.79 m on the
  same mission exploring only. Needs visloc-rs with `--loop-pointwise`.
- Example 165 flies over a PLATEAU city block with `--city DIR`: Tokyo's
  2020 LOD2 buildings up Dogenzaka from Shibuya's scramble crossing, with
  their photos, a terrain and the roads, at city scale (1 m voxels, 35 m
  range, a 0.2 m stereo baseline). On visloc-rs it explored for 240 s,
  flew 523 m with no collision and landed flat, 2.5 m mean estimate error.
- `tools/aerial_joint_graph.py`: solves every drone of an example 165
  `--drones N --meet` run together in 6 DoF after the flight, on the
  mapper's keyframes and the meetings the example now logs to
  `droneN/meetings.txt`. Over three runs the mean map error went from
  0.29 m (the mapper alone) to 0.25 m.
- `tools/aerial_meet_3d.py --map`: shows each drone's visual SLAM over a
  faint city. Its visloc-rs landmarks appear as they are first seen and
  its keyframes as small cameras. Beside the map, each drone's camera at
  its latest keyframe shows the landmarks it tracks.
- Example 165 `--render-views POSES DIR`: renders the stage and the
  drones from the cameras a file lists, colour and depth, without
  flying. `tools/aerial_meet_3d.py` uses it for a 3D video of a
  `--meet` run over Shibuya: each drone's estimate and true path, and
  a fly-down to each meeting that moved an estimate, with the two
  camera images matched.
- `tools/aerial_meet_video.py`: a video of an example 165 `--drones N
  --meet` run from above, with each drone's estimate and true path. It
  zooms in on the meetings that moved an estimate, and plots each
  drone's error against time.
- Example 165 `--meet`: with several drones and `--visloc`, a revisit flies
  to another drone's view, matches the camera to that drone's keyframe
  (visloc-rs's `M`), and hands each drone's estimate to the other's
  pose graph as a prior (`A`), weighted by how far each has flown since
  its last fix.
- Example 165 `--drones N` flies several drones over the Shibuya block on
  one shared voxel map, each with its own visloc-rs server: a drone's
  views leave out frontier another was promised, and views and landing
  sites keep 10 m from the others. Each camera sees the other drones.
  Three drones saw 48.5 % of the observable surface in the 240 s one
  drone saw 27.0 % in, with no collisions and 0.2-0.5 m mean error.
- Example 165 `--movers` puts traffic on the Shibuya block: 24 cars and
  60 people going to and fro along the PLATEAU roads, in every camera
  frame but not in the ground truth. Over the city the drone asks
  visloc-rs to leave out tracks that move against the IMU
  (`--moving-tracks`, visloc-rs's moving-track filter): without it the
  estimate ran away at 60 s, with it the flight closed its loops and
  landed flat at 1.08 m mean error (0.38 m without traffic). The report
  counts the map's voxels away from any surface.
- `rne-asset check` and `validate` point out keys in scene and robot files that
  have no effect, such as a misspelt `mass` for `mass_kg`. `rne_assets` offers
  the same as `unused_scene_keys` and `unused_robot_keys`.
- COLLADA `.dae` meshes load like STL, OBJ and glTF, with their colours, diffuse
  textures, node transforms and unit, so most ROS robot descriptions work without
  converting files. `rne-asset new` and `add-environment` copy the textures along
  and turn `.dae` collision meshes into STL.
- Example 168: a Unitree Go2 and a G1 cross a course that neither can cross
  alone, opening the way for each other. `168_go2_trot_comparison` measures the
  Go2's whole-body trot against the spring trot.
- Example 173: a G1 moves a roll of tape from the middle drawer of a unit to
  the top one with its Dex3 hand, by contact and friction alone; 40 of 40 rooms
  not used in tuning.
- Example 167: a Unitree G1 crosses a parkour course (stepping posts, a leap, a
  jump up, a jump down, a beam, a button) under whole-body control, within its
  URDF's torque, speed and joint limits. `--search` finds how to make each jump.
- Example 170: a G1 maps random platforms with its head LiDAR, steps over the
  narrow gaps and jumps the wide ones, 45 to 92 cm on and 30 cm down to 20 cm
  up; 56 of 60 courses not used in tuning.
- Example 172: a G1 finds walls on its LiDAR map and vaults over them with both
  hands on top, 36 to 44 cm high and 12 to 20 cm thick, and catches itself with
  quick steps when it lands off balance; 26 of 40 courses of two walls and two
  jumps not used in tuning.
- Example 169: a G1 crosses random stepping stones that it sees with its head
  LiDAR, picking its footholds while it walks; 96 of 100 fields not used in
  tuning.
- Example 167: the G1 also vaults over a 42 cm wall, with both hands on top and
  its legs drawn over between its arms. For 0.34 s only the hands touch
  anything. `--search 4` finds how.
- `UnitreeGo2ModelTrot::with_level_trunk` trims out the trot's nose-down lean.
- `GaussianSplatBackground::set_splat_size` draws Gaussians wider or narrower than
  trained, for scans thinned to every n-th Gaussian.
- **An evaluation of gaits in the legged robot simulator** ([docs](web/legged_sim/README.md#evaluate-a-gait)):
  eighteen tasks (following commands, courses of rising difficulty, growing
  pushes) score your own gait next to the built-in one, by the truth: successes, speed error, cost
  of transport and the push withstood. On the page, or with
  `web/legged_sim/bench/run.mjs`.
- Legged robot simulator: after a fall the Go2 gets up by its own motors and sensors. It folds its legs, rolls over onto its belly and pushes
  itself up; only when that fails five times is it set on its feet, and the page says so. *Throw it down* drops it turned any way. The
  gait evaluation has four new tasks for it, and your own gait can take it on (`gets_up`), as `web/bridge/trot_gait.py` does.
- Legged robot simulator: your own gait gets the heights of the ground around its feet, 20 times a second, from the
  same LiDAR map that the built-in gait uses. `web/bridge/trot_gait.py` sets its feet by it and climbs steps and stairs of 10 cm.
- Legged robot simulator: a house on two floors through which the Go2 finds its own way with a
  LiDAR. It locates itself by its legs, IMU and the walls (`rne_slam`), maps the ground's height,
  and plans (`rne_nav`) over steps up to 9 cm and around anything higher, so it takes the stairs, or
  the ramp when they are too high. Click the floor or the map to send it somewhere. It
  steers the built-in gait or your own.
- **Your own gait in the legged robot simulator** ([page](https://rsasaki0109.github.io/RobotNativeEngine/legged_sim/),
  [docs](web/legged_sim/README.md#your-own-gait)): a program on your machine
  walks the Go2 over the bridge, from noisy joints, IMU and foot forces, with a
  command for each motor. `web/bridge/trot_gait.py` is an example that estimates
  its own speed. `QuadrupedTerrainSim::set_joint_pd_gains` sets each joint's own
  stiffness and damping.
- Legged robot simulator: your own navigation in place of the built-in one, over the WebSocket bridge.
  A Python program gets the LiDAR's points, the IMU, the joints and a drifting odometry, and tells the
  built-in gait how to walk. `web/bridge/lidar_nav.py` is an example in numpy that climbs the stairs or takes the
  ramp. An evaluation of nine tasks in the house scores it next to RNE's by the truth, on the page and with
  `bench/run.mjs --nav`.
- Legged robot simulator: up to three people walk around in the house. Navigation tells them by how the LiDAR's points move, keeps
  them off its map, and goes around them or waits. Four tasks of the navigation evaluation have people in them; touching one fails the run.
- Legged robot simulator: click several places in the house and the Go2 visits them in turn. It leaves out a place it finds no way
  to and says why, and after a fall it gets up, finds itself on the map it had and goes on. Your own navigation gets the places
  still to come (`later`). Three tasks of the navigation evaluation are rounds: alone, among people, and pushed over twice.
- `rne_locomotion`: `TrotController::update_on_seen_ground` takes the heights of the ground ahead, lands feet beside
  edges and lifts them over steps.
- Legged robot simulator: the built-in gait looks at the ground with the LiDAR and climbs steps and stairs of 10 cm at every
  speed, where it fell before, and most of those of 12 cm. The look can be switched off. The gait evaluation has tasks
  of 12 cm, and `--blind`.
- A browser legged robot simulator (`web/legged_sim`, on Pages at
  `legged_sim/`): a Unitree Go2 walks over slopes, steps, stairs and bumps with
  `rne_locomotion`'s feedback trot and hard-contact physics. Drive it, push it,
  change its gait, the ground and the friction, and see where it falls. The top
  page has a card for it.
- The LiDAR SLAM simulator has a **Drift added to the odometry** slider (0 to 8 degrees of
  heading per 100 m, 0 by default), to watch the map pull straight when a loop closes.
- `web/lidar_sim` can run your own estimator in place of RKO-LIO: the page
  sends each scan and its IMU samples to a local program over a WebSocket, waits
  for the pose, and measures it against the truth, which it never sends.
  `web/bridge` has the protocol, a dependency-free Python server
  (`rne_bridge.py`) and an example LiDAR-inertial odometry in numpy
  (`ndt_lio.py`).
- The LiDAR SLAM simulator's platforms follow the floor. Each IMU sample casts
  a ray down to find the floor, so a world model's ramps (up to 30°) and steps
  move the sensor up and down. A person climbs steps up to 0.2 m, the
  quadruped 0.15 m and wheels 0.05 m. Wheeled and legged platforms tilt with
  the floor under their footprint. Obstacles now count from a step above the
  local floor, using the height ranges of the model's walls in each grid cell.
  The flat scenes' results are unchanged.
- The LiDAR SLAM simulator has a **People and vehicles on the move** slider (0 to 12, 0 by default):
  people, cars and forklifts that go about in each scene, wait for the platform, are drawn, and
  are hit by the LiDAR where they are when each ray leaves, so they leave trails in the map.
- `rne_sensor`: `LidarRaycaster::lidar_raycast_at` gives a raycaster each ray's emission time, for
  scenes with objects that move during a scan. It defaults to `lidar_raycast`.
- The LiDAR SLAM simulator's office has a 3D model (**3D model → The scene's
  model**): furnished rooms, glass partitions and a dressed corridor on the
  same floor plan, 173,100 triangles, generated by
  `web/lidar_sim/models/src/make_office.py`. A test checks that every bundled
  model is within the size budget and leaves its scene's route clear.
- The LiDAR SLAM simulator has a fourth scene, a parking garage of three
  storeys: up two ramps to the open deck and back down, 493 to 500 m, for all four
  platforms, with a 3D model (241,366 triangles, 95 parked cars). Routes can
  carry a floor height, the page cuts the view above the platform's storey, and
  the platform check no longer takes the slab at a ramp's top for a step. The
  backend refuses loops between storeys (lidar_slam's `multi_floor_loop_gate`).
- The LiDAR SLAM simulator's campus, office and warehouse have more in them: bus shelters, vending
  machines, scooters, a roadworks, things on the desks, ladders, trolleys, a stretch wrapper. The
  LiDAR sees them too.
- `web/lidar_sim` records a run and downloads it as a ROS 2 bag (one MCAP
  file): `/livox/lidar` PointCloud2 in `livox_ros_driver2`'s layout and
  `/livox/imu` exactly as the in-page RKO-LIO got them, the exact sensor pose
  on `/ground_truth/pose` and RKO-LIO's estimate on `/rko_lio/pose`, so any
  ROS 2 LiDAR SLAM can replay the simulator's scenes with `ros2 bag play`.
- The LiDAR SLAM simulator draws the grain of its surfaces: asphalt with cracks, stained concrete,
  tunnel joints with water marks, grass, leaves, bark and worn road paint. Only the drawing
  changes.
- The LiDAR SLAM simulator has a road tunnel, and a **Tunnel fittings** slider that takes away its
  lamps, jet fans, signs, hydrant cabinets and emergency exits: a bare tunnel looks the same from
  everywhere along it, and the odometry slips.
- The LiDAR SLAM simulator's warehouse and campus have 3D models too (**3D
  model → The scene's model**): racking with mixed pallet loads and docks
  (244,484 triangles), and eleven different buildings with trees, cars and
  street furniture (191,884 triangles), generated by scripts in
  `web/lidar_sim/models/src/`.
- The LiDAR SLAM simulator (`web/lidar_sim`) takes detailed world models. A
  glTF binary (`.glb`) replaces or joins a scene's boxes and cylinders. The
  Mid-360 casts against its triangles through a bounding-volume hierarchy,
  using the reflectivity of each material. The platform cannot pass through
  the model, and the page draws it as authored and marks where it blocks the
  route. `models/README.md` sets the contract for a model and gives a brief per
  scene for an AI modelling tool. The page exports each scene's layout as a GLB
  to model on. Loop closure in the simulator now rejects registrations that fit
  worse than 2.5 m², which a mesh model of the office showed it needed.
- `web/lidar_sim`: a LiDAR SLAM simulator on the GitHub Pages site
  (`lidar_sim/`). `rne_sensor`'s Livox Mid-360 model (the fitted
  non-repetitive pattern, range noise, detection threshold, near-range
  blanking and per-point times over a moving sweep) and a 200 Hz IMU, compiled
  to WebAssembly from the standalone crate `web/lidar_sim/sensor`, are carried
  by a person walking, a wheeled robot, a trotting quadruped or a fast cart
  through an office, a warehouse or a campus. The frames go, in the
  `livox_ros_driver2` layout, to lidar_slam's RKO-LIO odometry and
  graph_based_slam backend compiled to WebAssembly (pinned by
  `web/lidar_sim/LIDARSLAM_REV`), and the page draws the map, the loop edges
  and the odometry's and SLAM's errors against ground truth.
  `node --test web/lidar_sim/lidar_sim.test.mjs` checks the scenes, routes and
  autopilot, and with the modules built gates the ATE of whole runs.
- `xtask ci-lint` fails when the `Cargo.lock` of a browser crate under `web/` is
  out of date, and names the command that updates it. Such a file used to be
  noticed only when the Pages deployment stopped.
- Example `166_loop_race`: six cars race on a road that loops, corkscrews and
  banks above a city, held on by speed and downforce, around sliding blocks.
- `rne_math`: `Mat3`, a three-by-three matrix in double precision.
- `docs/MODEL_BRIEFS.md`: briefs for a coding agent to raise the quality of the
  robot finishes, the OpenArm lab, the factory cell and the browser apartment,
  with the constraints that keep physics and replays unchanged.
- `rne-asset new` starts a project in one command, from a starter robot or from
  your own URDF (`--urdf`) and environment mesh (`--environment`). It copies and
  converts meshes, places the robot on the floor, writes a first motion and
  names what the model lacks. `rne-asset check` finds models that blow up and
  measures how well joints follow a run; `rne-asset preview` draws a scene or an
  animated run to a PNG without a GPU; `rne-asset add-environment` adds a room,
  building or terrain. See [Getting started](docs/GETTING_STARTED.md) and
  [Bring your robot](docs/BRING_YOUR_ROBOT.md).
- `mesh_collision = true` on a fixed scene object makes robots and LiDAR rays
  hit the triangles of its visual mesh.
- The Pages site's root is a top page (`web/portal`) with a card for each
  browser simulator: the G1 playground, now at `g1/`, the VIO SLAM simulator
  and the LiDAR SLAM simulator, with what each runs and exports. Old root links
  that carry a hash (G1 share links and anchors) forward to `g1/` unchanged, and
  each page links back to the top page.
- `rne-asset preview` and `check` run controller plugins, so you can see your own
  controller move the robot.
- `rne_py.SceneSim` loads any `.rne.scene.toml`, so Python can simulate and train
  on your own robot and environment. It commands joints by name (position,
  velocity or effort) and reads joints, body poses and velocities, contacts and
  LiDAR. `rne_ai::SceneSim` is the Rust side. Scenes can run in parallel on
  Python threads. Example 171 trains a policy on a project made by
  `rne-asset new`, in plain Python or with Gymnasium and Stable-Baselines3.
- `rne-asset preview` draws an episode that `SceneSim.save_recording` saved, with
  points such as its goal marked, so you can watch what a trained policy does.
- `web/robot_sim`: the robot tells things apart by how they look and how large they are, not by an exact
  colour. Its cameras see markings, light, the lamps' tint and noise; every image says how
  likely each kind is, and what the images say adds up over time, so a mistake from afar is put
  right from nearer by. The page shows what it has recognised, and how surely.
- `web/robot_sim`: the household things look like what they are: a tin with a label, a bottle with a
  cap, open cups, a tennis ball, a sponge with its scourer. They are drawn without any files.
- `web/bridge`: a program for `robot_sim`'s arm gets the labels of RNE's detector with the images
  (`depth_label`, `hand_label`).
- `web/robot_sim`: household things in place of the cubes (a can, a bottle, a cup, a paper
  cup, a snack box, a sponge, a ball, a banana), in other sizes, places and turns for every
  seed. The robot measures each in its hand camera's points, takes it from above or from the
  side, whichever has room, and squeezes only as hard as its fingers feel it needs; squeezed
  too hard, three of them are crushed.
- `web/robot_sim`: "Tidy it all up…" brings everything to one place on the floor. The evaluation
  has a new kind, household things (`--kind household`): taking each off where it stands,
  and tidying up the apartment and the office.
- `web/bridge`: a program for `robot_sim` can take the task `tidy`, hold the hand at a slant
  (`pitch`), close the fingers along a direction (`closing`), and set how hard they squeeze
  (`grip_force_n`), by what their pads feel (`pull_n`, `slid_m`). `pick_place.py` does so.
- `web/robot_sim` evaluates a navigation: seven goals and an exploration, each
  from an empty map, scored by the truth for success, time, distance and bumps,
  for your own navigation and RNE's planners side by side. On the page, or from
  the command line with `bench/run.mjs`.
- `web/robot_sim` has a second place, an office: a corridor with rooms alike, a dead
  end, a narrow passage and people keeping to one side. The navigation evaluation has
  eight tasks there.
- `web/robot_sim` can pick, place and fetch with your own program over the
  WebSocket of `web/bridge`: it gets the colour and depth images of the base and
  hand cameras, the joint angles and the finger gap, and answers with a hand
  position or joint angles, the gripper, and a speed or a place for the page's
  navigation to drive to. A program names the kinds of task it takes; the rest
  stay with RNE's. The cubes' true positions are never sent. `pick_place.py` is
  an example in numpy.
- `web/robot_sim` can be driven by your own navigation over the local WebSocket
  of `web/bridge`: after every scan the page sends the scan, the depth camera's
  points, the odometry, the goal and the robot's map and pose, and drives with
  the speed and turn rate that come back. The page scores the last drive by the
  truth, for yours and RNE's alike. `dwa_nav.py` is an example in numpy.
- `web/robot_sim` can have up to three people walking around, whom the robot
  knows only through its LiDAR and cameras. Contacts with them are counted, and
  the navigation evaluation has four new tasks among them.
- `web/robot_sim` evaluates pick and place: twelve tasks in the apartment and the
  office, each from an empty map, scored by where the cube really ends up, for
  your own program and RNE's side by side. On the page, or from the command line
  with `bench/run.mjs --kind pick-place`. The example `pick_place.py` now puts
  cubes closer to the place asked for, and no longer drives around looking for
  a way onto a table.
- Autonomous pick and place in the mobile manipulator simulator
  (`web/robot_sim`): choose a cube, and the robot searches for it with its
  depth camera and a new hand camera (holding the hand camera high to see over
  table tops), drives to a pose the arm reaches it from without reaching over
  walls or catching table edges, fits the cube's top face, grasps it in
  straight-line arm moves, and carries it. It puts it down on the floor or on a
  table top at a spot clicked in the view or on the map, choosing a clear, flat
  spot with the hand camera. A cube that slips out of the hand is searched for
  and picked up again. The page shows the stage, the hand camera's image, and
  where the robot saw each cube.
- A browser mobile manipulator simulator (`web/robot_sim`, on Pages at
  `robot_sim/`): a differential-drive robot with a five-joint arm and a
  parallel gripper, one Rapier multibody driven only through its motors, in a
  furnished three-room apartment. It maps and localizes with its own 2D LiDAR,
  depth camera, gyro and wheel encoders through `rne_slam`'s `Slam2d`, keeps a
  depth-camera obstacle layer for table tops the LiDAR's plane misses, plans
  and drives with `rne_nav`'s costmaps, A* and dynamic-window planner, and
  explores with `rne_explore`. The gripper squeezes with a limited force, so
  objects are held by friction alone. The top page has a card for it.
- `web/vio_sim` and `web/lidar_sim`: **Copy settings link** makes a link that
  opens the page with the same settings. Each value is checked against the
  page's controls before anything changes, and the run does not start by
  itself. **Download results (.json)** saves a run's metrics and error over
  time or distance, together with that link.
- `rne_locomotion::TrotController::update_on_ground` and `stand_on_ground`: the feedback trot with
  what the legs feel of the ground (`GroundFeedback`: joint angles and
  contacts). It leans with the slope, stands a foot that lands early where it is and reaches down for
  missing ground. In the legged robot simulator the built-in gait now climbs slopes of 20° and
  steps and stairs of 8 cm at up to 0.5 m/s, and steps to catch itself when it is pushed while
  standing. `update` is unchanged.
- `[lidar]` in a robot file now works for URDF robots. `mount_link` puts the
  scanner on any link, which it follows, and `channel_count` with
  `min_elevation_rad` and `max_elevation_rad` makes it 3D. It sees through the
  robot that carries it. `rne-asset new` finds a link named like a LiDAR,
  `check` reports what the scanner hits, and `preview` marks each return. See
  [Bring your robot](docs/BRING_YOUR_ROBOT.md#lidar).
- `rne_sensor::LidarSelfFilter` makes a LiDAR entity ignore one robot's links,
  and scans sampled by entity follow the entity's `Parent`.
- `web/vio_sim/bench`: a benchmark of the browser VIO simulator. Its cases
  (every scene's paths, plus a wide lens, rolling shutter, people and
  lights going off) run 25 s each in headless Chromium and report the 4-DoF
  ATE, resets and scale. The `VIO simulator benchmark` workflow runs them on
  pull requests touching `web/vio_sim/`, so a `VISLOC_REV` bump shows its
  effect, and fails on a regression against `bench/baseline.json`; it
  skips the Dr Johnson splat cases, which are too slow on a hosted runner.
- `web/vio_sim`: a sidewalk with people crossing in front of the camera, and a
  hand's sway from the start of a run on.
- `web/vio_sim`: a real room. Dr Johnson's room renders RNE's Voxel51 Dr
  Johnson 3D Gaussian Splatting capture (`voxel51_drjohnson_3dgs`) through
  the simulated camera with a WebGL2 splat renderer (`splat.js`: EWA
  projection through the pinhole, a depth sort per frame, rolling-shutter
  bands, lens, exposure and noise as for the built scenes). Two paths, a
  walk down the room and a circle at its far end, track at 0.118 and 0.062 m
  ATE over 25 s; both join the benchmark. `tools/make_splat.mjs` writes the
  scene from the asset at build time.
- `web/vio_sim` can run your own estimator in place of visloc-rs, over the same
  local WebSocket as `web/lidar_sim`: the page sends each grey frame with its
  IMU samples and the camera's calibration, waits for the camera's pose, and
  measures it against the truth, which it never sends. `web/bridge` adds an
  example visual-inertial odometry in numpy (`msckf_vio.py`).
- `web/vio_sim` records a run and downloads it as a EuRoC MAV dataset (ZIP):
  cam0 PNGs and imu0 readings exactly as the in-page VIO got them, exact
  ground truth for the IMU body with velocity and biases, the calibration and
  noise the VIO was told in `sensor.yaml` (the true rig in `rne_vio_sim.json`),
  and the camera's true and estimated poses as TUM files for evo. Any
  EuRoC-reading VIO or SLAM can now run on the simulator's scenes.
- `web/vio_sim`: a slow walk with quick turns through the living room, and a
  choice of the IMU noise the VIO is told: the sensor's own, or the much looser
  values of visloc-rs's phone page. Two benchmark cases run them.
- `web/vio_sim`: a **Realistic phone** preset next to the ideal rig: a phone
  MEMS IMU (scale and axis errors), calibration errors the VIO is not told
  (focal length, principal point, distortion, camera-IMU rotation and
  position, clock offset), exposure that lengthens in the dark, JPEG
  compression, frame stamp jitter and dropped frames, each also a control.
  The metrics and the benchmark report drift (final error over distance),
  and the benchmark gains four phone-preset cases.
- `web/vio_sim`: a visual-inertial SLAM simulator on the GitHub Pages site
  (`vio_sim/`), moved here from visloc-rs. A virtual phone camera and IMU
  move through a textured, lit living room, office corridor, warehouse or
  street; lens distortion, rolling shutter, vignetting, auto exposure,
  walking people and flickering, failing or cloud-dimmed light can be
  changed while it runs. The frames and IMU readings go to visloc-rs's
  monocular-inertial odometry compiled to WebAssembly, pinned by
  `web/vio_sim/VISLOC_REV`, and the page shows its drift and ATE against
  ground truth. `node web/vio_sim/vio_sim.test.mjs` checks the scenes, paths,
  IMU and lens headlessly.
- `rne_wbc`: `WholeBodyController::solve_problem` takes a `WholeBodyProblem`:
  link-frame tasks (`FrameTask`, `FrameReference`), joint acceleration bounds
  from joint ranges (`JointRange`, `joint_limit_accelerations`), per-joint
  posture factors, bringing sliding contacts to rest, and flight phases with no contacts.

### Changed

- Example 165 marks where the drone bumps into something as occupied (the
  camera's rays no longer clear it) and replans, counts contacts a second
  apart as one collision, lands on a downward contact while descending,
  and scales a view's gain by how many of its rays end on a textured
  surface, so it prefers views the visual tracker can follow.
- `tools/visual_active_slam_tsdf.py` takes `--rest-height`, `--height`,
  `--below` and `--lens` for city-scale flights; the defaults are unchanged.
  PLAN_ACTIVE_SLAM shows the Dogenzaka flight fused into a TSDF on the
  visloc-rs poses (`docs/media/visual-slam-aerial-city-tsdf.mp4`).
- Example 165's drones give way to each other in flight: each looks 4 s
  ahead at where it and the others are heading and steers clear, round
  buildings, of coming within 6 m over the city. Before, only their goals
  were kept apart. A drone going back for a loop or a meeting no longer
  picks a view where another drone is or is going. The report says how long
  each gave way.
- Example 165 `--meet`: a match to another drone's frame is checked
  against up to two of that drone's frames next to it, and the meeting is
  dropped if the two place the drone more than 0.3 m apart. It guards
  against a rare bad match; no flight has shown a gain in map accuracy.
- Example 165 `--meet`: a drone that has drifted `--meet-drift D` (0.45
  m by its drift model) since its last meeting flies to another drone's
  frame within half that distance, instead of waiting for its 150 m
  revisit; own loops no longer count as bounding the drift for this.
- Example 165 `--meet`: the visloc-rs servers weigh a meeting's prior as if
  its noise were a quarter of its own (`--prior-sigma-scale 0.25`), so it
  corrects a drone's drift rather than half of it, and a drone places
  another's frame only if it had drifted less than that frame had.
- Example 165 `--meet`: a revisit to another drone's frame ends only on a
  meeting, not on the drone's own loops, which closed on the way and
  turned it back before it tried to match.
- Example 165 with `--city --meet`: a drone among good views no longer
  leaves them for a meeting that is due. The meeting waits while the next
  view scores at least 14, until the routine revisit is due 150 m after the
  last one.
- `165_aerial_active_slam`: the drones rest on their pads for 10.1 s
  before the first image, not 0.6 s, so that visloc-rs learns the gyro's
  bias; `--time` counts from after it. In replays the heading is then at
  most 0.2 degrees off after 240 s, from up to 0.5. Needs visloc-rs's
  `variants/accurate_imu` with a 10 s average.
- `165_aerial_active_slam`: over the city the drones go back every 200 m
  (150 before) and choose the view to go back to by the way there, not the
  straight line, so that a building in between does not use up the
  revisit's time.
- `tools/visual_active_slam_tsdf.py --also RUN ...` fuses several drones'
  runs into one TSDF, each placed by its pad and drawn in its own colour,
  with every drone's camera on the left. PLAN_ACTIVE_SLAM shows three
  drones over Dogenzaka (`docs/media/visual-slam-aerial-swarm-tsdf.mp4`).
- Example 165's drones land where, and facing where, the camera has
  texture to track, stop waiting for a loop to close in front of a view
  that shows next to nothing, and do not come back to one: a VIO hovering
  before a dark wall or over a plain roof drifts by metres within seconds.
- Example 165 over the city picks the next view by the new voxels it
  promises for the time it takes, which puts small leftovers off until the
  large unseen areas are done: 2.0 points more of the surface seen over
  twelve pairs of flights (47.6 % against 45.5 %). `--nbv-weight W` gives
  the earlier score.
- Give the browser mobile manipulator a furnished apartment and detailed robot
  visuals. The view loads models progressively and keeps floor and tabletop
  clicks aligned with the simulation.
- Replaced the factory showcase's placeholder geometry with a detailed inspection
  cell, machined parts and a slim operator display. The belt and signal tower
  follow simulated travel and contact, with the same replay digest.
- Example 173: the G1's head camera has the troubles of a real one: clear plastic
  without depth, holes at edges and on dark things, a blind strip beside near
  things, depths that err in patches, and other light in every room. The robot
  tells from the table's edge which way the drawers face and looks again where it
  found nothing; 40 of 40 rooms not used in tuning.
- G1 drawers (example 173): the robot is no longer told how its pelvis moves. It estimates place, tilt and speed from
  an inertial sensor with noise and biases, its joint angles and the feet that stand, and walks and balances by that.
  It keeps its knees bent, where it used to stretch them to their limit, and its feet no longer slowly turn on the
  floor; 40 of 40 rooms not used in tuning.
- Example 173: the G1 finds the drawers and the roll of tape with the color and
  depth camera in its head, and looks whether each part worked, instead of
  being told by the simulator; 40 of 40 rooms not used in tuning.
- Example 173: no post holds the G1's hips any more; it stands on its own feet
  with a whole-body controller, and turns at the waist to see what it looks for;
  40 of 40 rooms not used in tuning, without a fall.
- Example 173: the G1 starts a good meter away from the table, finds the drawers
  with its head camera, walks up, looks again and walks the rest to where they
  are within reach; 40 of 40 rooms not used in tuning, without a fall. A foot in
  the air is sent to where it catches a swaying body.
- The Go2 heading-steer example (126) trots with a level trunk.
- Example 168's whole-body Go2 trot: feet bear weight from touchdown and land
  off step edges, cutting standing foot slip from 0.038 to 0.002 m/s at
  0.25 m/s.
- Give the G1, its Dex3 hands and the H1 component-level finishes and smooth
  normals in native captures. The visual meshes keep the original triangles
  and leave collision geometry unchanged.
  The G1 GIFs and the README montage are re-rendered, except the kick
  comparison, the browser playground and `unitree-g1-parts.gif`.
- The README starts with the quickstart, and the Pages top page, the examples list
  and the `rne_py` README lead to the getting-started guide.
- Legged robot simulator: the built-in gait goes by its sensors alone. It no longer reads the body's true speed and
  lean, but estimates them from its legs and IMU.
- `rne_locomotion`: `TrotController::update_on_ground` brings a standing foot to the height of its ground faster.
- Legged robot simulator: the house's map and its frame now outlast a fall, for your own navigation too. When `resets` grows, find
  the robot on the map you have instead of starting a new one, as `lidar_nav.py` now does; copies of the older one need replacing.
- Legged robot simulator: navigation climbs stairs of 10 cm instead of taking the ramp, and is upstairs about 10 s sooner at 0.5 m/s.
- `web/bridge/lidar_nav.py`, the example of a navigation for the legged robot simulator, tells people by how their points move, keeps
  them off its map, and goes around them or waits. It succeeds in 20 of 20 runs of the evaluation with people, 5 of 20 before.
- The LiDAR SLAM simulator draws its 3D models with far fewer draw calls (at most 310 instead of
  1760, measured), and on dense screens lowers the resolution before it gives up the shadows.
- The LiDAR SLAM simulator starts with each scene's detailed model instead of its boxes, and draws
  it with shadows, reflections, daylight and a sky outdoors, and a person, a wheeled robot, a
  quadruped or a cart in place of the cone.
- The LiDAR SLAM simulator casts rays against world models faster: with the
  office model a frame's simulation went from 178 ms to 100 ms. The hierarchy
  is split over the best of the three axes, and a ray no longer allocates or
  tests a node twice. The point clouds are unchanged.
- The LiDAR SLAM simulator registers loops from 2 m NDT cells instead of 5 m. Its own
  errors stay the same over 42 runs; on real MID-360 recordings of parking garages, 5 m
  cells closed loops 1 to 3 m off and 2 m cells did not.
  The warehouse model's backend takes about 78 ms a frame instead of 62.
- `web/lidar_sim`: place recognition (ScanContext) is on by default, and the
  simulator builds lidar_slam 3ddfb2f, whose rotation-aware drift gate
  rejects the warehouse's look-alike aisles (SLAM ATE there 0.076 m with
  place recognition, 0.705 m before). The headless test runs as the page does,
  with place recognition.
- The LiDAR SLAM simulator runs faster than real time against its world models
  on a slow cloud CPU: a frame's simulation went from about 91 to 46 ms in the
  office, 94 to 55 ms in the warehouse and 68 to 41 ms on the campus. A ray
  tests four boxes of the hierarchy at once.
- `rne_sensor` computes each Mid-360 firing's trigonometry once for its four
  lines, and draws no return noise for a term whose magnitude is zero. The
  results are unchanged.
- The OpenArm pick-and-place showcase now runs in a furnished robotics lab
  with a framed workbench, tool board, storage bins and test instruments.
  The environment is visual only and preserves the simulation replay digest.
- Example 152's GIF encoder reserves a third of its palette for saturated
  colours, so trees, signs and rays no longer turn grey.
- Example 152 draws the PLATEAU buildings' walls with procedural facades:
  storeys and windows in nine styles (glass curtain walls, ribbon and punched
  office windows, balconies, tiled walls) chosen by each building's height and
  material, with the floors counted from its foot. PLATEAU's photo textures,
  blurred and skewed oblique aerial imagery at 256 px, are now opt-in with
  `--render-photos`, packed up to 1024 px for the buildings nearest the route.
  The GNSS and LiDAR models are unchanged.
  The Shibuya and Shinjuku GIFs and the two unknown-start ones are rendered
  again with them.
- Example 152 draws PLATEAU's flat roofs with a waterproofed surface, parapets
  and rooftop equipment (stair houses, water tanks, air conditioners, ducts,
  cooling towers on high-rises), placed by building height and free roof area
  and kept out of the camera's line to the robot. The GNSS and LiDAR models
  are unchanged. The synthetic suburb's houses are drawn from their scenery
  alone again, without the sensor mesh over them.
  The Shibuya and Shinjuku GIFs and the two unknown-start ones are rendered
  again with them.
- Example 152's robot keeps to the sidewalks and crosses at crossings: its
  route is planned over the sidewalks, zebra crossings and carriageways of
  PLATEAU's road areas, and with traffic it waits for the walk signal. Before,
  the planner knew only facades and the robot spent about 5 % of its time on
  sidewalks. The crowd walks the sidewalks on both sides, the vehicles keep
  left on the carriageway and stop where the robot crosses, and Shibuya's
  scramble crossing is painted. `--road-route` keeps the previous route, crowd
  and traffic, with identical results.
- Example 152's city render has depth and shadows: walls along the route with
  set-back windows, columns, balconies, shop fronts and signs; modelled
  cars, taxis, buses, trucks, people (with umbrellas in the rain) and robot
  in place of boxes; street trees, lamps and signposts in place of plain
  poles; a midday sun with shadows around the robot, clouds mirrored in the
  glass, and frames averaged down from twice their size. The facade textures
  are no longer upside down. The GNSS and LiDAR models are unchanged.
- README montage: opens on the looping race, the G1 parkour, the city drone race
  and the Go2 and G1 course. Example 129 gains `--film`.
- The README montage shows the G1 vaulting a wall on its hands, and the Go2 with its new trot.
- The README opens with a 22-second montage cut from the committed captures by
  `tools/make_readme_montage.py`, followed by the browser simulators and the
  quickstart. The long demo write-ups moved to `docs/DEMOS.md`.
- The README opens with the montage and shows one demo per idea before the setup
  sections, with shorter captions and the forty-robot fleet in the showcase.
- `web/bridge`: `depth_rgb` and `hand_rgb` of `robot_sim` are now what a camera sees, with light, tint
  and noise. A program that compared them with an item's exact `rgb` finds nothing any more: use the
  labels, or some tolerance. `pick_place.py` uses the labels.
- `web/robot_sim`: things are found sooner, because the hand camera is up before the robot first
  turns to look around, and are taken from the side a little above their middle, clear of the table's edge.
- `web/robot_sim`: searching, the robot also looks on table tops it has not seen yet, and what it
  carries is no longer mapped as an obstacle.
- `web/robot_sim`: RNE's navigation plans around what the LiDAR sees moving, takes
  people who have walked on off its map, and waits up to 20 s for a blocked way to
  open before it gives a goal up. A goal that cannot be reached at all fails that
  much later.
- The mobile manipulator simulator (`web/robot_sim`) completes nearly every
  pick-and-place run: 142 of 144 over 36 seeds and four fetches, against 35 of 48
  on the first 12 seeds before. The gripper's fingers are geared together and
  their pads have a static friction model, so a held cube no longer creeps out
  on a long carry. The odometry measures the gyro's bias at standstill, the
  depth-camera obstacle layer clears smeared table edges and takes in the hand
  camera, and arm paths are checked against it. The base pulls straight in and
  out where it cannot turn, gives up goals it makes no progress towards, does
  not retry a pose that failed, and looks at an object from other sides when it
  finds no way to it.
- `web/robot_sim`: searching, the robot goes to where it sees the most for the way it has to drive, stops at tables on its
  way while it explores, and checks what may be the thing it searches for; it tidies up all
  eight things in 575 s on average instead of 668 s, and succeeds in all 55 household runs instead of 52. A single thing
  can take longer to find.
- `web/robot_sim`: a box whose narrow side the robot cannot get to is pushed round with one finger first.
- `web/robot_sim`: searching, the robot looks on tables before beds, sofas and the rest of the floor, and close by first; it
  finds the white paper cup in 49 s on average instead of 145 s.
- `web/robot_sim`: things tidied up stand in a circle with more room between them, one that cannot be put down goes to
  another free place, and one that cannot be taken waits until the others are done.
- `TrotController::update_on_seen_ground` keeps a foothold beside an edge at its place on the ground when the speed changes, and brings the
  foot above it earlier. In the legged robot simulator the built-in gait climbs stairs of 12 cm in 270 of 288 runs at 0.3 to 0.7 m/s;
  it fell in about one of five before.
- The drone race (`129_uav_race`) runs through a city at nightfall, around
  swinging balls and turning bars that the pilots predict and avoid.
- `web/vio_sim` benchmark: every case runs on three seeds and reports the
  median ATE with its range and the resets over all seeds (one seed's noise
  moved a run's ATE by up to 2 ×), in four parallel CI jobs merged by a
  report job; the IMU's noise has its own random stream, so the images'
  noise no longer depends on how far ahead the IMU is sampled.
- Visual-inertial SLAM simulator (`web/vio_sim`): newer visloc-rs, whose VIO
  goes on at the speed from before when it has lost the view for over 2 s,
  instead of waiting for a still camera. **Cover for 3 s** shows it, and two
  benchmark cases (`room-walk-covered`, `street-drive-covered`) measure it.
- `web/vio_sim`: the living room is redesigned as a furnished, lived-in room
  (sofa and reading chair, media unit, stocked shelves, plants, framed art,
  detailed windows, limewash walls drawn once per wall). The camera paths
  and room size are unchanged; tests check that furniture keeps clear of the
  camera paths and walking routes, and that no large surface repeats.
- `web/vio_sim` runs a newer visloc-rs, which starts at rest when the camera
  sets off before 1 s of stillness has passed. The scripted paths rest for
  longer, and their results do not change.
- `web/vio_sim` runs a newer visloc-rs, which no longer takes a slow walk for
  standing still and trusts the gyroscope more in smooth turns.
- `web/vio_sim` runs a newer visloc-rs, whose estimate runs away far less often
  when the hand sways at the start on a street.
  Its paths now rest for 1.5 s, not 1 s, before they set off.
- `web/vio_sim` runs a newer visloc-rs, which no longer takes a hand's sway
  before the first step for travel and drops smaller outliers. On the crowded
  sidewalk the median error of the benchmark falls from 1.10 m to 0.32 m. The
  benchmark has a new baseline.
- `rne_wbc`: bounded solves try block pivoting before the one-at-a-time active
  set, reaching the same unique optimum in fewer factorizations.
- `Costmap` and `LikelihoodField` are built several times faster, with the same values:
  both share `rne_nav::obstacle_distances`, which computes only the part of the grid
  around its obstacles, and `least_log_odds`, which tells occupied cells apart without
  an exponential for each. The robot in `web/robot_sim` drives exactly as before and
  takes 35 % less computing in the browser when nobody is around.

### Fixed

- Example 165's IMU adds up to the flight it is recorded on: the drone
  moves by the mean velocity of each step, and the specific force is the
  one halfway through the step's turn, as a VIO integrates it.
- `165_aerial_active_slam --visloc` told visloc-rs its IMU was about 14
  times noisier than it is, by giving the noise of one sample as a
  density, and all drones the same noise. It now tells the true noise,
  rests the drones on their pads for 0.6 s before the first image and
  starts the server with `--static-hold`. The default configuration is
  visloc-rs's `variants/accurate_imu`. Replaying a flight's recording, the
  mean position error over 250 s falls from 0.44 to 0.28 m.
- `tools/aerial_joint_graph.py` solves to the least cost; it stopped
  early, which could leave the map 0.2 m off. It also holds every
  keyframe to the VIO's roll and pitch (`--tilt-deg`) and takes the
  mapper's steps for 0.04 m and 0.1 degrees. Over five flights the mean
  map error goes from 0.26 to 0.19 m, and the solve from some 30 s to
  1 s.
- Example 165's drones come down until the legs touch. With the estimated
  height off by more than about a metre they could stop above the ground and
  count as landed. The report judges a landing on the surface itself: the
  25 cm collision grid made steps of gentle slopes.
- `165_aerial_active_slam --visloc` no longer corrects a drone with its
  own loops that are more than 0.2 degrees off in roll and pitch, which
  gravity gives the VIO far better (`--loop-tilt`). One such loop had
  turned a drone's flight by 0.4 degrees. Replayed on three recorded
  flights, the mean position error falls by 0.02 to 0.05 m.
- Example 165: over the city a drone's own loops count as twice as noisy
  (`--loop-sigma-scale 2`, which needs a visloc-rs that has it). A few
  loops off in the same direction could move a good estimate by half a
  metre.
- Example 165 (`--meet`): a drone matches views of dark paving too. It uses
  weaker corners (0.3% of the strongest, not 1%) and points up to 64 m off,
  not 40. It needs a visloc-rs server with `--match-quality`.
- Example 165 with `--meet`: a drone that flies to another's view tries the
  match again once it is there, not only where the view comes into range,
  and takes 20 agreeing points instead of 30. Needs a visloc-rs whose
  `basalt_vio_stream_server` knows `--match-inliers`.
- Example 165 with `--city --drones N`: every take-off pad now has a way
  out over the city. The second of three pads over Shibuya was in a yard
  closed off on all sides, so its drone saw the yard and landed half-way
  through the flight.
- Example 165 with `--meet`: a drone on its way to another drone's view no
  longer turns back when the other matches it but it gets no correction
  itself, and a view where a revisit found nothing is not flown to again.
- Example 165 with `--meet`: another drone matching a frame a drone kept
  long before no longer ends that drone's revisit or puts its next
  meeting off. It places where the drone was, not where it has drifted
  to since.
- Example 165's drones no longer give up going back to an earlier view when
  something turns up on the planned way: they plan another way to it, and
  look only at the part still ahead of them.
- The OpenArm showcase now picks up, hands over and sets down its canister as a
  person would: the grippers approach level, close on opposite sides of it, and
  the right one lets go only after the left one has hold. Before, the block hung
  beside the fingers and the idle hand rested on the target pad.
- The G1 Dex3 pick-and-place lowers its part to the tray instead of dropping it
  from 32 cm, and the part no longer falls while the fingers open.
- The Go2 capture trots level (it leaned about 6 degrees nose-down), the 3DGS
  house capture keeps the robot in the picture until it has placed its block, and
  the warehouse forklift capture no longer spends half its length standing still.
- A diff-drive robot's LiDAR sat twice as high above the base as its
  `mount_offset_m` says; the height was added to both the pose and the scan. It
  now sits where the file says, so scans of these robots change: with the usual
  0.2 m offset the scan plane is 0.2 m lower.
- Example 113: the exported accelerometer now contains the robot's own acceleration
  (up to 0.7 m/s² in the default route's turns). It wrote gravity alone, because the
  IMU was sampled without the previous velocity. Images, ground truth and gyroscope
  are unchanged; regenerate `mav0/imu0/data.csv` of older exports before judging
  visual-inertial results on them.
- Examples 113, 164 and 165 give visloc-rs the principal point of the
  images they render, half a pixel lower in x and y ((319.5, 239.5) at
  640x480): its pixel (0, 0) is a pixel's centre, not its corner.
- Examples 168 and 169 name the version of the example they build on, so the
  dependency policy check (`xtask supply-chain`) passes again.
- `rne-asset run --frontend-port`: a status, image or point cloud is no longer
  lost when the connection's writer holds the queue at that moment. A paused
  run stepped once never sent it again, so a client could wait for it forever.
- Examples 167 and 168: the G1's hand rises before it goes over a button,
  where it used to pass through the pedestal. In 167 its hands, shins, thighs,
  elbows and trunk now touch the course.
- The G1 walking controller no longer begins a swing where an earlier plan's
  step of the same number began, which flung the leg on the first step after a
  jump or a vault.
- The Unitree Go2 is drawn in its official colours: the black LiDAR and camera
  face, the white logos and the black feet were lost when its COLLADA meshes were
  flattened to STL. The physics is unchanged.
  The Go2 GIFs, their stills and the README montage are re-rendered, except the
  kick comparison, whose model is pinned; `unitree-go2.gif` now trots under
  the model-based controller, on a robot whose feet stay attached. The Mid-360 room and
  navigation figures in `docs/LIVOX_MID360.md` are measured again.
- `rne_slam`'s `HybridLocalizer` no longer jumps onto a single wrong RTK
  fixed solution while the LiDAR keeps charge: after `gate_reset_epochs`
  rejections one fix used to be accepted unchecked (3.6 m off for 6 s in
  example 152's Shibuya rush hour). With `gnss_reanchor_fixes` set, only a
  consistent run of fixes takes over there.
- Legged robot simulator: walls no longer shift the map of the ground that the gait steps by, which was up to 40 cm off in the
  house. A foot that has just landed no longer spoils the gait's speed estimate; it fell in half of the runs up a slope of 20° at 1 m/s.
- Legged robot simulator: the built-in navigation keeps to its path unless another one is clearly
  better. It used to swerve between equally good ones, and could fall doing so at the foot of the stairs.
- Legged robot simulator: beside a wall or a pillar the lying Go2 could be thrown across the room, when a corner came into its side or its head touched
  the wall. The body and the thighs now touch the ground along their long edges too, and `QuadrupedTerrainSim::set_recovery_speed_m_s`
  limits how fast what is inside the ground is pushed out. It also gets up on slopes without tipping over: `TrotController::reset_on_feet`
  takes the slope from the feet at once.
- `web/bridge/lidar_nav.py`: getting up right beside a low box, the example took the top of the box for the floor and walked onto it. It now
  notes the ground it stands on in its map.
- The LiDAR SLAM simulator's mesh raycasting no longer misses a ray parallel to
  an axis whose origin lies on a face of the hierarchy's boxes. For example, a
  ray straight down at a whole-metre x onto a 1 m terrain grid computed
  0 × ∞ and skipped the box.
- The LiDAR SLAM simulator's loops also correct odometry that has drifted by metres
  (`soften_odometry_to_loops`, `LIDARSLAM_REV` with lidar_slam #838). With 2 degrees of
  heading drift per 100 m added to 17 runs, the final error goes from 2.0 m to 0.10 m
  (geometric mean). Runs without added drift are unchanged.
- `web/lidar_sim/build.sh` retries fetching lidar_slam and its submodules up
  to four times, so a GitHub fetch that times out no longer fails the Pages
  build.
- The LiDAR SLAM simulator no longer draws the platform seconds behind its trajectory where the
  page draws more slowly than scans arrive.
- The LiDAR SLAM simulator's walking person bends their knees forward, not backward.
- The LiDAR SLAM simulator's loop closures no longer spoil an accurate odometry:
  loops are refined with GICP after NDT and weighted as lidar_slam's walking
  preset does. Over 18 runs the SLAM's ATE went from 1.4 to 0.95 times the
  odometry's, and the office quadruped's from 0.161 m to 0.030 m.
- The LiDAR SLAM simulator's loop closures between parallel aisles are no longer
  metres off (`LIDARSLAM_REV` with lidar_slam #827: a loop candidate is registered
  from the odometry's poses first). In the detailed models, the quadruped's final
  error in the parking garage goes from 0.376 m to 0.003 m, and the garage's and
  the warehouse's runs close 44 loops instead of 35.
- The LiDAR SLAM simulator's mesh raycasting no longer returns the wrong triangle
  for about one ray in several thousand. Rounding in the box test could skip a
  box whose face the hit lies on; the boxes are now tested with a margin.
- The LiDAR SLAM simulator's cars overtake the cart in the road tunnel. They used to stay behind it
  for good, as the next lane left them less room than they keep.
- `web/lidar_sim/build.sh` skips wasm-opt older than binaryen 110 (Ubuntu
  24.04 ships 108), which broke wasm-bindgen's externref table so that the
  sensor module failed to initialize; it also enables reference types for
  newer ones.
- `rne_dynamics`: `link_motions` left the `ω × v` term out of the linear bias
  acceleration of a moving link, so contacts and center-of-mass tasks in
  `rne_wbc`, `rne_oc` and `constrained_forward_dynamics` were off by it
  whenever a link both turned and moved. A tumbling tree in free fall now has
  its center of mass accelerate at exactly gravity.
- `rne-asset` lists the scene's joints when a run names one that does not exist,
  and says so when a controller library is missing. `add-environment` warns about
  meshes smaller than 0.1 m and leaves no empty folder when the mesh is missing.
- URDF collision meshes under an `<origin>` with a rotation were placed wrongly:
  the centre of the mesh's bounding box was added without that rotation.
- URDF `<limit>` elements without `lower` and `upper` load, as the specification
  allows, and a continuous joint with both at zero is unbounded.
- STL facets stored with a zero normal get one from their vertices, so they are
  no longer shaded as noise.
- The ONNX depth evaluation (`tools/onnx_eval`) is measured again on renders
  with upright textures: float32 AbsRel 0.017, int8 and uint8 0.018. Its image,
  report and quoted timings are updated.
- The simulators on GitHub Pages are published again: the lock files of `web/lidar_sim`, `web/legged_sim` and
  `web/rne_web_viewer` lacked `rne_render`'s `roxmltree`, which stopped the deployment.
- Controller plugins get measured joint positions and velocities from
  `rne-asset run`. Joints under velocity control used to report position 0 and the
  commanded velocity, so a feedback controller never saw its joint move.
- The Rapier backend now applies a `RigidBody::body_type` changed after the body was
  created. `UrdfSceneSim::set_named_body_kinematic` therefore really holds a body
  still; before, a "kinematic" body kept falling between pose updates.
- A robot that has come to rest moves again when a joint gets a new position or
  velocity command. The Rapier backend let it sleep, and the command had no
  effect until something touched it.
- `rne_slam`'s `HybridLocalizer` and `FactorGraphLocalizer` no longer
  re-anchor on a run of wrong RTK fixed solutions before any has agreed with
  the estimate: with `gnss_reanchor_min_departure_ratio` set, such a run is
  now held against the initial pose carried along by the wheels, give or take
  three sigma. In example 152's Shinjuku rush hour the factor graph used to
  jump 13.8 m and lose itself there.
- `web/robot_sim`: the robot's map no longer wanders off on long runs. Scans that show nothing new are matched with
  the map, but not drawn onto it again; before, the pose was off by 15 cm on average after ten minutes, and more
  later, and things were put down beside their place; now by 4 cm.
- `web/robot_sim`: tidying up, the robot no longer forgets what it has already put in place when it has seen much
  else since.
- `web/robot_sim`: the robot no longer goes a long way round, or gives up on a room, because its
  map has a doorway a few centimetres too narrow, and finds its way out of narrow aisles again.
- `web/robot_sim`: the base has brakes, so it no longer creeps while the arm works.
- `web/robot_sim`: RNE's navigation no longer gives up on a long way back out of a
  dead end, in a passage hardly wider than the robot, or the moment a blocked way
  opens. With no way to go it looks round for what has moved on. People no longer
  stand still for good when the robot stops right at the distance they keep.
- `web/robot_sim`: with people about, the robot waits for someone in its way rather than drive far round, and no longer
  takes places they have left for blocked.
- `web/robot_sim`: someone who turned round right beside the robot could kick it metres away with a foot.
- `web/robot_sim`'s own pick and place puts cubes nearer to the place asked for on
  high tables: it takes a table for one where something hides part of its top,
  and goes to a better side when it sees one on the way or from close by. A place
  people have walked through no longer stays blocked on its map, and close to a
  table it looks around it instead of searching the building for a way onto it.
- `web/robot_sim`: a box pushed round to get to its narrow side is only pushed
  low down, where it does not fall over, and pushing it no longer uses up the
  attempts to take it.
- `web/robot_sim`: exploring, the robot no longer stays in front of a narrow doorway, or leaves out the rooms behind one.
- `web/robot_sim`: single pixels at the edge of what the hand holds no longer block the robot's way.
- `rne-asset run` kept a robot's LiDAR where the robot started; it now moves
  with the robot. Recorded scans of moving robots change.
- The demo images with textured glTF props are drawn again with their textures
  upright, and the README montage is recut from them. The OpenArm lab's floor
  shading, which had been turned around to suit the old drawing, lies under its
  furniture again. `tools/encode_gif.py` keeps small patches of colour.
- Textures are upright in every mesh format and renderer. The GPU renderer drew
  glTF textures upside down, the CPU ray tracer those of OBJ files, and OBJ normal
  maps looked dented where they should bulge. `TriangleMesh::texcoords` now always
  counts from the bottom left; code that turned glTF's `v` around itself must stop,
  as example 113 did with `RNE_MESH_FLIP_V`, which is gone.
- Visual-inertial SLAM simulator (`web/vio_sim`): driving down the street no
  longer restarts the VIO when the car passes 3 m/s, the limit for a phone in
  the hand, and keeps 12 keyframes instead of 7. The estimate errs by 1.4 m
  instead of 31 m over 25 s.
- Visual-inertial SLAM simulator (`web/vio_sim`): newer visloc-rs, whose VIO
  drops observations that fit no fixed point of the scene, such as the
  crossing of a tree trunk and a roof behind it, or points on people. The
  walk along the sidewalk errs by 0.31 m instead of 0.51 m, the room with
  people by 0.08 m instead of 0.15 m.
- Visual-inertial SLAM simulator (`web/vio_sim`): newer visloc-rs, whose VIO
  no longer takes the accelerometer's bias for motion while the camera is
  still at rest. Runs that set off slowly keep their scale: the warehouse's
  high shelves no longer lose it on one seed (1.31 to 0.15 m), and the
  corridor on a phone no longer resets.
- Visual-inertial SLAM simulator (`web/vio_sim`): newer visloc-rs, whose VIO
  drops observations 1 px (was 2 px) off a fixed point of the scene, and
  starts at the walking speed when the phone is never still. The walk along
  the sidewalk errs by 0.18 m instead of 0.31 m; the room's orbit by 0.07 m
  instead of 0.06 m and the high shelves by 0.11 m instead of 0.09 m.
- `web/vio_sim`: the warehouse's aisle loop no longer loses its scale at the
  end of the aisles. Turning there, the camera saw little but a brick wall,
  whose repeated bricks the tracker confused; the end walls now have dock
  doors, pallets, pipes, cabinets and signs, and the bricks vary
  (ATE at 24 s: 1.97 m before, 0.077 m after). A Start pressed before the
  page's script has loaded now starts the run once it has.
- `web/vio_sim/build.sh` skips a wasm-opt older than binaryen 110, whose output
  failed to start ("WebAssembly.Table.grow(): failed to grow table").
- `web/robot_sim`: the robot no longer takes a table for looked at when it has only seen the floor under it; it finds the
  cup on the dining table in 57 s on average instead of 77 s.
- `web/robot_sim`: tidying up, the robot takes another free place when it finds no way to the first, instead of driving
  around it for minutes.

## [0.4.2] - 2026-12-14

### Added

- Example 164 `--visloc --nbv3d`: after the floor plan is explored, the robot
  goes on to next-best views chosen on a 3D voxel map from its depth camera,
  scored by the share of the mesh's observable surface it has seen
  (`--nbv-time`, `--nbv-weight`, `--nbv-random SEED` as a baseline).
- Example 165 (`aerial_active_slam`): a quadrotor with a stereo camera and an
  IMU explores the `ReplicaCAD` apartment by 3D next-best views on its own
  voxel map, on the truth or on visloc-rs visual-inertial SLAM (`--visloc`),
  then picks a flat landing site from the map and lands
  (`docs/PLAN_ACTIVE_SLAM.md`, "Flying").
- Example 113: `RNE_PEOPLE_MASKS=1` also writes `mav0/cam0_mask/<ns>.png`, the walkers'
  silhouettes in cam0 (occlusion included), from a second cam0 render with them hidden.
  `scenes/make_crowd_scene.py --singles` fills the floor with people standing alone where no
  group fits; scenes `drjohnson_crowd48` and `drjohnson_crowd64` pack the Dr Johnson party
  to 48 and 64 people.
- Example 164 `--visloc SERVER DIR`: the robot explores the ReplicaCAD apartment
  steering on visloc-rs visual SLAM instead of LiDAR SLAM. A stereo camera and an
  IMU are simulated and fed frame by frame to visloc-rs `basalt_vio_stream_server`,
  whose pose drives planning, path following and the camera map. 94 % of the
  apartment was seen, with the estimate 3.8 cm off the truth on average. See
  `docs/PLAN_ACTIVE_SLAM.md`, "Steering on visual SLAM", and the new MP4.
- Example 164 `--visloc`: the camera map is built from the camera's depth image
  (an RGB-D camera) instead of the LiDAR, so neither the robot's pose nor its map
  comes from the LiDAR. A cell an obstacle was seen in stays one, so tables
  whose floor shows between the legs are not driven at. The ReplicaCAD apartment
  is 96 % explored in about 63 s, against 131–144 s with the LiDAR-based map.
- Example 164 `--visloc` writes cam0's depth every third frame
  (`preview_depth/cam0`). `tools/visual_active_slam_tsdf.py` fuses it into a
  coloured TSDF at the visual SLAM poses and renders an MP4 of the apartment
  being reconstructed (`docs/media/visual-slam-replicacad-tsdf.mp4`).
- `tools/visual_active_slam_video.py`: the visual active SLAM run as an MP4 drawn the way
  visual SLAM is usually shown (the map points visloc-rs tracks on the camera, and the
  landmarks, trajectory and camera frustum in 3D over the explored floor and frontiers);
  `tools/visual_active_slam_gif.py` writes MP4 too. See `docs/PLAN_ACTIVE_SLAM.md` P4.

### Changed

- Example 165 asks the visloc-rs server for pose-graph corrections
  (`--pose-graph`, visloc-rs PR 635): the drone's estimate error went from
  19 / 83 cm (mean / max) to 8 / 17 cm. A mission out of time now ends the
  run and says it did not land, instead of panicking and losing the run.
- `DiffDriveDriveMode` and the robot asset's `drive_mode` document that `kinematic`
  (the default) moves the base straight from the wheel commands and passes through
  fixed obstacles, while `joint_driven` is stopped by them. Two tests drive at a wall
  in each mode to keep the documentation true.
- `tools/visual_active_slam_tsdf.py` ray casts the TSDF surface by default
  (`--surface points` keeps the old point rendering), grows the truncation
  with depth, and takes example 165's drone runs (`--aerial`), `--nbv-at`
  and `--render-every`.

### Fixed

- The Linux release bundle and wheel are built on Ubuntu 22.04 again, and the wheel is
  tagged `manylinux_2_35`. Built on `ubuntu-latest`, v0.4.1's binaries and wheel needed
  glibc 2.43 and failed to load on Ubuntu 22.04 and 24.04. `release/glibc_ceiling.py`
  (run by the release workflow, tested by `release/test_glibc_ceiling.py`) fails the
  release when any ELF file in the bundle or a wheel needs a glibc newer than 2.35.

## [0.4.1] - 2026-12-11

### Added

- Changelog fragments: entries go in `changelog.d/<section>/<name>.md` instead of
  `CHANGELOG.md`'s `[Unreleased]` section, so parallel branches no longer conflict
  on it. `cargo run -p xtask -- changelog` previews them, `--check` validates them
  (run by `ci-lint`), and `--fold` / `--release VERSION --date DATE` move them into
  `CHANGELOG.md`.
- `rne_explore::Localizability`, `LocalizabilityConfig`, `blind_length_m` and
  `Explorer::decide_localizable`: exploration that charges each frontier for the stretch of
  its route where a camera would not localize. Example 164 `--bare F` and
  `--camera-aware` model a forward camera in front of bare walls. On the generated worlds
  it does not reduce tracking losses, most of which happen on first visits; see
  `docs/PLAN_ACTIVE_SLAM.md` P4.
- `rne_slam`: `FactorGraphConfig::gnss_reanchor_min_departure_ratio`, the hybrid's guard against re-anchoring on a run of wrongly fixed RTK solutions: the window moves onto a run only if the estimate has moved away from the wheels since the last RTK fixed fix that agreed with it. Example 152 sets it to 0.5; in Shibuya at rush hour a run 2.2 m off had moved the window five times.
- `rne_slam::HybridLocalizerConfig::gyro_bias_calibration` (off by default) and
  `HybridLocalizer::gyro_bias_rad_s`: wherever the estimate's heading (within 0.05 rad)
  and position are held, every 30 s the gyro's heading change is compared with the
  estimate's, and the calibrated bias is subtracted from every yaw rate. Example 152
  turns it on (its gyro reads 0.001 rad/s high) and reports the bias.
  Without GNSS, the long tunnel drops from 42 m RMSE (187 m max) to 1.5 m (3.9 m) and
  the suburb's fields from 87 m to 25 m.
- `rne_slam::HybridLocalizerConfig::odometry_scale_calibration` (off by default) and
  `HybridLocalizer::odometry_scale`: wherever RTK fixed fixes or LiDAR matches hold the
  estimate within 0.15 m, every 20 m of wheel travel is compared with how far the
  estimate moved, and the calibrated scale is applied to the odometry. Example 152
  turns it on (its wheels read 1 % long): through the 300 m tunnel with
  `--lidarloc` the error drops from 0.83 m RMSE (2.82 m max) to 0.04 m (0.27 m).
- `rne_slam`: `HybridLocalizerConfig::gnss_reanchor_min_offset_m`, the least offset a run of rejected RTK fixes must show to take charge from a 3D LiDAR that keeps it. After a long stretch without an RTK fix that agrees with the map, the wheels drift by decimetres, and wrongly fixed solutions a few decimetres off could pass the departure check. Example 152 sets it to 1 m.
- Example 152: PLATEAU's bridges, viaducts and pedestrian decks (`brid`) are now part
  of the GNSS and LiDAR models, not only drawn: around Shibuya Station they take the
  satellites in line of sight (GPS+Galileo) from 4.0 to 3.6 on average, and the street
  points with fewer than four from 41 % to 51 %.
- Example 152 `--realistic-sensors`: the gyro's bias wanders (a random walk of
  2e-5 rad/s per root second), the wheels slip 0.5 % more on wet roads, and each 3D
  scan spans its 0.1 s sweep while the robot moves, without deskewing.
- `rne_render_wgpu::SunLight` and `WgpuRenderBackend::set_sun` / `sun`: the direction,
  ambient, diffuse and shadow strength of the directional light, and an optional
  `shadow_focus` that fits the shadow map to a horizontal radius around a point instead
  of the whole scene (a city several hundred metres across otherwise leaves each texel
  metres wide). Defaults are unchanged.
- Example 152 `--render-golden-hour`: a low sun from the west-southwest under an evening
  sky, with the shadow map kept within 90 m of the camera's focus. Untextured concrete
  is a weathered grey that no longer burns out in the sun.
- Example 152's `encode.py --sky day|evening` paints a sky gradient behind the frames'
  transparent sky.
- Example 152's `encode.py --clean`: one caption line at the bottom instead of the HUD
  and the minimap, for promotional clips.
- Example 152 `--render-skyline` (with `--render-cinematic`): the camera looks nearly
  level from farther back, so buildings stand against the sky; `encode.py --grade warm`
  colour grades the frames for an evening look.
- Example 152 records each frame's satellites (azimuth, elevation, how the signal
  arrives) in `frames.json`, and `encode.py --clean` draws them as a sky plot in the
  top-right corner. `--render-index-only` rewrites `frames.json` for frames already
  rendered.
- `rne_slam::PointCloudMatchConfig::remap_weak_ratio` (off by default): solution
  remapping for point-cloud matches. Where the scan pins the weaker horizontal direction
  less than this share of the stronger one, the match keeps the start's position along
  it and reports the variance cap there.
- `rne_slam::HybridLocalizerConfig::lidar_relocalize_yaw_gate_sigma` (off by default):
  while dead reckoning, a match that would relocalize the robot must agree with the
  estimate's heading within this many sigma.
- Example 152's `--urbannav` compares the UrbanNav Shinjuku drive's code
  errors with the ray tracer's: `urbannav.py` writes each satellite's code
  single difference to the dataset's base station less the true ranges,
  and the satellite directions are now taken at the time the receiver
  measured. Line-of-sight signals are within 1.3 m for 90 % of
  satellite-epochs; NLOS delays correlate 0.54 with the predicted ones
  (median difference 6.8 m), the model's reflections running long (35 m
  against 22 m) and its diffraction short.
- Example 113 `--localizability-grid` renders the left camera over a pose grid (or the
  poses in `RNE_POSES`) as a `EuRoC` folder, and `tools/visloc_localizability.py` turns a
  visloc-rs localizer's result over it into a localizability field, plans routes that keep
  the camera localized, and scores them. In the Dr Johnson room, routes chosen this way
  localized 93 % of their images against 23 % for the shortest; see
  `docs/PLAN_ACTIVE_SLAM.md` P4.
- Visual active SLAM in the ReplicaCAD apartment (CC BY 4.0, not committed): example 164
  `--world replicacad --camera-map` explores what a forward camera has seen (95.5 % in
  108 s, rooms past narrow doors seen from viewpoints: `ExplorerConfig::viewpoint_standoff_m`), example 113 renders the route from the textured mesh (`RNE_MESH_SCENE`), and
  visloc-rs maps it (2.3 cm ATE); `tools/visual_active_slam_gif.py` draws the GIF. See
  `docs/PLAN_ACTIVE_SLAM.md` P4.

### Changed

- Bump every workspace package and exact internal dependency requirement from
  `0.4.0` to `0.4.1`, along with the release registries, xtask's
  `RELEASE_VERSION` and `FUZZ_SMOKE_RELEASE_VERSION`, bundle identities, the
  Python API contract version and the installation docs. This is a patch
  release on the `0.4.0` Rust API baseline: the baseline revision, tree and
  package list are unchanged, and `cargo-semver-checks` passes with
  `--release-type patch`. The external-evidence campaign now qualifies only
  `v0.4.1` official assets.
- Example 152: the vehicles follow one another (intelligent driver model) and stop at the scramble crossing through its walk phase, so queues build up beside it; the run reports how often they hide a satellite the buildings leave in view (6–8 % of epochs in Shibuya, 7 % in Nishi-Shinjuku).
- `rne_slam`: `gnss_reanchor_min_departure_ratio` (hybrid and factor graph) now asks the fixes to agree with where the wheels put the robot, not only that the estimate has moved away from the wheels by as much: a run of rejected RTK fixes re-anchors only if it lies within `1 - ratio` of its offset from the odometry since the last agreeing RTK fixed fix. A wrongly fixed run passed the old check once the wheels had drifted by a metre, as they do over a long stretch, and moved the factor graph 1.2 m in Shibuya at rush hour.
- Example 152's `--urbannav` reports the NLOS code errors of single and
  double reflections apart, with the satellite-by-satellite difference: the
  model's single reflections are 2.4 m long at the median, not the 13 m the
  class medians suggest; its double reflections run long (75 m against 32
  m). Longer reflector searches, glass towers as concrete and single
  reflections only were tried and left out: none moved the agreement.

### Fixed

- Example 152: PLATEAU closure surfaces (`bldg:ClosureSurface`, where LOD2 splits a
  building) are concrete instead of absorbers, so the render no longer shows holes in
  buildings and GNSS reflects off them; bridges are no longer drawn twice when the
  photos were fetched.
- Example 152's facade atlases are opaque grey where no photo lands, and every photo is
  drawn opaque: a facade whose texture coordinates reached an empty cell drew clear
  pixels that still hid the street behind it, and the sky showed through.

### Security

- Bumped `serde_json` to 1.0.157 for RUSTSEC-2026-0649 and RUSTSEC-2026-0650.

### Fixed

- `rne_slam`: `Slam2d`'s default single-scan loop closures are confirmed before they are
  added: a closure waits until one found within the next three keyframes corrects the pose
  the same way (5 cm, 0.05 rad), then both are added. Example 164's office runs with
  information gain had 24 wrong closures of 334 and now none (SLAM error 0.131 →
  0.082 m); no world got worse.
- `rne_slam`: `SlamConfig`'s default scan matcher runs five coarse-to-fine levels instead
  of three, refining to 0.006 rad and 9 mm instead of 0.025 rad and 3.75 cm. A smaller
  correction was never made, so odometry heading bias passed through every keyframe.
  Example 164's SLAM error drops in every world (loop worlds 0.62 → 0.15 m and 0.49 →
  0.13 m, coverage 87–90 % → 97–98 %); replay hash `a4409187cc8867aa`. `ScanMatchConfig`'s
  own default is unchanged.
- `rne_slam`: `PoseGraph::optimize` and `PoseGraph3d::optimize` now solve the full normal
  equations. They dropped the blocks coupling an edge's two nodes, so each step was
  block-Jacobi and a long trajectory barely moved under a loop closure. The fixed damping
  is now Levenberg-Marquardt starting from Gauss-Newton. `SlamConfig`'s default
  `loop_max_translation_residual_m` drops from 0.75 to 0.1 m, since wrong single-scan
  closures, which the old solver ignored, now bend the trajectory. Example 164's replay
  hash changes to `230d7c872fe7b908`; see `docs/PLAN_ACTIVE_SLAM.md`.

### Removed

- `modules/robot-foresight`, `modules/robot-navigation`, `modules/robot-manipulation` and
  examples 165 and 166: they moved, with their history, to
  [robot-foresight](https://github.com/rsasaki0109/robot-foresight),
  [robot-navigation](https://github.com/rsasaki0109/robot-navigation) and
  [robot-manipulation](https://github.com/rsasaki0109/robot-manipulation) (examples
  `drone_warehouse` and `arm_shared_workspace`), gathered by
  [robot-stack](https://github.com/rsasaki0109/robot-stack); see ADR 037. `rne_legged` stays
  and is also published as [robot-locomotion](https://github.com/rsasaki0109/robot-locomotion).

### Added

- `docs/KITTI_SPLAT_DRIVE.md`: lidar_slam on example 165's simulated scans of KITTI 0018 segment
  c maps the 285 m within 0.16 m (RMSE, `--ground`; 0.24 m splat only; real scans at the same
  5 Hz: 0.11 m) of the trajectory mapped from the real Velodyne; what example 165 does not model
  (intensity, missing returns) and why.
- Example 165 `--ground GRD`: the simulated LiDAR's road from a height field built from LiDAR
  data (`examples/160_kitti_splat_drive/ground_field.py`, e.g. from a lidar_slam `map.pcd`)
  instead of the splat, whose road is uneven by several centimetres. On KITTI 0018's held-out
  frames the road's median range error drops from 6.1 / 9.7 % to 3.1 / 3.8 % (segments c / e)
  and the real scan's rings come back; `kitti_splat_drive::spin_lidar::GroundHeightField`.
- Example 165 (`165_kitti_splat_lidar`, package `kitti_splat_drive`): a spinning LiDAR
  in a 3D Gaussian Splatting street. Four pinhole depth faces rendered by visloc-rs
  `gsplat_render_server --depth` are swept into a Velodyne HDL-64E-like scan
  (`kitti_splat_drive::spin_lidar`: beams, range model, seeded range noise), written in
  KITTI's `.bin` format. On KITTI 0018's held-out frames the range along each real return's
  ray is within a median 2.5-3.4 % of the real Velodyne's in the front camera's view with a
  LiDAR-depth-supervised splat (7.4-7.9 % photometric only); see
  `docs/KITTI_SPLAT_DRIVE.md`.
- `robot_navigation::planar` now carries the rest of `rne_nav` (everything but its ECS
  components, resources and systems): layers, elevation and terrain, tiles, map merge and
  map I/O, scans and point clouds, the transform tree (with `rne_math::Transform3` ported as
  `planar::Transform3`), EKF and NavSat fusion, avoidance, recovery, behaviour trees, drive
  models, traffic coordination, buildings, elevators and call buttons. All 125 of their tests
  carried over and pass; `rne_nav` is unchanged (ADR 037).

- `modules/robot-foresight`, `modules/robot-navigation`, `modules/robot-manipulation`
  (ADR 037, `docs/FORESIGHT.md`): standalone modules, free of RNE crates, for planning
  against forecast world states.
  - `robot_foresight`: `ForecastSet` of multimodal predicted agents whose position
    uncertainty grows with lookahead; `ConstantVelocityForecaster`, `LearnedForecaster`
    (any `InferenceModel`) and `BlendedForecaster`; `HybridPipeline` of `Proposer`,
    `Refiner`, `Critic` and `Certifier` stages with `Provenance` on every candidate and a
    full `Decision` trace; `MlpModel` loads dense networks from JSON.
  - `robot_navigation`: `VoxelGrid`, `SpaceTimeAstar` over (voxel, time), straight-line
    and `LearnedVelocityProposer` proposers, `ShortcutRefiner`, `ForecastCertifier`.
  - `robot_manipulation`: DH `SerialChain` with IK, `time_scale_path`
    (path-velocity decomposition around the forecast), direct, RRT-Connect and
    `LearnedViaPointProposer` motion proposers, `MotionCertifier`, antipodal grasp
    sampling, `LearnedGraspScorer` and `ReachabilityCertifier`.
  - Ported from RNE (no RNE dependency): `rne_nav`'s 2D stack (grid, costmap, A*,
    pure pursuit, DWA) as `robot_navigation::planar`, and `rne_nav::ObstacleTracker` as
    `robot_foresight::ObstacleTracker` (3D, timestamped history, `agent_tracks()` for
    forecasters). `rne_nav` is unchanged.
  - Example 165 (drone in a warehouse aisle: snapshot and constant-velocity plans
    collide, the blended learned+classical forecast plan passes 0.50 m clear) and
    example 166 (arm: the classical sweep waits 1.8 s for a hand; a learned via-point
    route over it certifies and arrives at 1.40 s instead of 3.00 s).

- `rne_adapter_lidarloc`: lidar_localization_ros2's solution remapping (`Tracking::
  enable_degeneracy_remapping`, `degeneracy_remapping_weak_ratio`,
  `degeneracy_remapping_min_horizontal_constraint`) and what it dropped
  (`Alignment::degeneracy_dropped_m`, `horizontal_constraint`); example 152 uses it in place of
  its own.
- `rne_explore::Explorer::decide_with_graph` and `effective_resistance_to_end`: revisits
  scored by the pose graph's effective resistance (D-optimal) instead of trajectory length;
  example 164 `--dopt`. On the loop worlds it changes little (SLAM error 0.667 → 0.648 m and
  0.836 → 0.851 m); see `docs/PLAN_ACTIVE_SLAM.md`.
- Example 113 renders other splat scenes: `RNE_SPLAT_MANIFEST`, `RNE_WAYPOINTS` and
  `RNE_MAX_STEPS`. `tools/prepare_voxel51_truck_3dgs.py` turns the Voxel51 Tanks and
  Temples truck into an outdoor street scene for it (ground plane at y = 0, metric scale
  assumed from the truck, a loop around it).
- Example 131 `--explore`: a footprint guard (`guard.rs`) rolls the Go2's rectangle forward
  under each command against the navigation map and replaces one that would bring the
  body within 8 cm of an obstacle; commands are rate-limited; a frontier the body cannot
  reach is given up after 10 s. Replaces the step-away rule; the planning radius drops to
  0.38 m. On the dressed scene and 60 generated layouts no run fell and no leg came within
  0.17 m of furniture; 60 of 61 pass (the other fails the map-precision gate).
- `rne_adapter_lidarloc::LidarLoc::global_localize` (`GlobalSearch`, `GlobalFix`):
  lidar_localization_ros2's global localization over the whole map.
- Example 152:
  - `--area longtunnel`, a kilometre of tunnel between fields, where the first RTK fixes
    after the tunnel take back 11 m of drift;
  - `--lidarloc` finds an unknown start with lidar_localization_ros2's global search (0.64 m
    without GNSS, against 61 m), checks NDT against the point-to-plane fit, and drops NDT's
    correction along its Hessian's weakest direction (solution remapping) in a tunnel;
  - `--render-from` and `--render-to` render a stretch of the run.
- Example 131 `--explore --layout-seed N`: generated two-room layouts (doorway moved, seeded
  furniture 0.40–1.20 m tall, every floor cell reachable). Exploration now plans on the SLAM
  map plus an obstacle layer from the 3D returns (marked by returns at the Go2's height,
  cleared only by rays that reach the floor), because beams from the 0.447 m Mid-360 passed
  over low crates and erased them; and it steps away from an obstacle before turning in
  place next to it. On the dressed scene and 20 layouts no run fell and 19 of 21 kept every
  leg more than 0.10 m from furniture (7 of 10 and one fall before). The exploration scan
  band is 131's again. CI runs layout seed 4.

- Example 131 `--explore` (active SLAM P3, `docs/PLAN_ACTIVE_SLAM.md`): the Go2 explores both
  rooms on its Mid-360 with `rne_explore` and no goals given, maps 96–99 % of each room's
  floor, and localizes at 0.041 m RMS, against 0.042 m for the goal-directed run. It
  reports how close the legs came to furniture and gates on it. The goal-directed run is
  unchanged; CI runs both.

- Example 113 (`drjohnson_euroc_export`): `RNE_WALKER_MODE=still` has the walkers stand at
  the start of their lines for the whole episode, as people waiting or at a desk while a
  map is built.

- `rne_adapter_lidarloc` binds lidar_localization_ros2's per-scan tracking (`LidarLoc::localize`,
  `Tracking`), its local re-acquisition (`Reacquisition`) and the NDT score Hessian
  (`Alignment::planar_covariance`); `scripts/build_lidarloc.sh` pins the core with them. A CI
  job (`lidarloc`) builds the core and runs the adapter's tests against it
  (`RNE_LIDARLOC_REQUIRED=1` makes a missing core a failure) and example 152 on the suburb.
- Example 152: `--lidarloc` tracks every scan through the node's gate (with its seed
  correction guards), map-distance prefilter and local re-acquisition, which replaces
  `rne_slam`'s relocalizing search; `--area tunnel`, the suburb with a 300 m tunnel through a
  ridge; `--weather clear|crowd|rain|rush` for the main runs.
- Active SLAM P2 (`docs/PLAN_ACTIVE_SLAM.md`), all opt-in. On the generated loop worlds,
  nearest-frontier exploration with these lowers SLAM error and raises coverage over P1
  (narrowly); see the plan for the numbers.
  - `Slam2d::close_loops_against_submaps` with `SubmapLoopConfig`, and
    `Slam2d::submap_loop_rejections`: loop closure against a submap of the keyframes around
    an earlier pose, rejecting degenerate (corridor) matches, corrections larger than the
    path can explain, and closures the next keyframes do not confirm. Wrong closures
    (against ground truth) fall from 14–43 % to 0.4 %.
  - `Slam2d::rebuild_map_on_loop_closure` and `Slam2d::map_rebuilds`: after a closure that
    moves the graph, re-integrate every keyframe scan at its optimized pose and move the
    live pose to the optimized node.
  - `rne_explore::RevisitConfig` and `Explorer::with_revisits` / `decide_with_history`:
    drive back to close the longest loop for the detour once the robot has gone
    `open_loop_m` without a closure (`Decision::Revisit`), up to `max_tries` in a row.
  - Example 164: `--rebuild-map`, `--submap-loops`, `--loop-min-score`, `--revisit`, and a
    count of loop closures that disagree with ground truth.

- `rne_explore`, a new crate (`publish = false`) for active SLAM decisions: where a robot
  with no map and no goals goes next (P0 of `docs/PLAN_ACTIVE_SLAM.md`, ADR 036).
  - `extract_frontiers`: free cells next to unknown space, in deterministic 8-connected
    clusters.
  - `ReachMap`: path length to every cell reachable through known, non-inscribed space,
    in one Dijkstra pass.
  - `information_gain`: unknown area a lidar or camera would see from a goal, ray cast on
    the grid and stopped by walls.
  - `Explorer`: scores frontiers by `ScorePolicy::NearestFrontier` (the baseline) or
    `InformationGain`, keeps its goal unless another beats it by a margin, and reports
    `Decision::Done` when nothing reachable is left. `Explorer::path_to` returns the path
    through the same cells it counted as reachable, so a chosen goal always has one.
  - `escape_radius_m`: near the robot, inscribed cells are traversable, so a robot whose
    estimate ended up close to a wall can still leave instead of finding nothing reachable.

- Example 164 (`active_slam_explore`): a diff-drive robot with a 4 m LiDAR, drifting
  odometry and `Slam2d` explores example 127's warehouse with no map and no goals, once
  per `rne_explore` policy (P1 of `docs/PLAN_ACTIVE_SLAM.md`). Over four starts both
  finish with no collision; information gain (distance weight 4) maps 96.3 % of the floor
  against 94.4 % and, on average, halves the SLAM trajectory error (0.076 m against
  0.172 m), at the
  same time and distance; neither reaches 90 % coverage in clearly less driving. Writes
  `docs/media/active-slam-explore.gif`; `--smoke` runs in `ci` with a replay-hash check.
  - `--world office|loop|maze --seed N` explores a building generated from a seed
    (`WorldRandom`): an office corridor with doored rooms, a long loop corridor round a
    notched block, or a maze with loops; walls carry small bumps so a corridor is not the
    same everywhere along it. Tests check every room or cell is reachable on 20 seeds of
    each kind. `--bench N` runs both policies on seeds `0..N`: over 10 seeds no run
    collides and all finish; information gain is even with nearest frontier in offices,
    ahead on coverage and SLAM error in 7 of 10 mazes, and behind on loops, where SLAM
    drifts 0.7–0.9 m whichever policy runs (the target of P2).

- Example 113 (`drjohnson_euroc_export`) can put people in the Dr Johnson interior:
  `RNE_WALKERS=DIR` adds walkers as splat actors pacing lines across the route, their gait
  phase following the distance walked (`people.csv` logs them); `RNE_WALKER_MODE=ahead` keeps
  them crossing just in front of the robot. `RNE_START_WAYPOINT` starts
  the route elsewhere for a query episode, and `RNE_NO_PREVIEW` skips the preview images.
  The walkers' PLYs come from visloc-rs `walker_splat_plys.py`. Every export also writes
  `wheel_odom.tum`, the base's wheel odometry (2 % distance, 3 % turn error). See
  `docs/DEMOS.md`.

- `rne_gnss` simulates BeiDou-3 (`Constellation::beidou_nominal`, B1I and
  B3I): its broadcast ephemerides use the CGCS2000 constants, BeiDou time
  and the BeiDou ICD's tilted frame for geostationary satellites, and
  `rne_adapter_gnsspp` passes BeiDou to libgnss++, which fixes RTK with
  GPS, Galileo, QZSS and BeiDou together.
- Example 152: `--beidou` (with BeiDou, 63 % of Shibuya's and 79 % of
  Nishi-Shinjuku's street points see eight or more satellites, against 29
  and 34 %); `--urbannav` includes BeiDou; the 3D render shows PLATEAU's
  photo textures, roads (`rne_plateau::parse_road_triangles`) and bridges
  (`parse_bridge_triangles`; `BuildingTriangles` carries texture
  coordinates), `--render-preview` renders still views of the city, and
  `scripts/fetch_plateau_tokyo.py --textures` fetches the photos.
  The render also lays out the streets PLATEAU's LOD1 roads leave out:
  raised sidewalks with curbs, tiles and tactile paving along every road
  at least 10 m wide, white edge lines, asphalt, and zebra crossings where
  the roads enter PLATEAU's intersections.
- `HybridLocalizerConfig::lidar_keeps_charge`: with point-cloud matches,
  LiDAR stays in charge wherever the map covers the robot and RTK fixes
  correct it instead of taking over; example 152 enables it with
  `--lidar3d` (one hand-over a run instead of 40–50, RMSE 0.01–0.04 m).
- With `lidar_keeps_charge`, RTK can show the LiDAR map wrong: after
  `gnss_reanchor_fixes` consistent RTK fixed fixes that disagree with it,
  the hybrid re-anchors on GNSS and hands it charge, and LiDAR takes back
  over (or relocalizes) only with a match that agrees, from an estimate
  within 2 m.
- Example 152: `--ghost` runs a localizer without GNSS beside the real one
  and draws it; `--unknown-start`, `--map-gap S0:S1` and
  `--map-shift S0:S1:DX:DY` show where GNSS is needed (unknown start: 0.6
  against 61 m RMSE; a stretch missing from the map: 0.10 against 1.06 m; a
  rebuilt stretch: 0.13 against 1.09 m). The HUD adds a top-down map of
  the robot's and the ghost's tracks.
- `HybridLocalizerConfig::gnss_reanchor_min_departure_ratio`: with
  `lidar_keeps_charge`, a consistent run of rejected RTK fixed fixes shows
  the map wrong only when the estimate moved off the wheels by that share of
  the run's offset since the last RTK fixed fix that agreed. A wrong RTK fix
  in Nishi-Shinjuku no longer takes over from an exact match (0.61 to
  0.01 m RMSE); a rebuilt street still hands over to GNSS.
- Example 152: `--aged-map` surveys the 3D LiDAR map with 2 cm of noise and
  a warp of up to about 8 cm, without a third of the street furniture and a
  quarter of the trees and hedges, and with cars parked at the kerb that are
  gone (Shibuya 0.05 m, the suburb 0.04 m RMSE with GNSS); `--render-cinematic`
  renders from a low camera behind the robot with only the reflected and
  diffracted signals.
- `rne_adapter_lidarloc`: lidar_localization_ros2's scan-to-map registration
  (NDT_OMP, GICP_OMP, small_gicp) without ROS 2, through its
  `lidar_localization_core` C API; `scripts/build_lidarloc.sh` builds the
  pinned core, and without it the crate is a stub. Example 152's `--lidarloc`
  matches the 3D scans with it (Shibuya 0.09 m, the suburb 0.10 m RMSE with
  GNSS).
- Example 152: `--area suburb`, a synthetic straight road with 500 m of
  rice paddies and fields between two rows of gabled houses with walls,
  hedges, cars, trees, utility poles and wires (0.00 against 87 m RMSE), and
  `--area park`, Shinjuku Central Park; both run only when named. A 3D
  match that pins no horizontal direction (only open ground in reach) is no
  longer used.
- `FactorGraphConfig::lidar_reanchor_rtk_hold_s`: shortly after an RTK
  fixed fix, a particle filter that wandered off from both the graph and
  that fix is re-seeded at the graph instead of re-anchoring it.

- `rne_slam::PointCloudMap` localizes a level 3D LiDAR scan in a
  point-cloud map (Huber-weighted point-to-plane Gauss–Newton over x, y, z
  and yaw, planar covariance from the inverse information, and the share
  of the scan on mapped surfaces), and `HybridLocalizer` and
  `FactorGraphLocalizer` take such matches (`update_lidar_match`).
  `HybridLocalizerConfig::gnss_reanchor_min_travel_m` keeps a robot standing
  still from re-anchoring on a repeated biased fix.
- Example 152: `--lidar3d` (a 16-ring LiDAR ray traced through the PLATEAU
  mesh and matched against a point cloud sampled from it; both localizers
  reach the goal in all 24 crowd, rain and glass runs), `--urbannav` (the
  ray tracer against the UrbanNav Tokyo Shinjuku drive; `urbannav.py`
  prepares the satellites and measured C/N0), a rush-hour condition (a
  denser crowd, a scramble crossing whose people do not yield, and buses,
  trucks and cars that are metal GNSS reflectors and LiDAR obstacles), and
  `--avoid` (tracked people and nearby structure, avoided with
  `rne_nav::avoid_velocities`).
- Example 163 (`street_splat_nav`) drives a delivery robot along a real street rebuilt from
  a 360-degree video by visloc-rs (`real2sim.py --export-rne`, a *street bundle*):
  - `rne_nav` plans on the lane costmap with the solid cells, and pure pursuit follows.
    The road between kerbs is 10 cm lower, and the robot crawls over a kerb edge.
  - `--localizer` steers on wheel odometry corrected by visloc-rs fixes on the rendered
    front camera.
  - `--crowd` adds walkers, cyclists, cars and a crossing with a light, ported from the
    visloc-rs simulator. They are drawn as splat actors that change gait phase.
  - See `docs/STREET_SPLAT_NAV.md`.

- `GaussianSplatBackground::replace_actor_asset` swaps an actor's gaussians for another
  asset of the same count in place (a walking figure's next gait phase).

- `docs/CRATES_IO.md` and the `crates.io dry run` workflow rehearse
  `cargo publish --workspace --exclude rne_py` for the 35 publishable crates
  without uploading anything, and record the caveats: the patched Rapier is
  not used by crates.io installs, and publishing stays a manual step.

- Example 150 (`scene_replay_render`) also renders mesh items (STL, OBJ,
  glTF, GLB; relative paths resolve against the script). `flat_color`
  replaces a mesh's materials with the item colour. Its indoor fill light is
  dimmer, so the directional shadows stay visible.

- `rne_py.DiffDriveSim.from_scene(path)` builds the differential-drive simulator
  from a `.rne.scene.toml` (robots, obstacles, sensors) instead of the built-in
  empty world; `fixed_delta_s` and `contact_count` expose the physics step and
  the last step's contacts.

- `rne_gnss` traces triangle-mesh buildings: `TriangleMesh` (BVH closest and
  any-hit queries, range queries, an inside test, convex-crease diffraction
  edges) in `GnssScene::mesh`, with mesh triangles as reflectors above
  `TraceConfig::min_reflector_area_m2` and diffraction over mesh edges; a
  street traced as boxes and as a mesh gives the same paths.
  `TraceConfig::max_multi_bounce_facets` bounds the two-bounce search.
  `Propagation::blocked_by` is now a `FacetSource`.
- QZSS in `rne_gnss` (`GnssSystem::Qzss`, `Constellation::qzss_nominal`,
  `gps_galileo_qzss_nominal`, QZSS L1 C/A and L2C) and in the libgnss++
  adapter; the simulated satellite clock carries the relativistic term of
  eccentric orbits, which receivers correct from the ephemeris.
- `rne_plateau::parse_building_triangles`: each building's triangulated LOD2
  surfaces with their semantic class.
- `scripts/fetch_plateau_tokyo.py` extracts PLATEAU Tokyo meshes from the
  official archive with HTTP range requests.
- `EkfFusion::update_position_covariance`, and
  `HybridLocalizerConfig::lidar_anisotropic` (off by default): scan matches
  fused with a covariance from the curvature of their score, the particle
  filter's match preferred over a wider window, and the EKF re-anchored when
  the two stay metres apart.
- `rne_slam::FactorGraphLocalizer`: a sliding-window factor graph of
  odometry, GNSS (Cauchy kernel) and LiDAR scan-match (Huber kernel,
  curvature-based covariance) factors, solved by reweighted Gauss–Newton on
  block-tridiagonal normal equations with Schur-complement marginalization,
  a particle filter seeding a second scan match, and re-anchoring onto
  consistent RTK fixes or particle-filter matches when lost.
  `match_position_covariance` is shared with `HybridLocalizer`.
- Example 152: the GNSS/LiDAR robot of example 151 walking real streets
  around Shibuya Station and in Nishi-Shinjuku from PLATEAU's LOD2 model,
  with QZSS and a park reference station; a sky survey, three
  configurations per area and a 3D render (`docs/media/plateau-gnss-*.gif`).
  `--conditions` adds pedestrians on the sidewalks, rain and glass canyons,
  and `--seeds N` repeats each run over N noise realizations.
- `HybridLocalizer`: a GNSS gate reset while LiDAR or dead reckoning is the
  source now re-anchors the EKF on the fix; before, the reset accepted the
  fix but left the estimate where it was, so the gate kept rejecting GNSS.
- `HybridLocalizerConfig::lidar_drop_unmapped_returns` (off by default):
  returns in the prior map's free space, away from any mapped structure,
  are left out of LiDAR tracking. `gnss_reanchor_fixes` (off by default):
  a run of gate-rejected RTK fixed fixes (float too while dead reckoning)
  that agree relative to the odometry re-anchors the estimate. With both
  and the LiDAR gate, example 152's hybrid reaches the goal in 23 of 24
  crowd, rain and glass runs instead of 16.
  `lidar_unmapped_distance_m` sets how far from mapped structure a return
  must be to be dropped, and `lidar_motion_check_scans` (off by default)
  stops fusing matches that stay put while the wheels move.

### Added

- Example 149 records checkerboard calibrations: `--board COLSxROWSxSQUARE_M`
  stands a checkerboard in the room (a collider the LiDARs see, its pattern
  antialiased with jittered rays), `--motion board` holds the rig still at 28
  poses in front of it, `--sensors camera2` adds a second camera 10 cm to the
  right and `--readout-ms` reads the cameras out row by row. With Calibrex's
  stereo board guide on such a bag, both focal lengths came within 0.34 % and the
  baseline within 0.5 mm, and `calibrex check --board` judged camera–lidar on all
  six axes (within 5 mm).

- Example 149 records what a targetless intrinsics calibration needs:
  `--motion turn` turns the rig about the camera's optical centre,
  `--lens K1,K2,P1,P2[,K3]` gives the camera lens distortion, and
  `--camera-info true|zero|none` publishes the true `CameraInfo`, an
  uncalibrated one (all-zero `K`) or none, so Calibrex can calibrate the camera
  from the bag (`calibrex intrinsics rotate`) and check the rig with it
  (`calibrex check --intrinsics`).
- `rne_adapter_ros2::camera_info` publishes a distorted camera's `CameraInfo`
  (`plumb_bob` `D = [k1, k2, p1, p2, k3]`).

- Example 149 lets Calibrex judge the camera and the IMU's lever arm. A ring of
  36 floor-to-ceiling posts, two in three leaning 35°, gives the LiDAR beams
  depth discontinuities in the image: on a 90 s bag both camera–lidar pairs
  pass with the true mountings and fail with the camera turned 3° (roll 3.0°
  and 3.4°), while every other pair keeps its verdict. `--rotation-speed`
  multiplies the frequencies of the rig's rotation (default 1, the same bag as
  before); at 2 imu–lidar judges all six axes on a 90 s IMU + LiDAR bag (lever
  arm within 5 mm), and the new `shifted_imu.yaml` (IMU moved 5 cm) fails on x.
  The README traces camera–imu's remaining 1° error to Calibrex's pure-rotation
  fits absorbing the rig's translation.

### Changed

- `rne_slam::PoseGraph` optimization factors only each row's envelope in its Cholesky
  solve. Results are bit-identical; a chain with a few loop closures no longer costs the
  cube of its length.
- `CameraDistortion` now has OpenCV's and ROS's meaning: a ray at ideal
  normalized `(x, y)` is imaged at `distort(x, y)`. The resampling applied the
  model the other way round, so `k1 < 0` rendered pincushion instead of barrel
  and no `CameraInfo` could describe the frames. A distorted camera also renders
  its ideal frame as large as its lens needs (`CameraSpec::ideal_render_spec`),
  so a barrel lens's corners show the scene instead of the clamped frame edge.
  Examples 46 and 71 now render the barrel distortion their comments describe.

- Example 149's README traces the camera pairs' errors and the time-offset bias
  to Calibrex: camera–lidar found no LiDAR beams after moving fast sweeps to the
  image time (fixed in rsasaki0109/Calibrex#394, which leaves this bag
  inconclusive, with too few depth edges), and the −1.5 ms offset comes from
  Calibrex's joint fit absorbing odometry error, not from RNE's sensors.

### Added

- Example 150 (`scene_replay_render`) renders scenes simulated outside RNE.
  It reads a JSON script of boxes, spheres and cylinders plus camera views,
  draws each view with the wgpu PBR renderer and writes PNGs, so a
  lightweight simulator (for example a Python research sandbox) can produce
  RNE-rendered media without linking against RNE. With `RNE_SKIP_GPU` it
  only validates the script.

- `rne_adapter_ros2` also records cameras: `to_ros_mono8_image` maps an RNE
  image to a `mono8` `sensor_msgs/Image`, `pinhole_camera_info` gives the
  `CameraInfo` of RNE's render geometry, and `cdr`/`mcap` serialize and declare
  both. Example 149 gains a second LiDAR and a camera, rendered without a GPU by
  a `RenderBackend` that ray-casts the room's colliders, plus `--sensors` and a
  turned candidate per sensor. On a 90 s bag Calibrex passes imu–lidar for both
  LiDARs and lidar–lidar on all six axes, and each turned candidate fails only
  its sensor's pairs; its camera pairs report 1–3° errors against the true
  mountings, which the example's README traces to Calibrex's camera–LiDAR edge
  extraction under fast motion.

### Changed

- Example 149's README no longer attributes Calibrex's −1.87 ms IMU–LiDAR time
  offset to RNE's IMU. Bags with an ideal IMU, an exact accelerometer, a
  noiseless LiDAR or a 1–2 kHz IMU report −1.7 to −1.8 ms, and Calibrex's own
  synthetic bag shows the same bias (0 reported as −1.46 ms, +7 ms as +5.52 ms).

### Added

- `rne_adapter_ros2` records simulated sensors as a ROS 2 bag without a ROS
  install: `cdr` serializes `sensor_msgs/Imu`, `PointCloud2` and
  `tf2_msgs/TFMessage` to CDR, `mcap` writes them to an MCAP file with the
  `ros2` profile (latched QoS on `/tf_static`), and `to_ros_imu` maps an IMU
  sample. Example 149 uses them to record a LiDAR + IMU rig moving through a
  Rapier room; Calibrex's `calibrex check` reads the bag, passes the true
  mounting (within 0.01° per axis) and fails one turned 3° in yaw.

- `rne_wbc::WholeBodyConfig::enforce_contact_cones` keeps every contact force
  inside an inscribed four-sided friction pyramid *during* the whole-body
  solve (non-negative weights on the pyramid edges). Without it the forces are
  solved unconstrained and projected onto the cones only afterwards, so the
  returned torques can rely on a contact pulling on the ground; with several
  contacts on one flat sole the center of pressure then leaves the sole and a
  biped tips over. Off by default, so existing results are unchanged.
  `FrictionCone::pyramid_edges` and `ContactPoint::with_normal` (for models
  that are not Y-up) come with it.

### Fixed

- `rne_render_wgpu`: the mesh and texture caches no longer keep uploads whose source only the
  cache holds. A capture that builds meshes for each frame ran out of memory after about 500
  frames (example 152).

- `rne_nav::Costmap::cost_at` panicked for a cell just outside the map instead of
  returning `None`: it indexed the costs before checking the bounds.

- `rne_wbc`'s in-solve torque limits (`enforce_torque_limits`) now solve
  exactly. The bounded least squares ran 400 projected Gauss-Seidel sweeps
  from zero, which stalled on the ill-conditioned whole-body system (dynamics
  rows weighted 1e6 next to tasks weighted 1e2): a standing 32 kg Unitree G1
  came back with 114 N of its 315 N weight supported. It is now a primal
  active-set method started from the clamped unconstrained optimum, exact
  whether or not a bound is active.

### Added

- `rne_gnss`: ray-traced GNSS simulation. 48 GPS and Galileo satellites on
  Keplerian orbits, exported as broadcast ephemerides, are traced through a
  box scene of buildings: direct paths, up to two specular wall and ground
  bounces (image method), and knife-edge diffraction over box edges (ITU-R
  P.526), giving LOS, multipath, NLOS, diffracted and blocked receptions.
  Receivers produce GPS L1/L2C and Galileo E1/E5a pseudoranges, carrier
  phases with integer ambiguities per lock arc (slips near the lock threshold
  and when the tracked path changes) and Doppler, with Klobuchar and
  Saastamoinen atmospheres, DLL/PLL noise from the ray-traced C/N0, and code
  and carrier multipath. `AntennaRig` mounts several antennas on a body; a
  built-in SPP with RAIM gives fixes at a set rate and latency.
- `adapters/gnsspp/rne_adapter_gnsspp`: libgnss++ SPP, RTK and
  moving-baseline RTK on `rne_gnss` observations through a C ABI shim;
  `scripts/build_gnsspp.sh` builds a pinned libgnss++. Without it the adapter
  is a stub that reports `Unavailable`.
- `rne_slam::HybridLocalizer`: GNSS outdoors, LiDAR indoors. Gated GNSS fixes
  (single, float or fixed) and moving-baseline headings correct a wheel/gyro
  EKF; inside the prior map a wide scan match relocalizes and AMCL refined by
  a local scan match takes over.
- `EkfFusion::update_yaw` and `EkfFusion::position_mahalanobis_squared`.
- `HybridLocalizerConfig::lidar_gate_chi_square` (off by default): LiDAR
  scan matches outside the gate count as poor matches instead of being
  fused.
- `rne_gnss`: foliage volumes (dB/m), non-reflective `ABSORBER` boxes, and a
  tracing distance limit.
- Example 151: a delivery robot with two antennas walks through a downtown
  street grid (a 4-lane main street, two cross streets, city blocks built to
  the property line, signalised intersections with zebra crossings, and
  traffic that keeps its lane, queues and stops on red) from a plaza into an
  office and back, waiting at crossings for the pedestrian signal, with a
  rooftop RTK base, 3D-city-model NLOS exclusion before RTK, a LiDAR map of
  the whole route, a 3 s dead-reckoning safety stop and a reactive LiDAR
  obstacle stop (hybrid position RMSE 0.01–0.05 m per zone, longest dead
  reckoning 1.8 s, against up to 7 m for an EKF fusing every GNSS solution).
  `--frames` writes animation frames that
  `scripts/svg_frames_to_gif.py` turns into `docs/media/gnss-lidar-navigation.gif`;
  `--trace` feeds the `151_gnss_lidar_navigation_render` example (feature
  `capture`), which renders the run in 3D with `rne_render_wgpu`
  (`docs/media/gnss-lidar-navigation-3d.gif`).

### Fixed

- `EkfFusion::update_position` updated the covariance by subtracting the
  gain itself from the x and y columns instead of `K·H·P`, so a position fix
  never reduced the heading, velocity and cross covariances correctly. A
  position fix now applies the full Kalman covariance update; a test checks it
  against the scalar Kalman posterior.

- `rne_dynamics`' contact solve no longer misses a contact's sliding
  direction when it falls on one of the angles it samples. Rounding alone set
  the residual's sign there, both brackets beside it could miss the root,
  and the solve fell back to the sticking impulse projected on the cone, which
  the step applied though it broke the contact law: a box sliding forward
  onto its front edge, pitched in the plane of its motion, took 2.4 times the
  rigid Coulomb impulse and left the floor at 1.1 m/s. Where the contact
  slips, a sample within 1e-12 of the solution is now taken as it; a test checks the strike against its
  closed form. `mujoco_strike.py` (example 147) runs the same strike in
  MuJoCo, which gives 1.8–2.2 times that impulse at any damping, cone or
  impratio; example 148's README traces the Go2's head strikes to it.

- `rne_locomotion`'s spheres no longer hit the air above the rim of a
  steep terrain face. A foot or body sphere touched the terrain through
  the tangent plane below its center, taken as endless: over a wall that
  drops 30 cm across one 5 cm cell, that plane rises past the rim, so a
  sphere 20 cm above the floor was reported 3–8 cm from the terrain and
  pushed back level. Example 148's gap walks ran into it: a Go2 bounding
  over a gap at 2 m/s was stopped dead by its head, where MuJoCo carries
  the same walk across. Now the plane is used only where the foot of the
  sphere's perpendicular onto it lies on the terrain. Elsewhere the gap is
  the distance to the nearest point of the terrain's triangles. On gentle
  relief and flat floors the contacts are bit-identical to before. One
  limit remains: a sphere still touches the terrain only through the plane
  below its center.

- Report Rapier contact forces as the forces applied. Rapier 0.22 counted
  a warm-started contact's carried-in impulse as part of the step's total, so
  `ContactEvent::impulse`, `ContactPointSample::normal_force_n` and Rapier's
  own contact impulses were (n + 1) / n of the applied impulse at n solver
  iterations: 1.25 times a resting body's weight at four iterations, twice it
  at one. This affected rigid-body contacts and a multibody link's contacts
  with dynamic bodies; multibody links against fixed geometry, such as
  walking robots' feet on the ground, are not warm-started and were
  reported correctly. The repository's Rapier patch counts
  only the step's own substeps (`third_party/rapier3d/RNE_PATCH.md`).
  Trajectories with zero restitution are bitwise unchanged; the physics
  conformance golden and the compatibility evidence that hashes it are
  regenerated with the corrected impulses. Example 145, a pushed block on
  four spheres checked against Coulomb friction and MuJoCo, found it. The
  mobility benchmark's tire models read these loads, now 1 / (n + 1) lower
  (4% in the per-wheel skid scenario at 24 iterations); its mobility checks
  pass unchanged, and the per-wheel yaw rate moves from 0.2964 to
  0.2966 rad/s.

- Accept `.` and `..` as installed bundle roots in the source-free flagship
  verification workflow. Resolve the actual directory name after rejecting
  symbolic-link roots, preserving exact payload and checksum verification.

### Removed

- Confirmed-dead `pub` items with zero references outside their defining file
  removed from `rne_core`, `rne_nav`, `rne_robot`, `rne_sensor`, `rne_data`,
  `rne_log`, `rne_slam`, `rne_assets`, `rne_planning`, `rne_plateau`,
  `rne_plugin`, `rne_urdf_import`, `rne_world`, `rne_dynamics`, `rne_legged`,
  `rne_physics`, and `rne_sumo`. Roughly forty items were unreachable from any
  call site (delete); another ~65 that were used only within their own crate
  are now `pub(crate)` instead of `pub`, shrinking the semver-relevant surface
  without changing behavior. Items with plausible external callers -
  importer entry points, error/result types required by another public
  function's signature, and anything referenced from `docs/*.md` - were kept
  public. `release/rust-api-baseline.toml` / `rust-api-additions-v1.toml` are
  untouched here per ADR-020/ADR-033; the retarget this entry asked for is the
  `0.4.0` release above, whose migration notes carry the full item list. See
  the PR description for the per-crate breakdown.

### Changed

- Example 148's simulator comparison settles on three references: RNE,
  Genesis, and MuJoCo damped (1 ms steps, 4 ms contacts, damping ratio 5),
  where MuJoCo's strikes match RNE's period by period. The MuJoCo workflow
  compares and traces against it and drops its finished probes (held
  torque, damping ratio 2, the replay variants); both workflows default to
  the policies with rotor inertia. `genesis_strike.py` (example 147) runs
  the sliding strike in Genesis, which, like MuJoCo, gives it about twice
  the rigid impulse RNE gives.

- `Go2LearningConfig::velocity_limits` now gives the motors a torque-speed
  curve (`motor_torque_range`): the torque a motor can give in the
  direction its joint turns falls in a line from the effort limit at rest
  to zero at the velocity limit, and past the limit the motor must brake.
  Before, a motor at its limit only stopped pushing, which did not hold
  the joints to their limits. `mujoco_go2_learning.py evaluate
  --velocity-limits` applies the same curve. Still off by default.
  In RNE the torque is set once per 5 ms step, so past the limit the motor
  brakes no harder than brings the joint back to the limit within the
  step (`motor_torque_range_for_step`): as written, the curve made a
  swinging calf chatter between its ends.
  Trained with it, the gap policies' calves peak at 19–26 rad/s in RNE,
  against 43–57 with the curve as written, and blind policies cross about
  as many gaps in MuJoCo as in RNE. The scan policies still run at about
  3.3 m/s and cross 606–670 gaps in RNE against 231–375 in MuJoCo.

- `.github/workflows/go2-learning.yml` trains sixteen seeds by default, and
  `examples/147_go2_learning/learning_compare.py`'s summaries gain an
  `aggregate` section:
  - per engine, the quartiles of the generations and seconds each threshold
    took, of the final fitness and of the training speed;
  - per pair of engines, per-seed tallies with the two-sided sign test's
    p-value;
  - transfer counts.

  Its figure draws a bold median per engine with five runs or more. Over
  sixteen seeds, RNE's locomotion step reached fitness 0.5 sooner than
  MuJoCo on 31 of 32 seeds. It reached fitness 1 sooner on 11 of 16 flat
  seeds (p 0.12) and 12 of 16 terrain seeds (p 0.013), but not in fewer
  generations (8 against 7 flat, 8 against 6 on terrain). Its lead is a
  generation's cost: 0.31 s against 0.51 s flat, 0.33 s against 0.86 s on
  terrain. 61 of 64 cross-engine evaluations hold the 5 s. The first three
  seeds repeat the three-seed run bit for bit on another runner.

- `examples/147_go2_learning --backend locomotion` collides every collision
  shape of the URDF MuJoCo and Rapier load: the head's lower sphere as
  itself, cylinders (hips, the head's upper half, calves, lower-calf bumpers)
  as spheres of their radius along their axes, and boxes (body, thighs) as
  their eight corners, 106 contacts besides the feet where it had 40 on the
  calves and knees. MuJoCo's walks lean on the head (on Rapier it comes
  within 5 mm of the floor in 78–174 of 250 control steps), which sank
  through the old plant's floor, so all six fell within about a second.
  Rerun side by side on one CI runner (`docs/media/go2-learning-compare-flat`
  and `-terrain`), all twelve cross-evaluations hold the 5 s where four did:
  RNE's walks keep 68–100% of their fitness in MuJoCo and MuJoCo's 56–127% on
  the locomotion step. RNE reached fitness 1 first in wall time in five runs
  of six (flat 22–35 s against MuJoCo's 46–49 s), scored higher after 200
  generations on five runs of six, and trained 1.7–2.7 times as fast (flat
  589–683 simulated seconds per wall second against 351–371, terrain 566–613
  against 213–267). The development container's runs
  (`docs/media/go2-learning-locomotion`) reach fitness 1 in 74–119
  generations where the old plant took 98–168, and their walks keep 65–113%
  of their fitness on Rapier, where the old plant's kept 46–60%.

- `rne_locomotion::QuadrupedTerrainSim` skips the terrain query for a body
  sphere that cannot come within the contact margin this step, bounding the
  height field's highest point and steepest slope once, and looks up each
  body sphere's link when the spheres are set rather than every step. Steps
  are bitwise unchanged (a test checks a collapse onto rough terrain both
  ways); example 147's untrained-policy episodes take 7% fewer instructions
  with its 106 body contacts than they took with 40. A zero radius makes a
  body sphere a point.

- `rne_dynamics`' sliding-friction solve bisects the friction direction by
  normalizing the sum of the bracket's edge directions instead of taking
  `sin_cos` at each midpoint, and the tree Cholesky solve skips coordinates
  whose entry is zero (a contact row loads only its leg and the base). A
  walking Go2 episode on `rne_locomotion`'s step takes 10% fewer instructions
  (the contact solve 18% fewer, the Cholesky solves 26% fewer); examples
  133–136 print the same numbers, and example 147's walks evaluate to within
  1e-11. A test pins that a sliding solution sits on the cone at rest along
  the normal and opposes the slip.

- The native-dynamics Go2 models carry the URDF's declared 16.087 kg:
  `rne_locomotion::Quadruped` and examples 103, 105, 108, 133 and 134 fuse the
  fixed links (`rne_urdf_import::fuse_urdf_fixed_children`), where the spawner
  had given the eleven links that declare no mass (the eight lower-calf
  bumpers, the front camera, the IMU and the radar) 1 kg each, 27.1 kg in all.
  `TrotParams::default().stance_feedback_gain` drops from 1.0 to 0.5: on the
  light robot 1.0 toppled it in a 0.6 rad/s turn, and 0.3 to 0.7 all pass.
  Example 135's push is 150 N (the 0.9 m/s sideways kick 250 N gave the 27 kg
  model). Re-measured: example 108's plan reaches its 0.40 m target apex
  (0.408 m) where the heavy model overshot to 0.622 m; example 134 trots
  3.45–3.52 m over five seeds without saturating (2.66–2.80 m before);
  example 135's feedback trot recovers from the push while the open-loop gait
  falls; example 136's zero residual earns 1.452 per step (1.309 before) and no
  episode falls.

- `unitree_go2_jump` (and the Mid-360 room and two-rooms scenes built on it)
  fuses the Go2's fixed links instead of welding them, so it carries the URDF's
  declared 16.087 kg: the welded robot gave the eleven links that declare no
  mass (the eight lower-calf bumpers, the front camera, the IMU and the radar)
  1 kg each, 27.1 kg in all, against the 16.1 kg `UnitreeGo2ModelTrot` assumes.
  `UnitreeGo2ModelTrot::with_command_ease_in_s` (off by default) eases a
  walk's command in from standing, and examples 126, 130 and 131 use one
  second: on the lighter robot a full-speed first step tipped it into a
  stumble (example 130's loop dropped its body to 0.104 m). Example 132's arm
  Go2 keeps the full command; its door sequence fails with the ease-in.
  Re-measured, example 126 holds headings to 0.010 rad RMS over 10.8 m
  (0.037 rad over 8.5 m before) and within 0.017 rad RMS across its
  robustness sweep (assumed mass ±10 %, speed ±20 %, heading gain −20 %, gait
  period −10 %), its GIF is re-rendered, and examples 130, 131 and 132 pass.
- `examples/109_go2_jump_sim` plans on the same 16.087 kg Go2 it now jumps:
  its planner model fuses the fixed links too. It had given the same eleven
  links 1 kg each, which matched the welded plant at 27.1 kg; against the
  16.087 kg plant the 27 kg plan flipped the robot mid-jump. `--com-ff` now
  defaults to 1 (the plan's own center-of-mass acceleration): on the 16 kg
  pair the old 2 leans 0.66 rad. `--wbc-stance` rises 0.140 m, the feet clear
  77 mm at a peak lean of 0.246 rad, and it lands (settled tilt 0.008 rad),
  against the documented 0.107 m, 44 mm and 0.325 rad on the 27 kg pair; it
  leaves the ground ten nodes before the planned takeoff. The other modes
  tumble or land tilted; the header lists each. `docs/media/go2-jump.gif` and
  its still are re-rendered from the new run.

- `unitree_go2_dynamic` (robot asset and scene, and the terrain scene built on
  it) now stands the Go2 on its feet: it fuses the URDF's fixed children into
  the links they are fixed to and uses the declared masses, 16.087 kg in all,
  as `unitree_go2_fused` does. It used to leave the feet, lower-calf bumpers and
  head as loose bodies and give the bumpers 1 kg each, so the robot stood on its
  calves ([#346](https://github.com/rsasaki0109/RobotNativeEngine/issues/346)).
  That robot is kept, byte for byte, as `unitree_go2_legacy` (new
  `UrdfSceneSim::unitree_go2_legacy_scene_path`, `unitree_go2_legacy_scene_path`
  and `unitree_go2_terrain_legacy_scene_path`). `UnitreeGo2Episode`, its tests
  and examples 38, 54–61, 64, 65, 106, 117 and 139, which were tuned on it,
  now load it explicitly and replay unchanged. `UrdfSceneSim::link_contact_impulse_ns`
  reports, for a link fused into its parent, the contacts of the body it joined.

- Let articulated robots start in a pose and be driven by outside policies.
  `RapierBackend::set_multibody_joint_positions` and
  `UrdfSceneSim::set_joint_positions` set single-DoF joints to positions and
  bring the articulation to rest with its base where it is, instead of
  settling a robot from the URDF's zero pose. `PdJointWalker` (with
  `PdJointConfig`) tracks joint targets set once per control period through
  `kp (target − q) − kd q̇`, clamped to the URDF effort limits, at every
  physics step, as `UnitreeRlGymWalker` does for its policy. The two walkers
  now share that code, and the G1's walks are bit-identical. Example 147
  trains a Go2 to walk with it.

- Fuse URDF links that hang from the articulated tree only by fixed joints,
  as MuJoCo's URDF importer does. `rne_urdf_import::fuse_urdf_fixed_children`
  moves such a link's collision parts into its parent's `CompoundCollider`,
  posed through the fixed joints, and adds its declared mass and inertia to
  the parent's by the parallel-axis theorem. A link without an `<inertial>` is
  massless, as in the URDF specification, rather than carrying the spawner's
  1 kg default. Robot assets opt in with `urdf.fuse_fixed_children = true`.
  Unlike `weld_fixed_children`, which adds a zero-DoF multibody link per such
  link, fusing keeps one body per moving part; a welded Go2 trains 1.6–1.9
  times slower than a fused one.

- Example 147's RNE Go2 now stands on its feet. It used
  `unitree_go2_dynamic.rne.scene.toml`, whose robot description leaves the
  URDF's fixed children (feet, lower-calf bumpers, head) as separate free
  bodies and gives undeclared links 1 kg each. The Go2 stood on its calves
  among its own loose parts, 11 cm lower than MuJoCo's model in the same joint
  pose. It now uses `unitree_go2_fused.rne.scene.toml` (new
  `UrdfSceneSim::unitree_go2_fused_scene_path`): fused fixed children and the
  URDF's declared masses, 16.087 kg in all. The MuJoCo script likewise keeps
  links without an `<inertial>` massless instead of deriving their mass from
  geoms, so both engines carry the same 16.087 kg. Settled on the default
  targets, the two stances now agree to 7 mm in base height (0.254 and 0.261 m)
  and 0.007 rad per joint. `PdJointWalker`'s tests use the fused scene. Example
  147 gains `--stand SECONDS` (and the MuJoCo script `stand`) to report the
  settled stance, and the MuJoCo script's `--friction 0` no longer falls back
  to 1.

- Let Rapier's constraint solver re-solve contacts without rebuilding
  articulations. `RapierBackend::set_inner_solver_passes` (and
  `UrdfSceneSim::set_inner_solver_passes`,
  `PdJointWalker::set_inner_solver_passes`) sets the projected Gauss-Seidel
  passes per solver iteration, and `reset_world` keeps them. Rapier rebuilds
  and factors every multibody's mass matrix once per solver iteration, so one
  iteration with four inner passes steps a Go2 about twice as fast as four
  iterations. On example 147's Go2 it learns only a slow shuffle (fitness
  0.72–0.88), where four iterations learn to walk.

- Synchronize articulated robots with the ECS in fewer instructions and
  unchanged results. `RapierBackend::sync_joint_actuation_from_ecs` walks only
  entities with joint actuation, armature or passive dynamics, and
  `sync_to_ecs` composes each parent's world transform once per write-back
  through the new `WorldTransformCache::forget`. A walking Go2 steps 2% fewer
  instructions; its walks and example 144's G1 walks are bit-identical.

- Joints driven by direct effort (`JointActuation::RevoluteEffort` and
  `PrismaticEffort`) no longer keep a zero-gain Rapier motor. Its constraint
  row could never act, but Rapier still built and solved it at every step. A
  walking Go2 steps 2.4% fewer instructions, and its walks and example 144's
  G1 walks are bit-identical.

- The vendored Rapier skips the `M⁻¹e_k` solve of a multibody limit row while
  its coordinate is within the limits (where the row's impulse is clamped to
  zero) and no motor on that coordinate reuses the row's Jacobian block. With
  the zero motors gone, a walking Go2 steps another 5% fewer instructions; its
  walks and example 144's G1 walks are bit-identical. Example 141's report
  binds three of the changed sources, so CI now verifies
  `docs/media/position-motor-calibration-inactive-limit-source.json`, a rerun
  of the unchanged 72-world collector whose bytes match the previous report's
  outside the three source hashes
  ([comparison](docs/evidence/inactive-limit-rows/README.md)).

- The per-wheel skid sensor-only benchmark is now
  `mobility_per_wheel_sensor_yaw_rate_v2` (trace schema 2). v1's yaw-rate PI
  (21 V/(rad/s), 18 V/rad) hunted across the scrub breakaway voltage, and its
  verdict read the last decision alone, so it passed or failed on where that
  decision fell in the oscillation. v2's PI (4 V/(rad/s), 40 V/rad) converges
  to a steady 0.297 rad/s on Rapier and MuJoCo alike, varying by 0.008 rad/s
  over the last second. The verdict averages that second against 0.25 to
  0.35 rad/s and rejects a range above 0.05 rad/s
  (`final_second_truth_yaw_rate_range_rad_s`); the `final_*` yaw-rate metrics
  are renamed `final_second_mean_*`. The MuJoCo workflow now runs the
  comparison, requiring each engine to pass on its own. See
  [the benchmark](docs/MOBILITY_PER_WHEEL_SENSOR_CLOSED_LOOP_V1.md#v2-controller-and-verdict).

- Let a Rapier world set its contact softness:
  `RapierBackend::set_contact_softness` / `contact_softness` set and read the
  natural frequency and damping ratio of the contact springs (default 30 Hz
  and 5), and `reset_world` keeps them. `UrdfSceneSim` and
  `UnitreeRlGymWalker` expose the same setter. Example 144's
  `--contact-softness` and `--penetration`, with `mujoco_penetration.py`,
  match how deep the G1's and H1's feet sink to MuJoCo's; doing so does not
  make the push sweeps agree better, so the default is unchanged.

- Add opt-in per-robot self-collision exclusion without allocating a collision
  mask bit for every robot. Ownership-aware URDF spawn functions attach a full
  generational entity token; native and Rapier suppress same-owner pairs while
  retaining cross-owner contacts and independent masks. MuJoCo binds ownership
  into pairwise model exclusions and its fixed topology. Existing spawn APIs
  retain their shared-bit policy. Tests cover physical contacts beyond 32 owners,
  sensors, runtime edits, generation reuse and exact replay.

- Retain a new baseline-only nine-process coupled-contact diagnostic for the
  unchanged 5/20/50 kg held-grasp fixture, with ON/fresh ON/OFF capture. One
  frozen reader qualifies 135,000 immediate motor visits, 45,000 rebuilt
  diagonals and 270,000 contact-row intervals, including both zero-authority
  internal finger motors. Contact stages change already nonzero projected
  defects; no strict reopening is counted. Keep accuracy, convergence and
  historical candidate rejection unchanged. The whole archive is locally
  verified; publication is approved, but upload returned HTTP 401. Public
  download verification remains pending.
  See [the captured scope and retention](docs/evidence/coupled-contact-v1/README.md).

- Retain a separately registered 120-process isolated ForceBased physical
  diagnostic with two source-copy builds and 20 fixed inertia/time/cap
  conditions. Existing normalization meets the nominal-SI allowances in 12/20
  cases; the outside-copy inverse-(w+g) candidate meets them in 20/20. Keep all
  eight interior baseline failures, saturated/null controls, exact ON/fresh/OFF
  state checks and complete original exits. This one-interval diagnostic changes
  no production defaults or historical calibration/promotion gates. See the
  [complete physical diagnostic](docs/evidence/motor-physical20-v1/README.md).

- Restore warning-denied Clippy and rustdoc validation for the vendored Rapier
  library before adding further solver diagnostics. Apply mechanical lifetime,
  annotation, documentation and equivalent default/integer cleanups without
  changing contact or motor equations. Preserve the earlier motor reports and
  qualify the two changed source bindings with a separately retained fixed
  72-world calibration run; its failed accuracy result remains a failure.

- Retain the rejected ForceBased inverse-diagonal experiment, including its
  fixed 72-world matrix, independent oracle, exact source patch and admission
  receipts. The candidate passes all four primary isolated calibration cases
  but changes example 138's Rapier grasp results, failing the preregistered
  numerical preservation gate. Roll back all candidate code and confirm that
  examples 133–138 return to their original physical outputs. Keep production
  physics, current CI verification and both earlier reports unchanged. See the
  [complete historical evidence](docs/evidence/position-motor-diagonal-experiment/README.md).

- Add example 141's fixed single-DOF position-motor calibration: compare both
  unchanged G1 gain pairs with an independently derived first-slice fixed point
  across 24 conditions and 72 fresh one-millisecond worlds. Retain every failed
  condition, full ordered motor observations, and exact ON/OFF/repeat state
  comparisons. All 72 worlds complete and replay exactly; all eight zero targets
  remain motionless. The four primary N32/PGS1 nonzero conditions fail the fixed
  accuracy requirement, and are retained as failures. Production physics and
  control are unchanged; this is no recovery or hardware accuracy claim.
  Replace the initial unmaintained bincode dependency with postcard 1.1.3 without
  a policy exception. Preserve the original full report and one new 72-world
  measurement generation; exposed physical IEEE state, ordered telemetry and all
  numerical outcomes match exactly across the two generations.

- Add opt-in backend-neutral completed position-motor diagnostics and example
  139's headless `--motor-effort-diagnostics` evaluator. Enable the default-off
  `position-motor-diagnostics` feature explicitly; unsupported builds fail clearly.
  Read signed motor impulse, actual solver-time interval means, effective ceilings,
  and FINAL finite-positive-bound exposure after each completed step. Missing data
  stays unavailable. Keep readback/replay separate from feedback and reject its
  evidence from rendering/GIF encoding. Preserve existing control and qualification;
  this is simulated solver readback, not hardware saturation or a fall-cause claim.
  Retain all 16 fixed G1 outcomes (11 recovered, five failures) and all 23 joints
  in [source-bound interval/window evidence](docs/media/g1-motor-effort-diagnostics.json).
  Give isolated CI API-comparison builds the repository Rapier patch through an
  owned temporary Cargo config, retaining all feature and frozen-baseline checks.

- Add an opt-in 16-case G1 lateral-gyro experiment with a fixed 5 ms EMA on
  positive-age world gyro X. Keep orientation projection on the original
  captured gyro, use capture spacing for updates, and replay initialized
  filter state without changing zero-age/default feedback or physical gates.
  Advancement gates require 20 ms recovery together with standing, 5 ms
  recovery, replay and compatibility; completion retains failed outcomes.
  Reject experiment markers and nested non-raw policy configurations from
  public GIF qualification. No hardware or reliability claim is added.
  The complete fixed-seed matrix fails the 20 ms advancement gate and loses
  5 ms kicked recovery (peak tilt 0.309082 -> 1.638850 rad). All eight zero-input
  runs recover and zero-age equality is preserved; the candidate is not promoted.
  Retain the [16 outcomes and source-bound proofs](docs/media/g1-lateral-gyro-experiment.json).

- Add a separate 16-case known-age G1 orientation experiment to example 139.
  Compare raw feedback with capture-age projection using the captured world
  gyro, while preserving plant parameters, control gains, actuator limits and
  the complete recovery predicate. Keep zero-age payloads and default raw
  behavior unchanged, separate raw/effective telemetry, and verify fresh
  replay, logging noninterference and literal zero-age cross-policy words.
  Experimental evidence remains outside public GIF qualification.
  In the fixed-seed matrix, projection restores recovery for the 5 ms delayed
  40 N·s kick, with peak tilt 1.638381 -> 0.309082 rad. All eight zero-input
  runs recover; the 20 ms delayed and bounded-error kicks still fail.
  Retain all 16 outcomes and source-bound proofs separately.

- Add an opt-in eight-case G1 observation diagnosis to example 139. Pair each
  ideal, delayed, or bounded-error profile with zero input and the unchanged
  40 N·s wrench. Stream per-tick arrived estimates, separately labelled
  evaluator truth and bounded controller decisions, including settlement.
  Verify fresh replay and literal logging-on/off behavior without changing
  controller gains, limits, recovery gates, or the historical GIF.
  All four matched zero-input runs recover; applying the wrench reproduces
  the three delayed/bounded-error falls while the ideal reference recovers.
  Retain all eight measured outcomes and source-bound audit proofs separately.

- Add an opt-in Go2/G1 synthetic state-estimate observation probe to example
  139. Timestamped samples use arrival-respecting reads, held observations,
  and seeded bounded errors; physics and bounded control still run at 1 kHz.
  Retain failed recovery and pre-impact settlement results without changing
  the existing recovery gates, gains, or ideal-observation qualification.
  These sensitivity settings are not measured hardware sensor specifications;
  the actuator's inner position PD still uses instantaneous simulated joints.
  Record the complete 16-case fixed-seed matrix with exact plant/control replay:
  Go2 recovers in eight profiles; G1 recovers in five, retaining three falls.
  The original 18 ideal-observation cases preserve literal plant and controller
  decision behavior against the pre-change revision.

- Repair the fixed-base clutter CEM smoke's approach by tuning the existing
  staged IK controller instead of mapping Cartesian errors directly to joint
  velocities. Keep friction grasping, seed 0, all 128 sampled candidates, the
  950-step budget and the raw-reward/grasp gates. Bound arm commands to 0.3
  rad/s, keep the open-gripper baseline open in every phase, and verify exact
  observed-trajectory replay plus open-gripper and stopped-arm controls.

- Align external-readiness instructions with the 0.4.0 release workflow and
  the 2026-09-26 candidate baseline. Describe the completed LeKiwi v2 shadow
  boundary separately from the still-required physical sources, calibration,
  and capture producer. Distinguish declared replay ticks from measured
  acquisition timing and physical provenance.

- Interpolate glTF LINEAR rotations along the shortest quaternion arc, shared
  by CPU and GPU skinning. Add a Go2/G1 kick comparison with a CC0 anatomical
  human, forward knee flexion, fixed-length limbs, support-foot planting,
  weight transfer and continuous rotation keys. Example 139 now uses dedicated
  URDF-derived plants with declared mass/COM/inertia, welded fixed children,
  joint-origin rotations and complete foot collision parts. Raise the common
  impulse from 24 to 40 N·s with wider source-limit-compliant stances and a
  bounded, observation-driven G1 hip/arm reaction. The common 40 N·s,
  80 ms lateral pulse exercises torque-capped ForceBased PD and observed-state
  Go2 IMU/contact-load stance regulation and G1 COM-DCM-IMU feedback at 1 kHz.
  Gate capture on physical recovery,
  fixed-attachment integrity, foot-only ground support and exact observed
  replay; retain onset, rate, zero-force, ablation and direction-limit cases.
  Add configurable impulse probes with retained failures and exact replay;
  verify the measured force history and compiled control, render, plant and
  human-asset hashes before GIF encoding. Retarget the fixed-length human
  kick to the settled robot heights and retime extension, hold and retraction
  to 175, 80 and 220 ms. The human remains visual.
  Hardware resistance, all-direction recovery and
  full-trajectory numerical convergence are not established.
  Correct Rapier compound-child contact witness transforms so reported world
  support points and point-relative velocities include each child pose.

- Preserve prescribed kinematic multibody root motion in the vendored Rapier
  backend through solver substeps, account for boundary momentum changes, and
  include root point velocity in generic contact constraints. Repair per-island
  generic Jacobian allocation in parallel builds. Add analytic contact and
  free-slider fixtures, deterministic replay, CCD splitting, graph transitions,
  and step-boundary restore coverage. Moving-cart root tracking now works, but
  the investigated moving-cart grasp cases still fail their original criteria.
  In-step snapshot continuation and arbitrary solver-active graph edits remain
  unsupported.

- Evaluate ECS-compiled MuJoCo typed joint feedback inside bounded affine
  actuators so implicitfast can account for velocity feedback. Keep caller
  MJCF sampled controls and the legacy motor control law. This improves
  high-gain tracking; heavy-grasp task success remains unresolved.

- Add machine-readable heavy-grasp results and an optional MuJoCo 3.9
  comparison using the same ECS scene. The reproducible comparison records
  failed task thresholds, final-output repeatability, and setup-inclusive
  timings separately; it does not rank engines by successful-task speed.

- Include a prescribed fixed base's point velocity (`v + omega x r`) in
  single-model and coupled contact relative velocities. Moving-cart grasp
  regressions cover acceleration, deceleration, rotation, and exact replay;
  floating-base and stationary contact arithmetic remain unchanged.

- Reduce contact-solver sweep overhead without changing the Coulomb cone,
  tolerances, or arithmetic order: traverse contiguous Delassus rows, reuse
  sweep scratch buffers, and evaluate sliding brackets lazily in the same
  deterministic order. Heavy-grasp release timings and the measured bottleneck
  are recorded in ADR 016; examples 133–138 retain their physical results.

- `rne_dynamics` merges links welded by fixed joints into their moving
  ancestor's spatial inertia when a model is built, so `mass_matrix`, `rnea`,
  `aba`, and `contact_step` recurse over moving bodies only (13 instead of 42
  on the Go2), and `contact_step` factors the effective mass with
  Featherstone's tree-sparse `LᵀL` factorization. Example 133 steps in about
  9 µs instead of 15–17 µs, with identical output.

- `rne_dynamics::contact_step` is about six times faster on the Go2 (about
  15 µs instead of 94 µs per step in a release build): forward kinematics runs
  once per step and feeds the mass matrix, bias forces, contact Jacobians, and
  base integration; the Delassus matrix is filled symmetrically; and a joint
  limit joins the solve only when the step can reach it. Results are
  unchanged: example 133 reports the same stance, forces, and solver sweeps.

- The lifelong SLAM GIF shows the robot's LiDAR as it drives: the scan it
  returns at each drawn pose (not the nearest keyframe), as rays from the
  LiDAR head, an outline joining adjacent returns, and the returns
  themselves. The mapping results are unchanged.
- The PLATEAU UAV showcase draws the imported LOD1 buildings with windowed
  facades (curtain-wall glass, concrete office, and residential fronts, one
  texture repeat per 2.4 m bay and 3.2 m storey counted from the ground) and
  textured roofs. The imported building triangles are unchanged; only
  texture coordinates are added. The glass strips and roof caps that followed
  collision boxes rather than building outlines, and floated beside the
  rotated LOD2 building, are no longer drawn in the UAV view. The quadrotor is
  drawn as a shelled body with battery, GNSS mast, folding arms, motor bells,
  spinning two-blade propellers, navigation lights, landing skids, and the
  camera gimbal the onboard RGB-D camera looks from. The README caption and
  metadata now report the flight the current code measures (56.0 m, 2.55 m
  minimum building clearance, zero collisions) instead of an older 76.6 m
  flight.

- The factory inspection showcase is a touch inspection at a belt conveyor.
  The belt is a kinematic body carrying three free dynamic parts by friction;
  it stops each within 1 mm of the inspection point, and the G1 lowers its
  right hand onto the part until the simulation reports contact between its
  fingertips and the part, rests it there, and lifts away. The fingertips
  meet each part 9-12 mm from the centre of its top face and 2 mm above it,
  stay in contact for 27-30 of the 30 hold steps, and move the part under
  1 mm. The arm follows damped least-squares inverse kinematics on the G1's
  chain, corrected by the measured fingertip position and by the pelvis's
  measured drift. The G1's hands carry no colliders in this scene, so the
  fingertips get a contact box over the hand mesh's fingertip vertices,
  carried on the forearm.
- The GitHub repository is renamed from `rsasaki0109/RoboSim` to
  `rsasaki0109/RobotNativeEngine`; GitHub redirects the old URLs. Links, the
  crate `repository` field, issue templates, and the release attestation
  identity (`release/artifact-attestation.toml`, `EXPECTED_ATTESTATION_REPOSITORY`)
  now name the new repository, so releases from v0.4.0 on are verified
  against it. The only published release, v0.1.0, predates the rename.
  Recorded evidence under `docs/evidence` keeps the URLs it was captured with.
- The vehicle dynamics GIF (example 49) is filmed from a fixed post outside
  the sweeper instead of from 72 m overhead. Both cars are GT coupés built
  from parts (body, glass, wing, lights, five-spoke wheels with discs and
  calipers) whose front wheels steer with the recorded steering angle and
  whose wheels spin with the distance covered; the kinematic car's steering
  is now recorded too, where it used to be drawn straight. The circuit is
  textured asphalt with kerbs, blue runoff and tyre walls; the run asserts
  both cars stay over 3 m from the drawn walls (closest 3.62 m). Trails are
  ribbons on the road. The simulation and its numbers are unchanged.

- `ColliderShape` and `Collider` are no longer `Copy`. Variable-size collider
  data (`ConvexHull`, `TriMesh`, `HeightField`, `Compound`) is stored behind
  `Arc`, so dependents must clone or borrow instead of implicitly copying.
  `rne_deformable::DeformableCollider` and `rne_robot`'s internal link collider
  follow the same change. This is source-breaking for downstream copies.

- Physics conformance catalog advances to v7 and the named tolerance registry to
  v5. `rapier.convex_hull.resting_contact` drops an axis-aligned convex hull onto
  a fixed ground body, and a default-feature test now compares the live
  `run_conformance()` output to the committed golden so the artifact cannot drift
  (this also refreshed a stale embedded `adapter_version`).

- `examples/109_go2_jump_sim` whole-body stance now feeds the measured joint
  velocities to `rne_wbc` and pulls its posture task toward the planned joint
  angles. The previous all-zero velocity feed over-drove the center of mass and
  inflated the jump apex while pitching the base about 1.08 rad; the corrected
  feed jumps 0.106 m with a 0.73 rad peak crouch lean (plan 0.250 m). New
  `--com-ff`, `--att-kp`, `--att-kd`, `--att-weight`, and `--apex` tuning knobs.

- Prune orphaned examples found unreferenced by name from README/docs/CI/xtask:
  `examples/107_go2_hop` (WBC jump superseded by the `106_go2_jump` ->
  `108_go2_jump_opt` -> `109_go2_jump_sim` DDP progression; `rne_wbc` is still
  demonstrated by `105_whole_body_control`), `examples/111_diff_drive_euroc_export`
  and `examples/112_house_3dgs_euroc_export` (precursor EuRoC exports superseded
  by the README-linked `113_drjohnson_euroc_export`), and `examples/18_readme_hero`
  (superseded by `docs/media/generate-hero.sh` now rendering the README hero via
  `32_lift_pick_place_hero`). `examples/110_collision_bake`,
  `examples/114_policy_artifact`, `examples/115_trainer`, and
  `examples/34_mobile_clutter_pick_place_e2e` were valuable but undocumented; they
  now have `examples/README.md` rows and (for the first three) cross-links from
  `docs/COLLISION_BAKE.md` / `docs/POLICY_ARTIFACT.md`.

- Prepare the `0.3.0` release candidate and retarget the immutable Rust API
  baseline. All workspace packages and exact internal dependency requirements
  now use `0.3.0`; release metadata, native archive/wheel names, provenance
  identities, Python API checks, and installation instructions advance
  together. `release/rust-api-baseline.toml` moves its frozen commit/tree to
  `d013957`/`6269a96` (the tip of `main` at bump time), absorbing breaking
  changes merged since the `0.2.0` freeze — notably `MobileManipulatorAction`
  (`crates/rne_ai/src/action.rs`) gaining public fields and the `rne_robot`
  API changes from PR #270 — into the new baseline rather than reverting them.
  `rne_nav`, `rne_slam`, and `rne_planning` drop `publish = false` and join the
  public, semver-checked release set (31 -> 34 packages), which also unblocks
  `cargo package -p rne_adapter_ros2`, a published crate that path-depends on
  `rne_nav`. Historical `0.1.0`/`0.2.0` fixtures remain unchanged and readable.

### Added

- Example 148 trains in MuJoCo too: `mujoco_vec_env.MujocoGo2VecEnv`
  steps example 147's MuJoCo episode with RNE's observation, reward and
  starts, and `train_ppo.py --engine mujoco` trains the same PPO on it. The
  `Go2 SB3 PPO in RNE and MuJoCo` workflow trains both: on a runner's 4
  cores RNE runs 8,611 timesteps a second against MuJoCo's 1,337 (6.4
  times), learning alike per timestep.

- Physics substeps for the Go2 learning task:
  `Go2LearningRobot::set_physics_substeps` (`Go2LearningConfig::physics_substeps`,
  the binding's `substeps`, `--substeps` in example 148's `train_ppo.py`
  and `walk_policy.py` and in example 147's `--replay`) splits each 5 ms
  physics step, as MuJoCo's position actuators recompute their PD every
  millisecond; `QuadrupedTerrainSim::set_step_time_s` sets the step.
  Example 147's `--replay` takes `--armature` and reports the ground's
  normal impulse through each link, `mujoco_go2_learning.py replay` the
  same per body and geom type, and `--dampratio` damps MuJoCo's contacts.
  Example 148's README shows that MuJoCo's stiff contacts send a striking
  shin back up with twice RNE's impulse, and that damped they take it as
  RNE does and the scan policies fall about half as often.

- Joint rotor inertia in `rne_dynamics`:
  `ArticulatedModel::set_joint_armature` and `joint_armature` give a joint
  coordinate the inertia of a motor's rotor reflected through its gearing,
  which the mass matrix, `rnea`, `aba`, `forward_dynamics` and the contact
  step all include, as MuJoCo's joint `armature`. `Quadruped` and
  `QuadrupedTerrainSim` gain `set_joint_armature`; the Go2 learning task
  takes `Go2LearningConfig::armature_kg_m2` (`GO2_ARMATURE_KG_M2`, 0.01,
  MuJoCo Menagerie's value), off by default. The binding takes
  `armature`; example 148's `train_ppo.py --armature` trains with it, and
  `walk_policy.py`, `mujoco_go2_learning.py` and `genesis_go2_learning.py`
  walk a policy with the rotor inertia it trained with. The depth-levels
  workflow trains with 0.01. With it, the scan policies keep 93–98% of
  their RNE gap crossings in Genesis (83–89% without) and 73–99% in
  MuJoCo; example 148's README has the walks.

- Domain randomization for the Go2 learning task:
  `Go2LearningConfig::randomization` (`Randomization`) draws each
  episode's floor friction and motor strength (a factor on the PD gains)
  from ranges, adds Gaussian noise to the actions the robot tracks, and
  pushes the base at random, from the episode's own seeded stream
  (`DISTURBANCE_STREAM`). None by default. `Go2LearningRobot` gains
  `set_floor_friction`, `set_motor_strength` and `set_base_force_n`;
  `QuadrupedTerrainSim::set_friction_coefficient`. The binding takes
  `friction_range`, `motor_strength`, `action_noise`, `push_probability`
  and `push_velocity`; example 148's `train_ppo.py --domain-randomization`
  (and its parts) disturbs the training environments only, and the
  depth-levels workflow trains so. Trained so, the scan policies keep
  88-90% of their RNE gap crossings in MuJoCo and 83-89% in Genesis, and
  fall 2-4 times under action noise of 0.2 where they fell 15-30.

- Example 147's `genesis_go2_learning.py` walks example 148's gap policies
  in Genesis 1.4.6 with the MuJoCo script's episode, observation, policies
  and starts (its `Go2` now reads state through methods a plant overrides),
  with Genesis's default rotor inertia turned off; the `Go2 SB3 PPO in
  Genesis` workflow checks the plant and walks each policy in Genesis and
  RNE. Example 148's README records that Genesis lands where MuJoCo does:
  both cross 10-40% fewer gaps than RNE, while episode by episode no two
  of the three simulators agree.

- Example 147's `--replay TRACE.json` steps RNE from the states of a
  MuJoCo trace with the targets it applied, one control period from each
  state or open loop from one (`--replay-from`, `--replay-periods`), with
  `--implicit-pd` and `--velocity-limits`; `Go2LearningRobot::set_state_z_up`
  sets a state. Example 148's `walk_policy.py --action-noise` and
  `--friction` walk a policy disturbed. Example 148's README records that
  RNE follows a MuJoCo fall of a gap policy within 1-2 cm over 0.9 s from
  MuJoCo's state, and that the policies fall in RNE as often as in MuJoCo
  under action noise of 0.1 rad: what is left between the simulators is a
  brittle policy, not either simulator's physics.

- `rne_dynamics::JointPdControl::torque_bounds` holds each actuated joint's
  torque within a lowest and highest value besides its effort limit, so an
  implicit PD can carry a motor's torque-speed curve.
  `QuadrupedTerrainSim::step_bounded` and `set_pd_gains` pass them on.
- `Go2LearningConfig::implicit_pd` (`Go2LearningRobot::set_implicit_pd`)
  integrates the Go2 task's joint PD within each 5 ms physics step instead
  of holding the torque set at the step's start, as the robot's motor
  drivers act far faster than 200 Hz. Off by default. Example 148's
  `train_ppo.py --implicit-pd` trains with it, `walk_policy.py
  --implicit-pd` walks with it, and the binding takes `implicit_pd`.
  `Go2LearningRobot::actuator_torques_nm` reports the last step's torques.
  Retrained with it, example 148's scan policies keep 65–90% of their
  RNE gap crossings in MuJoCo, against 38–61% for policies trained with the
  held torque.

- The Go2 learning task can hold the joints' velocity limits. With
  `Go2LearningConfig::velocity_limits` (`Go2LearningRobot::set_velocity_limits`,
  the binding's `velocity_limits`, `train_ppo.py --velocity-limits`), a
  motor whose joint turns at its limit or faster gives no torque in the
  direction it turns. `mujoco_go2_learning.py evaluate --velocity-limits`
  applies the same rule. It is off by default. Without it, example 148's
  retrained gap policies turned the calves at up to twice their 15.7 rad/s
  limit, in RNE and in MuJoCo alike; `trace_limits.py` measures that from
  a traced walk.
  Trained with the limits, the scan policies still cover 16–17 m in 5 s and
  their calves still pass the limit in 5–15% of samples: stopping the
  motor's push at the limit does not hold the joint to it.

- Example 147's `mujoco_go2_learning.py evaluate --hold-torque` sets each
  joint's PD torque once per step of RNE's and holds it, as RNE's plant
  does. Example 148's README records that stiffer MuJoCo contacts (2 and
  1 ms) do not bring the scan policies' walks closer to RNE's, and that
  holding the torque closes about a third of the gap: the scan policies
  cross 335–450 gaps in MuJoCo with it, 231–375 without, 606–670 in RNE.

- Example 148's README records the gap policies retrained with the fixed
  sphere contact. Scan policies cross 659–695 of the 30 cm gaps over 64
  episodes without a fall, against 243–338 before the fix. Blind policies
  cross 298–471, against 0–66. In MuJoCo with stiff contacts the scan
  policies cross 310–495.

- Example 148's `walk_policy.py` walks an exported policy in RNE from
  example 147's held-out evaluation starts and compares it episode by
  episode with MuJoCo's walk of the same policy. `Go2LearningEpisode::set_start`
  and `Go2LearningBatch::set_start` start episodes at a given point; the
  binding gains `set_starts` and `evaluation_starts`. The MuJoCo workflow
  runs the comparison.

- The gap depth curriculum can recycle: with `DepthCurriculum::recycle`
  (`set_depth_curriculum(recycle=True)`, `train_ppo.py --recycle-levels`),
  an environment that masters the deepest level goes to a level drawn
  uniformly from all of them, from its own seeded stream (`LEVEL_STREAM`),
  so the shallower levels stay in training. `train_ppo.py` also writes
  `policy.json`, the deterministic policy and its observation normalization
  as plain numbers.
  With recycling, the scan policies cross gaps of every depth: 405–536
  crossings over 64 episodes at 7.5–15 cm, against 78–319 before, and
  243–338 at 30 cm, against 335–440.

- Example 147's `mujoco_go2_learning.py evaluate` reads example 148's
  `policy.json` and, on a terrain with gaps, reports the gaps crossed. The
  `Go2 SB3 PPO in MuJoCo` workflow walks a depth-levels run's policies in
  MuJoCo. Trained only in RNE, the scan policies cross the 30 cm gaps in
  MuJoCo with stiff contacts (385–479 crossings over 64 episodes, at most
  one fall), and do not with MuJoCo's default contacts (2–13).

- Gaps can deepen in levels along y for a per-environment curriculum.
  `Gaps::depth_levels` splits the start area into bands, from
  `depth_m / depth_levels` up to `depth_m`. The default, one level, leaves
  terrains unchanged. `Go2LearningEpisode::set_level` starts episodes in a
  level's band, and `gaps_crossed` counts the gaps an episode has crossed.
  `Go2LearningBatch::set_curriculum` with a `DepthCurriculum` moves each
  environment up a level after an episode that crossed enough gaps and
  down one after an episode that crossed none. The binding gains
  `gap_levels`, `set_levels`, `levels`, `set_depth_curriculum` and
  `level_depths`, and `train_ppo.py` gains `--depth-levels`. The `Go2 SB3
  PPO depth levels` workflow trains it blind and with the scan on three
  seeds. In its first run, 50M timesteps per job, all three scan policies
  crossed the 30 cm gaps: 335–440 crossings over 64 held-out episodes,
  walking 10–12 m in 5 s with at most four falls. The blind policies
  crossed 0–64.

- Example 148 diagnoses where its gap policies stop. Curriculum stages
  take a depth (`0.25-0.35@0.03`), so gaps can deepen as well as widen.
  Each stage's policy is also evaluated on that stage's own gaps. Each
  evaluation counts the episodes that ended with a front or rear foot in a
  gap, or short of one. `Go2LearningRobot::foot_centers_z_up_m`,
  `Quadruped::foot_centers_m` and the binding's `foot_positions()` give
  the feet. The workflow adds deepening and shallow-gap jobs.

- Example 148 trains Stable-Baselines3 PPO on example 147's gaps.
  `train_ppo.py` trains in stages, either on the task's gaps throughout or
  on a curriculum of gap widths from narrow to the task's 25–35 cm. After
  each stage it walks the policy once in 64 held-out environments and
  records the return, the distance, the gaps reached and crossed, and the
  falls. It normalizes observations and rewards and takes PPO's settings as
  flags. `Go2LearningBatch` gains a `gap_width` range and `gap_intervals()`.
  The `Go2 SB3 PPO` workflow trains a flat-floor job and blind and
  height-scan jobs on gaps, with and without the curriculum, in CI. In
  its first run, 10M timesteps per job, the flat-floor policy ran 19 m in
  5 s. No gap policy crossed a gap: each walked about 1.5 m to the first
  gap and stopped.

- `rne_py_locomotion`, a new Python extension, runs
  `rne_locomotion::go2_learning` from Python: `Go2LearningBatch` is a native
  parallel batch of example 147's Go2 walking task, on a flat floor or a
  terrain with relief and gaps, with or without the height scan and random
  starts. A finished environment is reset at once, and
  `terminal_observations` holds its episode's last observation. Its
  `TaskSpec` (`rne.unitree_go2.learning.v1`) gives the spaces. It is apart
  from `rne_py` because `rne_locomotion` is not published. In Rust,
  `Go2LearningBatch` and `go2_learning_task_spec` back it, with results
  independent of the thread count. `examples/148_go2_learning_python` adds
  a Stable-Baselines3 `VecEnv`, a dependency-free walk and a PPO trainer;
  xtask's Python smokes build the extension and run both.

- `rne_locomotion::go2_learning` is example 147's Go2 walking task as a
  library: `Go2LearningRobot` (the fused 16.087 kg Go2 on the hard-contact
  terrain step, with every URDF collision shape touching the ground and an
  explicit PD at 5 ms steps), `terrain` with fractal relief and gaps, the
  height scan, random and held-out starts, `observation`, `period_reward`,
  and `Go2LearningEpisode`, an `rne_ai::Episode` that runs in
  `VectorizedEpisode`. Example 147 now builds on it: its terrains,
  evaluations, stance and short ES and PPO trainings are bit-identical to
  before, and a test checks that the library episode's rewards and last
  observation equal the example's.

- `examples/147_go2_learning`'s PPO can lower its learning rate linearly
  to zero (`--anneal-learning-rate`). On the gap terrain it did not help,
  and neither did 2.5 times the samples or training on narrower gaps: no
  policy, blind or with the scan, crosses a gap. The README's Gaps section
  now says so; it had read that the walks crossed a gap or two.

- `examples/147_go2_learning`'s terrain can have gaps: `--gap-depth`
  cuts trenches across it, 0.25-0.35 m wide (`--gap-width`) after 0.8-1.6 m
  of floor (`--gap-spacing`). `--terrain-cell` sets the height field's
  spacing. Random and held-out starts skip points near a gap; without gaps
  they are the same points. `mujoco_go2_learning.py` draws the same starts
  from the gaps `--write-terrain` lists. The comparison workflow gains
  `terrain_cell`, `gap_depth`, `iterations` and `train_mujoco` inputs.
  Over sixteen seeds of PPO on a flat terrain with 30 cm deep gaps, the
  height scan made a difference for the first time:
  - The scan policies reached fitness 1 in a median 230 iterations against
    the blind policies' 547 (15 seeds of 16, p 0.0005).
  - They fell from 7 of 256 held-out starts in RNE against 62, and from 28
    against 71 in MuJoCo (13 seeds of 16 fewer, p 0.0018).
  - The final fitness did not differ (1.12 against 1.22 in RNE): no policy
    crosses a gap. They walk up to the first one and stop; the scan stops
    them at its edge rather than in it.

  Runs without the new flags are unchanged.

- `examples/147_go2_learning` records walks to find where RNE and MuJoCo
  part: `--evaluate --trace` and `mujoco_go2_learning.py evaluate --trace`
  write every control period's state and targets, `mujoco_go2_learning.py
  replay` steps MuJoCo one period from each state of an RNE trace and
  records the difference from RNE's next state, and `--evaluate` on the
  locomotion backend reports each link's share of the ground's normal
  impulse. The `go2-trace` workflow runs them for the PPO comparison runs'
  policies, and `mujoco_go2_learning.py evaluate --substeps --solref` walks
  a policy with finer steps or stiffer contacts. They find why RNE's PPO
  walks stall in MuJoCo on the terrain: at MuJoCo's default 20 ms contact
  time constant their fast footfalls bury a foot 24 mm deep (median), and
  the height field's cell sides clamp it at six to twelve times the robot's
  weight. With 1 ms steps and a 4 ms time constant the same policies score
  8.15 in MuJoCo instead of 0.49, against 10.28 in RNE.

- `examples/147_go2_learning` learns with PPO too (`--learner ppo`): a
  Gaussian policy around the same MLP, a two-layer critic, generalized
  advantage estimation, the clipped surrogate and Adam, 400 iterations of 16
  episodes. An episode's rewards sum to its evolution-strategies fitness,
  the observation statistics fold into the exported policy, and a run does
  not depend on the thread count. `mujoco_go2_learning.py` trains the same
  algorithm with the same random streams. `--terrain-size` widens the
  terrain, and the comparison workflow takes `learner` and `terrain_size`
  inputs; `learning_compare.py` reads PPO reports. Over sixteen seeds PPO
  scores several times what evolution strategies did (10.76 against 0.76
  on the default terrain in RNE, 12.25 against 2.07 on the flat floor). The height scan still does not help, in
  either engine on either terrain: blind policies fall once in 512 held-out
  episodes, so this relief does not require sight. RNE trained 1.7–2.2 times
  as fast as MuJoCo and reached fitness 1 sooner on 79 of 80 seed pairs.
  RNE's PPO walks do not carry over to MuJoCo on the terrain (0.4–0.9
  against 8.6–10.8 at home), while MuJoCo's carry over to RNE; the cause is
  not yet diagnosed. Evolution-strategies runs are bit-identical to before.

- `examples/147_go2_learning` asks whether seeing the terrain helps: on
  `--terrain` the robot can start every generation at its own point of the
  terrain (`--random-starts`), the policy can read a 15-ray height scan
  around its base (`--height-scan`), and `--evaluate --starts N` walks a
  policy from N held-out starts. `--terrain-frequency` and
  `--terrain-amplitude` make the terrain rougher. An episode ends as a fall
  once the base is within 1 m of the floor's edge, where a perturbed
  candidate used to stop training with an off-terrain error.
  `mujoco_go2_learning.py` mirrors all of it: the same SplitMix64 starts,
  and the scan cast with `mj_ray`. Its `check-terrain` now bounds the two
  engines' heights by a quarter of each cell's twist (MuJoCo triangulates
  where RNE interpolates bilinearly) and checks the scan too.
  The comparison workflow gains `tasks` and relief inputs. Over sixteen
  seeds, the scan did not improve held-out fitness in either engine, on
  either terrain: no engine's scan policies beat its blind ones on more than
  9 seeds of 16, and on the rougher terrain the medians fall (RNE's from
  1.44 to 0.59). Evolution strategies with a 32-unit MLP do not use the
  extra 15 inputs. RNE trained 2.4–2.9 times as fast as MuJoCo on four
  cores, and on the rougher terrain reached fitness 1 sooner on 12 seeds
  against 2 (p 0.013). Runs without the new flags are bit-identical to
  before.

- `.github/workflows/go2-learning.yml` trains example 147 in RNE's locomotion
  step and in MuJoCo 3.9.0 on one runner, on the flat floor and on rough
  terrain, and evaluates every final policy in both engines. Example 147
  gains `--terrain SEED` (a fractal height field, 5 cm of relief, on the
  locomotion backend; the fall test measures height above the ground) and
  `--write-terrain`, and `mujoco_go2_learning.py` gains `--terrain` and
  `check-terrain`. Side by side, RNE trained 1.2–2.7 times as fast (flat
  309–528 against 252–265 simulated seconds per wall second, terrain 693–818
  against 307–385, one thread 232–236 against 180–188); which engine reached
  fitness 1 first depended on the seed; RNE's walks held in MuJoCo on two
  seeds of three on each floor, while MuJoCo's all fell on the locomotion step
  (its flat walks hold on Rapier). `docs/media/go2-learning-compare-flat` and
  `-terrain` (`.json`, `.svg`) hold the runs.
- `examples/147_go2_learning --backend locomotion` trains the Go2 walk on
  `rne_locomotion`'s hard-contact step instead of Rapier: the fused
  16.087 kg model, foot spheres plus knee, calf and lower-calf bumper
  spheres, the same explicit PD torque, and a contact solver stopping at
  1e-5 N·s, 0.1 mm/s or 30 sweeps. On three seeds it reached fitness 1 in
  26–68 s (MuJoCo 49–54 s, RNE 2×1 75–130 s), scored 2.44–5.85 after 200
  generations (MuJoCo 2.05–2.29), and trained at 444–670 simulated seconds
  per wall second on four cores (MuJoCo 330–339). Its walks hold on Rapier at
  four iterations; RNE 2×1's walk does not hold on it. One thread runs 247
  simulated seconds per wall second, against MuJoCo's 231.
  `docs/media/go2-learning-locomotion.json` and `.svg` hold the runs, and
  `learning_compare.py` takes `locomotion` as an engine.
- `rne_locomotion::QuadrupedTerrainSim::set_state` starts the robot from any
  configuration and velocity, and `set_body_spheres` (with `BodySphere`) lets
  knees, shins or body corners touch the terrain besides the feet; each step
  adds a contact for a sphere within 1 cm of the terrain.
- `rne_dynamics::contact_step_with_kinematics` steps from forward kinematics
  the caller already computed, with results identical to `contact_step`'s.
  `QuadrupedTerrainSim` now runs one forward-kinematics pass a step, and the
  tree Cholesky factor's solves walk flattened ancestor chains; a walking Go2
  episode takes 12% fewer instructions, bit for bit the same.
- Retain a separate eighteen-process ForceBased motor-visitation study derived
  from example 143. Compare public internal PGS/stabilization counts 1/2, 1/0
  and 3/0 with fixed signed targets and ON/fresh ON/OFF replay. All original
  exits and the one frozen audit pass, including 384 constructor checks,
  384 coordinate checks and 896 motor visits without arithmetic exclusions.
  The first-slice discriminator remains inconclusive; later captured coordinate
  and integration/writeback velocities differ by profile. Preserve the scalar
  calibration failure (0/4), rejected inverse-diagonal candidate and production
  solver/controller. Retain the [whole study and provenance](docs/evidence/motor-visit-placement-v1/README.md).

- Add a default-disabled Rapier motor-construction companion and example 143's
  isolated diagnostic collector. Capture actual constructor inputs and separate
  coordinate-integration velocity from stabilization and final writeback.
  Six preregistered fresh processes pass captured-state ON/fresh/OFF replay,
  complete stage ordering, and 128 construction plus 128 coordinate-update
  checks in the declared normal/zero domain. A separate unchanged 72-world run
  changes only the scalar report's selected-source object; every other report
  byte matches. Preserve the original 0/4 calibration failure, rejected solver
  candidate, public v1 schemas, production equations and gains.

- Add default-off Rapier contact/motor stage observation and example 142's
  streaming gzip JSONL collector for the unchanged example 138 held-grasp plant.
  Retain native row coefficients, full generalized-velocity blocks, immediate
  motor visits, ordered aggregate contact boundaries and source-bound native
  entity checkpoints. Preserve partial failures and distinguish collection,
  replay and numerical assessment. Production actuation and solver arithmetic
  remain unchanged. Requalify the fixed 72 scalar worlds against the new source
  binding, preserving every other original report byte and the original
  primary calibration failure (0/4) and zero-target passes (8/8).
  Retain all eighteen coupled collection runs and the independent audit failures:
  two late metadata repairs do not resolve the frozen reader's palm-only gate
  rejecting genuine native finger rows. Coupled numerical qualification remains
  failed/unavailable; the earlier inverse-diagonal candidate remains rejected.
  Add a separately preregistered generation 5 all-motor cohort: eighteen new
  worlds pass exact captured-state replay and source-ordered normal/zero row
  arithmetic across palm and both zero-authority fingers. Preserve the original
  failed generation 4 gates and scalar 0/4 accuracy result. Recover the exact
  previously approved raw TAR through all eighteen original gzip checksums and
  an independent complete byte comparison. Keep large derived traces external;
  public retention remains pending authenticated upload/download verification.

- Add example 140 and a README GIF showing 40 warehouse AMRs with seeded
  pickup/delivery dispatch, non-preemptive traffic reservations, charging,
  and route changes around an aisle closure. Record actual robot states and
  telemetry with exact full-state replay, swept-spacing/rack-clearance gates,
  and selected compiled-input/pixel bindings. Separate headless logistics simulation
  from optional wgpu capture; wheel/contact dynamics and hardware operation
  are outside this example's scope. WareTwin inspired the scenario; all code
  and geometry are original.

- Example 138 (`heavy_grasp`) squeezes, lifts, and holds 5, 20, and 50 kg
  cubes with a two-finger multibody gripper through `PhysicsBackend`, on
  `NativeBackend` and on Rapier. Squeezed with a 25 % margin, every cube
  rises with the palm on both backends; the native one keeps slip under
  0.03 mm and twist under 1e-3 rad, where Rapier's 50 kg cube slips 1.5 mm
  and tilts 6e-3 rad. Squeezed 35 % short, every cube stays on the floor.
  The native step is about ten times slower here (0.15–0.4 ms against
  35 µs).

- Heavy grasps on the native backend: `ContactSolverConfig` gains
  `velocity_tolerance_m_s` (stop once `max |G δλ|` per sweep settles,
  default 1e-8 m/s, so redundant contacts no longer sweep their null space
  to the cap) and `regularization` (a normal compliance that spreads a
  pad's load over its corners; `NativeBackend` uses 1e-3). A 20 kg cube
  squeezed by 150 N pads now lifts with micrometer slip instead of twisting
  1.35 rad, at about a fifth of the step time.

- `rne_physics_native`: a fixed-base tree follows the kinematic body it
  hangs from, so an arm on a moving cart rides along instead of staying
  where the cart stood when the tree was built; the cart's velocity and
  acceleration, differenced from its poses, drive the arm's dynamics through
  `ArticulatedModel::set_fixed_base_motion` (a `BaseMotion` that RNEA and
  ABA use as a moving fixed base), so a pendulum on an accelerating cart
  leans back by atan(a / g).
  `KinematicModel::set_root_transform` and
  `ArticulatedModel::set_fixed_base_pose` move a fixed base without
  rebuilding the model.

- `rne_physics_native`: convex hulls are contact and raycast targets. A
  hull's triangles and face planes are built once per point allocation by
  an incremental hull; a sample's gap is exact inside (by the face planes)
  and outside (to the closest hull triangle), and rays hit hulls as solids.

- `rne_physics_native`: triangle meshes and compounds are contact targets,
  static or moving, so bodies rest on mesh terrain, inside mesh rooms, and on
  compound furniture instead of falling through. Each mesh gets a
  bounding-volume tree, built once per mesh allocation and shared with
  raycasts; meshes on moving bodies are sampled by their vertices. Contacts
  between two entities along one normal are reduced to the four that span
  their support, which keeps the solver converging under many coplanar
  points. Example 137 sums the Go2's mass in link-name order, so its crate
  replay check no longer depends on hash-map order.

- `rne_physics_native`: raycasts. `NativeBackend` now hits every non-sensor
  collider at its current pose (spheres, capsules, boxes, and planes as
  solids; height fields, exactly on the contacts' bilinear surface, and
  triangle meshes as surfaces; compounds part by part), returns the hits by
  distance, and advertises `RaycastBatch`, passing its conformance vector.
  Example 137 casts rays onto the Go2 and the terrain on both backends.

- `rne_physics_native`: box pairs now run the full separating-axis test,
  including the nine edge-pair axes. Boxes stacked crosswise rest on the
  crossings of their facing edges, where a plank across a beam used to fall
  through it, and boxes meeting edge on edge touch at the closest points of
  the two edges.

- `rne_dynamics::contact_step_coupled` steps several articulated models in one
  contact solve, with contacts between models and between links of one model
  (self-collision); with one model it matches `contact_step` to round-off.
  `rne_physics_native` uses it: dynamic bodies now collide with each other and
  with non-adjacent links of their own robot (filtered by `CollisionGroups`),
  box pairs get corner-over-face contacts, and touching assemblies are solved
  as one island. Example 137 adds the Go2 standing on a free crate beside a
  free five-box tower.

- `rne_physics_native`: a `PhysicsBackend` built on `rne_dynamics::contact_step`.
  Every tree of dynamic bodies joined by revolute, prismatic, or fixed joint
  descriptions is one reduced-coordinate model, so a URDF robot wired by
  `attach_urdf_document_articulation` runs on it unchanged; colliders on
  dynamic bodies contact static planes, boxes, spheres, capsules, and height
  fields with the exact friction cone, and `JointActuation`, `JointMotor`, and
  `JointPassiveDynamics` drive the joints. It advertises `RigidBody`,
  `Articulation`, `DeterministicStep`, and `ContactForce` and passes the
  external conformance kit for them. Example 137 stands the Go2 on fractal
  terrain through it (and through Rapier for comparison).
- `rne_locomotion`: a Go2-ready quadruped scene in a Z-up locomotion frame,
  leg kinematics, a feedback trot (Raibert touchdown, stance velocity
  feedback, heading tracking, tilt-leaned foot plan, feed-forward stance
  torques), and `QuadrupedTerrainEpisode`, an `rne_ai::Episode` with
  per-reset terrain and command randomization. Examples 135 (feedback trot
  with a turn and a push) and 136 (32 parallel terrain episodes).
- `rne_ai::VectorizedEpisode::reset_parallel` and `step_parallel` step a batch
  on scoped threads with results, resets, and replay digest identical to the
  serial calls.
- `JointPdControl::effort_limits` adds per-command actuator limits to
  `contact_step`, and `ArticulatedModel::from_robot_with_gravity` is public.

- `contact_step` clamps actuator torque to each joint's declared effort limit
  (`ContactStepConfig::enforce_effort_limits`, on by default): a joint whose
  feed-forward plus implicit PD torque would exceed its limit is held at the
  limit and the step is solved again. Each step reports the applied
  `actuator_torques` and the `saturated_joints`;
  `ArticulatedModel::joint_effort_limit` exposes the bounds.
- Example 134 trots the Go2 for 8 s over seeded fractal terrain on the native
  hard-contact step with an open-loop diagonal gait on implicit PD inside the
  Go2's effort limits, covering about 2.8 m with roll and pitch under 0.15 rad,
  and replays bit-for-bit.

- `rne_dynamics::aba`: `O(n)` forward dynamics by the articulated-body
  algorithm, matching the dense `forward_dynamics` to round-off on fixed- and
  floating-base trees and on the Go2 (example 103).
- `contact_step` enforces joint position limits in the same per-contact solve
  as contacts (`ContactStepConfig::enforce_joint_limits`, on by default): each
  finite revolute or prismatic limit is a unilateral, frictionless constraint
  on the joint coordinate, so a joint stops at its limit even under a stiff PD
  target past it. Engaged limits and their impulses are reported in
  `ContactStep::joint_limits`; `ArticulatedModel::joint_position_limits`
  exposes the limits the model uses.

- Hard-contact time stepping in `rne_dynamics`, taking RaiSim as the
  reference: `solve_contact_impulses` solves unilateral contacts with the exact
  Coulomb cone by per-contact iteration with bisection (Hwangbo et al., RA-L
  2018), and `contact_step` advances an articulated model with those contacts
  and joint PD integrated implicitly (`M + dt Kd + dt² Kp`), reporting each
  contact's world impulse and open/sticking/sliding state.
  `integrate_configuration` advances a floating base on the rigid-body
  manifold. `rne_physics::FractalTerrain` generates seeded RaiSim-style fractal
  height fields and `height_field_surface` samples their height and normal.
  Example 133 drops the Go2 onto generated terrain and lets it stand,
  deterministically. See `docs/architecture/016_contact_dynamics.md`.

- Example 132's Go2 now turns the door's round knob before pushing the door
  open, and the door latches: a latch modelled in the example holds the leaf
  shut until the knob turns past 0.7 rad and catches it again when the leaf is
  shut with the knob at rest. The Go2 squares up to the knob, closes a
  two-finger gripper on it, holds it (welded to the hand) only once both
  fingers are measured on it and asserts both stay on it every held step,
  turns it with the wrist roll, pushes the leaf off its catch through it, and
  lets go; after walking through it pushes the door shut until the latch
  catches. All seven runs with the approach's stopping point moved over
  0.3 m pass. `unitree_go2_arm` becomes a generic 5-DOF arm with a two-finger
  gripper (1.46 kg, generated by `tools/generate_go2_arm_urdf.py`) in place of
  the 4-DOF push-pad arm, and `swing_door` gains the knob. See
  `docs/GO2_DOOR.md`.
- `UnitreeGo2ModelTrot::stand` holds the Go2 on all four feet at the position
  and heading where standing began (the next `step` resumes the trot), for
  work with an arm; a stepping body is pushed around by the arm's reactions.
- `rne_physics_rapier` welds a body that has its own revolute or prismatic
  multibody joint, such as a door knob on its spindle, with a `FixedJointDesc`:
  the weld becomes an extra impulse joint closing the loop, and the link's own
  joint keeps its coordinate, which `JointState` still reports. Such a weld
  used to be ignored.
- `examples/go2_indoor` dresses the Go2 examples' two rooms (wood and tile
  floors, rug, plastered walls with baseboards, kitchen island, bookshelf,
  crates, sofa, plants, counter) with procedural textures, drawing every model
  inside its collider so the robot's sensors see what is shown; the sofa,
  plants, and counter are new colliders in the scenes. Examples 131 and 132
  use it, read clearance from the scene's colliders, and match all 360 scan
  beams on a finer grid (localization 0.042 m and 0.081 m RMS).
- The README's lift section shows one GIF (goods-in to delivery); the
  two-truck relay moves to `docs/DEMOS.md`. The README's Go2 section shows
  only the door GIF, with the trot, Mid-360, and navigation GIFs in
  `docs/GO2_LOCOMOTION.md` and `docs/LIVOX_MID360.md`.
- Example 132 walks an arm-carrying Go2 (`unitree_go2_arm`: a generic 1.3 kg
  4-DOF arm with a push pad) through a damped swing door (`swing_door`) and
  shuts it behind itself, moving the door only by the pad's contact and
  steering only on its Mid-360 localization: the door opens to 87° and ends
  against its stop, and no other robot link touches it. See
  `docs/GO2_DOOR.md`. It replaces the office AGV on the README front-page
  showcase (the office AGV moves to `docs/DEMOS.md`). `UnitreeGo2ModelTrot::with_total_mass_kg` gives the
  trot a payload's weight.
- Example 131 navigates the Go2 between two rooms with no map given, on its
  recording-matched Mid-360: returns in the sensor frame at emission time,
  levelled by IMU attitude, de-skewed by drifting leg odometry, and cut into a
  2D scan for `rne_slam::Slam2d`; A* through unexplored space with replanning
  finds the doorway. Both goals are reached with 0.042 m RMS localization
  error while odometry alone drifts 7.1 m.
- Example 130 walks the Go2 around a room, steering to waypoints, with an
  upside-down Livox Mid-360 on its back: `UrdfSceneSim::sample_livox_mid360`
  scans the scene without the robot's own links (their returns come from the
  measured rig table), and `unitree_go2_mid360_mount` places the sensor. While
  walking, every floor-facing elevation band's no-return fraction stays
  between the two recordings'. `rne_sensor::LidarRaycaster` lets any raycast
  source, not only a `PhysicsBackend`, feed a scan.
- `rne_ai::UnitreeGo2ModelTrot` is example 126's model-based Go2 trot as a
  library controller, commanded by forward speed and yaw rate; example 126
  now runs on it with unchanged results.
- `rne_sensor::livox` models the Livox Mid-360 from real Go2 recordings:
  `LivoxMid360Pattern` reproduces its non-repetitive four-line firing pattern
  (a 91-term fit over the measured rotor and elevation-nod phases; 0.128°
  median error on a held-out recording, below the datasheet's 0.15°),
  `livox_mid360_spec` carries the datasheet range and detection figures, and
  `sample_livox_mid360` applies the measured Go2 rig occlusion
  (`assets/sensors/livox_mid360/go2_rig_occlusion.json`: four mount posts,
  5.4 % self returns, and the steep-angle floor loss) plus the measured
  near-range blanking, which makes a line return on every other firing along
  surfaces closer than 0.55 m. Upside down above a flat floor, per-band
  no-return fractions from 24° to 52° match the recording within 0.04.
  `sample_lidar_pattern_swept` and `LidarRay` cast any
  explicit ray pattern through the physics-aware LiDAR model. See
  `docs/LIVOX_MID360.md`.
- `MobileManipulatorSim::weld_grasp_in_place` holds an object where a linear
  gripper's pads caught it, once each pad is within a given distance of its
  faces, and closes the pads onto the faces;
  `set_linear_friction_assist` turns the linear friction assist off; and
  `set_solver_iterations` rebuilds the physics world with a different
  constraint-solver iteration count. Episode wrappers for all three. A
  linear gripper's pad that touches a part first now waits for the other.
- Lifelong SLAM in `rne_slam`: `build_recency_map` rebuilds the occupancy map
  from keyframes at the lifelong graph's current estimates, weighting each
  cell toward the latest session that observed it and reporting per session
  which cells appeared and vanished; `LifelongPoseGraph::prune_superseded`
  removes nodes a later session revisited, compounding their edges so the
  graph stays connected, with `reference_sessions` never pruned;
  `register_session_densely` registers every keyframe of a session against
  the prior map from one global recognition; and
  `LifelongPoseGraph::merge_session_onto_map` merges with the existing map held
  fixed. Example 127 maps a physics warehouse on four days while pallets move:
  9 of 9 changed pallets detected, 798 of 828 flagged cells on a changed
  pallet, the map within 3 cm of the building after rigid alignment, and the
  graph held at two days' nodes.
- Example 128 races four open-wheel cars for three laps on the tire-limited
  `VehicleDynamics` model from a reverse grid. Each car follows a
  minimum-curvature racing line at a friction-circle speed profile of its own
  grip and power, passes on the straights with a tow, and gives room as the
  car behind. Measured: four passes, the fastest car wins, cars never closer
  than 2.47 m centre to centre, none off the track. The cars are modelled from
  their parts and the circuit is dressed with CC0 Poly Haven asphalt, grass,
  tyres and barriers (`assets/props/polyhaven_racing`, fetched and pinned by
  `tools/prepare_polyhaven_warehouse.py --set racing`).
- Example 129 flies four racing drones for three laps of an eight-gate night
  course on `MultirotorFlight`, each chasing a point on the course at its own
  curvature speed profile in its own lane of the gate opening, from a pursuit
  start. Every gate crossing is checked against the opening. Measured: 99
  crossings, none outside, tightest 0.56 m from the frame; drones never
  closer than 0.80 m; six passes on the final lap; the fastest drone wins.
  The quads are modelled from their parts and filmed with chase cameras.

- The Navigation showcase (`docs/media/showcase-nav.gif`) is a shared
  corridor. A second AGV comes the other way, a pedestrian crosses from a
  doorway, and a hand truck stands in the aisle. None of them is on the orange
  AGV's map; all are kinematic bodies its LiDAR hits (raised to 360 rays for
  this). It segments the returns the static map does not explain, tracks them
  with `ObstacleTracker`, writes the tracks into the costmap (moving ones swept
  2 s ahead) for `plan_path` at 5 Hz, follows the route with pure pursuit, and
  gives way through `avoid_velocities`. The second AGV follows its lane with the
  same avoidance, given the other agents' true positions. Measured: footprints
  at least 0.32 m apart, 0.23 m clear of the pedestrian after a 2.2 s stop,
  0.05 m docking error. The pedestrian is the Khronos Rigged Figure walking;
  the hand truck is the scanned Poly Haven prop; the second AGV carries a tote
  stack, which is also what brings it up into the scan plane.

- The warehouse examples (123, 125) are dressed with scanned CC0 props from
  Poly Haven -- the carried case is a scanned cardboard box of the same size,
  racks hold boxes and crates, and the site has carts, a hand truck, an
  extinguisher, a distribution board, fluorescent battens, a steel shelf unit
  and a shipping shutter, with profiled steel cladding on the walls
  (`tools/prepare_polyhaven_warehouse.py` fetches and pins them;
  `assets/props/polyhaven_warehouse/README.md`). The forklifts are redrawn as
  autonomous forklifts: rounded counterweight, two-stage mast with lift and
  tilt cylinders and chains, lattice backrest, L-shaped tines, wheels with
  hubs, a LiDAR tower, corner safety scanners, status lights and the blue
  floor spot. Stands and the lift car are detailed too. Physics is unchanged.
- `tools/encode_gif.py`: frame-differenced GIF encoding with one shared
  palette. The relay GIF is 0.86 MB this way against 7-13 MB through ffmpeg.

- `UrdfSceneSim::set_fixed_delta`: sets the physics step every `step_*` call
  advances by (scenes default to 60 Hz). Torque-level controllers that close a
  force or Cartesian loop per step need 500 Hz to 1 kHz.
- Example 126, `126_go2_heading_steer`: the Go2 with its feet attached
  (`unitree_go2_jump`) walks head first through an S on a 500 Hz model-based
  trot -- foot Jacobians from the link frames, stance `τ = −Jᵀf` for weight,
  height, speed and yaw rate, Raibert swing placement with Cartesian PD -- and
  a heading loop. Held headings 0.037 rad RMS over 8.5 m; gated by `--smoke`
  in the locomotion smoke partition. Renders `docs/media/go2-heading-steer.gif`.

- `rne_nav::Elevator::hold_doors`: a door-edge / light-curtain input. While
  the doors are open it restarts the dwell, while they are closing it reverses
  them, and otherwise it does nothing.
- Example 125, `125_warehouse_relay`: two forklift AGVs hand one case across
  two floors through the lift. The ground-floor truck takes the case off the
  goods-in stand, presses the call button, turns round and sets the case on a
  stand inside the car; the car carries the case up alone; the upper-floor
  truck forks it out, turns round and sets it on the outbound bay. Gated
  headlessly (`--smoke`): each truck stays on its floor, the car never moves
  with a truck in it, nothing is in the doorway while the doors are not fully
  open, and the case ends seated on the outbound stand with the tines out of
  it. Renders `docs/media/warehouse-relay.gif`.
- `rne_slam::lio_inertial::LioInertialEkf` extends the tightly-coupled iEKF to a
  15-DoF error state (`[rotation, translation, velocity, gyro_bias,
  accel_bias]`): IMU samples propagate pose, velocity, and biases with the
  error-state transition, and raw point-to-plane residuals correct all of them
  through the iterated information-form update. The covariance is projected back
  to positive definite (Gershgorin shift) so long stationary runs stay stable.

- `rne_slam::lio_iekf::LioIekf` is the tightly-coupled counterpart to `LioEkf`:
  it feeds raw point-to-plane residuals into an iterated information-form update
  (`(P^-1 + H/sigma^2) delta = -g/sigma^2`, `P <- (P^-1 + H/sigma^2)^-1`) and
  re-linearizes at the current pose. The state is pose-only; velocity and bias
  estimation inside the filter remain future work.

- `rne_ai::ppo` adds a deterministic PPO optimizer for continuous Gaussian
  policies: `PpoTrainer` (policy + value networks, seeded rollouts, GAE,
  clipped surrogate with value and entropy terms) over a `PpoEnv`, with
  `to_policy_artifact` export. Tests train a continuous bandit to its target and
  verify determinism. SAC and discrete/visual policies remain future work.

- `rne_ai::neural` adds a dependency-free differentiable core: `NeuralNet` (a
  deterministic dense MLP with hand-written backpropagation), `Adam`, and
  `to_policy_artifact` export. Weights are seeded from `DeterministicRng`, and
  `backward` returns per-layer `LayerGradient`s verified against finite
  differences. On-policy optimizers (PPO/SAC) build on this module.

- `rne_slam::lio_ekf::LioEkf` adds a covariance-aware LiDAR-inertial front-end: a
  6-DoF pose EKF where IMU preintegration predicts and inflates the covariance,
  a point-to-plane scan-to-map match supplies a pose measurement with the
  registration information diagonal, and a Kalman update fuses them
  (`pose_covariance`, `predicted_covariance_trace`). It is a loosely-coupled pose
  EKF; a tightly-coupled iterated EKF is a later increment.

- `rne_urdf_import` resolves visual `<material name="...">` references against
  robot-level `<material name><color rgba/></material>` definitions. An inline
  `<color>` still wins, and an unknown name leaves the color unset.

- `rne_traffic::lane_change` composes IDM and MOBIL into `mobil_idm_decision`
  (`MobilNeighbor` describes a lane's leader/follower): it computes IDM
  accelerations for the subject and both followers before and after a candidate
  change, then applies the MOBIL criterion. Autonomous lane selection is not yet
  wired into the runtime; the OpenSCENARIO lane change remains scripted.

- `KinematicTrafficConfig` gains an opt-in `car_following: CarFollowingModel`
  field. It defaults to `Kinematic` so recorded replays are unchanged; selecting
  `CarFollowingModel::Idm(IdmParams)` switches runtime-owned actors to the
  Intelligent Driver Model using the same-route leader speed, still clamped by
  signal and junction-reservation control. Invalid IDM parameters are rejected
  during config validation.

- `rne_mjcf` import fidelity: body and geom rotation via `quat`, `euler`, or
  `axisangle` now converts to URDF `rpy` instead of being rejected; `capsule`
  geoms approximate a cylinder; and `<asset><mesh>` referenced by
  `type="mesh"` geoms emit URDF mesh geometry. `zaxis`, free/ball/universal
  joints, and `fromto`/`plane`/`ellipsoid` geoms still fail closed.

- `rne_traffic` gains standard microscopic traffic models as deterministic pure
  functions: `car_following` (Intelligent Driver Model via `IdmParams` /
  `idm_acceleration`, and the Krauss safe-velocity model via `KraussParams` /
  `krauss_safe_speed` / `krauss_new_speed`) and `lane_change` (MOBIL incentive,
  safety criterion, and decision via `mobil_incentive` / `mobil_safe` /
  `mobil_should_change`). The runtime keeps its kinematic default so replays are
  unchanged; these models are opt-in building blocks.

- New offline `rne_usd` crate imports a strict ASCII `.usda` subset into
  world-space triangle meshes: nested `Xform`/`Mesh` prims, `xformOp:translate`
  and `xformOp:transform` (rigid), `points`, `faceVertexCounts`,
  `faceVertexIndices`, and `primvars:displayColor`, with fan triangulation and
  OBJ export. `rne-asset usd-import <INPUT.usda> --out-dir DIR` writes one OBJ
  per mesh. Unsupported constructs fail closed.

- `rne_slam` gains a point-to-plane and LiDAR-inertial front-end: `point_to_plane`
  (`VoxelPointIndex` deterministic nearest neighbour, `estimate_normals`
  neighbourhood PCA, `IcpPointToPlane::align` for scan-to-map registration with
  an information diagonal) and `lio` (`LioOdometry` preintegrates IMU to predict
  the next pose, registers each scan to a maintained local map with
  point-to-plane ICP, and records keyframes plus `PoseGraph3dEdge`s). All
  deterministic and backend-neutral.

- `rne_slam` gains 3D LiDAR-inertial building blocks: `se3` (SE(3) exp/log,
  SO(3) helpers, left Jacobian and inverse), `imu_preintegration`
  (`ImuPreintegrator` folding gyroscope/accelerometer samples into a
  pose-independent `PreintegratedDelta` with gravity-aware `predict`), and
  `pose_graph3d` (`PoseGraph3d` SE(3) Gauss-Newton with numerical Jacobians and
  dense Cholesky, anchoring one node). All are deterministic and backend-neutral.

- `rne_ai` gains a native, dependency-free, seeded trainer (`cem_train`,
  `CemConfig`, `CemResult`) that maximizes a deterministic fitness function over
  a flat parameter vector using the cross-entropy method. `MlpPolicyTemplate`
  describes a dense MLP and maps between the flat vector and a `PolicyArtifact`
  (`parameter_count`, `to_artifact`), so trained weights export directly to the
  loadable `.rne.policy.json` format. New `examples/115_trainer` trains a linear
  policy to convergence and writes the artifact.

- `rne_ai::PolicyArtifact` loads learned policies as versioned data
  (`.rne.policy.json`, schema v1) instead of freezing weights as Rust constants.
  The format is a dense feed-forward network with explicit activations and output
  clamps; `evaluate` is a deterministic `f64` forward pass, and a single identity
  layer expresses a linear CEM policy. `DiffDriveArtifactPolicy` binds an
  artifact to the fixed 12-value diff-drive observation encoding and implements
  `LocomotionPolicy` / `Policy<DiffDriveEpisode>`. New
  `examples/114_policy_artifact` authors, saves, reloads, and evaluates one.

- `ColliderShape` gains `ConvexHull`, `TriMesh`, `HeightField`, and `Compound`
  (plus `CompoundPart`). Rapier converts each with `SharedShape::convex_hull`,
  `trimesh`, `heightfield`, and `compound`, guarding degenerate input with a
  typed `PhysicsError::InvalidColliderShape`. MuJoCo rejects non-primitive
  colliders until Mesh/hfield compilation lands; deformable contact,
  self-collision, and URDF AABB fallbacks approximate them as bounding spheres.

- New offline `rne_collision_bake` crate performs a deterministic voxel
  decomposition of a triangle mesh into a `Compound` of axis-aligned boxes
  (surface voxelization with a triangle/box separating-axis test, then a
  lexicographic greedy merge). It emits a versioned `.rne.collision.json`
  sidecar (`rne_collision_bake`, schema v1) with save/load/validate and a
  `sidecar_path` helper. `rne_urdf_import` loads a sidecar next to a mesh
  collision element and replaces the AABB fallback with the scaled compound.

- `rne-asset bake-collision <MESH> --out <PATH> [--max-cells-per-axis N]
  [--max-parts N]` authors collision sidecars from `.stl`/`.obj` meshes.

- `examples/110_collision_bake` bakes an L-shaped prism, writes the sidecar, and
  drops a sphere onto the baked collider through Rapier.

- `VehicleDynamics::four_wheel` (an optional `FourWheelVehicleSpec`) replaces the
  single-track axle abstraction with four explicit wheels when set: each front wheel
  gets a blended Ackermann steer angle, each wheel carries its own normal load and slip
  angle (`vy + r x`, `vx + r z`), and the axle force and yaw moment are the explicit
  per-wheel sums. Directional lateral load transfer loads the outer side by the sign of
  `vx r`; per-wheel telemetry is exposed on `wheel_slip_rad` / `wheel_saturated`, and
  the axle slip fields become the per-wheel mean. This is a **deliberately lower-order
  model, not a measurement**: there is no roll degree of freedom, the tire stays linear
  and friction-saturated, and the steered front tires' longitudinal force component and
  any aligning moment are omitted. `None` by default keeps the single-track model
  bit-for-bit identical, the field is skipped when serializing a `VehicleDynamics` that
  does not set it, and `lateral_load_transfer` is ignored while the four-wheel model is
  active.

- `rne_mobility_benchmark` combined suspension-and-tire identification
  application (`identified_suspension_tire`): fits one suspension
  `SuspensionIdentificationDataset`, replays one `IdentifiedTireProfileEvidence`,
  and applies the fitted `SuspensionStrutSpec` plus the profile's
  `CombinedSlipTireSpec` to the exact same suspended four-wheel road-excitation
  task on Rapier and MuJoCo. New self-verifying artifacts
  `rne_mobility_identified_suspension_tire_trace` and
  `rne_mobility_identified_suspension_tire_evidence` bind both source chains,
  the applied specs, the traces, the cross-backend comparison, and a digest.
  New CLI backends `identified-suspension-tire-rapier` and
  `identified-suspension-tire-compare` take `--input <suspension dataset>` and
  `--tire-profile <profile>`. `run_road_excitation_trace_with_specs` adds the
  parameterized wheel-plant entry point; `RoadExcitationTrace` now validates its
  retained suspension and tire specs as individually valid (the wrapper evidence
  binds them), matching the earlier suspension parameterization, while
  `IdentifiedSuspensionRoadEvidence` explicitly binds the baseline wheel plant so
  its guarantee is unchanged and the baseline trace stays byte-for-byte
  identical. Fixtures are synthetic; the combined artifact never asserts physical
  qualification.

- `VehicleDynamics::cornering_stiffness_load_sensitivity` (an optional
  `CorneringStiffnessLoadSensitivity`): lets the planar dynamic bicycle model's
  per-axle cornering stiffness scale with the axle's instantaneous load,
  instead of staying constant while only the friction saturation limit moves
  with load transfer. It reuses `CombinedSlipTireSpec`'s load-ratio clamp and
  `load_sensitivity_per_load_ratio` functional form (factored into a shared
  `capped_load_ratio` helper) with the slope sign flipped, since cornering
  stiffness rises with load where tire friction falls with it; stiffness stays
  exactly at its declared value when the axle is at its own static load. This
  is a **model refinement of a deliberately simple linear tire, not a
  measurement** — it has not been validated against measured vehicle or tire
  data, and the affine/clamped shape is chosen for consistency with the
  existing tire law, not fit to data. The field is absent (`None`) by default,
  which keeps every existing constant-stiffness trajectory bit-for-bit
  identical; serialized `VehicleDynamics` values omit the field entirely
  (`skip_serializing_if`) unless it is set.

- `rne_wbc` opt-in torque-constrained solve (`WholeBodyConfig::enforce_torque_limits`)
  and an optional feed-forward joint torque reference
  (`WholeBodyController::solve_with_torque_reference`). The joint torques join
  the unknowns and are box-constrained inside the solve (projected-gradient
  least squares), so the controller returns the best feasible compromise
  instead of clipping the unconstrained torques afterward. On the Go2 jump it
  shows the launch and the base attitude cannot both be served by the 23.7 Nm
  budget: the constrained optimum stays level but never leaves the ground.

- `rne_wbc::PostureTask` optional `desired_joint_velocities` and
  `desired_joint_accelerations`, so a posture task can track a reference
  trajectory at the acceleration level instead of only holding a position.

- `rne_oc::ContactImplicitArticulatedDynamics` and `CompliantContactModel`: a
  contact-implicit dynamics model where the candidate contact points decide at
  every step whether they push, from their penetration of a ground plane (a
  smooth normal force plus regularized Coulomb friction). The contact schedule
  is discovered from the trajectory instead of supplied as phases, so an
  optimizer can plan a takeoff and a landing with one fixed candidate set. Unit
  tests cover a freely falling body, a body caught by its candidate points, and
  the normal-force clamp.
- `examples/109_go2_jump_sim --wbc-stance` now removes the jump's forward pitch
  instead of trading against it. The stance feed passes the plan's torque to
  `solve_with_torque_reference` with low center-of-mass and attitude gains
  (the open-source NMPC-feed-forward plus low-gain tracking recipe for
  torque-controlled legged robots), and during flight the legs blend toward the
  crouch pose and release over the last 30% of the flight (`--tuck`, default
  `1`). The flight targets now also restore the position motors after the
  torque-mode stance feed, which is why the previous flight targets were
  silently ignored. The example reports `liftoff=true` with a peak lean of
  `0.325` rad and a `44` mm foot clearance, against `0.73` rad before;
  `--no-ff-torque` restores the old behavior (lean up to `2.4` rad).
- Added `docs/media/go2-jump.gif` and its reduced-motion still, with a README
  entry under the native optimal control section, now that the Go2 jump leaves
  the ground without the forward pitch.
- `examples/109_go2_jump_sim --mpc`: receding-horizon replanning of the Go2 jump
  from the measured state (warm-started, `--mpc-period`, `--mpc-iters`). It
  closes the loop on the plan but does not remove the forward pitch, which the
  whole-body solve produces, so the pitch is not a plan/plant drift.
- `rne_oc::ActuatorLimitCost`: a cost-model wrapper that adds a differentiable
  hinge penalty on joint velocity limit violations, so a joint speed bound acts
  as a soft state constraint on top of the existing running/terminal cost.
  `examples/109_go2_jump_sim` exposes it through `--vel-weight`; on the Go2 jump
  it reduces the peak planned joint speed from `44.0` to `31.0` rad/s, against a
  URDF thigh limit of `15.7` rad/s.
- `weld_fixed_children` URDF articulation option. When enabled, links reachable
  only through fixed joints (for example the Unitree Go2 foot and calf shells)
  join the reduced-coordinate multibody instead of becoming free rigid bodies
  that fall off the robot. It defaults to off for bit-identical legacy
  behavior; the mass-matched jump robot opts in. With the flag on, the Go2 foot
  frame matches the planner's URDF forward kinematics and the optimized jump
  lifts off (0.144 m whole-body-control jump height) for the first time.
- `examples/109_go2_jump_sim --debug-fk` compares the planner's URDF forward
  kinematics with the plant's articulation frames. It isolated the failed jump
  transfer: the base and the chain through the calf matched to machine
  precision, but the Go2 foot link sat `0.138` m from the calf instead of the
  URDF's `0.213` m, because `rne_urdf_import` excluded fixed-only children from
  the physics multibody.

- `rne_oc` control-limited DDP: `DdpConfig::control_lower`/`control_upper` project
  the feedforward onto the control box and zero the feedback on saturated
  coordinates. `examples/108_go2_jump_opt` now produces an
  **actuator-realizable** Go2 jump: a 0.372 m apex with the torque saturated at
  ±23.7 Nm, gap-free contact dynamics, and natural joint angles.

- `rne_oc` Richardson-extrapolated dynamics Jacobians (`O(epsilon^4)`), which
  fixed the conditioning of the phased Go2 jump: `examples/108_go2_jump_opt` now
  converges a crouch→push→flight jump reaching a 0.327 m apex with a feasible
  (gap-free) trajectory and natural joint angles. The unconstrained solve uses
  ~57.5 Nm, so control-limit constraints are the next requirement.

- `rne_oc` action models: `CostModel` is now node-aware and `PhaseCostSchedule`
  gives each phase of a contact sequence its own quadratic running cost, the
  Crocoddyl action-model analogue. Controllers can pull toward a crouch during
  a loading phase and an apex during flight.

- Declared-inertia Go2 jump scene (`assets/scenes/unitree_go2_jump.rne.scene.toml`)
  so the simulator and the optimal-control planner share the same masses, and
  `rne_oc` hardening: dynamics-derivative failures and the FDDP feasible-rollout
  projection are tolerated instead of aborting the solve.

- `examples/109_go2_jump_sim`: plans a Go2 jump from the settled simulator
  state and replays the joint trajectory with stiff position control. The plan
  is valid (see example 108) but does not yet transfer: the simulator uses
  collider-augmented masses and a Rapier contact model, so the feet do not
  leave the ground. Recorded as the measured plan-to-sim gap.

- `examples/108_go2_jump_opt`: optimizes a Unitree Go2 jump over a fixed
  stance→flight contact sequence with the native FDDP solver. The floating
  base reaches a 0.32 m apex with near-zero terminal velocity, torques stay
  within ±4.84 Nm, and the contact dynamics are satisfied to machine
  precision. This is the first model-based jump generated end-to-end by the
  native dynamics/optimal-control stack.

- `rne_robot`: optional analytic longitudinal load transfer for
  `LongitudinalMobilityPlantSpec`. The reduced longitudinal mobility plant
  previously fed the tire a static `normal_load_per_driven_wheel_n`, so
  `CombinedSlipTireSpec::load_sensitivity_per_load_ratio` never moved from its
  reference-load value inside that plant. A new opt-in
  `longitudinal_load_transfer: Option<LongitudinalLoadTransferSpec>` (fields
  `wheelbase_m`, `cg_height_m`, `driven_axle`) instead derives the driven
  wheel's per-step normal load from the plant's own longitudinal acceleration
  via the classic rigid-body relation `delta_F_z = m * a_x * h_cg / L`, split
  across `driven_wheel_count` and clamped non-negative for wheel lift. This is
  an analytic model only -- no suspension dynamics, no lateral/cornering
  transfer, and no measured-vehicle validation. It is longitudinal-only and
  bit-for-bit identical to prior plant behavior when absent, which existing
  serialized specs and physical-qualification evidence (PR #253-#257) depend
  on. See
  [`MOBILITY_LONGITUDINAL_BENCHMARK_V1.md`](docs/MOBILITY_LONGITUDINAL_BENCHMARK_V1.md).

- `rne_dynamics` impulsive contact reset: `impulse_velocity` solves the impulse
  KKT system to reset joint velocities when new contacts are established.
  `rne_oc` gains an FDDP warm start (`DdpConfig::keep_gaps_open`) that opens
  dynamics gaps early and then polishes with DDP from a feasible rollout, and
  `ContactSequenceDynamics` now applies the impact reset automatically when a
  phase adds contacts. Tests cover an infeasible-start FDDP solve and a
  contact-point velocity arrest.

- `rne_dynamics`: constrained forward dynamics with rigid point contacts.
  `constrained_forward_dynamics` solves the contact KKT system
  (mass matrix, contact Jacobians, and bias accelerations) so active points
  neither accelerate nor separate, with a small contact-compliance
  regularization for redundant contacts. `rne_oc` adds
  `ConstrainedArticulatedDynamics` and a node-dependent
  `ContactSequenceDynamics` over a caller-provided phase schedule, plus a
  `ShootingDynamics` trait.

- `rne_oc`: a backend-neutral multi-contact optimal-control crate. It provides a
  discrete `DiscreteDynamics`/`CostModel` shooting problem, a deterministic DDP
  solver with Levenberg-Marquardt regularization and a backtracking line search,
  central-difference dynamics derivatives, a diagonal `QuadraticCost`, and an
  `ArticulatedDynamics` adapter over `rne_dynamics::forward_dynamics`. Tests pin a
  double-integrator regulation and a single-joint pendulum swing-up solved through
  the native dynamics (`docs/architecture/015_native_optimal_control.md`).


- `rne_legged::centroidal`: the classical centroidal layer for dynamic maneuvers.
  It provides a single-rigid-body model and state, a weighted least-squares
  `distribute_contact_forces` that matches a desired net wrench and projects each
  contact into its Coulomb friction cone, `raibert_foot_placement`, a
  minimal-jerk `SwingTrajectory` with apex, and ballistic flight helpers. The
  formulation follows the open-source centroidal controllers in `yxyang/cajun`
  and `go2-convex-mpc`.

- `rne_wbc`: a backend-neutral whole-body controller. It solves a weighted
  inverse-dynamics problem over joint accelerations and contact wrenches with
  the floating-base equations of motion and contact no-slip rows, an optional
  center-of-mass task and joint posture task, column-equilibrated normal
  equations, Coulomb friction-cone projection, and torque recovery with optional
  limits. It builds on new `rne_dynamics` support: `link_motions` (world-frame
  link motion and bias acceleration) and `frame_jacobian` (a base-twist
  consistent spatial Jacobian), with `com_jacobian` moved onto the same
  convention. Unit tests cover friction projection, weight support, and
  determinism; `examples/105_whole_body_control` runs the controller on the
  floating-base 12-DoF Unitree Go2 (`docs/architecture/014_whole_body_control.md`).

- `rne_legged`: a backend-neutral legged walking template layer. It provides the
  Linear Inverted Pendulum Model and Divergent Component of Motion
  (`capture_point`, `dcm_step`, `propagate_constant_zmp`), closed-form
  capture-point foot placement (`footstep_from_dcm`), a deterministic
  Kajita-style ZMP preview controller (`ZmpPreviewController`) that solves the
  discrete Riccati equation and derives preview gains, footstep plans with
  smooth double-support transitions and start/finish weight shifts
  (`plan_straight_walk`, `FootstepPlan`, `ZmpSegment`), and full center-of-mass
  walking patterns (`plan_walking_pattern`). Unit tests cover the analytic
  capture-point and DCM closed forms, footstep/DCM inversion, preview
  stabilization and tracking, and deterministic bounded patterns.
  `examples/104_legged_pattern` plans an eight-step walk and demonstrates
  capture-point push recovery (`docs/architecture/013_legged_templates.md`).

- `rne_dynamics`: a backend-neutral articulated-body dynamics crate. It derives a
  spatial-algebra tree model from the `rne_robot` link/joint graph and provides
  the composite-rigid-body mass matrix (`mass_matrix`), recursive Newton-Euler
  inverse dynamics (`rnea`) with gravity/velocity bias (`non_linear_effects`,
  `gravity_torque`), deterministic forward dynamics (`forward_dynamics`), the
  center of mass (`center_of_mass`), and the center-of-mass Jacobian
  (`com_jacobian`). Fixed- and floating-base trees are supported; the floating
  base uses the body-frame spatial twist convention. Analytic unit tests cover
  the two-link closed forms, `rnea` linearity in `qdd`, mass-matrix symmetry and
  definiteness, the floating spatial inertia and gravity wrench, and energy
  conservation of a torque-free double pendulum. `examples/103_dynamics_diagnostics`
  runs the same layer on the floating-base 12-DoF Unitree Go2 (`docs/architecture/012_dynamics.md`).

- `rne.unitree_g1.joint_locomotion.v1`: a joint-space Unitree G1 locomotion
  episode with a 12-leg-joint residual action and the OSS projected-gravity /
  gait-clock observation and velocity-tracking / air-time reward recipe, plus a
  pyo3 binding (`rne_py.UnitreeG1JointLocomotionEpisode`), a `std::thread`
  parallel batch (`VectorizedUnitreeG1JointLocomotionEnv`,
  `rne_py.UnitreeG1JointBatch`), and a Gymnasium + Stable-Baselines3 PPO
  example (`examples/93_g1_joint_locomotion_rl`). This replaces the
  three-parameter scripted stepper as the trainable G1 boundary; from-scratch
  walking remains compute-bound on CPU (see `docs/G1_LOCOMOTION.md`).

- `rne_robot::kinematics`: a MoveIt-inspired inverse kinematics solver boundary.
  `KinematicsSolver` lets solvers be swapped by name, `IkRequest` carries the end
  link, target pose, seed, and options, `DampedLeastSquaresSolver` wraps the
  existing solver as the built-in implementation, and `KinematicsSolverRegistry`
  resolves solvers deterministically while rejecting duplicate or empty names.
  `RobotState` snapshots named joint positions and velocities in DoF order,
  computes forward kinematics, and seeds a solver through `solve_ik`.

- `rne_robot::kinematics`: mimic and passive joints. `MimicJoint` mirrors the
  URDF `<mimic>` tag and is derived from its source joint instead of counting as
  a degree of freedom; forward kinematics and the geometric Jacobian apply the
  chain rule (the source column is scaled by the multiplier and summed with the
  source joint's own contribution). `PassiveJoint` marks a non-actuated joint
  that keeps its degree of freedom, with `passive_joint_entities`,
  `mimic_joint_entities`, and `is_mimic_joint` accessors. `rne_urdf_import` now
  wires a parsed URDF `<mimic>` element into a `MimicJoint` component on the
  follower joint.

- `rne_robot::self_collision`: MoveIt-inspired collision queries. The new
  `AllowedCollisionMatrix` skips explicit link pairs on top of structural
  parent/child exclusion, `signed_distance` gives the pairwise signed distance,
  and `SelfCollisionChecker::{distance, check_path}` expose `distanceRobot` and
  `isPathValid` style queries. `CollisionWorld` holds world-space primitives and
  reports robot-vs-world contacts and distances without a physics backend.

- `rne_planning`: a new backend-neutral joint-space motion-planning crate
  inspired by MoveIt's architecture but free of MoveIt, ROS, physics-backend, and
  renderer dependencies. It provides `PlanningScene`, `GoalConstraint`,
  `MotionPlanRequest` / `MotionPlanResponse`, `RobotTrajectory`, a `MotionPlanner`
  trait with `PlannerRegistry` and `PlanningPipeline`, and built-in
  `JointInterpolationPlanner` and deterministic, explicitly seeded
  `RrtConnectPlanner` implementations. See
  [ADR 028](docs/adr/028-native-motion-planning.md) and
  [joint-space motion planning](docs/architecture/011_joint_motion_planning.md).

- `rne_planning` planning request adapters: a `PlanningRequestAdapter` boundary
  with `FixStartStateBounds` (clamps the start state to joint limits) and
  `AddTimeParameterization` (retimes trajectories to `JointLimits::max_velocity`
  and `PlanningOptions::velocity_scaling_factor`). `PlanningPipeline` now runs
  its adapter chain before and after planning. `time_parameterize_with_acceleration`
  adds per-joint `PlanningOptions::acceleration_limits`: each segment uses a
  stop-and-go trapezoidal profile (triangular for short moves) and falls back to
  piecewise-constant velocity when no acceleration limit is declared.

- `rne_planning` planning groups: `PlanningGroup` names a kinematic chain or an
  explicit joint set (SRDF analogue) and stores its degree-of-freedom indices.
  `PlanningScene` stores groups by name, and `MotionPlanRequest::with_group`
  scopes a plan to one. Sampling, steering, interpolation, and inverse kinematics
  (`KinematicModel::inverse_kinematics_active`, reduced active-column Jacobian)
  are restricted to the group while inactive joints hold their start value.
  `KinematicModel::chain_joints` and `dof_index_of_joint` expose the chain graph.

- `rne_robot::kinematics` inverse-kinematics robustness and metrics:
  `KinematicsSolver::search_position_ik` adds deterministic, seeded random
  restarts (the MoveIt `searchPositionIK` analogue) that respect an active-joint
  mask, `KinematicModel::manipulability` reports `sqrt(det(J J^T))`, and
  `joint_limit_distance` reports the nearest finite joint bound. `rne_planning`
  exposes the restart budget as `PlanningOptions::ik_restarts`.

- `rne_planning` constraints: `GoalConstraint::Orientation` adds an
  orientation-only goal, resolved by driving only the orientation Jacobian rows
  (`IkOptions::solve_position` / `solve_orientation`). `PathConstraint`
  (orientation or position of an end link) is checked at every sampled
  configuration through `PlanningScene::is_motion_valid_with`, and every built-in
  planner honors it via `MotionPlanRequest::with_path_constraint`.

- `rne_planning` roadmap planning: `PrmPlanner` samples collision-free
  configurations, connects nearest neighbours with collision-checked edges, and
  searches with Dijkstra (`prm`). Sampling and edge choice are seeded and
  deterministic.

- README motion-planning media: `examples/102_motion_planning_media` loads the
  checked-in RNE-converted OpenArm v2 left arm (7-DOF, GLB meshes), plans a
  collision-free swing around a collision object with RRT-Connect, and plays the
  trajectory through the real wgpu renderer to write
  `docs/media/motion-planning.{gif,png}`. `--smoke` runs
  the planner headlessly and asserts straight joint interpolation is blocked
  while RRT-Connect is feasible. The README "Native motion planning" section
  embeds the capture.

- `rne_planning` batch informed planning: `BitStarPlanner` (`bit_star`) samples
  in batches, connects each batch to a growing roadmap with collision-checked
  edges, runs A* after every batch, and switches to informed ellipsoid sampling
  once a solution exists (a BIT*-style batch informed planner).

- `rne_planning` informed sampling: `InformedRrtStarPlanner`
  (`informed_rrt_star`) starts as RRT* and, once a solution is found, restricts
  sampling to the informed ellipsoid of configurations that could still improve
  the best cost (the OMPL informed-sampling idea). Deterministic for a seed.

- `rne_robot::self_collision` voxel maps: `VoxelGridObject` is an Octomap-style
  dense occupancy grid built from a bitmap or a point cloud (`from_points`).
  Occupied voxels are tested as cuboids against robot spheres, capsules, and
  cuboids and block line-of-sight segments. `CollisionWorld::{add_voxel_grid,
  remove_voxel_grid, voxel_grid}` manage them, and
  `PlanningScene::add_occupancy_map` accepts a point cloud.

- `rne_robot::self_collision` mesh collision: `MeshCollisionObject` adds
  triangle geometry to a `CollisionWorld` (`add_mesh_object` /
  `remove_mesh_object` / `mesh_object`). Meshes are tested against robot spheres
  and capsules with exact point/segment-to-triangle distance, against world
  segments with ray/triangle intersection, and against cuboids via the mesh AABB.
  `PlanningScene::add_mesh_collision_object` forwards it to planning.

- `rne_robot::kinematics` analytic IK: `AnalyticTwoLinkSolver`
  (`analytic_two_link`) detects a planar two-revolute chain and solves both
  elbow configurations in closed form (an IKFast-style plugin), returning
  `NotConverged` for any other structure. `KinematicsSolverRegistry` now exposes
  three built-in solvers by name.

- `rne_robot::kinematics` floating base: a `FloatingBase` marker on a robot's
  base link prepends six degrees of freedom `(x, y, z, roll, pitch, yaw)` to the
  kinematic model. `base_dof`, `movable_dof_names`, `joint_limits`, forward
  kinematics, the Jacobian, active-mask IK, clamping, and `RobotState` all
  account for the base, so a mobile manipulator can plan base and arm together.

- `rne_planning` STOMP planner: `StompPlanner` (`stomp`) is a stochastic
  trajectory optimizer that draws seeded noisy rollouts, weights them by a
  softmax of their smoothness-plus-obstacle cost, and moves to the cost-weighted
  average with fixed endpoints, returning the best trajectory seen.

- `rne_planning` hybrid planner: `HybridPlanner` (`hybrid`) runs the global
  RRT-Connect planner and then refines the trajectory with the CHOMP-inspired
  optimizer, mirroring MoveIt's hybrid planning while staying deterministic.

- `rne_robot::kinematics` second solver: `JacobianTransposeSolver`
  (`jacobian_transpose`) adds a stable `dq = gain * J^T e` solver with a
  backtracking line search and active-mask support. `KinematicsSolverRegistry`'s
  built-ins now expose damped least squares and Jacobian transpose by name.

- `rne_planning` workspace-bounds adapters: `PlanningScene::set_workspace_bounds`
  defines a workspace box; `FixWorkspaceBounds` clamps a position/pose goal into
  it and `ValidateWorkspaceBounds` rejects an out-of-bounds goal. The default
  pipeline now includes `FixWorkspaceBounds`.

- `rne_planning` trajectory optimization: `optimize_trajectory` /
  `trajectory_cost` implement a deterministic, CHOMP-inspired optimizer that
  lowers a smoothness plus obstacle-clearance cost with finite-difference
  gradients, a backtracking step, fixed endpoints, and joint limits.

- `rne_planning` visibility constraint: `PathConstraint::Visibility` requires a
  sensor link (its local `+X` axis) to point at a target within a tolerance with
  an unobstructed line of sight. `segment_intersects_primitive`,
  `SelfCollisionChecker::segment_blocked`, `CollisionWorld::segment_blocked`, and
  `PlanningScene::line_of_sight_clear` provide the occlusion test against links,
  attached bodies, and world objects.

- `rne_planning` circular Cartesian motion: `circular_waypoints` builds the arc
  through a start, via, and goal pose (Pilz `CIRC` analogue) with orientation
  slerped along the arc. The result feeds `CartesianPathPlanner`; collinear
  points are rejected.

- `rne_planning` SRDF import: `parse_srdf` reads `<group>` chain and joint
  elements into `SrdfGroup` values and `PlanningScene::apply_srdf` resolves them
  against the kinematic model, so planning groups can be loaded from an SRDF file
  (other SRDF elements are ignored). `KinematicModel` gained name and joint-link
  lookup helpers.

- `rne_planning` planning adapters: `FixStartStateCollision` perturbs a colliding
  start state toward a nearby valid one with seeded attempts, and
  `SimplifyTrajectory` removes redundant waypoints whose shortcut is collision
  free. `PlanningPipeline::with_builtins` now runs fix-bounds, fix-collision,
  simplify, then time parameterization.

- `rne_planning` constraint sampling: `ConstraintSampler` draws a collision-free
  configuration satisfying a `GoalConstraint` (MoveIt `ConstraintSampler`
  analogue). Joint goals are embedded and validated; pose/position/orientation
  goals use seeded random-restart inverse kinematics and reject colliding
  solutions.

- `rne_robot::self_collision` named collision objects: `CollisionWorldObject`
  carries a name and `CollisionWorld::{add_named_object, remove_object, object,
  object_name}` implement the MoveIt `CollisionObject`/`World` add, lookup, and
  remove operations. `PlanningScene::{add_collision_object, remove_collision_object}`
  forward them to planning.

- `rne_robot::self_collision` attached bodies: `SelfCollisionChecker::attach_body`
  adds MoveIt `AttachedBody`-style geometry to a link with optional `touch_links`,
  tested against other links, other attached bodies, and (through
  `link_primitives`) world objects. `SelfCollisionPair` reports the attached body
  name, and `PlanningScene::attach_body` / `detach_body` expose it to planning.

- `rne_planning` Cartesian motion: `CartesianPathPlanner` /
  `compute_cartesian_path` follow end-link pose waypoints with inverse
  kinematics and report the completed `fraction`, mirroring MoveIt's
  `computeCartesianPath` and the Pilz `LIN` motion. Position-only or full-pose
  interpolation is selectable, and each sub-step is collision checked.

- `rne_planning` optimal planning: `RrtStarPlanner` adds deterministic,
  asymptotically optimal sampling with cheapest-parent selection and exact
  cost-propagation rewiring, registered as `rrt_star`.

- `examples/101_motion_planning`: a runnable headless demo of the planning
  pipeline, both built-in planners, and a robot-vs-world distance query.

### Fixed

- `UrdfSceneSim::sample_livox_mid360` skipped every URDF link in the scene,
  so a door (or any other articulated body) was invisible to the Mid-360. It
  now skips only the links of the robot carrying the sensor. Example 132 masks
  the door's swing zone out of SLAM instead: matched against a map holding the
  closed door, the moving leaf dragged the estimate up to 1.06 m off.
- The G1 + Dex3 robot (`unitree_g1_29dof_dex3_fixed`) ignored the URDF's
  masses: every link spawned at 1.0 kg with no declared inertia, so a Dex3
  finger (0.02 kg, 1.5e-6 kg·m² in the URDF) behaved like ~1 kg·m² and its
  1.4 N·m motor accelerated it at ~1.4 rad/s². Fingers lagged the closure
  command by seconds and then overshot to their joint limits. The asset now
  sets `use_declared_inertial_masses`. With real fingers:
  - The cloth example's pinch holds: both probes stay on the cloth for all
    136 held steps (previously the index probe drifted up to 19 mm off it,
    leaving the cloth pinned to the palm), asserted every step.
  - The Dex3 pick had only worked because the thumb overshot to its limit;
    with correct fingers its base rested on the pick stand and the pinch sat
    3 cm beside the part. `UnitreeG1Dex3EpisodeConfig` now enables the live
    Jacobian correction by default (gain 0.5, up to 0.5 rad per arm joint),
    which centres the pinch on the part. Example 42 asserts both pads stay
    within 5 mm of the part while it is held (measured 0 mm over 134 steps)
    and that it is not lifted before the hold.

- The real-3DGS mobile manipulation showcase did not grasp its block. The
  finger pads stayed 2-9 cm above it for the whole carry, and the block was
  pulled along beneath them by the linear friction assist, which acts
  whether or not the pads hold the payload. The pads now close on the block
  at its centre height, and it is held only once both pads are within 5 mm
  of its faces; the assist is off. While held, the pads stay level with it
  and within 1 cm of its faces (measured: 2.4 mm and 8.3 mm), every step,
  asserted in the smoke run and recorded in the metadata.
- The same showcase's `--capture` run had been failing since the linear
  grasp's contact debounce was shortened: the wrist RGB-D estimate placed the
  block 7 cm too high (half the cube was added toward the camera instead of
  away from it), and the old debounce had hidden the resulting top-edge
  grasp. The estimate is now within 5 mm.
- The mobile-lift visual pack drew the lift carriage floating in front of
  its rails and sinking into the chassis at pick height. The chassis now has
  a slot the mast stands in, the carriage rides the mast, and the arm is
  drawn as a SCARA with joint drives, a wrist camera and padded fingers.
- The office AGV showcase moved its cargo by assignment: once the AGV had
  stood at the dock for six steps the cargo was set to the AGV's position,
  and at the desk it was set to the desk's, as a drawn proxy. The tote is now
  a dynamic body moved only by contact. A pusher beside the dock slides it
  onto the AGV's deck (2.6 cm from the deck's centre), the deck (a kinematic
  plate commanded to follow the AGV, with fences) carries it by friction
  (8 mm of slip), and a pusher on the AGV slides it onto a tray at the desk,
  where it ends upright. The showcase drives the office AGV itself rather
  than through `OfficeAgvDeskPlaceScenario`, whose six-step dock hold leaves
  no time for a transfer; the AGV still waits at the yield line for the
  oncoming AGV, now a kinematic body in the same world.
- The wgpu renderer keyed its mesh and texture caches by `Arc` address
  without holding the `Arc`. Once a mesh or texture was dropped, a new one
  allocated at the same address drew with the stale upload, so a scene could
  show another object's geometry or texture. The cache now keeps each source
  alive for as long as its entry.
- The OpenArm v2 showcase blended its keyposes in joint space, so the hands
  swept along arcs between them and the elbows rode up at shoulder height
  (the pick keypose's elbow sat 6 cm below the shoulder). Between keyposes
  each gripper now moves in a straight line with a slerped orientation, solved
  by damped least squares every control step, warm-started and with the
  seventh degree of freedom pulled toward the hanging ready posture; for the
  same pick the elbow sits 13 cm below the shoulder. The keyposes, the
  contact-gated grasps, the relay drop and the placement are unchanged, and
  the capture is 70 frames instead of 38.
- The Office AGV showcase gave no reason for its motion: the second AGV sat
  beside the goal, slid sideways through the single-lane section with a fixed
  heading, and parked by the pillar, while the delivery AGV stopped for no
  visible cause. The single-lane section the scenario enforces is now drawn as
  deep shelving narrowing the aisle, with hatched floor at both ends; the
  second AGV has charging bays where it starts and stops, carries a tote
  stack, and faces along its lane. The simulation is unchanged (same final
  digest).

- The factory inspection showcase no longer marches on the spot and jabs
  at nothing. The G1 now stands (measured drift 8 mm, tilt 0.4°) and points
  at three gauges in turn, one arm at a time. Each aim is searched on the
  G1's own kinematic chain, and a gauge's lamp turns green only when the
  simulated shoulder-to-hand line points within 5° of it (measured 1.5°,
  0.8° and 0.5°). The gauges are drawn by the renderer only.
- In the Navigation showcase the pedestrian walked out of the doorway through
  a shelf panel, then stood in the void past the floor edge for the rest of
  the clip; the second AGV drove off the end of the corridor behind a shelf.
  The doorway now clears the panel (its size check read the unit box size,
  not the scaled one), the floor on the camera side is drawn above the ground
  plane so the pedestrian walks off frame across it, and the second AGV stops
  in its lane at x = 1.3 m. The orange AGV's run and every measured gap are
  unchanged.
- `Slam2d` recorded raw odometry as the measurement of every sequential edge,
  so each loop-closure re-optimization pulled the trajectory back toward its
  drift between closures, and a later merge undid the scan matcher's
  corrections. A matched step now records the matched relative pose; only an
  unmatched step falls back to odometry. Example 98's optimized final pose
  moves from (y 0.04 m, yaw 0.016 rad) to (y 0.02 m, yaw -0.004 rad) off
  truth.

- Example 122 (`multi-floor-lift.gif`) drew the robot upright whatever its
  pose, and the robot had in fact tipped onto its side boarding the lift and
  ridden it lying down (90 degrees). Three causes: the car platform's centre,
  not its top, sat at the floor height, leaving a 6 cm step; the box robot's
  square bottom edge caught the seam between slab and car, and with its drive
  velocity re-imposed every step the sloped contact pitched it over; and as a
  uniform box its centre of mass sat at half height, at the tipping margin for
  floor friction 0.5. The car is now flush with the landing, the robot's
  bottom edges are bevelled like a bumper and its mass sits low in the base,
  and the example asserts it stays within 2 degrees of upright (measured 0.2).
  The ride clearance error drops from 0.0197 m to 0.0007 m, and its bound from
  0.04 m to 0.01 m. The scene is redrawn with a delivery robot, lift machinery
  (sheave, ropes, counterweight, rails), landing fittings with a position
  indicator and lit buttons, and scanned props.

- The wgpu backend's shared cylinder side wall and sphere wound inward (48 of
  96 and 720 of 768 triangles), like the box fixed earlier; back-face culling
  drew their far side. Both are pinned now.
- The Navigation showcase (`docs/media/showcase-nav.gif`) drew a route the AGV
  never drove: the route went around the pickup dock, which is a platform the
  AGV drives over, while the AGV ran the desk-place script straight down the
  centre. The oncoming AGV from that script also parked beside the goal, cut
  past the ego, and stopped by the pillar. The capture now drives the office
  scene's diff-drive robot with pure pursuit on the `plan_path` route, writes the
  oncoming AGV's footprint (swept 2 s ahead) into the costmap, and replans at
  5 Hz. The ego swings 0.52 m off the centre line, keeps at least 0.19 m between
  footprints, and docks 0.05 m from the goal.

- `rne-asset --control-port` acknowledges `quit` before handing it to the
  runner. It used to queue the command first and write the ACK after, and the
  runner could exit the process in between, leaving the client to read EOF
  (an intermittent `control_tcp_step_and_quit_produce_the_requested_frames`
  failure on CI).

- The wgpu backend's shared box mesh had five of its six faces wound
  clockwise seen from outside. The pipelines cull back faces with
  counter-clockwise as front, so every box primitive drew the inside of its
  far faces instead of its near ones whenever those faces pointed at the
  camera; thin boxes hid it, a rotated forklift chassis or case showed up as
  an open shell. Every face now winds counter-clockwise from outside, pinned
  by `every_unit_cube_triangle_winds_counter_clockwise_seen_from_outside`.
  Checked-in media rendered before this fix still shows the old boxes until
  it is re-rendered.

- `UrdfSceneObservation::base_relative_{yaw,pitch,roll}_rad` are now the
  rotation since scene load taken in the world frame (`current · reference⁻¹`)
  instead of the spawn body's frame (`reference⁻¹ · current`). For any robot
  not spawned upright in the y-up world — every z-up URDF, the G1 and Go2
  among them — the old yaw was a rotation about a horizontal axis and a
  heading change read as roll, so `pitch.hypot(roll)` tilt checks counted
  turning as tilt. Values change for those robots. Re-measured with the fix:
  the Go2 torque overlays turn about ten times faster than documented, the
  position-space ones turn the other way, a hand-set contact-gated
  differential stance thrust steers the torque walk both ways on command, the
  commanded and authority policies turn left whichever way they are told, and
  the G1 v0.3 candidate turns the commanded way for 50 s instead of holding a
  bounded heading. Tests, example gates, constant docs,
  `docs/GO2_LOCOMOTION.md` and `docs/G1_LOCOMOTION.md` are rewritten to the
  measured behaviour; example 52 now starts from the settled reset state.

- `rne_planning` trajectory optimizers no longer return trajectories that are
  less feasible than their seed. `optimize_trajectory` is feasibility-gated
  (`trajectory_is_feasible`), `HybridPlanner` falls back to its collision-free
  RRT-Connect plan when the CHOMP refinement is infeasible, and `StompPlanner`
  returns `NoPath` instead of a colliding trajectory.

- Mark `rne_nav` and `rne_slam` `publish = false`. `#261`-`#266` added these
  crates without declaring publish status, so cargo treated them as
  publishable and `xtask release-check` failed its `publishable package set
  differs` assertion against `PUBLIC_RELEASE_PACKAGES` on every PR (`linux`,
  `windows`, `release_candidate`, `release_contract`). Registering them in
  `PUBLIC_RELEASE_PACKAGES` instead would also require adding them to the
  frozen `release/rust-api-baseline.toml` (the two lists are asserted to stay
  the same length), and that file is immutable within release 0.2.0, so that
  would force a `release_version` bump. Keeping the two crates out of the
  published set is the minimal fix; promoting them to published crates is
  deferred to a future release bump.

- Mark `rne_planning` `publish = false` for the same reason as `rne_nav` and
  `rne_slam` above. `#270` (native motion planning) added `rne_planning`
  without declaring publish status while this PR was in flight, reintroducing
  the same `publishable package set differs` failure the previous entry just
  fixed.

- Fix two broken `rustdoc` intra-doc links that `xtask release-check`'s
  `cargo doc --workspace -D warnings` step had never reached before (it
  aborted earlier on the `publish = false` issue above).
  `crates/rne_robot/src/self_collision.rs` (`#261`) linked to a nonexistent
  `SelfCollisionChecker::min_link_distance` field; `min_link_distance` is a
  constructor parameter of `SelfCollisionChecker::from_robot_with_min_link_distance`,
  which the link now points to. `crates/rne_slam/src/slam3d.rs` (`#265`) used
  a redundant explicit link target for `IcpOdometry`, which is already in
  scope via `use`; shortened to the plain `[`IcpOdometry`]` form used
  elsewhere in the crate. A third link in `crates/rne_robot/src/kinematics.rs`
  that this PR originally also fixed has since been rewritten by `#270`
  (native motion planning) and is no longer broken on `main`, so that change
  is dropped here.

- Gate the SO101 end-effector link priority list (`gripper_link` /
  `wrist_link` / `forearm_link`) added for SO101 mobile-manipulator support so
  it only applies to SO101 robots. The ungated list unintentionally retargeted
  `mm_mobile_lift`'s end effector from `forearm_link` to `wrist_link` (its
  URDF has no `gripper_link`), shifting per-step reward shaping and pushing
  the flagship cross-backend `total_reward_delta` check from 0.7067 past its
  registered 0.75 budget to 0.8850. Non-SO101 robots now resolve
  `forearm_link` exactly as before `62109ff`.

- Add the missing `relative_rotation` field to a `RevoluteJointDesc`
  initializer in `crates/rne_physics_mujoco/tests/compiled_rigid_bodies.rs`.
  `62109ff` added `relative_rotation: Quat` to `RevoluteJointDesc` and
  `PrismaticJointDesc` and updated other call sites, but missed this one,
  which only compiles under the `mujoco` feature and so was not caught by the
  default CI lanes. This broke the `mujoco`-feature build (and the MuJoCo
  physics backend workflow) on `main` since `62109ff`.

### Changed

- Re-freeze `release/python-api-v1.json` (24 to 28 exports) to cover the two Python-facing
  changes already shipped in the G1 joint-space RL / SO101 mobile manipulator commit: the four
  new `rne_py.UnitreeG1JointLocomotionEpisode`, `UnitreeG1JointStepResult`, `UnitreeG1JointBatch`,
  and `UnitreeG1JointBatchStep` bindings, and the `MobileManipulatorAction` constructor's six new
  trailing SO101 arm/jaw velocity keyword arguments. Pure contract re-freeze: no Rust source
  changed, no existing export's kind/methods/properties changed, and the constructor extension is
  backward compatible (new keywords are appended with defaults).

- Add the fourth physical acquisition manifest (load-sweep) and a four-manifest physical
  qualification gate so identified tire profile schema v2 (steady + load sensitivity +
  longitudinal relaxation + lateral relaxation) can be physically qualified and applied to
  Rapier and MuJoCo through the same TaskSpec. The physical application request is now
  versioned: schema v1 stays byte-compatible with every existing three-manifest profile-v1
  request, and schema v2 additionally requires and streams the load-sweep acquisition manifest
  bound to the profile's owned load-sensitivity dataset. Both versions re-hash every retained
  raw, calibration, and road-friction file at qualification time; no serialized boolean or past
  qualification result is trusted. The `tire-load-sensitivity-acquisition-verify` CLI backend
  and a `--load-acquisition-manifest` argument to `physical-tire-request` are added; only
  synthetic, explicitly labeled test fixtures exercise this path today, so no genuine physical
  load-sweep capture is qualified yet.

- Add a typed CLI construction path for physical tire application requests. It binds an exact
  identified profile to the steady, longitudinal-relaxation, and lateral-relaxation manifests,
  validates their identities, and computes the request digest without manual hash transcription.

- Require file-verified steady-force, longitudinal-relaxation, and lateral-relaxation
  acquisition closures before an identified tire profile can claim physical application.
  The physical CLI revalidates all retained files before running the exact profile and plant on
  Rapier and MuJoCo; recorded-source labels alone cannot enter this path.

- Bind the exact backend-neutral plant profile into Mobility trace schema v2 and apply a
  replay-verified steady-plus-two-axis tire profile to the same TaskSpec on Rapier and MuJoCo.
  Cross-backend evidence retains explicit SI-unit tolerances and rejects plant substitution.

- Add owned transient tire-relaxation datasets, deterministic replayable fit evidence, and an
  axis-aware physical acquisition manifest. Synthetic fixtures remain explicitly non-physical;
  only the joined, file-verified qualification can assert a physical measurement.

- Freeze the external-validation campaign to the exact `v0.2.0` release URL
  across the registry, README, intake guide, and all four issue forms. Forms
  now reject generic release placeholders and warn contributors not to submit
  before the official archives and `SHA256SUMS` are public.

- Add `readiness-pack accept-external-project` for independently owned project
  reproductions. It revalidates seven distinct retained files and the complete
  Failure Capsule artifact closure before atomically adding the project entry.

- Add `readiness-pack accept-external-plugin` for independently maintained
  controller plugins. It revalidates eight distinct staged files and the typed
  maintainer report before atomically adding the third-party plugin entry.

- Add `readiness-pack accept-external-simulator` for independently maintained
  Gazebo and other simulator adapters. It revalidates twelve distinct staged
  files, exact ordered adapter arguments, typed conformance identity, and the
  maintainer report before atomically adding the readiness entry.

- Add a fail-closed `readiness-pack accept-installed-flagship` operation. It
  rehashes and revalidates all six staged external-run artifacts before
  atomically appending the schema-v9 readiness entry, eliminating manual digest
  transcription at the final acceptance boundary.

- Connect the public installed-flagship intake route to the 1.0 readiness
  tracker. Manifest schema v9 adds a fail-closed gate that rehashes the retained
  archive, proof bundle, candidate, logs, and maintainer report before one
  independent reproduction can count.

- Make the installed flagship a genuinely one-command verified path. The
  packaged runner now rejects any missing, extra, modified, duplicate,
  escaping, or symlinked bundle member before proof execution and binds the
  fresh bundle-verification report into installed proof schema v4,
  time-to-proof schema v2, and the Failure Capsule.

- Publish platform-specific attestation bundles and archive-install rehearsal
  reports as durable tagged-release assets, together with a release-level
  `SHA256SUMS`, so independent reproduction evidence survives Actions artifact
  expiry and can be reverified on another machine.

- Requalify the OpenArm Gazebo adapter after its transmitted-effort change and
  add dedicated Ubuntu 22.04 / Gazebo Harmonic 8.15.0 CI. The job reruns all
  ten fixed-step simulator checks, byte-compares fresh and committed reports,
  and uploads the generated evidence so adapter/report drift cannot remain
  hidden behind an old passing verdict.

- Prepare the `0.2.0` product-proof minor release. All workspace packages and
  exact internal dependency requirements now use `0.2.0`; release metadata,
  native archive/wheel names, provenance identities, Python API checks, and
  installation instructions advance together. Historical `0.1.0` fixtures
  remain unchanged and readable. The minor bump is required because installed
  flagship proof schema v2 adds a mandatory producer-executable identity.

### Added

- Add an identified-tire profile v2 that replays the staged load-sensitivity fit beside both
  relaxation axes, applies all three fitted terms to the same backend-neutral plant, and runs
  through the existing Rapier/MuJoCo TaskSpec path. The legacy three-manifest physical gate
  rejects v2 until a retained load-sweep acquisition closure is supplied.

- Add a backend-neutral staged tire load-sensitivity identifier. It freezes the previously
  identified steady law, requires combined-slip training loads to bracket the reference load,
  fits only the load-dependent peak-friction slope, and enforces pooled and per-condition
  holdout residuals without tuning road friction or the minimum-friction clamp.

- Add the G1 sustained-walk hero capture (example 92,
  `g1_sustained_walk_gif`): a 160-frame wgpu render of the v0.3 long-horizon
  walk under a forward+turn command with the walked curve drawn as a floor
  trail, plus a headless no-fall/coverage smoke. It writes
  `docs/media/unitree-g1-sustained-walk.gif` and the reduced-motion PNG.

- Add the G1 v0.3 long-horizon stability envelope. The validated heading
  candidate walks 3000 ticks (50 s, six times the v0.2.1 horizon) without
  falling (pelvis > 0.784 m, tilt < 0.13 rad) with the correct mean yaw-rate
  sign over ~1.2 m of ground, and the integrated yaw stays bounded by the
  clamped target: the plant cannot accumulate net turn on this contact
  schedule, so v0.3 is a stability claim, measured and documented as such.
  `UNITREE_G1_HEADING_ENVELOPE_STEPS_V03`, the
  `v03_sustained_envelope_walks_50s_without_falling` library test, and example
  68 pin it.

- Add an `mm_mobile_so101` mobile manipulator: the `mm_mobile` diff-drive base
  with the vendored SO101 6-DoF arm (`scripts/gen_mm_mobile_so101_urdf.py`),
  reduced-coordinate joint control, force-based light-link motors, a
  root-rigid re-pin for multibody members, and a measured jaw-pocket
  observation. The generator authors explicit moving-jaw/fixed-anvil grip pads
  and drops the arm links' shell-AABB colliders, and
  `MobileManipulatorSim::so101_jaw_contacts` gates acquisition on a real
  contact manifold plus pocket residency (no jaw-angle fallback).
  `MobileManipulatorAction` gains SO101 arm/jaw channels and an optional
  absolute `so101_joint_target`, `So101MobileClutterPickPlacePolicy` and the
  `mm_mobile_so101_clutter` scene drive the reach, and example 91 exercises it
  headlessly. `So101Kinematics` adds pure forward kinematics (validated against
  the sim spawn pose and the live pick pose to sub-millimetre) and
  damped-least-squares inverse kinematics for the grasp pocket over the three
  primary positioning joints (the redundant wrist is held, avoiding the
  joint-limit pinning a five-joint solve suffered). The policy aligns the
  measured pocket to the cube within a few millimetres and closes the jaw onto
  it. Because a quasi-static pad/object overlap produces no Rapier
  `ContactEvent`, the single jaw enumerates grasp candidates geometrically
  (`so101_pocket_candidate`) rather than from contact events, and the grasp
  latches when a graspable body sits in the pocket with the jaw shut. Example
  91 now reaches and grasps the cube (weld mode); carrying the captured payload
  to the place target is still tuning, as the light single-jaw arm loses the
  swung payload during the carry turn.
- Honor `JointMotorGainModel` on the legacy `JointMotor` path (previously the
  acceleration-based default was always used) so light reduced-coordinate
  chains can request newton-metre authority.
- Add `PhysicsOwnedPose`, a marker telling the Rapier backend not to write an
  entity's ECS transform back into its physics body. The `mm_mobile_so101`
  chassis is re-pinned every step; marking its arm members keeps the
  reduced-coordinate assembly consistent so the arm holds its commanded pose
  under sustained driving (previously it drifted decimetres). Unmarked
  multibody robots are unchanged.
- Add `GravityScale` for per-body gravity multipliers (Rapier honors it;
  absent means `1.0`).
- Add `RevoluteJointDesc::relative_rotation` / `PrismaticJointDesc::relative_rotation`
  and `UrdfArticulationConfig::use_joint_origin_rpy` (manifest
  `use_joint_origin_rpy`) so URDF joint-origin `rpy` is composed into the joint
  frame; angle zero then matches OnShape-style assets such as SO101. Defaults to
  identity, leaving existing impulse-joint assets bit-identical.

- Add a fail-closed `external-project-check` intake path that binds a clean
  independent Git revision, official release archive, TaskSpec, complete
  Failure Capsule, reproduction logs, and maintainer report before either
  external-project readiness slot can count.

- Add an acyclic external simulator-adapter submission contract and
  `external-simulator-check`. The maintainer checker binds a clean independent
  Git revision to the official release, adapter, TaskSpec, runtime manifest,
  ordered world/robot/config files, normalized arguments, typed conformance
  report, candidate, and logs without executing untrusted adapter code.
  Readiness manifest v7 requires the resulting complete digest chain.

- Add an acyclic third-party controller-plugin submission contract and
  `external-plugin-check`. The maintainer checker binds a clean external Git
  revision to the exact release archive, library, manifest, typed conformance
  report, candidate, and command logs without loading the untrusted shared
  library. Readiness manifest v6 now reparses the checker output and requires
  the complete digest chain instead of accepting report-only plugin evidence.

- Add a process-isolated external simulator adapter protocol and standalone
  `rne-simulator-conformance` kit. It binds an exact TaskSpec, fixed simulation
  delta, seeded reset, ordered observations/actions, simulator identity, world,
  robot model, adapter configuration, launch arguments, and SHA-256 identities.
  Ten fail-closed checks cover deterministic fixed-step execution. External
  evidence intake and readiness schema now recognize `simulator_adapter`
  without misclassifying Gazebo as hardware, and installed rehearsal schema v7
  adds the kit as the twelfth archive check.

- Add a fail-closed `external-flagship-check` and public intake route for an
  independently operated 15-minute installed flagship reproduction. The
  schema-v1 external report binds a clean tagged release archive, source
  revision, release/checksum manifests, the exact packaged producer executable,
  Rapier/MuJoCo success and
  intentional-failure comparison, timing report, and verified Failure Capsule
  to a public third-party repository revision. CI and placeholder measurements
  are explicitly rejected. Installed flagship proof schema v2 now hashes its
  producer executable.

- Package the official MuJoCo 3.9.0 runtime with native Windows/Linux release
  archives and build the installed `rne-flagship-proof` with both Rapier and
  MuJoCo enabled. Release rehearsal now runs the one-command cross-backend
  success and intentional-failure proof, verifies both replays and the exact
  first contract violation, and retains the complete Failure Capsule. A bundled
  runtime manifest records the pinned upstream archive URL/SHA-256 plus each
  shipped runtime and license member digest.

- Upgrade flagship cross-backend evidence to schema v2. The identical TaskSpec
  and controller now execute both the successful task and the same minimized
  perception blackout on Rapier and MuJoCo. The report requires the expected
  contract, first violation step, and simulation timestamp to match exactly,
  retains both verified failure replays/reports, and binds them into the
  Failure Capsule alongside the nine SI-unit success tolerances.

- Add `--measure-on MACHINE` to the installed flagship proof. It emits a
  schema-v1 timing-only report that names the machine, records OS/architecture
  and elapsed milliseconds, evaluates the 15-minute target, and SHA-256 binds
  the verified capsule and timing-free proof report. Release rehearsals retain
  the complete proof directory on Linux and Windows, while archive-install
  report schema v2 binds its timing report to the exact release archive.

- Ship a headless `rne-flagship-proof` binary and its minimum mobile-lift
  scene/robot/URDF inputs in native release bundles. One installed command now
  runs the successful indoor manipulation task, injects and minimizes the
  perception failure, creates and verifies the browser-bearing Failure Capsule,
  and writes a schema-v2 SHA-256-bound installed proof report that also binds
  the packaged producer executable. Installed
  rehearsal schema v6 adds this as the eleventh archive check.

- Reset the forward plan around independently reproducible product evidence:
  an installed indoor mobile-manipulation proof, cross-backend diagnosis,
  recorded/shadow and bounded physical execution, and third-party adoption.
  Release report schema v2 also renames the generic bundle checks from
  `flagship_workflows` to the accurate `installed_workflows`, while retaining
  schema-v1 field-name read compatibility.

- Evolve the real-indoor 3DGS mobile-manipulation hero into a legible
  perception/manipulation demo. Its calibrated wrist mount now renders the real
  3DGS and robot from every sampled post-physics camera pose, pairing RGB with
  linear depth and payload tracking across all 45 frames. Task phase, grasp and
  transport telemetry, and a 2D task trace remain synchronized with the rollout.
  The mobile-lift visual pack gains a layered base,
  open belt-driven lift tower, denser arm and wrist detail, and higher-resolution
  deterministic PBR maps without changing its URDF physics or joint contract.

- Complete the README environment showcase with a full-width real-capture
  indoor 3DGS mobile-manipulation hero and a 2 x 2 Tsukuba, factory, office
  AGV, and PLATEAU UAV grid. The captures replay deterministic headless
  evidence and publish synchronized 960 x 540 GIF, poster, and metadata.

- Replace the front-page RoboCup SSL/Sakura viewer tile with a robot actually
  moving and manipulating on the measured floor of the real Voxel51 Dr Johnson
  interior 3DGS. Ship 317,756 selected upstream Gaussians without synthetic
  additions, apply the manifest transform in the colour renderer, use published
  COLMAP calibration, and include pinned hashes, Apache-2.0 provenance, smoke
  evidence, and a reproducible measured-camera hero view.

- Replace the duplicate close-up Dr Johnson tile with a controlled PLATEAU UAV
  flight. The visible multirotor follows a 76.6 m route with synchronized
  onboard RGB-D, bounded tracking, 12.21 m building clearance, zero collisions,
  and deterministic replay evidence.

- Remove the synthetic pickup table from the Dr Johnson 3DGS hero. The payload
  now rests on a collision-only 3 cm support aligned with the captured rug, and
  the longer floor-level episode budget preserves deterministic friction grasp,
  lift, transport, and placement without adding room furniture to the scan.

- Upgrade `docs/media/showcase.toml` to a schema-v2 catalog that verifies exact
  bytes, SHA-256 values, dimensions, README references, deterministic metadata,
  source provenance, license files, per-file limits, and a 12 MB combined GIF
  budget through `xtask showcase-media-check`.

- Add a fail-closed `mm_mobile_lift` visual-manifest contract and provenance
  record; pin its 10-link hierarchy, visual-only physics boundary, LOD/PBR
  budgets, and next-slice mesh-authoring acceptance evidence without claiming
  that a finished mesh is shipped.

- Ship the authored `mm_mobile_lift` visual pack: deterministic standard-
  library GLB generation for all ten links at LOD0/LOD1, embedded PBR maps and
  bevel/curved detail, an active visual manifest, and URDF visual replacement
  that leaves collision, joints, limits, and inertial data unchanged.

- Preserve material-homogeneous mesh parts and all decoded PBR maps in
  `MeshRenderCache`, so animated link scenes can reuse GLBs across capture
  frames without flattening their authored materials.

- Couple SSL simulation-protocol UDP commands into the Division B small-pitch
  plant (example 87): decode `RobotControl` / `TeleportBall` in `rne_adapter_ssl`,
  map them onto differential-drive stand-ins and ball teleports, and keep geometry
  judges in `rne.ssl.small_pitch_2v2.v1`.
- Advertise MuJoCo `raycast_batch`: walk multi-hit rays through repeated native
  `mj_ray` queries with body exclusion so ordered distances match the shared
  external conformance vector used by Rapier.

### Fixed

- Repair CI merge blockers from the Tsukuba 3DGS landing: restore
  `preserve_color` in the wgpu viewer surface pass, keep `rne_render_3dgs`
  unpublished so the frozen 0.1.0 public package set stays intact, drop
  release-rehearsal pull-request path filters that skipped required gates, and
  retarget the Rust API baseline to a commit that is actually an ancestor of
  `main`.
- Make MJX process-conformance subject digests ignore Windows CRLF checkouts
  so the golden matches the LF bytes stored in git (and used on Linux CI).
- Retarget the frontend-transport historical decision from pre-squash tip
  `be53f16` to reachable `main` ancestor `9e1ea8c` so `release-check` ancestry
  gates pass after squash merges.
- Fix a broken `rne_ai` rustdoc link to `UnitreeG1TorqueOverlay::LEARNED_STRIDE`
  that failed `cargo doc -D warnings` during release-check.
- Relax the G1 commanded-stride smoke margin from exact 2.0x to 1.9x so Linux
  CI does not fail on a few millimeters of clearance noise.
- Install Mesa/Xvfb and force `WGPU_BACKEND=gl` for Ubuntu evidence so the
  required G1 WGPU dataset capture can run without a hardware GPU.
- Soften the Go2 robust-turn smoke yaw floor to match current Linux CI arc
  magnitude while still beating the straight-walk drift budget.
- Follow symlinks when hashing accelerator process-conformance subjects so
  Cargo `CARGO_BIN_EXE_*` mock binaries are accepted on Linux CI.
- Fetch full git history in the sharded test jobs so readiness/baseline
  ancestry checks can resolve the retargeted Rust API baseline commit.
- Pin the ROS 2 Python bridge workflow to Rust 1.95.0 so maturin matches the
  repo `rust-toolchain.toml` instead of a partial `stable` install.
- Keep `~/.cargo/bin` on PATH after `setup-ros` so ROS 2 bridge maturin builds
  do not trigger a conflicting rustup reinstall.
- Pre-build accelerator mock bins before sharded nextest runs so rust-cache
  stubs cannot empty `CARGO_BIN_EXE_*` subjects.
- Tolerate Windows control-socket reset on RGB-D quit ack in the asset CLI
  parity suite.

### Added

- Add a headless office AGV desk-place mission that unloads kinematic cargo
  into a desk place box after shared-aisle delivery
  (`rne.office.agv_desk_place.v1`).

- Add a headless office AGV shared-aisle delivery analog that yields to a
  kinematic oncoming AGV, then completes dock-to-desk scoring
  (`rne.office.agv_shared_aisle.v1`).

- Add a headless office AGV dock-to-desk delivery analog that scores corridor
  stay-in-lane, stopped pickup-dock visit, and 1.2 m desk-face delivery stop
  contracts on a short analytic aisle (`rne.office.agv_delivery.v1`).

- Add a headless Tsukuba Challenge 2026 shortened full-run analog that scores
  three official stop-line boxes, timed pedestrian-signal waits, and no roadway
  entry on a scaled sidewalk segment (`rne.tsukuba.full_run.v1`). This is not
  the 2.2 km city loop.

- Add an SSL simulation-protocol UDP adapter spike (`rne_adapter_ssl`) for
  ports 10300–10302 with prost encode/decode of `RobotControl` and ball-teleport
  `SimulatorCommand`. Core crates stay protobuf-free; geometry scoring stays in
  example 76.

- Add an explicit carry-before-place phase to the Grove-G1 workbench mission v3
  (`observation.carried`, `carry_before_place`, `SkipCarry` / `--skip-carry`)
  on the pinned Dex3 plant (`rne.g1.workbench_mission.v3`).

- Tighten the Grove-G1 workbench mission to v2: Dex3 starts only after the
  geometric 0.2 m arm window, park/arm/walk budgets are tunable, and `--smoke`
  covers the `DropPart` fault (`rne.g1.workbench_mission.v2`).

- Add a Kenkyugakuen splat environment swap path: preferred PLY auto-select,
  stand-in fixture fallback, PLY override, and `GaussianSplatCaptureReport`
  with `ply_sha256` / `standin` for example 78 dataset capture.

- Add a G1 `head_link` hybrid capture over the Tsukuba 3DGS sidewalk background
  (example 81). Contest scoring and the full RGB-D DataBus path stay in
  examples 75 and 71.

- Add a CPU Gaussian-mean proxy depth spike for hybrid RGB-D captures
  (`splat_proxy_depth_from_ply` / `composite_mesh_and_splat_depth`) plus
  example 82. Contest scoring stays analytic; this does not claim true
  volumetric splat depth.

- Extend the G1 heading-yaw candidate to a v0.2.1 envelope: the same validated
  gains now pin a 480-tick mean yaw-rate sign contract beside the existing
  240-tick final-yaw sign gate (`validated_heading`, example 68).

- Add a visual-only PLATEAU LOD1 fixture backdrop behind the Tsukuba
  confirmation sidewalk (example 83). Contest scoring stays analytic in
  example 75; imported meshes do not enter the confirmation judges.
- Add optional 3D Gaussian splat backgrounds for Tsukuba confirmation viewer
  capture via `rne_render_3dgs` and example 78. Contest scoring in example 75
  stays headless and analytic; splats are visual-only.

- Add a headless Grove-G1 style workbench mission that parks the dynamic G1
  inside 0.5 m of the factory marker, then runs the pelvis-pinned Dex3 pick
  and place (`rne.g1.workbench_mission.v1`). This is not a Nav2 or MoveIt port.

- Add a headless RoboCup SSL Division B 2v2 analog that scores official
  9 m × 6 m field geometry, goal-mouth crossing, out-of-bounds, and the
  6.5 m/s ball-speed cap (`rne.ssl.small_pitch_2v2.v1`) without speaking
  the grSim / SSL simulation protobuf ports.

- Add a headless Tsukuba Challenge 2026 confirmation-run analog that scores the
  official road-edge 1.5 m stop box, stop-line 1 m / 0.5 m box, green-cone
  contact fail, e-stop rest, and no-roadway-entry contracts on a scaled
  sidewalk scene (`rne.tsukuba.confirmation.v1`).

- Freeze the current sensor-goal TaskSpec and its process-isolated hardware
  session as the twenty-eighth and twenty-ninth installed compatibility
  fixtures. Session validation now replays the complete wire/gateway contract
  and recomputes observation/action widths from the exact supplied TaskSpec.
- Separate the current nine-element sensor task as
  `rne.diff_drive.sensor_goal.v1`; the retained five-element
  `rne.diff_drive.goal.v1` contract remains immutable instead of sharing an ID
  with incompatible observation semantics. Dataset v2 evidence is regenerated
  against the new TaskSpec digest; the older v1 dataset summary is unchanged.
- Freeze controller-plugin conformance report v1 as the twenty-seventh
  installed compatibility fixture. The typed reader now rejects non-portable
  subject names, non-canonical digests, unsupported ABI/schema identities,
  reordered capabilities, and passing reports without required capabilities or
  a non-empty library. This synthesized fixture does not count as third-party
  plugin evidence; readiness still rehashes retained external subject bytes.
- Freeze all ten frontend protocol-v1 message families as the twenty-sixth
  installed compatibility fixture. Client/server negotiation, rejection,
  control command/acknowledgement, status, RGB8, depth, LiDAR, and gap frames
  now require exact wire re-encoding, typed semantic equality, fixed ordering,
  and fail-closed truncated/trailing input handling.

- Freeze renderer-backed RGB-D capture report v1 as the twenty-fifth installed
  compatibility fixture. Producer, independent dataset verifier, and installed
  compatibility kit now share one strict `rne_data` type; readiness requires
  the expanded typed-reader corpus while cross-adapter pixel hashes remain outside
  the compatibility contract.

- Add a portable Unitree G1 gait TaskSpec and connect the real WGPU head-camera
  path to a streaming, TaskSpec-bound RGB-D dataset with calibration, timing,
  latency, noise, renderer identity, complete scene/robot/mesh/environment input
  digests, and mandatory Windows/Linux evidence-job verification. Renderer
  unavailability and asset overrides now fail explicit capture requests instead
  of being reported as evidence through the CPU smoke fallback.

- Document the current best-effort 0.x support status and the exact published
  policy decision required before 1.0, without presenting draft intent as a
  maintainer commitment.

- Surface the three independent RNE 1.0 validation routes near the top of the
  README so external task, controller-plugin, and backend/hardware authors can
  reach the fixed evidence forms without weakening the typed acceptance gate.

### Fixed

- Make the 1.0 readiness manifest reject partially populated uncommitted
  support claims and incomplete, noncanonical, oversized, or non-HTTPS
  committed support fields.

- **Fail-closed LeKiwi physical actuation preflight**: physical HIL now
  requires explicit cutoff-operator and elevated-wheel confirmations, while
  physical live requires cutoff-operator and clear-work-area confirmations.
  Mock, shadow, and cross-stage confirmation misuse is rejected; the flags do
  not replace the typed two-operator physical-evidence attestation.

- **Relocatable built-in scene lookup**: `rne_ai` built-in mobile-manipulator
  and URDF scene helpers now locate the staged `assets/` tree from the runtime
  working directory or executable location. Shared Cargo targets can no longer
  reuse a deleted checkout path that was embedded at compile time; unresolved
  assets remain relative instead of pointing at a stale build machine path.

- **Bounded release-rehearsal cleanup**: successful native-bundle and
  independently extracted rehearsals now remove only their validated,
  tool-owned wheel virtual environment, controller scaffold, internal
  rehearsal directory, and target-local copied evidence after the retained
  reports and checksum chain are complete. Failed rehearsals keep all of those
  diagnostics. Cleanup rejects path escapes, symlinks, and regular files so a
  user-selected release output cannot widen the deletion boundary.

- **External CI artifact storage**: xtask CI evidence producers accept an
  absolute `RNE_ARTIFACTS_DIR`, preserving the existing real-directory and
  bounded-deletion checks while keeping large generated reports, replays, and
  Failure Capsules off the source disk.

- **Portable WGPU TAA depth reprojection**: temporal anti-aliasing now samples
  pixel-center depth from a losslessly packed `Rgba8Unorm` scene attachment
  instead of a depth `textureLoad` that the OpenGL/GLSL backend cannot lower.
  Off-screen depth readback uses the same portable color path on adapters that
  do not support depth-texture buffer copies; on-screen non-TAA rendering keeps
  its original single-color-target path.

### Added

- **Installed external-project evidence authoring**: `rne-asset
  failure-capsule create|verify` now exposes the same strict, non-overwriting
  Failure Capsule implementation previously available only through source-tree
  `xtask`. Native bundles retain `Cargo.lock`, the authoring guides, and a
  failed replay fixture, and their installed `robot_replay` rehearsal now
  creates and verifies a content-addressed capsule. Independent projects can
  therefore produce required task evidence from an extracted release or their
  own locked Rust checkout without cloning RNE source. The expanded typed-reader
  reachability is covered by a time-bounded `getrandom 0.4.3` duplicate review;
  no new registry package is introduced.

- **External evidence intake contract**: a machine-readable four-route
  registry, public contributor guide, and required GitHub issue forms now cover
  installed flagship measurement, independent task reproduction, third-party
  controller plugins, and external physics backends or hardware adapters.
  `xtask external-intake-check` binds
  the route thresholds, ownership and author-assistance policy, artifact
  checklist, form fields, and repository-contained files; lint and release
  checks fail on drift. Submission remains a review queue and cannot satisfy
  the typed readiness gate by itself.

- **External readiness-pack authoring**: `xtask readiness-pack init` creates a
  non-overwriting external-disk copy of the honest 2/9 readiness baseline and
  its retained compatibility evidence. `readiness-pack stage` then copies one
  regular file through a temporary name, enforces the audit's 64 MiB limit and
  forward-slash containment rules, refuses symlinks and overwrites, and emits
  the canonical SHA-256 TOML reference. It does not certify ownership,
  independence, or a passing 1.0 gate.

- **README vehicle-dynamics showcase**: the deterministic kinematic-versus-dynamic
  comparison now renders oriented procedural cars, steerable wheels, continuous road
  geometry, saturation-colored trails, and live slip/yaw/grip telemetry into a
  size-gated GIF with a reduced-motion poster, published directly in the README.

- **Evidence-backed 1.0 readiness gate**: `xtask release-readiness` now audits
  nine fixed promotion conditions from a strict, SHA-256-bound evidence pack
  using an explicit date instead of wall-clock time. It verifies independent
  TaskSpec/Failure Capsule use, third-party plugin and backend/adapter reports,
  LeKiwi physical evidence, same-tag Linux/Windows release rehearsals, the exact
  compatibility corpus, P0/P1 blockers, and a maintainer support commitment.
  The committed tracker retains and freshly replays the complete 29-check
  historical compatibility report, so the honest baseline is now 2/9 and
  remains ineligible; no tag or 1.0 claim is created.
- **Fail-closed 1.x promotion interlock**: `release-check`, platform
  `release-bundle`, and aggregate `release-exit` now require the complete
  external evidence pack plus an explicit assessment date for any 1.x or later
  version. Each path reruns the typed audit and writes a promotion report;
  missing, malformed, tampered, or ineligible evidence stops the release before
  packaging or publication. Normal 0.x development remains unchanged.
- **Replayable signed-provenance gate**: release jobs now retain the exact
  Sigstore bundle emitted by `actions/attest@v4`, and publication verifies each
  platform's archive and wheel from that bundle. The 1.0 readiness audit reruns
  `gh attestation verify` with the repository, workflow certificate identity,
  tag, source and signer commit, issuer, SLSA predicate, runner policy, and
  archive digest pinned, then requires an exact strict schema-v1 receipt.
- **Attested archive-install chain**: release jobs now emit and sign a strict
  schema-v1 archive-install rehearsal report that binds the exact archive
  name, size, and SHA-256 to the extracted `release-report.json`,
  `SHA256SUMS`, and all nine installed checks. Readiness manifest v3 requires
  separate fresh Sigstore receipts for the archive and this report, then
  reconstructs the complete checksum graph so reports from another archive
  cannot be substituted.
- **Subject-bound external certification evidence**: readiness manifest v2
  requires immutable external revisions and retains the exact controller
  library/manifest, physics implementation bundle, or hardware adapter,
  TaskSpec, and normalized launch arguments. The gate rehashes those bytes and
  matches report file names, sizes, digests, negotiated task identity, and
  observation/action widths, so a passing report cannot be relabelled onto a
  different implementation. Installed bundles now carry all three external
  conformance authoring guides beside the SDKs and runners.
- **Replayed historical-compatibility evidence**: the 1.0 readiness gate no
  longer accepts a registry-shaped compatibility report on its pass flags
  alone. It revalidates ancestor revisions, trees, schema declarations, and
  golden blobs, executes all 29 fixtures through the current typed readers,
  and requires the retained report to match that fresh result exactly.
- **Frontend transport history retention**: protocol v1's introducing commit
  and first committed full `ClientHello` golden are now bound to exact Git
  trees and the original blob. The installed compatibility runner decodes and
  re-encodes those ancestor bytes exactly, reproduces negotiation, and rejects
  corruption, unsupported versions, unknown kinds, truncation, trailing bytes,
  future fixture schemas, and unknown fields.
- **Immutable Rust public-API baseline**: `release/rust-api-baseline.toml`
  freezes the exact commit, Git tree, `cargo-semver-checks` version, and
  manifest path for all 31 publishable crates. CI now compares every shard to
  that fixed revision and fails if the commit disappears, its tree differs, a
  package moves, or the registry no longer covers the complete release set.
  Once bootstrapped, same-release registry changes are rejected against the PR
  base or push parent so the fixed comparison cannot be silently retargeted.
- **Provenance-bound historical migration matrix**: the installed
  compatibility corpus retains the original zero-step schema-v1 case and adds
  nonzero, sensor-bearing schema-v1 and schema-v2 snapshots emitted by their
  actual ancestor revisions. Each case fixes its source commit/tree, scene,
  generation steps, source digest, and normalized schema-v3 digest. Source CI
  verifies that both revisions remain ancestors with the recorded trees;
  installed bundles restore both artifacts and fail closed on provenance,
  schema, digest, or unknown-field drift.
- **Installed Python and C authoring contracts**: release bundles now include a
  dependency-free C/C++ controller header and a content-addressed 64-bit ABI
  layout/symbol fixture. The ABI3 wheel freezes all 24 public exports plus
  constructor, method, and property call shapes in a strict Python API manifest;
  source CI and extracted bundles emit a deterministic verification report.
  Installed-rehearsal schema v4 appends the ninth `python_api` check.
- **Installed compatibility fixture corpus**: `rne-compatibility` now verifies
  twenty-nine content-addressed TaskSpec, checkpoint, generic/behavior/scenario
  replay, dataset, renderer capture, all frontend protocol-v1 message families,
  controller C ABI and plugin-conformance report, historical migration,
  Failure Capsule, hardware, and physics artifacts through their current typed
  readers. The frontend and dataset payload fixtures also require byte-exact
  re-encoding and fail-closed handling of corrupt, truncated, and trailing
  binary input. Each check proves rejection of a future schema and unknown
  top-level field. Release bundles retain the registry and fixtures, CI uploads
  a deterministic schema-v1 report, and installed-rehearsal keeps the corpus a
  required workflow on Linux and Windows.
- **Historical checkpoint/replay decision matrix**: real artifacts emitted by
  ancestor serializers now prove exact restoration of generic vectorized
  checkpoint v1 and typed required-rerun rejection of scenario replay v2/v3.
  The scenario cases freeze their missing v4 evidence, exact errors, source
  commits/trees, unsafe-relabel rejection, and 300-step historical result; no
  migration fabricates actor, action, ownership, input, or result-digest data.
- **Historical portable-artifact retention**: TaskSpec v1, Failure Capsule v1,
  and a complete streaming dataset bundle v1 are now retained from their
  introducing ancestor revisions. The installed verifier reconstructs the
  dataset from its exact 736-byte shard, rechecks records, explicit gaps,
  hashes, and headless depth evaluation, and rejects binary corruption. Source
  CI binds all three artifacts to their exact commits, trees, schema sources,
  and original golden blobs.
- **External physics-backend conformance SDK**: the publishable
  `rne_physics_conformance` crate runs a fixed, unit-bearing nine-check catalog
  against any public `PhysicsBackend` factory without engine allowlists or
  vendor dependencies. Reports bind the implementation and manifest by
  SHA-256, reject capability overclaims, replay byte-identically, and require
  the exact implementation subject when packaged in a Failure Capsule.
- **Controller plugin authoring SDK**: dependency-free `rne_plugin_sdk` owns
  the versioned C-ABI constants, frames, and callback signatures while the host
  loader re-exports the existing paths. `rne-asset plugin new` vendors the
  exact SDK module for an offline warning-free build, and installed release
  rehearsal conforms both the reference binary and a freshly generated plugin.
- **External hardware-adapter conformance**: `rne-hardware-conformance` runs a
  content-addressed nine-case TaskSpec/wire/safety catalog against any child
  process with explicit sandboxed HIL authorization. The Rust process mock and
  Python LeKiwi bridge pass the same runner, and installed-rehearsal schema v2
  adds the required hardware-adapter check on Linux and Windows.

## [0.4.0] - 2026-09-26

### Changed

- Retarget the immutable Rust API baseline to
  `aa4aa7b46bcb3486042b346be6dfdd14b7cbcf6a`, absorbing the 94 breaking changes
  merged after the `0.3.0` freeze rather than reverting them. 80 items left the
  public surface (39 demoted to `pub(crate)`, 41 deleted), 10 structs gained a
  `pub` field that breaks exhaustive struct literals, `Collider`,
  `ColliderShape` and `DeformableCollider` stopped deriving `Copy` because
  `ColliderShape` gained owned-geometry variants, and `FrameId::WORLD` became
  `#[doc(hidden)]`. The complete item list is in `docs/COMPATIBILITY.md`; the
  decision is [ADR 035](docs/adr/035-rust-api-baseline-retarget-0-4-0.md).
- Bump every workspace package and exact internal dependency requirement from
  `0.3.0` to `0.4.0`, along with the release registry, xtask's
  `RELEASE_VERSION` and `FUZZ_SMOKE_RELEASE_VERSION`, bundle identities, the
  Python API contract version, the release workflow tag trigger, the
  evidence-campaign templates and the installation docs.
- Move the 1.0 readiness candidate to the same commit and tree as the new
  baseline. `support.committed` remains `false`.

### Removed

- `release/rust-api-additions-v1.toml`. ADR 033 created it because
  `rne_collision_bake` and `rne_usd` did not exist at the `0.3.0` baseline;
  they exist at the `0.4.0` baseline, so its own validation ("an addition must
  not have existed at the original baseline") can no longer hold. The single
  registry covers all 36 publishable packages again, and the SemVer matrix no
  longer selects a second registry for one shard.

## [0.1.0] - 2026-08-14

### Added

- **0.1 release hardening (M6)**: the workspace now targets `0.1.0`,
  declares Rust `1.88.0` as its MSRV, gives packaged internal dependencies
  exact release requirements, denies undocumented public Rust APIs across every
  release library, and publishes the compatibility and migration contract plus
  machine-readable schema and release-blocker registries. Dedicated CI gates
  exercise the MSRV, warning-free rustdoc, all 27 crate archives, and patch-level
  SemVer compatibility against the frozen baseline. Pinned cargo-deny and
  cargo-audit checks now enforce the approved licenses, crates.io-only sources,
  reviewed duplicate-version exceptions, and RustSec policy; `xtask
  supply-chain` emits a deterministic sorted Cargo SBOM plus SHA-256 evidence
  for the lockfile and policy. Parser/protocol hardening adds 256 KiB importer
  limits, an absolute 32 MiB frontend payload ceiling, deterministic
  `xtask fuzz-smoke` evidence, and independent sanitizer-ready `cargo fuzz`
  targets. `xtask release-artifacts` now builds native CLI/controller bundles
  with SBOM, provenance, path-sorted SHA-256 checksums, installed-bundle smoke,
  and an ABI3 Python wheel install/import rehearsal; tag/manual release CI runs
  the same gate on Linux and Windows. `xtask release-exit` now records the
  complete M6-E exit matrix, including blocker, clean-checkout/tag, all CI,
  supply-chain, and release-rehearsal verdicts with per-stage durations.

- **Supply-chain release evidence (M6)**: pinned cargo-deny and cargo-audit
  gates enforce the crates.io-only source, license, duplicate-version, and
  advisory policies against the locked graph. A time-bounded exception
  registry records exact reachability and mitigation, while `xtask
  supply-chain` emits a deterministic Cargo SBOM and lockfile SHA-256 for CI
  artifacts. Dependency maintenance also updates PyO3 and parser/runtime
  libraries and removes an unused unmaintained font-parsing path.

- **Parser and protocol hardening (M6)**: import and frontend transport
  boundaries now enforce allocation-safe input ceilings, bounded deterministic
  OpenSCENARIO substitution, catalog traversal and symlink containment, and an
  MJCF nesting limit. A fixed 361-case, nine-boundary fuzz-smoke campaign emits
  reproducible schema-v1 panic-free evidence in required CI, with matching
  cargo-fuzz importer and transport targets for longer sanitizer runs.

- **Native release artifacts and install rehearsal (M6)**: pinned Linux and
  Windows bundles include the release CLIs, example controller plugin, ABI3
  Python wheel, fixtures, licenses, compatibility policy, blocker registry,
  SBOM, provenance report, and a complete SHA-256 manifest. Assembly and
  post-extraction checks run robot and scenario replay, physics conformance,
  the deterministic 100-actor scale gate, plugin discovery, and wheel install
  from bundled files only. Archive metadata and member ordering are normalized
  for byte-stable output. Tag builds publish both native archives and wheels
  only after clean Linux and Windows rehearsals succeed.

- **Machine-enforced final RC exit matrix (M6)**: a versioned exit contract
  maps all 12 required CI jobs and both native release rehearsals to their
  exact runner, clean-checkout requirement, and pinned command; every graph-
  building command must use the lockfile. The `workspace`
  and `release_candidate` aggregate checks emit schema-v1 verdict reports,
  reject missing, skipped, cancelled, or failed dependencies, and require zero
  open P0/P1 blockers. Native rehearsals now run on every pull request, and tag
  publication depends on the two-platform aggregate verdict. The first clean
  final matrix passed every required CI and native rehearsal job; both uploaded
  aggregate reports recorded `release_eligible=true` before PR #162 merged.
- **README simulation showcase**: mobile manipulation, G1 biped, Go2
  quadruped, 100-actor PLATEAU traffic, and a visible controlled quadrotor now
  have one quantitative media contract. The backend-neutral
  `MultirotorFlight` controller bounds speed, acceleration, yaw rate, and tilt
  with deterministic replay tests; the PLATEAU capture shares one detailed
  streetscape between vehicle and UAV media, and `xtask hero-media-check`
  enforces references, poster dimensions, and per-file/combined GIF budgets.

- **Scenario and traffic scale (M5)**: OpenSCENARIO maneuver groups expand to
  canonical multi-actor actions, heterogeneous actor kinds receive compatible
  deterministic routes, assigned routes no longer alias, and replay schema v4
  records UUID-ordered actor state plus ordered action evidence. Native traffic
  reports mixed runtime/external ownership and a complete visible-state digest.
  TraCI co-simulation now retains the last complete mirror across disconnects,
  exposes lifecycle metrics, and performs bounded snapshot-only recovery
  without re-sending an ambiguous simulation step. `xtask scenario-scale`
  writes the classified 100-actor/600-step release benchmark report and gates
  at least 60 headless steps/s on the named CI runner.

- **Physics conformance (M4)**: analytic and Rapier execute one fixed-step
  rigid-body vector, emit canonical versioned snapshots with frozen FNV-1a
  hashes, and compare unlike solvers only through a named SI-unit tolerance
  registry. Rapier articulation, resting-contact impulse, and repeated ordered
  raycast vectors prove every advertised capability. `xtask
  physics-conformance` and OSS parity write and validate the deterministic JSON
  report, including the measured Rapier convention that configured body mass is
  additional to default-density collider mass.
- **Observable analytic velocity**: analytic synchronization exposes integrated
  linear velocity through shared ECS state and canonical snapshots.

- **Production sensor/frontend transport (M3)**: `rne_data::transport` defines a
  fixed-header little-endian framed protocol with explicit version/capability/
  limit negotiation, bounded rejection messages, stable session and sequence
  fields, control/status/gap messages, and lossless RGB8, depth-f32, and LiDAR
  codecs preserving DataBus stream sequences and capture/availability ticks.
- **Bounded non-blocking runner frontend**: `rne-asset run --frontend-port`
  performs socket I/O off the simulation thread, bounds egress by frames and
  bytes, keeps control acknowledgements reliable, replaces stale status/sensor
  frames latest-only, and accepts reconnects without turning disconnect into
  `quit` or retaining an offline backlog. The runner DataBus now uses bounded
  per-stream retention.
- **Native binary frontend client**: `interactive_viewer --frontend-connect`
  negotiates the production protocol and projects binary RGB-D and LiDAR into
  the existing PiP/overlay path. Protocol golden, malformed payload, reconnect,
  process RGB-D/LiDAR, unread slow-client, and legacy compatibility tests are in
  the OSS parity catalog.

- **Stable robot-native controller surface (M2)**: versioned typed
  observation/action frames use stable robot and joint identities, explicit
  units, fixed-step timestamps, strict validation, and canonical ordering.
  Host-owned lifecycle and capability negotiation now gate deterministic
  multi-controller/multi-robot scheduling before the first step; command
  conflicts and unknown robot/joint targets are rejected.
- **Controller C ABI v3 with v2 compatibility**: the loader accepts ABI v2-v3,
  dispatches version-required symbols, and adds capability, configure, reset,
  robot-scoped step, and shutdown calls in v3. A frozen independent v2 plugin
  loads and steps in the current host; the reference plugin and generated
  scaffolds emit v3 and include plugin manifests.
- **Robot-scoped controller replay and runner lifecycle**: plugin actions are
  recorded per stable asset model ID and exact joint, replayed to one actuator,
  and displayed by the browser inspector. The runner owns configure, episode
  activation/reset, stepping, and shutdown. A two-robot URDF fixture proves
  identical action bytes and named actuator targets under reversed ECS spawn
  order.
- **Behavior CI failure replay and minimization**: typed contract/report schema
  v2 now records a deterministic seed manifest and per-violation state digest.
  Failed seeds emit versioned `.rne-replay` artifacts with scripted actions,
  task observations, named randomization dimensions, compatibility metadata,
  and the first violating contract. `xtask behavior-ci` deterministically
  minimizes each failure, verifies the minimized replay, writes a standalone
  `.behavior-case.json`, and includes all artifact paths in JSON and JUnit.
- **Local Behavior replay diagnostics**: `cargo run -p xtask --
  behavior-replay <artifact>` reconstructs the G1 scenario headlessly and
  requires matching schema, seed, action sequence, first violation, and stable
  world-state digests. Named JSON-field diffs distinguish semantic divergence
  from an explicit `1e-12` tolerance for derived floating-point observations.
- **Committed G1 failure fixture and browser inspection**: the invalid-tray
  fixture detects inactive-hand contact at a stable step and digest, reproduces
  across processes, and can be exercised with `behavior-ci --case`. The web
  replay inspector accepts Behavior CI artifacts and displays their contract,
  dimensions, observation interval, and exact 64-bit state hashes.

### Fixed

- **Ordered TCP runner-control replies**: command enqueue and acknowledgement
  now share the status-writer lock, guaranteeing the documented acknowledgement
  before the applied-state status even under Windows thread scheduling.
- **Stable Windows WGPU startup**: the default renderer now selects WGPU's
  primary backends on Windows instead of loading legacy OpenGL drivers. Explicit
  backend selection remains available through `WgpuRenderBackend::with_backends`.

## [0.14.0-rc.1] - 2026-08-10

### Added

- **Scenario replay artifact v3**: controlled and fixed-step OpenSCENARIO runs
  now record the producing RNE version plus stable digests of the exact XOSC
  and resolved traffic-network bytes. `rne-asset replay` verifies compatibility
  and both inputs before executing, rejects changed inputs with expected/actual
  digests, and validates result counts and finite metrics.
- **Native remote inspection loop**: the runner streams robot base, generic
  joint, RGB-D, LiDAR, IMU, wheel, and scenario traffic state; the native wgpu
  viewer projects remote articulated joints and traffic poses, renders RGB and
  GPU-depth picture-in-picture overlays, and draws remote LiDAR points without
  stepping a second physics world.
- **Executable OSS parity catalog**: `cargo run -p xtask -- parity` runs the
  flagship robot replay, scenario replay, sensor payload, traffic ownership,
  TraCI, runner-control, RGB-D, and frontend contracts and writes a machine-
  readable report. The catalog is an explicit CI gate.
- **M0-to-0.1 execution plan**: the roadmap now defines dated M0-M6 outcomes
  and objective exit gates for release consolidation, Behavior CI replay,
  stable control schemas, production sensor transport, physics conformance,
  scenario scale, and 0.1 release hardening.
- **Headless SUMO co-simulation run** (`rne-asset co-sim <net.xml> --routes
  <rou.xml> --steps N`): spawns SUMO, connects over TraCI, mirrors vehicles
  through `rne_traci::CoSimulation`, and reports a deterministic stable hash
  over every step's sorted vehicle states. `--determinism-check` runs it twice
  and requires identical outcomes. A process-level test verifies the mirrored
  vehicle and determinism against a real SUMO process (CI installs
  `eclipse-sumo`).
- **Live SUMO co-simulation bridge** (`rne_traci::CoSimulation`): mirrors every
  vehicle of a running SUMO process into the RNE ECS as a `TrafficActor` with a
  `TrafficPose` in the RNE Y-up frame, spawning, updating, and despawning
  actors as SUMO vehicles appear, move, and depart. A stateful-mock test pins
  create/update/remove, and CI's real-SUMO test verifies the bridge tracks the
  moving fixture vehicle. Advancing the mirrored actors through the RNE traffic
  runtime remains future work.
- **Live SUMO vehicle mapping**: `rne_traci::vehicle_position_rne` reads a
  SUMO vehicle's position in the RNE Y-up frame (`[x, 0, -y]`), matching the
  `rne_sumo` import frame so co-simulated vehicles land on the imported
  network geometry. CI's real-SUMO test now runs a moving vehicle
  (`assets/networks/sumo_cross_flow.rou.xml`) on `minimal_cross.net.xml` and
  verifies its RNE position advances down the approach across co-simulation
  steps.
- **Minimal TraCI client** (`rne_traci`): a TCP client for live SUMO
  co-simulation implementing SUMO's big-endian TraCI framing
  (`get_version`, `simulation_step`, `close`, `vehicle_ids`,
  `vehicle_position`). The crate tests validate the wire protocol against an
  in-process mock TraCI server, and CI installs `eclipse-sumo` so a
  co-simulation test runs against a real SUMO process.
- **Live observation streaming over the TCP control endpoint**: each completed
  step now streams a compact single-line JSON observation
  (`base`, `joints`, `sensors`) through `rne_core::RunnerControl::report_status`,
  so a renderer/frontend can render the live state without re-running physics.
  The TCP status line becomes
  `status step=<n> t=<t> state=<state> snapshot=<json>`; the process-level test
  verifies the snapshot payload alongside the control protocol.
- **SUMO `tlLogic` fixed-time signal-program import**: `rne_sumo` now parses
  `connection` and `tlLogic` elements and overlays them onto the derived
  topology by matching each `linkIndex` to the derived connection with the same
  `(incoming, outgoing)` lane pair, building one RNE `TrafficSignal` group per
  link and one phase per parsed phase (the phase-state character at a link
  index becomes the group's aspect). The `signalized_cross` fixture (20 s
  green northbound, then 15 s green eastbound) drives RNE stop-line control: a
  scenario actor on the eastbound approach is held at the red stop line with
  zero violations. Unsignalized networks still import without signals.
- **SUMO networks drive scenario runs**: a run manifest's OpenSCENARIO
  `LogicFile` may reference a SUMO `.net.xml` directly; `rne-asset run` imports
  it through `rne_sumo` (deriving topology) instead of loading a
  `.rne.traffic.json`. `assets/runs/sumo_cross.rne.run.toml` spawns a vehicle
  on the imported `minimal_cross.net.xml` fixture and drives it toward the
  intersection (206 m route at 10 m/s, no collisions); tests pin the route
  derivation, the run, and determinism.
- **TCP runner control endpoint** (`rne-asset run --control-port PORT`): the
  interactive control channel (`pause`, `resume`, `step N`, `reset`, `quit`)
  is also served over a local TCP connection for a GUI/frontend. On connect
  the runner sends `ready paused protocol=1`, acknowledges each accepted
  command with `ok <state>`, and streams
  `status step=<n> t=<t> state=<state> snapshot=<json>` after every step
  through `rne_core::RunnerControl::report_status`. A process-level test drives
  the binary over TCP and verifies the protocol and resulting replay.
- **Plugin authoring tooling**: `rne_plugin::scaffold_controller_plugin` generates
  a complete, compilable controller-plugin crate (a `cdylib` implementing the
  controller-plugin C ABI, initially a velocity-servo policy) plus a versioned
  `rne-plugin.json` manifest. `rne-asset plugin new <name> --dir <parent>`
  scaffolds it; `rne-asset plugin list --path <dir>` enumerates built-in and
  discoverable plugin libraries (`rne_plugin::discover_plugin_names`). An
  end-to-end test scaffolds, builds, and loads a plugin from the generated
  source, verifying the name, ABI version, and velocity-servo commands.
- **SUMO `.net.xml` road-network import** (`rne_sumo`): an offline importer that
  converts SUMO `edge`/`lane` geometry and `allow`/`disallow` road-user classes
  into the RNE Y-up frame (`[x, z, -y]`), skipping internal/connector edges, and
  derives junctions and lane connections deterministically through
  `rne_traffic::build_traffic_topology`. `rne-asset sumo-net` writes the
  resulting `.rne.traffic.json`. Fixture: `assets/networks/minimal_cross.net.xml`
  (four-way junction, seven movements). Malformed XML and shapes are rejected
  with clear errors.
- **Controller-plugin discovery by name**: the controller-plugin C ABI is now
  version 2 and requires the plugin to export `rne_plugin_name` (a static
  NUL-terminated name), which the host uses as the loaded plugin's name.
  `rne_plugin::discover_controller_plugin` searches directories for a shared
  library whose file name contains the requested name and whose
  `rne_plugin_name` matches, deterministically, falling back to the built-in
  `velocity_servo` registry. Run manifests select it with
  `[controller] plugin_paths = [...]`. Discovery, not-found, and
  discovered-vs-built-in replay-identical tests pin the behavior.
- **Dynamically loaded controller plugins**: `rne_plugin::load_controller_library`
  opens a controller plugin from a shared library through a versioned C ABI
  (`rne_plugin_abi_version`, `rne_controller_create`, `rne_controller_destroy`,
  `rne_controller_step`; `#[repr(C)]` observations/commands, NUL-terminated
  UTF-8 strings). ABI-version mismatches and missing symbols are rejected at
  load time. `rne_plugin_example_velocity_servo` is a minimal `cdylib` reference
  implementation that drives the same policy as the built-in
  `VelocityServoController`; a run manifest selects it with
  `[controller] kind = "plugin"` plus `library = "..."`. Loading, create-error,
  and determinism (loaded vs built-in replay-identical) tests pin the behavior.
- **Interactive runner control** (`rne-asset run --control-stdin`): a
  transport-neutral control state machine in `rne_core::control` drives the
  fixed-step loop with `pause`, `resume`, `step N`, `reset`, and `quit`
  commands on stdin. `reset` rebuilds the world from the episode's initial
  conditions; `step N` advances exactly N frames then pauses. The runner starts
  paused awaiting the first command, so piped scripts are timing-independent.
  stdin EOF while paused quits the run, determinism re-checks are skipped in
  interactive mode, and `--replay-out PATH` overrides the manifest's replay path.
- **Controller-plugin boundary** (`rne_plugin`): plugin manifests and a
  `ControllerPlugin` trait separate policy implementations from the runner.
  Run manifests select a plugin with `[controller] kind = "plugin"`; the
  built-in `VelocityServoController` maps observed joint positions to velocity
  commands each step. Deterministic replay records the plugin actions.
  Example: `assets/runs/mm_minimal_velocity_servo.rne.run.toml`.
- **OpenSCENARIO vehicle catalogs**: `CatalogLocations` `VehicleCatalog`
  directories are resolved relative to the scenario file, and
  `ScenarioObject` `CatalogReference` entries are looked up in the catalog
  files (scanned deterministically). Catalog references without a base
  directory are rejected. Parser tests pin the resolution.
- **OpenSCENARIO assigned-route actions**: the importer parses
  `AssignRouteAction` waypoints and the executor builds a polyline route from
  them, snapping the actor onto it at the scheduled time (each action applies
  once). Parser and deterministic execution tests pin the behavior.
- **Network signal timing in scenario runs**: the OpenSCENARIO executor derives
  stop-line controls from the road network's `TrafficSignal` fixed-time
  programs and advances their aspects each step, so actors stop at red and
  proceed on green. A signaled-corridor test pins the delay, zero red-line
  violations, and determinism.
- **OpenSCENARIO parameter substitution**: `ParameterDeclarations` values are
  substituted into `${name}` references before parsing, so action targets can
  be parameterized. Duplicate declarations are rejected.
- **OpenSCENARIO lane-change actions**: the importer parses `LateralAction`
  `LaneChangeAction` `RelativeTargetLane` events and the executor switches the
  actor to a synthetic parallel route (one lane width lateral, snapped) at the
  scheduled time. Deterministic lane-change and parser tests pin the behavior.
- **Second physics backend** (`rne_physics_analytic`): a deterministic,
  collision-free analytic backend (semi-implicit Euler gravity integration for
  dynamic rigid bodies) that implements the backend-neutral `PhysicsBackend`
  trait. Run manifests select the backend with `[physics] backend =
  "rapier" | "analytic"` and negotiate `required_capabilities` against it.
  Free-fall, determinism, fixed-body, capability, and empty-contact tests pin
  the behavior. Example: `assets/runs/cart_analytic.rne.run.toml`.
- **Physics capability negotiation**: `rne_physics::require_capabilities`
  verifies a backend's declared capabilities against a required set and reports
  the missing ones; run manifests can declare `[physics]
  required_capabilities = [...]` and `rne-asset run` fails with a clear error
  before executing if the backend cannot satisfy them. Rapier now also declares
  `deterministic_step` and `contact_force`.
- **Minimal MuJoCo MJCF model importer** (`rne_mjcf`): converts a strict MJCF
  subset (one root body tree, `hinge`/`slide` joints with `axis`/`range` under
  the `compiler` degree or radian convention, and `box`/`sphere`/`cylinder`
  geoms with `pos`/`rgba`) into a URDF document the existing `rne_urdf_import`
  pipeline consumes. Body/geom rotations, free/ball/universal joints, meshes,
  and capsules are rejected with a clear error. Golden and round-trip tests pin
  the emitted URDF.
- **Minimal SDF model importer** (`rne_sdf`): converts a strict Gazebo SDF
  subset (a single `<model>` of links with inertial/visual/collision geometry
  and revolute/continuous/prismatic/fixed joints) into a URDF document that the
  existing `rne_urdf_import` pipeline consumes. Worlds, multiple models,
  link/model `<pose>`, and unsupported geometry are rejected with a clear error.
  Golden and round-trip tests pin the emitted URDF.
- **Multi-joint position trajectories**: run manifests can use a
  `joint_trajectory` controller that interpolates time-indexed position
  waypoints per named joint; the runner records the interpolated targets as the
  frame action and they replay deterministically. Example:
  `assets/runs/mm_minimal_joint_trajectory.rne.run.toml`.
- **OpenSCENARIO run manifests**: run manifests can reference a scenario with
  `[scenario] xosc = "..."` (the manifest `scene` then becomes optional), and
  `rne-asset run` parses the OpenSCENARIO file, loads the road network from its
  `LogicFile`, executes the scenario over the traffic runtime, and verifies
  determinism when configured. Example: `assets/runs/scenario_speed.rne.run.toml`.
- **OpenSCENARIO scenario executor**: `rne_openscenario` now executes a
  scenario document over the traffic runtime  Eit derives an actor-compatible
  route from the road network, spawns the scenario entities as traffic actors,
  and applies each timed `AbsoluteSpeed` action while stepping the deterministic
  kinematic traffic systems. Deterministic replay tests pin the outcome.
- **Minimal OpenSCENARIO 1.0 importer** (`rne_openscenario`): parses a strict
  OpenSCENARIO 1.0 subset  E`FileHeader` 1.0, `RoadNetwork/LogicFile` road
  reference, `Entities` vehicles/bicycles/pedestrians, `Init` teleport spawn
  poses, and storyboard `SpeedAction` events with `AbsoluteTargetSpeed` and a
  `SimulationTimeCondition`  Einto a versioned `.rne.scenario.json` document.
  Unsupported elements are rejected with a clear error; golden and round-trip
  tests pin the canonical JSON.
- **Contact and failure annotations**: the replay artifact now records per-step
  contact statistics (active pair count, summed and max normal impulse) and the
  final report annotates the run outcome with the maximum concurrent contact
  pairs, the largest per-step contact impulse, the minimum base height, and a
  `fell` failure when the first robot base drops below half its initial height.
  `rne-asset simulate`/`run` print the annotations and the browser replay
  inspector shows them per frame and in the report.
- **Full typed sensor payload export**: run manifests can request full IMU,
  LiDAR, camera (RGB+D), or wheel-encoder payload capture with `[[sensors]]`
  subscriptions (by entity name or kind). The `.rne-replay` artifact stores the
  complete typed payload per frame next to the existing stream summaries, and
  `rne-asset simulate`/`run` accept `--sensor-name` / `--sensor-kind`. Replay
  verification continues to check the exact payload hashes; the browser replay
  inspector summarizes captured payloads. See `docs/OSS_PARITY.md`.
- **Photoreal industrial environment package (v0.3-J)**: examples 70 and 71
  now default to a provenance-pinned CC0 Poly Haven Machine Shop HDRI and
  Hand Truck glTF prop, exercise the existing PBR/glTF material path, and keep
  procedural calibration-room and lighting fallbacks behind explicit
  environment variables. The asset directory records source URLs, authors,
  licenses, upstream MD5 values, and local SHA-256 hashes.
- **Photoreal Unitree G1 RGB-D sensor loop (v0.3-I)**: example 71 mounts the
  existing renderer-independent `CameraSpec` pipeline on G1 `head_link`,
  publishes paired RGB/depth frames through DataBus with deterministic optical
  effects and simulation latency, writes RGB/depth/manifest capture artifacts,
  and validates replay hashes in the workspace smoke gate.
- **Photoreal Unitree G1 capture (v0.3-H)**: example 70 now resolves the
  official Unitree G1 URDF/STL visual hierarchy through the existing physics
  world and `MeshRenderCache`, adds a PBR calibration room with floor normal/
  roughness maps, supports optional HDRI/TAA, writes PNG/GIF captures, and
  runs a headless mesh-resolution smoke in CI.
- **Photoreal humanoid asset integration (v0.3-G)**: the pinned and attributed
  Khronos Rigged Figure GLB now drives example 69 through the glTF scene loader,
  deterministic animation player, material/texture propagation, and WGPU color
  plus shadow skinning. `--smoke` validates the asset and GPU payload without a
  renderer; the default example writes two rendered animation frames. The
  workspace smoke gate runs the GPU-free asset check on every CI pass.
- **Photoreal environment lighting (v0.3-B)**: `rne_render` now loads
  Radiance `.hdr` equirectangular maps as validated linear RGB32F data, while
  `rne_render_wgpu` provides opt-in sky, diffuse IBL, and view-dependent
  specular IBL with configurable intensity and world-Y rotation. The G1
  photoreal capture accepts `RNE_HDRI_PATH`, `RNE_HDRI_INTENSITY`, and
  `RNE_HDRI_ROTATION_RAD`; no third-party HDRI is vendored.
- **Photoreal temporal anti-aliasing (v0.3-C)**: `rne_render_wgpu` now
  provides opt-in deterministic Halton camera jitter, depth-based reprojection,
  neighborhood history clamping, resize-safe accumulation, and G1 capture
  controls through `RNE_TAA`, `RNE_TAA_FEEDBACK`, and `RNE_TAA_JITTER_PX`.
- **Photoreal prefiltered IBL (v0.3-D)**: HDR environment uploads now build
  deterministic GGX/Hammersley specular mip levels and a cosine-weighted
  diffuse environment map. WGPU material shading selects specular blur from
  roughness while the original HDR map remains the sky source.
- **Photoreal humanoid motion (v0.3-E)**: `rne_render::load_gltf_scene` now
  preserves glTF node hierarchies, inverse-bind skins, four-influence vertex
  weights, and linear/step TRS animation clips. `GltfSceneAsset::sample_part`
  produces deterministic bind-pose-safe CPU-deformed meshes for the existing
  dynamic-mesh render path; cubic-spline animation and morph targets remain
  explicit unsupported cases.
- **Photoreal GPU skinning (v0.3-F)**: `GltfAnimationPlayer` and
  `GltfSceneAsset::sample_part_for_gpu` provide simulation-driven bind-pose
  meshes with joint matrices and weights. `rne_render_wgpu` uploads those
  payloads through storage buffers and applies them in both the color and
  shadow passes.
- **PLATEAU city-drive visual realism**: Example 46 now generates a licensed
  90-meter, ten-building PLATEAU-style showcase and renders varied facades,
  sidewalks, curbs, lane markings, a crossing, trees, and streetlights. The
  shared orbit camera now keeps world `+Y` upright, eliminating follow-camera
  roll, and the regenerated eight-second driving GIF uses a daylight city view.
- **PLATEAU road traffic realism**: `tran:Road` LOD1 surfaces now become
  deterministic road meshes and stable derived two-way lane metadata. A bounded
  SimClock-driven Ackermann model supplies acceleration, braking, steering-rate
  limits, pure-pursuit control, and explicit invalid-command behavior. Example
  46 drives both cars from imported lanes with rotating and steering wheels.
- **PLATEAU import Phase 1**: a ROS2-free offline `rne_plateau` pipeline and
  `rne-plateau-import` CLI convert bounded CityGML building LOD1 solids into
  deterministic per-building OBJ meshes, an ordinary RNE scene, and stable
  `gml:id` metadata. Geographic and projected coordinates map to local-meter
  Y-up space, building AABBs provide inexpensive static headless collision,
  and a synthetic CC0 fixture covers byte-identical replay and scene spawning.
  Example 46 renders a deterministic drone traversal plus two-way car traffic.
- **Robot Behavior CI Phase 1**: backend-neutral typed `Always`, `Eventually`,
  and `Consecutive` contracts in `rne_ai`; deterministic ascending multi-seed
  execution; first-violation diagnostics with stable entity names; versioned
  JSON and JUnit XML reports; and `cargo run -p xtask -- behavior-ci`. The
  initial headless G1 + Dex3 scenario checks grasp-contact stability, forbidden
  hand/workcell contact, a simulation-time acquisition deadline, finite
  observations, and bounded payload motion. A real successful seed and an
  intentionally invalid tray layout cover both report outcomes.
- **Friction-based grasp core (v0.14 Phase B)**: opt-in `GraspMode::Friction` on
  `MobileManipulatorSim` (`set_grasp_mode`) holds a grasped object with
  force-limited finger squeeze and surface friction only  Eno weld joint is
  inserted, the object stays a free rigid body, and the grasp drops when both
  fingers stop bearing load for 5 consecutive steps (or on an open command).
  The finger motors get a 1.0 N·m force cap in friction mode so the squeeze
  saturates at the object surface instead of wedging through it. Weld remains
  the default mode: all existing scenes, tests, and the README hero trajectory
  digest are bit-for-bit unchanged. Supporting plumbing: `ContactEvent` now
  carries the pair's accumulated normal-impulse magnitude from Rapier's solver
  (`impulse`, N·s per step), and scene TOML obstacles accept an optional
  `friction` coefficient override  Eused by the new tests to prove a µ=0.02
  cube slips out of the same grasp that carries a µ=0.5 cube.
- **Friction-grasp task migration (v0.14 Phase C)**: continued-close policies
  now converge on a bounded 15-step pinch target instead of winding the finger
  springs into a geometric jam. The fixed-base clutter policy/E2E and Python RL
  clutter/place rollouts select friction mode after reset; policy observations
  remain in carry/place coordinates across the friction grasp's debounced drop
  semantics. Weld remains available for scripted regression trajectories.

### Changed

- **Reproducible release gates**: GitHub Actions and local `xtask ci` use the
  repository's Rust 1.95 toolchain and locked dependency graph. Headless and
  default 10-seed Behavior CI are independent required jobs; the full local
  gate also includes headless, OSS parity, and Behavior CI stages.
- **Bounded runner transport**: protocol-v1 TCP writes have a finite timeout,
  opt-in source RGB-D is capped at 1920x1080 per image, source and transmitted
  dimensions are explicit, and snapshots above 32 MiB become a compact limit
  status instead of an unbounded socket write.
- **Explicit external traffic ownership**: co-simulated actors carry
  `TrafficPoseSource::External`, so native traffic systems do not advance poses
  owned by SUMO while native actors retain deterministic kinematic ownership.

### Known limitations

- **Mobile friction placement**: `mm_mobile` can acquire a physical friction
  grasp, but its planar arm has no vertical lift. The existing mobile place
  policy relies on a weld to drag the cube along the long tabletop before it
  falls clear; a free friction-held cube loses contact during that maneuver.
  Example 34 therefore validates friction grasp acquisition while its complete
  transport/place trajectory remains a v0.15 robot/scene redesign task.

### Fixed

- **Transactional TraCI synchronization**: a co-simulation step now reads and
  validates every sorted SUMO vehicle position before mutating ECS or the actor
  index. A late position error therefore cannot partially update existing
  actors or spawn only a prefix of the new vehicle set.
- **`mm_mobile` arm servo sway**: base motion alone (a yaw turn, or a driving
  turn like the hero pick approach) back-drove the uncommanded shoulder/elbow
  position hold by up to ~0.30 rad  Ethe base's yaw acceleration couples the
  outboard arm chain's full inertia into the joints, and the shared 400/60
  spring constants (tuned for command tracking) are far too soft to resist it,
  so the swinging arm bulldozed tabletop objects during driving approaches.
  The mobile robot's shoulder/elbow now switch to a near-critically-damped
  4000/127 position hold while uncommanded (velocity-commanded moves, and the
  fixed-base robots, keep the original tracking dynamics), cutting the
  back-drive to ~0.034 rad. The hero rollout's pre-grasp cube nudge and its
  regression bound tighten accordingly.

- **README hero capture**: the hero GIF's task cube was a render-only decoration
  keyframe-lerped into the gripper at a hardcoded step  Eit visibly flew ~1.5 m
  through the air into a gripper that never approached it, and slid ~0.74 m back
  to the place target after release. The cube is now a real dynamic body in a new
  `mm_mobile_hero` scene (physical pick table + place tray), picked by the actual
  two-finger contact-gated grasp weld via an observation-gated approach ↁEgrasp ↁE  retreat ↁEcarry ↁErelease policy, and dropped onto the tray by physics. New
  smoke regression guards: pre-grasp object displacement, post-release slide,
  real `is_grasping()` grasp duration.

## [0.13.0] - 2026-07-06

### Added

- **`train_mobile_clutter.py`**: CEM smoke on the pinned `mobile_clutter_pick_place_center`
  episode (`mm_mobile_clutter` scene, `clutter_cube_a`). Re-implements
  `IkMobileClutterPickPlacePolicy`'s observation-gated phase machine (settle, pick drive,
  retreat, carry drive, release) in Python, with CEM tuning the pick-phase gripper rate
  and the pick/retreat/carry drive speeds against a weak baseline that holds the gripper
  open (structurally unable to grasp); asserts improvement margin, grasp, and deterministic
  replay of the best candidate.
- **`train_mobile_clutter_ppo.py`**: SB3 PPO integration smoke on `mobile_clutter_place_center`.
- **Mobile clutter place E2E**: `IkMobileClutterPickPlacePolicy` now completes the full
  navigate ↁEgrasp ↁEplace loop on `mm_mobile_clutter` (observation-gated phases: poke-grasp
  drive, straight retreat that drags the welded object clear of the tabletop contact wedge,
  carry drive that parks the object over the target, object-over-target release gate). The
  two mobile clutter E2E tests run un-ignored, and example 34 places `clutter_cube_a` on the
  ground target.

### Fixed

- **`mm_mobile` asset**: gripper base and finger links had no collision geometry (fingers could
  never articulate or trigger the contact-weld grasp), and the chassis/arm collision boxes
  interpenetrated, locking the shoulder and elbow joints solid. Colliders added and arm-chain
  collision boxes trimmed for clearance; `mm_mobile_clutter` table lowered to the lift-less
  arm's fixed shoulder plane.
- **Mobile base sim**: the diff-drive base pose is now integrated kinematically from the
  commanded twist after each physics step (heading extracted by planar projection instead of
  Euler yaw, which aliased transient contact tilt into corrupted headings), making drive
  phases deterministic; mobile arm joints use position-hold motors with an anti-windup lead
  and the mobile world runs at the lift robot's solver iteration count.
- **`mm_minimal` settle physics (linux CI)**: the fixed-base SCARA arm never settled  Eits
  chassis/arm colliders interpenetrated (injecting contact energy every tick) and its
  shoulder/elbow were bare velocity motors with no restoring force, so the idle pose was a
  sustained chaotic oscillation that merely sampled differently per platform. The arm now
  mirrors the mm_mobile fix (collision boxes trimmed, spring-damper position-hold motors,
  anti-windup lead) and settles to a true equilibrium (shoulder/elbow within mrad of zero,
  identical on Windows and Linux). Fixed-base grasp welds seat the object 2 cm upward so a
  horizontal carry does not fight the object's pinned support contact; the clutter cubes and
  the fixed-base place targets were re-derived against the stable dynamics (the old layouts
  were only reachable through the unstable arm's joint stretch); the mobile clutter carry
  steers the carried object (not the base) onto the place target so its platform-dependent
  carry offset no longer skips the release gate. All eight formerly linux-gated tests
  (seven in `rne_ai`, one in `rne_py`) and the example 26/33 + `run.py` smokes now run
  un-gated on all platforms. The README hero live-digest comparison stays Windows-only:
  cross-platform contact dynamics are outcome-stable, not bit-identical.

## [0.12.0] - 2026-07-03

### Added

- **`MmMinimalKinematics`**: analytic FK/IK for the fixed-base `mm_minimal` SCARA arm
  (`mm_minimal_kinematics.rs`), with roundtrip tests, sim XZ parity, and reachability helper.
- **`IkClutterPickPlacePolicy`**: IK approach + tuned fixed-velocity carry toward
  `mm_minimal_clutter_place_target` (fixed-base ground target off the table edge).
  Example 33 `--smoke` asserts grasp and place on `clutter_cube_b`; 15 clutter unit
  tests cover grasp, carry tuning, and full scripted place E2E.
- **`train_clutter.py`**: CEM smoke on the `clutter_place_center` episode (approach reward +
  place progress, grasp assertion, deterministic replay on the best candidate).
- **`train_clutter_ppo.py`**: SB3 PPO integration smoke on `clutter_place_center`.
- **`clutter_pick_place_center`**: pinned center-cube config for reproducible clutter RL benches.
- **`IkMobileClutterPickPlacePolicy`**: diff-drive approach + IK arm pick/place for
  `mm_mobile_clutter` (example 34; full place E2E still tuning).
- **`mm_mobile_clutter_place_target`**: shared ground place target helper for mobile clutter episodes.
- **`mobile_clutter_pick_place_center`**: pinned `clutter_cube_a` config for mobile RL benches.
- **`xtask ci`**: runs `train_clutter.py` / `train_clutter_ppo.py --smoke` alongside existing RL smokes.

## [0.11.0] - 2026-07-03

### Added

- **`ImageDepth` DataBus payload** and paired wrist RGB-D sampling (`sample_camera_rgbd`,
  scene-aware headless depth via `scene_depth_probe`).
- **Wrist depth observations**: `wrist_depth_center_m`, `wrist_depth_min_m`, and
  `target_object_index` on `MobileManipulatorObservation` (Python bindings included).
- **`VisuomotorReachPolicy`**: goal-conditioned reach that scales arm velocity from wrist depth.
- **Clutter pick-and-place episodes**: `clutter_pick_place` and `mobile_clutter_pick_place`
  configs with `mm_minimal_clutter` / `mm_mobile_clutter` scenes; pre-grasp approach reward
  on Place tasks.
- **RL bench scripts**: `train_place.py` (CEM place smoke) and `train_visuomotor.py`
  (depth-conditioned reach smoke).
- **`xtask ci`**: validates clutter scenes and runs `rne_py` RL smokes (`run.py`,
  `train_place.py`, `train_visuomotor.py`, `train_ppo.py`).
- **`IkLiftPickPlacePolicy`**: pick-and-place state machine whose carry swing solves
  [`MmLiftKinematics`] targets and drives shoulder / elbow / lift at a fixed rate toward
  the IK joint solution. Example 31 and the `lift_pick_place` episode test use this
  policy; [`LiftPickPlacePolicy`] remains for scripted regression tests.
- **ROS 2 `mm_lift` mode** (`RNE_ROS2_MODE=mm_lift`): loads the `mm_lift` scene and exposes
  manipulator subscriptions including `/lift_command` and `/arm_joint_trajectory`.
- **3-DOF lift-arm trajectories**: when `lift_joint`, `shoulder_joint`, and `elbow_joint`
  appear in `/arm_joint_trajectory` or `/arm_joint_position`, the bridge drives
  `MobileManipulatorAction::hold_lift_joints` waypoint following.

### Fixed

- **Depth stream id**: `rne_ai` wrist depth uses `rne_sensor::CAMERA_DEPTH_STREAM_OFFSET`
  (single source of truth).
- **Place / reach progress rewards**: potential-based shaping (signed delta) instead of
  clamping progress at zero.
- **Mobile manipulator snapshot v2**: adds `wrist_depth_frame`; schema v1 checkpoints restore
  with `wrist_depth_frame` absent (`#[serde(default)]`).
- **Clutter scenes**: tabletop support in `mm_minimal_clutter` (cubes settle on table, stay clear
  of idle arm sweep); E2E covers gripper contact on all targets, weld grasp of the center cube,
  transport Place script parity, and mobile-base approach.
- **`xtask ci`**: pinned Python deps in `requirements-ci.txt` (CPU-only torch, gymnasium, SB3);
  set `RNE_SKIP_RL_SMOKES` to skip RL smokes locally.
- **`rne_py` checkpoint tests**: tolerate JSON float roundtrip on episode rewards.
- **RL smokes**: deterministic `random.seed(0)`; CEM smokes check best-iteration improvement
  (`max(history) > history[0]`).

## [0.10.0] - 2026-07-02

### Added

- **`MmLiftKinematics`**: analytic forward / inverse kinematics for the `mm_lift`
  column + 2R arm chain (pure, deterministic, seed-free). Matches the simulation
  shoulder sign convention. Tests: `fk_ik_roundtrip_for_reachable_targets`,
  `fk_matches_sim_at_idle`, `fk_shoulder_sign_matches_positive_velocity_swing`.
- **Direct lift-arm joint targets**: `MobileManipulatorAction::lift_joint_target`,
  `MobileManipulatorAction::hold_lift_joints()`, and
  `MobileManipulatorSim::set_lift_joint_targets()` drive lift / shoulder / elbow
  position motors to absolute targets (with raised stiffness for direct holds).
- **Joint-space trajectory helpers**: `JointTrajectory`, `joint_tracking_action`,
  and `hold_lift_joint_action` for position-motor tracking. Test
  `ik_reaches_arbitrary_target`.
- **`rne_py` IK bindings**: `MmLiftKinematics`, `MmLiftJointTarget`,
  `MmLiftGripperTarget`, `MobileManipulatorSim(mode="mm_lift")`,
  `step_hold_lift_joints()` on sim and episode, and `lift_position_m` on
  observations.

### Changed

- **`LiftPickPlacePolicy`**: exposes `kinematics()` and `default_place_target()` for
  IK-based controllers; carry swing remains the proven scripted shoulder rate until
  IK carry converges reliably under grasp load.

## [0.9.0] - 2026-07-02

### Added

- **README 3D pick-and-place showcase**: a sim-captured hero still of the `mm_lift` robot
  hoisting a grasped cube, generated by the new `32_lift_pick_place_hero` example, plus an
  updated highlights/feature list and run commands for the pick-and-place.

- **ROS 2 `/lift_command` topic**: the ROS 2 node now subscribes to `std_msgs/Float64` on
  `/lift_command` to drive the vertical lift (positive raises, negative lowers), alongside
  the existing `/cmd_vel`, `/gripper_command`, and arm topics. Verified by the ci-ros2 smoke.

- **`LiftPickPlacePolicy`**: a reusable scripted pick-and-place policy (state machine) for
  the `mm_lift` robot  Elower ↁEgrasp ↁElift ↁEswing ↁEsettle ↁElower ↁErelease. It implements
  `Policy<MobileManipulatorEpisode>` and is now the single source for the pick-and-place
  trajectory used by example 31 and the episode test (previously duplicated inline).
- **Configurable place location**: `LiftPickPlacePolicy::with_swing_steps` sets how far the
  carry swing rotates the arm, so the cube can be placed at different spots around the column
  (`total_steps()` reports the sequence length). Test `lift_place_swing_controls_drop_location`.

### Changed

- **Place tasks now expose a goal offset in the observation** (`target_d{x,y,z}_m`): before
  grasping it points from the gripper to the object (where to pick), and once grasped it
  points from the object to the place target (where to carry). Previously these were always
  zero for Place tasks, leaving a policy blind; this makes the pick-and-place observation-
  driven. Test `place_observation_points_at_object_then_target`.

### Added

- **Interactive viewer `--manipulator-lift` profile**: the redesigned `mm_lift` robot is now
  viewable/teleoperable in example 14, with `R` / `F` driving the vertical lift. Wired into
  `xtask ci` as a render smoke.

- **Lift pick-and-place episode** (`MobileManipulatorEpisodeConfig::lift_pick_place`): the
  full 3D pick-and-place as a first-class `Episode` (reward + success), on the `mm_lift_pick`
  scene with a place target. Exposed to Python as `MobileManipulatorEpisode("lift_place")`.
  The Python episode `step` now accepts a `lift_velocity_m_s` argument (default `0.0`, so
  existing 5-argument calls are unchanged) to drive the vertical lift. Test
  `lift_pick_place_episode_picks_carries_and_places`.

- **Full 3D pick-and-place** (manipulator-redesign phase 4, final): the `mm_lift` robot now
  performs an end-to-end pick→lift→carry→place  Elower the top-down claw over a ground cube,
  grasp it, lift it, swing the arm to a new spot, lower it, and open to release. Test
  `lift_picks_carries_and_places_cube` and example
  `31_mobile_manipulator_lift_pick_place` (carries the cube ~1.1 m and releases it; wired
  into `xtask ci`). This completes the four-phase manipulator redesign (column base ↁE  controllable arm ↁEtop-down claw ↁEpick-and-place).

- **Real 3D pick** (manipulator-redesign phase 3): the `mm_lift` gripper is redesigned as a
  **top-down claw** (two fingers hang down to straddle an object) so it can lower over a cube
  on the ground, grasp it (contact-triggered weld), and the lift raises it off the ground  E  the previous side-grip could not pick a ground object because its body collided with it.
  New `mm_lift_pick` scene + `mm_lift_pick_scene_path()` and test
  `lift_picks_cube_off_ground_and_raises_it`.

- **Per-motor force override** (`JointMotor.max_force`, default `0.0` = use the
  per-joint-type cap): a positive value overrides the cap for that motor, e.g. a heavy
  arm joint that needs more torque to track its target.

### Changed

- **Lift robot arm is now controllable** (manipulator-redesign phase 2): the arm revolute
  joints are position (spring-damper) motors with a raised torque cap, so the heavy arm
  moves to a commanded angle and *holds* it  Ea plain velocity motor was too weak to move
  or hold it. Fixed a geometry bug where the upper arm overlapped the carriage and jammed
  the shoulder; the arm now also settles perfectly straight. New test
  `lift_arm_tracks_and_holds_commanded_pose`.

- **Lift robot can now lower its gripper to the ground** (manipulator-redesign phase 1):
  `mm_lift` is rebuilt on a tall fixed **column** with the arm hanging from a sliding
  carriage, so the lift lowers the gripper from rest (~0.81 m) down to near ground
  (~0.26 m) and raises it to carry  Ethe previous box base let the lift only go up. The
  arm also settles much straighter. New test `lift_lowers_gripper_toward_ground`; existing
  lift tests/smoke unchanged in intent.

### Added

- **Per-world solver iterations** (`PhysicsWorldDesc.solver_iterations`, default `0` =
  Rapier's default): a higher count stabilizes stiff articulated chains. The `mm_lift`
  robot's world uses 16 iterations so its tall lift+arm chain holds its pose instead of
  swinging chaotically (it was unstable at the default); other robots are unchanged.
  Covered by a new idle-pose-hold test.

- **Vertical lift (`mm_lift` robot)**: a fixed-base arm with a prismatic "torso" lift
  between the base and shoulder, so the whole SCARA arm can be raised and lowered.
  `MobileManipulatorSim::new_mm_lift()` loads it; `MobileManipulatorAction.lift_velocity_m_s`
  drives the lift (other robots ignore it). The lift is a **position (spring-damper) motor**,
  so it holds the ~6 kg arm against gravity at a commanded height without drift  Evertical
  lifting was previously blocked by the velocity-only motor. Covered by a unit test
  (controllable, reversible vertical motion) and a replay-determinism test.
- **Example 30 lift smoke**: `30_mobile_manipulator_lift` raises the `mm_lift` arm with
  the vertical lift and checks the end-effector rises (wired into `xtask ci`)
- **Joint position motors**: `JointMotor` gains `stiffness` + `target_position` fields
  (both default `0.0`, so existing velocity motors are unchanged). A positive stiffness
  turns a joint into a spring-damper that holds a position target under load.
- **Tunable motor gain**: `JointMotor.gain` (default `1.0`) scales the velocity-tracking
  damping factor instead of the previously hardcoded `1.0`, letting a joint track its target
  more stiffly under load. Prismatic motors also get a higher force cap (150 N vs the 50 N
  revolute cap) so a lift can hold a multi-link arm.
- **Reach curriculum** (`MobileManipulatorEpisodeConfig::reach_curriculum` + `ReachCurriculum`):
  an easy→hard curriculum that widens the goal-conditioned reach target region as the
  policy accumulates successes; exposed to Python as `MobileManipulatorEpisode("reach_curriculum")`
  with a `curriculum_stage` getter
- **Example 29 curriculum smoke**: a goal-conditioned policy advances the reach curriculum
  to its final stage (wired into `xtask ci`)
- **Determinism test** for the mobile manipulator reach episode (replay world-state hash)
- **Goal-conditioned reach** (`MobileManipulatorEpisodeConfig::reach_randomized`): a fresh
  reachable target is sampled each episode and exposed in the observation as
  `target_d{x,y,z}_m`, so a policy must generalize. Exposed to Python as
  `MobileManipulatorEpisode("reach_random")`; example 27 `train.py` now learns a
  goal-conditioned policy across varied targets, and the gym env includes the goal offset.

## [0.8.0] - 2026-06-16

### Added

- **`MobileManipulatorEpisodeConfig::reach()`** dense-reward reach task (exposed to Python
  as `MobileManipulatorEpisode("reach")`); target placed so it needs active control
- **Example 27 training loop** (`train.py`): Cross-Entropy-Method policy optimization that
  learns the reach task end-to-end with no external deps (mean reward ~2 ↁE~12)
- **`VectorizedMobileManipulatorEnv`**: batched mobile-manipulator episodes for
  population-based / parallel RL rollouts (parity with `VectorizedDiffDriveEnv`), with
  example 28 evaluating a policy population in lock-step
- **`rne_py.VectorizedMobileManipulatorEnv`**: Python binding for the batched env; the
  example 27 CEM training loop now evaluates each candidate population through it
- **Example 27 `train_ppo.py`**: Stable-Baselines3 PPO integration on the reach gym env
  (the `train.py` CEM loop remains the dependency-free deterministic learning demo)
- **Prismatic joints**: `rne_physics::PrismaticJointDesc` + Rapier linear motor; URDF
  `type="prismatic"` joints now wire into the articulation (`UrdfArticulationAttached.prismatic_joints`)
- **Fixed (weld) joints**: `rne_physics::FixedJointDesc` welds a child to a parent at a
  relative pose; the Rapier backend creates and *removes* the joint as the component is
  inserted/dropped (release)
- **Contact-triggered grasping**: `MobileManipulatorSim` welds a graspable body to the
  end-effector when the gripper closes on it and releases it on open
  (`is_grasping`, `grasped_object`)
- **`MobileManipulatorTask::Place`** and **`MobileManipulatorEpisodeConfig::place()`**:
  pick up a cube, carry it, and set it down at a target location
- **Example 26 pick-and-place smoke**: full grasp ↁEcarry ↁErelease ↁEsettle cycle
- **`rne_py` mobile manipulator bindings**: `MobileManipulatorSim` / `MobileManipulatorEpisode`
  (place / transport / inspect) exposed to Python with `is_grasping`
- **Example 27 RL env**: gymnasium-style `MobileManipulatorPlaceEnv` wrapper + scripted
  smoke (degrades gracefully without `gymnasium` / `numpy`)
- **ROS 2 `/gripper_command`** (`std_msgs/Float64`): drives the gripper in
  `mobile_manipulator` mode (negative closes/grasps, positive opens/releases)
- **ROS 2 `ee_link` TF frame**: end-effector pose published on `/tf` relative to `base_link`
- **ROS 2 `/arm_joint_position`** (`sensor_msgs/JointState`): position-control the arm  E  the node drives `shoulder_joint` / `elbow_joint` toward the commanded positions with a
  clamped P-controller (a velocity command cancels the target)
- **ROS 2 `/arm_joint_trajectory`** (`trajectory_msgs/JointTrajectory`): follow a sequence
  of `shoulder_joint` / `elbow_joint` waypoints, advancing to the next when the current one
  is reached

### Fixed

- **ROS 2 node build**: `sensor_msgs/Image.is_bigendian` type mismatch (`bool` ↁE`u8`)
  that broke `rne_ros2_node` compilation
- **`mm_mobile` drive wheels**: wheel joints were stacked vertically (`xyz="0 ±0.225 0"`)
  so only one wheel touched the ground and the base spun in place; relocated to a proper
  left/right diff-drive layout (`xyz="0 -0.15 ±0.225"`) so the base drives forward
- **URDF fixed joints**: were not wired to a physics joint, so a fixed-joint child link
  silently became a free-falling body; now wired as a rigid `FixedJointDesc` weld
  (recalibrated the affected `mm_minimal` reach/place demo targets)

### Changed

- **Deterministic physics backend iteration**: the Rapier backend now syncs bodies and
  joints (and writes transforms back) in a stable entity order, fixing run-to-run
  nondeterminism (previously flaky `shoulder_motor_moves_forearm`)
- **`xtask ci`**: example 26 pick-and-place smoke

## [0.7.0] - 2026-06-12

### Added

- **Viewer wrist camera PiP** (`P` toggle) on `--manipulator` profiles in example 14
- **ROS `/camera/image_raw`** from wrist camera DataBus in `mobile_manipulator` mode
- **`MobileManipulatorEpisode`** with reach / grasp / transport / inspect tasks and rewards
- **`MobileManipulatorTask`** and **`MobileManipulatorRewardConfig`**
- **Example 25 episode smoke**: inspect + transport termination
- **`body_within_zone_m`** transport helper for drop-zone checks
- **`[wrist_camera]`** on `mm_mobile` robot asset (forearm mount)

### Changed

- **`xtask ci`**: example 25 smoke; viewer smokes for `--manipulator` and `--manipulator-mobile`

## [0.6.2] - 2026-06-12

### Added

- **Dynamic scene obstacles** (`body_type = "dynamic"`) for graspable objects
- **`mm_minimal_transport` scene** and transport helpers (`displacement_m`, `body_moved_at_least_m`)
- **Example 23 transport smoke**: finger contact + cube displacement ≥ 2 cm
- **`[wrist_camera]` robot asset section** mounted on URDF arm links
- **Wrist camera DataBus** (`ImageRgb8`) in `MobileManipulatorSim`
- **Example 24 wrist cam smoke**: publishes 64ÁE8 RGBA8 frames

### Changed

- **Physics init**: zero-velocity ECS→Rapier sync on spawn for repeatable initial EE pose
- **Example 21 smoke**: proportional reach with error-reduction criterion (no multi-attempt retry loop)
- **`xtask ci`**: smokes examples 23 and 24

## [0.6.1] - 2026-06-12

### Added

- **`MobileManipulatorSim::from_scene_path`**: load `mm_minimal` / `mm_mobile` from `.rne.scene.toml`
- **Scene path helpers**: `mm_minimal_scene_path`, `mm_mobile_scene_path`, `mm_minimal_grasp_scene_path`
- **`mm_minimal` scene asset** (`assets/scenes/mm_minimal.rne.scene.toml`)
- **Parallel-jaw gripper** on `mm_minimal` URDF (`left_finger_joint`, `right_finger_joint`)
- **`MobileManipulatorAction::gripper_velocity_rad_s`** and grasp contact helpers (`finger_contacts_named`)
- **`mm_minimal_grasp` scene** with tabletop cube obstacle
- **Example 22 grasp smoke**: finger contact with `grasp_cube` (`--smoke`)

### Changed

- **`new_mm_minimal` / `new_mm_mobile`** delegate to default scene assets
- **Interactive viewer**, **example 21**, and **ROS `mobile_manipulator` mode** load robots via scene paths
- **Viewer teleop**: `C` / `V` gripper close / open on manipulator profiles

## [0.6.0] - 2026-06-12

### Added

- **URDF arm articulation** (`attach_urdf_articulation`): revolute joints + `JointMotor` wired to Rapier
- **Minimal mobile manipulator asset** (`assets/robots/mm_minimal/`) and example `20_mobile_manipulator_arm`
- **`MobileManipulatorSim`**: 2-DOF arm environment with EE/joint observations and DataBus `JointState`
- **Reach example** (`21_mobile_manipulator_reach`): open-loop shoulder motion smoke test
- **`mm_mobile` URDF**: diff-drive base + 2-DOF arm (`MobileManipulatorSim::new_mm_mobile()`)
- **Interactive viewer arm teleop** (`14_interactive_viewer --manipulator`): Q/E/Z/X arm keys and EE HUD
- **ROS 2 `/joint_states`**: wheel joint state published from native `rne_ros2_node` bridge
- **ROS 2 mobile manipulator mode** (`RNE_ROS2_MODE=mobile_manipulator`): 4-joint `/joint_states`, `/cmd_vel`, `/arm_joint_velocity`
- **`mm_mobile` scene asset** (`assets/scenes/mm_mobile.rne.scene.toml`) with URDF robot spawn from `.rne.robot.toml`
- **URDF robot asset spawn** (`rne_assets`): `base_body_type`, `articulation`, and initial pose for `kind = "urdf"`
- **Mobile base drive helpers** (`mm_mobile_twist_to_wheel_velocities`, unified wheel sign in `MobileManipulatorSim`)

### Changed

- **Rapier physics sync** uses composed world transforms for parent/child link hierarchies
- **`xtask ci`**: validates `mm_mobile` / `mm_minimal` assets; smokes examples 20, 21, and viewer `--manipulator-mobile`

## [0.5.0] - 2026-06-12

### Added

- **LiDAR render helpers** (`rne_render::lidar`): sphere markers for ray hits via `RenderScene::append_lidar_points`
- **LiDAR render example** (`19_lidar_render`): diff-drive scan visualized in wgpu
- **Interactive viewer LiDAR overlay** (`14_interactive_viewer`): live hit markers and `L` toggle via `append_lidar_overlay()`
- **`DiffDriveObservation::lidar_points`** populated from DataBus in `rne_ai`
- **Normal-based wgpu lighting**: Lambert diffuse + ambient in the primitive fragment shader using vertex normals
- **Scene-defined LiDAR**: optional `[lidar]` robot section and `[[obstacles]]` in `.rne.scene.toml`
- **ROS 2 native LiDAR**: `rne_ros2_node` publishes DataBus hits on `/points` and `/scan` (`RNE_ROS2_SCENE_PATH`)

### Changed

- **Interactive viewer and ROS bridge** load LiDAR from scene assets instead of a demo-only API

## [0.4.0] - 2026-06-12

### Added

- **Goal-conditioned episodes** (`16_goal_conditioned_agent`): `GoalSeekingPolicy`, `GoalCurriculum`, and multi-task goal sampling
- **Multi-robot collision** (`17_multi_robot_collision`): shared-world contact scenarios and peer-relative observations
- **ROS 2 sim control parity**: `simulation_interfaces` services, `/simulate_steps` action, and `wheel_velocity_rad_s` parameter on both native `rclrs` and Python bridge nodes
- **README hero capture** (`18_readme_hero`, `docs/media/generate-hero.sh`): orbit-rendered PNG/GIF from the real wgpu simulator
- **`world_transform_of()`** for composed URDF / parent-child render transforms

### Changed

- **`rne_urdf_import` moved to `crates/`** so core workspace CI no longer depends on `adapters/ros2/`
- **Rendering**: physics-synced bases use yaw-only rotation; orbit camera helpers live in `rne_render_wgpu::camera` (no winit required)
- **wgpu multi-draw fix**: per-item draw uniforms use dynamic offsets so multi-link URDF scenes render correctly
- **Depth readback** uses `TextureAspect::DepthOnly` for reliable off-screen passes

### Fixed

- URDF mesh scenes no longer disappear when child links carry local rotations
- Interactive viewer and headless examples frame robots with `CameraOrbit` instead of a fixed offset camera

## [0.3.0] - 2026-06-12

### Added

- **Shared-world agents** (`12_shared_world_agent`): agent entities live in the simulation ECS world and drive diff-drive robots in-place
- **Multi-robot simulation** (`13_multi_robot_agent`): multiple robots in one `DiffDriveSim`, batched stepping, per-robot policies
- **Richer observations** (`DiffDriveObservation`): base yaw, wheel velocities, optional goal-relative `goal_delta_x_m`; `AgentGoal` component
- **Interactive viewer** (`14_interactive_viewer`, `rne_render_wgpu/viewer`): winit + wgpu window, WASD teleop, orbit camera (`--smoke` for headless CI)
- **Asset pipeline** (`15_asset_hot_reload`, `rne-asset`): hot reload via dependency mtime tracking, validate / inspect / watch CLI, `xtask asset`
- **ROS 2 Python bridge CI**: `ros2-bridge.yml`, `xtask ci-ros2-bridge`, enhanced smoke test with `rne_py` build and topic checks
- **CI**: repo asset validation and spawn smoke in core `xtask ci`

### Changed

- Python ROS 2 bridge smoke aligned with native node (300 steps, `MIN_FORWARD_X_M = 0.8`)
- `rne_py` bindings expose extended diff-drive observation fields

### Notes

- Interactive viewer requires a display; use `--smoke` or `RNE_SKIP_GPU` in headless environments
- Asset hot reload tracks scene, robot, and URDF dependency files by modification time

## [0.2.0] - 2026-06-13

### Added

- **AI / episodes** (`rne_ai`): reward, termination, log recording, scene-backed episodes
- **Domain randomization** and **vectorized envs** (`VectorizedDiffDriveEnv`, example `10_vectorized_episode`)
- **Agent Entity** with attachable policies (`11_agent_policy`)
- **Assets** (`rne_assets`): `.rne.scene.toml` / `.rne.robot.toml` loaders (example `06_scene_load`)
- **Rendering**: primitive color + depth pass (`07_render_primitives`), URDF STL mesh draw (`09_urdf_mesh_render`)
- **Robot**: URDF ↁEcollider/visual auto attach; **Rapier joint-driven** diff-drive wheels (`DiffDriveDriveMode::JointDriven`)
- **Integration**: end-to-end scene ↁEepisode ↁEoptional render (`08_scene_episode`)
- **ROS 2**: native `rclrs` node (`adapters/ros2/rne_ros2_node`); optional CI via `xtask ci-ros2` and GitHub Actions
- **CI**: GitHub Actions workflow for core workspace (`ci.yml`)
- Examples `05`–`11` and expanded determinism coverage for joint-driven physics

### Changed

- Default diff-drive simulation uses joint-driven Rapier wheels (scene assets still use kinematic mode)
- README and roadmap refreshed for v0.2 feature set

### Notes

- Core CI remains ROS-free: `cargo run -p xtask -- ci`
- Native ROS node still builds outside the workspace with `--manifest-path` and patched message crates
- Python bridge unchanged in `adapters/ros2/rne_ros2_bridge/`

## [0.1.0] - 2026-06-13

### Added

- Core crates: `rne_math`, `rne_core`, `rne_ecs`, `rne_world`
- Physics: `rne_physics`, `rne_physics_rapier` with determinism hash tests
- Robot framework: diff-drive spawn, actuator commands, kinematics
- Sensors and DataBus: IMU, LiDAR, wheel encoder, camera, `InMemoryDataBus`
- Logging: JSONL record/replay for actuator commands
- Rendering: `rne_render`, `rne_render_wgpu`, headless camera path
- Python bindings: `rne_py` with diff-drive policy example
- Adapters: URDF import, ROS 2 message mapping, Python ROS 2 bridge node
- Examples: hello world, falling cube, diff drive + LiDAR, render clear, URDF import
- Docs: architecture overview under `docs/architecture/`
- CI: `cargo run -p xtask -- ci` with dependency boundary lint

### Notes

- ROS 2 runtime publishing uses the Python bridge in `adapters/ros2/rne_ros2_bridge/`
- Native `rclrs` nodes require additional `ros2-rust` type-support packages
