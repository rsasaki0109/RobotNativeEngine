# Mobile manipulator simulator

A browser page, on Pages at
<https://rsasaki0109.github.io/RobotNativeEngine/robot_sim/>, with a wheeled
robot and an arm in a furnished apartment, simulated with Rapier physics. The
robot knows the apartment only through its own sensors. It builds its map and
localizes with RNE's 2D SLAM, plans and drives with RNE's costmaps and planners,
explores with RNE's frontier explorer, and picks things up with a gripper that
holds them by friction alone. Nothing is installed or downloaded at run time.

## What runs

Everything below is one WebAssembly module, `sim/` (Rust), in a Web Worker.
The page (`app.js`, three.js) only draws what the worker sends and passes on the
controls.

- **The world** (`sim/src/world.rs`) is a 10 × 8 m apartment with three rooms
  joined by 1.1 m doorways. The living room has a sofa, a coffee table, a TV
  stand, a bookshelf, a side table and a plant. The kitchen has a counter, a
  fridge, and a dining table on legs with two chairs. The bedroom has a bed, a
  wardrobe and a desk. There is a 1.5 kg cardboard box the robot can push, and
  four 5 cm, 200 g cubes: two on the coffee table, one on the dining table and
  one on the floor.
- **The robot** (`sim/src/robot.rs`, `sim/src/arm.rs`) is one Rapier
  multibody. It is moved only by motors, with no kinematic shortcuts:
  - **Base:** a 0.48 × 0.38 m chassis on two 8 cm wheels with a 0.44 m track,
    plus two frictionless casters. The wheels have velocity motors limited to
    12 N m.
  - **Arm:** a turret (yaw), then shoulder, elbow and wrist (pitch), then a
    wrist roll. Links are 0.40 m and 0.35 m. Each joint has a position motor
    with a torque limit, and its setpoint moves at up to 1.2 rad/s.
  - **Gripper:** two prismatic fingers with force-based motors that squeeze
    with 8 N. A cube stays in the hand only while friction holds it, so letting
    go drops it.
  - **IK:** `arm::top_down` is a closed-form solution that puts the point
    between the fingers anywhere in reach, with the hand pointing down and the
    fingers turned square to a cube.
- **The sensors** (`sim/src/sensors.rs`) are ray-cast against the physics
  colliders. They never see the robot's own links, as a real robot masks its
  own returns.
  - **2D LiDAR:** 720 beams, 360°, 8 m, 1 cm noise, 10 Hz, at 0.30 m.
  - **Depth camera:** 64 × 40 pixels, 80° × 57°, 3.5 m, 5 Hz, on the front of
    the chassis, tilted 14° down. Its noise grows with the square of range.
  - **Gyro and wheel encoders:** the gyro has a bias, and the odometry's wheel
    radii are off by +1.2 % and −0.6 %. Odometry alone drifts by tens of
    centimetres a room.
- **The autonomy** (`sim/src/autonomy.rs`) uses only those sensors. The map
  frame is where the robot started; the page draws it in the world through that
  start pose.
  - `rne_slam::Slam2d` matches a LiDAR keyframe every 0.25 m or 0.25 rad and
    closes loops.
  - A depth-camera obstacle layer marks anything between 6 cm and 1.1 m above
    the floor, and clears where the floor is seen. It exists because the
    LiDAR's plane passes under table tops and chair seats, which would catch
    the arm.
  - `rne_nav` builds a costmap from both. Cells closer than the base's 0.33 m
    radius plus a 6 cm margin are lethal.
  - A* replans every second, through unknown space when needed. When the goal
    itself is blocked, the robot goes to the nearest place it can actually
    drive to (a goal on a table or in a gap too narrow for it).
  - `DwaPlanner` (dynamic window) follows the path at up to 0.5 m/s. When it
    finds no admissible command, the robot turns towards the path, then backs
    off.
  - **Explore** asks `rne_explore`'s information-gain `Explorer` for frontiers
    until none is left.
- **The step** (`sim/src/sim.rs`): physics at 200 Hz, control at 20 Hz, LiDAR
  at 10 Hz, depth at 5 Hz. The worker runs as many steps as the chosen speed
  asks for, at most 0.1 s of simulated time per animation frame, so a slow
  device runs slower than real time instead of falling behind. Runs are
  deterministic, so the same inputs repeat exactly.

## Using it

- **Drive by hand:** W A S D or the arrow keys.
- **Click a goal:** click the floor in the 3D view or a point on the robot's
  map.
- **Explore:** map the whole apartment.
- **Arm:** Stow folds the arm over the base. Ready reaches forward. Carry
  holds the hand above the front of the base, for driving with something. The three
  sliders and *Move the hand there* place the point between the fingers in the
  base's frame, with the hand pointing down. Close and open the gripper with
  its button.
- **To pick up a cube by hand:** drive until the cube is about 0.5 m in front
  of the base. Set the sliders 10 cm above it, then at it, close the gripper,
  and raise the hand.

The table on the view compares the robot's estimate with the simulator's
ground truth: SLAM's position error, the error of odometry alone, keyframes
and loop closures, distance driven, and bumps into furniture. The map shows:

- walls and furniture from the LiDAR (SLAM);
- obstacles only the depth camera saw;
- free space, and cells too close to an obstacle for the base;
- the planned path;
- the true pose and the estimate.

The depth image is coloured by what each pixel hit and shaded by range.

## Files

- `sim/`: the standalone crate `rne_robot_sim` (Rapier 0.22 from
  `third_party/rapier3d`, `rne_slam`, `rne_nav`, `rne_explore`). It is built to
  WebAssembly by `build.sh` (wasm-bindgen, `--target no-modules`) and tested
  natively. `src/lib.rs` is the worker's API.
- `worker.js`: runs the simulation in a Web Worker and paces it.
- `app.js`, `index.html`: the page, in English and Japanese (`?lang=ja`).
- `vendor/three.js`: three.js r186 and `OrbitControls`, limited to the classes
  in `tools/three_entry.js` and bundled by `tools/make_three.sh`. MIT, see
  `vendor/three.LICENSE`.

## Build and test

```bash
web/robot_sim/build.sh                       # sim/ -> pkg/ (wasm-bindgen)
python3 -m http.server -d web 8000           # then open http://localhost:8000/robot_sim/
(cd web/robot_sim/sim && cargo test --release)
```

The tests (`sim/tests/robot_sim.rs`) check that:

- the base drives 1.2 m on its wheels on command, straight and on the floor;
- the gripper lifts the red cube off the coffee table by friction, carries it
  while the base drives, and drops it when opened;
- the robot reaches the bedroom from the living room on its own map, with
  under 10 cm of SLAM error and no bumps;
- exploration maps over 55 m² of the apartment, with no bumps;
- a run repeats exactly;
- the depth camera never sees the robot.

`build.sh` does not run wasm-opt, because binaryen 108 breaks wasm-bindgen's
externref table.

## Limits

- The robot and its sensors are generic, not a model of a product.
- The gripper and the arm are simple box links. The fingers squeeze with a
  fixed force.
- Picking things up is manual so far: the page does not yet find the cubes in
  the depth image or plan a grasp on its own.
- The world is one fixed apartment.
