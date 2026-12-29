# Getting started

This tutorial takes you from `pip install` to your own robot moving in your own
room, with your own controller. Nothing here needs a GPU or ROS, and only the
step on controllers needs Rust.

| Step | You get |
| --- | --- |
| [1. Install](#1-install) | The `rne-asset` command |
| [2. Run the starter](#2-run-the-starter-project) | A robot that pushes a box into a wall |
| [3. Change something](#3-change-something) | A feel for the files |
| [4. Bring your robot](#4-bring-your-robot) | Your URDF, standing and moving |
| [5. Bring your environment](#5-bring-your-environment) | Walls and floors your robot bumps into |
| [6. Write a controller](#6-write-a-controller) | Your own code in the loop |
| [7. Train in Python](#7-train-in-python) | A policy learned on your own scene |
| [Where next](#where-next) | By goal: ROS 2, sensors, GUI |

## 1. Install

With Python 3.9 or newer, on Linux or macOS:

```bash
python3 -m venv .venv
. .venv/bin/activate
pip install rne_py
rne-asset --version       # 0.4.4 or newer
```

On Windows, in PowerShell:

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install rne_py
rne-asset --version       # 0.4.4 or newer
```

If PowerShell says that running scripts is disabled, allow it in this terminal with
`Set-ExecutionPolicy -Scope Process RemoteSigned`, then activate again.

This installs the `rne-asset` command and the `rne_py` module, ready built for
Linux (x86-64 and ARM), macOS (Apple Silicon and Intel) and Windows (x86-64).
Activate the environment again in each new terminal. On Ubuntu, `venv` comes with
`sudo apt install python3-venv`.

That is enough for every step but the [controller](#6-write-a-controller), which is
Rust code. Paths on this page that start with `assets/` or `examples/` are files in
the repository, so clone it as below or download those you want from there.

### From source

For the newest version, or to change the engine, you need
[Rust](https://rustup.rs) and a C compiler (`build-essential` on Ubuntu, the Xcode
command line tools on macOS, the Visual Studio C++ build tools on Windows).

```bash
git clone --depth 1 https://github.com/rsasaki0109/RobotNativeEngine.git
cd RobotNativeEngine
cargo install --locked --path tools/rne_asset_cli
```

The clone takes 2 GB of disk; without `--depth 1`, which leaves out the history,
it takes 3 GB. The first build takes a few minutes. If you would rather not install
anything, write `cargo run --release -p rne_asset_cli --` wherever this page says
`rne-asset`.

## 2. Run the starter project

```bash
rne-asset new my_sim
rne-asset preview my_sim/demo.rne.run.toml -o starter.png
```

`new` writes the project and checks that it simulates. `preview` draws the run
as an animated PNG; open it in a browser.

<img src="media/getting-started-starter.webp" alt="A blue two-wheeled robot drives forward, pushes an orange box and stops when the box meets a wall" width="420">

Now simulate it without drawing, which takes a fraction of a second:

```bash
rne-asset run my_sim/demo.rne.run.toml
```

It runs twice and reports `determinism: identical final report`. It also
records `my_sim/out/demo.rne-replay`, which `rne-asset replay` re-runs and
compares step by step.

## 3. Change something

| File | What it holds |
| --- | --- |
| `main.rne.scene.toml` | The world: floor, objects, environment, which robots |
| `robot.rne.robot.toml` | How the robot is placed and simulated |
| `robot/robot.urdf` | The robot itself |
| `demo.rne.run.toml` | One run: length, controller, what to record |

The world is in metres, kilograms, seconds and radians, with **+Y up**. URDF
files are +Z up; `robot.rne.robot.toml` holds the rotation between the two.

Try these, drawing the run again after each:

- **Steer.** In `demo.rne.run.toml`, give one wheel `position_rad = 30.0`
  instead of `40.0`.
- **Make the box heavy.** In `main.rne.scene.toml`, set its `mass_kg` to `20.0`.
- **See what the LiDAR sees.** The white puck is a LiDAR, and `preview` marks
  its returns with red dots. Look from behind the robot with
  `--azimuth-deg 150 --elevation-deg 50 --zoom-out 2`. Then make it 3D in
  `robot.rne.robot.toml`: add `channel_count = 16`, `min_elevation_rad = -0.4`
  and `max_elevation_rad = 0.2` under `[lidar]`.
- **Bigger wheels.** In `robot/robot.urdf`, change the wheel `radius` in both
  `<visual>` and `<collision>`. Raise `initial_translation_m` to match, or the
  robot starts inside the floor.

When an edit goes wrong, ask what broke:

```bash
rne-asset check my_sim/main.rne.scene.toml   # one second without commands
rne-asset check my_sim/demo.rne.run.toml     # the whole run, and how well joints follow
```

It also points out keys that have no effect, such as a misspelt `mass` for
`mass_kg`.

## 4. Bring your robot

```bash
rne-asset new my_robot --urdf path/to/robot.urdf
rne-asset preview my_robot/main.rne.scene.toml
```

This copies the URDF and its meshes into the project, puts the robot on the
floor, and writes a demo that swings each joint inside its limits. No robot at
hand? `assets/robots/so101/so101.urdf` in this repository is an arm:

<img src="media/getting-started-so101.webp" alt="A yellow SO-101 robot arm bending down and reaching up again inside a walled room" width="420">

`new` guesses whether the base is bolted down or free to move and says which.
Correct it with `--base fixed` or `--base mobile`.

If your model is a xacro, expand it first: `xacro robot.urdf.xacro > robot.urdf`.
If meshes are in a ROS package somewhere else, add `--package-root <dir>`.

If a link is named like a LiDAR, such as `laser_link`, the robot gets one there.
Otherwise remove the `#` from `[lidar]` and the lines below it in
`robot.rne.robot.toml`; [the keys](BRING_YOUR_ROBOT.md#lidar) set where it sits
and what it scans.

<img src="media/getting-started-lidar.webp" alt="The starter robot drives through a walled room while red dots mark where its 3D LiDAR hits the floor, the walls and a box" width="420">

Read the warnings and the `check` report. They name what is missing from the
model, such as masses or joint limits. [Bring your robot](BRING_YOUR_ROBOT.md)
explains each one, and what to do when the check fails.

## 5. Bring your environment

A room, building or terrain can be an STL, OBJ, glTF, GLB or COLLADA
`.dae` file:

```bash
rne-asset add-environment my_robot/main.rne.scene.toml room.glb
```

Robots and LiDAR rays hit the mesh's own triangles. Say so if the file is not
in metres (`--scale 0.001` for millimetres) or not the usual way up (`--up z`),
and place it with `--at X Y Z`. The command prints the size it came to, which
is the quickest way to spot a wrong unit.

No room at hand? This repository has a small lab. Give it a project of its own:

```bash
rne-asset new my_lab
rne-asset add-environment my_lab/main.rne.scene.toml assets/environments/openarm_lab/lab.glb --at 0.5 0.445 -1
rne-asset preview my_lab/demo.rne.run.toml -o lab.png
```

<img src="media/getting-started-lab.webp" alt="The starter robot pushes its box across the floor of a lab with cabinets and a workbench" width="420">

The robot stays where it was, so `--at` decides where in the room it stands. If
the preview shows no robot, it is probably behind or inside something: change
`translation_m` of the environment in `main.rne.scene.toml`, or look from
another side with `--azimuth-deg`. This lab's floor is 0.45 m below its origin.
Raising it by slightly less hides it just under the scene's own flat ground,
which the command mentions as a warning.

To do both at once: `rne-asset new my_robot --urdf robot.urdf --environment room.glb`.

## 6. Write a controller

A joint trajectory in the run file is enough for a scripted motion. For
feedback control, start from a generated plugin, a small Rust library that gets
joint states each step and returns joint velocities. Building it needs
[Rust](https://rustup.rs) and a C compiler:

```bash
rne-asset plugin new my_controller --dir my_sim
cargo build --offline --manifest-path my_sim/my_controller/Cargo.toml
```

Then replace everything from `[controller]` up to `[output]` in
`demo.rne.run.toml`:

```toml
[controller]
kind = "plugin"
plugin = "my_controller"
# .dylib on macOS; my_controller.dll on Windows
library = "my_controller/target/debug/libmy_controller.so"
joint = "left_wheel_joint"
target_rad = 6.28
gain = 2.0
max_velocity_rad_s = 4.0
```

`run`, `check` and `preview` now call your code. This one turns the left wheel
once and stops, so the robot swings around its right wheel:

```bash
rne-asset preview my_sim/demo.rne.run.toml -o controller.png
```

The control law is in `rne_controller_step_v3` in `my_controller/src/lib.rs`.
Build the plugin again after each change. The joint positions and velocities it
gets are measured, not the ones it commanded. The full interface is in the
[Plugin SDK](PLUGIN_SDK.md).

## 7. Train in Python

`rne_py` loads the same scene files. If you installed with `pip` in step 1, you
have it already. If you installed from source, build it from the clone, so that
both match:

```bash
python3 -m venv .venv
. .venv/bin/activate      # on Windows: .venv\Scripts\activate
pip install ./crates/rne_py
```

```python
import rne_py

sim = rne_py.SceneSim("my_sim/main.rne.scene.toml")  # 240 physics steps per second
print(sim.joint_names)  # ['left_wheel_joint', 'right_wheel_joint']

wheels = {"left_wheel_joint": 8.0, "right_wheel_joint": 6.0}
sim.step(velocities=wheels, steps=240)  # drive for one second
print(sim.joint_positions, sim.joint_velocities)
position, rotation = sim.body_pose("starter")  # a robot, link or object
print(position, min(sim.lidar_ranges_m()), sim.in_contact("box", "starter"))
sim.reset()
```

`step` also takes `positions=` and `efforts=`, each a dict from joint name to
value. A joint keeps its last command, so name only those you want to change. The
same commands give the same motion as `rne-asset run`, on every run.

[Example 171](../examples/171_own_scene_rl/train.py) trains the starter robot to
drive to random goals, in about a minute and without installing anything else:

```bash
python examples/171_own_scene_rl/train.py my_sim/main.rne.scene.toml
```

Without a clone, download the script first (in PowerShell, write `curl.exe`):

```bash
curl -fLO https://raw.githubusercontent.com/rsasaki0109/RobotNativeEngine/v0.4.4/examples/171_own_scene_rl/train.py
python train.py my_sim/main.rne.scene.toml
```

It goes from 0% to at least 90% of goals reached. For your robot and task, change
its `ReachGoal` class: what it commands, what it observes and what it rewards.

To see what the policy does, add `--record reach.rne-recording` to the training
command, then draw that episode:

```bash
rne-asset preview reach.rne-recording -o reach.png
```

<img src="media/getting-started-policy.webp" alt="The starter robot turns, drives past the orange box and reaches a green ball that marks its goal" width="420">

In your own script, start the episode with `sim.reset(record=True)` and end it with
`sim.save_recording("reach.rne-recording", markers=[(x, y, z)])`. The markers are
drawn as green balls. The file holds the commands, not the pictures: `preview`
simulates them again, so draw it before you change the scene, and it warns you
when the result differs.

For larger policies, `train_ppo.py` next to it turns the same class into a
Gymnasium environment and trains it with Stable-Baselines3:

```bash
pip install gymnasium stable-baselines3
python examples/171_own_scene_rl/train_ppo.py my_sim/main.rne.scene.toml
```

It runs 16 scenes at once on threads, which works because `SceneSim` lets other
Python threads run while it simulates or scans. On 4 cores that is about 2.5
times as fast as one after another, with exactly the same results.

## Where next

| I want to | Go to |
| --- | --- |
| Move joints by hand and see RGB, depth and LiDAR | [Robot workbench](ROBOT_WORKBENCH.md) (needs a GPU) |
| Look around my scene in 3D | `cargo run -p interactive_viewer --example 14_interactive_viewer -- --urdf my_robot/main.rne.scene.toml` (needs a GPU) |
| Connect ROS 2 | [ROS 2 bridge](../adapters/ros2/rne_ros2_bridge/README.md) |
| Simulate sensors | [LiDAR](LIDAR_SIMULATION.md), [camera](CAMERA_SIMULATION.md), [IMU](IMU_SIMULATION.md) |
| Embed the engine in a Rust program | [Scene assets example](../examples/06_scene_load), then the [architecture](architecture/000_overview.md) |
| See what it can do | [Demos](DEMOS.md), [examples](../examples/README.md) |

Stuck? [Open an issue](https://github.com/rsasaki0109/RobotNativeEngine/issues/new)
with the command, what it printed, and your operating system.
