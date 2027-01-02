# Bridge for your own estimator, navigation or gait

Runs your own estimator, navigation or gait against RNE's browser simulators. The page
connects to a program on your machine over a WebSocket, sends it each frame of
sensor data, waits for the answer, and measures it against the exact truth, which
it never sends. For estimators, [`web/lidar_sim`](../lidar_sim/README.md) (a LiDAR and an IMU) and
[`web/vio_sim`](../vio_sim/README.md) (a camera and an IMU) take
a pose. For navigation, [`web/robot_sim`](../robot_sim/README.md) (a wheeled robot
in an apartment or an office) takes a speed and a turn rate; for picking and
placing it also takes where the hand goes. For walking,
[`web/legged_sim`](../legged_sim/README.md) (a Unitree Go2) takes a command for
each motor, or, from a navigation, how fast to walk where, and where the hand of its arm goes.

- `rne_bridge.py`: the server's side, in Python 3.9 or later with no
  dependencies. Run as a script, it answers every frame with the start pose: a
  check of the connection.
- `ndt_lio.py`: an example for `lidar_sim` in numpy (gyro and point-to-plane
  fitting to a voxel map).
- `msckf_vio.py`: an example for `vio_sim` in numpy (Lucas-Kanade tracks and a
  multi-state constraint Kalman filter).
- `dwa_nav.py`: an example for `robot_sim` in numpy (A* on the robot's map, a
  dynamic window, and frontiers to explore).
- `pick_place.py`: an example for `robot_sim` in numpy (finds a cube or a
  household thing in the camera images, grasps it with the arm, puts it down elsewhere,
  and tidies up; what it does not know the size of it measures, and squeezes by feel).
- `trot_gait.py`: an example for `legged_sim` in numpy (estimates its speed from
  legs and IMU, and trots with its feet beside the edges it sees).
- `fetch_nav.py`: an example for `legged_sim` with the arm in numpy (finds things with the
  depth camera on the hand, picks them up from the floor or low tables and brings them; it finds its way with `lidar_nav.py`).
- `lidar_nav.py`: an example for `legged_sim` in numpy (matches the walls, maps the
  ground's height, plans over what the robot can step on, and goes around people).
- `testing.mjs`: runs these from the simulators' tests.

## Use it

```bash
python3 -m pip install numpy
python3 web/bridge/ndt_lio.py      # for lidar_sim
python3 web/bridge/msckf_vio.py    # for vio_sim
python3 web/bridge/dwa_nav.py      # for robot_sim: navigation
python3 web/bridge/pick_place.py   # for robot_sim: pick and place
python3 web/bridge/trot_gait.py    # for legged_sim: a gait
python3 web/bridge/lidar_nav.py    # for legged_sim: navigation
python3 web/bridge/fetch_nav.py    # for legged_sim: fetching things with the arm
```

Open the [LiDAR SLAM simulator](https://rsasaki0109.github.io/RobotNativeEngine/lidar_sim/),
set **Odometry** to **Your own estimator (WebSocket)** and press **Start**; in the
[visual-inertial one](https://rsasaki0109.github.io/RobotNativeEngine/vio_sim/),
set **Estimator** to **Your own (WebSocket)**; in the
[mobile manipulator one](https://rsasaki0109.github.io/RobotNativeEngine/robot_sim/),
press **Connect** under **Your own program** and click a goal, or choose a thing
to fetch for `pick_place.py`; in the
[legged robot one](https://rsasaki0109.github.io/RobotNativeEngine/legged_sim/),
press **Connect** under **Your own program** and walk; for `lidar_nav.py` choose the
house first, and click where to go, and for `fetch_nav.py` turn on the arm too, and click a thing. The pages also offer the files for download. Run
one program at a time, or give each its own `--port`.

Your own estimator is a class with one method:

```python
import rne_bridge

class MyEstimator:
    def __init__(self, start):          # one per run
        pass
    def frame(self, frame):             # every scan or image, in order
        stamps, accel, gyro = frame.imu_array()
        points = frame.points_array()   # lidar_sim: x y z intensity tag line timestamp
        # image = frame.image_array()   # vio_sim: grey, uint8 [height, width]
        return [0, 0, 0, 0, 0, 0, 1]    # x y z qx qy qz qw, or None: no pose yet

rne_bridge.serve(MyEstimator, name="my estimator")
```

In `lidar_sim` a returned pose is the sensor's at the end of the scan
(`frame.end_ns`, the last IMU sample). For another time inside the scan, return
`(stamp_ns, pose)`. In `vio_sim` it is the camera's (x right, y down, z forward)
at the image's stamp (`frame.stamp_ns`). An exception ends the run, and the page shows its message.

What `ndt_lio.py` does at seed 1, over one lap:

| Scene, platform | Distance | ATE | Mean answer |
| --- | --- | --- | --- |
| office, handheld | 114 m | 0.086 m | 23 ms |
| warehouse, wheeled | 231 m | 0.012 m | 27 ms |
| campus, cart at 3 m/s | 327 m | 2.28 m | 22 ms |

It has no accelerometer after the start and no loop closure of its own, so it
drifts outdoors.

What `msckf_vio.py` does at seed 1, over 25 s at 320 × 240 and 30 fps, next to
the page's visloc-rs in the same scenarios. One seed each: neither column is a
ranking.

| Scene, path | ATE | visloc-rs |
| --- | --- | --- |
| room, orbit | 0.222 m | 0.071 m |
| room, walk | 0.044 m | 0.017 m |
| room, walk, realistic phone | 0.119 m | 0.108 m |
| corridor, sideways | 0.024 m | 0.047 m |
| corridor, sideways, realistic phone | 0.037 m | 0.045 m |
| corridor, forward | 0.027 m | 0.034 m |
| warehouse, aisles | 0.228 m | 0.042 m |
| street, sidewalk | 0.474 m | 0.090 m |

It takes about 50 ms a frame on one core. It has no map to come back to, and
far points outdoors fix its scale poorly.

## Browsers

An `https://` page may open `ws://` connections to `localhost` in Chrome and
Firefox. Recent Chrome versions ask first whether the page may reach devices on
your local network: allow it. Where the browser refuses, serve the page
yourself (`web/lidar_sim/README.md`, "Build and run"). An estimator on another
machine needs `--host 0.0.0.0` and, from an `https://` page, a TLS proxy in
front of it (`wss://`).

Any web page can try to reach a local port, so the server accepts only the
project's Pages site and pages served from this machine. Allow another with
`--origin https://you.github.io`. It listens on this machine only unless
`--host` says otherwise.

## Your own navigation

The same class, for `robot_sim`. Its `frame()` is called after every scan:

```python
import math
import rne_bridge

class MyNavigation:
    def __init__(self, start):          # start["base"]: footprint, speed limits
        pass
    def frame(self, frame):
        info = frame.info               # task, goal, odometry, slam_pose, command
        scan = frame.array("scan")      # 720 ranges in m, inf: no return
        grid = frame.array("map")       # int8 [rows, columns] or None: unchanged
        depth = frame.array("depth")    # [40, 64, 3] points or None: no new image
        if info["task"] != "goto":
            return None                 # stand still
        x, y, yaw = info["slam_pose"]
        dx, dy = info["goal"][0] - x, info["goal"][1] - y
        if math.hypot(dx, dy) < 0.1:
            return {"status": "done"}
        turn = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
        return (0.3 if abs(turn) < 0.3 else 0.0), 1.5 * turn   # m/s, rad/s

rne_bridge.serve(MyNavigation, name="my navigation")
```

This one drives straight at the goal and into what is in between; `dwa_nav.py`
does not. The answer can also be a dict: see the protocol. To score yours against
RNE's planners over a set of tasks, see
[the evaluation](../robot_sim/README.md#evaluate-a-navigation).

## Your own pick and place

The same class again, with the kinds of task it takes in `tasks`. The page then
gives it those, and does the others itself; without `tasks` it is a navigation
and gets `"goto"` and `"explore"`. This one lifts whatever is 55 cm in front of
the robot on a table 42 cm high:

```python
import rne_bridge

class MyPick:
    tasks = ("pick",)                   # of goto, explore, pick, place, fetch, tidy
    def __init__(self, start):          # start["arm"], start["items"], ...
        self.steps = self.run()
    def frame(self, frame):
        self.info = frame.info          # item, arm, gripper, and what a navigation gets
        self.hand = frame.array("hand") # [48, 48, 3] points or None; "hand_label": what each is
        if self.info["task"] == "idle":
            return None
        return next(self.steps, {"status": "done"})
    def run(self):                      # each yield is one answer, 0.1 s apart
        for z in (0.6, 0.55, 0.5, 0.45):
            for _ in range(10):
                yield {"hand": [0.55, 0, z], "gripper": "open"}
        for _ in range(10):
            yield {"gripper": "close"}
        for _ in range(10):
            yield {"hand": [0.55, 0, 0.6], "note": "lifting"}

rne_bridge.serve(MyPick, name="my pick")
```

A program for the arm need not navigate: while the answer has `drive_to`, the
page's own navigation drives there. Give it open floor to stand on: for a point on
a table that is not mapped yet it may look for a way round for long. The true positions of the cubes are never
sent; they have to be found in the images. `pick_place.py` does all of it.

With household things in place of the cubes, `size_m` is null: how large they are and
how they lie has to be measured in the hand camera's points. Things that are longer
than wide fit between the fingers one way only (`closing`), some are too tall or
stand too high to be taken from above (`pitch`), and some are crushed when squeezed
hard: say how hard with `grip_force_n`, by how what is held pulls at the fingers
(`pull_n`) and slides (`slid_m`). For the task `tidy`, all of `items` go within 40 cm
of `place`, on the floor. To score
yours against RNE's, see
[the evaluation](../robot_sim/README.md#evaluate-pick-and-place).

## Fetching things on legs

With *Arm on its back* and `tasks = ("goto", "fetch")`, the same class for `legged_sim` as [below](#your-own-navigation-on-legs)
also gets the depth camera on the hand and moves the arm. The page's gait walks. This one only shows how the arm moves:

```python
import rne_bridge
from lidar_nav import LidarNavigation

class MyFetching(LidarNavigation):          # which finds its way
    tasks = ("goto", "fetch")
    def go(self, info, pose, now):          # every 0.1 s, with its pose on the map
        if info["task"] != "fetch":
            return super().go(info, pose, now)
        arm = info["arm"]
        if arm["gap_m"] < 0.07 or arm["moving"]:  # 10 cm above the floor, ahead of the body's middle and past its head
            return {"hand": [0.41, 0.14, -0.23], "closing": 1.57, "gripper": "open", "note": "reaching out"}
        return {"status": "failed", "reason": "and now?"}

rne_bridge.serve(MyFetching, name="my fetching")
```

`fetch_nav.py` does the whole errand, and tidies up, in about 650 lines. Each part is a generator that yields an answer and gets the next frame:

| Part | What it does |
| --- | --- |
| `look_for` | Goes to the place, looks out for something that stands by itself on the floor (`find`), and turns round once if it sees nothing. |
| `walk_up_to` | Walks until the thing is 41 cm ahead and 14 cm to one side, past the head, or on a table straight ahead, up to 58 cm. |
| `look_for_table`, `stand_by`, `go_round` | Notices on `lidar_nav.py`'s map that the place is on a table, finds from where the arm reaches it, and goes there. |
| `take` | Looks from above, measures the thing (`Thing.box`), and closes the fingers across its narrow side. |
| `draw_back` | Straight back from a table, the arm slowly. |
| `bring` | Carries it to `to`, and notices when it has lost it. |
| `line_up` | Tidying up: gets behind the place in the row and turns to it there, so as not to step on what stands beside it. |
| `put_down` | Lowers it until the hand stays behind where it is sent: it stands on the floor. |

To try: a thing that fell over, two things side by side, or a faster way. To score yours against RNE's, see
[the evaluation](../legged_sim/README.md#evaluate-fetching).

## Your own navigation on legs

The same class, for `legged_sim`, with `tasks = ("goto",)`. The robot has to find its way
through a house on two floors, or over a field without walls, by its LiDAR. The page's gait walks it, and your program says how fast
and where:

```python
import math
import rne_bridge

class MyNavigation:
    tasks = ("goto",)                   # without it, the program is a gait
    def __init__(self, start):          # start["lidar"], start["navigation"], start["robot"]
        pass
    def frame(self, frame):             # every 0.1 s
        info = frame.info               # task, goal, later, speed, command, resets
        odometry = frame.array("odometry")   # [50, 7] x y z qx qy qz qw at every step
        points = frame.array("points")       # [m, 4] x y z in the body's frame, and which step
        if info["task"] != "goto":
            return None                 # you drive it, or it stands
        x, y, _, qx, qy, qz, qw = odometry[-1]
        yaw = math.atan2(2 * (qx * qy + qw * qz), 1 - 2 * (qy * qy + qz * qz))
        dx, dy = info["goal"][0] - x, info["goal"][1] - y
        if math.hypot(dx, dy) < 0.2:
            return {"status": "done"}
        turn = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
        return (info["speed"] if abs(turn) < 0.3 else 0), 0, 1.5 * turn   # m/s, m/s, rad/s

rne_bridge.serve(MyNavigation, name="my navigation")
```

This one walks straight into the first wall; `lidar_nav.py` does not. The odometry is made from
the legs and the IMU and drifts, by half a metre or more on a longer walk: match the walls to
correct it, or make your own from the IMU samples and the joints. The true position is never
sent, nor where people are. To score yours against RNE's, see
[the evaluation](../legged_sim/README.md#evaluate-a-navigation).

Where walls stand in fewer than a quarter of the directions, as on the field, `lidar_nav.py` goes by the ground instead: it lays each frame on the
slopes it has mapped, and closes slopes of more than 23°. It finds the gentle ways over the bank and the gully. Pushed over there, it finds
its place again by the shape of the ground, but not always.

### `lidar_nav.py`, part by part

Every 0.1 s, `LidarNavigation.frame` goes through these. Replace one and keep the rest.

| Part | What it does |
| --- | --- |
| `Movers` | Groups the points that stand up from the ground. A group that stands apart, is no larger than a person and moves is followed, with its speed. Its points go no further. |
| `Faces` | Corrects the odometry by the walls, 1 to 1.7 m up: pieces of their faces, each kept to millimetres where it was first seen. |
| `Walls` | The same walls as a blurred picture, to search its place in after a fall. |
| `Ground` | The height of the ground in 5 cm cells. What only ground is seen through now is taken off it. In the open, `lay` corrects the odometry by its slopes, and `find` searches the place on it after a fall. |
| `steady` | In the open: what the robot seems to turn while it stands still is the gyro's bias, and is taken off. |
| `find_itself` | After a fall: looks around for half a second and searches the pose around the place of the fall at which the walls fit the map. |
| `look_around`, `look_back` | The same in the open: turns to where it looked before the fall, and once round if it knows little of the ground there. Then it looks every three seconds whether what it has seen since fits better elsewhere. |
| `plan` | A* over what is low enough to step on and not too steep, around people and where they will be in a second. |
| `go` | Follows the path, slows on steps and slopes, and slows or stops for someone who would come too near. |

Constants at the top to try, with people in the house:

- `STOP_M`, `STOP_S`: how near someone may come, and how far ahead it looks. Smaller is bolder and
  faster, until it touches someone.
- `KEEP_CLEAR_M`, `KEEP_ROOM_M`: how far around people the way goes. Too large, and doorways close.
- `WORTH_M`: how long a detour it takes rather than wait.
- `PROVE_S`, `REST_S`: how long something may stand before it counts as a part of the house.

An answer takes about 12 ms on average here with three people, and up to about 100 ms when it plans. The simulation
waits for it.

## Your own gait

The same class, for `legged_sim`. This one stands, pressing back when it is
pushed down:

```python
import rne_bridge

class MyGait:
    rate_hz = 100                       # 50, 100, 125, 250 or 500 frames a second
    gets_up = False                     # True: it is asked after a fall, too
    def __init__(self, start):          # start["robot"]: joints, legs, mass, limits
        self.stand = start["robot"]["stand_q"]
    def frame(self, frame):
        info = frame.info               # command, q, dq, tau, foot_force, attitude, resets
        stamps, accel, gyro = frame.imu_array()   # since the last frame, at 500 Hz
        heights = frame.array("ground")  # around the feet, 20 times a second; else None
        return {"q": self.stand, "kp": 100, "kd": 3}

rne_bridge.serve(MyGait, name="my gait")
```

`trot_gait.py` has what a walking one needs besides: the legs' forward and
inverse kinematics, a speed estimate, the timing of the steps, and footholds chosen on the map. Your gait is never
told how fast it really goes: return its own estimate as `velocity`, and the page
draws it next to the truth. To score yours against RNE's, see
[the evaluation](../legged_sim/README.md#evaluate-a-gait). When the robot stands again after a fall, `resets` has
grown: start anew.

With `gets_up = True` your gait also gets the robot up. While `getting_up` is true it lies on the ground: roll it over and push it up.
It stands once it leans less than 26°, its body is more than 20 cm above the ground and it has kept still for 0.4 s. After 20 s
it is set on its feet. Without `gets_up` you get no frames until RNE's motion has got it up. `GetUp` in `trot_gait.py` is an example.

## Protocol, version 1

One WebSocket is one run. Text messages are JSON objects; numbers in binary
messages are little-endian.

1. Page: `{"type": "start", "protocol": "rne-estimator", "version": 1,
   "sim": "lidar_sim", ...}` with the sensors:
   - both: `frame_period_s`, and `imu` with `rate_hz` and `acceleration_unit`
     (`"g"` in `lidar_sim`, `"m/s^2"` in `vio_sim`);
   - `lidar_sim`: `lidar` (`model`, `point_step`, `fields` as in PointCloud2)
     and `lidar_to_imu` (a pose; the identity here);
   - `vio_sim`: `camera` (`width`, `height`, `fx`, `fy`, `cx`, `cy`,
     `distortion_model` `"plumb_bob"`, `distortion` as k1 k2 p1 p2; the centre
     of the first pixel is at 0, 0), `camera_to_imu` (a pose), and in `imu` the
     noise densities and bias random walks, in SI units;
   - `robot_sim`: no `imu`, but `base` (`footprint_radius_m`, `half_size_m`,
     and the limits of speed and acceleration), `scan` (`beams`,
     `angle_min_rad`, `angle_increment_rad`, `range_min_m`, `range_max_m`, and
     `to_base`, the LiDAR's x, y, yaw on the base), `depth` and `map`
     (`resolution_m`).
     For the arm: `arm` (`joints`, `limits_rad`, `max_joint_rad_s`, the lengths
     `upper_arm_m`, `forearm_m` and `hand_m`, `shoulder_in_base`, some `poses` as
     joint angles, and `carry_hand`, where the hand is in the pose `carry`),
     `gripper` (`max_gap_m`, and `force_n`, the least and the most a finger
     squeezes with), `hand_camera` (`width`, `height`, `range_max_m`), and
     `items`: each thing's `name`, main colour as `rgb`, and a cube's edge `size_m`;
     `null` for other shapes.
   - `legged_sim`: `imu` (with the noise of one sample and the standard deviation
     of the biases), `rates_hz` and `default_rate_hz`, the noise of the
     joints and feet, and `robot`: `mass_kg` and `center_of_mass` (standing),
     `joints` (the names, in the order of every list of twelve), `stand_q`,
     `torque_limit_nm`, `max_gains` (the largest `kp` and `kd`), `foot_radius_m`, and
     `legs`; and `ground`, the grid of heights: `period_s`, `cell_m`, `shape` and `first`
     (the place of its first point, ahead and to the left). Each leg has a `name`, `hip` (the hip axis' place in the body's frame),
     `thigh_offset_y` (from there to the leg's plane), the lengths `thigh` and `calf`,
     and `stand_foot`, the middle of the foot when standing. Lengths are in metres.
     For a navigation: `lidar` (`model`, `shots_per_s`, its `position` on the body and
     `tilt_rad`, forward, `range_m`, `range_noise_m`) and `navigation` (`frame_period_s`, `steps`
     of the physics in one frame, `max_command`, and `max_step_m`, the highest step RNE's
     navigation lets the built-in gait take).
     With the arm on, `arm`: its `joints` and their `limits_rad`, `max_joint_rad_s`, the `shoulder`'s place on the
     body, the lengths `upper_arm_m`, `forearm_m` and `hand_m` (from the wrist to the point between the pads),
     `fingers_past_hand_m` (how far the fingers reach past that point), the joint angles
     `stowed` (folded) and `carry` (holding something high before the head), `max_gap_m`, `finger_force_n`, and
     `camera` (`width`, `height`, `fx`, `fy`, `range_m`, `range_noise_m`: in metres, and for the square
     of each metre away; `period_s`, and `on_hand`, its place from the hand's last joint).
2. Estimator: `{"type": "ready", "protocol": "rne-estimator", "version": 1,
   "name": "my estimator"}`. Take as long as you need. For `robot_sim`, `tasks`
   lists the kinds of task it takes, `["goto", "explore"]` if left out. For
   `legged_sim`, `tasks` with `"goto"` makes it a navigation, which fetches things too with `["goto", "fetch"]`; without `tasks` it is a gait, whose
   `rate_hz` is one of `rates_hz`, and which gets the robot up after a fall if `gets_up` is `true`.
3. For each frame, the page sends a binary message (below) and waits for one
   answer: `{"type": "result", "seq": 12, "pose": [x, y, z, qx, qy, qz, qw]}`.
   `pose` is `null` while there is none. `stamp_ns` is optional: in `lidar_sim`
   it must lie in the scan and after the last one, in `vio_sim` it must be the
   image's. For `robot_sim` the answer has, instead of a six-axis pose, any of:
   - `command`: `[speed, turn rate]` in m/s and rad/s until the next frame;
     without it the base stops. It is cut to the base's limits, and the speeds
     ramp to it.
   - `status`: `"driving"` (the default), `"done"` or `"failed"`, with a `reason`.
     After the last two the base stands still until the next task.
   - `path`: `[[x, y], ...]`, up to 2000 points, to draw.
   - `pose`: `[x, y, yaw]`, your own estimate, to draw and measure.
   - `drive_to`: `[x, y, yaw]` or `[x, y]` in the map frame, or `"explore"`: the
     page's navigation drives there in place of `command`, for as long as every
     answer has it. How it goes is in the next frame's `drive`. To try the same
     place again, leave it out of one answer.
   - `note`: a text the page shows during a pick, place, fetch or tidying up.

   And from a program that takes a task for the arm (from others it is an error):
   - `hand`: `[x, y, z, yaw]`, where the point between the fingertips goes, in the
     base's frame with z above the floor. The hand points straight down, turned to
     take a cube turned by `yaw`; without `yaw` it does not turn. Out of reach, the
     arm stays, and `reachable` is false.
   - `closing`: with `hand`, in place of its `yaw`: the direction in rad, about z in
     the base's frame, along which the fingers close. (A cube's `yaw` may put them
     on either pair of its sides.)
   - `pitch`: with `hand`, in place of both: the hand points outwards from the
     turret, so many rad below the horizontal, and its fingers close level. 0 is
     level, for taking something from the side.
   - `arm`: the five joint angles in rad, in place of `hand`.
   - `gripper`: `"open"` or `"close"`.
   - `grip_force_n`: how hard each finger squeezes, in N, within the gripper's
     `force_n`. A new pick starts with the most.

   All of these last until changed. The joints go to their goals at up to
   `max_joint_rad_s`, not in a straight line: for one, move `hand` a few
   centimetres a frame.

   For `legged_sim` a gait's answer has the motors' commands. Each motor gives
   `kp (q - angle) + kd (dq - rate) + tau` within its limit until the next answer,
   evaluated at every physics step (500 Hz):
   - `q`: twelve joint angles in rad. Without it the page's own program stands; while it is to get up, the joints are limp.
   - `kp` and `kd`: needed with `q`, in N·m/rad and N·m·s/rad, up to 500 and 20.
   - `dq` in rad/s and `tau` in N·m: zero if left out.
   - `velocity`: `[forward, left]` in m/s, your own estimate, to draw.

   All but `q` and `velocity` are one number for all joints, or twelve.

   A navigation in `legged_sim` answers with any of `command`, `[forward, left, turn rate]`, and
   `status`, `reason`, `path` and `pose` as in `robot_sim`. The command is cut to
   `max_command`, and the gait ramps to it. One that takes the task `"fetch"` too may add, during that
   task (from others the first five are an error):
   - `hand`: `[x, y, z]`, where the point between the finger pads goes, in the body's frame at the frame's
     moment. From then on the hand keeps to that place, by the odometry, while the body sways or walks.
     Out of reach, the arm stays where it is, and `reachable` is false.
   - `pitch`: with `hand`: how far the hand points down from forward, in rad. Without it, straight down.
   - `closing`: with `hand`: the horizontal direction along which the fingers close, in rad from
     forward to the left. Without it the last joint stays at 0.
   - `arm`: the five joint angles in rad, in place of `hand`, cut to their limits.
   - `gripper`: `"open"` or `"close"`. Closing, the fingers squeeze what is between them.
   - `note`: a text the page shows.

   These last until changed: `hand` with its `pitch` and `closing`, or `arm`, whichever came last. The
   joints turn at up to `max_joint_rad_s` and all arrive together.
4. Page: `{"type": "end"}`, then it closes. The estimator can stop a run with
   `{"type": "error", "message": "..."}`.

| Offset | Type | Frame message |
| --- | --- | --- |
| 0 | 4 bytes | `RNEF` |
| 4 | u16 | version, 1 |
| 6 | u16 | kind: 1, LiDAR and IMU; 2, camera and IMU; 3, robot |
| 8 | u32 | `seq`: 0, 1, 2… |
| 12 | u32 | the image's width; the length *j* of the JSON part of kind 3; 0 for a scan |
| 16 | i64 | the frame's stamp in ns: a scan's first firing, the middle of an image's exposure, the moment of kind 3 |
| 24 | u32 | IMU samples, *n*; 0 in `robot_sim` |
| 28 | u32 | points, pixels, or bytes of kind 3, *m* |
| 32 | *n* × 56 bytes | i64 stamp in ns; f64 × 3 acceleration (g or m/s²); f64 × 3 angular velocity in rad/s |
| 32 + 56 *n* | *m* bytes | kind 2: the image, grey, row by row |
| 32 + 56 *n* | *m* × 26 bytes | kind 1: `livox_ros_driver2`'s points: f32 x y z intensity; u8 tag, line; f64 absolute time in ns |
| 32 + 56 *n* | *j* bytes | kind 3: a JSON object (below) |
| 32 + 56 *n* + *j* | *m* − *j* bytes | kind 3: the arrays it lists, one after the other, without padding |


The JSON object of kind 3 in `robot_sim`:

| Key | |
| --- | --- |
| `task` | `"goto"`, `"explore"`, `"pick"`, `"place"`, `"fetch"` (pick and place), `"tidy"`, or `"idle"`: nothing to do, or not one of your `tasks` |
| `task_id` | grows with each task given, so the same goal twice is seen as two |
| `goal` | `[x, y]`, or `null` |
| `odometry` | `[x, y, yaw]` from the wheels and the gyro; it drifts |
| `slam_pose` | `[x, y, yaw]` as the page's SLAM has it |
| `command` | `[speed, turn rate]` the base is ramped to now |
| `drive` | `null` without a `drive_to`, else `{"state"}`: `"driving"`, `"done"`, or `"failed"` with a `reason` |
| `item` | for the arm: the name of the thing to pick, or `null` |
| `items` | for `tidy`: the names of all the things to bring to `place` |
| `place` | for the arm: `[x, y]` to put it down at, or `null` |
| `arm` | for the arm: `joints` and their `goal` in rad, `hand` (`[x, y, z]`, as in the answer), `reachable` |
| `gripper` | for the arm: `closing`, `gap_m` between the fingers, `force_n` each may squeeze with, and what their pads feel of the thing between them: `pull_n`, how hard it pulls along them, and `slid_m`, how far it has slid in all |
| `arrays` | `[{"name", "dtype", "shape"}, ...]`, dtypes as numpy writes them, row by row |
| `map_origin` | with a `map`: x, y, yaw of the outer corner of its first cell |

- `scan` (`<f4`, `[720]`): in every frame, from straight behind and
  counter-clockwise; infinite for no return.
- `depth` (`<f4`, `[40, 64, 3]`): when there is a new image (5 Hz), its points in
  the base's frame, z above the floor; NaN for no return.
- `depth_rgb` (`|u1`, `[40, 64, 3]`), `hand` (`<f4`, `[48, 48, 3]`) and `hand_rgb`
  (`|u1`, `[48, 48, 3]`): for the arm, with every `depth`. The colours of its
  pixels, and the hand camera's points and colours, also in the base's frame. The
  colours are what a camera sees: in the light, tinted by the lamps, with noise, and with
  the things' markings. Compare them with some tolerance, or use the labels.
- `depth_label` (`|u1`, `[40, 64]`) and `hand_label` (`|u1`, `[48, 48]`): for the arm, with
  the images. What RNE's detector takes each pixel for: 0 for nothing to pick
  up, 1 and up for the `items` of the start message in their order, 254 for something
  small it is not sure of, and 255 for what the hand holds. It can be wrong. A program that
  has its own detector leaves them alone.
- `map` (`|i1`, `[rows, columns]`): when it has changed, at most twice a second.
  0 free, 100 occupied, -1 unknown, as a ROS `OccupancyGrid`; rows go up in y. The
  page's SLAM with the depth camera's obstacles on top, but without things lower
  than 6 cm, such as a cube on the floor: take those from `depth`. People walking
  by are on it while the LiDAR sees them, and may stay on it for a while after.

And in `legged_sim`, whose joints go front left, front right, rear left, rear right,
and in each leg hip, thigh, calf:

| Key | |
| --- | --- |
| `command` | the speed asked for: `[forward, left, turn]` in m/s and rad/s, turning left positive |
| `q`, `dq`, `tau` | the joints' angles in rad, rates in rad/s, and torques in N·m |
| `foot_force` | how hard the ground presses on each foot, in N |
| `attitude` | the IMU's own estimate as x, y, z, w: takes the body's frame to one with z up. It drifts, its heading most |
| `getting_up` | whether it lies after a fall and is to get up; only ever true with `gets_up` |
| `resets` | how often the robot got up or was set back on its feet |
| `arrays` | `[{"name", "dtype", "shape"}]` for `ground` in the first frame and then when `ground`'s `period_s` have passed since the last; otherwise empty |

- `ground` (`<f4`, `shape` as in the start message): the ground around the feet as the LiDAR has
  seen it, up to now. Point *i*, *j* is `first` + `cell_m` · [*i*, *j*] ahead of and to the left of the
  body's origin; the grid turns with the body's heading and is level. The value is the ground's height
  above the body's origin in metres (below it, so negative), NaN where nothing was seen: the LiDAR does not see below the
  robot, so before the first steps that is all of it. An edge is smeared over a
  cell or two, and the whole can be off by a few centimetres: fit it to the feet that stand. It does not
  come while the page's *Look at the ground ahead* is off.

A navigation in `legged_sim` gets these instead:

| Key | |
| --- | --- |
| `task` | `"goto"`, `"fetch"` (only if it is one of your `tasks`), or `"idle"`: nothing to do |
| `task_id` | grows with each task given |
| `goal` | `[x, y]`, or `null`. To fetch: where the thing is said to stand; it may be up to 30 cm from there, on the floor or on a low table |
| `to` | `[x, y]`, only to fetch: where to put it |
| `row` | only when tidying up, during `"fetch"`: `facing_rad` (which way to face as you put the thing down), `done` (`[x, y]` of each place in the row where a thing stands already) and `others` (where the things still to come are said to stand, up to 30 cm off). Better not walk over these, nor bring one of `done` again |
| `arm` | with the arm on: `q` (its five joint angles), `hand` (`[x, y, z]`, the point between the pads, in the body's frame), `sent` (where the motors are sent to now, likewise: `hand` stays above it when something is under the hand), `gap_m` between the fingers, `moving` (it is still on its way), `reachable`, and `depth_row` |
| `later` | `[[x, y], ...]`: where it goes after that on a round, to plan ahead. Each becomes the `goal` of a task of its own once you say `done` or `failed` |
| `speed` | how fast to go, in m/s |
| `command` | `[forward, left, turn rate]` the gait follows now |
| `resets` | how often the robot got up or was set back on its feet. The map frame stays, and so do the goals. The odometry follows by the IMU how the robot fell and slid, to a few decimetres as a rule and at times worse, so find it on your map |
| `arrays` | `[{"name", "dtype", "shape"}, ...]`, as in `robot_sim` |

- `odometry` (`<f8`, `[n, 7]`): the body's x y z qx qy qz qw at each of the frame's *n* IMU
  samples, from the legs and the IMU. It drifts.
- `q`, `dq` (`<f4`, `[n, 12]`) and `foot_force` (`<f4`, `[n, 4]`): as above, at each of them.
- `points` (`<f4`, `[m, 4]`): the LiDAR's returns, x y z in the body's frame at the moment of
  the shot, and the row of the arrays above that this moment has. With something in the hand, some are of that.
- `depth` (`<f4`, `[72, 96, 3]`): during the task `"fetch"`, when there is a new picture (5 Hz): the point that each pixel
  of the camera on the hand sees, x y z in the body's frame at the moment of the arrays' row
  `depth_row`; NaN where it sees nothing within its range.

A fetch is over when you say `done`, with the thing standing at `to` and the fingers open, or
`failed`. After a fall it comes again as a new task, with the same places. If the fingers still hold
the thing `gap_m` tells; otherwise it lies near where the robot fell. The third fall ends it.

Tidying up is one fetch after the other, each a new task with its own `to` in the row, 28 cm from the next. One that ends with
`failed` comes once more after the others.

While the robot lies on the ground or is off the course, no frames are sent.

- Frames of reference, `legged_sim`: the body's is x forward, y left, z up; the IMU is
  at its origin. At rest and level it measures +9.81 m/s² along z.
  A navigation's goal, odometry, path and pose are in a map frame with z up, which starts on the
  ground below the body where the program took over, with x along its heading.
- Clock, `legged_sim`: from 0. Each frame has every IMU sample since the last. A navigation's
  come every 0.1 s. Latency: none.
- Frames of reference, `robot_sim`: the base's is x forward, y left, its origin on
  the floor. Poses, goals and the map are in the map frame, which is the base's
  at the start.
- Clock, `robot_sim`: from 0. A frame every 0.1 s, just after a scan. Latency: none.
- Clock, `lidar_sim`: absolute, from 1 700 000 000 s. IMU at 200 Hz, frames at
  10 Hz, each with every IMU sample up to its end. Latency: none.
- Clock, `vio_sim`: from 1 s. IMU at 240 Hz, frames at the page's rate, each with
  every IMU sample up to just past its stamp. A dropped image is not sent; its
  IMU samples come with the next one. Latency: none.
- Frames of reference, `lidar_sim`: the points and the IMU share the sensor's
  frame (x forward, y left, z up). A pose takes the sensor's frame to your map.
- Frames of reference, `vio_sim`: the camera's is x right, y down, z forward. The
  IMU's is x right, y up, z backwards. A pose takes the camera's to your map.
- Your map needs z up. In `vio_sim` nothing else about it matters. In
  `lidar_sim` it should start at the first sensor pose, levelled with gravity (z up)
  and with zero yaw, as RKO-LIO's does: the page draws it through the start
  pose. The ATE is taken after the best yaw and translation, so only the levelling
  affects it.
- For the initialization, the platform stands still for the first 1.5 s in
  `lidar_sim`, and a scripted camera for the first 1 s in `vio_sim`.
- Noise and biases: seeded, as in each simulator's README. The same settings
  and seed send the same bytes.
