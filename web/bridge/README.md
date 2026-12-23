# Estimator bridge

Runs your own estimator against RNE's browser simulators. The page connects to
a program on your machine over a WebSocket, sends it each frame of sensor data,
waits for the pose, and measures it against the exact truth, which it never
sends. [`web/lidar_sim`](../lidar_sim/README.md) supports it.

- `rne_bridge.py`: the server's side, in Python 3.9 or later with no
  dependencies. Run as a script, it answers every frame with the start pose: a
  check of the connection.
- `ndt_lio.py`: an example estimator in numpy (gyro and point-to-plane fitting
  to a voxel map).

## Use it

```bash
python3 -m pip install numpy
python3 web/bridge/ndt_lio.py
```

Open the [LiDAR SLAM simulator](https://rsasaki0109.github.io/RobotNativeEngine/lidar_sim/),
set **Odometry** to **Your own estimator (WebSocket)** and press **Start**. The
page also offers both files for download.

Your own estimator is a class with one method:

```python
import rne_bridge

class MyEstimator:
    def __init__(self, start):          # one per run
        pass
    def frame(self, frame):             # every 0.1 s of simulated time
        stamps, accel_g, gyro = frame.imu_array()
        points = frame.points_array()   # x y z intensity tag line timestamp
        return [0, 0, 0, 0, 0, 0, 1]    # x y z qx qy qz qw, or None: no pose yet

rne_bridge.serve(MyEstimator, name="my estimator")
```

A returned pose is that of the sensor at the end of the frame (`frame.end_ns`,
the last IMU sample). For another time inside the frame, return
`(stamp_ns, pose)`. An exception ends the run, and the page shows its message.

What the example does at seed 1, over one lap:

| Scene, platform | Distance | ATE | Mean answer |
| --- | --- | --- | --- |
| office, handheld | 114 m | 0.086 m | 23 ms |
| warehouse, wheeled | 231 m | 0.012 m | 27 ms |
| campus, cart at 3 m/s | 327 m | 2.28 m | 22 ms |

It has no accelerometer after the start and no loop closure of its own, so it
drifts outdoors.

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

## Protocol, version 1

One WebSocket is one run. Text messages are JSON objects; numbers in binary
messages are little-endian.

1. Page: `{"type": "start", "protocol": "rne-estimator", "version": 1,
   "sim": "lidar_sim", ...}` with the sensors: `frame_period_s`, `lidar`
   (`model`, `point_step`, `fields` as in PointCloud2), `imu` (`rate_hz`,
   `acceleration_unit`) and `lidar_to_imu` (a pose; the identity here).
2. Estimator: `{"type": "ready", "protocol": "rne-estimator", "version": 1,
   "name": "my estimator"}`. Take as long as you need.
3. For each frame, the page sends a binary message (below) and waits for one
   answer: `{"type": "result", "seq": 12, "pose": [x, y, z, qx, qy, qz, qw]}`.
   `pose` is `null` while there is none. `stamp_ns` is optional; it must lie in
   the frame and after the last one.
4. Page: `{"type": "end"}`, then it closes. The estimator can stop a run with
   `{"type": "error", "message": "..."}`.

| Offset | Type | Frame message |
| --- | --- | --- |
| 0 | 4 bytes | `RNEF` |
| 4 | u16 | version, 1 |
| 6 | u16 | kind: 1, LiDAR and IMU |
| 8 | u32 | `seq`: 0, 1, 2… |
| 12 | u32 | reserved, 0 |
| 16 | i64 | the frame's stamp in ns: its first firing |
| 24 | u32 | IMU samples, *n* |
| 28 | u32 | points, *m* |
| 32 | *n* × 56 bytes | i64 stamp in ns; f64 × 3 acceleration in g; f64 × 3 angular velocity in rad/s |
| 32 + 56 *n* | *m* × 26 bytes | `livox_ros_driver2`'s points: f32 x y z intensity; u8 tag, line; f64 absolute time in ns |

- Clock: absolute, from 1 700 000 000 s. IMU at 200 Hz, frames at 10 Hz, each
  with every IMU sample up to its end. Latency: none.
- Frames of reference: the points and the IMU share the sensor's frame (x
  forward, y left, z up). A pose takes the sensor's frame to your map.
- Your map should start at the first sensor pose, levelled with gravity (z up)
  and with zero yaw, as RKO-LIO's does: the page draws it through the start
  pose. The ATE is taken after the best yaw and translation, so only the levelling
  affects it.
- The platform stands still for the first 1.5 s, for the initialization.
- Noise and biases: seeded, as in `web/lidar_sim/README.md`. The same settings
  and seed send the same bytes.
