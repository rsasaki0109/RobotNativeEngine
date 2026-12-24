- Legged robot simulator: your own navigation in place of the built-in one, over the WebSocket bridge.
  A Python program gets the LiDAR's points, the IMU, the joints and a drifting odometry, and tells the
  built-in gait how to walk. `web/bridge/lidar_nav.py` is an example in numpy that climbs the stairs or takes the
  ramp. An evaluation of nine tasks in the house scores it next to RNE's by the truth, on the page and with
  `bench/run.mjs --nav`.
