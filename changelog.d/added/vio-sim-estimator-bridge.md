- `web/vio_sim` can run your own estimator in place of visloc-rs, over the same
  local WebSocket as `web/lidar_sim`: the page sends each grey frame with its
  IMU samples and the camera's calibration, waits for the camera's pose, and
  measures it against the truth, which it never sends. `web/bridge` adds an
  example visual-inertial odometry in numpy (`msckf_vio.py`).
