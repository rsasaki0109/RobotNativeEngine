- `web/lidar_sim` can run your own estimator in place of RKO-LIO: the page
  sends each scan and its IMU samples to a local program over a WebSocket, waits
  for the pose, and measures it against the truth, which it never sends.
  `web/bridge` has the protocol, a dependency-free Python server
  (`rne_bridge.py`) and an example LiDAR-inertial odometry in numpy
  (`ndt_lio.py`).
