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
