- `web/lidar_sim` records a run and downloads it as a ROS 2 bag (one MCAP
  file): `/livox/lidar` PointCloud2 in `livox_ros_driver2`'s layout and
  `/livox/imu` exactly as the in-page RKO-LIO got them, the exact sensor pose
  on `/ground_truth/pose` and RKO-LIO's estimate on `/rko_lio/pose`, so any
  ROS 2 LiDAR SLAM can replay the simulator's scenes with `ros2 bag play`.
