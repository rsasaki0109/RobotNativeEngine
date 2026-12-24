- The LiDAR SLAM simulator's loops also correct odometry that has drifted by metres
  (`soften_odometry_to_loops`, `LIDARSLAM_REV` with lidar_slam #838). With 2 degrees of
  heading drift per 100 m added to 17 runs, the final error goes from 2.0 m to 0.10 m
  (geometric mean). Runs without added drift are unchanged.
