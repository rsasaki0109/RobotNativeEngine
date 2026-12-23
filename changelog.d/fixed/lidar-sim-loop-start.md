- The LiDAR SLAM simulator's loop closures between parallel aisles are no longer
  metres off (`LIDARSLAM_REV` with lidar_slam #827: a loop candidate is registered
  from the odometry's poses first). In the detailed models, the quadruped's final
  error in the parking garage goes from 0.376 m to 0.003 m, and the garage's and
  the warehouse's runs close 44 loops instead of 35.
