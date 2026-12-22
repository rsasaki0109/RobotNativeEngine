- The LiDAR SLAM simulator's loop closures no longer spoil an accurate odometry:
  loops are refined with GICP after NDT and weighted as lidar_slam's walking
  preset does. Over 18 runs the SLAM's ATE went from 1.4 to 0.95 times the
  odometry's, and the office quadruped's from 0.161 m to 0.030 m.
