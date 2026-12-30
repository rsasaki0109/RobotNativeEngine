- The LiDAR SLAM simulator can leave out what contradicts earlier scans (`guard.js`, off by default).
  It finds spoofed directions from the scans and the odometry alone and keeps their points from the
  SLAM. In the office, a shift by 3 m then costs 0.15–0.23 m of odometry ATE, not 1.1 m.
