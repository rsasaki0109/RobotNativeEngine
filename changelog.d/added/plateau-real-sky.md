- Example 152 `--real-sky`: the robot runs in Shibuya and Nishi-Shinjuku under the IGS
  sky of 2026-11-26 with precise orbits and clocks as truth. Eight or more satellites
  are in view at 42-45 % of street points (GPS+Galileo, 7-9 % nominal) and RTK fixes
  twice as often in Shibuya; in Nishi-Shinjuku self-similar facades still cost the
  hybrid arbiter's planar LiDAR 4.6 m RMSE (1.0 m for the factor graph), while with
  `--lidar3d` both areas run at 1 cm.
