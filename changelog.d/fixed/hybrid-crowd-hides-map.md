- `HybridLocalizer`: a planar LiDAR keeps the robot, or finds it again, where
  people and vehicles hide most of the map:
  `lidar_unmapped_min_explained` and `lidar_init_min_explained` drop their
  returns even when they are the majority, as long as enough others lie on
  the map and hardly any behind its surfaces.
  `gnss_reanchor_check_while_lost` holds runs of RTK fixes against the wheels
  while dead reckoning too. All are off by default. Example 152 uses them
  with the planar LiDAR, and drives on for 10 s of dead reckoning instead of
  3 s; its hybrid had lost the robot in Nishi-Shinjuku's rush hour in one run
  of three.
