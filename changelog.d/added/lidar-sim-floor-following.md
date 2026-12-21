- The LiDAR SLAM simulator's platforms follow the floor. Each IMU sample casts
  a ray down to find the floor, so a world model's ramps (up to 30°) and steps
  move the sensor up and down. A person climbs steps up to 0.2 m, the
  quadruped 0.15 m and wheels 0.05 m. Wheeled and legged platforms tilt with
  the floor under their footprint. Obstacles now count from a step above the
  local floor, using the height ranges of the model's walls in each grid cell.
  The flat scenes' results are unchanged.
