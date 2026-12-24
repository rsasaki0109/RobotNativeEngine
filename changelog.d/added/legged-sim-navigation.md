- Legged robot simulator: a house on two floors through which the Go2 finds its own way with a
  LiDAR. It locates itself by its legs, IMU and the walls (`rne_slam`), maps the ground's height,
  and plans (`rne_nav`) over steps up to 9 cm and around anything higher, so it takes the stairs, or
  the ramp when they are too high. Click the floor or the map to send it somewhere. It
  steers the built-in gait or your own.
