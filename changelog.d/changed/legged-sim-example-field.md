- `web/bridge/lidar_nav.py`, the example of a navigation for the legged robot simulator, now crosses the field. Without walls it finds its place by the slopes of the ground, takes the gyro's
  bias off, and keeps off slopes of more than 23°. Not pushed, it arrived in 61 of 64 runs, against 22 before. After it is pushed over there, it searches its place by the shape of the ground.
