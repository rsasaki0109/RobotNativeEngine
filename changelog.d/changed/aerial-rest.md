- `165_aerial_active_slam`: the drones rest on their pads for 10.1 s
  before the first image, not 0.6 s, so that visloc-rs learns the gyro's
  bias; `--time` counts from after it. In replays the heading is then at
  most 0.2 degrees off after 240 s, from up to 0.5. Needs visloc-rs's
  `variants/accurate_imu` with a 10 s average.
