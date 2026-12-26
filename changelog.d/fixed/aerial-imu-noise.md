- `165_aerial_active_slam --visloc` told visloc-rs its IMU was about 14
  times noisier than it is, by giving the noise of one sample as a
  density, and all drones the same noise. It now tells the true noise,
  rests the drones on their pads for 0.6 s before the first image and
  starts the server with `--static-hold`. The default configuration is
  visloc-rs's `variants/accurate_imu`. Replaying a flight's recording, the
  mean position error over 250 s falls from 0.44 to 0.28 m.
