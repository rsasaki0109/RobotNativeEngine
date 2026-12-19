- `web/vio_sim` records a run and downloads it as a EuRoC MAV dataset (ZIP):
  cam0 PNGs and imu0 readings exactly as the in-page VIO got them, exact
  ground truth for the IMU body with velocity and biases, the calibration and
  noise the VIO was told in `sensor.yaml` (the true rig in `rne_vio_sim.json`),
  and the camera's true and estimated poses as TUM files for evo. Any
  EuRoC-reading VIO or SLAM can now run on the simulator's scenes.
