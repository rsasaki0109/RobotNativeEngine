- `web/vio_sim` benchmark: every case runs on three seeds and reports the
  median ATE with its range and the resets over all seeds (one seed's noise
  moved a run's ATE by up to 2 ×), in four parallel CI jobs merged by a
  report job; the IMU's noise has its own random stream, so the images'
  noise no longer depends on how far ahead the IMU is sampled.
