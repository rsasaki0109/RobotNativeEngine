- `web/vio_sim`: a **Realistic phone** preset next to the ideal rig: a phone
  MEMS IMU (scale and axis errors), calibration errors the VIO is not told
  (focal length, principal point, distortion, camera-IMU rotation and
  position, clock offset), exposure that lengthens in the dark, JPEG
  compression, frame stamp jitter and dropped frames, each also a control.
  The metrics and the benchmark report drift (final error over distance),
  and the benchmark gains four phone-preset cases.
