- Example 113: the exported accelerometer now contains the robot's own acceleration
  (up to 0.7 m/s² in the default route's turns). It wrote gravity alone, because the
  IMU was sampled without the previous velocity. Images, ground truth and gyroscope
  are unchanged; regenerate `mav0/imu0/data.csv` of older exports before judging
  visual-inertial results on them.
