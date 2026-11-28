- `rne_slam::HybridLocalizerConfig::gyro_bias_calibration` (off by default) and
  `HybridLocalizer::gyro_bias_rad_s`: wherever the estimate's heading (within 0.05 rad)
  and position are held, every 30 s the gyro's heading change is compared with the
  estimate's, and the calibrated bias is subtracted from every yaw rate. Example 152
  turns it on (its gyro reads 0.001 rad/s high) and reports the bias.
  Without GNSS, the long tunnel drops from 42 m RMSE (187 m max) to 1.5 m (3.9 m) and
  the suburb's fields from 87 m to 25 m.
