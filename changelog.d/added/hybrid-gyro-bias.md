- `rne_slam::HybridLocalizerConfig::gyro_bias_calibration` (off by default) and
  `HybridLocalizer::gyro_bias_rad_s`: wherever the estimate's heading (within 0.05 rad)
  and position are held, every 30 s the gyro's heading change is compared with the
  estimate's, and the calibrated bias is subtracted from every yaw rate. Example 152
  turns it on (its gyro reads 0.001 rad/s high) and reports the bias.
