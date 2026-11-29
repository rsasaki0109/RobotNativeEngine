- `rne_slam::PointCloudMatchConfig::remap_weak_ratio` (off by default): solution
  remapping for point-cloud matches. Where the scan pins the weaker horizontal direction
  less than this share of the stronger one, the match keeps the start's position along
  it and reports the variance cap there.
- `rne_slam::HybridLocalizerConfig::lidar_relocalize_yaw_gate_sigma` (off by default):
  while dead reckoning, a match that would relocalize the robot must agree with the
  estimate's heading within this many sigma.
