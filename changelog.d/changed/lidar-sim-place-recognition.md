- `web/lidar_sim`: place recognition (ScanContext) is on by default, and the
  simulator builds lidar_slam 3ddfb2f, whose rotation-aware drift gate
  rejects the warehouse's look-alike aisles (SLAM ATE there 0.076 m with
  place recognition, 0.705 m before). The headless test runs as the page does,
  with place recognition.
