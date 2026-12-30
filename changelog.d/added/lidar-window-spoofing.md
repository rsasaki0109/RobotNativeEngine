- `rne_sensor`: optional `LidarScanWindow` and `LidarSpoofer` components narrow a LiDAR's azimuth,
  elevation and range, and falsify its returns (phantom, removal, shift), while a simulation runs.
  Scans without them are unchanged. `apply_lidar_interference` does the same for any scan, such as a
  Livox Mid-360 frame, and marks the spoofed points.
- The LiDAR SLAM simulator has both as controls that work during a run.
