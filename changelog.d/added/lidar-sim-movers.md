- The LiDAR SLAM simulator has a **People and vehicles on the move** slider (0 to 12, 0 by default):
  people, cars and forklifts that go about in each scene, wait for the platform, are drawn, and
  are hit by the LiDAR where they are when each ray leaves, so they leave trails in the map.
- `rne_sensor`: `LidarRaycaster::lidar_raycast_at` gives a raycaster each ray's emission time, for
  scenes with objects that move during a scan. It defaults to `lidar_raycast`.
