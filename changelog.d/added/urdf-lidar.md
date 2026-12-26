- `[lidar]` in a robot file now works for URDF robots. `mount_link` puts the
  scanner on any link, which it follows, and `channel_count` with
  `min_elevation_rad` and `max_elevation_rad` makes it 3D. It sees through the
  robot that carries it. `rne-asset new` finds a link named like a LiDAR,
  `check` reports what the scanner hits, and `preview` marks each return. See
  [Bring your robot](docs/BRING_YOUR_ROBOT.md#lidar).
- `rne_sensor::LidarSelfFilter` makes a LiDAR entity ignore one robot's links,
  and scans sampled by entity follow the entity's `Parent`.
