- `rne_slam`: `HybridLocalizerConfig::lidar_keeps_charge` now holds for planar scans too, not only for point-cloud
  matches: the LiDAR keeps charge on the map, and RTK fixed solutions correct it instead of taking over. New
  `lidar_yields_below_explained` hands charge to GNSS while a crowd hides the map from a planar LiDAR, and back once it
  is in view again; `HybridLocalizer::map_view` (`MapView`) tells how much of the map the last scan saw.
- Example 152: `--scramble N` sets the people on Shibuya's scramble crossing at rush hour, `--antenna-height M` the
  height of the GNSS antennas above the ground.
