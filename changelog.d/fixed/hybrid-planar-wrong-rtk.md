- `HybridLocalizer`: while a planar LiDAR is in charge, wrongly fixed RTK
  solutions no longer replace the estimate: `gnss_reanchor_min_departure_ratio`
  and `gnss_reanchor_min_offset_m` now judge a run of fixes there too, not
  only with `lidar_keeps_charge`. In example 152 three seconds of fixes 17 m
  off had replaced an estimate 1 cm off.
