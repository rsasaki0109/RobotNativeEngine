- `HybridLocalizerConfig::lidar_lost_search_window_m` (off by default): a robot whose
  LiDAR relocalization keeps failing searches a wider window every tenth scan, so a robot
  that dead reckoned out of the normal window and then stopped is found again. In example
  152's Nishi-Shinjuku without QZSS it ended 1,171 s of dead reckoning.
- `FactorGraphConfig::gnss_reanchor_min_departure_ratio` (off by default), as the hybrid
  localizer's: a run of RTK fixed fixes that jumped while the estimate followed the wheels
  is taken for wrongly fixed ambiguities and does not re-anchor the graph. In example
  152's Nishi-Shinjuku without map aid a 35 m wrong fix had taken over.
- Example 152's Nishi-Shinjuku runs all reach the goal again (the two fixes above); the
  map-aided factor graph moves from 0.46 m to 0.58 m RMSE, the rest improve or stay.
