- `rne_slam::HybridLocalizer` can widen an estimate that point-cloud matches keep
  lying to one side of (`lidar_disagreement_chi_square`,
  `lidar_disagreement_memory_m`; off by default), through the new
  `rne_nav::EkfFusion::widen_position`: it then claims no more than it knows and
  returns faster. Example 152 takes it as `--match-disagreement CHI_SQUARE,METERS`.
