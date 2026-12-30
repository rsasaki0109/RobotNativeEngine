- `rne_slam`: `HybridLocalizer` no longer grows its position uncertainty while the robot stands without a reference,
  which let wrong RTK fixes metres off through the gate after half a minute; `rne_nav::EkfFusion::predict_standing`
  does that step. A planar LiDAR that took over from GNSS searches the map again once it has lost it, for a
  place that agrees with the estimate, instead of waiting for RTK.
- Example 152: after 10 s of waiting without a reference the robot drives on for another 10 s while its position is
  known to 1 m.
