- `web/vio_sim` runs a newer visloc-rs, which tests new map points before they
  move the estimate. On the crowded sidewalk the path no longer comes out 15 %
  too long but 3 %, and the median error of the benchmark falls from 0.20 m to
  0.13 m. The benchmark has a new baseline.
