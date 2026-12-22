- The LiDAR SLAM simulator runs faster than real time against its world models
  on a slow cloud CPU: a frame's simulation went from about 91 to 46 ms in the
  office, 94 to 55 ms in the warehouse and 68 to 41 ms on the campus. A ray
  tests four boxes of the hierarchy at once.
- `rne_sensor` computes each Mid-360 firing's trigonometry once for its four
  lines, and draws no return noise for a term whose magnitude is zero. The
  results are unchanged.
