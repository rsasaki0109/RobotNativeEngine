- The LiDAR SLAM simulator registers loops from 2 m NDT cells instead of 5 m. Its own
  errors stay the same over 42 runs; on real MID-360 recordings of parking garages, 5 m
  cells closed loops 1 to 3 m off and 2 m cells did not.
  The warehouse model's backend takes about 78 ms a frame instead of 62.
