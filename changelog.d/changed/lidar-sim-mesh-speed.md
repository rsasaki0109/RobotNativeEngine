- The LiDAR SLAM simulator casts rays against world models faster: with the
  office model a frame's simulation went from 178 ms to 100 ms. The hierarchy
  is split over the best of the three axes, and a ray no longer allocates or
  tests a node twice. The point clouds are unchanged.
