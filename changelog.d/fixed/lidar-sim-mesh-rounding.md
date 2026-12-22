- The LiDAR SLAM simulator's mesh raycasting no longer returns the wrong triangle
  for about one ray in several thousand. Rounding in the box test could skip a
  box whose face the hit lies on; the boxes are now tested with a margin.
