- The LiDAR SLAM simulator's mesh raycasting no longer misses a ray parallel to
  an axis whose origin lies on a face of the hierarchy's boxes. For example, a
  ray straight down at a whole-metre x onto a 1 m terrain grid computed
  0 × ∞ and skipped the box.
