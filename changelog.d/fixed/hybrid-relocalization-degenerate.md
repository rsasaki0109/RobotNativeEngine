- `HybridLocalizer` with `lidar_anisotropic` keeps the dead-reckoned position along a
  degenerate direction when it relocalizes in the LiDAR map, as tracking already did:
  along a street canyon the best match is an arbitrary point down the street, and
  restarting there lost the robot in example 152's Nishi-Shinjuku under the real sky.
  The nominal Nishi-Shinjuku run improves from 2.32 m to 1.26 m RMSE.
  Shibuya and example 173 are unchanged.
