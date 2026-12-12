- Example 164 `--visloc`: the camera map is built from the camera's depth image
  (an RGB-D camera) instead of the LiDAR, so neither the robot's pose nor its map
  comes from the LiDAR. A cell an obstacle was seen in stays one, so tables
  whose floor shows between the legs are not driven at. The ReplicaCAD apartment
  is 96 % explored in about 63 s, against 131–144 s with the LiDAR-based map.
