- The LiDAR SLAM simulator has a fourth scene, a parking garage of three
  storeys: up two ramps to the open deck and back down, 493 to 500 m, for all four
  platforms, with a 3D model (241,366 triangles, 95 parked cars). Routes can
  carry a floor height, the page cuts the view above the platform's storey, and
  the platform check no longer takes the slab at a ramp's top for a step. The
  backend refuses loops between storeys (lidar_slam's `multi_floor_loop_gate`).
