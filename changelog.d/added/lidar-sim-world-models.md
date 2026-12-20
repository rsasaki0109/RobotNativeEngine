- The LiDAR SLAM simulator (`web/lidar_sim`) takes detailed world models. A
  glTF binary (`.glb`) replaces or joins a scene's boxes and cylinders. The
  Mid-360 casts against its triangles through a bounding-volume hierarchy,
  using the reflectivity of each material. The platform cannot pass through
  the model, and the page draws it as authored and marks where it blocks the
  route. `models/README.md` sets the contract for a model and gives a brief per
  scene for an AI modelling tool. The page exports each scene's layout as a GLB
  to model on. Loop closure in the simulator now rejects registrations that fit
  worse than 2.5 m², which a mesh model of the office showed it needed.
