- `tools/aerial_joint_graph.py` solves to the least cost; it stopped
  early, which could leave the map 0.2 m off. It also holds every
  keyframe to the VIO's roll and pitch (`--tilt-deg`) and takes the
  mapper's steps for 0.04 m and 0.1 degrees. Over five flights the mean
  map error goes from 0.26 to 0.19 m, and the solve from some 30 s to
  1 s.
