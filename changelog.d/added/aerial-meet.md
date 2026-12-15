- Example 165 `--meet`: with several drones and `--visloc`, a revisit flies
  to another drone's view, matches the camera to that drone's keyframe
  (visloc-rs's `M`), and hands each drone's estimate to the other's
  pose graph as a prior (`A`), weighted by how far each has flown since
  its last fix.
