- Visual-inertial SLAM simulator (`web/vio_sim`): newer visloc-rs, whose VIO
  drops observations that fit no fixed point of the scene, such as the
  crossing of a tree trunk and a roof behind it, or points on people. The
  walk along the sidewalk errs by 0.31 m instead of 0.51 m, the room with
  people by 0.08 m instead of 0.15 m.
