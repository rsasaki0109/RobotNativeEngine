- Visual-inertial SLAM simulator (`web/vio_sim`): newer visloc-rs, whose VIO
  drops observations 1 px (was 2 px) off a fixed point of the scene, and
  starts at the walking speed when the phone is never still. The walk along
  the sidewalk errs by 0.18 m instead of 0.31 m; the room's orbit by 0.07 m
  instead of 0.06 m and the high shelves by 0.11 m instead of 0.09 m.
