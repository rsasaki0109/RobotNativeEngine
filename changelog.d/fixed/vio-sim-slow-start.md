- Visual-inertial SLAM simulator (`web/vio_sim`): newer visloc-rs, whose VIO
  no longer takes the accelerometer's bias for motion while the camera is
  still at rest. Runs that set off slowly keep their scale: the warehouse's
  high shelves no longer lose it on one seed (1.31 to 0.15 m), and the
  corridor on a phone no longer resets.
