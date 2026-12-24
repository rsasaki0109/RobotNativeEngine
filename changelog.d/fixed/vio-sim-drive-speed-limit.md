- Visual-inertial SLAM simulator (`web/vio_sim`): driving down the street no
  longer restarts the VIO when the car passes 3 m/s, the limit for a phone in
  the hand, and keeps 12 keyframes instead of 7. The estimate errs by 1.4 m
  instead of 31 m over 25 s.
