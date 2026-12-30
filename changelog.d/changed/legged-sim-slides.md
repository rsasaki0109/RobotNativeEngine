- `web/legged_sim`: pushed over, the quadruped's navigation keeps track of where it slides by its IMU, and learns its gyro's bias from its standing feet. On the field
  it got back to both places in 317 of 384 rounds with two pushes, against 302 before, fell again within 5 s of getting up 30 times instead of 41, and
  not pushed it crossed in 192 of 192 runs. In the house it is off by 7 cm after a fall, against 30 cm. The odometry of a program of one's own follows the slides too.
