- `rne_slam`: the hybrid and factor graph localizers no longer re-anchor on a
  wrong run of RTK fixes because the gyro drifted: the wheel odometry the run is
  held against now follows the estimate's heading. After three minutes, mostly at
  red lights, without an agreeing fix it had been 1.1 m off in example 152's
  Shibuya rush hour, and a run 1.8 m off moved the hybrid 2.7 m.
