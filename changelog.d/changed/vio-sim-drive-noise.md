- `web/vio_sim`: on the street's car drive the VIO is now told the phone app's
  looser IMU noise by default. The median position error falls from 0.75 m to
  0.36 m (eight seeds), and the path is no longer 3 % too short. The control
  still offers the sensor's own noise; other paths keep it as their default.
