- `web/robot_sim` can be driven by your own navigation over the local WebSocket
  of `web/bridge`: after every scan the page sends the scan, the depth camera's
  points, the odometry, the goal and the robot's map and pose, and drives with
  the speed and turn rate that come back. The page scores the last drive by the
  truth, for yours and RNE's alike. `dwa_nav.py` is an example in numpy.
