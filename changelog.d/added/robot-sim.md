- A browser mobile manipulator simulator (`web/robot_sim`, on Pages at
  `robot_sim/`): a differential-drive robot with a five-joint arm and a
  parallel gripper, one Rapier multibody driven only through its motors, in a
  furnished three-room apartment. It maps and localizes with its own 2D LiDAR,
  depth camera, gyro and wheel encoders through `rne_slam`'s `Slam2d`, keeps a
  depth-camera obstacle layer for table tops the LiDAR's plane misses, plans
  and drives with `rne_nav`'s costmaps, A* and dynamic-window planner, and
  explores with `rne_explore`. The gripper squeezes with a limited force, so
  objects are held by friction alone. The top page has a card for it.
