- `web/robot_sim`: the robot's map no longer wanders off on long runs. Scans that show nothing new are matched with
  the map, but not drawn onto it again; before, the pose was off by 15 cm on average after ten minutes, and more
  later, and things were put down beside their place; now by 4 cm.
- `web/robot_sim`: tidying up, the robot no longer forgets what it has already put in place when it has seen much
  else since.
