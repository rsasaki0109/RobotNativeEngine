- `Costmap` and `LikelihoodField` are built several times faster, with the same values:
  both share `rne_nav::obstacle_distances`, which computes only the part of the grid
  around its obstacles, and `least_log_odds`, which tells occupied cells apart without
  an exponential for each. The robot in `web/robot_sim` drives exactly as before and
  takes 35 % less computing in the browser when nobody is around.
