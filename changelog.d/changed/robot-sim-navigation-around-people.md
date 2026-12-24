- `web/robot_sim`: RNE's navigation plans around what the LiDAR sees moving, takes
  people who have walked on off its map, and waits up to 20 s for a blocked way to
  open before it gives a goal up. A goal that cannot be reached at all fails that
  much later.
