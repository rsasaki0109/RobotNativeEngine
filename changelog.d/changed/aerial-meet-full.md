- Example 165 `--meet`: the visloc-rs servers run with `--odometry-sigma
  0.03`, so a meeting's prior corrects a drone's drift rather than half of
  it, and a drone places another's frame only if it had drifted less than
  that frame had.
