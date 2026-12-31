- Example 165's drones are no longer turned by their own loops over the
  city: visloc-rs leaves out a loop more than 0.3 degrees off its odometry
  in heading (`--loop-yaw`) and trusts that heading more
  (`--odometry-yaw-sigma`), which needs a visloc-rs with both options. In a
  flight replayed, drone 3 was at most 0.39 m off instead of 1.72 m.
