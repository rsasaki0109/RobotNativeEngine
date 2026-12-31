- `web/legged_sim`: the quadruped no longer falls again just after it got up beside a wall or a box in the house. It turned at once, and its
  feet hit the box; and it had forgotten the box, too close for its LiDAR to see, and walked onto it. Now it first steps away
  without turning, and keeps its map from before the fall. In 740 rounds of three places, pushed over up to four times in each, it fell 18
  times without a push, before 88 times, and got to all three places in 730, before in 712.
