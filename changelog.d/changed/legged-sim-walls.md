- In the house, the legged robot simulator's navigation knows its place to about 1 cm, where it was off by 8 cm on average and up to 26 cm before. It keeps
  pieces of the walls' faces where it first saw them and lays what it sees now on those, so errors no longer add up on a long way. `web/bridge/lidar_nav.py` does the same in the house.
