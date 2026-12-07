- Example 152: PLATEAU's bridges, viaducts and pedestrian decks (`brid`) are now part
  of the GNSS and LiDAR models, not only drawn: around Shibuya Station they take the
  satellites in line of sight (GPS+Galileo) from 4.0 to 3.6 on average, and the street
  points with fewer than four from 41 % to 51 %.
- Example 152 `--realistic-sensors`: the gyro's bias wanders (a random walk of
  2e-5 rad/s per root second), the wheels slip 0.5 % more on wet roads, and each 3D
  scan spans its 0.1 s sweep while the robot moves, without deskewing.
