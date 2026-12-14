- Example 165 `--movers` puts traffic on the Shibuya block: 24 cars and
  60 people going to and fro along the PLATEAU roads, in every camera
  frame but not in the ground truth. Over the city the drone asks
  visloc-rs to leave out tracks that move against the IMU
  (`--moving-tracks`, visloc-rs's moving-track filter): without it the
  estimate ran away at 60 s, with it the flight closed its loops and
  landed flat at 1.08 m mean error (0.38 m without traffic). The report
  counts the map's voxels away from any surface.
