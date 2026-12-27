- Example 152: `--street-changes WALLS,LEAVES,LOW,TALL [--changes-seed K]` moves or
  removes shares of the point cloud's things and sets back panels of the walls in
  the world the 3D LiDAR sees, not in its map. Fitted on half of UrbanNav's drive,
  it brings the simulated scans' match error on the other half from 0.32 to 0.55 m
  (real: 0.65 m).
- Example 152: `--map-trunks all|listed|none` says which trunks the 3D map has, and
  `--urbannav-lidar ... --export-beams OUT` with `urbannav_beams.py` compares what
  the map has with what the real beams meet.
