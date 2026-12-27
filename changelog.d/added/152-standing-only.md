- Example 152: `--standing-only` leaves out of the point cloud's world and map
  what stood there on some of the survey's passes only (people, vehicles),
  judged from each return's GPS time. `--realistic` includes it.
- Example 152: `--replay --live-matches` matches each scan again from the
  localizer's own estimate, and `--replay-log FILE` writes every match and its error.
- `rne_opendata`: `LasPoints::with_gps_time` gives each point's GPS time.
