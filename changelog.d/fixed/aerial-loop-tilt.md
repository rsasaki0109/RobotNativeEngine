- `165_aerial_active_slam --visloc` no longer corrects a drone with its
  own loops that are more than 0.2 degrees off in roll and pitch, which
  gravity gives the VIO far better (`--loop-tilt`). One such loop had
  turned a drone's flight by 0.4 degrees. Replayed on three recorded
  flights, the mean position error falls by 0.02 to 0.05 m.
