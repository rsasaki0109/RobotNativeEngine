- Visual-inertial SLAM simulator (`web/vio_sim`): newer visloc-rs, whose VIO
  goes on at the speed from before when it has lost the view for over 2 s,
  instead of waiting for a still camera. **Cover for 3 s** shows it, and two
  benchmark cases (`room-walk-covered`, `street-drive-covered`) measure it.
