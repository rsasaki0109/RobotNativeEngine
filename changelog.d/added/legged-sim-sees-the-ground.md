- `rne_locomotion`: `TrotController::update_on_seen_ground` takes the heights of the ground ahead, lands feet beside
  edges and lifts them over steps.
- Legged robot simulator: the built-in gait looks at the ground with the LiDAR and climbs steps and stairs of 10 cm at every
  speed, where it fell before, and most of those of 12 cm. The look can be switched off. The gait evaluation has tasks
  of 12 cm, and `--blind`.
