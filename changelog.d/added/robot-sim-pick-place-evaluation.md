- `web/robot_sim` evaluates pick and place: twelve tasks in the apartment and the
  office, each from an empty map, scored by where the cube really ends up, for
  your own program and RNE's side by side. On the page, or from the command line
  with `bench/run.mjs --kind pick-place`. The example `pick_place.py` now puts
  cubes closer to the place asked for, and no longer drives around looking for
  a way onto a table.
