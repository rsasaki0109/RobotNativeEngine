- `web/robot_sim`: household things in place of the cubes (a can, a bottle, a cup, a paper
  cup, a snack box, a sponge, a ball, a banana), in other sizes, places and turns for every
  seed. The robot measures each in its hand camera's points, takes it from above or from the
  side, whichever has room, and squeezes only as hard as its fingers feel it needs; squeezed
  too hard, three of them are crushed.
- `web/robot_sim`: "Tidy it all up…" brings everything to one place on the floor. The evaluation
  has a new kind, household things (`--kind household`): taking each off where it stands,
  and tidying up the apartment and the office.
- `web/bridge`: a program for `robot_sim` can take the task `tidy`, hold the hand at a slant
  (`pitch`), close the fingers along a direction (`closing`), and set how hard they squeeze
  (`grip_force_n`), by what their pads feel (`pull_n`, `slid_m`). `pick_place.py` does so.
