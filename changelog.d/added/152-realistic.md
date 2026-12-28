- Example 152: `--realistic [--draw K]` runs the robot with every setting the
  real UrbanNav drive gave (walls and map off, each run's own match error, a localizer
  that allows for them) in the point-cloud world, instead of flag by flag.
  It walks around what the error puts in its way (`--avoid`); `--no-avoid` has it wait.
