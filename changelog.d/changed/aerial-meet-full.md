- Example 165 `--meet`: the visloc-rs servers weigh a meeting's prior as if
  its noise were a quarter of its own (`--prior-sigma-scale 0.25`), so it
  corrects a drone's drift rather than half of it, and a drone places
  another's frame only if it had drifted less than that frame had.
