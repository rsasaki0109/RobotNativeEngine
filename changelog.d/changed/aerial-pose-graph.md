- Example 165 asks the visloc-rs server for pose-graph corrections
  (`--pose-graph`, visloc-rs PR 635): the drone's estimate error went from
  19 / 83 cm (mean / max) to 8 / 17 cm. A mission out of time now ends the
  run and says it did not land, instead of panicking and losing the run.
