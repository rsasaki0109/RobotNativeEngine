- `web/vio_sim`'s benchmark no longer fails because a hosted runner is slow: a
  run fails when no frame comes for 5 min, instead of when it takes 27 min. It
  also skips drawing the page's view of the world, which takes a third to half off
  a run and leaves its numbers as they were, and tells a run that did not finish
  from a regression.
