- `web/vio_sim/bench`: a benchmark of the browser VIO simulator. Its cases
  (every scene's paths, plus a wide lens, rolling shutter, people and
  lights going off) run 25 s each in headless Chromium and report the 4-DoF
  ATE, resets and scale. The `VIO simulator benchmark` workflow runs them on
  pull requests touching `web/vio_sim/`, so a `VISLOC_REV` bump shows its
  effect, and fails on a regression against `bench/baseline.json`; it
  skips the Dr Johnson splat cases, which are too slow on a hosted runner.
