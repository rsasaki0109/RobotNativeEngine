- Example 113 `--localizability-grid` renders the left camera over a pose grid (or the
  poses in `RNE_POSES`) as a `EuRoC` folder, and `tools/visloc_localizability.py` turns a
  visloc-rs localizer's result over it into a localizability field, plans routes that keep
  the camera localized, and scores them. In the Dr Johnson room, routes chosen this way
  localized 93 % of their images against 23 % for the shortest; see
  `docs/PLAN_ACTIVE_SLAM.md` P4.
