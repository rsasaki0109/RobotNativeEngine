- `rne_explore::Localizability`, `LocalizabilityConfig`, `blind_length_m` and
  `Explorer::decide_localizable`: exploration that charges each frontier for the stretch of
  its route where a camera would not localize. Example 164 `--bare F` and
  `--camera-aware` model a forward camera in front of bare walls. On the generated worlds
  it does not reduce tracking losses, most of which happen on first visits; see
  `docs/PLAN_ACTIVE_SLAM.md` P4.
