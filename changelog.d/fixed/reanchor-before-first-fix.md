- `rne_slam`'s `HybridLocalizer` and `FactorGraphLocalizer` no longer
  re-anchor on a run of wrong RTK fixed solutions before any has agreed with
  the estimate: with `gnss_reanchor_min_departure_ratio` set, such a run is
  now held against the initial pose carried along by the wheels, give or take
  three sigma. In example 152's Shinjuku rush hour the factor graph used to
  jump 13.8 m and lose itself there.
