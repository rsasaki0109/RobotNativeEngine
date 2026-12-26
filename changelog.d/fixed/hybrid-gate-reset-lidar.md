- `rne_slam`'s `HybridLocalizer` no longer jumps onto a single wrong RTK
  fixed solution while the LiDAR keeps charge: after `gate_reset_epochs`
  rejections one fix used to be accepted unchecked (3.6 m off for 6 s in
  example 152's Shibuya rush hour). With `gnss_reanchor_fixes` set, only a
  consistent run of fixes takes over there.
