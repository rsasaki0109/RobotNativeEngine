- Example 113: `RNE_PEOPLE_MASKS=1` also writes `mav0/cam0_mask/<ns>.png`, the walkers'
  silhouettes in cam0 (occlusion included), from a second cam0 render with them hidden.
  `scenes/make_crowd_scene.py --singles` fills the floor with people standing alone where no
  group fits; scenes `drjohnson_crowd48` and `drjohnson_crowd64` pack the Dr Johnson party
  to 48 and 64 people.
