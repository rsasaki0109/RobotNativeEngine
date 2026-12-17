- `web/vio_sim`: a visual-inertial SLAM simulator on the GitHub Pages site
  (`vio_sim/`), moved here from visloc-rs. A virtual phone camera and IMU
  move through a textured, lit living room, office corridor, warehouse or
  street; lens distortion, rolling shutter, vignetting, auto exposure,
  walking people and flickering, failing or cloud-dimmed light can be
  changed while it runs. The frames and IMU readings go to visloc-rs's
  monocular-inertial odometry compiled to WebAssembly, pinned by
  `web/vio_sim/VISLOC_REV`, and the page shows its drift and ATE against
  ground truth. `node web/vio_sim/vio_sim.test.mjs` checks the scenes, paths,
  IMU and lens headlessly.
