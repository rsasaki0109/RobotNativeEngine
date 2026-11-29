- Visual active SLAM in the ReplicaCAD apartment (CC BY 4.0, not committed): example 164
  `--world replicacad --camera-map` explores what a forward camera has seen (95.5 % in
  108 s, rooms past narrow doors seen from viewpoints: `ExplorerConfig::viewpoint_standoff_m`), example 113 renders the route from the textured mesh (`RNE_MESH_SCENE`), and
  visloc-rs maps it (2.3 cm ATE); `tools/visual_active_slam_gif.py` draws the GIF. See
  `docs/PLAN_ACTIVE_SLAM.md` P4.
