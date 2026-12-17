- `web/vio_sim`: a real room. Dr Johnson's room renders RNE's Voxel51 Dr
  Johnson 3D Gaussian Splatting capture (`voxel51_drjohnson_3dgs`) through
  the simulated camera with a WebGL2 splat renderer (`splat.js`: EWA
  projection through the pinhole, a depth sort per frame, rolling-shutter
  bands, lens, exposure and noise as for the built scenes). Two paths, a
  walk down the room and a circle at its far end, track at 0.118 and 0.062 m
  ATE over 25 s; both join the benchmark. `tools/make_splat.mjs` writes the
  scene from the asset at build time.
