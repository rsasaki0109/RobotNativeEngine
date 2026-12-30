- `rne_render_cpu`: the same pictures, bit for bit, in less time. With one sample per pixel each ray is traced once, not
  twice; boxes, spheres and cylinders have a tree of their own; and the trees are built by sorting small keys. New
  `PreparedScene` and `CpuRayTracer::render_prepared` take several pictures of one scene, or of parts of it (`hide`).
- `rne_dynamics`: `com_jacobian` computes the forward kinematics once, not twice per link, with the same result. New
  `frame_jacobian_at`, and `KinematicModel::jacobian_at` in `rne_robot`, take forward kinematics computed before.
  `rne_wbc` uses them. Example 173 runs almost twice as fast.
