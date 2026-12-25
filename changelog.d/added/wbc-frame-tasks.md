- `rne_wbc`: `WholeBodyController::solve_problem` takes a `WholeBodyProblem`:
  link-frame tasks (`FrameTask`, `FrameReference`), joint acceleration bounds
  from joint ranges (`JointRange`, `joint_limit_accelerations`), per-joint
  posture factors, bringing sliding contacts to rest, and flight phases with no contacts.
