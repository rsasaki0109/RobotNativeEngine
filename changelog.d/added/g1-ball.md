- Example 174: a Unitree G1 rides a freely rolling ball along a winding way,
  through three gates and into a circle, with quick steps, a planner that looks
  1.2 s ahead, and a whole-body controller; nothing is learned.
- `rne_wbc`: `WholeBodyProblem::support` takes contacts on something that moves
  when the robot pushes it (`MovingSupport`, `SupportTask`), and
  `WholeBodyProblem::normal_force_limits_n` limits how hard each contact pushes.
