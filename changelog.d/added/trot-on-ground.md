- `rne_locomotion::TrotController::update_on_ground` and `stand_on_ground`: the feedback trot with
  what the legs feel of the ground (`GroundFeedback`: joint angles and
  contacts). It leans with the slope, stands a foot that lands early where it is and reaches down for
  missing ground. In the legged robot simulator the built-in gait now climbs slopes of 20° and
  steps and stairs of 8 cm at up to 0.5 m/s, and steps to catch itself when it is pushed while
  standing. `update` is unchanged.
