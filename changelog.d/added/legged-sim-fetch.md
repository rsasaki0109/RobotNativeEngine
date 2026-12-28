- The legged robot simulator's quadruped fetches things in the house: with an arm on its back, it walks to where you
  click, finds what stands there with the depth camera on its hand, measures it, picks it up by friction, brings it back and sets it down.
- `rne_locomotion`: `QuadrupedTerrainSim::add_thing` adds loose boxes and cylinders that the robot can push, grip and carry,
  solved together with its own contacts. `set_grip_points` gives a gripper's pads, and `Quadruped` has `joint_index` and
  `set_stand_joint` for the joints of an arm.
