- The Rapier backend now applies a `RigidBody::body_type` changed after the body was
  created. `UrdfSceneSim::set_named_body_kinematic` therefore really holds a body
  still; before, a "kinematic" body kept falling between pose updates.
