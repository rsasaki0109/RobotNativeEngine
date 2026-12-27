- Controller plugins get measured joint positions and velocities from
  `rne-asset run`. Joints under velocity control used to report position 0 and the
  commanded velocity, so a feedback controller never saw its joint move.
