- **Your own gait in the legged robot simulator** ([page](https://rsasaki0109.github.io/RobotNativeEngine/legged_sim/),
  [docs](web/legged_sim/README.md#your-own-gait)): a program on your machine
  walks the Go2 over the bridge, from noisy joints, IMU and foot forces, with a
  command for each motor. `web/bridge/trot_gait.py` is an example that estimates
  its own speed. `QuadrupedTerrainSim::set_joint_pd_gains` sets each joint's own
  stiffness and damping.
