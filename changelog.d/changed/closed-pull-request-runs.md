- Closing or merging a pull request stops the checks it still has running or
  waiting, in every workflow, so that they no longer keep main's waiting for a
  runner. A new push to a pull request also stops its older release, ROS 2, MuJoCo
  and Gazebo runs. `xtask ci-lint` checks that each workflow does both.
