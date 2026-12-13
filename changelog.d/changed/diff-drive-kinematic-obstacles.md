- `DiffDriveDriveMode` and the robot asset's `drive_mode` document that `kinematic`
  (the default) moves the base straight from the wheel commands and passes through
  fixed obstacles, while `joint_driven` is stopped by them. Two tests drive at a wall
  in each mode to keep the documentation true.
