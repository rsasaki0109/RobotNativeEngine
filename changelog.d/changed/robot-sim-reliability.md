- The mobile manipulator simulator (`web/robot_sim`) completes nearly every
  pick-and-place run: 142 of 144 over 36 seeds and four fetches, against 35 of 48
  on the first 12 seeds before. The gripper's fingers are geared together and
  their pads have a static friction model, so a held cube no longer creeps out
  on a long carry. The odometry measures the gyro's bias at standstill, the
  depth-camera obstacle layer clears smeared table edges and takes in the hand
  camera, and arm paths are checked against it. The base pulls straight in and
  out where it cannot turn, gives up goals it makes no progress towards, does
  not retry a pose that failed, and looks at an object from other sides when it
  finds no way to it.
