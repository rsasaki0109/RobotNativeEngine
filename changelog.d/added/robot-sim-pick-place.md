- Autonomous pick and place in the mobile manipulator simulator
  (`web/robot_sim`): choose a cube, and the robot searches for it with its
  depth camera and a new hand camera (holding the hand camera high to see over
  table tops), drives to a pose the arm reaches it from without reaching over
  walls or catching table edges, fits the cube's top face, grasps it in
  straight-line arm moves, and carries it. It puts it down on the floor or on a
  table top at a spot clicked in the view or on the map, choosing a clear, flat
  spot with the hand camera. A cube that slips out of the hand is searched for
  and picked up again. The page shows the stage, the hand camera's image, and
  where the robot saw each cube.
