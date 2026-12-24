- `web/robot_sim` can pick, place and fetch with your own program over the
  WebSocket of `web/bridge`: it gets the colour and depth images of the base and
  hand cameras, the joint angles and the finger gap, and answers with a hand
  position or joint angles, the gripper, and a speed or a place for the page's
  navigation to drive to. A program names the kinds of task it takes; the rest
  stay with RNE's. The cubes' true positions are never sent. `pick_place.py` is
  an example in numpy.
