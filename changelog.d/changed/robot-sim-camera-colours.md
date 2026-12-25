- `web/bridge`: `depth_rgb` and `hand_rgb` of `robot_sim` are now what a camera sees, with light, tint
  and noise. A program that compared them with an item's exact `rgb` finds nothing any more: use the
  labels, or some tolerance. `pick_place.py` uses the labels.
- `web/robot_sim`: things are found sooner, because the hand camera is up before the robot first
  turns to look around, and are taken from the side a little above their middle, clear of the table's edge.
