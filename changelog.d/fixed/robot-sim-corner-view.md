- `web/robot_sim`: the robot sees where a box points when only two of its sides show: it could
  take it to point 27° elsewhere, and drive to the wrong side of the desk. It also finds a desk
  that its map does not have in the image of the hand camera, rather than take part of the desk for
  the box; it judges whether it can push a box round by the same map as when it chose the place;
  and it no longer pushes a box that nearly points at it high up, where it may fall over.
