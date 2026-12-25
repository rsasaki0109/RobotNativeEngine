- `rne_dynamics`: `link_motions` left the `ω × v` term out of the linear bias
  acceleration of a moving link, so contacts and center-of-mass tasks in
  `rne_wbc`, `rne_oc` and `constrained_forward_dynamics` were off by it
  whenever a link both turned and moved. A tumbling tree in free fall now has
  its center of mass accelerate at exactly gravity.
