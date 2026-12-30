- Your own program can fetch things in the legged robot simulator: a navigation that takes the task `"fetch"` gets the hand's depth
  camera and the arm's state over the bridge, and moves the hand and the fingers. `web/bridge/fetch_nav.py` is an example in
  numpy, and ten evaluation tasks (`bench/run.mjs --fetch`, or on the page) score it against RNE's.
