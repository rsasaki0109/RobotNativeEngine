- Example 165 with `--meet`: a drone that flies to another's view tries the
  match again once it is there, not only where the view comes into range,
  and takes 20 agreeing points instead of 30. Needs a visloc-rs whose
  `basalt_vio_stream_server` knows `--match-inliers`.
