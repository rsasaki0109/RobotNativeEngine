- Example 164 `--visloc SERVER DIR`: the robot explores the ReplicaCAD apartment
  steering on visloc-rs visual SLAM instead of LiDAR SLAM. A stereo camera and an
  IMU are simulated and fed frame by frame to visloc-rs `basalt_vio_stream_server`,
  whose pose drives planning, path following and the camera map. 94 % of the
  apartment was seen, with the estimate 3.8 cm off the truth on average. See
  `docs/PLAN_ACTIVE_SLAM.md`, "Steering on visual SLAM", and the new MP4.
