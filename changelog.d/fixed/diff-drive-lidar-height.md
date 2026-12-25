- A diff-drive robot's LiDAR sat twice as high above the base as its
  `mount_offset_m` says; the height was added to both the pose and the scan. It
  now sits where the file says, so scans of these robots change: with the usual
  0.2 m offset the scan plane is 0.2 m lower.
