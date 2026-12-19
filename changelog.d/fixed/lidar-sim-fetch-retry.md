- `web/lidar_sim/build.sh` retries fetching lidar_slam and its submodules up
  to four times, so a GitHub fetch that times out no longer fails the Pages
  build.
