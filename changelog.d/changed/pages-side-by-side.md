- The Pages workflow checks and builds the pages in three jobs side by
  side, with prebuilt wasm-bindgen, instead of one after another for 40 to 60 minutes.
  The robot and legged simulators share what they compile.
  `web/lidar_sim/build.sh` uses ccache when it is installed, and `LIDAR_SIM_PART=1/4`
  runs one part of the simulator's tests.
