- `web/lidar_sim/build.sh` skips wasm-opt older than binaryen 110 (Ubuntu
  24.04 ships 108), which broke wasm-bindgen's externref table so that the
  sensor module failed to initialize; it also enables reference types for
  newer ones.
