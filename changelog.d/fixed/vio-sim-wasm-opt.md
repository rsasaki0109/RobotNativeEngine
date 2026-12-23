- `web/vio_sim/build.sh` skips a wasm-opt older than binaryen 110, whose output
  failed to start ("WebAssembly.Table.grow(): failed to grow table").
