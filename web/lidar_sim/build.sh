#!/usr/bin/env bash
# Builds everything the LiDAR SLAM simulator loads into ./pkg:
#
#   pkg/rne_lidar_sim.js, pkg/rne_lidar_sim_bg.wasm   the sensors (./sensor: RNE's Livox
#                                                      Mid-360 model and an IMU), wasm-bindgen
#   pkg/slam_web.js, pkg/slam_web.wasm                 lidar_slam's RKO-LIO odometry
#   pkg/slam_backend.js, pkg/slam_backend.wasm         lidar_slam's graph_based_slam backend
#   pkg/params.json, pkg/backend_params.json           lidar_slam's browser-demo parameters
#
# from the lidar_slam commit in LIDARSLAM_REV (or an existing checkout in $LIDARSLAM_DIR), with
# lidar_slam's own web/build_wasm.sh and web/build_wasm_backend.sh. The page itself is plain
# JavaScript and needs no build.
#
#   web/lidar_sim/build.sh [--node]
#
# --node also writes pkg/node/slam_web_node.js and pkg/node/slam_backend_node.js for the headless
# test (lidar_sim.test.mjs).
#
# Needs: git, rustup (RNE's pinned toolchain gets the wasm32-unknown-unknown target),
# wasm-bindgen-cli matching sensor/Cargo.lock (installed if missing or different), optionally
# wasm-opt (binaryen 110 or newer) on PATH or in $WASM_OPT and ccache, and Emscripten with lidar_slam's header-only
# dependencies: when $WASM_INCLUDE_DIR is unset, lidar_slam's web/install_wasm_toolchain.sh
# installs them (apt-get, Ubuntu 24.04) into $here/.wasm-include.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
rev="$(tr -d '[:space:]' < "$here/LIDARSLAM_REV")"
WASM_OPT="${WASM_OPT:-$(command -v wasm-opt || true)}"
# wasm-opt before binaryen 110 (Ubuntu 24.04 has 108) breaks wasm-bindgen's externref table: the
# module then fails to initialize ("WebAssembly.Table.set(): Argument 1 is invalid"). Skip it.
if [[ -n "$WASM_OPT" ]]; then
  wasm_opt_version="$("$WASM_OPT" --version 2>/dev/null | sed -n 's/^wasm-opt version \([0-9]*\).*/\1/p')"
  if [[ -z "$wasm_opt_version" || "$wasm_opt_version" -lt 110 ]]; then
    echo "build.sh: skipping $WASM_OPT (binaryen ${wasm_opt_version:-?}, needs 110 or newer)" >&2
    WASM_OPT=""
  fi
fi
TARGET=wasm32-unknown-unknown
NODE=0
[[ "${1:-}" == --node ]] && NODE=1

# The sensors.
sensor="$here/sensor"
want="$(awk '/^name = "wasm-bindgen"$/ { getline; gsub(/"/, "", $3); print $3 }' "$sensor/Cargo.lock")"
have="$(wasm-bindgen --version 2>/dev/null | awk '{ print $2 }' || true)"
if [[ "$have" != "$want" ]]; then
  cargo install wasm-bindgen-cli --version "$want" --locked
fi
rustup target add "$TARGET"
(cd "$sensor" && cargo build --release --locked --lib --target "$TARGET")
rm -rf "$here/pkg"
mkdir -p "$here/pkg"
wasm-bindgen --target no-modules --no-typescript --out-dir "$here/pkg" \
  "$sensor/target/$TARGET/release/rne_lidar_sim.wasm"
if [[ -n "$WASM_OPT" ]]; then
  "$WASM_OPT" -O3 --enable-simd --enable-reference-types --enable-bulk-memory \
    --enable-nontrapping-float-to-int --enable-sign-ext --enable-mutable-globals -o "$here/pkg/rne_lidar_sim_bg.wasm.opt" "$here/pkg/rne_lidar_sim_bg.wasm"
  mv "$here/pkg/rne_lidar_sim_bg.wasm.opt" "$here/pkg/rne_lidar_sim_bg.wasm"
fi

# Runs a network command up to four times, waiting 10, 20 and 40 s in between: a fetch from GitHub
# can time out now and then, and the Pages workflow builds from scratch.
retry() {
  local attempt
  for attempt in 1 2 3 4; do
    "$@" && return 0
    [[ $attempt == 4 ]] && break
    echo "build.sh: attempt $attempt of '$*' failed, retrying" >&2
    sleep $((10 << (attempt - 1)))
  done
  return 1
}

# The SLAM: lidar_slam at LIDARSLAM_REV, with the two submodules its web build compiles.
src="${LIDARSLAM_DIR:-}"
if [[ -z "$src" ]]; then
  src="$here/.lidar_slam"
  if [[ "$(git -C "$src" rev-parse HEAD 2>/dev/null || true)" != "$rev" ]]; then
    rm -rf "$src"
    git init -q "$src"
    git -C "$src" remote add origin https://github.com/rsasaki0109/lidar_slam.git
    retry git -C "$src" fetch -q --depth 1 origin "$rev"
    git -C "$src" checkout -q FETCH_HEAD
  fi
  retry git -C "$src" submodule update -q --init --depth 1 Thirdparty/rko_lio Thirdparty/ndt_omp_ros2
fi
include="${WASM_INCLUDE_DIR:-}"
if [[ -z "$include" ]]; then
  include="$here/.wasm-include"
  "$src/web/install_wasm_toolchain.sh" "$include"
fi
# The builds for the page and for Node compile the same files: with ccache, only once.
if command -v ccache >/dev/null; then
  export EM_COMPILER_WRAPPER="${EM_COMPILER_WRAPPER:-$(command -v ccache)}"
fi
"$src/web/build_wasm.sh" --include-dir "$include" --out-dir "$here/pkg"
# The browser demo's parameters at the same commit: odometry (pipeline.js adds the Mid-360 presets)
# and backend.
cp "$src/docs/demo/params.json" "$src/docs/demo/backend_params.json" "$here/pkg/"
"$src/web/build_wasm_backend.sh" --include-dir "$include" --out-dir "$here/pkg"
if [[ "$NODE" == 1 ]]; then
  "$src/web/build_wasm.sh" --include-dir "$include" --out-dir "$here/pkg/node" --target node
  "$src/web/build_wasm_backend.sh" --include-dir "$include" --out-dir "$here/pkg/node" --target node
fi
ls -la "$here/pkg"
