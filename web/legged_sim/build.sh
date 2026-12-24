#!/usr/bin/env bash
# Builds everything the page loads besides its own HTML and JavaScript into ./pkg:
#
#   pkg/rne_legged_sim.js, pkg/rne_legged_sim_bg.wasm   ./sim (Rust), wasm-bindgen --target no-modules
#   pkg/models/*.glb                                    the Go2's meshes, from assets/robots/go2_description
#   pkg/three.js                                        the three.js bundle of ../robot_sim/vendor
#   pkg/bridge_client.js                                the connection to your own program, from ../robot_sim
#
#   web/legged_sim/build.sh
#
# Needs: rustup (RNE's pinned toolchain gets the wasm32-unknown-unknown target) and wasm-bindgen-cli
# matching sim/Cargo.lock (installed if missing or different).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
TARGET=wasm32-unknown-unknown
sim="$here/sim"
want="$(awk '/^name = "wasm-bindgen"$/ { getline; gsub(/"/, "", $3); print $3 }' "$sim/Cargo.lock")"
have="$(wasm-bindgen --version 2>/dev/null | awk '{ print $2 }' || true)"
if [[ "$have" != "$want" ]]; then
  cargo install wasm-bindgen-cli --version "$want" --locked
fi
rustup target add "$TARGET"
(cd "$sim" && cargo build --release --locked --lib --target "$TARGET")
rm -rf "$here/pkg"
mkdir -p "$here/pkg/models"
wasm-bindgen --target no-modules --no-typescript --out-dir "$here/pkg" \
  "$sim/target/$TARGET/release/rne_legged_sim.wasm"
go2="$here/../../assets/robots/go2_description"
cp "$go2"/glb/*.glb "$go2/LICENSE.unitree_ros" "$here/pkg/models/"
cp "$here/../robot_sim/vendor/three.js" "$here/../robot_sim/vendor/three.LICENSE" "$here/../robot_sim/bridge_client.js" "$here/pkg/"
ls -la "$here/pkg"
