#!/usr/bin/env bash
# Builds the simulation (./sim, Rust: Rapier physics and RNE's SLAM and navigation) into ./pkg:
#
#   pkg/rne_robot_sim.js, pkg/rne_robot_sim_bg.wasm   wasm-bindgen, --target no-modules
#
# The page itself is plain JavaScript and needs no build.
#
#   web/robot_sim/build.sh
#
# Needs: rustup (RNE's pinned toolchain gets the wasm32-unknown-unknown target) and wasm-bindgen-cli
# matching sim/Cargo.lock (installed if missing or different). There is no wasm-opt pass: the
# release profile already optimizes with LTO, and an older binaryen breaks wasm-bindgen's
# externref table.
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
mkdir -p "$here/pkg"
wasm-bindgen --target no-modules --no-typescript --out-dir "$here/pkg" \
  "$sim/target/$TARGET/release/rne_robot_sim.wasm"
ls -la "$here/pkg"
