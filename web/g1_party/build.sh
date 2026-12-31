#!/usr/bin/env bash
# Builds everything the page loads besides its own HTML and JavaScript into ./pkg:
#
#   pkg/rne_g1_party.js, pkg/rne_g1_party_bg.wasm   ./sim (Rust), wasm-bindgen --target no-modules
#   pkg/models/*.glb                                the G1's meshes, from assets/robots/g1_description
#   pkg/three.js                                    the three.js bundle of ../robot_sim/vendor
#
#   web/g1_party/build.sh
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
# Every browser since early 2023 has SIMD.
(cd "$sim" && RUSTFLAGS="-C target-feature=+simd128" cargo build --release --locked --lib --target "$TARGET")
rm -rf "$here/pkg"
mkdir -p "$here/pkg/models"
wasm-bindgen --target no-modules --no-typescript --out-dir "$here/pkg" \
  "${CARGO_TARGET_DIR:-$sim/target}/$TARGET/release/rne_g1_party.wasm"
g1="$here/../../assets/robots/g1_description"
for name in $(grep -o 'glb/[a-z_]*\.glb' "$g1/g1_23dof.rne.visual.urdf" | sort -u); do
  cp "$g1/$name" "$here/pkg/models/"
done
cp "$g1/LICENSE.unitree_ros" "$here/pkg/models/"
cp "$here/../robot_sim/vendor/three.js" "$here/../robot_sim/vendor/three.LICENSE" "$here/pkg/"
ls -la "$here/pkg"
