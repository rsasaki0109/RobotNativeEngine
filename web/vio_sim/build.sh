#!/usr/bin/env bash
# Builds visloc-rs's single-threaded WebAssembly VIO into ./pkg for the
# simulator, from the visloc-rs commit in VISLOC_REV (or from an existing
# checkout in $VISLOC_DIR). The simulator itself is plain JavaScript and
# needs no build.
#
# Needs: git, rustup (visloc-rs's pinned toolchain gets the
# wasm32-unknown-unknown target), wasm-bindgen-cli matching visloc-rs's
# bindings/wasm/Cargo.lock (installed if missing or different), and
# optionally wasm-opt (binaryen 110 or newer) on PATH or in $WASM_OPT.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
rev="$(tr -d '[:space:]' < "$here/VISLOC_REV")"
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

src="${VISLOC_DIR:-}"
if [[ -z "$src" ]]; then
  src="$here/.visloc-rs"
  if [[ "$(git -C "$src" rev-parse HEAD 2>/dev/null || true)" != "$rev" ]]; then
    rm -rf "$src"
    git init -q "$src"
    git -C "$src" remote add origin https://github.com/rsasaki0109/visloc-rs.git
    git -C "$src" fetch -q --depth 1 origin "$rev"
    git -C "$src" checkout -q FETCH_HEAD
  fi
fi
wasm="$src/bindings/wasm"
# FETCH_ONLY=1: stop once the checkout is there (CI restores its cargo
# cache into it before building).
if [[ "${FETCH_ONLY:-}" == 1 ]]; then exit 0; fi

want="$(awk '/^name = "wasm-bindgen"$/ { getline; gsub(/"/, "", $3); print $3 }' "$wasm/Cargo.lock")"
have="$(wasm-bindgen --version 2>/dev/null | awk '{ print $2 }' || true)"
if [[ "$have" != "$want" ]]; then
  cargo install wasm-bindgen-cli --version "$want" --locked
fi

cd "$wasm"
# The toolchain pinned by visloc-rs (rustup no longer installs it on first use).
rustup toolchain install --profile minimal
rustup target add "$TARGET"
RUSTFLAGS="-C target-feature=+simd128" cargo build --release --locked --lib --target "$TARGET"
rm -rf "$here/pkg"
wasm-bindgen --target web --no-typescript --out-dir "$here/pkg" "target/$TARGET/release/visloc_wasm.wasm"
if [[ -n "$WASM_OPT" ]]; then
  "$WASM_OPT" -O3 --enable-simd --enable-bulk-memory --enable-nontrapping-float-to-int \
    --enable-sign-ext --enable-mutable-globals -o "$here/pkg/visloc_wasm_bg.wasm.opt" "$here/pkg/visloc_wasm_bg.wasm"
  mv "$here/pkg/visloc_wasm_bg.wasm.opt" "$here/pkg/visloc_wasm_bg.wasm"
fi
ls -la "$here/pkg"
