#!/usr/bin/env bash
# Rebuilds vendor/three.js: three.js r186 and OrbitControls and GLTFLoader, only the classes in three_entry.js,
# bundled and minified with esbuild (needs npm). The bundle is committed; run this when the page
# needs another class.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
(cd "$work" && npm init -y >/dev/null && npm install --silent three@0.186.0 esbuild@0.25)
cp "$here/three_entry.js" "$work/entry.js"
"$work/node_modules/.bin/esbuild" "$work/entry.js" --bundle --minify --format=esm \
  --outfile="$here/../vendor/three.js"
cp "$work/node_modules/three/LICENSE" "$here/../vendor/three.LICENSE"
