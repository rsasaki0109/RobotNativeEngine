#!/usr/bin/env bash
# Writes the captured scenes the simulator loads (scenes/*.splat) from RNE's
# environment assets. They are generated, not committed.
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
root="$(cd "$here/../.." && pwd)"
mkdir -p "$here/scenes"
# Dr Johnson: turned so the room's length runs along x, floor at z = 0.
node "$here/tools/make_splat.mjs" \
  "$root/assets/environments/voxel51_drjohnson_3dgs/voxel51_drjohnson.rne.splat.toml" \
  "$here/scenes/drjohnson.splat" --yaw 63.7 --shift 0,0,0.25
