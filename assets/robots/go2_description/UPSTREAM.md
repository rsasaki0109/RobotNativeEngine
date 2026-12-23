# Unitree Go2 model provenance

- Source: `unitreerobotics/unitree_ros`
- Commit: `d96d8f63ae17a7108d4f7229c00ef875ba7129c9`
- Upstream path: `robots/go2_description`
- License: BSD-3-Clause; see `LICENSE.unitree_ros`

The URDF and seven DAE visual meshes are vendored unchanged. RNE applies the
Z-up to Y-up conversion through `unitree_go2.rne.robot.toml`; core URDF types
are not modified to fit Unitree.

`scripts/convert_unitree_collada.py` generates two derived sets for RNE's mesh
loader:

- `glb/` and `go2_description.rne.visual.urdf`: the upstream triangles, normals
  and colours, one primitive per material. The robot assets and `go2_arm.rne.urdf`
  use these. COLLADA gives only a colour, so the roughness is RNE's choice.
- `stl/` and `go2_description.rne.urdf`: the same triangles without materials.
  Example 139 pins this file's SHA-256, and the headless dynamics examples
  embed it.

The two URDFs differ only in their mesh paths.
