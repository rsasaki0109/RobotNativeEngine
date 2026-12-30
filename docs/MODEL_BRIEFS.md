# 3D model briefs

Ready-to-paste briefs for raising the quality of RNE's environments and robots
with a coding agent. They follow the way the
[LiDAR simulator's world models](../web/lidar_sim/models/README.md) were made:
the agent writes a deterministic generator script, the script writes the GLB,
and both are committed.

Paste **Common rules** and then one brief. Do one brief per branch.

| Order | Brief | Where it shows | Why |
| --- | --- | --- | --- |
| Done | [Robot finishes](#1-robot-finishes-g1-and-h1) | Native robot captures | Go2, G1, Dex3 and H1 use material-aware visual meshes |
| Done | [OpenArm lab](#2-openarm-lab) | README showcase, montage | Generated lab with a fitted bench, tools and test instruments |
| Done | [Factory cell](#3-factory-cell) | README showcase, montage | Generated inspection cell with moving cleats and contact-driven stack lights |
| Done | [Apartment and mobile manipulator](#4-apartment-and-mobile-manipulator) | Browser simulator | Generated furniture and articulated robot visuals with collider fallback |

## Common rules

> Read AGENTS.md first and follow it. Work on a new branch.
>
> - Change visuals only. Do not touch collision geometry, masses, inertias,
>   joints, limits, controllers or sensor models. The replay digests of the
>   headless smoke runs must be the same before and after; record both.
> - Write each model as a deterministic Python generator (standard library or
>   numpy, fixed seed): the same run must give the same bytes. Commit the script
>   and the GLB. `web/lidar_sim/models/src/make_warehouse.py` is the example to
>   follow.
> - glTF 2.0 binary, metres, buffers and textures embedded, `TRIANGLES` only,
>   no animation, skins or extensions. Metallic-roughness PBR materials with
>   correct normals and outward winding.
> - Model real construction: panel gaps, bevelled edges that catch light,
>   fasteners, cables with slack, feet under furniture. No floating or
>   intersecting parts, no coplanar faces that flicker. Vary roughness between
>   materials; avoid pure white and pure black.
> - Do not download models or textures. Do not copy logos or brand names.
> - Render the result with the real showcase camera, look at the images, and fix
>   what looks wrong before you finish. Show before and after images.
> - Add a `PROVENANCE.md` beside new assets (generator, tool, license) and a
>   changelog fragment. Run `cargo fmt --all`, clippy and the tests of the crates
>   you changed. Say plainly what you did not run.

## 1. Robot finishes: G1 and H1

**Done.** The Go2 keeps its COLLADA colours through
`scripts/convert_unitree_collada.py`. For the G1 and H1,
`scripts/convert_unitree_stl.py` assigns finishes to connected components
of the official STLs and smooths normals up to a 38° crease. Both generators
write one GLB primitive per material and change only the visual mesh paths
in separate URDFs.

See the [G1 and Dex3](../assets/robots/g1_description/PROVENANCE.md) and
[H1](../assets/robots/h1_description/PROVENANCE.md) conversion notes.
`crates/rne_assets/tests/unitree_humanoid_visuals.rs` checks the URDFs,
triangle coordinates and winding, normals and finishes alongside
`unitree_go2_visuals.rs`. The browser and example 139 keep their STL paths.

## 2. OpenArm lab

**Done.** The [lab generator](../assets/environments/openarm_lab/make_lab.py)
builds one render-only GLB in RNE world coordinates. The OpenArm capture loads
it once per rollout and shares its 21 mesh parts across frames. The scene keeps
the original tabletop, partition, robot, pedestal, block and pad.

See the [generation and replay notes](../assets/environments/openarm_lab/PROVENANCE.md).
The headless test in `examples/90_showcase_captures/openarm.rs` checks the
150,000-triangle, 25-material and 10 MB budgets and keeps the workcell and
camera sight lines clear.

## 3. Factory cell

**Done.** [The factory generator](../assets/environments/factory_cell/make_factory.py)
builds the hall, conveyor and operator station in world coordinates. Separate
meshes follow belt travel, part poses and measured contact in
[`factory.rs`](../examples/90_showcase_captures/factory.rs). The showcase keeps
the shared scene and its colliders intact.

See the [generation and assembly notes](../assets/environments/factory_cell/PROVENANCE.md).
The example tests check geometry budgets, clearances, part dimensions, normals,
cleat motion and signal changes.

## 4. Apartment and mobile manipulator

**Done.** The [apartment generator](../web/robot_sim/models/src/make_apartment.py)
builds 28 GLBs for 31 bodies. The browser shares the chair, wheel and finger
models, swaps visuals in as they arrive and keeps the original shapes for
picking and fallback.

See the [asset and replay notes](../web/robot_sim/models/PROVENANCE.md).
Pages runs [the geometry check](../web/robot_sim/tools/check_models.py)
against the WebAssembly scene before publishing the models. It checks the
2 cm envelope, contact planes and the 250,000-triangle and 8 MB budgets.

## After a showcase model changes

The README checks pin every showcase GIF. Regenerate the capture and its catalog
entry as in [README_SHOWCASE.md](README_SHOWCASE.md#regeneration), then cut the
montage again:

```bash
cargo run -p xtask -- showcase-media-check
python3 tools/make_readme_montage.py
```
