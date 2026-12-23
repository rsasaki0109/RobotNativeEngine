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
| 4 | [Apartment and mobile manipulator](#4-apartment-and-mobile-manipulator) | browser simulator | The furniture and the robot are drawn as their collision boxes |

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

> Give the browser mobile manipulator simulator (`web/robot_sim`) real furniture
> and a real-looking robot. `buildScene` in `app.js` draws every body as its
> collision boxes, cylinders and balls. Load a GLB for each body instead, by body
> name, and fall back to the current shapes if it is missing.
>
> The plan is `sim/src/world.rs`: 10 × 8 m, z up, a living room to the west, a
> kitchen to the north-east and a bedroom to the south-east. The robot is
> `sim/src/robot.rs` and `sim/src/arm.rs`. The simulated LiDAR and cameras see the
> colliders, so each model must stay within 2 cm of its colliders, and table tops
> must match exactly: cubes rest on them. The simulated camera takes its colours from
> the colliders too, so leave `world.rs` alone and keep the page's colours close to
> it. Author each GLB in its body's own frame.
> glTF is +Y up and the page is z up; convert once, in the loader.
>
> Furniture: sofa with cushions, coffee table, bookshelf with books, side table,
> television on a stand, plant with leaves, kitchen counter with sink, hob and
> cupboard fronts, fridge, dining table and chairs, bed with bedding, wardrobe,
> desk. Walls get skirting boards and door frames, and floors get wood and tile.
>
> Robot: one GLB per body. A white shell with a dark base and orange accents (the
> colours in `robot.rs`), wheels with tread, casters, a LiDAR puck, a camera
> housing, arm links with visible joint housings, and gripper fingers with ribbed
> pads. The inner faces of the fingers must match the colliders.
>
> `vendor/three.js` is a trimmed bundle: rebuild it with the glTF loader as
> `web/lidar_sim/tools/make_three.sh` does, and add the GLBs to the Pages
> workflow. Clicks on the floor and on furniture must still place goals, and
> walls must still be see-through.
>
> Budget: 250,000 triangles and 8 MB in all, because phones load this page. Run
> the simulator's tests, then pick up the red cube and bring it to the dining
> table in a browser.

## After a showcase model changes

The README checks pin every showcase GIF. Regenerate the capture and its catalog
entry as in [README_SHOWCASE.md](README_SHOWCASE.md#regeneration), then cut the
montage again:

```bash
cargo run -p xtask -- showcase-media-check
python3 tools/make_readme_montage.py
```
