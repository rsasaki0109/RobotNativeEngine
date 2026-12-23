# 3D model briefs

Ready-to-paste briefs for raising the quality of RNE's environments and robots
with a coding agent. They follow the way the
[LiDAR simulator's world models](../web/lidar_sim/models/README.md) were made:
the agent writes a deterministic generator script, the script writes the GLB,
and both are committed.

Paste **Common rules** and then one brief. Do one brief per branch.

| Order | Brief | Where it shows | Why |
| --- | --- | --- | --- |
| 1 | [Robot finishes](#1-robot-finishes-go2-g1-h1) | nearly every GIF, the montage | The Go2 and the G1 are drawn in flat white; the Go2's official colours are lost in our STL conversion |
| 2 | [OpenArm lab](#2-openarm-lab) | README showcase, montage | A bare table in an empty blue void |
| 3 | [Factory cell](#3-factory-cell) | README showcase, montage | Boxes and cylinders for the hall and the conveyor |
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

## 1. Robot finishes: Go2, G1, H1

> Give the Unitree robots the look of the real machines without changing their
> official geometry.
>
> **Go2.** `scripts/convert_unitree_collada.py` flattens the official COLLADA
> meshes in `assets/robots/go2_description/dae` to STL, which drops their
> materials. Write GLBs that keep every COLLADA material as its own primitive,
> apply the COLLADA node transforms and units, and check that each GLB's bounding
> box matches the current STL's within 0.1 mm.
>
> **G1 and H1.** Their official meshes are STL and have no materials. Split each
> link's mesh into connected components and assign materials to components in a
> small table in the generator: satin light-grey shells, dark-grey joint
> housings, black rubber soles and grips, a glossy dark visor on the head. Do
> not add, move or reshape any part. Compute normals with a crease angle, so
> curved shells shade smoothly and edges stay sharp.
>
> Point only the `<visual>` meshes of the RNE URDFs at the GLBs. Leave every
> `<collision>` mesh, the vendored upstream files and their licenses unchanged,
> and record the derived files beside the existing notices. Several URDF variants
> share these meshes: list them and update them together, or say which you left.
> Tests and examples that count meshes or triangles, or pin a model hash, must be
> found before you change a file. Example 114 checks the SHA-256 of
> `g1_23dof.urdf` against its recordings, so leave that file byte for byte as it
> is: derive a new URDF with the GLB visuals and point the robot assets at it.
>
> Budget per robot: the triangle count of the official meshes, and at most 8
> materials.

## 2. OpenArm lab

> Replace the empty surroundings of the OpenArm showcase with a believable
> robotics lab. The scene is `assets/scenes/openarm_v2_showcase.rne.scene.toml`,
> drawn by `examples/90_showcase_captures/openarm.rs`. Replace
> `push_lab_dressing` with one GLB, `assets/environments/openarm_lab/lab.glb`,
> in RNE's world frame (+Y up).
>
> Keep these where they are, because physics or the camera depends on them: the
> table top, centred at (0, 0.30, 0.48) with half extents 0.725 × 0.03 × 0.31;
> the partition behind the robot, centred at (−0.10, 0.75, −0.85) with half
> extents 0.45 × 0.40 × 0.025; the robot, its pedestal, the block and the pad.
> Nothing new may come between the camera and the arms, or into the space the
> arms sweep.
>
> Build: a room with a floor, two walls and a ceiling edge, so that no background
> void is left in frame; an aluminium-extrusion bench with a slightly worn mat; a
> pegboard with tools; shelves with storage bins, a small oscilloscope and a power
> supply; cable trays and a neatly routed robot cable; a window or light panels
> that explain the light. Keep the background calm and less saturated than the
> robot, so that the grippers and the block stay the focus.
>
> Budget: 150,000 triangles, 25 materials, 10 MB.

## 3. Factory cell

> Replace the box-built hall and conveyor of the G1 inspection showcase in
> `examples/90_showcase_captures/factory.rs` (`push_dressing`, `push_conveyor`,
> `push_part`, `push_inspection_lamps`). Write the GLBs to
> `assets/environments/factory_cell/`, in RNE's world frame (+Y up).
>
> Keep the constants at the top of that file as the plan: the belt is centred on
> x = 0.40, its top is at y = 0.64, its half width is 0.15, and it runs from
> z = −1.1 to 1.6. Parts are 0.09 × 0.12 × 0.09 m. The belt's cleats must still
> move with the simulated travel and the lamps must still follow the simulated
> contact, so make the moving and switching pieces separate GLBs and keep the
> code that places them.
>
> Build: a belt conveyor with extruded side frames, rollers, a geared drive motor,
> a photo sensor and an emergency stop; machined parts with chamfers, bores and
> bolt holes; a proper stack light; an electrical cabinet with conduit; a safety
> fence; roof trusses with pendant lights; a floor with walkway markings and light
> wear. The tall grey box that hides the right of the frame looks like
> `inspection_station` in `assets/scenes/unitree_g1_factory.rne.scene.toml`. It
> has a collider: confirm it is that box, keep the collider, and give it a slim
> pedestal and screen as its visual.
>
> Budget: 200,000 triangles, 30 materials, 12 MB in all.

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
