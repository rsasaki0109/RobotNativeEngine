# Apartment and mobile manipulator

All geometry and textures here are original procedural work for the browser
simulator. They are dual licensed under MIT or Apache-2.0 at your option.
No external models, textures, fonts or branding were used.

## Reproduce

Run from the repository root after `web/robot_sim/build.sh` has built `pkg/`.
The checked-in files used Python 3.13, NumPy 2.5.5 and zlib 1.3. The seed is
152. The scene reader uses Node.js and the local no-modules WebAssembly build.

```sh
python3 -B web/robot_sim/models/src/make_apartment.py
python3 web/robot_sim/tools/check_models.py
node web/robot_sim/tools/scene.cjs --smoke
```

[make_apartment.py](src/make_apartment.py) models the furniture, room finishes,
loose objects and robot. It generates the wood grain, woven cloth, screen
reflection, floor boards, tile and fixed contact shading. [mesh.py](src/mesh.py)
writes indexed glTF 2.0 triangles, normals, metallic-roughness materials and
embedded PNGs directly. It converts construction dimensions in millimetres
to metres in the body's frame and exports (x, z, −y) for glTF. The loader
rotates once about X to restore Z up. A further half turn around body X
puts the right wheel hub outside and the right pad inside. Both chairs use
the same local mesh and the worker's individual poses.

The fridge and the counter overlap by 35 cm in the original plan. The full
counter includes a removable end bay. The page hides this bay when the fridge
is installed, keeping the narrow return behind it. The shallow sink, the low
door casings and the compact cushions follow the sensor silhouette. The
articulated visuals follow the existing joint poses, including the close
overlap of adjacent links when folded.

## Verification

[check_models.py](../tools/check_models.py) reads the binary meshes and calls
[scene.cjs](../tools/scene.cjs) for the actual scene and layout. For each
body it checks triangles against the union of its colliders expanded by
20 mm, bisecting triangles that span parts. In the reverse direction it
samples exposed box, sphere and cylinder surfaces at 10 mm spacing or finer,
including rims and corners, and checks point-to-triangle distances. This
direction is a sampling test. The floor, table tops and inner finger pads
also have plane checks to 1 µm, with area and span checks allowing for
bevels and rib grooves. The check caps both file and instance triangle counts
at 250,000 and total file size at 8,000,000 bytes.

The headless smoke runs use default options and SHA-256 over the float32
body poses and status JSON every 20 steps. Drive uses 0.3 m/s and 0.1 rad/s
for 5 s. Ready runs for 5 s. Fetch requests the red cube at (7.6, 5.42) m
and runs for 100 s. Both fetch replays reached Done.

| Run | Before | After |
| --- | --- | --- |
| drive | `810298ade6b5f17150dd28774817173767c300b75fd3597bdb58673f98cf942f` | `810298ade6b5f17150dd28774817173767c300b75fd3597bdb58673f98cf942f` |
| ready | `f19de52d05634fd6156d0a0e011957fe1c551200fe38ecc0fa73f540139c99eb` | `f19de52d05634fd6156d0a0e011957fe1c551200fe38ecc0fa73f540139c99eb` |
| fetch | `c30067226a35d4f20ca4e09cd25da43dac608b17acf9e2d5d75baac0523eab96` | `c30067226a35d4f20ca4e09cd25da43dac608b17acf9e2d5d75baac0523eab96` |

## File budgets

The full set has 119,772 triangles counting shared assets once per body,
before hiding the counter end bay. Regenerating the files twice gave
identical bytes.

| GLB | Triangles | Bytes |
| --- | ---: | ---: |
| `bed.glb` | 4,356 | 145,972 |
| `blue_cube.glb` | 300 | 6,448 |
| `bookshelf.glb` | 14,280 | 484,096 |
| `cardboard_box.glb` | 156 | 30,208 |
| `chair.glb` | 3,372 | 95,880 |
| `coffee_table.glb` | 1,708 | 62,592 |
| `counter.glb` | 7,596 | 191,244 |
| `desk.glb` | 2,244 | 71,716 |
| `dining_table.glb` | 3,324 | 91,272 |
| `floor.glb` | 12 | 1,443,176 |
| `fridge.glb` | 2,232 | 67,172 |
| `green_cube.glb` | 300 | 6,452 |
| `plant.glb` | 13,888 | 881,008 |
| `red_cube.glb` | 300 | 6,448 |
| `robot_base.glb` | 6,624 | 166,184 |
| `robot_finger.glb` | 484 | 17,172 |
| `robot_forearm.glb` | 2,784 | 67,072 |
| `robot_hand.glb` | 760 | 22,460 |
| `robot_turret.glb` | 2,188 | 44,984 |
| `robot_upper_arm.glb` | 2,784 | 67,076 |
| `robot_wheel.glb` | 5,360 | 112,724 |
| `robot_wrist.glb` | 1,468 | 34,596 |
| `side_table.glb` | 8,080 | 205,196 |
| `sofa.glb` | 11,292 | 309,576 |
| `tv_stand.glb` | 5,724 | 155,392 |
| `walls.glb` | 6,372 | 150,068 |
| `wardrobe.glb` | 2,268 | 74,044 |
| `yellow_cube.glb` | 300 | 6,452 |
| **Total** | **110,556** | **5,016,680** |
