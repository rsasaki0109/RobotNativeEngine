# Inspection cell

The eight GLBs and the floor artwork are original procedural assets for the
factory sequence in example 90. They are dual licensed under MIT or Apache-2.0,
at your option, like the engine. No external meshes, fonts or textures are used.

Run `python3 assets/environments/factory_cell/make_factory.py` from the repository
root with NumPy installed. The checked-in files were generated with Python 3.13,
NumPy 2.5.5 and zlib 1.3. The script builds the geometry, paints the embedded
floor PNG with seed 2003 and writes glTF 2.0 binary directly. It creates one
triangle primitive per material per file. The eight files total 43,044 triangles,
29 material entries and 2,101,244 bytes.

## Assembly

- `cell.glb` uses world coordinates in metres with +Y up. Its 0.30 m belt is
  centred at x = 0.40 m. The top run at y = 0.64 m spans z = −1.10 to 1.60 m.
  The roof is above the fixed camera's field of view. A lower pendant lights
  the fenced bay.
- `cleat.glb` uses a belt-surface origin. Both ribs move together at 0.12 m
  pitch, leaving a flat central lane for the free bodies.
- `alloy.glb`, `brass.glb` and `anodised.glb` use body-centred origins. The
  bores run across the belt to leave a solid top for the fingertip.
- `amber.glb` and `green.glb` are the interchangeable lenses. Each switches
  on measured contact. `opal.glb` fits around the spacer below the active lens.

The example substitutes these visuals only while building its render scene.
Hiding the 0.22 × 1.18 × 0.22 m box at (1.00, 0.59, −0.30) in a comparison
render confirmed that it was `inspection_station`. Its collider and the shared
scene remain intact. Examples 14 (with the factory scene), 39, 40 and 77
still use the original scene. The separate dynamic scene is unchanged too.

The factory smoke run and its replay ended at `0x5ee26307e3e3b3d9` both before
and after the visual change. Run the asset and placement tests with
`cargo test --locked -p showcase_captures --example 90_showcase_captures`.
