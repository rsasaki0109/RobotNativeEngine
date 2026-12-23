# H1 visual derivatives

Run `python3 scripts/convert_unitree_stl.py` from the repository root with
Python 3.9+ and NumPy. The generator uses no randomness or external assets.
The 21 files in `glb/` come from the matching binary STLs in `meshes/`.
The meshes and walking description derive from Unitree RL Gym under
[BSD-3-Clause](LICENSE.unitree_rl_gym). See [UPSTREAM.md](UPSTREAM.md)
for the revision and walking conversion.

`h1.rne.visual.urdf` differs from `h1.rne.urdf` only in visual mesh filenames.
Both use 282,924 triangles. Positions in metres, winding, existing lettering
and collision references come from the original. RNE computes angle-weighted
normals with a 38° crease threshold and groups whole edge-connected components
by finish. The open helmet, neck supports and torso share a continuous outer
surface, so they all receive gloss graphite. Both elbow meshes have separate
rubber end caps.
