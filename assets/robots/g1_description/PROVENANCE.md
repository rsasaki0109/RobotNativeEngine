# G1 visual derivatives

Run `python3 scripts/convert_unitree_stl.py` from the repository root with
Python 3.9+ and NumPy. The generator uses no randomness or external assets.
The 52 files in `glb/` come from the matching binary STLs in `meshes/`.
The meshes and 23- and 29-DoF descriptions come from Unitree ROS under
[BSD-3-Clause](LICENSE.unitree_ros). The walking descriptions also derive
from Unitree RL Gym under [BSD-3-Clause](LICENSE.unitree_rl_gym).
[UPSTREAM.md](UPSTREAM.md) records both revisions and the walking conversions.

| Input | Visual derivative | Triangles |
| --- | --- | ---: |
| `g1_23dof.urdf` | `g1_23dof.rne.visual.urdf` | 401,112 |
| `g1_29dof_with_hand.urdf` | `g1_29dof_with_hand.rne.visual.urdf` | 618,686 |
| `g1_12dof.rne.urdf` | `g1_12dof.rne.visual.urdf` | 391,380 |
| `g1_12dof_hulls.rne.urdf` | `g1_12dof_hulls.rne.visual.urdf` | 391,380 |

Only visual mesh filenames change. Positions in metres, winding, existing
lettering and collision references come from the originals. RNE assigns
finishes to whole edge-connected components and computes angle-weighted
normals with a 38° crease threshold. Each GLB groups triangles by finish.
The open helmet and neck form a single surface and share the visor finish.
Each Dex3 fingertip has a separate rubber pad. The stock rubber hand and
forearm form one component. The walking models retain their original waist gap.
