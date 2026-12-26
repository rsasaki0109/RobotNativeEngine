- `rne-asset new` starts a project in one command, from a starter robot or from
  your own URDF (`--urdf`) and environment mesh (`--environment`). It copies and
  converts meshes, places the robot on the floor, writes a first motion and
  names what the model lacks. `rne-asset check` finds models that blow up and
  measures how well joints follow a run; `rne-asset preview` draws a scene or an
  animated run to a PNG without a GPU; `rne-asset add-environment` adds a room,
  building or terrain. See [Getting started](docs/GETTING_STARTED.md) and
  [Bring your robot](docs/BRING_YOUR_ROBOT.md).
- `mesh_collision = true` on a fixed scene object makes robots and LiDAR rays
  hit the triangles of its visual mesh.
