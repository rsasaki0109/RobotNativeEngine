# Bring your robot and environment

Reference for `rne-asset new --urdf`, `rne-asset add-environment` and
`rne-asset check`. For a walkthrough, start with
[Getting started](GETTING_STARTED.md).

## What can be imported

| | Accepted | Not accepted |
| --- | --- | --- |
| Robot | URDF | xacro (expand it first), SDF. MJCF opens in the [workbench](ROBOT_WORKBENCH.md) but not here |
| Meshes | STL, OBJ, glTF, GLB | COLLADA `.dae`: left out with a warning, and the link is drawn as its collision shape. Convert it, for example in Blender |
| Environment | STL, OBJ, glTF, GLB; also [PLATEAU cities](PLATEAU_IMPORT.md) | |

`package://name/path` is looked up in every directory above the URDF and in
each `--package-root`. A mesh that cannot be found stops the import, and the
error lists all of them.

Everything is copied, so the project keeps working when the original moves.
Collision meshes that are not STL are converted to it.

## Keys in `robot.rne.robot.toml`

`new` writes these under `[urdf]`. Several differ from the engine's defaults,
which are kept for older assets; copy them when you write a file by hand.

| Key | Written as | Meaning |
| --- | --- | --- |
| `path` | `robot/robot.urdf` | The model, relative to this file |
| `base_body_type` | `fixed` or `dynamic` | Bolted to the world, or free to move and fall. The default, `kinematic`, holds the base still |
| `initial_translation_m` | On the floor | Position of the root link |
| `initial_rotation_rpy` | `[-pi/2, 0, 0]` | Turns the URDF's +Z up into the engine's +Y up |
| `articulation` | `true` | Joints have motors. Without it the links do not hold together in physics |
| `multibody` | `true` | Reduced-coordinate joints, which cannot drift apart |
| `weld_fixed_children` | `true` | Links behind fixed joints move with their parent |
| `use_joint_origin_rpy` | `true` | Use the rotation in each joint's `<origin rpy>` |
| `use_declared_inertial_masses` | `true` | Use `<inertial>`. The default ignores it |
| `self_collisions` | `false` | Links of one robot pass through each other. Turn it on once the collision shapes do not overlap |
| `convex_mesh_collisions` | When possible | Each collision mesh becomes its convex hull. Needs one collision element per mesh link |
| `preserve_collision_parts` | Otherwise | Keep a link's collision elements apart. Meshes become bounding boxes; [bake them](COLLISION_BAKE.md) for a closer fit |

## Warnings about the model

| Warning | Why it matters |
| --- | --- |
| no `<inertial>` | The link gets a default mass, 5 kg for the base and 1 kg for others, so it does not move like the real one |
| no `<limit>` | The joint turns or slides without end |
| zero is outside `<limit>` | Joints start at zero, so this one snaps to its limit in the first step. Common on quadruped knees |
| `<mimic>` is not enforced | Command the follower as well as the leader. The generated demo does |
| no `<collision>` geometry | The robot falls through the floor |
| probably in millimetres | Add `scale="0.001 0.001 0.001"` to the `<mesh>` |

## When the check fails

`check` stops at the first sign that a simulation is broken: a link that jumps
in the first step, moves faster than 30 m/s, stops having a finite position,
or a contact with an impossible impulse. Look at the first frame with
`rne-asset preview <scene>` and try these in order.

1. **Something overlaps at the start.** The robot is inside the floor, a wall
   or the environment. Raise or move it with `initial_translation_m`.
2. **A bolted-down robot touches the floor.** A link that can only turn about
   the vertical, such as an arm's first joint, cannot yield to a contact, and
   the solver diverges. Keep moving links at least 2.5 cm above the floor.
   `new` does.
3. **Wrong units.** If the robot is a speck or fills the sky next to the 1 m
   grid, its meshes are in millimetres.
4. **Wrong inertia.** Exporters sometimes write inertia a thousand times too
   small. Set `use_declared_inertial_masses = false`; if the check then passes,
   fix the `<inertial>` elements.
5. **Links of the robot collide with each other.** Set `self_collisions = false`.

These notes do not fail the check:

- **"link sank".** With no commands, joints only resist motion, so an arm sags
  and a legged robot folds. That is expected; run a controller.
- **"joints fell behind their targets".** The joint did not reach what the run
  file asked for. It met something, hit its limit, or its `<limit effort>` is
  too small for the load. A legged robot needs a balancing controller to stand;
  see [Go2](GO2_LOCOMOTION.md) and [G1](G1_LOCOMOTION.md).

## Environments

`add-environment` copies the file and adds an object to the scene:

```toml
[[objects]]
name = "room"
translation_m = [0.0, 0.0, 0.0]
rotation_rpy_rad = [0.0, 0.0, 0.0]
mesh_collision = true

[objects.visual]
shape = "mesh"
path = "environment/room/room.glb"
scale = [1.0, 1.0, 1.0]
```

`mesh_collision = true` makes the object collide with the triangles of its
visual mesh. It works for `fixed` objects only, because triangles have no
volume or mass. Give things that move a simple shape instead:

```toml
[[objects]]
name = "crate"
translation_m = [1.0, 0.2, 0.0]
body_type = "dynamic"
mass_kg = 3.0
visual = { shape = "mesh", path = "crate.glb" }
collision = { shape = "box", size_m = [0.4, 0.4, 0.4] }
```

The scene also has a flat 40 x 40 m floor at `y = 0`. If your environment has
its own floor, or goes below zero, set `enabled = false` under `[ground]`.

STL files are taken as +Z up and the others as +Y up; `--up` overrides that.

## Known gaps

- `[lidar]` in a robot file works for `kind = "diff_drive"` robots only. For a
  URDF robot it is ignored; add the sensor from Rust, or use the workbench.
- `check` and `preview` run the built-in controllers, not plugins.
- Joint positions in a replay are the commanded ones for joints under position
  control. `check` measures the real angles from the links.
- Python environments in `rne_py` are fixed; they cannot load your scene.
