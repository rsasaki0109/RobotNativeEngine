# rne_py

Python bindings for [Robot Native Engine](https://github.com/rsasaki0109/RobotNativeEngine).

```bash
pip install rne_py
```

Installing from source needs a Rust toolchain (see `rust-toolchain.toml`):

```bash
pip install "git+https://github.com/rsasaki0109/RobotNativeEngine#subdirectory=crates/rne_py"
# or, from a checkout
pip install ./crates/rne_py
```

```python
import rne_py

episode = rne_py.DiffDriveEpisode(goal_x_m=1.0, max_steps=300)
step = episode.reset()
while not step.done:
    step = episode.step(6.0, 6.0)
```

Your own robot and environment, from any `.rne.scene.toml` such as the one
`rne-asset new my_sim` writes. `SceneSim` came after 0.4.0; if
`rne_py.SceneSim` is missing, install from source as above:

```python
sim = rne_py.SceneSim("my_sim/main.rne.scene.toml", hz=240.0)
sim.step(velocities={"left_wheel_joint": 8.0, "right_wheel_joint": 6.0}, steps=240)
print(sim.joint_positions, sim.body_pose("starter"), sim.lidar_ranges_m()[:5])
```

[Getting started](https://github.com/rsasaki0109/RobotNativeEngine/blob/main/docs/GETTING_STARTED.md#7-train-in-python)
explains it, and `examples/171_own_scene_rl` trains a policy with it.
