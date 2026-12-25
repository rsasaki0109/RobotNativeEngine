- `rne_py.SceneSim` loads any `.rne.scene.toml`, so Python can simulate and train
  on your own robot and environment. It commands joints by name (position,
  velocity or effort) and reads joints, body poses and velocities, contacts and
  LiDAR. `rne_ai::SceneSim` is the Rust side. Scenes can run in parallel on
  Python threads. Example 169 trains a policy on a project made by
  `rne-asset new`, in plain Python or with Gymnasium and Stable-Baselines3.
