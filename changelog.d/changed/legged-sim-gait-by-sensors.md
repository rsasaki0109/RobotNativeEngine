- Legged robot simulator: the built-in gait goes by its sensors alone. It no longer reads the body's true speed and
  lean, but estimates them from its legs and IMU.
- `rne_locomotion`: `TrotController::update_on_ground` brings a standing foot to the height of its ground faster.
