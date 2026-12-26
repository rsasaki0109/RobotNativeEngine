- Legged robot simulator: after a fall the Go2 gets up by its own motors and sensors. It folds its legs, rolls over onto its belly and pushes
  itself up; only when that fails five times is it set on its feet, and the page says so. *Throw it down* drops it turned any way. The
  gait evaluation has four new tasks for it, and your own gait can take it on (`gets_up`), as `web/bridge/trot_gait.py` does.
