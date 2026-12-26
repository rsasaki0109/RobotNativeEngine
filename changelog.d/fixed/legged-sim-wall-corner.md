- Legged robot simulator: beside a wall or a pillar the lying Go2 could be thrown across the room, when a corner came into its side or its head touched
  the wall. The body and the thighs now touch the ground along their long edges too, and `QuadrupedTerrainSim::set_recovery_speed_m_s`
  limits how fast what is inside the ground is pushed out. It also gets up on slopes without tipping over: `TrotController::reset_on_feet`
  takes the slope from the feet at once.
