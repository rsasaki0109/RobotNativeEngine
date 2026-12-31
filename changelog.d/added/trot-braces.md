- `rne_locomotion`: after `TrotController::reset_on_feet` the trot can stand wider and lower for a while on slopes and beside steps
  (`TrotParams::brace_wider_m`, `brace_lower_m` and `brace_s`, by default not at all). `TrotController::step_off` starts it from
  standing without forgetting the slope.
