- `MultirotorFlight` drones are pushed only along their up axis: they no longer dive
  faster than free fall, and lean to where their thrust points, also when they climb
  or sink. Thrust and lean lag together by `attitude_response_s`, so a speed can
  exceed its limit a little. `most_acceleration_m_s2` tells what a drone can do
  towards a direction. The race (example 129) plans its turns with it; the race and
  the PLATEAU flight are recorded anew.
