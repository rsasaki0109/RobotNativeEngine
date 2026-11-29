- `rne_robot::MultirotorAero`: steady wind with linear rotor drag on `MultirotorFlight`;
  the controller feeds it forward within its tilt and acceleration limits and is blown
  downwind beyond them. `rne_opendata::WeatherObservation::wind_world_m_s` and
  `lidar_atmosphere` map JMA AMeDAS observations onto it and onto
  `rne_sensor::LidarAtmosphere` (rain, snow, fog). Example 167 replays a real rain band
  at Hachijojima airport on a drone and a LiDAR.
