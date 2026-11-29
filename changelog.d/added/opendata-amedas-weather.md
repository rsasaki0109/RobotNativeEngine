- `rne_gnss::SurfaceWeather` and `AtmosphereConfig::truth_weather`: measured pressure,
  temperature and humidity set the true troposphere while the receiver keeps correcting
  with the standard atmosphere. `rne_opendata::weather` reads JMA AMeDAS ten-minute
  observations (pressure, temperature, humidity, wind, precipitation, visibility);
  `assets/weather/` bundles Tsukuba on 2026-11-26, and example 165 applies it to the
  real sky.
