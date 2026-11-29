# Example 167: a real storm, felt by a drone and a LiDAR

```bash
cargo run --release -p hachijojima_storm --example 167_hachijojima_storm
cargo run --release -p hachijojima_storm --example 167_hachijojima_storm -- --smoke
```

JMA's AMeDAS station 八重見ヶ原 (Hachijojima airport, 44262) recorded a rain
band with a strong southerly wind on 2026-11-28 between 06:00 and 08:50 JST
([`assets/weather`](../../assets/weather/README.md), 出典：気象庁).
`rne_opendata::parse_amedas_point_json` reads the ten-minute observations;
each one drives

* a quadrotor holding station 30 m up, with `rne_robot::MultirotorAero`
  (linear rotor drag 0.35 /s) taking the wind from
  `WeatherObservation::wind_world_m_s`, interpolated between observations.
  The flight controller feeds the drag forward and tilts into the wind;
  past about 17 m/s it runs out of acceleration and is blown downwind;
* a 32-beam LiDAR (360 x 32 rays) in a ring of concrete walls 60 m away,
  with `rne_sensor::LidarAtmosphere` from
  `WeatherObservation::lidar_atmosphere` (rain rate from the ten-minute
  precipitation; snow at or below 0.5 °C; fog from visibility where
  reported). `returns` is the share of wall returns relative to clear air.

```
AMeDAS 八重見ヶ原 (Hachijojima airport) 2026-11-28; LiDAR clear-air: 11520 wall returns, mean intensity 0.012
JST      wind  from    rain |  max tilt  max off |  returns  intens.
06:00  19.4 m/s  180°    6 mm/h |     29.8°  991.4 m |    90.5%    0.011
06:10  16.0 m/s  180°    6 mm/h |     29.8°  991.3 m |    90.1%    0.011
06:20  14.3 m/s  202°    6 mm/h |     29.8°  328.9 m |    90.3%    0.011
06:30  13.4 m/s  202°   12 mm/h |     25.6°    0.0 m |    81.7%    0.011
06:40  12.0 m/s  180°    9 mm/h |     23.2°    0.0 m |    86.1%    0.011
06:50  10.8 m/s  202°   18 mm/h |     23.0°    0.0 m |    74.1%    0.010
07:00  11.9 m/s  180°   15 mm/h |     24.5°    0.0 m |    77.5%    0.010
07:10  12.8 m/s  180°   12 mm/h |     24.5°    0.0 m |    81.7%    0.011
07:20  11.2 m/s  202°   27 mm/h |     21.8°    0.0 m |    63.3%    0.009
07:30   9.3 m/s  202°   12 mm/h |     23.3°    0.0 m |    81.1%    0.011
07:40  12.1 m/s  202°   42 mm/h |     23.3°    0.0 m |    48.6%    0.007
07:50  11.7 m/s  202°   57 mm/h |     24.4°    0.0 m |    37.3%    0.006
08:00  12.7 m/s  202°   39 mm/h |     24.4°    0.0 m |    51.6%    0.008
08:10  11.2 m/s  225°    3 mm/h |     21.8°    0.0 m |    95.1%    0.012
08:20   6.1 m/s  270°    3 mm/h |     13.4°    0.0 m |    95.3%    0.012
08:30   6.7 m/s  248°    3 mm/h |     16.9°    0.0 m |    94.9%    0.012
08:40   8.5 m/s  248°   15 mm/h |     23.2°    0.0 m |    77.8%    0.010
08:50  12.0 m/s  248°   54 mm/h |     23.2°    0.0 m |    40.3%    0.006
```

At 06:00-06:20 the 14-19 m/s wind is more than the drone can hold: it
saturates its 30° tilt, drifts up to a kilometre and flies back once the
wind drops. Holding against 12 m/s takes 23° of tilt. The heaviest
ten minutes (9.5 mm, 57 mm/h at 07:50) leave 37 % of the wall returns and
halve their intensity.

AMeDAS reports ten-minute means; gusts are not modelled. See
[docs/OPEN_DATA.md](../../docs/OPEN_DATA.md).
