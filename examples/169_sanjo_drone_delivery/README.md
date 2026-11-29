# Example 169: a delivery drone in a real town on a real afternoon

```bash
cargo run --release -p sanjo_drone_delivery --example 169_sanjo_drone_delivery
cargo run --release -p sanjo_drone_delivery --example 169_sanjo_drone_delivery -- --smoke
```

Every input is open data for Kita-Sanjo Station on 2026-11-20 from 13:40
JST:

| What | Open data | Bundled |
|------|-----------|---------|
| Buildings | PLATEAU 2025 Sanjo City (CC BY 4.0) | example 46's CityGML |
| Ground | GSI DEM5A, voids filled from DEM10B (出典：国土地理院) | `assets/terrain/` |
| Wind | JMA AMeDAS 三条 (54396), 0.9 km away, ten-minute means (出典：気象庁) | `assets/weather/amedas_54396_20261120_12.json` |
| GNSS sky | IGS broadcast ephemerides of that day (CC BY 4.0) | `assets/gnss/brdc_20261120_0305.rnx` |

A delivery drone (`MultirotorFlight` limited to 10 m/s and 4 m/s²,
`MultirotorAero` with 0.35 /s rotor drag) flies from a depot to three drop
points and back. Each leg cruises 15 m above the highest roof or ground
within 10 m of its path, descends to 3 m above the ground at the drop,
hovers 10 s and climbs out. The station wind is carried from the 10 m
anemometer to the drone's height with a suburban power law
(`WeatherObservation::wind_world_at_height_m_s`, α = 0.22). The drone
steers horizontally on its GNSS fix (the receiver's built-in single-point
solution at 2 Hz, ray traced through the terrain and buildings with one
reflection) and vertically on a rangefinder (truth). The baseline flies
the same plan in still air with perfect positioning.

```
Kita-Sanjo 2026-11-20 13:40 JST: 213 PLATEAU buildings on the GSI DEM; AMeDAS Sanjo wind 2.2-7.0 m/s at 10 m

Still air, perfect positioning
leg                cruise    wind hover tilt   GNSS crz  GNSS drop  drop err   min clr   time
depot -> drop 1    27.7 m  0.0m/s       0.0°          -          -    0.00 m    16.0 m    63s
drop 1 -> drop 2   26.4 m  0.0m/s       0.0°          -          -    0.00 m    15.0 m    47s
drop 2 -> drop 3   26.0 m  0.0m/s       0.0°          -          -    0.00 m    15.0 m    45s
drop 3 -> depot    28.1 m  0.0m/s       0.0°          -          -    0.00 m    19.8 m    53s

Real wind, real-sky GNSS (SPP) + rangefinder
leg                cruise    wind hover tilt   GNSS crz  GNSS drop  drop err   min clr   time
depot -> drop 1    27.7 m  8.8m/s      14.0°     0.69 m     0.61 m    0.47 m    16.0 m    69s
drop 1 -> drop 2   26.4 m  8.6m/s      12.8°     0.32 m     0.58 m    0.55 m    15.0 m    54s
drop 2 -> drop 3   26.0 m  8.5m/s      13.5°     0.66 m     0.61 m    0.56 m    15.0 m    76s
drop 3 -> depot    28.1 m  8.4m/s      13.8°     0.81 m     1.28 m    1.33 m    18.3 m    73s
```

The 13:40 westerly (7.0 m/s at 10 m, 8.4-8.8 m/s at cruise height) costs
13-14° of tilt to hold a drop point and adds 6-29 s per leg. Drops land
0.5-1.3 m from the target: the error is the single-point GNSS fix among the
buildings at 3 m above the ground (0.6-1.3 m there against 0.3-0.8 m at
cruise). Cruise never comes closer than 15 m to a roof.

Not modelled: gusts (AMeDAS gives ten-minute means), turbulence in the lee
of buildings, and the drop itself. See [docs/OPEN_DATA.md](../../docs/OPEN_DATA.md).
