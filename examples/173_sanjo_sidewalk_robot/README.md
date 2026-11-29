# Example 173: a sidewalk robot on real roads, with GNSS and LiDAR

```bash
cargo run --release -p sanjo_sidewalk_robot --example 173_sanjo_sidewalk_robot
cargo run --release -p sanjo_sidewalk_robot --example 173_sanjo_sidewalk_robot -- --smoke
```

At Kita-Sanjo Station, with open data only: PLATEAU buildings on the GSI
laser DEM (example 168), OSM footprints extruded from the DEM where
PLATEAU's tile ends, OpenStreetMap's roads (example 172) and the IGS sky
of 2026-11-20 13:40 JST (example 169). A delivery robot walks the OSM foot
route from example 169's depot to its three drop points and back (1.06 km)
at 1.2 m/s, with

* wheel odometry reading 1 % long and a gyro biased by 0.06 °/s;
* single-point GNSS at 2 Hz, the antenna 1 m up, ray traced (one
  reflection) through terrain and buildings under the real sky;
* a 360-beam planar LiDAR 0.5 m up, ray cast against the buildings and
  matched against a 0.25 m occupancy map rasterized from the same solids.

`rne_slam::HybridLocalizer` steers the robot, led either by GNSS (its
default policy) or by LiDAR (single-point fixes never qualify for the lead,
so GNSS only re-anchors a drifting estimate). A GNSS + odometry EKF and dead
reckoning run alongside.

```
Kita-Sanjo: 4 OSM legs, 1059 m of road; map 1258 x 1487 cells at 0.25 m (462465 occupied)
Buildings: 213 PLATEAU + 18 OSM outside PLATEAU's tile; OSM route samples inside a building: 1

Hybrid led by GNSS (single point), 30 m LiDAR: walked 1089 m in 1053 s; 2015 GNSS fixes; LiDAR in charge 5 % of scans; 44.9 s inside a building outline
localizer                      RMSE      p95      max
hybrid (steers the robot)    1.72 m   4.48 m   7.09 m
GNSS + odometry EKF          1.78 m   4.46 m   6.81 m
dead reckoning              60.10 m 132.65 m 174.41 m
stop errors: 0.22 m, 0.52 m, 0.39 m, 0.85 m

Hybrid led by LiDAR (GNSS only if RTK-grade), 30 m LiDAR: walked 1062 m in 1017 s; 2022 GNSS fixes; LiDAR in charge 100 % of scans; 5.8 s inside a building outline
localizer                      RMSE      p95      max
hybrid (steers the robot)    1.32 m   3.31 m   4.36 m
GNSS + odometry EKF          1.07 m   1.91 m   3.37 m
dead reckoning              55.43 m 121.12 m 174.50 m
stop errors: 0.40 m, 1.48 m, 0.28 m, 0.20 m

Hybrid led by LiDAR (GNSS only if RTK-grade), 60 m LiDAR: walked 1055 m in 997 s; 1982 GNSS fixes; LiDAR in charge 100 % of scans; 6.0 s inside a building outline
localizer                      RMSE      p95      max
hybrid (steers the robot)    0.49 m   1.22 m   1.86 m
GNSS + odometry EKF          1.12 m   2.02 m   3.45 m
dead reckoning              54.73 m 122.20 m 173.96 m
stop errors: 0.30 m, 0.41 m, 0.35 m, 0.11 m
```

* Dead reckoning is 55-60 m off after 17 minutes: the gyro bias alone
  turns the heading by a degree a minute.
* Single-point GNSS among these low-rise buildings holds the robot to
  1-2 m (RMSE), at most 7 m; whether it leads the hybrid or feeds a plain
  EKF makes little difference.
* Led by a 60 m LiDAR on the PLATEAU map, the hybrid holds 0.49 m (max
  1.9 m) and every drop lands within 0.11-0.41 m. With a 30 m LiDAR the
  stretches between sparse buildings leave it 1.3 m RMSE.
* The default `HybridLocalizerConfig` is not enough here: before taking
  example 152's settings for PLATEAU streets (degeneracy-aware scan
  matches, GNSS re-anchoring, wheel and gyro calibration), a hand-over to
  LiDAR along a featureless street left the estimate standing while the
  robot walked on, 52 m off before GNSS took back over. The LiDAR-led runs
  without GNSS re-anchoring lost the robot for good once the route left
  the mapped buildings.
* "Inside a building outline" counts the time the true position is within
  a footprint: OSM's road centrelines brush PLATEAU footprints in places
  (one route sample is inside one), and the robot follows centrelines with
  no obstacle avoidance. The map is the simulation's own world, so map
  errors are not modelled.
