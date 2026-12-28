# Ray-traced GNSS, libgnss++ RTK, and GNSS / LiDAR localization

`rne_gnss` simulates what GNSS receivers measure among buildings by ray
tracing every satellite's signal through the scene, on two frequencies and
with carrier phase. [libgnss++](https://github.com/rsasaki0109/gnssplusplus-library)
solves single-point, RTK and moving-baseline RTK positions from those
observations through `adapters/gnsspp/rne_adapter_gnsspp`. `rne_slam`'s
`HybridLocalizer` uses the GNSS solutions outdoors and LiDAR Monte Carlo
localization indoors. The simulation is deterministic, ROS-free and
renderer-free; libgnss++ stays in the adapter.

[Example 151](../examples/151_gnss_lidar_navigation/README.md) drives a robot
with two antennas through a downtown street grid (signalised intersections,
traffic that obeys the signals) from a plaza along the main street into an
office and back, with an RTK base station on a rooftop.

![Example 151 rendered in 3D by RNE: GNSS outdoors, LiDAR indoors](media/gnss-lidar-navigation-3d.gif)

## What the simulation models

| Stage | Model |
|-------|-------|
| Time, geodesy | GPS week / time of week; exact WGS-84 geodetic ↔ ECEF ↔ local ENU. |
| Satellites | Keplerian orbits; the nominal 24-slot GPS constellation, a Galileo Walker 24/3/1, QZSS (three quasi-zenith satellites with apogee over 135° E, one geostationary at 127° E), and BeiDou-3 (24 MEO, three IGSO crossing 118° E, geostationary satellites at 80, 110.5 and 140° E). Or the real sky of a date from IGS broadcast ephemerides (RINEX 3, see [Real skies](#real-skies-igs-broadcast-ephemerides)). Exported as broadcast ephemerides (`NavigationMessage`) that reproduce the simulated orbits to 0.1 mm with the IS-GPS-200 algorithm (BeiDou's to within 5 cm with the BeiDou ICD's); BeiDou's use the CGCS2000 constants, BeiDou time (GPS time − 14 s) and, for the geostationary satellites, the BeiDou ICD's frame tilted by 5°, so libgnss++ places every satellite where the simulation did. The satellite clock carries the relativistic term `F·e·√A·sin E` (up to 65 m for QZSS's e = 0.075) that receivers correct from the ephemeris. |
| Signal flight | Satellite position at transmission (light-time iteration) and the Sagnac rotation. |
| Scene | Axis-aligned boxes and a `TriangleMesh` of arbitrary buildings (for example PLATEAU LOD2, through a BVH), with a reflection loss per material (concrete 8 dB, glass 4 dB, metal 2 dB; `ABSORBER` for poles and trunks, which block but are not traced as reflectors), a ground plane (12 dB), and foliage volumes that attenuate every path by its length inside them (dB/m). Surfaces beyond `max_interaction_distance_m` are not traced; mesh triangles smaller than `min_reflector_area_m2` (4 m², about a Fresnel zone) are not specular reflectors, and two-bounce paths can be limited to the `max_multi_bounce_facets` nearest facets. |
| Direct path | A ray toward each satellite; any box blocks it. |
| Reflections | Up to `max_reflections` (default 2) specular bounces off walls and the ground by the image method: the look direction is the satellite direction mirrored through the facet sequence, and the ray is traced forward through every facet, bounds and occluders included. Excess path `Σ|Pᵢ − Pᵢ₋₁| − (Pk − A)·u`. |
| Diffraction | For blocked satellites, the point on each box edge, and on each convex crease of a mesh object (roof outlines, building corners), minimising the path (Keller's law for a plane wave), when both legs are clear. Loss is the ITU-R P.526 knife-edge `J(ν)` with `ν = 2√(Δ/λ)`, so it depends on frequency. |
| Signals | GPS and QZSS L1 C/A and L2C, Galileo E1 and E5a, BeiDou B1I and B3I: frequency, chip length, relative power, iono scaling. |
| Tracking | The direct path when LOS, else the strongest indirect path (NLOS or diffracted). Later replicas within a chip distort the code (narrow-correlator envelope) and carrier (phasor sum), and fade the C/N0. |
| Pseudorange | Geometric range + receiver clock + satellite orbit/clock error (shared by all receivers) + true ionosphere (Klobuchar × truth scale, `(f₁/f)²`) + true troposphere (Saastamoinen × truth scale) + excess path + code multipath + DLL noise from C/N0. |
| Carrier phase | The same with the ionosphere sign reversed, carrier multipath, PLL noise, and an integer ambiguity per lock arc. Lock needs `phase_lock_threshold_dbhz`; slips occur at random near it, and whenever the tracked path changes by more than a quarter wavelength (its phase jumps by the path change). A new arc sets the loss-of-lock flag. |
| Doppler | Rate of the tracked range plus clock between epochs, with noise; absent after a slip. |
| Receivers | Clock bias with a drift random walk. `AntennaRig` mounts several antennas at body-frame lever arms, each with its own receiver; a base station is a receiver at a fixed point. |
| Built-in fix | Weighted least squares with the broadcast Klobuchar and Saastamoinen corrections, DOP, RAIM exclusion, and a sigma scaled by `χ²/dof`. |

Not modelled: multi-bounce paths combined with diffraction, diffraction while
the direct path is clear, polarisation beyond a per-bounce loss, receiver
acquisition time, GLONASS, and diffuse scattering off surfaces
smaller than a Fresnel zone.

### Sensor behavior

* **Timestamp** — an epoch is measured at the simulation time passed to
  `GnssReceiver::step` / `observe` (GPS time `epoch + time_s`), with the
  antenna where the caller put it. No wall-clock time is read.
* **Latency** — the built-in fix of an epoch measured at `t` is released at
  `t + latency_s`; epochs fire at `update_rate_hz` (defaults 5 Hz, 50 ms).
* **Noise** — all draws come from `DeterministicRng`: a fixed number per
  satellite and signal in satellite-id order (so one satellite's visibility
  never shifts another's noise); satellite errors seeded by satellite id and
  `satellite_error_seed`; ambiguities seeded by satellite, signal and arc.
  Replays are bit-identical (`tests/determinism/tests/gnss.rs`).

## libgnss++ adapter

`rne_adapter_gnsspp` compiles a C ABI shim against a libgnss++ build and
exposes:

* `Navigation::new(&NavigationMessage)` — ephemerides and Klobuchar
  coefficients.
* `Spp` — libgnss++ single-point positioning (GPS, Galileo, QZSS).
* `Rtk` (`RtkMode::Kinematic`, `Static`, `MovingBase`) with `RtkConfig`
  (elevation mask, ratio threshold, libgnss++ presets such as `low-cost` or
  `moving-base`, ambiguity reset after consecutive non-fixed epochs) and
  `diagnostics()` (libgnss++'s AR telemetry).

Build libgnss++ once (needs git, CMake, a C++20 compiler and Eigen 3):

```bash
scripts/build_gnsspp.sh
```

It checks out a pinned revision into `target/gnsspp/src`, where the adapter's
`build.rs` finds it; `RNE_GNSSPP_DIR` points at another checkout. Without
libgnss++ the adapter builds as a stub whose constructors return
`GnssppError::Unavailable`, so the workspace never requires a C++ toolchain
(`RNE_GNSSPP_DISABLE=1` forces the stub).

On simulated open-sky data libgnss++ fixes kinematic RTK to centimetres and
a 1 m moving baseline to under 0.02 rad
(`adapters/gnsspp/rne_adapter_gnsspp/tests/rtk.rs`).

## GNSS outdoors, LiDAR indoors

`HybridLocalizer` keeps one `EkfFusion` driven by wheel speed and a gyro yaw
rate and decides which absolute source corrects it:

1. **GNSS** — a fix (`AbsolutePositionFix`, with a `FixKind` of single,
   float or fixed) is healthy if it uses enough satellites, its HDOP and
   reported sigma are small, it is RAIM-consistent with few exclusions, and
   it passes a 99 % Mahalanobis gate. Its variance has a floor per kind.
   Moving-baseline headings (`AbsoluteHeadingFix`) are fused, gated, while
   GNSS is in charge.
2. **Hand-over** — after `leave_gnss_epochs` unhealthy epochs the source drops
   to dead reckoning. Inside the prior occupancy map, each scan runs a wide
   correlative scan match sized by the EKF covariance; a good match seeds an
   `Amcl` particle filter. In a crowd every match scores low; with
   `lidar_init_min_explained` it is judged without the returns the map cannot
   explain. With `gnss_reanchor_check_while_lost` a run of RTK fixes that the
   wheels contradict must last `gate_reset_epochs` to be believed here.
3. **LiDAR** — each AMCL update is refined by a local scan match, and the
   refined pose and yaw are fused. An optional gate
   (`lidar_gate_chi_square`, off by default, 99 % in example 151) treats
   matches that disagree with the EKF (a scan sliding along a facade, a
   parked car taken for a wall) as poor matches; too many in a row end
   LiDAR control. It protects an RTK-grade estimate but would also keep
   LiDAR from correcting an estimate a wrong fix left off. With
   `lidar_anisotropic` (off by default), each match is fused with a
   covariance from the curvature of its score instead: along a featureless
   corridor it constrains only the cross-track position. The scan is also
   matched from the particle filter's estimate over a wider window; that
   match is used unless it fits clearly worse, and re-anchors the EKF when
   the two stay metres apart.
4. **Back outside** — `enter_gnss_epochs` consecutive healthy fixes of at
   least `enter_gnss_min_kind` give GNSS control again. A gate reset after
   `gate_reset_epochs` of disagreement needs an RTK fixed solution or an EKF
   that is already uncertain, so a sustained NLOS or float bias cannot drag
   a well-localized estimate.

### Factor graph

`FactorGraphLocalizer` is the alternative to the switching arbiter: a
sliding window (60 pose nodes, one per GNSS epoch and LiDAR scan) of
odometry factors, GNSS position and heading factors under a Cauchy kernel,
and LiDAR scan-match factors with the curvature-based covariance under a
Huber kernel, solved by iteratively reweighted Gauss–Newton on the
block-tridiagonal normal equations; the oldest node is marginalized into a
prior (Schur complement). A particle filter runs alongside and seeds a
second scan match; the window is shifted onto it, or onto a run of
consistent RTK fixes the kernel keeps rejecting, when the estimate has
clearly lost them. In the Tokyo streets of example 152 it reaches the
goal in every run, crowds and rain included, without tuning for them.

### Results of example 151

A delivery robot walks 370 m along the sidewalk of a 4-lane main street
between city blocks, crossing two side streets on the pedestrian signal,
into an office and back. Position RMSE / max in meters:

| Zone | Hybrid | EKF fusing every solution | Odometry only |
|------|--------|---------------------------|---------------|
| Plaza | 0.01 / 0.09 | 0.02 / 0.09 | 17.47 / 27.16 |
| Main street (sidewalk) | 0.02 / 0.11 | 0.37 / 4.94 | 8.47 / 23.25 |
| Office forecourt | 0.04 / 0.13 | 7.08 / 24.04 | 9.33 / 10.28 |
| Indoor office | 0.05 / 0.19 | 0.76 / 1.13 | 10.38 / 10.79 |

Withholding the satellites a buildings-only city model predicts are NLOS
keeps the street RTK fixed 99 % of the time (75 %, with many wrong fixes,
without it); trees and vehicles, absent from the model, still cause some
wrong fixes, which the gate rejects. The longest dead-reckoning stretch is
1.8 s. Without the map-aided exclusion the robot has to stop for 132 s in
the street; without it and without an outdoor LiDAR map it never
relocalizes. See the
[example's README](../examples/151_gnss_lidar_navigation/README.md#what-each-part-contributes).

## Real streets: Shibuya and Shinjuku

[Example 152](../examples/152_plateau_gnss_navigation/README.md) builds the
scene from Project PLATEAU's LOD2 model of Tokyo
(`scripts/fetch_plateau_tokyo.py` extracts the meshes around Shibuya
Station and Nishi-Shinjuku from the official archive with range requests)
and runs the same robot there. QZSS roughly quadruples the share of
street points that see eight or more satellites. The robot walks both
routes (along the road, 750 m and 960 m) with a position RMSE of 0.09 m and
0.18 m with the hybrid arbiter, 0.03 m and 0.39 m with the factor graph.
`--conditions --seeds 3` adds 60 pedestrians on the sidewalks (LiDAR
returns and GNSS occluders), rain (LiDAR dropouts, noise and drop returns;
wet, stronger reflectors) and glass curtain walls from 20 m: both reach
the goal in all 24 runs (RMSE median at most 0.26 m with the hybrid, 0.39 m
with the factor graph). The hybrid needs three options for that: LiDAR returns in
the map's free space (pedestrians) are dropped, scan matches are gated, and
a run of RTK fixes that agree relative to the odometry but fail the gate
re-anchors it.
With a 16-ring 3D LiDAR matched against a point-cloud map of the same mesh
(`--lidar3d`, `rne_slam::PointCloudMap`), both localizers reach the goal
in all 24 runs with an RMSE median of 0.01-0.03 m (hybrid) and under a
centimetre (factor graph): the scan sees over the crowd to the facades,
which pin the robot along the street where the planar slice could not.

The ray tracer was checked against a real drive through the same streets:
`--urbannav` traces the satellites of the UrbanNav Tokyo Shinjuku run
(u-blox F9P, Applanix reference) through PLATEAU. Signals it predicts in
line of sight were tracked 96 % of the time at a median 45 dB-Hz, NLOS 66 %
at 31 dB-Hz and blocked 30 % at 27 dB-Hz; between 20 and 60° elevation it
calls a strong signal right 80 % of the time against 71 % for the best
elevation mask. Against the code (single differences to the dataset's base
station), signals it predicts in line of sight are within 1.3 m for 90 % of
satellite-epochs, and NLOS ones arrive late by about the delay it predicts
(correlation 0.54, median difference 6.8 m; single reflections 2.4 m long
at the median, satellite by satellite); its double reflections run long
and its diffraction short.

![Example 152 rendered in 3D: GNSS and LiDAR navigation among the PLATEAU buildings around Shibuya Station](media/plateau-gnss-shibuya.gif)

## Real skies: IGS broadcast ephemerides

The nominal constellations are idealised slot layouts. `rne_gnss::rinex`
reads real broadcast ephemerides, which the IGS publishes as open data
(CC BY 4.0) in daily merged RINEX 3 navigation files
(`BRDC00IGS_R_<yyyy><ddd>0000_01D_MN.rnx`, for example from
`igs.bkg.bund.de/root_ftp/IGS/BRDC/`). `parse_rinex3_navigation` reads the
GPS, Galileo, QZSS and BeiDou Keplerian records (all 16 orbit parameters
including the harmonic corrections; BeiDou time moved to GPS time) and the
`GPSA`/`GPSB` Klobuchar coefficients. `RinexNavigation::constellation_at`
builds a `Constellation` that keeps every healthy record: the receiver
evaluates the full broadcast model, switching each satellite to the record
with the nearest reference time as a real receiver does, and adds the
broadcast satellite clock (`af0 + af1·dt`, up to hundreds of kilometres of
range; `SatelliteObservation::satellite_clock_m`) that a receiver removes
again. The exported `NavigationMessage` carries the same records with
their harmonic corrections (`BroadcastEphemeris::harmonics`), which the
libgnss++ adapter passes on, so a solver places every satellite where the
simulation did: libgnss++ SPP on the real GPS, Galileo or BeiDou sky an
hour after the epoch stays within 8 m and four-system RTK fixes to
centimetres (`adapters/gnsspp` test `real_igs_records_...`; without the
harmonics GPS SPP is off by 400 m). Scenarios can run as long as the file
has records. Two
consecutive uploads of the same satellite agree within 10 m at their
midpoint (tested on the bundled file), which checks the parser and the
propagation together.

`assets/gnss/brdc_20261126_0204.rnx` is a 150 kB excerpt (2026-11-26,
02:00-04:00) of the IGS file. [Example 165](../examples/165_real_sky_gnss/README.md)
puts the receiver in Tsukuba at 03:00 GPS time with the published
Klobuchar coefficients: 38 satellites are above 10° (30 in the nominal
four-system sky), with BeiDou's geostationary C01 at 47.7° due south as
geometry predicts for 140° E. In a 20 m street between 40 m glass
buildings the real sky leaves 9.0 satellites in line of sight against 6.2
nominal and an HDOP of 0.67 against 1.20.

With `--real-sky`, example 152 runs its robot in Shibuya and
Nishi-Shinjuku under that day's real sky with precise orbits as truth:
the real fleet puts eight or more satellites in view at 42-45 % of street
points (GPS+Galileo) against 7-9 % for the nominal layout. RTK fixes twice
as often in Shibuya; among the Shinjuku towers the hybrid arbiter's LiDAR
relocalization had to learn to keep the dead-reckoned position along a
street canyon to reach the goal, and its planar LiDAR still mistakes
self-similar facades (4.6 m RMSE against the factor graph's 1.0 m) where
GNSS has nothing reliable to offer; with the 3D LiDAR both areas run at
1 cm under the real sky; see
[the example](../examples/152_plateau_gnss_navigation/README.md#the-real-sky---real-sky).

### Checked against a real receiver

`rne_gnss::parse_rinex3_observation` reads real receiver observations
(RINEX 3). [Example 171](../examples/171_tskb_sim2real/README.md) puts the
simulated receiver at the IGS station TSKB in Tsukuba under the same real
sky and compares GPS L1 C/A: the default antenna model is 2.7 dB off TSKB's
C/N0-against-elevation curve, a least-squares fit (31.0 dB-Hz at the
horizon, 52.0 at the zenith) brings it within 0.5 dB, both track 7.9
satellites above 10°, and after the same processing the real pseudorange
residuals (1.85 m RMS) are about a quarter larger than the simulated ones
(1.38 m). Taking the real ionosphere of that hour from a UPC global
ionosphere map (`rne_gnss::ionex`, IONEX; `GnssReceiver::set_true_ionosphere`
replaces the scaled Klobuchar truth with the maps' single-layer slant delay)
barely changes that (1.42 m); taking the real orbits and clocks from IGS
rapid precise products (`rne_gnss::sp3`, `Constellation::with_precise_truth`,
so the receiver keeps the real broadcast error instead of the statistical
`satellite_error_std_m`) brings it to 1.60 m, 13 % short of the real
station. Over six IGS stations in Japan the default pattern is 1.8-3.7 dB
off and each station's own fit (`SignalConfig::fitted_to_cn0`) 0.4-1.2 dB;
a fit transfers between receivers of the same make but not across makes,
and the simulated residuals come to 0.5-1.04 times the real ones, the
shortfall being each site's multipath. `RinexEphemeris::tgd_s` carries the broadcast group delay that
single-frequency processing of real data needs.

Measured surface weather can replace the standard atmosphere as the true
troposphere: `AtmosphereConfig::truth_weather` takes an
`rne_gnss::SurfaceWeather` (for example from a JMA AMeDAS observation
through `rne_opendata`; see [Open data](OPEN_DATA.md#weather-from-amedas)).

## Limits

* Mesh buildings come from LOD2 models: prisms with roofs, no facade
  detail, and the facade material is guessed.
* libgnss++ RTK covariances are not used as reported (they come back
  constant); the example floors the variance per solution type instead.
* The hybrid arbiter is a rule-based switch with hysteresis, not a factor
  graph, and does not use 3D-map-aided GNSS (shadow matching) to correct NLOS.
