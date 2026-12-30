# Example 152: GNSS and LiDAR navigation in real Tokyo streets (PLATEAU)

```bash
python3 scripts/fetch_plateau_tokyo.py            # once: ~450 MB of CityGML
scripts/build_gnsspp.sh                           # once: libgnss++ for RTK
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation
```

The same delivery robot as [example 151](../151_gnss_lidar_navigation/README.md),
but in real streets: around **Shibuya Station** and the **Nishi-Shinjuku**
tower district, built from Project PLATEAU's LOD2 city model. The full run
(both areas, five configurations each) takes about 40 minutes;
`--quick` runs only the main configuration, `--config "factor graph"` the
configurations whose label contains the text, `--area shibuya` one area, and
`--survey` only the sky survey (seconds); `--conditions` runs crowds, rain,
glass canyons and rush hour instead, `--seeds N` each N times with
different noise, `--lidar3d` localizes with a 3D LiDAR, `--avoid` walks
around people and `--urbannav` checks the ray tracer against a real drive
(below).

![3D render in RNE: the robot walks from the Shibuya scramble crossing west and up Koen-dori among the PLATEAU LOD2 buildings at rush hour in the rain (a scramble crossing, crowds on the sidewalks, traffic); green rays are line-of-sight satellites, red NLOS reflections off the facades, purple diffraction over roof edges; cyan points are the 3D LiDAR's returns; the trail is blue while RTK localizes it and magenta while the LiDAR map does](../../docs/media/plateau-gnss-shibuya.gif)

![The same in Nishi-Shinjuku, among the skyscrapers west of the station, on a clear day](../../docs/media/plateau-gnss-shinjuku.gif)

The renders overlay the simulation on the city: the ray-traced satellite
signals at the rear antenna (each NLOS ray through its reflection points),
the 3D LiDAR's returns (cyan near the ground, white up the facades), the
pedestrians, the vehicles and the rain. Shibuya is shown at rush hour in
the rain, localizing with the 3D LiDAR (below), and both track BeiDou as
well (`--beidou`); without `--lidar3d` the render draws the planar scan's
beams instead.

The city in the renders is PLATEAU's own: the buildings are its LOD2
shapes, their walls drawn with procedural facades (`facades.rs`): storeys
counted from each building's foot and windows in one of nine styles chosen
by its height and material (glass curtain walls on the towers, ribbon or
punched windows on offices, balconies and tiled walls on flats and smaller
buildings), each window a little lighter or darker. Along the route the
walls have depth (`relief.rs`): piers, spandrels and sills around set-back
windows, columns and floor bands on the glass towers, balconies with railings,
and at street level shop fronts with name boards, awnings and blade signs
(invented names). Vehicles, people (under umbrellas in the rain), the robot
and the street furniture (`props.rs`) are shaped around the boxes the sensors
see; the poles are drawn as street trees, lamps and signposts. The frames are
lit by a midday sun with a shadow map kept around the robot, and averaged
down from twice their size. `--render-photos` uses
PLATEAU's photo textures instead (`app:ParameterizedTexture`, fetched with
`fetch_plateau_tokyo.py --textures`; `--texture-size 1024` keeps them
sharp): they are oblique aerial imagery, blurred and often skewed across
the walls, and are packed into at most ten 4096 px atlases, 1024 px for a
building within 40 m of the route, 512 px within 100 m and 256 px beyond.
Flat roofs get a waterproofed surface, a parapet along their outer edges and
the equipment of Tokyo's roofs (`rooftops.rs`): stair houses, water tanks,
rows of air conditioners and ducts, and cooling towers on the high-rises, by
the building's height and the roof's free area, and clear of the camera's
line to the robot. Like the walls' relief and the trees' crowns they are only
drawn: the signals and the LiDAR pass through them.
The streets are PLATEAU's road surfaces (`tran`) draped
over the terrain, and the railway viaducts and pedestrian decks around the
stations are its bridges (`brid`). PLATEAU's LOD1 roads run from building
line to building line, sidewalks included, so the render places those
itself (`streets.rs`): it rasterizes the roads at 0.5 m, and every road at
least 10 m wide gets a 3 m sidewalk along its building lines, raised 15 cm
behind a curb and paved in 30 cm tiles with a line of yellow tactile
paving; marching squares over the distance from the building line give
smooth curbs and the white edge lines. The road polygons without a section
type (`uro:sectionType`) are PLATEAU's intersections, and every wide road
gets a zebra crossing where it enters one. The asphalt and the tiles are
generated textures. `--render-preview DIR` renders the city alone at eight
points along the route with the rush hour's people and vehicles standing
still, without running the robot.

## What is simulated

* **City** — `scripts/fetch_plateau_tokyo.py` reads the 5.3 GB PLATEAU
  Tokyo 23-ward CityGML archive with HTTP range requests and extracts only
  the 1 km meshes around the two stations. `rne_plateau::parse_building_triangles`
  triangulates each building's LOD2 roof, wall and ground surfaces; the
  example converts them to a local ENU frame (PLATEAU heights are Tokyo
  Peil; the geoid, 36.7 m, makes them ellipsoidal) and keeps the buildings
  within 450 m: 944 buildings and 134 k triangles around Shibuya, 507 and
  93 k in Nishi-Shinjuku. PLATEAU's 2020 Tokyo model has no facade
  material, so walls of buildings at least 45 m tall are treated as glass
  curtain walls and the rest as concrete.
* **GNSS** — `rne_gnss` ray traces the triangle mesh through its BVH:
  direct paths, reflections off wall and roof triangles larger than 4 m²
  (smaller detail scatters rather than mirrors), two-bounce paths among the
  48 nearest facets, and diffraction over roof outlines and building
  corners (the mesh's convex creases). GPS, Galileo and **QZSS**
  (Michibiki: three quasi-zenith satellites with apogee over Japan and one
  geostationary, on L1 C/A and L2C) at 5 Hz for two antennas on the robot
  and an RTK reference station on a 2 m pole in a park 1.3 km away (Yoyogi
  Park for Shibuya, Shinjuku Gyoen for Shinjuku), solved by libgnss++ as in
  example 151, with satellites the city model predicts are hidden withheld
  before RTK.
* **LiDAR** — a 3D LiDAR reduced to a planar scan the usual way (ground
  removed, the nearest return per azimuth in a band 0.3 m above the local
  terrain), 360 beams, 40 m, 10 Hz, matched against a prior map of the same
  slice along the route. The terrain comes from the bases of the PLATEAU
  buildings (Shibuya's streets climb toward Dogenzaka and Yoyogi).
* **Street furniture** — LOD2 facades are flat, so at LiDAR height a street
  is a featureless corridor; real Tokyo sidewalks are lined with utility
  poles, signposts and vending machines. The example places them along the
  route (every 6–14 m, irregularly, at the curb of a sidewalk or near the
  facades); they are part of the world, the prior map and the GNSS scene.
* **Localization** — `rne_slam::HybridLocalizer` as in example 151 (or the
  sliding-window `FactorGraphLocalizer`, below), with `lidar_anisotropic` on: each scan match is fused with a covariance from
  the curvature of its score, so a match along a corridor constrains only
  the cross-track position, and the particle filter's own match (over a
  wider window) can re-anchor the EKF when it explains the scans better.
* **Route** — waypoints on the streets, joined by A* over sidewalks,
  crossings and plazas (`ways.rs`): Shibuya from the scramble crossing west
  toward Dogenzaka, north up Koen-dori and back (950 m); Shinjuku from near
  the station's west side among the towers and back (1500 m). A metre of
  carriageway costs as much as 20 m of sidewalk, so the robot walks around
  to a zebra crossing. Once the streets are chosen, the route moves inward on
  their pavements, 3.5 m from the curb where there is room: the pavement often
  goes on to the buildings beyond PLATEAU's road areas. Where the sidewalks and carriageways are comes from
  PLATEAU's road areas as described above (`roads.rs`): the sidewalks'
  width and the crossings are assumptions, not data.

| Share of the route | Sidewalk in the road areas | Pavements and plazas off them | Crossings | Carriageway | Roads without sidewalks |
|--------------------|----------------------------|-------------------------------|-----------|-------------|-------------------------|
| Shibuya | 63 % | 22 % | 13 % | 2 % | 0 % |
| Nishi-Shinjuku | 17 % | 64 % | 14 % | 2 % | 2 % |

  Of the way on pavements and plazas, 83 % is 1.5 m or more from the curb in
  Shibuya and 93 % in Nishi-Shinjuku (48 % and 67 % before the route moved
  inward).

  Until this was added the planner only kept clear of facades, and the robot
  spent 4–5 % of its time on sidewalks. `--road-route` still plans that way,
  with the crowd and the traffic beside the robot; **the results below were
  measured with it unless they say "on the sidewalk"**, and it reproduces
  them. The synthetic suburb and tunnels have no sidewalks: there the robot
  keeps to the road.

### How the hybrid switches

`rne_slam::HybridLocalizer` keeps one EKF on the wheel odometry and lets
one absolute source at a time correct it. The render's HUD shows the
verdict on every GNSS solution, the LiDAR match, and each switch with its
reason; the bar at the bottom is the source over the whole run.

```mermaid
stateDiagram-v2
    [*] --> GNSS
    GNSS --> LiDAR: the scan agrees with the estimate\nand enough of the map is in view
    LiDAR --> GNSS: a crowd hides the map\nand 5 RTK fixed solutions in a row pass
    GNSS --> DeadReckoning: 3 solutions in a row rejected
    DeadReckoning --> LiDAR: the scan finds its place in the map\n(searched over the EKF's uncertainty)
    LiDAR --> DeadReckoning: no reliable match for 20 scans\nor the robot leaves the map
    DeadReckoning --> GNSS: 5 RTK fixed solutions in a row pass
```

**The LiDAR keeps charge** (`lidar_keeps_charge`): where the map reaches, it
holds the robot, and RTK fixed solutions that pass the checks below correct it
instead of taking over. They correct the particle filter with it: along a
featureless street it drifts by metres, and at the next corner its matches
would pull the estimate off the fixes.

**A crowd hands charge to GNSS** (`lidar_yields_below_explained`, planar LiDAR
only). At 0.3 m the planar LiDAR sees legs, and what is left of the map between
them shrinks as the crowd grows: about 200 returns lie on mapped surfaces along
Shibuya's streets, 30–50 on the scramble crossing at rush hour (120 people), 0–10
with 600. After 10 scans in a row with fewer than 45, five RTK fixed solutions
take over. The LiDAR takes charge back once 90 returns lie on the map for 30
scans (6 s), since a gap in a crowd closes again within seconds. If RTK is not
fixed either, the LiDAR keeps tracking on what is left while the robot moves;
standing, the estimate is held where it is. The 3D LiDAR sees over the people
and does not need this.

A GNSS solution passes when it uses at least 6 satellites, its HDOP is at
most 2.5, its reported sigma at most 4 m, the receiver's consistency check
excluded at most 2 satellites, and it lies within the EKF's 99 % gate. It
is fused while GNSS is in charge, and an RTK fixed one while the LiDAR is;
outside, passing solutions only count toward taking over. Two escapes keep a wrong estimate from locking
GNSS out: 15 gate-rejected RTK fixed solutions that agree with each other
relative to the odometry re-anchor the estimate on them, and a solution
that has failed only the gate for 30 s is taken anyway if it is RTK fixed
or the EKF's own uncertainty has grown past 3 m. That uncertainty grows with the
distance the wheels cover, not while the robot stands: a wait of half a minute
would otherwise open the gate to RTK fixes metres off. After 10 s of dead
reckoning (3 s with `--lidar3d`) the robot stops until GNSS or the LiDAR has it
again; without `--lidar3d` it drives on for another 10 s after 10 s of waiting,
as long as its position is known to 1 m (one sigma). The factor graph does not
switch: it weighs the last seconds of all sources together, and its HUD lines report the inputs
instead of verdicts.

## Results

The road-route tables and the BeiDou table below were measured before the planar
LiDAR kept charge, when GNSS took over from it wherever five RTK fixed solutions
in a row passed. The sidewalk and rush-hour tables are with the rule above.

### Sky along the streets (`--survey`)

Satellites in line of sight at 1.5 m above every street point within 300 m
of the centre (one epoch):

| Area | Constellation | In line of sight | ≥ 8 visible | < 4 visible |
|------|---------------|------------------|-------------|-------------|
| Shibuya | GPS + Galileo | 4.0 of 13 | 7 % | 41 % |
| Shibuya | GPS + Galileo + QZSS | 5.7 of 16 | 29 % | 23 % |
| Shibuya | + BeiDou | 9.3 of 30 | 63 % | 14 % |
| Nishi-Shinjuku | GPS + Galileo | 4.6 of 13 | 9 % | 30 % |
| Nishi-Shinjuku | GPS + Galileo + QZSS | 6.5 of 16 | 34 % | 11 % |
| Nishi-Shinjuku | + BeiDou | 10.8 of 30 | 79 % | 4 % |

QZSS's near-zenith satellites are what a canyon can still see, and
BeiDou, whose IGSO and geostationary satellites stand high over Japan,
nearly doubles the count (`--beidou`; the results below are without it
unless noted).

![Sky map around Shibuya Station: satellites in line of sight (green many, red few) and the walked route](../../docs/media/plateau-gnss-shibuya-sky.png)

### Navigation

| Area | Configuration | Goal | Position RMSE / max | RTK fixed | GNSS / LiDAR time | Longest dead reckoning |
|------|---------------|------|---------------------|-----------|-------------------|------------------------|
| Shibuya | map-aided GNSS + QZSS | reached, 898 s | 0.09 / 1.20 m | 50 % | 342 / 555 s | 0.1 s |
| Shibuya | no map aid | reached, 894 s | 0.07 / 1.01 m | 16 % | 138 / 756 s | 0.1 s |
| Shibuya | no QZSS | reached, 887 s | 0.04 / 0.91 m | 23 % | 160 / 726 s | 0.1 s |
| Shibuya | **factor graph** | reached, 877 s | 0.03 / 0.13 m | 45 % | — | 0.1 s |
| Shibuya | factor graph, no map aid | reached, 881 s | 0.03 / 0.23 m | 21 % | — | 0.1 s |
| Nishi-Shinjuku | map-aided GNSS + QZSS | reached, 976 s | 0.18 / 1.78 m | 30 % | 230 / 743 s | 1.8 s |
| Nishi-Shinjuku | no map aid | reached, 985 s | 0.25 / 2.16 m | 12 % | 84 / 900 s | 1.4 s |
| Nishi-Shinjuku | no QZSS | reached, 969 s | 0.12 / 1.83 m | 21 % | 118 / 850 s | 1.1 s |
| Nishi-Shinjuku | **factor graph** | reached, 958 s | 0.39 / 3.30 m | 31 % | — | 0.1 s |
| Nishi-Shinjuku | factor graph, no map aid | reached, 953 s | 0.26 / 2.26 m | 11 % | — | 0.1 s |

The LiDAR map carries the robot through both areas with or without the GNSS
aids; the hybrid is even a little more accurate without QZSS, when GNSS is in
charge for half as long. With a prior map of filled-in
buildings (see the sidewalk runs below) the hybrid needed both aids there: it
stopped for 96 s without QZSS and got lost without the NLOS exclusion.

The hybrid here runs with three options for streets like these (all off
by default in `HybridLocalizerConfig`):

* `lidar_drop_unmapped_returns` — returns in the map's free space, a metre
  or more from any mapped structure, are pedestrians (or anything else
  that moves) and are left out of tracking. A person walking beside the
  robot otherwise looks like a pole keeping pace with it.
* `lidar_gate_chi_square` (16) — a scan match far outside the EKF's
  uncertainty is not fused: on a featureless street the matches slide
  along it, and one slide used to carry the estimate tens of metres off.
  It presumes GNSS fixes rarely mislead, which the NLOS exclusion
  provides.
* `gnss_reanchor_fixes` (15) — the gate's price is that a wrong estimate
  rejects correct fixes too. When 15 gate-rejected RTK fixed solutions in
  a row agree to within 0.5 m relative to the wheel odometry, the
  estimate, not the receiver, is wrong: the EKF is re-anchored there and
  LiDAR tracking restarts. (While dead reckoning, float solutions count.)

Without them, and with the filled-in map, the hybrid reached the
Nishi-Shinjuku goal in 2 of 3 noise realizations even on a clear day, in 0 of
3 in a crowd.

The **factor graph** (`rne_slam::FactorGraphLocalizer`, `--config "factor
graph"`) weighs the last few seconds of odometry, GNSS and LiDAR together
instead of switching: GNSS fixes go in under a Cauchy kernel, so a wrong
RTK fix that disagrees with the odometry and the scans loses its weight
rather than being gated by one threshold. It reaches the goal everywhere
without a stop, even without the NLOS exclusion. Its "GNSS / LiDAR time" is not
comparable (it does not switch), so the table leaves it out.

The same runs **on the sidewalk** (the default route; no traffic, so no
waiting for signals), summary over 3 seeds (`--seeds 3`; times are ranges,
the rest medians, with the worst in brackets):

| Area | Configuration | Goal | Time | RMSE | Max error | RTK fixed | Longest dead reckoning |
|------|---------------|------|------|------|-----------|-----------|------------------------|
| Shibuya | map-aided GNSS + QZSS | 3/3 | 902-904 s | 0.04 m (0.05) | 0.48 m (0.51) | 31 % | 0.0 s |
| Shibuya | no map aid | 3/3 | 901-905 s | 0.04 m (0.05) | 0.47 m (0.50) | 16 % | 0.0 s |
| Shibuya | no QZSS | 3/3 | 903-904 s | 0.05 m (0.07) | 0.70 m (1.46) | 9 % | 0.0 s |
| Shibuya | **factor graph** | 3/3 | 900-902 s | 0.05 m (0.05) | 0.37 m (0.42) | 29 % | 0.1 s |
| Shibuya | factor graph, no map aid | 3/3 | 902-903 s | 0.06 m (0.07) | 0.58 m (0.66) | 14 % | 0.1 s |
| Nishi-Shinjuku | map-aided GNSS + QZSS | 3/3 | 1417-1426 s | 0.07 m (0.07) | 0.98 m (1.13) | 49 % | 0.2 s |
| Nishi-Shinjuku | no map aid | 3/3 | 1417-1428 s | 0.09 m (0.10) | 1.34 m (1.46) | 30 % | 0.2 s |
| Nishi-Shinjuku | no QZSS | 3/3 | 1423-1432 s | 0.08 m (0.13) | 1.18 m (1.70) | 35 % | 0.2 s |
| Nishi-Shinjuku | **factor graph** | 3/3 | 1404-1410 s | 0.05 m (0.17) | 0.49 m (2.42) | 48 % | 0.1 s |
| Nishi-Shinjuku | factor graph, no map aid | 3/3 | 1435-1438 s | 0.29 m (0.33) | 2.29 m (2.56) | 31 % | 0.1 s |

(The longest dead reckoning is the longest of the three runs.)

Two things made the planar LiDAR metres worse than this here:

* **The prior map was of filled-in buildings.** A pose that puts returns
  inside a building scored 1.00 against it, the true pose 0.97, so close to
  the walls of the sidewalk the estimate slid into them (RMSE median 0.85 m
  in Shibuya and 0.95 m in Nishi-Shinjuku, 8.1 m at worst). The robot's map
  now holds what a LiDAR could have mapped, the buildings' surfaces, and
  says nothing about their inside.
* **A run of wrong RTK fixes could replace a good LiDAR estimate.** Without
  the NLOS exclusion, three seconds of wrongly fixed solutions 17 m off
  moved an estimate that was 1 cm off, and Shibuya's hybrid reached the goal
  in 1 of 3 runs on the old map and 2 of 3 on the new one. The check that a
  run agrees with the wheels (`gnss_reanchor_min_departure_ratio`), so far
  only made for the 3D LiDAR, now holds for the planar one too.

With the LiDAR in charge, transients of up to 1.7 m remain in the hybrid (they
reached 3.7 m when it handed charge to every RTK fix), and the GNSS aids hardly
matter to it. The 3D LiDAR has none of this: 0.01 m RMSE (0.06 m at worst) over the Nishi-Shinjuku route of the
render above.

### Crowds, rain and glass canyons (`--conditions --seeds 3`)

Does the robot keep driving when the street is less tidy? `--conditions`
runs the map-aided GNSS + QZSS configuration with both localizers under:

* **crowd** — 60 pedestrians walking the sidewalks along the route (1.2–3 m
  either side, 0.9–1.6 m/s, back and forth over 30–90 m stretches). They
  are LiDAR returns (0.28 m bodies, not in the prior map) and GNSS
  occluders, and step around the robot rather than walk through it; the
  robot's safety gate waits when one is in its path.
* **crowd + rain** — also rain: 15 % of LiDAR beams drop out, the range
  noise triples, 2 % of beams return off drops at 0.3–4 m, and wet facades
  and roads reflect GNSS more strongly (concrete 6 dB, asphalt 9 dB, glass
  3.5 dB reflection loss instead of 8, 12 and 4 dB).
* **glass from 20 m** — every facade of a building at least 20 m tall is a
  glass curtain wall (instead of from 45 m): stronger multipath everywhere.

`--seeds N` repeats each with N different noise realizations (receiver
noise, satellite errors, LiDAR noise, pedestrians); seed 0 is the run
above. Summary over 3 seeds:

| Area | Condition | Hybrid: goal | RMSE median / worst | Max | Factor graph: goal | RMSE median / worst | Max |
|------|-----------|--------------|---------------------|-----|--------------------|---------------------|-----|
| Shibuya | clear | 3/3 | 0.12 / 0.12 m | 1.5 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Shibuya | crowd | 3/3 | 0.11 / 0.14 m | 1.2 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Shibuya | crowd + rain | 3/3 | 0.11 / 0.13 m | 0.9 m | 3/3 | 0.03 / 0.03 m | 0.2 m |
| Shibuya | glass from 20 m | 3/3 | 0.23 / 0.24 m | 2.5 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Nishi-Shinjuku | clear | 3/3 | 0.18 / 0.32 m | 3.8 m | 3/3 | 0.39 / 0.57 m | 5.0 m |
| Nishi-Shinjuku | crowd | 3/3 | 0.20 / 0.22 m | 2.5 m | 3/3 | 0.23 / 0.41 m | 3.3 m |
| Nishi-Shinjuku | crowd + rain | 3/3 | 0.20 / 0.26 m | 2.1 m | 3/3 | 0.06 / 0.14 m | 1.3 m |
| Nishi-Shinjuku | glass from 20 m | 3/3 | 0.20 / 0.30 m | 4.3 m | 3/3 | 0.14 / 0.17 m | 2.0 m |

Both localizers keep the robot going through crowds, rain and glass in all
48 runs. The crowd and the rain cost Shibuya nothing and Nishi-Shinjuku's
hybrid 2 cm (0.18 to 0.20 m); it dead-reckons there for up to 5 s at a time
without having to stop. The factor graph never dead-reckons for more
than 0.1 s; its worst moments (up to 5 m, in clear Nishi-Shinjuku) are short.
The glass canyon matters less than expected: more multipath, but the NLOS
exclusion and the robust kernels take most of it.

At **rush hour** (below) the hybrid arrives in every run on the road route in both
areas: 0.05 m RMSE (0.05 m at worst, 0.7 m max) over 3 seeds in Shibuya, 0.11 m
(0.18 m, 1.1 m max) over 6 in Nishi-Shinjuku. The hybrid used to lose the robot
in one of three runs there, always at the same wide junction, where people and
vehicles hide all but a few of the mapped walls and poles. Six things fixed it:

* **The people are dropped even when they are the majority.** With more than
  half of the returns unexplained, the whole scan used to be matched, people
  included, on the grounds that the estimate might be wrong. The two cases
  differ: what hides a wall stands in front of it, while a wrong pose also puts
  returns behind the walls. If hardly any do, 15 returns on the map are enough
  to track with (`lidar_unmapped_min_explained`). A match that would find a
  lost robot again is judged without the people too, if 40 are left
  (`lidar_init_min_explained`).
* **RTK is checked while dead reckoning too**
  (`gnss_reanchor_check_while_lost`). A robot waiting in a canyon for a fix
  took a run of wrong ones 5–8 m off, or, once 150 fixes had been rejected, a
  single one 24 m off. A run that the wheels contradict is now believed only
  after 30 s.
* **The robot drives on for 10 s of dead reckoning, not 3 s.** Standing in the
  junction it saw nothing to find itself by; a few metres on it does, and the
  wheels are 1 % off.
* **Waiting does not make it less sure of its place.** The position uncertainty
  used to grow while the robot stood in the junction, until RTK fixes 3 to 6 m
  off passed the gate in two of six runs.
* **The LiDAR looks for its place again.** Having taken over from GNSS and lost
  the map, it did not search it, and the robot waited for RTK, over three
  minutes in one run. It takes only a place that agrees with the estimate: along
  a repeating facade the next stretch fits as well.
* **After 10 s of waiting it drives on** for another 10 s while the wheels still
  know its position to 1 m. It still stops there in four of the six runs, and is
  found again after 11 to 25 s without a reference (without this rule, 61 s).

The road route's traffic drives 5 m beside the robot, blind to the curb, so
buses also run on the pavement there. **On the sidewalk** (the default route)
the vehicles keep to the carriageways, and the same rush hour is easier: the
robot was never lost, but it did stop because it could not tell where it was.
With the first three changes it no longer does, and with the LiDAR in charge
throughout it is also more accurate (3 seeds each, medians with the worst in
brackets):

| Area | Planar LiDAR | Goal | Time | RMSE | Max error | Longest dead reckoning | Safety stops, all runs |
|------|---------|------|------|------|-----------|------------------------|------------------------|
| Shibuya | without the changes | 3/3 | 1138-1144 s | 0.11 m (0.33) | 0.80 m (3.51) | 74.9 s | 5 |
| Shibuya | with them | 3/3 | 1141-1238 s | 0.10 m (0.10) | 1.04 m (1.36) | 1.2 s | 0 |
| Shibuya | and in charge | 3/3 | 1141-1143 s | 0.06 m (0.09) | 0.80 m (1.03) | 0.0 s | 0 |
| Nishi-Shinjuku | without the changes | 3/3 | 1531-1631 s | 0.11 m (0.12) | 0.99 m (2.27) | 55.7 s | 6 |
| Nishi-Shinjuku | with them | 3/3 | 1529-1630 s | 0.10 m (0.15) | 1.07 m (1.93) | 3.9 s | 0 |
| Nishi-Shinjuku | and in charge | 3/3 | 1629-1630 s | 0.07 m (0.07) | 1.19 m (1.20) | 0.2 s | 0 |

The time to the goal hardly changes: the robot waits longer at red lights
(100 to 250 s a run) than it stood lost.

**A crossing too full for the LiDAR.** `--scramble N` sets how many people cross
Shibuya's scramble (120 by default). With 600 the planar LiDAR sees next to
nothing of the map there, and hands charge to GNSS as described above. But the
crowd also stands between the satellites and the antennas, which sit 0.8 m above
the ground, below people's heads: RTK breaks off, and the wheels carry the robot
for up to 8 s. On a mast above their heads (`--antenna-height 2.0`) RTK stays
fixed, and GNSS takes the robot across (3 seeds, Shibuya, on the sidewalk):

| People on the scramble | Antennas | Goal | Time | RMSE | Max error | RTK fixed | Longest dead reckoning |
|------------------------|----------|------|------|------|-----------|-----------|------------------------|
| 600 | 0.8 m | 3/3 | 1146-1244 s | 0.07 m (0.09) | 0.94 m (1.07) | 20 % | 7.5 s |
| 600 | 2.0 m | 3/3 | 1145-1244 s | 0.08 m (0.12) | 0.86 m (1.02) | 30 % | 0.6 s |

Over the whole route the two are equally accurate, because the wheels hold for
8 s. The largest errors are elsewhere, on the streets.

```bash
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
    --area shibuya --conditions --config "rush hour, hybrid" --scramble 600 --antenna-height 2.0
```

With a prior map of filled-in buildings, these errors were several times
larger (medians up to 1.9 m) and the hybrid failed one of its 24 runs:
beside a pedestrian who kept pace with the robot, the scan matches held the
estimate on the spot while the robot walked on. `lidar_motion_check_scans`
targets that lock: when the matched positions stay put while the wheels move,
the matches are not fused until one agrees with the estimate again. It got
that run through but, on the same map, lost another, so the example leaves it
off; it has not been measured again on the new map.

### With BeiDou (`--beidou`)

BeiDou-3 puts more satellites over Japan than any other constellation (its
three IGSO satellites loop over 118° E). With `--beidou` the receiver also
tracks it; the same conditions, summary over 3 seeds (RMSE median / worst,
max error):

| Area | Condition | Hybrid: goal | RMSE | Max | Factor graph: goal | RMSE | Max |
|------|-----------|--------------|------|-----|--------------------|------|-----|
| Shibuya | clear | 3/3 | 0.05 / 0.19 m | 0.8 m | 3/3 | 0.02 / 0.02 m | 0.2 m |
| Shibuya | crowd | 3/3 | 0.13 / 0.29 m | 3.2 m | 3/3 | 0.03 / 0.07 m | 1.1 m |
| Shibuya | crowd + rain | 3/3 | 0.08 / 0.14 m | 1.3 m | 3/3 | 0.03 / 0.04 m | 0.6 m |
| Shibuya | glass from 20 m | 3/3 | 0.09 / 0.12 m | 1.3 m | 3/3 | 0.03 / 0.03 m | 0.2 m |
| Nishi-Shinjuku | clear | 3/3 | 0.04 / 0.07 m | 0.9 m | 3/3 | 0.12 / 0.45 m | 5.6 m |
| Nishi-Shinjuku | crowd | 3/3 | 0.07 / 0.10 m | 1.0 m | 3/3 | 0.05 / 0.07 m | 0.8 m |
| Nishi-Shinjuku | crowd + rain | 3/3 | 0.10 / 0.13 m | 1.3 m | 3/3 | 0.08 / 0.31 m | 4.3 m |
| Nishi-Shinjuku | glass from 20 m | 3/3 | 0.06 / 0.09 m | 1.3 m | 3/3 | 0.27 / 0.35 m | 3.6 m |

RTK fixed rises from 32–50 % to 68–89 % of the time in Shibuya and from
25–33 % to 46–60 % in Nishi-Shinjuku, and the time without any solution
drops from 13–17 % to 1–2 % and from 37–40 % to 18–20 %. Both localizers
reach the goal in all 48 runs. The hybrid gains most in Nishi-Shinjuku, where
its medians fall from 0.18–0.20 m to 0.04–0.10 m; the factor graph's glass
canyon there does not improve (0.27 m against 0.14 m), and excursions of
4–6 m remain in its clear and rain runs. At rush hour in Nishi-Shinjuku the
planar hybrid's RMSE is 0.10 m in all three runs (1.6 m max), with at most
30 s of dead reckoning.

The first BeiDou runs found a factor-graph failure (2 of 3 Nishi-Shinjuku
crowd and crowd + rain runs, up to 590 m off). Along a street that
constrains the scan only across it, the particle filter's match slides
along the street among the people; after 10 such scans more than 2 m from
the graph, the graph re-anchors onto it. The correct RTK fixes now
disagree with the estimate by metres and are down-weighted as outliers,
and the NLOS exclusion, ray tracing from the wrong position, drops line
of sight satellites until there is no solution at all. With
`lidar_reanchor_rtk_hold_s` (5 s), a particle-filter match that is more
than 2 m from both the graph and where the last RTK fixed fix puts the
robot (its offset from the graph carried along) re-seeds the particle
filter at the graph instead of moving the graph. The fix is measured
against where it puts the robot, whether or not the graph accepted it,
since a graph that has already drifted rejects exactly the fixes that
would catch it. The tables above are with it.

### A 3D LiDAR (`--lidar3d`)

The hybrid's errors above come from the planar slice: at 0.3 m a LOD2
street is two flat walls, the poles are the only thing that pins the robot
along it, and the people on the sidewalk hide them. `--lidar3d` gives the
robot a 16-ring LiDAR instead (±15°, 1° azimuth, 60 m, 5 Hz, held level),
ray traced through the same mesh, the terrain and the people (upright
cylinders), with the same rain model. Its prior map is the mesh's surfaces
and the open terrain within 64 m of the route, up to 18 m above the ground,
sampled every 0.4 m with their exact normals (6.4 M points in
Nishi-Shinjuku, built in about a minute). `rne_slam::PointCloudMap`
matches each scan (downsampled to 0.6 m voxels) by Huber-weighted
point-to-plane Gauss–Newton over x, y, z and yaw and reports its planar
covariance from the inverse information. A match is used when 60 % of the
scan (50 % while it tracks an already placed robot) lies within 0.2 m of a
mapped surface (the RMS residual would count the people next to the walls). Both localizers take the match in place of
the planar scan match (`update_lidar_match`); while the hybrid is dead
reckoning, a search over its uncertainty, once a second, relocalizes it.

Summary over 3 seeds, RMSE median (the 2D slice's, from the table above, in
brackets):

| Area | Condition | Hybrid: goal | RMSE median | Factor graph: goal | RMSE median |
|------|-----------|--------------|-------------|--------------------|-------------|
| Shibuya | clear | 3/3 | 0.03 m (0.12) | 3/3 | 0.00 m (0.03) |
| Shibuya | crowd | 3/3 | 0.02 m (0.11) | 3/3 | 0.00 m (0.03) |
| Shibuya | crowd + rain | 3/3 | 0.03 m (0.11) | 3/3 | 0.00 m (0.03) |
| Shibuya | glass from 20 m | 3/3 | 0.03 m (0.23) | 3/3 | 0.00 m (0.03) |
| Nishi-Shinjuku | clear | 3/3 | 0.01 m (0.18) | 3/3 | 0.00 m (0.39) |
| Nishi-Shinjuku | crowd | 3/3 | 0.01 m (0.20) | 3/3 | 0.00 m (0.23) |
| Nishi-Shinjuku | crowd + rain | 3/3 | 0.01 m (0.20) | 3/3 | 0.00 m (0.06) |
| Nishi-Shinjuku | glass from 20 m | 3/3 | 0.01 m (0.20) | 3/3 | 0.00 m (0.14) |

Both reach the goal in all 24 runs and never dead-reckon for more than
0.2 s. The scan sees over the crowd to the facades, their setbacks and the
changing heights of the buildings, which pin the robot along the street.
The factor graph's centimetre RMSE is optimistic: the map is the same mesh the world is made of, where a real map would
differ from the street by its survey error and by everything that changed
since.

With the 3D LiDAR the hybrid keeps LiDAR in charge
(`HybridLocalizerConfig::lidar_keeps_charge`): the first scan that agrees
with GNSS takes over, and RTK fixed fixes that pass the gate are fused as
corrections instead of taking over again; GNSS is in charge again only
where the map cannot place the robot. Before, GNSS took over after every
five RTK fixed fixes in a row and handed back after three unusable epochs,
40–50 times a run in these canyons (some stretches lasting seconds); the
hybrid's RMSE was 0.05–0.32 m, most of it from its GNSS stretches. Now it
hands over once, at the start, or not at all.

### Rush hour, and walking around people (`--avoid`)

The **rush hour** condition puts 150 people on the sidewalks, a scramble
crossing at the start (and end) of the route where 120 people cross on each
45 s walk phase of a 100 s cycle, straight across and diagonally, and 40
buses, trucks and cars in two lanes beside the route. The sidewalk walkers
step aside for the robot; the people on the crossing do not. The vehicles
are metal boxes to the GNSS ray tracer (strong reflectors the NLOS
exclusion's city model does not have) and obstacles to both LiDARs. With
the planar slice the hybrid still has to stop and find itself on the road route
in Nishi-Shinjuku (above); with `--lidar3d` neither localizer does. **On the sidewalk** (the default route), 3 seeds each:

| Area | Localizer | `--avoid` | Goal | Time | RMSE median (max error) | Waiting for obstacles | Waiting for walk signals | Someone within 0.5 m |
|------|-----------|-----------|------|------|-------------------------|-----------------------|--------------------------|----------------------|
| Shibuya | hybrid | – | 3/3 | 1136-1140 s | 0.01 m (0.09 m) | 5-8 s | 235-239 s | 4.1-7.5 s |
| Shibuya | hybrid | ✓ | 3/3 | 1319-1438 s | 0.01 m (0.27 m) | 0 s | 117-204 s | 5.5-7.1 s |
| Shibuya | factor graph | – | 3/3 | 1138 s | 0.01 m (0.08 m) | 5-9 s | 234-237 s | 4.6-6.4 s |
| Shibuya | factor graph | ✓ | 3/3 | 1346-1519 s | 0.00 m (0.06 m) | 0 s | 114-204 s | 3.5-10.4 s |
| Nishi-Shinjuku | hybrid | – | 3/3 | 1629-1630 s | 0.01 m (0.09 m) | 5-6 s | 222-226 s | 3.5-8.7 s |
| Nishi-Shinjuku | hybrid | ✓ | 3/3 | 1743-1843 s | 0.01 m (0.08 m) | 0 s | 162-194 s | 14.6-16.8 s |
| Nishi-Shinjuku | factor graph | – | 3/3 | 1629-1630 s | 0.01 m (0.11 m) | 5-6 s | 224-225 s | 3.5-7.7 s |
| Nishi-Shinjuku | factor graph | ✓ | 3/3 | 1744-1836 s | 0.01 m (0.08 m) | 0 s | 121-177 s | 6.2-17.1 s |

The vehicles follow one another (the intelligent driver model: 1.5 m/s² to
accelerate, 2 m/s² to brake, a 2 m gap at a standstill, 1.5 s of headway)
and stop at the scramble crossing's stop line through its walk phase and
4 s of all-red, so queues build up beside the crossing. The run reports how
often they hide a satellite the buildings leave in view: in 3–5 % of GNSS
epochs in Shibuya and 4–7 % in Nishi-Shinjuku (less than 0.1 satellite per
epoch).

On the road route (`--road-route`), the queues first cost the hybrid with `--lidar3d` a metre in
Shibuya: after a long stretch without an RTK fix that agreed with the map,
the wheels had drifted half a metre from the LiDAR estimate, and a run of
wrongly fixed solutions 0.3 m off passed the check meant for a rebuilt
street and took charge (0.87 m off for 3 s). A rebuilt street moves the
facades by metres, so a run must now be at least 1 m off
(`gnss_reanchor_min_offset_m`); Shibuya at rush hour is back to an RMSE of
0.01 m (0.07 m at worst) in 3 seeds, and the construction run
(`--map-shift`) is unchanged. The factor graph had the same weakness
without even the hybrid's departure check: in Shibuya it moved its window
five times onto a run of RTK fixed solutions 2.2 m off, and stayed there
for 12 s once the LiDAR lost the match (RMSE median 0.19 m, 4.3 m at
worst). Both localizers now re-anchor only on a run that agrees with
where the wheels put the robot (`gnss_reanchor_min_departure_ratio`): a
rebuilt street pulls the estimate off the odometry while the fixes stay
with it, and a wrong fix jumps away from both. Checking only how far the
estimate had left the wheels was not enough: they drift a metre over a
long stretch without an agreeing fix, and a wrong run 1.2 m off passed.
The factor graph's worst error in Shibuya at rush hour was then 0.02 m in
every seed on the road route, with and without `--avoid`.
The construction run's factor graph improves too (0.06 m, 2.40 m at
worst, to 0.03 m, 0.11 m).

The sidewalk route, with `--avoid`, found three more ways for a wrong RTK
fix to take over, the first two while it still ran along the curb:

* In Shibuya one wrong fix moved the hybrid 3.6 m for 6 s. After 150
  rejected fixes the gate gave up and accepted the next one unchecked. While
  the LiDAR keeps charge, only a consistent run of fixes now does that.
* In Nishi-Shinjuku the factor graph jumped 13.8 m at 157 s and never
  reached the goal in one seed of three. No fix had agreed with the estimate
  yet, so there was nothing to hold the wrong run against. It is now held
  against the known start carried along by the wheels, and all three seeds
  arrive.
* In Shibuya a run of fixes 1.8 m off moved the hybrid 2.7 m in one seed of
  three. The wheels should have ruled it out, but they were carried along by
  the gyro's own heading: after three minutes without an agreeing fix, mostly
  at red lights, its drift had put them 1.1 m off, on the wrong run's side.
  In both localizers they now follow the estimate's heading. The worst error
  was 0.08 m then; the runs of the table have one of 0.27 m.

A fourth was the hybrid's 0.83 m in Nishi-Shinjuku in one seed of three. The
crowd on the scramble crossing held correct matches at 60 % of the scan on
mapped surfaces, the least a match needed. For over a second none counted, the
estimate loosened, and a wrong RTK fix 0.8 m off passed the gate. A match that
tracks an already placed robot now needs 50 % (finding the robot still needs
60 %); the worst error there is 0.08 m, and the construction run is unchanged
(0.03 m, 0.12 m at worst).

"Someone within 0.5 m" is the time a person's body or a vehicle was closer
than 0.5 m to the robot's centre (its footprint is 0.35 m): a near miss or
worse. Without `--avoid` the robot follows the route and stops for anything
within 0.6 m ahead, 4 to 9 s in every run. `--avoid`
clusters the returns the map cannot explain into people (cutting long
clusters, the sides of buses, into 1 m pieces), tracks them, and picks the
command nearest the route follower's whose rollout clears them, for 2 s or,
in a crowd where nothing does, for 1 or 0.5 s (standing still among people
who do not give way is not safer than moving on). After 3 s at a standstill it
turns to the freer side: standing straight in front of a pole had been its best
choice for good, and one hybrid run in Shibuya never arrived. It never waits
for obstacles, and spends less time at red lights in every run, but it is
slower to the goal in every run, by 3 to 6 minutes in Shibuya and 2 to 4 in
Nishi-Shinjuku. Nor does it keep people away: near misses last longer in nine
of the twelve runs (4-10 s against 4-8 s in Shibuya, 6-17 s against 4-9 s in
Nishi-Shinjuku). A planner that avoids people reactively helps where the
robot would otherwise stand in their way, and hurts where pressing on was the
safer choice; deciding which is the open problem.

### The ray tracer against a real drive (`--urbannav`)

How close is the simulated sky to the real one in these streets? The
[UrbanNav](https://github.com/IPNL-POLYU/UrbanNavDataset) Tokyo dataset
(IPNL, PolyU; MIT licence) has a 35-minute drive through Nishi-Shinjuku on
19 December 2018 with a u-blox F9P receiver and an Applanix POS LV620
reference. `urbannav.py` reads its rover RINEX, the broadcast ephemerides
and the reference, and lists once a second every GPS, Galileo, QZSS and
BeiDou satellite above 5° with its direction at the true position (at the
time the receiver measured, its clock offset taken off its time tag) and the
C/N0 the receiver measured (BeiDou in BeiDou time, with its own Earth
constants and the geostationary satellites' tilted-frame orbit formula).
Satellites the receiver never tracked anywhere on the drive are left out:
its 2018 firmware decoded neither BeiDou's geostationary satellites (C01–C04,
although they stood 19–47° above Tokyo) nor the then-new BDS-3. `--urbannav` traces each direction through PLATEAU
(six 1 km tiles around the drive, 14 280 buildings) and sorts them into line
of sight, NLOS (only a reflected or diffracted path) and blocked:

```bash
python3 scripts/fetch_plateau_tokyo.py 53394514 53394515 53394524 53394534
# Tokyo_Data/Shinjuku/{reference.csv, base.nav, rover_ublox.obs, base_trimble.obs} from the dataset
python3 examples/152_plateau_gnss_navigation/urbannav.py target/urbannav/Shinjuku target/urbannav/shinjuku_sky.csv
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- --urbannav target/urbannav/shinjuku_sky.csv
```

| Predicted | Share of 58 885 satellite-epochs | Tracked by the receiver | C/N0 median | ≥ 40 dB-Hz |
|-----------|-------|---------|------|------|
| line of sight | 56.5 % | 93.0 % | 44 dB-Hz | 67.9 % |
| NLOS (reflected or diffracted) | 15.2 % | 61.8 % | 31 dB-Hz | 5.0 % |
| blocked | 28.4 % | 26.3 % | 27 dB-Hz | 0.5 % |

The classes separate the way the physics says they should: what the model
calls line of sight is tracked and strong, what it calls NLOS is tracked but
about 13 dB weaker (the reflection loss), and what it calls blocked is
mostly lost. 98 % of the strong signals were predicted line of sight. As a
classifier of strong signals the model agrees with the receiver on 81 % of
the satellite-epochs, against 79 % for the best elevation mask (53°,
chosen after the fact); between 20 and 60° elevation, where the street
rather than the elevation decides, 77.5 % against 72 %. By system it agrees
on 86 % of the GPS and 85 % of the Galileo satellite-epochs and on 76 % of
the QZSS and BeiDou ones (without BeiDou: 83 % overall, against 79 %
for the best mask, and 80 % against 71 % between 20 and 60°). Over the drive it
predicts 15.9 satellites in line of sight per second (10.6 without
BeiDou); the receiver tracked 11.0 at 40 dB-Hz or more (7.7). Its
misses: 32 % of the predicted line-of-sight signals were weaker than 40
dB-Hz (trees, overpasses and pedestrian decks are not in LOD2, and the
reference point is the vehicle's IMU, 2.8 m above the terrain, not the
antenna), and 26 % of the predicted blocked ones were still tracked
(through reflections the model misses: see their code below).

#### Code errors

The receiver's pseudoranges say more than its C/N0: how late each signal
arrived. With the dataset's base station (a Trimble receiver 9 km away),
`urbannav.py` also writes each satellite's L1 code single difference,
rover minus base, less the true ranges. The satellite's clock and orbit
cancel in it, and over 9 km so does nearly all of the atmosphere; what is
left is the rover's own code error plus the two receivers' clocks.
`--urbannav` takes the clocks off (one offset per second and a constant per
system, both the median over the signals at 45 dB-Hz or more, which are
within a meter of the truth whatever the model says) and compares the
error left, over 28 816 satellite-epochs, with the excess delay of the
path the simulated receiver would track (the strongest; zero in line of
sight):

| Predicted | Measured code error, median | p90 | Model, median | p90 | Measured minus model, satellite by satellite, median |
|-----------|------|------|------|------|------|
| line of sight | 0.0 m | 1.3 m | 0 | 0 | 0.0 m |
| NLOS, reflected once (1 474) | 20.8 m | 98.0 m | 33.6 m | 92.0 m | −2.4 m |
| NLOS, reflected twice (160) | 32.0 m | 64.4 m | 74.6 m | 75.2 m | −16.1 m |
| NLOS, diffracted (2 077) | 2.5 m | 37.9 m | 0.2 m | 1.2 m | +2.3 m |
| NLOS, any | 8.9 m | 66.3 m | 1.1 m | 74.1 m | |
| blocked, still tracked | 22.8 m | 110.2 m | no path | | |

Where the model sees the satellite the code is right: 90 % of the signals
are within 1.3 m once the clocks are off (the median is zero by
construction, the clocks coming from the strong signals, most of which are
these). Where it predicts
NLOS the code is late, by about what the model says: satellite by
satellite, the predicted and measured delays correlate 0.54, 72 % agree
within 20 m and the median difference is 6.8 m, against delays of up to a
hundred meters. The model's C/N0 matches too: the measured is 1.6 dB below
the model's in line of sight and 0.8 dB below it in NLOS (medians; the
NLOS spread, ±12 dB, is the fading of several reflections adding up,
which the comparison leaves out).

The medians of a class can mislead: single reflections are 21 m late
against the model's 34 m, but satellite by satellite the model is only 2.4
m long at the median; the two distributions differ in which satellites
fill their middles, not in how far the model is off for each. Where it is
off, it is off in three places. Double reflections run long, 75 m against
32 m: the receiver tracked something shorter than the model's strongest
path (160 satellite-epochs, too few to say what). Diffraction runs short,
0.2 m against 2.5 m with a tail to 38 m: where it predicts a signal bent
over an edge, the receiver often tracked a reflection instead. And the
satellites it calls blocked but the receiver still tracked arrived 23 m
late at the median: reflections it misses, not diffraction. None of the
changes tried closed these gaps (each moved the satellite-by-satellite
correlation by at most 0.02 and the median difference by at most 0.7 m):
searching for reflectors up to 300 m away instead of 90 m, tracking the
earliest path within 3, 6 or 10 dB of the strongest, tracing single
reflections only, and treating the towers' facades as concrete instead of
glass. The receiver model is left as it was.

### What GNSS adds (`--ghost`)

With the map the world is made of, a known start and a route the map
covers, the 3D LiDAR holds the robot on its own: the renders above are
magenta (LiDAR) from start to goal, and GNSS seems to add nothing. It adds
the cases where a LiDAR map cannot hold the robot. `--ghost` runs a second
localizer beside the real one, on the same LiDAR and wheels but without
GNSS. The render draws where it thinks the robot is (a red robot under a
tall red pole, its track in red, a red line to the real one), and the HUD
adds a top-down map of the route with the robot's track in yellow and the
ghost's in red, since the ghost is often out of the camera's view.

```bash
cargo run --release -p plateau_gnss_navigation --features capture --example 152_plateau_gnss_navigation -- \
  --quick --area suburb --lidar3d --beidou --ghost --render target/152_render_suburb
cargo run --release -p plateau_gnss_navigation --features capture --example 152_plateau_gnss_navigation -- \
  --quick --area shibuya --lidar3d --beidou --ghost --unknown-start --render target/152_render_unknown
```

| Case (3D LiDAR, BeiDou) | With GNSS: RMSE (max) | Without GNSS: RMSE (max) |
|------|-----------------------|--------------------------|
| **Open ground** (`--area suburb`): a synthetic 1.2 km straight road, houses at both ends and 500 m of rice paddies and fields between them | 0.00 m (0.11 m) | 25 m (74 m) |
| **Unknown start** (`--area shibuya --unknown-start`): both start 25 m from the truth with a 30 m sigma | 0.57 m (25 m, the first second) | 73 m (125 m) |
| **Park** (`--area park`): through Shinjuku Central Park and back | 0.21 m (3.0 m) | 29 m (109 m) |
| **Off the map** (`--area shibuya --map-gap 430:570`): the spur north of the route's turn, 140 m there and back, is not in the LiDAR map | 0.18 m (1.4 m) | 0.22 m (1.4 m) |
| **Construction** (`--area shibuya --map-shift 430:570:2.5:0`): the spur's buildings stand 2.5 m east of where the map has them | 0.16 m (2.5 m) | 1.11 m (2.5 m) |

The wheels read 1 % long and the gyro 0.001 rad/s high, and the hybrid
calibrates both wherever RTK or the LiDAR holds it
(`odometry_scale_calibration`, `gyro_bias_calibration`): 0.990 and 0.0010
rad/s in every run. That shortened what the localizer without GNSS drifts
while it dead reckons: across the suburb's fields 25 m RMSE instead of 87 m,
off the map 0.22 m instead of 1.06 m. In the park it still loses itself
under the trees, and the LiDAR then holds it at a wrong place with a wrong
heading. A relocalizing match must now agree with the gyro's heading within
3 sigma (`lidar_relocalize_yaw_gate_sigma`), which keeps two of four noise
realizations (`--seeds 4`) within 3 m RMSE (2.6 and 2.7 m, against 18 and
19 m without the gate); in the other two the heading turns while the LiDAR
tracks, after the relocalization, and the gate cannot help (29 and 37 m,
against 31 m).

* **Open ground.** The suburb is made up, not PLATEAU: two-storey gabled
  houses with eaves, balconies and air conditioners behind block walls or
  hedges, cars in the drives, garden trees, concrete utility poles with
  their wires, side lanes with curve mirrors and vending machines; then
  rice paddies and vegetable fields, with woods, farmhouses and
  greenhouses only beyond the LiDAR's 60 m and hills on the horizon. In the fields the scan holds only the ground, which
  fits the map anywhere: such a match pins no horizontal direction and is
  not used (the HUD says only open ground is in reach). GNSS, RTK fixed
  under the open sky, takes charge and hands back to LiDAR among the houses
  at the far end. Without GNSS the robot dead reckons across the fields,
  its heading drifting, and reaches the far houses too far off for the
  matcher to find itself again.
* **Unknown start.** The first RTK fixed solution, a second in, puts the
  robot where it is; LiDAR takes over from there. Without GNSS the scan
  matcher searches a few metres around a start 25 m off, fits whatever it
  finds there and never recovers.
* **Park, off the map, construction.** Small: the toilets and shelters in
  the park, and the buildings around the spur, keep something within the
  LiDAR's 60 m most of the way, and the wheels carry the robot through the
  rest.
  On the rebuilt spur the RTK fixed fixes disagree with LiDAR, consistently
  among themselves; after 15 of them the hybrid concludes the map is wrong
  there, re-anchors on GNSS and lets LiDAR back only with a match that
  agrees (`HybridLocalizerConfig::lidar_keeps_charge`). Until it does, the LiDAR
  can follow the shifted buildings for a few seconds, 2.5 m off: whether it
  locks onto them first is chance (0.22 m at most in an earlier run, 2.5 m
  in the table's, with or without the gyro calibration, and 0.12 m in the
  latest).

Among tall buildings GNSS does not replace the map. With most of
Shibuya's route left out of the LiDAR map (`--map-gap 300:754`), RTK fixes
only 10–16 % of the time in the canyons, the robot dead reckons between
fixes, stops for safety and does not reach the goal (21 m RMSE; 2.1 m
without GNSS, whose LiDAR still has the first 300 m). GNSS is what carries
the robot where the sky is open and the map has nothing to hold: fields,
river banks, car parks, and a start with no idea where it is.

![A synthetic suburb before the odometry calibration: GNSS takes charge across 500 m of fields where the LiDAR sees only the ground; the localizer without GNSS, which has neither the RTK positions nor the dual-antenna heading, curves 235 m off](../../docs/media/plateau-gnss-suburb.gif)

The same run from a low camera behind the robot (`--render-cinematic`,
encoded with `--width 640 --colors 192`):

![The suburb from behind the robot: houses, parked cars and utility poles, then the fields where only GNSS holds it](../../docs/media/plateau-gnss-suburb-promo.gif)

Shibuya's unknown start is shown on the sidewalk route. There the localizer
without GNSS stays 10–25 m off for the first 194 s and then finds itself
(8.1 m RMSE over the run, against 0.04 m with GNSS); on the old route of the
table it never did.

![Shibuya with the localizers switched on 25 m from where they think: the localizer without GNSS stays 10–25 m off for three minutes, until the LiDAR match finds the right street](../../docs/media/plateau-gnss-shibuya-unknown-start.gif)

### A tunnel (`--area tunnel`)

The suburb with a ridge across its fields and a 300 m road tunnel through
it: concrete walls, a ceiling at 6.5 m, lamps every 12 m, an emergency
telephone recess every 100 m, and an 18 m headwall at each portal. Inside,
no satellite is in view, and the walls pin the robot across the tunnel but
not along it.

```bash
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --quick --area tunnel --lidar3d --beidou --ghost
```

| 3D LiDAR, BeiDou | RMSE (max) |
|------|------|
| With GNSS | 0.02 m (0.55 m) |
| Without GNSS (`--ghost`) | 0.02 m (0.05 m) |

GNSS adds nothing here, and the tunnel is not the hard case it looks:
the scan's point-to-plane covariance is narrow across the tunnel and wide
along it, so the hybrid takes the lateral position from LiDAR and the
along-track position from the wheels, and the far headwall, in reach
before the exit, takes back what they drifted. The wheels read 1 % long,
3 m over the tunnel; the hybrid calibrates their scale wherever RTK or the
LiDAR holds it (`odometry_scale_calibration`, 0.9901 by the tunnel), and
the matches keep the wheels' position along the tunnel
(`remap_weak_ratio`), which leaves 0.55 m at most (3.1 m without either,
1.4 m with the calibration alone). The fields on
either side are only 100 m long, and a headwall or the houses are always
within the LiDAR's 60 m. GNSS (none for 26 % of the run) matters for a
longer tunnel that opens onto open ground.

### A long tunnel (`--area longtunnel`)

A 2.4 km road: the towns at both ends, and in the middle a kilometre of
the same tunnel between 350 m of fields on either side.

```bash
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --quick --area longtunnel --lidar3d --beidou --ghost
```

| 3D LiDAR, BeiDou | RMSE (max) |
|------|------|
| 3D LiDAR, BeiDou | `rne_slam` | lidar_localization_ros2 (`--lidarloc`) |
|------|------|------|
| With GNSS | 0.02 m (0.61 m) | 0.05 m (0.29 m) |
| Without GNSS (`--ghost`) | 0.27 m (3.9 m) | 4.1 m (16 m) |

The wheels read 1 % long and the gyro 0.001 rad/s high. Uncalibrated, the
wheels drifted 11 m along the kilometre of tunnel; at the exit the far
headwall is behind the robot and the fields ahead hold nothing to pin it,
so only the first RTK fixes took it back (4.2 m RMSE, 11.5 m max), and
without GNSS the gyro's bias turned the robot 25 m off across the next
350 m of fields, where the far town's LiDAR locked onto the wrong place
(17.8 m RMSE, 70 m max). The hybrid now calibrates both wherever RTK or
the LiDAR holds it (`odometry_scale_calibration`, 0.9901, and
`gyro_bias_calibration`, 0.0010 rad/s, both from the first town), and the
robot crosses the fields within a few metres without GNSS. Along the
tunnel `rne_slam`'s matches slid by up to 3.5 m, carried by the few lamp
fittings that pin them along it; its point-cloud matches now drop the
correction along a direction pinned less than 2 % as hard as the other
(`PointCloudMatchConfig::remap_weak_ratio`, the solution remapping
lidar_localization_ros2 also does) and follow the calibrated wheels there
instead: 0.02 m RMSE, from 1.49 m.

The last 200 m of the tunnel and the fields after it, from a low camera behind
the robot (`--render-cinematic --render-from 1250 --render-to 1560`):

![The long tunnel's exit with the wheels and the gyro calibrated: the robot leaves the tunnel on the LiDAR, RTK takes over on the fields, and the localizer without GNSS crosses them within a metre](../../docs/media/plateau-gnss-long-tunnel.gif)

### Crowds and traffic for the 3D LiDAR (`--weather`)

`--weather crowd|rain|rush` runs the main configuration in the conditions
of `--conditions` (60 pedestrians; them in rain; rush hour with 150
pedestrians, a scramble crossing and 40 vehicles), so that they can be
combined with `--lidar3d` and `--lidarloc` (results above).

### An aged map (`--aged-map`)

The LiDAR map above is the world's own surfaces, which flatters the LiDAR.
`--aged-map` builds it as a survey some time ago would have it:

* 2 cm of noise on every point, and a slow warp of up to about 8 cm across
  the area, as a SLAM map drifts;
* a third of the poles and vending machines, and a quarter of the trees and
  hedges, gone or moved since, so the map has none of them;
* cars parked at the kerb of built-up streets during the survey, every
  45–75 m, that the world no longer has.

```bash
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --quick --area shibuya --lidar3d --beidou --ghost --aged-map
```

| RMSE (max), 3D LiDAR, BeiDou | exact map | aged map |
|------|------|------|
| Shibuya, with GNSS | 0.01 m (0.06 m) | 0.05 m (0.12 m) |
| Shibuya, without GNSS | 0.00 m (0.04 m) | 0.05 m (0.10 m) |
| Nishi-Shinjuku, with GNSS | 0.01 m (0.25 m) | 0.04 m (0.10 m) |
| Nishi-Shinjuku, without GNSS | 0.01 m (0.25 m) | 0.04 m (0.10 m) |
| Suburb, with GNSS | 0.00 m (0.11 m) | 0.04 m (0.21 m) |
| Suburb, without GNSS | 25 m (74 m) | 2.7 m (7.4 m) |

The survey's warp is what the LiDAR now reports, a few centimetres; the
missing furniture and the phantom cars do not break the match among
buildings, and the conclusions stand: the map holds the robot wherever
buildings are in reach, GNSS carries it across the fields.

Among Nishi-Shinjuku's towers RTK once fixes its ambiguities wrongly and
jumps 3.5 m, as consistently as a rebuilt street would make it disagree
with the map. The hybrid tells the two apart by which side left the
wheels: a rebuilt street pulls the matches, and the estimate with them,
off the odometry; a wrong fix jumps while the estimate follows the wheels
(`HybridLocalizerConfig::gnss_reanchor_min_departure_ratio`, 0.5 here).
Before that, the wrong fix took over from an exact match and held the
robot 3.7 m off (0.61 m RMSE).

### lidar_localization_ros2's registration (`--lidarloc`)

`--lidarloc` localizes the 3D scans with
[lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2)
instead of `rne_slam::PointCloudMap`, through its ROS-free core and
[`rne_adapter_lidarloc`](../../adapters/lidarloc/rne_adapter_lidarloc): the
code the ROS 2 node runs, without ROS. Every scan goes through the node's
per-scan tracking (`lidarloc_localize`), seeded with the hybrid's estimate
as the node is seeded with odometry:

* NDT_OMP at 1 m on the whole map, one thread so that runs repeat exactly;
* the node's measurement gate, which decides whether a scan is used, with
  the seed correction guards its quickstart turns on with an odometry seed
  (no scan may move the pose more than 0.5 m from the seed, nor 0.3 m in
  all over 2 s);
* the map-distance prefilter at 1 m, which leaves the people, cars and rain
  the map lacks out of the alignment;
* local re-acquisition after an outage: once two seconds of scans are
  rejected, a branch-and-bound search on an occupancy grid of the map
  around the estimate, confirmed by the gate on the next scan;
* global localization (`lidarloc_global_localize`, the node's G2 "bbs3d"
  search over the whole map) every 5 s until the robot is first placed:
  with an unknown start. Not later: the suburb's rows of similar houses
  hold other places that fit as well as the right one.

Two checks stand between NDT and the hybrid:

* **The point-to-plane fit.** Started at NDT's pose, the map's
  point-to-plane fit must settle within 0.3 m of it. On the open ground
  before the tunnel, with the headwall at the edge of range, NDT stopped
  0.5–2.6 m off (its 1 m cells pin a scan of bare ground to their lattice)
  and the gate let it through. The fit's residuals give the covariance the
  hybrid weighs the scan by.
* **Solution remapping**, lidar_localization_ros2's own
  (`enable_degeneracy_remapping`, which came out of this example): where
  NDT's Hessian is weakest along a horizontal translation with under 5 % of
  its strongest eigenvalue (along a tunnel), and along every horizontal
  direction fewer than 2 % of the scan's points face a surface that pins it
  (`degeneracy_remapping_min_horizontal_constraint`: bare ground, which the
  Hessian misses), the part of NDT's correction in that direction is
  dropped. NDT and the point-to-plane fit otherwise slid along the tunnel
  together, below the seed guards' limits, and dragged the estimate 95 m.

While the hybrid dead reckons, `rne_slam`'s search over the window runs once
a second. The NDT Hessian is also reported as a covariance
(`Alignment::planar_covariance`), but it cannot tell open ground: on the
fields it claims about 2 cm (σ) in every horizontal direction, where the
point-to-plane residuals, rightly, pin none.

```bash
sudo apt-get install libpcl-dev libeigen3-dev libomp-dev
scripts/build_lidarloc.sh
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --quick --area suburb --lidar3d --beidou --ghost --lidarloc
```

| 3D LiDAR, BeiDou: RMSE (max) | `rne_slam` | lidar_localization_ros2, registration only (before) | lidar_localization_ros2, tracking |
|------|------|------|------|
| Shibuya, with GNSS | 0.01 m (0.06 m) | 0.09 m (1.06 m) | 0.03 m (0.45 m) |
| Shibuya, without GNSS | 0.00 m (0.04 m) | 0.03 m (0.11 m) | 0.03 m (0.12 m) |
| Shibuya at rush hour (`--weather rush`), with GNSS | 0.01 m (0.07 m) | | 0.03 m (0.13 m) |
| Shibuya, unknown start, with GNSS | 0.57 m (25 m) | | 0.57 m (25 m) |
| Shibuya, unknown start, without GNSS | 73 m (125 m) | | 0.60 m (25 m) |
| Suburb, with GNSS | 0.00 m (0.11 m) | 0.10 m (1.87 m) | 0.02 m (0.19 m) |
| Suburb, without GNSS | 25 m (74 m) | 90 m (242 m) | 19 m (34 m) |
| Tunnel (`--area tunnel`), with GNSS | 0.02 m (0.55 m) | | 0.04 m (0.29 m) |
| Tunnel, without GNSS | 0.02 m (0.05 m) | | 0.06 m (0.46 m) |

* **Unknown start.** lidar_localization_ros2's global search finds the robot
  in the first scan (14 s of computing), without GNSS. `rne_slam` searches
  only a few metres around a start 25 m off, and without GNSS never finds
  itself on this route.

![Shibuya with both localizers started 25 m off: lidar_localization_ros2's global search places the one without GNSS (red) in the first scan](../../docs/media/plateau-gnss-lidarloc-unknown-start.gif)
* **Everywhere else** the two hold the robot alike. NDT's 1 m cells are
  coarser than point-to-plane on a map sampled from the very surfaces the
  LiDAR sees, so it stays a few centimetres less exact, and the conclusions
  hold: either LiDAR holds the robot among the buildings, and only GNSS
  carries it across the fields.
* **The tunnel** depends on the wheels along it, and they read 1 % long.
  With their scale calibrated before the tunnel (0.9901, by the hybrid's
  `odometry_scale_calibration`), lidar_localization_ros2 with solution
  remapping follows them through it and stays within 0.29 m (2.82 m before
  the calibration); `rne_slam`, whose matches now remap too, within
  0.55 m (3.08 m).
* **What each check is for**, in the tunnel with GNSS (before the odometry
  calibration): without the seed
  correction guards NDT slid along the tunnel (42 m RMSE); without the
  point-to-plane check it stopped metres off on the open ground at the
  portals (12 m at most); without solution remapping it slid along the
  tunnel together with the point-to-plane fit (95 m at most).

## Limits

* LOD2 buildings are prisms with roofs: no balconies, signs, glass detail or
  ground-floor arcades in the geometry, and the facade material is guessed
  from the height. The procedural facades, their relief, the shops and the
  signs are only drawn: they follow the building's height and material, not
  its real appearance.
* The bridges, decks and road surfaces are drawn but not yet part of the
  GNSS and LiDAR models, and the photo textures do not change the facade
  material.
* The street furniture, the pedestrians and the traffic are synthetic:
  pedestrians walk fixed stretches or straight across the crossing and do
  not obstruct one another; vehicles drive a loop along the route's streets,
  follow one another and stop where the robot crosses, but not at other
  intersections (they are left out where a lane would leave the carriageway,
  near the scramble crossing, and where two would overlap while turning).
  Every signal changes at the same time.
* The 3D LiDAR's map is the mesh the world is made of, so map error and
  change are absent and its accuracy is optimistic.
* Rain does not attenuate GNSS (well under 0.1 dB at L-band) and does not
  change the LiDAR's maximum range.
* The terrain is interpolated from building bases, not a road surface model.
* The constellation is nominal (24 GPS, 24 Galileo, 4 QZSS); a real receiver
  in Tokyo also tracks GLONASS and BeiDou and sees more satellites.

Data: 3D City Model (Tokyo 23 wards) 2020, Project PLATEAU / MLIT, used
under the PLATEAU site policy (compatible with CC BY 4.0). The model is
fetched at run time and not stored in this repository; the media in
`docs/media` are derived from it.

To regenerate the GIFs (any GPU, or Mesa's lavapipe; Pillow for the HUD):

```bash
python3 scripts/fetch_plateau_tokyo.py
cargo run --release -p plateau_gnss_navigation --features capture \
    --example 152_plateau_gnss_navigation -- --quick --area shibuya --lidar3d --beidou --render-weather --render target/152_render
cargo run --release -p plateau_gnss_navigation --features capture \
    --example 152_plateau_gnss_navigation -- --quick --area shinjuku --lidar3d --beidou --render target/152_render
python3 examples/152_plateau_gnss_navigation/encode.py target/152_render/shibuya docs/media/plateau-gnss-shibuya.gif --stride 4
python3 examples/152_plateau_gnss_navigation/encode.py target/152_render/shinjuku docs/media/plateau-gnss-shinjuku.gif --stride 4
```
