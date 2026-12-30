# Example 152: GNSS and LiDAR navigation in real Tokyo streets (PLATEAU)

```bash
python3 scripts/fetch_plateau_tokyo.py            # once: ~450 MB of CityGML
python3 scripts/fetch_plateau_tokyo.py 53394524 53394534  # once: ~80 MB more, Central Park
python3 scripts/fetch_open_geodata.py osm --bbox 139.6983,35.6589,139.7019,35.6618  # once: OSM, Shibuya
python3 scripts/fetch_open_geodata.py osm --bbox 139.6937,35.6887,139.6977,35.6927  # once: OSM, Nishi-Shinjuku
python3 scripts/fetch_open_geodata.py osm --bbox 139.6888,35.6870,139.6925,35.6920  # once: OSM, Central Park
python3 scripts/fetch_open_geodata.py tokyopc --sheets 09LD1637 09LD1638 09LD1639 09LD1647 09LD1648 09LD1649 09LD1657 09LD1658 09LD1659  # optional, 2 GB: Tokyo's laser point cloud, Nishi-Shinjuku and Central Park (`--pointcloud-survey`, `--realistic`)
python3 scripts/fetch_open_geodata.py tokyopc --sheets 09LD2649 09LD2659 09LD2669 09LD2740 09LD2750 09LD2760  # optional, 1.3 GB: the same, Shibuya
scripts/build_gnsspp.sh                           # once: libgnss++ for RTK
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation
```

The same delivery robot as [example 151](../151_gnss_lidar_navigation/README.md),
but in real streets: around **Shibuya Station** and the **Nishi-Shinjuku**
tower district, built from Project PLATEAU's LOD2 city model. The full run
(both areas, five configurations each) takes about 40 minutes;
`--quick` runs only the main configuration, `--config "factor graph"` the
configurations whose label contains the text, `--area shibuya` one area, and
`--survey` only the sky survey (seconds), `--real-sky` the real sky of 2026-11-26 instead of the nominal constellations; `--conditions` runs crowds, rain,
glass canyons and rush hour instead, `--seeds N` each N times with
different noise, `--lidar3d` localizes with a 3D LiDAR, `--avoid` walks
around people, `--urbannav` checks the ray tracer against a real drive,
`--urbannav-lidar` the 3D LiDAR against its scans, and `--shadow-matching`
tries shadow matching on it (below).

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

Most results below are from a map without errors, and are better than a real
robot would do. For figures nearer to a real street, use `--realistic`:

### Realistic settings (`--realistic`)

```bash
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --quick --area shinjuku --realistic --draw 1     # needs the point cloud's sheets
```

It stands for the settings that the sections below measured, mostly against
UrbanNav's real drive through Shinjuku; a flag given as well keeps its own value:

| Settings | What they put in | From |
|------|------|------|
| `--lidar3d --pointcloud-map --leafless-map --trunks` | the street as surveyed, not bare buildings | Tokyo's airborne laser point cloud |
| `--beidou` | the constellations a robot's receiver tracks | |
| `--standing-only` | without the people and vehicles of the survey day | [the survey's passes](#who-was-crossing-that-day---standing-only) |
| `--street-changes 0.65,0.85,0.7,0.8 --tree-spacing 8 --map-trunks none` | things of the map that are gone or elsewhere, walls set back, no guessed trunks in the map | [real scans, beam by beam](#what-the-map-has-and-the-street-has-not---street-changes) |
| `--weather crowd` | 60 pedestrians | [an estimate](#how-crowded-is-nishi-shinjuku) from MLIT's people-flow data |
| `--wall-offsets 0.42` | walls that stand off the map's | real scans, pairs of walls |
| `--map-warp 0.27` | a 3D map that is off as a whole, smoothly | real scans, buildings against point cloud |
| `--pass-error 0.18` | matches off by a different amount on each run | real scans, streets driven twice |
| `--wall-error 0.42,0.3` | a localizer that allows for the first two | |
| `--gnss-error 0.2,0` | a localizer that allows for wrong RTK fixes | [recorded runs](#an-rtk-fix-that-is-off---gnss-error) |
| `--lasting-errors` | an honest claim of how far off it is; the estimate stays the same | [recorded runs](#an-honest-claim---lasting-errors) |
| `--realistic-sensors` | a gyro that wanders, wheels that slip, 3D scans swept while moving (`--ideal-sensors`: none) | [the drive's IMU and wheels](#the-drives-gyro-and-wheels---realistic-sensors) |
| `--avoid` | a robot that goes around what its error puts in its way (`--no-avoid`: waits for it) | the runs below |

`--draw K` draws other walls, another shift of the map and other changes; `--first-seed K` draws other
noise and another error of the run's own.

Three draws each (`--draw K --first-seed K`, K = 1 to 3) on the sidewalk route, against
one run of the same street and crowd with a perfect map and ideal sensors (the first two
rows' flags, `--standing-only` and the crowd only); RMSE / max, and the share of the time
outside the claimed 99.7 % ellipse:

| Area | Perfect map | `--realistic` | Time | `--ideal-sensors` | Time | `--ideal-sensors --no-avoid` | Time (waiting) |
|------|------|------|------|------|------|------|------|
| Nishi-Shinjuku | 0.05 / 0.57 m, 3 % | 0.35 / 0.82 m, 1 % | 1560 s | 0.33 / 0.73 m, 1 % | 1544 s | 0.33 / 0.86 m, 1 % | 1422 s (1 s) |
| | | 0.36 / 0.86 m, 1 % | 1626 s | 0.45 / 0.96 m, 5 % | 1672 s | 0.35 / 0.74 m, 1 % | 1422 s (0 s) |
| | | 0.36 / 0.96 m, 4 % | 1557 s | 0.35 / 0.81 m, 1 % | 1544 s | 0.45 / 0.90 m, 3 % | 2079 s (656 s) |
| Shibuya | 0.03 / 0.43 m, 1 % | 0.54 / 0.92 m, 7 % | 1047 s | 0.35 / 0.81 m, 1 % | 982 s | 1.41 / 1.87 m, 41 % | **stuck at 315 m** (1580 s) |
| | | 0.41 / 0.92 m, 3 % | 990 s | 0.45 / 1.03 m, 6 % | 1059 s | 0.60 / 1.52 m, 21 % | 939 s (27 s) |
| | | 0.37 / 0.76 m, 1 % | 1012 s | 0.36 / 0.80 m, 0 % | 1004 s | 0.40 / 1.09 m, 3 % | 910 s (3 s) |
| Central Park | 0.02 / 0.12 m, 0 % | 0.30 / 1.04 m, 3 % | 1577 s | 0.28 / 0.94 m, 2 % | 1571 s | 0.29 / 1.06 m, 4 % | 1507 s (0 s) |
| | | 0.25 / 0.80 m, 1 % | 1608 s | 0.26 / 0.79 m, 1 % | 1578 s | 0.37 / 0.77 m, 3 % | 1751 s (241 s) |
| | | 0.18 / 0.92 m, 1 % | 1555 s | 0.21 / 0.96 m, 2 % | 1561 s | 0.24 / 0.71 m, 3 % | 1660 s (148 s) |

So expect 0.2-0.55 m, not 0.03 m, and up to a metre at worst. All nine runs reach the goal.
The sensors' errors change little: 0.35 m on average with them, 0.34 m without, some runs
better and some worse. The LiDAR and RTK take them out as they come.

The error also moves the robot: off its line by 0.9 m, it faces something it should
have passed. Without `--avoid` it stands there until the estimate comes right,
eleven minutes in Nishi-Shinjuku's third run and for good in Shibuya's first
(both `--ideal-sensors`, as is all of this comparison). With it,
it goes around, at the price of up to a sixth more time where nothing had held it. It
also keeps further from things: 0.50-0.56 m at the closest, against 0.25-0.37 m. The
smaller errors may be the walking on, or other noise: in one run of the nine
the error is clearly larger. The claimed ellipse is still too small (it should be left
0.3 % of the time).

One run got lost, when the gyro's wander was still an assumed one, three times larger
([measured since](#the-drives-gyro-and-wheels---realistic-sensors)), and without `--avoid`:
Nishi-Shinjuku's second, 62 m off. It stood before an obstacle, 1.0 m off and without
a match for 100 s, and then took three wrong RTK fixes 36 m away: while dead reckoning it
did not ask whether the wheels had turned. Now it does (`gnss_reanchor_check_while_lost`),
and the same run stays within 3.2 m, but still stands there and does not reach the goal;
walking around the obstacle is what gets it there. The nine runs with `--ideal-sensors` are
the same with and without the check.

On the older road route (`--road-route`) the same three draws gave 0.31-0.37 m in
Nishi-Shinjuku, 0.25-0.87 m in Shibuya and 0.12 m in the park, all to the goal. There, before
`--street-changes`, the streets gave 0.18-0.36 m and the park 0.09-0.13 m. Without GNSS
(`--ghost`, same runs) the changes decide: in the park the LiDAR alone was
0.25-0.34 m off, and then 1.14-2.75 m, up to 7.3 m, for there the guessed trunks in the
map had held it. In the streets it was 0.33-0.55 m.

Shibuya with a perfect map used to err by 0.21, 0.09 and 0.12 m, up to 2.19 m. That
was the survey day's crowd, frozen on the scramble crossing
([`--standing-only`](#who-was-crossing-that-day---standing-only)).

It is still kinder than the street: a fifth of the real drive's returns lie on the
map, a third of the simulated ones. The offsets and the changes come from one
drive by a car in one district; Shibuya and the park are given the same, none
having been measured there.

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
    GNSS --> DeadReckoning: 3 solutions in a row rejected
    DeadReckoning --> LiDAR: the scan finds its place in the map\n(searched over the EKF's uncertainty)
    LiDAR --> DeadReckoning: no reliable match for 20 scans\nor the robot leaves the map
    DeadReckoning --> GNSS: 5 RTK fixed solutions in a row pass
    LiDAR --> GNSS: 5 RTK fixed solutions in a row pass
```

A GNSS solution passes when it uses at least 6 satellites, its HDOP is at
most 2.5, its reported sigma at most 4 m, the receiver's consistency check
excluded at most 2 satellites, and it lies within the EKF's 99 % gate. It
is fused only while GNSS is in charge; outside, passing solutions only
count toward taking over. Two escapes keep a wrong estimate from locking
GNSS out: 15 gate-rejected RTK fixed solutions that agree with each other
relative to the odometry re-anchor the estimate on them, and a solution
that has failed only the gate for 30 s is taken anyway if it is RTK fixed
or the EKF's own uncertainty has grown past 3 m. After 10 s of dead
reckoning (3 s with `--lidar3d`) the robot stops until GNSS or the LiDAR has it again, unless
the hybrid's position uncertainty is still under 1 m: then it drives on,
for at most 30 s. The factor graph does not switch: it weighs the last
seconds of all sources together, and its HUD lines report the inputs
instead of verdicts.

## Results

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
| Shibuya | map-aided GNSS + QZSS | reached, 778 s | 0.04 / 0.26 m | 1 % | 0 / 778 s | 0.0 s |
| Shibuya | no map aid | reached, 778 s | 0.04 / 0.26 m | 1 % | 0 / 778 s | 0.0 s |
| Shibuya | no QZSS | reached, 778 s | 0.04 / 0.26 m | 1 % | 0 / 778 s | 0.0 s |
| Shibuya | **factor graph** | reached, 768 s | 0.03 / 0.12 m | 1 % | — | 0.1 s |
| Shibuya | factor graph, no map aid | reached, 769 s | 0.04 / 0.14 m | 1 % | — | 0.1 s |
| Nishi-Shinjuku | map-aided GNSS + QZSS | reached, 963 s | 0.06 / 0.52 m | 1 % | 0 / 962 s | 0.0 s |
| Nishi-Shinjuku | no map aid | reached, 963 s | 0.06 / 0.52 m | 0 % | 0 / 962 s | 0.0 s |
| Nishi-Shinjuku | no QZSS | reached, 963 s | 0.06 / 0.52 m | 1 % | 0 / 962 s | 0.0 s |
| Nishi-Shinjuku | **factor graph** | reached, 950 s | 0.04 / 0.23 m | 1 % | — | 0.1 s |
| Nishi-Shinjuku | factor graph, no map aid | reached, 952 s | 0.04 / 0.18 m | 0 % | — | 0.1 s |

Re-run on 2026-12-04 with the hedges, fences and trees from
OpenStreetMap ([below](#hedges-fences-and-trees-from-openstreetmap---no-osm-scenery-to-leave-out),
as they grow; the default since 2026-12-03). Nishi-Shinjuku goes from
0.21-0.29 m RMSE to 0.04-0.06 m, and its 1.8-2.2 m maximum errors at the
open junction to 0.2-0.5 m: the hedges are what a planar LiDAR sees
there. Shibuya's route has only 20 m of fences and 13 trees near it, and
its rows move by a centimetre at most. The rest of this section is from
the runs without them (`--no-osm-scenery`):

Re-run on 2026-12-02 with the street as the UrbanNav drive measured it
([below](#the-simulated-receiver-on-the-drive); `--traced-only` turns it
all off): paths the ray tracer does not find, a receiver that tracks
down to 15 dB-Hz (`--tracking-threshold`), the attenuation of the
traced paths by what LOD2 leaves out, and carrier phase that comes and
goes on the move as it did on the drive
([below](#carrier-phase-on-the-move)). RTK now fixes about 1 % of the
time in both areas. The hybrid never trusts GNSS enough to switch to it
and runs the whole route on the LiDAR, so map aid and QZSS make no
difference to it; the factor graph keeps using the float and single
solutions. Every run reached the goal, and positions stayed at
0.03-0.04 m RMSE in Shibuya and 0.21-0.29 m in Nishi-Shinjuku (rows:
Shibuya 0.04 / 0.38 m three times, 0.03 / 0.12 m, 0.04 / 0.15 m;
Nishi-Shinjuku 0.23 / 2.04 m three times, 0.29 / 2.24 m, 0.21 / 1.78 m). One seed
per row; the spread over three is below.

Earlier on 2026-12-02, with the attenuation but carrier phase that
stayed locked whenever the signal was strong enough, RTK fixed 21 % of
the time in Shibuya and 9 % in Nishi-Shinjuku, and the rows were (RMSE /
max, RTK fixed): Shibuya 0.08 / 0.95 m 21 %, 0.16 / 1.68 m 18 %, 0.05 /
0.88 m 7 %, 0.03 / 0.14 m 17 %, 0.03 / 0.17 m 17 %; Nishi-Shinjuku 0.20
/ 2.05 m 9 %, 1.89 / 22.31 m 5 % (with a safety stop), 0.19 / 1.68 m 9
%, 0.06 / 0.37 m 10 %, 0.30 / 2.40 m 6 %. Losing RTK costs the map-aided
factor graph in Nishi-Shinjuku the most (0.06 to 0.29 m); the hybrid
without map aid there gains, because it no longer follows wrong fixes.
Traced on 2026-12-03 over three seeds in clear weather (0.25 / 0.29 m
RMSE median / worst): without GNSS the graph gets worse (0.30 / 0.31 m),
and so it does without the single-point solutions (0.50 / 0.55 m), so
the float and single solutions help. Raising the single-point floor
(`gnss_floor_single_m`, 3 m) gives no trend: 5 m 0.25 / 0.29, 8 m
0.22 / 0.33, 10 m 0.15 / 0.16, 12 m 0.22 / 0.55, 15 m 0.13 / 0.24 and
30 m 0.24 / 0.34 m. The 2-2.5 m maximum errors stay in every variant,
GNSS off included, so they come from the LiDAR side; the floor stays.
They all come from one place. On seed 0, 98 % of the factor graph's
squared error falls in 70 s (7 % of the run) on the open stretch from
(57, 89) to (75, 67) m, the spot where the hybrid got lost above; the
rest of the run is at 0.04 m RMSE (0.05 m without GNSS), better than the
0.06 m with RTK. The error there is across the track, up to 2.2 m: the
heading drifts from 0.005 to 0.04 rad over the 15 s before, while the
scans still match, and nothing in the map pulls the estimate back until
the street narrows again. The hybrid has the same excursion (73 % of
its squared error).

Earlier on 2026-12-01, with the unmodelled paths and the 15 dB-Hz
threshold but no attenuation, the rows were (RMSE / max, RTK fixed):
Shibuya 0.13 / 1.20 m 60 %, 0.12 / 1.39 m 35 %, 0.04 / 0.91 m 27 %,
0.03 / 0.10 m 54 %, 0.03 / 0.12 m 32 %; Nishi-Shinjuku 0.22 / 1.99 m
27 %, 0.14 / 1.17 m 8 %, 0.17 / 1.50 m 20 %, 0.14 / 1.19 m 28 %,
0.13 / 1.17 m 9 %. The first 2026-12-01 run (unmodelled paths, 28 dB-Hz)
had Nishi-Shinjuku's hybrid without map aid at 0.22 / 1.95 m and the
factor graph at 0.07 / 0.72 m.

Before that, re-run on 2026-11-29 (52 minutes) with the planar scans
scored against the facades only (below). Before that change, the same day's runs had
Nishi-Shinjuku at 1.26 / 10.31 m (hybrid), 0.58 / 4.07 m (factor graph)
and 2.51 / 18.64 m (no QZSS), and Shibuya's factor graph at 0.31 m. The
first re-run that day had also found two Nishi-Shinjuku failures, both
traced and fixed in `rne_slam`:

* **Hybrid, no QZSS** (was lost, 1,171 s of dead reckoning). The LiDAR
  match slid along a street, a relocalization landed 18 m off, and the
  robot made a safety stop; standing still in the canyon it got no GNSS,
  and the 6 m relocalization window never reached the map again.
  `HybridLocalizerConfig::lidar_lost_search_window_m` (25 m here) makes a
  search that keeps failing widen every tenth scan.
* **Factor graph, no map aid** (was stopped 40 m off). Fifteen RTK epochs
  fixed wrongly, all 35 m off the same way, re-anchored the graph.
  `FactorGraphConfig::gnss_reanchor_min_departure_ratio` (0.5 here, as for
  the hybrid) only lets a run re-anchor when the estimate itself has left
  the wheels. That guard first cost the map-aided factor graph accuracy
  (0.46 → 0.58 m): a trace showed it refusing a correct 1.0 m re-anchor
  (the estimate had left the wheels by only 0.28 m), after which the error
  built up to 4 m before the next one. Runs under 2 m now re-anchor
  without the check (`gnss_reanchor_departure_min_offset_m`); the 35 m
  wrong jump is still refused.

On the sidewalk route, without OpenStreetMap's scenery or the measured
street, and with a prior map of the buildings' surfaces (2026-12-28; not run again
with both):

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
| Shibuya | map-aided GNSS + QZSS | 3/3 | 906-913 s | 0.10 m (0.11) | 0.98 m (1.57) | 27 % | 0.1 s |
| Shibuya | no map aid | 3/3 | 921-928 s | 0.31 m (0.31) | 3.41 m (3.68) | 16 % | 3.6 s |
| Shibuya | no QZSS | 3/3 | 902-903 s | 0.06 m (0.06) | 0.69 m (0.77) | 8 % | 0.1 s |
| Shibuya | **factor graph** | 3/3 | 900-902 s | 0.05 m (0.05) | 0.37 m (0.42) | 29 % | 0.1 s |
| Shibuya | factor graph, no map aid | 3/3 | 902-903 s | 0.06 m (0.07) | 0.58 m (0.66) | 14 % | 0.1 s |
| Nishi-Shinjuku | map-aided GNSS + QZSS | 3/3 | 1414-1437 s | 0.12 m (0.23) | 1.88 m (3.45) | 47 % | 2.4 s |
| Nishi-Shinjuku | no map aid | 3/3 | 1419-1442 s | 0.10 m (0.27) | 1.44 m (3.44) | 30 % | 2.4 s |
| Nishi-Shinjuku | no QZSS | 3/3 | 1421-1428 s | 0.07 m (0.10) | 1.09 m (1.76) | 35 % | 0.1 s |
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

Transients of up to 3.7 m remain in the hybrid. The 3D LiDAR has none of
this: 0.01 m RMSE (0.06 m at worst) over the Nishi-Shinjuku route of the
render above.

### Look-alike places for a planar LiDAR (`--aliasing`)

`--aliasing` looks for the places a planar LiDAR can mistake for others,
from the prior map alone, before any run: every 5 m along the route,
`rne_slam::AliasingAnalyzer` predicts the scan, scores it at every pose
within 25 m (headings within 0.15 rad, as the gyro keeps them) and keeps
the best rival that is a separate peak (the scores on the way there dip;
a pose further along a featureless street is degeneracy, not a second
place). A *danger* zone is one where the rival fits at least 0.95 of the
truth's score. The figures of this section and the next are on the road route
(`--road-route`).

| Area | Likelihood field | Danger (≥ 0.95) | Caution (0.9–0.95) |
|------|------------------|-----------------|--------------------|
| Shibuya | filled (as before) | 10 % of the route | 15 % |
| Shibuya | facades only | 0 % | 0 % |
| Nishi-Shinjuku | filled (as before) | 36 % | 12 % |
| Nishi-Shinjuku | facades only | 0 % | 2 % |

![Look-alike survey of the Nishi-Shinjuku route against the filled map: red danger zones on the route (white), cyan the rival poses, most of them inside buildings](../../docs/media/plateau-shinjuku-aliasing.png)

The map shows where the look-alikes came from: most rivals (cyan) are
*inside* buildings. The prior map is a slice through the PLATEAU solids
at LiDAR height, so buildings are filled in, and a likelihood field built
from it scores a scan point inside a building as well as one on its
facade. A scan shifted into the buildings then fits perfectly, a third of
the Nishi-Shinjuku route over. A map made by a real robot's SLAM holds the
walls and leaves the inside unknown. `LikelihoodConfig::surface_only`
scores against obstacle cells next to observed free space only, and the
danger zones vanish. The localizers in this example now use it; it is
what brought the Nishi-Shinjuku numbers above down, and it resolves the
look-alike in the real-sky run below that no rule on the planar scan
could. The remaining caution spots are two 5 m stretches.

### The real sky (`--real-sky`)

`--real-sky` replaces the nominal constellations with the real sky of
2026-11-26 at noon in Tokyo: the IGS broadcast ephemerides of that day
(`assets/gnss/brdc_20261126_0204.rnx`, as in example 165), with the IGS
rapid precise orbits and clocks as the truth (GPS;
`Constellation::with_precise_truth`), so that the robot's receivers suffer
that hour's real broadcast error, and the broadcast Klobuchar coefficients
of that day. The real fleet is larger than the nominal slot layout, and
that changes the picture:

```
--survey --real-sky        Shibuya                       Shinjuku
GPS+Galileo        6.8 of 16.0 LOS, >= 8: 42 %    7.2 of 16.0 LOS, >= 8: 45 %
GPS+Galileo+QZSS   8.5 of 20.0 LOS, >= 8: 62 %    9.0 of 20.0 LOS, >= 8: 71 %
+BeiDou            13.8 of 39.0 LOS, >= 8: 81 %   15.1 of 39.0 LOS, >= 8: 92 %
(nominal: GPS+Galileo >= 8 at 7 % and 9 % of points)
```

| `--quick` (map-aided GNSS + QZSS) | nominal sky | real sky |
|---|---|---|
| Shibuya | RMSE 0.12 m, max 1.42 m; RTK fixed 50 % | RMSE 0.05 m, max 0.85 m; RTK fixed 96 % |
| Nishi-Shinjuku | RMSE 0.19 m, max 1.89 m; RTK fixed 32 % | RMSE 0.05 m, max 0.53 m; RTK fixed 77 % |
| Nishi-Shinjuku, factor graph | RMSE 0.28 m, max 2.23 m; RTK fixed 31 % | RMSE 0.08 m, max 1.33 m; RTK fixed 75 % |
| Shibuya, `--lidar3d` | | RMSE 0.01 m, max 0.06 m; RTK fixed 96 % |
| Nishi-Shinjuku, `--lidar3d` | | RMSE 0.01 m, max 0.26 m; RTK fixed 75 % |

In Shibuya the real sky gives RTK twice the fixed share. Among the
Nishi-Shinjuku towers the real sky first made the hybrid arbiter lose the
robot (goal not reached, RMSE 10 m). A trace of the run showed why: with
GNSS down to five satellites, the arbiter fell back to dead reckoning and
relocalized the planar LiDAR at the best match in its search window, which
along a street canyon is an arbitrary point down the street; it restarted
there and never recovered. `HybridLocalizer` now keeps the dead-reckoned
position along a degenerate direction when it relocalizes with
`lidar_anisotropic` (as tracking already did), and the robot reaches the
goal. It was still 4.6 m RMSE (before the facades-only scoring of
`--aliasing` above; the table is with it): further on, the planar scan fits a
self-similar spot about 10 m away with a perfect score, and the arbiter
tracks it for about 400 s. GNSS cannot correct it there: in that stretch
the receiver gives no solution or float solutions scattered 9-144 m
around the truth, and RTK fixes only now and then. Two rules were tried
and dropped: refusing ambiguous relocalizations (the robot stayed on dead
reckoning for 400 s and was lost) and re-anchoring on runs of float fixes
(they never agree). A third, keeping a shadow particle filter at the
other place an ambiguous relocalization could have chosen and switching
if it fits better, showed why nothing on the planar scan can help: at
the critical relocalization both places, 4 m apart, matched every one of
the next 20 scans with a perfect score. The planar slice of these LOD2
facades carries no information to tell them apart, as long as a scan
point inside a building scores like one on a facade. Scored against the
facades only, the look-alike is gone and the planar hybrid runs at 5 cm
RMSE under the real sky, as the 3D LiDAR (which sees the facades above
the street furniture) does at 1 cm.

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

The rain is heavy rain by the published measurements. In a rain chamber
at 20-90 mm/h, 905 nm automotive LiDARs kept from about 70 % to nearly
all of their points on a target, depending on the sensor (Jokela et al.
2021); Goodin et al. (2019), fitting a VLP-16's outdoor returns
(Filgueira et al. 2017), find the range a 64-beam LiDAR detects an
obstacle at shortened by only 6 m at 45 mm/h, so the model leaves the
reach alone. Two parts are less settled. Goodin et al. hold returns off
drops very unlikely for modern sensors, while Jokela et al. counted the
most noise points at 20 mm/h; the model's 2 % may be pessimistic. And
they put the range noise in rain at up to 2 % of the range, against the
model's 6 cm (0.3 % at 20 m). With that noise instead (3D LiDAR, aged
leafless map with trunks, both weather flags on auto, crowd + rain,
seeds 0-2) the hybrid's RMSE rose from 0.05 / 0.05 / 0.05 m to 0.08 /
0.08 / 0.08 m in the park and from 0.06 / 0.06 / 0.06 m to 0.09 / 0.09 /
0.09 m in Nishi-Shinjuku, the largest error from at most 0.5 m to at
most 0.7 m; every run reached the goal. Rain's noise, whichever figure
is right, costs centimetres, not the way.

`--seeds N` repeats each with N different noise realizations (receiver
noise, satellite errors, LiDAR noise, pedestrians); seed 0 is the run
above. `--first-seed K` starts from seed K instead of 0, to split a long
sweep over several processes. Summary over 3 seeds, re-run on 2026-12-04 with the
[measured street](#the-simulated-receiver-on-the-drive) (unmodelled
paths, 15 dB-Hz tracking threshold, unmodelled attenuation, carrier
phase outages on the move) and the hedges, fences and trees from
OpenStreetMap, as they grow:

| Area | Condition | Hybrid: goal | RMSE median / worst | Max | Factor graph: goal | RMSE median / worst | Max |
|------|-----------|--------------|---------------------|-----|--------------------|---------------------|-----|
| Shibuya | clear | 3/3 | 0.04 / 0.05 m | 0.5 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Shibuya | crowd | 3/3 | 0.05 / 0.05 m | 0.5 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Shibuya | crowd + rain | 3/3 | 0.05 / 0.05 m | 0.4 m | 3/3 | 0.04 / 0.04 m | 0.2 m |
| Shibuya | glass from 20 m | 3/3 | 0.04 / 0.06 m | 0.7 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Nishi-Shinjuku | clear | 3/3 | 0.06 / 0.06 m | 0.6 m | 3/3 | 0.04 / 0.04 m | 0.2 m |
| Nishi-Shinjuku | crowd | 3/3 | 0.06 / 0.06 m | 0.6 m | 3/3 | 0.04 / 0.04 m | 0.2 m |
| Nishi-Shinjuku | crowd + rain | 3/3 | 0.07 / 0.07 m | 0.8 m | 3/3 | 0.04 / 0.04 m | 0.2 m |
| Nishi-Shinjuku | glass from 20 m | 3/3 | 0.06 / 0.06 m | 0.5 m | 3/3 | 0.04 / 0.04 m | 0.2 m |

All 48 runs reach the goal, with no dead reckoning longer than 0.1 s.
With the hedges Nishi-Shinjuku is nearly as good as Shibuya in every
condition: the factor graph at 0.04 m RMSE and at most 0.2 m off, the
hybrid at 0.06-0.07 m and at most 0.8 m. The spread over seeds is gone
too (the worst run equals the median). Rain, crowds and glass no longer
show in the numbers, because the planar LiDAR now has something to
match at the open junction where they used to tip it over. Shibuya,
with almost nothing from OSM near its route, is unchanged within a
centimetre, apart from its crowd + rain hybrid worst run (0.11 to
0.05 m). RTK fixes about 1 % of the time in both areas.

Without the OSM scenery (`--no-osm-scenery`; run on 2026-12-02, the
hybrid crowd rows on 2026-12-03), the rows were (hybrid RMSE median /
worst, max; factor graph the same): Shibuya 0.04 / 0.05 m 0.5 m, 0.03 /
0.03 m 0.1 m; 0.05 / 0.05 m 0.7 m, 0.03 / 0.04 m 0.1 m; 0.05 / 0.11 m
1.4 m, 0.04 / 0.04 m 0.2 m; 0.04 / 0.05 m 0.6 m, 0.03 / 0.04 m 0.1 m;
Nishi-Shinjuku 0.23 / 0.25 m 2.0 m, 0.25 / 0.29 m 2.5 m; 0.17 / 0.26 m
2.1 m, 0.21 / 0.39 m 3.0 m; 0.13 / 0.29 m 2.5 m, 0.22 / 0.29 m 2.7 m;
0.19 / 0.23 m 2.0 m, 0.20 / 0.61 m 4.6 m. RTK fixed 2 % of the time in Shibuya and 1 % in
Nishi-Shinjuku (it was 16 % and 10 % before the phase outages, 48 % and 28 % before the
attenuation). All 48 runs reached the goal again. Shibuya did not mind;
the planar LiDAR carries it. In Nishi-Shinjuku the factor graph's RMSE
medians moved to 0.20-0.25 m (from 0.09-0.29 m). The hybrid's crowd rows
are from 2026-12-03, after the safety stop learned to let a placed robot
drive on (see the BeiDou section below). Before, it made one 22 m
excursion in a crowd run (0.26 / 2.07 m RMSE, 22.5 m max), as it did in
each receiver model so far, and crowd + rain was at 0.29 / 0.33 m, 3.4 m.

Earlier on 2026-12-02, with the attenuation but no phase outages, the
rows were (hybrid RMSE median / worst, max; factor graph the same):
Shibuya 0.08 / 0.10 m 1.5 m, 0.03 / 0.03 m 0.1 m; 0.11 / 0.16 m 1.7 m,
0.03 / 0.03 m 0.1 m; 0.06 / 0.08 m 1.0 m, 0.03 / 0.03 m 0.1 m; 0.04 /
0.04 m 0.4 m, 0.03 / 0.03 m 0.1 m; Nishi-Shinjuku 0.33 / 0.37 m 3.9 m,
0.27 / 0.29 m 2.2 m; 0.12 / 2.64 m 25.9 m, 0.15 / 0.24 m 1.7 m; 0.20 /
0.22 m 3.0 m, 0.09 / 0.10 m 0.9 m; 0.22 / 0.38 m 3.9 m, and the factor
graph missed the goal in one of the three glass runs (stopped 846 m
along the route after 1,916 s, 27 m RMSE, up to 36 m off). With the
phase outages that seed reaches the goal at 0.61 m RMSE; the failure was
never traced.

With the unmodelled paths and the 15 dB-Hz threshold but no attenuation
(2026-12-01), all 48 runs reached the goal; the factor graph was at
0.03-0.23 m RMSE median everywhere and the hybrid made a 25-31 m
excursion in one Nishi-Shinjuku crowd and one crowd + rain run. With the
unmodelled paths alone (28 dB-Hz), the hybrid had lost one Nishi-Shinjuku
crowd + rain run (stopped 752 m along the route, up to 105 m off).

As of 2026-11-29, before the unmodelled paths (with the facades-only
likelihood field of `--aliasing`; older values further below):

| Area | Condition | Hybrid: goal | RMSE median / worst | Max | Factor graph: goal | RMSE median / worst | Max |
|------|-----------|--------------|---------------------|-----|--------------------|---------------------|-----|
| Shibuya | clear | 3/3 | 0.18 / 0.33 m | 3.1 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Shibuya | crowd | 3/3 | 0.21 / 0.60 m | 6.2 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Shibuya | crowd + rain | 3/3 | 0.11 / 0.70 m | 4.1 m | 3/3 | 0.03 / 0.05 m | 1.6 m |
| Shibuya | glass from 20 m | 3/3 | 0.18 / 0.29 m | 2.9 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Nishi-Shinjuku | clear | 3/3 | 0.19 / 0.37 m | 3.8 m | 3/3 | 0.14 / 0.28 m | 2.2 m |
| Nishi-Shinjuku | crowd | 3/3 | 0.19 / 0.23 m | 3.3 m | 3/3 | 0.23 / 0.52 m | 4.7 m |
| Nishi-Shinjuku | crowd + rain | 3/3 | 2.21 / 3.25 m | 28.7 m | 3/3 | 0.13 / 0.32 m | 2.3 m |
| Nishi-Shinjuku | glass from 20 m | 3/3 | 0.26 / 0.38 m | 5.2 m | 3/3 | 0.34 / 0.36 m | 3.1 m |

All 48 runs reach the goal. Scoring the scans against the facades
only (instead of the filled-in slice) helps most where it was worst: the
factor graph runs at 3 cm in every Shibuya condition (it was 0.07-0.68 m)
and at 0.13-0.34 m in Nishi-Shinjuku (0.59-1.54 m), and the hybrid's
Nishi-Shinjuku crowd runs, one of which was lost (1.93 / 42.61 m), are
at 0.19 / 0.23 m.

One cell got worse: the hybrid in the Nishi-Shinjuku crowd + rain, at
2.21 / 3.25 m (was 1.81 / 13.37 m), with an excursion of 17-29 m in all
three runs. A trace found two causes. First, the robot made a safety stop
(a pedestrian in its way) about 1 m off, its relocalizations failed, and
after 50 of them the wide lost-robot search, meant for a robot that dead
reckoned far, found a wrong place 28 m away. Making that search only once
the EKF's 3σ has outgrown the normal window was tried and is not used: it
does not rescue the run (2.58 / 3.90 m with it, up to 111 s of dead
reckoning), and elsewhere it left robots dead reckoning longer (Shibuya
crowd worst 1.15 m, from 0.60 m, with 27 s of dead reckoning; one of the
three Shibuya glass runs with BeiDou missed the goal). The robot stopped
in an open place, around (67, 79) m, with almost no mapped wall within
the LiDAR's 40 m, so each scan has 1-8 returns, most of them off rain
drops, and nothing to relocalize on. It waits there for up to 100 s, and
then fifteen float fixes of the wet sky agree on a place 16 m off and
re-anchor it. Requiring the wheels to move over such a run
(`gnss_reanchor_min_travel_m`, 2 m) made it worse (3.61 / 7.80 m) and is
not used. With BeiDou (next section) the same runs are at 0.08 m: GNSS
has to hold the robot where a planar LiDAR has nothing to see.

Before this change (the table as it was, RMSE median / worst):

| Area | Condition | Hybrid | Factor graph |
|------|-----------|--------|--------------|
| Shibuya | clear / crowd / crowd + rain / glass | 0.18 / 0.44 / 0.83 / 0.24 m | 0.12 / 0.48 / 0.68 / 0.07 m |
| Nishi-Shinjuku | clear / crowd / crowd + rain / glass | 1.27 / 1.93 (one run lost, 42.61) / 1.81 / 1.19 m | 0.61 / 1.13 / 1.54 / 0.59 m |

That one lost run was traced: approaching a corner west of the station
(about (−20, −45) m) along a street that constrains the scan only across
it, both scan matches pulled the estimate back to the same spot with high
scores while the robot walked on beside a pedestrian, and the robot
drifted into a deep canyon and stopped there for 613 s. Two remedies were
tried then and dropped, each moving the failure to another run: dropping
returns from 0.5 m of mapped structure (`lidar_unmapped_distance_m`)
instead of 1 m, and `lidar_motion_check_scans`, which does not fuse
matches that stay put while the wheels move. The example leaves both
off. The glass canyon matters less than expected: more multipath, but the
NLOS exclusion and the robust kernels take most of it.

On the sidewalk route, without OpenStreetMap's scenery or the measured
street (2026-12-28):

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

At **rush hour** (below) the hybrid arrives in all three runs on the road
route in both areas: 0.11 m RMSE (0.21 m at worst, 2.1 m max) in Shibuya,
0.14 m (0.18 m, 1.1 m max) in Nishi-Shinjuku. It used to lose the robot in one
of three runs there, always at the same wide junction, where people and
vehicles hide all but a few of the mapped walls and poles. Three things fixed
it:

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
  wheels are 1 % off. It still stops there once per run, and is found again
  after 16 to 58 s of dead reckoning in all.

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
| Shibuya | clear | 3/3 | 0.07 / 0.13 m | 1.0 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Shibuya | crowd | 3/3 | 0.05 / 0.12 m | 1.5 m | 3/3 | 0.03 / 0.03 m | 0.2 m |
| Shibuya | crowd + rain | 3/3 | 0.10 / 0.13 m | 1.6 m | 3/3 | 0.03 / 0.04 m | 0.1 m |
| Shibuya | glass from 20 m | 3/3 | 0.07 / 0.07 m | 0.8 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Nishi-Shinjuku | clear | 3/3 | 0.08 / 0.11 m | 1.3 m | 3/3 | 0.04 / 0.04 m | 0.3 m |
| Nishi-Shinjuku | crowd | 3/3 | 0.07 / 0.08 m | 1.1 m | 3/3 | 0.04 / 0.04 m | 0.2 m |
| Nishi-Shinjuku | crowd + rain | 3/3 | 0.09 / 0.09 m | 1.0 m | 3/3 | 0.04 / 0.05 m | 0.2 m |
| Nishi-Shinjuku | glass from 20 m | 3/3 | 0.07 / 0.09 m | 1.4 m | 3/3 | 0.04 / 0.04 m | 0.2 m |

Re-run on 2026-12-04 with the OpenStreetMap scenery. All 48 runs reach
the goal, none dead reckoning longer than 0.1 s. The factor graph is at
0.03-0.04 m RMSE in both areas, as without BeiDou. The hybrid is at
0.05-0.10 m, slightly worse than without BeiDou (0.04-0.07 m) and with
larger maximum errors (1.0-1.6 m against 0.4-0.8 m): with more
satellites it switches to GNSS more often, and now that the planar LiDAR
has the hedges, the float and single solutions it switches to are the
less accurate source. RTK fixes 4.5 % of the time in Shibuya and 2.5 % in
Nishi-Shinjuku.

Without the OSM scenery, the rows were (hybrid RMSE median / worst, max;
factor graph the same): Shibuya 0.05 / 0.07 m 0.7 m, 0.03 / 0.03 m
0.2 m; 0.06 / 0.07 m 0.6 m, 0.03 / 0.03 m 0.1 m; 0.06 / 0.16 m 1.6 m,
0.04 / 0.04 m 0.2 m; 0.06 / 0.08 m 0.9 m, 0.03 / 0.03 m 0.1 m;
Nishi-Shinjuku 0.17 / 0.22 m 2.1 m, 0.14 / 0.34 m 2.5 m; 0.14 / 0.17 m
1.5 m, 0.23 / 0.30 m 2.6 m; 0.22 / 0.31 m 2.6 m, 0.11 / 0.34 m 2.7 m;
0.25 / 0.33 m 2.8 m, 0.13 / 0.22 m 1.8 m. They were run on 2026-12-02
with the measured street, carrier phase outages included (the hybrid
crowd rows on 2026-12-03). RTK fixed 5 % of the time in Shibuya and 3 % in Nishi-Shinjuku
(26 % and 21 % without the outages, 80 % and 54 % before the
attenuation). The factor graph reached the goal in all 24 runs, at
0.03-0.04 m RMSE median in Shibuya and 0.11-0.23 m in Nishi-Shinjuku.
The hybrid lost one Nishi-Shinjuku crowd run: after 686 s on the LiDAR
it dead-reckons for 1,172 s with three safety stops and stops 699 m
along the route, up to 61 m off (the other two at 0.12 and 0.14 m).
Traced on 2026-12-03, it fails at the open spot near (67, 79) m behind
the 2026-11-29 failures above, for the same two reasons. Pedestrians
leave the scan two to six mapped returns, and the 25 m lost search
matches them 22 m away. Later the robot is in a safety stop, and
fifteen float fixes from the standing receiver, all with the same NLOS
bias, re-anchor it 28 m off. Skipping relocalization on scans with
fewer than ten returns removes the first cause but leaves this run lost
through the second. It also strands every Nishi-Shinjuku hybrid run in
clear weather: there even an empty street leaves fewer than ten returns
at that spot, and the robot never relocalizes after its safety stop. It
was reverted.

What does work is the safety stop. At that spot the robot came off the
LiDAR placed to within 0.7-0.9 m (1-sigma) and stopped after 3 s
anyway, where the scan had nothing to match; standing there is what let
the float fixes pile up. It now drives on while the hybrid's position
uncertainty is under 1 m, for at most 30 s. The lost run then reaches
the goal at 0.17 m RMSE with 5.2 s of dead reckoning and no safety stop,
and the hybrid crowd rows without the OSM scenery (re-run on
2026-12-03) improved in both tables: here crowd + rain from 0.33 / 0.98 m and 9.4 m. Every other
hybrid row, and every factor graph row, is unchanged to the digit.

Earlier on 2026-12-02, with the attenuation but no phase outages, all 48
runs reached the goal; the hybrid was at 0.08-0.15 m RMSE median in
Shibuya and 0.21-0.35 m in Nishi-Shinjuku with one 26 m crowd + rain
excursion, and the factor graph at 0.03 m and 0.12-0.20 m.

With the unmodelled paths and the 15 dB-Hz threshold but no attenuation
(2026-12-01), every RMSE median was at most 0.26 m and no run worse than
0.45 m RMSE; with the unmodelled paths alone, one Nishi-Shinjuku
crowd + rain hybrid run made a 28 m excursion.

As of 2026-11-29, before the unmodelled paths:

| Area | Condition | Hybrid: goal | RMSE | Max | Factor graph: goal | RMSE | Max |
|------|-----------|--------------|------|-----|--------------------|------|-----|
| Shibuya | clear | 3/3 | 0.20 / 0.24 m | 2.7 m | 3/3 | 0.03 / 0.40 m | 2.9 m |
| Shibuya | crowd | 3/3 | 0.16 / 0.30 m | 4.2 m | 3/3 | 0.03 / 0.03 m | 0.2 m |
| Shibuya | crowd + rain | 3/3 | 0.10 / 0.18 m | 1.7 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Shibuya | glass from 20 m | 3/3 | 0.25 / 0.48 m | 3.8 m | 3/3 | 0.03 / 0.03 m | 0.1 m |
| Nishi-Shinjuku | clear | 3/3 | 0.07 / 0.08 m | 1.9 m | 3/3 | 0.14 / 0.25 m | 2.3 m |
| Nishi-Shinjuku | crowd | 3/3 | 0.10 / 0.12 m | 1.5 m | 3/3 | 0.09 / 0.09 m | 1.0 m |
| Nishi-Shinjuku | crowd + rain | 3/3 | 0.08 / 0.09 m | 1.0 m | 3/3 | 0.06 / 0.19 m | 1.8 m |
| Nishi-Shinjuku | glass from 20 m | 3/3 | 0.11 / 0.16 m | 1.8 m | 3/3 | 0.08 / 0.09 m | 0.9 m |

On 2026-11-29, with the facades-only field, both localizers reached
the goal in all 48 runs, and every Nishi-Shinjuku cell is now under
0.15 m RMSE median (the hybrid was 1.13-1.58 m, the factor graph
0.64-0.86 m, with one 26 m rain excursion). BeiDou also takes away the
hybrid's crowd + rain regression above (0.08 m instead of 2.21 m): with
more satellites GNSS holds the robot where the LiDAR gives up. RTK fixed
rises from 37–60 % to 68–89 % of the time in Shibuya and from 28–37 % to
49–59 % in Nishi-Shinjuku, and the time without any solution drops from
7–10 % to 2–3 % and from 35–37 % to 17–20 %.

On the sidewalk route, without OpenStreetMap's scenery or the measured
street (2026-12-28):

| Area | Condition | Hybrid: goal | RMSE median / worst | Max | Factor graph: goal | RMSE median / worst | Max |
|------|-----------|--------------|---------------------|-----|--------------------|---------------------|-----|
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
brackets, as re-run with the facades-only field; the factor graph's 3D
runs re-run with its 2 m re-anchor floor, with the same results; the
hybrid's 3D matches do not use the planar field and were not re-run):

| Area | Condition | Hybrid: goal | RMSE median | Factor graph: goal | RMSE median |
|------|-----------|--------------|-------------|--------------------|-------------|
| Shibuya | clear | 3/3 | 0.03 m (0.18) | 3/3 | 0.00 m (0.03) |
| Shibuya | crowd | 3/3 | 0.02 m (0.21) | 3/3 | 0.00 m (0.03) |
| Shibuya | crowd + rain | 3/3 | 0.03 m (0.11) | 3/3 | 0.00 m (0.03) |
| Shibuya | glass from 20 m | 3/3 | 0.03 m (0.18) | 3/3 | 0.00 m (0.03) |
| Nishi-Shinjuku | clear | 3/3 | 0.01 m (0.19) | 3/3 | 0.00 m (0.14) |
| Nishi-Shinjuku | crowd | 3/3 | 0.01 m (0.19) | 3/3 | 0.00 m (0.23) |
| Nishi-Shinjuku | crowd + rain | 3/3 | 0.01 m (2.21) | 3/3 | 0.00 m (0.13) |
| Nishi-Shinjuku | glass from 20 m | 3/3 | 0.01 m (0.26) | 3/3 | 0.00 m (0.34) |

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
the planar slice the factor graph loses the robot there (RMSE 114 m in a
trial run before the vehicles were added), and the hybrid still has to
stop and find itself on the road route in Nishi-Shinjuku; with `--lidar3d` both
localizers keep it. On the road route (`--road-route`; measured before the traffic
followed signals):

| Area | Localizer | `--avoid` | Goal | Time | RMSE median | Waiting for obstacles | Someone within 0.5 m |
|------|-----------|-----------|------|------|-------------|-----------------------|----------------------|
| Shibuya | hybrid | – | 3/3 | 769-770 s | 0.01 m | 1-2 s | 0.0-1.2 s |
| Shibuya | hybrid | ✓ | 3/3 | 803-812 s | 0.01 m | 0 s | 4.7-9.5 s |
| Shibuya | factor graph | – | 3/3 | 769-771 s | 0.00 m | 1-2 s | 0.0-1.2 s |
| Shibuya | factor graph | ✓ | 3/3 | 839-912 s | 0.00 m | 0 s | 7.4-18.4 s |
| Nishi-Shinjuku | hybrid | – | 3/3 | 1033-1035 s | 0.01 m | 85-86 s | 14.5-88.3 s |
| Nishi-Shinjuku | hybrid | ✓ | 3/3 | 1048-1116 s | 0.01 m | 0 s | 8.2-14.9 s |
| Nishi-Shinjuku | factor graph | – | 3/3 | 1034-1036 s | 0.00 m | 86-88 s | 9.4-85.9 s |
| Nishi-Shinjuku | factor graph | ✓ | 3/3 | 1048-1116 s | 0.00 m | 0 s | 7.7-12.0 s |

**On the sidewalk** (the default route), 3 seeds each:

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
takes the nearest heading with a free metre and walks that metre before it follows the
route again: standing straight in front of a pole had been its best choice for good, and
a route follower that turns a robot back to its route had kept it before wider things.
Of what is already closer than its margin, it only may not come closer. (The table is from
before the last two; since, one hybrid run each took 1243 s in Shibuya, 1346 s before,
and 1636 s in
Nishi-Shinjuku, 1743 s before, with someone within 0.5 m for 6.7 and 2.9 s, 10.8 and
16.7 s before.) It never waits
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

A second measurement, made independently (clocks from the GPS satellites above
30° and at 42 dB-Hz or more, a constant bias per system), agrees: medians of
20.1 m for reflected, 2.1 m for diffracted and 23.8 m for blocked but tracked
signals, a correlation of 0.56.

The largest gap is the last row: 8 % of the tracked signals came by paths the
model does not find (beyond its 90 m reach, off details LOD2 does not have,
or scattered), a median 24 m late, and the ray-traced receiver alone does not
track them at all. Tracing out to 300 m finds a third of them but makes the
reflections longer still. Left at that, the simulation would hand the
positioning fewer bad pseudoranges than the street does; the next section
adds them.

### Signals the model does not find

`rne_gnss::UnmodelledPathConfig::urbannav_shinjuku()` gives a satellite
the trace found no path for one anyway, as often, as late and as weak as
the drive above measured: with probability 9 % at 5-15° elevation, 19 %
at 15-30° and about 52 % above 30°; a fifth of them within 3 m of on time
(13 dB below a direct signal), the rest log-normally late (median 34 m,
σ of the logarithm 1.09, 18 dB below). The draw holds per satellite and
per 10 m cell of the antenna's position, so a stopped robot keeps its
sky; the cell size is a choice, not a measurement. The receiver sees
these as NLOS signals with no geometry behind them, so a map-aided
receiver cannot exclude them by ray tracing. The library default is off;
this example turns it on, and `--traced-only` runs it without.

The library's receiver drops signals under 28 dB-Hz (a geodetic
receiver), and the u-blox in the drive tracked down to 10 (1 % of its
signals under 16), so with that threshold most of these late, weak
signals never reach the positioning (tracked NLOS signals rose only from
2.9 to 3.7 a second in Nishi-Shinjuku). This example therefore tracks
down to 15 dB-Hz (`--tracking-threshold`), which brings them to 6.0 a
second. The RTK engine (gnss++) has no C/N0 mask; it weights each double
difference by C/N0, as a receiver's would.

### The simulated receiver on the drive

Tracking down to 15 dB-Hz overshot. `--urbannav` also runs the example's
receiver model (the same propagation and tracking choice as
`GnssReceiver`, on each system's L1 signal) on every satellite-epoch of
the drive above the 10° mask, at the drive's true antenna positions, and
compares it with what the u-blox did there:

| Simulated sky | Share | Tracked: real / sim, as first built | C/N0 p10 / median / p90, real / sim |
|------|------|------|------|
| line of sight | 61.4 % | 93.2 % / 100.0 % | 32 / 44 / 48 vs 41 / 46 / 48 dB-Hz |
| not in line of sight | 38.6 % | 41.0 % / 51.7 % | 20 / 29 / 37 vs 18 / 29 / 40 dB-Hz |
| … by a traced reflection or diffraction | 15.1 % | 61.8 % / 92.0 % | |
| … no traced path | 23.6 % | 27.7 % / 26.0 % | |

The satellites without a traced path matched (the unmodelled paths above
were measured on them). The receiver model was too good everywhere else:
it tracked every satellite in line of sight, 9 dB too strong at the low
end, and nine in ten of those reached by a traced reflection or
diffraction, where the u-blox tracked six. The street has more in the
way than LOD2: elevated roads, footbridges, trucks, trees, signs, and
facades that are not flat mirrors.

`rne_gnss::UnmodelledLossConfig::urbannav_shinjuku()` adds that
attenuation to the traced paths, drawn per satellite and 10 m cell like
the unmodelled paths, fitted so that the simulated C/N0 distribution
(above 15-46 dB-Hz) matches the measured one in each elevation band:

* in line of sight, the satellite is lost (40 dB) with probability 26 %
  at 10-20°, 40 % at 20-30°, 4-8 % at 30-60° and 2 % above, and a third of
  the rest are 10 ± 6 dB weaker;
* by a traced reflection or diffraction, it is lost half the time at
  10-20°, a sixth to a quarter at 20-60° and 4 % above, and the rest are
  1 ± 3 dB weaker.

With it (and the 15 dB-Hz threshold):

| Simulated sky | Tracked: real / sim | C/N0 p10 / median / p90, real / sim |
|------|------|------|
| line of sight | 93.2 % / 92.6 % | 32 / 44 / 48 vs 33 / 45 / 48 dB-Hz |
| not in line of sight | 41.0 % / 41.5 % | 20 / 29 / 37 vs 19 / 29 / 39 dB-Hz |
| … by a traced reflection or diffraction | 61.8 % / 65.6 % | 22 / 31 / 38 vs 18 / 31 / 40 dB-Hz |
| per second | 19.4 / 19.3 tracked, 4.2 / 4.3 not in line of sight | |

This is fitted on the same drive, so the match is no proof. Fitted on the
first half of the drive alone and run on the second (other streets), the
model tracks 93.8 % of the satellites in line of sight (the u-blox 91.9 %;
without the model 100 %) and 57.7 % of those reached by a traced path
(59.2 %; without it 90.9 %), but 67.6 % of the line-of-sight signals at
40 dB-Hz or more against 62.3 %. The band-by-band probabilities move by up
to a factor of two between the halves, so read them as about, not as
measured to the percent. And all of it comes from one district, one car
and one day; a robot on the sidewalk, closer to the facades and under the
awnings, may well see a different street.

What it does to navigation is in the tables above (re-run on
2026-12-02): RTK fixes a third as often as with the earlier receiver
model, and Nishi-Shinjuku leans on the LiDAR even with BeiDou.

### RTK on the drive (`--urbannav-rtk`)

Is that too harsh? `--urbannav-rtk` replays the example's GNSS pipeline
(receiver model, base station, libgnss++ RTK through `rne_adapter_gnsspp`
with the example's settings: the `low-cost` preset, 10° mask, real time)
along the drive's reference trajectory, under that morning's broadcast
sky, with the base where the dataset's Trimble was (9.6 km away). With
`--real` the same RTK code runs on the drive's own RINEX instead, so the
two differ only in where the observations come from:

```bash
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --urbannav-rtk target/urbannav/Shinjuku [--real] [--rate 1] [--l1] [--beidou] \
  [--traced-only --tracking-threshold 28]
```

The base logged once a second, so the fair comparison is at 1 Hz (rover
epochs 2 ms after the base's, moved to the same instant along their
Doppler). The real receivers' second Galileo and BeiDou frequencies (E5b,
B2I) are not simulated, so on the real data those two systems are L1 only;
`--l1` makes every system L1 only on both sides.

| RTK fixed, share of 2,095 s at 1 Hz | Real | Simulated, measured street | Simulated, as first built |
|------|------|------|------|
| GPS + Galileo + QZSS | 5.9 % | 37.5 % | – |
| + BeiDou | 21.4 % | 58.4 % | – |
| L1 only, GPS + Galileo + QZSS | 2.9 % | 6.7 % | – |
| L1 only, + BeiDou | 5.0 % | 26.6 % | – |

(The real phases the u-blox flags with an unresolved half-cycle ambiguity,
RINEX loss-of-lock bit 1, 15 % of its GPS L1 phases, are left out; with
them the real shares were 5.7, 17.4, 1.5 and 7.9 %.)

(At 5 Hz the simulation fixes 50.1 %, 67.5 % with BeiDou, 72.5 % and
76.7 % as first built. The real data at 5 Hz, each base epoch held up to
1 s and moved along its Doppler (`--base-hold 1`), fixes 14.1 % and 35.0 %,
11 % and 1.6 % of them more than 2 m off.)

Not too harsh: still too kind, by a factor of three to six in fixed share,
although the receiver model now tracks as many satellites as the u-blox,
as strongly. It is not the buildings alone: binned by how many satellites
the model has in line of sight, the real drive fixes 0 % of the time with
6-8 of them, 2 % with 9-11, 11 % with 12-14 and 22 % with 15 or more; the
simulation 8 %, 35 %, 51 % and 73 %. Nor is it cycle slips: the u-blox's
GPS L1 carrier breaks (lost lock, a missing epoch or a jump in the
geometry-free combination) about 30 times per 1,000 satellite-epochs at
5 Hz, 32 at 40-45 dB-Hz and 23 at 45-50; the simulated receiver about 47,
37 and 16. The base is clean (0.4 per 1,000). Nor is it the carrier phase's
noise. The drive stops 18 times for 10 to 64 s (about ten minutes in
all); there the run also measures each satellite's L1 rover-minus-base
single difference less the true geometry, differenced epoch to epoch,
less the epoch's median (the clocks), summed back along each unbroken arc
and detrended within the stop. Robust sigma (5-95 % width):

| Within stops, L1 | Real phase | Simulated phase | Real code | Simulated code |
|------|------|------|------|------|
| all | 2.6 mm (12 mm) | 1.7 mm (9 mm) | 0.32 m (1.6 m) | 0.98 m (5.0 m) |
| 25-35 dB-Hz | 5.3 mm (34 mm) | 2.7 mm (10 mm) | 0.61 m (4.3 m) | 1.57 m (5.0 m) |
| 35-40 dB-Hz | 4.3 mm (25 mm) | 2.3 mm (9 mm) | 0.44 m (2.9 m) | 1.21 m (5.8 m) |
| 40-45 dB-Hz | 2.6 mm (11 mm) | 1.9 mm (17 mm) | 0.33 m (1.4 m) | 1.09 m (8.6 m) |
| 45+ dB-Hz | 1.9 mm (7 mm) | 1.3 mm (7 mm) | 0.25 m (1.0 m) | 0.84 m (4.7 m) |

The real phase is up to twice as noisy at low C/N0, but millimetres
either way, far below what keeps ambiguities from fixing; and the
simulated code is three times noisier than the u-blox's (which likely
smooths its pseudoranges with the carrier), which makes the simulation
harder, not easier. So what the simulation lacks is slower: errors that
stay put through a stop and the detrending takes away, or that come
only with motion. The candidates are the atmosphere over the 9.6 km
baseline (the simulation's ionosphere is the smooth broadcast model at
both ends), carrier phase biases of reflected signals while the car
moves, and the antenna on its roof. None is measured yet.

### Carrier phase on the move

What the simulation did lack shows in how many satellites have a usable
phase. Standing still, the u-blox had an L1 phase on 11.0 of the 14.1
satellites it tracked (the simulated receiver 10.7 of 13.1); driving, on
6.3 of 13.7 (the simulated one 10.5 of 13.0). Counted from its RINEX at
5 Hz (GPS, Galileo and QZSS L1; a phase flagged with an unresolved
half-cycle counts as lost):

| Phase usable | 25-30 dB-Hz | 30-35 | 35-40 | 40-45 | 45-50 | 50+ |
|------|------|------|------|------|------|------|
| standing still | 4 % | 59 % | 93 % | 98 % | 100 % | 100 % |
| driving (> 2 m/s) | 0 % | 5 % | 30 % | 57 % | 81 % | 70 % |

On the move the carrier loop drops even strong signals: above 40 dB-Hz
the phase lasted 3.7 s on average (median 1.2 s) between outages of
1.1 s (median 0.4 s), each starting a new ambiguity. The simulated
receiver kept every signal above 31 dB-Hz locked.

`rne_gnss::PhaseOutageConfig::urbannav_ublox()` (in `SignalConfig`, off by
default; this example turns it on) alternates each signal's phase between
usable and lost spells. Their lengths are a mixture fitted to the drive's
(usable: 60 % with a 0.8 s mean, 40 % with 8 s; lost: 65 % with 0.4 s,
35 % with 2 s), and the usable spells are scaled so that the share of the
time the phase is lost follows those tables by C/N0, from the standing to
the driving one as the antenna's speed goes from 0 to 2 m/s. The same
drive at 5 Hz (the real data with each 1 Hz base epoch held up to 1 s,
`--base-hold 1`; the real base corrected for its header's 0.72 m error):

| RTK fixed, 5 Hz | Real | Simulated, phase spells | Simulated, one outage length | Simulated, no outages |
|------|------|------|------|------|
| GPS + Galileo + QZSS | 17.0 % | 15.1 % | 10.1 % | 50.1 % |
| + BeiDou | 36.7 % | 31.0 % | 22.4 % | 67.5 % |
| fixed more than 2 m off | 7.3 %, 1.8 % | 7.7 %, 3.3 % | 6.4 %, 3.5 % | 3.4 %, 0.6 % |

From three to four times too kind to within a sixth, a little on the
harsh side. With a single outage length (exponential spells, 1.1 s) the
phase broke too evenly: no arc survived 10 s of driving, where the real
one has a long tail of unbroken spells. At 1 Hz the simulation fixes
3.6 % and 11.8 % against the real 9.0 % and 21.1 %, but that comparison
flatters the real data: taking every fifth epoch of the 5 Hz RINEX drops
the loss-of-lock flags of the four epochs in between, so outages that
end before the next whole second go unseen. The tables and mixtures are
measured, not tuned to the fix rate; they come from one receiver on one
car, on one day.

How far off are the solutions that are not fixed? The fixed share is
only part of what the navigation sees: on the drive four in five
solutions are float or single, and those are what a robot gets in the
fog stretches where its LiDAR slips. The same 5 Hz runs, every
solution's horizontal error against the reference (on the real data the
antenna against the Applanix reference point, which also holds a small
lever arm), and that error over the horizontal sigma the solution
reported:

| 5 Hz, GPS + Galileo + QZSS (+ BeiDou) | Real | Simulated |
|------|------|------|
| float: error median / p90 | 2.5 / 17.6 m (2.9 / 17.3 m) | 2.6 / 30.9 m (2.2 / 31.8 m) |
| float: error / sigma, median | 18 (20) | 18 (15) |
| single: error median / p90 | 12.7 / 34.9 m (12.3 / 32.1 m) | 6.3 / 36.3 m (8.4 / 54.5 m) |
| single: error / sigma, median | 1.2 (1.1) | 0.6 (0.8) |
| fixed: error / sigma, over 3 | 20 % (12 %) | 17 % (14 %) |

The float solutions match where it counts for the localizer: as often
metres off as on the real drive (median 2.5 against 2.6 m) and just as
overconfident. On both, a float's reported sigma is a twentieth of its
error, so a filter that took it at its word would be dragged metres off;
the example's gates were tuned against the simulated ones, and the
real ones behave the same. The simulated floats have a heavier tail
(p90 31 against 18 m). The single solutions are too good by half in the
middle (median 6-8 against 12-13 m) with the tail about right, and their
reported sigma is honest on both. A fixed solution more than three of
its sigmas off, a wrong fix, is about as common on both (12-20 %). The
localizer hands over to GNSS only on fixed solutions, or on floats
while dead reckoning, never on singles, so the too-kind singles touch
it little. This is one drive, one receiver, and the errors of
consecutive solutions are far from independent.

The baseline, tried in simulation (`--base-km D --base-height 30`, the
base moved along the line to the real one and set 30 m above the ground
plane; the real base's ellipsoidal height, 59.7 m, puts it below the
city's ground plane at 9.6 km): RTK fixes 29.8 % of the time with the
base 1.5 km away, 41.5 % at 9.6 km and none at 30 km. The simulated
atmosphere does part two receivers 30 km apart, but nothing between 1.5
and 9.6 km is lost, so this cannot say whether the real 9.6 km is what
the simulation misses; that would take real data with a short baseline.
Leaving out Galileo or QZSS on the real data lowers its fixed share
(to 3.0 and 1.3 %), so neither system's phases are at odds with the
others.

An earlier comparison ran libgnss++'s own `gnss_solve` on the RINEX (40.4 %
fixed at 5 Hz, 51.1 % with BeiDou) and found it gave no solution a third of
the time. That was `gnss_solve`'s own output guards (jumps from the last
output, drift from the last fix), which the example's RTK does not have;
through the example's code the real data always has a solution.

### The 3D LiDAR against the drive's scans (`--urbannav-lidar`)

The GNSS above has been held up against the real street. The LiDAR had
not. The same drive carried a Velodyne VLP-32C on the car's roof, logged
as raw packets (`lidar.bag`, 3.8 GB; the dataset publishes neither the
sensor's calibration nor its mounting). `urbannav_lidar.py` decodes them
with the `rosbags` package (no ROS needed) into beams, once a second, with
Velodyne's default VLP-32C angles. `--urbannav-lidar` places each scan at
the reference pose, with its roll and pitch and each firing column at its
own time, and casts every beam through the same PLATEAU model from the
same pose:

```bash
pip install rosbags
python3 examples/152_plateau_gnss_navigation/urbannav_lidar.py \
  Tokyo_Data/Shinjuku/lidar.bag target/urbannav/shinjuku_scans.bin
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --urbannav-lidar target/urbannav/shinjuku_scans.bin
```

![Top views around the UrbanNav car, heading up, 60 m across, coloured by height: on the left the real VLP-32C scan with street trees, cars and clutter, on the right the simulated scan along the same beams with crisp walls; the real scan lies on the map at about 0.2-0.4, the simulated one at about 0.6](../../docs/media/urbannav-lidar-sim2real.gif)

The animation shows 150 s of the drive, every second scan. On the left
is the real scan, on the right the simulated one along the same beams
(the point-cloud world below, with traffic). Each panel gives the share
of the scan that lies on the localizer's map. It is made with:

```bash
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --urbannav-lidar target/urbannav/shinjuku_scans.bin \
  --mounting 9.34,-0.06,0.56,-0.89,0.461,-14.67,0.06,32 \
  --pointcloud-map --leafless-map --trunks --sim-vehicles 13 \
  --export-scans target/urbannav/export.bin --export-range 1660,150
python3 examples/152_plateau_gnss_navigation/urbannav_lidar_frames.py \
  target/urbannav/export.bin docs/media/urbannav-lidar-sim2real.gif --every 2 --fps 4
```

The mounting and the scans' clock offset are fitted to the scans
themselves: the yaw, offset and clock under which most beams that look
2° or more up return where the model has a facade (4° yaw, 1.3 m ahead
of and 0.7 m left of the reference point, 0.2 m below it, clock +0.38 s).
The fit is shallow. Only 6.4 % of those beams come back within 0.5 m of
the model, against 1.2 % with the azimuths mirrored, so the mounting is
known to a few tenths of a metre and a degree or two, not better. Laid
over the PLATEAU walls in the map frame, 30 s of real returns do line
up with the facades they face, so the scans are where they should be.
Over the 2,055 scans on the reference trajectory (60 m reach; the car's
own roof, under 2.5 m, left out):

| Real return, where the model's beam hits | a building, beam 2°+ up | a building, lower beam | the terrain |
|------|------|------|------|
| within 0.3 m of it | 5.7 % | 3.0 % | 1.0 % |
| nearer | 54.0 % | 60.4 % | 51.5 % |
| beyond | 22.8 % | 16.6 % | 18.0 % |
| no return | 17.5 % | 20.0 % | 29.4 % |

Of the real returns, 47 % of those looking up and 27 % of the rest come
from where the model has nothing at all within 60 m. They are the
elevated expressway and the decks of the west exit plaza (the beams that
look up hit something 3-6 m overhead), street trees, signs, and the
buses and cars queued around the car. The model's facades are often
beyond what the beam hits, and a fifth of them return nothing: glass,
and buildings a tree or a truck hides. The terrain, interpolated from
the buildings' bases, is rarely within 0.3 m of the road. The sensor's
height is uncertain by about as much, so that column says less than the
other two.

Then each scan's real returns, and the model's returns along the same
beams (with the model's 2 cm noise), are matched against the point-cloud
map as the robot's localizer matches its scans (reduced to 0.6 m voxels,
correspondences within 1 m), from a start 1 m and 2° off the true pose:

| Scans matched to the PLATEAU map | Real | Simulated, same beams |
|------|------|------|
| fit: on a mapped surface within 0.2 m, p10 / median / p90 | 0.04 / 0.10 / 0.16 | 0.69 / 0.97 / 1.00 |
| within 1 m of one, median | 0.38 | 0.99 |
| usable by the example's checks (fit 0.6 or more) | 0.0 % | 99.5 % |
| error after matching, median / p90 | 0.90 / 2.39 m | 0.00 / 0.01 m |

This is the largest gap the simulation has yet shown. A street of bare
LOD2 buildings promises a scan that lies on the map and a match that
lands on the true pose to a centimetre. The real street gives a scan of
which a tenth lies on the map, and a match that barely moves from where
it started. Every one of the real scans would be refused. That was the bare
building model. The example's own 3D LiDAR world is fuller, so
`--pointcloud-map` (with `--leafless-map --trunks`, as the example's
runs have it) runs the comparison in it. The LiDAR then also sees
Tokyo's airborne point cloud of 2023 in 0.3 m voxels, and 12,304 trunks
under its crowns, with the map built from the point cloud's other
returns and PLATEAU, as in the example. It needs 16 of the point
cloud's sheets along the drive (`fetch_open_geodata.py tokyopc`, 3.9 GB),
and the mounting is the one fitted above (`--mounting
4.12,1.25,0.69,-0.19,0.375`):

| Same scans, the example's point-cloud world | Bare buildings | Point-cloud world |
|------|------|------|
| real returns where the model has nothing, beams 2°+ up / lower | 46.8 / 26.7 % | 18.4 / 11.0 % |
| real returns within 0.3 m of the model's, up / lower | 3.7 / 2.0 % | 3.8 / 2.6 % |
| real returns beyond the model's surface, up / lower | 14.7 / 16.8 % | 36.1 / 32.9 % |
| real scans: fit median (within 1 m) | 0.10 (0.38) | 0.13 (0.44) |
| simulated scans: fit median (within 1 m) | 0.97 (0.99) | 0.60 (0.81) |
| usable, real / simulated | 0.0 / 99.5 % | 0.0 / 99.9 % |
| error after matching, median, real / simulated | 0.90 / 0.00 m | 0.81 / 0.01 m |

The point cloud has most of what the bare buildings lacked: the
overpasses, the decks and the trees take the returns from nowhere down
by more than half. What it adds is often not where the 2018 street
was. A third of the real beams now go past something the model has in
their way (why is looked into under "The road's height and the walls" below).
The simulated scans got harder too (fit 0.60 against 0.97). But
the real ones barely moved (0.13), and still not one passes the
example's checks, with or without the leafless judging. The matched
pose is a median 0.8 m from the reference. That mixes the mounting's
uncertainty, a few tenths of a metre, with the match's failure to pull
in, so it is the fit, not this error, that shows the gap.

Neither world is the robot's view, though. A car
in traffic, with its LiDAR on the roof, sees more vehicles and more of
the overpasses than a robot on the sidewalk would. And it is one drive,
on one day, with a mounting fitted to it. What it does say is that the
example's clean-air LiDAR results rest on a far tidier world than
Nishi-Shinjuku's, point cloud and all. What it does not yet say is why
the real scans fit so little: the 2018 street against a 2023 survey,
traffic at the density these scans show (the run's own movers are not
in this comparison), or a mounting off by more than its fit suggests.
Two more runs tell them apart. The matches now also report their
signed offsets from the truth.

* Matched from the true pose instead (in the point-cloud world), the
  real scans fit no better (median 0.13) and settle without a bias:
  0.02 m forward, 0.06 m left, −0.05° (interquartile spreads 0.34 m,
  0.45 m, 0.8°). A mounting off by more than its fit suggests would
  pull every match the same way, and so it is not the mounting.
* `--self-map` matches the scans where the drive comes back within 5 m
  of itself (310 of them, two minutes or more apart) against a map made
  of the drive's own scans from the other half of the drive: the street
  of that morning, placed with the same mounting. From the true pose
  they fit at a median 0.41 (within 1 m 0.77), three times what the
  PLATEAU and 2023 point-cloud map gives, and 27 % pass the example's
  checks against none. They settle 0.27 m from the truth (p90 0.45 m),
  again with no bias.

So most of the gap is the map: the model and the years between the
survey and the drive. The rest, a scan that fits its own street's map
only at 0.41, is traffic that moved between the visits and the 0.2 m
bar. A third finding is about the matcher. From a start 1 m and 2° off,
the real scans do not pull in, not even onto their own street's map.
Of the 2°, 1.94° is still there after matching, and the position stays
0.9 m off. The simulated scans come back to 0.01 m. (Along a street,
where the scan pins the position least, the match keeps the start by
design (`remap_weak_ratio`), but that does not hold the yaw.) Real
clutter gives the nearest-neighbour correspondences places to agree
with a wrong pose, and clean simulated scans do not. The simulation
therefore overstates how far off the localizer may start and still
recover. The robot tracks from an odometry seed centimetres off, not a
metre, so this bears on recovery more than on tracking.

Two more checks followed: traffic in the simulated scans, and the
sensor's own tilt.

* **Traffic at the real density.** `--count-vehicles` counts, per
  scan, the vehicle-sized objects on the road (returns 0.3-3.5 m above
  it, within 30 m) that come 1 m or more nearer than the static world
  (PLATEAU, the point cloud, the trunks). The real scans have a mean of
  3.7 of them moving and 3.6 standing. `--sim-vehicles PER_100M` puts
  buses, trucks and cars at random into five lanes along the drive
  (its own lane ahead and behind, two on either side) for the simulated
  beams. The same count gives 2.4 at 8 per 100 m and 3.5 / 3.6 at 13,
  so 13 matches. At that density the simulated scans barely change:
  fit median 0.60 to 0.57, and they still come back from 1 m and 2° off
  to 0.01 m. Traffic is not what separates them from the real ones.
* **The sensor's tilt.** The drive's VLP-32C is mounted pitched about
  15° nose down, which the dataset does not say and the fit above did
  not search. In the decoded scans, the lower beams in front return at
  3.9-7 m in every scan and those behind reach 50-120 m. (The packets'
  product byte, 0x28, confirms the sensor is a VLP-32C, so the angle
  table is right.) A plane fitted to the road under every fifth scan
  gives pitch −14.67°, roll 0.06° and 1.93 m above the road, in 411
  scans with an interquartile spread of 0.4°. The mounting now carries
  that tilt (`ground_tilt`). The yaw, offset and clock are refitted with
  it (8.6° yaw, clock +0.58 s; 7.7 % of the facade beams agree, against
  6.4 % before). The model also had the sensor 2.70 m above its
  terrain, so the height is set from the road (`match_height`, 0.77 m
  lower).

| Point-cloud world, 13 vehicles per 100 m in the simulation | Mounting without tilt | With tilt and road height |
|------|------|------|
| real returns within 0.3 m of the model's, up / lower | 3.8 / 2.6 % | 3.7 / 4.8 % |
| real returns beyond the model's surface, up / lower | 36.1 / 32.9 % | 54.1 / 49.1 % |
| real scans from 1 m and 2° off: fit median, error median / p90 | 0.13, 0.81 / 1.40 m | 0.17, 0.70 / 1.20 m |
| real scans from the true pose: fit median, error median | 0.13, 0.36 m | 0.18, 0.44 m |
| real scans from the true pose: offset forward, left, yaw | +0.02 m, +0.06 m, −0.05° | −0.09 m, +0.25 m, +0.71° |
| simulated scans (with vehicles): fit median, error median | 0.57, 0.01 m | 0.56, 0.02 m |

The tilt was a real error and fixing it helps, but only a little: the
real fit goes from 0.13 to 0.18, and the gap to the simulated 0.56 stays.
Two things here are worse, not better. From the true pose the real
scans now settle with a bias, 0.25 m left and 0.7°. And half of the
real returns now lie beyond the model's surface. The bias says the
refitted yaw and lateral offset are still a few tenths off, since the
facade fit stays shallow at 7.7 %. The returns beyond the surface were
first put down to the voxels and the 2023 survey's parked cars; that was
wrong about the cars, and the terrain itself was off by metres ("The
road's height and the walls" below). Even on the terrain,
only 5 % of the real returns land within 0.3 m of the model's, with as
many nearer as beyond. At 15° down, the beams meet the road at 1-16°,
where a tenth of a metre in height is metres in range. So the 0.3 m
test on the terrain mostly measures the road's height, not its place.
What stands after these checks: neither traffic nor the tilt explains
why the real scans fit the map so little and do not pull in, and the
example's traffic model is left as it is.

That leaves the mounting's yaw and lateral offset, which the facades fix
only loosely. `--self-map` now also reads them off the revisits, with no
map involved. Two visits the same way share a mounting error and cannot
see it. Two opposite ways would see it twice over. A clock off by `dt`
shows up between visits the same way as `dt` times their difference in
speed. All 262 usable revisits of this drive run the same way. So the
self-consistency check fixes only the clock: forward offset
+0.11 m + 0.032 s × (v′ − v), so the clock looked right to 0.03 s (it is
0.08 s off and drifting: see "The clock" below). The yaw
and lateral offset can then only come from the map. With them moved by
the bias the PLATEAU matches showed from the true pose (yaw 8.63° to
9.34°, left 0.31 to 0.56 m, clock +0.543 s, so `--mounting
9.34,-0.06,0.56,-0.89,0.543,-14.67,0.06`):

| Real scans, point-cloud world | Mounting refitted with tilt | Bias moved into the mounting |
|------|------|------|
| from the true pose: offset forward, left, yaw | −0.09 m, +0.25 m, +0.71° | −0.04 m, +0.03 m, +0.22° |
| from the true pose: error median, yaw p90 | 0.44 m, 1.33° | 0.41 m, 0.91° |
| from the true pose: fit median | 0.18 | 0.18 |
| from 1 m and 2° off: error median, yaw left over (median) | 0.70 m, +1.51° | 0.65 m, +1.16° |

The bias goes and the matches tighten. The fit does not move at all.
The mounting is now known to a few centimetres and a fraction of a
degree (but not the clock). What is left
of the gap is the world and the matcher, not the sensor's placement.
The real scans fit the PLATEAU-and-2023 map at 0.18 against the
simulation's 0.56. They fit their own street's map at 0.47. From 1 m and
2° off they still keep most of the yaw error, while the simulated ones
lose it all.

Whether a different matcher pulls the real scans in is tested next.
`--robust-match` matches every eighth scan, real and simulated, from the
start 1 m and 2° off, in five ways (with the mounting above, the
point-cloud world and 13 vehicles per 100 m in the simulation). Plain is
the example's own match. Coarse to fine gates the correspondences at
3 m, then 2 m, then 1 m. Yaw starts begins from the start's yaw and
1.5° and 3° either side, and keeps the match with the most of the scan
on the map. The other two are yaw starts with each start coarse to
fine, and the plain match without the remapping that keeps the start
along a weakly pinned direction:

| 257 scans, from 1 m and 2° off | Real: error median / p90 | Real: yaw p90 | Real: fit median | Simulated: error median |
|------|------|------|------|------|
| plain | 0.67 / 1.16 m | 2.37° | 0.17 | 0.02 m |
| coarse to fine | 0.66 / 1.96 m | 3.20° | 0.20 | 0.02 m |
| yaw starts | **0.59 / 1.23 m** | **2.05°** | 0.19 | 0.02 m |
| yaw starts, coarse to fine | 0.70 / 2.15 m | 4.09° | 0.20 | 0.02 m |
| no remapping | 0.67 / 1.16 m | 2.37° | 0.17 | 0.02 m |
| *plain, from the true pose* | *0.42 / 0.82 m* | *0.96°* | *0.18* | |

An earlier run on every fourth scan also tried leaving out the scan's
road returns, the points within 0.3 m of the road. The road pins only
the height, and with the sensor pitched down it is most of the scan.
Left out, the fit fell (0.14) and nothing else changed.

Yaw starts help the real scans a little. The yaw left over goes from
1.18° to 0.37° (median), and the error from 0.67 to 0.59 m, against
0.42 m when the match starts on the truth. Coarse to fine lets the
clutter in. The wider gate finds more of the scan on the map, but often
the wrong part of it, so the tails grow (p90 1.96 m). The remapping
never fires on these scans. On the simulated scans every one of these
matchers lands at 0.02 m. That is the finding that matters for the
simulation. Its scans cannot tell matchers apart, because every
matcher looks perfect on them. Choosing or tuning the robot's matcher
in this world would rest on a difference that only real scans show.
The example's matcher is left as it is. The robot tracks from an
odometry seed centimetres off, where yaw starts would not help and
would cost five matches a scan. Its `--match-spread` check already
starts matches around the seed to judge one.

#### Who was crossing that day (`--standing-only`)

A survey plane freezes whoever is in the street. Shibuya's scramble crossing
stands full of people in Tokyo's point cloud, and in this world they were solid
voxels, with a trench 3 m wide cut through them for the robot. On those 20 m
the matches wandered by up to 2 m while claiming 0.02-0.03 m; 88 to 98 % of the
squared error of three runs with a perfect map came from there.

The plane passes over a place several times, minutes to over an hour apart, and
the points carry their GPS time. `--standing-only` judges each 0.3 m column of
what is 0.4-4.2 m high by that: it stays if almost no pass saw the ground there
(a planter, a wall) or if it is next to such a column, if two passes saw it
reach over 2.2 m (a pole, a tree), if three saw its top at the same height (a
railing), if it is mostly leaves, or if only one pass looked. The rest is left
out of both the world and the map. The moving people are `--weather crowd`'s.

The rule was set by eye on views of the three areas, not against a list of what
stands there. A vehicle parked through all the passes stays, and something thin
and low that two passes missed goes.

#### What the map has and the street has not (`--street-changes`)

The simulated scans still lay on the map twice as much as the real ones, because
the world and the map were made of the same things. `--export-beams OUT` writes
where every beam ends, really and in the simulation, and `urbannav_beams.py` sets the
two side by side.

**The trunks were guesses.** The scans show posts: places that stop beams, with free
space around them. Trunks with a real post within 1 m, and the same trunks moved 5 m
aside, which is chance:

| Trunks | Seen | Post within 1 m | Chance |
|------|------|------|------|
| inferred from the crowns, tops 4 m apart | 1220 | 24 % | 18 % |
| the same, 8 m apart | 453 | 26 % | 16 % |
| Tokyo's register of street trees | 186 | 61 % | 16 % |

The register's trees are there. The inferred ones hardly are, yet all of them stood
in the map exactly where the world had them. Leaving them out of the map
(`--map-trunks none`) costs the real scans nothing that can be told from noise
(from the true pose 0.34 m off instead of 0.33 m, 86 scans).

**Half of the rest is not there either.** Real returns against where the beam
would first meet the street as mapped, within 40 m (first half of the drive):

| The map has | nearer | within 1 m | beyond |
|------|------|------|------|
| a wall of PLATEAU's | 31 % | 30 % | 39 % |
| leaves | 21 % | 22 % | 56 % |
| something under 2 m | 27 % | 34 % | 39 % |
| something at 2-4.5 m | 30 % | 26 % | 44 % |
| something higher | 39 % | 25 % | 36 % |

Beams go through glass and into recesses, five years lie between the drive and the
survey, and a plane sees the top of a street and not its sides. So
`--street-changes WALLS,LEAVES,LOW,TALL` changes the world, and not the map: that
share of the point cloud's 1.5 m blocks is gone, half of them to a place 2-6 m
off; that share of the walls' 1.5 m panels is set back by 2.5 m (median, lognormal);
and the inferred trunks stand 2-6 m from where they were. `--changes-seed K` draws
others. The shares 0.65, 0.85, 0.7 and 0.8 were chosen on the first half of the
drive to match the table above. On the second half, which had no part in it
(`--drive-half 2 --scan-step 8 --map-warp 0.27 --wall-offsets 0.42 --sim-vehicles 13
--standing-only`, 129 scans):

| Second half, from 1 m and 2° off | Simulated before | With the changes | Real |
|------|------|------|------|
| error after matching, median / p90 | 0.32 / 0.56 m | 0.55 / 1.03 m | 0.64 / 1.16 m |
| yaw error, p90 | 0.60° | 1.74° | 2.08° |
| fit, median | 0.45 | 0.31 | 0.20 |
| usable by the example's checks | 99 % | 77 % | 8 % |

(The real column is against the map without the trunks; with them it is 0.66 /
1.13 m.) The errors now come close. The fit does not quite, and so the checks still
pass far more simulated matches than real ones. Most of what is left is the road:
where the simulated beam meets it, 93 % of the simulated returns lie on the map and
57 % of the real ones, about a fifth of which end on something standing there. The
beams were fitted, not the match errors. Where a changed block goes is chance: the
world is as different from the map as the street is, but it is not a truer picture
of the street, and floating bits of tree are part of it. All of this is from one drive
through Shinjuku.

```sh
run="cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --urbannav-lidar target/urbannav/shinjuku_scans.bin \
  --mounting 9.34,-0.06,0.56,-0.89,0.461,-14.67,0.06,32 --pointcloud-map --leafless-map \
  --trunks --tree-spacing 8 --map-trunks none --survey-ground --standing-only \
  --wall-offsets 0.42 --scan-step 16"
$run --export-beams target/urbannav/mapped.bin
$run --street-changes 0.65,0.85,0.7,0.8 --export-beams target/urbannav/changed.bin
python3 examples/152_plateau_gnss_navigation/urbannav_beams.py \
  target/urbannav/mapped.bin target/urbannav/changed.bin
```

#### The road's height and the walls (`--survey-ground`, `--clear-vehicles`)

The terrain is an estimate from the bases of PLATEAU's buildings, and the
point cloud's voxels stand on it. Against the heights the UrbanNav car
drove at, it is off by −2.5 m (p10) to +1.5 m (p90) along the drive.
Tokyo's point cloud has the ground itself as a class, so
`--survey-ground` puts the terrain on that, and the spread drops to
−0.06 to +0.08 m. (A constant of about 0.6 m is left between the two,
probably the reference's height datum; `match_height` takes it out.)
`--clear-vehicles` also leaves out of the voxels what has the size and
shape of a vehicle on PLATEAU's road surfaces: 223 along the drive. Every
16th scan (`--scan-step 16`, 129 scans), mounting as above, 13 vehicles
per 100 m in the simulation:

| | Terrain estimated | `--survey-ground` | and `--clear-vehicles` |
|------|------|------|------|
| beams the model ends on the terrain: real return within 0.3 m | 4.3 % | 37.9 % | 37.5 % |
| real returns within 0.3 m of the model's, lower beams | 4.8 % | 24.4 % | 24.4 % |
| real returns beyond the model's surface, up / lower | 54.2 / 47.4 % | 53.4 / 41.9 % | 53.3 / 41.3 % |
| real returns where the model has nothing, up / lower | 10.9 / 5.1 % | 9.2 / 1.0 % | 9.3 / 1.0 % |
| real scans from the true pose: fit median, error median | 0.18, 0.41 m | 0.25, 0.34 m | 0.25, 0.34 m |
| real scans from 1 m and 2° off: fit median, usable | 0.18, 0.8 % | 0.24, 7.0 % | 0.24, 7.0 % |
| simulated scans: fit median | 0.56 | 0.57 | 0.57 |

The road's height was a real error of the model, and the largest found so
far. The survey's vehicles were not: leaving them out changes nothing
that can be told from noise. About half of the real returns still go past the
model's surface, so the run now breaks the beams down by what the model
ends them on. No single kind is to blame: leaves, trunks, low voxels and
the vehicles put in at random are each passed by about half of the beams or
more, and PLATEAU's buildings by a third.

* **Leaves.** Real beams stop in only 7 % of the leaf voxels they meet.
  Letting the simulated ones through as often (fitted on the first half
  of the drive, tried on the second) did not help (every 8th scan before, every 16th after). Beams looking up went
  past the model's surface less often (50.5 % to 37.5 %) but came from where
  it has nothing twice as often (10.8 % to 22.5 %), and the simulated
  scans' fit moved away from the real ones' (0.53 to 0.68). It was
  taken out again.
* **A shift of the whole drive.** Moving all poses east and north by up
  to 1.2 m finds the best fit at no shift, so it is not a difference
  between the datums.
* **The walls.** `--export-walls OUT` writes the beams that meet a
  building, and `urbannav_walls.py` finds the plane the real returns lie
  on. Over 319 walls the real one stands from 1.0 m before to 0.6 m
  behind PLATEAU's (p10, p90), with a spread of 0.55 m. An error of the
  car's pose would move walls too. But two buildings on the same side of
  one scan, which it moves alike, still differ by 0.42 m per wall, and
  the 36 walls seen on two visits have the same offset both times
  (correlation 0.91, 0.25 m apart). The visits run the same way, so an
  error of the mounting would repeat as well; the pairs do not have that
  weakness, but there are only 36 of them too.

So PLATEAU's facades (or what the LiDAR sees of them: balconies, signs,
set-back ground floors) are some 0.4 m off, each by its own amount, and
the localizer's fit asks for 0.2 m. That is a good part of why a real
scan cannot fit this map well however good the pose is, while the simulated
one, cast at the same walls the map is made of, does.

```sh
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --urbannav-lidar target/urbannav/shinjuku_scans.bin \
  --mounting 9.34,-0.06,0.56,-0.89,0.461,-14.67,0.06,32 \
  --pointcloud-map --leafless-map --trunks --survey-ground \
  --scan-step 2 --export-walls target/urbannav/walls.bin
python3 examples/152_plateau_gnss_navigation/urbannav_walls.py target/urbannav/walls.bin
```

**Walls that stand off the map (`--wall-offsets SIGMA_M`).** The walls the
3D LiDAR sees then move along their normals, each side of a building by its
own fixed normal draw, and the map keeps PLATEAU's. The pairs of
buildings give 0.42 m on the first half of the drive (0.49 m on the
second). Judged with 0.42 m on the second half (`--drive-half 2`, 65 scans,
`--survey-ground`):

| Second half of the drive | Walls as mapped | `--wall-offsets 0.42` | Real |
|------|------|------|------|
| fit from 1 m and 2° off, median | 0.52 | 0.45 | 0.20 |
| error after matching, median / p90 | 0.01 / 0.04 m | 0.16 / 0.30 m | 0.63 / 1.21 m |
| yaw error, p90 | 0.04° | 0.36° | 2.47° |
| usable by the example's checks | 100 % | 98.5 % | 6.2 % |

The centimetre was a product of casting at the map's own walls. With them
off as measured, the match lands decimetres away, as it does on the drive
(0.36 m there even from the true pose). The fit moves only a quarter of the
way. The run now also says, by what the simulated beam ends on, how much
of the returns lies on the map from the true pose:

| Simulated beam ends on | Real | Simulated | with `--wall-offsets 0.42` |
|------|------|------|------|
| terrain | 0.61 | 0.95 | 0.95 |
| PLATEAU building | 0.13 | 0.97 | 0.34 |
| tree trunk | 0.14 | 1.00 | 1.00 |
| leaves | 0.12 | 0.15 | 0.15 |
| cloud, under 2 m | 0.38 | 0.41 | 0.41 |
| cloud, 2-4.5 m | 0.15 | 0.60 | 0.60 |
| cloud, above 4.5 m | 0.15 | 0.73 | 0.73 |

The robot's own run pays for it too. Through Nishi-Shinjuku in the same
kind of world (`--quick --area shinjuku --lidar3d --beidou --ghost
--pointcloud-map --leafless-map --trunks`, one seed):

| | Error RMSE | Max | Time to the goal |
|------|------|------|------|
| walls as mapped | 0.03 m | 0.28 m | 954 s |
| `--wall-offsets 0.42` | 0.41 m | 1.48 m | 972 s |

It still arrives, but it trusts LiDAR all the way, with no dead reckoning
and no safety stop: the matches' checks do not notice a map that is off.

**A localizer that allows for it (`--map-error SIGMA_M`).** The hybrid took
each match for a fresh measurement good to centimetres, five times a
second. But a wall that is off puts every scan that sees it off the same
way: in these runs the matches are 0.14-0.26 m off per axis, and more than
half of that is still there 20 m on. So the estimate grew certain of the
map's error. With `HybridLocalizerConfig::lidar_map_sigma_m` a match
carries the map's error once per `lidar_map_correlation_m` travelled
(20 m here), however many scans that takes, and none while standing. The
wheels then carry the estimate in between, with their noise set nearer
what it is, and are calibrated against the matches themselves; the
estimate, no longer claiming under 0.15 m, had stopped qualifying for it.

`--wall-seed K` draws the walls anew. The settings were chosen in
Nishi-Shinjuku on draws 0 and 1, and used as they are on its other draws,
in Shibuya and in the park. One seed of the noise; "outside" is the share of
the time the truth lay outside the 99.7 % ellipse the localizer claims:

| Area | Walls | Without: RMSE / max | outside | `--map-error 0.2`: RMSE / max | outside |
|------|------|------|------|------|------|
| Nishi-Shinjuku | draw 0 (tuned on) | 0.41 / 1.48 m | 65 %* | 0.36 / 0.75 m | 9 % |
| | draw 2 | 0.25 / 0.71 m | 44 %* | 0.20 / 0.56 m | 0 % |
| | draw 3 | 0.28 / 0.81 m | 48 % | 0.21 / 0.57 m | 0 % |
| | as mapped | 0.03 / 0.28 m | 1 %* | 0.09 / 0.40 m | 1 % |
| Shibuya | draw 0 | 0.33 / 1.00 m | 60 % | 0.24 / 0.53 m | 5 % |
| | draw 1 | 0.33 / 1.13 m | 60 % | 0.25 / 0.50 m | 1 % |
| | as mapped | 0.12 / 1.41 m | 3 % | 0.12 / 0.38 m | 0 % |
| Central Park | draw 0 | 0.08 / 0.53 m | 5 % | 0.10 / 0.56 m | 3 % |
| | draw 1 | 0.10 / 0.69 m | 10 % | 0.11 / 0.61 m | 3 % |
| | as mapped | 0.02 / 0.37 m | 0 % | 0.13 / 0.73 m | 4 % |

(* from a replay of the run.) Between buildings it carries over: in
Shibuya the largest error halves and the claim becomes honest. In the park it
gains nothing. Few walls are in reach there, so the matches are only 0.07 m
off per axis, and allowing for 0.2 m hands the estimate to RTK, whose fixes
among the trees are at times 0.3-0.6 m off while claiming 0.14 m. The map's
error should follow what the scan sees rather than be one number for a city,
which is what `--wall-error` below does. The factor graph has neither yet.

The park also showed a fault of the first version: the filter was told the
start to a metre when it is known to a decimetre, and a first float solution
5 m off pulled the estimate 1 m away (max 0.96-0.98 m in all three park runs). With
`--map-error` it is now told the decimetre.

**The error each scan's walls make (`--wall-error SIGMA_M`).** The map knows
which side of which building each of its points is on, so
`PointCloudMap::offset_error` works out, per match, how far off it would be if
every wall stood off its place by its own draw. A scan held by one wall takes
that wall's error whole, one held by many averages theirs, and one held by the
surveyed point cloud hardly feels them. The one number is how far walls are
off, and that is measured (0.42 m), not tuned; 3 cm and 0.001 rad are left for
the rest. On recorded runs, the matches in three groups by what it foretells:

| Run | Foretold | Off |
|------|------|------|
| Nishi-Shinjuku, draw 0 | 0.13 / 0.21 / 0.34 m | 0.20 / 0.32 / 0.52 m |
| Nishi-Shinjuku, draw 1 | 0.14 / 0.22 / 0.31 m | 0.15 / 0.20 / 0.23 m |
| Central Park, draw 1 | 0.00 / 0.04 / 0.18 m | 0.02 / 0.04 / 0.16 m |

Live runs, RMSE / max and the share of the time outside the claimed ellipse:

| Area | Walls | Without | `--map-error 0.2` | `--wall-error 0.42` |
|------|------|------|------|------|
| Nishi-Shinjuku | draw 0 | 0.41 / 1.48 m, 65 %* | 0.36 / 0.75 m, 9 % | 0.27 / 0.59 m, 2 % |
| | draw 2 | 0.25 / 0.71 m, 44 %* | 0.20 / 0.56 m, 0 % | 0.19 / 0.60 m, 2 % |
| | draw 3 | 0.28 / 0.81 m, 48 % | 0.21 / 0.57 m, 0 % | 0.20 / 0.60 m, 1 % |
| | as mapped | 0.03 / 0.28 m, 1 %* | 0.09 / 0.40 m, 1 % | 0.09 / 0.47 m, 2 % |
| Shibuya | draw 0 | 0.33 / 1.00 m, 60 % | 0.24 / 0.53 m, 5 % | 0.21 / 0.48 m, 1 % |
| | draw 1 | 0.33 / 1.13 m, 60 % | 0.25 / 0.50 m, 1 % | 0.22 / 0.70 m, 4 % |
| | as mapped | 0.12 / 1.41 m, 3 % | 0.12 / 0.38 m, 0 % | 0.08 / 0.38 m, 1 % |
| Central Park | draw 0 | 0.08 / 0.53 m, 5 % | 0.10 / 0.56 m, 3 % | 0.06 / 0.35 m, 1 % |
| | draw 1 | 0.10 / 0.69 m, 10 % | 0.11 / 0.61 m, 3 % | 0.06 / 0.31 m, 1 % |
| | as mapped | 0.02 / 0.37 m, 0 % | 0.13 / 0.73 m, 4 % | 0.06 / 0.35 m, 2 % |

(* outside from a replay of the run.) It helps in the park as well. But the
test favours it: the walls here are moved the way it assumes, by the sigma it
is told, and the point cloud is exact.

**Against the drive's scans it falls short.** `--export-matches OUT` writes how
far the matches of the real scans, and of simulated ones with walls 0.42 m off,
are from the true pose, with what the walls foretell, and
`urbannav_matches.py` compares them (every fourth scan, 514 of the drive):

| | Real | Simulated |
|------|------|------|
| off the true pose, median / RMS | 0.36 / 0.47 m | 0.15 / 0.24 m |
| the same where 0.12 / 0.20 / 0.26 m is foretold (simulated 0.09 / 0.18 / 0.27 m), RMS | 0.41 / 0.55 / 0.44 m | 0.12 / 0.21 / 0.33 m |
| rank correlation of foretold and off | 0.03 (-0.09 to 0.14) | 0.60 (0.53 to 0.66) |
| outside the 99.7 % ellipse, walls 0.42 m and 0.03 m for the rest | 45 % | 10 % |
| best fit: walls, the rest (per axis) | 0.4 m, 0.30 m | 0.4 m, 0.10 m |
| outside with that | 1 % | 0 % |

The calculation is right where its assumptions hold, but on real scans some
0.3 m per axis comes from elsewhere, and hides what the walls do: one 0.34 m for
every match explains the real errors as well (the log likelihood differs by 1).
It is not the point cloud standing off in 2 m columns, whose best share is
none; what it is is looked into below. It is steady: either half of the drive gives 0.30 m,
which leaves the truth outside 0-2 % of the time on the other. Only 61 of the
real matches pass the example's checks, and they say the same. The 0.42 m was
measured on this same drive, whose reference and mounting have errors too.

So for a real robot give the rest as well, `--wall-error 0.42,0.3`. In the
simulation, which lacks that error, it costs most of the gain (replays, RMSE):

| Run | Without | `0.42` | `0.42,0.3` |
|------|------|------|------|
| Nishi-Shinjuku, draw 0 | 0.38 m | 0.26 m | 0.38 m |
| Nishi-Shinjuku, draw 2 | 0.24 m | 0.19 m | 0.21 m |
| Central Park, draw 1 | 0.10 m | 0.06 m | 0.11 m |

```sh
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --urbannav-lidar target/urbannav/shinjuku_scans.bin \
  --mounting 9.34,-0.06,0.56,-0.89,0.461,-14.67,0.06,32 \
  --pointcloud-map --leafless-map --trunks --sim-vehicles 13 --survey-ground \
  --wall-offsets 0.42 --scan-step 4 --export-matches target/urbannav/matches.csv
python3 examples/152_plateau_gnss_navigation/urbannav_matches.py target/urbannav/matches.csv
```

**Where the other 0.3 m comes from (`--by-part`).** Each part of a scan is then
matched on its own too, from the true pose (every eighth scan, 257; off per
axis, RMS; all returns 0.33 m; from here on with the clock corrected, below):

| Real returns | Off |
|------|------|
| without what the leaves', trunks', low or high cloud's beams return, each | 0.33-0.34 m |
| without those whose beams should end on a building | 0.29 m |
| without those 1 m or more nearer than the static world | 0.29 m |
| only those whose beams should end on a building (and the ground) | 0.51 m |
| only those whose beams should end on the point cloud (and the ground) | 0.29 m |

No one thing causes it, and what the map lacks is a small part. But parts with
no such return in common are off the same way:

| Shared error per axis | Real | Simulated |
|------|------|------|
| buildings and point cloud | 0.26 m (0.22 to 0.30) | -0.02 m (-0.06 to 0.05) |
| the same, best agreement instead of a match (`--by-consensus`, 128 scans, old clock) | 0.24 m (0.17 to 0.29) | 0.04 m (-0.03 to 0.07) |

That is most of the 0.3 m. The simulation, with the same matcher and beams,
has none of it, so it is not how the matching is done. The second row looks for
the pose where most of the scan lies within a decimetre of the map, so that a
fence or parked cars along one kerb should not pull it, and the shift stays.
PLATEAU and the point cloud thus largely agree with each other there, and the
drive's reference track with neither. The shift goes with the place: on two
visits within 2 m, 11 to 30 minutes apart, it correlates at 0.73, and it averages under 0.1 m over
the drive, so it is no constant offset between datums or of the mounting.

**The maps are off, not the track (`--rtk`).** RTK on the drive's own u-blox
data needs neither the reference track nor a map. `--urbannav-rtk DIR --real
--export-solutions OUT` writes its solutions, and `urbannav_matches.py --rtk OUT`
sets them against the matches of the same moments (every scan, 5 Hz with
`--base-hold 1 --beidou`, 3,843 fixed solutions):

| Scans with an RTK fix (810 of 2,055, 64 stretches of 20 s) | |
|------|------|
| matches off the track, per axis | 0.25 m (0.34 m elsewhere) |
| share of that by which RTK is off the track the same way (1: the track, 0: the maps) | 0.04 (-0.00 to 0.09) |
| where a match is over 0.3 m off (325 scans): RTK off the track, median | 0.06 m |
| the same: RTK off the match, median | 0.45 m |
| buildings and point cloud, shared error (every eighth scan) | 0.20 m (0.15 to 0.25) |

RTK sides with the track, there too where the matches are far off and where
both maps share the shift. So a robot has this error: its GNSS and its LiDAR
will disagree by some 0.3 m, changing from place to place, and
`--wall-error 0.42,0.3` is the setting for it. The limits: a fix needs open sky,
so the deepest streets, where the matches are worse still, are not tested; 2.3 %
of the fixes, over 1 m off the track, were left out as wrong; the median
difference is taken out, the base's position being known only through the track;
and the track's makers had the same satellites. Why two surveys share the shift
is not known; one may have been aligned to the other.

**The clock.** A clock that is off by `dt` puts every match `dt` × speed ahead,
which no map does. The real ones showed just that: no error along the street
standing, 0.34 m behind at 9-12 m/s, and the simulated ones, with the same beams
and matcher, none. UrbanNav's scans carry the recording computer's time, not GPS
time, and the error also changed along the drive. `urbannav_matches.py` now fits
both on an export of every scan, and `--mounting` takes the drift as an eighth
value, in ppm about the middle of the drive. It takes two rounds, since a match is
drawn towards the pose it starts from: moving that along the street moved the
match by about half as much. (So all errors measured from the true pose are, if
anything, understated.)

| Clock | Matches ahead of the truth | All scans, per axis | Over 6 m/s |
|------|------|------|------|
| 0.543 s | -35 ms × speed, +14 ppm | 0.33 m | 0.37 m |
| 0.461 s, 32 ppm | +3 ms × speed (-4 to 11), -2 ppm | 0.31 m | 0.29 m |

So some of what was put down to the maps here was the clock. It was a small
part of the shift: that goes from 0.28 to 0.26 m, and RTK still sides with the
track. But the difference between two visits falls from 0.32 to 0.27 m per axis.
The tables before "Where the other 0.3 m comes from" were made with the old clock
(the commands have the new one); the walls' 0.42 m comes from pairs of walls in
one scan, which it moves alike.

**A map that is off as a whole (`--map-warp SIGMA_M[,LENGTH_M]`).** The
simulation takes that in as a smooth random shift of the whole 3D map, walls
and point cloud alike, while the world stays where it is. What the buildings'
matches at one place share with the point cloud's at another says how far it
reaches: about the same up to 30 m, half at 40 m, little by 100 m. That is
0.27 m per axis with a correlation of `exp(-d²/2·30²)`, the default length.
`--warp-seed K` draws another. Along the UrbanNav drive, with
`--wall-offsets 0.42`:

| | Real | Simulated, walls only | Simulated, walls and warp |
|------|------|------|------|
| matches off the truth, median / RMS | 0.35 / 0.46 m | 0.15 / 0.24 m | 0.36 / 0.42 m |
| buildings and point cloud, shared per axis | 0.26 m | -0.02 m | 0.22 m |
| share of the scan on the map, median | 0.25 | 0.49 | 0.48 |

The errors are now as large as the real ones; the size and length were
fitted to this same drive. The fit of the scans is not touched by it.

The robot's runs with both (walls and warp drawn with the same seed, one seed of
the noise; RMSE / max, and the share of the time outside the claimed 99.7 %
ellipse):

| Area, draw | Without | `--wall-error 0.42` | `--wall-error 0.42,0.3` |
|------|------|------|------|
| Nishi-Shinjuku, 1 | 0.44 / 1.73 m, 76 % | 0.34 / 0.73 m, 26 % | 0.34 / 0.76 m, 4 % |
| Nishi-Shinjuku, 2 | 0.36 / 0.95 m, 67 % | 0.25 / 0.58 m, 4 % | 0.26 / 0.63 m, 2 % |
| Shibuya, 1 | 0.45 / 2.08 m, 71 % | 0.23 / 0.49 m, 2 % | 0.26 / 0.71 m, 2 % |
| Shibuya, 2 | 0.35 / 2.17 m, 71 % | 0.24 / 0.56 m, 6 % | 0.25 / 0.64 m, 2 % |
| Central Park, 1 | 0.28 / 0.86 m, 61 % | 0.15 / 0.46 m, 13 % | 0.15 / 0.61 m, 7 % |

All fifteen reach the goal without a safety stop, at least 2 m clear of
anything. Without the allowance the robot is up to 2.2 m off and does not know
it. Either setting keeps it within 0.8 m; the 0.3 m makes no estimate better,
but keeps the claim honest where the walls alone do not (26 % and 13 %).

**Learning where the map is off (`--learn-map FILE`, `--learnt-map
FILE[,FILE...]`).** `--wall-error 0.42,0.3` only knows that the map is off.
Which way it is off at a place comes back on every pass (correlation 0.96-0.98
between two simulated ones, whose map stays put by construction; 0.73 on the
real drive's revisits), so it can be learnt. `--learn-map` writes what a run saw,
every 2 m: its matches, its RTK fixes and its wheels, never a true pose.
`--learnt-map` takes such files, works out the offset everywhere along them
(`rne_slam::MapOffsets`, a Gaussian process: a match shows position plus
offset, a fix the position, the wheels join them), subtracts it from each match
and gives the match what is left as its map error. A fix more than 1 m from the
matches around it is taken as wrong.

A second pass under the same satellites gains nothing much (0.09 → 0.09 m in
the park, 0.21 → 0.23 m in Shibuya, 0.29 → 0.26 m in Nishi-Shinjuku): RTK
fixes, and errs, at the same places again. `--sky-hours H` sets out H hours
later. Passes at 0, 3, 6 and 9 h, then the robot at 12 h with a new noise seed
(RMSE / max, share of the time outside the claimed 99.7 % ellipse; walls 0.42 m
off, `--map-warp 0.27`, `--wall-error 0.42,0.3` throughout):

| Area, draw | Nothing learnt | One pass | Four passes | Four, 0.15 m a pass's own |
|------|------|------|------|------|
| Nishi-Shinjuku, 1 | 0.35 / 1.15 m, 7 % | 0.23 / 0.63 m, 1 % | 0.14 / 0.38 m, 1 % | 0.18 / 0.48 m, 1 % |
| Nishi-Shinjuku, 2 | 0.28 / 0.80 m, 3 % | 0.21 / 0.56 m, 1 % | 0.15 / 0.44 m, 0 % | 0.19 / 0.65 m, 4 % |
| Shibuya, 1 | 0.21 / 0.55 m, 2 % | 0.23 / 0.47 m, 1 % | 0.21 / 0.44 m, 2 % | 0.23 / 0.57 m, 3 % |
| Shibuya, 2 | 0.19 / 0.46 m, 1 % | 0.22 / 0.71 m, 4 % | 0.16 / 0.49 m, 2 % | 0.18 / 0.45 m, 1 % |
| Central Park, 1 | 0.22 / 0.95 m, 6 % | 0.09 / 0.42 m, 1 % | 0.07 / 0.44 m, 1 % | 0.11 / 0.53 m, 4 % |

All reach the goal without a safety stop, at least 2.3 m clear. Four passes halve
the error in Nishi-Shinjuku and cut it to a third in the park, in the
simulation. Shibuya gains
little: the offsets learnt there (first draw) stay 0.18 m per axis off however
many passes are added, while they claim 0.10 m; its fixes seem to be wrong the
same way each time. The learner's settings (the 1 m gate, the doubled variance)
were chosen on the first draws; it assumes the shift's length (30 m) that the
simulation was given. One noise seed each.

The last column is the default since the real drive (next) showed that part of a
match's error is a pass's own and does not come back. These runs have no such
part, so allowing for it costs a fifth to a third of the gain in Nishi-Shinjuku
and the park.

**Does it hold on the real drive? (`--urbannav-revisits MATCHES --rtk
SOLUTIONS`)** UrbanNav's drive comes back to some streets after 17 to 20
minutes: 133 scans, three stretches. Before each, the same learner gets the
drive up to a minute earlier, its real matches and its receiver's real RTK
fixes, and foretells how far off the scans there will be:

| Off the reference track, per axis | Before | Learnt offset subtracted | Claimed | Outside 99.7 % |
|------|------|------|------|------|
| all of the error taken as the map's | 0.27 m | 0.23 m | 0.19 m | 16 % |
| 0.15 m of it taken as the pass's own (`pass_sigma_m`, the default) | 0.27 m | 0.23 m | 0.28 m | 0 % |

So it helps on the real drive too, but by a fifth (left over off: 0.82, 95 %
interval 0.68 to 0.98), not by half, and one short stretch (10 scans) got worse.
Taking over the offset of the nearest earlier scan makes it worse (0.31 m): what
the two visits do not share is at least as large as what they do. The 0.15 m was chosen on these
same stretches, and only the honest claim depends on it. The limits: one earlier
visit only, at nearly the same hour and in the same direction, three metres to
the side; and the wheels are the reference track with a made-up error put on it (five
draws), larger than the one [measured since](#the-drives-gyro-and-wheels---realistic-sensors).

```sh
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --urbannav-revisits target/urbannav/matches.csv --rtk target/urbannav/solutions.csv
```

**What one pass has to itself (`--pass-error SIGMA_M[,LENGTH_M]`).** Two visits
to a place, 2 to 30 minutes apart, differ by 0.27 m per axis on the real drive
(143 pairs within 5 m), so each has 0.19 m of its own. The simulated scans, whose
traffic differs too, have 0.07 m. Matched part by part (`--by-part
--revisits-only`), a visit's own error is:

| Returns | Real | Simulated |
|------|------|------|
| all | 0.19 m (0.15 to 0.23) | 0.07 m |
| without those 1 m or more nearer than the static world (vehicles, people) | 0.17 m (0.14 to 0.20) | 0.07 m |
| without those nearer or beyond it | 0.16 m (0.13 to 0.18) | 0.07 m |
| without the trunks', the leaves' or the low cloud's, each | 0.21 m | 0.07-0.11 m |

So what stands there on one visit only (parked and passing vehicles, people)
is a part, about a third of the variance, and no one class of what is mapped
explains the rest. How far to the side the other visit was matters little (0.18 m
within 1.5 m, 0.20 m at 3-5 m). Halves of a scan with no beam in common share 0.11 m of it,
so that much moves the scan as a whole; the reference track's own error may be in
there (RTK, on the 24 pairs with a fix both times, differs from it by 0.14 m a
visit, its own noise included). The rest is unexplained. It changes
fast: half is gone after some 6 m, all but 0.08 m after 10 m.

That is too short to put in as a warp of the map, which a scan would average
out, so `--pass-error` adds it to the matches: a smooth random shift along the
way (6 m long), drawn anew with each `--first-seed`. The localizer is not told.
0.15 m is at the low end of what the real drive shows (0.18 m on top of the
simulation's own). The four-pass experiment above, with it:

| Area, draw | Nothing learnt | Four passes | Without `--pass-error`: nothing learnt, four passes |
|------|------|------|------|
| Nishi-Shinjuku, 1 | 0.32 / 0.80 m, 1 % | 0.25 / 0.62 m, 2 % | 0.35, 0.18 m |
| Nishi-Shinjuku, 2 | 0.24 / 0.71 m, 2 % | 0.18 / 0.54 m, 3 % | 0.28, 0.19 m |
| Shibuya, 1 | 0.29 / 0.74 m, 6 % | 0.22 / 0.56 m, 5 % | 0.21, 0.23 m |
| Central Park, 1 | 0.15 / 0.57 m, 2 % | 0.10 / 0.45 m, 1 % | 0.22, 0.11 m |

Learning now takes a quarter off the error (mean of the four, 0.25 to 0.19 m)
where it took a third (0.27 to 0.18 m): nearer to the fifth it takes off the
matches of the real drive. One noise seed each, so a single row says little (the
park's first column fell). Over the 16 runs without a learnt map that both sets
have (four passes, four draws), the error rises from 0.24 to 0.28 m RMSE and the
time outside the claimed 99.7 % ellipse from 3 to 5 % (16 % in the worst run), with
`--wall-error 0.42,0.3` unchanged. All 24 runs reach the goal without a safety
stop, at least 2.1 m clear, at most 1.35 m off.

**With `--realistic`.** The same experiment with everything `--realistic` sets
(passes at 0, 3, 6 and 9 h, the robot at 12 h; RMSE / max, share of the time
outside the claimed 99.7 % ellipse):

| Area, draw | Nothing learnt | One pass | Four passes |
|------|------|------|------|
| Nishi-Shinjuku, 1 | 0.31 / 0.72 m, 1 % | 0.26 / 0.73 m, 4 % | 0.30 / 0.78 m, 4 % |
| Nishi-Shinjuku, 2 | 0.45 / 1.15 m, 9 % | 0.28 / 0.78 m, 6 % | 0.28 / 0.93 m, 6 % |
| Shibuya, 1 | 0.48 / 0.96 m, 8 % | 0.31 / 0.66 m, 1 % | 0.31 / 0.71 m, 5 % |
| Shibuya, 2 | 0.61 / 1.37 m, 20 % | 0.39 / 0.75 m, 4 % | 0.36 / 0.71 m, 5 % |
| Central Park, 1 | 0.33 / 1.08 m, 7 % | 0.25 / 0.94 m, 5 % | 0.24 / 0.95 m, 6 % |
| Central Park, 2 | 0.22 / 0.70 m, 1 % | 0.22 / 0.62 m, 1 % | 0.17 / 0.56 m, 1 % |

All runs reach the goal. The mean of the six falls from 0.40 to 0.29 m after one
pass and 0.28 m after four, so in these runs one pass does nearly all of it. The
time outside the claimed ellipse falls from 8 to 4 and 5 %, still well over the
0.3 % it should be. One noise seed each. Learning stays optional: it needs a
recorded pass.

**Where the match starts matters.** A match used to begin at the corrected
estimate. Where the map holds a match loosely (along a street) it stays near its
start, so the learnt offset was taken off again with every scan and the error fed
itself: after one pass, Shibuya's first draw was 1.41 m off (RMSE) and stood still
off its route from about 450 s on. Now a match begins where the map, off by the
learnt offset, has the robot; on that run's recording this takes the error from
1.32 to 0.40 m. The other eleven runs reached the goal before the fix too, with
RMSEs within 0.10 m of these. The learnt runs of the earlier sections, without
`--realistic`, are from before the fix and were not repeated.

Little more is to be had from the learner. On the second draw, learning from
three passes and tested on the matches of the fourth, it leaves 0.28 m per axis
in the park, 0.32 m in Shibuya and 0.31 m in Nishi-Shinjuku (before: 0.37, 0.39,
0.43 m); told the true positions of the three passes it would leave 0.27, 0.29 and
0.29 m. The rest changes from pass to pass. Nor do the settings matter much:
in replays of passes that were not learnt from, a shorter correlation length (20, 10, 6 m)
or a smaller process noise (0.001, 0.0003 m²/s) in the localizer moves the RMSE by
2.5 cm at most and mostly makes it claim too little; `pass_sigma_m` 0.2 with
`pass_length_m` 6, closer to the real drive's, moves it by less than 1 cm. All were
left as they are.

Add `--by-part` (and `--by-consensus`, slow: use `--scan-step 16`) to the export
above, or export every scan (`--scan-step 1`) for the revisits;
`urbannav_matches.py` prints the rest.

Such settings are compared on recorded runs. `--record-trace FILE` writes
what the localizer was fed, and `--replay FILE[,FILE...] --variants
SIGMA_M:YAW_RAD:CORRELATION_M:PROCESS_M2_S[:WALL_SIGMA_M[:GNSS_SIGMA_M:GNSS_S]],...` (with the run's other flags)
feeds it to each variant, matching every scan once, and prints how far the
matches are off and for how long:

```sh
run="cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- \
  --quick --area shinjuku --lidar3d --beidou --pointcloud-map --leafless-map --trunks"
$run --wall-offsets 0.42 --wall-seed 2 --record-trace target/walls2.trace
$run --replay target/walls2.trace --variants 0:0:10:0.05,0.2:0.004:20:0.001,0.03:0.001:20:0.001:0.42
```

With `--live-matches` each scan is matched again from that variant's own estimate, as
in the run, so an error that feeds itself shows; `--replay-log FILE` then writes every
match, its error, its claimed spread and what walls a metre off would make of it to `FILE.0`, `FILE.1`, ... (CSV).

The trunks are the next: they are inferred from the crowns, and the world's
stand exactly where the map has them.


### The drive's gyro and wheels (`--realistic-sensors`)

UrbanNav's `imu.csv` holds the car's 50 Hz body rates and wheel speed beside the
reference (Applanix POS LV620), for two drives: Shinjuku (35 minutes) and Odaiba (21).
`urbannav_imu.py` compares them, after fitting each drive's gyro scale, axes, clock and
mean bias. The Allan deviation of the gyro that is left, in 10⁻⁵ rad/s:

| Over | 1 s | 10 s | 30 s | 100 s | 300 s | 500 s |
|------|------|------|------|------|------|------|
| Shinjuku | 34 | 11 | 6.5 | 4.0 | 5.2 | 8.1 |
| Odaiba | 30 | 12 | 7.6 | 4.8 | 7.0 | 9.3 |
| Random walks as fitted | 36 | 11 | 6.8 | 4.9 | 6.1 | 7.5 |
| As assumed before | 112 | 36 | 21 | 16 | 21 | 26 |

| | Assumed before | Measured |
|------|------|------|
| Bias random walk | 2.0e-5 rad/s/√s | 5.7e-6 (1.2e-6 to 8.1e-6, 95 %, from drives simulated with it) |
| Angle random walk | 1.1e-3 rad/√s | 3.6e-4 (3.4e-4 to 4.1e-4), much of it from the driving: standing it is 7e-5 |
| Gyro scale | exact | 1.003 on both drives |
| Wheels' distance error | 0.02 m over 100 m | 0.09 m, growing with the root of the distance |

So the gyro wandered a third as much as assumed, and the wheels four times more. Most of
the car's wheel error is left out: its speed is one side's, half a metre from the
reference point, and a robot averages both. `--realistic-sensors` now has the measured
values. Three things it still assumes: the mean bias, 0.001 rad/s against the drives'
0.0001-0.0002 (one device does not tell what another starts with); the wheels' 1 %,
against 0.2 % measured, for the same reason; and the half percent of slip in the rain.
It is a car's IMU, on two drives; a cheaper one may wander more.

```sh
# Tokyo_Data/{Shinjuku,Odaiba}/{imu.csv,reference.csv} from the dataset
python3 examples/152_plateau_gnss_navigation/urbannav_imu.py \
  target/urbannav/Shinjuku target/urbannav/Odaiba
```

### An RTK fix that is off (`--gnss-error`)

With the street as different from the map as it is, the truth lay outside the claimed
99.7 % ellipse 3 % of the time instead of 0.3 %, 11 % in one run through Shibuya.
Most of that is RTK. In Shibuya the fixed solutions within 2 m of the truth are 0.37 m
off per axis (RMS), and claim 0.14 m; an error there lasts some ten seconds
(correlation 0.2 after 5 s, 0.15 after 10 s, none after 20 s), in Nishi-Shinjuku and
the park under one. The localizer took each, five times a second, for a fresh
measurement as good as it claims.

`--gnss-error SIGMA_M,SECONDS` allows an RTK solution that much more error, and says
how long it lasts: an error is counted once in that time, however many solutions come
(`gnss_error_sigma_m`, `gnss_correlation_s`). Replays of recorded `--realistic` runs,
three areas and three draws each half; mean RMSE, largest error, and share of the time
outside the ellipse:

| `--gnss-error` | Draws 1-3 | Draws 4-6 |
|------|------|------|
| without | 0.24 / 1.08 m, 3.0 % | 0.29 / 1.06 m, 2.8 % |
| `0.2,0` | 0.24 / 0.90 m, 1.2 % | 0.28 / 1.02 m, 0.9 % |
| `0.2,20` | 0.28 / 0.74 m, 0.2 % | 0.33 / 1.51 m, 1.6 % |
| `0.3,10` | 0.28 / 0.79 m, 0.2 % | 0.33 / 1.43 m, 1.1 % |

Seventeen settings were tried on draws 1-3, and `0.3,10` was the choice there, nearest
to what was measured and honest. Draws 4-6 did not bear it out: allowing for the ten
seconds holds off the good fixes too, which costs the park half its accuracy, and no
longer keeps the promise. `0.2,0` does no harm on either and claims too much a third as
often, so `--realistic` has that.

Draws 4-6 then had a part in the choice, so it was run live on others, and the gain is
smaller than the replays had it (mean RMSE / largest error, time outside; nine runs each):

| `--gnss-error` | Draws 7-9, live | Draws 1-3, live |
|------|------|------|
| without | 0.30 / 1.22 m, 4.7 % | 0.28 / 1.37 m, 4.7 % |
| `0.2,0` | 0.27 / 1.10 m, 2.8 % | 0.32 / 2.68 m, 3.4 % |

It is outside less in twelve of the eighteen runs and more in three. One of these is bad:
Shibuya, draw 3, goes from 0.26 / 0.65 m to 0.87 / 2.68 m. That run hangs on little:
`0.15,0`, `0.25,0` and `0.2,1` gave 0.41, 0.42 and 0.27 m there, and a replay of its own
GNSS with `0.2,0` gave 0.41 m. In that replay a few wrong fixes pull the estimate 0.7 m off where
the scans match badly. For the next 20 s the scans, matched from there, find a false fit
1-1.6 m off on the same side and confirm it; then they point back, but count once per
20 m, and a metre is within what the map's error and the estimate's own explain. It is
back after 45 s.

Widening the estimate when the mean of the latest matches stays to one side of it was
tried and left out. On the eighteen recorded runs none of twelve settings beat going
without: the cautious ones changed nothing, the eager ones cost accuracy (0.26 to 0.27 m
and more) and followed the map's error where RTK was right. In Shibuya, live, draws 1-3
and 7-9:

| Widened beyond (squared Mahalanobis, mean over) | Mean RMSE | Largest error | Outside |
|------|------|------|------|
| never | 0.44 m | 2.68 m | 7.0 % |
| 2, 10 m | 0.38 m | 1.58 m | 4.2 % |
| 1, 20 m | 0.44 m | 1.93 m | 8.3 % |

The gain in the middle row is draw 3 alone, which any small change mends; without it
0.35 m becomes 0.37 m. From a wrong start, matches agree with the estimate.

Nor does the fit tell a false place from the right one well enough to act on. Every 5 s
of three recorded runs (Shibuya draws 1 and 3, Nishi-Shinjuku draw 1) the scan was matched
from 49 starts up to 1.5 m either way of the truth:

| | Shibuya | Nishi-Shinjuku |
|------|------|------|
| Match more than 0.7 m off, started from the truth | 7-8 % | 8 % |
| started 1 m off | 36-37 % | 26 % |
| The best right end fits better than the best false one, one scan | 55-61 % | 80 % |
| Right start fits better than one held 1 m or more off, over 30 s | 88-91 % | 98 % |
| Of five starts 1 m apart, taking the best fit: off by more than 0.7 m, from the truth | 25-28 % | |

So trying several starts per scan makes a good estimate worse. Over time the evidence
does grow, but eight places around the estimate are eight chances for a wrong one to win:
moving to the best of them after 30 s if it fits 0.01 better would mend 34 % of the
estimates that are 1-1.5 m off in Shibuya and spoil 16 % of the good ones, which are far
more common; asking for 0.03 over 60 s spoils none and mends 7 %. How far the ends of
several starts scatter hardly warns either (AUC 0.52-0.65). None of this was built. What
is ambiguous is the map, 30 % of a scan on it: a map nearer to today's street is what is
left to try.

### An honest claim (`--lasting-errors`)

With `--realistic` the truth still lay outside the claimed 99.7 % ellipse several per
cent of the time. In eight recorded passes, replayed, that comes from two things. A few
RTK solutions in a row, each some 0.5 m off the same way, are fused as fresh evidence, and the
claim shrinks to 0.15 m. And a match begun at the estimate keeps part of its error:
about 0.3 of it on average, nearly all of it (0.96) from more than 1 m off, where it
confirms the wrong place.

Telling the filter that RTK errors last (`--gnss-error 0.2,5`) made the claim honest on most
passes but the error larger on nearly all of them, and in the worst pass, with hardly any
RTK, both got worse. So the filter stays as it is, and a second covariance follows what it
does, gain by gain, with errors that last (`rne_slam::LastingErrors`): 0.3 m of RTK over
5 s, the map's shift over 75 m, a match's own 0.18 m and its walls' part over 12 m, and 0.3
of the estimate's error kept by each match. Only the claim changes, not the way the robot
goes; its own decisions (when to stop, which match to take) still use the filter's.

The time outside the ellipse, before and after:

| | RMSE | Claimed (before, after) | Outside (before, after) |
|------|------|------|------|
| Replay, Shibuya | 0.34 m | 0.30, 0.47 m | 1, 0 % |
| Replay, Nishi-Shinjuku, hardly any RTK | 0.62 m | 0.36, 0.60 m | 9, 0 % |
| Run, Shibuya, draw 1 | 0.48 m | - , 0.45 m | 8, 0 % |
| Run, Shibuya, draw 2 | 0.61 m | - , 0.50 m | 20, 9 % |
| Run, Nishi-Shinjuku, draw 1 | 0.31 m | - , 0.44 m | 1, 0 % |
| Run, Nishi-Shinjuku, draw 2 | 0.45 m | - , 0.43 m | 9, 1 % |
| Run, Central Park, draw 1 | 0.33 m | - , 0.38 m | 7, 0 % |
| Run, Central Park, draw 2 | 0.22 m | - , 0.37 m | 1, 0 % |
| Run, Shibuya, draw 1, one pass learnt | 0.31 m | - , 0.35 m | 1, 0 % |
| Run, Shibuya, draw 2, one pass learnt | 0.39 m | - , 0.35 m | 4, 0 % |
| Run, Nishi-Shinjuku, draw 1, one pass learnt | 0.26 m | - , 0.34 m | 4, 0 % |

The RMSE is the same before and after in each. The two replays are of passes the errors
above were chosen on; the nine runs are not. Over the six without a learnt map the share
falls from 8 to 2 %.

What is left is Shibuya's second draw. For some 150 s near its end no RTK solution is
taken, the matches confirm an estimate 0.9 to 1.3 m off, and the claim, which has them keep
0.3 of the error, stays too small. A replay of the same recording takes one solution
there and is outside 0 % of the time (0.34 m RMSE), so the run hangs on little. The errors
were not changed to suit it.

Not run with it: four passes learnt, and the other three runs with one. The shares outside
in the other tables of `--realistic` are from before.

### Shadow matching on the drive (`--shadow-matching`)

Which satellites a street hides depends on where across it the antenna
is, so the pattern of strong and lost signals says where it is: shadow
matching (Groves 2011; Wang, Groves and Ziebart 2013). For each candidate
on a 1 m grid within 20 m of a prior, `shadow.rs` asks PLATEAU which
satellites are in line of sight and scores how well that explains which
ones the receiver tracks at 40 dB-Hz or more (a satellite in line of
sight is that strong with probability 0.7, one hidden 0.03, rounded from
the table above, so in-sample); candidates under a roof are left out. A
window of epochs is scored together, each candidate moved along by the
car's own displacement (standing in for odometry), and the estimate is
the posterior mean, flat over the grid or with the prior's own spread.
Every 5 s of the drive while the car moves (252 epochs), from a prior off
by up to 10 m each way, against the reference (median / 68 % / 95 %):

```bash
cargo run --release -p plateau_gnss_navigation --example 152_plateau_gnss_navigation -- --shadow-matching target/urbannav/shinjuku_sky.csv
```

| Signals | Window | Across the street | Along it |
|---------|--------|-------------------|----------|
| (the prior) | | 4.2 / 6.0 / 10.3 m | 4.1 / 6.1 / 10.0 m |
| u-blox F9P | 1 s | 3.8 / 6.1 / 14.2 m | 4.4 / 6.9 / 15.8 m |
| u-blox F9P | 1 s, with the prior | 2.6 / 4.3 / 9.1 m | 3.5 / 4.8 / 10.4 m |
| u-blox F9P | 5 s, with the prior | 2.3 / 4.3 / 15.0 m | 2.3 / 4.3 / 13.7 m |
| u-blox F9P | 10 s | 2.2 / 3.7 / 20.0 m | 2.4 / 4.7 / 17.1 m |
| u-blox F9P | 10 s, with the prior | 1.8 / 2.9 / 18.4 m | 2.0 / 3.0 / 11.8 m |
| simulated receiver | 1 s, with the prior | 2.1 / 4.0 / 8.8 m | 3.2 / 5.1 / 9.7 m |
| simulated receiver | 10 s, with the prior | 1.1 / 2.3 / 8.8 m | 1.0 / 1.9 / 11.5 m |

One epoch alone hardly beats the prior: the true position scores in the
top 8 % of the candidates (median), but tens of others score as well.
Ten seconds of the drive narrow it to about 2 m, across the street and,
as the car passes side streets and gaps, along it too; the prior keeps
most epochs from jumping to a look-alike, though one in twenty still
lands 12-18 m off. The simulated receiver at the same places does
better (1.1 m against 1.8 m, and no 18 m tail): its signals follow the
model's line of sight more closely than the street's do, so a shadow
matcher tuned on the simulation would expect too much of the real one.
A couple of metres is no help to the robot while RTK or the LiDAR map
hold it to decimetres; where it could help is finding the robot again
after both are lost, which the example does not try yet.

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
| **Park** (`--area park`, before its OSM scenery): through Shinjuku Central Park and back | 0.21 m (3.0 m) | 29 m (109 m) |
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

`--weather crowd|rain|rush|street` (`street`: rush hour without the
scramble crossing, which only Shibuya has) runs the main configuration in the conditions
of `--conditions` (60 pedestrians; them in rain; rush hour with 150
pedestrians, a scramble crossing and 40 vehicles), so that they can be
combined with `--lidar3d` and `--lidarloc` (results above); `fog` and
`snow` put the 60 in dense fog or falling snow (see below).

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
| Shibuya, with GNSS | 0.01 m (0.06 m) | 0.05 m (0.11 m) |
| Shibuya, without GNSS | 0.00 m (0.04 m) | 0.05 m (0.09 m) |
| Nishi-Shinjuku, with GNSS | 0.01 m (0.25 m) | 0.04 m (0.10 m) |
| Nishi-Shinjuku, without GNSS | 0.01 m (0.25 m) | 0.04 m (0.09 m) |
| Suburb, with GNSS | 0.00 m (0.11 m) | 0.04 m (0.21 m) |
| Suburb, without GNSS | 25 m (74 m) | 2.3 m (7.9 m) |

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

### Hedges, fences and trees from OpenStreetMap (`--no-osm-scenery` to leave out)

PLATEAU LOD2 has buildings, roads and bridges; the 2020 Tokyo data has no
vegetation, and its city furniture is two objects by Shinjuku station.
The open stretch in Nishi-Shinjuku where both localizers drift (see the
navigation section) is a wide junction among the towers, but
OpenStreetMap has a 211 m hedge 14 m from it and street trees beside it.
Shibuya and Nishi-Shinjuku read an OSM extract of the route (by default;
`--no-osm-scenery` leaves it out) and add, within 40 m
of it, hedges (`barrier=hedge`, 1.0 m tall, 0.8 m wide), fences (1.2 m,
0.1 m thick), low walls (1.0 m, 0.25 m) and tree trunks (`natural=tree`,
0.4 m, 3 m tall), for the sensors and the prior map alike; nothing within
1.5 m of the route. Fetch the extracts once:

```bash
python3 scripts/fetch_open_geodata.py osm --bbox 139.6983,35.6589,139.7019,35.6618  # Shibuya
python3 scripts/fetch_open_geodata.py osm --bbox 139.6937,35.6887,139.6977,35.6927  # Nishi-Shinjuku
python3 scripts/fetch_open_geodata.py osm --bbox 139.6888,35.6870,139.6925,35.6920  # Central Park
```

Nishi-Shinjuku gets 2,090 m of hedges, 169 m of fences and walls and 33
trees; central Shibuya 20 m of fences and 13 trees. Three seeds (RMSE
median / worst, max error), on 2026-12-03; "as surveyed" is the hedges
on the run exactly as in the map, "as they grow" the model below:

| Area | Condition | Localizer | Without | As surveyed | As they grow |
|------|-----------|-----------|---------|-------------|--------------|
| Shibuya | clear | hybrid | 0.04 / 0.05 m, 0.5 m | 0.04 / 0.05 m, 0.5 m | |
| Shibuya | clear | factor graph | 0.03 / 0.03 m, 0.1 m | 0.03 / 0.03 m, 0.1 m | |
| Nishi-Shinjuku | clear | hybrid | 0.23 / 0.25 m, 2.0 m | 0.03 / 0.03 m, 0.5 m | 0.06 / 0.06 m, 0.6 m |
| Nishi-Shinjuku | clear | factor graph | 0.25 / 0.29 m, 2.5 m | 0.02 / 0.02 m, 0.1 m | 0.04 / 0.04 m, 0.2 m |
| Nishi-Shinjuku | crowd | hybrid | 0.17 / 0.26 m, 2.1 m | | 0.06 / 0.06 m, 0.6 m |
| Nishi-Shinjuku | crowd | factor graph | 0.21 / 0.39 m, 3.0 m | | 0.04 / 0.04 m, 0.2 m |

The hedges at scan height are what the planar LiDAR was missing in
Nishi-Shinjuku: with them the junction no longer lets the heading drift
carry the estimate across the street, and the factor graph is as good
there as in Shibuya. Those rows had the map exactly as the simulation,
which flatters it. A prior map is a survey: it has the hedges where they
are (OSM's own metre or two of error moves the simulated world, not the
map against it), but as they were. On the run each hedge piece is now up
to 30 % narrower or wider than surveyed (trimmed or grown, fixed per
piece), and its leaves let the beams in: a beam returns from 0.3 m inside
on average and passes through a 0.8 m hedge about one time in fourteen.
That costs a few centimetres (the estimate follows the leaves a little),
but most of the gain stays: a fifth of the error without the hedges, and
the 2-3 m excursions at the open junction are gone, in a crowd as well.
Shibuya's route has no hedges, so the model changes nothing there.

All of that assumes the robot's map has the hedges where they stand, as
a mapping run of its own would. A map taken from OpenStreetMap itself
does not: `--osm-survey-error <m>` moves each OSM way and tree in the
prior map (not in the world the sensors see) by a 2D Gaussian error of
that 1-sigma per axis, fixed per way, and leaves the buildings alone.
Nishi-Shinjuku, three seeds, on 2026-12-04 (goal reached, RMSE median /
worst, max error):

| Condition | Localizer | Exact (default) | 1 m (about 1.25 m on average) | 2 m |
|-----------|-----------|-----------------|-------------------------------|-----|
| clear | hybrid | 3/3, 0.06 / 0.06 m, 0.6 m | 2/3, 1.11 / 1.84 m, 4.2 m | 0/3, 2.36 / 2.37 m, 3.1 m |
| clear | factor graph | 3/3, 0.04 / 0.04 m, 0.2 m | 1/3, 1.81 / 1.85 m, 2.3 m | 0/3, 2.34 / 2.36 m, 3.1 m |
| crowd | hybrid | 3/3, 0.06 / 0.06 m, 0.6 m | 2/3, 0.91 / 1.82 m, 3.3 m | 0/3, 2.36 / 2.38 m, 3.3 m |
| crowd | factor graph | 3/3, 0.04 / 0.04 m, 0.2 m | 0/3, 1.80 / 1.85 m, 2.7 m | 0/3, 2.35 / 2.35 m, 2.8 m |

A metre of map error is enough to undo the hedges' gain and more. The
scans match the hedges as mapped, the estimate follows them 1-3 m off,
and the robot, steering by that estimate, walks into something beside
the route: every failed run stands with an obstacle 0.1-0.4 m ahead
(no dead reckoning, no safety stop) at the same spot, 591 m along the
route with 1 m and 446 m with 2 m, waiting there for the rest of the
32 minutes. The runs that reach the goal are at 0.7-1.1 m RMSE, worse
than without the hedges at all (0.17-0.25 m). Where the robot stands
and what it walks into was not traced further. So OSM is good for
building the simulated world, but not as the robot's map: a LiDAR prior
map needs the robot's own survey, or the localizer has to trust such
features less than the buildings. The default stays the exact survey.

The second remedy is `--osm-map-sigma <m>`: the prior map marks the OSM
objects a little less surely than the buildings (occupancy 0.66 against
0.70 and up, both still obstacles for the planner and the avoidance
layer), and the localizers' likelihood field widens their part to
`√(0.2² + σ²)` m with the same peak
(`LikelihoodConfig::uncertain_position_sigma_m`), so a hedge scores the
scan points near it without dragging the pose onto where the map put it.
Nishi-Shinjuku with `--osm-map-sigma 1`, on 2026-12-04 (clear: two seeds,
crowd: three):

| Condition | Localizer | Exact map | 1 m map error |
|-----------|-----------|-----------|---------------|
| clear | hybrid | 2/2, 0.11 / 0.11 m, 1.1 m | 2/2, 0.52 / 0.52 m, 2.2 m |
| clear | factor graph | 2/2, 0.10 / 0.10 m, 0.7 m | 2/2, 0.48 / 0.48 m, 1.9 m |
| crowd | hybrid | 3/3, 0.10 / 0.11 m, 0.8 m | 3/3, 0.51 / 0.55 m, 2.2 m |
| crowd | factor graph | 3/3, 0.10 / 0.11 m, 0.8 m | 3/3, 0.48 / 0.48 m, 2.0 m |

Every run reaches the goal with a metre of map error, against one to two
of three without it, and none dead-reckons or stops. It is not free: with
an exact map the error rises from 0.04-0.06 m to 0.10 m, and with the
erroneous one it stays at about 0.5 m, still worse than leaving the
hedges out of the map (0.17-0.25 m). A first try that also lowered the
widened field's peak by `σ / √(σ² + σ_map²)`, as a Gaussian position
would, lost every run, exact map included: the scans along the hedges
scored too low for their matches to be accepted, and the localizers
dead-reckoned for up to 20 minutes. The default stays 0 (the map taken
as exact).

The robot can also fix the map itself, as a mapping pass would:
`--osm-remap` drives the route once on the OSM map, keeps the scan points
that fall within 2.5 m of a mapped OSM object and clear of the buildings
(placed by the pose the localizer estimated), moves each OSM way and tree
as a whole onto them (translation only, the mean offset through gates
narrowing from 2.5 to 0.5 m, objects with fewer than 20 points left
alone: `remap.rs`), and drives again on the corrected map; that second
run is the one reported. Nishi-Shinjuku, 1 m survey error,
`--osm-map-sigma 1`, two seeds, on 2026-12-04:

| Condition | Localizer | First run (OSM map) | Second run (corrected map) |
|-----------|-----------|---------------------|----------------------------|
| clear | hybrid | 0.48-0.52 m, 2.2 m | 2/2, 0.28 / 0.33 m, 1.5 m |
| clear | factor graph | 0.48 m, 1.9 m | 2/2, 0.28 / 0.29 m, 1.3 m |
| crowd | hybrid | 0.50-0.55 m, 2.1 m | 2/2, 0.32 / 0.33 m, 1.7 m |
| crowd | factor graph | 0.47-0.48 m, 1.9 m | 2/2, 0.29 / 0.29 m, 1.6 m |

The fit moves about 595 of the 632 OSM objects, and their error falls
from 1.56 m RMS to 0.90 m (across the pieces, what a scan of a straight
hedge can see, from 1.09 m to 0.64 m), the error a mapping run on a
0.5 m estimate can reach; the RMS counts every object within 40 m of the
route, seen well or not. The second run's error falls by about 40 %,
crowd or not, but stays above leaving the hedges out of the map
(0.17-0.25 m). Trusting the corrected map more on the second run does not
help: `--osm-remap-sigma 0.5` gives 0.31-0.37 m and 0.3 gives
0.33-0.39 m (clear), so the default keeps `--osm-map-sigma`.

Driving again helps more: `--osm-remap-passes <n>` repeats the mapping
run on the map the run before corrected, and the better each run's pose,
the better the map it leaves. Seed 0, three passes, on 2026-12-04 (RMSE
of mapping runs 1, 2 and 3, then of the reported run; the map's error
RMS after each pass):

| Condition | Localizer | Runs 1 / 2 / 3 / reported | Map error after passes 1 / 2 / 3 |
|-----------|-----------|---------------------------|----------------------------------|
| clear | hybrid | 0.48 / 0.28 / 0.23 / 0.20 m | 0.88 / 0.79 / 0.75 m |
| clear | factor graph | 0.48 / 0.29 / 0.23 / 0.21 m | 0.90 / 0.80 / 0.76 m |
| crowd | hybrid | 0.55 / 0.33 / 0.26 / 0.21 m | 0.90 / 0.81 / 0.77 m |
| crowd | factor graph | 0.47 / 0.29 / 0.23 / 0.21 m | 0.88 / 0.79 / 0.74 m |

After three passes the error is where leaving the hedges out of the map
puts it (0.17-0.25 m) and every max is down to 0.9-1.3 m; each pass
gains less than the one before (the map's error across the pieces goes
0.63, 0.57, 0.55 m), so the hedges' own gain with an exact map
(0.04-0.06 m) is not reached this way. What keeps the map's error at
0.75 m was not traced; the RMS counts objects seen poorly or not at all,
and the leaves let the beams in 0.3 m, which the fit takes for the
hedge's face.

Shibuya does not need any of it. Its route has 20 m of fences and walls
and 13 trees from OSM and no hedges, between buildings on both sides, so
the buildings carry the match: with 1 m of survey error and nothing done
about it the error stays 0.04 m RMSE (max 0.13 m factor graph, 0.33 m
hybrid; seed 0, clear, on 2026-12-04), and with `--osm-map-sigma 1` and
three remap passes it stays there too (0.03-0.04 m) while the map's 18
objects come from 1.82 m to 1.14 m off. A map from OpenStreetMap only
matters where the OSM objects are much of what the LiDAR sees, as along
Nishi-Shinjuku's hedged plazas.

Shinjuku Central Park (`--area park`) is such a place: since 2026-12-04
it has its OSM scenery too, 1160 m of hedges, 225 m of fences and walls
and 3 trees within 40 m of its 1022 m route, where the middle of the park
has no building in the LiDAR's reach. Three seeds, clear, planar LiDAR,
on 2026-12-04/05 (RMSE median / worst; every run reaches the goal):

| Map | Factor graph | Hybrid |
|-----|--------------|--------|
| No OSM scenery (`--no-osm-scenery`) | 0.53 / 0.63 m | 1.90 / 2.78 m (max 20 m) |
| OSM, exact | 0.26 / 0.36 m | 0.41 / 0.92 m |
| OSM, 1 m survey error | 0.75 / 0.91 m | 0.89 / 0.98 m |
| same, `--osm-map-sigma 1` (mapping run 1) | 0.72 / 0.92 m | 0.86 / 1.16 m |
| same, after three remap passes | 0.53 / 0.63 m | 0.61 / 1.21 m |

The hedges matter more here than in Nishi-Shinjuku: with an exact map
they halve the factor graph's error and take the hybrid's from 1.9 m to
0.4 m (without them it wanders up to 20 m off and once took 1524 s).
A metre of map error takes the factor graph to worse than no hedges at
all (0.75 m against 0.53 m) and leaves the hybrid at 0.9 m. Three remap
passes bring the factor graph back to where it is without hedges
(0.53 m), not to the exact map's 0.26 m, and the hybrid to 0.61 m, still
better than without hedges, though one seed of three stays at 1.21 m.
The map's error stalls at 0.8 m RMS after the second pass (0.6 m across
the pieces), as in Nishi-Shinjuku, and here that is too much to gain
from the hedges: the park is where the robot leans on them most, and
where a map surveyed better than OSM would pay off.

How far off OpenStreetMap really is can be measured: Tokyo publishes
its 23 wards as an airborne laser point cloud (2023 survey, CC BY 4.0;
`fetch_open_geodata.py tokyopc`, read by `rne_opendata::pointcloud`), a
survey of what stands there independent of both maps. `--pointcloud-survey`
reads the sheets around the route, takes the returns 0.15-1.2 m above the
ground (the planar LiDAR's and the hedges' height; ground from the
cloud's own ground class), and moves each OSM object onto them as
`--osm-remap` moves it onto a run's scans. On 2026-12-07:

| Area | Hedges: off (RMS / median / 90 %) | across them | Fences | Trees fitted |
|------|-----------------------------------|-------------|--------|--------------|
| Nishi-Shinjuku | 554 of 554: 1.03 / 0.57 / 1.67 m | 0.72 / 0.28 / 1.33 m | 43 of 45: 0.80 / 0.34 / 1.37 m | 4 of 33 (trunks under the canopy) |
| Central Park | 304 of 304: 1.62 / 1.00 / 2.59 m | 1.28 / 0.77 / 2.24 m | 51 of 51: 1.06 / 0.72 / 1.78 m | 0 of 3 |

So the 1 m (per axis) assumed above is about right for Nishi-Shinjuku's
plazas and optimistic for the park, where half the hedges are a metre or
more off and a tenth over 2.5 m (the fit's reach, so those are counted
short). The fit moves by whatever stands low near an object (planters,
bicycles, parked cars as well as the hedge), so single objects can be
wrong; the distribution is the point. PLATEAU's buildings, compared the
same way with the cloud's roofs (cells whose returns 3 m up are mostly
single, as roofs give and leaves do not), line up as they are: the best
shift within 3 m is half a cell (0.5 m) or none, overlap 0.58 in
Nishi-Shinjuku and 0.30 in the park (eaves, walkways and the park's
pavilions differ from footprints), which also checks the plane-coordinate
conversion.

With those measurements the map's error need not be assumed:
`--osm-real-world` puts each OSM object in the world where the point
cloud fit puts it, and leaves the prior map at OSM's (objects that would
then stand within 1.5 m of the route, which is drawn through PLATEAU's
streets and not round the real hedges, stay where OSM has them: 19 of
632 in Nishi-Shinjuku, 2 of 369 in the park; without that the robot
walked into one once the map was good). Clear, on 2026-12-07 (RMSE;
three seeds for the OSM map as published, seed 0 with three remap
passes, `--osm-map-sigma 1`):

| Area | Localizer | Exact map (above) | Real error, OSM map | same, `--osm-map-sigma 1` | after three remap passes |
|------|-----------|-------------------|---------------------|---------------------------|--------------------------|
| Nishi-Shinjuku | factor graph | 0.04 m | 0.24-0.27 m (max 1.5 m) | 0.19 m | 0.15 m |
| Nishi-Shinjuku | hybrid | 0.06 m | 0.26-0.27 m (max 1.6 m) | 0.21 m | 0.15 m |
| Central Park | factor graph | 0.26 m (median) | 1.04-1.31 m (max 3.9 m) | 1.78 m (max 8.4 m) | 0.66 m |
| Central Park | hybrid | 0.41 m (median) | 1.12-1.25 m, and one run of three stuck against a hedge for 20 minutes | 1.10 m | 0.84 m |

The real error is kinder than the assumed one in Nishi-Shinjuku (0.98 m
RMS from OSM, but half the hedges are within 0.6 m and few far out):
the OSM map as published gives 0.24-0.27 m where the assumed 1 m gave
0.48 m and lost runs, and the remap passes bring it to 0.15 m. In the
park it is harsher (1.56 m RMS): the published map costs a metre of
error, more than leaving the hedges out (0.53 m), one hybrid run of
three ends against a hedge, and three remap passes recover only half
(the map's error stays 0.97 m RMS). Treating the OSM objects as
uncertain without remapping does not help there (1.78 m on seed 0).

Why the map's error stalls was traced on 2026-12-06/07 (factor graph,
clear, seed 0, two passes) by placing the kept scan points by the true
pose instead of the estimate. The fences and trees then come out almost
exact (0.04-0.06 m across the fences, against 0.2-0.5 m placed by the
estimate), so for them the rest is the estimate's own error, written
into the map. The hedges did not (0.35-0.38 m across even from the true
pose): the fit pulled the points that came back from inside the leaves
onto the face, pushing each hedge away from the robot by about the
beams' 0.3 m depth. It now leaves points inside an object alone and
moves the object by the points outside it only (`remap.rs`), which takes
the hedges to 0.13-0.15 m across from the true pose. Placed by the
estimate, as the robot has to, the gain is smaller (the hedges' error
across goes 0.63 to 0.48 m in Nishi-Shinjuku and 0.62 to 0.56 m in the
park after two passes; the run on that map 0.23 to 0.21 m and 0.57 to
0.52 m), and the tables above are from before the change. What is left
is mostly the estimate's error: with the true pose the run on the
remapped map is 0.12-0.13 m in Nishi-Shinjuku and 0.37-0.38 m in the
park.

The point cloud can also be the world itself. With `--pointcloud-world`
the planar LiDAR sees PLATEAU's buildings and whatever the cloud has
0.15-1.6 m above its ground, in 0.2 m cells (a cell counts when its 3×3
neighbourhood has at least three returns, so single strays stay out),
in place of the OSM boxes and the synthetic poles: the real hedges with
their gaps, planters, bollards, parked bicycles and cars, benches and
tree trunks. Cells within 1.0 m of the route are cleared, because the
route is drawn through PLATEAU's streets and not round what stands on
them (3918 cells in Nishi-Shinjuku). The prior map is as before
(PLATEAU, plus OSM's objects unless `--no-osm-scenery`). Clear, three
seeds each, on 2026-12-07 (RMSE, all runs reached the goal):

| Area | Localizer | Map: PLATEAU + OSM | Map: PLATEAU only |
|------|-----------|--------------------|-------------------|
| Nishi-Shinjuku | factor graph | 0.31 / 0.42 / 0.64 m | 0.26 / 0.15 / 0.26 m |
| Nishi-Shinjuku | hybrid | 1.54 / 1.26 / 1.36 m (max 9.1 m) | 0.21 / 0.26 / 0.37 m |
| Central Park | factor graph | 0.75 / 0.52 / 0.51 m | 0.55 / 0.64 / 0.46 m |
| Central Park | hybrid | 1.69 / 2.95 / 0.77 m (max 12.7 m) | 0.93 / 2.05 / 0.65 m (max 13.9 m) |

Against the real street, OSM's hedges in the map do harm rather than
good: in Nishi-Shinjuku the hybrid, which leans on the LiDAR for almost
the whole walk, goes from 0.2-0.4 m with buildings only to 1.3-1.5 m
with them, and the factor graph from 0.15-0.26 m to 0.31-0.64 m. A box
0.8 m wide where the scan sees leaves, gaps and the planters beside them
matches worse than nothing, which the OSM-box world above could not
show, since there the world was made of the same boxes. In the park the
hybrid loses its way either way: with the trees unmapped LiDAR loses the
robot, it dead reckons for 90-500 s (one walk 368 s at once) and stops
6-7 times waiting to be localized again (see below), where in the
OSM-box world it did not stop at all; the factor graph keeps to GNSS there (LiDAR for 11-28 s of 930 s) and
is near its error in the box world (0.46-0.75 m). So with the real
world as the test, the map to use is PLATEAU's buildings alone, or a map
built from the point cloud, not OSM's objects.

`--pointcloud-map` (which implies `--pointcloud-world`) tries the last:
the map is PLATEAU's buildings and the cloud's low cells as the world
has them, but only from pulses that came back once, as walls, planters,
bollards and cars return them; leaves let the beam through and return
it several times. Those cells (2544 of 5635 m² in Nishi-Shinjuku, 1372
of 5084 m² in the park) are not the world's own cells, since leaves at
the edge of a solid cell are not in the map. Clear, three seeds, on
2026-12-07 (RMSE; the PLATEAU-only column repeats the table above):

| Area | Localizer | PLATEAU only | + every low cell of the cloud (the world's own) | + its single returns (`--pointcloud-map`) |
|------|-----------|--------------|------------------------------------------------|------------------------------------------|
| Nishi-Shinjuku | factor graph | 0.26 / 0.15 / 0.26 m | 0.44 / 0.32 / 0.20 m | 0.19 / 0.15 / 0.18 m |
| Nishi-Shinjuku | hybrid | 0.21 / 0.26 / 0.37 m | 0.29 / 0.30 / 0.29 m | 0.20 / 0.39 / 0.22 m |
| Central Park | factor graph | 0.55 / 0.64 / 0.46 m | 1.43 / 4.29 / 0.90 m | 0.91 / 0.75 / 0.79 m |
| Central Park | hybrid | 0.93 / 2.05 / 0.65 m | 2.37 / 4.65 m, and one run of three short of the goal (9.6 m) | 1.13 / 2.12 / 1.39 m |

Even the world's own cells as the map make things worse, so the map's
accuracy is not what limits it. Traced (park, seed 1, factor graph), the
scan matches 20-35 s in pull the estimate 3-4 m off where the path runs
between shrubs, and it stays 5-9 m off for a minute and a half before
GNSS brings it back. With the shrubs in the map every scan point lies
near something, so a shifted scan scores about as well as the true one;
with buildings alone the scan's returns from the shrubs are left out as
unmapped (as pedestrians are), and what is left, the buildings, fixes the
pose. Keeping only the single returns fixes most of that (4.29 to
0.75 m) and in Nishi-Shinjuku makes the factor graph a little better
than buildings alone (0.15-0.19 m), but in the park it is still worse
than buildings alone. There the hybrid's trouble is the same with every
map: 5-12 safety stops a walk and minutes of dead reckoning.

Those stops are not at obstacles (it waited for none): they are the
safety rule's, which stops the robot after 3 s of dead reckoning with
more than a metre of uncertainty until it is localized again. In the
park little that is mapped is in reach, so LiDAR loses the robot, and
GNSS took over from dead reckoning only after a streak of RTK fixed
solutions, which come a fifth of the time there (floats three fifths);
the robot stood for up to 213 s waiting. Two changes to the hybrid
localizer (`rne_slam`, both off by default and on in this example since
2026-12-10): `dead_reckoning_enter_min_kind` lets a streak of floats that
pass the gate take over from dead reckoning, and
`lidar_lost_search_gnss_check_s` makes a lost robot's 25 m search land
where the latest float or fixed solution, carried forward by odometry,
puts it. Without the second, one walk's wide search found the same street
22 m back (score 0.95) and followed it for half a minute, 34 m off.
Hybrid, clear, `--pointcloud-world --no-osm-scenery`, on 2026-12-10:

| Area | Before (RMSE; time; longest dead reckoning) | Floats take over | + the search checked against RTK |
|------|---------------------------------------------|------------------|----------------------------------|
| Central Park | 0.93 / 2.05 / 0.65 m; 1286 / 1122 / 1129 s; up to 213 s | 0.66 / 6.01 / 0.44 m (one walk 34 m off) | 0.66 / 0.76 / 0.44 m; 1024 / 1028 / 1007 s; up to 30 s |
| Nishi-Shinjuku | 0.21 / 0.26 / 0.37 m | 0.21 / 0.26 / 0.34 m | 0.21 / 0.26 / 0.34 m |

In the OSM-box world the robot never dead reckons long enough for
either to act, and the hybrid's runs there are the same to the
centimetre (checked on three seeds in each area).

With `--lidar3d` the 3D LiDAR sees the point cloud as well: PLATEAU's
buildings, plus the cloud's returns in 0.3 m voxels (a voxel counts when
its 3×3×3 neighbourhood has three returns; a column with something below
1.6 m is filled down to the ground, since the airborne cloud sees the
tops of hedges and cars and not their sides). Low voxels within 1.0 m of
the route are cleared, and canopies above 2.5 m are kept, so the beams
pass under the trees and hit their crowns (1.5 million voxels in the
park, 1.1 million in Nishi-Shinjuku). The map is either PLATEAU alone,
or (`--pointcloud-map`) PLATEAU plus the surface of voxels built from
every other return on a grid shifted by half a voxel. That is a survey
of the same day with a different sampling, so it shows what an
up-to-date map gives, not what an old one does. Clear, three seeds, on
2026-12-10 (RMSE; the OSM-box world with its own map for reference):

| Area | Localizer | OSM-box world | Point-cloud world, PLATEAU-only map | Point-cloud world, `--pointcloud-map` |
|------|-----------|---------------|-------------------------------------|----------------------------------------|
| Nishi-Shinjuku | factor graph | 0.00 / 0.00 / 0.00 m | | 0.03 / 0.03 / 0.03 m (max 0.14 m) |
| Nishi-Shinjuku | hybrid | 0.00 / 0.00 / 0.00 m | lost: stands still from 60 s (seed 0) | 0.03 / 0.03 / 0.03 m (max 0.18 m) |
| Central Park | factor graph | 1.68 / 0.76 / 0.99 m | | 0.04 / 0.04 / 0.04 m (max 0.22 m) |
| Central Park | hybrid | 0.34 / 0.57 / 0.15 m | lost: 40 m off, then stands still (seed 0) | 0.05 / 0.05 / 0.05 m (max 0.44 m) |

With PLATEAU alone the 3D matcher never accepts a scan in the point-cloud
world: the trees, hedges and cars are most of what it sees, and less
than 60 % of the scan fits the map. The hybrid then dead reckons, the
safety rule stops it, and the search for a match every second makes
the run so slow that neither walk finished in 100 minutes (the
Nishi-Shinjuku one stood 0.15 m from the truth all that time, waiting;
the park one was 30-40 m off for a while before GNSS brought it back,
and then stood). With the cloud's own map, the scan sees what is in the map, the
hybrid stays on LiDAR for all but 1-4 s, and the error is centimetres
in both areas, ten times below the box world's in the park. The 3D
LiDAR, unlike the planar one, is not confused by the shrubs: it sees
their height, the canopies and the buildings behind them in one scan.
What this does not test is a map that differs from the world (trees
grown, cars moved, the sides and trunks the airborne cloud lacks), so
the centimetres are a bound, not a forecast; a 3D map without the
cloud's vegetation is the case that fails.

Tokyo has published one survey of the wards (2023), so an older map
cannot come from an older cloud. `--aged-map` with `--pointcloud-map`
ages the cloud's map instead, on top of what `--aged-map` does to the
mesh (2 cm noise and a warp of up to 8 cm on every point, the cloud's
too, and parked cars that have gone):

* the vegetation has grown a voxel (0.3 m) since: the outer voxels of
  whatever is mostly leaves (pulses with several returns) are not in the
  map (426 000 voxels in Nishi-Shinjuku, 773 000 in the park; a hedge one
  voxel thick is gone from it altogether);
* of the low objects standing apart, at most 6 m across and nothing above
  2.5 m (cars, bicycles, benches, planters), a third have moved since and
  are not in the map (757 of 2176 in Nishi-Shinjuku, 631 of 1791 in the
  park).

Clear, on 2026-12-10 (RMSE; seeds 0 / 1 / 2):

| Area | Localizer | OSM-box world, aged map | Point-cloud world, aged cloud map |
|------|-----------|-------------------------|-----------------------------------|
| Nishi-Shinjuku | factor graph | 0.04 / 0.04 / 0.04 m | lost: 23 / 28 / 16 m, none reached the goal |
| Nishi-Shinjuku | hybrid | 0.04 / 0.04 / 0.04 m | lost (seed 0, 15 m, 74 m walked); seeds 1 and 2 not finished in two hours |
| Central Park | factor graph | 1.58 / 1.01 / 1.45 m | 1.10 / 0.31 / 0.38 m, LiDAR used 0 s (GNSS only) |
| Central Park | hybrid | 0.27 / 0.39 / 0.22 m | 7.3 m (not reached) / 11.1 / 6.3 m, 32-34 safety stops |

Taking the two changes apart (hybrid, seed 0):

| Aged map with | Nishi-Shinjuku | Central Park |
|---------------|----------------|--------------|
| noise, warp, gone cars only | 0.05 m | 0.06 m |
| + a third of the low objects moved | 0.05 m | 0.06 m |
| + the leaves grown 0.3 m | not finished in 50 min | not finished in 50 min |

So moved cars and benches do no harm, and 0.3 m of leaves takes the
LiDAR out entirely, among Nishi-Shinjuku's towers as well. The 3D
matcher accepts a scan when 60 % of its points are within 0.2 m (twice
the Huber threshold) of a map surface. Street trees and the park's
woods are most of what a 3D scan sees, and with them 0.3 m off it falls
below that; the buildings fit as well as before but are too few. The
factor graph in the park keeps to GNSS and does well; the hybrid, which
trusts LiDAR, dead reckons and stops. The leaves were the trouble with
the PLATEAU-only map above too. A map that leaves out the vegetation,
together with an acceptance test that judges the fit on what is mapped
rather than on the whole scan, is the next thing to try.

`--leafless-map` tries it. The map leaves out every voxel that is mostly
leaves (more than half its returns from pulses with several returns),
so 200 006 voxels are left in Nishi-Shinjuku (192 826 aged) and 135 941
in the park (132 068 aged); the world keeps them. With it a match is
accepted when half the scan points that found the map (within 1 m) fit
it within 0.2 m, and at least a quarter of the whole scan does, instead
of 60 % of the whole scan. The two numbers come from one trace in
Nishi-Shinjuku, where the hybrid with a stricter first try (60 % and a
fifth) was lost on correct matches: shrubs on open ground are within
1 m of the mapped ground but not on it, and 55-65 % of the found points
fitted while the pose was 0.06 m off.

Clear, on 2026-12-10, point-cloud world (RMSE; seeds 0 / 1 / 2):

| Area | Localizer | cloud map | leafless map | aged leafless map |
|------|-----------|-----------|--------------|-------------------|
| Nishi-Shinjuku | factor graph | 0.03 / 0.03 / 0.03 m | | 0.07 / 0.07 / 0.07 m |
| Nishi-Shinjuku | hybrid | 0.03 / 0.03 / 0.03 m | 0.06 / 0.06 / 0.06 m | 0.08 / 0.08 / 0.08 m |
| Central Park | factor graph | 0.04 / 0.04 / 0.04 m | | 0.53 / 0.41 / 0.46 m |
| Central Park | hybrid | 0.05 / 0.05 / 0.05 m | 0.29 / 0.40 / 0.65 m | 0.51 / 0.33 / 0.33 m |

Every run reached the goal. Against the aged cloud map, which lost the
LiDAR in both areas, the aged leafless map keeps Nishi-Shinjuku at
centimetres on LiDAR alone and the park hybrid at a third of a metre
(it was 6-11 m). In the park the factor graph still keeps to GNSS
(LiDAR used 0-17 s). The price is the fresh map's accuracy in the park:
without the leaves the hybrid is 0.3-0.65 m, not 0.05 m, and it dead
reckons 35-47 s with up to two safety stops, because between the trees
little else is left to match. The relaxed test does not rescue the
PLATEAU-only map (`--pointcloud-world --no-osm-scenery --leafless-map`,
hybrid, seed 0): 15.9 m in the park and lost in Nishi-Shinjuku, so the
cloud's ground, walls and low objects are what the map needs; the
leaves are what it can do without.

The aged leafless map in the crowds and rain of `--conditions` (60
pedestrians; them in rain; rush hour with 150 pedestrians, a scramble
crossing and 40 vehicles), on 2026-12-10 (RMSE; seeds 0 / 1 / 2, and
the fresh cloud map, seed 0, for reference):

| Area | Localizer | Conditions | aged leafless map | cloud map |
|------|-----------|------------|-------------------|-----------|
| Nishi-Shinjuku | factor graph | crowd | 0.07 / 0.07 / 0.07 m | 0.03 m |
| Nishi-Shinjuku | factor graph | crowd + rain | 0.08 / 0.08 / 0.08 m | 0.03 m |
| Nishi-Shinjuku | factor graph | rush hour | 0.07 / 0.07 / 0.07 m | 0.03 m |
| Nishi-Shinjuku | hybrid | crowd | 0.08 / 0.08 / 0.09 m | 0.03 m |
| Nishi-Shinjuku | hybrid | crowd + rain | 0.09 / **9.80** / **25.97** m | 0.03 m |
| Nishi-Shinjuku | hybrid | rush hour | 0.09 / 0.09 / 0.09 m | 0.03 m |
| Central Park | factor graph | crowd | 0.35 / 0.47 / 0.45 m | 0.04 m |
| Central Park | factor graph | crowd + rain | 0.47 / 0.49 / 0.53 m | 0.04 m |
| Central Park | factor graph | rush hour | 0.52 / 0.48 / 0.46 m | 0.05 m |
| Central Park | hybrid | crowd | 0.50 / 0.49 / 0.41 m | 0.05 m |
| Central Park | hybrid | crowd + rain | 0.63 / 0.34 / 0.30 m | 0.08 m |
| Central Park | hybrid | rush hour | 0.60 / 0.42 / 0.46 m | 0.07 m |

Every run reached the goal. Crowds and traffic cost little: the walkers
are within 1 m of the map's ground, so they count against the fit the
way the shrubs do, but they are a small share of a 3D scan. Rain is what
breaks it, in one place: the open ground with shrubs in Nishi-Shinjuku
near (-50, 115) m, the same place that set the acceptance test's
numbers. There, with the pose 0.1-0.25 m off, 59 % of the scan found the
map in rain and 23-29 % fitted it, a ratio of 0.40-0.48 against the 0.5
the test asks; in clear weather it was 0.55-0.65. The rain's dropped
returns, threefold range noise and beams returned by drops take what
little margin the shrubs left. The hybrid then dead reckons (433 and
474 s in seeds 1 and 2), the safety rule stops it, and the search at
the wrong place does not find it again for minutes; seed 0 got through
with a 14 s gap. The fresh cloud map, which has the shrubs, is not
troubled. An acceptance test that knows the scan's noise, or one that
asks the covariance rather than a share of fitted points, is the next
thing to try for it.

Since 2026-12-10 `--leafless-map` also takes a match with less of the
scan when it agrees with the odometry: one that moves the pose at most
0.5 m from where the odometry put it (lidar_localization_ros2's seed
guard), pins the position in some direction (the covariance test above)
and has a fifth of the scan on mapped surfaces. A match that keeps the
pose where it was needs less evidence than one that moves it, and a
wrong fit near the seed costs little. Relocalizing after an outage still
asks for the stricter test. The fifth is again from the trace at
(-50, 115) m (23-29 % in rain). Rerun on 2026-12-10 (RMSE; seeds
0 / 1 / 2; before → after):

| Area | Localizer | Map, conditions | before | after |
|------|-----------|-----------------|--------|-------|
| Nishi-Shinjuku | hybrid | aged leafless, crowd + rain | 0.09 / 9.80 / 25.97 m | 0.09 / 0.09 / 0.09 m |
| Nishi-Shinjuku | factor graph | aged leafless, crowd + rain | 0.08 / 0.08 / 0.08 m | 0.07 / 0.08 / 0.08 m |
| Nishi-Shinjuku | hybrid | aged leafless, rush hour | 0.09 / 0.09 / 0.09 m | 0.09 / 0.08 / 0.08 m |
| Nishi-Shinjuku | hybrid | aged leafless, clear | 0.08 / 0.08 / 0.08 m | 0.08 / 0.08 / 0.08 m |
| Nishi-Shinjuku | factor graph | aged leafless, clear | 0.07 / 0.07 / 0.07 m | 0.07 / 0.07 / 0.07 m |
| Nishi-Shinjuku | hybrid | leafless, clear | 0.06 / 0.06 / 0.06 m | 0.06 / 0.06 / 0.06 m |
| Central Park | hybrid | aged leafless, crowd + rain | 0.63 / 0.34 / 0.30 m | 0.39 / 0.31 / 0.32 m |
| Central Park | factor graph | aged leafless, crowd + rain | 0.47 / 0.49 / 0.53 m | 0.50 / 0.40 / 0.48 m |
| Central Park | hybrid | aged leafless, rush hour | 0.60 / 0.42 / 0.46 m | 0.49 / 0.44 / 0.40 m |
| Central Park | hybrid | aged leafless, clear | 0.51 / 0.33 / 0.33 m | 0.34 / 0.32 / 0.32 m |
| Central Park | factor graph | aged leafless, clear | 0.53 / 0.41 / 0.46 m | 0.36 / 0.46 / 0.48 m |
| Central Park | hybrid | leafless, clear | 0.29 / 0.40 / 0.65 m | 0.37 / 0.32 / 0.34 m |

Every run reached the goal, and the two lost in the rain are back at
centimetres, on LiDAR all the way. Nothing got worse beyond the spread
between seeds. In the park the hybrid dead reckons 16-41 s instead of
35-72 s, and its error is a steadier third of a metre; it is still not
the fresh cloud map's 0.05 m, since between the trees the map holds
little but the ground. The park's factor graph keeps to GNSS (LiDAR
0-24 s) either way.

### Trunks under the crowns (`--trunks`)

An airborne survey sees the crowns and hardly the trunks, so the
point-cloud world's trees were crowns in the air, and a map without the
leaves had nothing of them. `--trunks` stands each tree on a trunk: a
column that is mostly leaves, with nothing under it below 2 m and
reaching 4 m, is crown; the highest crown column is a tree top, nothing
within 4 m of it another; each crown column belongs to the nearest top,
and a 0.3 m square trunk stands under the centre of the tree's columns,
from the ground into its lowest voxel. Within 1.5 m of the route none
is placed. That makes 2105 trunks in the park and 1713 in
Nishi-Shinjuku. The trunks are in the world and in the map, leafless or
not (they do not grow); an aged map has them with its noise and warp,
none moved. Clear and in rain, on 2026-12-10 (RMSE; seeds 0 / 1 / 2;
without trunks from the tables above):

| Area | Localizer | Map, conditions | without trunks | with trunks |
|------|-----------|-----------------|----------------|-------------|
| Nishi-Shinjuku | hybrid | leafless, clear | 0.06 / 0.06 / 0.06 m | 0.03 / 0.03 / 0.03 m |
| Nishi-Shinjuku | hybrid | aged leafless, clear | 0.08 / 0.08 / 0.08 m | 0.05 / 0.05 / 0.05 m |
| Nishi-Shinjuku | factor graph | aged leafless, clear | 0.07 / 0.07 / 0.07 m | 0.05 / 0.05 / 0.05 m |
| Nishi-Shinjuku | hybrid | aged leafless, crowd + rain | 0.09 / 0.09 / 0.09 m | 0.06 / 0.06 / 0.06 m |
| Central Park | hybrid | cloud map (leaves too), clear | 0.05 / 0.05 / 0.05 m | 0.02 / 0.02 / 0.03 m |
| Central Park | hybrid | leafless, clear | 0.37 / 0.32 / 0.34 m | 0.02 / 0.02 / 0.02 m |
| Central Park | hybrid | aged leafless, clear | 0.34 / 0.32 / 0.32 m | 0.05 / 0.05 / 0.05 m |
| Central Park | factor graph | aged leafless, clear | 0.36 / 0.46 / 0.48 m | 0.05 / 0.05 / 0.05 m |
| Central Park | hybrid | aged leafless, crowd + rain | 0.39 / 0.31 / 0.32 m | 0.05 / 0.05 / 0.05 m |

Every run reached the goal, and the hybrid stays on LiDAR the whole way
in both areas (no dead reckoning, no safety stop); in the park it was on
dead reckoning 16-41 s without them. A map without the leaves but with
the trunks is as good as one with the leaves, aged or not. Two cautions.
The trunks stand where the crowns say, not where the trees are, and
nothing here checks how many there are: a broad crown may stand on two,
and a tree under a hedge or a taller neighbour on none. And the map has
each trunk exactly where the world has it, but for the aging; a map
surveyed by the robot would, though one built from the airborne survey
could not, since it does not see them. Tokyo's and Shinjuku's street
tree registers (position, species and girth) would check both, and are
the next thing to bring in.

### Tokyo's street tree register (`--street-trees`)

The metropolitan government publishes its register of the trees along
its roads: position, species, height, crown width and trunk girth, tree
by tree (東京都建設局「都道の街路樹」, CC BY; Shinjuku surveyed in
2022; `python3 scripts/fetch_open_geodata.py gairoju`). It covers the
metropolitan roads only: not ward roads, the plazas around the towers or
the inside of the park (the ward counts 789 trees in it, without
positions, and OpenStreetMap maps 8). Within 45 m of the routes it lists
108 tall trees in Nishi-Shinjuku and 40 along the park's streets,
mostly zelkovas and ginkgos with a median girth of 1.44-1.57 m.

Against it, the trunks inferred from the crowns find the trees but
stand on too many:

| Area | listed tall trees with an inferred trunk within 1 / 2 / 3 m (median) | inferred trunks along the listed streets within 3 m of a listed tree |
|------|------------------------------------------------------|------------------------------------------------------|
| Nishi-Shinjuku | 29 / 70 / 94 % (1.7 m) | 26 % of 611 |
| Central Park | 5 / 52 / 98 % (2.0 m) | 15 % of 335 |

Some of the others will be trees the register leaves out (on plazas,
or medium trees), but most are crowns cut into two or three. Tops 6 or
8 m apart instead of 4 find fewer of the listed trees (80 % and 64 %
within 3 m in Nishi-Shinjuku) and are not much more often right (27 %
and 30 %), so the spacing stays (but see [How many trunks?](#how-many-trunks---tree-spacing-m) for their number). And the listed trunks are thicker:
girth 1.44-1.57 m is 0.46-0.50 m across, not 0.3 m.

`--street-trees` (which implies `--trunks`) stands the listed trees
where the register has them, their square section as wide as the
girth's diameter, up to the lowest crown voxel over them (2.5 m where
none); the inferred trunks within half a listed tree's crown (at least
2 m) of it are dropped, and the others kept: 107 listed and 1399
inferred in Nishi-Shinjuku, 40 and 1954 in the park. On 2026-12-10
(RMSE; seeds 0 / 1 / 2):

| Area | Localizer | Map, conditions | inferred trunks | with the register |
|------|-----------|-----------------|-----------------|-------------------|
| Nishi-Shinjuku | hybrid | leafless, clear | 0.03 / 0.03 / 0.03 m | 0.04 / 0.04 / 0.04 m |
| Nishi-Shinjuku | hybrid | aged leafless, clear | 0.05 / 0.05 / 0.05 m | 0.05 / 0.05 / 0.05 m |
| Nishi-Shinjuku | factor graph | aged leafless, clear | 0.05 / 0.05 / 0.05 m | 0.05 / 0.05 / 0.05 m |
| Nishi-Shinjuku | hybrid | aged leafless, crowd + rain | 0.06 / 0.06 / 0.06 m | 0.06 / 0.06 / 0.06 m |
| Central Park | hybrid | leafless, clear | 0.02 / 0.02 / 0.02 m | 0.02 / 0.03 / 0.02 m |
| Central Park | hybrid | aged leafless, clear | 0.05 / 0.05 / 0.05 m | 0.05 / 0.05 / 0.05 m |
| Central Park | factor graph | aged leafless, clear | 0.05 / 0.05 / 0.05 m | 0.05 / 0.05 / 0.05 m |
| Central Park | hybrid | aged leafless, crowd + rain | 0.05 / 0.05 / 0.05 m | 0.06 / 0.05 / 0.05 m |

The real street trees change nothing that matters: a few hundred of some
3500 trunks are replaced, all of them still in both the world and the
map. What the register cannot settle is the trunks it does not cover,
nine in ten of them, and those are the ones the park's centimetres rest
on; they stay a model.

### How many trunks? (`--tree-spacing <m>`)

The park's trunks cannot be checked tree by tree, but their number can be
calibrated where the register is complete. Near the listed streets
(within 4 m of a listed tall tree), each listed tree was paired with at
most one inferred trunk within 3 m:

| tops at least | inferred per listed tree | inferred trunks with a listed tree (precision) | listed trees with an inferred trunk (recall) |
|---------------|--------------------------|-----------------------------------------------|----------------------------------------------|
| 4 m (default) | 2.8-3.0 | 33-34 % | 94-98 % |
| 6 m | 1.41 / 1.25 | 57 / 40 % | 80 / 50 % |
| 8 m | 1.06 / 0.85 | 60 / 38 % | 63 / 32 % |

(Nishi-Shinjuku / Central Park.) The default finds the trees but stands
about three trunks on each; tops 8 m apart give about the register's
count. `--tree-spacing <m>` sets the spacing. If the park's crowns are
like its streets', 8 m is the better guess for its number of trunks,
and the accuracy depends on it (aged leafless map with the register,
RMSE; seeds 0 / 1 / 2, 2026-12-11):

| Area | Localizer, conditions | 4 m (default) | 8 m | 11 m |
|------|-----------------------|---------------|-----|------|
| Nishi-Shinjuku | hybrid, clear | 0.05 / 0.05 / 0.05 m | 0.06 / 0.06 / 0.06 m | 0.07 / 0.07 / 0.07 m |
| Nishi-Shinjuku | factor graph, clear | 0.05 / 0.05 / 0.05 m | 0.06 / 0.06 / 0.06 m | 0.06 / 0.06 / 0.06 m |
| Nishi-Shinjuku | hybrid, crowd + rain | 0.06 / 0.06 / 0.06 m | 0.07 / 0.07 / 0.07 m | 0.07 / 0.07 / 0.07 m |
| Central Park | hybrid, clear | 0.05 / 0.05 / 0.05 m | 0.10 / 0.10 / 0.11 m | 0.19 / 0.15 / 0.20 m |
| Central Park | factor graph, clear | 0.05 / 0.05 / 0.05 m | 0.09 / 0.09 / 0.09 m | 0.19 / 0.15 / 0.13 m |
| Central Park | hybrid, crowd + rain | 0.06 / 0.05 / 0.05 m | 0.12 / 0.11 / 0.12 m | 0.19 / 0.20 / 0.20 m |

Nishi-Shinjuku hardly notices: its walls carry the match. The park
does: with the register's count it is about 0.1 m, not 0.05 m, still on
the LiDAR all the way with at most one safety stop; with too few trunks
(11 m) it is 0.15-0.20 m, with up to 2.2 m errors and two safety stops.
The park's 0.05 m in the sections above assumes three trunks per crown
and is better read as an optimistic bound; 0.1 m is the estimate.

### Fog and snow (`--weather fog|snow`)

`--weather fog` and `--weather snow` put the crowd of `--weather crowd`
in dense fog or falling snow, for both LiDARs:

* the beam is attenuated both ways by the air's extinction coefficient.
  In fog it is 4.5 / visibility: Koschmieder's 3.912 / visibility
  under-predicts what LiDARs lose in fog chambers, where at 100 m
  visibility they still see an average target at about 24-31 m (Bijelic
  et al. 2018; Li et al. 2020). In snow it is half of 3.912 / visibility,
  since flakes much larger than the wavelength scatter mostly forward:
  measured in snowfall, the maximum range falls by about a fifth, not by
  Koschmieder's figure (Hahner et al. 2022; this one is an estimate, not
  a measurement). 100 m visibility in dense fog (the Japan Meteorological
  Agency's threshold for a dense-fog warning on land), 500 m in moderate
  snowfall. A target is seen when its echo is still above the threshold
  at which an average one is seen at 100 m in clear air (the rating of a
  16-beam LiDAR), with its reflectivity drawn from 0.5-1.5 times the
  average: about 28 m in the fog, 75 m (so the full 60 m) in the snow;
* the fog itself echoes back from 1.5-5 m (Bijelic et al. 2018; Heinzler
  et al. 2019), and that echo wins only when it is stronger than the
  target's: on most beams that find nothing (the sky, for the upper
  rings) and on far, dark targets, but rarely on near ones. Its
  strength, drawn per beam, is set so that at 100 m visibility it beats
  a dark target beyond about 10 m and a bright one beyond about 20 m,
  where Hahner et al.'s (2021) fog model puts the crossover;
* in snow 2 % of the beams hit a flake, 1-6 m out and mostly near the
  sensor: medium to heavy snowfall clutters 0.4-1.3 % of a scan
  (Canadian Adverse Driving Conditions dataset), within about 5 m
  (Winter Adverse Driving dataset); the 5 % of an earlier version is
  extreme snow.

The model is fitted to these published numbers, not to a measured scan
of this sensor: nobody has published what share of a 16-beam LiDAR's
beams the fog fills at exactly 100 m visibility, and the snowfall rate
behind 500 m visibility is uncertain. Aged leafless map with inferred
trunks, on 2026-12-11 (RMSE; seeds 0 / 1 / 2; in brackets the first
version of the model; the fresh cloud map, seed 0, for reference):

| Area | Localizer | fog | snow | cloud map: fog / snow |
|------|-----------|-----|------|-----------------------|
| Nishi-Shinjuku | hybrid | 0.19 / 0.11 / 0.14 m (0.07 / 0.07 / 0.07) | 0.05 / 0.05 / 0.05 m (0.06) | **lost, 74 m** (0.03) / 0.02 m |
| Nishi-Shinjuku | factor graph | 0.11 / 0.11 / 0.10 m (0.06) | 0.05 / 0.05 / 0.05 m (0.05) | |
| Central Park | hybrid | 0.14 / 0.24 / 0.12 m (0.14 / 0.07 / 0.08) | 0.05 / 0.05 / 0.05 m (0.05-0.06) | **18.9 m** (0.04) / 0.02 m |
| Central Park | factor graph | 0.10 / 0.10 / 0.09 m (0.07 / 0.07 / 0.06) | 0.05 / 0.05 / 0.05 m (0.05) | |

Snow still costs nothing: the flakes are a few percent of the scan and
near the sensor. Fog now costs more: on the leafless map with its
odometry-consistent gate, every run reached the goal on the LiDAR, but
the errors doubled and peaked at 2.5 m (Nishi-Shinjuku, seed 0) and
3.6 m (the park, seed 1). On the fresh cloud map, whose gate asks for
60 % of the whole scan on the map, the fog's echoes from the empty
beams sink every match below it: the hybrid dead reckoned, was stopped
25 times in the park and reached the goal 19 m RMSE off, and in
Nishi-Shinjuku, where GNSS cannot catch it, it drifted 86 m and never
arrived. The first model's fog (15 % of the beams, not most of the
empty ones) hid this. A real localizer would not take the fog's echoes
as they come: it would crop the points nearest the sensor or filter
out the weak, scattered returns of fog and snow, as `--weather-filter`
does (next section).

Sources: Bijelic, Gruber, Ritter, "A Benchmark for Lidar Sensors in
Fog" (IEEE IV 2018, arXiv:1912.03251); Li et al., "What Happens for a
ToF LiDAR in Fog?" (arXiv:2003.06660); Heinzler et al., "Weather
Influence and Classification with Automotive Lidar Sensors" (IEEE IV
2019, arXiv:1906.07675); Hahner et al., "Fog Simulation on Real LiDAR
Point Clouds" (ICCV 2021, arXiv:2108.05249) and "LiDAR Snowfall
Simulation" (CVPR 2022, arXiv:2203.15118); Pitropov et al., "Canadian
Adverse Driving Conditions Dataset" (arXiv:2001.10117); Kurup, Bos,
"DSOR: A Scalable Statistical Filter for Removing Falling Snow from
LiDAR Point Clouds" (WADS, arXiv:2109.07078).

### Filtering out fog and snow (`--weather-filter`)

`--weather-filter` drops the 3D scan's isolated points before it is
matched, with dynamic radius outlier removal (DROR; Charron, Phillips,
Waslander, "De-noising of Lidar Point Clouds Corrupted by Snowfall",
CRV 2018): a point stays when at least 3 others lie within 3 times the
arc between neighbouring azimuths at its range (at least 4 cm). Walls,
trunks and the ground return neighbouring beams at neighbouring ranges
and keep their points; the fog's echoes and the flakes come back at
random ranges and lose theirs.

It turned up a gap in the factor graph. The hybrid gates every match
by its Mahalanobis distance from the estimate; the graph has only a
Huber kernel. With the fog's echoes gone, matches that slide over the
park's ground and a few trunks keep enough of the scan on the map to
pass the gate, and the graph took matches 20-35 m from its estimate
with centimetre covariances: 12, 31 (never arriving) and 87 m RMSE.
The graph now takes a local match only if it stayed within 0.5 m of its
seed (lidar_localization_ros2's seed guard, as the leafless gate's
tracking already did). Without the filter no match moves that far, and
the runs without it are unchanged to the centimetre. On 2026-12-11
(RMSE; seeds 0 / 1 / 2; trunks inferred):

| Area | Localizer | Map | fog | fog, filtered |
|------|-----------|-----|-----|---------------|
| Nishi-Shinjuku | hybrid | cloud map | lost, 72-78 m | 0.08 / 0.08 / 0.07 m |
| Nishi-Shinjuku | hybrid | aged leafless | 0.19 / 0.11 / 0.14 m | 0.14 / 0.13 / 0.15 m |
| Nishi-Shinjuku | factor graph | aged leafless | 0.11 / 0.11 / 0.10 m | 0.12 / 0.12 / 0.11 m |
| Central Park | hybrid | cloud map | 18.9 / 13.8 / 14.0 m | 0.12 / 0.17 / 0.11 m |
| Central Park | hybrid | aged leafless | 0.14 / 0.24 / 0.12 m | 0.20 / 0.20 / 0.17 m |
| Central Park | factor graph | aged leafless | 0.10 / 0.10 / 0.09 m | 0.13 / 0.13 / 0.12 m |

The filter is what lets the cloud map, with its strict gate, through
the fog: from lost to under 0.2 m, on the LiDAR all the way. On the
leafless map, whose gates already let the fog through, it changes
little, and in the park it costs a few centimetres. Away from fog it
costs too, because it also drops real points that stand alone (thin
trunks, edges, far ground between the rings):

| Area | Localizer, map, conditions | unfiltered | filtered |
|------|----------------------------|------------|----------|
| Nishi-Shinjuku | hybrid, cloud map, clear (seed 0) | 0.02 m | 0.03 m |
| Nishi-Shinjuku | hybrid, cloud map, snow (seed 0) | 0.02 m | 0.03 m |
| Nishi-Shinjuku | hybrid, aged leafless, crowd + rain | 0.06 / 0.06 / 0.06 m | 0.08 / 0.08 / 0.08 m |
| Central Park | hybrid, cloud map, clear (seed 0) | 0.02 m | 0.04 m |
| Central Park | hybrid, cloud map, snow (seed 0) | 0.02 m | 0.04 m |
| Central Park | hybrid, aged leafless, crowd + rain | 0.05 / 0.05 / 0.05 m | 0.11 / 0.10 / 0.09 m |

So it is a filter for fog, not for every day: a robot would switch it on
when it knows it is in fog, as LiDARs can tell from their own scans
(Heinzler et al. 2019 classify fog and rain from a scan's echoes).

`--weather-filter auto` does that. Upward beams find little near the
sensor that stands alone, but in fog most of those that find nothing
nearer than its reach come back a few metres out, at random ranges. The
share of the upward beams that return within 6 m at a point the filter
drops is, per scan over whole runs, a median of 0.29-0.52 in fog,
0.03-0.05 in a crowd in rain and 0.01-0.03 in clear air and snow; but
rain reaches 0.21 at times and fog between towers falls to 0.10. So it
is averaged over 5 s, and the filter goes on above 0.12 and off below
0.08. On 2026-12-11 (RMSE; seeds 0 / 1 / 2; share of scans filtered):

| Area | Localizer, map, conditions | auto | filtered |
|------|----------------------------|------|----------|
| Nishi-Shinjuku | hybrid, cloud map, fog | 0.08 / 0.07 / 0.08 m | 99 % |
| Nishi-Shinjuku | hybrid, aged leafless, fog | 0.13 / 0.13 / 0.13 m | 99 % |
| Nishi-Shinjuku | factor graph, aged leafless, fog | 0.12 / 0.11 / 0.11 m | 99 % |
| Nishi-Shinjuku | hybrid, aged leafless, crowd + rain | 0.06 / 0.06 / 0.06 m | 2-4 % |
| Nishi-Shinjuku | hybrid, cloud map, clear / snow (seed 0) | 0.02 / 0.02 m | 0 % |
| Central Park | hybrid, cloud map, fog | 0.10 / 0.13 / 0.12 m | 100 % |
| Central Park | hybrid, aged leafless, fog | 0.58 / 0.66 / 0.16 m | 100 % |
| Central Park | factor graph, aged leafless, fog | 0.13 / 0.15 / 0.13 m | 100 % |
| Central Park | hybrid, aged leafless, crowd + rain | 0.06 / 0.05 / 0.05 m | 1-2 % |
| Central Park | hybrid, cloud map, clear / snow (seed 0) | 0.02 / 0.02 m | 0 % |

Clear air and snow are never filtered and come out exactly as without
the flag; in rain a few percent of the scans are, at no cost. In fog
the filter is on within seconds and stays on, and the cloud map gets
through as with `--weather-filter`. The exception is the park's hybrid
on the leafless map: the first seconds of fog unfiltered were enough to
send two of its runs on another course, with errors up to 6.7 m (seed
0) where the always-filtered runs stayed within 1.8 m. That pairing is
sensitive in fog either way (0.12-0.24 m and up to 3.6 m unfiltered);
the factor graph on the same map is not.

Traced, all three runs go wrong at the same place: the corner in the
park's south-west, about (−60, −190) m, some 715 s in. There the fog
leaves the scan the ground, a few trunks and little else, and the
matches slip back along the path, 0.5-2 m behind the robot, each with a
covariance of a few centimetres. Each slip passes the hybrid's
chi-square gate (16, against the estimate's covariance and the match's),
and they add up; the always-filtered run slipped 1.4 m there before it
recovered, the others 6-7 m. Two remedies were tried (seeds 0 / 1 / 2)
and dropped, each moving the failure to another run, as with the planar
LiDAR before: the motion check (`lidar_motion_check_scans` = 10,
2 s: 0.21 / 0.32 / 2.18 m, up to 13.9 m) and the factor graph's 0.5 m
seed guard for the hybrid's tracking (0.18 / 2.96 / 0.21 m, up to
19.3 m). What would help is an honest covariance for a scan that holds
so little; the matcher's comes from the fit's curvature and does not
know that the fog took the walls away.

`--match-spread` tries that, after Brossard, Bonnabel and Barrau ("A
New Approach to 3D ICP Covariance Estimation", RA-L 2020): the
curvature's covariance ignores where the fit would have settled from a
slightly different start. Each tracking match is run again from 0.5 m
ahead of, behind and to either side of its seed; where the scan pins
the position the five settle together, where it holds only the ground
and a few trunks they stay near where they started. Adding their
scatter to the covariance made it worse (the park's three runs 5.78 /
0.30 / 1.84 m): a wider covariance widens the hybrid's chi-square gate
as much as it lowers the match's weight. So the flag drops a match
whose five positions spread more than 0.2 m (standard deviation, along
any direction). Auto-filtered fog on the aged leafless map, 2026-12-11
(RMSE, max; seeds 0 / 1 / 2 unless noted):

| Area | Localizer, conditions | without | `--match-spread` |
|------|-----------------------|---------|------------------|
| Central Park | hybrid, fog | 0.58 / 0.66 / 0.16 m (6.7 / 6.3 / 1.1 m) | 0.18 / 0.26 / 0.18 m (1.7 / 3.6 / 1.2 m) |
| Central Park | factor graph, fog (seed 0) | 0.13 m (0.7 m) | 0.13 m (0.6 m) |
| Central Park | hybrid, clear (seed 0) | 0.05 m (0.4 m) | 0.06 m (1.6 m) |
| Central Park | hybrid, crowd + rain (seed 0) | 0.06 m (0.5 m) | 0.09 m (2.0 m) |
| Nishi-Shinjuku | hybrid, fog | 0.13 / 0.13 / 0.13 m (0.8-1.0 m) | 0.13 / 0.13 / 0.13 m (0.9-1.0 m) |
| Nishi-Shinjuku | hybrid, clear (seed 0) | 0.05 m (0.3 m) | 0.05 m (0.4 m) |

It does what it was for: the park's slips in fog stay within 1.2-3.6 m
and the runs at 0.18-0.26 m. Elsewhere it changes nothing or costs: in
the park's open stretches in clear air and in rain it drops good
matches too, and the hybrid runs on the wheels between the few it keeps,
with larger maxima. Five matches a scan also take the runs 3.5 times as
long. It stays off by default: a fix for one corner in dense fog, not
yet an honest covariance.

`--match-spread auto` applies it only while the fog detector of
`--weather-filter auto` finds fog, which is where it helps. With both
on auto (`--weather-filter auto --match-spread auto`), on 2026-12-11
(RMSE, max; seeds 0 / 1 / 2 unless noted; share of scans found foggy):

| Area | Localizer, map, conditions | RMSE | max | foggy |
|------|----------------------------|------|-----|-------|
| Central Park | hybrid, aged leafless, fog | 0.19 / 0.26 / 0.18 m | 1.4 / 3.6 / 1.2 m | 100 % |
| Central Park | factor graph, aged leafless, fog | 0.12 / 0.13 / 0.12 m | 0.5-0.8 m | 100 % |
| Central Park | hybrid, cloud map, fog (seed 0) | 0.09 m | 1.1 m | 100 % |
| Central Park | hybrid, aged leafless, crowd + rain | 0.06 / 0.05 / 0.05 m | 0.3-0.5 m | 1-2 % |
| Central Park | hybrid, aged leafless, clear (seed 0) | 0.05 m | 0.4 m | 0 % |
| Nishi-Shinjuku | hybrid, aged leafless, fog | 0.13 / 0.13 / 0.13 m | 0.9-1.0 m | 99 % |
| Nishi-Shinjuku | factor graph, aged leafless, fog (seed 0) | 0.11 m | 0.7 m | 99 % |
| Nishi-Shinjuku | hybrid, cloud map, fog (seed 0) | 0.07 m | 0.8 m | 99 % |
| Nishi-Shinjuku | hybrid, aged leafless, crowd + rain | 0.06 / 0.06 / 0.06 m | 0.4-0.5 m | 2-4 % |
| Nishi-Shinjuku | hybrid, aged leafless, clear (seed 0) | 0.05 m | 0.4 m | 0 % |

Every run reaches the goal on the LiDAR. Clear air and rain come out as
without either flag, in the same time; fog gets the filter and the
spread check, and the park's hybrid keeps within 0.18-0.26 m. Its 3.6 m
(seed 1) is 1.8 s in, while GNSS is still placing the robot, and is
there without either flag too. The fog runs take 1.3-1.8 times as
long as without the spread check.

These runs predate the dense-fog loosening of the hybrid's matches in
the next section; with it the hybrid's fog rows at 100 m read 0.15 /
0.26 / 0.22 m in the park and 0.11 m in Nishi-Shinjuku.

### Thicker and thinner fog (`--visibility <m>`)

`--visibility <m>` sets the visibility of `--weather fog` (default
100 m, the warning threshold for dense fog) or `--weather snow`
(default 500 m). Thinning the fog lets the beams reach further and
leaves fewer of them ending in the fog's own echo. For an average
target, and for beams with nothing to hit:

| Visibility | LiDAR reach | empty beams echoed by the fog |
|------------|-------------|-------------------------------|
| 50 m | 19 m | 96 % |
| 100 m | 28 m | 93 % |
| 200 m | 40 m | 86 % |
| 400 m | 54 m | 71 % |

Fog, 2026-12-11 (RMSE, max; seeds 0 / 1 / 2 for the hybrid on the
aged leafless map with both flags on auto, seed 0 otherwise). "neither"
runs without `--weather-filter` or `--match-spread`; "auto" runs with
both on auto, with the detector below; "cloud map" is the fresh cloud
map; "dense" is the share of scans the detector took as dense fog:

| Area | Visibility | hybrid, neither | hybrid, auto | factor graph, auto | cloud map, neither | cloud map, auto | dense |
|------|------------|-----------------|--------------|--------------------|--------------------|-----------------|-------|
| Central Park | 50 m | not reached (27 m) | 0.33 / 0.38 / 0.24 m (2.3 / 2.9 / 2.0 m) | 0.15 m (0.5 m) | | 0.25 m (2.3 m) | 100 % |
| Central Park | 100 m | 0.14 m | 0.15 / 0.26 / 0.22 m (1.4 / 3.6 / 2.0 m) | 0.12 m (0.5 m) | 18.9 m | 0.07 m (0.6 m) | 100 % |
| Central Park | 200 m | 0.10 m (1.5 m) | 0.11 / 0.09 / 0.13 m (1.5 / 0.6 / 1.0 m) | 0.09 m (0.5 m) | 0.51 m (5.1 m) | 0.07 m (0.7 m) | 98 % |
| Central Park | 400 m | 0.05 m (0.4 m) | 0.05 / 0.05 / 0.06 m (0.4 / 0.3 / 0.7 m) | 0.05 m (0.2 m) | 0.04 m (0.4 m) | 0.04 m (0.4 m) | 0 % |
| Nishi-Shinjuku | 50 m | not reached (47 m) | 0.22 / 0.27 / 0.21 m (1.4 / 1.9 / 1.7 m) | 0.17 m (0.6 m) | | 0.18 m (1.4 m) | 100 % |
| Nishi-Shinjuku | 100 m | 0.19 m | 0.11 / 0.11 / 0.11 m (0.7-0.9 m) | 0.11 m (0.7 m) | lost, 72-78 m | 0.06 m (0.5 m) | 99 % |
| Nishi-Shinjuku | 200 m | 0.07 m (0.5 m) | 0.08 m (0.4 m) | 0.08 m (0.3 m) | 0.03 m (0.2 m) | 0.04 m (0.4 m) | 84 % |
| Nishi-Shinjuku | 400 m | 0.06 m (0.4 m) | 0.06 / 0.06 / 0.06 m (0.4-0.5 m) | 0.05 m (0.4 m) | 0.02 m (0.2 m) | 0.02 m (0.2 m) | 0 % |

At 50 m the localizer without the flags loses its place within the
first 200 m and does not reach the goal (in Nishi-Shinjuku it also
waits 20 minutes for obstacles that are the fog's echoes). With both
flags on auto every run reaches the goal. The hybrid's runs (and the
cloud map's) are with its matches loosened in dense fog, below; the
factor graph, which does not take them, keeps within 0.15-0.17 m.

Before that loosening the park's hybrid slipped by up to 17 m at 50 m
(seeds 0 / 1 / 2: 0.41 / 2.74 / 1.77 m, max 2.9 / 16.8 / 9.9 m). A
trace of seed 1 showed why. With the reach down to about 18 m the scan
holds the ground and a few trunks, and the matches still fitted (0.7 of
the points within 0.2 m) while sliding off the robot by 0.1-0.5 m a
scan, each claiming a sigma of about 0.03 m. The RTK fixed fixes,
sigma 0.14 m, sat on the robot, but against so confident an estimate
the hybrid's gate turned them away, and float fixes in between kept the
15 in a row it needs to re-anchor from building up. So in dense fog
(the detector below) the hybrid takes each match with 0.3 m added to its
position sigma and its yaw sigma at least 0.02 rad, which leaves room
for the fixes. That took the park to 0.33 / 0.38 / 0.24 m (max 2.3 /
2.9 / 2.0 m), and Nishi-Shinjuku from 0.23 / 0.38 / 0.24 m to 0.22 /
0.27 / 0.21 m; at 100 m Nishi-Shinjuku went from 0.13 m to 0.11 m and
the park stayed within 0.15-0.26 m; clear air and rain, where the
detector stays off, are unchanged. 0.6 m held the park at 50 m better
still (0.31 / 0.26 / 0.23 m) but let Nishi-Shinjuku, whose towers leave
little GNSS to fall back on, drift to 0.56 m. Loosening the matches
does not make them honest: they are still wrong by up to a few metres
at 50 m, and the fixes now outvote them where RTK reaches.

A measured sigma did worse than the fixed 0.3 m. The slide shows as
the gap between where a match puts the robot and where the previous
match plus the wheels' odometry puts it, so one try added the mean
square of that gap over the last ten scans to each match's covariance
in place of the 0.3 m. In dense fog only, it gave the park at 50 m
0.60 / 0.33 / 0.35 m and Nishi-Shinjuku 0.34 / 0.58 / 0.33 m, and on
every match (clear air included) Nishi-Shinjuku seed 0 lost its place
at 50 m (10.8 m) while clear air and rain stayed at 0.05-0.06 m. A
slide that builds up a little at a time keeps each scan close to the
last plus the odometry, so the gap stays small just when the matches
are going wrong; the fixed floor does not wait to see it.

Nor is the map aid's pose the limit. It predicts which satellites the
buildings hide from the hybrid's estimate, which at 50 m slides by a few
metres. Predicting them from the true pose instead gave the park 0.34 /
1.18 / 1.24 m and Nishi-Shinjuku 0.59 / 0.53 / 0.37 m, no better; with no
map aid at all the park came to 0.27 / 0.26 / 0.30 m (its sky is open)
and Nishi-Shinjuku to 0.59 / 0.26 / 0.44 m; clear air stayed at 0.05 m
throughout.

How far do the runs swing on their own? Ten seeds of the hybrid as it
now is (both flags on auto, the cloud map off) give:

| Area | Air | RMSE, median (range) | RMSE, mean ± sd | Max, range | Reached |
|---|---|---|---|---|---|
| Shinjuku Central Park | clear | 0.05 m (0.05-0.05) | 0.05 ± 0.00 m | 0.2-0.4 m | 10/10 |
| Shinjuku Central Park | fog, 100 m | 0.21 m (0.13-0.66) | 0.24 ± 0.14 m | 0.8-5.1 m | 10/10 |
| Shinjuku Central Park | fog, 50 m | 0.35 m (0.22-0.69) | 0.36 ± 0.12 m | 1.6-4.3 m | 10/10 |
| Nishi-Shinjuku | clear | 0.05 m (0.05-0.05) | 0.05 ± 0.00 m | 0.3-0.5 m | 10/10 |
| Nishi-Shinjuku | fog, 100 m | 0.11 m (0.11-0.11) | 0.11 ± 0.00 m | 0.7-0.9 m | 10/10 |
| Nishi-Shinjuku | fog, 50 m | 0.26 m (0.20-0.60) | 0.31 ± 0.14 m | 1.4-3.1 m | 10/10 |

Clear air and Nishi-Shinjuku at 100 m barely move from seed to seed, so
a few centimetres there is a real change. In the fog the runs spread
with a long tail: most seeds sit within 0.1 m of the median and one or
two in ten slip to 0.6-0.7 m. With an sd of 0.12-0.14 m, the means of
two sets of three seeds differ by up to about 0.25 m by chance alone
(twice the sd of their difference), and of two sets of ten by about
0.13 m; a single run past the range above (a failure, a maximum past
5 m) is worth more than a shift in the mean. By that measure the
measured sigma's Nishi-Shinjuku seed 0, which lost its place, and the
true-pose map aid's park seeds 1 and 2 (1.18 and 1.24 m, maxima 8.9 and
8.5 m, past all ten) are real setbacks, not chance (traced below); the
rest of those runs, and the map aid turned off, are within chance. The
loosening's gain at 50 m (the park's maxima from 16.8 m to under 4.3 m)
is well past it.

The true pose was not to blame. Tracing the park's seed 1 epoch by
epoch, a bad match at 155.6 s put the estimate 2.5 m out; the fixed
RTK solutions that followed were right to a centimetre but failed the
gate around the wrong estimate, and the hybrid only takes them back
after 15 of them in a row agree with each other. It never got there:
the float solutions in between, a few decimetres from the truth, passed
the gate around the slid estimate (it is 2.5 m out, they are 0.3 m
sure of themselves, but the gate is wide while LiDAR leads) and each
one started the count again. The best run was ten, and the error grew to
8.9 m before the count came through at 187 s. Any seed can hit it; the
estimated-pose runs had been spared by luck. A float that passes the
gate while the robot is not lost no longer resets the count: it agrees
with the estimate only to within its own metres, so it cannot outvote
fixed solutions that disagree. Over the same ten seeds only two runs
changed. The park's seed 5 at 50 m went from 0.69 m (max 4.3 m) to
0.37 m (3.8 m). Its seed 4 at 100 m went from 0.66 m (5.1 m) to 0.79 m
(6.2 m), but not because of the change: the change cut that run's first
slip short (383-425 s and 5.1 m became 383-407 s and 3.6 m). Its path
then differs, and a separate bad match at 711 s jumped the estimate
from 2.4 to 5.9 m. The other 58 runs are identical, as is the Sanjo
sidewalk robot (example 173), which uses the same count.

That second slip ended in a relocalization: the robot had dropped to
dead reckoning, and a search 5.9 m off was taken a second after fixed
solutions 0.1-0.2 m from the truth. Holding every point-cloud
relocalization to the latest float or fixed solution of the last 10 s
(within three of its sigma plus 1 m, the check the lost robot's wide
search already makes) did not catch it: the newest solution there was a
float, and a float's floor sigma leaves room for 5.9 m. And it cost
Nishi-Shinjuku dearly. At 50 m three of ten seeds (1-3) lost their way
for good (9.5, 17.7 and 62.4 m, maxima to 121 m), because the canyon's
floats, metres off, turned away the right matches until dead reckoning
had drifted out of reach. The park at 50 m moved within chance (mean
0.33 to 0.35 m); nothing else changed. The check stays on the lost
robot's wide search only.

Nor does a shorter wait help on balance. Letting five fixed solutions
that agree to 0.2 m re-anchor the estimate, without waiting for fifteen,
took the park's seed 4 at 100 m from 0.79 m (max 6.2 m) to 0.36 m
(3.5 m). At 50 m, though, seeds 1 and 5 went from 0.37 m to 0.74 and
0.69 m; the means moved from 0.26 to 0.21 m at 100 m and from 0.33 to
0.39 m at 50 m, both within chance, and nothing else changed. Traced, seed
1's re-anchor came 2 s sooner, as meant. After it the run drove a
different path, and at 394 s it met a slip of its own: 62 s and 3.6 m in
a stretch where every solution was a float or single that failed the
quality checks. No count of fixed solutions reaches a stretch with none.
The slips that remain start where the fog-loosened matches keep passing
the gate while nothing else holds the robot. A sooner re-anchor only
reshuffles which of them a run meets.

Holding those matches back does not work everywhere either. Traced per
scan in four runs with slips, the plain size of a match's correction
does not tell a slip from tracking. The mean over 1 s of each
correction's squared size against the match's own covariance does
better: it stays below 1 on about 98 % of tracking scans, and it passed
1 at or before the start of 14 of the 16 stretches with more than 1 m
of error, mostly 1-6 s early. So a trial held a match back, as if the
scan had found none, while the fog was detected, the lidar led, and that
mean was above 1. Clear air was left alone, since its matches are tight
enough that the same bar would refuse most of them. The park gained: at
100 m the mean went from 0.26 to 0.19 m and the worst max from 6.2 to
3.6 m (seed 4: 0.79 to 0.15 m), and at 50 m from 0.33 to 0.31 m.
Nishi-Shinjuku at 50 m lost badly, though. Its median went from 0.26 m
to 0.54 m, eight of ten seeds got worse, and seed 2 got lost (25.7 m,
goal not reached).
Among the buildings the fog-loosened matches are what hold the robot,
and each one held back leaves it on odometry with only canyon fixes to
lean on. The bar was picked on those four runs, three of them in the
park, so it does not carry over. The check was not adopted in that form.

What it lacked was a reason to trust anything but the matches. So it now
holds a slipping match back only if an RTK fixed solution arrived within
the last 5 s. Under open sky the fixes catch the robot once the matches
stop; among buildings, with no recent fix, the matches go on holding
it. Over the same ten seeds, Nishi-Shinjuku came back to where it is
(at 50 m a mean of 0.32 m against 0.31 m and a median of 0.25 m against
0.26 m; at 100 m 0.11 m on nine seeds, 0.12 m on one), and every run
reached its goal.
The park at 100 m kept the gain: its mean went from 0.26 to 0.18 m and
its worst max from 6.2 to 3.6 m, with seed 4 at 0.17 m instead of
0.79 m. At 50 m it moved within chance: the median went from 0.35 to
0.30 m, the mean from 0.33 to 0.34 m (seed 3 0.35 to 0.66 m, seed 8
0.38 to 0.51 m), and the worst max stayed at 3.7 m. Clear air does not
use the check. Only the long slip at 100 m clearly went away. The rest
is within the 0.13 m that ten seeds can tell apart, and the bar of 1 and
the 5 s were both chosen with these runs in view.

At 200 m the leafless map needs neither flag (0.07-0.10 m without,
0.09-0.12 m with: the spread check drops good matches along with the
bad), but the cloud map, with its stricter gate, does in the park
(0.51 m and a 5.1 m slip without, 0.06 m with). At 400 m nothing needs
them.

The fog's echoes alone could not tell these apart: even at 400 m 71 %
of the beams to the sky come back as echoes, and a detector on their
share alone took 98 % of the park's scans at 400 m as foggy and turned
the flags on where they only cost (hybrid 0.09 m against 0.05 m). So
the detector also watches how far the LiDAR sees: the scan's farthest
return, averaged over the same 5 s. Measured over whole runs, that
average stays at 50-60 m in clear air, rain and snow, at 45-59 m at
400 m visibility, and falls to 36-44 m at 200 m and 23-32 m at 100 m.
The detector takes the fog as dense below 47 m and as thin again above
50 m, and the flags go on only with both the echoes and the short
reach. With it the 400 m runs come out as without the flags, and the
rest as before. The farthest return needs something far to hit: in a
narrow street with nothing beyond 47 m it reads short in clear air too,
and only the echoes keep the flags off there. The visibilities are the
model's: how a real sensor's echo and reach change with the fog's
droplets is only fitted at 100 m (see the fog section above), and a
real sensor's farthest return is noisier than the model's.

### How crowded is Nishi-Shinjuku?

The pedestrians above (60 for a crowd, 150 at rush hour) are made up.
MLIT's people-flow open data (全国の人流オープンデータ, 1 km mesh,
2019-2021, from smartphone location data; CC BY 4.0 compatible) gives the
people present in mesh 53394525, which holds both the towers and the
park: in 2019 on average 242 000 on weekdays between 11:00 and 15:00
(226 000-250 000 by month), 91 000 on holidays, 40 000 on weekday nights
(出典：「全国の人流オープンデータ」（国土交通省）を加工して作成). That is
everyone, in the towers, the city hall, the hotels and the passages
under them, in one number for both places, and averaged over 11:00-15:00,
so there is no rush hour in it. If the 10 m wide way along a 1 km route
had its share of them (1 %) and 2-5 % of those were outdoors, it would
hold 50-120 people on a weekday and 20-45 on a holiday: the 60 and 150
above are not out of line, but the outdoor share is a guess, and a
pedestrian count (歩行者交通量調査) would be needed to set them. So
the crowds stay as they are.

Since 2026-12-03 this is the default; the navigation, conditions and
BeiDou tables were re-run with it on 2026-12-04, and the sections after
those
(the 3D LiDAR, rush hour, `--ghost`, `--aged-map` and the rest) are
still from runs without it.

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
* Unless `--realistic` (or its flags) is given, the 3D LiDAR's map is the mesh
  the world is made of, so map error and change are absent and its accuracy is
  optimistic (`--osm-survey-error` moves the OSM objects in the planar map only).
* Rain does not attenuate GNSS (well under 0.1 dB at L-band) and does not
  change the LiDAR's maximum range.
* The terrain is interpolated from building bases, not a road surface
  model, and is metres off in places. `--survey-ground` puts it on the
  point cloud's surveyed ground, but only `--urbannav-lidar` takes it so far.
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

### What the render makes up

The buildings' shapes and photos are PLATEAU's. The rest of the picture is
for looks (`props.rs`, `facades.rs`, `rooftops.rs`, `streets.rs`): people,
vehicles, the rover, trees and signs are procedural models standing where the
simulation has boxes, and walls near the route get made-up windows and shop
fronts. None of it reaches the simulation: the LiDAR and GNSS models still see
plain boxes, so points can lie slightly off the drawn figures.
`--render-preview DIR` draws eight views of the route; with
`--render-cinematic` it draws the city from the robot's camera every 20 m
instead, to choose a scene. `--render-look-up` aims that camera nearly level
from close behind, `--render-skyline` from farther back.

### Full-size footage

The promotional video (docs/README_SHOWCASE.md) uses 1280x720 footage
without the HUD, not committed. Its streets are the 2023 survey's coloured
points, not the example's model of them. An aerial survey hardly sees facades, so
`scripts/painted_walls.py` closes the holes with PLATEAU's walls, in the colours of
the nearest surveyed points: such parts look plain, and buildings gone by 2023 are
left out. `--render-overlay` writes what a frame holds (the ways of the satellite
signals over the buildings, the robot) to `overlay.json`, the 3D LiDAR returns to
`scans.bin` (at a VLP-16's 0.2 degrees; the localizer uses every fifth) and the
buildings to `buildings.bin`, `--render-index-only` leaves out the
example's own pictures, and `bodies.bin` holds the robot and the people
around. `scripts/street_film` follows the robot through all of it in Blender's
Cycles: PLATEAU's buildings with their photos, the ground and leaves in the survey's
colours, and dressed people. The people are the film's own (`crowd.py`), not the run's:
walkers head for a way out of the square and give way to each other and the robot, and
those who stand talk or wait. What stood on the
street on the survey's day (which the run's LiDAR meets) is drawn as people too. Its
LiDAR lines are not the run's scans: the same 16 rings are cast on the street as drawn,
since the run sets parts of the walls back (`--street-changes`) and has things
the picture does not show. `scripts/render_chase_scene.py` draws the same run quickly as
points. The signals are traced in the PLATEAU model, so they may bend a little off a
surveyed wall. `--record-period S` sets the time between frames, and with
`--render-to` the run stops there:

```bash
run="cargo run --release -p plateau_gnss_navigation --features capture --example 152_plateau_gnss_navigation --"
common="--quick --realistic --draw 1 --render-stride 1 --render-index-only --render-overlay"
near="--record-period 0.05 --render target/near"
$run $common $near --area shibuya --render-from 64 --render-to 82
$run $common $near --area shinjuku --render-from 226 --render-to 244
# Blender from PyPI, in its own environment; about 22 s a frame on four CPU cores.
python3 -m venv target/bpy && target/bpy/bin/pip install bpy numpy scipy pillow
python3 scripts/street_film/materials.py
target/bpy/bin/python scripts/street_film/people.py
for area in shibuya shinjuku; do
    python3 scripts/street_film/buildings.py $area
    python3 scripts/street_film/street.py $area
    signals=$([ $area = shinjuku ] && echo --signals)
    target/bpy/bin/python scripts/street_film/scene.py $area target/chase-frames/$area --frames 0:270 --samples 10 $signals
    ffmpeg -framerate 30 -i target/chase-frames/$area/%04d.png -c:v libx264 -crf 14 -pix_fmt yuv420p \
        target/promo/plateau-gnss-$area.mp4
done
# The same runs from above; keeps the walls in target/painted-walls for the flights.
for area in shibuya shinjuku; do
    python3 scripts/render_drive_scene.py $area target/near/$area/overlay.json target/$area-above.mp4 --show lidar
done
for shot in towers park; do
    python3 scripts/render_tokyo_pointcloud.py $shot target/promo/tokyo-pointcloud-$shot.mp4 \
        --walls target/painted-walls/shinjuku.npz
done
```

The example's own pictures come at that size with `--render-size 1280x720`; on
four CPU cores with lavapipe (`apt-get install mesa-vulkan-drivers`) a frame
takes a few seconds.

How far off the robot says it may be, with and without `--lasting-errors`, over the
Shibuya point cloud (`--replay-log` of one recorded run, replayed both ways; the
video shows 747 to 771 s of draw 2):

```bash
python3 scripts/render_claim_scene.py target/before.log.0 target/after.log.0 \
    target/promo/localizer-claim.ja.mp4 --from 747 --to 771 --lang ja \
    --walls target/painted-walls/shibuya.npz
```

The check against the UrbanNav drive is a flight behind the car, real scans
on the left and simulated ones on the right, piling up over 44 s of the drive
(every revolution, all 32 lasers, out to 60 m). Both sides stand on the car's
reference pose, so nothing is fitted between them. Points where something
stood for less than a second are drawn only briefly, on both sides, so moving
vehicles leave no trails. The simulated traffic is random, not the real cars,
and vehicles that the 2023 survey caught on the road stand still there. The
height of the sensor is fitted again to the road of this short stretch. It
needs the drive's `lidar.bag`:

```bash
python3 examples/152_plateau_gnss_navigation/urbannav_lidar.py Tokyo_Data/Shinjuku/lidar.bag \
    target/urbannav/flight_scans.bin --start 1770 --every 0.1 --stride 1 --limit 440
$run --urbannav-lidar target/urbannav/flight_scans.bin \
    --mounting 9.34,-0.06,0.56,-0.89,0.461,-14.67,0.06,32 \
    --pointcloud-map --leafless-map --trunks --sim-vehicles 13 \
    --export-scans target/urbannav/flight.bin --export-range 0,440 --export-reach 60
flight="python3 examples/152_plateau_gnss_navigation/urbannav_lidar_flight.py target/urbannav/flight.bin"
$flight target/promo/urbannav-lidar-sim2real.mp4 --speed 4
# For `make_promo_video.py --lang ja`:
$flight target/promo/urbannav-lidar-sim2real.ja.mp4 --speed 4 --labels 実測,シミュレーション \
    --font /usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc
```
