# Open data for sim2real

RNE grounds its simulated worlds in published open data wherever a real
measurement exists, so a scenario reproduces a real place and a real day
instead of a plausible-looking one. Each source below is read by an offline
importer or a pure parser; no core crate does networking, and every bundled
excerpt keeps its source and license next to it.

| What becomes real | Open data | Read by | Bundled excerpt | Example |
|-------------------|-----------|---------|-----------------|---------|
| Buildings and roads (GNSS occlusion, LiDAR, rendering) | Project PLATEAU CityGML LOD1/LOD2 (MLIT; PLATEAU policy, CC BY 4.0 compatible) | `rne_plateau`, `scripts/fetch_plateau_tokyo.py` | Tsukuba tiles | [152](../examples/152_plateau_gnss_navigation/README.md), [83](../examples/83_tsukuba_plateau_backdrop) |
| The GNSS sky: which satellites are where, Klobuchar coefficients | IGS merged broadcast ephemerides, RINEX 3 (CC BY 4.0) | `rne_gnss::rinex` | `assets/gnss/brdc_20261126_0204.rnx` | [165](../examples/165_real_sky_gnss/README.md) |
| Terrain: slopes for navigation and contact, mountains that mask GNSS | GSI elevation tiles 標高タイル, DEM10B / DEM5A (GSI content terms, CC BY 4.0 compatible) | `rne_opendata` | `assets/terrain/gsi_dem_png/` (Mt. Tsukuba) | [166](../examples/166_tsukuba_terrain/README.md) |
| Weather: the true GNSS troposphere; wind on drones; rain, snow and fog on LiDAR | JMA AMeDAS ten-minute observations (JMA terms, CC BY 4.0 compatible) | `rne_opendata::weather` | `assets/weather/` (Tsukuba 2026-11-26, Hachijojima storm 2026-11-28) | [165](../examples/165_real_sky_gnss/README.md), [167](../examples/167_hachijojima_storm/README.md) |
| Buildings on real ground, checked against each other | PLATEAU + GSI DEM5A / DEM10B | `rne_opendata::city` | `assets/terrain/gsi_dem5a_png/` (Kita-Sanjo) | [168](../examples/168_sanjo_city_terrain/README.md) |
| The true ionosphere of the hour | IGS / UPC-IonSAT rapid global ionosphere maps, IONEX | `rne_gnss::ionex` | `assets/gnss/upc_gim_20261126_0204.inx` | [171](../examples/171_tskb_sim2real/README.md) |
| The real broadcast orbit and clock error | IGS rapid precise orbits and clocks, SP3 (CC BY 4.0) | `rne_gnss::sp3` | `assets/gnss/igs_rapid_orb_20261126_0045_0515.sp3` | [171](../examples/171_tskb_sim2real/README.md) |
| The receiver model checked and calibrated on a real one | IGS station TSKB observations, RINEX 3 (CC BY 4.0) | `rne_gnss::rinex_obs` | `assets/gnss/tskb_20261126_0204_5min.rnx` | [171](../examples/171_tskb_sim2real/README.md) |
| Roads to route on; a second map of the buildings | OpenStreetMap (ODbL 1.0) | `rne_opendata::osm` | `assets/osm/kita_sanjo.osm` | [172](../examples/172_sanjo_osm_routes/README.md) |
| What stands there, to check the maps against: hedges, fences, roofs | Tokyo 23-ward airborne laser point cloud, LAS (Tokyo Metropolitan Government, G-Spatial Information Center `tokyopc-23ku-2024`, CC BY 4.0) | `rne_opendata::pointcloud`, `scripts/fetch_open_geodata.py tokyopc` | not bundled (about 200 MB per sheet) | [152](../examples/152_plateau_gnss_navigation/README.md) `--pointcloud-survey` |
| GNSS ray tracing checked against a real drive | UrbanNav Tokyo (PolyU) | example 152 `--urbannav` | not bundled | [152](../examples/152_plateau_gnss_navigation/README.md) |
| Street appearance for driving | KITTI raw (CC BY-NC-SA 3.0, non-commercial) | 3DGS pipeline | not bundled | [160](../examples/160_kitti_splat_drive) |

`scripts/fetch_open_geodata.py` downloads more of the IGS and GSI data
(`dem --lat --lon --radius-km [--kind dem5a_png --zoom 15]`,
`brdc --date YYYY-MM-DD`, `amedas --station CODE --date YYYY-MM-DD`) into `target/opendata/`.

Formats at the sources can change. [Example 170](../examples/170_opendata_live_check/main.rs)
runs every fetched file through its parser with plausibility checks
(satellite radii, terrain heights within Japan's range, temperatures), and
the weekly `opendata-live` workflow fetches fresh IGS, GSI and AMeDAS data
and runs it, so a change shows up within a week. Without arguments it
checks the bundled excerpts, which `cargo test` covers.

## The real GNSS sky

See [GNSS: Real skies](GNSS.md#real-skies-igs-broadcast-ephemerides). The
receiver evaluates the real broadcast records themselves (harmonic
corrections, hourly uploads, satellite clocks), so a scenario stays on the
real orbits for as long as the file has records.

## Weather from AMeDAS

`rne_opendata::parse_amedas_point_json` reads JMA's ten-minute AMeDAS
point files (JST time stamps become GPS time; values with a non-normal
quality flag are dropped): station pressure, temperature, humidity, wind
(as an ENU velocity), ten-minute precipitation (a rain rate) and
visibility. `WeatherObservation::gnss_weather` gives an
`rne_gnss::SurfaceWeather`; set it as `AtmosphereConfig::truth_weather` and
the receiver's true troposphere follows the measured pressure, temperature
and humidity (carried to the antenna height with a 6.5 K/km lapse rate)
while its own correction keeps the standard atmosphere, as a real
receiver's does. At Tsukuba on 2026-11-26 12:00 JST (1017.8 hPa, 12.2 °C,
45 %) the zenith delay is 2.395 m against the standard atmosphere's 2.419
m, and example 165's real-sky receiver sits 7 cm lower for it.

The same observations drive robots and sensors:
`WeatherObservation::wind_world_m_s` feeds `rne_robot::MultirotorAero`
(linear rotor drag, fed forward by the flight controller within its tilt
and acceleration limits) and `WeatherObservation::lidar_atmosphere` gives
`rne_sensor::LidarAtmosphere` (rain or snow rate from the ten-minute
precipitation, fog from visibility by Koschmieder's law).
[Example 167](../examples/167_hachijojima_storm/README.md) replays a rain
band at Hachijojima airport: the drone is blown away at 19 m/s and holds
station with 23° of tilt at 12 m/s; at 57 mm/h a LiDAR keeps 37 % of its
returns from walls 60 m away.

## Terrain from the GSI elevation model

`rne_opendata` decodes GSI tiles (CSV text or the RGB-packed PNG,
`h = 0.01·(2¹⁶R + 2⁸G + B)`, two's complement over 24 bits), mosaics one
zoom level and interpolates between pixel centres.
`ElevationGrid::sample` resamples the mosaic onto a regular grid in a local
WGS-84 ENU frame (orthometric heights plus a constant geoid height, Earth
curvature included). From the grid:

* `to_height_field` gives a `ColliderShape::HeightField` (world `x` east,
  `y` up, `z` south);
* `world_points` feed an `rne_nav::ElevationMap`, so `apply_terrain_layer`
  turns real slopes into planner costs;
* `to_gnss_mesh(stride, ...)` gives an `rne_gnss::TriangleMesh`, so ridges
  block, reflect and diffract satellite signals.

[Example 166](../examples/166_tsukuba_terrain/README.md) does all three
around Mt. Tsukuba (four zoom-14 tiles, 3.6 km square at 10 m): 56 % of
the area is steeper than 20°, the planned route from Tsukuba-san shrine to
the Nyotai-san summit climbs 645 m over 2.5 km with no 20 m stretch steeper
than 33° (the straight line reaches 46°), and in a gully on the south slope
the terrain hides 22 % of the sky above 10°, leaving 33.4 of the real
sky's 38.9 satellites in line of sight.

![Hillshade of the GSI 10 m DEM around Mt. Tsukuba with the planned route from the shrine to the summit](media/tsukuba-terrain-route.png)

## City models on real ground

`rne_opendata::city` puts city solids given as latitude, longitude and
orthometric height (PLATEAU CityGML through
`rne_plateau::parse_building_triangles`, or any other source) into an
elevation grid's ENU frame with `place_on_terrain`. It records, per
building, how far the source base is from the DEM ground under its
footprint, a check of the two surveys against each other, and can snap
buildings onto the ground (`HeightMode::SnapToGround`).
`terrain_and_city_mesh` joins terrain and buildings in one GNSS mesh.
`ElevationGrid::sample_layered` fills the laser DEM's voids over water from
the 10 m DEM. [Example 168](../examples/168_sanjo_city_terrain/README.md)
does this at Kita-Sanjo Station: the 213 PLATEAU buildings sit 0.22 m
above the GSI laser DEM (median, 95 % within 0.30 m).

## All of it at once

[Example 169](../examples/169_sanjo_drone_delivery/README.md) flies a
delivery drone around Kita-Sanjo Station on 2026-11-20 from 13:40 JST with
every input from open data: PLATEAU buildings on the GSI laser DEM, the
AMeDAS Sanjo wind carried to flight height with a power law
(`WeatherObservation::wind_world_at_height_m_s`), and that day's IGS sky
ray traced through the town for the drone's GNSS. Holding a drop point in
the 7 m/s westerly takes a mean 10-11° of tilt, and drops land within
0.5-1.3 m on single-point GNSS among the buildings. Flown again on eight
afternoons (2026-11-20 to 27) with each day's wind and sky, every round
delivers within 1.5 m, the windy one taking 28 % longer.

## Roads and buildings from OpenStreetMap

`rne_opendata::osm` reads OSM XML extracts. `RoadGraph::from_osm` turns the
highways into a routable graph on the DEM ground (edge lengths along the
slope; on foot, or by car with one-way streets), and `building_solids`
extrudes building footprints from the DEM (`height`, else
`building:levels` x 3 m, else a default) as solids for `place_on_terrain`.
[Example 172](../examples/172_sanjo_osm_routes/README.md) checks OSM against
PLATEAU at Kita-Sanjo (98 % of footprints coincide, tagged heights a median
1.1 m off) and routes a sidewalk robot and a car between example 169's
stops: 1.84 and 2.07 times the drone's straight line.

## A sidewalk robot on real roads

[Example 173](../examples/173_sanjo_sidewalk_robot/README.md) walks a
delivery robot 1.06 km along OSM's foot route at Kita-Sanjo, localizing
with single-point GNSS under the real sky and a planar LiDAR matched to a
map rasterized from PLATEAU (OSM footprints where PLATEAU's tile ends).
Single-point GNSS holds it to 1-2 m; led by a 60 m LiDAR, the hybrid
localizer holds 0.49 m and every drop lands within 0.41 m. The localizer
needs example 152's settings for PLATEAU streets: with its defaults, a
featureless street left the LiDAR estimate 52 m behind the robot.

## Limits

* The DEM10B tiles are about 10 m (7.7 m pixels at zoom 14, latitude 36°)
  and smooth rocky summits by a few metres; DEM5A is about 5 m but does
  not cover every area. Vegetation and buildings are not in the DEM (it is
  the bare ground); combine with PLATEAU for buildings.
* The geoid height is one constant per grid. Over a few kilometres the
  geoid changes by centimetres, which only shifts absolute heights.
* The real-sky orbits and clocks are the broadcast ones, which the
  simulation treats as truth; the metre-level difference between broadcast
  and precise orbits stays the simulation's statistical satellite error.
