# Example 166: Mt. Tsukuba from open data

```bash
cargo run --release -p tsukuba_terrain --example 166_tsukuba_terrain
cargo run --release -p tsukuba_terrain --example 166_tsukuba_terrain -- --smoke --png route.png
```

Four GSI elevation tiles (国土地理院 標高タイル, `dem_png` zoom 14, about
10 m; [`assets/terrain`](../../assets/terrain/README.md)) become a 3.6 km
square ENU elevation grid around Mt. Tsukuba with `rne_opendata`. On it:

1. **Navigation on real slopes.** The grid feeds an `rne_nav` elevation
   map; `apply_terrain_layer` grades slopes above 20° and forbids those
   above 34°, and the planner finds a route from Tsukuba-san shrine (about
   270 m) to the Nyotai-san summit (877 m).
2. **Terrain masking of the real GNSS sky.** The grid becomes a GNSS mesh
   (30 m triangles); the receiver sees the real 2026-11-26 sky from the IGS
   broadcast ephemerides (as in [example 165](../165_real_sky_gnss/README.md))
   from 02:30 to 03:30 at four sites, with and without the mountain.

```
GSI DEM (10 m) around Mt. Tsukuba: 361 x 361 samples at 10 m, relief 845 m; slopes > 20 deg: 55.8 %, > 34 deg: 7.9 %
Route shrine -> Nyotai-san: 2548 m walked, 645 m climbed, steepest 20 m stretch 33.3 deg (straight line would reach 46.3 deg)

Real sky 2026-11-26 02:30-03:30 GPST, 61 epochs; 10 deg mask
site                  hidden  terrain    LOS   NLOS   avail   HDOP  p95 [m]
Tsukuba-san shrine        4%      off   38.9    0.0    100%   0.45     0.63
Tsukuba-san shrine        4%       on   38.6    0.0    100%   0.46     0.64
south-slope gully        22%      off   38.9    0.0    100%   0.45     0.63
south-slope gully        22%       on   33.4    0.1    100%   0.58     1.13
north foot                2%      off   38.9    0.0    100%   0.45     0.63
north foot                2%       on   38.2    0.0    100%   0.46     0.65
Nyotai-san summit         0%      off   38.9    0.0    100%   0.45     0.63
Nyotai-san summit         0%       on   38.9    0.0    100%   0.45     0.64
```

`hidden` is the solid-angle share of the sky above 10° that the terrain
hides from the antenna (1.5 m above ground). The gully on the south slope
loses a fifth of its sky and five satellites, and its HDOP and error grow;
the summit sees everything.

![Hillshade of the GSI DEM with the planned route](../../docs/media/tsukuba-terrain-route.png)

Data: 出典：国土地理院 (GSI elevation tiles); IGS broadcast ephemerides
(CC BY 4.0). See [docs/OPEN_DATA.md](../../docs/OPEN_DATA.md).
