# Example 168: a real town on real ground

```bash
cargo run --release -p sanjo_city_terrain --example 168_sanjo_city_terrain
cargo run --release -p sanjo_city_terrain --example 168_sanjo_city_terrain -- --smoke --png map.png
```

The PLATEAU 2025 model of Sanjo City around Kita-Sanjo Station (mesh
56383756, the CityGML bundled with example 46, CC BY 4.0) and GSI's 5 m
laser DEM (DEM5A, zoom 15, voids over water filled from DEM10B with
`ElevationGrid::sample_layered`;
[`assets/terrain`](../../assets/terrain/README.md), 出典：国土地理院) are
two independent surveys of the same town in the same datum (JGD2011,
orthometric heights). `rne_opendata::place_on_terrain` puts the buildings
into the DEM grid's ENU frame and measures each base against the DEM
ground under its footprint; `terrain_and_city_mesh` joins terrain and
buildings into one GNSS mesh, traced under the real 2026-11-26 03:00 sky
(IGS broadcast ephemerides) at street points every 10 m, against the usual
simplification of the buildings on a flat ground plane.

```
GSI DEM5A 176 x 176 at 4 m: ground -2.0-4.3 m relative to the centre
PLATEAU buildings on the DEM: 213 placed; base minus DEM ground: median +0.22 m, |median| 0.22 m, |p95| 0.30 m
Real sky 2026-11-26 03:00 GPST at 258 street points: line of sight 35.0 (flat ground) vs 35.2 (DEM); >= 20 in view 98 % vs 99 %; 38 points differ
```

The two surveys agree on the ground: building bases sit 0.22 m above the
DEM (median; 95 % within 0.30 m). The example does not establish where
the systematic 0.2 m comes from (how PLATEAU sets a building's base, or
the DEM's ground filtering). The town is on the flat Echigo plain (6 m of
relief over 700 m), so real ground changes the satellites in view at 15 %
of the street points but by only 0.2 on average; on sloping ground (see
example 166) the terrain matters much more. `--png` writes the map below:
hillshade, buildings by height, street points by satellites in view.

![PLATEAU buildings on the GSI DEM at Kita-Sanjo, with street points coloured by satellites in view](../../docs/media/sanjo-city-terrain.png)

Data: 3D City Model (Sanjo City) 2025, Project PLATEAU / MLIT and Sanjo
City (CC BY 4.0); 出典：国土地理院; IGS (CC BY 4.0).
