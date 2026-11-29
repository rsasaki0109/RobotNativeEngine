- `rne_opendata::city`: `place_on_terrain` puts city solids (PLATEAU buildings) on an
  `ElevationGrid`, measuring each base against the DEM ground and optionally snapping it;
  `terrain_and_city_mesh` joins terrain and buildings in one GNSS mesh.
  `ElevationGrid::sample_layered` fills the 5 m laser DEM's voids from the 10 m DEM and
  `ElevationGrid::enu_of` converts orthometric coordinates. Example 168 shows the PLATEAU
  Sanjo buildings sitting 0.22 m above the GSI laser DEM and traces the real sky through
  the joint mesh.
