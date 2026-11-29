- `rne_opendata`: offline import of GSI elevation tiles (国土地理院 標高タイル, text and PNG):
  `DemMosaic`, `ElevationGrid::sample` onto a WGS-84 ENU grid with curvature, and
  conversions to a physics `ColliderShape::HeightField`, `rne_nav` elevation points and
  an `rne_gnss::TriangleMesh`. Example 166 plans a slope-aware route up Mt. Tsukuba and
  masks the real IGS sky with the terrain; `docs/OPEN_DATA.md` lists the open data RNE
  uses and `scripts/fetch_open_geodata.py` fetches more GSI tiles and IGS files.
