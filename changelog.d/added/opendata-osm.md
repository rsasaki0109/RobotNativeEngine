- `rne_opendata::osm`: `parse_osm_xml` reads OpenStreetMap extracts, `RoadGraph::from_osm`
  builds routable foot and car graphs on the DEM ground (one-way streets, Dijkstra), and
  `building_solids` extrudes building footprints from the DEM. Example 172 checks OSM
  buildings against PLATEAU at Kita-Sanjo and routes a sidewalk robot and a car between
  example 169's stops; `assets/osm/kita_sanjo.osm` is bundled (ODbL).
