# Example 172: OpenStreetMap at Kita-Sanjo

```bash
cargo run --release -p sanjo_osm_routes --example 172_sanjo_osm_routes
```

An OpenStreetMap extract of the 700 m square around Kita-Sanjo Station
([`assets/osm`](../../assets/osm/README.md), © OpenStreetMap contributors,
ODbL 1.0), read with `rne_opendata::parse_osm_xml` and put on the GSI DEM
next to the PLATEAU buildings of example 168:

```
OSM extract: 2892 nodes, 435 ways; foot graph 336 nodes / 826 edges
Buildings in PLATEAU's area: 207 in OSM (193 with a height or levels tag), 203 on a PLATEAU building;
  tagged heights vs PLATEAU: median |difference| 1.14 m, 40 % within 1 m

leg                straight   on foot    by car |     drone     robot       car
depot -> drop 1       202 m     250 m     250 m |      20 s     166 s      31 s
drop 1 -> drop 2      140 m     313 m     391 m |      14 s     209 s      49 s
drop 2 -> drop 3      136 m     269 m     281 m |      14 s     179 s      35 s
drop 3 -> depot       184 m     389 m     453 m |      18 s     260 s      57 s
total                 663 m    1221 m    1374 m   (roads are 1.84x / 2.07x the straight line)
```

* **Two maps of the same buildings.** OSM's footprints here were traced
  from GSI and other base maps (their `source` tags); 203 of the 207 OSM
  buildings in PLATEAU's area sit on a PLATEAU building. Their height tags
  (origin not recorded) are a median 1.1 m off PLATEAU's extruded
  heights, only 40 % within a metre, so the two maps cannot stand in for
  each other where heights matter (GNSS shadowing, drone clearance).
  `building_solids` extrudes OSM footprints from the DEM where PLATEAU has
  no model.
* **Roads.** `RoadGraph::from_osm` builds routable graphs of the highways on
  the DEM ground, on foot (every path, both ways) and by car (one-way
  streets respected). Between example 169's depot and drop points the
  sidewalk robot walks 1.84 times and the car drives 2.07 times the
  drone's straight line: 12-14 minutes on foot against about a minute of
  flight for the whole round.

Routing ignores turn restrictions and traffic; the access from each stop to
its nearest road node is counted as a straight walk.
