//! OpenStreetMap roads and buildings.
//!
//! OpenStreetMap (© OpenStreetMap contributors, ODbL 1.0) maps roads and
//! footpaths everywhere, and buildings in many places that PLATEAU does not
//! cover. [`parse_osm_xml`] reads an OSM XML extract (for example from the
//! API's `map?bbox=` call or an Overpass query); [`RoadGraph::from_osm`]
//! builds a routable graph of its `highway` ways in a DEM grid's ENU frame,
//! with each edge's length along the ground; [`building_solids`] extrudes
//! building footprints (from `height`, else `building:levels` × 3 m, else a
//! default) from the DEM ground, as [`crate::city::GeoSolid`]s for
//! [`crate::city::place_on_terrain`].

use crate::city::GeoSolid;
use crate::dem::ElevationGrid;
use rne_math::Vec3;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BinaryHeap};

/// Errors from [`parse_osm_xml`].
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum OsmError {
    /// The XML is malformed.
    #[error("OSM XML: {0}")]
    Xml(String),
    /// The root element is not `osm`.
    #[error("not an OSM XML document")]
    NotOsm,
}

/// One OSM way.
#[derive(Clone, Debug, PartialEq)]
pub struct OsmWay {
    /// Way id.
    pub id: i64,
    /// Node ids in order.
    pub nodes: Vec<i64>,
    /// Tags.
    pub tags: BTreeMap<String, String>,
}

impl OsmWay {
    /// A tag value.
    pub fn tag(&self, key: &str) -> Option<&str> {
        self.tags.get(key).map(String::as_str)
    }
}

/// Nodes and ways of an OSM extract.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct OsmData {
    /// Node positions: latitude and longitude in degrees.
    pub nodes: BTreeMap<i64, (f64, f64)>,
    /// Ways in file order.
    pub ways: Vec<OsmWay>,
    /// Tags of the nodes that carry any (point features such as
    /// `natural=tree` or `highway=street_lamp`), by node id.
    pub node_tags: BTreeMap<i64, BTreeMap<String, String>>,
}

impl OsmData {
    /// Positions (latitude, longitude in degrees) of the nodes tagged
    /// `key=value`, in node id order.
    pub fn tagged_nodes(&self, key: &str, value: &str) -> Vec<(f64, f64)> {
        self.node_tags
            .iter()
            .filter(|(_, tags)| tags.get(key).is_some_and(|v| v == value))
            .filter_map(|(id, _)| self.nodes.get(id).copied())
            .collect()
    }
}

/// Parses OSM XML (nodes with their tags, and ways; relations are ignored).
pub fn parse_osm_xml(text: &str) -> Result<OsmData, OsmError> {
    let document = roxmltree::Document::parse(text).map_err(|e| OsmError::Xml(e.to_string()))?;
    let root = document.root_element();
    if root.tag_name().name() != "osm" {
        return Err(OsmError::NotOsm);
    }
    let mut data = OsmData::default();
    for element in root.children().filter(roxmltree::Node::is_element) {
        match element.tag_name().name() {
            "node" => {
                let get = |k| element.attribute(k).and_then(|v| v.parse::<f64>().ok());
                if let (Some(id), Some(lat), Some(lon)) = (
                    element.attribute("id").and_then(|v| v.parse().ok()),
                    get("lat"),
                    get("lon"),
                ) {
                    data.nodes.insert(id, (lat, lon));
                    let tags: BTreeMap<String, String> = element
                        .children()
                        .filter(|c| c.has_tag_name("tag"))
                        .filter_map(|c| Some((c.attribute("k")?.into(), c.attribute("v")?.into())))
                        .collect();
                    if !tags.is_empty() {
                        data.node_tags.insert(id, tags);
                    }
                }
            }
            "way" => {
                let Some(id) = element.attribute("id").and_then(|v| v.parse().ok()) else {
                    continue;
                };
                let mut way = OsmWay {
                    id,
                    nodes: Vec::new(),
                    tags: BTreeMap::new(),
                };
                for child in element.children().filter(roxmltree::Node::is_element) {
                    match child.tag_name().name() {
                        "nd" => way
                            .nodes
                            .extend(child.attribute("ref").and_then(|v| v.parse::<i64>().ok())),
                        "tag" => {
                            if let (Some(k), Some(v)) = (child.attribute("k"), child.attribute("v"))
                            {
                                way.tags.insert(k.to_string(), v.to_string());
                            }
                        }
                        _ => {}
                    }
                }
                data.ways.push(way);
            }
            _ => {}
        }
    }
    Ok(data)
}

/// Which `highway` ways a [`RoadGraph`] includes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Travel {
    /// Pedestrians and sidewalk robots: every highway except motorways,
    /// in both directions.
    Foot,
    /// Cars: roads for vehicles, respecting `oneway=yes`.
    Car,
}

impl Travel {
    fn allows(self, way: &OsmWay) -> Option<(bool, bool)> {
        let highway = way.tag("highway")?;
        let road = matches!(
            highway,
            "motorway"
                | "trunk"
                | "primary"
                | "secondary"
                | "tertiary"
                | "unclassified"
                | "residential"
                | "service"
                | "living_street"
                | "motorway_link"
                | "trunk_link"
                | "primary_link"
                | "secondary_link"
                | "tertiary_link"
        );
        let foot = matches!(
            highway,
            "footway" | "path" | "pedestrian" | "steps" | "cycleway" | "track" | "living_street"
        );
        match self {
            Travel::Foot if (road && !highway.starts_with("motorway")) || foot => {
                Some((true, true))
            }
            Travel::Car if road => match way.tag("oneway") {
                Some("yes" | "1" | "true") => Some((true, false)),
                Some("-1") => Some((false, true)),
                _ => Some((true, true)),
            },
            _ => None,
        }
    }
}

/// A routable road graph in a DEM grid's ENU frame.
#[derive(Clone, Debug, PartialEq)]
pub struct RoadGraph {
    /// Node positions in ENU meters (on the DEM ground).
    pub nodes_m: Vec<Vec3>,
    /// Directed edges `(from, to, length_m)`; length along the ground.
    pub edges: Vec<(usize, usize, f64)>,
    adjacency: Vec<Vec<usize>>,
}

#[derive(Clone, Copy, PartialEq)]
struct Open {
    cost: f64,
    node: usize,
}

impl Eq for Open {}

impl Ord for Open {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .total_cmp(&self.cost)
            .then_with(|| other.node.cmp(&self.node))
    }
}

impl PartialOrd for Open {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl RoadGraph {
    /// Builds the graph of `travel`'s ways whose nodes lie on `grid`.
    /// Segments leaving the grid are dropped.
    pub fn from_osm(data: &OsmData, grid: &ElevationGrid, travel: Travel) -> Self {
        let mut index: BTreeMap<i64, usize> = BTreeMap::new();
        let mut nodes_m = Vec::new();
        let mut edges = Vec::new();
        let mut node_of = |id: i64, nodes_m: &mut Vec<Vec3>| -> Option<usize> {
            if let Some(&i) = index.get(&id) {
                return Some(i);
            }
            let (lat, lon) = *data.nodes.get(&id)?;
            let p = grid.enu_of(lat, lon, 0.0);
            let ground = grid.height_at(p.x, p.y)?;
            nodes_m.push(Vec3::new(p.x, p.y, ground));
            index.insert(id, nodes_m.len() - 1);
            Some(nodes_m.len() - 1)
        };
        for way in &data.ways {
            let Some((forward, backward)) = travel.allows(way) else {
                continue;
            };
            for pair in way.nodes.windows(2) {
                let (Some(a), Some(b)) = (
                    node_of(pair[0], &mut nodes_m),
                    node_of(pair[1], &mut nodes_m),
                ) else {
                    continue;
                };
                let length = ground_length(grid, nodes_m[a], nodes_m[b]);
                if forward {
                    edges.push((a, b, length));
                }
                if backward {
                    edges.push((b, a, length));
                }
            }
        }
        let mut adjacency = vec![Vec::new(); nodes_m.len()];
        for (k, (a, _, _)) in edges.iter().enumerate() {
            adjacency[*a].push(k);
        }
        Self {
            nodes_m,
            edges,
            adjacency,
        }
    }

    /// The node nearest (east, north), if any.
    pub fn nearest_node(&self, east_m: f64, north_m: f64) -> Option<usize> {
        self.nodes_m
            .iter()
            .enumerate()
            .min_by(|a, b| {
                let d = |p: &Vec3| (p.x - east_m).hypot(p.y - north_m);
                d(a.1).total_cmp(&d(b.1)).then(a.0.cmp(&b.0))
            })
            .map(|(i, _)| i)
    }

    /// Shortest path between two nodes (Dijkstra): the node positions and
    /// the length along the ground, or `None` when unreachable.
    pub fn shortest_path(&self, from: usize, to: usize) -> Option<(Vec<Vec3>, f64)> {
        let mut cost = vec![f64::INFINITY; self.nodes_m.len()];
        let mut previous = vec![usize::MAX; self.nodes_m.len()];
        let mut open = BinaryHeap::new();
        *cost.get_mut(from)? = 0.0;
        open.push(Open {
            cost: 0.0,
            node: from,
        });
        while let Some(Open { cost: c, node }) = open.pop() {
            if node == to {
                break;
            }
            if c > cost[node] {
                continue;
            }
            for &k in &self.adjacency[node] {
                let (_, next, length) = self.edges[k];
                let candidate = c + length;
                if candidate < cost[next] {
                    cost[next] = candidate;
                    previous[next] = node;
                    open.push(Open {
                        cost: candidate,
                        node: next,
                    });
                }
            }
        }
        if !cost.get(to)?.is_finite() {
            return None;
        }
        let mut path = vec![self.nodes_m[to]];
        let mut node = to;
        while node != from {
            node = previous[node];
            path.push(self.nodes_m[node]);
        }
        path.reverse();
        Some((path, cost[to]))
    }
}

/// Length along the DEM ground between two points, sampled every 2 m.
fn ground_length(grid: &ElevationGrid, a: Vec3, b: Vec3) -> f64 {
    let horizontal = (b.x - a.x).hypot(b.y - a.y);
    let steps = (horizontal / 2.0).ceil().max(1.0) as usize;
    let mut previous = a;
    let mut length = 0.0;
    for k in 1..=steps {
        let f = k as f64 / steps as f64;
        let (e, n) = (a.x + f * (b.x - a.x), a.y + f * (b.y - a.y));
        let p = Vec3::new(e, n, grid.height_at(e, n).unwrap_or(previous.z));
        length += (p - previous).length();
        previous = p;
    }
    length
}

/// Height of a building way: `height` (meters), else `building:levels` ×
/// 3 m, else `default_m`. Returns the height and whether it was tagged.
pub fn building_height_m(way: &OsmWay, default_m: f64) -> (f64, bool) {
    let parse = |k| {
        way.tag(k)
            .and_then(|v| v.trim_end_matches(" m").trim().parse::<f64>().ok())
    };
    if let Some(h) = parse("height").filter(|h| *h > 0.0) {
        return (h, true);
    }
    if let Some(levels) = parse("building:levels").filter(|l| *l > 0.0) {
        return (levels * 3.0, true);
    }
    (default_m, false)
}

/// Extrudes every closed `building` way whose footprint is on `grid` from
/// the lowest DEM ground under its outline: walls plus a triangulated roof
/// and floor, as a [`GeoSolid`] in latitude, longitude and orthometric
/// height (the grid's geoid undone). Untagged buildings get `default_height_m`.
pub fn building_solids(
    data: &OsmData,
    grid: &ElevationGrid,
    default_height_m: f64,
) -> Vec<GeoSolid> {
    let mut solids = Vec::new();
    for way in &data.ways {
        if way.tag("building").is_none()
            || way.nodes.len() < 4
            || way.nodes.first() != way.nodes.last()
        {
            continue;
        }
        let ring: Option<Vec<(f64, f64)>> = way.nodes[..way.nodes.len() - 1]
            .iter()
            .map(|id| data.nodes.get(id).copied())
            .collect();
        let Some(ring) = ring else {
            continue;
        };
        let grounds: Option<Vec<f64>> = ring
            .iter()
            .map(|&(lat, lon)| {
                let p = grid.enu_of(lat, lon, 0.0);
                grid.height_at(p.x, p.y)
            })
            .collect();
        let Some(grounds) = grounds else {
            continue;
        };
        // ENU up back to orthometric height at the datum: the grid's frame
        // origin is the DEM ground at its centre.
        let datum_h = rne_gnss::Geodetic::from_ecef(grid.frame.enu_to_ecef(Vec3::ZERO)).height_m
            - grid.geoid_height_m;
        let base = grounds.iter().copied().fold(f64::INFINITY, f64::min) + datum_h;
        let (height, _) = building_height_m(way, default_height_m);
        let top = base + height;
        let flat: Vec<f64> = ring.iter().flat_map(|&(lat, lon)| [lon, lat]).collect();
        let Ok(roof) = earcutr::earcut(&flat, &[], 2) else {
            continue;
        };
        let mut triangles = Vec::new();
        let at = |i: usize, h: f64| [ring[i].0, ring[i].1, h];
        for t in roof.chunks(3) {
            triangles.push([at(t[0], top), at(t[1], top), at(t[2], top)]);
            triangles.push([at(t[0], base), at(t[2], base), at(t[1], base)]);
        }
        for i in 0..ring.len() {
            let j = (i + 1) % ring.len();
            triangles.push([at(i, base), at(j, base), at(j, top)]);
            triangles.push([at(i, base), at(j, top), at(i, top)]);
        }
        solids.push(GeoSolid {
            id: format!("osm_way_{}", way.id),
            triangles,
        });
    }
    solids
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::city::{place_on_terrain, HeightMode};
    use rne_gnss::{EnuFrame, Geodetic};

    const XML: &str = r#"<?xml version="1.0"?>
<osm version="0.6">
 <node id="1" lat="36.0000" lon="140.0000"/>
 <node id="2" lat="36.0000" lon="140.0011"/>
 <node id="3" lat="36.0009" lon="140.0011"/>
 <node id="4" lat="36.0009" lon="140.0000"/>
 <node id="10" lat="36.0002" lon="140.0002"/>
 <node id="11" lat="36.0002" lon="140.0003"/>
 <node id="12" lat="36.0003" lon="140.0003"/>
 <node id="13" lat="36.0003" lon="140.0002"/>
 <way id="100"><nd ref="1"/><nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/></way>
 <way id="101"><nd ref="1"/><nd ref="4"/><nd ref="3"/><tag k="highway" v="footway"/></way>
 <way id="102"><nd ref="3"/><nd ref="1"/><tag k="highway" v="primary"/><tag k="oneway" v="yes"/></way>
 <way id="200"><nd ref="10"/><nd ref="11"/><nd ref="12"/><nd ref="13"/><nd ref="10"/><tag k="building" v="yes"/><tag k="building:levels" v="4"/></way>
</osm>"#;

    #[test]
    fn tagged_nodes_keep_their_tags() {
        let xml = r#"<osm version="0.6">
 <node id="1" lat="36.0" lon="140.0"><tag k="natural" v="tree"/><tag k="leaf_type" v="broadleaved"/></node>
 <node id="2" lat="36.1" lon="140.1"/>
 <node id="3" lat="36.2" lon="140.2"><tag k="highway" v="street_lamp"/></node>
 <node id="4" lat="36.3" lon="140.3"><tag k="natural" v="tree"/></node>
</osm>"#;
        let data = parse_osm_xml(xml).unwrap();
        assert_eq!(data.nodes.len(), 4);
        // Untagged nodes have no entry.
        assert_eq!(data.node_tags.len(), 3);
        assert_eq!(data.node_tags[&1]["leaf_type"], "broadleaved");
        assert_eq!(
            data.tagged_nodes("natural", "tree"),
            vec![(36.0, 140.0), (36.3, 140.3)]
        );
        assert_eq!(
            data.tagged_nodes("highway", "street_lamp"),
            vec![(36.2, 140.2)]
        );
        assert!(data.tagged_nodes("natural", "rock").is_empty());
        // The road fixture has no tagged nodes.
        assert!(parse_osm_xml(XML).unwrap().node_tags.is_empty());
    }

    fn flat_grid() -> ElevationGrid {
        let (columns, rows) = (61, 61);
        ElevationGrid {
            frame: EnuFrame::new(Geodetic::from_degrees(36.00045, 140.00055, 0.0)),
            spacing_m: 5.0,
            columns,
            rows,
            up_m: vec![0.0; columns * rows],
            geoid_height_m: 0.0,
        }
    }

    #[test]
    fn roads_route_by_travel_mode() {
        let data = parse_osm_xml(XML).unwrap();
        assert_eq!(data.ways.len(), 4);
        let grid = flat_grid();
        let foot = RoadGraph::from_osm(&data, &grid, Travel::Foot);
        let car = RoadGraph::from_osm(&data, &grid, Travel::Car);
        let (a, c) = (
            foot.nearest_node(-49.0, -50.0).unwrap(),
            foot.nearest_node(49.0, 50.0).unwrap(),
        );
        // On foot the diagonal primary road is allowed both ways: ~140 m.
        let (_, on_foot) = foot.shortest_path(c, a).unwrap();
        assert!((on_foot - 141.0).abs() < 3.0, "{on_foot}");
        // By car the footway is out and the primary is one-way 3 -> 1, so
        // 1 -> 3 must go round by the residential street (~199 m).
        let (a, c) = (
            car.nearest_node(-49.0, -50.0).unwrap(),
            car.nearest_node(49.0, 50.0).unwrap(),
        );
        let (_, by_car) = car.shortest_path(a, c).unwrap();
        assert!((by_car - 199.0).abs() < 3.0, "{by_car}");
        assert!(car.shortest_path(c, a).unwrap().1 < 150.0);
        assert!(matches!(parse_osm_xml("<x/>"), Err(OsmError::NotOsm)));
    }

    #[test]
    fn buildings_are_extruded_from_the_ground() {
        let data = parse_osm_xml(XML).unwrap();
        let grid = flat_grid();
        let solids = building_solids(&data, &grid, 6.0);
        assert_eq!(solids.len(), 1);
        let placed = place_on_terrain(&grid, &solids, HeightMode::Source);
        assert_eq!(placed.len(), 1);
        // Four levels: 12 m tall, on the ground.
        assert!(
            placed[0].source_offset_m.abs() < 0.01,
            "{}",
            placed[0].source_offset_m
        );
        assert!((placed[0].top_up_m() - placed[0].base_up_m - 12.0).abs() < 0.01);
        assert_eq!(building_height_m(&data.ways[3], 6.0), (12.0, true));
    }
}
