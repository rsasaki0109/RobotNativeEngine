//! Example 172: OpenStreetMap at Kita-Sanjo — roads to drive on, and a
//! second map of the buildings to check PLATEAU against.
//!
//! An OSM extract of the 700 m square around Kita-Sanjo Station
//! (`assets/osm/kita_sanjo.osm`, © OpenStreetMap contributors, ODbL 1.0) on
//! the GSI DEM, with the PLATEAU buildings of example 168:
//!
//! 1. **Buildings, two maps.** Every OSM building footprint is extruded from
//!    the DEM (`building_solids`) and matched with the PLATEAU building
//!    under its centre; their heights are compared.
//! 2. **Roads.** The OSM highways become routable graphs on the ground
//!    (`RoadGraph`, on foot and by car with one-way streets). Between the
//!    depot and drop points of example 169, a sidewalk robot at 1.5 m/s
//!    and a car at 8 m/s follow the roads, the drone flies straight.
//!
//! Run: `cargo run --release -p sanjo_osm_routes --example 172_sanjo_osm_routes`

use rne_opendata::{
    building_height_m, building_solids, decode_gsi_png, parse_osm_xml, place_on_terrain, DemMosaic,
    ElevationGrid, GeoSolid, HeightMode, OsmData, PlacedSolid, RoadGraph, TileId, Travel,
};

const OSM: &str = include_str!("../../assets/osm/kita_sanjo.osm");
const BUILDINGS: &str =
    include_str!("../46_plateau_drone_gif/assets/sanjo_2025/56383756_bldg_6697.gml");
const TILES: [(u32, u32, &[u8]); 4] = [
    (
        29031,
        12681,
        include_bytes!("../../assets/terrain/gsi_dem5a_png/15/29031/12681.png"),
    ),
    (
        29032,
        12681,
        include_bytes!("../../assets/terrain/gsi_dem5a_png/15/29032/12681.png"),
    ),
    (
        29031,
        12682,
        include_bytes!("../../assets/terrain/gsi_dem5a_png/15/29031/12682.png"),
    ),
    (
        29032,
        12682,
        include_bytes!("../../assets/terrain/gsi_dem5a_png/15/29032/12682.png"),
    ),
];
const COARSE_TILES: [(u32, u32, &[u8]); 4] = [
    (
        14515,
        6340,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14515/6340.png"),
    ),
    (
        14516,
        6340,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14516/6340.png"),
    ),
    (
        14515,
        6341,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14515/6341.png"),
    ),
    (
        14516,
        6341,
        include_bytes!("../../assets/terrain/gsi_dem_png/14/14516/6341.png"),
    ),
];
const CENTRE_DEG: (f64, f64) = (37.6319, 138.9551);
const GEOID_M: f64 = 38.7;
/// Example 169's depot and drop points (ENU east, north).
const STOPS: [(f64, f64); 4] = [
    (-130.0, -110.0),
    (60.0, -40.0),
    (70.0, 100.0),
    (-60.0, 60.0),
];
const ROBOT_M_S: f64 = 1.5;
const CAR_M_S: f64 = 8.0;
const DRONE_M_S: f64 = 10.0;

fn mosaic(z: u8, tiles: &[(u32, u32, &[u8])]) -> DemMosaic {
    let mut mosaic = DemMosaic::new();
    for &(x, y, bytes) in tiles {
        mosaic
            .insert(decode_gsi_png(TileId { z, x, y }, bytes).expect("bundled tile"))
            .expect("one zoom");
    }
    mosaic
}

fn grid() -> ElevationGrid {
    let (fine, coarse) = (mosaic(15, &TILES), mosaic(14, &COARSE_TILES));
    ElevationGrid::sample_layered(
        &[&fine, &coarse],
        CENTRE_DEG.0,
        CENTRE_DEG.1,
        700.0,
        700.0,
        4.0,
        GEOID_M,
    )
    .expect("grid inside the tiles")
}

fn plateau(grid: &ElevationGrid) -> Vec<PlacedSolid> {
    let solids: Vec<GeoSolid> = rne_plateau::parse_building_triangles(BUILDINGS)
        .expect("bundled CityGML")
        .into_iter()
        .map(|b| GeoSolid {
            id: b.id,
            triangles: b.triangles.iter().map(|t| t.vertices).collect(),
        })
        .collect();
    place_on_terrain(grid, &solids, HeightMode::Source)
}

/// OSM against PLATEAU.
#[derive(Clone, Debug, Default)]
struct MapCheck {
    osm_buildings: usize,
    tagged: usize,
    matched: usize,
    height_median_abs_m: f64,
    height_within_1m: f64,
}

fn check_buildings(osm: &OsmData, grid: &ElevationGrid, plateau: &[PlacedSolid]) -> MapCheck {
    // Only the PLATEAU mesh's own area: OSM covers more of the square.
    let (mut lo, mut hi) = (
        (f64::INFINITY, f64::INFINITY),
        (f64::NEG_INFINITY, f64::NEG_INFINITY),
    );
    for p in plateau {
        lo = (lo.0.min(p.footprint_min_m.x), lo.1.min(p.footprint_min_m.y));
        hi = (hi.0.max(p.footprint_max_m.x), hi.1.max(p.footprint_max_m.y));
    }
    let tagged: std::collections::BTreeMap<String, bool> = osm
        .ways
        .iter()
        .filter(|w| w.tag("building").is_some())
        .map(|w| (format!("osm_way_{}", w.id), building_height_m(w, 6.0).1))
        .collect();
    let solids = place_on_terrain(grid, &building_solids(osm, grid, 6.0), HeightMode::Source);
    let mut check = MapCheck::default();
    let mut differences = Vec::new();
    for s in &solids {
        let (e, n) = (
            0.5 * (s.footprint_min_m.x + s.footprint_max_m.x),
            0.5 * (s.footprint_min_m.y + s.footprint_max_m.y),
        );
        if e < lo.0 || e > hi.0 || n < lo.1 || n > hi.1 {
            continue;
        }
        check.osm_buildings += 1;
        let is_tagged = tagged.get(&s.id).copied().unwrap_or(false);
        check.tagged += usize::from(is_tagged);
        // The smallest PLATEAU footprint containing the OSM centre.
        let Some(p) = plateau
            .iter()
            .filter(|p| p.covers(e, n, 0.0))
            .min_by(|a, b| area(a).total_cmp(&area(b)))
        else {
            continue;
        };
        check.matched += 1;
        if is_tagged {
            differences.push(((s.top_up_m() - s.base_up_m) - (p.top_up_m() - p.base_up_m)).abs());
        }
    }
    differences.sort_by(f64::total_cmp);
    if !differences.is_empty() {
        check.height_median_abs_m = differences[differences.len() / 2];
        check.height_within_1m =
            differences.iter().filter(|d| **d <= 1.0).count() as f64 / differences.len() as f64;
    }
    check
}

fn area(p: &PlacedSolid) -> f64 {
    (p.footprint_max_m.x - p.footprint_min_m.x) * (p.footprint_max_m.y - p.footprint_min_m.y)
}

/// One delivery leg by robot, car and drone.
#[derive(Clone, Copy, Debug)]
struct Leg {
    straight_m: f64,
    foot_m: f64,
    car_m: f64,
}

fn legs(osm: &OsmData, grid: &ElevationGrid) -> Vec<Leg> {
    let foot = RoadGraph::from_osm(osm, grid, Travel::Foot);
    let car = RoadGraph::from_osm(osm, grid, Travel::Car);
    let mut route = STOPS.to_vec();
    route.push(STOPS[0]);
    route
        .windows(2)
        .map(|w| {
            let path = |g: &RoadGraph| {
                let a = g.nearest_node(w[0].0, w[0].1).expect("roads nearby");
                let b = g.nearest_node(w[1].0, w[1].1).expect("roads nearby");
                // Plus the walk from each stop to its nearest road node.
                let access = (g.nodes_m[a].x - w[0].0).hypot(g.nodes_m[a].y - w[0].1)
                    + (g.nodes_m[b].x - w[1].0).hypot(g.nodes_m[b].y - w[1].1);
                g.shortest_path(a, b).expect("connected roads").1 + access
            };
            Leg {
                straight_m: (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1),
                foot_m: path(&foot),
                car_m: path(&car),
            }
        })
        .collect()
}

fn main() {
    let grid = grid();
    let osm = parse_osm_xml(OSM).expect("bundled OSM extract");
    let plateau = plateau(&grid);
    let foot = RoadGraph::from_osm(&osm, &grid, Travel::Foot);
    println!(
        "OSM extract: {} nodes, {} ways; foot graph {} nodes / {} edges",
        osm.nodes.len(),
        osm.ways.len(),
        foot.nodes_m.len(),
        foot.edges.len()
    );
    let check = check_buildings(&osm, &grid, &plateau);
    println!(
        "Buildings in PLATEAU's area: {} in OSM ({} with a height or levels tag), {} on a PLATEAU building;\n  tagged heights vs PLATEAU: median |difference| {:.2} m, {:.0} % within 1 m",
        check.osm_buildings,
        check.tagged,
        check.matched,
        check.height_median_abs_m,
        100.0 * check.height_within_1m
    );
    println!(
        "\n{:<17} {:>9} {:>9} {:>9} | {:>9} {:>9} {:>9}",
        "leg", "straight", "on foot", "by car", "drone", "robot", "car"
    );
    let names = [
        "depot -> drop 1",
        "drop 1 -> drop 2",
        "drop 2 -> drop 3",
        "drop 3 -> depot",
    ];
    let mut total = (0.0, 0.0, 0.0);
    for (name, leg) in names.iter().zip(legs(&osm, &grid)) {
        total.0 += leg.straight_m;
        total.1 += leg.foot_m;
        total.2 += leg.car_m;
        println!(
            "{name:<17} {:>7.0} m {:>7.0} m {:>7.0} m | {:>7.0} s {:>7.0} s {:>7.0} s",
            leg.straight_m,
            leg.foot_m,
            leg.car_m,
            leg.straight_m / DRONE_M_S,
            leg.foot_m / ROBOT_M_S,
            leg.car_m / CAR_M_S
        );
    }
    println!(
        "{:<17} {:>7.0} m {:>7.0} m {:>7.0} m   (roads are {:.2}x / {:.2}x the straight line)",
        "total",
        total.0,
        total.1,
        total.2,
        total.1 / total.0,
        total.2 / total.0
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn osm_agrees_with_plateau_and_routes_are_longer_than_the_crow_flies() {
        let grid = grid();
        let osm = parse_osm_xml(OSM).unwrap();
        let check = check_buildings(&osm, &grid, &plateau(&grid));
        assert!(check.osm_buildings > 50, "{check:?}");
        assert!(
            check.matched as f64 > 0.7 * check.osm_buildings as f64,
            "{check:?}"
        );
        for leg in legs(&osm, &grid) {
            assert!(leg.foot_m >= leg.straight_m * 0.98, "{leg:?}");
            assert!(leg.car_m >= leg.foot_m - 1.0, "{leg:?}");
            assert!(leg.foot_m < 3.0 * leg.straight_m, "{leg:?}");
        }
    }
}
