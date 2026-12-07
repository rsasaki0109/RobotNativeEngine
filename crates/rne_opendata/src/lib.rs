//! Offline importers of open geodata for Robot Native Engine.
//!
//! Real places and real days, from data that agencies publish openly:
//!
//! * [`dem`] — GSI elevation tiles (国土地理院 標高タイル) as ENU elevation
//!   grids, physics height fields, `rne_nav` elevation points and GNSS
//!   terrain meshes.
//! * [`city`] — city solids (PLATEAU buildings) placed on the DEM, with a
//!   check of their bases against the DEM ground and a joint GNSS mesh.
//! * [`osm`] — OpenStreetMap roads as a routable graph on the DEM, and
//!   building footprints extruded from it.
//! * [`pointcloud`] — airborne laser point clouds (LAS) in the Japan Plane
//!   Rectangular Coordinate System, as Tokyo publishes its 23 wards, and
//!   the plane coordinates' conversion and map sheets.
//! * [`weather`] — JMA AMeDAS ten-minute surface observations (pressure,
//!   temperature, humidity, wind, precipitation, visibility) and the true
//!   GNSS troposphere they imply.
//!
//! IGS broadcast ephemerides (the real GNSS sky) are read by
//! `rne_gnss::rinex`. This crate does no networking: it parses bytes you
//! fetched, for example with `scripts/fetch_open_geodata.py`. See
//! `docs/OPEN_DATA.md` for sources, licenses and attribution.

#![deny(missing_docs)]

pub mod city;
pub mod dem;
pub mod osm;
pub mod pointcloud;
pub mod weather;

pub use city::{place_on_terrain, terrain_and_city_mesh, GeoSolid, HeightMode, PlacedSolid};
pub use dem::{
    decode_gsi_png, decode_rgb_height, global_pixel, parse_gsi_txt, DemError, DemMosaic, DemTile,
    ElevationGrid, TileId, TILE_SIZE,
};
pub use osm::{
    building_height_m, building_solids, parse_osm_xml, OsmData, OsmError, OsmWay, RoadGraph, Travel,
};
pub use pointcloud::{
    geodetic_to_plane, plane_to_geodetic, sheet_500, sheet_500_bounds, LasError, LasPoint,
    LasPoints, CLASS_GROUND,
};
pub use weather::{
    nearest_observation, parse_amedas_point_json, WeatherError, WeatherObservation,
    AMEDAS_ANEMOMETER_HEIGHT_M, GPS_MINUS_UTC_S, SNOW_BELOW_C, WIND_SHEAR_OPEN,
    WIND_SHEAR_SUBURBAN,
};
