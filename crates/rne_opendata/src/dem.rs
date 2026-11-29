//! Open digital elevation models: GSI elevation tiles.
//!
//! Japan's Geospatial Information Authority (GSI, 国土地理院) publishes the
//! national digital elevation model as open web tiles (標高タイル, used under
//! the GSI content terms, compatible with CC BY 4.0; credit "出典：国土地理院").
//! Each tile is 256 x 256 orthometric heights on the Web Mercator XYZ grid:
//!
//! * `dem` (DEM10B, zoom 0-14, about 10 m) and `dem5a` / `dem5b` (laser
//!   survey, zoom 15, about 5 m), as CSV text (`.txt`, `e` for no data) —
//!   [`parse_gsi_txt`];
//! * the same as `dem_png` / `dem5a_png`, heights packed into RGB as
//!   `x = 2¹⁶R + 2⁸G + B`, `h = 0.01·x` (two's complement over 24 bits,
//!   `x = 2²³` for no data) — [`decode_gsi_png`].
//!
//! A [`DemMosaic`] holds tiles of one zoom and interpolates a height at any
//! latitude and longitude. [`ElevationGrid::sample`] resamples it onto a
//! regular grid in a local ENU frame (exact WGS-84, so Earth curvature is
//! included) for the simulation:
//!
//! * [`ElevationGrid::to_height_field`] — a [`ColliderShape::HeightField`] for
//!   physics and contact (RNE world: `x` east, `y` up, `z` south);
//! * [`ElevationGrid::to_gnss_mesh`] — a [`TriangleMesh`] so mountains and
//!   ridges block, reflect and diffract GNSS signals in `rne_gnss`;
//! * [`ElevationGrid::world_points`] — points for `rne_nav` elevation maps.
//!
//! The crate is an offline importer: it reads tile bytes you have fetched
//! (for example with `scripts/fetch_gsi_dem.py`) and does no networking.

use rne_gnss::{EnuFrame, Geodetic, MeshTriangle, SurfaceMaterial, TriangleMesh};
use rne_math::Vec3;
use rne_physics::ColliderShape;
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::Arc;

/// Samples per tile side.
pub const TILE_SIZE: usize = 256;

/// Errors from tile decoding and grid sampling.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum DemError {
    /// A text tile does not have 256 rows of 256 values.
    #[error("tile {0}: expected 256 x 256 values")]
    BadShape(TileId),
    /// A text value is neither a number nor `e`.
    #[error("tile {tile}: bad value {text:?}")]
    BadValue {
        /// Tile.
        tile: TileId,
        /// Offending text.
        text: String,
    },
    /// A PNG tile could not be decoded or is not 256 x 256 RGB.
    #[error("tile {tile}: {message}")]
    Png {
        /// Tile.
        tile: TileId,
        /// Decoder message.
        message: String,
    },
    /// Tiles of different zoom levels were mixed.
    #[error("tile {0} does not match the mosaic zoom")]
    ZoomMismatch(TileId),
    /// Grid parameters are not finite and positive.
    #[error("invalid grid parameters")]
    InvalidGrid,
    /// The requested grid reaches outside the loaded tiles or into no-data.
    #[error("{missing} of {total} grid samples have no elevation")]
    MissingData {
        /// Samples without data.
        missing: usize,
        /// All samples.
        total: usize,
    },
}

/// Web Mercator XYZ tile address.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TileId {
    /// Zoom level.
    pub z: u8,
    /// Column, west to east.
    pub x: u32,
    /// Row, north to south.
    pub y: u32,
}

impl std::fmt::Display for TileId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}/{}/{}", self.z, self.x, self.y)
    }
}

impl TileId {
    /// The tile containing a point.
    pub fn containing(z: u8, latitude_deg: f64, longitude_deg: f64) -> Self {
        let (px, py) = global_pixel(z, latitude_deg, longitude_deg);
        Self {
            z,
            x: (px / TILE_SIZE as f64).floor() as u32,
            y: (py / TILE_SIZE as f64).floor() as u32,
        }
    }

    /// Every tile of zoom `z` touching the latitude/longitude box, sorted.
    pub fn covering(
        z: u8,
        south_deg: f64,
        west_deg: f64,
        north_deg: f64,
        east_deg: f64,
    ) -> Vec<Self> {
        let a = Self::containing(z, north_deg, west_deg);
        let b = Self::containing(z, south_deg, east_deg);
        let mut out = Vec::new();
        for y in a.y..=b.y {
            for x in a.x..=b.x {
                out.push(Self { z, x, y });
            }
        }
        out.sort();
        out
    }
}

/// Global Web Mercator pixel coordinates (pixel edges at integers) at zoom
/// `z`.
pub fn global_pixel(z: u8, latitude_deg: f64, longitude_deg: f64) -> (f64, f64) {
    let world = (TILE_SIZE as f64) * f64::from(1u32 << z);
    let x = (longitude_deg + 180.0) / 360.0 * world;
    let lat = latitude_deg.to_radians();
    let y = (1.0 - lat.tan().asinh() / PI) / 2.0 * world;
    (x, y)
}

/// One decoded tile: orthometric heights in meters, row-major from the
/// north-west corner, `NaN` where the source has no data (sea, voids).
#[derive(Clone, Debug, PartialEq)]
pub struct DemTile {
    /// Address.
    pub id: TileId,
    /// `256 * 256` heights in meters.
    pub heights_m: Vec<f32>,
}

impl DemTile {
    /// Height of pixel `(column, row)`.
    pub fn at(&self, column: usize, row: usize) -> f32 {
        self.heights_m[row * TILE_SIZE + column]
    }

    /// Number of pixels with data.
    pub fn valid_count(&self) -> usize {
        self.heights_m.iter().filter(|h| h.is_finite()).count()
    }
}

/// Parses a GSI text elevation tile (`.txt`: 256 lines of 256
/// comma-separated heights, `e` for no data).
pub fn parse_gsi_txt(id: TileId, text: &str) -> Result<DemTile, DemError> {
    let mut heights_m = Vec::with_capacity(TILE_SIZE * TILE_SIZE);
    let mut rows = 0;
    for line in text.lines().filter(|l| !l.trim().is_empty()) {
        let before = heights_m.len();
        for value in line.split(',') {
            let value = value.trim();
            if value == "e" {
                heights_m.push(f32::NAN);
            } else {
                heights_m.push(value.parse::<f32>().map_err(|_| DemError::BadValue {
                    tile: id,
                    text: value.to_string(),
                })?);
            }
        }
        if heights_m.len() - before != TILE_SIZE {
            return Err(DemError::BadShape(id));
        }
        rows += 1;
    }
    if rows != TILE_SIZE {
        return Err(DemError::BadShape(id));
    }
    Ok(DemTile { id, heights_m })
}

/// Decodes a GSI PNG elevation tile (`dem_png`, `dem5a_png`, ...).
pub fn decode_gsi_png(id: TileId, bytes: &[u8]) -> Result<DemTile, DemError> {
    let png_error = |message: String| DemError::Png { tile: id, message };
    let mut decoder = png::Decoder::new(std::io::Cursor::new(bytes));
    decoder.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = decoder.read_info().map_err(|e| png_error(e.to_string()))?;
    let size = reader
        .output_buffer_size()
        .ok_or_else(|| png_error("image too large".to_string()))?;
    let mut buffer = vec![0; size];
    let info = reader
        .next_frame(&mut buffer)
        .map_err(|e| png_error(e.to_string()))?;
    if info.width as usize != TILE_SIZE || info.height as usize != TILE_SIZE {
        return Err(png_error(format!(
            "{} x {} pixels",
            info.width, info.height
        )));
    }
    let channels = match info.color_type {
        png::ColorType::Rgb => 3,
        png::ColorType::Rgba => 4,
        other => return Err(png_error(format!("unsupported color type {other:?}"))),
    };
    let mut heights_m = Vec::with_capacity(TILE_SIZE * TILE_SIZE);
    for row in 0..TILE_SIZE {
        let line = &buffer[row * info.line_size..];
        for column in 0..TILE_SIZE {
            let p = &line[column * channels..column * channels + 3];
            heights_m.push(decode_rgb_height(p[0], p[1], p[2]));
        }
    }
    Ok(DemTile { id, heights_m })
}

/// GSI's RGB height encoding: `x = 2¹⁶R + 2⁸G + B`, `h = 0.01·x` below
/// `2²³`, `h = 0.01·(x − 2²⁴)` above it, no data at exactly `2²³`.
pub fn decode_rgb_height(r: u8, g: u8, b: u8) -> f32 {
    let x = (u32::from(r) << 16) | (u32::from(g) << 8) | u32::from(b);
    const HALF: u32 = 1 << 23;
    match x.cmp(&HALF) {
        std::cmp::Ordering::Less => (f64::from(x) * 0.01) as f32,
        std::cmp::Ordering::Equal => f32::NAN,
        std::cmp::Ordering::Greater => ((f64::from(x) - f64::from(1u32 << 24)) * 0.01) as f32,
    }
}

/// Tiles of one zoom level, queried by latitude and longitude.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DemMosaic {
    zoom: Option<u8>,
    tiles: BTreeMap<(u32, u32), DemTile>,
}

impl DemMosaic {
    /// An empty mosaic.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a tile (replacing one at the same address).
    pub fn insert(&mut self, tile: DemTile) -> Result<(), DemError> {
        match self.zoom {
            Some(z) if z != tile.id.z => return Err(DemError::ZoomMismatch(tile.id)),
            _ => self.zoom = Some(tile.id.z),
        }
        self.tiles.insert((tile.id.x, tile.id.y), tile);
        Ok(())
    }

    /// Zoom level of the tiles, if any.
    pub fn zoom(&self) -> Option<u8> {
        self.zoom
    }

    /// Number of tiles.
    pub fn len(&self) -> usize {
        self.tiles.len()
    }

    /// Whether the mosaic has no tiles.
    pub fn is_empty(&self) -> bool {
        self.tiles.is_empty()
    }

    /// Ground sample distance at a latitude, in meters per pixel.
    pub fn pixel_size_m(&self, latitude_deg: f64) -> Option<f64> {
        let z = self.zoom?;
        Some(
            2.0 * PI * 6_378_137.0 * latitude_deg.to_radians().cos()
                / (TILE_SIZE as f64 * f64::from(1u32 << z)),
        )
    }

    fn pixel(&self, column: i64, row: i64) -> Option<f64> {
        let size = TILE_SIZE as i64;
        if column < 0 || row < 0 {
            return None;
        }
        let tile = self
            .tiles
            .get(&((column / size) as u32, (row / size) as u32))?;
        let h = tile.at((column % size) as usize, (row % size) as usize);
        h.is_finite().then_some(f64::from(h))
    }

    /// Orthometric height at a point, bilinear between pixel centres;
    /// `None` outside the tiles or next to a no-data pixel.
    pub fn height_at(&self, latitude_deg: f64, longitude_deg: f64) -> Option<f64> {
        let z = self.zoom?;
        let (px, py) = global_pixel(z, latitude_deg, longitude_deg);
        let (u, v) = (px - 0.5, py - 0.5);
        let (c0, r0) = (u.floor() as i64, v.floor() as i64);
        let (fu, fv) = (u - c0 as f64, v - r0 as f64);
        let h00 = self.pixel(c0, r0)?;
        let h10 = self.pixel(c0 + 1, r0)?;
        let h01 = self.pixel(c0, r0 + 1)?;
        let h11 = self.pixel(c0 + 1, r0 + 1)?;
        Some(
            h00 * (1.0 - fu) * (1.0 - fv)
                + h10 * fu * (1.0 - fv)
                + h01 * (1.0 - fu) * fv
                + h11 * fu * fv,
        )
    }
}

/// A regular elevation grid in a local ENU frame centred on its datum.
///
/// Row 0 is the northern edge and column 0 the western edge; sample
/// `(column, row)` sits at east `(column − (columns−1)/2)·spacing` and north
/// `((rows−1)/2 − row)·spacing`. Heights are ENU up, relative to the datum
/// (so the terrain at the datum is at zero) and include Earth curvature.
#[derive(Clone, Debug, PartialEq)]
pub struct ElevationGrid {
    /// ENU frame of the grid; its origin is on the terrain at the centre.
    pub frame: EnuFrame,
    /// Sample spacing in meters.
    pub spacing_m: f64,
    /// Samples west to east.
    pub columns: usize,
    /// Samples north to south.
    pub rows: usize,
    /// Up heights in meters, row-major.
    pub up_m: Vec<f64>,
    /// Geoid height used to turn orthometric heights into ellipsoidal ones.
    pub geoid_height_m: f64,
}

impl ElevationGrid {
    /// Resamples `mosaic` onto a grid of `size_east_m` x `size_north_m`
    /// centred on the terrain at (`latitude_deg`, `longitude_deg`).
    ///
    /// `geoid_height_m` converts the tiles' orthometric heights to WGS-84
    /// ellipsoidal ones (GSIGEO2011 gives about 40 m around Tokyo); it moves
    /// the frame's datum, not the relative heights. Every sample must have
    /// data.
    pub fn sample(
        mosaic: &DemMosaic,
        latitude_deg: f64,
        longitude_deg: f64,
        size_east_m: f64,
        size_north_m: f64,
        spacing_m: f64,
        geoid_height_m: f64,
    ) -> Result<Self, DemError> {
        Self::sample_layered(
            &[mosaic],
            latitude_deg,
            longitude_deg,
            size_east_m,
            size_north_m,
            spacing_m,
            geoid_height_m,
        )
    }

    /// Like [`Self::sample`], taking each sample from the first mosaic that
    /// has data there: for example the 5 m laser DEM (DEM5A, which leaves
    /// voids over water and dense vegetation) over the 10 m DEM (DEM10B).
    pub fn sample_layered(
        layers: &[&DemMosaic],
        latitude_deg: f64,
        longitude_deg: f64,
        size_east_m: f64,
        size_north_m: f64,
        spacing_m: f64,
        geoid_height_m: f64,
    ) -> Result<Self, DemError> {
        let height_at = |lat: f64, lon: f64| layers.iter().find_map(|m| m.height_at(lat, lon));
        let valid = |v: f64| v.is_finite() && v > 0.0;
        if !(valid(size_east_m)
            && valid(size_north_m)
            && valid(spacing_m)
            && geoid_height_m.is_finite())
        {
            return Err(DemError::InvalidGrid);
        }
        let centre_h = height_at(latitude_deg, longitude_deg).ok_or(DemError::MissingData {
            missing: 1,
            total: 1,
        })?;
        let frame = EnuFrame::new(Geodetic::from_degrees(
            latitude_deg,
            longitude_deg,
            centre_h + geoid_height_m,
        ));
        let columns = (size_east_m / spacing_m).round() as usize + 1;
        let rows = (size_north_m / spacing_m).round() as usize + 1;
        let mut up_m = Vec::with_capacity(columns * rows);
        let mut missing = 0;
        for row in 0..rows {
            for column in 0..columns {
                let east = (column as f64 - 0.5 * (columns - 1) as f64) * spacing_m;
                let north = (0.5 * (rows - 1) as f64 - row as f64) * spacing_m;
                let g = Geodetic::from_ecef(frame.enu_to_ecef(Vec3::new(east, north, 0.0)));
                let (lat, lon) = (g.latitude_rad.to_degrees(), g.longitude_rad.to_degrees());
                match height_at(lat, lon) {
                    Some(h) => {
                        let point = Geodetic::from_degrees(lat, lon, h + geoid_height_m).to_ecef();
                        up_m.push(frame.ecef_to_enu(point).z);
                    }
                    None => {
                        missing += 1;
                        up_m.push(f64::NAN);
                    }
                }
            }
        }
        if missing > 0 {
            return Err(DemError::MissingData {
                missing,
                total: columns * rows,
            });
        }
        Ok(Self {
            frame,
            spacing_m,
            columns,
            rows,
            up_m,
            geoid_height_m,
        })
    }

    /// ENU position, in this grid's frame, of a point given as latitude,
    /// longitude and orthometric height (the datum of GSI and PLATEAU).
    pub fn enu_of(&self, latitude_deg: f64, longitude_deg: f64, orthometric_m: f64) -> Vec3 {
        self.frame.ecef_to_enu(
            Geodetic::from_degrees(
                latitude_deg,
                longitude_deg,
                orthometric_m + self.geoid_height_m,
            )
            .to_ecef(),
        )
    }

    /// Extent along east, in meters.
    pub fn size_east_m(&self) -> f64 {
        (self.columns - 1) as f64 * self.spacing_m
    }

    /// Extent along north, in meters.
    pub fn size_north_m(&self) -> f64 {
        (self.rows - 1) as f64 * self.spacing_m
    }

    /// ENU position of sample `(column, row)`.
    pub fn sample_enu(&self, column: usize, row: usize) -> Vec3 {
        Vec3::new(
            (column as f64 - 0.5 * (self.columns - 1) as f64) * self.spacing_m,
            (0.5 * (self.rows - 1) as f64 - row as f64) * self.spacing_m,
            self.up_m[row * self.columns + column],
        )
    }

    /// Terrain height at ENU (`east_m`, `north_m`), bilinear; `None`
    /// outside the grid.
    pub fn height_at(&self, east_m: f64, north_m: f64) -> Option<f64> {
        let u = east_m / self.spacing_m + 0.5 * (self.columns - 1) as f64;
        let v = 0.5 * (self.rows - 1) as f64 - north_m / self.spacing_m;
        if !(u >= 0.0 && v >= 0.0 && u <= (self.columns - 1) as f64 && v <= (self.rows - 1) as f64)
        {
            return None;
        }
        let c = (u.floor() as usize).min(self.columns - 2);
        let r = (v.floor() as usize).min(self.rows - 2);
        let (fu, fv) = (u - c as f64, v - r as f64);
        let at = |c: usize, r: usize| self.up_m[r * self.columns + c];
        Some(
            at(c, r) * (1.0 - fu) * (1.0 - fv)
                + at(c + 1, r) * fu * (1.0 - fv)
                + at(c, r + 1) * (1.0 - fu) * fv
                + at(c + 1, r + 1) * fu * fv,
        )
    }

    /// Terrain slope at ENU (`east_m`, `north_m`) in radians, from central
    /// differences one spacing apart; `None` near or outside the edge.
    pub fn slope_at(&self, east_m: f64, north_m: f64) -> Option<f64> {
        let d = self.spacing_m;
        let de = (self.height_at(east_m + d, north_m)? - self.height_at(east_m - d, north_m)?)
            / (2.0 * d);
        let dn = (self.height_at(east_m, north_m + d)? - self.height_at(east_m, north_m - d)?)
            / (2.0 * d);
        Some(de.hypot(dn).atan())
    }

    /// Lowest and highest sample, in meters.
    pub fn height_range_m(&self) -> (f64, f64) {
        self.up_m
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &h| {
                (lo.min(h), hi.max(h))
            })
    }

    /// The grid as a [`ColliderShape::HeightField`] centred on the collider
    /// origin, in RNE world axes (`x` east, `y` up, `z` south): columns run
    /// along `x`, rows along `z` from north to south.
    pub fn to_height_field(&self) -> ColliderShape {
        ColliderShape::HeightField {
            nrows: self.rows as u32,
            ncols: self.columns as u32,
            heights_m: Arc::from(self.up_m.clone().into_boxed_slice()),
            scale: Vec3::new(self.size_east_m(), 1.0, self.size_north_m()),
        }
    }

    /// Samples as RNE world points (`x` east, `y` up, `z` south), row-major.
    pub fn world_points(&self) -> Vec<Vec3> {
        let mut points = Vec::with_capacity(self.up_m.len());
        for row in 0..self.rows {
            for column in 0..self.columns {
                let p = self.sample_enu(column, row);
                points.push(Vec3::new(p.x, p.z, -p.y));
            }
        }
        points
    }

    /// The terrain as a GNSS propagation mesh in this grid's ENU frame: two
    /// upward-facing triangles per cell of `stride` x `stride` samples, all
    /// in object `object` so ridges become diffraction edges.
    pub fn to_gnss_mesh(
        &self,
        stride: usize,
        material: SurfaceMaterial,
        object: u32,
    ) -> TriangleMesh {
        let stride = stride.max(1);
        let cols: Vec<usize> = stepped(self.columns, stride);
        let rows: Vec<usize> = stepped(self.rows, stride);
        let mut triangles = Vec::with_capacity(2 * cols.len() * rows.len());
        for r in rows.windows(2) {
            for c in cols.windows(2) {
                // North-west, north-east, south-west, south-east.
                let nw = self.sample_enu(c[0], r[0]);
                let ne = self.sample_enu(c[1], r[0]);
                let sw = self.sample_enu(c[0], r[1]);
                let se = self.sample_enu(c[1], r[1]);
                // Counter-clockwise seen from above: normals point up.
                triangles.extend(MeshTriangle::new([sw, se, ne], material, object));
                triangles.extend(MeshTriangle::new([sw, ne, nw], material, object));
            }
        }
        TriangleMesh::new(triangles)
    }
}

/// Indices `0, stride, 2·stride, …` always ending at `count − 1`.
fn stepped(count: usize, stride: usize) -> Vec<usize> {
    let mut out: Vec<usize> = (0..count).step_by(stride).collect();
    if out.last() != Some(&(count - 1)) {
        out.push(count - 1);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use rne_physics::height_field_surface;

    fn flat_txt(value: &str) -> String {
        let row = vec![value; TILE_SIZE].join(",");
        vec![row; TILE_SIZE].join("\n")
    }

    #[test]
    fn rgb_encoding_matches_the_gsi_specification() {
        assert_eq!(decode_rgb_height(0, 0, 0), 0.0);
        assert!((decode_rgb_height(0, 0x03, 0xE8) - 10.0).abs() < 1e-4); // 1000 → 10 m
        assert!(decode_rgb_height(0x80, 0, 0).is_nan());
        // 2²⁴ − 100 → −1 m.
        assert!((decode_rgb_height(0xFF, 0xFF, 0x9C) + 1.0).abs() < 1e-4);
    }

    #[test]
    fn text_tiles_parse_and_reject_bad_shapes() {
        let id = TileId { z: 14, x: 1, y: 2 };
        let tile = parse_gsi_txt(id, &flat_txt("12.5")).unwrap();
        assert_eq!(tile.valid_count(), TILE_SIZE * TILE_SIZE);
        assert_eq!(tile.at(3, 4), 12.5);
        assert!(parse_gsi_txt(id, &flat_txt("e")).unwrap().at(0, 0).is_nan());
        assert_eq!(parse_gsi_txt(id, "1,2,3"), Err(DemError::BadShape(id)));
        assert!(matches!(
            parse_gsi_txt(id, &flat_txt("x")),
            Err(DemError::BadValue { .. })
        ));
    }

    #[test]
    fn tile_addressing_round_trips_through_global_pixels() {
        // Mt. Tsukuba's Nyotai summit lies in z14 tile 14568/6421.
        let id = TileId::containing(14, 36.2253, 140.1067);
        assert_eq!((id.x, id.y), (14568, 6421));
        let tiles = TileId::covering(14, 36.20, 140.09, 36.24, 140.11);
        assert!(tiles.contains(&id));
        assert!(tiles.windows(2).all(|w| w[0] < w[1]));
    }

    #[test]
    fn a_tilted_plane_is_reproduced_with_curvature() {
        // A synthetic 1 % east-west ramp over one z14 tile.
        let id = TileId::containing(14, 36.0, 140.0);
        let mosaic_tile = DemTile {
            id,
            heights_m: (0..TILE_SIZE * TILE_SIZE)
                .map(|i| 100.0 + 0.07 * (i % TILE_SIZE) as f32)
                .collect(),
        };
        let mut mosaic = DemMosaic::new();
        mosaic.insert(mosaic_tile).unwrap();
        let px = mosaic.pixel_size_m(36.0).unwrap();
        let (x0, y0) = (f64::from(id.x) + 0.5, f64::from(id.y) + 0.5);
        let world = (TILE_SIZE as f64) * f64::from(1u32 << 14);
        let lon = x0 * TILE_SIZE as f64 / world * 360.0 - 180.0;
        let lat = (PI * (1.0 - 2.0 * y0 * TILE_SIZE as f64 / world))
            .sinh()
            .atan()
            .to_degrees();
        let grid = ElevationGrid::sample(&mosaic, lat, lon, 1_000.0, 1_000.0, 50.0, 40.0).unwrap();
        assert_eq!((grid.columns, grid.rows), (21, 21));
        // Slope 0.07 m per pixel.
        let expected = 0.07 / px;
        let east = grid.height_at(400.0, 0.0).unwrap() - grid.height_at(-400.0, 0.0).unwrap();
        assert!((east / 800.0 - expected).abs() < 2e-4, "{east}");
        // North-south only curvature: about d²/2R below the tangent plane.
        let north = grid.height_at(0.0, 500.0).unwrap();
        assert!(
            (north + 500.0_f64.powi(2) / (2.0 * 6.37e6)).abs() < 0.01,
            "{north}"
        );
        assert!(grid.height_at(0.0, 0.0).unwrap().abs() < 1e-6);
        assert!((grid.slope_at(0.0, 0.0).unwrap() - expected.atan()).abs() < 1e-3);
    }

    #[test]
    fn layers_fill_each_others_voids() {
        let id = TileId::containing(14, 36.0, 140.0);
        let mut fine = DemMosaic::new();
        let mut heights = vec![5.0; TILE_SIZE * TILE_SIZE];
        for h in heights
            .iter_mut()
            .skip(TILE_SIZE * 100)
            .take(TILE_SIZE * 50)
        {
            *h = f32::NAN;
        }
        fine.insert(DemTile {
            id,
            heights_m: heights,
        })
        .unwrap();
        let mut coarse = DemMosaic::new();
        coarse
            .insert(DemTile {
                id,
                heights_m: vec![7.0; TILE_SIZE * TILE_SIZE],
            })
            .unwrap();
        // The tile's centre, and a grid well inside it.
        let world = (TILE_SIZE as f64) * f64::from(1u32 << 14);
        let (x0, y0) = (f64::from(id.x) + 0.5, f64::from(id.y) + 0.5);
        let lon = x0 * TILE_SIZE as f64 / world * 360.0 - 180.0;
        let lat = (PI * (1.0 - 2.0 * y0 * TILE_SIZE as f64 / world))
            .sinh()
            .atan()
            .to_degrees();
        let size = 1_200.0;
        let only_fine = ElevationGrid::sample(&fine, lat, lon, size, size, 50.0, 0.0);
        assert!(
            matches!(only_fine, Err(DemError::MissingData { .. })),
            "{only_fine:?}"
        );
        let both =
            ElevationGrid::sample_layered(&[&fine, &coarse], lat, lon, size, size, 50.0, 0.0)
                .unwrap();
        let (lo, hi) = both.height_range_m();
        // Mostly the fine layer, the void filled from the coarse one (2 m higher).
        assert!(hi - lo > 1.9 && hi - lo < 2.1, "{lo} {hi}");
    }

    #[test]
    fn missing_tiles_are_reported() {
        let mut mosaic = DemMosaic::new();
        let id = TileId::containing(14, 36.0, 140.0);
        mosaic
            .insert(DemTile {
                id,
                heights_m: vec![5.0; TILE_SIZE * TILE_SIZE],
            })
            .unwrap();
        assert!(matches!(
            ElevationGrid::sample(&mosaic, 36.0, 140.0, 20_000.0, 100.0, 100.0, 0.0),
            Err(DemError::MissingData { .. })
        ));
        assert_eq!(
            mosaic.insert(DemTile {
                id: TileId { z: 13, ..id },
                heights_m: vec![],
            }),
            Err(DemError::ZoomMismatch(TileId { z: 13, ..id }))
        );
    }

    fn ramp_grid() -> ElevationGrid {
        let frame = EnuFrame::new(Geodetic::from_degrees(36.0, 140.0, 0.0));
        let (columns, rows) = (5, 3);
        // Height = east coordinate / 10 + 2·north/10.
        let mut up_m = Vec::new();
        for row in 0..rows {
            for column in 0..columns {
                let east = (column as f64 - 2.0) * 10.0;
                let north = (1.0 - row as f64) * 10.0;
                up_m.push(0.1 * east + 0.2 * north);
            }
        }
        ElevationGrid {
            frame,
            spacing_m: 10.0,
            columns,
            rows,
            up_m,
            geoid_height_m: 0.0,
        }
    }

    #[test]
    fn height_field_matches_the_grid_in_world_axes() {
        let grid = ramp_grid();
        let shape = grid.to_height_field();
        for (east, north) in [(0.0, 0.0), (12.0, -7.0), (-18.0, 9.0)] {
            let s = height_field_surface(&shape, east, -north).unwrap();
            let h = grid.height_at(east, north).unwrap();
            assert!((s.height_m - h).abs() < 1e-9, "{east},{north}");
        }
        let points = grid.world_points();
        assert_eq!(points.len(), 15);
        // Row 0 is north: world z = −north = −10.
        assert!((points[0].z + 10.0).abs() < 1e-9 && (points[0].x + 20.0).abs() < 1e-9);
    }

    #[test]
    fn gnss_mesh_is_an_upward_surface_that_blocks_low_rays() {
        let grid = ramp_grid();
        let mesh = grid.to_gnss_mesh(1, SurfaceMaterial::GROUND, 7);
        assert_eq!(mesh.triangles().len(), 2 * 4 * 2);
        assert!(mesh.triangles().iter().all(|t| t.normal.z > 0.0));
        // A ray from below the ramp's north-east corner toward the north-east
        // and upward hits it; one from well above does not.
        let below = Vec3::new(0.0, 0.0, -1.0);
        assert!(mesh
            .raycast(below, Vec3::new(0.0, 0.0, 1.0), 100.0)
            .is_some());
        assert!(mesh
            .raycast(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, 100.0)
            .is_none());
        let coarse = grid.to_gnss_mesh(3, SurfaceMaterial::GROUND, 7);
        // Columns 0, 3, 4 and rows 0, 2: 2 x 1 cells.
        assert_eq!(coarse.triangles().len(), 4);
    }
}

#[cfg(test)]
mod real_tiles {
    use super::*;

    const TILES: [(u32, u32, &[u8]); 4] = [
        (
            14567,
            6420,
            include_bytes!("../../../assets/terrain/gsi_dem_png/14/14567/6420.png"),
        ),
        (
            14568,
            6420,
            include_bytes!("../../../assets/terrain/gsi_dem_png/14/14568/6420.png"),
        ),
        (
            14567,
            6421,
            include_bytes!("../../../assets/terrain/gsi_dem_png/14/14567/6421.png"),
        ),
        (
            14568,
            6421,
            include_bytes!("../../../assets/terrain/gsi_dem_png/14/14568/6421.png"),
        ),
    ];

    fn mosaic() -> DemMosaic {
        let mut mosaic = DemMosaic::new();
        for (x, y, bytes) in TILES {
            mosaic
                .insert(decode_gsi_png(TileId { z: 14, x, y }, bytes).unwrap())
                .unwrap();
        }
        mosaic
    }

    #[test]
    fn mount_tsukuba_has_its_surveyed_heights() {
        let mosaic = mosaic();
        // Nyotai-san 877 m and Nantai-san 871 m (GSI survey): the highest
        // DEM point within 150 m of each must match within the 10 m DEM's
        // smoothing of a rocky summit.
        let peak_near = |lat: f64, lon: f64| {
            let mut best = f64::MIN;
            for i in -30..=30 {
                for j in -30..=30 {
                    let h = mosaic.height_at(lat + f64::from(i) * 5e-5, lon + f64::from(j) * 5e-5);
                    best = best.max(h.unwrap());
                }
            }
            best
        };
        let nyotai = peak_near(36.2253, 140.1067);
        let nantai = peak_near(36.2259, 140.0985);
        assert!((nyotai - 877.0).abs() < 6.0, "{nyotai}");
        assert!((nantai - 871.0).abs() < 6.0, "{nantai}");
        // Tsukuba-san shrine at the southern foot, about 270 m.
        let shrine = mosaic.height_at(36.2122, 140.1006).unwrap();
        assert!((shrine - 270.0).abs() < 40.0, "{shrine}");
    }
}
