//! Airborne laser point clouds (LAS) in the Japan Plane Rectangular
//! Coordinate System, as Tokyo publishes its 23 wards (東京都デジタルツイン
//! 区部点群データ, 1/500 map sheets in zone IX).
//!
//! * [`LasPoints`] streams the points of a LAS 1.0-1.4 file in point data
//!   formats 0-3 (`x`, `y`, `z`, intensity, return number, number of
//!   returns, classification), so a 200 MB sheet need not be held as
//!   structs.
//! * [`plane_to_geodetic`] and [`geodetic_to_plane`] convert between the
//!   plane coordinates (JGD2011, zones I-XIX) and latitude and longitude.
//! * [`sheet_500`] names the 1/500 map sheet (`09LD1648`) a plane point lies
//!   in, and [`sheet_500_bounds`] gives a sheet's extent, to find the files
//!   that cover a place.

use thiserror::Error;

/// Why a LAS file could not be read.
#[derive(Debug, Error, PartialEq, Eq)]
pub enum LasError {
    /// The bytes do not start with the `LASF` signature or are too short.
    #[error("not a LAS file")]
    NotLas,
    /// A point data format this reader does not decode (only 0-3).
    #[error("LAS point data format {0} is not supported (0-3 are)")]
    UnsupportedFormat(u8),
    /// The header points past the end of the bytes.
    #[error("LAS file is truncated: {0} points of {1} bytes from {2} do not fit")]
    Truncated(u64, u16, u32),
}

/// One LAS point, in the file's coordinate system (for the Tokyo data,
/// plane rectangular zone IX: `x` east and `y` north in meters, `z` the
/// orthometric height).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LasPoint {
    /// Easting, m.
    pub x: f64,
    /// Northing, m.
    pub y: f64,
    /// Height, m.
    pub z: f64,
    /// Return strength (sensor units).
    pub intensity: u16,
    /// Which return of its pulse this is, from 1.
    pub return_number: u8,
    /// How many returns its pulse had.
    pub number_of_returns: u8,
    /// ASPRS class: 1 unclassified, 2 ground, 3-5 vegetation, 6 building,
    /// 7 noise, 9 water, ...
    pub classification: u8,
}

/// The ASPRS class of ground points.
pub const CLASS_GROUND: u8 = 2;

/// A LAS file's points, decoded as they are read.
#[derive(Clone, Debug)]
pub struct LasPoints<'a> {
    bytes: &'a [u8],
    offset: usize,
    length: usize,
    count: u64,
    next: u64,
    scale: [f64; 3],
    origin: [f64; 3],
    timed: bool,
}

impl<'a> LasPoints<'a> {
    /// Reads a LAS header and prepares to stream its points.
    ///
    /// # Errors
    ///
    /// [`LasError`] when the bytes are not LAS, use a point format other
    /// than 0-3, or end before the last point.
    pub fn new(bytes: &'a [u8]) -> Result<Self, LasError> {
        if bytes.len() < 227 || &bytes[0..4] != b"LASF" {
            return Err(LasError::NotLas);
        }
        let u16_at = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
        let u32_at = |i: usize| u32::from_le_bytes(bytes[i..i + 4].try_into().unwrap_or([0; 4]));
        let f64_at = |i: usize| f64::from_le_bytes(bytes[i..i + 8].try_into().unwrap_or([0; 8]));
        let offset = u32_at(96);
        let format = bytes[104] & 0x3f;
        let length = u16_at(105);
        if format > 3 {
            return Err(LasError::UnsupportedFormat(format));
        }
        let mut count = u64::from(u32_at(107));
        // LAS 1.4 keeps a 64-bit count further on when the legacy one is 0.
        if count == 0 && bytes[25] >= 4 && bytes.len() >= 255 {
            count = u64::from_le_bytes(bytes[247..255].try_into().unwrap_or([0; 8]));
        }
        let end = u64::from(offset) + count * u64::from(length);
        if end > bytes.len() as u64 || usize::from(length) < 20 {
            return Err(LasError::Truncated(count, length, offset));
        }
        Ok(Self {
            bytes,
            offset: offset as usize,
            length: usize::from(length),
            count,
            next: 0,
            scale: [f64_at(131), f64_at(139), f64_at(147)],
            origin: [f64_at(155), f64_at(163), f64_at(171)],
            timed: matches!(format, 1 | 3) && length >= 28,
        })
    }

    /// How many points the file has.
    pub fn len(&self) -> u64 {
        self.count
    }

    /// The points with the GPS time each was measured, s (`None` in point
    /// formats 0 and 2, which have none): places flown over more than once
    /// show what moved in between.
    pub fn with_gps_time(mut self) -> impl Iterator<Item = (LasPoint, Option<f64>)> + 'a {
        std::iter::from_fn(move || {
            let start = self.offset + self.next as usize * self.length;
            let point = self.next()?;
            let time = self
                .timed
                .then(|| self.bytes.get(start + 20..start + 28)?.try_into().ok())
                .flatten()
                .map(f64::from_le_bytes);
            Some((point, time))
        })
    }

    /// Whether the file has no points.
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }
}

impl Iterator for LasPoints<'_> {
    type Item = LasPoint;

    fn next(&mut self) -> Option<LasPoint> {
        if self.next >= self.count {
            return None;
        }
        let start = self.offset + self.next as usize * self.length;
        self.next += 1;
        let p = &self.bytes[start..start + self.length];
        let i32_at = |i: usize| i32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
        let coordinate =
            |axis: usize| f64::from(i32_at(4 * axis)) * self.scale[axis] + self.origin[axis];
        Some(LasPoint {
            x: coordinate(0),
            y: coordinate(1),
            z: coordinate(2),
            intensity: u16::from_le_bytes([p[12], p[13]]),
            return_number: p[14] & 0x07,
            number_of_returns: (p[14] >> 3) & 0x07,
            classification: p[15] & 0x1f,
        })
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let left = (self.count - self.next) as usize;
        (left, Some(left))
    }
}

/// The origins of the Japan Plane Rectangular Coordinate System's zones
/// I-XIX (latitude, longitude in degrees).
const ZONE_ORIGINS: [(f64, f64); 19] = [
    (33.0, 129.5),
    (33.0, 131.0),
    (36.0, 132.0 + 10.0 / 60.0),
    (33.0, 133.5),
    (36.0, 134.0 + 20.0 / 60.0),
    (36.0, 136.0),
    (36.0, 137.0 + 10.0 / 60.0),
    (36.0, 138.5),
    (36.0, 139.0 + 50.0 / 60.0),
    (40.0, 140.0 + 50.0 / 60.0),
    (44.0, 140.0 + 15.0 / 60.0),
    (44.0, 142.0 + 15.0 / 60.0),
    (44.0, 144.0 + 15.0 / 60.0),
    (26.0, 142.0),
    (26.0, 127.5),
    (26.0, 124.0),
    (26.0, 131.0),
    (20.0, 136.0),
    (26.0, 154.0),
];

/// GRS80 semi-major axis, m.
const GRS80_A: f64 = 6_378_137.0;
/// GRS80 flattening.
const GRS80_F: f64 = 1.0 / 298.257_222_101;
/// The plane system's scale factor on its central meridian.
const PLANE_K0: f64 = 0.9999;

fn zone_origin(zone: u8) -> Option<(f64, f64)> {
    ZONE_ORIGINS.get(usize::from(zone).checked_sub(1)?).copied()
}

/// Meridian arc length from the equator to latitude `phi` (rad), m.
fn meridian_arc(phi: f64) -> f64 {
    let e2 = GRS80_F * (2.0 - GRS80_F);
    let (e4, e6) = (e2 * e2, e2 * e2 * e2);
    GRS80_A
        * ((1.0 - e2 / 4.0 - 3.0 * e4 / 64.0 - 5.0 * e6 / 256.0) * phi
            - (3.0 * e2 / 8.0 + 3.0 * e4 / 32.0 + 45.0 * e6 / 1024.0) * (2.0 * phi).sin()
            + (15.0 * e4 / 256.0 + 45.0 * e6 / 1024.0) * (4.0 * phi).sin()
            - (35.0 * e6 / 3072.0) * (6.0 * phi).sin())
}

/// Latitude and longitude (degrees, JGD2011) of a point in plane
/// rectangular zone `zone` (1-19): `x` east and `y` north of the zone's
/// origin, m (the survey convention calls these Y and X). Transverse
/// Mercator on GRS80, scale 0.9999; well under a millimetre within a zone.
/// `None` for a zone outside 1-19.
pub fn plane_to_geodetic(zone: u8, x: f64, y: f64) -> Option<(f64, f64)> {
    let (lat0, lon0) = zone_origin(zone)?;
    let e2 = GRS80_F * (2.0 - GRS80_F);
    let ep2 = e2 / (1.0 - e2);
    let m = meridian_arc(lat0.to_radians()) + y / PLANE_K0;
    let mu = m / (GRS80_A * (1.0 - e2 / 4.0 - 3.0 * e2 * e2 / 64.0 - 5.0 * e2 * e2 * e2 / 256.0));
    let e1 = (1.0 - (1.0 - e2).sqrt()) / (1.0 + (1.0 - e2).sqrt());
    let phi1 = mu
        + (3.0 * e1 / 2.0 - 27.0 * e1.powi(3) / 32.0) * (2.0 * mu).sin()
        + (21.0 * e1 * e1 / 16.0 - 55.0 * e1.powi(4) / 32.0) * (4.0 * mu).sin()
        + (151.0 * e1.powi(3) / 96.0) * (6.0 * mu).sin()
        + (1097.0 * e1.powi(4) / 512.0) * (8.0 * mu).sin();
    let (sin1, cos1, tan1) = (phi1.sin(), phi1.cos(), phi1.tan());
    let c1 = ep2 * cos1 * cos1;
    let t1 = tan1 * tan1;
    let w = 1.0 - e2 * sin1 * sin1;
    let n1 = GRS80_A / w.sqrt();
    let r1 = GRS80_A * (1.0 - e2) / w.powf(1.5);
    let d = x / (n1 * PLANE_K0);
    let phi = phi1
        - (n1 * tan1 / r1)
            * (d * d / 2.0
                - (5.0 + 3.0 * t1 + 10.0 * c1 - 4.0 * c1 * c1 - 9.0 * ep2) * d.powi(4) / 24.0
                + (61.0 + 90.0 * t1 + 298.0 * c1 + 45.0 * t1 * t1 - 252.0 * ep2 - 3.0 * c1 * c1)
                    * d.powi(6)
                    / 720.0);
    let lambda = (d - (1.0 + 2.0 * t1 + c1) * d.powi(3) / 6.0
        + (5.0 - 2.0 * c1 + 28.0 * t1 - 3.0 * c1 * c1 + 8.0 * ep2 + 24.0 * t1 * t1) * d.powi(5)
            / 120.0)
        / cos1;
    Some((phi.to_degrees(), lon0 + lambda.to_degrees()))
}

/// The plane rectangular coordinates (`x` east, `y` north, m) of a
/// latitude and longitude (degrees) in zone `zone` (1-19); the inverse of
/// [`plane_to_geodetic`]. `None` for a zone outside 1-19.
pub fn geodetic_to_plane(zone: u8, lat: f64, lon: f64) -> Option<(f64, f64)> {
    let (lat0, lon0) = zone_origin(zone)?;
    let e2 = GRS80_F * (2.0 - GRS80_F);
    let ep2 = e2 / (1.0 - e2);
    let phi = lat.to_radians();
    let (sin, cos, tan) = (phi.sin(), phi.cos(), phi.tan());
    let n = GRS80_A / (1.0 - e2 * sin * sin).sqrt();
    let t = tan * tan;
    let c = ep2 * cos * cos;
    let a = (lon - lon0).to_radians() * cos;
    let x = PLANE_K0
        * n
        * (a + (1.0 - t + c) * a.powi(3) / 6.0
            + (5.0 - 18.0 * t + t * t + 72.0 * c - 58.0 * ep2) * a.powi(5) / 120.0);
    let y = PLANE_K0
        * (meridian_arc(phi) - meridian_arc(lat0.to_radians())
            + n * tan
                * (a * a / 2.0
                    + (5.0 - t + 9.0 * c + 4.0 * c * c) * a.powi(4) / 24.0
                    + (61.0 - 58.0 * t + t * t + 600.0 * c - 330.0 * ep2) * a.powi(6) / 720.0));
    Some((x, y))
}

/// The 1/500 national base map sheet (国土基本図図郭) a plane point lies
/// in, e.g. `09LD1648`: the zone, the 1/50,000 sheet (row letter A-T from
/// 300 km north, column letter A-H from 160 km west; 30 x 40 km), the
/// 1/5,000 sheet in it (row and column digit; 3 x 4 km) and the 1/500
/// sheet in that (row and column digit; 300 x 400 m). `None` outside the
/// sheet grid.
pub fn sheet_500(zone: u8, x: f64, y: f64) -> Option<String> {
    let row = ((300_000.0 - y) / 30_000.0).floor();
    let column = ((x + 160_000.0) / 40_000.0).floor();
    if !(0.0..20.0).contains(&row) || !(0.0..8.0).contains(&column) {
        return None;
    }
    let down = 300_000.0 - y - row * 30_000.0;
    let east = x + 160_000.0 - column * 40_000.0;
    Some(format!(
        "{zone:02}{}{}{}{}{}{}",
        char::from(b'A' + row as u8),
        char::from(b'A' + column as u8),
        (down / 3000.0).floor(),
        (east / 4000.0).floor(),
        ((down % 3000.0) / 300.0).floor(),
        ((east % 4000.0) / 400.0).floor(),
    ))
}

/// A 1/500 sheet's extent in its zone's plane coordinates:
/// `(x_min, y_min, x_max, y_max)`, m. `None` for a malformed name.
pub fn sheet_500_bounds(name: &str) -> Option<(f64, f64, f64, f64)> {
    let b = name.as_bytes();
    if b.len() != 8 || !b[2].is_ascii_uppercase() || !b[3].is_ascii_uppercase() {
        return None;
    }
    let digit = |i: usize| b[i].is_ascii_digit().then(|| f64::from(b[i] - b'0'));
    let row = f64::from(b[2] - b'A');
    let column = f64::from(b[3] - b'A');
    let top = 300_000.0 - row * 30_000.0 - digit(4)? * 3000.0 - digit(6)? * 300.0;
    let left = -160_000.0 + column * 40_000.0 + digit(5)? * 4000.0 + digit(7)? * 400.0;
    Some((left, top - 300.0, left + 400.0, top))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A LAS 1.2 file in point format 3 with the given points (x, y, z in
    /// mm, return byte, class).
    fn las(points: &[(i32, i32, i32, u8, u8)]) -> Vec<u8> {
        let mut header = vec![0_u8; 227];
        header[0..4].copy_from_slice(b"LASF");
        header[24] = 1;
        header[25] = 2;
        header[94..96].copy_from_slice(&227_u16.to_le_bytes());
        header[96..100].copy_from_slice(&227_u32.to_le_bytes());
        header[104] = 3;
        header[105..107].copy_from_slice(&34_u16.to_le_bytes());
        header[107..111].copy_from_slice(&(points.len() as u32).to_le_bytes());
        for (i, s) in [0.001_f64; 3].iter().enumerate() {
            header[131 + 8 * i..139 + 8 * i].copy_from_slice(&s.to_le_bytes());
        }
        header[155..163].copy_from_slice(&(-12_000.0_f64).to_le_bytes());
        for &(x, y, z, returns, class) in points {
            let mut p = vec![0_u8; 34];
            p[0..4].copy_from_slice(&x.to_le_bytes());
            p[4..8].copy_from_slice(&y.to_le_bytes());
            p[8..12].copy_from_slice(&z.to_le_bytes());
            p[12..14].copy_from_slice(&700_u16.to_le_bytes());
            p[14] = returns;
            p[15] = class;
            header.extend(p);
        }
        header
    }

    #[test]
    fn las_points_decode_scale_offset_returns_and_class() {
        let bytes = las(&[
            (-400_000, -34_200_123, 41_500, 0b0001_0010, 2),
            (1, 2, 3, 0b0000_1001, 5),
        ]);
        let points: Vec<LasPoint> = LasPoints::new(&bytes).unwrap().collect();
        assert_eq!(points.len(), 2);
        assert!((points[0].x - -12_400.0).abs() < 1e-9);
        assert!((points[0].y - -34_200.123).abs() < 1e-9);
        assert!((points[0].z - 41.5).abs() < 1e-9);
        assert_eq!(points[0].intensity, 700);
        assert_eq!(
            (points[0].return_number, points[0].number_of_returns),
            (2, 2)
        );
        assert_eq!(points[0].classification, CLASS_GROUND);
        assert_eq!(
            (points[1].return_number, points[1].number_of_returns),
            (1, 1)
        );
        assert_eq!(points[1].classification, 5);
    }

    #[test]
    fn points_come_with_their_gps_time_where_the_format_has_it() {
        let mut bytes = las(&[(1000, 2000, 3000, 0x11, 2), (0, 0, 0, 0x11, 1)]);
        bytes[227 + 34 + 20..227 + 34 + 28].copy_from_slice(&523_000.5_f64.to_le_bytes());
        let times: Vec<_> = LasPoints::new(&bytes)
            .unwrap()
            .with_gps_time()
            .map(|(p, t)| (p.classification, t))
            .collect();
        assert_eq!(times, [(2, Some(0.0)), (1, Some(523_000.5))]);
        bytes[104] = 2;
        let mut untimed = LasPoints::new(&bytes).unwrap().with_gps_time();
        assert_eq!(untimed.next().unwrap().1, None);
    }

    #[test]
    fn las_errors_are_named() {
        assert_eq!(LasPoints::new(b"not a las").unwrap_err(), LasError::NotLas);
        let mut bytes = las(&[(0, 0, 0, 9, 1)]);
        bytes[104] = 6;
        assert_eq!(
            LasPoints::new(&bytes).unwrap_err(),
            LasError::UnsupportedFormat(6)
        );
        let mut bytes = las(&[(0, 0, 0, 9, 1)]);
        bytes.truncate(250);
        assert!(matches!(
            LasPoints::new(&bytes),
            Err(LasError::Truncated(1, 34, 227))
        ));
    }

    #[test]
    fn plane_coordinates_round_trip_and_start_at_the_zone_origin() {
        let (lat, lon) = plane_to_geodetic(9, 0.0, 0.0).unwrap();
        assert!((lat - 36.0).abs() < 1e-9, "{lat}");
        assert!((lon - (139.0 + 50.0 / 60.0)).abs() < 1e-9, "{lon}");
        // Nishi-Shinjuku, Shibuya and a point 60 km out in zone IX.
        for (lat, lon) in [(35.6905, 139.6955), (35.6590, 139.7010), (35.3, 140.4)] {
            let (x, y) = geodetic_to_plane(9, lat, lon).unwrap();
            let (back_lat, back_lon) = plane_to_geodetic(9, x, y).unwrap();
            // 1e-8 degrees is about a millimetre.
            assert!((back_lat - lat).abs() < 1e-8, "{lat} {back_lat}");
            assert!((back_lon - lon).abs() < 1e-8, "{lon} {back_lon}");
        }
        // A degree of longitude is about 90.4 km at 35.7 N (times 0.9999).
        let (x0, _) = geodetic_to_plane(9, 35.7, 139.8).unwrap();
        let (x1, _) = geodetic_to_plane(9, 35.7, 139.9).unwrap();
        assert!(((x1 - x0) - 9_044.0).abs() < 15.0, "{}", x1 - x0);
        assert!(plane_to_geodetic(20, 0.0, 0.0).is_none());
    }

    #[test]
    fn sheets_are_named_and_bounded_as_the_tokyo_data_is() {
        // 09LD1729 spans x -8400..-8000, y -33900..-33600 (its LAS header).
        assert_eq!(
            sheet_500(9, -8_200.0, -33_750.0).as_deref(),
            Some("09LD1729")
        );
        assert_eq!(
            sheet_500_bounds("09LD1729"),
            Some((-8_400.0, -33_900.0, -8_000.0, -33_600.0))
        );
        assert_eq!(
            sheet_500(9, -12_600.0, -34_350.0).as_deref(),
            Some("09LD1648")
        );
        assert_eq!(sheet_500_bounds("09LD164"), None);
        assert_eq!(sheet_500(9, 0.0, 400_000.0), None);
    }
}
