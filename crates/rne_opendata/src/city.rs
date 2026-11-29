//! City models on real terrain.
//!
//! PLATEAU CityGML buildings (`rne_plateau::parse_building_triangles`) and
//! the GSI elevation model share the same horizontal datum (JGD2011) and
//! orthometric heights, so a building's base should sit on the DEM ground.
//! [`place_on_terrain`] puts solids given as latitude, longitude and
//! orthometric height into an [`ElevationGrid`]'s ENU frame, measures how far
//! each base is from the DEM ground under its footprint (a sim2real check of
//! the two data sets against each other), and can snap the solids onto the
//! ground. [`terrain_and_city_mesh`] joins terrain and buildings in one
//! `rne_gnss` mesh.
//!
//! The module takes plain coordinates rather than `rne_plateau` types, so
//! any source of city solids (PLATEAU, OSM extrusions) can use it.

use crate::dem::ElevationGrid;
use rne_gnss::{MeshTriangle, SurfaceMaterial, TriangleMesh};
use rne_math::Vec3;

/// A closed solid (a building) as triangles of `[latitude_deg,
/// longitude_deg, orthometric_height_m]` vertices.
#[derive(Clone, Debug, PartialEq)]
pub struct GeoSolid {
    /// Source identifier, for example the CityGML `gml:id`.
    pub id: String,
    /// Triangles.
    pub triangles: Vec<[[f64; 3]; 3]>,
}

/// How [`place_on_terrain`] sets a solid's height.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HeightMode {
    /// Keep the source heights.
    Source,
    /// Shift each solid vertically so its lowest point sits on the lowest
    /// DEM ground under its footprint.
    SnapToGround,
}

/// A solid in the grid's ENU frame.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedSolid {
    /// Source identifier.
    pub id: String,
    /// Triangles in ENU meters, wound to face outward.
    pub triangles_m: Vec<[Vec3; 3]>,
    /// Lowest point of the solid as placed, ENU up in meters.
    pub base_up_m: f64,
    /// DEM ground under the footprint (lowest sample), ENU up in meters.
    pub ground_up_m: f64,
    /// Source base minus DEM ground before any snapping, in meters: positive
    /// when the source floats above the DEM, negative when it is buried.
    pub source_offset_m: f64,
    /// Footprint bounds (east, north) in meters.
    pub footprint_min_m: Vec3,
    /// Footprint bounds (east, north) in meters.
    pub footprint_max_m: Vec3,
}

impl PlacedSolid {
    /// Whether an ENU point (east, north) lies inside the footprint's
    /// bounding box grown by `margin_m`.
    pub fn covers(&self, east_m: f64, north_m: f64, margin_m: f64) -> bool {
        east_m >= self.footprint_min_m.x - margin_m
            && east_m <= self.footprint_max_m.x + margin_m
            && north_m >= self.footprint_min_m.y - margin_m
            && north_m <= self.footprint_max_m.y + margin_m
    }

    /// Height of the top of the solid, ENU up in meters.
    pub fn top_up_m(&self) -> f64 {
        self.triangles_m
            .iter()
            .flatten()
            .fold(f64::NEG_INFINITY, |a, v| a.max(v.z))
    }
}

/// Places `solids` in `grid`'s ENU frame. Solids with no triangles, or whose
/// footprint is not entirely on the grid, are skipped. Each solid's winding
/// is made outward (positive enclosed volume), whatever the source axis order.
pub fn place_on_terrain(
    grid: &ElevationGrid,
    solids: &[GeoSolid],
    mode: HeightMode,
) -> Vec<PlacedSolid> {
    let mut placed = Vec::new();
    for solid in solids {
        let mut triangles: Vec<[Vec3; 3]> = solid
            .triangles
            .iter()
            .map(|t| t.map(|v| grid.enu_of(v[0], v[1], v[2])))
            .collect();
        if triangles.is_empty() {
            continue;
        }
        let (mut lo, mut hi) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY));
        for v in triangles.iter().flatten() {
            lo = lo.min(*v);
            hi = hi.max(*v);
        }
        // Lowest DEM ground over the footprint: its corners, centre and a
        // grid-spaced sampling of its box.
        let step = grid.spacing_m.max(1.0);
        let mut ground = f64::INFINITY;
        let mut e = lo.x;
        let mut off_grid = false;
        while e <= hi.x + 1e-9 {
            let mut n = lo.y;
            while n <= hi.y + 1e-9 {
                match grid.height_at(e, n) {
                    Some(h) => ground = ground.min(h),
                    None => off_grid = true,
                }
                n += step;
            }
            e += step;
        }
        for (e, n) in [(hi.x, hi.y), (hi.x, lo.y), (lo.x, hi.y)] {
            match grid.height_at(e, n) {
                Some(h) => ground = ground.min(h),
                None => off_grid = true,
            }
        }
        if off_grid || !ground.is_finite() {
            continue;
        }
        let source_offset_m = lo.z - ground;
        let shift = match mode {
            HeightMode::Source => 0.0,
            HeightMode::SnapToGround => -source_offset_m,
        };
        let centre = 0.5 * (lo + hi);
        let volume: f64 = triangles
            .iter()
            .map(|[a, b, c]| (*a - centre).dot((*b - centre).cross(*c - centre)))
            .sum();
        for t in &mut triangles {
            for v in t.iter_mut() {
                v.z += shift;
            }
            if volume < 0.0 {
                t.swap(1, 2);
            }
        }
        placed.push(PlacedSolid {
            id: solid.id.clone(),
            triangles_m: triangles,
            base_up_m: lo.z + shift,
            ground_up_m: ground,
            source_offset_m,
            footprint_min_m: Vec3::new(lo.x, lo.y, 0.0),
            footprint_max_m: Vec3::new(hi.x, hi.y, 0.0),
        });
    }
    placed
}

/// Terrain (object 0, `terrain_stride` samples per triangle edge, ground
/// material) and every solid (objects 1.., `building_material`) in one GNSS
/// mesh in `grid`'s ENU frame.
pub fn terrain_and_city_mesh(
    grid: &ElevationGrid,
    solids: &[PlacedSolid],
    terrain_stride: usize,
    building_material: SurfaceMaterial,
) -> TriangleMesh {
    let terrain = grid.to_gnss_mesh(terrain_stride, SurfaceMaterial::GROUND, 0);
    let mut triangles = terrain.triangles().to_vec();
    for (index, solid) in solids.iter().enumerate() {
        triangles.extend(
            solid
                .triangles_m
                .iter()
                .filter_map(|t| MeshTriangle::new(*t, building_material, index as u32 + 1)),
        );
    }
    TriangleMesh::new(triangles)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rne_gnss::{EnuFrame, Geodetic};

    fn flat_grid(height: f64) -> ElevationGrid {
        let (columns, rows) = (21, 21);
        ElevationGrid {
            frame: EnuFrame::new(Geodetic::from_degrees(36.0, 140.0, 0.0)),
            spacing_m: 5.0,
            columns,
            rows,
            up_m: vec![height; columns * rows],
            geoid_height_m: 0.0,
        }
    }

    /// A 10 m cube with its base at orthometric `base_m`, wound inward.
    fn cube(base_m: f64) -> GeoSolid {
        let (lat0, lon0) = (36.0, 140.0);
        let dlat = 10.0 / 111_000.0;
        let dlon = 10.0 / (111_000.0 * 36.0_f64.to_radians().cos());
        let c = |i: usize| -> [f64; 3] {
            [
                lat0 + if i & 2 != 0 { dlat } else { 0.0 },
                lon0 + if i & 1 != 0 { dlon } else { 0.0 },
                base_m + if i & 4 != 0 { 10.0 } else { 0.0 },
            ]
        };
        // Faces as quads of corner indices (deliberately wound inward).
        let quads = [
            [0, 1, 3, 2],
            [4, 6, 7, 5],
            [0, 4, 5, 1],
            [2, 3, 7, 6],
            [0, 2, 6, 4],
            [1, 5, 7, 3],
        ];
        let mut triangles = Vec::new();
        for q in quads {
            triangles.push([c(q[0]), c(q[1]), c(q[2])]);
            triangles.push([c(q[0]), c(q[2]), c(q[3])]);
        }
        GeoSolid {
            id: "cube".into(),
            triangles,
        }
    }

    #[test]
    fn offsets_are_measured_and_snapping_closes_them() {
        let grid = flat_grid(2.0);
        let kept = place_on_terrain(&grid, &[cube(5.0)], HeightMode::Source);
        assert_eq!(kept.len(), 1);
        // 5 m source base over 2 m ground (the cube is near the datum, so
        // curvature is negligible).
        assert!(
            (kept[0].source_offset_m - 3.0).abs() < 1e-3,
            "{}",
            kept[0].source_offset_m
        );
        let snapped = place_on_terrain(&grid, &[cube(5.0)], HeightMode::SnapToGround);
        assert!((snapped[0].base_up_m - 2.0).abs() < 1e-6);
        assert!((snapped[0].top_up_m() - 12.0).abs() < 1e-3);
        assert!(snapped[0].covers(5.0, 5.0, 0.0));
        // Wound outward whatever the source did: positive volume.
        let centre = Vec3::new(5.0, 5.0, 7.0);
        let volume: f64 = snapped[0]
            .triangles_m
            .iter()
            .map(|[a, b, c]| (*a - centre).dot((*b - centre).cross(*c - centre)))
            .sum();
        assert!(volume > 0.0);
        // Off the grid: skipped.
        let mut far = cube(0.0);
        for t in &mut far.triangles {
            for v in t.iter_mut() {
                v[0] += 0.01;
            }
        }
        assert!(place_on_terrain(&grid, &[far], HeightMode::Source).is_empty());
    }

    #[test]
    fn the_joint_mesh_blocks_rays_at_the_building() {
        let grid = flat_grid(0.0);
        let placed = place_on_terrain(&grid, &[cube(0.0)], HeightMode::SnapToGround);
        let mesh = terrain_and_city_mesh(&grid, &placed, 2, SurfaceMaterial::CONCRETE);
        // From 20 m west of the cube, 1.5 m up, toward it: blocked; above it: clear.
        let origin = Vec3::new(-15.0, 5.0, 1.5);
        assert!(mesh.raycast(origin, Vec3::X, 100.0).is_some());
        assert!(mesh
            .raycast(origin, Vec3::new(1.0, 0.0, 1.0).normalize(), 100.0)
            .is_none());
        assert!(mesh.triangles().iter().any(|t| t.object == 1));
    }
}
