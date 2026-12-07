//! Correcting the prior map's OpenStreetMap objects from a run (`--osm-remap`).
//!
//! OpenStreetMap puts a hedge a metre or so from where it stands
//! (`--osm-survey-error`). A robot that has driven past it has seen where it
//! stands: the scan points near each mapped object, placed by the pose the
//! localizer estimated, show how far the map is off. [`Gate`] keeps those
//! points during a run; [`fit`] moves each OSM way (or tree) as a whole,
//! translation only, onto them, as a mapping pass would before the map is
//! used again.

use crate::nav::build_prior_map;
use crate::plateau::{OsmPiece, PlateauCity};
use rne_math::Vec3;
use rne_nav::OccupancyGrid;
use std::collections::HashMap;

/// How far from a mapped object a scan point may lie and still be its, m.
/// Wide enough for the survey error (1-sigma 1 m per axis: 2.5 m covers
/// about 95 % of the offsets).
const GATE_M: f64 = 2.5;

/// The gates the fit narrows through, m: first pull the object roughly
/// onto its points, then let only those close to it decide.
const FIT_GATES_M: [f64; 6] = [2.5, 2.0, 1.5, 1.0, 0.7, 0.5];

/// Points an object needs before it is moved.
const MIN_POINTS: usize = 20;

/// Points closer than this to a building (the map without OSM) are the
/// building's, m.
const BUILDING_CLEAR_M: f64 = 0.3;

/// Keep one scan in this many.
pub(crate) const SCAN_STRIDE: usize = 5;

/// Bucket size of the spatial index, m.
const BUCKET_M: f64 = 5.0;

/// The mapped OSM pieces, indexed, and the map without them.
pub(crate) struct Gate {
    pieces: Vec<OsmPiece>,
    index: HashMap<(i64, i64), Vec<usize>>,
    buildings: Option<OccupancyGrid>,
}

impl Gate {
    /// The pieces where the city's survey (the prior map) has them.
    pub(crate) fn new(city: &PlateauCity, route: &[(f64, f64)]) -> Self {
        let pieces: Vec<OsmPiece> = city
            .osm_pieces
            .iter()
            .map(|p| {
                let (dx, dy) = city.osm_survey_error(p.object);
                OsmPiece {
                    center: (p.center.0 + dx, p.center.1 + dy),
                    ..*p
                }
            })
            .collect();
        let buildings = city.without_osm().map(|c| build_prior_map(&c, route));
        Self::from_pieces(pieces, buildings)
    }

    fn from_pieces(pieces: Vec<OsmPiece>, buildings: Option<OccupancyGrid>) -> Self {
        let mut index: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (i, piece) in pieces.iter().enumerate() {
            let reach = 0.5 * piece.size_m.0.hypot(piece.size_m.1) + FIT_GATES_M[0] + 4.0;
            let (x0, y0) = bucket((piece.center.0 - reach, piece.center.1 - reach));
            let (x1, y1) = bucket((piece.center.0 + reach, piece.center.1 + reach));
            for bx in x0..=x1 {
                for by in y0..=y1 {
                    index.entry((bx, by)).or_default().push(i);
                }
            }
        }
        Self {
            pieces,
            index,
            buildings,
        }
    }

    /// Whether a scan point is worth keeping: within [`GATE_M`] of a mapped
    /// OSM piece and clear of the buildings.
    pub(crate) fn keeps(&self, p: (f64, f64)) -> bool {
        let near = self.nearest(p, &HashMap::new(), GATE_M).is_some();
        near && !self.buildings.as_ref().is_some_and(|map| {
            let cells = (BUILDING_CLEAR_M / map.resolution_m()).ceil() as isize;
            map.world_to_grid(Vec3::new(p.0, p.1, 0.0))
                .is_some_and(|c| {
                    (-cells..=cells).any(|dy| {
                        (-cells..=cells).any(|dx| {
                            map.is_occupied(rne_nav::GridCoord {
                                x: c.x + dx,
                                y: c.y + dy,
                            })
                        })
                    })
                })
        })
    }

    /// The piece nearest a point within `gate`, with each group moved by
    /// `shift`, and its point nearest (see [`nearest_point`]).
    fn nearest(
        &self,
        p: (f64, f64),
        shift: &HashMap<i64, (f64, f64)>,
        gate: f64,
    ) -> Option<(usize, (f64, f64))> {
        let candidates = self.index.get(&bucket(p))?;
        candidates
            .iter()
            .map(|&i| {
                let piece = &self.pieces[i];
                let (sx, sy) = shift.get(&piece.group).copied().unwrap_or((0.0, 0.0));
                let q = nearest_point(piece, (sx, sy), p);
                (i, q, (p.0 - q.0).hypot(p.1 - q.1))
            })
            .filter(|(_, _, d)| *d < gate)
            .min_by(|a, b| a.2.total_cmp(&b.2))
            .map(|(i, q, _)| (i, q))
    }
}

fn bucket(p: (f64, f64)) -> (i64, i64) {
    (
        (p.0 / BUCKET_M).floor() as i64,
        (p.1 / BUCKET_M).floor() as i64,
    )
}

/// The point of a piece (moved by `shift`), taken as filled, nearest
/// `p`: `p` itself when it is inside. A beam goes into a hedge's leaves
/// before it returns (0.3 m on average), so a point inside the box is
/// where the hedge is and says nothing about where to move it; pulling it
/// onto the face would push the hedge away from the robot by about that
/// depth.
fn nearest_point(piece: &OsmPiece, shift: (f64, f64), p: (f64, f64)) -> (f64, f64) {
    let (c, s) = (piece.yaw.cos(), piece.yaw.sin());
    let (cx, cy) = (piece.center.0 + shift.0, piece.center.1 + shift.1);
    let (dx, dy) = (p.0 - cx, p.1 - cy);
    let (u, v) = (c * dx + s * dy, -s * dx + c * dy);
    let (a, b) = (0.5 * piece.size_m.0, 0.5 * piece.size_m.1);
    let (qu, qv) = (u.clamp(-a, a), v.clamp(-b, b));
    (cx + c * qu - s * qv, cy + s * qu + c * qv)
}

/// How far to move each mapped OSM object (by mesh object id) onto the
/// scan points a run kept ([`Gate::keeps`]): one translation per way or
/// tree, fitted by moving it by the mean offset of the points nearest it
/// that lie outside it ([`nearest_point`]), through narrowing gates
/// ([`FIT_GATES_M`]). Objects with fewer than [`MIN_POINTS`] points stay
/// where they are.
pub(crate) fn fit(gate: &Gate, points: &[(f64, f64)]) -> HashMap<u32, (f64, f64)> {
    let mut shift: HashMap<i64, (f64, f64)> = HashMap::new();
    let mut counts: HashMap<i64, usize> = HashMap::new();
    for &g in &FIT_GATES_M {
        for _ in 0..3 {
            // Per group: the offsets of the points outside it, how many
            // those are, and how many points it has in all.
            let mut sums: HashMap<i64, (f64, f64, usize, usize)> = HashMap::new();
            for &p in points {
                if let Some((i, q)) = gate.nearest(p, &shift, g) {
                    let entry = sums.entry(gate.pieces[i].group).or_default();
                    if q != p {
                        entry.0 += p.0 - q.0;
                        entry.1 += p.1 - q.1;
                        entry.2 += 1;
                    }
                    entry.3 += 1;
                }
            }
            counts = sums.iter().map(|(k, v)| (*k, v.3)).collect();
            for (group, (sx, sy, outside, all)) in sums {
                if all >= MIN_POINTS && outside > 0 {
                    let t = shift.entry(group).or_default();
                    t.0 += sx / outside as f64;
                    t.1 += sy / outside as f64;
                }
            }
        }
    }
    gate.pieces
        .iter()
        .filter(|p| counts.get(&p.group).is_some_and(|n| *n >= MIN_POINTS))
        .filter_map(|p| shift.get(&p.group).map(|t| (p.object, *t)))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hedge(group: i64, object: u32, center: (f64, f64)) -> OsmPiece {
        OsmPiece {
            group,
            object,
            center,
            yaw: 0.0,
            size_m: (5.0, 0.8),
        }
    }

    #[test]
    fn a_mapped_hedge_moves_onto_where_the_scans_see_it() {
        // An L-shaped hedge (two pieces along x, one along y) stands with
        // its corner at the origin; the map has it 1.2 m east and 0.9 m
        // north. Points on its faces as a passing robot sees them.
        let off = (1.2, 0.9);
        let standing = [
            hedge(7, 1, (2.5, 0.0)),
            hedge(7, 2, (7.5, 0.0)),
            OsmPiece {
                yaw: std::f64::consts::FRAC_PI_2,
                ..hedge(7, 3, (0.0, 2.5))
            },
        ];
        let mapped = standing
            .iter()
            .map(|p| OsmPiece {
                center: (p.center.0 + off.0, p.center.1 + off.1),
                ..*p
            })
            .collect();
        let mut points = Vec::new();
        for k in 0..100 {
            let s = k as f64 * 0.1;
            // The south face of the x pieces, the west face of the y one,
            // and returns from inside the leaves behind them.
            points.push((s, -0.4));
            points.push((-0.4, s * 0.5));
            points.push((s, -0.1));
            points.push((-0.1, s * 0.5));
        }
        let gate = Gate::from_pieces(mapped, None);
        assert!(points.iter().all(|p| gate.keeps(*p)));
        let moves = fit(&gate, &points);
        assert_eq!(moves.len(), 3);
        for (dx, dy) in moves.values() {
            assert!((dx + off.0).abs() < 0.05, "{dx}");
            assert!((dy + off.1).abs() < 0.05, "{dy}");
        }
    }

    #[test]
    fn objects_seen_too_little_stay() {
        let gate = Gate::from_pieces(vec![hedge(3, 9, (0.0, 0.0))], None);
        let moves = fit(&gate, &[(0.0, -1.0); 5]);
        assert!(moves.is_empty());
    }
}
