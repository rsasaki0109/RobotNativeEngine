//! Area partitioning for several drones (`--partition`): the city is cut
//! into equal sectors round its centre, one per drone, each drone's pad in
//! its own. A drone chooses next-best views in its sector (and a margin
//! over its borders), so the drones do not fly over each other's ground;
//! with `--meet`, the borders are where they meet: a drone that needs a
//! meeting flies to a frame a neighbour left on their shared border, or
//! (none yet) to the border itself to leave one there.

use crate::map3d::Lattice;
use crate::scale::scale;
use rne_math::Vec3;
use std::f64::consts::TAU;

/// How far past its borders a drone may still choose views (m).
const MARGIN_M: f64 = 6.0;
/// Points on a border a drone flies to, from the hub outwards (m).
const BORDER_FROM_M: f64 = 12.0;
const BORDER_STEP_M: f64 = 8.0;
const BORDER_TO_M: f64 = 90.0;
/// A neighbour's frame this close to a shared border is a meeting place.
const BORDER_BAND_M: f64 = 10.0;

pub(crate) struct Partition {
    /// The centre of the sectors (x, z).
    hub: (f64, f64),
    /// Each drone's sector's middle angle (`atan2(z, x)` round the hub).
    centres: Vec<f64>,
}

fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(TAU) - std::f64::consts::PI
}

impl Partition {
    /// Equal sectors round `hub`, turned so each pad sits as near its
    /// sector's middle as they can all be at once.
    pub(crate) fn new(hub: Vec3, pads: &[Vec3]) -> Self {
        let n = pads.len();
        let angle = |p: Vec3| (p.z - hub.z).atan2(p.x - hub.x);
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by(|&a, &b| angle(pads[a]).total_cmp(&angle(pads[b])));
        let step = TAU / n as f64;
        // Circular mean of each pad's angle less its sector's offset.
        let (s, c) = order
            .iter()
            .enumerate()
            .fold((0.0, 0.0), |(s, c), (k, &i)| {
                let a = angle(pads[i]) - step * k as f64;
                (s + a.sin(), c + a.cos())
            });
        let phase = s.atan2(c);
        let mut centres = vec![0.0; n];
        for (k, &i) in order.iter().enumerate() {
            centres[i] = wrap(phase + step * k as f64);
        }
        Self {
            hub: (hub.x, hub.z),
            centres,
        }
    }

    /// With `--partition` and more than one drone, the sectors round the
    /// middle of the map's `lattice` (printed).
    pub(crate) fn from_args(count: usize, lattice: &Lattice, pads: &[Vec3]) -> Option<Self> {
        if count < 2 || !std::env::args().any(|a| a == "--partition") {
            return None;
        }
        let size = Vec3::new(lattice.nx as f64, 0.0, lattice.nz as f64) * scale().voxel_m;
        let partition = Self::new(lattice.min + size * 0.5, pads);
        println!("{}", partition.describe());
        Some(partition)
    }

    /// A line for the log: the hub and each drone's sector.
    pub(crate) fn describe(&self) -> String {
        let sectors: Vec<String> = self
            .centres
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let (lo, hi) = (c - self.half_width(), c + self.half_width());
                format!(
                    "drone {} {:.0} to {:.0} deg",
                    i + 1,
                    lo.to_degrees(),
                    hi.to_degrees()
                )
            })
            .collect();
        format!(
            "partition round ({:.1}, {:.1}): {}",
            self.hub.0,
            self.hub.1,
            sectors.join(", ")
        )
    }

    fn polar(&self, p: Vec3) -> (f64, f64) {
        let (dx, dz) = (p.x - self.hub.0, p.z - self.hub.1);
        (dz.atan2(dx), dx.hypot(dz))
    }

    fn half_width(&self) -> f64 {
        std::f64::consts::PI / self.centres.len() as f64
    }

    /// Whether drone `who` may choose a view at `p`: in its sector, or
    /// within [`MARGIN_M`] past a border.
    pub(crate) fn allows(&self, who: usize, p: Vec3) -> bool {
        let (a, r) = self.polar(p);
        let past = wrap(a - self.centres[who]).abs() - self.half_width();
        past <= 0.0 || r * past.min(std::f64::consts::FRAC_PI_2).sin() <= MARGIN_M
    }

    /// The angles of drone `who`'s two borders.
    fn borders(&self, who: usize) -> [f64; 2] {
        let c = self.centres[who];
        [wrap(c - self.half_width()), wrap(c + self.half_width())]
    }

    /// Whether `p` lies within [`BORDER_BAND_M`] of one of drone `who`'s
    /// borders (on the outward side of the hub).
    pub(crate) fn on_border(&self, who: usize, p: Vec3) -> bool {
        let (a, r) = self.polar(p);
        self.borders(who).iter().any(|&b| {
            let off = wrap(a - b);
            off.abs() < std::f64::consts::FRAC_PI_2 && r * off.sin().abs() <= BORDER_BAND_M
        })
    }

    /// Points along drone `who`'s borders at height `y`, each with the yaw
    /// facing outward along its border (so the two neighbours face the same
    /// way there), the nearest to `at` first.
    pub(crate) fn border_points(&self, who: usize, at: Vec3, y: f64) -> Vec<(Vec3, f64)> {
        let mut points = Vec::new();
        for b in self.borders(who) {
            let (dx, dz) = (b.cos(), b.sin());
            let mut r = BORDER_FROM_M;
            while r <= BORDER_TO_M {
                let p = Vec3::new(self.hub.0 + r * dx, y, self.hub.1 + r * dz);
                // RNE's yaw facing (dx, dz): see `yaw_of`.
                points.push((p, (-dz).atan2(dx)));
                r += BORDER_STEP_M;
            }
        }
        points.sort_by(|a, b| (a.0 - at).length().total_cmp(&(b.0 - at).length()));
        points
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shibuya() -> Partition {
        Partition::new(
            Vec3::ZERO,
            &[
                Vec3::new(-10.0, 0.0, -10.0),
                Vec3::new(-10.0, 0.0, 10.0),
                Vec3::new(10.0, 0.0, -16.0),
            ],
        )
    }

    #[test]
    fn each_pad_is_in_its_own_sector() {
        let p = shibuya();
        let pads = [
            Vec3::new(-10.0, 0.0, -10.0),
            Vec3::new(-10.0, 0.0, 10.0),
            Vec3::new(10.0, 0.0, -16.0),
        ];
        for (i, pad) in pads.iter().enumerate() {
            assert!(p.allows(i, *pad), "pad {i}");
            for j in (0..3).filter(|&j| j != i) {
                assert!(!p.allows(j, *pad * 5.0), "pad {i} far out is not {j}'s");
            }
        }
    }

    #[test]
    fn sectors_cover_the_plane_and_share_borders() {
        let p = shibuya();
        for k in 0..72 {
            let a = TAU * f64::from(k) / 72.0;
            let q = Vec3::new(50.0 * a.cos(), 0.0, 50.0 * a.sin());
            assert!((0..3).any(|i| p.allows(i, q)));
        }
        // A border point of drone 0 is on a border of exactly one other.
        let (q, _) = p.border_points(0, Vec3::ZERO, 10.0)[0];
        assert!(p.on_border(0, q));
        assert_eq!((1..3).filter(|&j| p.on_border(j, q)).count(), 1);
    }
}
