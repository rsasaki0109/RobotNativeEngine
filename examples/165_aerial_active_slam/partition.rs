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
/// Where on a border a rendezvous may be, from the hub outwards, and the
/// step between the points tried (m).
const BORDER_FROM_M: f64 = 12.0;
const BORDER_STEP_M: f64 = 8.0;
const BORDER_TO_M: f64 = 90.0;

pub(crate) struct Partition {
    /// The centre of the sectors (x, z).
    hub: (f64, f64),
    /// Each drone's sector's middle angle (`atan2(z, x)` round the hub).
    centres: Vec<f64>,
    /// Each border's rendezvous, once a drone has set it (position, yaw),
    /// by the index of the drone whose lower border it is.
    /// And the drone that set it.
    meets: Vec<Option<(Vec3, f64, usize)>>,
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
            meets: vec![None; n],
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

    /// Which border (by the index of the drone it is the lower border
    /// of) drone `who`'s two borders are: its lower one is its own, its
    /// upper one the next drone round's lower one.
    fn border_ids(&self, who: usize) -> [usize; 2] {
        let upper = wrap(self.centres[who] + self.half_width());
        let next = (0..self.centres.len())
            .min_by(|&a, &b| {
                let off = |j: usize| wrap(self.centres[j] - self.half_width() - upper).abs();
                off(a).total_cmp(&off(b))
            })
            .unwrap_or(who);
        [who, next]
    }

    /// Where drone `who` meets a neighbour: the rendezvous a neighbour
    /// set on one of its borders (the nearer to `at` first; one it set
    /// itself waits for the neighbour), or (none) new ones
    /// on both, beside `at` (as far out from the hub, at its height),
    /// each with the yaw facing outward along its border, so the two
    /// neighbours stand in one place looking the same way. Each comes
    /// with its border's id, for [`Self::set`] and [`Self::clear`].
    pub(crate) fn rendezvous(&self, who: usize, at: Vec3) -> Vec<(usize, Vec3, f64)> {
        let r = self.polar(at).1.clamp(BORDER_FROM_M, BORDER_TO_M);
        let mut set = Vec::new();
        let mut fresh = Vec::new();
        for (b, id) in self.borders(who).into_iter().zip(self.border_ids(who)) {
            if let Some((p, yaw, by)) = self.meets[id] {
                if by != who {
                    set.push((id, p, yaw));
                }
                continue;
            }
            let (dx, dz) = (b.cos(), b.sin());
            // RNE's yaw facing (dx, dz): see `yaw_of`.
            let yaw = (-dz).atan2(dx);
            let mut k = 0.0;
            while k * BORDER_STEP_M <= BORDER_TO_M {
                for d in [r + k * BORDER_STEP_M, r - k * BORDER_STEP_M] {
                    if (BORDER_FROM_M..=BORDER_TO_M).contains(&d) {
                        let p = Vec3::new(self.hub.0 + d * dx, at.y, self.hub.1 + d * dz);
                        fresh.push((id, p, yaw));
                    }
                }
                k += 1.0;
            }
        }
        let near = |a: &(usize, Vec3, f64)| (a.1 - at).length();
        set.sort_by(|a, b| near(a).total_cmp(&near(b)));
        // Fresh points: by how far round from `at` they are, the nearer
        // border's first within a step.
        fresh.sort_by(|a, b| near(a).total_cmp(&near(b)));
        set.extend(fresh);
        set
    }

    /// Sets border `id`'s rendezvous (drone `who`, the first there).
    pub(crate) fn set(&mut self, id: usize, who: usize, at: Vec3, yaw_rad: f64) {
        if self.meets[id].is_none() {
            self.meets[id] = Some((at, yaw_rad, who));
        }
    }

    /// Clears border `id`'s rendezvous (the neighbours met there): the
    /// next meeting on it is set afresh, where the drones are by then.
    pub(crate) fn clear(&mut self, id: usize) {
        self.meets[id] = None;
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
    }

    #[test]
    fn neighbours_share_each_rendezvous() {
        let mut p = shibuya();
        // Each border is one drone's lower and another's upper.
        let mut ids: Vec<usize> = (0..3).flat_map(|i| p.border_ids(i)).collect();
        ids.sort_unstable();
        assert_eq!(ids, vec![0, 0, 1, 1, 2, 2]);
        // Drone 0 sets one; the neighbour on that border is sent there
        // first, the same place and yaw.
        let at = Vec3::new(-30.0, 20.0, -30.0);
        let (id, q, yaw) = p.rendezvous(0, at)[0];
        assert!(p.allows(0, q));
        p.set(id, 0, q, yaw);
        // Drone 0 is not sent back to its own.
        assert!(p.rendezvous(0, at).iter().all(|r| r.0 != id));
        let other = (1..3).find(|&j| p.border_ids(j).contains(&id)).unwrap();
        let far = Vec3::new(60.0, 20.0, 60.0);
        let (id2, q2, yaw2) = p.rendezvous(other, far)[0];
        assert_eq!((id2, q2, yaw2), (id, q, yaw));
        p.clear(id);
        assert_ne!(p.rendezvous(other, far)[0].1, q);
    }
}
