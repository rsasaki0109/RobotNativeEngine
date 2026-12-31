//! Keeping the drones apart on the way: each one looks a few seconds ahead
//! at where it and the others are heading, and when that brings them too
//! close it flies the velocity nearest to the one it wanted that does not.
//!
//! The drones tell each other their estimated position and velocity, and
//! each takes the others to fly on as they are. All of them give way, to
//! their right when it is a toss-up, so two that meet head-on pass each
//! other.

use crate::rig::POSITION_GAIN_S_INV;
use crate::scale::scale;
use rne_math::Vec3;

/// How far ahead the drones look (s), and in what steps.
const HORIZON_S: f64 = 4.0;
const STEP_S: f64 = 0.2;
/// The way a drone gives way must be clear of the map's surfaces for this
/// long (s); the choice is made again every control period.
const CLEAR_S: f64 = 2.0;
/// Horizontal directions tried.
const DIRECTIONS: usize = 16;
/// What a metre per second away from the present velocity costs against one
/// away from the wanted velocity (so the choice does not flicker), and what
/// giving way to the left costs (m/s).
const CHANGE_COST: f64 = 0.3;
const LEFT_COST: f64 = 0.3;

/// Where a drone is and how fast it flies.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Mover {
    pub(crate) at: Vec3,
    pub(crate) velocity: Vec3,
}

/// The velocity the flight controller takes up for `target`, climbing or
/// sinking at most at `climb` (m/s).
fn velocity_for(at: Vec3, target: Vec3, climb: f64) -> Vec3 {
    let v = (target - at) * POSITION_GAIN_S_INV;
    let flat = Vec3::new(v.x, 0.0, v.z);
    let flat = flat * (scale().speed_m_s / flat.length().max(scale().speed_m_s));
    Vec3::new(flat.x, v.y.clamp(-climb, climb), flat.z)
}

/// The velocity `STEP_S` on from `v`, accelerating towards `wanted`.
fn towards(v: Vec3, wanted: Vec3) -> Vec3 {
    let change = wanted - v;
    let most = scale().acceleration_m_s2 * STEP_S;
    v + change * (most / change.length().max(most))
}

/// How close `me`, taking up velocity `wanted`, comes to any of `others`
/// within the horizon. Over the first second only the end counts if they
/// are close already: what matters then is which way leads out.
fn closest(me: Mover, wanted: Vec3, others: &[Mover]) -> f64 {
    let gap = |p: Vec3, t: f64| {
        others
            .iter()
            .map(|o| (o.at + o.velocity * t - p).length())
            .fold(f64::INFINITY, f64::min)
    };
    let already = gap(me.at, 0.0) < scale().keep_apart_m;
    let (mut p, mut v, mut t) = (me.at, me.velocity, 0.0);
    let mut least = f64::INFINITY;
    while t < HORIZON_S {
        let next = towards(v, wanted);
        p += (v + next) * (0.5 * STEP_S);
        v = next;
        t += STEP_S;
        if !already || t >= 1.0 {
            least = least.min(gap(p, t));
        }
    }
    least
}

/// Where to steer instead of `target` to stay `keep_apart_m` from `others`,
/// or `None` if the way to `target` keeps that already. `clear(a, b)` says
/// whether the drone can fly from `a` to `b`; it climbs or sinks at most at
/// `climb_m_s` on the way to `target`.
pub(crate) fn give_way(
    me: Mover,
    target: Vec3,
    climb_m_s: f64,
    others: &[Mover],
    clear: impl Fn(Vec3, Vec3) -> bool,
) -> Option<Vec3> {
    let keep = scale().keep_apart_m;
    let wanted = velocity_for(me.at, target, climb_m_s);
    if closest(me, wanted, others) >= keep {
        return None;
    }
    let (speed, climb) = (scale().speed_m_s, scale().climb_m_s);
    let mut options = vec![
        Vec3::ZERO,
        Vec3::new(0.0, climb, 0.0),
        Vec3::new(0.0, -climb, 0.0),
    ];
    for i in 0..DIRECTIONS {
        let (sin, cos) = (std::f64::consts::TAU * i as f64 / DIRECTIONS as f64).sin_cos();
        for part in [0.5, 1.0] {
            for up in [-climb, 0.0, climb] {
                options.push(Vec3::new(speed * part * cos, up, speed * part * sin));
            }
        }
    }
    let cost = |v: Vec3| {
        // With y up, a turn to the right of `wanted` has this negative.
        let left = wanted.cross(v).y > 1e-6;
        (v - wanted).length()
            + CHANGE_COST * (v - me.velocity).length()
            + if left { LEFT_COST } else { 0.0 }
    };
    // Of the ways clear of the map: the cheapest that keeps apart, or else
    // the one that comes least close.
    let mut best: Option<(f64, f64, Vec3)> = None;
    for v in options {
        if !clear(me.at, me.at + v * CLEAR_S) {
            continue;
        }
        let gap = closest(me, v, others).min(keep);
        let price = cost(v);
        if best.is_none_or(|(g, c, _)| gap > g + 1e-9 || (gap > g - 1e-9 && price < c)) {
            best = Some((gap, price, v));
        }
    }
    let v = best.map_or(Vec3::ZERO, |(_, _, v)| v);
    Some(me.at + v / POSITION_GAIN_S_INV)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Flies drones from the first to the second of each pair, all giving
    /// way or none; the least distance between two and whether all arrived.
    fn fly(ways: &[(Vec3, Vec3)], avoid: bool, clear: impl Fn(Vec3, Vec3) -> bool) -> (f64, bool) {
        let mut movers: Vec<Mover> = ways
            .iter()
            .map(|(a, _)| Mover {
                at: *a,
                velocity: Vec3::ZERO,
            })
            .collect();
        let mut least = f64::INFINITY;
        for _ in 0..900 {
            for i in 0..movers.len() {
                let me = movers[i];
                let ahead = ways[i].1 - me.at;
                let lead = scale().lookahead_m;
                let mut target = me.at + ahead * (lead / ahead.length().max(lead));
                let others: Vec<Mover> = (0..movers.len())
                    .filter(|j| *j != i)
                    .map(|j| movers[j])
                    .collect();
                if avoid {
                    target =
                        give_way(me, target, scale().climb_m_s, &others, &clear).unwrap_or(target);
                }
                let v = towards(me.velocity, velocity_for(me.at, target, scale().climb_m_s));
                movers[i] = Mover {
                    at: me.at + (me.velocity + v) * (0.5 * STEP_S),
                    velocity: v,
                };
            }
            for (i, a) in movers.iter().enumerate() {
                for b in &movers[i + 1..] {
                    least = least.min((a.at - b.at).length());
                }
            }
        }
        let arrived = movers
            .iter()
            .zip(ways)
            .all(|(m, (_, to))| (m.at - *to).length() < scale().arrive_m);
        (least, arrived)
    }

    /// `x` and `z` in units of `keep_apart_m`.
    fn at(x: f64, z: f64) -> Vec3 {
        Vec3::new(x, 0.0, z) * scale().keep_apart_m
    }

    #[test]
    fn drones_whose_ways_cross_keep_apart_and_arrive() {
        let keep = scale().keep_apart_m;
        let head_on = vec![(at(-5.0, 0.0), at(5.0, 0.0)), (at(5.0, 0.0), at(-5.0, 0.0))];
        let crossing = vec![(at(-5.0, 0.0), at(5.0, 0.0)), (at(0.0, -5.0), at(0.0, 5.0))];
        let overtaking = vec![(at(-5.0, 0.0), at(5.0, 0.1)), (at(0.0, 0.0), at(0.0, 0.0))];
        let mut three = head_on.clone();
        three.push((at(0.0, -5.0), at(0.0, 5.0)));
        for ways in [head_on, crossing, overtaking, three] {
            let (without, _) = fly(&ways, false, |_, _| true);
            let (least, arrived) = fly(&ways, true, |_, _| true);
            assert!(without < 0.5 * keep, "{ways:?} would not meet: {without}");
            assert!(least > 0.9 * keep, "{ways:?} came to {least}");
            assert!(arrived, "{ways:?} did not arrive");
        }
    }

    #[test]
    fn a_drone_gives_way_only_when_it_must_and_not_into_a_wall() {
        let me = Mover {
            at: Vec3::ZERO,
            velocity: Vec3::ZERO,
        };
        let far = Mover {
            at: at(0.0, 9.0),
            velocity: Vec3::ZERO,
        };
        let target = at(1.0, 0.0);
        assert!(give_way(me, target, scale().climb_m_s, &[far], |_, _| true).is_none());
        let ahead = Mover {
            at: at(1.5, 0.0),
            velocity: Vec3::ZERO,
        };
        // Walls to the right (+z, facing +x) and above and below: left.
        let to = give_way(me, target, scale().climb_m_s, &[ahead], |_, b| {
            b.z <= 0.0 && b.y == 0.0
        })
        .expect("the way is blocked");
        assert!(to.z <= 0.0 && to.y == 0.0, "{to:?}");
        // Nowhere to go: it stays.
        assert_eq!(
            give_way(me, target, scale().climb_m_s, &[ahead], |_, _| false),
            Some(me.at)
        );
    }
}
