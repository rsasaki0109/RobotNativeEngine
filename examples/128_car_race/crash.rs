//! What happens when cars touch each other or the barriers: impulses, equal
//! and opposite at the point of contact, with friction and a little bounce.

use crate::chassis::Chassis;
use crate::track::{Track, WIDTH_M};
use rne_math::Vec3;

/// Below this closing speed nothing bounces.
const BOUNCE_FROM_M_S: f64 = 0.5;
const BOUNCE: f64 = 0.2;
const FRICTION: f64 = 0.4;
/// Share of an overlap taken out in each step, past a small slop.
const PUSH_OUT: f64 = 0.1;
const SLOP_M: f64 = 0.003;
/// Half the thickness of the tyre walls and of the concrete barriers.
const WALL_HALF_M: f64 = 0.31;
/// The tyre walls stand this far from the middle of the track.
const TYRES_M: f64 = 0.5 * WIDTH_M + 7.0;
/// The concrete barriers stand along the main straight.
pub(crate) const CONCRETE_X_M: f64 = 140.0;
pub(crate) const CONCRETE_Z_M: f64 = 8.6;

/// Two bodies touching.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Touch {
    pub(crate) point: Vec3,
    /// From the first body to the second.
    pub(crate) normal: Vec3,
    pub(crate) depth_m: f64,
}

/// How hard two bodies met.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hit {
    pub(crate) closing_m_s: f64,
    pub(crate) impulse_n_s: f64,
}

/// Where two cars overlap, along the side of either on which they overlap least.
pub(crate) fn touch(a: &Chassis, b: &Chassis) -> Option<Touch> {
    let between = b.middle() - a.middle();
    if between.length() > 6.0 {
        return None;
    }
    let mut best: Option<(f64, Vec3)> = None;
    for way in [a.ahead(), a.left(), b.ahead(), b.left()] {
        let depth = a.reach_m(way) + b.reach_m(way) - between.dot(way).abs();
        if depth <= 0.0 {
            return None;
        }
        if best.is_none_or(|(least, _)| depth < least) {
            best = Some((depth, way * between.dot(way).signum()));
        }
    }
    let (depth_m, normal) = best?;
    let inside: Vec<Vec3> = a
        .corners()
        .into_iter()
        .filter(|corner| b.holds(*corner))
        .chain(b.corners().into_iter().filter(|corner| a.holds(*corner)))
        .collect();
    let point = if inside.is_empty() {
        a.middle() + between * 0.5
    } else {
        inside.iter().copied().sum::<Vec3>() / inside.len() as f64
    };
    Some(Touch {
        point,
        normal,
        depth_m,
    })
}

/// A straight piece of barrier.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Wall {
    from: Vec3,
    to: Vec3,
}

/// The tyre walls outside the tight corners, and the concrete.
pub(crate) fn walls(track: &Track) -> Vec<Wall> {
    let mut walls: Vec<Wall> = tyre_rows(track)
        .iter()
        .flat_map(|row| {
            row.windows(2).map(|w| Wall {
                from: w[0],
                to: w[1],
            })
        })
        .collect();
    walls.push(Wall {
        from: Vec3::new(-CONCRETE_X_M, 0.0, CONCRETE_Z_M),
        to: Vec3::new(CONCRETE_X_M, 0.0, CONCRETE_Z_M),
    });
    walls
}

/// Where the tyre walls run: outside each tight corner, beyond the kerb and a
/// strip of grass.
pub(crate) fn tyre_rows(track: &Track) -> Vec<Vec<Vec3>> {
    let mut rows: Vec<(f64, Vec<Vec3>)> = Vec::new();
    let mut before = false;
    for (index, kappa) in track.curvature.iter().enumerate() {
        let tight = kappa.abs() >= 1.0 / 45.0;
        if tight {
            let side = -kappa.signum();
            let (x, z) = track.at(index, side * TYRES_M);
            let point = Vec3::new(x, 0.0, z);
            match rows.last_mut() {
                Some((same, row)) if before && *same == side => row.push(point),
                _ => rows.push((side, vec![point])),
            }
        }
        before = tight;
    }
    rows.into_iter().map(|(_, row)| row).collect()
}

/// For a car that got behind a barrier, how far from the middle of the track
/// it has to stay until the barrier ends.
pub(crate) fn behind_barrier(track: &Track, index: usize, lateral_m: f64) -> Option<f64> {
    (0..20).find_map(|on| {
        let index = (index + on) % track.len();
        let (x, z) = track.center[index];
        let kappa = track.curvature[index];
        let tyres = kappa.abs() >= 1.0 / 45.0 && lateral_m * -kappa.signum() > TYRES_M;
        let concrete = x.abs() < CONCRETE_X_M && z.abs() < 3.0 && lateral_m > CONCRETE_Z_M;
        if tyres {
            Some(lateral_m.signum() * (TYRES_M + 4.0))
        } else {
            concrete.then_some(CONCRETE_Z_M + 4.0)
        }
    })
}

/// Where a car touches a barrier: at the corner that is deepest in it.
pub(crate) fn touch_wall(car: &Chassis, wall: &Wall) -> Option<Touch> {
    let along = wall.to - wall.from;
    let nearest = |point: Vec3| {
        let t = (point - wall.from).dot(along) / along.length_squared();
        wall.from + along * t.clamp(0.0, 1.0)
    };
    if (nearest(car.middle()) - car.middle()).length() > 4.0 {
        return None;
    }
    let [a, b, c, d] = car.corners();
    [
        a,
        b,
        c,
        d,
        (a + b) * 0.5,
        (b + c) * 0.5,
        (c + d) * 0.5,
        (d + a) * 0.5,
    ]
    .into_iter()
    .filter_map(|point| {
        let on_wall = nearest(point);
        let off = on_wall - point;
        let way = on_wall - car.middle();
        // Away from the car, even once a corner is past the middle.
        let out = off.try_normalize().unwrap_or_else(|| way.normalize());
        let normal = out * out.dot(way).signum();
        let depth_m = WALL_HALF_M - off.dot(normal);
        (depth_m > 0.0 && off.length() < 2.0 * WALL_HALF_M).then_some(Touch {
            point,
            normal,
            depth_m,
        })
    })
    .max_by(|a, b| a.depth_m.total_cmp(&b.depth_m))
}

/// Knocks two touching cars apart, or a car off something that stands still.
pub(crate) fn collide(a: &mut Chassis, mut b: Option<&mut Chassis>, at: &Touch) -> Option<Hit> {
    let (point, normal) = (at.point, at.normal);
    let push_out = normal * (PUSH_OUT * (at.depth_m - SLOP_M).max(0.0));
    let share = if b.is_some() { 0.5 } else { 1.0 };
    a.position -= push_out * share;
    if let Some(b) = b.as_deref_mut() {
        b.position += push_out * share;
    }
    let theirs = b.as_deref().map_or(Vec3::ZERO, |b| b.velocity_at(point));
    let meet = a.velocity_at(point) - theirs;
    let closing = meet.dot(normal);
    if closing <= 0.0 {
        return None;
    }
    let give = |way: Vec3| a.give(point, way) + b.as_deref().map_or(0.0, |b| b.give(point, way));
    let bounce = if closing > BOUNCE_FROM_M_S {
        BOUNCE
    } else {
        0.0
    };
    let push = (1.0 + bounce) * closing / give(normal);
    let slide = meet - normal * closing;
    let rub = slide.try_normalize().map_or(Vec3::ZERO, |way| {
        way * (slide.length() / give(way)).min(FRICTION * push)
    });
    let impulse = normal * push + rub;
    a.knock(point, -impulse);
    if let Some(b) = b {
        b.knock(point, impulse);
    }
    Some(Hit {
        closing_m_s: closing,
        impulse_n_s: push,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use rne_math::Quat;

    #[test]
    fn a_knock_keeps_momentum_adds_no_energy_and_turns_both_cars() {
        // One car's nose meets the other's rear corner.
        let mut a = Chassis::parked(Vec3::ZERO, Vec3::X);
        let mut b = Chassis::parked(Vec3::new(5.3, 0.0, 1.4), Vec3::X);
        a.velocity = Vec3::X * 30.0;
        b.velocity = Vec3::X * 20.0;
        let energy = a.energy_j() + b.energy_j();
        let at = touch(&a, &b).expect("touching");
        assert!((at.normal - Vec3::X).length() < 1.0e-9, "{at:?}");
        let hit = collide(&mut a, Some(&mut b), &at).expect("closing");
        assert!((hit.closing_m_s - 10.0).abs() < 1.0e-9);
        assert!((a.velocity + b.velocity - Vec3::X * 50.0).length() < 1.0e-9);
        assert!(a.energy_j() + b.energy_j() < energy);
        assert!(a.turning_rad_s.abs() > 0.1 && b.turning_rad_s.abs() > 0.1);
        assert!(b.velocity_at(at.point).x > a.velocity_at(at.point).x);
    }

    #[test]
    fn a_barrier_stops_a_car() {
        let wall = Wall {
            from: Vec3::new(-20.0, 0.0, 3.0),
            to: Vec3::new(20.0, 0.0, 3.0),
        };
        let mut car = Chassis::parked(Vec3::ZERO, Vec3::Z);
        car.velocity = Vec3::new(4.0, 0.0, 15.0);
        for _ in 0..2000 {
            car.position += car.velocity * 0.001;
            car.rotation = Quat::from_rotation_y(car.turning_rad_s * 0.001) * car.rotation;
            if let Some(at) = touch_wall(&car, &wall) {
                collide(&mut car, None, &at);
            }
        }
        assert!(car.velocity.z <= 0.0, "{}", car.velocity);
        assert!(car.corners().iter().all(|corner| corner.z < 3.01));
    }
}
