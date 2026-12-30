//! What happens when things touch: impulses, equal and opposite at the point
//! of contact, with friction and a little bounce.

use rne_math::Vec3;

/// Below this closing speed nothing bounces.
const BOUNCE_FROM_M_S: f64 = 0.5;
const BOUNCE: f64 = 0.3;
/// Friction between drones, padding and foam, and on the ground.
pub(crate) const PADDING: f64 = 0.3;
pub(crate) const CONCRETE: f64 = 0.6;
/// Turns taken to find where two shapes are closest.
const TURNS: usize = 16;

/// Something that can be knocked.
pub(crate) trait Knocked {
    fn velocity_at(&self, point: Vec3) -> Vec3;
    /// How an impulse at a point changes that point's velocity.
    fn give(&self, point: Vec3, impulse_n_s: Vec3) -> Vec3;
    fn knock(&mut self, point: Vec3, impulse_n_s: Vec3);
}

/// What stands still whatever hits it.
pub(crate) struct Fixed;

impl Knocked for Fixed {
    fn velocity_at(&self, _: Vec3) -> Vec3 {
        Vec3::ZERO
    }
    fn give(&self, _: Vec3, _: Vec3) -> Vec3 {
        Vec3::ZERO
    }
    fn knock(&mut self, _: Vec3, _: Vec3) {}
}

/// A shape: all that is within `skin_m` of a flat disc or of a line.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Shape {
    Disc {
        center: Vec3,
        normal: Vec3,
        radius_m: f64,
        skin_m: f64,
    },
    Rod {
        from: Vec3,
        to: Vec3,
        skin_m: f64,
    },
}

impl Shape {
    fn skin_m(&self) -> f64 {
        match self {
            Self::Disc { skin_m, .. } | Self::Rod { skin_m, .. } => *skin_m,
        }
    }

    fn middle(&self) -> Vec3 {
        match self {
            Self::Disc { center, .. } => *center,
            Self::Rod { from, to, .. } => (*from + *to) * 0.5,
        }
    }

    /// The point of its disc or line closest to `point`.
    fn closest(&self, point: Vec3) -> Vec3 {
        match *self {
            Self::Disc {
                center,
                normal,
                radius_m,
                ..
            } => {
                let off = point - center;
                center + (off - normal * off.dot(normal)).clamp_length_max(radius_m)
            }
            Self::Rod { from, to, .. } => {
                let along = to - from;
                let t = (point - from).dot(along) / along.length_squared().max(1.0e-12);
                from + along * t.clamp(0.0, 1.0)
            }
        }
    }
}

impl Shape {
    /// Whether any of it is within `reach_m` of a point.
    pub(crate) fn near(&self, point: Vec3, reach_m: f64) -> bool {
        (self.closest(point) - point).length() < reach_m + self.skin_m()
    }
}

/// Two shapes touching.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Touch {
    pub(crate) point: Vec3,
    /// From the first shape to the second.
    pub(crate) normal: Vec3,
    pub(crate) depth_m: f64,
}

/// Where two shapes touch, if they do.
pub(crate) fn touch(a: &Shape, b: &Shape) -> Option<Touch> {
    let reach = a.skin_m() + b.skin_m();
    // Both are convex: going from one to the other and back leads to where
    // they are closest.
    let mut on_b = b.closest(a.middle());
    let mut on_a = a.closest(on_b);
    if (on_b - a.middle()).length() > 1.0 {
        return None;
    }
    for _ in 0..TURNS {
        on_b = b.closest(on_a);
        on_a = a.closest(on_b);
    }
    let apart = on_b - on_a;
    let gap = apart.length();
    if gap >= reach {
        return None;
    }
    let normal = if gap > 1.0e-6 {
        apart / gap
    } else {
        (on_b - a.middle()).try_normalize()?
    };
    Some(Touch {
        point: on_a + normal * a.skin_m(),
        normal,
        depth_m: reach - gap,
    })
}

/// How hard two bodies met.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hit {
    pub(crate) closing_m_s: f64,
    pub(crate) impulse_n_s: f64,
}

/// Knocks two touching bodies apart. `sweep_m_s` is how fast the first one's
/// surface moves over the body it belongs to, as a turning blade does.
pub(crate) fn collide(
    a: &mut dyn Knocked,
    b: &mut dyn Knocked,
    at: &Touch,
    friction: f64,
    sweep_m_s: Vec3,
) -> Option<Hit> {
    let (point, normal) = (at.point, at.normal);
    let meet = a.velocity_at(point) - b.velocity_at(point);
    let closing = meet.dot(normal);
    if closing <= 0.0 {
        return None;
    }
    let give = |way: Vec3| (a.give(point, way) + b.give(point, way)).dot(way);
    let bounce = if closing > BOUNCE_FROM_M_S {
        BOUNCE
    } else {
        0.0
    };
    let push = (1.0 + bounce) * closing / give(normal);
    let slide = meet + sweep_m_s;
    let slide = slide - normal * slide.dot(normal);
    let rub = slide.try_normalize().map_or(Vec3::ZERO, |way| {
        way * (slide.length() / give(way)).min(friction * push)
    });
    let impulse = normal * push + rub;
    a.knock(point, -impulse);
    b.knock(point, impulse);
    Some(Hit {
        closing_m_s: closing,
        impulse_n_s: push,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quad::Quad;

    #[test]
    fn shapes_touch_where_they_are_closest() {
        let disc = Shape::Disc {
            center: Vec3::ZERO,
            normal: Vec3::Y,
            radius_m: 0.1,
            skin_m: 0.01,
        };
        let post = |x: f64| Shape::Rod {
            from: Vec3::new(x, -1.0, 0.0),
            to: Vec3::new(x, 1.0, 0.0),
            skin_m: 0.05,
        };
        assert!(touch(&disc, &post(0.17)).is_none());
        let hit = touch(&disc, &post(0.15)).expect("touching");
        assert!((hit.depth_m - 0.01).abs() < 1.0e-6, "{hit:?}");
        assert!((hit.normal - Vec3::X).length() < 1.0e-6, "{hit:?}");
    }

    #[test]
    fn a_knock_keeps_momentum_and_adds_no_energy() {
        let mut a = Quad::at(Vec3::ZERO, 0.0);
        let mut b = Quad::at(Vec3::new(0.45, 0.01, 0.02), 0.0);
        a.velocity = Vec3::new(6.0, 0.5, 0.0);
        b.velocity = Vec3::new(-2.0, 0.0, 1.0);
        let (push, energy) = (a.velocity + b.velocity, a.energy_j() + b.energy_j());
        let mut hits = 0;
        for one in a.shapes() {
            for other in b.shapes() {
                if let Some(at) = touch(&one, &other) {
                    hits +=
                        usize::from(collide(&mut a, &mut b, &at, PADDING, Vec3::ZERO).is_some());
                }
            }
        }
        assert!(hits > 0, "they do not touch");
        assert!((a.velocity + b.velocity - push).length() < 1.0e-9);
        assert!(a.energy_j() + b.energy_j() < energy);
        assert!(a.omega.length() > 0.1, "a knock at a prop turns nothing");
    }
}
