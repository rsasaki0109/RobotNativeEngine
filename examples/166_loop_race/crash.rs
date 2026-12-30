//! What happens when things touch: boxes that knock each other, the road and
//! its rails by impulses, with friction.
//!
//! An impulse acts on both bodies, equal and opposite, at the point where
//! they touch. Bodies do not dent; the low restitution stands for what a
//! crash takes up.

use crate::course::{Course, WIDTH_M};
use crate::GRAVITY;
use rne_math::{Quat, Transform3, Vec3};

/// The lit rails along the road's edges stand this high.
pub(crate) const RAIL_M: f64 = 0.3;
/// Below this closing speed nothing bounces.
const BOUNCE_FROM_M_S: f64 = 0.5;
/// Share of an overlap taken out in each step, past a small slop.
const PUSH_OUT: f64 = 0.1;
const SLOP_M: f64 = 0.003;

/// A rigid body with a box for a hull.
#[derive(Clone, Debug)]
pub(crate) struct Rigid {
    pub(crate) position: Vec3,
    pub(crate) rotation: Quat,
    pub(crate) velocity: Vec3,
    /// In world axes.
    pub(crate) omega: Vec3,
    pub(crate) mass_kg: f64,
    /// About the body's own forward, up and right axes.
    pub(crate) inertia_kg_m2: Vec3,
    /// The box and its middle, from the center of mass.
    pub(crate) half_m: Vec3,
    pub(crate) middle_m: Vec3,
}

/// How two surfaces meet.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Feel {
    pub(crate) bounce: f64,
    pub(crate) friction: f64,
}

/// Two boxes touching.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Touch {
    point: Vec3,
    /// From the first body to the second.
    normal: Vec3,
    pub(crate) depth_m: f64,
}

impl Rigid {
    pub(crate) fn velocity_at(&self, point: Vec3) -> Vec3 {
        self.velocity + self.omega.cross(point - self.position)
    }

    /// Moves the body by one step under a force and a torque, in world axes.
    pub(crate) fn advance(&mut self, force_n: Vec3, torque_n_m: Vec3, dt_s: f64) {
        self.velocity += force_n * (dt_s / self.mass_kg);
        self.position += self.velocity * dt_s;
        let into = self.rotation.inverse();
        let own = into * self.omega;
        let spun = into * torque_n_m - own.cross(own * self.inertia_kg_m2);
        self.omega = self.rotation * (own + spun / self.inertia_kg_m2 * dt_s);
        self.rotation = (Quat::from_scaled_axis(self.omega * dt_s) * self.rotation).normalize();
    }

    fn turn_by(&self, twist: Vec3) -> Vec3 {
        self.rotation * (self.rotation.inverse() * twist / self.inertia_kg_m2)
    }

    fn knock(&mut self, point: Vec3, impulse_n_s: Vec3) {
        self.velocity += impulse_n_s / self.mass_kg;
        self.omega += self.turn_by((point - self.position).cross(impulse_n_s));
    }

    /// How much an impulse along `way` at a point speeds that point up.
    fn give(&self, point: Vec3, way: Vec3) -> f64 {
        let arm = point - self.position;
        1.0 / self.mass_kg + self.turn_by(arm.cross(way)).cross(arm).dot(way)
    }

    fn axes(&self) -> [Vec3; 3] {
        [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| self.rotation * axis)
    }

    fn middle(&self) -> Vec3 {
        self.position + self.rotation * self.middle_m
    }

    pub(crate) fn corners(&self) -> [Vec3; 8] {
        std::array::from_fn(|i| {
            let side = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
            self.middle() + self.rotation * (self.half_m * Vec3::new(side(1), side(2), side(4)))
        })
    }

    fn holds(&self, point: Vec3) -> bool {
        let own = (self.rotation.inverse() * (point - self.middle())).abs();
        own.cmple(self.half_m + Vec3::splat(1.0e-6)).all()
    }

    /// Kinetic energy, in joules.
    #[cfg(test)]
    fn energy_j(&self) -> f64 {
        let own = self.rotation.inverse() * self.omega;
        0.5 * self.mass_kg * self.velocity.length_squared()
            + 0.5 * (own * own).dot(self.inertia_kg_m2)
    }
}

/// Where two boxes overlap, along the face axis on which they overlap least.
pub(crate) fn touch(a: &Rigid, b: &Rigid) -> Option<Touch> {
    let between = b.middle() - a.middle();
    if between.length() > a.half_m.length() + b.half_m.length() {
        return None;
    }
    let (of_a, of_b) = (a.axes(), b.axes());
    let reach = |axes: &[Vec3; 3], half: Vec3, way: Vec3| -> f64 {
        (0..3).map(|i| half[i] * axes[i].dot(way).abs()).sum()
    };
    let edges = of_a
        .iter()
        .flat_map(|p| of_b.iter().map(|q| p.cross(*q)))
        .filter(|way| way.length() > 1.0e-3)
        .map(|way| (way.normalize(), false));
    let faces = of_a.iter().chain(&of_b).map(|way| (*way, true));
    let mut best: Option<(f64, Vec3)> = None;
    for (way, face) in faces.chain(edges) {
        let apart = between.dot(way);
        let depth = reach(&of_a, a.half_m, way) + reach(&of_b, b.half_m, way) - apart.abs();
        if depth <= 0.0 {
            return None;
        }
        if face && best.is_none_or(|(least, _)| depth < least) {
            best = Some((depth, way * apart.signum()));
        }
    }
    let (depth_m, normal) = best?;
    // The middle of the corners inside the other box, or between the boxes
    // where only edges cross.
    let inside: Vec<Vec3> = a
        .corners()
        .into_iter()
        .filter(|corner| b.holds(*corner))
        .chain(b.corners().into_iter().filter(|corner| a.holds(*corner)))
        .collect();
    let point = if inside.is_empty() {
        a.middle() + between * 0.5
    } else {
        inside.iter().sum::<Vec3>() / inside.len() as f64
    };
    Some(Touch {
        point,
        normal,
        depth_m,
    })
}

/// Knocks two touching bodies apart; returns the impulse along the normal and
/// the speed at which they closed.
pub(crate) fn collide(a: &mut Rigid, b: &mut Rigid, touch: &Touch, feel: Feel) -> (f64, f64) {
    let Touch {
        point,
        normal,
        depth_m,
    } = *touch;
    let moving = b.velocity_at(point) - a.velocity_at(point);
    let closing = -moving.dot(normal);
    let mut push = 0.0;
    if closing > 0.0 {
        let bounce = if closing > BOUNCE_FROM_M_S {
            feel.bounce
        } else {
            0.0
        };
        push = (1.0 + bounce) * closing / (a.give(point, normal) + b.give(point, normal));
        a.knock(point, -normal * push);
        b.knock(point, normal * push);
        let moving = b.velocity_at(point) - a.velocity_at(point);
        let slides = moving - normal * moving.dot(normal);
        let speed = slides.length();
        if speed > 1.0e-6 {
            let way = slides / speed;
            let stop = speed / (a.give(point, way) + b.give(point, way));
            let drag = way * stop.min(feel.friction * push);
            a.knock(point, drag);
            b.knock(point, -drag);
        }
    }
    let out = normal * (PUSH_OUT * (depth_m - SLOP_M).max(0.0) / (a.mass_kg + b.mass_kg));
    a.position -= out * b.mass_kg;
    b.position += out * a.mass_kg;
    (push, closing)
}

/// A point of a body against something that does not move.
fn hit(body: &mut Rigid, point: Vec3, normal: Vec3, depth_m: f64, feel: Feel) -> f64 {
    let closing = -body.velocity_at(point).dot(normal);
    body.position += normal * (PUSH_OUT * (depth_m - SLOP_M).max(0.0));
    if closing <= 0.0 {
        return 0.0;
    }
    let bounce = if closing > BOUNCE_FROM_M_S {
        feel.bounce
    } else {
        0.0
    };
    let push = (1.0 + bounce) * closing / body.give(point, normal);
    body.knock(point, normal * push);
    let moving = body.velocity_at(point);
    let slides = moving - normal * moving.dot(normal);
    let speed = slides.length();
    if speed > 1.0e-6 {
        let way = slides / speed;
        let stop = speed / body.give(point, way);
        body.knock(point, -way * stop.min(feel.friction * push));
    }
    push
}

/// Keeps a body's corners above the road and inside its rails; returns the
/// impulses of the road and of the rails.
pub(crate) fn hit_road(body: &mut Rigid, course: &Course, near_m: f64, feel: Feel) -> (f64, f64) {
    let ahead = course.at(near_m);
    let (mut road_n_s, mut rail_n_s) = (0.0, 0.0);
    for corner in body.corners() {
        let near = near_m + (corner - ahead.position).dot(ahead.forward);
        let at = course.locate(corner, near);
        let past = at.offset_m.abs() - 0.5 * WIDTH_M;
        let up = at.sample.surface(at.offset_m).up;
        if past < 0.35 && (-0.4..0.0).contains(&at.height_m) {
            road_n_s += hit(body, corner, up, -at.height_m, feel);
        }
        if (0.0..0.6).contains(&past) && at.height_m.abs() < RAIL_M {
            let inward = -at.sample.right * at.offset_m.signum();
            rail_n_s += hit(body, corner, inward, past, feel);
        }
    }
    (road_n_s, rail_n_s)
}

/// A foam block that slides on a rail across the road until a car knocks it
/// off, and tumbles from then on.
#[derive(Clone, Debug)]
pub(crate) struct Block {
    pub(crate) body: Rigid,
    pub(crate) loose: bool,
    /// Where it is along the course.
    pub(crate) s_m: f64,
    pub(crate) offset_m: f64,
}

const FOAM_KG_M3: f64 = 20.0;
const FOAM: Feel = Feel {
    bounce: 0.3,
    friction: 0.6,
};
/// Air drag as acceleration per speed squared: a big light box.
const FOAM_DRAG_PER_M: f64 = 0.02;

impl Block {
    /// On its rail.
    pub(crate) fn hung(half_m: Vec3, pose: Transform3, s_m: f64, offset_m: f64) -> Self {
        let mass_kg = FOAM_KG_M3 * 8.0 * half_m.x * half_m.y * half_m.z;
        let square = half_m * half_m;
        Self {
            body: Rigid {
                position: pose.translation,
                rotation: pose.rotation,
                velocity: Vec3::ZERO,
                omega: Vec3::ZERO,
                mass_kg,
                inertia_kg_m2: Vec3::new(
                    square.y + square.z,
                    square.x + square.z,
                    square.x + square.y,
                ) * (mass_kg / 3.0),
                half_m,
                middle_m: Vec3::ZERO,
            },
            loose: false,
            s_m,
            offset_m,
        }
    }

    /// Slides it along its rail.
    pub(crate) fn slide(&mut self, position: Vec3, offset_m: f64, dt_s: f64) {
        self.body.velocity = (position - self.body.position) / dt_s;
        self.body.position = position;
        self.offset_m = offset_m;
    }

    /// Lets it fall, slide and roll.
    pub(crate) fn tumble(&mut self, course: &Course, dt_s: f64) {
        let body = &mut self.body;
        let drag = body.velocity * (FOAM_DRAG_PER_M * body.velocity.length());
        let force = (GRAVITY - drag) * body.mass_kg;
        body.advance(force, Vec3::ZERO, dt_s);
        let at = course.locate(body.position, self.s_m);
        self.s_m = at.s_m.rem_euclid(course.length_m());
        self.offset_m = at.offset_m;
        if at.height_m.abs() < 5.0 && at.offset_m.abs() < WIDTH_M {
            hit_road(body, course, self.s_m, FOAM);
        }
    }

    /// Whether it is in anyone's way.
    pub(crate) fn on_road(&self, course: &Course) -> bool {
        let at = course.locate(self.body.position, self.s_m);
        at.offset_m.abs() < 0.5 * WIDTH_M + 1.0 && (-1.0..4.0).contains(&at.height_m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(at: Vec3, velocity: Vec3) -> Rigid {
        Rigid {
            position: at,
            rotation: Quat::IDENTITY,
            velocity,
            omega: Vec3::ZERO,
            mass_kg: 800.0,
            inertia_kg_m2: Vec3::new(260.0, 1150.0, 1050.0),
            half_m: Vec3::new(2.3, 0.3, 0.97),
            middle_m: Vec3::ZERO,
        }
    }

    #[test]
    fn a_crash_keeps_momentum_and_loses_energy() {
        let mut a = cube(Vec3::ZERO, Vec3::new(50.0, 0.0, 3.0));
        let mut b = cube(Vec3::new(4.5, 0.0, 0.9), Vec3::new(38.0, 0.0, 0.0));
        b.mass_kg = 180.0;
        let momentum = |a: &Rigid, b: &Rigid| a.velocity * a.mass_kg + b.velocity * b.mass_kg;
        let spin = |body: &Rigid| {
            body.position.cross(body.velocity * body.mass_kg)
                + body.rotation * (body.rotation.inverse() * body.omega * body.inertia_kg_m2)
        };
        let (before, energy) = (momentum(&a, &b), a.energy_j() + b.energy_j());
        let turning = spin(&a) + spin(&b);
        let met = touch(&a, &b).expect("they overlap by 0.1 m");
        let feel = Feel {
            bounce: 0.2,
            friction: 0.4,
        };
        // Pushing the overlap out moves the bodies, not their momentum.
        let depth_m = 0.0;
        let (push, closing) = collide(&mut a, &mut b, &Touch { depth_m, ..met }, feel);
        assert!(push > 0.0 && (closing - 12.0).abs() < 1.0e-9, "{closing}");
        assert!((momentum(&a, &b) - before).length() < 1.0e-6);
        assert!((spin(&a) + spin(&b) - turning).length() < 1.0e-6);
        assert!(a.energy_j() + b.energy_j() < energy);
        assert!(b.velocity.x > a.velocity.x);
    }

    #[test]
    fn boxes_side_by_side_do_not_touch() {
        let a = cube(Vec3::ZERO, Vec3::ZERO);
        assert!(touch(&a, &cube(Vec3::new(1.0, 0.0, 1.95), Vec3::ZERO)).is_none());
        let met = touch(&a, &cube(Vec3::new(1.0, 0.0, 1.90), Vec3::ZERO)).expect("touch");
        assert!((met.depth_m - 0.04).abs() < 1.0e-9 && met.normal.z > 0.99);
    }

    #[test]
    fn a_loose_block_comes_to_rest_on_the_road() {
        let course = Course::build();
        let sample = course.at(60.0);
        let pose = Transform3::from_translation_rotation(
            sample.point(1.0) + sample.normal * 1.6,
            Quat::from_rotation_y(0.3) * Quat::from_rotation_z(0.2),
        );
        let mut block = Block::hung(Vec3::new(0.6, 1.1, 1.7), pose, 60.0, 1.0);
        block.body.velocity = Vec3::X * 20.0;
        for _ in 0..8000 {
            block.tumble(&course, 1.0e-3);
        }
        assert!(block.on_road(&course));
        assert!(
            block.body.velocity.length() < 0.1,
            "{}",
            block.body.velocity
        );
        assert!(block.s_m > 65.0);
    }
}
