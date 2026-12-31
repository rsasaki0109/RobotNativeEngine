//! The state of a walking robot as its own sensors have it: an inertial sensor
//! in the pelvis, the angles of the joints, and switches under the soles.

use crate::estimate::Estimate;
use crate::plant::{roll_pitch_yaw, upright, Plant, State, CONTROL_HZ};
use crate::senses::Senses;
use crate::walk::{FEET, SOLE, SOLE_MIDDLE};
use rne_core::SimTime;
use rne_math::{Transform3, Vec3};
use std::collections::VecDeque;

const TICK_S: f64 = 1.0 / CONTROL_HZ;
/// The inertial sensor measures no more than this along an axis. After a harder
/// knock the speed is this much less sure.
const MOST_M_S2: f64 = 58.0;
const KNOCK_M_S: f64 = 0.1;
/// How still a foot is that stands on less than its whole sole.
const HOLDS_M_S: f64 = 0.3;
/// A foot slides when it seems to move this fast to an inertial sensor that
/// goes by the speed of this many ticks ago; by more, for each second without
/// a foot to go by.
const SLIDES_M_S: f64 = 0.03;
const BACK: usize = 20;
const LOSES_M_S2: f64 = 0.1;
/// It stands again when it has been this much slower for so many ticks.
const STILL: f64 = 0.6;
const STILL_TICKS: usize = 5;
/// Nothing slides so evenly for so many ticks, nor both feet so much alike:
/// then the speed is off, and is this unsure once put right.
const EVEN_M_S: f64 = 0.03;
const EVEN_TICKS: usize = 20;
const ALIKE_TICKS: usize = 5;
const UNSURE_M_S: f64 = 0.03;
/// How unsure it is once the feet have turned out to slide.
const SLID_M_S: f64 = 0.02;

/// A foot that presses on the ground and moves all the same.
#[derive(Clone, Copy, Debug, Default)]
struct Slide {
    /// Ticks for which it has been still, and for which it has kept to a speed.
    still: usize,
    even: usize,
    speed: Vec3,
}

/// Tells the feet that stand from those that slide: the speed of the body that
/// a foot tells, if it stands, is to be the one of a while ago and what the
/// inertial sensor has felt since.
#[derive(Debug, Default)]
struct Slides {
    /// Speeds as estimated, and what the inertial sensor has added to each.
    past: VecDeque<(Vec3, Vec3)>,
    feet: [Option<Slide>; 2],
    /// Ticks for which both feet have moved alike.
    alike: usize,
    /// How long there has been no foot to go by.
    lost_s: f64,
}

impl Slides {
    /// Gives the feet to go by. `feet` are points of the soles that touch, in the
    /// pelvis's link, and how they move there.
    fn sort(
        &mut self,
        estimate: &mut Estimate,
        added: Vec3,
        feet: [(Vec3, Vec3); 2],
        touches: [bool; 2],
    ) -> [bool; 2] {
        for (_, since) in &mut self.past {
            *since += added;
        }
        let now = estimate.speed();
        let then = self
            .past
            .front()
            .map_or(now, |(speed, since)| *speed + *since);
        let speeds = feet.map(|(at, moves)| estimate.speed_of(at, moves));
        let bound = SLIDES_M_S + LOSES_M_S2 * self.lost_s;
        let (mut begins, mut off) = (false, None);
        for ((slide, speed), touches) in self.feet.iter_mut().zip(speeds).zip(touches) {
            if !touches {
                *slide = None;
            } else if let Some(slides) = slide {
                let still = speed.length() < STILL * bound;
                slides.still = if still { slides.still + 1 } else { 0 };
                if speed.distance(slides.speed) < EVEN_M_S {
                    slides.even += 1;
                } else {
                    (slides.even, slides.speed) = (0, speed);
                }
                if slides.still >= STILL_TICKS {
                    *slide = None;
                } else if slides.even > EVEN_TICKS {
                    off = Some(slides.speed);
                }
            } else if (speed - now + then).length() > bound {
                *slide = Some(Slide {
                    speed,
                    ..Slide::default()
                });
                begins = true;
            }
        }
        let mut stands = [0, 1].map(|foot| touches[foot] && self.feet[foot].is_none());
        if stands == [false; 2] {
            if begins {
                estimate.restart(then, SLID_M_S);
                self.past.clear();
            }
            let alike = self.feet.iter().all(Option::is_some)
                && (speeds[0] - speeds[1]).length() < EVEN_M_S;
            self.alike = if alike { self.alike + 1 } else { 0 };
            if self.alike > ALIKE_TICKS {
                off = Some((speeds[0] + speeds[1]) * 0.5);
            }
            if let Some(off) = off {
                estimate.restart(now - off, UNSURE_M_S);
                self.past.clear();
                self.feet = [None; 2];
                stands = touches;
            }
        } else {
            self.alike = 0;
        }
        self.lost_s = if stands == [false; 2] {
            self.lost_s + TICK_S
        } else {
            0.0
        };
        stands
    }

    fn remember(&mut self, speed: Vec3) {
        self.past.push_back((speed, Vec3::ZERO));
        if self.past.len() > BACK {
            self.past.pop_front();
        }
    }
}

/// The sensors, and what is made of them.
#[derive(Debug)]
pub struct Felt {
    senses: Senses,
    estimate: Estimate,
    /// None if every foot that touches is taken to stand.
    slides: Option<Slides>,
    ticks: u64,
}

impl Felt {
    /// Begins at rest, with the robot where it is. `doubts` if it does not
    /// take every foot on the ground to stand still.
    pub fn new(seed: u64, plant: &Plant, doubts: bool) -> Self {
        let body = &plant.bodies[0];
        let state = plant.state(0);
        let lever = body
            .model
            .link_inertia(0)
            .map_or(Vec3::ZERO, |inertia| inertia.center_of_mass_m);
        let mut senses = Senses::new(seed, body.joints.len());
        senses.angles.copy_from_slice(&state.q[6..]);
        let pelvis = state.motions[0].world_transform;
        let pelvis = Transform3::from_translation_rotation(pelvis.translation, pelvis.rotation);
        let mut estimate = Estimate::new(pelvis, lever);
        estimate.level = false;
        Self {
            senses,
            estimate,
            slides: doubts.then(Slides::default),
            ticks: 0,
        }
    }

    /// Reads the sensors once more. `pads` says which corners of the soles
    /// touch.
    pub fn state(&mut self, plant: &Plant, pads: [[bool; 4]; 2]) -> State {
        let body = &plant.bodies[0];
        let joints = body.joints.iter().map(|joint| {
            let angle = plant.sim.named_joint_position(joint).expect("a joint");
            let speed = plant.sim.named_joint_velocity(joint).expect("a joint");
            (angle, speed)
        });
        self.senses.feel_joints(joints);
        let now = SimTime::from_ticks(self.ticks * (1.0e9 / CONTROL_HZ) as u64);
        self.ticks += 1;
        let pelvis = body.model.link_entity(0).expect("a pelvis");
        let felt = self.senses.feel_motion(plant.sim.world(), pelvis, now);
        let force = felt.linear_acceleration_m_s2;
        let was = self.estimate.speed();
        self.estimate
            .go_on(felt.angular_velocity_rad_s, force, TICK_S);
        let added = self.estimate.speed() - was;
        if force.abs().max_element() > MOST_M_S2 {
            self.estimate.restart(self.estimate.speed(), KNOCK_M_S);
            if let Some(slides) = &mut self.slides {
                slides.past.clear();
            }
        }
        self.stand(plant, pads, added);

        let pelvis = self.estimate.pelvis();
        let (roll, pitch, yaw) = roll_pitch_yaw(pelvis.rotation * upright().inverse());
        let mut q = pelvis.translation.to_array().to_vec();
        q.extend([roll, pitch, yaw]);
        q.extend_from_slice(&self.senses.angles);
        let mut qd: Vec<f64> = self
            .estimate
            .twist()
            .iter()
            .flat_map(|part| part.to_array())
            .collect();
        qd.extend_from_slice(&self.senses.speeds);
        body.state_at(q, qd)
    }

    /// Corrects the estimate by the feet. The inertial sensor has `added` this
    /// to the speed.
    fn stand(&mut self, plant: &Plant, pads: [[bool; 4]; 2], added: Vec3) {
        let body = &plant.bodies[0];
        let [mut q, mut qd] = [vec![0.0; 6], vec![0.0; 6]];
        q.extend_from_slice(&self.senses.angles);
        qd.extend_from_slice(&self.senses.speeds);
        let links = body.state_at(q, qd).motions;
        let base = links[0].world_transform;
        let into = base.rotation.inverse();
        let legs = FEET.map(|foot| {
            let at = links[body.link_index(foot)].world_transform;
            Transform3::from_translation_rotation(
                into * (at.translation - base.translation),
                into * at.rotation,
            )
        });
        let count = pads.map(|pads| pads.iter().filter(|pad| **pad).count());
        // The middle of what touches, and how it moves.
        let feet = [0, 1].map(|foot| {
            let sum: Vec3 = (0..4)
                .filter(|pad| pads[foot][*pad])
                .map(|pad| SOLE[pad])
                .sum();
            let middle = match count[foot] {
                0 => SOLE_MIDDLE,
                count => sum / count as f64,
            };
            let link = &links[body.link_index(FEET[foot])];
            let arm = link.world_transform.rotation * middle;
            let speed =
                link.linear_velocity_world_m_s + link.angular_velocity_world_rad_s.cross(arm);
            let at = legs[foot].translation + legs[foot].rotation * middle;
            (at, into * speed)
        });
        let touches = count.map(|count| count > 0);
        let stands = match &mut self.slides {
            Some(slides) => slides.sort(&mut self.estimate, added, feet, touches),
            None => touches,
        };
        let whole = [0, 1].map(|foot| stands[foot] && count[foot] >= 3);
        self.estimate.stand(legs, whole);
        for foot in 0..2 {
            if stands[foot] && !whole[foot] {
                self.estimate.hold(feet[foot].0, feet[foot].1, HOLDS_M_S);
            }
        }
        if let Some(slides) = &mut self.slides {
            slides.remember(self.estimate.speed());
        }
    }
}
