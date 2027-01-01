//! Walking that decides every step anew: where the foot in the air comes down
//! and when, from where the body is about to tip to.
//!
//! The body is taken for a mass on a light leg. Its *tipping point*, the
//! center of mass plus its velocity over `omega`, runs away from the foot it
//! stands on, faster the further it is from it. A foot put down a certain
//! way behind that point lets the walk go on as before.

use crate::footing::Footing;
use crate::rough::{Lies, Rough, Sight};
use crate::route;
use g1_parkour::plant::{upright, Body, State, CONTROL_HZ};
use g1_parkour::walk::{
    hold_rotation, soles, stand_angle, FEET, FRICTION, GRAVITY_M_S2, HEIGHT_M, SOLE, SOLE_MIDDLE,
};
use rne_math::{Quat, Vec3};
use rne_wbc::{
    ComTask, ContactPoint, FrameReference, FrameTask, PostureTask, WholeBodyConfig,
    WholeBodyController, WholeBodyProblem,
};

const TICK_S: f64 = 1.0 / CONTROL_HZ;
/// The weight first has to come over to one foot.
const FIRST_S: f64 = 0.5;
/// The quickest swing.
const QUICK_S: f64 = 0.24;
/// Between the middles of the feet, sideways: walking, least and most.
const WIDTH_M: f64 = 0.237;
const APART_M: [f64; 2] = [0.15, 0.60];
/// Longest step.
const LONGEST_M: f64 = 0.50;
pub const STRIDE_M: f64 = 0.28;
/// The least of these where there is hardly any grip, and the first on ground
/// that rocks.
const SLICK_STRIDE_M: f64 = 0.07;
const SLICK_WIDTH_M: f64 = 0.16;
const SLICK_SWING_S: f64 = 0.30;
const LOOSE_STRIDE_M: f64 = 0.14;
/// When in a swing the other foot has settled, and is not about to roll off.
const SETTLED_S: f64 = 0.05;
const LEAVES_S: f64 = 0.20;
/// Furthest back to its line in one step.
const RETURNS_M: f64 = 0.05;
/// From the middle of the sole to where the ground can push.
const SOLE_HALF_M: Vec3 = Vec3::new(0.065, 0.0, 0.022);
/// How far both feet together can move it.
const SHIFTS_M: Vec3 = Vec3::new(0.10, 0.0, 0.10);
/// How hard the ankles pull the tipping point back.
const PULL: f64 = 2.0;
/// A foot is not led elsewhere this short before it lands.
const LAST_S: f64 = 0.06;
/// On ground not known: how the foot takes up a change of plan, how high it is
/// by which part of its swing, and what it leaves for the way down.
const CALM_S: f64 = 0.1;
const TOPS: f64 = 0.6;
const DOWN_S: f64 = 0.15;
/// The same when it picks its places: quicker up and down, but no quick steps.
const PICKS_QUICK_S: f64 = 0.28;
const PICKS_TOPS: f64 = 0.5;
const PICKS_DOWN_S: f64 = 0.11;
/// It passes this much over what is on its way, first goes straight up this
/// long before anything higher than that, and is as good as there this close.
const CLEARS_M: f64 = 0.05;
const WAITS_S: f64 = 0.07;
const LOW_EDGE_M: f64 = 0.012;
const ARRIVED_M: f64 = 0.03;
/// This close to the goal the ground is even, and it stops picking.
const NEAR_M: f64 = 0.5;
/// How fast it turns to lie as the place does that it is seen to go to, and
/// how much of that place counts, from the middle of the sole.
const TURNS_S: f64 = 0.05;
const SOLE_REACH_M: [f64; 2] = [0.085, 0.03];
/// A leg left behind goes on its toes with the knee this straight.
const TOES_RAD: f64 = 0.5;
const KNEES: [&str; 2] = ["left_knee_link", "right_knee_link"];

/// How it steps.
#[derive(Clone, Copy, Debug)]
struct Gait {
    /// Both feet stand at the start of a step, then one swings.
    double_s: f64,
    swing_s: f64,
    /// What a quicker step costs, against one that goes elsewhere.
    haste: f64,
    lift_m: f64,
    /// How fast a foot goes on down that has not met the ground.
    sinks_m_s: f64,
    /// The center of mass over the ground.
    height_m: f64,
    /// How much the foot in the air matters.
    foot_weight: f64,
    /// How firmly a foot that slides or rocks is stopped, in 1/s.
    steadies: f64,
}

/// On a floor.
const FLAT: Gait = Gait {
    double_s: 0.10,
    swing_s: 0.46,
    haste: 0.3,
    lift_m: 0.06,
    sinks_m_s: 0.15,
    height_m: HEIGHT_M,
    foot_weight: 1.0e3,
    steadies: 0.0,
};
/// On ground not known: shorter steps in time, lower, feet led more softly.
/// A foot that has to go on down does so as fast as the body does ahead, or the
/// next step has to be too long.
const ROUGH: Gait = Gait {
    double_s: 0.10,
    swing_s: 0.38,
    haste: 1.0,
    lift_m: 0.07,
    sinks_m_s: 1.0,
    height_m: 0.63,
    foot_weight: 300.0,
    steadies: 20.0,
};

fn omega() -> f64 {
    (GRAVITY_M_S2 / HEIGHT_M).sqrt()
}

fn flat(v: Vec3) -> Vec3 {
    Vec3::new(v.x, 0.0, v.z)
}

/// Where a foot is on its way, and how it moves.
#[derive(Clone, Copy, Debug, Default)]
struct Way {
    at: Vec3,
    velocity: Vec3,
    acceleration: Vec3,
}

/// One axis, one tick on: smoothly to rest at `to` in `left_s`.
fn glide(at: &mut f64, velocity: &mut f64, acceleration: &mut f64, to: f64, left_s: f64) {
    let t = left_s.max(2.0 * TICK_S);
    let jerk = (60.0 * (to - *at) - 36.0 * *velocity * t - 9.0 * *acceleration * t * t) / t.powi(3);
    *at += (*velocity + (0.5 * *acceleration + jerk * TICK_S / 6.0) * TICK_S) * TICK_S;
    *velocity += (*acceleration + 0.5 * jerk * TICK_S) * TICK_S;
    *acceleration += jerk * TICK_S;
}

impl Way {
    /// One tick on over the ground, to be at `to` in `left_s`.
    fn aside(&mut self, to: Vec3, left_s: f64) {
        let Self {
            at,
            velocity,
            acceleration,
        } = self;
        glide(
            &mut at.x,
            &mut velocity.x,
            &mut acceleration.x,
            to.x,
            left_s,
        );
        glide(
            &mut at.z,
            &mut velocity.z,
            &mut acceleration.z,
            to.z,
            left_s,
        );
    }
}

/// What the walk is doing.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// On both feet, not going anywhere.
    Stands,
    /// In a step: the foot that swings and how long the step has lasted.
    Steps { foot: usize, into_s: f64 },
}

/// A step that has ended.
#[derive(Clone, Copy, Debug)]
pub struct Landing {
    pub foot: usize,
    pub at: Vec3,
    /// Where it was going when nothing was the matter, and how far that is.
    pub meant: Vec3,
    pub off_m: f64,
    pub swing_s: f64,
}

/// The walk, step by step.
#[derive(Debug)]
pub struct Strider {
    controller: WholeBodyController,
    posture: Vec<f64>,
    feet: [usize; 2],
    pub torso: usize,
    phase: Phase,
    way: Way,
    /// Where the swinging foot goes, how long its swing is, and where it
    /// would go had nothing happened.
    to: Vec3,
    swing_s: f64,
    double_s: f64,
    /// How long the weight stays where it is, the foot having come down early.
    hold_s: f64,
    usual: Vec3,
    /// Pushing point at the start of the step.
    from: Vec3,
    /// Where to stop.
    goal: Vec3,
    pub landings: Vec<Landing>,
    pub reacts: bool,
    calm: usize,
    gait: Gait,
    /// Whether it picks good places for its feet, near where they would go.
    pub picks: bool,
    /// Where the foot would go if every place were good.
    wish: Vec3,
    /// Height of the foot that stands.
    stand_m: f64,
    /// Where the next steps go, this one first.
    route: Vec<Vec3>,
    /// Set when it learns how slippery and how loose the ground is.
    pub footing: Option<Footing>,
    /// Set on ground that is neither flat nor known.
    pub rough: Option<Rough>,
    /// How the place lies where the swinging foot goes, if it is seen.
    lies: Option<Lies>,
    /// Which way is up for it on its way there.
    up: Vec3,
}

impl Strider {
    pub fn new(body: &Body, goal: Vec3, reacts: bool) -> Self {
        Self {
            controller: WholeBodyController::new(WholeBodyConfig {
                com_weight: 1.0e3,
                posture_weight: 1.0,
                torque_limits_nm: Some(body.torque_limit_nm.clone()),
                enforce_torque_limits: true,
                enforce_contact_cones: true,
                force_regularization: 1.0e-3,
                ..WholeBodyConfig::default()
            }),
            posture: body.joints.iter().map(|name| stand_angle(name)).collect(),
            feet: FEET.map(|name| body.link_index(name)),
            torso: body.link_index("torso_link"),
            phase: Phase::Stands,
            way: Way::default(),
            to: Vec3::ZERO,
            swing_s: FLAT.swing_s,
            double_s: FLAT.double_s,
            hold_s: 0.0,
            usual: Vec3::ZERO,
            from: Vec3::ZERO,
            goal,
            landings: Vec::new(),
            reacts,
            calm: 0,
            gait: FLAT,
            picks: false,
            wish: Vec3::ZERO,
            stand_m: 0.0,
            route: Vec::new(),
            footing: None,
            rough: None,
            lies: None,
            up: Vec3::Y,
        }
    }

    /// For ground it has to feel its way over; it starts at the height of the
    /// goal.
    #[must_use]
    pub fn on_rough(mut self) -> Self {
        self.gait = ROUGH;
        self.rough = Some(Rough::new(self.goal.y));
        self
    }

    /// Where the next steps are planned to go, if it picks its places.
    pub fn route(&self) -> &[Vec3] {
        &self.route
    }

    pub fn stands(&self) -> bool {
        self.phase == Phase::Stands
    }

    /// Starts to walk with this foot.
    pub fn go(&mut self, foot: usize, soles: [Vec3; 2]) {
        self.from = flat(soles[0] + soles[1]) * 0.5;
        self.phase = Phase::Steps { foot, into_s: 0.0 };
        self.swing_s = self.gait.swing_s;
        self.double_s = FIRST_S;
        self.hold_s = 0.0;
        self.calm = 0;
    }

    /// How far a step goes ahead and beside the other foot: less on ground that
    /// is slippery, and not as far ahead on loose ground.
    fn paces(&self) -> (f64, f64) {
        let Some(footing) = &self.footing else {
            return (STRIDE_M, WIDTH_M);
        };
        let loose_m = LOOSE_STRIDE_M + (STRIDE_M - LOOSE_STRIDE_M) * footing.firm;
        let stride_m = footing.between(SLICK_STRIDE_M, STRIDE_M);
        (
            stride_m.min(loose_m),
            footing.between(SLICK_WIDTH_M, WIDTH_M),
        )
    }

    /// Feels the ground with the feet that stand.
    fn feel(&mut self, state: &State, planted: [bool; 2], touches: [bool; 2]) {
        let (Some(footing), Some(rough)) = (&mut self.footing, &self.rough) else {
            return;
        };
        let feet: Vec<_> = (0..2)
            .filter(|foot| planted[*foot] && touches[*foot])
            .map(|foot| (self.feet[foot], rough.pads[foot]))
            .collect();
        let swung_s = match self.phase {
            Phase::Steps { into_s, .. } => into_s - self.double_s,
            Phase::Stands => 0.0,
        };
        footing.feel(state, &feet, (SETTLED_S..LEAVES_S).contains(&swung_s));
    }

    /// Decides the step under way; gives where the ground is to push.
    fn decide(
        &mut self,
        foot: usize,
        into_s: f64,
        state: &State,
        soles: [Vec3; 2],
        sight: Option<&dyn Sight>,
    ) -> Vec3 {
        let (w, gait) = (omega(), self.gait);
        self.stand_m = soles[1 - foot].y;
        let tip = flat(state.com + state.com_velocity / w);
        let stand = flat(soles[1 - foot]);
        let side = if foot == 0 { -1.0 } else { 1.0 };
        let (stride_m, width_m) = self.paces();
        // The usual step: ahead, and a little toward the line.
        let ahead = (self.goal.x - stand.x).clamp(-stride_m, stride_m);
        let middle = stand.z + 0.5 * side * width_m;
        let back = (0.5 * (self.goal.z - middle)).clamp(-RETURNS_M, RETURNS_M);
        let usual = stand + Vec3::new(ahead, 0.0, side * width_m + back);
        // How far the tipping point is to be from the new foot when the weight
        // comes over it, for the walk to go on like that.
        let grows = (w * (gait.double_s + gait.swing_s)).exp();
        let lead = Vec3::new(
            ahead / (grows - 1.0),
            0.0,
            back / (grows - 1.0) - side * width_m / (grows + 1.0),
        );
        self.plan(into_s, side, soles, sight);
        let (usual, lead) = self.leads(side, grows).unwrap_or((usual, lead));
        self.usual = usual;
        // The weight goes over to the standing foot meanwhile.
        let (from, hold_s, double_s) = (self.from, self.hold_s, self.double_s);
        let over_at = |into_s: f64| {
            let shift = (into_s - hold_s) / (double_s - hold_s);
            from.lerp(stand, shift.clamp(0.0, 1.0))
        };
        let over = over_at(into_s);
        // Where the tipping point is off if the step ends in `left` seconds,
        // now and by then.
        let off = |left: f64| -> (Vec3, Vec3) {
            let late = (double_s - into_s).max(0.0);
            let at_shift_end = stand + (usual + lead - stand) * (-w * (left - late)).exp();
            // Back through the shift, on which the pushing point moves evenly.
            let mut wanted = at_shift_end;
            let count = (late / 0.01).ceil() as usize;
            for k in 0..count {
                let h = late / count as f64;
                let push = over_at(double_s - (k as f64 + 0.5) * h);
                wanted = push + (wanted - push) * (-w * h).exp();
            }
            let now = tip - wanted;
            let mut then = now;
            let count = (left / 0.01).ceil().max(1.0) as usize;
            let h = left / count as f64;
            for k in 0..count {
                let least = if k as f64 * h < late {
                    SHIFTS_M
                } else {
                    SOLE_HALF_M
                };
                let pull = (then * PULL).clamp(-least, least);
                then = pull + (then - pull) * (w * h).exp();
            }
            (now, then)
        };
        let left_of = |swing_s: f64| double_s + swing_s - into_s + 0.5 * gait.double_s;
        let swung = into_s - self.double_s;
        let within = |to: Vec3| {
            let by = to - stand;
            let [near, wide] = APART_M;
            let (x, z) = (
                by.x.clamp(-LONGEST_M, LONGEST_M),
                (side * by.z).clamp(near, wide),
            );
            stand + Vec3::new(x, 0.0, side * z)
        };
        if self.reacts && swung < self.swing_s - LAST_S {
            let (was_s, was) = (self.swing_s, self.wish);
            let mut best = f64::INFINITY;
            let quick_s = if self.picks { PICKS_QUICK_S } else { QUICK_S };
            let soonest = quick_s.max(swung + LAST_S).min(gait.swing_s);
            for k in 0..=12 {
                let swing_s = gait.swing_s + (soonest - gait.swing_s) * f64::from(k) / 12.0;
                let wish = usual + off(left_of(swing_s)).1;
                let to = within(wish);
                let price = 100.0 * (wish - to).length_squared()
                    + (to - usual).length_squared()
                    + gait.haste * (swing_s - gait.swing_s).powi(2);
                if price < best {
                    best = price;
                    self.swing_s = swing_s;
                    self.wish = to;
                }
            }
            if self.rough.is_some() && into_s > TICK_S {
                // Not every sway of the body moves the foot.
                let rate = TICK_S / CALM_S;
                self.swing_s = was_s + rate * (self.swing_s - was_s);
                self.wish = was + (self.wish - was) * rate;
            }
            self.to = match sight {
                Some(sight) if self.picks => {
                    let meant = (into_s > TICK_S).then_some(self.to);
                    let reaches = |to| (within(to) - to).length() < 1.0e-9;
                    route::pick(sight, self.wish, self.stand_m, meant, reaches)
                }
                _ => self.wish,
            };
        } else if self.reacts && self.rough.is_some() && !self.picks && swung > self.swing_s {
            // The ground is lower than expected: the foot goes on with the body.
            self.to = within(usual + off(0.05).1);
        } else if !self.reacts {
            self.to = usual;
        }
        let (now, _) = off(left_of(self.swing_s).max(0.02));
        let other = flat(soles[foot]);
        if into_s < self.double_s {
            let push = over + now * PULL;
            push.clamp(
                stand.min(other) - SOLE_HALF_M,
                stand.max(other) + SOLE_HALF_M,
            )
        } else {
            over + (now * PULL).clamp(-SOLE_HALF_M, SOLE_HALF_M)
        }
    }

    /// Plans the next steps over good places, as the step begins and as its
    /// foot leaves the ground.
    fn plan(&mut self, into_s: f64, side: f64, soles: [Vec3; 2], sight: Option<&dyn Sight>) {
        let (true, Some(sight)) = (self.picks, sight) else {
            return;
        };
        let stand = soles[usize::from(side < 0.0)];
        let begins = into_s <= TICK_S;
        if self.goal.x - stand.x < NEAR_M {
            self.route.clear();
        } else if begins || (into_s - self.double_s).abs() < 0.5 * TICK_S {
            if begins && !self.route.is_empty() {
                self.route.remove(0);
            }
            self.route = route::plan(sight, stand, side, &self.route);
        }
    }

    /// Where the first of the planned steps goes, and how far the tipping point
    /// is to be from it as the weight comes over it, to go on along the others.
    fn leads(&self, side: f64, grows: f64) -> Option<(Vec3, Vec3)> {
        let (last, before) = self.route.split_last()?;
        // Back from the last of them, after which it goes on evenly.
        let side = if before.len() % 2 == 0 { side } else { -side };
        let ahead = route::STRIDE_M / (grows - 1.0);
        let mut tip = flat(*last) + Vec3::new(ahead, 0.0, -side * WIDTH_M / (grows + 1.0));
        for step in before.iter().rev() {
            let step = flat(*step);
            tip = step + (tip - step) / grows;
        }
        let first = flat(self.route[0]);
        Some((first, tip - first))
    }

    /// Torques for the next tick. `touches` says which feet feel the ground;
    /// `sight` is for ground not known, if the robot sees it.
    pub fn control(
        &mut self,
        body: &Body,
        state: &State,
        touches: [bool; 2],
        sight: Option<&dyn Sight>,
    ) -> Vec<f64> {
        let soles = soles(body, state);
        let mut planted = [true; 2];
        if let Some(rough) = &mut self.rough {
            let bears = match self.phase {
                Phase::Steps { foot, .. } => Some(1 - foot),
                Phase::Stands => None,
            };
            rough.follow(state, soles, bears);
            if let Some(sight) = sight {
                if let (false, Phase::Steps { foot, .. }) = (self.route.is_empty(), self.phase) {
                    let mut places = vec![soles[foot], soles[1 - foot]];
                    places.extend(&self.route);
                    rough.tread(state, &places);
                } else {
                    rough.look(state, sight);
                }
            }
        }
        let mut frames = Vec::new();
        let push_at = match self.phase {
            Phase::Stands => {
                let middle = flat(soles[0] + soles[1]) * 0.5;
                let tip = flat(state.com + state.com_velocity / omega());
                middle + (tip - middle) * PULL
            }
            Phase::Steps { foot, into_s } => {
                let push_at = self.decide(foot, into_s, state, soles, sight);
                self.lies = sight.and_then(|sight| sight.lies(self.to.x, self.to.z, SOLE_REACH_M));
                if into_s >= self.double_s {
                    planted[foot] = false;
                    if into_s - TICK_S < self.double_s {
                        // Both feet have settled by now.
                        if let (Some(rough), None) = (&mut self.rough, sight) {
                            let front = &state.motions[self.feet[1 - foot]].world_transform;
                            let toe = front.rotation * upright().inverse() * Vec3::X;
                            rough.learn(soles[1 - foot], soles[foot], toe.y / toe.x);
                        }
                    }
                    frames.push(self.swing(body, state, foot, into_s - self.double_s, sight));
                } else {
                    self.way = Way {
                        at: soles[foot],
                        ..Way::default()
                    };
                }
                push_at
            }
        };
        if let Some(rough) = &mut self.rough {
            rough.press(planted);
        }
        self.feel(state, planted, touches);
        let torque = self.solve(body, state, planted, frames, push_at);
        self.advance(soles, touches);
        torque
    }

    /// Leads the foot in the air one tick on.
    fn swing(
        &mut self,
        body: &Body,
        state: &State,
        foot: usize,
        swung_s: f64,
        sight: Option<&dyn Sight>,
    ) -> FrameTask {
        let left_s = self.swing_s - swung_s;
        let gait = self.gait;
        let (low_m, top_m, slope, rises_s) = if let Some(rough) = self.rough {
            // From the foot that stands; the other may have hung over a dip.
            let stand = soles(body, state)[1 - foot];
            let low_m = self
                .lies
                .map_or(stand.y + rough.slope * (self.to.x - stand.x), |lies| {
                    lies.height_m
                });
            let mut over = low_m.max(stand.y) + gait.lift_m;
            if let (true, Some(sight)) = (self.picks, sight) {
                for k in 1..=8 {
                    let on = self.way.at.lerp(self.to, f64::from(k) / 8.0);
                    over = over.max(sight.place(on.x, on.z).highest_m + CLEARS_M);
                }
            }
            let (left_up_s, least_s, down_s) = if self.picks {
                (PICKS_TOPS * self.swing_s - swung_s, 0.06, PICKS_DOWN_S)
            } else {
                // A swing cut short does not lift the foot faster, but less.
                (TOPS * gait.swing_s - swung_s, 0.08, DOWN_S)
            };
            let rises = left_up_s > 0.0 && left_s > down_s;
            let rises_s = rises.then_some(left_up_s.max(least_s));
            (low_m, over, rough.slope, rises_s)
        } else {
            let top_s = 0.4 * self.swing_s - swung_s;
            let rises_s = (top_s > 0.02).then_some(top_s);
            (self.goal.y, self.goal.y + gait.lift_m, 0.0, rises_s)
        };
        let sight = sight.filter(|_| self.picks);
        // First straight up, for its toes not to catch on what is just ahead.
        let waits = swung_s < WAITS_S
            && left_s > 2.0 * LAST_S
            && sight.is_some_and(|sight| {
                let at = soles(body, state)[foot];
                [0.03, 0.06, 0.09]
                    .into_iter()
                    .any(|ahead| sight.place(at.x + ahead, at.z).highest_m > at.y + LOW_EDGE_M)
            });
        let way = &mut self.way;
        if left_s > 0.0 {
            way.aside(if waits { way.at } else { self.to }, left_s);
            let (height, by_s) = rises_s.map_or((low_m, left_s), |rises_s| (top_m, rises_s));
            let height = match sight {
                // It stays above an edge until it is past it.
                Some(sight) if rises_s.is_none() && flat(self.to - way.at).length() > ARRIVED_M => {
                    let under_m = sight.place(way.at.x, way.at.z).highest_m;
                    if under_m > low_m + 0.02 {
                        height.max(under_m + 0.03)
                    } else {
                        height
                    }
                }
                _ => height,
            };
            glide(
                &mut way.at.y,
                &mut way.velocity.y,
                &mut way.acceleration.y,
                height,
                by_s,
            );
        } else {
            if self.rough.is_some() {
                way.aside(self.to, 0.1);
            } else {
                way.velocity = Vec3::ZERO;
                way.acceleration = Vec3::ZERO;
            }
            way.velocity.y = -gait.sinks_m_s;
            way.acceleration.y = 0.0;
            way.at.y -= gait.sinks_m_s * TICK_S;
        }
        let turn = if let Some(lies) = self.lies {
            if swung_s <= TICK_S {
                let link = &state.motions[self.feet[foot]].world_transform;
                self.up = link.rotation * upright().inverse() * Vec3::Y;
            }
            let up = Vec3::new(-lies.rises[0], 1.0, -lies.rises[1]).normalize();
            self.up += (up - self.up) * (TICK_S / TURNS_S);
            Quat::from_rotation_arc(Vec3::Y, self.up.normalize())
        } else {
            Quat::from_rotation_z(slope.atan())
        };
        let reference = FrameReference {
            position_m: way.at,
            velocity_m_s: way.velocity,
            acceleration_m_s2: way.acceleration,
            rotation: turn * upright(),
            angular_velocity_rad_s: Vec3::ZERO,
        };
        FrameTask::track(
            body.link(FEET[foot]),
            SOLE_MIDDLE,
            &state.motions[self.feet[foot]],
            &reference,
            900.0,
            60.0,
            gait.foot_weight,
        )
    }

    /// The clock, and which foot is next.
    fn advance(&mut self, soles: [Vec3; 2], touches: [bool; 2]) {
        let Phase::Steps { foot, into_s } = self.phase else {
            return;
        };
        let swung = into_s + TICK_S - self.double_s;
        let down = touches[foot] && swung > 0.6 * self.swing_s;
        if !down {
            self.phase = Phase::Steps {
                foot,
                into_s: into_s + TICK_S,
            };
            return;
        }
        let off_m = flat(soles[foot] - self.usual).length();
        self.landings.push(Landing {
            foot,
            at: soles[foot],
            meant: self.usual,
            off_m,
            swing_s: swung,
        });
        let middle = (soles[0] + soles[1]) * 0.5;
        let there = flat(middle - self.goal).length() < 0.05 && off_m < 0.04;
        self.calm = if there { self.calm + 1 } else { 0 };
        self.from = flat(soles[1 - foot]);
        self.hold_s = (self.swing_s - swung).max(0.0);
        if let Some(footing) = &self.footing {
            self.gait.swing_s = footing.between(SLICK_SWING_S, ROUGH.swing_s);
        }
        self.swing_s = self.gait.swing_s;
        self.double_s = self.gait.double_s + self.hold_s;
        self.phase = if self.calm >= 2 {
            Phase::Stands
        } else {
            Phase::Steps {
                foot: 1 - foot,
                into_s: 0.0,
            }
        };
    }

    /// Whether a foot about to leave has its leg nearly straight.
    fn tiptoes(&self, body: &Body, state: &State, foot: usize) -> bool {
        let leaves = matches!(self.phase, Phase::Steps { foot: next, .. } if next == foot);
        leaves && state.q[6 + body.joint(KNEES[foot])] < TOES_RAD
    }

    /// Whole-body control: the ground's push at `push_at`, and the rest.
    fn solve(
        &self,
        body: &Body,
        state: &State,
        planted: [bool; 2],
        mut frames: Vec<FrameTask>,
        push_at: Vec3,
    ) -> Vec<f64> {
        let mut push = (flat(state.com) - push_at) * omega().powi(2);
        let standing = || (0..2).filter(|foot| planted[*foot]);
        let (height, rises) = if let Some(rough) = self.rough {
            let soles = soles(body, state);
            let height = standing().fold(rough.level_m + self.gait.height_m, |height, foot| {
                Rough::reachable(height, state.com, soles[foot])
            });
            (height, rough.slope * state.com_velocity.x)
        } else {
            (self.goal.y + self.gait.height_m, 0.0)
        };
        push.y = 100.0 * (height - state.com.y) + 20.0 * (rises - state.com_velocity.y);
        let com = ComTask {
            desired_position_m: state.com,
            desired_velocity_m_s: state.com_velocity,
            desired_acceleration_m_s2: push,
            position_gain_s_inv2: 0.0,
            velocity_gain_s_inv: 0.0,
        };
        let grip = self
            .footing
            .as_ref()
            .map_or(FRICTION, |footing| footing.grip);
        let mut contacts = Vec::new();
        for foot in standing() {
            let link = body.link(FEET[foot]);
            let bears = |pad: &usize| {
                self.rough.is_none_or(|rough| {
                    let heel = SOLE[*pad].x < 0.0;
                    rough.bears(foot, *pad) && !(heel && self.tiptoes(body, state, foot))
                })
            };
            let pads = (0..4).filter(bears);
            contacts.extend(pads.map(|pad| ContactPoint::new(link, SOLE[pad], grip)));
        }
        for link in [0, self.torso] {
            let motion = &state.motions[link];
            frames.push(hold_rotation(
                body,
                link,
                motion,
                upright(),
                Vec3::ZERO,
                200.0,
                30.0,
            ));
        }
        // Each arm swings with the opposite leg.
        let mut angles = self.posture.clone();
        for (side, name) in ["left", "right"].into_iter().enumerate() {
            let foot = |k: usize| state.motions[self.feet[k]].world_transform.translation.x;
            let dof = body.joint(&format!("{name}_shoulder_pitch_link"));
            angles[dof] -= 1.2 * (foot(1 - side) - foot(side));
        }
        let posture = PostureTask {
            desired_joint_positions: angles,
            desired_joint_velocities: None,
            desired_joint_accelerations: None,
            position_gain_s_inv2: 60.0,
            velocity_gain_s_inv: 15.0,
        };
        self.controller
            .solve_problem(
                &body.model,
                &state.q,
                &state.qd,
                &WholeBodyProblem {
                    contacts: &contacts,
                    com: Some(&com),
                    posture: Some(&posture),
                    frames: &frames,
                    contact_velocity_gain_s_inv: self.gait.steadies,
                    joint_acceleration_bounds_rad_s2: Some(&body.acceleration_bounds(state)),
                    ..WholeBodyProblem::default()
                },
            )
            .expect("whole-body solve")
            .joint_torque_nm
    }
}
