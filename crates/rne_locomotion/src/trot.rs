//! Feedback trot controller.

use crate::quadruped::{BaseState, Quadruped};
use crate::sim::JointCommand;
use rne_math::{Quat, Vec3};
use std::f64::consts::PI;

/// Gravitational acceleration carried by the stance legs, in m/s².
const GRAVITY_M_S2: f64 = 9.81;

/// Phase offset of each leg (front-left, front-right, rear-left, rear-right)
/// as a fraction of the gait period: the diagonal pairs alternate.
const LEG_PHASE: [f64; 4] = [0.0, 0.5, 0.5, 0.0];

/// Tuning of [`TrotController`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrotParams {
    /// Full stride period of each leg, in seconds; each leg swings for the
    /// first half and stands for the second.
    pub period_s: f64,
    /// Peak foot lift during swing, in meters.
    pub swing_height_m: f64,
    /// Raibert gain: touchdown shift per unit of velocity error, in seconds.
    pub raibert_gain_s: f64,
    /// Share of the velocity and yaw-rate error added to the stance-foot
    /// sweep, so the stance legs push the body toward the command.
    pub stance_feedback_gain: f64,
    /// Multiplier on the measured roll and pitch when the foot plan is rotated
    /// from the level frame into the body (1 levels the body geometrically).
    pub attitude_gain: f64,
    /// Heading correction rate per radian of heading error, in 1/s.
    pub heading_gain_per_s: f64,
    /// Largest horizontal touchdown offset from the stand foot, in meters.
    pub max_step_m: f64,
    /// How much further out to its side each foot stands on a slope than in the stand pose, in
    /// meters: that makes it harder to tip over sideways.
    pub brace_wider_m: f64,
    /// How much lower the body is on a slope than in the stand pose, in meters.
    pub brace_lower_m: f64,
    /// How long after [`TrotController::reset_on_feet`] it does so, in seconds: having got up from a
    /// fall it may stand where it would not have gone.
    pub brace_s: f64,
}

impl TrotParams {
    /// Where the feet stand in the level frame when nothing moves them, relative to the body, on
    /// ground that rises by so much per meter once the gait has taken it on.
    pub fn stand_feet_m(&self, quadruped: &Quadruped, rise: f64) -> [Vec3; 4] {
        self.braced_feet_m(quadruped, bracing(rise))
    }

    fn braced_feet_m(&self, quadruped: &Quadruped, braced: f64) -> [Vec3; 4] {
        quadruped.legs().map(|leg| {
            let foot = leg.stand_foot_m;
            let out_m = foot.y.signum() * self.brace_wider_m;
            foot + Vec3::new(0.0, out_m, self.brace_lower_m) * braced
        })
    }
}

/// What share of the bracing ground takes that rises by so much per meter.
fn bracing(rise: f64) -> f64 {
    ((rise - BRACES_SLOPE[0]) / (BRACES_SLOPE[1] - BRACES_SLOPE[0])).clamp(0.0, 1.0)
}

impl Default for TrotParams {
    fn default() -> Self {
        Self {
            period_s: 0.36,
            swing_height_m: 0.07,
            raibert_gain_s: 0.03,
            // Tuned on the Go2's declared 16.087 kg: 0.3 to 0.7 all trot, turn and
            // recover from a push; the 1.0 tuned on the old 27 kg model topples
            // the light robot in a 0.6 rad/s turn.
            stance_feedback_gain: 0.5,
            attitude_gain: 0.5,
            heading_gain_per_s: 2.0,
            max_step_m: 0.14,
            brace_wider_m: 0.0,
            brace_lower_m: 0.0,
            brace_s: 0.0,
        }
    }
}

/// Commanded body velocity in the level frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VelocityCommand {
    /// Speed along the heading, in meters per second.
    pub forward_m_s: f64,
    /// Speed to the left of the heading, in meters per second.
    pub lateral_m_s: f64,
    /// Turn rate about the vertical, in radians per second (positive left).
    pub yaw_rate_rad_s: f64,
}

/// How fast the ground's slope is taken on, in seconds.
const SLOPE_TAU_S: f64 = 0.4;
/// From the first of these slopes on it braces itself, fully on the second, as rise per meter.
const BRACES_SLOPE: [f64; 2] = [0.08, 0.2];
/// How long it takes to brace itself, and to stand as on level ground again, in seconds.
const BRACES_S: f64 = 0.3;
const EASES_S: f64 = 1.5;
/// It also braces itself beside a step: if the ground seen so far from its middle, in meters, is as much
/// higher or lower as on such a slope.
const BESIDE_M: f64 = 0.35;
/// Steepest slope leaned with, as rise per meter.
const MAX_SLOPE: f64 = 0.5;
/// How fast a stance foot goes to the height of its ground, and reaches for ground that is not
/// there yet, in m/s. Reaching faster, it bounces.
const SETTLE_M_S: f64 = 0.45;
const REACH_M_S: f64 = 0.3;
/// How far a foot reaches below or above its plan for ground, in meters.
const REACH_M: f64 = 0.1;
/// Share of the swing after which a contact is a landing, not the lift-off.
const LANDING_PROGRESS: f64 = 0.5;

/// Highest and lowest ground a foot is sent to, above the plane of the slope, in meters.
const MOST_UNEVEN_M: f64 = 0.14;
/// Swing feet pass this far above the highest ground seen on their way.
const CLEARANCE_M: f64 = 0.09;
/// How many steps of [`FOOTHOLD_STEP_M`] a foot may land ahead of where the gait wants it or behind,
/// for better ground. To the side it is not moved: that upsets the balance more than an edge does.
const FOOTHOLD_REACH: i32 = 5;
const FOOTHOLD_STEP_M: f64 = 0.02;
/// A foot needs ground this level (m) this far (m) around it.
const FOOTHOLD_LEVEL_M: f64 = 0.02;
const FOOTHOLD_RADIUS_M: f64 = 0.055;
/// Steepest ground a foot is sent to, as rise per meter: a map smears a riser to such a slope.
const FOOTHOLD_STEEPEST: f64 = 0.6;
/// How fast a foothold moves on the map, in m/s: the map changes a little all the time, and the foot
/// must not jerk after it.
const FOOTHOLD_M_S: f64 = 0.6;
/// What a different foothold than the last one costs, as a share of the way between them.
const FOOTHOLD_CHANGE: f64 = 0.2;
/// Share of the swing after which the foothold stays.
const FOOTHOLD_FIXED: f64 = 0.85;
/// Share of the swing after which the foot is above its foothold and only comes down: it lags a
/// little, and would come down on the edge before it.
const FOOTHOLD_ABOVE: f64 = 0.9;
/// How fast the heights seen are fitted to those the feet stand at, in seconds.
const ANCHOR_TAU_S: f64 = 0.1;

/// The ground as a sensor or a map has it: the height at a place (x and y in metres), both in the
/// level frame, or `None` where it is not known. See [`TrotController::update_on_seen_ground`].
pub type SeenGround<'a> = &'a dyn Fn(f64, f64) -> Option<f64>;

/// What the legs feel of the ground: see [`TrotController::update_on_ground`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundFeedback<'a> {
    /// Measured actuated joint angles in the model's order, in radians.
    pub joint_positions_rad: &'a [f64],
    /// Whether each foot presses on the ground.
    pub loaded: [bool; 4],
}

/// The ground under the robot as its feet have found it, in the level frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Ground {
    /// Where each foot last pressed on the ground, moving with it.
    touched: Option<[Vec3; 4]>,
    /// Rise per meter forward and to the left.
    slope: [f64; 2],
    /// Height of the ground under each foot above the plane of that slope.
    uneven_m: [f64; 4],
    /// Feet that met the ground before the end of their swing.
    landed: [bool; 4],
    /// Height of a standing foot's middle above the ground seen below it.
    anchor_m: Option<f64>,
    /// Takes the slope from the feet's first places at once.
    at_once: bool,
}

impl Ground {
    /// Fits the heights seen to the places of the standing feet.
    fn see(&mut self, seen: SeenGround, loaded: [bool; 4], dt_s: f64) {
        let Some(touched) = &self.touched else {
            return;
        };
        let (mut sum, mut count) = (0.0, 0.0);
        for (at, _) in touched.iter().zip(loaded).filter(|(_, loaded)| *loaded) {
            // The ground at an edge is not known well enough.
            if let Some(height) = seen(at.x, at.y).filter(|_| level_around(seen, at.x, at.y)) {
                sum += at.z - height;
                count += 1.0;
            }
        }
        if count > 0.0 {
            let found = sum / count;
            let anchor = self.anchor_m.get_or_insert(found);
            *anchor += (found - *anchor) * (dt_s / ANCHOR_TAU_S).min(1.0);
        }
    }

    /// Height of the ground seen at a place above the plane of the slope, for a foot's middle.
    fn uneven_at(&self, seen: SeenGround, x: f64, y: f64) -> Option<f64> {
        let middle = self.touched?.iter().fold(Vec3::ZERO, |sum, at| sum + *at) * 0.25;
        let height = seen(x, y)? + self.anchor_m?;
        let rise = self.slope[0] * (x - middle.x) + self.slope[1] * (y - middle.y);
        Some(height - middle.z - rise)
    }

    /// Takes in the feet's places and contacts, measured in the level frame.
    fn feel(&mut self, feet: [Vec3; 4], loaded: [bool; 4], state: &BaseState, dt_s: f64) {
        let velocity = state.level_linear_velocity_m_s();
        let turn = Vec3::new(0.0, 0.0, state.angular_velocity_rad_s.z);
        let touched = self.touched.get_or_insert(feet);
        for leg in 0..4 {
            let at = touched[leg];
            touched[leg] = if loaded[leg] {
                feet[leg]
            } else {
                at - (velocity + turn.cross(at)) * dt_s
            };
        }
        // Least squares for the plane through the four places.
        let middle = touched.iter().fold(Vec3::ZERO, |sum, at| sum + *at) * 0.25;
        let (mut xx, mut xy, mut yy, mut xz, mut yz) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for at in touched.iter() {
            let d = *at - middle;
            xx += d.x * d.x;
            xy += d.x * d.y;
            yy += d.y * d.y;
            xz += d.x * d.z;
            yz += d.y * d.z;
        }
        let determinant = xx * yy - xy * xy;
        let share = if std::mem::take(&mut self.at_once) {
            1.0
        } else {
            dt_s / SLOPE_TAU_S
        };
        if determinant > 1.0e-6 {
            let found = [
                (yy * xz - xy * yz) / determinant,
                (xx * yz - xy * xz) / determinant,
            ];
            for (slope, found) in self.slope.iter_mut().zip(found) {
                *slope += (found.clamp(-MAX_SLOPE, MAX_SLOPE) - *slope) * share;
            }
        }
        for (uneven, at) in self.uneven_m.iter_mut().zip(touched) {
            let d = *at - middle;
            *uneven = (d.z - self.slope[0] * d.x - self.slope[1] * d.y).clamp(-REACH_M, REACH_M);
        }
    }

    /// Rotation from upright to standing square on the slope.
    fn lean(&self) -> Quat {
        Quat::from_scaled_axis(Vec3::new(self.slope[1].atan(), -self.slope[0].atan(), 0.0))
    }
}

/// Whether the ground seen around a place would hold a foot: no edge near it. What is not known
/// is taken to be level.
fn level_around(seen: SeenGround, x: f64, y: f64) -> bool {
    let Some(here) = seen(x, y) else {
        return true;
    };
    let r = FOOTHOLD_RADIUS_M;
    let d = r * std::f64::consts::FRAC_1_SQRT_2;
    let rises = [(r, 0.0), (0.0, r), (d, d), (d, -d)].map(|(dx, dy)| {
        let ahead = seen(x + dx, y + dy).map(|height| height - here);
        let behind = seen(x - dx, y - dy).map(|height| here - height);
        let (ahead, behind) = (ahead.unwrap_or(0.0), behind.unwrap_or(0.0));
        // On a slope the two are the same, at an edge they differ.
        (ahead - behind).abs() < FOOTHOLD_LEVEL_M
            && (ahead + behind).abs() < 2.0 * r * FOOTHOLD_STEEPEST
    });
    rises.into_iter().all(|holds| holds)
}

/// How much the ground seen around the body rises or falls from its middle, per meter.
fn rise_around(seen: SeenGround) -> f64 {
    let Some(here) = seen(0.0, 0.0) else {
        return 0.0;
    };
    let d = BESIDE_M * std::f64::consts::FRAC_1_SQRT_2;
    let r = BESIDE_M;
    [
        (r, 0.0),
        (d, d),
        (0.0, r),
        (-d, d),
        (-r, 0.0),
        (-d, -d),
        (0.0, -r),
        (d, -d),
    ]
    .into_iter()
    .filter_map(|(x, y)| seen(x, y))
    .map(|height| (height - here).abs() / r)
    .fold(0.0, f64::max)
}

/// Where a swing goes over ground that is seen.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Foothold {
    /// How far ahead of where the gait wants to land.
    offset_m: f64,
    /// Height of the ground there, and the highest on the way, above the slope's plane.
    height_m: f64,
    highest_m: f64,
    /// How far ahead of the body it will be on the next update, if the foot landed then.
    ahead_m: f64,
}

/// A trot that uses the measured base state.
///
/// Feet are planned in the *level frame* — the base frame with roll and
/// pitch removed — and rotated into the base frame through the measured
/// tilt before leg inverse kinematics, so a tilted body pushes its low side up
/// and stays level on uneven ground. A stance foot moves backward at the
/// commanded body velocity (including the turn), and a swing foot lands at
/// the Raibert point: the symmetric touchdown plus a shift proportional to
/// the error between the measured and commanded velocity, which also
/// recovers from pushes. The commanded heading is integrated from the yaw
/// rate and tracked with a proportional correction.
///
/// [`Self::update`] knows nothing of the ground and suits gentle terrain.
/// [`Self::update_on_ground`] also takes what the legs feel, for slopes, steps
/// and stairs, and [`Self::update_on_seen_ground`] what is seen of the ground ahead.
#[derive(Clone, Debug, PartialEq)]
pub struct TrotController {
    params: TrotParams,
    time_s: f64,
    heading_target_rad: Option<f64>,
    /// Level-frame foot at the start of the current swing or stance.
    phase_start: [Vec3; 4],
    /// Level-frame foot planned on the previous update.
    last_foot: [Vec3; 4],
    was_swing: [Option<bool>; 4],
    /// Joint targets of the previous update, for the velocity targets.
    last_positions_rad: Option<Vec<f64>>,
    ground: Ground,
    footholds: [Option<Foothold>; 4],
    /// How far it braces itself against the slope, from 0 to 1.
    braced: f64,
    /// For how much longer it does so, in seconds.
    braces_for_s: f64,
    /// See [`rise_around`].
    rise_seen: f64,
}

impl TrotController {
    /// Creates a controller at the start of its gait cycle.
    pub fn new(params: TrotParams) -> Self {
        Self {
            params,
            time_s: 0.0,
            heading_target_rad: None,
            phase_start: [Vec3::ZERO; 4],
            last_foot: [Vec3::ZERO; 4],
            was_swing: [None; 4],
            last_positions_rad: None,
            ground: Ground::default(),
            footholds: [None; 4],
            braced: 0.0,
            braces_for_s: 0.0,
            rise_seen: 0.0,
        }
    }

    /// Restarts the gait cycle and forgets the heading target.
    pub fn reset(&mut self) {
        *self = Self::new(self.params);
    }

    /// [`Self::reset`] for a robot that stands on its four feet, perhaps on a
    /// slope: the next [`Self::stand_on_ground`] or [`Self::update_on_ground`]
    /// takes the slope from where they are, instead of starting from level
    /// ground.
    pub fn reset_on_feet(&mut self) {
        self.reset();
        self.ground.at_once = true;
        self.braces_for_s = self.params.brace_s;
    }

    /// [`Self::reset`] for a robot that stands and is about to step: it keeps what its feet have felt of
    /// the ground, so that on a slope the body does not swing as if it were level.
    pub fn step_off(&mut self) {
        *self = Self {
            ground: self.ground,
            braced: self.braced,
            braces_for_s: self.braces_for_s,
            rise_seen: self.rise_seen,
            ..Self::new(self.params)
        };
    }

    /// Controller tuning.
    pub fn params(&self) -> &TrotParams {
        &self.params
    }

    /// Gait clock in `[0, 1)`: the phase of the front-left leg.
    pub fn phase(&self) -> f64 {
        (self.time_s / self.params.period_s).rem_euclid(1.0)
    }

    /// Command that holds every foot at its stand position in the level
    /// frame, leveling the body without stepping.
    pub fn stand_targets(&self, quadruped: &Quadruped, state: &BaseState) -> JointCommand {
        let feet = self.stand_feet_m(quadruped);
        self.to_joint_command(quadruped, state, &feet, [true; 4], None)
    }

    /// [`Self::stand_targets`] on ground that the feet have felt: the body
    /// leans with the slope and each foot stands at the height of its ground.
    pub fn stand_on_ground(
        &mut self,
        quadruped: &Quadruped,
        state: &BaseState,
        feedback: &GroundFeedback,
        dt_s: f64,
    ) -> JointCommand {
        self.feel(quadruped, state, feedback, dt_s);
        let mut feet = self.stand_feet_m(quadruped);
        for (foot, uneven) in feet.iter_mut().zip(self.ground.uneven_m) {
            foot.z += uneven;
        }
        self.to_joint_command(quadruped, state, &feet, [true; 4], Some(self.ground))
    }

    /// Where the feet stand now when nothing moves them, relative to the body.
    fn stand_feet_m(&self, quadruped: &Quadruped) -> [Vec3; 4] {
        self.params.braced_feet_m(quadruped, self.braced)
    }

    fn feel(
        &mut self,
        quadruped: &Quadruped,
        state: &BaseState,
        feedback: &GroundFeedback,
        dt_s: f64,
    ) {
        let tilt = state.tilt();
        let legs = quadruped.legs();
        let feet = std::array::from_fn(|leg| {
            let angles = legs[leg]
                .joints
                .map(|joint| feedback.joint_positions_rad[joint]);
            tilt * quadruped.leg_forward_kinematics(leg, angles)
        });
        let at_once = self.ground.at_once;
        self.ground.feel(feet, feedback.loaded, state, dt_s);
        let [ahead, left] = self.ground.slope;
        self.braces_for_s = (self.braces_for_s - dt_s).max(0.0);
        let wanted = if self.braces_for_s > 0.0 {
            bracing(ahead.hypot(left).max(self.rise_seen))
        } else {
            0.0
        };
        self.braced += if at_once {
            wanted - self.braced
        } else {
            (wanted - self.braced).clamp(-dt_s / EASES_S, dt_s / BRACES_S)
        };
    }

    /// Advances the gait by `dt_s` and returns the actuator command that
    /// tracks `command` at the measured `state`.
    pub fn update(
        &mut self,
        quadruped: &Quadruped,
        state: &BaseState,
        command: &VelocityCommand,
        dt_s: f64,
    ) -> JointCommand {
        self.advance(quadruped, state, command, dt_s, None, None)
    }

    /// [`Self::update`] with the legs' own feeling for the ground, for slopes,
    /// steps and stairs.
    ///
    /// The slope is the plane through the places where the four feet last
    /// pressed; the body leans with it and stays above the feet. A swing foot
    /// that meets the ground early stands there, a stance foot without ground
    /// reaches down for it, and each foot stands at the height it found, so
    /// that a riser under one foot does not tip the body.
    ///
    /// # Panics
    ///
    /// If `feedback` has fewer joint angles than the quadruped has actuators.
    pub fn update_on_ground(
        &mut self,
        quadruped: &Quadruped,
        state: &BaseState,
        feedback: &GroundFeedback,
        command: &VelocityCommand,
        dt_s: f64,
    ) -> JointCommand {
        self.feel(quadruped, state, feedback, dt_s);
        self.advance(quadruped, state, command, dt_s, Some(feedback.loaded), None)
    }

    /// [`Self::update_on_ground`] with the ground that is `seen`, for steps higher than the feet
    /// lift by themselves.
    ///
    /// A swing foot lands beside an edge instead of on it, a few centimeters from where the gait
    /// wants it, and lifts over the highest ground on its way. The heights are fitted to the places where
    /// the feet stand, so only their differences matter. Where nothing is seen the foot
    /// moves as in [`Self::update_on_ground`].
    ///
    /// # Panics
    ///
    /// If `feedback` has fewer joint angles than the quadruped has actuators.
    pub fn update_on_seen_ground(
        &mut self,
        quadruped: &Quadruped,
        state: &BaseState,
        feedback: &GroundFeedback,
        seen: SeenGround,
        command: &VelocityCommand,
        dt_s: f64,
    ) -> JointCommand {
        self.feel(quadruped, state, feedback, dt_s);
        self.ground.see(seen, feedback.loaded, dt_s);
        self.rise_seen = rise_around(seen);
        let loaded = Some(feedback.loaded);
        self.advance(quadruped, state, command, dt_s, loaded, Some(seen))
    }

    /// Chooses where a foot at `foot` that wants to land at `touchdown` lands, both in the plan.
    fn choose_foothold(
        &self,
        leg: usize,
        seen: SeenGround,
        state: &BaseState,
        [foot, touchdown]: [Vec3; 2],
        progress: f64,
        dt_s: f64,
    ) -> Option<Foothold> {
        let until_s = (1.0 - progress) * 0.5 * self.params.period_s;
        let last = self.footholds[leg];
        let [slope_x, slope_y] = self.ground.slope;
        let shift = Vec3::new(slope_x, slope_y, 0.0) * touchdown.z;
        let place = |plan: Vec3| state.tilt() * (plan + shift);
        // The ground comes towards the body until the foot lands.
        let landing = place(touchdown) + state.level_linear_velocity_m_s() * until_s;
        // A foothold beside an edge stays where it is on the ground, whatever the body's speed does.
        let was = last.map_or(0.0, |last| {
            if last.offset_m == 0.0 {
                0.0
            } else {
                last.ahead_m - landing.x
            }
        });
        let offset_m = if last.is_some() && progress > FOOTHOLD_FIXED {
            was
        } else {
            let mut best = (f64::INFINITY, 0.0);
            let mut look = |offset: f64| {
                let price = offset.abs() + FOOTHOLD_CHANGE * (offset - was).abs();
                if price < best.0 && level_around(seen, landing.x + offset, landing.y) {
                    best = (price, offset);
                }
            };
            // Mostly the first will do, and the others need no look.
            look(0.0);
            look(was);
            for steps in -FOOTHOLD_REACH..=FOOTHOLD_REACH {
                look(f64::from(steps) * FOOTHOLD_STEP_M);
            }
            best.1
        };
        let wanted_m = landing.x;
        let landing = landing + Vec3::X * offset_m;
        let height_m = self.ground.uneven_at(seen, landing.x, landing.y)?;
        let from = place(foot);
        let highest_m = (0..=10)
            .filter_map(|k| {
                let at = from + (landing - from) * (f64::from(k) * 0.1);
                self.ground.uneven_at(seen, at.x, at.y)
            })
            .fold(height_m, f64::max);
        let mut found = Foothold {
            offset_m,
            height_m,
            highest_m,
            ahead_m: 0.0,
        };
        if let Some(last) = last {
            let most = FOOTHOLD_M_S * dt_s;
            let toward = |from: f64, to: f64| from + (to - from).clamp(-most, most);
            found.offset_m = toward(was, offset_m);
            found.height_m = toward(last.height_m, height_m);
            // What the foot has passed still counts, so that it does not sink.
            found.highest_m = last.highest_m.max(highest_m);
        }
        let passed_m = state.level_linear_velocity_m_s().x * dt_s;
        found.ahead_m = wanted_m + found.offset_m - passed_m;
        Some(found)
    }

    /// The gait with `loaded` feet over [`Self::ground`], or without either.
    fn advance(
        &mut self,
        quadruped: &Quadruped,
        state: &BaseState,
        command: &VelocityCommand,
        dt_s: f64,
        loaded: Option<[bool; 4]>,
        seen: Option<SeenGround>,
    ) -> JointCommand {
        let params = self.params;
        let heading = state.heading_rad();
        let target = self.heading_target_rad.get_or_insert(heading);
        let heading_error = wrap_angle(*target - heading);
        *target += command.yaw_rate_rad_s * dt_s;
        let yaw_rate = command.yaw_rate_rad_s + params.heading_gain_per_s * heading_error;
        let body_velocity = Vec3::new(command.forward_m_s, command.lateral_m_s, 0.0);
        let measured = state.level_linear_velocity_m_s();
        let velocity_error = Vec3::new(
            measured.x - command.forward_m_s,
            measured.y - command.lateral_m_s,
            0.0,
        );
        let half_period = 0.5 * params.period_s;

        let mut feet = [Vec3::ZERO; 4];
        let mut stance = [false; 4];
        for (leg, stand) in self.stand_feet_m(quadruped).into_iter().enumerate() {
            let phase = (self.time_s / params.period_s + LEG_PHASE[leg]).rem_euclid(1.0);
            let swing = phase < 0.5;
            let landed = &mut self.ground.landed[leg];
            *landed = swing
                && loaded.is_some_and(|loaded| {
                    *landed || (loaded[leg] && 2.0 * phase > LANDING_PROGRESS)
                });
            let landed = *landed;
            stance[leg] = !swing || landed;
            let progress = if swing {
                2.0 * phase
            } else {
                2.0 * phase - 1.0
            };
            if self.was_swing[leg] != Some(swing) {
                self.phase_start[leg] = if self.was_swing[leg].is_some() {
                    self.last_foot[leg]
                } else {
                    self.last_foot[leg] = stand;
                    stand
                };
                self.was_swing[leg] = Some(swing);
                self.footholds[leg] = None;
            }
            // Velocity of the ground under this foot relative to the body.
            // The stance feet sweep at the commanded velocity plus a share of
            // its error, so they push the body toward the command.
            let stance_velocity = body_velocity - velocity_error * params.stance_feedback_gain;
            let stance_yaw_rate = yaw_rate
                + (yaw_rate - state.angular_velocity_rad_s.z) * params.stance_feedback_gain;
            let sweep = stance_velocity
                + Vec3::new(-stance_yaw_rate * stand.y, stance_yaw_rate * stand.x, 0.0);
            let foot = if let (true, Some(loaded)) = (stance[leg], loaded) {
                // Goes with the ground, wherever its stance began.
                let mut foot = self.last_foot[leg] - sweep * dt_s;
                let height = if loaded[leg] {
                    self.ground.uneven_m[leg]
                } else {
                    -REACH_M
                };
                let speed = if loaded[leg] { SETTLE_M_S } else { REACH_M_S };
                let settle = speed * dt_s;
                foot.z += (stand.z + height - foot.z).clamp(-settle, settle);
                foot
            } else if swing {
                // Raibert: the neutral point for the measured velocity, plus a
                // correction toward the commanded one.
                let neutral = (sweep + velocity_error) * (0.5 * half_period);
                let mut offset = neutral + velocity_error * params.raibert_gain_s;
                offset.z = 0.0;
                let length = offset.length();
                if length > params.max_step_m {
                    offset *= params.max_step_m / length;
                }
                let touchdown = Vec3::new(stand.x + offset.x, stand.y + offset.y, stand.z);
                let start = self.phase_start[leg];
                let foothold = seen.and_then(|seen| {
                    let ends = [self.last_foot[leg], touchdown];
                    self.choose_foothold(leg, seen, state, ends, progress, dt_s)
                });
                self.footholds[leg] = foothold;
                let lift = (PI * progress).sin();
                let blend = |progress: f64| 0.5 * (1.0 - (PI * progress.min(1.0)).cos());
                if let Some(foothold) = foothold {
                    let mut end = touchdown + Vec3::X * foothold.offset_m;
                    end.z += foothold.height_m.clamp(-MOST_UNEVEN_M, MOST_UNEVEN_M);
                    let highest = foothold.highest_m.min(MOST_UNEVEN_M) + CLEARANCE_M;
                    let top = stand.z + highest.max(params.swing_height_m);
                    let mut foot = start + (end - start) * blend(progress / FOOTHOLD_ABOVE);
                    let side = if progress < 0.5 { start.z } else { end.z };
                    foot.z = side + (top - side) * lift;
                    foot
                } else {
                    let mut foot = start + (touchdown - start) * blend(progress);
                    foot.z = stand.z + params.swing_height_m * lift;
                    foot
                }
            } else {
                let mut foot = self.phase_start[leg] - sweep * (half_period * progress);
                foot.z = stand.z;
                foot
            };
            self.last_foot[leg] = foot;
            feet[leg] = foot;
        }
        self.time_s += dt_s;
        let mut command =
            self.to_joint_command(quadruped, state, &feet, stance, loaded.map(|_| self.ground));
        // Track the plan's joint rates so the PD damping does not resist it.
        command.velocities_rad_s = match &self.last_positions_rad {
            Some(last) if dt_s > 0.0 => command
                .positions_rad
                .iter()
                .zip(last)
                .map(|(now, before)| (now - before) / dt_s)
                .collect(),
            _ => vec![0.0; command.positions_rad.len()],
        };
        self.last_positions_rad = Some(command.positions_rad.clone());
        command
    }

    /// Leg inverse kinematics of the level-frame feet, plus feed-forward
    /// torques that carry the body's weight on the stance legs.
    fn to_joint_command(
        &self,
        quadruped: &Quadruped,
        state: &BaseState,
        feet_level: &[Vec3; 4],
        stance: [bool; 4],
        ground: Option<Ground>,
    ) -> JointCommand {
        let tilt = state.tilt();
        // On a slope the body is level when it leans with it.
        let lean = ground.map_or(tilt, |ground| ground.lean().conjugate() * tilt);
        let correction = Quat::from_scaled_axis(lean.to_scaled_axis() * self.params.attitude_gain);
        let stance_count = stance.iter().filter(|leg| **leg).count().max(1);
        // Ground force on each stance foot, from the level frame into the base.
        let support = tilt.conjugate()
            * Vec3::new(
                0.0,
                0.0,
                quadruped.mass_kg() * GRAVITY_M_S2 / stance_count as f64,
            );
        let mut command = JointCommand {
            positions_rad: quadruped.stand_pose_rad().to_vec(),
            velocities_rad_s: Vec::new(),
            feedforward_nm: vec![0.0; quadruped.actuated_count()],
        };
        let stands = self.stand_feet_m(quadruped);
        for (leg, (geometry, foot)) in quadruped.legs().iter().zip(feet_level).enumerate() {
            let stand = stands[leg];
            // Seen square to a slope, the feet below the body are ahead downhill.
            let shift = ground.map_or(Vec3::ZERO, |ground| {
                Vec3::new(ground.slope[0], ground.slope[1], 0.0) * stand.z
            });
            let angles = quadruped.leg_inverse_kinematics(leg, correction * (*foot + shift));
            let torques = if stance[leg] {
                quadruped.leg_force_torques(leg, angles, support)
            } else {
                [0.0; 3]
            };
            for ((joint, angle), torque) in geometry.joints.iter().zip(angles).zip(torques) {
                command.positions_rad[*joint] = angle;
                command.feedforward_nm[*joint] = torque;
            }
        }
        command
    }
}

/// Wraps an angle into `(-π, π]`.
fn wrap_angle(angle: f64) -> f64 {
    let wrapped = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if wrapped <= -PI {
        wrapped + 2.0 * PI
    } else {
        wrapped
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{QuadrupedTerrainSim, TerrainSimConfig};
    use rne_physics::FractalTerrain;
    use std::sync::Arc;

    #[test]
    fn reset_on_feet_takes_the_slope_at_once() {
        let go2 = Quadruped::go2().expect("go2");
        // Standing square to a slope of 0.3 up ahead.
        let state = BaseState {
            position_m: Vec3::ZERO,
            rotation: Quat::from_rotation_y(-(0.3f64).atan()),
            linear_velocity_m_s: Vec3::ZERO,
            angular_velocity_rad_s: Vec3::ZERO,
        };
        let feedback = GroundFeedback {
            joint_positions_rad: go2.stand_pose_rad(),
            loaded: [true; 4],
        };
        let mut trot = TrotController::new(TrotParams::default());
        trot.stand_on_ground(&go2, &state, &feedback, 0.002);
        assert!(trot.ground.slope[0] < 0.01, "{:?}", trot.ground.slope);
        trot.reset_on_feet();
        trot.stand_on_ground(&go2, &state, &feedback, 0.002);
        let [ahead, left] = trot.ground.slope;
        assert!(
            (ahead - 0.3).abs() < 0.01 && left.abs() < 0.01,
            "{ahead} {left}"
        );
        trot.stand_on_ground(&go2, &state, &feedback, 0.002);
        assert!((trot.ground.slope[0] - 0.3).abs() < 0.01);
    }

    fn rough_terrain(seed: u64) -> rne_physics::ColliderShape {
        FractalTerrain {
            size_x_m: 12.0,
            size_z_m: 12.0,
            columns: 241,
            rows: 241,
            frequency_per_m: 0.5,
            amplitude_m: 0.04,
            ..FractalTerrain::default()
        }
        .height_field(seed)
        .expect("terrain")
    }

    fn run(
        command: VelocityCommand,
        seconds: f64,
        push: Option<(f64, Vec3)>,
    ) -> (QuadrupedTerrainSim, f64) {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let mut sim =
            QuadrupedTerrainSim::new(go2.clone(), rough_terrain(7), TerrainSimConfig::default())
                .expect("sim");
        let mut controller = TrotController::new(TrotParams::default());
        let dt = sim.config().step_time_s;
        let mut max_tilt: f64 = 0.0;
        for index in 0..(seconds / dt).round() as usize {
            let t = index as f64 * dt;
            let state = sim.base_state();
            let targets = if t < 0.5 {
                controller.stand_targets(&go2, &state)
            } else {
                controller.update(&go2, &state, &command, dt)
            };
            let force = match push {
                Some((at, force)) if (at..at + 0.1).contains(&t) => force,
                _ => Vec3::ZERO,
            };
            sim.step(&targets, force).expect("step");
            max_tilt = max_tilt.max(sim.base_state().tilt_rad());
        }
        (sim, max_tilt)
    }

    #[test]
    fn wrap_angle_stays_in_range() {
        assert!((wrap_angle(3.0 * PI) - PI).abs() < 1.0e-12);
        assert!((wrap_angle(-0.5) + 0.5).abs() < 1.0e-12);
        assert!((wrap_angle(7.0) - (7.0 - 2.0 * PI)).abs() < 1.0e-12);
    }

    #[test]
    fn trot_tracks_a_forward_command_on_rough_terrain() {
        let command = VelocityCommand {
            forward_m_s: 0.4,
            ..VelocityCommand::default()
        };
        let (sim, max_tilt) = run(command, 4.5, None);
        let state = sim.base_state();
        let distance = state.position_m.x;
        assert!(distance > 1.0, "distance {distance}");
        assert!(
            state.position_m.y.abs() < 0.3,
            "drift {}",
            state.position_m.y
        );
        assert!(state.heading_rad().abs() < 0.15);
        assert!(max_tilt < 0.25, "tilt {max_tilt}");
    }

    #[test]
    fn trot_turns_past_a_quarter_turn() {
        let command = VelocityCommand {
            forward_m_s: 0.2,
            yaw_rate_rad_s: 0.6,
            ..VelocityCommand::default()
        };
        let (sim, max_tilt) = run(command, 4.5, None);
        let heading = sim.base_state().heading_rad();
        // 4 s of turning at 0.6 rad/s is 2.4 rad.
        assert!(heading > 1.8, "heading {heading}");
        assert!(max_tilt < 0.3, "tilt {max_tilt}");
    }

    #[test]
    fn trot_recovers_from_a_lateral_push() {
        let command = VelocityCommand {
            forward_m_s: 0.3,
            ..VelocityCommand::default()
        };
        let (sim, max_tilt) = run(command, 4.0, Some((2.0, Vec3::new(0.0, 120.0, 0.0))));
        let state = sim.base_state();
        assert!(max_tilt < 0.5, "tilt {max_tilt}");
        assert!(state.tilt_rad() < 0.15);
        assert!(state.level_linear_velocity_m_s().y.abs() < 0.2);
    }

    /// 12 m of ground whose height is `height(x)` in the locomotion frame.
    fn ground(height: impl Fn(f64) -> f64) -> rne_physics::ColliderShape {
        let cells = 301;
        let row: Vec<f64> = (0..cells)
            .map(|column| height(f64::from(column) * 0.04 - 6.0))
            .collect();
        rne_physics::ColliderShape::HeightField {
            nrows: cells,
            ncols: cells,
            heights_m: row.repeat(cells as usize).into(),
            scale: Vec3::new(12.0, 1.0, 12.0),
        }
    }

    /// Trots along x at 0.5 m/s for `seconds`; with `feel`, on what the feet feel.
    /// Returns the simulation, the controller and the largest tilt.
    fn climb(
        terrain: rne_physics::ColliderShape,
        seconds: f64,
        feel: bool,
    ) -> (QuadrupedTerrainSim, TrotController, f64) {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        let mut sim = QuadrupedTerrainSim::new(go2.clone(), terrain, TerrainSimConfig::default())
            .expect("sim");
        let mut controller = TrotController::new(TrotParams {
            swing_height_m: 0.1,
            ..TrotParams::default()
        });
        let dt = sim.config().step_time_s;
        let mut loaded = [true; 4];
        let mut max_tilt: f64 = 0.0;
        for index in 0..(seconds / dt).round() as usize {
            let state = sim.base_state();
            let command = VelocityCommand {
                forward_m_s: 0.5 * (index as f64 * dt).min(1.0),
                yaw_rate_rad_s: -state.position_m.y,
                ..VelocityCommand::default()
            };
            let targets = if feel {
                let feedback = GroundFeedback {
                    joint_positions_rad: sim.joint_positions_rad(),
                    loaded,
                };
                controller.update_on_ground(&go2, &state, &feedback, &command, dt)
            } else {
                controller.update(&go2, &state, &command, dt)
            };
            let step = sim.step(&targets, Vec3::ZERO).expect("step");
            loaded = std::array::from_fn(|leg| step.foot_loaded(leg));
            max_tilt = max_tilt.max(sim.base_state().tilt_rad());
        }
        (sim, controller, max_tilt)
    }

    #[test]
    fn trot_on_ground_leans_with_a_slope_the_plain_trot_fails_on() {
        // 20 degrees up from 1 m ahead.
        let steep = 20.0_f64.to_radians();
        let hill = || ground(|x| (x - 1.0).clamp(0.0, 4.0) * steep.tan());
        let (sim, controller, max_tilt) = climb(hill(), 7.0, true);
        let state = sim.base_state();
        assert!(state.position_m.x > 2.8, "{state:?}");
        // It stands square on the slope, nose up.
        assert!((state.tilt_rad() - steep).abs() < 0.08, "{state:?}");
        assert!(max_tilt < steep + 0.12, "tilt {max_tilt}");
        let [forward, left] = controller.ground.slope;
        assert!((forward - steep.tan()).abs() < 0.06, "slope {forward}");
        assert!(left.abs() < 0.05, "slope {left}");

        let (sim, _, _) = climb(hill(), 7.0, false);
        assert!(sim.base_state().position_m.x < 2.5);
    }

    #[test]
    fn trot_on_ground_steps_up_without_tipping() {
        // Two 8 cm steps, 0.8 m apart.
        let steps = || ground(|x| 0.08 * (f64::from(x > 1.0) + f64::from(x > 1.8)));
        let (sim, _, max_tilt) = climb(steps(), 8.0, true);
        let state = sim.base_state();
        assert!(state.position_m.x > 3.3, "{state:?}");
        assert!(state.position_m.z > 0.16 + 0.25, "{state:?}");
        assert!(state.tilt_rad() < 0.1 && max_tilt < 0.6, "tilt {max_tilt}");
    }

    #[test]
    fn a_step_too_high_to_feel_is_climbed_when_seen() {
        let go2 = Arc::new(Quadruped::go2().expect("go2"));
        // A 14 cm step.
        let height = |x: f64| 0.14 * f64::from(x > 1.0);
        let reach = |sees: bool| {
            let config = TerrainSimConfig::default();
            let mut sim =
                QuadrupedTerrainSim::new(go2.clone(), ground(height), config).expect("sim");
            let mut controller = TrotController::new(TrotParams {
                swing_height_m: 0.1,
                ..TrotParams::default()
            });
            let dt = sim.config().step_time_s;
            let mut loaded = [true; 4];
            for _ in 0..(6.0 / dt) as usize {
                let state = sim.base_state();
                let command = VelocityCommand {
                    forward_m_s: 0.5,
                    yaw_rate_rad_s: -state.position_m.y,
                    ..VelocityCommand::default()
                };
                let feedback = GroundFeedback {
                    joint_positions_rad: sim.joint_positions_rad(),
                    loaded,
                };
                let at = state.position_m;
                // Any height will do, as long as the differences are right.
                let seen = |x: f64, _: f64| Some(height(at.x + x) - at.z + 0.3);
                let targets = if sees {
                    controller.update_on_seen_ground(&go2, &state, &feedback, &seen, &command, dt)
                } else {
                    controller.update_on_ground(&go2, &state, &feedback, &command, dt)
                };
                let step = sim.step(&targets, Vec3::ZERO).expect("step");
                loaded = std::array::from_fn(|leg| step.foot_loaded(leg));
            }
            sim.base_state()
        };
        let state = reach(true);
        assert!(
            state.position_m.x > 1.8 && state.tilt_rad() < 0.1,
            "{state:?}"
        );
        assert!(reach(false).position_m.x < 1.4);
    }

    #[test]
    fn a_foothold_keeps_off_edges_and_takes_slopes() {
        let step = |x: f64, _: f64| Some(0.1 * f64::from(x > 0.0));
        assert!(!level_around(&step, 0.02, 0.0) && !level_around(&step, -0.02, 0.0));
        assert!(level_around(&step, 0.06, 0.0) && level_around(&step, -0.06, 0.0));
        // The same step as a map has it, a ramp 8 cm long.
        let smeared = |x: f64, _: f64| Some(0.1 * (x / 0.08 + 0.5).clamp(0.0, 1.0));
        assert!(!level_around(&smeared, 0.0, 0.0));
        assert!(level_around(&|x, y| Some(0.35 * x + 0.1 * y), 0.0, 0.0));
        assert!(level_around(&|_, _| None, 0.0, 0.0));
    }

    #[test]
    fn a_foothold_beside_an_edge_stays_there_when_the_speed_changes() {
        let go2 = Quadruped::go2().expect("go2");
        let mut controller = TrotController::new(TrotParams::default());
        let stand = go2.legs()[0].stand_foot_m;
        controller.ground.touched = Some(go2.legs().map(|leg| leg.stand_foot_m));
        controller.ground.anchor_m = Some(0.0);
        let dt = 0.002;
        // The gait wants to land 4 cm before it.
        let mut edge = stand.x + 0.13;
        let mut past = 0.0;
        for tick in 0..90 {
            let progress = f64::from(tick) / 90.0;
            let speed = if progress < 0.72 { 0.5 } else { 0.9 };
            let state = BaseState {
                position_m: Vec3::ZERO,
                rotation: Quat::IDENTITY,
                linear_velocity_m_s: Vec3::X * speed,
                angular_velocity_rad_s: Vec3::ZERO,
            };
            let seen = |x: f64, _: f64| Some(stand.z + 0.12 * f64::from(x > edge));
            let found = controller
                .choose_foothold(0, &seen, &state, [stand; 2], progress, dt)
                .expect("seen");
            controller.footholds[0] = Some(found);
            edge -= speed * dt;
            // Where the foot comes down, from the edge.
            past = found.ahead_m - edge;
        }
        assert!((0.05..0.09).contains(&past.abs()), "{past}");
    }

    #[test]
    fn braces_itself_on_a_slope_and_steps_off_as_it_stands() {
        let go2 = Quadruped::go2().expect("go2");
        let params = TrotParams {
            brace_wider_m: 0.04,
            brace_lower_m: 0.03,
            brace_s: 1.0,
            ..TrotParams::default()
        };
        let feedback = GroundFeedback {
            joint_positions_rad: go2.stand_pose_rad(),
            loaded: [true; 4],
        };
        // How the front left foot stands after `seconds` on ground that rises so up ahead.
        let stand = |rise: f64, seconds: f64| {
            let state = BaseState {
                position_m: Vec3::ZERO,
                rotation: Quat::from_rotation_y(-rise.atan()),
                linear_velocity_m_s: Vec3::ZERO,
                angular_velocity_rad_s: Vec3::ZERO,
            };
            let mut trot = TrotController::new(params);
            trot.reset_on_feet();
            for _ in 0..(seconds / 0.002) as usize {
                trot.stand_on_ground(&go2, &state, &feedback, 0.002);
            }
            trot
        };
        let level = stand(0.0, 0.1).stand_feet_m(&go2);
        let sloped = stand(0.3, 0.1);
        for (leg, side) in [1.0, -1.0, 1.0, -1.0].into_iter().enumerate() {
            assert_eq!(level[leg], go2.legs()[leg].stand_foot_m);
            let moved = sloped.stand_feet_m(&go2)[leg] - level[leg];
            assert!((moved - Vec3::new(0.0, 0.04 * side, 0.03)).length() < 1.0e-9);
        }
        let mut stepping = sloped.clone();
        stepping.step_off();
        assert_eq!(stepping.ground, sloped.ground);
        assert_eq!(stepping.stand_feet_m(&go2), sloped.stand_feet_m(&go2));
        assert_eq!(stepping.phase(), 0.0);
    }

    #[test]
    fn a_step_beside_it_counts_as_a_slope() {
        assert_eq!(rise_around(&|_, _| None), 0.0);
        assert_eq!(rise_around(&|_, _| Some(-0.3)), 0.0);
        let beside = rise_around(&|_, y| Some(-0.3 - 0.14 * f64::from(y < -0.2)));
        assert!((beside - 0.4).abs() < 1.0e-9 && bracing(beside) == 1.0);
        // Further off it does not matter, nor does a small unevenness.
        assert_eq!(rise_around(&|_, y| Some(f64::from(y < -0.4))), 0.0);
        assert_eq!(bracing(rise_around(&|x, _| Some(0.01 * x.signum()))), 0.0);
    }

    #[test]
    fn ground_keeps_the_place_of_a_lifted_foot() {
        let go2 = Quadruped::go2().expect("go2");
        let mut feet = go2.legs().map(|leg| leg.stand_foot_m);
        let state = BaseState {
            position_m: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            linear_velocity_m_s: Vec3::new(0.5, 0.0, 0.0),
            angular_velocity_rad_s: Vec3::ZERO,
        };
        let mut ground = Ground::default();
        ground.feel(feet, [true; 4], &state, 0.01);
        // Lifted and swung ahead, the front left foot tells nothing new of the ground.
        let stood = feet[0];
        feet[0] += Vec3::new(0.1, 0.0, 0.08);
        ground.feel(feet, [false, true, true, true], &state, 0.01);
        let touched = ground.touched.expect("felt")[0];
        assert!((touched - stood + Vec3::new(0.005, 0.0, 0.0)).length() < 1.0e-12);
        assert!(ground.uneven_m.iter().all(|height| height.abs() < 1.0e-9));
    }
}
