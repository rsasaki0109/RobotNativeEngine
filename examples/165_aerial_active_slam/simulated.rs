//! `--simulate SEED`: a stand-in for visloc-rs and the renderer's pictures,
//! to try a change of the planner in minutes before flying it for hours.
//!
//! The planner, the map, the flight and the scoring are the real ones. Three
//! things stand in:
//! - the camera is the CPU ray tracer, on every
//!   [`FRAMES_PER_PICTURE`]th frame, without the other drones;
//! - the estimate is dead reckoning that drifts by the metre as visloc-rs's
//!   did in full flights ([`Estimator::step`]);
//! - a match to another drone's frame is the true pose with noise, found
//!   when both cameras do see the same ([`Estimator::match_to`]).
//!
//! `SEED` picks the drift and varies the worth of a view a little, as no two
//! real maps come out the same: flights differ by some points in what they
//! see, so compare two planners on the same dozen seeds, not on one.

use crate::map3d::{wrap, CameraModel};
use rne_math::{Quat, Transform3 as Pose, Vec3};
use rne_render::{Camera, RenderScene};
use rne_render_cpu::{CpuRayTracer, CpuRayTracerConfig, CpuRenderOutput, PreparedScene};
use rne_world::{Transform3, WorldRandom};
use std::rc::Rc;

/// The camera's frames (20 Hz) for one picture: enough at 4 m/s, and most of
/// a simulated flight's time goes into them.
pub(crate) const FRAMES_PER_PICTURE: u64 = 4;

/// The drift of the estimate, fitted to a full flight's three drones: a
/// random walk (m, rad per root metre flown) and a constant part each drone
/// draws once (m, rad per metre).
const WALK_LEVEL_M: f64 = 0.007;
const WALK_UP_M: f64 = 0.0055;
const WALK_YAW_RAD: f64 = 2e-5;
const TREND_LEVEL_M: f64 = 7e-4;
const TREND_UP_M: f64 = 2e-4;
const TREND_YAW_RAD: f64 = 1.5e-6;

/// Two cameras this close, turned by less than this, match this often.
const MATCH_WITHIN_M: f64 = 4.0;
const MATCH_WITHIN_RAD: f64 = 0.35;
const MATCH_SHARE: f64 = 0.75;
/// The noise of a match, and the inliers it reports.
const MATCH_NOISE_M: f64 = 0.05;
const MATCH_NOISE_RAD: f64 = 0.004;
pub(crate) const MATCH_INLIERS: usize = 50;
/// How much of the way to a match's position and heading the estimate goes.
const PULL_POSITION: f64 = 0.9;
const PULL_YAW: f64 = 0.8;

/// The spread of a view's worth, as a share of it.
const WORTH_SPREAD: f64 = 0.05;

/// What every simulated drone shares.
#[derive(Clone)]
pub(crate) struct Simulation {
    seed: u64,
    scene: Rc<PreparedScene>,
}

impl Simulation {
    pub(crate) fn new(seed: u64, scene: &RenderScene) -> Self {
        Self {
            seed,
            scene: Rc::new(PreparedScene::new(scene)),
        }
    }

    /// The camera's picture from `view`. One ray a pixel and no shadows:
    /// it is for depth and for where there is texture.
    pub(crate) fn picture(&self, camera: &Camera, view: &Pose, sky: [f32; 4]) -> CpuRenderOutput {
        let tracer = CpuRayTracer::new(CpuRayTracerConfig {
            samples_per_axis: 1,
            shadows: false,
            ..CpuRayTracerConfig::default()
        });
        tracer.render_prepared(camera, view, &self.scene, sky)
    }
}

/// Varies what views are worth.
#[derive(Clone, Debug)]
pub(crate) struct Worth(WorldRandom);

impl Worth {
    pub(crate) fn new(seed: u64) -> Self {
        Self(WorldRandom::new(0x3a_0000 + seed))
    }

    /// A factor near 1.
    pub(crate) fn factor(&mut self) -> f64 {
        (WORTH_SPREAD * gaussian(&mut self.0)).exp()
    }
}

/// One pose of the flight: the truth, the estimate, and dead reckoning alone.
struct Sample {
    t: i64,
    truth: Vec3,
    estimate: Vec3,
    reckoned: Vec3,
}

/// The estimate of one simulated drone.
pub(crate) struct Estimator {
    pub(crate) simulation: Simulation,
    rng: WorldRandom,
    /// The constant part of the drift per metre: along the body's x, up and
    /// z, and the heading's.
    trend: (Vec3, f64),
    last: Transform3,
    yaw_error: f64,
    reckoned: Vec3,
    reckoned_yaw_error: f64,
    samples: Vec<Sample>,
    /// Which samples a match corrected.
    fixes: Vec<usize>,
}

fn yaw_of(rotation: Quat) -> f64 {
    let x = rotation * Vec3::X;
    (-x.z).atan2(x.x)
}

pub(crate) fn gaussian(rng: &mut WorldRandom) -> f64 {
    let u = rng.uniform_f64(1e-12, 1.0);
    let v = rng.uniform_f64(0.0, 1.0);
    (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
}

impl Estimator {
    /// Drone `id`, at rest at `start`.
    pub(crate) fn new(simulation: Simulation, id: usize, start: Transform3) -> Self {
        let mut rng = WorldRandom::new(31 * simulation.seed + id as u64);
        let mut n = || gaussian(&mut rng);
        let trend = (
            Vec3::new(TREND_LEVEL_M * n(), TREND_UP_M * n(), TREND_LEVEL_M * n()),
            TREND_YAW_RAD * n(),
        );
        Self {
            simulation,
            rng,
            trend,
            last: start,
            yaw_error: 0.0,
            reckoned: start.translation,
            reckoned_yaw_error: 0.0,
            samples: Vec::new(),
            fixes: Vec::new(),
        }
    }

    /// The estimate at frame `t`, with the body truly at `truth`, from the
    /// `estimate` before it.
    pub(crate) fn step(&mut self, t: i64, truth: Transform3, estimate: Transform3) -> Transform3 {
        let moved = truth.translation - self.last.translation;
        let (way_m, root) = (moved.length(), moved.length().sqrt());
        let mut n = || root * gaussian(&mut self.rng);
        let slip = self.trend.0 * way_m
            + Vec3::new(WALK_LEVEL_M * n(), WALK_UP_M * n(), WALK_LEVEL_M * n());
        let turn = self.trend.1 * way_m + WALK_YAW_RAD * n();
        let yaw = yaw_of(self.last.rotation);
        let local = Quat::from_rotation_y(-yaw) * moved + slip;
        let position = estimate.translation + Quat::from_rotation_y(yaw + self.yaw_error) * local;
        self.reckoned += Quat::from_rotation_y(yaw + self.reckoned_yaw_error) * local;
        self.yaw_error += turn;
        self.reckoned_yaw_error += turn;
        self.last = truth;
        self.samples.push(Sample {
            t,
            truth: truth.translation,
            estimate: position,
            reckoned: self.reckoned,
        });
        self.pose_at(position)
    }

    fn pose_at(&self, position: Vec3) -> Transform3 {
        Transform3::from_translation_rotation(
            position,
            Quat::from_rotation_y(self.yaw_error) * self.last.rotation,
        )
    }

    /// This drone's camera in that of a body truly at `other`, if a matcher
    /// would find it.
    pub(crate) fn match_to(
        &mut self,
        camera: &CameraModel,
        other: Transform3,
    ) -> Option<(Vec3, Quat)> {
        let (centre, rotation) = camera.pose_of(self.last);
        let (their_centre, their_rotation) = camera.pose_of(other);
        let turned = (their_rotation.inverse() * rotation).normalize();
        // The angle of the turn, the same for q and -q.
        let angle = 2.0 * turned.w.abs().min(1.0).acos();
        if (centre - their_centre).length() > MATCH_WITHIN_M
            || angle > MATCH_WITHIN_RAD
            || self.rng.uniform_f64(0.0, 1.0) > MATCH_SHARE
        {
            return None;
        }
        let mut n = || gaussian(&mut self.rng);
        let noise = Vec3::new(n(), n(), n()) * MATCH_NOISE_M;
        let turn = Quat::from_rotation_y(MATCH_NOISE_RAD * n());
        Some((
            their_rotation.inverse() * (centre - their_centre) + noise,
            (turned * turn).normalize(),
        ))
    }

    /// A match puts the body at `body` at frame `t`: everything since moves
    /// along. The new estimate, from the `estimate` now.
    pub(crate) fn correct(&mut self, t: i64, body: Transform3, estimate: Transform3) -> Transform3 {
        let from = self.samples.partition_point(|s| s.t < t);
        let Some(sample) = self.samples.get(from) else {
            return estimate;
        };
        let shift = PULL_POSITION * (body.translation - sample.estimate);
        for sample in &mut self.samples[from..] {
            sample.estimate += shift;
        }
        if from + 1 == self.samples.len() {
            let theirs = wrap(yaw_of(body.rotation) - yaw_of(self.last.rotation));
            self.yaw_error += PULL_YAW * (theirs - self.yaw_error);
            self.fixes.push(from);
        }
        self.pose_at(estimate.translation + shift)
    }

    /// The mean error (m) a joint solve of the fleet's maps should leave:
    /// dead reckoning's, less what it had at the matches, spread evenly
    /// over the frames between them.
    pub(crate) fn solved_error_m(&self) -> f64 {
        let mut knots = vec![(0, Vec3::ZERO)];
        for &k in &self.fixes {
            let s = &self.samples[k];
            if knots.last().is_some_and(|last| last.0 < k) {
                knots.push((k, s.reckoned - s.estimate));
            }
        }
        let bend = |k: usize| {
            let after = knots.partition_point(|knot| knot.0 <= k);
            let (from, a) = knots[after - 1];
            knots.get(after).map_or(a, |&(to, b)| {
                a + (b - a) * ((k - from) as f64 / (to - from) as f64)
            })
        };
        let sum: f64 = self
            .samples
            .iter()
            .enumerate()
            .map(|(k, s)| (s.reckoned - s.truth - bend(k)).length())
            .sum();
        sum / self.samples.len().max(1) as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn estimator(seed: u64) -> Estimator {
        let simulation = Simulation::new(seed, &RenderScene::new());
        Estimator::new(simulation, 0, Transform3::IDENTITY)
    }

    /// Flies `metres` along x, a frame every 0.2 m; the last pose and estimate.
    fn fly(e: &mut Estimator, metres: f64) -> (Transform3, Transform3) {
        let (mut truth, mut estimate) = (e.last, e.last);
        for k in 0..=(metres / 0.2).round() as i64 {
            truth.translation.x = 0.2 * k as f64;
            estimate = e.step(k, truth, estimate);
        }
        (truth, estimate)
    }

    #[test]
    fn the_estimate_drifts_as_in_the_full_flights() {
        // They were 0.08 to 0.13 m off along each level axis after 100 m.
        let sum: f64 = (0..200)
            .map(|seed| {
                let (truth, estimate) = fly(&mut estimator(seed), 100.0);
                (estimate.translation.x - truth.translation.x).powi(2)
            })
            .sum();
        let rms = (sum / 200.0).sqrt();
        assert!((0.08..0.13).contains(&rms), "{rms}");
    }

    #[test]
    fn at_rest_it_does_not_drift_and_a_seed_repeats() {
        let mut e = estimator(3);
        let still = e.step(0, Transform3::IDENTITY, Transform3::IDENTITY);
        assert_eq!(still.translation, Vec3::ZERO);
        let end = |seed| fly(&mut estimator(seed), 20.0).1.translation;
        assert_eq!(end(5), end(5));
        assert!(end(5) != end(6));
    }

    #[test]
    fn a_match_needs_the_same_view_and_gives_the_true_pose() {
        let camera = crate::rig::camera_model();
        let mut e = estimator(1);
        let (truth, _) = fly(&mut e, 10.0);
        let at = |x: f64, yaw: f64| {
            Transform3::from_translation_rotation(
                truth.translation + Vec3::new(x, 0.0, 0.0),
                Quat::from_rotation_y(yaw),
            )
        };
        assert!((0..20).all(|_| e.match_to(&camera, at(5.0, 0.0)).is_none()));
        assert!((0..20).all(|_| e.match_to(&camera, at(1.0, 0.6)).is_none()));
        // A pose given by the negative quaternion is the same pose.
        let mut other = at(1.0, 0.1);
        other.rotation = -other.rotation;
        let found: Vec<_> = (0..40).filter_map(|_| e.match_to(&camera, other)).collect();
        assert!((20..40).contains(&found.len()), "{}", found.len());
        let (c, r) = camera.pose_of(other);
        for (translation, rotation) in found {
            let body = camera.body_of(c + r * translation, r * rotation);
            assert!((body.translation - truth.translation).length() < 0.4);
        }
    }

    #[test]
    fn a_match_corrects_the_estimate_and_the_map_behind_it() {
        let mut e = estimator(8);
        let (truth, estimate) = fly(&mut e, 200.0);
        let before = (estimate.translation - truth.translation).length();
        let alone = e.solved_error_m();
        let last = e.samples.last().expect("samples").t;
        let after = e.correct(last, truth, estimate);
        let left = (after.translation - truth.translation).length();
        assert!((left - 0.1 * before).abs() < 1e-9, "{left} of {before}");
        assert!(e.solved_error_m() < alone);
        // A match to a frame not taken yet changes nothing.
        assert_eq!(e.correct(last + 1, truth, after), after);
    }
}
