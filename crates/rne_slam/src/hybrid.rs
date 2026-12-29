//! GNSS outdoors, LiDAR indoors: a localization arbiter.
//!
//! [`HybridLocalizer`] keeps one [`EkfFusion`] driven by wheel odometry and
//! chooses which absolute source corrects it:
//!
//! * [`LocalizationSource::Gnss`] — position fixes that pass a quality check
//!   (satellites used, HDOP, reported sigma, RAIM consistency and exclusion
//!   count) and a Mahalanobis innovation gate against the EKF are fused.
//! * [`LocalizationSource::DeadReckoning`] — after `leave_gnss_epochs`
//!   unhealthy GNSS epochs, odometry alone carries the estimate.
//! * [`LocalizationSource::Lidar`] — while dead reckoning inside the prior
//!   occupancy map, each scan runs a wide correlative scan match whose window
//!   is sized from the EKF covariance. A good match relocalizes the robot and
//!   seeds an [`Amcl`] particle filter; from then on each AMCL update is
//!   refined by a local scan match and the refined pose corrects the EKF while
//!   its score stays high.
//!
//! GNSS takes back over after `enter_gnss_epochs` consecutive healthy, gated
//! fixes. Fixes are fused only while GNSS is in charge, so isolated
//! healthy-looking fixes in a degraded stretch, often NLOS-biased, are not. A
//! fix that keeps failing only the gate for `gate_reset_epochs` is accepted, to
//! recover from a drifted, over-confident estimate; outside GNSS mode it
//! re-anchors the estimate, so the following fixes pass the gate. With
//! `gnss_reanchor_fixes`, a run of gate-rejected RTK fixed fixes that agree
//! among themselves relative to the odometry re-anchors it sooner and
//! restarts LiDAR tracking there; with `lidar_drop_unmapped_returns`,
//! returns in mapped free space (people, vehicles) are left out of LiDAR
//! tracking; with `lidar_motion_check_scans`, matches that stay put while
//! the wheels move (locked onto someone walking alongside) are not fused.
//! These, with a finite `lidar_gate_chi_square`, keep a crowded street from
//! dragging the estimate. The arbiter takes a plain
//! [`AbsolutePositionFix`], so it does not depend on a GNSS simulator.

use crate::lasting_error::{position_gain, FusedPosition, LastingErrors, PositionClaim};
use crate::likelihood::LikelihoodField;
use crate::localization::{Amcl, AmclConfig, AmclUpdate};
use crate::pointcloud_map::PointCloudMatch;
use crate::scan_match::{
    match_position_covariance, scan_points_2d, score_pose, ScanMatchConfig, ScanMatcher,
};
use rne_math::Vec3;
use rne_nav::{
    EkfConfig, EkfFusion, FusionError, GridError, LaserScan2d, OccupancyGrid, Pose2d,
    VelocityCommand2d,
};
use serde::{Deserialize, Serialize};

/// With anisotropic LiDAR fusion, the particle filter's match is used unless
/// the EKF-seeded one scores higher by more than this.
const LIDAR_SEED_SCORE_MARGIN: f64 = 0.02;

/// Failed relocalization scans in a row before a lost robot's wide search
/// (`HybridLocalizerConfig::lidar_lost_search_window_m`).
pub const LOST_SEARCH_AFTER_ATTEMPTS: usize = 50;
/// While lost, every this many failed scans one searches the wide window.
pub const LOST_SEARCH_EVERY_ATTEMPTS: usize = 10;

/// Squared Mahalanobis gate (2 DOF, 99 %) for a point-cloud match to take
/// over from GNSS under `lidar_keeps_charge`.
const LIDAR_HANDOVER_CHI_SQUARE: f64 = 9.21;

/// Largest horizontal sigma of the estimate from which a point-cloud match
/// takes over under `lidar_keeps_charge`, meters.
const LIDAR_HANDOVER_MAX_SIGMA_M: f64 = 2.0;

/// With anisotropic LiDAR fusion, a particle-filter match farther than this
/// from the EKF re-anchors the EKF there, meters.
const LIDAR_REANCHOR_M: f64 = 2.0;

/// Consecutive scans of such disagreement before the EKF is re-anchored.
const LIDAR_REANCHOR_SCANS: usize = 10;

/// Least travel, meters, a point-cloud match counts for against
/// `lidar_map_correlation_m`: standing, matches still hold the heading
/// loosely.
const LIDAR_MAP_MIN_TRAVEL_M: f64 = 0.01;

/// Largest share of the returns that may end past the mapped surfaces for the
/// people and vehicles in front of them to be dropped by
/// `lidar_unmapped_min_explained`: they only ever shorten beams, while a wrong
/// pose also puts returns inside and behind the buildings.
const LIDAR_MAX_BEYOND_SHARE: f64 = 0.1;

/// How far the wheels may have drifted, as a share of the distance covered,
/// when a run of fixes is held against them while dead reckoning.
const WHEEL_DRIFT_SHARE: f64 = 0.01;

/// Least travel over the motion-check window for the check to judge, meters.
const LIDAR_LOCK_MIN_TRAVEL_M: f64 = 0.5;

/// A locked match is released once a match is within this of the estimate
/// along the direction of travel, meters.
const LIDAR_LOCK_RELEASE_M: f64 = 0.25;

/// Wheel distance over which one odometry-scale sample is taken, meters
/// ([`HybridLocalizerConfig::odometry_scale_calibration`]).
const ODOMETRY_SCALE_SEGMENT_M: f64 = 20.0;

/// GNSS solutions come no faster than this, seconds (`gnss_correlation_s`).
const GNSS_MIN_PERIOD_S: f64 = 0.05;

/// Largest horizontal sigma of the estimate, meters, at both ends of an
/// odometry-scale sample.
const ODOMETRY_SCALE_MAX_SIGMA_M: f64 = 0.15;

/// Wheel distance of samples, meters, before the calibrated scale is applied.
const ODOMETRY_SCALE_MIN_DISTANCE_M: f64 = 60.0;

/// Largest departure of an odometry-scale sample from 1; farther samples
/// are dropped.
const ODOMETRY_SCALE_MAX_DEVIATION: f64 = 0.05;

/// Wheel distance, meters, after which old odometry-scale samples have lost
/// most of their weight (the scale drifts with load, tyre pressure and
/// surface).
const ODOMETRY_SCALE_MEMORY_M: f64 = 1000.0;

/// Time over which one gyro-bias sample is taken, seconds
/// ([`HybridLocalizerConfig::gyro_bias_calibration`]).
const GYRO_BIAS_SEGMENT_S: f64 = 30.0;

/// Largest heading sigma of the estimate, radians, at both ends of a
/// gyro-bias sample.
const GYRO_BIAS_MAX_SIGMA_RAD: f64 = 0.05;

/// Time of samples, seconds, before the calibrated gyro bias is applied.
const GYRO_BIAS_MIN_TIME_S: f64 = 90.0;

/// Largest gyro-bias sample, rad/s; larger ones are dropped.
const GYRO_BIAS_MAX_RAD_S: f64 = 0.01;

/// Time, seconds, after which old gyro-bias samples have lost most of their
/// weight (the bias drifts with temperature).
const GYRO_BIAS_MEMORY_S: f64 = 600.0;

/// A planar absolute position fix from a satellite receiver.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AbsolutePositionFix {
    /// Measurement time in seconds.
    pub time_s: f64,
    /// Map-frame x in meters.
    pub x_m: f64,
    /// Map-frame y in meters.
    pub y_m: f64,
    /// Reported one-sigma horizontal error in meters.
    pub horizontal_std_m: f64,
    /// Satellites used in the solution.
    pub satellites_used: usize,
    /// Horizontal dilution of precision.
    pub hdop: f64,
    /// Whether the receiver's residual (RAIM) test passed.
    pub consistent: bool,
    /// Satellites the receiver's RAIM excluded this epoch.
    pub satellites_excluded: usize,
    /// Solution type.
    pub kind: FixKind,
}

/// The type of a GNSS position solution, ordered by quality.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum FixKind {
    /// Code-only single-point (or differential) positioning.
    Single,
    /// Carrier-phase RTK with float ambiguities.
    Float,
    /// Carrier-phase RTK with fixed integer ambiguities.
    Fixed,
}

/// A GNSS heading from a moving-baseline between two antennas.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AbsoluteHeadingFix {
    /// Measurement time in seconds.
    pub time_s: f64,
    /// Body heading (from east, counter-clockwise) in radians.
    pub yaw_rad: f64,
    /// One-sigma heading error in radians.
    pub yaw_std_rad: f64,
}

/// The absolute source currently correcting the estimate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LocalizationSource {
    /// GNSS fixes.
    Gnss,
    /// LiDAR Monte Carlo localization against the prior map.
    Lidar,
    /// Odometry only.
    DeadReckoning,
}

/// What happened to a GNSS epoch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum GnssDecision {
    /// Fused into the EKF.
    Fused,
    /// Healthy and gated, but not fused because GNSS is not in charge yet.
    Healthy,
    /// No fix this epoch.
    Missing,
    /// Failed the quality check.
    RejectedQuality,
    /// Failed the innovation gate.
    RejectedGate,
}

/// Arbiter configuration.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct HybridLocalizerConfig {
    /// EKF tuning.
    pub ekf: EkfConfig,
    /// AMCL tuning (initial spreads are overridden from the EKF covariance).
    pub amcl: AmclConfig,
    /// Minimum satellites used for a healthy fix.
    pub min_satellites: usize,
    /// Maximum HDOP for a healthy fix.
    pub max_hdop: f64,
    /// Maximum reported horizontal sigma for a healthy fix, in meters.
    pub max_horizontal_std_m: f64,
    /// Maximum RAIM exclusions for a healthy fix: an epoch that needed many
    /// exclusions is dominated by multipath, and what remains is suspect.
    pub max_excluded: usize,
    /// Squared-Mahalanobis gate for GNSS fixes (2 DOF; 9.21 is 99 %).
    pub gate_chi_square: f64,
    /// Floor on the per-axis variance of a single-point fix, in m² (the
    /// per-axis variance is the reported horizontal sigma squared, a
    /// conservative split).
    pub min_gnss_variance_m2: f64,
    /// Floor on the per-axis variance of an RTK float fix, in m².
    pub min_float_variance_m2: f64,
    /// Floor on the per-axis variance of an RTK fixed fix, in m².
    pub min_fixed_variance_m2: f64,
    /// Error of an RTK fixed or float solution beyond what it reports, meters
    /// per axis (0 = off): among buildings a reflection, or an ambiguity fixed
    /// wrongly, puts it decimetres off while it claims centimetres. Added to the
    /// variance a solution is fused and gated with.
    #[serde(default)]
    pub gnss_error_sigma_m: f64,
    /// Time over which a GNSS solution's error stays the same, seconds (0 =
    /// off: each is a fresh measurement). The next epoch sees the same
    /// reflections and the same ambiguities, so fixes five times a second make the
    /// estimate certain of their error: with this they carry it once per
    /// `gnss_correlation_s`, however many come in it. The gate judges each fix on
    /// its own.
    #[serde(default)]
    pub gnss_correlation_s: f64,
    /// Heading innovations beyond this many sigma are rejected.
    pub heading_gate_sigma: f64,
    /// Consecutive healthy epochs before GNSS takes over.
    pub enter_gnss_epochs: usize,
    /// Least solution type that counts toward taking over. With RTK, use
    /// [`FixKind::Fixed`]: float solutions coming out of an urban canyon can
    /// carry metres of bias with a confident covariance.
    pub enter_gnss_min_kind: FixKind,
    /// Least solution type that counts toward taking over while dead
    /// reckoning, if lower than `enter_gnss_min_kind` (`None`: the same).
    /// Where nothing in the map is in reach (a park, its trees unmapped)
    /// and RTK floats far more often than it fixes, a robot that waits for
    /// a fixed streak dead reckons and stops for minutes; floats that pass
    /// the gate, against a dead-reckoned estimate whose covariance has
    /// grown, are the better bet there.
    pub dead_reckoning_enter_min_kind: Option<FixKind>,
    /// Consecutive unhealthy epochs before GNSS hands over.
    pub leave_gnss_epochs: usize,
    /// Consecutive gate-only rejections after which a fix is accepted anyway,
    /// if it is an RTK fixed solution or the EKF's horizontal sigma exceeds
    /// `gate_reset_min_std_m` (a single sustained NLOS or float bias must not
    /// drag a well-localized estimate). While the LiDAR is in charge and
    /// `gnss_reanchor_fixes` is set, an RTK fixed solution alone does not:
    /// the run of fixes decides.
    pub gate_reset_epochs: usize,
    /// EKF horizontal sigma above which any gated-out fix may reset, meters.
    pub gate_reset_min_std_m: f64,
    /// After this many RTK fixed fixes in a row fail only the gate while
    /// agreeing among themselves relative to the odometry (to within
    /// `gnss_reanchor_spread_m`), the estimate is re-anchored on them: the
    /// receiver keeps reporting the same place as the wheels move, so the
    /// estimate, not the receiver, is wrong. LiDAR tracking restarts from
    /// there, searching a window sized by the fixes' variance. While dead
    /// reckoning, float fixes count too (a lost robot that has stopped may
    /// never get a fixed solution). Zero (off) by default.
    pub gnss_reanchor_fixes: usize,
    /// Largest distance of a rejected fix's offset from the run's mean
    /// offset for re-anchoring, meters.
    pub gnss_reanchor_spread_m: f64,
    /// Least distance the wheels must cover over a run of rejected fixes
    /// for it to re-anchor, meters. A receiver standing still in a canyon
    /// can report the same biased float solution for minutes; once the
    /// robot moves, the bias changes with the geometry. Zero by default.
    pub gnss_reanchor_min_travel_m: f64,
    /// While the LiDAR is in charge, the least share of a run's offset the
    /// wheels must explain for the run to show the map wrong: the fixes
    /// must lie within `1 - ratio` of the offset from where the odometry
    /// alone (since the last RTK fixed fix that agreed with the estimate,
    /// or since the start, give or take three sigma of the initial position)
    /// puts the robot. A rebuilt street pulls the matches, and the
    /// estimate with them, off the odometry while the fixes stay with it; a
    /// wrong RTK fix (the ambiguities fixed wrongly in a canyon) jumps away
    /// from both, and is not taken over even after the wheels have drifted
    /// by as much. Zero (by default) takes every run.
    pub gnss_reanchor_min_departure_ratio: f64,
    /// While the LiDAR is in charge, the least offset (meters) a run of
    /// rejected fixes must show for it to move the estimate. The
    /// wheels drift between RTK fixes that agree with the map, so after a
    /// long stretch without one, a run of wrongly fixed solutions a few
    /// decimetres off can pass the departure check; a map off by less than
    /// this is still worth following. Zero (by default) takes every run.
    pub gnss_reanchor_min_offset_m: f64,
    /// Judges runs of rejected fixes while dead reckoning too. A run must pass
    /// `gnss_reanchor_min_departure_ratio` there (the wheels may have drifted
    /// by `WHEEL_DRIFT_SHARE` of the way) unless it lasts
    /// `gate_reset_epochs`, and no single fix resets the gate unless the
    /// estimate is as loose as `gate_reset_min_std_m`. A robot waiting for a
    /// fix in a canyon otherwise takes the first wrong one, metres away from
    /// where it stopped. Off by default.
    #[serde(default)]
    pub gnss_reanchor_check_while_lost: bool,
    /// Minimum scan-match score to fuse a LiDAR pose.
    pub lidar_min_score: f64,
    /// Minimum score of the wide relocalization match that starts LiDAR mode.
    pub lidar_init_min_score: f64,
    /// How far inside the map the estimate must be before relocalizing, in
    /// meters (LiDAR mode ends only when the estimate leaves the map).
    pub lidar_map_margin_m: f64,
    /// Bounds on the relocalization half-window in meters (3σ of the EKF).
    pub lidar_init_window_m: (f64, f64),
    /// Bounds on the relocalization angular half-window in radians.
    pub lidar_init_window_rad: (f64, f64),
    /// Half-window of the wide search a lost robot falls back to, meters
    /// (0 = off). After [`LOST_SEARCH_AFTER_ATTEMPTS`] relocalization scans
    /// in a row find nothing, every [`LOST_SEARCH_EVERY_ATTEMPTS`]th scan
    /// searches this far around the estimate at a coarser step. A robot
    /// that dead reckoned out of the normal window and then stopped (a
    /// safety stop, GNSS gone in a canyon) otherwise never moves the
    /// estimate back within reach.
    #[serde(default)]
    pub lidar_lost_search_window_m: f64,
    /// Consecutive low-score scans before LiDAR gives up.
    pub lidar_max_low_scores: usize,
    /// Per-axis variance of a fused AMCL position, in m².
    pub lidar_position_variance_m2: f64,
    /// Fuse each scan match with a covariance from the curvature of the match
    /// score around it, instead of the isotropic
    /// `lidar_position_variance_m2`: a scan along a featureless corridor
    /// pins the cross-track position but not the along-track one, and an
    /// isotropic update would drag the estimate toward wherever the match
    /// stopped. With it, the scan is also matched from the particle filter's
    /// estimate over a wider window, and that match replaces the EKF-seeded
    /// one (re-anchoring the EKF if it is metres away) unless it explains the
    /// scan clearly worse. Off by default.
    pub lidar_anisotropic: bool,
    /// Upper bound on a direction's variance from the curvature, m².
    pub lidar_max_variance_m2: f64,
    /// Squared Mahalanobis distance beyond which a LiDAR match is not fused.
    /// Infinite (off) by default: a gate protects a well-localized estimate
    /// from matches sliding along a corridor or street, but also keeps LiDAR
    /// from correcting an estimate that a wrong GNSS fix left off. Enable it
    /// (for example 9.21, the 99 % gate) when GNSS is RTK-grade.
    pub lidar_gate_chi_square: f64,
    /// Drop returns the prior map cannot explain before tracking: beams
    /// whose endpoint, placed at the current estimate, lies in mapped free
    /// space at least `lidar_unmapped_distance_m` from any mapped structure
    /// (a cell counts as mapped free once it has any free evidence). These
    /// are pedestrians, vehicles and other things that move; left in, a
    /// person walking beside the robot looks like a pole that keeps pace
    /// with it and holds the match back. When more than half the returns
    /// would go, the estimate is the more likely culprit and the scan is
    /// used whole, unless `lidar_unmapped_min_explained` says otherwise. Off
    /// by default.
    pub lidar_drop_unmapped_returns: bool,
    /// Distance from mapped structure beyond which a return is unexplained,
    /// meters; capped at the likelihood field's reach
    /// (`amcl.likelihood.max_distance_m`). Smaller drops people walking
    /// close to facades and poles too, but tolerates less error in the
    /// estimate.
    pub lidar_unmapped_distance_m: f64,
    /// With `lidar_drop_unmapped_returns`, drops the unexplained returns even
    /// when they are the majority, as in a crowd or beside a queue of
    /// vehicles, if at least this many returns are left that the map explains
    /// and hardly any end past its surfaces: what hides a wall stands in
    /// front of it, but a wrong pose puts returns behind it too. Zero (off)
    /// by default.
    #[serde(default)]
    pub lidar_unmapped_min_explained: usize,
    /// The same for a match that would relocalize the robot and scores less
    /// than `lidar_init_min_score`: it is scored again without the returns
    /// the map cannot explain at the matched pose, if at least this many are
    /// left. Zero (off) by default.
    #[serde(default)]
    pub lidar_init_min_explained: usize,
    /// When, over this many scans, the matched positions advance along the
    /// direction of travel by less than half the distance the wheels covered
    /// (at least `LIDAR_LOCK_MIN_TRAVEL_M` of it), the matches are not fused:
    /// they have locked onto something that moves with the robot, such as a
    /// person walking beside it, and would hold the estimate back while it
    /// walks on. A correct match that is merely offset from the estimate
    /// advances with the robot and passes. Once locked, matches stay
    /// unfused until one agrees with the estimate along the direction of
    /// travel (within `LIDAR_LOCK_RELEASE_M`), or for three windows at
    /// most. Zero (off) by default.
    pub lidar_motion_check_scans: usize,
    /// With point-cloud matches ([`HybridLocalizer::update_lidar_match`]),
    /// LiDAR stays in charge wherever the map covers the robot instead of
    /// trading places with GNSS: while GNSS is in charge, the first match
    /// that agrees with the estimate (within the 99 % gate, against both
    /// covariances) takes over, and while LiDAR is, GNSS solutions of at
    /// least `enter_gnss_min_kind` that pass the gate are fused as
    /// corrections rather than taking over. GNSS takes charge again when
    /// LiDAR mode ends, or when `gnss_reanchor_fixes` RTK fixed fixes in a
    /// row disagree with the LiDAR-held estimate while agreeing among
    /// themselves: the map is wrong there (rebuilt, or not the place it
    /// claims), and LiDAR takes back over only with a match that agrees with
    /// the re-anchored estimate. LiDAR takes over only from an estimate whose
    /// horizontal sigma is within 2 m (from farther, a scan may fit the wrong
    /// street). Off by default (GNSS takes over whenever `enter_gnss_epochs`
    /// healthy solutions arrive in a row).
    pub lidar_keeps_charge: bool,
    /// Position error of a point-cloud match that comes from the map, not the
    /// scan, meters (0 = off): walls stand off a city model's by decimetres.
    /// The next scan sees the same walls and errs the same way, so a match
    /// is not a fresh measurement of it: matches carry this error once per
    /// `lidar_map_correlation_m` travelled, however many scans that takes,
    /// and none while the robot stands. The gate judges each match by it in
    /// full. Without it the estimate grows certain of the map's error and
    /// turns away the RTK fixes that would show it. A match that brings its
    /// own (`PointCloudMatch::map_error`) has that added, on the same terms.
    #[serde(default)]
    pub lidar_map_sigma_m: f64,
    /// The same for a match's heading, radians.
    #[serde(default)]
    pub lidar_map_yaw_sigma_rad: f64,
    /// Travel over which the map's error stays the same, meters.
    #[serde(default = "map_correlation_m")]
    pub lidar_map_correlation_m: f64,
    /// Variance of a fused AMCL yaw, in rad².
    pub lidar_yaw_variance_rad2: f64,
    /// Odometry forward-velocity variance.
    pub odometry_linear_variance: f64,
    /// Odometry (gyro) yaw-rate variance.
    pub odometry_angular_variance: f64,
    /// Calibrates the wheel odometry's scale online and applies it to every
    /// forward velocity: wherever the estimate is held to within
    /// `ODOMETRY_SCALE_MAX_SIGMA_M` (RTK fixed fixes, LiDAR matches that pin
    /// both directions), every `ODOMETRY_SCALE_SEGMENT_M` the wheels cover is
    /// compared with the distance the estimate moved. A wheel that reads 1 %
    /// long otherwise puts 10 m of error into each kilometre of dead
    /// reckoning, and along a tunnel, whose walls pin nothing along it, the
    /// wheels are all there is. Samples farther than
    /// `ODOMETRY_SCALE_MAX_DEVIATION` from 1 are dropped (the estimate
    /// jumped), and the scale is applied once about
    /// `ODOMETRY_SCALE_MIN_DISTANCE_M` of samples are in. Off by default.
    #[serde(default)]
    pub odometry_scale_calibration: bool,
    /// Calibrates the gyro's yaw-rate bias online and subtracts it from every
    /// yaw rate: wherever the estimate's heading is held to within
    /// `GYRO_BIAS_MAX_SIGMA_RAD` (and its position as for
    /// `odometry_scale_calibration`), every `GYRO_BIAS_SEGMENT_S` the gyro's
    /// heading change is compared with the estimate's. A bias of 0.001 rad/s
    /// turns the heading 0.3 rad in five minutes of dead reckoning and puts
    /// the robot tens of metres off across open ground. Samples beyond
    /// `GYRO_BIAS_MAX_RAD_S` are dropped (the estimate's heading jumped), and
    /// the bias is applied once about `GYRO_BIAS_MIN_TIME_S` of samples are
    /// in. Off by default.
    #[serde(default)]
    pub gyro_bias_calibration: bool,
    /// While dead reckoning, a match that would relocalize the robot must
    /// agree with the estimate's heading within this many sigma (of both
    /// headings combined). After a long stretch without a fix the position is
    /// loose enough that the search window holds other places that fit, and
    /// a wrong one usually needs a wrong heading too; the gyro keeps the
    /// heading within a few hundredths of a radian over minutes. Infinite
    /// (off) by default.
    #[serde(default = "infinite")]
    pub lidar_relocalize_yaw_gate_sigma: f64,
    /// A lost robot's wide search
    /// (`lidar_lost_search_window_m`) must land where the latest RTK float
    /// or fixed solution passing the quality checks puts the robot, carried
    /// forward by the estimate's motion since, if that solution is at most
    /// this old, seconds (0 = off): within three of its sigma plus 1 m. The
    /// wide window holds other stretches of the same street that fit the
    /// scan nearly as well (in Shinjuku Central Park one 22 m back did), and
    /// a float solution, though not trusted to take over, tells them apart.
    #[serde(default)]
    pub lidar_lost_search_gnss_check_s: f64,
    /// Errors of the measurements that last, by which
    /// [`HybridLocalizer::position_covariance_m2`] says how far off the estimate
    /// may be. The estimate itself does not depend on them (`None`: the EKF's
    /// own covariance is given, as if every measurement erred afresh).
    #[serde(default)]
    pub lasting_errors: Option<LastingErrors>,
}

fn map_correlation_m() -> f64 {
    10.0
}

fn infinite() -> f64 {
    f64::INFINITY
}

impl Default for HybridLocalizerConfig {
    fn default() -> Self {
        Self {
            // Heading comes from a gyro-grade yaw rate, so position fixes
            // should move position rather than bend the heading.
            ekf: EkfConfig {
                process_noise_position: 0.05,
                process_noise_yaw: 2.0e-5,
                initial_yaw_variance_rad2: 1.0e-3,
                ..EkfConfig::default()
            },
            amcl: AmclConfig::default(),
            min_satellites: 6,
            max_hdop: 2.5,
            max_horizontal_std_m: 4.0,
            max_excluded: 2,
            gate_chi_square: 9.21,
            min_gnss_variance_m2: 1.0,
            min_float_variance_m2: 0.25,
            min_fixed_variance_m2: 4.0e-4,
            heading_gate_sigma: 4.0,
            enter_gnss_epochs: 5,
            enter_gnss_min_kind: FixKind::Single,
            dead_reckoning_enter_min_kind: None,
            leave_gnss_epochs: 3,
            gate_reset_epochs: 150,
            gate_reset_min_std_m: 3.0,
            gnss_reanchor_fixes: 0,
            gnss_reanchor_spread_m: 0.5,
            gnss_reanchor_min_travel_m: 0.0,
            gnss_reanchor_min_departure_ratio: 0.0,
            gnss_reanchor_min_offset_m: 0.0,
            gnss_reanchor_check_while_lost: false,
            lidar_min_score: 0.35,
            lidar_init_min_score: 0.5,
            lidar_map_margin_m: 2.0,
            lidar_init_window_m: (0.5, 6.0),
            lidar_init_window_rad: (0.1, 0.6),
            lidar_lost_search_window_m: 0.0,
            lidar_max_low_scores: 20,
            lidar_position_variance_m2: 0.01,
            lidar_gate_chi_square: f64::INFINITY,
            lidar_anisotropic: false,
            lidar_max_variance_m2: 100.0,
            lidar_keeps_charge: false,
            lidar_drop_unmapped_returns: false,
            lidar_unmapped_distance_m: 1.0,
            lidar_unmapped_min_explained: 0,
            lidar_init_min_explained: 0,
            lidar_motion_check_scans: 0,
            gnss_error_sigma_m: 0.0,
            gnss_correlation_s: 0.0,
            lidar_map_sigma_m: 0.0,
            lidar_map_yaw_sigma_rad: 0.0,
            lidar_map_correlation_m: map_correlation_m(),
            lidar_yaw_variance_rad2: 0.0025,
            odometry_linear_variance: 0.0025,
            odometry_angular_variance: 1.0e-4,
            odometry_scale_calibration: false,
            gyro_bias_calibration: false,
            lidar_relocalize_yaw_gate_sigma: f64::INFINITY,
            lidar_lost_search_gnss_check_s: 0.0,
            lasting_errors: None,
        }
    }
}

/// A source change.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SourceTransition {
    /// Time of the change in seconds.
    pub time_s: f64,
    /// Previous source.
    pub from: LocalizationSource,
    /// New source.
    pub to: LocalizationSource,
}

/// Errors raised by the arbiter.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum HybridError {
    /// The EKF rejected an input.
    #[error(transparent)]
    Fusion(#[from] FusionError),
    /// The prior map or its likelihood field is invalid.
    #[error(transparent)]
    Map(#[from] GridError),
}

/// GNSS-outdoors / LiDAR-indoors localization arbiter.
#[derive(Clone, Debug)]
pub struct HybridLocalizer {
    config: HybridLocalizerConfig,
    ekf: EkfFusion,
    /// How far off the estimate may be (`lasting_errors`).
    claim: Option<PositionClaim>,
    map: OccupancyGrid,
    field: LikelihoodField,
    amcl: Option<Amcl>,
    lidar_search: bool,
    /// Relocalization scans in a row that found no match.
    failed_searches: usize,
    /// The latest RTK solution passing the quality checks: where it put the
    /// robot, its sigma, when, and the estimate then
    /// (`lidar_lost_search_gnss_check_s`).
    last_rtk: Option<(f64, f64, f64, f64, Pose2d)>,
    /// When a GNSS solution was last fused, seconds (`gnss_correlation_s`).
    last_gnss_s: f64,
    source: LocalizationSource,
    gnss_good_streak: usize,
    gnss_bad_streak: usize,
    gate_streak: usize,
    lidar_low_streak: usize,
    /// Consecutive scans whose preferred particle-filter match lay metres
    /// from the EKF.
    reanchor_streak: usize,
    /// Distance the wheels covered since the last fused point-cloud match,
    /// meters (`lidar_map_sigma_m`).
    travelled_since_match_m: f64,
    /// Signed distance the wheels covered since the last scan, meters.
    travelled_since_scan_m: f64,
    /// Per recent scan: the wheels' distance so far, and the matched
    /// position, if any.
    motion_history: std::collections::VecDeque<(f64, Option<(f64, f64)>)>,
    /// The wheels' distance since the start, meters.
    travelled_m: f64,
    /// Scans skipped since the matches locked (zero when not locked).
    motion_lock_scans: usize,
    /// Odometry-only pose, re-synced to the estimate when a run of rejected
    /// RTK fixes starts.
    dead_reckoned: Pose2d,
    /// Offsets of the current run of gate-rejected RTK fixed fixes from
    /// `dead_reckoned`, with their variances and where `dead_reckoned` was.
    rejected_offsets: Vec<(f64, f64, f64, (f64, f64))>,
    /// The estimate at the last RTK fixed fix that agreed with it (the
    /// initial pose before one does), carried along since by the wheels'
    /// travel in the estimate's heading
    /// (`gnss_reanchor_min_departure_ratio`).
    agreed_dead_reckoned: Pose2d,
    /// How far off `agreed_dead_reckoned` may be, meters: three sigma of
    /// the initial position until an RTK fixed fix agrees, then zero.
    agreed_slack_m: f64,
    /// The wheels' distance since that fix, meters.
    travelled_since_agreed_m: f64,
    /// Epochs the current run of rejected fixes has disagreed with the wheels
    /// while dead reckoning (`gnss_reanchor_check_while_lost`).
    doubted_run_epochs: usize,
    /// RTK showed the map wrong where LiDAR was in charge
    /// (`lidar_keeps_charge`): until a match agrees with the estimate again,
    /// a relocalizing match must agree too.
    lidar_distrusted: bool,
    last_amcl: Option<AmclUpdate>,
    transitions: Vec<SourceTransition>,
    /// Odometry integrated without the calibrated scale.
    raw_odometry: Pose2d,
    /// Where the estimate and `raw_odometry` were when the current
    /// odometry-scale sample started.
    scale_anchor: Option<(Pose2d, Pose2d)>,
    /// Weighted sums of the distances the estimate moved and the wheels
    /// covered over the odometry-scale samples, meters.
    scale_sums_m: (f64, f64),
    /// The calibrated odometry scale (1 until calibrated).
    odometry_scale: f64,
    /// Time since the start, seconds (the sum of prediction steps).
    elapsed_s: f64,
    /// When the current gyro-bias sample started: the time, the estimate's
    /// heading and `raw_odometry`'s.
    gyro_anchor: Option<(f64, f64, f64)>,
    /// Weighted sums of the gyro's heading change beyond the estimate's
    /// (rad) and of the time sampled (s).
    gyro_sums: (f64, f64),
    /// The calibrated gyro bias, rad/s (0 until calibrated).
    gyro_bias_rad_s: f64,
}

/// The position's part of the EKF's covariance, m².
fn position_block(ekf: &EkfFusion) -> [[f64; 2]; 2] {
    let c = ekf.covariance();
    [[c[0][0], c[0][1]], [c[1][0], c[1][1]]]
}

/// Where something other than the wheels puts the robot, and how surely.
#[derive(Clone, Copy)]
struct Held {
    pose: Pose2d,
    /// The larger per-axis position sigma, meters.
    sigma_m: f64,
    yaw_sigma_rad: f64,
}

impl HybridLocalizer {
    /// Creates an arbiter at a known initial pose, starting in GNSS mode.
    pub fn new(
        map: OccupancyGrid,
        initial_pose: Pose2d,
        config: HybridLocalizerConfig,
    ) -> Result<Self, HybridError> {
        let ekf = EkfFusion::with_initial_state(config.ekf, initial_pose, VelocityCommand2d::ZERO)?;
        let field = LikelihoodField::from_occupancy(&map, &config.amcl.likelihood)?;
        let claim = config
            .lasting_errors
            .map(|errors| PositionClaim::new(errors, position_block(&ekf)));
        Ok(Self {
            config,
            ekf,
            claim,
            map,
            field,
            amcl: None,
            lidar_search: false,
            failed_searches: 0,
            last_rtk: None,
            last_gnss_s: f64::NEG_INFINITY,
            source: LocalizationSource::Gnss,
            gnss_good_streak: 0,
            gnss_bad_streak: 0,
            gate_streak: 0,
            lidar_low_streak: 0,
            reanchor_streak: 0,
            travelled_since_match_m: 0.0,
            travelled_since_scan_m: 0.0,
            motion_history: std::collections::VecDeque::new(),
            travelled_m: 0.0,
            motion_lock_scans: 0,
            dead_reckoned: initial_pose,
            rejected_offsets: Vec::new(),
            agreed_dead_reckoned: initial_pose,
            agreed_slack_m: 3.0 * config.ekf.initial_position_variance_m2.sqrt(),
            travelled_since_agreed_m: 0.0,
            doubted_run_epochs: 0,
            lidar_distrusted: false,
            last_amcl: None,
            transitions: Vec::new(),
            raw_odometry: initial_pose,
            scale_anchor: None,
            scale_sums_m: (0.0, 0.0),
            odometry_scale: 1.0,
            elapsed_s: 0.0,
            gyro_anchor: None,
            gyro_sums: (0.0, 0.0),
            gyro_bias_rad_s: 0.0,
        })
    }

    /// Fused pose.
    pub fn pose(&self) -> Pose2d {
        self.ekf.pose()
    }

    /// The underlying EKF.
    pub fn ekf(&self) -> &EkfFusion {
        &self.ekf
    }

    /// How far off the fused position may be: its covariance, m², allowing for
    /// errors that last where `lasting_errors` says how, else the EKF's.
    pub fn position_covariance_m2(&self) -> [[f64; 2]; 2] {
        self.claim
            .as_ref()
            .map_or_else(|| position_block(&self.ekf), PositionClaim::position_m2)
    }

    /// Fuses a position into the EKF and into the claim.
    fn fuse_position(
        &mut self,
        (x_m, y_m): (f64, f64),
        covariance_m2: [[f64; 2]; 2],
        by: FusedPosition,
    ) -> Result<(), FusionError> {
        let before = position_block(&self.ekf);
        self.ekf
            .update_position_covariance(x_m, y_m, covariance_m2)?;
        if let Some(claim) = &mut self.claim {
            claim.fused(position_gain(before, covariance_m2), by);
        }
        Ok(())
    }

    /// Starts the EKF over at `pose`, as `by` measured it.
    fn restart_at(
        &mut self,
        pose: Pose2d,
        config: EkfConfig,
        by: FusedPosition,
    ) -> Result<(), FusionError> {
        self.ekf = EkfFusion::with_initial_state(config, pose, self.ekf.velocity())?;
        if let Some(claim) = &mut self.claim {
            claim.fused([[1.0, 0.0], [0.0, 1.0]], by);
        }
        Ok(())
    }

    /// Current source.
    pub fn source(&self) -> LocalizationSource {
        self.source
    }

    /// The running particle filter, in LiDAR mode.
    pub fn amcl(&self) -> Option<&Amcl> {
        self.amcl.as_ref()
    }

    /// The most recent AMCL update.
    pub fn last_amcl_update(&self) -> Option<AmclUpdate> {
        self.last_amcl
    }

    /// Every source change so far.
    pub fn transitions(&self) -> &[SourceTransition] {
        &self.transitions
    }

    /// The odometry scale applied to forward velocities: 1 unless
    /// [`HybridLocalizerConfig::odometry_scale_calibration`] has calibrated
    /// it.
    pub fn odometry_scale(&self) -> f64 {
        self.odometry_scale
    }

    /// The gyro bias subtracted from yaw rates, rad/s: 0 unless
    /// [`HybridLocalizerConfig::gyro_bias_calibration`] has calibrated it.
    pub fn gyro_bias_rad_s(&self) -> f64 {
        self.gyro_bias_rad_s
    }

    /// Whether the prior map covers a pose.
    pub fn map_covers(&self, pose: Pose2d) -> bool {
        self.map
            .world_to_grid(Vec3::new(pose.x_m, pose.y_m, 0.0))
            .is_some()
    }

    /// Predicts by `dt_s` and fuses a wheel-odometry velocity.
    pub fn predict(
        &mut self,
        dt_s: f64,
        linear_m_s: f64,
        angular_rad_s: f64,
    ) -> Result<(), HybridError> {
        if linear_m_s.is_finite() && angular_rad_s.is_finite() && dt_s.is_finite() {
            self.raw_odometry = self.raw_odometry.compose(Pose2d::new(
                linear_m_s * dt_s,
                0.0,
                angular_rad_s * dt_s,
            ));
        }
        if dt_s.is_finite() {
            self.elapsed_s += dt_s;
        }
        let linear_m_s = linear_m_s * self.odometry_scale;
        let angular_rad_s = angular_rad_s - self.gyro_bias_rad_s;
        let before = position_block(&self.ekf);
        self.ekf.predict(dt_s)?;
        if linear_m_s.is_finite() && dt_s.is_finite() {
            self.travelled_since_agreed_m += (linear_m_s * dt_s).abs();
            self.travelled_since_scan_m += linear_m_s * dt_s;
            self.travelled_since_match_m += (linear_m_s * dt_s).abs();
        }
        if linear_m_s.is_finite() && angular_rad_s.is_finite() && dt_s.is_finite() {
            let step = Pose2d::new(linear_m_s * dt_s, 0.0, angular_rad_s * dt_s);
            self.dead_reckoned = self.dead_reckoned.compose(step);
            // Along the estimate's heading: over minutes at red lights the
            // gyro's drift would put the wheels a metre off within a few
            // steps, and a map moved sideways keeps its heading.
            self.agreed_dead_reckoned = Pose2d {
                yaw_rad: self.ekf.pose().yaw_rad,
                ..self.agreed_dead_reckoned
            }
            .compose(step);
        }
        self.ekf.update_odometry(
            linear_m_s,
            angular_rad_s,
            self.config.odometry_linear_variance,
            self.config.odometry_angular_variance,
        )?;
        if let Some(claim) = &mut self.claim {
            let after = position_block(&self.ekf);
            let growth =
                std::array::from_fn(|i| std::array::from_fn(|j| after[i][j] - before[i][j]));
            claim.predict(dt_s, (linear_m_s * dt_s).abs(), growth);
        }
        Ok(())
    }

    /// Processes one GNSS epoch (`None` when the receiver reported no fix).
    pub fn update_gnss(
        &mut self,
        fix: Option<&AbsolutePositionFix>,
        time_s: f64,
    ) -> Result<GnssDecision, HybridError> {
        let (decision, gate_reset) = self.judge_gnss(fix);
        if let Some(fix) = fix.filter(|f| {
            f.kind >= FixKind::Float
                && !matches!(
                    decision,
                    GnssDecision::RejectedQuality | GnssDecision::Missing
                )
        }) {
            let sigma_m = self.gnss_variance_m2(fix).sqrt();
            self.last_rtk = Some((fix.x_m, fix.y_m, sigma_m, time_s, self.ekf.pose()));
        }
        if let Some(fix) = fix {
            if self.reanchor_on_rejected_fixes(fix, decision, time_s)? {
                return Ok(GnssDecision::RejectedGate);
            }
        }
        let healthy = matches!(decision, GnssDecision::Fused);
        if let (true, Some(fix)) = (gate_reset && self.source != LocalizationSource::Gnss, fix) {
            // The estimate is wrong, not the fix: re-anchor it there, or the
            // next fixes would fail the gate again and GNSS could never
            // collect the consecutive fixes it needs to take over.
            self.fuse_gnss(fix, 1.0)?;
        }
        if healthy {
            let min_kind = match self.config.dead_reckoning_enter_min_kind {
                Some(kind) if self.source == LocalizationSource::DeadReckoning => {
                    kind.min(self.config.enter_gnss_min_kind)
                }
                _ => self.config.enter_gnss_min_kind,
            };
            let qualifies = fix.is_some_and(|f| f.kind >= min_kind);
            self.gnss_good_streak = if qualifies {
                self.gnss_good_streak + 1
            } else {
                0
            };
            self.gnss_bad_streak = 0;
        } else {
            self.gnss_good_streak = 0;
            self.gnss_bad_streak += 1;
        }

        match self.source {
            LocalizationSource::Gnss if self.gnss_bad_streak >= self.config.leave_gnss_epochs => {
                self.switch(LocalizationSource::DeadReckoning, time_s);
                self.lidar_search = true;
                self.failed_searches = 0;
            }
            LocalizationSource::Lidar if self.config.lidar_keeps_charge => {}
            LocalizationSource::Lidar | LocalizationSource::DeadReckoning
                if self.gnss_good_streak >= self.config.enter_gnss_epochs =>
            {
                self.amcl = None;
                self.lidar_search = false;
                self.switch(LocalizationSource::Gnss, time_s);
            }
            _ => {}
        }

        if !healthy {
            return Ok(decision);
        }
        let fix = fix.ok_or(HybridError::Fusion(FusionError::NonFiniteInput))?;
        let corrects_lidar = self.config.lidar_keeps_charge
            && self.source == LocalizationSource::Lidar
            && fix.kind >= self.config.enter_gnss_min_kind;
        // Otherwise only fuse once GNSS is in charge: isolated
        // healthy-looking fixes in a degraded stretch are often NLOS-biased.
        if self.source != LocalizationSource::Gnss && !corrects_lidar {
            return Ok(GnssDecision::Healthy);
        }
        // Fixes per independent sample of their error.
        let since = (time_s - self.last_gnss_s).max(GNSS_MIN_PERIOD_S);
        let repeats = (self.config.gnss_correlation_s / since).max(1.0);
        self.last_gnss_s = time_s;
        self.fuse_gnss(fix, repeats)?;
        if fix.kind == FixKind::Fixed {
            self.agreed_dead_reckoned = self.ekf.pose();
            self.agreed_slack_m = 0.0;
            self.travelled_since_agreed_m = 0.0;
        }
        self.sample_estimate_calibration();
        Ok(GnssDecision::Fused)
    }

    /// Fuses a moving-baseline heading while GNSS is in charge; returns
    /// whether it was fused. Headings off the estimate by more than
    /// `heading_gate_sigma` combined sigmas are rejected.
    pub fn update_gnss_heading(
        &mut self,
        heading: &AbsoluteHeadingFix,
    ) -> Result<bool, HybridError> {
        if self.source != LocalizationSource::Gnss
            || !heading.yaw_rad.is_finite()
            || heading.yaw_std_rad.is_nan()
            || heading.yaw_std_rad <= 0.0
        {
            return Ok(false);
        }
        let variance = heading.yaw_std_rad * heading.yaw_std_rad;
        let innovation = rne_nav::wrap_angle(heading.yaw_rad - self.ekf.pose().yaw_rad);
        let sigma = (self.ekf.covariance()[2][2] + variance).sqrt();
        if innovation.abs() > self.config.heading_gate_sigma * sigma {
            return Ok(false);
        }
        self.ekf.update_yaw(heading.yaw_rad, variance)?;
        Ok(true)
    }

    /// Processes one LiDAR scan: relocalizes in the map after a GNSS
    /// hand-over, then tracks with AMCL refined by a local scan match.
    ///
    /// Returns the AMCL update when the particle filter ran.
    pub fn update_lidar(
        &mut self,
        scan: &LaserScan2d,
        odom_pose: Pose2d,
        sensor_from_base: Pose2d,
        time_s: f64,
    ) -> Result<Option<AmclUpdate>, HybridError> {
        if self.amcl.is_none() {
            if self.lidar_search
                && self.source == LocalizationSource::DeadReckoning
                && self.map_covers(self.pose())
            {
                self.relocalize(scan, odom_pose, sensor_from_base, time_s)?;
            }
            return Ok(None);
        }
        let filtered = if self.config.lidar_drop_unmapped_returns {
            self.without_unmapped_returns(
                scan,
                self.ekf.pose().compose(sensor_from_base),
                self.config.lidar_unmapped_min_explained,
            )
        } else {
            None
        };
        let scan = filtered.as_ref().unwrap_or(scan);
        let Some(amcl) = self.amcl.as_mut() else {
            return Ok(None);
        };
        let update = amcl.update(scan, odom_pose, sensor_from_base);
        self.last_amcl = Some(update);
        // Refine with a local scan match seeded by the odometry-predicted EKF
        // pose (already corrected by earlier scans); if that fails, seed it
        // with the particle filter's estimate, which can recover a larger
        // error but has drifted more on its own.
        let points = scan_points_2d(scan, self.config.amcl.max_beams);
        // Degeneracy-aware tracking searches a wider window, so the particle
        // filter's seed can reach the pose even when it is off by a metre.
        let matcher = ScanMatcher::new(if self.config.lidar_anisotropic {
            ScanMatchConfig {
                linear_window_m: 1.0,
                linear_samples: 9,
                levels: 4,
                ..ScanMatchConfig::default()
            }
        } else {
            ScanMatchConfig::default()
        });
        let min_score = self.config.lidar_min_score;
        let anisotropic = self.config.lidar_anisotropic;
        let mut candidates = [self.ekf.pose(), update.estimate].into_iter().map(|seed| {
            matcher
                .match_scan(&self.field, &points, sensor_from_base, seed)
                .filter(|matched| matched.score >= min_score)
        });
        let refined = if anisotropic {
            // A local match seeded by the EKF can lock onto a nearby score
            // peak (facade steps repeat along a street) and hold the estimate
            // back; the particle filter integrates the scans over time. Use
            // its match unless it fits clearly worse.
            let ekf_match = candidates.next().flatten();
            let amcl_match = candidates.next().flatten();
            match (ekf_match, amcl_match) {
                (Some(e), Some(a)) if a.score + LIDAR_SEED_SCORE_MARGIN >= e.score => {
                    Some((a, true))
                }
                (Some(e), _) => Some((e, false)),
                (None, a) => a.map(|a| (a, true)),
            }
        } else {
            candidates.flatten().next().map(|m| (m, false))
        };
        // With a finite gate, a match that disagrees with the EKF beyond it
        // (a parked car taken for a wall, a scan sliding along a facade)
        // counts as a poor score instead of dragging the estimate.
        let refined = refined
            .map(|(mut matched, from_particles)| {
                let covariance = self.match_covariance(&points, sensor_from_base, matched.pose);
                // The particle filter has integrated the scans along the
                // corridor; only a local match's degenerate direction is
                // meaningless.
                if !from_particles {
                    matched.pose = self.drop_degenerate_innovation(matched.pose, covariance);
                }
                (matched, covariance, from_particles)
            })
            .filter(|(matched, covariance, _)| {
                self.ekf.position_mahalanobis_squared_covariance(
                    matched.pose.x_m,
                    matched.pose.y_m,
                    *covariance,
                ) <= self.config.lidar_gate_chi_square
            });
        if self.matches_hold_the_robot_back(refined.as_ref().map(|(m, _, _)| m.pose)) {
            // Neither fused nor counted as a poor match: odometry carries the
            // estimate until the matches follow the robot again.
            return Ok(Some(update));
        }
        match refined {
            Some((matched, covariance, from_particles)) => {
                self.lidar_low_streak = 0;
                let estimate = self.ekf.pose();
                let apart = |p: Pose2d| (p.x_m - estimate.x_m).hypot(p.y_m - estimate.y_m);
                if from_particles && apart(matched.pose) > LIDAR_REANCHOR_M {
                    // The EKF and the particle filter disagree by metres;
                    // when the particle filter keeps explaining the scans at
                    // least as well, the EKF has lost it (typically along a
                    // corridor, where single scans cannot pull it):
                    // re-anchor it there.
                    self.reanchor_streak += 1;
                    if self.reanchor_streak >= LIDAR_REANCHOR_SCANS {
                        let variance = self.config.ekf.initial_position_variance_m2;
                        let by = FusedPosition::Match {
                            noise_m2: [[variance, 0.0], [0.0, variance]],
                            walls_m2: [0.0; 2],
                            tracked: false,
                        };
                        self.restart_at(matched.pose, self.config.ekf, by)?;
                        self.reanchor_streak = 0;
                    } else {
                        // Not yet: fuse nothing from this scan.
                        return Ok(Some(update));
                    }
                } else {
                    self.reanchor_streak = 0;
                    if anisotropic && !from_particles && apart(update.estimate) > LIDAR_REANCHOR_M {
                        // The particle filter wandered off while the EKF's
                        // match explains the scan better: re-seed it.
                        let config = AmclConfig {
                            initial_translation_std_m: 0.15,
                            initial_rotation_std_rad: 0.05,
                            ..self.config.amcl
                        };
                        let mut amcl = Amcl::new(&self.map, matched.pose, config)?;
                        amcl.update(scan, odom_pose, sensor_from_base);
                        self.amcl = Some(amcl);
                    }
                }
                self.fuse_lidar_pose(matched.pose, covariance)?;
            }
            None => self.lidar_low_streak += 1,
        }
        if self.lidar_low_streak >= self.config.lidar_max_low_scores
            || !self.map_covers(self.pose())
        {
            self.amcl = None;
            self.switch(LocalizationSource::DeadReckoning, time_s);
        }
        Ok(Some(update))
    }

    /// The scan without the returns the map cannot explain with the sensor at
    /// this pose (see `lidar_drop_unmapped_returns`); `None` when nothing is
    /// dropped or too much would be. More than half may go only if
    /// `min_explained` (unless zero) are left that the map explains (see
    /// `lidar_unmapped_min_explained`).
    fn without_unmapped_returns(
        &self,
        scan: &LaserScan2d,
        sensor: Pose2d,
        min_explained: usize,
    ) -> Option<LaserScan2d> {
        // The field is exp(-d²/2σ²) within its reach and zero beyond.
        let likelihood = self.config.amcl.likelihood;
        let distance = self.config.lidar_unmapped_distance_m;
        let threshold = if distance >= likelihood.max_distance_m {
            0.0
        } else {
            (-(distance * distance) / (2.0 * likelihood.sigma_m * likelihood.sigma_m)).exp()
        };
        let mut filtered = scan.clone();
        let (mut valid, mut dropped, mut beyond) = (0_usize, 0_usize, 0_usize);
        for (index, range) in filtered.ranges_m.iter_mut().enumerate() {
            if !(range.is_finite() && *range >= scan.range_min_m && *range <= scan.range_max_m) {
                continue;
            }
            valid += 1;
            let angle = scan.angle_min_rad + scan.angle_increment_rad * index as f64;
            let end =
                sensor.transform_point(Vec3::new(angle.cos() * *range, angle.sin() * *range, 0.0));
            let free = self
                .map
                .world_to_grid(end)
                .and_then(|coord| self.map.probability(coord))
                .is_some_and(|p| p < 0.5);
            if self.field.score(end) > threshold {
                continue;
            }
            if free {
                *range = f64::INFINITY;
                dropped += 1;
            } else {
                beyond += 1;
            }
        }
        let hidden = min_explained > 0
            && valid - dropped - beyond >= min_explained
            && beyond as f64 <= LIDAR_MAX_BEYOND_SHARE * valid as f64;
        (dropped > 0 && (2 * dropped <= valid || hidden)).then_some(filtered)
    }

    /// Tracks runs of gate-rejected RTK fixed fixes (see
    /// `gnss_reanchor_fixes`); returns whether the estimate was re-anchored.
    fn reanchor_on_rejected_fixes(
        &mut self,
        fix: &AbsolutePositionFix,
        decision: GnssDecision,
        time_s: f64,
    ) -> Result<bool, HybridError> {
        let needed = self.config.gnss_reanchor_fixes;
        if needed == 0 {
            return Ok(false);
        }
        let lost = self.source == LocalizationSource::DeadReckoning;
        match (decision, fix.kind) {
            (GnssDecision::RejectedGate, FixKind::Fixed) => {}
            (GnssDecision::RejectedGate, FixKind::Float) if lost => {}
            // Other rejections neither confirm nor break a run.
            (GnssDecision::RejectedGate | GnssDecision::RejectedQuality, _) => return Ok(false),
            // Nor does a float that passes the gate while the robot is not
            // lost: it agrees with the estimate only to within its own
            // metres, so it cannot outvote fixed solutions that disagree.
            (_, FixKind::Float) if !lost => return Ok(false),
            _ => {
                self.rejected_offsets.clear();
                self.doubted_run_epochs = 0;
                return Ok(false);
            }
        }
        if self.rejected_offsets.is_empty() {
            self.dead_reckoned = self.ekf.pose();
        }
        let origin = self.dead_reckoned;
        self.rejected_offsets.push((
            fix.x_m - origin.x_m,
            fix.y_m - origin.y_m,
            self.gnss_variance_m2(fix),
            (origin.x_m, origin.y_m),
        ));
        if self.rejected_offsets.len() > needed {
            self.rejected_offsets.remove(0);
        }
        if self.rejected_offsets.len() < needed {
            return Ok(false);
        }
        let n = needed as f64;
        let (mx, my) = self
            .rejected_offsets
            .iter()
            .fold((0.0, 0.0), |(a, b), (x, y, _, _)| (a + x / n, b + y / n));
        let spread = self
            .rejected_offsets
            .iter()
            .map(|(x, y, _, _)| (x - mx).hypot(y - my))
            .fold(0.0, f64::max);
        // Handing charge from LiDAR to GNSS, the fixes' own variance:
        // a loose estimate would let the next (wrong) match back in.
        let lidar_in_charge = self.source == LocalizationSource::Lidar;
        let map_is_wrong = self.config.lidar_keeps_charge && lidar_in_charge;
        let floor = if map_is_wrong {
            0.0
        } else {
            self.config.ekf.initial_position_variance_m2
        };
        let variance_m2 = self
            .rejected_offsets
            .iter()
            .map(|(_, _, v, _)| *v)
            .fold(floor, f64::max);
        let travelled = match (self.rejected_offsets.first(), self.rejected_offsets.last()) {
            (Some(first), Some(last)) => (last.3 .0 - first.3 .0).hypot(last.3 .1 - first.3 .1),
            _ => 0.0,
        };
        if spread > self.config.gnss_reanchor_spread_m
            || travelled < self.config.gnss_reanchor_min_travel_m
        {
            self.doubted_run_epochs = 0;
            return Ok(false);
        }
        let offset = mx.hypot(my);
        // How far the fixes sit from where the wheels put the robot: near
        // zero where the map moved the estimate, the whole offset where the
        // fixes jumped while the estimate followed the wheels.
        let agreed = self.agreed_dead_reckoned;
        let from_wheels = ((origin.x_m + mx - agreed.x_m).hypot(origin.y_m + my - agreed.y_m)
            - self.agreed_slack_m)
            .max(0.0);
        let ratio = self.config.gnss_reanchor_min_departure_ratio;
        if lidar_in_charge
            && ((ratio > 0.0 && offset - from_wheels < ratio * offset)
                || offset < self.config.gnss_reanchor_min_offset_m)
        {
            // The estimate followed the wheels and the fixes jumped: RTK
            // fixed wrongly, the map is right. Start over.
            self.rejected_offsets.clear();
            return Ok(false);
        }
        if lost && self.config.gnss_reanchor_check_while_lost && ratio > 0.0 {
            let drift_m = WHEEL_DRIFT_SHARE * self.travelled_since_agreed_m;
            if offset - (from_wheels - drift_m).max(0.0) < ratio * offset {
                // Neither the estimate nor the wheels are anywhere near:
                // only a run that lasts is believed.
                self.doubted_run_epochs += 1;
                if self.doubted_run_epochs < self.config.gate_reset_epochs {
                    return Ok(false);
                }
            }
        }
        let pose = Pose2d::new(origin.x_m + mx, origin.y_m + my, self.ekf.pose().yaw_rad);
        let ekf = EkfConfig {
            initial_position_variance_m2: variance_m2,
            ..self.config.ekf
        };
        self.restart_at(pose, ekf, FusedPosition::Gnss { variance_m2 })?;
        self.rejected_offsets.clear();
        self.doubted_run_epochs = 0;
        self.gate_streak = 0;
        // The particle filter followed the old placement; search the map
        // again around the new one.
        if map_is_wrong {
            // RTK says the map is wrong here: GNSS holds the robot until a
            // match agrees with it again.
            self.lidar_search = false;
            self.lidar_distrusted = true;
            self.switch(LocalizationSource::Gnss, time_s);
        } else if self.amcl.take().is_some() || self.source == LocalizationSource::DeadReckoning {
            self.lidar_search = true;
            self.failed_searches = 0;
            self.switch(LocalizationSource::DeadReckoning, time_s);
        }
        Ok(true)
    }

    /// Records this scan's travel and matched position (see
    /// `lidar_motion_check_scans`); returns whether this match is not to be
    /// fused because the matches stay put while the wheels move.
    fn matches_hold_the_robot_back(&mut self, matched: Option<Pose2d>) -> bool {
        self.travelled_m += std::mem::take(&mut self.travelled_since_scan_m);
        let window = self.config.lidar_motion_check_scans;
        if window == 0 {
            return false;
        }
        self.motion_history
            .push_back((self.travelled_m, matched.map(|m| (m.x_m, m.y_m))));
        while self.motion_history.len() > window {
            self.motion_history.pop_front();
        }
        let estimate = self.ekf.pose();
        let (sin, cos) = estimate.yaw_rad.sin_cos();
        let locked = self.matches_stay_put(sin, cos);
        if self.motion_lock_scans == 0 {
            if locked {
                self.motion_lock_scans = 1;
            }
            return locked;
        }
        let agrees = matched.is_some_and(|m| {
            ((m.x_m - estimate.x_m) * cos + (m.y_m - estimate.y_m) * sin).abs()
                <= LIDAR_LOCK_RELEASE_M
        });
        if (agrees && !locked) || self.motion_lock_scans >= 3 * window {
            self.motion_lock_scans = 0;
            self.motion_history.clear();
            return false;
        }
        self.motion_lock_scans += 1;
        true
    }

    /// Whether the matched positions in the window advanced by less than
    /// half the wheels' travel, along the heading `(cos, sin)`.
    fn matches_stay_put(&self, sin: f64, cos: f64) -> bool {
        let matches = || {
            self.motion_history
                .iter()
                .filter_map(|(d, p)| p.map(|p| (*d, p)))
        };
        let (Some((d0, p0)), Some((d1, p1))) = (matches().next(), matches().next_back()) else {
            return false;
        };
        let travel = d1 - d0;
        if travel.abs() < LIDAR_LOCK_MIN_TRAVEL_M {
            return false;
        }
        let progress = (p1.0 - p0.0) * cos + (p1.1 - p0.1) * sin;
        progress * travel.signum() < 0.5 * travel.abs()
    }

    /// Processes a 3D LiDAR scan's match in a point-cloud map (or `None`
    /// when the scan did not match), in place of [`Self::update_lidar`]:
    /// the caller matches the scan, from [`Self::pose`] while tracking and
    /// over [`Self::lidar_search_window_m`] while searching. A match while
    /// searching relocalizes the robot and starts LiDAR mode; while
    /// tracking, matches pass `lidar_gate_chi_square` (against their own
    /// covariance) and `lidar_motion_check_scans` before they are fused, and
    /// `lidar_max_low_scores` consecutive scans without one end LiDAR mode.
    pub fn update_lidar_match(
        &mut self,
        matched: Option<&PointCloudMatch>,
        time_s: f64,
    ) -> Result<(), HybridError> {
        if self.source != LocalizationSource::Lidar {
            if let Some(m) = matched {
                let agrees = || {
                    self.ekf.position_mahalanobis_squared_covariance(
                        m.pose.x_m,
                        m.pose.y_m,
                        self.with_map_error(m, 1.0).0,
                    ) <= LIDAR_HANDOVER_CHI_SQUARE
                };
                let heading_agrees = || {
                    let innovation = rne_nav::wrap_angle(m.pose.yaw_rad - self.ekf.pose().yaw_rad);
                    let sigma = (self.ekf.covariance()[2][2] + m.yaw_variance_rad2).sqrt();
                    innovation.abs() <= self.config.lidar_relocalize_yaw_gate_sigma * sigma
                };
                let searching = self.lidar_search
                    && self.source == LocalizationSource::DeadReckoning
                    && (!self.lidar_distrusted || agrees())
                    && heading_agrees();
                let certain = {
                    let c = self.ekf.covariance();
                    (c[0][0] + c[1][1]).sqrt() <= LIDAR_HANDOVER_MAX_SIGMA_M
                };
                let takes_over = self.config.lidar_keeps_charge
                    && self.source == LocalizationSource::Gnss
                    && certain
                    && agrees();
                if (searching || takes_over) && self.map_covers(self.pose()) {
                    self.lidar_distrusted = false;
                    self.fuse_point_cloud_match(m)?;
                    self.lidar_low_streak = 0;
                    self.motion_history.clear();
                    self.motion_lock_scans = 0;
                    self.switch(LocalizationSource::Lidar, time_s);
                }
            }
            return Ok(());
        }
        let gated = matched.filter(|m| {
            self.ekf.position_mahalanobis_squared_covariance(
                m.pose.x_m,
                m.pose.y_m,
                self.with_map_error(m, 1.0).0,
            ) <= self.config.lidar_gate_chi_square
        });
        if self.matches_hold_the_robot_back(gated.map(|m| m.pose)) {
            return Ok(());
        }
        match gated {
            Some(m) => {
                self.lidar_low_streak = 0;
                self.fuse_point_cloud_match(m)?;
            }
            None => self.lidar_low_streak += 1,
        }
        if self.lidar_low_streak >= self.config.lidar_max_low_scores
            || !self.map_covers(self.pose())
        {
            self.switch(LocalizationSource::DeadReckoning, time_s);
            self.lidar_search = true;
            self.failed_searches = 0;
        }
        Ok(())
    }

    /// Half-width of the area a relocalizing match should search, meters:
    /// three sigma of the estimate, within `lidar_init_window_m`.
    pub fn lidar_search_window_m(&self) -> f64 {
        let covariance = self.ekf.covariance();
        let (min_m, max_m) = self.config.lidar_init_window_m;
        (3.0 * covariance[0][0].max(covariance[1][1]).sqrt()).clamp(min_m, max_m)
    }

    /// A match's position covariance and yaw variance with the map's error
    /// (`lidar_map_sigma_m`), its variance times `repeats`.
    fn with_map_error(&self, m: &PointCloudMatch, repeats: f64) -> ([[f64; 2]; 2], f64) {
        let variance = |sigma: f64| repeats * sigma * sigma;
        let mut position = m.position_covariance_m2;
        position[0][0] += variance(self.config.lidar_map_sigma_m);
        position[1][1] += variance(self.config.lidar_map_sigma_m);
        let mut yaw = m.yaw_variance_rad2 + variance(self.config.lidar_map_yaw_sigma_rad);
        if let Some(e) = m.map_error.filter(|_| self.config.lidar_map_sigma_m > 0.0) {
            for (sum, own) in position.iter_mut().zip(e.position_covariance_m2) {
                sum[0] += repeats * own[0];
                sum[1] += repeats * own[1];
            }
            yaw += repeats * e.yaw_variance_rad2;
        }
        (position, yaw)
    }

    fn fuse_point_cloud_match(&mut self, m: &PointCloudMatch) -> Result<(), FusionError> {
        // Scans per independent sample of the map's error.
        let repeats = (self.config.lidar_map_correlation_m
            / self.travelled_since_match_m.max(LIDAR_MAP_MIN_TRAVEL_M))
        .max(1.0);
        let (position, yaw) = self.with_map_error(m, repeats);
        self.travelled_since_match_m = 0.0;
        let walls = m.map_error.filter(|_| self.config.lidar_map_sigma_m > 0.0);
        let by = FusedPosition::Match {
            noise_m2: m.position_covariance_m2,
            walls_m2: walls.map_or([0.0; 2], |e| {
                let [[a, _], [_, d]] = e.position_covariance_m2;
                [a, d]
            }),
            tracked: self.source == LocalizationSource::Lidar,
        };
        self.fuse_position((m.pose.x_m, m.pose.y_m), position, by)?;
        self.ekf.update_yaw(m.pose.yaw_rad, yaw)?;
        if self.config.lidar_map_sigma_m > 0.0 {
            let [[a, _], [_, d]] = m.position_covariance_m2;
            self.sample_odometry_calibration(Held {
                pose: m.pose,
                sigma_m: a.max(d).sqrt(),
                yaw_sigma_rad: m.yaw_variance_rad2.sqrt(),
            });
        } else {
            self.sample_estimate_calibration();
        }
        Ok(())
    }

    /// Calibrates the wheels against the estimate after an absolute update
    /// (not with `lidar_map_sigma_m`: such an estimate follows the wheels
    /// between the map's errors, so the matches themselves are used).
    fn sample_estimate_calibration(&mut self) {
        if self.config.lidar_map_sigma_m > 0.0 {
            return;
        }
        let covariance = self.ekf.covariance();
        self.sample_odometry_calibration(Held {
            pose: self.ekf.pose(),
            sigma_m: covariance[0][0].max(covariance[1][1]).sqrt(),
            yaw_sigma_rad: covariance[2][2].sqrt(),
        });
    }

    /// Closes an odometry-scale sample once the wheels have covered
    /// `ODOMETRY_SCALE_SEGMENT_M` since it started, and starts the next one,
    /// if the robot is held tightly now. A loose hold drops the open sample:
    /// along a tunnel the estimate follows the wheels, and comparing them
    /// with themselves would teach nothing.
    fn sample_odometry_calibration(&mut self, held: Held) {
        self.sample_odometry_scale(held);
        self.sample_gyro_bias(held);
    }

    /// After an absolute update: closes a gyro-bias sample once
    /// `GYRO_BIAS_SEGMENT_S` have passed since it started, and starts the
    /// next one, if the estimate's heading and position are held tightly now;
    /// a loose estimate drops the open sample.
    fn sample_gyro_bias(&mut self, at: Held) {
        if !self.config.gyro_bias_calibration {
            return;
        }
        let held =
            at.sigma_m <= ODOMETRY_SCALE_MAX_SIGMA_M && at.yaw_sigma_rad <= GYRO_BIAS_MAX_SIGMA_RAD;
        let now = (self.elapsed_s, at.pose.yaw_rad, self.raw_odometry.yaw_rad);
        if !held {
            self.gyro_anchor = None;
            return;
        }
        let Some((t0, yaw0, raw0)) = self.gyro_anchor else {
            self.gyro_anchor = Some(now);
            return;
        };
        let dt_s = now.0 - t0;
        if dt_s < GYRO_BIAS_SEGMENT_S {
            return;
        }
        self.gyro_anchor = Some(now);
        // The gyro's heading change is raw, so its excess over the
        // estimate's is the whole bias, not what is left of it.
        let excess_rad = rne_nav::wrap_angle((now.2 - raw0) - (now.1 - yaw0));
        if (excess_rad / dt_s).abs() > GYRO_BIAS_MAX_RAD_S {
            return;
        }
        let keep = (-dt_s / GYRO_BIAS_MEMORY_S).exp();
        let (excess_sum, time_sum) = self.gyro_sums;
        let (excess_sum, time_sum) = (keep * excess_sum + excess_rad, keep * time_sum + dt_s);
        self.gyro_sums = (excess_sum, time_sum);
        // The weighted sum stays a little below the time sampled.
        if time_sum >= 0.9 * GYRO_BIAS_MIN_TIME_S {
            self.gyro_bias_rad_s = excess_sum / time_sum;
        }
    }

    fn sample_odometry_scale(&mut self, at: Held) {
        if !self.config.odometry_scale_calibration {
            return;
        }
        let held = at.sigma_m <= ODOMETRY_SCALE_MAX_SIGMA_M;
        let (pose, raw) = (at.pose, self.raw_odometry);
        if !held {
            self.scale_anchor = None;
            return;
        }
        let Some((anchor_pose, anchor_raw)) = self.scale_anchor else {
            self.scale_anchor = Some((pose, raw));
            return;
        };
        let wheels_m = (raw.x_m - anchor_raw.x_m).hypot(raw.y_m - anchor_raw.y_m);
        if wheels_m < ODOMETRY_SCALE_SEGMENT_M {
            return;
        }
        let moved_m = (pose.x_m - anchor_pose.x_m).hypot(pose.y_m - anchor_pose.y_m);
        self.scale_anchor = Some((pose, raw));
        // A sample that disagrees with the wheels by more than any wheel
        // could (the estimate jumped: a re-anchor, a relocalization) is
        // dropped rather than clamped.
        if (moved_m / wheels_m - 1.0).abs() > ODOMETRY_SCALE_MAX_DEVIATION {
            return;
        }
        let keep = (-wheels_m / ODOMETRY_SCALE_MEMORY_M).exp();
        let (moved_sum, wheels_sum) = self.scale_sums_m;
        let (moved_sum, wheels_sum) = (keep * moved_sum + moved_m, keep * wheels_sum + wheels_m);
        self.scale_sums_m = (moved_sum, wheels_sum);
        // The weighted sum stays a little below the distance sampled.
        if wheels_sum >= 0.9 * ODOMETRY_SCALE_MIN_DISTANCE_M {
            self.odometry_scale = moved_sum / wheels_sum;
        }
    }

    /// Whether the arbiter is searching the map for a LiDAR relocalization.
    pub fn lidar_searching(&self) -> bool {
        self.lidar_search && self.amcl.is_none()
    }

    fn relocalize(
        &mut self,
        scan: &LaserScan2d,
        odom_pose: Pose2d,
        sensor_from_base: Pose2d,
        time_s: f64,
    ) -> Result<(), HybridError> {
        let covariance = self.ekf.covariance();
        let (min_m, max_m) = self.config.lidar_init_window_m;
        let (min_rad, max_rad) = self.config.lidar_init_window_rad;
        let mut window_m =
            (3.0 * covariance[0][0].max(covariance[1][1]).sqrt()).clamp(min_m, max_m);
        let window_rad = (3.0 * covariance[2][2].sqrt()).clamp(min_rad, max_rad);
        // About 0.25 m and 0.03 rad between coarse samples, then refine; a
        // lost robot's wide search steps 0.5 m.
        let mut step_m = 0.25;
        let lost = self.config.lidar_lost_search_window_m > window_m
            && self.failed_searches >= LOST_SEARCH_AFTER_ATTEMPTS
            && self
                .failed_searches
                .is_multiple_of(LOST_SEARCH_EVERY_ATTEMPTS);
        if lost {
            window_m = self.config.lidar_lost_search_window_m;
            step_m = 0.5;
        }
        let linear_samples = ((2.0 * window_m / step_m).ceil() as usize | 1).max(5);
        let angular_samples = ((2.0 * window_rad / 0.03).ceil() as usize | 1).max(5);
        let matcher = ScanMatcher::new(ScanMatchConfig {
            linear_window_m: window_m,
            angular_window_rad: window_rad,
            levels: 4,
            linear_samples,
            angular_samples,
            ..ScanMatchConfig::default()
        });
        let points = scan_points_2d(scan, self.config.amcl.max_beams);
        let Some(matched) = matcher.match_scan(&self.field, &points, sensor_from_base, self.pose())
        else {
            self.failed_searches += 1;
            return Ok(());
        };
        let mut matched = matched;
        let mut points = points;
        let mut unhidden = None;
        let min_explained = self.config.lidar_init_min_explained;
        if matched.score < self.config.lidar_init_min_score && min_explained > 0 {
            // People and vehicles lower every pose's score alike.
            let sensor = matched.pose.compose(sensor_from_base);
            unhidden = self.without_unmapped_returns(scan, sensor, min_explained);
            if let Some(scan) = &unhidden {
                points = scan_points_2d(scan, self.config.amcl.max_beams);
                matched.score = score_pose(&self.field, &points, sensor_from_base, matched.pose);
            }
        }
        if matched.score < self.config.lidar_init_min_score {
            self.failed_searches += 1;
            return Ok(());
        }
        if lost && !self.agrees_with_recent_rtk(matched.pose, time_s) {
            self.failed_searches += 1;
            return Ok(());
        }
        self.failed_searches = 0;
        let covariance = self.match_covariance(&points, sensor_from_base, matched.pose);
        if self.config.lidar_anisotropic {
            // Along a street canyon the scan pins the robot only across it:
            // the best match along the street is arbitrary (a self-similar
            // facade fits equally well metres away) and would restart the
            // filter there. Keep the dead-reckoned position along the
            // degenerate direction, as tracking does.
            matched.pose = self.drop_degenerate_innovation(matched.pose, covariance);
        }
        let scan = unhidden.as_ref().unwrap_or(scan);
        let config = AmclConfig {
            initial_translation_std_m: 0.15,
            initial_rotation_std_rad: 0.05,
            ..self.config.amcl
        };
        let mut amcl = Amcl::new(&self.map, matched.pose, config)?;
        // Anchor AMCL's odometry deltas at this scan.
        amcl.update(scan, odom_pose, sensor_from_base);
        self.amcl = Some(amcl);
        self.lidar_low_streak = 0;
        self.fuse_lidar_pose(matched.pose, covariance)?;
        self.switch(LocalizationSource::Lidar, time_s);
        Ok(())
    }

    /// Whether `pose` agrees with the latest RTK solution carried forward by
    /// the estimate's motion since (`lidar_lost_search_gnss_check_s`); true
    /// with the check off or no recent solution.
    fn agrees_with_recent_rtk(&self, pose: Pose2d, time_s: f64) -> bool {
        let max_age_s = self.config.lidar_lost_search_gnss_check_s;
        let Some((x, y, sigma_m, at_s, then)) = self.last_rtk else {
            return true;
        };
        if max_age_s <= 0.0 || time_s - at_s > max_age_s {
            return true;
        }
        let now = self.ekf.pose();
        let expected = (x + now.x_m - then.x_m, y + now.y_m - then.y_m);
        (pose.x_m - expected.0).hypot(pose.y_m - expected.1) <= 3.0 * sigma_m + 1.0
    }

    fn fuse_lidar_pose(
        &mut self,
        pose: Pose2d,
        covariance_m2: [[f64; 2]; 2],
    ) -> Result<(), FusionError> {
        let by = FusedPosition::Match {
            noise_m2: covariance_m2,
            walls_m2: [0.0; 2],
            tracked: true,
        };
        self.fuse_position((pose.x_m, pose.y_m), covariance_m2, by)?;
        self.ekf
            .update_yaw(pose.yaw_rad, self.config.lidar_yaw_variance_rad2)
    }

    /// Removes the part of a match's position innovation along a direction
    /// the scan does not constrain at all (variance at
    /// `lidar_max_variance_m2`): many weak updates toward where a match
    /// happened to stop along a corridor would otherwise add up.
    fn drop_degenerate_innovation(&self, pose: Pose2d, covariance_m2: [[f64; 2]; 2]) -> Pose2d {
        let [[a, b], [_, d]] = covariance_m2;
        let mean = 0.5 * (a + d);
        let spread = (0.25 * (a - d) * (a - d) + b * b).sqrt();
        if mean + spread < 0.99 * self.config.lidar_max_variance_m2 {
            return pose;
        }
        // Unit eigenvector of the large eigenvalue.
        let angle = 0.5 * (2.0 * b).atan2(a - d);
        let (sin, cos) = angle.sin_cos();
        let estimate = self.ekf.pose();
        let (dx, dy) = (pose.x_m - estimate.x_m, pose.y_m - estimate.y_m);
        let along = dx * cos + dy * sin;
        Pose2d::new(pose.x_m - along * cos, pose.y_m - along * sin, pose.yaw_rad)
    }

    /// Position covariance of a scan match (see [`match_position_covariance`]).
    fn match_covariance(
        &self,
        points: &[Vec3],
        sensor_from_base: Pose2d,
        pose: Pose2d,
    ) -> [[f64; 2]; 2] {
        let base = self.config.lidar_position_variance_m2;
        if !self.config.lidar_anisotropic || points.is_empty() {
            return [[base, 0.0], [0.0, base]];
        }
        match_position_covariance(
            &self.field,
            points,
            sensor_from_base,
            pose,
            base,
            self.config.lidar_max_variance_m2,
        )
    }

    /// The decision on a fix, and whether it passed only by a gate reset.
    fn judge_gnss(&mut self, fix: Option<&AbsolutePositionFix>) -> (GnssDecision, bool) {
        let Some(fix) = fix else {
            return (GnssDecision::Missing, false);
        };
        let finite = fix.x_m.is_finite() && fix.y_m.is_finite() && fix.horizontal_std_m.is_finite();
        if !finite
            || !fix.consistent
            || fix.satellites_used < self.config.min_satellites
            || fix.hdop > self.config.max_hdop
            || fix.horizontal_std_m > self.config.max_horizontal_std_m
            || fix.satellites_excluded > self.config.max_excluded
        {
            return (GnssDecision::RejectedQuality, false);
        }
        let d2 =
            self.ekf
                .position_mahalanobis_squared(fix.x_m, fix.y_m, self.gnss_variance_m2(fix));
        if d2 > self.config.gate_chi_square {
            self.gate_streak += 1;
            let covariance = self.ekf.covariance();
            let lost =
                (covariance[0][0] + covariance[1][1]).sqrt() >= self.config.gate_reset_min_std_m;
            // While the LiDAR is in charge, one fix proves nothing: whether
            // RTK or the map is wrong is judged over a run of fixes, by
            // `reanchor_on_rejected_fixes`.
            let judged_by_runs = self.config.gnss_reanchor_fixes > 0
                && match self.source {
                    LocalizationSource::Gnss => false,
                    LocalizationSource::Lidar => true,
                    LocalizationSource::DeadReckoning => self.config.gnss_reanchor_check_while_lost,
                };
            if self.gate_streak < self.config.gate_reset_epochs
                || !((fix.kind == FixKind::Fixed && !judged_by_runs) || lost)
            {
                return (GnssDecision::RejectedGate, false);
            }
        }
        let reset = d2 > self.config.gate_chi_square;
        self.gate_streak = 0;
        (GnssDecision::Fused, reset)
    }

    /// Fuses a solution's position, its variance times `repeats`.
    fn fuse_gnss(&mut self, fix: &AbsolutePositionFix, repeats: f64) -> Result<(), FusionError> {
        let variance = repeats * self.gnss_variance_m2(fix);
        let by = FusedPosition::Gnss {
            variance_m2: self.reported_variance_m2(fix),
        };
        let covariance = [[variance, 0.0], [0.0, variance]];
        self.fuse_position((fix.x_m, fix.y_m), covariance, by)
    }

    fn gnss_variance_m2(&self, fix: &AbsolutePositionFix) -> f64 {
        let beyond = match fix.kind {
            FixKind::Single => 0.0,
            FixKind::Float | FixKind::Fixed => self.config.gnss_error_sigma_m,
        };
        self.reported_variance_m2(fix) + beyond * beyond
    }

    /// The variance a solution reports, no less than its kind's least.
    fn reported_variance_m2(&self, fix: &AbsolutePositionFix) -> f64 {
        let floor = match fix.kind {
            FixKind::Single => self.config.min_gnss_variance_m2,
            FixKind::Float => self.config.min_float_variance_m2,
            FixKind::Fixed => self.config.min_fixed_variance_m2,
        };
        (fix.horizontal_std_m * fix.horizontal_std_m).max(floor)
    }

    fn switch(&mut self, to: LocalizationSource, time_s: f64) {
        if self.source != to {
            self.transitions.push(SourceTransition {
                time_s,
                from: self.source,
                to,
            });
            self.source = to;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pointcloud_map::MapOffsetError;
    use rne_nav::{FrameId, GridCoord};
    use std::f64::consts::TAU;

    /// A 10 m x 6 m room with a pillar, inside a 30 m x 30 m map.
    fn room_map() -> OccupancyGrid {
        let mut grid = OccupancyGrid::new(300, 300, 0.1, Pose2d::new(0.0, -15.0, 0.0)).unwrap();
        for y in 0..grid.height() {
            for x in 0..grid.width() {
                let world = grid.grid_to_world(GridCoord {
                    x: x as isize,
                    y: y as isize,
                });
                if is_wall(world.x, world.y) {
                    grid.mark_occupied(GridCoord {
                        x: x as isize,
                        y: y as isize,
                    });
                } else {
                    grid.mark_free(GridCoord {
                        x: x as isize,
                        y: y as isize,
                    });
                }
            }
        }
        grid
    }

    fn is_wall(x: f64, y: f64) -> bool {
        let in_room = (10.0..=20.0).contains(&x) && (-3.0..=3.0).contains(&y);
        let border = (x - 10.0).abs() < 0.1
            || (x - 20.0).abs() < 0.1
            || (y - 3.0).abs() < 0.1
            || (y + 3.0).abs() < 0.1;
        let pillar = (x - 16.0).hypot(y - 1.0) < 0.4;
        (in_room && border) || pillar
    }

    fn scan_at(pose: Pose2d) -> LaserScan2d {
        let beams = 180;
        let ranges_m = (0..beams)
            .map(|beam| {
                let angle = pose.yaw_rad + TAU * beam as f64 / beams as f64;
                let mut r = 0.0;
                while r < 12.0 {
                    r += 0.02;
                    if is_wall(pose.x_m + r * angle.cos(), pose.y_m + r * angle.sin()) {
                        return r;
                    }
                }
                f64::INFINITY
            })
            .collect();
        LaserScan2d {
            time_s: 0.0,
            frame: FrameId::new("laser"),
            angle_min_rad: 0.0,
            angle_increment_rad: TAU / beams as f64,
            range_min_m: 0.05,
            range_max_m: 12.0,
            ranges_m,
        }
    }

    fn good_fix(x: f64, y: f64) -> AbsolutePositionFix {
        AbsolutePositionFix {
            time_s: 0.0,
            x_m: x,
            y_m: y,
            horizontal_std_m: 1.0,
            satellites_used: 10,
            hdop: 1.0,
            consistent: true,
            satellites_excluded: 0,
            kind: FixKind::Single,
        }
    }

    #[test]
    fn hands_over_to_lidar_indoors_and_back_to_gnss_outdoors() {
        let config = HybridLocalizerConfig {
            amcl: AmclConfig {
                particle_count: 300,
                ..AmclConfig::default()
            },
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
        // GNSS healthy at the start.
        for _ in 0..3 {
            localizer
                .update_gnss(Some(&good_fix(13.0, 0.0)), 0.0)
                .unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
        // Indoors: no fixes. The arbiter drops to dead reckoning and searches
        // the map; the start pose is 1.2 m off, inside the relocalization
        // window, and the first scan pulls it in.
        for step in 0..3 {
            localizer.update_gnss(None, step as f64).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        assert!(localizer.lidar_searching());
        let truth = Pose2d::new(14.0, -0.7, 0.05);
        for _ in 0..10 {
            localizer
                .update_lidar(&scan_at(truth), Pose2d::IDENTITY, Pose2d::IDENTITY, 4.0)
                .unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        assert!(localizer.last_amcl_update().unwrap().mean_score > 0.35);
        let pose = localizer.pose();
        assert!(
            (pose.x_m - truth.x_m).hypot(pose.y_m - truth.y_m) < 0.15,
            "{pose:?}"
        );
        assert!((pose.yaw_rad - truth.yaw_rad).abs() < 0.05, "{pose:?}");
        // Outdoors again: healthy fixes bring GNSS back.
        for step in 0..5 {
            localizer
                .update_gnss(Some(&good_fix(13.0, 0.0)), 10.0 + step as f64)
                .unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
        assert!(localizer.amcl().is_none());
        let kinds: Vec<_> = localizer.transitions().iter().map(|t| t.to).collect();
        assert_eq!(
            kinds,
            vec![
                LocalizationSource::DeadReckoning,
                LocalizationSource::Lidar,
                LocalizationSource::Gnss
            ]
        );
    }

    #[test]
    fn returns_from_people_in_mapped_free_space_are_dropped() {
        let config = HybridLocalizerConfig {
            lidar_drop_unmapped_returns: true,
            ..HybridLocalizerConfig::default()
        };
        let truth = Pose2d::new(13.0, 0.0, 0.0);
        let localizer = HybridLocalizer::new(room_map(), truth, config).unwrap();
        let clean = scan_at(truth);
        assert!(localizer
            .without_unmapped_returns(&clean, truth, 0)
            .is_none());
        // A person 1.5 m ahead hides the beams around 0°; the pillar at
        // (16, 1) and the walls stay.
        let mut crowded = clean.clone();
        for beam in [0, 1, 2, 178, 179] {
            crowded.ranges_m[beam] = 1.5;
        }
        let filtered = localizer
            .without_unmapped_returns(&crowded, truth, 0)
            .unwrap();
        for (beam, (&kept, &original)) in filtered.ranges_m.iter().zip(&clean.ranges_m).enumerate()
        {
            if [0, 1, 2, 178, 179].contains(&beam) {
                assert!(kept.is_infinite());
            } else {
                assert_eq!(kept, original, "beam {beam}");
            }
        }
        // Placed 3 m off, most returns look unexplained: the estimate is
        // suspect, not the scan, so nothing is dropped.
        let lost = HybridLocalizer::new(room_map(), Pose2d::new(16.0, 2.0, 1.0), config).unwrap();
        assert!(lost
            .without_unmapped_returns(&crowded, lost.pose(), 0)
            .is_none());
    }

    /// The room as a robot inside would map it: nothing is known of what is
    /// behind the walls.
    fn room_map_from_inside() -> OccupancyGrid {
        let mut map = OccupancyGrid::new(300, 300, 0.1, Pose2d::new(0.0, -15.0, 0.0)).unwrap();
        for y in 0..map.height() as isize {
            for x in 0..map.width() as isize {
                let coord = GridCoord { x, y };
                let world = map.grid_to_world(coord);
                if is_wall(world.x, world.y) {
                    map.mark_occupied(coord);
                } else if (10.0..=20.0).contains(&world.x) && (-3.0..=3.0).contains(&world.y) {
                    map.mark_free(coord);
                }
            }
        }
        map
    }

    /// `scan` with people 0.8 to 1.4 m from the robot over the beams of
    /// `hidden`.
    fn crowded(scan: &LaserScan2d, hidden: std::ops::Range<usize>) -> LaserScan2d {
        let mut scan = scan.clone();
        for beam in hidden {
            scan.ranges_m[beam] = 0.8 + 0.2 * (beam / 5 % 4) as f64;
        }
        scan
    }

    #[test]
    fn a_crowd_that_hides_most_of_the_walls_is_dropped() {
        let truth = Pose2d::new(13.0, 0.0, 0.0);
        let localizer =
            HybridLocalizer::new(room_map(), truth, HybridLocalizerConfig::default()).unwrap();
        // 120 of 180 beams end on people; 60 still reach the walls.
        let scan = crowded(&scan_at(truth), 30..150);
        assert!(localizer
            .without_unmapped_returns(&scan, truth, 0)
            .is_none());
        let kept = localizer
            .without_unmapped_returns(&scan, truth, 15)
            .unwrap();
        assert_eq!(kept.ranges_m.iter().filter(|r| r.is_finite()).count(), 60);
        // Too few returns on the map to vouch for the estimate.
        assert!(localizer
            .without_unmapped_returns(&scan, truth, 80)
            .is_none());
    }

    #[test]
    fn returns_behind_the_walls_show_a_wrong_pose_not_a_crowd() {
        let truth = Pose2d::new(13.0, 0.0, 0.0);
        let localizer = HybridLocalizer::new(
            room_map_from_inside(),
            truth,
            HybridLocalizerConfig::default(),
        )
        .unwrap();
        let scan = crowded(&scan_at(truth), 40..140);
        assert!(localizer
            .without_unmapped_returns(&scan, truth, 15)
            .is_some());
        // Two metres off, the far wall's returns end past it.
        let wrong = Pose2d::new(15.0, 0.0, 0.0);
        assert!(localizer
            .without_unmapped_returns(&scan, wrong, 5)
            .is_none());
    }

    #[test]
    fn a_crowd_does_not_keep_the_lidar_from_relocalizing() {
        let relocalized = |lidar_init_min_explained: usize| {
            let mut config = HybridLocalizerConfig {
                lidar_init_min_explained,
                ..HybridLocalizerConfig::default()
            };
            config.ekf.initial_position_variance_m2 = 0.04;
            let start = Pose2d::new(13.0, 0.0, 0.0);
            let mut localizer =
                HybridLocalizer::new(room_map_from_inside(), start, config).unwrap();
            for step in 0..3 {
                localizer.update_gnss(None, f64::from(step)).unwrap();
            }
            let truth = Pose2d::new(13.4, -0.2, 0.0);
            let scan = crowded(&scan_at(truth), 30..150);
            localizer
                .update_lidar(&scan, Pose2d::IDENTITY, Pose2d::IDENTITY, 4.0)
                .unwrap();
            let pose = localizer.pose();
            let error_m = (pose.x_m - truth.x_m).hypot(pose.y_m - truth.y_m);
            (localizer.source(), error_m)
        };
        assert_eq!(relocalized(0).0, LocalizationSource::DeadReckoning);
        let (source, error_m) = relocalized(40);
        assert_eq!(source, LocalizationSource::Lidar);
        assert!(error_m < 0.15, "{error_m}");
    }

    /// A robot standing at (13, 0) without a map match or GNSS, its estimate
    /// at `estimate_x`, that then gets RTK fixed fixes at `fix_x`: the epochs
    /// until the estimate is there, of 400.
    fn epochs_until_a_run_is_believed(check: bool, estimate_x: f64, fix_x: f64) -> Option<usize> {
        let mut config = HybridLocalizerConfig {
            gnss_reanchor_fixes: 15,
            gnss_reanchor_min_departure_ratio: 0.5,
            gnss_reanchor_check_while_lost: check,
            ..HybridLocalizerConfig::default()
        };
        config.ekf.initial_position_variance_m2 = 0.04;
        let start = Pose2d::new(13.0, 0.0, 0.0);
        let mut localizer = HybridLocalizer::new(room_map(), start, config).unwrap();
        localizer.update_gnss(Some(&rtk_fixed(13.0)), 0.0).unwrap();
        for step in 1..4 {
            localizer.update_gnss(None, f64::from(step)).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        // A wrong match moves the estimate, not the wheels.
        localizer.ekf = EkfFusion::with_initial_state(
            config.ekf,
            Pose2d::new(estimate_x, 0.0, 0.0),
            localizer.ekf.velocity(),
        )
        .unwrap();
        (0..400).find(|step| {
            for _ in 0..4 {
                localizer.predict(0.05, 0.0, 0.0).unwrap();
            }
            let t = 4.0 + 0.2 * *step as f64;
            localizer.update_gnss(Some(&rtk_fixed(fix_x)), t).unwrap();
            (localizer.pose().x_m - fix_x).abs() < 0.2
        })
    }

    #[test]
    fn a_wrong_rtk_run_does_not_move_a_robot_that_waits_for_a_fix() {
        // Unchecked, three seconds of fixes 7.5 m off are taken.
        assert_eq!(epochs_until_a_run_is_believed(false, 13.0, 20.5), Some(14));
        // Checked against the wheels, only a run of half a minute is, and
        // not a single fix once the gate has failed that long.
        let epochs = epochs_until_a_run_is_believed(true, 13.0, 20.5).unwrap();
        assert!(epochs >= 150, "{epochs}");
        // Where the wheels agree with the fixes, the estimate is wrong.
        assert_eq!(epochs_until_a_run_is_believed(true, 15.5, 13.0), Some(14));
    }

    #[test]
    fn rtk_fixes_that_agree_with_the_odometry_re_anchor_a_lost_estimate() {
        let config = HybridLocalizerConfig {
            gnss_reanchor_fixes: 10,
            ..HybridLocalizerConfig::default()
        };
        // The estimate starts 20 m off and confident; the robot drives east
        // at 1 m/s and the receiver reports where it really is.
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(0.0, 20.0, 0.0), config).unwrap();
        let fixed = |x: f64| AbsolutePositionFix {
            horizontal_std_m: 0.02,
            kind: FixKind::Fixed,
            ..good_fix(x, 0.0)
        };
        let mut reanchored_at = None;
        for step in 0..30 {
            let t = f64::from(step) * 0.2;
            localizer.predict(0.2, 1.0, 0.0).unwrap();
            let decision = localizer.update_gnss(Some(&fixed(t + 0.2)), t).unwrap();
            if reanchored_at.is_none() && localizer.pose().y_m.abs() < 1.0 {
                reanchored_at = Some(step);
            }
            if reanchored_at.is_none() {
                assert_eq!(decision, GnssDecision::RejectedGate);
            }
        }
        assert_eq!(reanchored_at, Some(9));
        let pose = localizer.pose();
        assert!(
            (pose.x_m - 6.0).abs() < 0.1 && pose.y_m.abs() < 0.1,
            "{pose:?}"
        );
        assert_eq!(localizer.source(), LocalizationSource::Gnss);

        // Fixes that wander (a wrong ambiguity in multipath) never do.
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(0.0, 20.0, 0.0), config).unwrap();
        for step in 0..60 {
            let t = f64::from(step) * 0.2;
            localizer.predict(0.2, 1.0, 0.0).unwrap();
            let jitter = if step % 2 == 0 { 1.0 } else { -1.0 };
            localizer
                .update_gnss(Some(&fixed(t + 0.2 + jitter)), t)
                .unwrap();
        }
        assert!(localizer.pose().y_m > 19.0, "{:?}", localizer.pose());

        // Float fixes re-anchor only once the arbiter is dead reckoning,
        // with the float fixes' uncertainty.
        let float = |x: f64| AbsolutePositionFix {
            kind: FixKind::Float,
            ..good_fix(x, 0.0)
        };
        let confident = HybridLocalizerConfig {
            ekf: EkfConfig {
                initial_position_variance_m2: 0.01,
                ..config.ekf
            },
            ..config
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(0.0, 20.0, 0.0), confident).unwrap();
        // The first `leave_gnss_epochs` rejections, while GNSS is still in
        // charge, do not count; the next ten do.
        let leave = confident.leave_gnss_epochs;
        for step in 0..leave + 9 {
            let decision = localizer
                .update_gnss(Some(&float(0.0)), f64::from(step as u32))
                .unwrap();
            assert_eq!(decision, GnssDecision::RejectedGate, "step {step}");
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        assert!(localizer.pose().y_m > 19.0, "{:?}", localizer.pose());
        localizer.update_gnss(Some(&float(0.0)), 20.0).unwrap();
        let pose = localizer.pose();
        assert!(pose.x_m.hypot(pose.y_m) < 0.1, "{pose:?}");
        let covariance = localizer.ekf().covariance();
        assert!(covariance[0][0] >= 0.99, "{covariance:?}");

        // With a minimum travel, a robot standing still does not take the
        // same (possibly biased) float solution repeated.
        let still = HybridLocalizerConfig {
            gnss_reanchor_min_travel_m: 3.0,
            ..confident
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(0.0, 20.0, 0.0), still).unwrap();
        for step in 0..60 {
            localizer.predict(0.2, 0.0, 0.0).unwrap();
            localizer
                .update_gnss(Some(&float(0.0)), f64::from(step))
                .unwrap();
        }
        assert!(localizer.pose().y_m > 19.0, "{:?}", localizer.pose());
    }

    #[test]
    fn matches_that_cancel_the_wheels_motion_are_not_fused() {
        // In LiDAR mode, the wheels drive the robot 2 m east while every
        // scan looks as if it had not moved (locked onto something that
        // keeps pace with it).
        let run = |window: usize| {
            let config = HybridLocalizerConfig {
                amcl: AmclConfig {
                    particle_count: 300,
                    ..AmclConfig::default()
                },
                lidar_motion_check_scans: window,
                ..HybridLocalizerConfig::default()
            };
            let start = Pose2d::new(13.0, 0.0, 0.0);
            let mut localizer = HybridLocalizer::new(room_map(), start, config).unwrap();
            for step in 0..3 {
                localizer.update_gnss(None, f64::from(step)).unwrap();
            }
            for _ in 0..3 {
                localizer
                    .update_lidar(&scan_at(start), start, Pose2d::IDENTITY, 3.0)
                    .unwrap();
            }
            assert_eq!(localizer.source(), LocalizationSource::Lidar);
            let mut odom = start;
            for step in 0..20 {
                localizer.predict(0.1, 1.0, 0.0).unwrap();
                odom = Pose2d::new(odom.x_m + 0.1, 0.0, 0.0);
                localizer
                    .update_lidar(
                        &scan_at(start),
                        odom,
                        Pose2d::IDENTITY,
                        4.0 + f64::from(step),
                    )
                    .unwrap();
            }
            assert_eq!(localizer.source(), LocalizationSource::Lidar);
            localizer.pose().x_m
        };
        let held = run(0);
        let followed = run(10);
        assert!(held < 13.5, "{held}");
        assert!(followed > 14.4, "{followed}");
    }

    fn cloud_match(x: f64, y: f64, variance: [f64; 2]) -> PointCloudMatch {
        PointCloudMatch {
            pose: Pose2d::new(x, y, 0.0),
            z_m: 0.6,
            position_covariance_m2: [[variance[0], 0.0], [0.0, variance[1]]],
            yaw_variance_rad2: 1.0e-4,
            rmse_m: 0.02,
            inlier_fraction: 0.9,
            fit_fraction: 0.9,
            map_error: None,
            converged: true,
        }
    }

    #[test]
    fn a_relocalizing_match_must_agree_with_the_heading() {
        let config = HybridLocalizerConfig {
            lidar_relocalize_yaw_gate_sigma: 3.0,
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
        for step in 0..3 {
            localizer.update_gnss(None, f64::from(step)).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        // A place that fits only turned 0.5 rad from the gyro's heading.
        let turned = PointCloudMatch {
            pose: Pose2d::new(14.0, 0.0, 0.5),
            ..cloud_match(14.0, 0.0, [0.01, 0.01])
        };
        localizer.update_lidar_match(Some(&turned), 3.0).unwrap();
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        // One that agrees with it relocalizes the robot.
        localizer
            .update_lidar_match(Some(&cloud_match(14.0, 0.0, [0.01, 0.01])), 3.1)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
    }

    #[test]
    fn point_cloud_matches_relocalize_track_and_hand_back() {
        let config = HybridLocalizerConfig {
            lidar_gate_chi_square: 16.0,
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
        // GNSS mode ignores matches.
        localizer
            .update_lidar_match(Some(&cloud_match(14.0, 0.0, [0.01, 0.01])), 0.0)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
        assert!((localizer.pose().x_m - 13.0).abs() < 1e-9);
        for step in 0..3 {
            localizer.update_gnss(None, f64::from(step)).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        assert!(localizer.lidar_search_window_m() >= 0.5);
        // A match relocalizes the robot (1 m off) and starts LiDAR mode.
        localizer
            .update_lidar_match(Some(&cloud_match(14.0, 0.0, [0.01, 0.01])), 3.0)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        assert!(
            (localizer.pose().x_m - 14.0).abs() < 0.1,
            "{:?}",
            localizer.pose()
        );
        // A match 3 m along a direction it constrains fails the gate; one
        // whose covariance says that direction is loose passes.
        localizer
            .update_lidar_match(Some(&cloud_match(17.0, 0.0, [0.01, 0.01])), 3.1)
            .unwrap();
        assert!(
            (localizer.pose().x_m - 14.0).abs() < 0.1,
            "{:?}",
            localizer.pose()
        );
        localizer
            .update_lidar_match(Some(&cloud_match(17.0, 0.05, [100.0, 0.01])), 3.2)
            .unwrap();
        let pose = localizer.pose();
        assert!((pose.x_m - 14.0).abs() < 0.1 && pose.y_m > 0.02, "{pose:?}");
        // Scans without a match end LiDAR mode.
        for step in 0..config.lidar_max_low_scores {
            localizer
                .update_lidar_match(None, 4.0 + 0.1 * step as f64)
                .unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
    }

    /// A map 0.4 m off to the side over the first 10 m: the matches agree
    /// with one another, and a fixed fix every second does not.
    fn walk_along_a_map_that_is_off(sigma_m: f64) -> HybridLocalizer {
        walk_claiming(sigma_m, None)
    }

    fn walk_claiming(sigma_m: f64, lasting_errors: Option<LastingErrors>) -> HybridLocalizer {
        let config = HybridLocalizerConfig {
            lidar_keeps_charge: true,
            enter_gnss_min_kind: FixKind::Fixed,
            gate_chi_square: 9.21,
            lidar_gate_chi_square: 16.0,
            lidar_map_sigma_m: sigma_m,
            lasting_errors,
            ekf: EkfConfig {
                process_noise_position: 1.0e-3,
                ..HybridLocalizerConfig::default().ekf
            },
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(11.0, 0.0, 0.0), config).unwrap();
        localizer
            .update_lidar_match(Some(&cloud_match(11.0, 0.0, [1e-4, 1e-4])), 0.0)
            .unwrap();
        for k in 1..=40 {
            let t = 0.2 * f64::from(k);
            let x = 11.0 + 0.1 * f64::from(k);
            localizer.predict(0.2, 0.5, 0.0).unwrap();
            let side = 0.4 * (f64::from(k) / 20.0).min(1.0);
            localizer
                .update_lidar_match(Some(&cloud_match(x, side, [1e-4, 1e-4])), t)
                .unwrap();
            if k % 5 == 0 {
                let fix = AbsolutePositionFix {
                    horizontal_std_m: 0.05,
                    kind: FixKind::Fixed,
                    ..good_fix(x, 0.0)
                };
                localizer.update_gnss(Some(&fix), t).unwrap();
            }
        }
        localizer
    }

    #[test]
    fn allowing_for_the_maps_error_lets_rtk_correct_a_map_that_is_off() {
        let exact = walk_along_a_map_that_is_off(0.0);
        let allowed = walk_along_a_map_that_is_off(0.4);
        assert_eq!(allowed.source(), LocalizationSource::Lidar);
        let (exact_y, allowed_y) = (exact.pose().y_m, allowed.pose().y_m);
        assert!(exact_y > 0.3, "{exact_y}");
        assert!(allowed_y.abs() < 0.1, "{allowed_y}");
    }

    #[test]
    fn errors_that_last_widen_the_claim_and_leave_the_estimate() {
        // Matches taken as exact on a map 0.4 m off to the side.
        let plain = walk_claiming(0.0, None);
        let lasting = walk_claiming(0.0, Some(LastingErrors::default()));
        assert_eq!(plain.pose(), lasting.pose());
        assert_eq!(plain.ekf().covariance(), lasting.ekf().covariance());
        let off_m = plain.pose().y_m.abs();
        let claimed = |l: &HybridLocalizer| l.position_covariance_m2()[1][1].sqrt();
        assert!(off_m > 5.0 * claimed(&plain), "{}", claimed(&plain));
        assert!(off_m < 2.0 * claimed(&lasting), "{}", claimed(&lasting));
    }

    #[test]
    fn a_map_that_is_off_still_calibrates_the_wheels() {
        let config = HybridLocalizerConfig {
            lidar_keeps_charge: true,
            lidar_map_sigma_m: 0.2,
            lidar_map_correlation_m: 20.0,
            odometry_scale_calibration: true,
            ekf: EkfConfig {
                process_noise_position: 1.0e-3,
                ..HybridLocalizerConfig::default().ekf
            },
            ..HybridLocalizerConfig::default()
        };
        let mut street = OccupancyGrid::new(800, 40, 0.5, Pose2d::new(0.0, -10.0, 0.0)).unwrap();
        street.mark_occupied(GridCoord { x: 5, y: 2 });
        let start = Pose2d::new(13.0, 0.0, 0.0);
        let mut localizer = HybridLocalizer::new(street, start, config).unwrap();
        // 300 m, the wheels reading 2 % long, the map off by up to 0.2 m.
        for k in 1..=1500 {
            localizer.predict(0.2, 1.02, 0.0).unwrap();
            let x = 13.0 + 0.2 * f64::from(k);
            let off = 0.2 * (x / 15.0).sin();
            localizer
                .update_lidar_match(
                    Some(&cloud_match(x + off, off, [1e-4, 1e-4])),
                    0.2 * f64::from(k),
                )
                .unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        let scale = localizer.odometry_scale();
        assert!((scale - 1.0 / 1.02).abs() < 0.004, "{scale}");
    }

    #[test]
    fn a_matchs_own_map_error_is_allowed_for_where_it_lies() {
        let config = HybridLocalizerConfig {
            lidar_keeps_charge: true,
            lidar_map_sigma_m: 0.03,
            ekf: EkfConfig {
                process_noise_position: 1.0e-6,
                initial_position_variance_m2: 0.25,
                ..HybridLocalizerConfig::default().ekf
            },
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
        // The wall ahead may be off, those beside are exact.
        let matched = PointCloudMatch {
            map_error: Some(MapOffsetError {
                position_covariance_m2: [[0.16, 0.0], [0.0, 0.0]],
                yaw_variance_rad2: 0.0,
            }),
            ..cloud_match(13.0, 0.0, [1e-4, 1e-4])
        };
        for k in 0..100 {
            let t = 0.2 * f64::from(k);
            localizer.update_lidar_match(Some(&matched), t).unwrap();
        }
        let c = localizer.ekf().covariance();
        assert!(c[0][0].sqrt() > 0.3, "{}", c[0][0].sqrt());
        assert!(c[1][1].sqrt() < 0.2, "{}", c[1][1].sqrt());
    }

    #[test]
    fn standing_still_does_not_make_the_map_more_certain() {
        let sigma = |map_sigma: f64| {
            let config = HybridLocalizerConfig {
                lidar_keeps_charge: true,
                lidar_map_sigma_m: map_sigma,
                ekf: EkfConfig {
                    process_noise_position: 1.0e-6,
                    initial_position_variance_m2: 0.25,
                    ..HybridLocalizerConfig::default().ekf
                },
                ..HybridLocalizerConfig::default()
            };
            let mut localizer =
                HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
            for k in 0..100 {
                let t = 0.2 * f64::from(k);
                localizer
                    .update_lidar_match(Some(&cloud_match(13.0, 0.0, [1e-4, 1e-4])), t)
                    .unwrap();
            }
            localizer.ekf().covariance()[0][0].sqrt()
        };
        assert!(sigma(0.0) < 0.01);
        assert!(sigma(0.4) > 0.3, "{}", sigma(0.4));
    }

    #[test]
    fn floats_take_over_from_dead_reckoning_only_when_allowed() {
        let float = AbsolutePositionFix {
            horizontal_std_m: 0.3,
            kind: FixKind::Float,
            ..good_fix(13.0, 0.0)
        };
        for (allowed, expected) in [
            (None, LocalizationSource::DeadReckoning),
            (Some(FixKind::Float), LocalizationSource::Gnss),
        ] {
            let config = HybridLocalizerConfig {
                enter_gnss_min_kind: FixKind::Fixed,
                dead_reckoning_enter_min_kind: allowed,
                ..HybridLocalizerConfig::default()
            };
            let mut localizer =
                HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
            // GNSS goes, and the robot dead reckons.
            for step in 0..config.leave_gnss_epochs {
                localizer.update_gnss(None, step as f64).unwrap();
            }
            assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
            for step in 0..10 {
                localizer
                    .update_gnss(Some(&float), 10.0 + f64::from(step))
                    .unwrap();
            }
            assert_eq!(localizer.source(), expected, "{allowed:?}");
        }
    }

    #[test]
    fn a_lasting_gnss_error_is_not_averaged_away() {
        // Ten seconds of RTK fixed fixes, five a second, standing still.
        let sigma = |error_m: f64, lasts_s: f64| {
            let mut config = HybridLocalizerConfig {
                gnss_error_sigma_m: error_m,
                gnss_correlation_s: lasts_s,
                ..HybridLocalizerConfig::default()
            };
            config.ekf.process_noise_position = 1.0e-6;
            let mut localizer =
                HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
            for step in 0..50 {
                localizer.predict(0.2, 0.0, 0.0).unwrap();
                localizer
                    .update_gnss(Some(&rtk_fixed(13.0)), 0.2 * f64::from(step))
                    .unwrap();
            }
            localizer.ekf().covariance()[0][0].sqrt()
        };
        assert!(sigma(0.0, 0.0) < 0.03, "{}", sigma(0.0, 0.0));
        assert!(sigma(0.3, 0.0) < 0.1, "{}", sigma(0.3, 0.0));
        // The first fix counts in full, and all the others as one more.
        let lasting = sigma(0.3, 10.0);
        assert!((0.18..0.3).contains(&lasting), "{lasting}");
    }

    #[test]
    fn with_lidar_keeping_charge_gnss_corrects_it_instead_of_taking_over() {
        let config = HybridLocalizerConfig {
            lidar_keeps_charge: true,
            enter_gnss_min_kind: FixKind::Fixed,
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
        let fixed = |x: f64| AbsolutePositionFix {
            horizontal_std_m: 0.01,
            kind: FixKind::Fixed,
            ..good_fix(x, 0.0)
        };
        for step in 0..10 {
            localizer
                .update_gnss(Some(&fixed(13.0)), f64::from(step))
                .unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
        // A match that disagrees with RTK does not take over; one that
        // agrees does.
        localizer
            .update_lidar_match(Some(&cloud_match(14.0, 0.0, [0.01, 0.01])), 10.0)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
        localizer
            .update_lidar_match(Some(&cloud_match(13.01, 0.0, [0.01, 0.01])), 10.1)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        // RTK fixed fixes keep arriving: they correct the estimate, and
        // LiDAR stays in charge.
        for step in 0..20 {
            let decision = localizer
                .update_gnss(Some(&fixed(13.05)), 11.0 + f64::from(step))
                .unwrap();
            assert_eq!(decision, GnssDecision::Fused);
        }
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        // Pulled from the match (13.01 m) toward the fixes.
        let x = localizer.pose().x_m;
        assert!(x > 13.025 && x < 13.051, "{x}");
        // Once LiDAR loses the map, GNSS takes over again.
        for step in 0..config.lidar_max_low_scores {
            localizer
                .update_lidar_match(None, 31.0 + 0.1 * step as f64)
                .unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        for step in 0..config.enter_gnss_epochs {
            localizer
                .update_gnss(Some(&fixed(13.05)), 40.0 + step as f64)
                .unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
    }

    #[test]
    fn consistent_rtk_disagreement_hands_charge_from_a_wrong_map_to_gnss() {
        // The robot stands at 13, where RTK and the matches agree. Then the
        // street turns out rebuilt off the map: the matches pull the
        // estimate along the old facades toward 11, away from the wheels,
        // while RTK keeps saying 13.
        let mut localizer = keeping_charge_at_13();
        let fixed = rtk_fixed;
        for step in 0..100 {
            let t = 5.1 + 0.005 * f64::from(step);
            let x = 13.0 - 0.02 * f64::from(step + 1);
            localizer
                .update_lidar_match(Some(&cloud_match(x, 0.0, [1e-4, 1e-4])), t)
                .unwrap();
        }
        // The estimate followed the matches half a metre and more away from
        // the wheels (they stood still).
        let pulled = localizer.pose().x_m;
        assert!(pulled < 12.6, "{:?}", localizer.pose());
        for step in 0..10 {
            let t = 6.0 + f64::from(step);
            localizer
                .update_lidar_match(Some(&cloud_match(pulled, 0.0, [1e-4, 1e-4])), t)
                .unwrap();
            localizer.update_gnss(Some(&fixed(13.0)), t).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
        assert!(
            (localizer.pose().x_m - 13.0).abs() < 0.1,
            "{:?}",
            localizer.pose()
        );
        // A match that still disagrees does not take back over, not even
        // while dead reckoning through a GNSS outage; one that agrees does.
        localizer
            .update_lidar_match(Some(&cloud_match(11.0, 0.0, [1e-4, 1e-4])), 17.0)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
        for step in 0..3 {
            localizer.update_gnss(None, 17.1 + f64::from(step)).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        localizer
            .update_lidar_match(Some(&cloud_match(11.0, 0.0, [1e-4, 1e-4])), 17.5)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        localizer
            .update_lidar_match(Some(&cloud_match(13.0, 0.0, [1e-4, 1e-4])), 18.0)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
    }

    #[test]
    fn floats_that_agree_with_a_sliding_estimate_do_not_hold_off_rtk() {
        // As above, the matches pull the estimate away from the wheels,
        // but now a float solution near the pulled estimate passes the gate
        // between the fixed ones (in dense fog, say, the float is off by
        // its metres). It must not reset the run of fixed solutions.
        let mut localizer = keeping_charge_at_13();
        for step in 0..100 {
            let t = 5.1 + 0.005 * f64::from(step);
            let x = 13.0 - 0.02 * f64::from(step + 1);
            localizer
                .update_lidar_match(Some(&cloud_match(x, 0.0, [1e-4, 1e-4])), t)
                .unwrap();
        }
        let pulled = localizer.pose().x_m;
        assert!(pulled < 12.6, "{:?}", localizer.pose());
        let float = AbsolutePositionFix {
            kind: FixKind::Float,
            horizontal_std_m: 0.3,
            ..good_fix(pulled, 0.0)
        };
        for step in 0..10 {
            let t = 6.0 + f64::from(step);
            localizer
                .update_lidar_match(Some(&cloud_match(pulled, 0.0, [1e-4, 1e-4])), t)
                .unwrap();
            localizer.update_gnss(Some(&rtk_fixed(13.0)), t).unwrap();
            if localizer.source() == LocalizationSource::Lidar {
                let decision = localizer.update_gnss(Some(&float), t + 0.5).unwrap();
                assert_eq!(decision, GnssDecision::Healthy, "step {step}");
            }
        }
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
        assert!(
            (localizer.pose().x_m - 13.0).abs() < 0.1,
            "{:?}",
            localizer.pose()
        );
    }

    /// The configuration and the start of the two runs below: LiDAR in
    /// charge at x = 13 after five RTK fixed fixes agreed there.
    fn keeping_charge_at_13() -> HybridLocalizer {
        let config = HybridLocalizerConfig {
            lidar_keeps_charge: true,
            enter_gnss_min_kind: FixKind::Fixed,
            gnss_reanchor_fixes: 5,
            gnss_reanchor_min_departure_ratio: 0.5,
            lidar_gate_chi_square: 16.0,
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
        for step in 0..5 {
            localizer
                .update_gnss(Some(&rtk_fixed(13.0)), f64::from(step))
                .unwrap();
        }
        localizer
            .update_lidar_match(Some(&cloud_match(13.0, 0.0, [1e-4, 1e-4])), 5.0)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        localizer
    }

    #[test]
    fn a_wrong_rtk_fix_does_not_reset_the_gate_while_the_lidar_keeps_charge() {
        // RTK keeps fixing its ambiguities wrongly, 3.5 m off, for longer
        // than `gate_reset_epochs`, while the matches and the wheels agree.
        let mut localizer = keeping_charge_at_13();
        for step in 0..400 {
            let t = 6.0 + 0.2 * f64::from(step);
            localizer
                .update_lidar_match(Some(&cloud_match(13.0, 0.0, [1e-4, 1e-4])), t)
                .unwrap();
            assert_eq!(
                localizer.update_gnss(Some(&rtk_fixed(16.5)), t).unwrap(),
                GnssDecision::RejectedGate
            );
        }
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        assert!((localizer.pose().x_m - 13.0).abs() < 0.05);
    }

    #[test]
    fn a_wrong_rtk_fix_does_not_pull_a_planar_lidar_estimate_away() {
        // Without `lidar_keeps_charge` too, while the scans hold the robot,
        // wrongly fixed solutions 3.5 m off neither reset the gate nor
        // re-anchor the estimate: the wheels agree with the scans.
        let config = HybridLocalizerConfig {
            amcl: AmclConfig {
                particle_count: 300,
                ..AmclConfig::default()
            },
            enter_gnss_min_kind: FixKind::Fixed,
            gnss_reanchor_fixes: 5,
            gnss_reanchor_min_departure_ratio: 0.5,
            ..HybridLocalizerConfig::default()
        };
        let truth = Pose2d::new(13.0, 0.0, 0.0);
        let mut localizer = HybridLocalizer::new(room_map(), truth, config).unwrap();
        for step in 0..5 {
            localizer
                .update_gnss(Some(&rtk_fixed(13.0)), f64::from(step))
                .unwrap();
        }
        for step in 5..8 {
            localizer.update_gnss(None, f64::from(step)).unwrap();
        }
        let scan = scan_at(truth);
        for step in 0..400 {
            let t = 8.0 + 0.2 * f64::from(step);
            localizer
                .update_lidar(&scan, Pose2d::IDENTITY, Pose2d::IDENTITY, t)
                .unwrap();
            assert_eq!(localizer.source(), LocalizationSource::Lidar);
            assert_eq!(
                localizer.update_gnss(Some(&rtk_fixed(16.5)), t).unwrap(),
                GnssDecision::RejectedGate
            );
        }
        assert!((localizer.pose().x_m - 13.0).abs() < 0.15);
    }

    #[test]
    fn a_wrong_first_rtk_run_does_not_take_charge_from_the_lidar() {
        // Only float solutions so far, so no RTK fixed fix ever agreed; the
        // LiDAR holds the robot where the wheels put it. A known start is
        // then held against a run of fixes 13.8 m off, a start known to 30 m
        // is not.
        let source_after = |initial_sigma_m: f64| {
            let mut config = HybridLocalizerConfig {
                lidar_keeps_charge: true,
                gnss_reanchor_fixes: 5,
                gnss_reanchor_min_departure_ratio: 0.5,
                lidar_gate_chi_square: 16.0,
                ..HybridLocalizerConfig::default()
            };
            config.ekf.initial_position_variance_m2 = initial_sigma_m * initial_sigma_m;
            let start = Pose2d::new(13.0, 0.0, 0.0);
            let mut localizer = HybridLocalizer::new(room_map(), start, config).unwrap();
            for step in 0..20 {
                let float = AbsolutePositionFix {
                    horizontal_std_m: 0.1,
                    kind: FixKind::Float,
                    ..good_fix(13.0, 0.0)
                };
                localizer
                    .update_gnss(Some(&float), 0.2 * f64::from(step))
                    .unwrap();
            }
            for step in 0..20 {
                let t = 4.0 + 0.2 * f64::from(step);
                localizer
                    .update_lidar_match(Some(&cloud_match(13.0, 0.0, [1e-4, 1e-4])), t)
                    .unwrap();
                if step == 0 {
                    assert_eq!(localizer.source(), LocalizationSource::Lidar);
                }
                localizer.update_gnss(Some(&rtk_fixed(26.8)), t).unwrap();
            }
            localizer.source()
        };
        assert_eq!(source_after(0.5), LocalizationSource::Lidar);
        assert_eq!(source_after(30.0), LocalizationSource::Gnss);
    }

    fn rtk_fixed(x: f64) -> AbsolutePositionFix {
        AbsolutePositionFix {
            horizontal_std_m: 0.01,
            kind: FixKind::Fixed,
            ..good_fix(x, 0.0)
        }
    }

    /// Drives 200 m under RTK fixed fixes and 100 m without, on wheels that
    /// read 1 % long; returns the error at the end and the scale applied.
    fn drive_on_long_wheels(calibrate: bool) -> (f64, f64) {
        let config = HybridLocalizerConfig {
            odometry_scale_calibration: calibrate,
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(0.0, 0.0, 0.0), config).unwrap();
        let dt = 0.1;
        for step in 1..=3000 {
            let t = f64::from(step) * dt;
            localizer.predict(dt, 1.01, 0.0).unwrap();
            if step % 10 == 0 {
                let fix = (t <= 200.0).then(|| AbsolutePositionFix {
                    time_s: t,
                    ..rtk_fixed(t)
                });
                localizer.update_gnss(fix.as_ref(), t).unwrap();
            }
        }
        let pose = localizer.pose();
        (
            (pose.x_m - 300.0).hypot(pose.y_m),
            localizer.odometry_scale(),
        )
    }

    #[test]
    fn calibrating_the_odometry_scale_shortens_the_dead_reckoning_error() {
        let (error_off, scale_off) = drive_on_long_wheels(false);
        let (error_on, scale_on) = drive_on_long_wheels(true);
        assert_eq!(scale_off, 1.0);
        assert!((scale_on - 1.0 / 1.01).abs() < 1e-3, "{scale_on}");
        assert!(error_off > 0.8, "{error_off}");
        assert!(error_on < 0.1, "{error_on}");
    }

    /// Drives 300 s under RTK fixed fixes and 100 s without, straight, on a
    /// gyro that reads 0.002 rad/s high; returns the error at the end and the
    /// bias subtracted.
    fn drive_on_a_biased_gyro(calibrate: bool) -> (f64, f64) {
        let config = HybridLocalizerConfig {
            gyro_bias_calibration: calibrate,
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(0.0, 0.0, 0.0), config).unwrap();
        let dt = 0.1;
        for step in 1..=4000 {
            let t = f64::from(step) * dt;
            localizer.predict(dt, 1.0, 0.002).unwrap();
            if step % 10 == 0 {
                let fix = (t <= 300.0).then(|| AbsolutePositionFix {
                    time_s: t,
                    ..rtk_fixed(t)
                });
                localizer.update_gnss(fix.as_ref(), t).unwrap();
            }
        }
        let pose = localizer.pose();
        (
            (pose.x_m - 400.0).hypot(pose.y_m),
            localizer.gyro_bias_rad_s(),
        )
    }

    #[test]
    fn calibrating_the_gyro_bias_shortens_the_dead_reckoning_error() {
        let (error_off, bias_off) = drive_on_a_biased_gyro(false);
        let (error_on, bias_on) = drive_on_a_biased_gyro(true);
        assert_eq!(bias_off, 0.0);
        assert!((bias_on - 0.002).abs() < 2e-4, "{bias_on}");
        assert!(error_off > 5.0, "{error_off}");
        assert!(error_on < 0.25 * error_off, "{error_on} vs {error_off}");
    }

    #[test]
    fn the_odometry_scale_ignores_a_loose_estimate() {
        // Single-point fixes (metres of sigma) never hold the estimate tightly
        // enough to sample the wheels.
        let config = HybridLocalizerConfig {
            odometry_scale_calibration: true,
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(0.0, 0.0, 0.0), config).unwrap();
        for step in 1..=2000 {
            let t = f64::from(step) * 0.1;
            localizer.predict(0.1, 1.01, 0.0).unwrap();
            if step % 10 == 0 {
                let fix = AbsolutePositionFix {
                    time_s: t,
                    ..good_fix(t, 0.0)
                };
                localizer.update_gnss(Some(&fix), t).unwrap();
            }
        }
        assert_eq!(localizer.odometry_scale(), 1.0);
    }

    /// The estimate drifts half a metre off the wheels while the matches
    /// hold it, then a run of RTK fixed fixes reports `fix_x(held)`;
    /// returns the source and how far the estimate moved.
    fn fixes_after_wheel_drift(
        min_offset_m: f64,
        fix_x: impl Fn(f64) -> f64,
    ) -> (LocalizationSource, f64) {
        let mut localizer = keeping_charge_at_13();
        localizer.config.gnss_reanchor_min_offset_m = min_offset_m;
        for step in 0..100 {
            let t = 5.1 + 0.005 * f64::from(step);
            let x = 13.0 - 0.02 * f64::from(step + 1);
            localizer
                .update_lidar_match(Some(&cloud_match(x, 0.0, [1e-4, 1e-4])), t)
                .unwrap();
        }
        let held = localizer.pose().x_m;
        assert!(held < 12.6, "{held}");
        for step in 0..10 {
            let t = 6.0 + f64::from(step);
            localizer
                .update_lidar_match(Some(&cloud_match(held, 0.0, [1e-4, 1e-4])), t)
                .unwrap();
            localizer
                .update_gnss(Some(&rtk_fixed(fix_x(held))), t)
                .unwrap();
        }
        (localizer.source(), localizer.pose().x_m - held)
    }

    #[test]
    fn a_wrong_fix_away_from_drifted_wheels_does_not_take_over() {
        // The wheels stand at 13, half a metre or more from the estimate;
        // RTK fixes its ambiguities wrongly 0.3 m the other way.
        let (source, moved) = fixes_after_wheel_drift(0.0, |held| held - 0.3);
        assert_eq!(source, LocalizationSource::Lidar);
        assert!(moved.abs() < 0.05, "{moved}");
    }

    #[test]
    fn a_run_on_the_wheels_less_than_the_min_offset_off_does_not_take_over() {
        // The fixes agree with the wheels at 13, as for a rebuilt street,
        // but only half a metre from the estimate.
        let (source, _) = fixes_after_wheel_drift(0.0, |_| 13.0);
        assert_eq!(source, LocalizationSource::Gnss);
        let (source, moved) = fixes_after_wheel_drift(1.0, |_| 13.0);
        assert_eq!(source, LocalizationSource::Lidar);
        assert!(moved.abs() < 0.05, "{moved}");
    }

    #[test]
    fn gyro_drift_at_a_standstill_does_not_let_a_wrong_fix_take_over() {
        // Two minutes at red lights without an agreeing fix turn the gyro's
        // heading by 0.6 rad while the matches hold the estimate's; then
        // the robot walks 4 m, and RTK fixes its ambiguities wrongly where
        // the gyro's heading would have led.
        let mut localizer = keeping_charge_at_13();
        let mut t = 6.0;
        let mut x = 13.0;
        let mut step = |localizer: &mut HybridLocalizer, speed_m_s: f64, yaw_rate_rad_s: f64| {
            t += 0.1;
            x += 0.1 * speed_m_s;
            localizer.predict(0.1, speed_m_s, yaw_rate_rad_s).unwrap();
            localizer
                .update_lidar_match(Some(&cloud_match(x, 0.0, [1e-4, 1e-4])), t)
                .unwrap();
            t
        };
        for _ in 0..1200 {
            step(&mut localizer, 0.0, 0.005);
        }
        for _ in 0..40 {
            step(&mut localizer, 1.0, 0.0);
        }
        for _ in 0..20 {
            let t = step(&mut localizer, 0.0, 0.0);
            let fix = AbsolutePositionFix {
                x_m: 13.0 + 4.0 * 0.6_f64.cos(),
                y_m: 4.0 * 0.6_f64.sin(),
                ..rtk_fixed(17.0)
            };
            localizer.update_gnss(Some(&fix), t).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        let pose = localizer.pose();
        assert!(
            (pose.x_m - 17.0).abs() < 0.1 && pose.y_m.abs() < 0.1,
            "{pose:?}"
        );
    }

    #[test]
    fn a_wrong_rtk_fix_does_not_take_over_from_a_map_that_holds() {
        let mut localizer = keeping_charge_at_13();
        // The robot stands at 13 and the matches say so; RTK fixes its
        // ambiguities wrongly and jumps to 16, consistently.
        for step in 0..20 {
            let t = 6.0 + f64::from(step);
            localizer
                .update_lidar_match(Some(&cloud_match(13.0, 0.0, [1e-4, 1e-4])), t)
                .unwrap();
            localizer.update_gnss(Some(&rtk_fixed(16.0)), t).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        assert!(
            (localizer.pose().x_m - 13.0).abs() < 0.1,
            "{:?}",
            localizer.pose()
        );
    }

    #[test]
    fn lidar_does_not_take_over_from_an_uncertain_estimate() {
        let config = HybridLocalizerConfig {
            lidar_keeps_charge: true,
            ekf: EkfConfig {
                initial_position_variance_m2: 900.0,
                ..HybridLocalizerConfig::default().ekf
            },
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(13.0, 0.0, 0.0), config).unwrap();
        localizer
            .update_lidar_match(Some(&cloud_match(14.0, 0.0, [0.01, 0.01])), 0.0)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
    }

    #[test]
    fn lidar_matches_that_disagree_with_the_estimate_are_not_fused() {
        let config = HybridLocalizerConfig {
            amcl: AmclConfig {
                particle_count: 300,
                ..AmclConfig::default()
            },
            lidar_gate_chi_square: 16.0,
            ..HybridLocalizerConfig::default()
        };
        let truth = Pose2d::new(14.0, -0.7, 0.05);
        let mut localizer = HybridLocalizer::new(room_map(), truth, config).unwrap();
        for step in 0..3 {
            localizer.update_gnss(None, step as f64).unwrap();
        }
        for _ in 0..10 {
            localizer
                .update_lidar(&scan_at(truth), Pose2d::IDENTITY, Pose2d::IDENTITY, 4.0)
                .unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        // Scans that match 0.5 m away (as if the room had slid) would drag a
        // well-localized estimate; the gate keeps them out.
        let elsewhere = Pose2d::new(14.5, -0.7, 0.05);
        for _ in 0..10 {
            localizer
                .update_lidar(&scan_at(elsewhere), Pose2d::IDENTITY, Pose2d::IDENTITY, 5.0)
                .unwrap();
        }
        let pose = localizer.pose();
        assert!(
            (pose.x_m - truth.x_m).hypot(pose.y_m - truth.y_m) < 0.2,
            "{pose:?}"
        );
    }

    #[test]
    fn corridor_matches_are_loose_along_the_corridor_and_tight_across_it() {
        // A 60 m corridor, 4 m wide, along x.
        let mut grid = OccupancyGrid::new(800, 100, 0.1, Pose2d::new(-40.0, -5.0, 0.0)).unwrap();
        for y in 0..grid.height() {
            for x in 0..grid.width() {
                let coord = GridCoord {
                    x: x as isize,
                    y: y as isize,
                };
                let world = grid.grid_to_world(coord);
                if world.y.abs() >= 2.0 {
                    grid.mark_occupied(coord);
                } else {
                    grid.mark_free(coord);
                }
            }
        }
        let config = HybridLocalizerConfig {
            lidar_anisotropic: true,
            ..HybridLocalizerConfig::default()
        };
        let corridor = HybridLocalizer::new(grid, Pose2d::IDENTITY, config).unwrap();
        let beams = 180;
        let ranges_m: Vec<f64> = (0..beams)
            .map(|b| {
                let angle = TAU * b as f64 / beams as f64;
                let s = angle.sin().abs();
                if s > 0.1 {
                    (2.0 / s).min(12.0)
                } else {
                    f64::INFINITY
                }
            })
            .collect();
        let scan = LaserScan2d {
            time_s: 0.0,
            frame: FrameId::new("laser"),
            angle_min_rad: 0.0,
            angle_increment_rad: TAU / beams as f64,
            range_min_m: 0.05,
            range_max_m: 12.0,
            ranges_m,
        };
        let points = scan_points_2d(&scan, 180);
        let c = corridor.match_covariance(&points, Pose2d::IDENTITY, Pose2d::IDENTITY);
        assert!(c[0][0] > 50.0 * c[1][1], "{c:?}");
        assert!(c[1][1] <= 0.011, "{c:?}");

        // The closed room with a pillar constrains both directions.
        let truth = Pose2d::new(14.0, -0.7, 0.0);
        let room = HybridLocalizer::new(room_map(), truth, config).unwrap();
        let points = scan_points_2d(&scan_at(truth), 180);
        let c = room.match_covariance(&points, Pose2d::IDENTITY, truth);
        assert!(c[0][0] < 3.0 * c[1][1] && c[1][1] < 3.0 * c[0][0], "{c:?}");
    }

    #[test]
    fn relocalizing_in_a_corridor_keeps_the_dead_reckoned_position_along_it() {
        // A 60 m corridor, 4 m wide, along x: a scan pins y and yaw only.
        // (In this ideal corridor the matcher also stays at its seed without
        // the degenerate-direction rule; the rule matters where a nearly
        // featureless street lets the match slide, as in example 152's
        // Nishi-Shinjuku. This guards the property, not the mechanism.)
        let mut grid = OccupancyGrid::new(800, 100, 0.1, Pose2d::new(-40.0, -5.0, 0.0)).unwrap();
        for y in 0..grid.height() {
            for x in 0..grid.width() {
                let coord = GridCoord {
                    x: x as isize,
                    y: y as isize,
                };
                if grid.grid_to_world(coord).y.abs() >= 2.0 {
                    grid.mark_occupied(coord);
                } else {
                    grid.mark_free(coord);
                }
            }
        }
        let beams = 180;
        let scan = LaserScan2d {
            time_s: 0.0,
            frame: FrameId::new("laser"),
            angle_min_rad: 0.0,
            angle_increment_rad: TAU / beams as f64,
            range_min_m: 0.05,
            range_max_m: 12.0,
            ranges_m: (0..beams)
                .map(|b| {
                    let s = (TAU * b as f64 / beams as f64).sin().abs();
                    if s > 0.1 {
                        (2.0 / s).min(12.0)
                    } else {
                        f64::INFINITY
                    }
                })
                .collect(),
        };
        // The robot is at the origin; dead reckoning has it 3 m down the
        // corridor and 0.6 m off its centre line.
        let estimate = Pose2d::new(3.0, 0.6, 0.0);
        let config = HybridLocalizerConfig {
            lidar_anisotropic: true,
            amcl: AmclConfig {
                particle_count: 200,
                ..AmclConfig::default()
            },
            ..HybridLocalizerConfig::default()
        };
        let mut localizer = HybridLocalizer::new(grid, estimate, config).unwrap();
        for _ in 0..3 {
            localizer
                .update_gnss(Some(&good_fix(3.0, 0.6)), 0.0)
                .unwrap();
        }
        for step in 0..3 {
            localizer.update_gnss(None, step as f64).unwrap();
        }
        assert!(localizer.lidar_searching());
        localizer
            .update_lidar(&scan, Pose2d::IDENTITY, Pose2d::IDENTITY, 4.0)
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::Lidar);
        let pose = localizer.pose();
        // Across the corridor the scan corrects it; along it nothing can,
        // so the relocalization must not move it either way.
        assert!(pose.y_m.abs() < 0.2, "{pose:?}");
        assert!((pose.x_m - 3.0).abs() < 0.3, "{pose:?}");
    }

    #[test]
    fn a_lost_robots_wide_search_must_agree_with_a_recent_rtk_float() {
        // As in the test below: the robot stands in the room at the truth,
        // dead reckoning put the estimate 9.7 m north. A float solution
        // arrives just before the search, either near the truth (the wide
        // search's match agrees) or near the estimate (it does not).
        let truth = Pose2d::new(14.0, -0.7, 0.0);
        let estimate = Pose2d::new(14.0, 9.0, 0.0);
        let run = |float_at: (f64, f64)| {
            let config = HybridLocalizerConfig {
                amcl: AmclConfig {
                    particle_count: 200,
                    ..AmclConfig::default()
                },
                lidar_lost_search_window_m: 15.0,
                lidar_lost_search_gnss_check_s: 30.0,
                enter_gnss_min_kind: FixKind::Fixed,
                ..HybridLocalizerConfig::default()
            };
            let mut localizer = HybridLocalizer::new(room_map(), estimate, config).unwrap();
            for step in 0..3 {
                localizer.update_gnss(None, step as f64).unwrap();
            }
            let float = AbsolutePositionFix {
                horizontal_std_m: 0.5,
                kind: FixKind::Float,
                ..good_fix(float_at.0, float_at.1)
            };
            localizer.update_gnss(Some(&float), 3.0).unwrap();
            let mut scans = 0;
            while localizer.source() != LocalizationSource::Lidar && scans < 120 {
                localizer
                    .update_lidar(&scan_at(truth), Pose2d::IDENTITY, Pose2d::IDENTITY, 4.0)
                    .unwrap();
                scans += 1;
            }
            localizer.source()
        };
        assert_eq!(run((14.0, -0.5)), LocalizationSource::Lidar);
        assert_eq!(run((14.0, 9.0)), LocalizationSource::DeadReckoning);
    }

    #[test]
    fn a_lost_robot_widens_its_search_only_when_asked() {
        // The robot stands in the room; dead reckoning put it 9.7 m north,
        // beyond the normal 6 m relocalization window.
        let truth = Pose2d::new(14.0, -0.7, 0.0);
        let estimate = Pose2d::new(14.0, 9.0, 0.0);
        let run = |lost_window_m: f64| {
            let config = HybridLocalizerConfig {
                amcl: AmclConfig {
                    particle_count: 200,
                    ..AmclConfig::default()
                },
                lidar_lost_search_window_m: lost_window_m,
                ..HybridLocalizerConfig::default()
            };
            let mut localizer = HybridLocalizer::new(room_map(), estimate, config).unwrap();
            for _ in 0..3 {
                localizer
                    .update_gnss(Some(&good_fix(14.0, 9.0)), 0.0)
                    .unwrap();
            }
            for step in 0..3 {
                localizer.update_gnss(None, step as f64).unwrap();
            }
            assert!(localizer.lidar_searching());
            let mut scans = 0;
            while localizer.source() != LocalizationSource::Lidar && scans < 120 {
                localizer
                    .update_lidar(&scan_at(truth), Pose2d::IDENTITY, Pose2d::IDENTITY, 4.0)
                    .unwrap();
                scans += 1;
            }
            // Then a few scans of ordinary tracking.
            if localizer.source() == LocalizationSource::Lidar {
                for _ in 0..10 {
                    localizer
                        .update_lidar(&scan_at(truth), Pose2d::IDENTITY, Pose2d::IDENTITY, 5.0)
                        .unwrap();
                }
            }
            (localizer.source(), localizer.pose(), scans)
        };
        let (source, _, _) = run(0.0);
        assert_eq!(source, LocalizationSource::DeadReckoning);
        let (source, pose, scans) = run(15.0);
        assert_eq!(source, LocalizationSource::Lidar);
        assert!(scans <= LOST_SEARCH_AFTER_ATTEMPTS + 1, "{scans}");
        assert!(
            (pose.x_m - truth.x_m).hypot(pose.y_m - truth.y_m) < 0.3,
            "{pose:?}"
        );
    }

    #[test]
    fn rtk_fixed_fixes_and_moving_base_headings_tighten_the_estimate() {
        let mut localizer = HybridLocalizer::new(
            room_map(),
            Pose2d::new(-50.0, 0.0, 0.0),
            HybridLocalizerConfig::default(),
        )
        .unwrap();
        let fixed = AbsolutePositionFix {
            horizontal_std_m: 0.01,
            kind: FixKind::Fixed,
            ..good_fix(-50.2, 0.1)
        };
        for _ in 0..10 {
            localizer.update_gnss(Some(&fixed), 0.0).unwrap();
        }
        let pose = localizer.pose();
        assert!(
            (pose.x_m + 50.2).abs() < 0.01 && (pose.y_m - 0.1).abs() < 0.01,
            "{pose:?}"
        );
        assert!(localizer.ekf().covariance()[0][0] < 1.0e-3);
        let heading = AbsoluteHeadingFix {
            time_s: 0.0,
            yaw_rad: 0.05,
            yaw_std_rad: 0.005,
        };
        assert!(localizer.update_gnss_heading(&heading).unwrap());
        assert!((localizer.pose().yaw_rad - 0.05).abs() < 0.01);
        // A wild heading is gated out.
        let wild = AbsoluteHeadingFix {
            yaw_rad: 2.5,
            ..heading
        };
        assert!(!localizer.update_gnss_heading(&wild).unwrap());
    }

    #[test]
    fn outside_the_map_gnss_loss_falls_back_to_dead_reckoning() {
        let mut localizer = HybridLocalizer::new(
            room_map(),
            Pose2d::new(-50.0, 0.0, 0.0),
            HybridLocalizerConfig::default(),
        )
        .unwrap();
        for step in 0..3 {
            localizer.update_gnss(None, step as f64).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        // No map here, so a scan does not start LiDAR mode.
        localizer
            .update_lidar(
                &scan_at(Pose2d::new(-50.0, 0.0, 0.0)),
                Pose2d::IDENTITY,
                Pose2d::IDENTITY,
                3.0,
            )
            .unwrap();
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
    }

    #[test]
    fn gate_rejects_an_nlos_jump_but_an_rtk_fix_resets_it() {
        let config = HybridLocalizerConfig {
            gate_reset_epochs: 4,
            leave_gnss_epochs: 100,
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(-50.0, 0.0, 0.0), config).unwrap();
        for _ in 0..20 {
            localizer
                .update_gnss(Some(&good_fix(-50.0, 0.0)), 0.0)
                .unwrap();
        }
        // A sustained single-point bias never resets a well-localized EKF...
        let jump = good_fix(-50.0, 25.0);
        for _ in 0..10 {
            assert_eq!(
                localizer.update_gnss(Some(&jump), 0.0).unwrap(),
                GnssDecision::RejectedGate
            );
        }
        // ...but an RTK fixed solution that keeps disagreeing does.
        let fixed = AbsolutePositionFix {
            horizontal_std_m: 0.02,
            kind: FixKind::Fixed,
            ..jump
        };
        assert_eq!(
            localizer.update_gnss(Some(&fixed), 0.0).unwrap(),
            GnssDecision::Fused
        );
        for weak in [
            AbsolutePositionFix {
                hdop: 9.0,
                ..good_fix(-50.0, 25.0)
            },
            AbsolutePositionFix {
                satellites_excluded: 4,
                ..good_fix(-50.0, 25.0)
            },
        ] {
            assert_eq!(
                localizer.update_gnss(Some(&weak), 0.0).unwrap(),
                GnssDecision::RejectedQuality
            );
        }
    }

    #[test]
    fn a_gate_reset_outside_gnss_mode_lets_gnss_take_back_over() {
        let config = HybridLocalizerConfig {
            gate_reset_epochs: 4,
            ..HybridLocalizerConfig::default()
        };
        let mut localizer =
            HybridLocalizer::new(room_map(), Pose2d::new(-50.0, 0.0, 0.0), config).unwrap();
        // GNSS drops out: dead reckoning.
        for _ in 0..20 {
            localizer.update_gnss(None, 0.0).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::DeadReckoning);
        // RTK comes back 20 m from the (wrong) estimate.
        let fixed = AbsolutePositionFix {
            horizontal_std_m: 0.02,
            kind: FixKind::Fixed,
            ..good_fix(-50.0, 20.0)
        };
        for _ in 0..40 {
            localizer.update_gnss(Some(&fixed), 1.0).unwrap();
        }
        assert_eq!(localizer.source(), LocalizationSource::Gnss);
        assert!(
            (localizer.pose().y_m - 20.0).abs() < 0.1,
            "{:?}",
            localizer.pose()
        );
    }
}
