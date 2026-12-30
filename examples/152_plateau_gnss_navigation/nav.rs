//! A delivery robot walking real streets: route planning over the PLATEAU
//! footprint, the ray-traced GNSS / libgnss++ RTK pipeline of example 151,
//! a LiDAR prior map rasterized from the city model along the route, and
//! `rne_slam::HybridLocalizer` with the same safety logic.

use crate::avoid::Avoider;
use crate::crowd::{pedestrian_range, Air, Weather, SIGNAL_CYCLE_S};
use crate::explain::{Explainer, Status};
use crate::gnss::{GnssOutput, RobotGnss, SolutionLabel, BODY_HEIGHT_M};
use crate::lidar3d::{self, WhenToApply};
use crate::passes;
use crate::plateau::PlateauCity;
use crate::traffic::{vehicle_range, vehicle_range_planar, Movers, Street};
use crate::ways::{Line, Signal};
use rne_core::DeterministicRng;
use rne_gnss::{
    BodyPose, Constellation, GnssScene, PhaseOutageConfig, ReceiverConfig, SignalConfig,
    SignalPath, TraceConfig, UnmodelledLossConfig, UnmodelledPathConfig,
};
use rne_math::Vec3;
use rne_nav::{
    pure_pursuit_follow, FrameId, GridCoord, LaserScan2d, OccupancyGrid, Path2d, Pose2d,
    PurePursuitConfig, VelocityCommand2d,
};
use rne_slam::{
    AbsoluteHeadingFix, AbsolutePositionFix, AmclConfig, FactorGraphConfig, FactorGraphLocalizer,
    FixKind, GnssDecision, HybridLocalizer, HybridLocalizerConfig, LastingErrors, LikelihoodConfig,
    LocalizationSource, PointCloudMap,
};
use std::collections::BinaryHeap;
use std::f64::consts::TAU;

pub(crate) mod replay;

const DT_S: f64 = 0.05;
/// Squared Mahalanobis distance (2 DOF) that holds 99.7 %.
const CLAIM_CHI_SQUARE: f64 = 11.6;
const LIDAR_EVERY_TICKS: usize = 2;
pub(crate) const LIDAR_HEIGHT_M: f64 = 0.3;
const LIDAR_BEAMS: usize = 360;
pub(crate) const LIDAR_RANGE_M: f64 = 40.0;
const LIDAR_NOISE_M: f64 = 0.02;
const MAP_RESOLUTION_M: f64 = 0.1;
/// Prior-map cells farther than this from the route are left unknown.
const MAP_CORRIDOR_M: f64 = LIDAR_RANGE_M + 4.0;
/// Route planning grid and clearance.
const PLAN_CELL_M: f64 = 1.0;
/// How long the robot drives on by its wheels alone. A planar LiDAR loses a
/// wide junction full of people and vehicles for a few metres; the wheels, 1 %
/// off, carry the robot across, where standing in it nothing would find it.
const MAX_DEAD_RECKONING_S: f64 = 10.0;
/// The same with the 3D LiDAR, which loses the map only where it has not been
/// placed yet or the map ends.
const MAX_DEAD_RECKONING_3D_S: f64 = 3.0;
/// The hybrid keeps driving on dead reckoning past that
/// while its position uncertainty stays under this, m...
const STOP_SIGMA_M: f64 = 1.0;
/// ...but no longer than this, s.
const MAX_DEAD_RECKONING_PLACED_S: f64 = 30.0;
const STOP_DISTANCE_M: f64 = 0.6;
/// Constellation time at the start of the run (sets the sky geometry), without
/// `--sky-hours`.
const SKY_EPOCH_S: f64 = 20_000.0;
/// Give up after this much simulated time, or two seconds a metre of route
/// if that is longer.
const TIMEOUT_S: f64 = 1_800.0;
const TIMEOUT_S_PER_M: f64 = 2.0;

/// Options for one run.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RunOptions {
    /// Withhold satellites the city model predicts are hidden before RTK.
    pub map_aided_gnss: bool,
    /// Include QZSS.
    pub qzss: bool,
    /// Include BeiDou too (with QZSS).
    pub beidou: bool,
    /// Record frames for the 3D render.
    pub record: bool,
    /// Use the sliding-window factor graph instead of the hybrid arbiter.
    pub factor_graph: bool,
    /// Pedestrians and rain.
    pub weather: Weather,
    /// Noise realization: 0 is the documented run; others reseed the
    /// receiver, the sensors and the crowd.
    pub seed: u64,
    /// Localize with a 16-ring 3D LiDAR matched against a point-cloud map of
    /// the mesh, instead of the planar slice.
    pub lidar3d: bool,
    /// Walk around people (`avoid.rs`) instead of stopping for them.
    pub avoid: bool,
    /// Also run a localizer that never sees GNSS (the same LiDAR and wheels)
    /// and record where it thinks the robot is: what GNSS adds, side by side.
    pub ghost: bool,
    /// Start the localizers 25 m from the truth (sigma 30 m), as if switched
    /// on somewhere unknown.
    pub unknown_start: bool,
    /// Match the 3D scans with lidar_localization_ros2's registration
    /// (`rne_adapter_lidarloc`) instead of `rne_slam::PointCloudMap`.
    pub lidarloc: bool,
    /// How far the localizers allow the prior map's OpenStreetMap objects
    /// to be off, 1-sigma, m (`--osm-map-sigma`; 0: the map is exact).
    pub osm_map_sigma_m: f64,
    /// Keep the scan points near the mapped OSM objects
    /// ([`RunReport::osm_points`], `--osm-remap`).
    pub osm_remap: bool,
    /// Sensors as they behave on a vehicle (`--realistic-sensors`): the gyro
    /// and the wheels err as UrbanNav's did (`urbannav_imu.py`), the wheels
    /// slip half a percent more on wet roads, and each 3D scan is taken over
    /// its 0.1 s sweep while the robot moves, without deskewing. Without it
    /// the bias and the scale are constant and every scan is instantaneous.
    pub realistic_sensors: bool,
}

/// The gyro with `--realistic-sensors`, as measured on UrbanNav Tokyo's two
/// drives: its bias's random walk, rad/s per root second...
const GYRO_BIAS_WALK_RAD_S: f64 = 5.7e-6;
/// ...its angle's, rad per root second...
const GYRO_ANGLE_WALK_RAD: f64 = 3.6e-4;
/// ...and its scale.
const GYRO_SCALE: f64 = 1.003;

/// The wheels' distance error there, m per root metre: 0.09 m over 100 m, on
/// top of their scale.
const WHEEL_WALK_M: f64 = 0.0085;

/// Extra wheel scale on wet roads with `--realistic-sensors`.
const WET_SLIP: f64 = 0.005;

/// The wheels and the gyro: 1 % long and 0.001 rad/s high, with
/// `--realistic-sensors` the errors measured on a real drive and wet-road slip.
struct Odometry {
    /// Its own stream, so that the run's other draws stay as without
    /// `--realistic-sensors`.
    quirks: DeterministicRng,
    realistic: bool,
    gyro_bias_rad_s: f64,
    wheel_scale: f64,
    /// The last command, `(forward m/s, turn rad/s)`.
    last_command: (f64, f64),
}

impl Odometry {
    fn new(options: &RunOptions, reseed: u64) -> Self {
        let wet = options.realistic_sensors && options.weather.rain;
        Self {
            quirks: DeterministicRng::new(0x0B1A5 ^ reseed),
            realistic: options.realistic_sensors,
            gyro_bias_rad_s: 0.001,
            wheel_scale: if wet { 1.01 + WET_SLIP } else { 1.01 },
            last_command: (0.0, 0.0),
        }
    }

    /// The motion a 3D scan's sweep spans, with `--realistic-sensors`.
    fn sweep(&self) -> Option<(f64, f64)> {
        self.realistic.then_some(self.last_command)
    }

    /// The wheels' speed and the gyro's rate over one step of `command`.
    fn read(&mut self, command: &VelocityCommand2d, rng: &mut DeterministicRng) -> (f64, f64) {
        self.last_command = (command.linear_m_s, command.angular_rad_s);
        let (v, w) = self.last_command;
        let (of_wheels, of_gyro) = (gaussian(rng), gaussian(rng));
        if !self.realistic {
            return (
                v * self.wheel_scale + 0.01 * of_wheels,
                w + self.gyro_bias_rad_s + 0.005 * of_gyro,
            );
        }
        self.gyro_bias_rad_s += GYRO_BIAS_WALK_RAD_S * DT_S.sqrt() * gaussian(&mut self.quirks);
        (
            v * self.wheel_scale + WHEEL_WALK_M * (v.abs() / DT_S).sqrt() * of_wheels,
            GYRO_SCALE * w + self.gyro_bias_rad_s + GYRO_ANGLE_WALK_RAD / DT_S.sqrt() * of_gyro,
        )
    }
}

/// The robot's localizer: the rule-based arbiter or the factor graph.
enum Localizer {
    Hybrid(Box<HybridLocalizer>),
    Graph(Box<FactorGraphLocalizer>),
}

impl Localizer {
    fn pose(&self) -> Pose2d {
        match self {
            Self::Hybrid(h) => h.pose(),
            Self::Graph(g) => g.pose(),
        }
    }

    fn source(&self) -> LocalizationSource {
        match self {
            Self::Hybrid(h) => h.source(),
            Self::Graph(g) => g.source(),
        }
    }

    /// The hybrid's 1-sigma position uncertainty, m (infinite for the
    /// factor graph, which keeps the plain dead-reckoning time limit).
    fn position_sigma_m(&self) -> f64 {
        match self {
            Self::Hybrid(h) => {
                let c = h.ekf().covariance();
                (c[0][0] + c[1][1]).sqrt()
            }
            Self::Graph(_) => f64::INFINITY,
        }
    }

    /// The hybrid's position sigma, m, and how far off by it `truth` lies (squared
    /// Mahalanobis; over [`CLAIM_CHI_SQUARE`] outside the 99.7 % ellipse).
    fn claim(&self, truth: Pose2d) -> Option<(f64, f64)> {
        let Self::Hybrid(h) = self else { return None };
        let [[a, b], [_, d]] = h.position_covariance_m2();
        let (x, y) = (h.pose().x_m - truth.x_m, h.pose().y_m - truth.y_m);
        let off = (d * x * x - 2.0 * b * x * y + a * y * y) / (a * d - b * b);
        Some(((a + d).sqrt(), off))
    }

    /// The odometry scale the hybrid calibrated (1 for the factor graph).
    fn odometry_scale(&self) -> f64 {
        match self {
            Self::Hybrid(h) => h.odometry_scale(),
            Self::Graph(_) => 1.0,
        }
    }

    /// The gyro bias the hybrid calibrated, rad/s (0 for the factor graph).
    fn gyro_bias_rad_s(&self) -> f64 {
        match self {
            Self::Hybrid(h) => h.gyro_bias_rad_s(),
            Self::Graph(_) => 0.0,
        }
    }

    fn predict(&mut self, dt_s: f64, v: f64, w: f64) {
        match self {
            Self::Hybrid(h) => h.predict(dt_s, v, w).expect("predict"),
            Self::Graph(g) => g.predict(dt_s, v, w),
        }
    }

    /// Feeds a GNSS epoch; the hybrid's verdict on it, if it judges.
    fn update_gnss(
        &mut self,
        fix: Option<&AbsolutePositionFix>,
        heading: Option<&AbsoluteHeadingFix>,
        t: f64,
    ) -> Option<GnssDecision> {
        match self {
            Self::Hybrid(h) => {
                let decision = h.update_gnss(fix, t).expect("gnss");
                if let Some(heading) = heading {
                    h.update_gnss_heading(heading).expect("heading");
                }
                Some(decision)
            }
            Self::Graph(g) => {
                g.update_gnss(fix, t);
                if let Some(heading) = heading {
                    g.update_gnss_heading(heading);
                }
                None
            }
        }
    }

    /// The LiDAR's state in words: the latest 3D match's fit, or the particle
    /// filter's mean score with the planar scan.
    fn lidar_words(&self, fit3d: Option<f64>, open_ground: bool) -> String {
        if open_ground {
            return "LiDAR: only open ground in reach, nothing to pin the position".to_string();
        }
        match (self, fit3d) {
            (_, Some(fit)) => format!(
                "LiDAR: {:.0} % of the 3D scan on mapped surfaces",
                100.0 * fit
            ),
            (Self::Hybrid(h), None) => h.last_amcl_update().map_or_else(
                || "LiDAR: not tracking (GNSS in charge)".to_string(),
                |u| format!("LiDAR: map match score {:.2}", u.mean_score),
            ),
            (Self::Graph(_), None) => "LiDAR: planar scan matched every 0.1 s".to_string(),
        }
    }

    /// Every [`lidar3d::LIDAR3D_PERIOD_S`], takes a 3D scan from the true pose
    /// (`sensed`: the pedestrians, rain and the pose), matches it against
    /// the point-cloud map and feeds the match (see [`Self::match_lidar3d`]).
    /// Returns the scan, reduced for matching, when one was taken.
    fn update_lidar3d(
        &mut self,
        map: &PointCloudMap,
        city: &PlateauCity,
        sensed: (&Movers, Weather, Pose2d, Option<(f64, f64)>),
        t: f64,
        state: &mut Lidar3dState,
    ) -> Option<Vec<Vec3>> {
        if t - state.last_scan_s < lidar3d::LIDAR3D_PERIOD_S - 1.0e-6 {
            return None;
        }
        state.last_scan_s = t;
        let (movers, weather, truth, sweep) = sensed;
        let ground = city.ground_m(truth.x_m, truth.y_m);
        let points = lidar3d::scan(city, movers, weather, truth, ground, sweep, &mut state.rng);
        let detect = lidar3d::detects_fog();
        let filtering = lidar3d::weather_filtering();
        let kept =
            (detect || filtering != WhenToApply::Off).then(|| lidar3d::weather_filter(&points));
        let foggy = match &kept {
            Some(kept) if detect => {
                let share = lidar3d::fog_share(&points, kept);
                let farthest = lidar3d::farthest_m(&points);
                state.fog.update(share, farthest, lidar3d::LIDAR3D_PERIOD_S)
            }
            _ => false,
        };
        state.foggy_scans += usize::from(foggy);
        state.matching.foggy = foggy;
        let filter = match filtering {
            WhenToApply::Off => false,
            WhenToApply::Always => true,
            WhenToApply::InFog => foggy,
        };
        let points = match kept {
            Some(kept) if filter => lidar3d::downsample(&kept),
            _ => lidar3d::downsample(&points),
        };
        state.scans += 1;
        self.match_lidar3d(map, city, &points, t, &mut state.matching);
        Some(points)
    }

    /// Matches a scan against the point-cloud map and feeds the match: from
    /// the estimate while tracking or while GNSS is in charge, over the
    /// search window (once a second) while the hybrid is dead reckoning.
    fn match_lidar3d(
        &mut self,
        map: &PointCloudMap,
        city: &PlateauCity,
        points: &[Vec3],
        t: f64,
        state: &mut MatchState,
    ) {
        let MatchState {
            last_search_s,
            last_global_s,
            localized,
            last_fit,
            open_ground,
            lidarloc,
            foggy,
            innovations,
            last_fixed_s,
            pass,
            own_error,
            learnt_offset_m,
        } = state;
        let spread = match lidar3d::match_spread() {
            WhenToApply::Off => false,
            WhenToApply::Always => true,
            WhenToApply::InFog => *foggy,
        };
        let pose = self.pose();
        let z = city.ground_m(pose.x_m, pose.y_m) + lidar3d::SENSOR_HEIGHT_M;
        let pose = passes::on_the_map(pose, *learnt_offset_m);
        let tracked_by_lidarloc = lidarloc.is_some();
        if let Self::Hybrid(h) = self {
            let c = h.ekf().covariance();
            *localized |= (c[0][0] + c[1][1]).sqrt() < PLACED_SIGMA_M;
        }
        let dead_reckoning =
            matches!(self, Self::Hybrid(h) if h.source() == LocalizationSource::DeadReckoning);
        // While tracking, the localizer gates each match against the estimate.
        let min_fit = if matches!(self, Self::Hybrid(h) if h.source() == LocalizationSource::Lidar)
        {
            lidar3d::MIN_FIT_TRACKING
        } else {
            lidar3d::MIN_FIT
        };
        let mut global = None;
        if dead_reckoning && !*localized && t - *last_global_s >= GLOBAL_SEARCH_PERIOD_S {
            if let Some(loc) = lidarloc.as_mut() {
                *last_global_s = t;
                global = lidar3d::lidarloc_global(loc, map, points, t);
            }
        }
        let mut with_map_error = |m| {
            let m = lidar3d::with_wall_error(map, points, m);
            let m = own_error.as_ref().map_or(m, |own| own.misplaced(m));
            if let Some(pass) = pass {
                pass.matched(&m);
            }
            passes::corrected(m, learnt_offset_m)
        };
        let mut raw = || match lidarloc {
            Some(loc) => lidar3d::lidarloc_match(loc, map, points, pose, z, t),
            None => map.match_scan(points, pose, z, &lidar3d::match_config()),
        };
        let mut local = || {
            let m = raw().and_then(|m| {
                if spread {
                    lidar3d::with_spread(map, points, m, pose, z)
                } else {
                    Some(m)
                }
            });
            *open_ground = m
                .as_ref()
                .is_some_and(|m| lidar3d::fits(m, min_fit) && !lidar3d::acceptable(m, min_fit));
            m.filter(|m| lidar3d::acceptable_from(m, pose, min_fit))
        };
        match self {
            Self::Hybrid(h) => match h.source() {
                // While GNSS is in charge a match that agrees with it takes
                // over (with `lidar_keeps_charge`; ignored otherwise).
                LocalizationSource::Lidar | LocalizationSource::Gnss => {
                    let m = local().map(|m| {
                        if *foggy {
                            lidar3d::loosened_for_dense_fog(m)
                        } else {
                            m
                        }
                    });
                    let tracking = *foggy && h.source() == LocalizationSource::Lidar;
                    let m = if tracking {
                        let anchored = t - *last_fixed_s <= SLIP_FIXED_RECENT_S;
                        m.filter(|m| !(slipping(innovations, m, pose, t) && anchored))
                    } else {
                        innovations.clear();
                        m
                    };
                    *last_fit = m.map(|m| m.fit_fraction);
                    let m = m.map(&mut with_map_error);
                    h.update_lidar_match(m.as_ref(), t).expect("lidar");
                }
                // Until the robot has first been placed (an unknown start),
                // lidar_localization_ros2 searches the whole map every 5 s;
                // not later, since the suburb's rows of similar houses hold
                // other places that fit as well as the right one. Once
                // placed, it keeps tracking every scan from the odometry
                // bridge (and re-acquires locally on its own), and without a
                // match `rne_slam` searches the window once a second.
                LocalizationSource::DeadReckoning if tracked_by_lidarloc => {
                    let mut m = global;
                    if m.is_none() && *localized {
                        m = local();
                        if m.is_none() && t - *last_search_s >= 1.0 {
                            *last_search_s = t;
                            m = lidar3d::search(map, points, pose, z, h.lidar_search_window_m());
                        }
                    }
                    *last_fit = m.map(|m| m.fit_fraction);
                    let m = m.map(with_map_error);
                    h.update_lidar_match(m.as_ref(), t).expect("lidar");
                }
                LocalizationSource::DeadReckoning if t - *last_search_s >= 1.0 => {
                    *last_search_s = t;
                    local();
                    let found = lidar3d::search(map, points, pose, z, h.lidar_search_window_m());
                    *last_fit = found.map(|m| m.fit_fraction);
                    let found = found.map(with_map_error);
                    h.update_lidar_match(found.as_ref(), t).expect("lidar");
                }
                _ => {}
            },
            Self::Graph(g) => {
                // The graph has no gate of its own, only a Huber kernel: a
                // match that leaves the seed is a registration gone wrong.
                let m = local().filter(|m| lidar3d::keeps_to(m, pose));
                *last_fit = m.map(|m| m.fit_fraction);
                if let Some(m) = m {
                    let m = own_error.as_ref().map_or(m, |own| own.misplaced(m));
                    g.update_lidar_match(&m, t);
                }
            }
        }
    }

    fn update_lidar(&mut self, scan: &LaserScan2d, odom: Pose2d, t: f64) {
        match self {
            Self::Hybrid(h) => {
                h.update_lidar(scan, odom, Pose2d::IDENTITY, t)
                    .expect("lidar");
            }
            Self::Graph(g) => g.update_lidar(scan, odom, Pose2d::IDENTITY, t),
        }
    }
}

/// The 3D LiDAR's noise stream and timing.
struct Lidar3dState {
    rng: DeterministicRng,
    last_scan_s: f64,
    matching: MatchState,
    /// `--weather-filter auto`'s judgement of the air.
    fog: lidar3d::FogDetector,
    /// Scans taken, and those found in dense fog.
    scans: usize,
    foggy_scans: usize,
}

/// [`TIMEOUT_S`], or [`TIMEOUT_S_PER_M`] a metre of the route if longer.
fn timeout_s(route: &[(f64, f64)]) -> f64 {
    let route_m: f64 = route
        .windows(2)
        .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
        .sum();
    TIMEOUT_S.max(TIMEOUT_S_PER_M * route_m)
}

/// Window, seconds, of [`slipping`].
const SLIP_WINDOW_S: f64 = 1.0;

/// How recently, seconds, an RTK fixed solution must have arrived for
/// [`slipping`] matches to be held back: under open sky the fixes catch
/// the robot once the matches stop, while among buildings the loosened
/// matches are all that holds it.
const SLIP_FIXED_RECENT_S: f64 = 5.0;

/// Largest mean normalized squared innovation of the fog-loosened matches
/// over [`SLIP_WINDOW_S`] (an honest covariance would average 2; the
/// loosened one, while tracking holds, averages 0.04).
const SLIP_MAX_MEAN: f64 = 1.0;

/// Whether the fog-loosened matches keep pulling the estimate harder than
/// their covariance allows: each passes the hybrid's gate, but together
/// they drag the estimate off the map's structure. Records `m`'s
/// normalized squared innovation against `estimate` (matches the gate
/// would reject anyway are left out) and judges the window's mean.
fn slipping(
    window: &mut std::collections::VecDeque<(f64, f64)>,
    m: &rne_slam::PointCloudMatch,
    estimate: Pose2d,
    t: f64,
) -> bool {
    let (dx, dy) = (m.pose.x_m - estimate.x_m, m.pose.y_m - estimate.y_m);
    let [[a, b], [_, d]] = m.position_covariance_m2;
    let det = a * d - b * b;
    if det <= 0.0 {
        return false;
    }
    let nis = (d * dx * dx - 2.0 * b * dx * dy + a * dy * dy) / det;
    if nis <= 16.0 {
        window.push_back((t, nis));
    }
    while window
        .front()
        .is_some_and(|(at, _)| *at < t - SLIP_WINDOW_S)
    {
        window.pop_front();
    }
    !window.is_empty()
        && window.iter().map(|(_, v)| v).sum::<f64>() / window.len() as f64 > SLIP_MAX_MEAN
}

/// Position sigma, meters, below which the localizer counts as placed.
const PLACED_SIGMA_M: f64 = 1.0;

/// Seconds between lidar_localization_ros2's global searches while the
/// localizer dead reckons with no match.
const GLOBAL_SEARCH_PERIOD_S: f64 = 5.0;

/// A localizer that never sees GNSS, on the same LiDAR and wheels
/// (`--ghost`): what the robot would know without it.
struct Ghost {
    localizer: Localizer,
    matching: MatchState,
}

impl Ghost {
    fn error_m(&self, truth: Pose2d) -> f64 {
        let p = self.localizer.pose();
        (p.x_m - truth.x_m).hypot(p.y_m - truth.y_m)
    }
}

/// A localizer's 3D matching state.
struct MatchState {
    last_search_s: f64,
    /// When lidar_localization_ros2 last searched the whole map.
    last_global_s: f64,
    /// Whether the localizer has been placed: its position sigma below
    /// [`PLACED_SIGMA_M`] once.
    localized: bool,
    /// Share of the latest scan on mapped surfaces, once one matched.
    last_fit: Option<f64>,
    /// Whether the latest scan fit the map but held nothing that pins the
    /// position (only open ground in reach).
    open_ground: bool,
    /// lidar_localization_ros2's tracking, with `--lidarloc`.
    lidarloc: Option<lidar3d::Tracker>,
    /// Whether [`lidar3d::FogDetector`] finds dense fog in the latest scan.
    foggy: bool,
    /// Times and normalized squared innovations of the latest fog-loosened
    /// matches, over [`SLIP_WINDOW_S`].
    innovations: std::collections::VecDeque<(f64, f64)>,
    /// Time of the latest RTK fixed solution, seconds.
    last_fixed_s: f64,
    /// What this pass sees of the map's offsets, with `--learn-map`.
    pass: Option<passes::PassRecorder>,
    /// How far off this pass's matches are, with `--pass-error`.
    own_error: Option<lidar3d::Warp>,
    /// The map's offset at the latest match, with `--learnt-map`.
    learnt_offset_m: [f64; 2],
}

impl MatchState {
    fn new(lidarloc: Option<lidar3d::Tracker>, seed: u64) -> Self {
        Self {
            last_search_s: f64::NEG_INFINITY,
            last_global_s: f64::NEG_INFINITY,
            localized: false,
            last_fit: None,
            open_ground: false,
            lidarloc,
            foggy: false,
            innovations: std::collections::VecDeque::new(),
            last_fixed_s: f64::NEG_INFINITY,
            pass: None,
            own_error: lidar3d::Warp::of_pass(seed),
            learnt_offset_m: [0.0; 2],
        }
    }

    /// The wheels moved the robot by `step_m`, for `--learn-map`.
    fn note_step(&mut self, step_m: f64, localizer: &Localizer) {
        if let Some(pass) = &mut self.pass {
            pass.step(step_m, localizer.pose().yaw_rad);
        }
    }

    /// Writes the pass of `--learn-map`.
    fn finish_pass(&mut self, localizer: &Localizer) {
        if let Some(pass) = self.pass.take() {
            pass.finish(localizer.odometry_scale());
        }
    }

    /// Notes the time of an RTK fixed solution for the slip check, and the
    /// solution for `--learn-map`.
    fn note_fix(&mut self, fix: Option<&AbsolutePositionFix>, t: f64) {
        if let Some(pass) = &mut self.pass {
            pass.fixed(fix);
        }
        if fix.is_some_and(|f| f.kind == FixKind::Fixed) {
            self.last_fixed_s = t;
        }
    }
}

impl Lidar3dState {
    fn new(reseed: u64, cloud: Option<&lidar3d::Map3d>, options: &RunOptions) -> Self {
        Self {
            rng: DeterministicRng::new(0x3D_11DA ^ reseed),
            last_scan_s: f64::NEG_INFINITY,
            matching: MatchState {
                pass: passes::PassRecorder::from_flag(),
                ..MatchState::new(lidarloc(cloud, options), options.seed)
            },
            fog: lidar3d::FogDetector::default(),
            scans: 0,
            foggy_scans: 0,
        }
    }

    /// Writes the pass of `--learn-map`; returns [`Self::foggy_share`].
    fn finish(&mut self, localizer: &Localizer) -> Option<f64> {
        self.matching.finish_pass(localizer);
        self.foggy_share()
    }

    /// With `--weather-filter auto` or `--match-spread auto`, the share of
    /// the scans found in dense fog.
    fn foggy_share(&self) -> Option<f64> {
        (lidar3d::detects_fog() && self.scans > 0)
            .then(|| self.foggy_scans as f64 / self.scans as f64)
    }
}

/// One recorded instant for the 3D render.
#[derive(Clone, Debug)]
#[cfg_attr(not(feature = "capture"), allow(dead_code))]
pub(crate) struct FrameRecord {
    pub t: f64,
    pub truth: Pose2d,
    pub ground_m: f64,
    pub estimate: Pose2d,
    pub source: LocalizationSource,
    pub label: Option<SolutionLabel>,
    /// The rear antenna's latest epoch.
    pub epoch: Option<rne_gnss::GnssEpoch>,
    /// LiDAR returns in the map frame.
    pub scan: Vec<(f64, f64)>,
    /// Pedestrians and vehicles.
    pub movers: Movers,
    /// Whether it is raining.
    pub rain: bool,
    /// A 3D LiDAR scan in the map frame (with `--lidar3d`).
    pub scan3d: Vec<Vec3>,
    /// What the localizer did and why.
    pub status: Status,
    /// The estimate of the localizer without GNSS (`--ghost`).
    pub ghost: Option<Pose2d>,
}

/// A 3D scan for the render, from its own noise stream so recording does not
/// change the run (empty without `--lidar3d`, and before `--render-from S`, since
/// nothing earlier is drawn).
fn record_scan3d(
    city: &PlateauCity,
    movers: &Movers,
    options: RunOptions,
    truth: Pose2d,
    t: f64,
) -> Vec<Vec3> {
    if !options.lidar3d || seconds("--render-from").is_some_and(|from_s| t + 1.0e-9 < from_s) {
        return Vec::new();
    }
    let ground = city.ground_m(truth.x_m, truth.y_m);
    let mut rng = DeterministicRng::new(0x0005_CA3D);
    let (sin, cos) = truth.yaw_rad.sin_cos();
    let origin = Vec3::new(truth.x_m, truth.y_m, ground + lidar3d::SENSOR_HEIGHT_M);
    let steps = if crate::flags::args().any(|a| a == "--render-overlay") {
        lidar3d::FULL_AZIMUTHS
    } else {
        lidar3d::AZIMUTHS
    };
    let weather = options.weather;
    lidar3d::scan_in_steps(steps, city, movers, weather, truth, ground, None, &mut rng)
        .into_iter()
        .map(|p| origin + Vec3::new(cos * p.x - sin * p.y, sin * p.x + cos * p.y, p.z))
        .collect()
}

/// The number after a flag of the command line.
fn seconds(flag: &str) -> Option<f64> {
    let mut after = crate::flags::args().skip_while(|a| a != flag);
    after.nth(1)?.parse().ok()
}

/// Seconds between recorded frames (`--record-period S`, or 1), and when a
/// recorded run may stop: at `--render-to S`, since nothing later is drawn.
fn recording(options: &RunOptions) -> (f64, f64) {
    let period_s = seconds("--record-period").filter(|s| *s > 0.0);
    let stop_s = seconds("--render-to").filter(|_| options.record);
    (period_s.unwrap_or(1.0), stop_s.unwrap_or(f64::INFINITY))
}

/// The open street cells (nothing overhead below 3 m) around some
/// waypoints, and each cell's distance from the nearest blocked one.
pub(crate) struct PlanGrid {
    origin: (f64, f64),
    cell_m: f64,
    w: usize,
    h: usize,
    clearance_m: Vec<f64>,
}

impl PlanGrid {
    pub(crate) fn new(
        city: &PlateauCity,
        waypoints: &[(f64, f64)],
        cell_m: f64,
        samples: usize,
    ) -> Self {
        let (mut x0, mut y0, mut x1, mut y1) = (
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        );
        for &(x, y) in waypoints {
            x0 = x0.min(x);
            y0 = y0.min(y);
            x1 = x1.max(x);
            y1 = y1.max(y);
        }
        let margin = 150.0;
        let (x0, y0) = (x0 - margin, y0 - margin);
        let w = ((x1 + margin - x0) / cell_m) as usize;
        let h = ((y1 + margin - y0) / cell_m) as usize;
        let center = |i: usize, j: usize| {
            (
                x0 + (i as f64 + 0.5) * cell_m,
                y0 + (j as f64 + 0.5) * cell_m,
            )
        };
        let blocked: Vec<bool> = (0..w * h)
            .map(|k| {
                let (x, y) = center(k % w, k / w);
                (0..samples * samples).any(|n| {
                    let off = |i: usize| ((i as f64 + 0.5) / samples as f64 - 0.5) * cell_m;
                    let (x, y) = (x + off(n % samples), y + off(n / samples));
                    city.mesh
                        .contains(Vec3::new(x, y, city.ground_m(x, y) + 1.0))
                })
            })
            .collect();
        // Distance to the nearest blocked cell (two-pass chamfer).
        let mut clearance = vec![f64::INFINITY; w * h];
        for k in 0..w * h {
            if blocked[k] {
                clearance[k] = 0.0;
            }
        }
        let diag = std::f64::consts::SQRT_2;
        for j in 0..h {
            for i in 0..w {
                let k = j * w + i;
                let mut best = clearance[k];
                if i > 0 {
                    best = best.min(clearance[k - 1] + 1.0);
                }
                if j > 0 {
                    best = best.min(clearance[k - w] + 1.0);
                    if i > 0 {
                        best = best.min(clearance[k - w - 1] + diag);
                    }
                    if i + 1 < w {
                        best = best.min(clearance[k - w + 1] + diag);
                    }
                }
                clearance[k] = best;
            }
        }
        for j in (0..h).rev() {
            for i in (0..w).rev() {
                let k = j * w + i;
                let mut best = clearance[k];
                if i + 1 < w {
                    best = best.min(clearance[k + 1] + 1.0);
                }
                if j + 1 < h {
                    best = best.min(clearance[k + w] + 1.0);
                    if i + 1 < w {
                        best = best.min(clearance[k + w + 1] + diag);
                    }
                    if i > 0 {
                        best = best.min(clearance[k + w - 1] + diag);
                    }
                }
                clearance[k] = best;
            }
        }
        clearance.iter_mut().for_each(|c| *c *= cell_m);
        Self {
            origin: (x0, y0),
            cell_m,
            w,
            h,
            clearance_m: clearance,
        }
    }

    /// The centre of cell `k`.
    fn center(&self, k: usize) -> (f64, f64) {
        (
            self.origin.0 + ((k % self.w) as f64 + 0.5) * self.cell_m,
            self.origin.1 + ((k / self.w) as f64 + 0.5) * self.cell_m,
        )
    }

    /// The nearest cell to a point, within 80 m, where `ok(centre,
    /// clearance)` holds.
    fn snap(&self, (x, y): (f64, f64), ok: &dyn Fn((f64, f64), f64) -> bool) -> usize {
        let i = ((x - self.origin.0) / self.cell_m) as usize;
        let j = ((y - self.origin.1) / self.cell_m) as usize;
        let reach = (80.0 / self.cell_m) as i64;
        let mut best = (usize::MAX, f64::INFINITY);
        for dj in -reach..=reach {
            for di in -reach..=reach {
                let (ii, jj) = (i as i64 + di, j as i64 + dj);
                if ii < 0 || jj < 0 || ii >= self.w as i64 || jj >= self.h as i64 {
                    continue;
                }
                let k = jj as usize * self.w + ii as usize;
                let d = ((di * di + dj * dj) as f64).sqrt();
                if d < best.1 && ok(self.center(k), self.clearance_m[k]) {
                    best = (k, d);
                }
            }
        }
        best.0
    }

    /// The cheapest way from one point to another: `cost(centre, clearance)`
    /// is a cell's cost per metre (at least 1), or `None` where it is
    /// closed. The ends are snapped to cells where `ok` holds.
    pub(crate) fn leg(
        &self,
        (from, to): ((f64, f64), (f64, f64)),
        ok: &dyn Fn((f64, f64), f64) -> bool,
        cost: &dyn Fn((f64, f64), f64) -> Option<f64>,
    ) -> Vec<(f64, f64)> {
        let costs: Vec<f64> = (0..self.w * self.h)
            .map(|k| cost(self.center(k), self.clearance_m[k]).unwrap_or(f64::INFINITY))
            .collect();
        astar(
            self.w,
            self.h,
            &costs,
            self.snap(from, ok),
            self.snap(to, ok),
        )
        .into_iter()
        .map(|k| self.center(k))
        .collect()
    }
}

/// A cell's cost by its distance from the nearest wall: it needs 1.5 m and
/// prefers 4 m or more.
fn facade_cost(clearance_m: f64) -> Option<f64> {
    (clearance_m >= 1.5).then(|| 1.0 + 3.0 * (4.0 - clearance_m).max(0.0))
}

/// Whether nothing the LiDAR would see stands within [`STOP_DISTANCE_M`] of the
/// route, where the robot would stop for good.
pub(crate) fn route_is_free(route: &[(f64, f64)], solid: impl Fn(f64, f64) -> bool) -> bool {
    const STEP_M: f64 = 0.1;
    let reach = (STOP_DISTANCE_M / STEP_M).round() as i32;
    let line = Line::new(route.to_vec());
    let stations = (line.length_m() / (2.0 * STEP_M)) as usize;
    (0..=stations).all(|n| {
        let (x, y, _) = line.beside(2.0 * STEP_M * n as f64, 0.0);
        (-reach..=reach).all(|i| {
            (-reach..=reach).all(|j| {
                i * i + j * j > reach * reach
                    || !solid(x + STEP_M * f64::from(i), y + STEP_M * f64::from(j))
            })
        })
    })
}

/// Plans a walking route through the given ENU waypoints over the open
/// street, preferring to keep clear of facades and blind to sidewalks and
/// carriageways ([`crate::ways`] plans with them).
pub(crate) fn plan_route(city: &PlateauCity, waypoints: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let grid = PlanGrid::new(city, waypoints, PLAN_CELL_M, 1);
    let mut route: Vec<(f64, f64)> = Vec::new();
    for pair in waypoints.windows(2) {
        let leg = grid.leg((pair[0], pair[1]), &|_, c| c >= 3.0, &|_, c| facade_cost(c));
        for p in simplify(&leg, 0.4) {
            if route.last() != Some(&p) {
                route.push(p);
            }
        }
    }
    route
}

/// `costs` is each cell's cost per step into it (infinite where closed).
fn astar(w: usize, h: usize, costs: &[f64], start: usize, goal: usize) -> Vec<usize> {
    #[derive(PartialEq)]
    struct Node(f64, usize);
    impl Eq for Node {}
    impl Ord for Node {
        fn cmp(&self, other: &Self) -> std::cmp::Ordering {
            other.0.total_cmp(&self.0).then(other.1.cmp(&self.1))
        }
    }
    impl PartialOrd for Node {
        fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
            Some(self.cmp(other))
        }
    }
    let goal_xy = ((goal % w) as f64, (goal / w) as f64);
    let heuristic = |k: usize| ((k % w) as f64 - goal_xy.0).hypot((k / w) as f64 - goal_xy.1);
    let mut cost = vec![f64::INFINITY; w * h];
    let mut parent = vec![usize::MAX; w * h];
    let mut open = BinaryHeap::new();
    cost[start] = 0.0;
    open.push(Node(heuristic(start), start));
    while let Some(Node(_, k)) = open.pop() {
        if k == goal {
            break;
        }
        let (i, j) = ((k % w) as i64, (k / w) as i64);
        for (di, dj) in [
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1),
            (1, 1),
            (1, -1),
            (-1, 1),
            (-1, -1),
        ] {
            let (ii, jj) = (i + di, j + dj);
            if ii < 0 || jj < 0 || ii >= w as i64 || jj >= h as i64 {
                continue;
            }
            let n = jj as usize * w + ii as usize;
            if costs[n].is_infinite() {
                continue;
            }
            let step = if di != 0 && dj != 0 {
                std::f64::consts::SQRT_2
            } else {
                1.0
            };
            let c = cost[k] + step * costs[n];
            if c < cost[n] {
                cost[n] = c;
                parent[n] = k;
                open.push(Node(c + heuristic(n), n));
            }
        }
    }
    let mut path = vec![goal];
    let mut k = goal;
    while k != start {
        k = parent[k];
        assert!(k != usize::MAX, "no route between waypoints");
        path.push(k);
    }
    path.reverse();
    path
}

/// Ramer–Douglas–Peucker.
pub(crate) fn simplify(points: &[(f64, f64)], tolerance: f64) -> Vec<(f64, f64)> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let (a, b) = (points[0], points[points.len() - 1]);
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let length = dx.hypot(dy).max(1.0e-9);
    let (index, distance) = points[1..points.len() - 1]
        .iter()
        .enumerate()
        .map(|(i, p)| (i + 1, ((p.0 - a.0) * dy - (p.1 - a.1) * dx).abs() / length))
        .fold((0, 0.0), |best, x| if x.1 > best.1 { x } else { best });
    if distance <= tolerance {
        return vec![a, b];
    }
    let mut left = simplify(&points[..=index], tolerance);
    let right = simplify(&points[index..], tolerance);
    left.pop();
    left.extend(right);
    left
}

/// A hedge's width on the run against the survey: up to this share
/// narrower (trimmed) or wider (grown), fixed per piece.
const HEDGE_WIDTH_CHANGE: f64 = 0.3;
/// How far a beam goes into foliage on average before it returns, m (it
/// passes through a 0.8 m hedge about one time in fourteen).
const FOLIAGE_DEPTH_M: f64 = 0.3;

/// The hedges as the planar LiDAR sees them on a run, against the survey
/// the prior map has: each piece trimmed or grown by up to
/// [`HEDGE_WIDTH_CHANGE`] of its width, and leaves that beams go into
/// ([`FOLIAGE_DEPTH_M`]). `None` without hedges.
pub(crate) struct Foliage {
    /// The map with the hedges as they are now.
    world: OccupancyGrid,
    /// Which of `world`'s cells are foliage.
    mask: Vec<bool>,
}

impl Foliage {
    pub(crate) fn new(map: &OccupancyGrid, city: &PlateauCity) -> Option<Self> {
        if city.hedges.is_empty() {
            return None;
        }
        let mut world = map.clone();
        let mut mask = vec![false; map.width() * map.height()];
        let now = |h: &crate::plateau::HedgePiece| {
            let u = lidar3d::unit_hash(u64::from(h.object), 0x4ED6);
            h.width_m * (1.0 + HEDGE_WIDTH_CHANGE * (2.0 * u - 1.0))
        };
        // The cells around a piece, with their centres.
        let cells = |h: &crate::plateau::HedgePiece, width: f64| {
            let reach = 0.5 * h.length_m.hypot(width) + map.resolution_m();
            // Clamped to the grid: a piece may reach past its edge.
            let index = |v: f64, origin: f64, n: usize| {
                (((v - origin) / map.resolution_m()).floor().max(0.0) as isize).min(n as isize - 1)
            };
            let origin = map.origin();
            let lo = GridCoord {
                x: index(h.center.0 - reach, origin.x_m, map.width()),
                y: index(h.center.1 - reach, origin.y_m, map.height()),
            };
            let hi = GridCoord {
                x: index(h.center.0 + reach, origin.x_m, map.width()),
                y: index(h.center.1 + reach, origin.y_m, map.height()),
            };
            let mut out = Vec::new();
            for y in lo.y..=hi.y {
                for x in lo.x..=hi.x {
                    let coord = GridCoord { x, y };
                    let c = map.grid_to_world(coord);
                    out.push((coord, (c.x, c.y)));
                }
            }
            out
        };
        // Clear the hedges as surveyed, then draw them as they are now.
        for h in city.hedges.iter() {
            for (coord, c) in cells(h, h.width_m) {
                if h.contains(c, h.width_m) {
                    world.mark_free(coord);
                }
            }
        }
        for h in city.hedges.iter() {
            let width = now(h);
            for (coord, c) in cells(h, width) {
                if h.contains(c, width) {
                    world.mark_occupied(coord);
                    mask[coord.y as usize * map.width() + coord.x as usize] = true;
                }
            }
        }
        Some(Self { world, mask })
    }
}

/// How sure the prior map is of an OpenStreetMap object with
/// `--osm-map-sigma`, log-odds: occupancy probability 0.657, still
/// occupied for the planner and the avoidance layer (0.65) but below a
/// once-marked PLATEAU cell (0.70), so the likelihood field can tell them
/// apart with [`OSM_UNCERTAIN_PROBABILITY`] and [`CERTAIN_PROBABILITY`].
const OSM_MAP_LOG_ODDS: f64 = 0.65;

/// Likelihood-field threshold for an uncertain (OpenStreetMap) obstacle.
const OSM_UNCERTAIN_PROBABILITY: f64 = 0.65;

/// Likelihood-field threshold for a certain obstacle when OpenStreetMap
/// objects are marked uncertain.
const CERTAIN_PROBABILITY: f64 = 0.68;

/// How far the localizers allow the prior map's OpenStreetMap objects to
/// be off, 1-sigma, m: `--osm-map-sigma <m>`, else 0 (the map is exact).
/// See `LikelihoodConfig::uncertain_position_sigma_m`.
pub(crate) fn osm_map_sigma_m() -> f64 {
    crate::flags::args()
        .skip_while(|a| a != "--osm-map-sigma")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .filter(|v: &f64| *v >= 0.0)
        .unwrap_or(0.0)
}

/// `--pointcloud-world`, or `--pointcloud-map` (which implies it).
pub(crate) fn pointcloud_world_flag() -> bool {
    crate::flags::args().any(|a| a == "--pointcloud-world" || a == "--pointcloud-map")
}

/// `--pointcloud-map`.
fn pointcloud_map_flag() -> bool {
    crate::flags::args().any(|a| a == "--pointcloud-map")
}

/// With `--pointcloud-world`, the slice the LiDAR scans: PLATEAU's
/// buildings alone, and every cell the point cloud's low returns fall in
/// ([`crate::survey::clutter`]); with `--pointcloud-map` also the prior
/// map, built the same way from every other return.
fn pointcloud_world(
    city: &PlateauCity,
    route: &[(f64, f64)],
) -> Option<(OccupancyGrid, Option<OccupancyGrid>)> {
    if !pointcloud_world_flag() {
        return None;
    }
    let buildings = build_prior_map(&city.buildings_only(), route);
    let (world, map) =
        crate::survey::clutter(city, route).unwrap_or_else(|e| panic!("--pointcloud-world: {e}"));
    let draw = |clutter: &crate::survey::Clutter| {
        let mut slice = buildings.clone();
        let fine = (clutter.cell_m / slice.resolution_m()).round().max(1.0) as isize;
        for &(x, y) in &clutter.cells {
            let corner = (
                x - 0.5 * clutter.cell_m + 0.5 * slice.resolution_m(),
                y - 0.5 * clutter.cell_m + 0.5 * slice.resolution_m(),
            );
            if let Some(c) = slice.world_to_grid(Vec3::new(corner.0, corner.1, 0.0)) {
                for dy in 0..fine {
                    for dx in 0..fine {
                        slice.mark_occupied(GridCoord {
                            x: c.x + dx,
                            y: c.y + dy,
                        });
                    }
                }
            }
        }
        slice
    };
    Some((draw(&world), pointcloud_map_flag().then(|| draw(&map))))
}

/// What the planar LiDAR scans, and the robot's prior map of it: the
/// terrain-following slice of the city at LiDAR height along the route,
/// with the hedges as they are on the run if there are any, and the map
/// as surveyed ([`PlateauCity::as_surveyed`]).
struct ScanWorld {
    slice: OccupancyGrid,
    /// The prior map where it differs from `slice`.
    surveyed: Option<OccupancyGrid>,
    foliage: Option<Foliage>,
    /// The mapped OSM objects, to keep the scan points near them
    /// (`--osm-remap`).
    remap: Option<crate::remap::Gate>,
}

impl ScanWorld {
    fn new(city: &PlateauCity, route: &[(f64, f64)], options: &RunOptions) -> Self {
        let osm_map_sigma_m = options.osm_map_sigma_m;
        let slice = build_prior_map(city, route);
        let mut surveyed = city.as_surveyed().map(|c| build_prior_map(&c, route));
        // With `--osm-map-sigma`, the map marks the OSM objects as less sure
        // (see `OSM_MAP_PROBABILITY`): the cells occupied only with them.
        if let Some(bare) = city.without_osm().filter(|_| osm_map_sigma_m > 0.0) {
            let bare = build_prior_map(&bare, route);
            let map = surveyed.get_or_insert_with(|| slice.clone());
            for i in 0..map.len() {
                let coord = GridCoord {
                    x: (i % map.width()) as isize,
                    y: (i / map.width()) as isize,
                };
                if map.is_occupied(coord) && !bare.is_occupied(coord) {
                    map.reset(coord);
                    map.apply_occupied(coord, OSM_MAP_LOG_ODDS);
                }
            }
        }
        // With `--pointcloud-world`, the LiDAR sees PLATEAU's buildings and
        // whatever the point cloud has standing low (crate::survey), not the
        // synthetic furniture and OSM boxes; the map stays as it was.
        let (slice, surveyed) = match pointcloud_world(city, route) {
            Some((world, Some(map))) => (world, Some(map)),
            Some((world, None)) => (world, Some(surveyed.unwrap_or(slice))),
            None => (slice, surveyed),
        };
        Self {
            surveyed,
            foliage: Foliage::new(&slice, city).filter(|_| !pointcloud_world_flag()),
            remap: options
                .osm_remap
                .then(|| crate::remap::Gate::new(city, route)),
            slice,
        }
    }

    /// What a run keeps of a scan: the nearest return
    /// ([`RunReport::clearance_m`]) and, with `--osm-remap`, the points
    /// near the mapped OSM objects placed by the estimated pose, one scan
    /// in [`crate::remap::SCAN_STRIDE`].
    fn record(&self, tick: usize, scan: &LaserScan2d, estimate: Pose2d, report: &mut RunReport) {
        report.clearance_m = report
            .clearance_m
            .min(scan.ranges_m.iter().copied().fold(f64::INFINITY, f64::min));
        let Some(gate) = self
            .remap
            .as_ref()
            .filter(|_| (tick / LIDAR_EVERY_TICKS).is_multiple_of(crate::remap::SCAN_STRIDE))
        else {
            return;
        };
        report.osm_points.extend(
            scan_points(scan, estimate)
                .into_iter()
                .filter(|p| gate.keeps(*p)),
        );
    }

    /// The robot's prior map.
    fn map(&self) -> &OccupancyGrid {
        self.surveyed.as_ref().unwrap_or(&self.slice)
    }

    fn scan(
        &self,
        movers: &Movers,
        weather: Weather,
        pose: Pose2d,
        t: f64,
        rng: &mut DeterministicRng,
    ) -> LaserScan2d {
        lidar_scan(
            (&self.slice, self.foliage.as_ref()),
            movers,
            weather,
            pose,
            t,
            rng,
        )
    }
}

/// Prior occupancy map at LiDAR height in a corridor along the route.
pub(crate) fn build_prior_map(city: &PlateauCity, route: &[(f64, f64)]) -> OccupancyGrid {
    let (mut x0, mut y0, mut x1, mut y1) = (
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    );
    for &(x, y) in route {
        x0 = x0.min(x - MAP_CORRIDOR_M);
        y0 = y0.min(y - MAP_CORRIDOR_M);
        x1 = x1.max(x + MAP_CORRIDOR_M);
        y1 = y1.max(y + MAP_CORRIDOR_M);
    }
    let width = ((x1 - x0) / MAP_RESOLUTION_M).ceil() as usize;
    let height = ((y1 - y0) / MAP_RESOLUTION_M).ceil() as usize;
    let mut grid =
        OccupancyGrid::new(width, height, MAP_RESOLUTION_M, Pose2d::new(x0, y0, 0.0)).expect("map");
    for j in 0..height {
        for i in 0..width {
            let coord = GridCoord {
                x: i as isize,
                y: j as isize,
            };
            let c = grid.grid_to_world(coord);
            if distance_to_route(route, c.x, c.y) > MAP_CORRIDOR_M {
                continue;
            }
            let z = city.ground_m(c.x, c.y) + LIDAR_HEIGHT_M;
            if city.mesh.contains(Vec3::new(c.x, c.y, z)) {
                grid.mark_occupied(coord);
            } else {
                grid.mark_free(coord);
            }
        }
    }
    grid
}

/// Distance from a point to the route and the arc length along the route
/// of the nearest point on it, meters.
pub(crate) fn station_on_route(route: &[(f64, f64)], x: f64, y: f64) -> (f64, f64) {
    let (mut best, mut station, mut walked) = (f64::INFINITY, 0.0, 0.0);
    for s in route.windows(2) {
        let (a, b) = (s[0], s[1]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l2 = (dx * dx + dy * dy).max(1.0e-12);
        let t = (((x - a.0) * dx + (y - a.1) * dy) / l2).clamp(0.0, 1.0);
        let d = (x - a.0 - t * dx).hypot(y - a.1 - t * dy);
        if d < best {
            best = d;
            station = walked + t * l2.sqrt();
        }
        walked += l2.sqrt();
    }
    (best, station)
}

pub(crate) fn distance_to_route(route: &[(f64, f64)], x: f64, y: f64) -> f64 {
    route
        .windows(2)
        .map(|s| {
            let (a, b) = (s[0], s[1]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let l2 = (dx * dx + dy * dy).max(1.0e-12);
            let t = (((x - a.0) * dx + (y - a.1) * dy) / l2).clamp(0.0, 1.0);
            (x - a.0 - t * dx).hypot(y - a.1 - t * dy)
        })
        .fold(f64::INFINITY, f64::min)
}

impl RunReport {
    /// Counts a GNSS solution by type.
    fn count(&mut self, label: SolutionLabel) {
        match label {
            SolutionLabel::Fixed => self.fixed += 1,
            SolutionLabel::Float => self.float += 1,
            SolutionLabel::Single => self.single += 1,
            SolutionLabel::None => self.none += 1,
        }
    }
}

/// The figures of a run compared across seeds.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RunSummary {
    pub reached: bool,
    pub rmse_m: f64,
    pub max_m: f64,
    pub longest_dead_reckoning_s: f64,
}

/// What a run produced.
#[derive(Clone, Debug, Default)]
pub(crate) struct RunReport {
    pub reached: bool,
    pub duration_s: f64,
    pub distance_m: f64,
    pub errors: Vec<f64>,
    /// Per tick with the hybrid, the position sigma it claims, m, and
    /// whether the truth lies outside its 99.7 % ellipse.
    pub claims: Vec<(f64, bool)>,
    pub fixed: usize,
    pub float: usize,
    pub single: usize,
    pub none: usize,
    pub los: f64,
    pub nlos: f64,
    pub tracked: f64,
    /// Satellites whose direct path the buildings leave open but a vehicle
    /// blocks, summed over the sky epochs.
    pub vehicle_hidden: f64,
    /// Sky epochs with at least one such satellite.
    pub vehicle_hidden_epochs: usize,
    pub epochs: usize,
    pub time_in: [f64; 3],
    pub longest_dead_reckoning_s: f64,
    pub safety_stops: usize,
    /// Time stopped for something within 0.6 m ahead (pedestrians), s.
    pub obstacle_wait_s: f64,
    /// Waiting for the walk signal at crossings.
    pub signal_wait_s: f64,
    pub stopped_s: f64,
    pub clearance_m: f64,
    /// Time with a person or a vehicle within 0.5 m of the robot's centre
    /// (closer than its 0.35 m footprint and a 0.15 m margin), s.
    pub close_s: f64,
    /// The odometry scale and gyro bias (rad/s) the localizer calibrated by
    /// the end (the wheels read 1 % long and the gyro 0.001 rad/s high, so
    /// 0.990 and 0.001 are right).
    pub odometry_scale: (f64, f64),
    /// `(truth, estimate, source)` every 0.5 s, for drawing.
    pub track: Vec<(Pose2d, Pose2d, LocalizationSource)>,
    /// Errors of the localizer without GNSS every 0.5 s (`--ghost`), meters.
    pub ghost_errors: Vec<f64>,
    /// The odometry scale and gyro bias the localizer without GNSS
    /// calibrated.
    pub ghost_odometry_scale: Option<(f64, f64)>,
    /// Frames for the 3D render (when recording).
    pub frames: Vec<FrameRecord>,
    /// Scan points near the mapped OpenStreetMap objects, placed by the
    /// estimated pose (with [`RunOptions::osm_remap`]; see `crate::remap`).
    pub osm_points: Vec<(f64, f64)>,
    /// With `--weather-filter auto` or `--match-spread auto`, the share of
    /// the 3D scans found in dense fog.
    pub foggy_share: Option<f64>,
    /// The constellations the receiver tracked, e.g. "GPS+Galileo+QZSS".
    #[cfg_attr(not(feature = "capture"), allow(dead_code))]
    pub constellation: &'static str,
}

impl RunReport {
    pub(crate) fn summary(&self) -> RunSummary {
        let (rmse_m, max_m) = self.rmse_max();
        RunSummary {
            reached: self.reached,
            rmse_m,
            max_m,
            longest_dead_reckoning_s: self.longest_dead_reckoning_s,
        }
    }

    pub(crate) fn rmse_max(&self) -> (f64, f64) {
        let n = self.errors.len().max(1) as f64;
        let rmse = (self.errors.iter().map(|e| e * e).sum::<f64>() / n).sqrt();
        (rmse, self.errors.iter().copied().fold(0.0, f64::max))
    }

    /// Judges the localizers against the true pose at a tick.
    fn judge(&mut self, localizer: &Localizer, ghost: Option<&Ghost>, truth: Pose2d, tick: usize) {
        let estimate = localizer.pose();
        self.errors
            .push((estimate.x_m - truth.x_m).hypot(estimate.y_m - truth.y_m));
        let claim = localizer.claim(truth);
        self.claims
            .extend(claim.map(|(sigma_m, off)| (sigma_m, off > CLAIM_CHI_SQUARE)));
        self.time_in[source_index(localizer.source())] += DT_S;
        if tick.is_multiple_of(10) {
            self.track.push((truth, estimate, localizer.source()));
            self.ghost_errors.extend(ghost.map(|g| g.error_m(truth)));
        }
    }

    /// Counts the sky of the receiver's latest epoch, if it is the one at
    /// `now` (GNSS time, seconds); `hidden` counts the satellites only vehicles
    /// hide.
    fn record_sky(
        &mut self,
        epoch: Option<&rne_gnss::GnssEpoch>,
        now: f64,
        hidden: impl FnOnce(&rne_gnss::GnssEpoch) -> usize,
    ) {
        let Some(epoch) = epoch.filter(|e| (e.time_s - now).abs() < 1.0e-9) else {
            return;
        };
        let vehicle_hidden = hidden(epoch);
        self.epochs += 1;
        self.vehicle_hidden += vehicle_hidden as f64;
        self.vehicle_hidden_epochs += usize::from(vehicle_hidden > 0);
        self.tracked += epoch
            .observations
            .iter()
            .filter(|o| o.path().is_tracked())
            .count() as f64;
        self.los += (epoch.count(SignalPath::LineOfSight)
            + epoch.count(SignalPath::LineOfSightMultipath)) as f64;
        self.nlos +=
            (epoch.count(SignalPath::NonLineOfSight) + epoch.count(SignalPath::Diffracted)) as f64;
    }

    pub(crate) fn fix_shares(&self) -> [f64; 4] {
        let n = (self.fixed + self.float + self.single + self.none).max(1) as f64;
        [self.fixed, self.float, self.single, self.none].map(|c| 100.0 * c as f64 / n)
    }
}

/// Satellites of `epoch` the buildings leave in view of the antenna at
/// `at` but a vehicle hides.
fn hidden_by_vehicles(
    epoch: &rne_gnss::GnssEpoch,
    at: BodyPose,
    movers: &Movers,
    city: &PlateauCity,
) -> usize {
    if movers.vehicles.is_empty() {
        return 0;
    }
    let antenna = Vec3::new(at.x_m, at.y_m, at.z_m);
    epoch
        .observations
        .iter()
        .filter(|o| {
            let (az, el) = (o.azimuth_rad, o.elevation_rad);
            let u = Vec3::new(az.sin() * el.cos(), az.cos() * el.cos(), el.sin());
            vehicle_range(&movers.vehicles, antenna, u).is_some()
                && !city.mesh.occluded(antenna, u, 3_000.0)
        })
        .count()
}

/// Receivers for a city model: surfaces beyond 90 m are not traced, and
/// two-bounce paths combine only the 48 nearest facets, blocked
/// satellites get the unmodelled paths measured in Shinjuku, traced paths
/// the unmodelled attenuation measured there, and signals
/// are tracked down to [`tracking_threshold_dbhz`], as there. With `--real-sky`
/// the receiver's clock is set so that simulation time [`SKY_EPOCH_S`] is
/// 2026-11-26 03:00 GPS time (noon in Tokyo) and it corrects with that
/// day's broadcast Klobuchar coefficients.
pub(crate) fn receiver_config() -> ReceiverConfig {
    let traced_only = crate::flags::args().any(|a| a == "--traced-only");
    let mut config = ReceiverConfig {
        trace: TraceConfig {
            max_interaction_distance_m: 90.0,
            max_multi_bounce_facets: 48,
            ..TraceConfig::default()
        },
        // The paths a LOD2 street has beyond the traced ones, as measured
        // on the UrbanNav Shinjuku drive (`--traced-only` leaves them out).
        unmodelled: if traced_only {
            UnmodelledPathConfig::default()
        } else {
            UnmodelledPathConfig::urbannav_shinjuku()
        },
        // ... and the attenuation of the traced paths measured there.
        unmodelled_loss: if traced_only {
            UnmodelledLossConfig::default()
        } else {
            UnmodelledLossConfig::urbannav_shinjuku()
        },
        // ... and the carrier phase outages its u-blox had on the move.
        signal: SignalConfig {
            tracking_threshold_dbhz: tracking_threshold_dbhz(),
            phase_outage: if traced_only {
                PhaseOutageConfig::default()
            } else {
                PhaseOutageConfig::urbannav_ublox()
            },
            ..SignalConfig::default()
        },
        ..ReceiverConfig::default()
    };
    if real_sky_requested() {
        let nav = real_navigation();
        config.epoch = real_sky_epoch().add_seconds(-SKY_EPOCH_S);
        config.atmosphere.klobuchar = nav.gps_klobuchar.unwrap_or_default();
    }
    config
}

/// The weakest signal the receiver keeps tracking, dB-Hz:
/// `--tracking-threshold <dB-Hz>`, else 15. The u-blox F9P of the UrbanNav
/// Shinjuku drive reported signals down to 10 dB-Hz, 1 % of them under 16
/// (the library's default, 28, is a geodetic receiver's).
pub(crate) fn tracking_threshold_dbhz() -> f64 {
    crate::flags::args()
        .skip_while(|a| a != "--tracking-threshold")
        .nth(1)
        .and_then(|v| v.parse().ok())
        .unwrap_or(URBAN_TRACKING_THRESHOLD_DBHZ)
}

/// The tracking threshold measured on the UrbanNav Shinjuku drive, dB-Hz.
pub(crate) const URBAN_TRACKING_THRESHOLD_DBHZ: f64 = 15.0;

/// Constellation time at the start of the run: `--sky-hours H` sets out H hours
/// later, under other satellites. The real sky is only known for its own hours.
pub(crate) fn sky_epoch_s() -> f64 {
    let hours: f64 = crate::flags::args()
        .skip_while(|a| a != "--sky-hours")
        .nth(1)
        .map_or(0.0, |v| v.parse().expect("--sky-hours HOURS"));
    assert!(
        hours == 0.0 || !real_sky_requested(),
        "--sky-hours moves the nominal sky, not --real-sky"
    );
    SKY_EPOCH_S + 3600.0 * hours
}

/// `--real-sky`: the IGS broadcast sky of 2026-11-26 instead of the nominal
/// constellations, with IGS precise orbits and clocks as the truth (GPS).
pub(crate) fn real_sky_requested() -> bool {
    crate::flags::args().any(|a| a == "--real-sky")
}

fn real_sky_epoch() -> rne_gnss::GnssTime {
    rne_gnss::gnss_time_from_calendar(rne_gnss::GnssSystem::Gps, 2026, 11, 26, 3, 0, 0.0)
}

fn real_navigation() -> rne_gnss::RinexNavigation {
    rne_gnss::parse_rinex3_navigation(include_str!("../../assets/gnss/brdc_20261126_0204.rnx"))
        .expect("bundled RINEX")
}

/// The constellation of the chosen systems: nominal, or the real sky with
/// `--real-sky`.
pub(crate) fn constellation_for(qzss: bool, beidou: bool) -> Constellation {
    if real_sky_requested() {
        use rne_gnss::GnssSystem;
        let mut systems = vec![GnssSystem::Gps, GnssSystem::Galileo];
        if qzss {
            systems.push(GnssSystem::Qzss);
        }
        if qzss && beidou {
            systems.push(GnssSystem::BeiDou);
        }
        let precise = rne_gnss::parse_sp3(include_str!(
            "../../assets/gnss/igs_rapid_orb_20261126_0045_0515.sp3"
        ))
        .expect("bundled SP3");
        return real_navigation()
            .constellation_at(real_sky_epoch(), &systems)
            .with_precise_truth(std::sync::Arc::new(precise));
    }
    match (qzss, beidou) {
        (true, true) => Constellation::gps_galileo_qzss_beidou_nominal(),
        (true, false) => Constellation::gps_galileo_qzss_nominal(),
        (false, _) => Constellation::gps_galileo_nominal(),
    }
}

/// The satellites a run's receiver tracks, and their name for the HUD.
fn constellation(options: &RunOptions) -> (Constellation, &'static str) {
    let name = match (options.qzss, options.beidou) {
        (true, true) => "GPS+Galileo+QZSS+BeiDou",
        (true, false) => "GPS+Galileo+QZSS",
        (false, _) => "GPS+Galileo",
    };
    (constellation_for(options.qzss, options.beidou), name)
}

/// The ray-traced GNSS scene (the ground wet in rain), and the city model
/// used for NLOS prediction, which never has the pedestrians added.
fn gnss_scene(city: &PlateauCity, rain: bool) -> (GnssScene, GnssScene) {
    let mut scene = GnssScene {
        mesh: Some(city.mesh.clone()),
        ..GnssScene::open_sky()
    };
    if rain {
        if let Some(ground) = &mut scene.ground {
            ground.material = crate::crowd::wet(ground.material);
        }
    }
    let model = scene.clone();
    (scene, model)
}

/// Walks the route once.
pub(crate) fn run(
    city: &PlateauCity,
    route: &[(f64, f64)],
    base_enu_m: Vec3,
    options: RunOptions,
    cloud: Option<&lidar3d::Map3d>,
) -> RunReport {
    let (constellation, constellation_name) = constellation(&options);
    let (mut scene, model) = gnss_scene(city, options.weather.rain);
    let street = Street::new(city, route, options.weather, options.seed);
    // A large odd multiplier spreads small seeds over the whole range.
    let reseed = options.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    let mut gnss = robot_gnss(city, &constellation, base_enu_m, reseed);
    let start = Pose2d::new(
        route[0].0,
        route[0].1,
        (route[1].1 - route[0].1).atan2(route[1].0 - route[0].0),
    );
    let world = ScanWorld::new(city, route, &options);
    let (mut hybrid, mut ghost) =
        localizers(world.map(), start, gnss.uses_libgnss(), &options, cloud);
    let mut rng = DeterministicRng::new(0x5_1B_0A ^ reseed);
    let mut odometry = Odometry::new(&options, reseed);
    // The 3D LiDAR draws from its own stream (the rest of the noise is the
    // same as with the planar slice).
    let mut lidar3d_state = Lidar3dState::new(reseed, cloud, &options);
    let (mut truth, mut odom) = (start, start);
    let (record_period_s, stop_s) = recording(&options);
    let mut report = RunReport {
        clearance_m: f64::INFINITY,
        constellation: constellation_name,
        ..RunReport::default()
    };
    let mut trace = replay::Recorder::from_flag(gnss.uses_libgnss(), start);
    let (mut leg, mut drive) = (0, Driver::new(&options, route, city));
    let mut explain = Explainer::new();
    let body = |p: Pose2d| BodyPose {
        x_m: p.x_m,
        y_m: p.y_m,
        z_m: city.ground_m(p.x_m, p.y_m) + BODY_HEIGHT_M,
        yaw_rad: p.yaw_rad,
    };
    let timeout_s = timeout_s(route) + SIGNAL_CYCLE_S * drive.signals.len() as f64;
    let mut tick = 0_usize;
    let wall = std::time::Instant::now();
    let verbose = crate::flags::args().any(|a| a == "--verbose");
    let (mut last_scan, mut last_label) = (Vec::new(), None);
    loop {
        let t = tick as f64 * DT_S;
        if t > timeout_s.min(stop_s) {
            break;
        }
        let believed = (hybrid.pose(), hybrid.source(), hybrid.position_sigma_m());
        let command = drive.command(&mut leg, believed, t, &mut report);
        let Some(command) = command else {
            report.reached = true;
            break;
        };
        let previous = truth;
        truth = integrate(truth, command.linear_m_s, command.angular_rad_s, DT_S);
        report.distance_m += (truth.x_m - previous.x_m).hypot(truth.y_m - previous.y_m);
        let (odom_v, odom_w) = odometry.read(&command, &mut rng);
        odom = integrate(odom, odom_v, odom_w, DT_S);
        hybrid.predict(DT_S, odom_v, odom_w);
        lidar3d_state.matching.note_step(odom_v * DT_S, &hybrid);
        if let Some(trace) = &mut trace {
            trace.tick(odom_v, odom_w, truth);
        }
        ghost
            .iter_mut()
            .for_each(|g| g.localizer.predict(DT_S, odom_v, odom_w));

        let movers = street.at(t, (truth.x_m, truth.y_m), city);
        report.close_s +=
            DT_S * f64::from(u8::from(movers.nearest_m((truth.x_m, truth.y_m)) < 0.5));
        scene.boxes = movers.gnss_boxes(city);
        // NLOS prediction needs a pose: once the robot is dead reckoning
        // it may be lost, and predicting from a wrong pose would withhold
        // the very satellites that could relocalize it.
        let map_aid =
            options.map_aided_gnss && hybrid.source() != LocalizationSource::DeadReckoning;
        let now = sky_epoch_s() + t;
        let outputs: Vec<GnssOutput> = gnss.step(
            &scene,
            map_aid.then_some(&model),
            &constellation,
            body(truth),
            body(hybrid.pose()),
            now,
        );
        report.record_sky(gnss.rear_epoch(), now, |epoch| {
            hidden_by_vehicles(epoch, body(truth), &movers, city)
        });
        for output in &outputs {
            if let Some(trace) = &mut trace {
                trace.gnss(output.fix.as_ref(), output.heading.as_ref());
            }
            last_label = Some(output.label);
            let decision = hybrid.update_gnss(output.fix.as_ref(), output.heading.as_ref(), t);
            lidar3d_state.matching.note_fix(output.fix.as_ref(), t);
            // No solution, ever: it hands over to the LiDAR at once.
            ghost
                .iter_mut()
                .for_each(|g| _ = g.localizer.update_gnss(None, None, t));
            explain.gnss(output, decision, hybrid.pose());
            report.count(output.label);
        }
        if tick.is_multiple_of(LIDAR_EVERY_TICKS) {
            let scan = world.scan(&movers, options.weather, truth, t, &mut rng);
            if options.record {
                last_scan = scan_points(&scan, truth);
            }
            drive.sense(&scan, hybrid.pose(), world.map(), t);
            match cloud.filter(|_| options.lidar3d).map(|m| &m.cloud) {
                Some(map) => {
                    let sensed = (&movers, options.weather, truth, odometry.sweep());
                    let points = hybrid.update_lidar3d(map, city, sensed, t, &mut lidar3d_state);
                    if let (Some(trace), Some(points)) = (&mut trace, &points) {
                        trace.scan(points);
                    }
                    if let (Some(g), Some(points)) = (ghost.as_mut(), points) {
                        g.matching.foggy = lidar3d_state.matching.foggy;
                        g.localizer
                            .match_lidar3d(map, city, &points, t, &mut g.matching);
                    }
                }
                None => hybrid.update_lidar(&scan, odom, t),
            }
            world.record(tick, &scan, hybrid.pose(), &mut report);
        }
        explain.lidar(hybrid.lidar_words(
            lidar3d_state.matching.last_fit,
            lidar3d_state.matching.open_ground,
        ));
        explain.source(t, hybrid.source());
        let estimate = hybrid.pose();
        report.judge(&hybrid, ghost.as_ref(), truth, tick);
        if options.record && t + 1.0e-9 >= report.frames.len() as f64 * record_period_s {
            report.frames.push(FrameRecord {
                t,
                truth,
                ground_m: city.ground_m(truth.x_m, truth.y_m),
                estimate,
                source: hybrid.source(),
                label: last_label,
                epoch: gnss.rear_epoch().cloned(),
                scan: last_scan.clone(),
                movers: movers.clone(),
                rain: options.weather.rain,
                scan3d: record_scan3d(city, &movers, options, truth, t),
                ghost: ghost.as_ref().map(|g| g.localizer.pose()),
                status: explain.status(t),
            });
        }
        if verbose && tick.is_multiple_of(600) {
            log_progress(t, &report, &hybrid, truth, wall.elapsed().as_secs_f64());
        }
        tick += 1;
    }
    report.duration_s = tick as f64 * DT_S;
    report.foggy_share = lidar3d_state.finish(&hybrid);
    (report.odometry_scale, report.ghost_odometry_scale) = odometry_scales(&hybrid, ghost.as_ref());
    report
}

/// The hybrid arbiter (degeneracy-aware LiDAR fusion) or the factor graph,
/// both with a 600-particle filter.
/// The receiver pair, its noise reseeded by `reseed`.
fn robot_gnss(
    city: &PlateauCity,
    constellation: &Constellation,
    base_enu_m: Vec3,
    reseed: u64,
) -> RobotGnss {
    let mut receiver = receiver_config();
    receiver.seed ^= reseed;
    receiver.satellite_error_seed ^= reseed;
    RobotGnss::new(
        constellation,
        city.frame,
        receiver,
        sky_epoch_s() + 300.0,
        base_enu_m,
    )
}

/// lidar_localization_ros2's registration on the map, with `--lidarloc`
/// (one per localizer).
fn lidarloc(cloud: Option<&lidar3d::Map3d>, options: &RunOptions) -> Option<lidar3d::Tracker> {
    cloud
        .filter(|_| options.lidar3d && options.lidarloc)
        .map(|map| lidar3d::lidarloc(map).unwrap_or_else(|e| panic!("--lidarloc: {e}")))
}

/// The run's localizer, and the one without GNSS when asked for
/// (`--ghost`, 3D LiDAR only), both from [`initial_estimate`].
fn localizers(
    slice: &OccupancyGrid,
    start: Pose2d,
    uses_libgnss: bool,
    options: &RunOptions,
    cloud: Option<&lidar3d::Map3d>,
) -> (Localizer, Option<Ghost>) {
    let initial = initial_estimate(start, options);
    let localizer = |factor_graph: bool| {
        build_localizer(
            slice,
            initial,
            (uses_libgnss, factor_graph, options.lidar3d),
            options.osm_map_sigma_m,
            MapError::from_flag(),
        )
    };
    let ghost = (options.ghost && options.lidar3d).then(|| Ghost {
        localizer: localizer(false),
        matching: MatchState::new(lidarloc(cloud, options), options.seed),
    });
    (localizer(options.factor_graph), ghost)
}

/// The odometry scales the localizer and the one without GNSS calibrated.
fn odometry_scales(
    localizer: &Localizer,
    ghost: Option<&Ghost>,
) -> ((f64, f64), Option<(f64, f64)>) {
    let scales = |l: &Localizer| (l.odometry_scale(), l.gyro_bias_rad_s());
    (scales(localizer), ghost.map(|g| scales(&g.localizer)))
}

/// Index of a source in [`RunReport::time_in`].
fn source_index(source: LocalizationSource) -> usize {
    match source {
        LocalizationSource::Gnss => 0,
        LocalizationSource::Lidar => 1,
        LocalizationSource::DeadReckoning => 2,
    }
}

/// Where the localizers start and their position sigma: the truth to a
/// decimetre, or 25 m off (in a direction set by the seed) with a 30 m sigma
/// and the heading within about 10 degrees, as from a magnetometer.
fn initial_estimate(start: Pose2d, options: &RunOptions) -> (Pose2d, f64) {
    if !options.unknown_start {
        return (start, 0.1);
    }
    let angle = 0.7 + options.seed as f64 * 2.3;
    (
        Pose2d::new(
            start.x_m + 25.0 * angle.cos(),
            start.y_m + 25.0 * angle.sin(),
            start.yaw_rad + 0.15,
        ),
        30.0,
    )
}

/// What the hybrid allows for the 3D map's own error.
#[derive(Clone, Copy, Debug)]
struct MapError {
    sigma_m: f64,
    yaw_sigma_rad: f64,
    correlation_m: f64,
    /// Position noise of the wheels, m² per second.
    process_m2_s: f64,
    /// Offset of each wall along its normal; what it does to a match is
    /// worked out from the walls the scan hits, and added.
    wall_sigma_m: f64,
    /// Error of an RTK solution beyond what it claims, m per axis, and how long
    /// it lasts, s.
    gnss: (f64, f64),
}

impl MapError {
    /// The map taken as exact.
    const NONE: Self = Self {
        sigma_m: 0.0,
        yaw_sigma_rad: 0.0,
        correlation_m: 10.0,
        process_m2_s: 0.05,
        wall_sigma_m: 0.0,
        gnss: (0.0, 0.0),
    };

    /// `--map-error SIGMA_M`: the 3D map's walls are off, and put a match
    /// off by this much per axis. How long that lasts and how far it turns a
    /// match are as measured with `--wall-offsets 0.42` in Nishi-Shinjuku
    /// (0.14-0.26 m per axis, half of it still there after 20 m). The wheels
    /// must then carry the estimate over such a stretch, so their noise is
    /// set nearer what it is (1 % and a gyro).
    ///
    /// `--wall-error SIGMA_M` instead gives how far each wall is off along its
    /// normal (0.42 m as measured), and what that does to a match follows from
    /// the walls its scan hits. `--wall-error SIGMA_M,REST_M` also sets what is
    /// left for the rest: 0.03 m, which suits the simulation, while real
    /// scans need 0.3 m.
    fn from_flag() -> Self {
        if let Some((wall_sigma_m, rest_m)) = lidar3d::wall_error() {
            return Self {
                // `--learnt-map` gives each match what is left of it.
                sigma_m: if passes::corrects() { 0.03 } else { rest_m },
                yaw_sigma_rad: 0.001_f64.max(0.02 * rest_m),
                correlation_m: 20.0,
                process_m2_s: 0.001,
                wall_sigma_m,
                gnss: gnss_error(),
            };
        }
        let sigma_m = crate::flags::args()
            .skip_while(|a| a != "--map-error")
            .nth(1)
            .and_then(|v| v.parse().ok())
            .filter(|v: &f64| *v > 0.0);
        sigma_m.map_or(Self::NONE, |sigma_m| Self {
            sigma_m,
            yaw_sigma_rad: 0.004,
            correlation_m: 20.0,
            process_m2_s: 0.001,
            wall_sigma_m: 0.0,
            gnss: gnss_error(),
        })
    }
}

/// `--gnss-error SIGMA_M,SECONDS`: what the localizer allows an RTK solution
/// beyond what it claims, per axis, and how long that stays the same.
fn gnss_error() -> (f64, f64) {
    let Some(given) = crate::flags::args()
        .skip_while(|a| a != "--gnss-error")
        .nth(1)
    else {
        return (0.0, 0.0);
    };
    given
        .split_once(',')
        .and_then(|(m, s)| Some((m.parse().ok()?, s.parse().ok()?)))
        .unwrap_or_else(|| panic!("--gnss-error {given}: SIGMA_M,SECONDS"))
}

/// `--lasting-errors`: the claimed error allows for RTK and the map erring the
/// same way for a while; the estimate stays as it is.
fn lasting_errors(map_error: MapError) -> Option<LastingErrors> {
    let asked = crate::flags::args().any(|a| a == "--lasting-errors");
    let measured = LastingErrors::default();
    (asked && map_error.sigma_m > 0.0).then_some(LastingErrors {
        map_sigma_m: map_error.sigma_m,
        // A learnt map gives each match what is left, the pass's own included.
        match_sigma_m: if passes::corrects() {
            0.0
        } else {
            measured.match_sigma_m
        },
        ..measured
    })
}

fn build_localizer(
    slice: &OccupancyGrid,
    (start, start_sigma_m): (Pose2d, f64),
    (uses_libgnss, factor_graph, lidar3d): (bool, bool, bool),
    osm_map_sigma_m: f64,
    map_error: MapError,
) -> Localizer {
    // The slice cuts through solid buildings, so the map is filled in;
    // score scans against the facades only, as a SLAM-built map (walls, the
    // inside unknown) would. Scored against the filled map, a scan shifted
    // into the buildings fits a third of Nishi-Shinjuku's route somewhere
    // else as well as it fits the truth (`--aliasing`).
    let amcl = AmclConfig {
        particle_count: 600,
        likelihood: LikelihoodConfig {
            surface_only: true,
            uncertain_position_sigma_m: osm_map_sigma_m,
            ..if osm_map_sigma_m > 0.0 {
                LikelihoodConfig {
                    occupied_probability: CERTAIN_PROBABILITY,
                    uncertain_probability: OSM_UNCERTAIN_PROBABILITY,
                    ..LikelihoodConfig::default()
                }
            } else {
                LikelihoodConfig::default()
            }
        },
        ..AmclConfig::default()
    };
    let mut config = HybridLocalizerConfig {
        amcl,
        ..HybridLocalizerConfig::default()
    };
    if uses_libgnss {
        config.enter_gnss_min_kind = FixKind::Fixed;
        config.min_float_variance_m2 = 4.0;
        // While dead reckoning, a streak of floats that pass the gate takes
        // over too: in the park, with its trees unmapped, the robot otherwise
        // stops for minutes waiting for a fixed streak (RTK fixes a fifth of
        // the time there and floats three fifths).
        config.dead_reckoning_enter_min_kind = Some(FixKind::Float);
    }
    // PLATEAU LOD2 streets are featureless corridors at LiDAR height: fuse
    // scan matches with their degeneracy-aware covariance, preferring the
    // particle filter's match (no fixed gate, so it can correct the EKF).
    config.lidar_anisotropic = true;
    // Pedestrians are not in the map: keep them out of the scan matches.
    config.lidar_drop_unmapped_returns = true;
    config.gnss_reanchor_fixes = 15;
    // A robot that dead reckoned out of the normal search window and then
    // stopped (GNSS gone among the towers) searches 25 m around itself.
    config.lidar_lost_search_window_m = 25.0;
    // That search must land where the latest RTK float or fixed solution
    // (at most 10 s old, carried forward) puts the robot: along a park's
    // edge it found the same street 22 m back.
    config.lidar_lost_search_gnss_check_s = 10.0;
    config.lidar_gate_chi_square = 16.0;
    // Where people and vehicles hide most of the street from the planar
    // LiDAR (a wide junction in Nishi-Shinjuku's rush hour), what is left of
    // it still holds the robot. The 3D LiDAR sees over them.
    if !lidar3d {
        config.lidar_unmapped_min_explained = 15;
        config.lidar_init_min_explained = 40;
    }
    // Standing without a match, the robot does not take a wrong RTK fix: with
    // the 3D LiDAR too, one that had waited for 100 s jumped 36 m to three of them
    // (`--realistic`).
    config.gnss_reanchor_check_while_lost = true;
    // The 3D LiDAR holds the robot wherever the map reaches: it keeps
    // charge, and RTK fixes correct it instead of taking over.
    config.lidar_keeps_charge = lidar3d;
    // RTK shows the map wrong only where the matches pulled the estimate off
    // the wheels; among Nishi-Shinjuku's towers RTK fixes its ambiguities
    // wrongly and jumps 3.5 m while the estimate follows the wheels.
    config.gnss_reanchor_min_departure_ratio = 0.5;
    // After a long stretch without an RTK fix that agrees with the map the
    // wheels have drifted by decimetres, and a run of wrongly fixed
    // solutions 0.3 m off passed the check above in Shibuya's rush hour.
    // A rebuilt street moves facades by metres (2.5 m in `--map-shift`).
    config.gnss_reanchor_min_offset_m = 1.0;
    // The wheels read 1 % long: calibrate them wherever RTK or the LiDAR
    // holds the robot, for the stretches (tunnels) where nothing else does.
    config.odometry_scale_calibration = true;
    // The gyro reads 0.001 rad/s high: calibrate it there too.
    config.gyro_bias_calibration = true;
    // After long dead reckoning a relocalizing match must agree with the
    // gyro's heading: in the park a wrong place fits only turned.
    config.lidar_relocalize_yaw_gate_sigma = 3.0;
    (config.gnss_error_sigma_m, config.gnss_correlation_s) = map_error.gnss;
    config.lidar_map_sigma_m = map_error.sigma_m;
    config.lidar_map_yaw_sigma_rad = map_error.yaw_sigma_rad;
    config.lidar_map_correlation_m = map_error.correlation_m;
    config.ekf.process_noise_position = map_error.process_m2_s;
    config.lasting_errors = lasting_errors(map_error);
    if start_sigma_m > 1.0 {
        config.ekf.initial_position_variance_m2 = start_sigma_m * start_sigma_m;
        config.ekf.initial_yaw_variance_rad2 = 0.04;
    } else if map_error.sigma_m > 0.0 {
        // The start is known to a decimetre. The default metre lets a first
        // float solution metres off pull the estimate; matches taken as exact
        // put it right within a scan, these would not.
        config.ekf.initial_position_variance_m2 = start_sigma_m * start_sigma_m;
    }
    if factor_graph {
        Localizer::Graph(Box::new(
            FactorGraphLocalizer::new(
                slice,
                start,
                FactorGraphConfig {
                    amcl,
                    // As for the hybrid: where the LiDAR holds the estimate
                    // to the wheels, a run of wrongly fixed RTK solutions
                    // (2.2 m off in Shibuya) does not move the window.
                    gnss_reanchor_min_departure_ratio: 0.5,
                    // A right correction of 1–2 m is taken without the check.
                    gnss_reanchor_departure_min_offset_m: 2.0,
                    ..FactorGraphConfig::default()
                },
            )
            .expect("graph"),
        ))
    } else {
        Localizer::Hybrid(Box::new(
            HybridLocalizer::new(slice.clone(), start, config).expect("localizer"),
        ))
    }
}

/// Pure pursuit along the route one leg at a time (it doubles back on
/// itself), turning in place when the next leg points away; `None` at the
/// goal.
fn follow_route(
    route: &[(f64, f64)],
    leg: &mut usize,
    estimate: Pose2d,
) -> Option<VelocityCommand2d> {
    let follow = PurePursuitConfig {
        lookahead_m: 1.2,
        max_linear_m_s: 1.2,
        max_angular_rad_s: 1.0,
        goal_tolerance_m: 0.6,
        slow_radius_m: 0.0,
    };
    while *leg + 1 < route.len() {
        let (a, b) = (route[*leg], route[*leg + 1]);
        let last = *leg + 2 == route.len();
        let config = PurePursuitConfig {
            slow_radius_m: if last { 1.5 } else { 0.0 },
            goal_tolerance_m: if last { 0.4 } else { follow.goal_tolerance_m },
            ..follow
        };
        let path = Path2d::from_points(&[Vec3::new(a.0, a.1, 0.0), Vec3::new(b.0, b.1, 0.0)]);
        let result = pure_pursuit_follow(&path, estimate, &config).expect("follow");
        if result.reached {
            *leg += 1;
            continue;
        }
        let heading = (b.1 - estimate.y_m).atan2(b.0 - estimate.x_m);
        let error = rne_nav::wrap_angle(heading - estimate.yaw_rad);
        return Some(if error.abs() > 0.9 {
            VelocityCommand2d::new(0.0, config.max_angular_rad_s * error.signum())
        } else {
            result.command
        });
    }
    None
}

/// The route follower, the walk signals, the optional avoidance and the
/// safety gate.
struct Driver {
    route: Line,
    signals: Vec<Signal>,
    safety: Safety,
    front_clearance_m: f64,
    avoider: Option<Avoider>,
}

impl Driver {
    fn new(options: &RunOptions, route: &[(f64, f64)], city: &PlateauCity) -> Self {
        // With traffic, the robot waits for the walk signal.
        let ways = city.ways.as_ref().filter(|_| options.weather.vehicles > 0);
        let signals = ways.map_or(Vec::new(), |w| w.signals.clone());
        Self {
            route: Line::new(route.to_vec()),
            signals,
            safety: Safety::new(options.lidar3d),
            front_clearance_m: f64::INFINITY,
            avoider: options.avoid.then(Avoider::new),
        }
    }

    /// Updates the clearance ahead and the obstacles from a scan.
    fn sense(&mut self, scan: &LaserScan2d, estimate: Pose2d, map: &OccupancyGrid, t: f64) {
        self.front_clearance_m = front_range(scan);
        if let Some(avoider) = &mut self.avoider {
            avoider.sense(scan, estimate, map, t);
        }
    }

    /// Whether the robot stands at a crossing whose walk signal is off (or
    /// goes off too soon).
    fn held(&self, leg: usize, estimate: Pose2d, t: f64) -> bool {
        let (a, b) = (self.route.points[leg], self.route.points[leg + 1]);
        let length = self.route.at_m[leg + 1] - self.route.at_m[leg];
        let along = ((estimate.x_m - a.0) * (b.0 - a.0) + (estimate.y_m - a.1) * (b.1 - a.1))
            / length.max(1.0e-9);
        let s = self.route.at_m[leg] + along.clamp(0.0, length);
        self.signals.iter().any(|signal| {
            (0.0..0.5).contains(&(signal.route_m.0 - s))
                && !signal.walk(t.rem_euclid(SIGNAL_CYCLE_S))
        })
    }

    /// The command for this tick (`None` at the goal).
    fn command(
        &mut self,
        leg: &mut usize,
        (estimate, source, sigma_m): (Pose2d, LocalizationSource, f64),
        t: f64,
        report: &mut RunReport,
    ) -> Option<VelocityCommand2d> {
        let mut command = follow_route(&self.route.points, leg, estimate)?;
        let wait = self.held(*leg, estimate, t);
        if wait {
            report.signal_wait_s += DT_S;
            command.linear_m_s = 0.0;
        }
        if let Some(avoider) = &mut self.avoider {
            command = avoider.command(command, estimate, wait, DT_S);
        }
        Some(
            self.safety
                .gate(command, source, sigma_m, self.front_clearance_m, report),
        )
    }
}

/// Stops after `max_dead_reckoning_s` once the position uncertainty is over
/// 1 m, or after 30 s regardless (until GNSS or LiDAR localizes again), and
/// stops forward motion before anything within 0.6 m ahead.
#[derive(Debug)]
struct Safety {
    max_dead_reckoning_s: f64,
    dead_reckoning_s: f64,
    stopped: bool,
}

impl Safety {
    fn new(lidar3d: bool) -> Self {
        Self {
            max_dead_reckoning_s: if lidar3d {
                MAX_DEAD_RECKONING_3D_S
            } else {
                MAX_DEAD_RECKONING_S
            },
            dead_reckoning_s: 0.0,
            stopped: false,
        }
    }

    fn gate(
        &mut self,
        mut command: VelocityCommand2d,
        source: LocalizationSource,
        sigma_m: f64,
        front_clearance_m: f64,
        report: &mut RunReport,
    ) -> VelocityCommand2d {
        if source == LocalizationSource::DeadReckoning {
            self.dead_reckoning_s += DT_S;
        } else {
            self.dead_reckoning_s = 0.0;
        }
        report.longest_dead_reckoning_s =
            report.longest_dead_reckoning_s.max(self.dead_reckoning_s);
        if self.dead_reckoning_s > self.max_dead_reckoning_s
            && (sigma_m > STOP_SIGMA_M || self.dead_reckoning_s > MAX_DEAD_RECKONING_PLACED_S)
        {
            if !self.stopped {
                report.safety_stops += 1;
            }
            self.stopped = true;
            report.stopped_s += DT_S;
            command = VelocityCommand2d::ZERO;
        } else {
            self.stopped = false;
        }
        if command.linear_m_s > 0.0 && front_clearance_m < STOP_DISTANCE_M {
            command.linear_m_s = 0.0;
            report.obstacle_wait_s += DT_S;
        }
        command
    }
}

fn log_progress(t: f64, report: &RunReport, hybrid: &Localizer, truth: Pose2d, wall_s: f64) {
    eprintln!(
        "    t {t:5.0} s truth ({:7.1}, {:7.1}) error {:5.2} m {:?}; RTK fixed/float/single/none {}/{}/{}/{} [{wall_s:.0} s]",
        truth.x_m,
        truth.y_m,
        report.errors.last().copied().unwrap_or(0.0),
        hybrid.source(),
        report.fixed,
        report.float,
        report.single,
        report.none,
    );
}

fn integrate(pose: Pose2d, v: f64, w: f64, dt: f64) -> Pose2d {
    let yaw = pose.yaw_rad + 0.5 * w * dt;
    Pose2d::new(
        pose.x_m + v * dt * yaw.cos(),
        pose.y_m + v * dt * yaw.sin(),
        rne_nav::wrap_angle(pose.yaw_rad + w * dt),
    )
}

/// A 3D LiDAR reduced to a planar scan the usual way (ground removed, the
/// nearest return in a band about 0.3 m above the local terrain per
/// azimuth): beams march through the terrain-following slice of the city
/// that the prior map also rasterizes. On a slope this keeps uphill
/// buildings in view, as a 3D sensor would.
fn lidar_scan(
    (map, foliage): (&OccupancyGrid, Option<&Foliage>),
    movers: &Movers,
    weather: Weather,
    pose: Pose2d,
    t: f64,
    rng: &mut DeterministicRng,
) -> LaserScan2d {
    let (rain, air) = (weather.rain, weather.air);
    const STEP_M: f64 = 0.05;
    let slice = foliage.map_or(map, |f| &f.world);
    // Chance a beam stops in each step through foliage.
    let stop_in_foliage = 1.0 - (-STEP_M / FOLIAGE_DEPTH_M).exp();
    let scan_key = (t / DT_S).round() as u64;
    let ranges_m = (0..LIDAR_BEAMS)
        .map(|beam| {
            let angle = pose.yaw_rad + TAU * beam as f64 / LIDAR_BEAMS as f64;
            // A fixed number of draws per beam keeps runs comparable.
            let (n, drop, rain_hit, rain_range) = (
                gaussian(rng),
                rng.uniform_f64(0.0, 1.0),
                rng.uniform_f64(0.0, 1.0),
                rng.uniform_f64(0.3, 4.0),
            );
            let air_draws = if air == Air::Clear {
                [0.0; 3]
            } else {
                [(); 3].map(|()| rng.uniform_f64(0.0, 1.0))
            };
            let (dx, dy) = (angle.cos(), angle.sin());
            let mut r = STEP_M;
            let mut range = f64::INFINITY;
            while r <= LIDAR_RANGE_M {
                let p = Vec3::new(pose.x_m + r * dx, pose.y_m + r * dy, 0.0);
                match slice.world_to_grid(p) {
                    Some(coord) if slice.is_occupied(coord) => {
                        let cell = coord.y as usize * slice.width() + coord.x as usize;
                        let leafy = foliage.is_some_and(|f| f.mask[cell]);
                        if !leafy
                            || lidar3d::unit_hash(
                                // Per scan, beam and step (a cell spans two steps).
                                scan_key.wrapping_mul(1_000_003)
                                    ^ ((r / STEP_M).round() as u64) << 9
                                    ^ beam as u64,
                                0xF01A,
                            ) < stop_in_foliage
                        {
                            range = r;
                            break;
                        }
                    }
                    Some(_) => {}
                    None => break,
                }
                r += STEP_M;
            }
            if let Some(person) = pedestrian_range(&movers.people, pose.x_m, pose.y_m, dx, dy) {
                range = range.min(person);
            }
            let at = (pose.x_m, pose.y_m);
            if let Some(car) = vehicle_range_planar(&movers.vehicles, at, (dx, dy), LIDAR_HEIGHT_M)
            {
                range = range.min(car);
            }
            let range = air
                .through(range.is_finite().then_some(range), air_draws)
                .unwrap_or(f64::INFINITY);
            if rain {
                // Rain: wet, scattered returns drop out, ranges get noisier,
                // and drops close to the sensor return the beam early.
                if drop < 0.15 {
                    return f64::INFINITY;
                }
                if rain_hit < 0.02 && rain_range < range {
                    return rain_range;
                }
                return range + 3.0 * LIDAR_NOISE_M * n;
            }
            range + LIDAR_NOISE_M * n
        })
        .collect();
    LaserScan2d {
        time_s: t,
        frame: FrameId::new("laser"),
        angle_min_rad: 0.0,
        angle_increment_rad: TAU / LIDAR_BEAMS as f64,
        range_min_m: 0.05,
        range_max_m: LIDAR_RANGE_M,
        ranges_m,
    }
}

/// LiDAR returns in the map frame.
fn scan_points(scan: &LaserScan2d, pose: Pose2d) -> Vec<(f64, f64)> {
    scan.ranges_m
        .iter()
        .enumerate()
        .filter(|(_, r)| r.is_finite())
        .map(|(i, r)| {
            let angle = pose.yaw_rad + scan.angle_min_rad + i as f64 * scan.angle_increment_rad;
            (pose.x_m + r * angle.cos(), pose.y_m + r * angle.sin())
        })
        .collect()
}

/// The third-nearest return within ±35° of straight ahead (an obstacle hits
/// several beams; a raindrop one).
fn front_range(scan: &LaserScan2d) -> f64 {
    let mut ahead: Vec<f64> = scan
        .ranges_m
        .iter()
        .enumerate()
        .filter(|(i, r)| {
            let angle = scan.angle_min_rad + *i as f64 * scan.angle_increment_rad;
            r.is_finite() && angle.sin().atan2(angle.cos()).abs() < 35.0_f64.to_radians()
        })
        .map(|(_, r)| *r)
        .collect();
    ahead.sort_by(f64::total_cmp);
    ahead.get(2).copied().unwrap_or(f64::INFINITY)
}

pub(crate) fn gaussian(rng: &mut DeterministicRng) -> f64 {
    let u1 = rng.uniform_f64(1.0e-12, 1.0);
    let u2 = rng.uniform_f64(0.0, 1.0);
    (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steady_pulls_beyond_the_covariance_count_as_slipping() {
        let at = |x_m: f64| rne_slam::PointCloudMatch {
            pose: Pose2d::new(x_m, 0.0, 0.0),
            z_m: 0.0,
            position_covariance_m2: [[0.1, 0.0], [0.0, 0.1]],
            yaw_variance_rad2: 1.0e-4,
            rmse_m: 0.05,
            inlier_fraction: 0.8,
            fit_fraction: 0.8,
            map_error: None,
            converged: true,
        };
        let estimate = Pose2d::new(0.0, 0.0, 0.0);
        let mut window = std::collections::VecDeque::new();
        // Tracking: 0.1 m pulls against 0.1 m² average 0.1.
        for i in 0..10 {
            assert!(!slipping(
                &mut window,
                &at(0.1),
                estimate,
                0.1 * f64::from(i)
            ));
        }
        // A slip: 0.5 m pulls (2.5 each) lift the 1 s mean past 1.
        let slipped =
            (10..20).any(|i| slipping(&mut window, &at(0.5), estimate, 0.1 * f64::from(i)));
        assert!(slipped);
        // A jump the gate rejects anyway is left out of the window.
        let mut window = std::collections::VecDeque::new();
        assert!(!slipping(&mut window, &at(5.0), estimate, 0.0));
        assert!(window.is_empty());
    }

    #[test]
    fn astar_goes_around_a_wall_and_keeps_clear_of_it() {
        // A 30 x 20 grid with a wall at x = 15 open only near the top.
        let (w, h) = (30, 20);
        let mut clearance = vec![f64::INFINITY; w * h];
        for j in 0..h {
            for i in 0..w {
                let blocked = i == 15 && j < 16;
                let d = if blocked {
                    0.0
                } else {
                    ((i as f64 - 15.0).abs()).min(if j < 16 { f64::INFINITY } else { 99.0 })
                };
                clearance[j * w + i] = d.max(if blocked { 0.0 } else { 1.6 });
            }
        }
        let costs: Vec<f64> = clearance
            .iter()
            .map(|&c| facade_cost(c).unwrap_or(f64::INFINITY))
            .collect();
        let path = astar(w, h, &costs, 2 * w + 2, 2 * w + 27);
        assert_eq!(*path.first().unwrap(), 2 * w + 2);
        assert_eq!(*path.last().unwrap(), 2 * w + 27);
        assert!(path.iter().all(|&k| clearance[k] >= 1.5));
        // It had to pass the wall's opening.
        assert!(path.iter().any(|&k| k % w == 15 && k / w >= 16));
    }

    #[test]
    fn a_placed_robot_drives_on_dead_reckoning_until_its_uncertainty_or_time_runs_out() {
        let forward = VelocityCommand2d::new(0.5, 0.0);
        let dr = LocalizationSource::DeadReckoning;
        let ticks = |s: f64| (s / DT_S).round() as usize;
        let run = |sigma_m: f64, seconds: f64| {
            let mut safety = Safety::new(true);
            let mut report = RunReport::default();
            let mut last = forward;
            for _ in 0..ticks(seconds) {
                last = safety.gate(forward, dr, sigma_m, f64::INFINITY, &mut report);
            }
            (last, report.safety_stops)
        };
        // Uncertain: the old 3 s limit.
        assert_eq!(run(1.5, 2.9), (forward, 0));
        assert_eq!(run(1.5, 3.2), (VelocityCommand2d::ZERO, 1));
        // Placed to within a metre: on past 3 s, but not past 30 s.
        assert_eq!(run(0.8, 10.0), (forward, 0));
        assert_eq!(run(0.8, 30.2), (VelocityCommand2d::ZERO, 1));
        // A localized tick resets the clock.
        let mut safety = Safety::new(true);
        let mut report = RunReport::default();
        for _ in 0..ticks(3.2) {
            safety.gate(forward, dr, 1.5, f64::INFINITY, &mut report);
        }
        let resumed = safety.gate(
            forward,
            LocalizationSource::Lidar,
            1.5,
            f64::INFINITY,
            &mut report,
        );
        assert_eq!(resumed, forward);
    }

    #[test]
    fn the_receiver_tracks_as_weak_signals_as_the_urbannav_drive() {
        let config = receiver_config();
        assert!(config.is_valid());
        assert_eq!(
            config.signal.tracking_threshold_dbhz,
            URBAN_TRACKING_THRESHOLD_DBHZ
        );
        assert!(
            config.signal.tracking_threshold_dbhz < SignalConfig::default().tracking_threshold_dbhz
        );
        assert!(config.unmodelled.is_enabled());
        assert!(config.unmodelled_loss.is_enabled());
        assert!(config.signal.phase_outage.is_enabled());
    }

    #[test]
    fn simplify_keeps_corners_and_drops_collinear_points() {
        let points: Vec<(f64, f64)> = (0..=10)
            .map(|i| (f64::from(i), 0.0))
            .chain((1..=10).map(|j| (10.0, f64::from(j))))
            .collect();
        assert_eq!(
            simplify(&points, 0.1),
            vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
        );
    }

    #[test]
    fn realistic_wheels_and_gyro_err_as_the_urbannav_drive() {
        let mut quirks = DeterministicRng::new(1);
        let mut rng = DeterministicRng::new(2);
        let forward = VelocityCommand2d {
            linear_m_s: 1.0,
            angular_rad_s: 0.0,
        };
        // The spread of the distance and heading errors over 100 m.
        let (mut wheels, mut gyro) = (0.0, 0.0);
        for run in 0..200 {
            let mut odometry = Odometry {
                quirks: quirks.clone(),
                realistic: true,
                gyro_bias_rad_s: 0.0,
                wheel_scale: 1.0,
                last_command: (0.0, 0.0),
            };
            quirks = DeterministicRng::new(100 + run);
            let (mut x, mut yaw) = (-100.0, 0.0);
            for _ in 0..(100.0 / DT_S) as usize {
                let (v, w) = odometry.read(&forward, &mut rng);
                x += v * DT_S;
                yaw += w * DT_S;
            }
            wheels += x * x / 200.0;
            gyro += yaw * yaw / 200.0;
        }
        assert!((0.07..0.10).contains(&wheels.sqrt()), "{}", wheels.sqrt());
        assert!((0.003..0.006).contains(&gyro.sqrt()), "{}", gyro.sqrt());
        // Standing, the wheels read nothing.
        let mut odometry = Odometry {
            quirks,
            realistic: true,
            gyro_bias_rad_s: 0.0,
            wheel_scale: 1.0,
            last_command: (0.0, 0.0),
        };
        let stop = VelocityCommand2d {
            linear_m_s: 0.0,
            angular_rad_s: 0.0,
        };
        assert_eq!(odometry.read(&stop, &mut rng).0, 0.0);
    }

    #[test]
    fn a_route_past_a_thin_wall_is_free_only_at_a_distance() {
        let route = [(0.0, 0.0), (10.0, 0.0)];
        let wall = |at: f64| move |x: f64, y: f64| (x - 5.0).abs() < 0.2 && (y - at).abs() < 0.06;
        assert!(!route_is_free(&route, wall(0.0)));
        assert!(!route_is_free(&route, wall(0.5)));
        assert!(route_is_free(&route, wall(0.8)));
    }

    #[test]
    fn front_range_only_looks_ahead() {
        let mut ranges_m = vec![f64::INFINITY; 360];
        ranges_m[180] = 0.5; // behind
        ranges_m[20] = 3.0; // 20° to the left
        ranges_m[21] = 3.1;
        ranges_m[22] = 3.2;
        let scan = LaserScan2d {
            time_s: 0.0,
            frame: FrameId::new("laser"),
            angle_min_rad: 0.0,
            angle_increment_rad: TAU / 360.0,
            range_min_m: 0.05,
            range_max_m: 40.0,
            ranges_m,
        };
        assert_eq!(front_range(&scan), 3.2);
        let points = scan_points(&scan, Pose2d::new(1.0, 2.0, 0.0));
        assert_eq!(points.len(), 4);
    }

    #[test]
    fn a_pedestrian_ahead_stops_the_robot_and_rain_degrades_the_scan() {
        // An empty 20 x 20 m slice; one pedestrian 1.5 m ahead.
        let slice = OccupancyGrid::new(200, 200, 0.1, Pose2d::new(-10.0, -10.0, 0.0)).expect("map");
        let pose = Pose2d::new(0.0, 0.0, 0.0);
        let mut rng = DeterministicRng::new(3);
        let person = Movers {
            people: vec![(1.5, 0.0)],
            vehicles: Vec::new(),
        };
        let scan = lidar_scan(
            (&slice, None),
            &person,
            Weather::default(),
            pose,
            0.0,
            &mut rng,
        );
        let ahead = front_range(&scan);
        assert!((ahead - 1.25).abs() < 0.1, "{ahead}");
        // Rain: some beams drop out, a few return from drops close by.
        let dry = scan.ranges_m.iter().filter(|r| r.is_finite()).count();
        let mut finite = 0;
        for _ in 0..20 {
            let wet = lidar_scan(
                (&slice, None),
                &person,
                Weather {
                    rain: true,
                    ..Weather::default()
                },
                pose,
                0.0,
                &mut rng,
            );
            finite += wet.ranges_m.iter().filter(|r| r.is_finite()).count();
        }
        assert!((15..30).contains(&dry), "only the pedestrian: {dry}");
        assert!(
            finite > 20 * dry,
            "drops return beams that would see nothing: {finite}"
        );
    }

    #[test]
    fn hedges_change_width_on_the_run_and_let_some_beams_through() {
        // A 20 x 20 m slice with a 0.8 m hedge across it 3 m ahead, as surveyed.
        let mut slice =
            OccupancyGrid::new(200, 200, 0.1, Pose2d::new(-10.0, -10.0, 0.0)).expect("map");
        let mut city = PlateauCity::synthetic(
            "test",
            (35.69, 139.69),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            50.0,
            crate::plateau::Scenery::default(),
        );
        let pieces: Vec<_> = (0..4)
            .map(|k| crate::plateau::HedgePiece {
                center: (3.0, -7.5 + 5.0 * f64::from(k)),
                yaw: std::f64::consts::FRAC_PI_2,
                length_m: 5.0,
                width_m: 0.8,
                object: 7 + k as u32,
            })
            .collect();
        let mut surveyed = 0;
        for j in 0..200 {
            for i in 0..200 {
                let coord = GridCoord { x: i, y: j };
                let c = slice.grid_to_world(coord);
                if pieces.iter().any(|h| h.contains((c.x, c.y), h.width_m)) {
                    slice.mark_occupied(coord);
                    surveyed += 1;
                } else {
                    slice.mark_free(coord);
                }
            }
        }
        assert!(Foliage::new(&slice, &city).is_none());
        city.hedges = std::sync::Arc::new(pieces);
        let foliage = Foliage::new(&slice, &city).expect("hedges");
        let now = foliage.mask.iter().filter(|&&m| m).count();
        // Each piece is up to 30 % narrower or wider, and not all the same.
        assert!(now != surveyed, "{now} vs {surveyed}");
        let share = now as f64 / surveyed as f64;
        assert!((0.65..1.35).contains(&share), "{share}");
        // Beams into the hedge return from inside it, a few from beyond.
        let mut rng = DeterministicRng::new(5);
        let none = Movers {
            people: Vec::new(),
            vehicles: Vec::new(),
        };
        let (mut inside, mut through, mut total) = (0, 0, 0);
        for k in 0..50 {
            let scan = lidar_scan(
                (&slice, Some(&foliage)),
                &none,
                Weather::default(),
                Pose2d::new(0.0, 0.0, 0.0),
                f64::from(k) * DT_S,
                &mut rng,
            );
            // The beams within 20 degrees of straight ahead.
            for (beam, r) in scan.ranges_m.iter().enumerate() {
                if !(beam < 20 || beam > LIDAR_BEAMS - 20) {
                    continue;
                }
                total += 1;
                if r.is_infinite() {
                    through += 1;
                } else if *r > 2.7 {
                    inside += 1;
                }
            }
        }
        assert!(inside > total * 3 / 4, "{inside} of {total}");
        assert!(through > 0 && through < total / 5, "{through} of {total}");
        // Without the foliage model the hedge is the surveyed wall.
        let wall = lidar_scan(
            (&slice, None),
            &none,
            Weather::default(),
            Pose2d::new(0.0, 0.0, 0.0),
            0.0,
            &mut rng,
        );
        assert!(
            (front_range(&wall) - 2.6).abs() < 0.1,
            "{}",
            front_range(&wall)
        );
    }
}
