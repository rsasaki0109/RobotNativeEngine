//! Pedestrians on the sidewalks along the route, and the weather.

use crate::ways::{Line, Walk, Ways};
use rne_core::DeterministicRng;
use rne_gnss::{SceneBox, SurfaceMaterial};
use rne_math::Vec3;

/// Body radius of a pedestrian for the LiDAR, meters.
pub(crate) const PEDESTRIAN_RADIUS_M: f64 = 0.28;
/// Pedestrians keep at least this far from the robot's centre, meters.
pub(crate) const PERSONAL_SPACE_M: f64 = 0.9;
/// Height of a pedestrian, meters.
pub(crate) const PEDESTRIAN_HEIGHT_M: f64 = 1.7;

/// Conditions of a run.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Weather {
    /// Pedestrians walking along the route.
    pub pedestrians: usize,
    /// Rain: LiDAR dropouts, noise and drop returns; wet, stronger GNSS
    /// reflectors.
    pub rain: bool,
    /// People crossing the intersection at the start of the route in waves
    /// on the walk signal, straight across and diagonally (a scramble
    /// crossing).
    pub scramble: usize,
    /// Vehicles on the street beside the route.
    pub vehicles: usize,
    /// Fog or falling snow, for the LiDARs ([`Air::through`]).
    pub air: Air,
}

/// What the air holds besides rain, as the LiDARs see it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) enum Air {
    /// Nothing.
    #[default]
    Clear,
    /// Dense fog: [`FOG_VISIBILITY_M`], or `--visibility`.
    Fog,
    /// Moderate snowfall: [`SNOW_VISIBILITY_M`], or `--visibility`.
    Snow,
}

/// Visibility in dense fog, m: the Japan Meteorological Agency's threshold
/// for a dense-fog warning on land (taken as the meteorological optical
/// range).
pub(crate) const FOG_VISIBILITY_M: f64 = 100.0;
/// Visibility in moderate snowfall, m.
pub(crate) const SNOW_VISIBILITY_M: f64 = 500.0;
/// Range at which an average target's return is just detected in clear
/// air, m (a 16-beam LiDAR's rated 100 m); the LiDARs use less of it.
const NOMINAL_RANGE_M: f64 = 100.0;
/// Fog's extinction over the visibility, for the range a LiDAR loses: the
/// physical 3.0 (meteorological optical range, 5 % contrast) and half as
/// much again, as the ranges measured in a fog chamber (Li et al. 2020,
/// Fig. 8a; Bijelic et al. 2018, Fig. 7) come out.
const FOG_EXTINCTION_TIMES_VISIBILITY: f64 = 4.5;
/// Falling snow's extinction over the visibility: half of Koschmieder's
/// 3.912, since only the beams that meet flakes lose, and then a part
/// (Hahner et al. 2022); an estimate, not a measurement.
const SNOW_EXTINCTION_TIMES_VISIBILITY: f64 = 0.5 * 3.912;
/// The fog's own echo, in units of the detection threshold, times the
/// visibility, m: at 100 m it outshines a dark (10 %) target beyond about
/// 10 m and a bright (90 %) one beyond about 20 m, where Hahner et al.'s
/// (2021) fog model (backscatter 0.046 / visibility) puts the crossover.
const FOG_ECHO_TIMES_VISIBILITY_M: f64 = 700.0;
/// The fog's echo comes from this range, m (Bijelic et al. 2018, Fig. 8;
/// Heinzler et al. 2019: from 1.5 m, mostly within 5 m).
const FOG_ECHO_RANGE_M: (f64, f64) = (1.5, 5.0);
/// Share of beams a snowflake returns early in moderate snowfall (the
/// CADC dataset's medium to heavy snow: 0.4-1.3 % of a scan within 4-6 m).
const SNOW_HIT_SHARE: f64 = 0.02;
/// Falling snow returns beams from this range, most of them near its start
/// (WADS: most snow returns within 5 m), m.
const SNOW_ECHO_RANGE_M: (f64, f64) = (1.0, 6.0);

/// `--visibility <m>`: the fog's or the snowfall's visibility instead of
/// [`FOG_VISIBILITY_M`] or [`SNOW_VISIBILITY_M`].
fn visibility_override_m() -> Option<f64> {
    static VISIBILITY: std::sync::OnceLock<Option<f64>> = std::sync::OnceLock::new();
    *VISIBILITY.get_or_init(|| {
        let args: Vec<String> = crate::flags::args().collect();
        args.iter()
            .position(|a| a == "--visibility")
            .and_then(|i| args.get(i + 1))
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|v| v.is_finite() && *v > 0.0)
    })
}

impl Air {
    /// Visibility, m: [`FOG_VISIBILITY_M`] or [`SNOW_VISIBILITY_M`], or
    /// `--visibility`; infinite in clear air.
    pub(crate) fn visibility_m(self) -> f64 {
        match self {
            Self::Clear => f64::INFINITY,
            Self::Fog => visibility_override_m().unwrap_or(FOG_VISIBILITY_M),
            Self::Snow => visibility_override_m().unwrap_or(SNOW_VISIBILITY_M),
        }
    }

    /// Extinction coefficient at the LiDAR's 905 nm for the range it loses,
    /// 1/m ([`FOG_EXTINCTION_TIMES_VISIBILITY`],
    /// [`SNOW_EXTINCTION_TIMES_VISIBILITY`]).
    pub(crate) fn extinction_per_m(self) -> f64 {
        match self {
            Self::Clear => 0.0,
            Self::Fog => FOG_EXTINCTION_TIMES_VISIBILITY / self.visibility_m(),
            Self::Snow => SNOW_EXTINCTION_TIMES_VISIBILITY / self.visibility_m(),
        }
    }

    /// What a beam returns through this air. The target at `range` (or
    /// none) is seen if its echo, attenuated both ways, clears the
    /// detection threshold (`draws[0]` sets its reflectivity, 0.5-1.5 of an
    /// average one). In fog the beam's echo off the fog itself, 1.5-5 m
    /// out, is reported instead when it is the stronger one (`draws[1]`
    /// scales it, 0-2 times [`FOG_ECHO_TIMES_VISIBILITY_M`] / visibility;
    /// `draws[2]` sets where): always on a beam into the open, rarely in
    /// front of a near target. In snow [`SNOW_HIT_SHARE`] of the beams
    /// return off a flake in front of the target, most of them near the
    /// sensor. Three draws per beam in [0, 1), so runs in the same air stay
    /// comparable.
    pub(crate) fn through(self, range: Option<f64>, draws: [f64; 3]) -> Option<f64> {
        if self == Self::Clear {
            return range;
        }
        let alpha = self.extinction_per_m();
        let echo = |r: f64| {
            let reflectivity = 0.5 + draws[0];
            reflectivity * (NOMINAL_RANGE_M / r.max(0.1)).powi(2) * (-2.0 * alpha * r).exp()
        };
        let target = range.filter(|&r| echo(r) >= 1.0);
        match self {
            Self::Clear => range,
            Self::Fog => {
                let fog = 2.0 * draws[1] * FOG_ECHO_TIMES_VISIBILITY_M / self.visibility_m();
                let stronger = fog >= 1.0 && target.is_none_or(|r| fog > echo(r));
                if stronger {
                    let (near, far) = FOG_ECHO_RANGE_M;
                    Some(near + (far - near) * draws[2])
                } else {
                    target
                }
            }
            Self::Snow => {
                let (near, far) = SNOW_ECHO_RANGE_M;
                let flake =
                    (draws[1] < SNOW_HIT_SHARE).then(|| near + (far - near) * draws[2] * draws[2]);
                match (target, flake) {
                    (Some(t), Some(f)) => Some(t.min(f)),
                    (t, f) => t.or(f),
                }
            }
        }
    }
}

/// One pedestrian walking back and forth along a stretch of the route.
#[derive(Clone, Copy, Debug)]
struct Walker {
    /// Which of the crowd's walks it is on.
    walk: usize,
    start_m: f64,
    span_m: f64,
    lateral_m: f64,
    speed_m_s: f64,
    phase_m: f64,
}

/// One pedestrian of a scramble crossing: from one corner to another on each
/// walk phase, waiting at the corner otherwise.
#[derive(Clone, Copy, Debug)]
struct Crosser {
    corners: [(f64, f64); 2],
    delay_s: f64,
    speed_m_s: f64,
}

/// Signal cycle of the scramble crossing, seconds, and its walk phase.
pub(crate) const SIGNAL_CYCLE_S: f64 = 100.0;
pub(crate) const WALK_PHASE_S: f64 = 45.0;
/// Half-size of the crossing (corner to centre along each axis), meters.
const CROSSING_HALF_M: f64 = 14.0;

/// Pedestrians walking the sidewalks along a route, 1.2-3 m to either side
/// of it, at 0.9-1.6 m/s, each turning back at the ends of its 30-90 m
/// stretch, and optionally a scramble crossing at the route's start.
/// Deterministic from the seed.
#[derive(Clone, Debug)]
pub(crate) struct Crowd {
    walks: Vec<Walk>,
    walkers: Vec<Walker>,
    crossing: (f64, f64),
    crossers: Vec<Crosser>,
}

impl Crowd {
    pub(crate) fn new(route: &[(f64, f64)], count: usize, seed: u64) -> Self {
        let line = Line::new(route.to_vec());
        let total = line.length_m();
        let mut rng = DeterministicRng::new(seed);
        let walkers = (0..count)
            .map(|_| {
                let span_m = rng.uniform_f64(30.0, 90.0).min(total);
                let side = if rng.uniform_f64(0.0, 1.0) < 0.5 {
                    -1.0
                } else {
                    1.0
                };
                Walker {
                    walk: 0,
                    start_m: rng.uniform_f64(0.0, (total - span_m).max(0.0)),
                    span_m,
                    lateral_m: side * rng.uniform_f64(1.2, 3.0),
                    speed_m_s: rng.uniform_f64(0.9, 1.6),
                    phase_m: rng.uniform_f64(0.0, 2.0 * span_m),
                }
            })
            .collect();
        Self {
            walks: vec![Walk {
                line,
                room: Vec::new(),
            }],
            walkers,
            crossing: route[0],
            crossers: Vec::new(),
        }
    }

    /// People on the sidewalks of a city's ways, in turn on each: they stay
    /// between the walls and the curb and turn back at the crossings, which
    /// they leave to the scramble's people.
    pub(crate) fn on_sidewalks(ways: &Ways, count: usize, seed: u64) -> Self {
        let mut rng = DeterministicRng::new(seed);
        let walkers = (0..count)
            .filter_map(|k| {
                let walk = k % ways.walks.len();
                let room = &ways.walks[walk].room;
                // Up to 90 m around a random spot, as far as the sidewalk goes.
                let (from, to) = (0..20).find_map(|_| {
                    let middle = rng.uniform_f64(0.0, room.len() as f64) as usize;
                    let half = rng.uniform_f64(15.0, 45.0) as usize;
                    room.get(middle).copied().flatten()?;
                    let from = (middle.saturating_sub(half)..middle)
                        .rev()
                        .find(|&i| room[i].is_none())
                        .map_or(middle.saturating_sub(half), |i| i + 1);
                    let end = (middle + half).min(room.len() - 1);
                    let to = (middle..=end)
                        .find(|&i| room[i].is_none())
                        .map_or(end, |i| i - 1);
                    (to >= from + 8).then_some((from as f64, to as f64))
                })?;
                Some(Walker {
                    walk,
                    start_m: from,
                    span_m: to - from,
                    lateral_m: rng.uniform_f64(-3.0, 3.0),
                    speed_m_s: rng.uniform_f64(0.9, 1.6),
                    phase_m: rng.uniform_f64(0.0, 2.0 * (to - from)),
                })
            })
            .collect();
        Self {
            walks: ways.walks.clone(),
            walkers,
            crossing: ways.route[0],
            crossers: Vec::new(),
        }
    }

    /// Adds `count` people crossing the intersection at the route's start:
    /// each walk phase every one walks from its corner to another one
    /// (straight across or diagonally), leaving within the first 10 s.
    pub(crate) fn with_scramble(self, count: usize, seed: u64) -> Self {
        let h = CROSSING_HALF_M;
        self.with_scramble_at([(h, h), (-h, h), (-h, -h), (h, -h)], count, seed)
    }

    /// [`Self::with_scramble`] between corners given relative to the route's
    /// start.
    pub(crate) fn with_scramble_at(
        mut self,
        corners: [(f64, f64); 4],
        count: usize,
        seed: u64,
    ) -> Self {
        let mut rng = DeterministicRng::new(seed);
        self.crossers = (0..count)
            .map(|_| {
                let from = (rng.uniform_f64(0.0, 4.0) as usize).min(3);
                let step = 1 + (rng.uniform_f64(0.0, 3.0) as usize).min(2);
                let jitter = |rng: &mut DeterministicRng, c: (f64, f64)| {
                    (
                        c.0 + rng.uniform_f64(-2.0, 2.0),
                        c.1 + rng.uniform_f64(-2.0, 2.0),
                    )
                };
                let a = jitter(&mut rng, corners[from]);
                let b = jitter(&mut rng, corners[(from + step) % 4]);
                Crosser {
                    corners: [a, b],
                    delay_s: rng.uniform_f64(0.0, 10.0),
                    speed_m_s: rng.uniform_f64(1.0, 1.5),
                }
            })
            .collect();
        self
    }

    /// Where a crosser is at `time_s`: it goes one way per walk phase.
    fn crosser_at(&self, c: &Crosser, time_s: f64) -> (f64, f64) {
        let cycle = (time_s / SIGNAL_CYCLE_S).floor();
        let into = time_s - cycle * SIGNAL_CYCLE_S;
        // Even cycles a -> b, odd cycles b -> a.
        let [a, b] = if cycle as i64 % 2 == 0 {
            c.corners
        } else {
            [c.corners[1], c.corners[0]]
        };
        let length = (b.0 - a.0).hypot(b.1 - a.1).max(1.0e-9);
        let walked = if into < WALK_PHASE_S {
            ((into - c.delay_s) * c.speed_m_s).clamp(0.0, length)
        } else {
            length
        };
        let f = walked / length;
        (
            self.crossing.0 + a.0 + f * (b.0 - a.0),
            self.crossing.1 + a.1 + f * (b.1 - a.1),
        )
    }

    /// Pedestrian positions at `time_s`; anyone walking the sidewalk who
    /// would come closer than [`PERSONAL_SPACE_M`] to the robot at `robot`
    /// steps around it. People on the scramble crossing do not: the robot
    /// has to find its way through them.
    pub(crate) fn positions(&self, time_s: f64, robot: (f64, f64)) -> Vec<(f64, f64)> {
        let walking = self.walkers.iter().map(|w| {
            // Back and forth over the span.
            let d = (w.phase_m + w.speed_m_s * time_s).rem_euclid(2.0 * w.span_m);
            let along = if d < w.span_m { d } else { 2.0 * w.span_m - d };
            (
                self.walks[w.walk].beside(w.start_m + along, w.lateral_m),
                w.lateral_m,
            )
        });
        let crossing = self.crossers.iter().map(|c| self.crosser_at(c, time_s));
        walking
            .map(|((x, y), side)| {
                let (dx, dy) = (x - robot.0, y - robot.1);
                let distance = dx.hypot(dy);
                if distance >= PERSONAL_SPACE_M {
                    (x, y)
                } else if distance > 1.0e-6 {
                    let scale = PERSONAL_SPACE_M / distance;
                    (robot.0 + dx * scale, robot.1 + dy * scale)
                } else {
                    (robot.0 + side.signum() * PERSONAL_SPACE_M, robot.1)
                }
            })
            .chain(crossing)
            .collect()
    }
}

impl Walk {
    /// A point on the walk, to the left (positive) or right of its line by
    /// `lateral_m` or as far as there is room.
    fn beside(&self, s_m: f64, lateral_m: f64) -> (f64, f64) {
        let lateral = if self.room.is_empty() {
            lateral_m
        } else {
            let last = self.room.len() - 1;
            let at = |k: usize| self.room[k.min(last)].unwrap_or((0.0, 0.0));
            let k = s_m.max(0.0) as usize;
            let (a, b, f) = (at(k), at(k + 1), s_m.max(0.0).fract());
            let between = |a: f64, b: f64| a + f * (b - a);
            lateral_m.clamp(-between(a.1, b.1), between(a.0, b.0))
        };
        let (x, y, _) = self.line.beside(s_m, lateral);
        (x, y)
    }
}

/// Pedestrians as GNSS occluders (bodies absorb rather than mirror).
pub(crate) fn pedestrian_boxes(
    positions: &[(f64, f64)],
    ground: impl Fn(f64, f64) -> f64,
) -> Vec<SceneBox> {
    positions
        .iter()
        .map(|&(x, y)| {
            let z = ground(x, y);
            SceneBox::new(
                Vec3::new(x - 0.25, y - 0.2, z),
                Vec3::new(x + 0.25, y + 0.2, z + PEDESTRIAN_HEIGHT_M),
                SurfaceMaterial::ABSORBER,
            )
        })
        .collect()
}

/// Range along a ray from `(ox, oy)` in direction `(dx, dy)` to the nearest
/// pedestrian body, if any.
pub(crate) fn pedestrian_range(
    positions: &[(f64, f64)],
    ox: f64,
    oy: f64,
    dx: f64,
    dy: f64,
) -> Option<f64> {
    positions
        .iter()
        .filter_map(|&(px, py)| {
            let (fx, fy) = (ox - px, oy - py);
            let b = fx * dx + fy * dy;
            let c = fx * fx + fy * fy - PEDESTRIAN_RADIUS_M * PEDESTRIAN_RADIUS_M;
            let disc = b * b - c;
            (disc >= 0.0).then(|| -b - disc.sqrt()).filter(|t| *t > 0.0)
        })
        .fold(None, |best: Option<f64>, t| {
            Some(best.map_or(t, |b| b.min(t)))
        })
}

/// Wet surfaces reflect GNSS more strongly (a water film raises the
/// reflection coefficient): concrete about 2 dB, asphalt about 3 dB less
/// loss. Rain itself attenuates L-band by well under 0.1 dB over a
/// slant path, so it is not modelled.
pub(crate) fn wet(material: SurfaceMaterial) -> SurfaceMaterial {
    if material == SurfaceMaterial::CONCRETE {
        SurfaceMaterial {
            reflection_loss_db: 6.0,
        }
    } else if material == SurfaceMaterial::GROUND {
        SurfaceMaterial {
            reflection_loss_db: 9.0,
        }
    } else if material == SurfaceMaterial::GLASS {
        SurfaceMaterial {
            reflection_loss_db: 3.5,
        }
    } else {
        material
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walkers_stay_beside_the_route_and_bounce_within_their_stretch() {
        let route = [(0.0, 0.0), (100.0, 0.0), (100.0, 50.0)];
        let crowd = Crowd::new(&route, 20, 7);
        for t in [0.0, 13.0, 77.0, 400.0] {
            for (x, y) in crowd.positions(t, (-100.0, -100.0)) {
                // Within 3 m of one of the legs.
                let near_first = (0.0..=100.0).contains(&x) && y.abs() <= 3.0 + 1e-9;
                let near_second = (97.0..=103.0).contains(&x) && (-3.0..=53.0).contains(&y);
                assert!(near_first || near_second, "({x}, {y}) at {t}");
            }
        }
    }

    #[test]
    fn pedestrians_step_around_the_robot() {
        let route = [(0.0, 0.0), (100.0, 0.0)];
        let crowd = Crowd::new(&route, 40, 9);
        for t in 0..200 {
            let robot = (f64::from(t) * 0.5, 0.0);
            for (x, y) in crowd.positions(f64::from(t), robot) {
                assert!((x - robot.0).hypot(y - robot.1) >= PERSONAL_SPACE_M - 1e-9);
            }
        }
    }

    #[test]
    fn the_scramble_crossing_moves_on_the_walk_signal() {
        let route = [(0.0, 0.0), (100.0, 0.0)];
        let crowd = Crowd::new(&route, 0, 3).with_scramble(30, 4);
        let far = (1.0e4, 1.0e4);
        let at = |t: f64| crowd.positions(t, far);
        // Everyone stays on the crossing (corners at +-14 m, jitter 2 m).
        for t in [0.0, 20.0, 44.0, 60.0, 130.0] {
            for (x, y) in at(t) {
                assert!(x.abs() <= 16.5 && y.abs() <= 16.5, "({x}, {y}) at {t}");
            }
        }
        // They walk during the walk phase and stand still after it.
        let moved = |a: f64, b: f64| {
            at(a)
                .iter()
                .zip(at(b))
                .filter(|(p, q)| (p.0 - q.0).hypot(p.1 - q.1) > 0.5)
                .count()
        };
        assert!(moved(12.0, 18.0) >= 25, "{}", moved(12.0, 18.0));
        assert_eq!(moved(60.0, 90.0), 0);
        // The next cycle takes them back.
        let start = at(0.0);
        let back = at(2.0 * SIGNAL_CYCLE_S);
        assert!(start
            .iter()
            .zip(&back)
            .all(|(p, q)| (p.0 - q.0).hypot(p.1 - q.1) < 1.0e-9));
    }

    #[test]
    fn a_ray_hits_the_nearest_body() {
        let people = [(5.0, 0.0), (3.0, 0.1), (3.0, 5.0)];
        let r = pedestrian_range(&people, 0.0, 0.0, 1.0, 0.0).unwrap();
        assert!(
            (r - (3.0 - (0.28_f64.powi(2) - 0.01).sqrt())).abs() < 1e-9,
            "{r}"
        );
        assert!(pedestrian_range(&people, 0.0, 0.0, -1.0, 0.0).is_none());
    }

    #[test]
    fn fog_shortens_the_reach_and_snow_returns_beams_early() {
        // Clear air passes everything through.
        assert_eq!(Air::Clear.through(Some(55.0), [0.0; 3]), Some(55.0));
        assert_eq!(Air::Clear.through(None, [0.0; 3]), None);
        // Dense fog, its echo weak: an average target at 25 m is seen, at
        // 32 m not (the chamber's 50-90 % targets at 100 m visibility).
        let average = [0.5, 0.0, 0.0];
        assert_eq!(Air::Fog.through(Some(25.0), average), Some(25.0));
        assert_eq!(Air::Fog.through(Some(32.0), average), None);
        // An average fog echo (7 thresholds) hides a target at 20 m, not
        // one at 5 m, and fills a beam into the open, 1.5-5 m out.
        let fog = [0.5, 0.5, 0.5];
        assert_eq!(Air::Fog.through(Some(5.0), fog), Some(5.0));
        assert_eq!(Air::Fog.through(Some(20.0), fog), Some(3.25));
        assert_eq!(Air::Fog.through(None, fog), Some(3.25));
        // Snow attenuates little: 60 m is still seen.
        assert_eq!(Air::Snow.through(Some(60.0), [0.5, 0.5, 0.0]), Some(60.0));
        // A flake in front of the target wins, and returns a beam that hit
        // nothing; most are near the sensor.
        let r = Air::Snow.through(Some(20.0), [0.5, 0.01, 0.5]).unwrap();
        assert!((r - 2.25).abs() < 1e-9, "{r}");
        assert_eq!(Air::Snow.through(None, [0.5, 0.01, 1.0]), Some(6.0));
        assert_eq!(Air::Snow.through(None, [0.5, 0.5, 0.5]), None);
    }
}
