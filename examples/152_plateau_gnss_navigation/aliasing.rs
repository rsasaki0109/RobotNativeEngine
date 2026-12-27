//! `--aliasing`: the look-alike stretches of the route for a planar LiDAR,
//! found from the prior map before any run.

use crate::nav;
use crate::plateau::PlateauCity;
use rne_nav::Pose2d;
use rne_slam::{AliasingAnalyzer, AliasingConfig, LikelihoodConfig, LookAlike};

/// Route samples this far apart, meters.
const STEP_M: f64 = 5.0;
/// A rival fitting this well (of the truth's score) is a danger zone.
pub(crate) const DANGER_RATIO: f64 = 0.95;
/// ... and this well a caution zone.
pub(crate) const CAUTION_RATIO: f64 = 0.9;

/// One route sample and its best separate rival, if any.
pub(crate) struct Sample {
    /// Arc length along the route, meters.
    pub(crate) station_m: f64,
    /// The pose on the route, heading along it.
    pub(crate) pose: Pose2d,
    /// The best rival that is a separate peak.
    pub(crate) rival: Option<LookAlike>,
}

/// Samples the route every [`STEP_M`] and searches each sample's rivals in
/// the planar prior map the runs localize in (25 m around, as far as the
/// lost-robot search reaches; headings within 0.15 rad, as the gyro keeps
/// them; the run's 40 m LiDAR range).
pub(crate) fn survey(city: &PlateauCity, route: &[(f64, f64)], surface_only: bool) -> Vec<Sample> {
    let map = nav::build_prior_map(city, route);
    let defaults = AliasingConfig::default();
    let analyzer = AliasingAnalyzer::new(
        &map,
        AliasingConfig {
            max_range_m: nav::LIDAR_RANGE_M,
            likelihood: LikelihoodConfig {
                surface_only,
                ..defaults.likelihood
            },
            ..defaults
        },
    )
    .expect("analyzer");
    let mut samples = Vec::new();
    let mut walked = 0.0;
    let mut next = 0.0;
    for leg in route.windows(2) {
        let (a, b) = (leg[0], leg[1]);
        let length = (b.0 - a.0).hypot(b.1 - a.1);
        if length < 1.0e-9 {
            continue;
        }
        let yaw = (b.1 - a.1).atan2(b.0 - a.0);
        while next <= walked + length {
            let f = (next - walked) / length;
            let pose = Pose2d::new(a.0 + f * (b.0 - a.0), a.1 + f * (b.1 - a.1), yaw);
            samples.push(Sample {
                station_m: next,
                pose,
                rival: analyzer.look_alike(pose),
            });
            next += STEP_M;
        }
        walked += length;
    }
    samples
}

/// Prints the danger and caution zones (runs of consecutive samples) and
/// returns map marks: red danger, orange caution, cyan the rivals.
pub(crate) fn print(samples: &[Sample]) -> Vec<(f64, f64, [u8; 3])> {
    let ratio = |s: &Sample| s.rival.map_or(0.0, |r| r.ratio());
    let danger = samples.iter().filter(|s| ratio(s) >= DANGER_RATIO).count();
    let caution = samples
        .iter()
        .filter(|s| (CAUTION_RATIO..DANGER_RATIO).contains(&ratio(s)))
        .count();
    println!(
        "  look-alikes for a planar LiDAR, {} samples every {STEP_M:.0} m: danger (rival >= {DANGER_RATIO} of the truth's fit) at {danger} ({:.0} %), caution (>= {CAUTION_RATIO}) at {caution} ({:.0} %)",
        samples.len(),
        100.0 * danger as f64 / samples.len().max(1) as f64,
        100.0 * caution as f64 / samples.len().max(1) as f64,
    );
    let mut marks = Vec::new();
    let mut zone: Option<(f64, f64, f64, f64)> = None; // start, end, worst ratio, its separation
    let flush = |zone: &mut Option<(f64, f64, f64, f64)>| {
        if let Some((start, end, worst, separation)) = zone.take() {
            println!(
                "    {start:>5.0}-{end:<5.0} m along the route: best rival fits {:.3} of the truth, {separation:.1} m away",
                worst
            );
        }
    };
    for s in samples {
        let r = ratio(s);
        if r >= CAUTION_RATIO {
            let rival = s.rival.expect("rival");
            marks.push((
                s.pose.x_m,
                s.pose.y_m,
                if r >= DANGER_RATIO {
                    [255, 30, 30]
                } else {
                    [255, 150, 0]
                },
            ));
            marks.push((rival.rival.x_m, rival.rival.y_m, [0, 230, 255]));
            zone = Some(match zone {
                Some((start, _, worst, separation)) if r <= worst => {
                    (start, s.station_m, worst, separation)
                }
                Some((start, ..)) => (start, s.station_m, r, rival.separation_m()),
                None => (s.station_m, s.station_m, r, rival.separation_m()),
            });
        } else {
            flush(&mut zone);
        }
    }
    flush(&mut zone);
    marks
}

/// `--aliasing [--surface-field]`: surveys the route, prints its zones and
/// returns the map marks.
pub(crate) fn run(
    city: &PlateauCity,
    route: &[(f64, f64)],
) -> Result<Vec<(f64, f64, [u8; 3])>, String> {
    let started = std::time::Instant::now();
    let surface_only = crate::flags::args().any(|a| a == "--surface-field");
    let samples = survey(city, route, surface_only);
    let marks = print(&samples);
    println!(
        "  ({} likelihood field, {:.0} s)",
        if surface_only {
            "facades-only"
        } else {
            "filled"
        },
        started.elapsed().as_secs_f64()
    );
    Ok(marks)
}
