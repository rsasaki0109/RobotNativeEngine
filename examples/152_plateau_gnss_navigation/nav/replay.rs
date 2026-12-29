//! `--record-trace FILE` writes what a run's localizer was fed (wheels,
//! GNSS solutions, reduced 3D scans) and the true pose; `--replay
//! FILE[,FILE...] --variants LIST` feeds it again to localizers with other
//! settings. The robot walks as it did when recorded, and each scan is matched
//! once, from the true pose, for all of them, so a replay compares settings in
//! seconds; a run confirms one. `--live-matches` matches each scan from the
//! localizer's own estimate instead, as a run does (minutes), and `--replay-log
//! FILE` writes what each scan did to it. `--learnt-map` corrects the matches
//! as in a run.

use super::{build_localizer, Localizer, MapError, RunOptions, ScanWorld, CLAIM_CHI_SQUARE, DT_S};
use crate::lidar3d;
use crate::plateau::PlateauCity;
use rne_math::Vec3;
use rne_nav::Pose2d;
use rne_slam::{
    AbsoluteHeadingFix, AbsolutePositionFix, FixKind, GnssDecision, MapOffsetError, PointCloudMatch,
};
use std::io::Write;
use std::path::PathBuf;

const TICK: u8 = 0;
const GNSS: u8 = 1;
const SCAN: u8 = 2;

/// Writes a trace as the run goes.
pub(super) struct Recorder<W: Write = std::io::BufWriter<std::fs::File>>(W);

impl Recorder {
    /// The recorder of `--record-trace FILE`, its header written.
    pub(super) fn from_flag(uses_libgnss: bool, start: Pose2d) -> Option<Self> {
        let path = std::env::args()
            .skip_while(|a| a != "--record-trace")
            .nth(1)?;
        let file = std::fs::File::create(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
        Some(Self::new(
            std::io::BufWriter::new(file),
            uses_libgnss,
            start,
        ))
    }
}

impl<W: Write> Recorder<W> {
    fn new(to: W, uses_libgnss: bool, start: Pose2d) -> Self {
        let mut recorder = Self(to);
        recorder.write(&[
            f64::from(u8::from(uses_libgnss)),
            start.x_m,
            start.y_m,
            start.yaw_rad,
        ]);
        recorder
    }

    fn write(&mut self, values: &[f64]) {
        for v in values {
            self.0.write_all(&v.to_le_bytes()).expect("trace");
        }
    }

    pub(super) fn tick(&mut self, v: f64, w: f64, truth: Pose2d) {
        self.0.write_all(&[TICK]).expect("trace");
        self.write(&[v, w, truth.x_m, truth.y_m, truth.yaw_rad]);
    }

    pub(super) fn gnss(
        &mut self,
        fix: Option<&AbsolutePositionFix>,
        heading: Option<&AbsoluteHeadingFix>,
    ) {
        self.0.write_all(&[GNSS]).expect("trace");
        // A missing fix or heading is a NaN time.
        let f = fix.map_or([f64::NAN; 9], |f| {
            [
                f.time_s,
                f.x_m,
                f.y_m,
                f.horizontal_std_m,
                f.satellites_used as f64,
                f.hdop,
                f64::from(u8::from(f.consistent)),
                f.satellites_excluded as f64,
                match f.kind {
                    FixKind::Single => 0.0,
                    FixKind::Float => 1.0,
                    FixKind::Fixed => 2.0,
                },
            ]
        });
        self.write(&f);
        self.write(&heading.map_or([f64::NAN; 3], |h| [h.time_s, h.yaw_rad, h.yaw_std_rad]));
    }

    pub(super) fn scan(&mut self, points: &[Vec3]) {
        self.0.write_all(&[SCAN]).expect("trace");
        self.write(&[points.len() as f64]);
        for p in points {
            self.write(&[p.x, p.y, p.z]);
        }
    }
}

enum Event {
    Tick(f64, f64, Pose2d),
    Gnss(Option<AbsolutePositionFix>, Option<AbsoluteHeadingFix>),
    Scan(Vec<Vec3>),
}

struct Trace {
    uses_libgnss: bool,
    start: Pose2d,
    events: Vec<Event>,
}

fn parse(bytes: &[u8]) -> Option<Trace> {
    let mut at = 0;
    let mut next = |tag: bool| -> Option<f64> {
        if tag {
            at += 1;
            return bytes.get(at - 1).map(|b| f64::from(*b));
        }
        at += 8;
        Some(f64::from_le_bytes(bytes.get(at - 8..at)?.try_into().ok()?))
    };
    let uses_libgnss = next(false)? > 0.5;
    let start = Pose2d::new(next(false)?, next(false)?, next(false)?);
    let mut events = Vec::new();
    while let Some(tag) = next(true) {
        let mut v = || next(false);
        events.push(match tag as u8 {
            TICK => Event::Tick(v()?, v()?, Pose2d::new(v()?, v()?, v()?)),
            GNSS => {
                let fix = AbsolutePositionFix {
                    time_s: v()?,
                    x_m: v()?,
                    y_m: v()?,
                    horizontal_std_m: v()?,
                    satellites_used: v()? as usize,
                    hdop: v()?,
                    consistent: v()? > 0.5,
                    satellites_excluded: v()? as usize,
                    kind: match v()? as u8 {
                        0 => FixKind::Single,
                        1 => FixKind::Float,
                        _ => FixKind::Fixed,
                    },
                };
                let heading = AbsoluteHeadingFix {
                    time_s: v()?,
                    yaw_rad: v()?,
                    yaw_std_rad: v()?,
                };
                Event::Gnss(
                    (!fix.time_s.is_nan()).then_some(fix),
                    (!heading.time_s.is_nan()).then_some(heading),
                )
            }
            _ => {
                let n = v()? as usize;
                let points = (0..n).map(|_| Some(Vec3::new(v()?, v()?, v()?)));
                Event::Scan(points.collect::<Option<_>>()?)
            }
        });
    }
    Some(Trace {
        uses_libgnss,
        start,
        events,
    })
}

/// How a localizer did on a trace.
#[derive(Default)]
struct Outcome {
    errors: Vec<f64>,
    /// Ticks where the truth lay outside the estimate's 99.7 % ellipse.
    outside: usize,
    /// Sum of the claimed position sigma, m.
    claimed_m: f64,
    fused_fixes: usize,
    /// The fused fix farthest from the truth: how far, m, and when, s.
    worst_fix: (f64, f64),
    dead_reckoning: usize,
    /// The odometry scale calibrated by the end.
    odometry_scale: f64,
}

/// Each scan's match, started at the true pose, with that pose.
fn matches(
    trace: &Trace,
    city: &PlateauCity,
    map: &lidar3d::Map3d,
) -> Vec<(Pose2d, Option<PointCloudMatch>)> {
    let mut truth = trace.start;
    let mut scans = Vec::new();
    for event in &trace.events {
        match event {
            Event::Tick(_, _, at) => truth = *at,
            Event::Scan(points) => scans.push((truth, points)),
            Event::Gnss(..) => {}
        }
    }
    let config = lidar3d::match_config();
    let threads = std::thread::available_parallelism().map_or(1, usize::from);
    std::thread::scope(|scope| {
        let handles: Vec<_> = scans
            .chunks(scans.len().div_ceil(threads).max(1))
            .map(|part| {
                scope.spawn(|| {
                    part.iter()
                        .map(|&(at, points)| {
                            let z = city.ground_m(at.x_m, at.y_m) + lidar3d::SENSOR_HEIGHT_M;
                            let mut m = map.cloud.match_scan(points, at, z, &config);
                            if let Some(m) = m.as_mut() {
                                m.map_error = map.cloud.offset_error(points, m, |_| 1.0, &config);
                            }
                            (at, m)
                        })
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().expect("a matching thread"))
            .collect()
    })
}

/// Prints how far the matches are off, and over what distance they stay
/// off the same way.
fn print_matches(matches: &[(Pose2d, Option<PointCloudMatch>)]) {
    let mut travelled = 0.0;
    let mut last = matches[0].0;
    let mut off = Vec::new();
    for (at, m) in matches {
        travelled += (at.x_m - last.x_m).hypot(at.y_m - last.y_m);
        last = *at;
        if let Some(m) = m
            .as_ref()
            .filter(|m| lidar3d::acceptable_from(m, *at, lidar3d::MIN_FIT))
        {
            let yaw = rne_nav::wrap_angle(m.pose.yaw_rad - at.yaw_rad);
            off.push([travelled, m.pose.x_m - at.x_m, m.pose.y_m - at.y_m, yaw]);
        }
    }
    let n = off.len().max(1) as f64;
    let mean = |f: fn(&[f64; 4]) -> f64| off.iter().map(f).sum::<f64>() / n;
    let square = mean(|o| 0.5 * (o[1] * o[1] + o[2] * o[2]));
    println!(
        "  {} of {} scans matched, off by {:.2} m per axis and {:.4} rad (RMS)",
        off.len(),
        matches.len(),
        square.sqrt(),
        mean(|o| o[3] * o[3]).sqrt()
    );
    // How far off walls a metre out would put the matches: the wall offset
    // that explains the errors seen, in three groups by how exposed they are.
    let mut told: Vec<[f64; 4]> = matches
        .iter()
        .filter_map(|(at, m)| {
            Some((
                at,
                m.filter(|m| lidar3d::acceptable_from(m, *at, lidar3d::MIN_FIT))?,
            ))
        })
        .filter_map(|(at, m)| {
            let e = m.map_error?;
            let [[a, _], [_, d]] = e.position_covariance_m2;
            let yaw = rne_nav::wrap_angle(m.pose.yaw_rad - at.yaw_rad);
            let off = (m.pose.x_m - at.x_m).powi(2) + (m.pose.y_m - at.y_m).powi(2);
            Some([a + d, off, e.yaw_variance_rad2, yaw * yaw])
        })
        .collect();
    told.sort_by(|a, b| a[0].total_cmp(&b[0]));
    for part in told.chunks(told.len().div_ceil(3).max(1)) {
        let mean = |k: usize| (part.iter().map(|t| t[k]).sum::<f64>() / part.len() as f64).sqrt();
        println!(
            "  walls 1 m off would put {} matches {:.2} m and {:.4} rad off; they are {:.2} m and {:.4} rad off",
            part.len(),
            mean(0),
            mean(2),
            mean(1),
            mean(3)
        );
    }
    let correlations: Vec<String> = [1.0, 2.0, 5.0, 10.0, 20.0, 40.0]
        .iter()
        .map(|&lag| {
            let (mut sum, mut count, mut b) = (0.0, 0.0_f64, 0);
            for a in &off {
                while b < off.len() && off[b][0] < a[0] + lag {
                    b += 1;
                }
                if let Some(o) = off.get(b) {
                    sum += 0.5 * (a[1] * o[1] + a[2] * o[2]);
                    count += 1.0;
                }
            }
            format!("{lag:.0} m {:.2}", sum / count.max(1.0) / square)
        })
        .collect();
    println!(
        "  correlation of that error over the way: {}",
        correlations.join(", ")
    );
}

/// The error of walls `sigma_m` off, from that of walls a metre off.
fn scaled(e: MapOffsetError, sigma_m: f64) -> MapOffsetError {
    let by = sigma_m * sigma_m;
    MapOffsetError {
        position_covariance_m2: e.position_covariance_m2.map(|row| row.map(|v| by * v)),
        yaw_variance_rad2: by * e.yaw_variance_rad2,
    }
}

/// `points` matched from the pose `from`, with the map's error.
fn match_from(
    points: &[Vec3],
    from: Pose2d,
    city: &PlateauCity,
    map: &lidar3d::Map3d,
) -> Option<PointCloudMatch> {
    let config = lidar3d::match_config();
    let z = city.ground_m(from.x_m, from.y_m) + lidar3d::SENSOR_HEIGHT_M;
    let mut m = map.cloud.match_scan(points, from, z, &config)?;
    m.map_error = map.cloud.offset_error(points, &m, |_| 1.0, &config);
    Some(m)
}

/// One line of `--replay-log`: where the robot was, where the localizer had
/// it, its sigma, and the match it got.
fn log_scan(
    log: &mut impl Write,
    t: f64,
    truth: Pose2d,
    localizer: &Localizer,
    m: Option<&PointCloudMatch>,
    fix: [f64; 4],
) {
    let e = localizer.pose();
    let (claimed_m, chi_square) = localizer
        .claim(truth)
        .map_or((f64::NAN, f64::NAN), |c| (c.0, c.1));
    let mut row = vec![t, truth.x_m, truth.y_m, truth.yaw_rad];
    row.extend([e.x_m, e.y_m, e.yaw_rad, claimed_m]);
    row.extend(m.map_or([f64::NAN; 9], |m| {
        let c = m.position_covariance_m2;
        [
            m.pose.x_m,
            m.pose.y_m,
            m.pose.yaw_rad,
            m.fit_fraction,
            m.inlier_fraction,
            c[0][0],
            c[0][1],
            c[1][1],
            f64::from(u8::from(lidar3d::acceptable_from(m, e, lidar3d::MIN_FIT))),
        ]
    }));
    row.push(chi_square);
    row.extend(fix);
    // What walls a metre off would make of the match.
    let walls = m.and_then(|m| m.map_error);
    row.extend(walls.map_or([f64::NAN; 3], |e| {
        let [[a, _], [_, d]] = e.position_covariance_m2;
        [a, d, e.yaw_variance_rad2]
    }));
    let row: Vec<String> = row.iter().map(|v| format!("{v:.5}")).collect();
    writeln!(log, "{}", row.join(",")).expect("--replay-log");
}

/// The city and map to match against as the replay goes.
type Live<'a> = Option<(&'a PlateauCity, &'a lidar3d::Map3d)>;

fn replay(
    trace: &Trace,
    matches: &[(Pose2d, Option<PointCloudMatch>)],
    (mut localizer, wall_sigma_m): (Localizer, f64),
    (live, own): (Live, Option<&lidar3d::Warp>),
    mut log: Option<std::io::BufWriter<std::fs::File>>,
) -> Outcome {
    let mut matches = matches.iter();
    let mut outcome = Outcome::default();
    let mut tick = 0_usize;
    // The solution since the last scan: where, its kind, and whether fused.
    let mut last_fix = [f64::NAN; 4];
    let mut learnt_offset_m = [0.0; 2];
    let mut truth = trace.start;
    let judge = |l: &Localizer, truth: Pose2d, o: &mut Outcome| {
        let Localizer::Hybrid(h) = l else { return };
        let p = h.pose();
        o.errors.push((p.x_m - truth.x_m).hypot(p.y_m - truth.y_m));
        let (claimed_m, chi_square) = l.claim(truth).expect("a hybrid");
        o.outside += usize::from(chi_square > CLAIM_CHI_SQUARE);
        o.claimed_m += claimed_m;
        o.dead_reckoning += usize::from(h.source() == rne_slam::LocalizationSource::DeadReckoning);
    };
    for event in &trace.events {
        let t = tick.saturating_sub(1) as f64 * DT_S;
        match event {
            Event::Tick(v, w, at) => {
                if tick > 0 {
                    judge(&localizer, truth, &mut outcome);
                }
                truth = *at;
                localizer.predict(DT_S, *v, *w);
                tick += 1;
            }
            Event::Gnss(fix, heading) => {
                let d = localizer.update_gnss(fix.as_ref(), heading.as_ref(), t);
                if let Some(f) = fix {
                    let fused = f64::from(u8::from(d == Some(GnssDecision::Fused)));
                    last_fix = [f.x_m, f.y_m, f64::from(f.kind as u8), fused];
                }
                if let (Some(GnssDecision::Fused), Some(f)) = (d, fix) {
                    outcome.fused_fixes += 1;
                    let off = (f.x_m - truth.x_m).hypot(f.y_m - truth.y_m);
                    if off > outcome.worst_fix.0 {
                        outcome.worst_fix = (off, t);
                    }
                }
            }
            Event::Scan(points) => {
                let from_truth = matches.next().and_then(|(_, m)| *m);
                let from = super::passes::on_the_map(localizer.pose(), learnt_offset_m);
                let raw = match live {
                    Some((city, map)) => match_from(points, from, city, map),
                    None => from_truth,
                };
                let raw = raw.map(|m| own.map_or(m, |own| own.misplaced(m)));
                if let Some(log) = &mut log {
                    log_scan(log, t, truth, &localizer, raw.as_ref(), last_fix);
                    last_fix = [f64::NAN; 4];
                }
                let m = raw.map(|mut m| {
                    m.map_error = m.map_error.map(|e| scaled(e, wall_sigma_m));
                    super::passes::corrected(m, &mut learnt_offset_m)
                });
                let pose = localizer.pose();
                if let Localizer::Hybrid(h) = &mut localizer {
                    let m = m.filter(|m| lidar3d::acceptable_from(m, pose, lidar3d::MIN_FIT));
                    h.update_lidar_match(m.as_ref(), t).expect("lidar");
                }
            }
        }
    }
    outcome.odometry_scale = localizer.odometry_scale();
    outcome
}

/// `--variants` as `SIGMA_M:YAW_RAD:CORRELATION_M:PROCESS[:WALL_SIGMA_M
/// [:GNSS_SIGMA_M:GNSS_S]]` separated by commas.
fn variants() -> Vec<MapError> {
    std::env::args()
        .skip_while(|a| a != "--variants")
        .nth(1)
        .unwrap_or_else(|| "0:0:10:0.05".into())
        .split(',')
        .map(|v| {
            let v: Vec<f64> = v.split(':').map(|x| x.parse().expect("number")).collect();
            MapError {
                sigma_m: v[0],
                yaw_sigma_rad: v[1],
                correlation_m: v[2],
                process_m2_s: v[3],
                wall_sigma_m: v.get(4).copied().unwrap_or(0.0),
                gnss: (
                    v.get(5).copied().unwrap_or(0.0),
                    v.get(6).copied().unwrap_or(0.0),
                ),
            }
        })
        .collect()
}

/// `--replay-log FILE`: each scan of the variant `k` as a line of
/// [`log_scan`], in `FILE` with `.k` added.
fn log_file(k: usize) -> Option<std::io::BufWriter<std::fs::File>> {
    let path = crate::flags::args()
        .skip_while(|a| a != "--replay-log")
        .nth(1)?;
    let path = format!("{path}.{k}");
    let file = std::fs::File::create(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut log = std::io::BufWriter::new(file);
    let names = "t,x,y,yaw,ex,ey,eyaw,sigma,mx,my,myaw,fit,inliers,cxx,cxy,cyy,taken,chi2,fx,fy,fkind,fused,wxx,wyy,wyaw";
    writeln!(log, "{names}").expect("--replay-log");
    Some(log)
}

pub(crate) fn run(
    city: &PlateauCity,
    route: &[(f64, f64)],
    options: RunOptions,
    cloud: Option<&lidar3d::Map3d>,
    traces: &[PathBuf],
) -> Result<(), String> {
    let map = cloud.ok_or("--replay needs --lidar3d")?;
    let world = ScanWorld::new(city, route, &options);
    let variants = variants();
    let live = crate::flags::args().any(|a| a == "--live-matches");
    let own = lidar3d::Warp::of_pass(options.seed);
    for path in traces {
        let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let trace = parse(&bytes).ok_or_else(|| format!("{}: cut short", path.display()))?;
        println!("  {}: {} events", path.display(), trace.events.len());
        // Matched from the variants' own estimates, those from the truth go unused.
        let matches = if live {
            Vec::new()
        } else {
            let matches = matches(&trace, city, map);
            print_matches(&matches);
            matches
        };
        let next = std::sync::atomic::AtomicUsize::new(0);
        let lines = std::sync::Mutex::new(Vec::new());
        std::thread::scope(|scope| {
            for _ in 0..std::thread::available_parallelism().map_or(1, usize::from) {
                scope.spawn(|| loop {
                    let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(&v) = variants.get(k) else { break };
                    let localizer = build_localizer(
                        world.map(),
                        (trace.start, 0.1),
                        (trace.uses_libgnss, false, true),
                        options.osm_map_sigma_m,
                        v,
                    );
                    let log = log_file(k);
                    let live = live.then_some((city, map));
                    let mut o = replay(&trace, &matches, (localizer, v.wall_sigma_m), (live, own.as_ref()), log);
                    let n = o.errors.len().max(1) as f64;
                    let worst = o
                        .errors
                        .iter()
                        .enumerate()
                        .max_by(|a, b| a.1.total_cmp(b.1))
                        .map_or(0.0, |(tick, _)| tick as f64 * DT_S);
                    let rmse = (o.errors.iter().map(|e| e * e).sum::<f64>() / n).sqrt();
                    o.errors.sort_by(f64::total_cmp);
                    let line = format!(
                        "    {:.2} m {:.4} rad {:4.0} m {:.4} m2/s, walls {:.2} m, GNSS {:.2} m {:.0} s: RMSE {rmse:.3} m, p95 {:.2}, max {:.2} (at {worst:.0} s); \
                         claims {:.2} m, truth outside 99.7 % {:.0} % of the time; {} fixes fused, the worst {:.2} m off (at {:.0} s), {:.0} s dead reckoning; odometry scale {:.4}",
                        v.sigma_m, v.yaw_sigma_rad, v.correlation_m, v.process_m2_s, v.wall_sigma_m, v.gnss.0, v.gnss.1,
                        o.errors.get((0.95 * n) as usize).copied().unwrap_or(0.0),
                        o.errors.last().copied().unwrap_or(0.0),
                        o.claimed_m / n,
                        100.0 * o.outside as f64 / n,
                        o.fused_fixes,
                        o.worst_fix.0,
                        o.worst_fix.1,
                        o.dead_reckoning as f64 * DT_S,
                        o.odometry_scale,
                    );
                    lines.lock().expect("lines").push((k, line));
                });
            }
        });
        let mut lines = lines.into_inner().expect("lines");
        lines.sort();
        for (_, line) in lines {
            println!("{line}");
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_trace_reads_back_as_written() {
        let mut bytes = Vec::new();
        let at = |x: f64| Pose2d::new(x, 2.0, 0.3);
        let fix = AbsolutePositionFix {
            time_s: 5.0,
            x_m: 1.5,
            y_m: -2.5,
            horizontal_std_m: 0.02,
            satellites_used: 9,
            hdop: 1.1,
            consistent: true,
            satellites_excluded: 1,
            kind: FixKind::Float,
        };
        let mut recorder = Recorder::new(&mut bytes, true, at(1.0));
        recorder.tick(0.5, -0.1, at(1.1));
        recorder.gnss(Some(&fix), None);
        recorder.gnss(None, None);
        recorder.scan(&[Vec3::new(1.0, 2.0, 3.0), Vec3::new(4.0, 5.0, 6.0)]);
        let trace = parse(&bytes).expect("whole");
        assert!(trace.uses_libgnss && trace.start == at(1.0));
        let [Event::Tick(v, w, truth), Event::Gnss(f, None), Event::Gnss(None, None), Event::Scan(points)] =
            &trace.events[..]
        else {
            panic!("{} events", trace.events.len());
        };
        assert_eq!((*v, *w, *truth), (0.5, -0.1, at(1.1)));
        assert_eq!(*f, Some(fix));
        assert_eq!(points[1], Vec3::new(4.0, 5.0, 6.0));
        // One cut short in a record is refused.
        assert!(parse(&bytes[..bytes.len() - 4]).is_none());
    }
}
