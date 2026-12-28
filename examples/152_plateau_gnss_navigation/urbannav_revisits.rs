//! `--urbannav-revisits MATCHES --rtk SOLUTIONS`: whether the map's offsets
//! learnt from a real drive ([`rne_slam::MapOffsets`]) hold when it comes back.
//!
//! MATCHES is what `--urbannav-lidar SCANS --export-matches OUT --scan-step 1`
//! wrote, SOLUTIONS what `--urbannav-rtk DIR --real --export-solutions OUT`
//! wrote. Before each street driven a second time, the learner gets the drive up to
//! a minute earlier: its matches and its receiver's RTK fixes. The way
//! between is the reference track's with an error like the robot's wheels put
//! on it (the drive's own wheel speed is not used). What it then foretells for the
//! street is set against how far the scans there are off the reference track.

use crate::nav::gaussian;
use rne_core::DeterministicRng;
use rne_slam::{MapOffsets, MapOffsetsConfig, PassMeasurement, PassSample};
use std::collections::HashMap;
use std::path::Path;

/// Samples are this far apart, as [`crate::passes`] has them.
const EVERY_M: f64 = 2.0;
/// A place within this of one passed longer than [`AWAY_S`] ago is a revisit.
const SAME_PLACE_M: f64 = 5.0;
const AWAY_S: f64 = 120.0;
/// The learner knows the drive up to this long before the revisit.
const BEFORE_S: f64 = 60.0;
/// Variance the made-up wheels' error gains per meter and axis, m²: the
/// simulated robot's calibrated wheels gain 0.0003-0.0007.
const WHEELS_M2_PER_M: f64 = 0.0006;
/// Draws of the wheels' error.
const DRAWS: u64 = 5;
/// Offset of the walls, m, as for `--wall-error 0.42,0.3`, and the rest.
const WALLS_M: f64 = 0.42;
const REST_M: f64 = 0.3;

/// A scan's match against the map.
#[derive(Clone, Copy)]
struct Scan {
    tow_s: f64,
    travelled_m: f64,
    /// Where the reference track has the scan.
    at: [f64; 2],
    /// How far off it the match is.
    off: [f64; 2],
    walls_m2: [f64; 2],
}

/// The lines of `kind` in a CSV with a header, as numbers by column.
fn read(path: &Path, kind: &str) -> Result<Vec<HashMap<String, f64>>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut lines = text.lines();
    let names: Vec<&str> = lines.next().unwrap_or_default().split(',').collect();
    let rows = lines
        .filter(|l| l.split(',').next() == Some(kind))
        .map(|l| {
            let cells = names.iter().zip(l.split(',')).skip(1);
            cells
                .map(|(name, v)| Some((name.to_string(), v.parse().ok()?)))
                .collect::<Option<_>>()
        });
    rows.collect::<Option<_>>()
        .ok_or_else(|| format!("{}: a cell is no number", path.display()))
}

fn load_scans(path: &Path) -> Result<Vec<Scan>, String> {
    let rows = read(path, "real")?;
    let mut scans: Vec<Scan> = Vec::with_capacity(rows.len());
    for row in &rows {
        let of = |name: &str| {
            row.get(name)
                .copied()
                .ok_or_else(|| format!("{}: no column {name}", path.display()))
        };
        let at = [of("x")?, of("y")?];
        let travelled_m = scans
            .last()
            .map_or(0.0, |s| s.travelled_m + distance(s.at, at));
        scans.push(Scan {
            tow_s: of("tow_s")?,
            travelled_m,
            at,
            off: [of("dx")?, of("dy")?],
            walls_m2: [of("walls_xx")?, of("walls_yy")?].map(|v| v * WALLS_M * WALLS_M),
        });
    }
    if scans.len() < 2 {
        return Err(format!("{}: no real matches", path.display()));
    }
    Ok(scans)
}

/// The fixed solutions: time, and offset from the reference track without the
/// median one (the base's position is known only through the track).
fn load_fixes(path: &Path) -> Result<Vec<(f64, [f64; 2])>, String> {
    let rows = read(path, "fixed")?;
    let of =
        |name: &str| -> Option<Vec<f64>> { rows.iter().map(|r| r.get(name).copied()).collect() };
    let (Some(t), Some(dx), Some(dy)) = (of("tow_s"), of("dx"), of("dy")) else {
        return Err(format!("{}: needs tow_s, dx, dy", path.display()));
    };
    let median = |v: &[f64]| {
        let mut v = v.to_vec();
        v.sort_by(f64::total_cmp);
        v.get(v.len() / 2).copied().unwrap_or(0.0)
    };
    let (mx, my) = (median(&dx), median(&dy));
    let offsets = dx.iter().zip(&dy).map(|(x, y)| [x - mx, y - my]);
    Ok(t.into_iter().zip(offsets).collect())
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// The indices of `travelled` at least [`EVERY_M`] apart.
fn thinned(travelled: impl Iterator<Item = f64>) -> Vec<usize> {
    let mut last = f64::NEG_INFINITY;
    let far = travelled.enumerate().filter(|(_, s)| {
        let keep = s - last >= EVERY_M;
        if keep {
            last = *s;
        }
        keep
    });
    far.map(|(i, _)| i).collect()
}

/// The streets driven again: runs of scans (thinned) near an earlier one.
fn revisits(scans: &[Scan]) -> Vec<Vec<usize>> {
    let mut visits: Vec<Vec<usize>> = Vec::new();
    for i in thinned(scans.iter().map(|s| s.travelled_m)) {
        let s = &scans[i];
        let before = |o: &&Scan| s.tow_s - o.tow_s > AWAY_S;
        if !scans
            .iter()
            .take_while(before)
            .any(|o| distance(o.at, s.at) < SAME_PLACE_M)
        {
            continue;
        }
        match visits.last_mut() {
            Some(v) if s.tow_s - scans[v[v.len() - 1]].tow_s < 30.0 => v.push(i),
            _ => visits.push(vec![i]),
        }
    }
    visits.retain(|v| v.len() >= 5);
    visits
}

/// The drive before `until_s` as a robot would have recorded it, its wheels'
/// error drawn with `seed`.
fn pass_before(
    scans: &[Scan],
    fixes: &[(f64, [f64; 2])],
    until_s: f64,
    seed: u64,
) -> Vec<PassSample> {
    let mut rng = DeterministicRng::new(0x0D0 ^ (seed << 16));
    let mut error = [0.0; 2];
    let mut wheels = Vec::with_capacity(scans.len());
    for (i, s) in scans.iter().enumerate() {
        let step = s.travelled_m - scans[i.saturating_sub(1)].travelled_m;
        error = error.map(|e| e + (WHEELS_M2_PER_M * step).sqrt() * gaussian(&mut rng));
        wheels.push([0, 1].map(|k| s.at[k] + error[k]));
    }
    let known = scans.partition_point(|s| s.tow_s < until_s);
    let mut samples: Vec<PassSample> = thinned(scans[..known].iter().map(|s| s.travelled_m))
        .into_iter()
        .map(|i| PassSample {
            travelled_m: scans[i].travelled_m,
            odometry_m: wheels[i],
            measured_m: [0, 1].map(|k| scans[i].at[k] + scans[i].off[k]),
            by: PassMeasurement::Match {
                wall_variance_m2: scans[i].walls_m2,
            },
        })
        .collect();
    // A fix lies between two scans.
    let placed: Vec<PassSample> = fixes
        .iter()
        .filter(|(t, _)| *t < until_s)
        .filter_map(|(t, off)| {
            let i = scans.partition_point(|s| s.tow_s <= *t);
            let (a, b) = (scans.get(i.checked_sub(1)?)?, scans.get(i)?);
            let share = (t - a.tow_s) / (b.tow_s - a.tow_s);
            let mix = |a: f64, b: f64| a + share * (b - a);
            Some(PassSample {
                travelled_m: mix(a.travelled_m, b.travelled_m),
                odometry_m: [0, 1].map(|k| mix(wheels[i - 1][k], wheels[i][k])),
                measured_m: [0, 1].map(|k| mix(a.at[k], b.at[k]) + off[k]),
                by: PassMeasurement::Fix,
            })
        })
        .collect();
    let kept = thinned(placed.iter().map(|s| s.travelled_m));
    samples.extend(kept.into_iter().map(|i| placed[i]));
    samples
}

/// One scan of a revisit: what it is off, what is left after subtracting what
/// was learnt, and the variance claimed for that.
#[derive(Clone, Copy)]
struct Foretold {
    off: [f64; 2],
    left: [f64; 2],
    variance_m2: [f64; 2],
}

fn rms(v: impl Iterator<Item = [f64; 2]>) -> f64 {
    let (sum, n) = v.fold((0.0, 0), |(s, n), [x, y]| (s + x * x + y * y, n + 2));
    (sum / f64::from(n.max(1))).sqrt()
}

fn print_line(name: &str, all: &[Foretold]) {
    let outside = |f: &&Foretold| {
        let square = |k: usize| f.left[k] * f.left[k] / f.variance_m2[k];
        // 99.7 %, two degrees of freedom.
        square(0) + square(1) > 11.62
    };
    println!(
        "    {name:<28} off {:.2} m per axis, {:.2} m after subtracting the learnt offset; claims {:.2} m, outside its 99.7 % ellipse {:.0} %",
        rms(all.iter().map(|f| f.off)),
        rms(all.iter().map(|f| f.left)),
        rms(all.iter().map(|f| f.variance_m2.map(f64::sqrt))),
        100.0 * all.iter().filter(outside).count() as f64 / all.len().max(1) as f64
    );
}

/// The 95 % interval of the RMS left over the RMS off, resampling stretches of
/// 20 scans (some 50-100 m, further than the errors go on).
fn interval(all: &[Foretold]) -> (f64, f64) {
    let blocks: Vec<&[Foretold]> = all.chunks(20).collect();
    let mut rng = DeterministicRng::new(20);
    let mut ratios: Vec<f64> = (0..2000)
        .map(|_| {
            let drawn: Vec<Foretold> = (0..blocks.len())
                .flat_map(|_| blocks[(rng.next_u64() % blocks.len() as u64) as usize])
                .copied()
                .collect();
            rms(drawn.iter().map(|f| f.left)) / rms(drawn.iter().map(|f| f.off))
        })
        .collect();
    ratios.sort_by(f64::total_cmp);
    (ratios[50], ratios[1949])
}

/// Prints, per revisit and over all, the matches' error before and after
/// subtracting what the earlier drive taught.
pub(crate) fn run(matches: &Path) -> Result<(), String> {
    let solutions = crate::flags::args()
        .skip_while(|a| a != "--rtk")
        .nth(1)
        .ok_or("--urbannav-revisits needs --rtk SOLUTIONS")?;
    let scans = load_scans(matches)?;
    let fixes = load_fixes(Path::new(&solutions))?;
    let visits = revisits(&scans);
    println!(
        "UrbanNav Shinjuku: {} scans over {:.0} m, {} RTK fixes; {} streets driven again",
        scans.len(),
        scans[scans.len() - 1].travelled_m,
        fixes.len(),
        visits.len()
    );
    for (name, pass_sigma_m) in [
        ("all of the error taken as the map's", 0.0),
        (
            "a part taken as the pass's own",
            MapOffsetsConfig::default().pass_sigma_m,
        ),
    ] {
        println!("  {name} ({pass_sigma_m} m):");
        let config = MapOffsetsConfig {
            shift_sigma_m: REST_M,
            pass_sigma_m,
            ..MapOffsetsConfig::default()
        };
        // Kept in the order driven, one draw of the wheels after the other.
        let mut all = Vec::new();
        for visit in &visits {
            let (first, last) = (&scans[visit[0]], &scans[visit[visit.len() - 1]]);
            let mut foretold = Vec::new();
            for seed in 0..DRAWS {
                let pass = pass_before(&scans, &fixes, first.tow_s - BEFORE_S, seed);
                let learnt = MapOffsets::learn(&[pass], config).map_err(|e| e.to_string())?;
                foretold.extend(visit.iter().map(|&i| {
                    let s = &scans[i];
                    let place = [0, 1].map(|k| s.at[k] + s.off[k]);
                    let there = learnt.at(place, s.walls_m2);
                    Foretold {
                        off: s.off,
                        left: [0, 1].map(|k| s.off[k] - there.offset_m[k]),
                        variance_m2: there.variance_m2,
                    }
                }));
            }
            let start = scans[0].tow_s;
            let label = format!(
                "{:.0}-{:.0} s, {} scans:",
                first.tow_s - start,
                last.tow_s - start,
                visit.len()
            );
            print_line(&label, &foretold);
            all.extend(foretold);
        }
        print_line("all:", &all);
        // One draw's worth: the draws share the scans.
        let one: Vec<Foretold> = {
            let mut one = Vec::new();
            let mut at = 0;
            for visit in &visits {
                one.extend_from_slice(&all[at..at + visit.len()]);
                at += visit.len() * DRAWS as usize;
            }
            one
        };
        let (low, high) = interval(&one);
        println!(
            "    left over off, first draw: {:.2} (95 % interval {low:.2} to {high:.2})",
            rms(one.iter().map(|f| f.left)) / rms(one.iter().map(|f| f.off))
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A drive of 300 m out and, 300 s after, the same again, the map 0.3 m off.
    fn drive() -> Vec<Scan> {
        let along = |k: usize| (k % 100) as f64 * 3.0;
        (0..200)
            .map(|k| Scan {
                tow_s: k as f64 + if k < 100 { 0.0 } else { 300.0 },
                travelled_m: k as f64 * 3.0,
                at: [along(k), 0.0],
                off: [0.0, 0.3],
                walls_m2: [0.0; 2],
            })
            .collect()
    }

    #[test]
    fn the_second_time_round_is_a_revisit() {
        let visits = revisits(&drive());
        assert_eq!(visits.len(), 1);
        assert_eq!((visits[0][0], visits[0].len()), (100, 100));
    }

    #[test]
    fn a_pass_holds_only_what_came_before() {
        let scans = drive();
        let fixes: Vec<(f64, [f64; 2])> = (0..90).map(|t| (f64::from(t), [0.0; 2])).collect();
        let pass = pass_before(&scans, &fixes, 50.0, 1);
        assert!(pass.iter().all(|s| s.travelled_m <= 150.0));
        let learnt = MapOffsets::learn(&[pass], MapOffsetsConfig::default()).expect("learnt");
        let there = learnt.at([75.0, 0.3], [0.0; 2]).offset_m;
        assert!((there[1] - 0.3).abs() < 0.12, "{there:?}");
    }
}
