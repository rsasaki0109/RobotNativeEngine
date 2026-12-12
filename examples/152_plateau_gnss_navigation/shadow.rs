//! `--shadow-matching CSV`: 3D-mapping-aided shadow matching on the real
//! UrbanNav drive through Nishi-Shinjuku.
//!
//! Which satellites a street hides depends on where across the street the
//! antenna is: from the north side of an east-west street the southern sky
//! is open and the northern sky behind the facade, and the other way round
//! on the south side. Shadow matching (Groves 2011; Wang, Groves and Ziebart
//! 2013) turns that around. For each candidate position near a prior, the
//! PLATEAU model predicts which satellites are in line of sight, and the
//! candidates whose predictions agree best with the signals the receiver
//! tracks strongly are where it most likely is. It needs no pseudorange, so
//! the NLOS delays that throw a least-squares fix off across the street do
//! not reach it.
//!
//! The drive gives the u-blox F9P's real C/N0 at each true position; the
//! same is scored with the example's simulated receiver at the same places,
//! so the two tell whether the simulation is kinder to shadow matching than
//! the street is.

use crate::plateau::PlateauCity;
use crate::urbannav::{self, Row};
use rne_core::DeterministicRng;
use rne_gnss::{Geodetic, GnssScene};
use rne_math::Vec3;
use std::path::Path;

/// Probability that a satellite in line of sight is tracked at
/// [`STRONG_DBHZ`] or more (rounded from the drive itself: 66 %, see
/// `--urbannav`, so in-sample).
pub(crate) const P_STRONG_IF_LOS: f64 = 0.7;
/// Probability that a satellite out of line of sight is tracked that
/// strongly (the drive: 0.4 % of the blocked, 4.6 % of the NLOS).
pub(crate) const P_STRONG_IF_HIDDEN: f64 = 0.03;
/// A signal at least this strong counts as direct, dB-Hz.
const STRONG_DBHZ: f64 = 40.0;
/// Candidates within this of the prior, along each axis, m.
const SEARCH_HALF_WIDTH_M: f64 = 20.0;
/// Spacing of the candidate grid, m.
const GRID_STEP_M: f64 = 1.0;
/// The prior's error: uniform within this, along each axis, m.
const PRIOR_ERROR_M: f64 = 10.0;
/// The prior's sigma (of its uniform error), m.
const PRIOR_SIGMA_M: f64 = PRIOR_ERROR_M / 1.732_050_807_568_877_2;
/// The windows scored, in 1 s epochs.
const WINDOWS: [usize; 3] = [1, 5, 10];
/// Every this many epochs (1 s apart) is scored.
const EPOCH_STRIDE: usize = 5;
/// The street's direction is taken from the reference's displacement over
/// this many epochs, if it moved at least [`MIN_DISPLACEMENT_M`].
const HEADING_SPAN: usize = 5;
const MIN_DISPLACEMENT_M: f64 = 3.0;

/// The log-likelihood of the observed strong signals given which of the
/// satellites a candidate has in line of sight.
pub(crate) fn log_likelihood(line_of_sight: &[bool], strong: &[bool]) -> f64 {
    line_of_sight
        .iter()
        .zip(strong)
        .map(|(&los, &strong)| {
            let p = if los {
                P_STRONG_IF_LOS
            } else {
                P_STRONG_IF_HIDDEN
            };
            if strong {
                p.ln()
            } else {
                (1.0 - p).ln()
            }
        })
        .sum()
}

/// One epoch's signals: unit directions toward the satellites (ENU),
/// whether each was tracked strongly, and where the antenna was relative to
/// the window's first epoch (from odometry; here the reference's own
/// displacement).
pub(crate) struct Observation {
    pub(crate) shift: (f64, f64),
    pub(crate) directions: Vec<Vec3>,
    pub(crate) strong: Vec<bool>,
}

/// Shadow matching over a window of epochs: the log-likelihood of every
/// candidate on a grid around `prior` (x, y), as `(x, y, score)`, each
/// scored on every epoch of the window at its shifted place.
/// `antenna_z(x, y)` is the antenna's height at a candidate and
/// `occluded(origin, direction)` whether the model blocks a ray.
/// Candidates under a roof (blocked straight up) at the first epoch are
/// left out.
pub(crate) fn score_window(
    prior: (f64, f64),
    window: &[Observation],
    antenna_z: &dyn Fn(f64, f64) -> f64,
    occluded: &dyn Fn(Vec3, Vec3) -> bool,
) -> Vec<(f64, f64, f64)> {
    let steps = (SEARCH_HALF_WIDTH_M / GRID_STEP_M).round() as i32;
    let mut scored = Vec::new();
    let mut los = Vec::new();
    for i in -steps..=steps {
        for j in -steps..=steps {
            let x = prior.0 + f64::from(i) * GRID_STEP_M;
            let y = prior.1 + f64::from(j) * GRID_STEP_M;
            if occluded(Vec3::new(x, y, antenna_z(x, y)), Vec3::new(0.0, 0.0, 1.0)) {
                continue;
            }
            let mut score = 0.0;
            for o in window {
                let (ox, oy) = (x + o.shift.0, y + o.shift.1);
                let at = Vec3::new(ox, oy, antenna_z(ox, oy));
                los.clear();
                los.extend(o.directions.iter().map(|d| !occluded(at, *d)));
                score += log_likelihood(&los, &o.strong);
            }
            scored.push((x, y, score));
        }
    }
    scored
}

/// The posterior mean of scored candidates: flat over the grid, or with a
/// Gaussian prior of `prior_sigma_m` around `prior`. `None` with no
/// candidates.
pub(crate) fn posterior_mean(
    scored: &[(f64, f64, f64)],
    prior: (f64, f64),
    prior_sigma_m: Option<f64>,
) -> Option<(f64, f64)> {
    let weight = |&(x, y, score): &(f64, f64, f64)| {
        score
            - prior_sigma_m.map_or(0.0, |s| {
                ((x - prior.0).powi(2) + (y - prior.1).powi(2)) / (2.0 * s * s)
            })
    };
    let best = scored.iter().map(weight).fold(f64::NEG_INFINITY, f64::max);
    let (mut sx, mut sy, mut sw) = (0.0, 0.0, 0.0);
    for c in scored {
        let w = (weight(c) - best).exp();
        sx += w * c.0;
        sy += w * c.1;
        sw += w;
    }
    (sw > 0.0).then(|| (sx / sw, sy / sw))
}

/// The errors (along the street, across it) of the prior and of the
/// shadow-matched position at one scored epoch, against the reference.
type Errors = Vec<((f64, f64), (f64, f64))>;

/// Loads the drive's PLATEAU tiles and scores shadow matching on it.
pub(crate) fn run(data: &Path, csv: &Path) -> Result<(), String> {
    let city = urbannav::load_city(data)?;
    let rows = urbannav::read(csv)?;
    let epochs = split_epochs(&rows);
    let scene = GnssScene {
        mesh: Some(city.mesh.clone()),
        ..GnssScene::open_sky()
    };
    let receiver = crate::nav::receiver_config();
    let positions: Vec<Vec3> = epochs.iter().map(|e| antenna(&city, &e[0])).collect();
    // Each epoch's directions and strong signals, real and simulated.
    let observe = |k: usize, base: Vec3| -> [Observation; 2] {
        let truth = positions[k];
        let directions: Vec<Vec3> = epochs[k].iter().map(direction).collect();
        let real = epochs[k]
            .iter()
            .map(|r| r.cn0_dbhz.is_some_and(|c| c >= STRONG_DBHZ))
            .collect();
        let simulated = epochs[k]
            .iter()
            .zip(&directions)
            .map(|(r, d)| {
                urbannav::simulate(&receiver, &scene, r, truth, *d)
                    .and_then(|s| s.cn0_dbhz)
                    .is_some_and(|c| c >= STRONG_DBHZ)
            })
            .collect();
        let shift = (truth.x - base.x, truth.y - base.y);
        [real, simulated].map(|strong| Observation {
            shift,
            directions: directions.clone(),
            strong,
        })
    };
    let occluded = |o: Vec3, d: Vec3| city.mesh.occluded(o, d, 3_000.0);
    let mut rng = DeterministicRng::new(0x5AD0_3A7C);
    // Per window: real flat, real with the prior, simulated flat, simulated with the prior.
    let mut results: Vec<[Errors; 4]> = WINDOWS.iter().map(|_| Default::default()).collect();
    let started = std::time::Instant::now();
    let longest = WINDOWS.iter().copied().max().unwrap_or(1);
    for k in (0..epochs.len().saturating_sub(longest)).step_by(EPOCH_STRIDE) {
        let Some(along) = street_direction(&positions, k) else {
            continue;
        };
        let truth = positions[k];
        let offset = (
            rng.uniform_f64(-PRIOR_ERROR_M, PRIOR_ERROR_M),
            rng.uniform_f64(-PRIOR_ERROR_M, PRIOR_ERROR_M),
        );
        let prior = (truth.x + offset.0, truth.y + offset.1);
        let height = truth.z - city.ground_m(truth.x, truth.y);
        let antenna_z = |x: f64, y: f64| city.ground_m(x, y) + height;
        let error = |p: (f64, f64)| {
            let (dx, dy) = (p.0 - truth.x, p.1 - truth.y);
            (dx * along.0 + dy * along.1, -dx * along.1 + dy * along.0)
        };
        let (mut real, mut simulated) = (Vec::new(), Vec::new());
        for n in 0..longest {
            let [r, s] = observe(k + n, truth);
            real.push(r);
            simulated.push(s);
        }
        for (w, out) in WINDOWS.iter().zip(results.iter_mut()) {
            for (window, errors) in [&real, &simulated].into_iter().zip(out.chunks_mut(2)) {
                let scored = score_window(prior, &window[..*w], &antenna_z, &occluded);
                for (sigma, e) in [None, Some(PRIOR_SIGMA_M)]
                    .into_iter()
                    .zip(errors.iter_mut())
                {
                    if let Some(m) = posterior_mean(&scored, prior, sigma) {
                        e.push((error(prior), error(m)));
                    }
                }
            }
        }
    }
    println!(
        "Shadow matching on the UrbanNav drive: every {EPOCH_STRIDE} s while moving, a prior \
         off by up to {PRIOR_ERROR_M:.0} m each way, candidates every {GRID_STEP_M:.0} m within \
         {SEARCH_HALF_WIDTH_M:.0} m, over windows of 1 s epochs ({:.0} s)",
        started.elapsed().as_secs_f64()
    );
    print_errors("the prior", &results[0][0], |e| e.0);
    for (w, [real, real_prior, simulated, simulated_prior]) in WINDOWS.iter().zip(&results) {
        print_errors(&format!("u-blox F9P, {w} s"), real, |e| e.1);
        print_errors("  + the prior", real_prior, |e| e.1);
        print_errors(&format!("simulated, {w} s"), simulated, |e| e.1);
        print_errors("  + the prior", simulated_prior, |e| e.1);
    }
    Ok(())
}

/// The rows of each epoch, in order.
fn split_epochs(rows: &[Row]) -> Vec<&[Row]> {
    let mut out = Vec::new();
    let mut start = 0;
    for i in 1..=rows.len() {
        if i == rows.len() || rows[i].tow_s != rows[start].tow_s {
            out.push(&rows[start..i]);
            start = i;
        }
    }
    out
}

fn antenna(city: &PlateauCity, row: &Row) -> Vec3 {
    city.frame
        .ecef_to_enu(Geodetic::from_degrees(row.lat_deg, row.lon_deg, row.height_m).to_ecef())
}

fn direction(row: &Row) -> Vec3 {
    let (az, el) = (row.az_deg.to_radians(), row.el_deg.to_radians());
    Vec3::new(az.sin() * el.cos(), az.cos() * el.cos(), el.sin())
}

/// The unit direction of travel around epoch `k`, if the car moved.
fn street_direction(positions: &[Vec3], k: usize) -> Option<(f64, f64)> {
    let (a, b) = (
        positions[k.saturating_sub(HEADING_SPAN / 2)],
        positions[(k + HEADING_SPAN / 2).min(positions.len() - 1)],
    );
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let n = dx.hypot(dy);
    (n >= MIN_DISPLACEMENT_M).then(|| (dx / n, dy / n))
}

fn print_errors<T>(label: &str, scored: &[T], pick: impl Fn(&T) -> (f64, f64)) {
    let quantile = |mut v: Vec<f64>, q: f64| {
        v.sort_by(f64::total_cmp);
        v.get(((v.len() as f64 - 1.0) * q).round() as usize)
            .copied()
            .unwrap_or(f64::NAN)
    };
    let along: Vec<f64> = scored.iter().map(|s| pick(s).0.abs()).collect();
    let across: Vec<f64> = scored.iter().map(|s| pick(s).1.abs()).collect();
    println!(
        "  {label:<22} {} epochs: across the street {:.1} / {:.1} / {:.1} m, along it {:.1} / \
         {:.1} / {:.1} m (median / 68 % / 95 %)",
        scored.len(),
        quantile(across.clone(), 0.5),
        quantile(across.clone(), 0.68),
        quantile(across, 0.95),
        quantile(along.clone(), 0.5),
        quantile(along.clone(), 0.68),
        quantile(along, 0.95),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A north-south street 20 m wide between 30 m walls at x = ±10.
    fn canyon(o: Vec3, d: Vec3) -> bool {
        let wall = if d.x > 1e-9 {
            10.0
        } else if d.x < -1e-9 {
            -10.0
        } else {
            return false;
        };
        let t = (wall - o.x) / d.x;
        o.x.abs() >= 10.0 || o.z + t * d.z < 30.0
    }

    fn sky() -> Vec<Vec3> {
        let mut out = Vec::new();
        for az in (0..360).step_by(30) {
            for el in [15.0_f64, 30.0, 50.0, 70.0] {
                let (az, el) = (f64::from(az).to_radians(), el.to_radians());
                out.push(Vec3::new(
                    az.sin() * el.cos(),
                    az.cos() * el.cos(),
                    el.sin(),
                ));
            }
        }
        out
    }

    #[test]
    fn the_prior_pulls_a_flat_posterior_toward_itself() {
        let scored = [(-5.0, 0.0, 0.0), (5.0, 0.0, 0.0)];
        let flat = posterior_mean(&scored, (4.0, 0.0), None).unwrap();
        assert!(flat.0.abs() < 1e-9);
        let held = posterior_mean(&scored, (4.0, 0.0), Some(3.0)).unwrap();
        assert!(held.0 > 4.0, "{held:?}");
    }

    #[test]
    fn agreeing_with_the_signals_scores_higher() {
        let strong = [true, false, true];
        assert!(
            log_likelihood(&[true, false, true], &strong)
                > log_likelihood(&[false, true, true], &strong)
        );
    }

    #[test]
    fn the_signals_place_the_antenna_across_the_street() {
        let directions = sky();
        let truth = Vec3::new(-6.0, 0.0, 2.0);
        let strong: Vec<bool> = directions.iter().map(|d| !canyon(truth, *d)).collect();
        let window = [Observation {
            shift: (0.0, 0.0),
            directions,
            strong,
        }];
        let scored = score_window((4.0, 3.0), &window, &|_, _| 2.0, &canyon);
        let m = posterior_mean(&scored, (4.0, 3.0), None).expect("open candidates");
        // Across the street (x) the sky pins it; along it (y) the canyon is
        // the same everywhere, so the posterior stays spread around the prior.
        assert!((m.0 - truth.x).abs() < 1.5, "across: {}", m.0);
        assert!((m.1 - 3.0).abs() < 1.0, "along: {}", m.1);
    }

    #[test]
    fn candidates_inside_the_walls_are_left_out() {
        let directions = sky();
        let strong = vec![false; directions.len()];
        // All signals lost: candidates behind the walls (blocked straight
        // up) would explain it best, but they are not candidates.
        let up_blocked = |o: Vec3, d: Vec3| o.x.abs() >= 10.0 || canyon(o, d);
        let window = [Observation {
            shift: (0.0, 0.0),
            directions,
            strong,
        }];
        let scored = score_window((0.0, 0.0), &window, &|_, _| 2.0, &up_blocked);
        assert!(scored.iter().all(|c| c.0.abs() < 10.0));
        let m = posterior_mean(&scored, (0.0, 0.0), None).expect("open candidates");
        assert!(m.0.abs() < 10.0);
    }
}
