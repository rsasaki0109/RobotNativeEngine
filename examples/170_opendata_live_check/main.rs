//! Example 170: check that fresh open data still parses.
//!
//! The importers read formats that agencies publish and may change: IGS
//! RINEX 3 broadcast files, GSI elevation tiles and JMA AMeDAS JSON. This
//! checker walks a directory filled by `scripts/fetch_open_geodata.py`
//! (default `target/opendata`) and runs every file through its parser with
//! plausibility checks; it exits non-zero on any failure, so the weekly
//! `opendata-live` workflow catches a change at the source. Without a
//! directory argument and with nothing fetched, it checks the bundled
//! excerpts in `assets/`.
//!
//! Run: `cargo run -p opendata_live_check --example 170_opendata_live_check [-- DIR]`

use rne_gnss::{
    parse_ionex, parse_rinex3_navigation, parse_rinex3_observation, parse_sp3, GnssSystem,
};
use rne_opendata::{decode_gsi_png, parse_amedas_point_json, parse_gsi_txt, TileId};
use std::path::{Path, PathBuf};

/// Outcome of checking one file.
#[derive(Debug)]
struct Check {
    path: PathBuf,
    result: Result<String, String>,
}

fn files(dir: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let Ok(entries) = std::fs::read_dir(dir) else {
        return out;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            out.extend(files(&path));
        } else {
            out.push(path);
        }
    }
    out.sort();
    out
}

/// Tile address from a `.../<z>/<x>/<y>.<ext>` path.
fn tile_id(path: &Path) -> Option<TileId> {
    let y = path.file_stem()?.to_str()?.parse().ok()?;
    let x_dir = path.parent()?;
    let x = x_dir.file_name()?.to_str()?.parse().ok()?;
    let z = x_dir.parent()?.file_name()?.to_str()?.parse().ok()?;
    Some(TileId { z, x, y })
}

fn check_rinex(text: &str) -> Result<String, String> {
    let nav = parse_rinex3_navigation(text).map_err(|e| e.to_string())?;
    let first = nav.ephemerides.first().ok_or("no Keplerian records")?;
    if nav.gps_klobuchar.is_none() {
        return Err("no GPSA/GPSB ionosphere coefficients".into());
    }
    // The sky at the first record's reference time must be a real one.
    let sky = nav.constellation_at(first.toe, &[GnssSystem::Gps, GnssSystem::Galileo]);
    if sky.len() < 20 {
        return Err(format!("only {} GPS+Galileo satellites", sky.len()));
    }
    // Every orbit must have a GNSS radius at its reference time.
    for record in &nav.ephemerides {
        let r = record.position_ecef(record.toe).length();
        // MEO 26-30 Mm; QZSS and BeiDou IGSO apogees reach 45.4 Mm.
        if !(2.0e7..4.6e7).contains(&r) {
            return Err(format!("{} at radius {r:.0} m", record.id));
        }
    }
    Ok(format!(
        "{} records, {} satellites, {} GPS+Galileo in the sky",
        nav.ephemerides.len(),
        nav.satellites().len(),
        sky.len()
    ))
}

fn check_observations(text: &str) -> Result<String, String> {
    let obs = parse_rinex3_observation(text).map_err(|e| e.to_string())?;
    if obs.epochs.is_empty() {
        return Err("no epochs".into());
    }
    let mut ranges = 0;
    for epoch in &obs.epochs {
        for s in &epoch.satellites {
            if let Some(range) = obs.value(s, "C1C") {
                // GNSS pseudoranges from the ground: 19,000-48,000 km.
                if !(1.9e7..4.8e7).contains(&range) {
                    return Err(format!("{} C1C {range:.0} m out of range", s.id));
                }
                ranges += 1;
            }
        }
    }
    if ranges == 0 {
        return Err("no C1C pseudoranges".into());
    }
    Ok(format!(
        "{} at {} epochs, {ranges} C1C pseudoranges",
        obs.marker,
        obs.epochs.len()
    ))
}

fn check_ionex(text: &str) -> Result<String, String> {
    let maps = parse_ionex(text).map_err(|e| e.to_string())?;
    let values: Vec<f64> = maps
        .vtec_tecu
        .iter()
        .flatten()
        .copied()
        .filter(|v| v.is_finite())
        .collect();
    let max = values.iter().copied().fold(0.0, f64::max);
    if values.is_empty() || !(1.0..400.0).contains(&max) {
        return Err(format!("implausible VTEC maximum {max} TECU"));
    }
    Ok(format!(
        "{} maps, VTEC up to {max:.0} TECU",
        maps.epochs.len()
    ))
}

fn check_sp3(text: &str) -> Result<String, String> {
    let orbits = parse_sp3(text).map_err(|e| e.to_string())?;
    let mut samples = 0;
    for (id, list) in &orbits.satellites {
        for s in list.iter().flatten() {
            let r = s.position_ecef_m.length();
            if !(2.0e7..4.6e7).contains(&r) {
                return Err(format!("{id} at radius {r:.0} m"));
            }
            samples += 1;
        }
    }
    if samples == 0 {
        return Err("no positions".into());
    }
    Ok(format!(
        "{} epochs, {} satellites, {samples} positions",
        orbits.epochs.len(),
        orbits.satellites.len()
    ))
}

fn check_tile(path: &Path, bytes: &[u8]) -> Result<String, String> {
    let id = tile_id(path).ok_or("path is not <z>/<x>/<y>")?;
    let tile = if path.extension().is_some_and(|e| e == "png") {
        decode_gsi_png(id, bytes)
    } else {
        parse_gsi_txt(id, &String::from_utf8_lossy(bytes))
    }
    .map_err(|e| e.to_string())?;
    let valid = tile.valid_count();
    let (lo, hi) = tile
        .heights_m
        .iter()
        .filter(|h| h.is_finite())
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(a, b), &h| {
            (a.min(h), b.max(h))
        });
    // Japan's land lies between about -10 m and 3,776 m.
    if valid > 0 && (lo < -50.0 || hi > 3_800.0) {
        return Err(format!("heights {lo}..{hi} m out of range"));
    }
    Ok(format!("{valid} valid pixels, {lo:.1}..{hi:.1} m"))
}

fn check_amedas(text: &str) -> Result<String, String> {
    let observations = parse_amedas_point_json(text).map_err(|e| e.to_string())?;
    if observations.is_empty() {
        return Err("no observations".into());
    }
    let with_temperature = observations
        .iter()
        .filter(|o| o.temperature_c.is_some())
        .count();
    if with_temperature == 0 {
        return Err("no temperature in any observation".into());
    }
    if let Some(bad) = observations.iter().find(|o| {
        o.temperature_c
            .is_some_and(|t| !(-50.0..=50.0).contains(&t))
    }) {
        return Err(format!("temperature {:?} out of range", bad.temperature_c));
    }
    Ok(format!("{} observations", observations.len()))
}

fn check_file(path: &Path) -> Option<Check> {
    let name = path.to_string_lossy();
    let bytes = std::fs::read(path).ok()?;
    let result = if name.ends_with(".rnx") {
        let text = String::from_utf8_lossy(&bytes);
        if text
            .lines()
            .next()
            .is_some_and(|l| l.get(20..21) == Some("O"))
        {
            check_observations(&text)
        } else {
            check_rinex(&text)
        }
    } else if (name.contains("dem") || name.contains("gsi"))
        && (name.ends_with(".png") || name.ends_with(".txt"))
    {
        check_tile(path, &bytes)
    } else if name.to_lowercase().ends_with(".sp3") {
        check_sp3(&String::from_utf8_lossy(&bytes))
    } else if name.to_lowercase().ends_with(".inx") {
        check_ionex(&String::from_utf8_lossy(&bytes))
    } else if name.contains("amedas") && name.ends_with(".json") {
        check_amedas(&String::from_utf8_lossy(&bytes))
    } else {
        return None;
    };
    Some(Check {
        path: path.to_path_buf(),
        result,
    })
}

fn run(dirs: &[PathBuf]) -> Vec<Check> {
    dirs.iter()
        .flat_map(|d| files(d))
        .filter_map(|p| check_file(&p))
        .collect()
}

fn main() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let explicit: Vec<PathBuf> = std::env::args().skip(1).map(PathBuf::from).collect();
    let mut checks = if explicit.is_empty() {
        run(&[root.join("target/opendata")])
    } else {
        run(&explicit)
    };
    if checks.is_empty() && explicit.is_empty() {
        println!("nothing fetched in target/opendata; checking the bundled excerpts");
        checks = run(&[
            root.join("assets/gnss"),
            root.join("assets/terrain"),
            root.join("assets/weather"),
        ]);
    }
    let failures = checks.iter().filter(|c| c.result.is_err()).count();
    for check in &checks {
        match &check.result {
            Ok(summary) => println!("ok    {}: {summary}", check.path.display()),
            Err(error) => println!("FAIL  {}: {error}", check.path.display()),
        }
    }
    println!("{} file(s) checked, {failures} failure(s)", checks.len());
    if checks.is_empty() || failures > 0 {
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bundled_excerpts_pass_and_broken_files_fail() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let checks = run(&[
            root.join("assets/gnss"),
            root.join("assets/terrain"),
            root.join("assets/weather"),
        ]);
        assert!(checks.len() >= 15, "{}", checks.len());
        assert!(checks.iter().all(|c| c.result.is_ok()), "{checks:?}");
        assert!(check_rinex("     3.04           N: GNSS NAV DATA    M: MIXED            RINEX VERSION / TYPE\n                                                            END OF HEADER\n").is_err());
        assert!(check_amedas("{}").is_err());
        assert!(check_tile(Path::new("dem_png/14/1/2.png"), b"not a png").is_err());
    }
}
