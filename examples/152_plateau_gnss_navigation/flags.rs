//! The command line, and `--realistic`: the settings real data gave, in one.

use std::sync::OnceLock;

/// What `--realistic` stands for: a flag, and its value if it takes one.
///
/// The offsets are UrbanNav's, from its real scans: walls 0.42 m off the
/// map's, the map as a whole 0.27 m, each run's matches another 0.18 m of
/// their own, and the localizer told of the first two; and what of the street
/// is no longer, or never was, where the map has it. The gyro's and wheels'
/// errors are its car's; `--ideal-sensors` leaves them out. `--avoid` is no measurement:
/// a robot that is decimetres off its line meets what the line passes, and without
/// it stands there. `--no-avoid` leaves it out.
const REALISTIC: [(&str, Option<&str>); 18] = [
    ("--lidar3d", None),
    ("--beidou", None),
    ("--pointcloud-map", None),
    ("--leafless-map", None),
    ("--trunks", None),
    ("--standing-only", None),
    ("--street-changes", Some("0.65,0.85,0.7,0.8")),
    ("--tree-spacing", Some("8")),
    ("--map-trunks", Some("none")),
    ("--weather", Some("crowd")),
    ("--wall-offsets", Some("0.42")),
    ("--map-warp", Some("0.27")),
    ("--pass-error", Some("0.18")),
    ("--wall-error", Some("0.42,0.3")),
    ("--gnss-error", Some("0.2,0")),
    ("--lasting-errors", None),
    ("--realistic-sensors", None),
    ("--avoid", None),
];

/// The arguments of the command line, `--realistic` spelt out.
pub(crate) fn args() -> impl Iterator<Item = String> {
    static ARGS: OnceLock<Vec<String>> = OnceLock::new();
    ARGS.get_or_init(|| spelt_out(std::env::args().collect()))
        .iter()
        .cloned()
}

/// `given` with what `--realistic` stands for added, but for the flags given
/// themselves, and with `--draw K` as the seed of the walls, the map and the
/// street's changes.
fn spelt_out(mut given: Vec<String>) -> Vec<String> {
    if !given.iter().any(|a| a == "--realistic") {
        return given;
    }
    assert!(
        !given
            .iter()
            .any(|a| a.starts_with("--urbannav") || a == "--shadow-matching"),
        "--realistic is for the robot's runs: the checks against the drive have the real errors"
    );
    let draw = given.iter().skip_while(|a| *a != "--draw").nth(1).cloned();
    let seeds =
        ["--wall-seed", "--warp-seed", "--changes-seed"].map(|flag| (flag, draw.as_deref()));
    let seeds = seeds.into_iter().filter(|(_, draw)| draw.is_some());
    for (flag, value) in REALISTIC.into_iter().chain(seeds.collect::<Vec<_>>()) {
        let left_out = [
            ("--avoid", "--no-avoid"),
            ("--realistic-sensors", "--ideal-sensors"),
        ]
        .iter()
        .any(|(of, without)| flag == *of && given.iter().any(|a| a == without));
        if !left_out && !given.iter().any(|a| a == flag) {
            given.push(flag.to_string());
            given.extend(value.map(str::to_string));
        }
    }
    given
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spelt(line: &str) -> String {
        spelt_out(line.split(' ').map(str::to_string).collect()).join(" ")
    }

    #[test]
    fn a_line_without_realistic_stays_as_it_is() {
        assert_eq!(spelt("152 --quick --draw 2"), "152 --quick --draw 2");
    }

    #[test]
    fn realistic_adds_its_settings_and_the_draw_but_keeps_those_given() {
        let line = spelt("152 --realistic --draw 2 --weather street --wall-seed 7");
        assert!(line.contains("--lidar3d") && line.contains("--map-warp 0.27"));
        assert!(line.contains("--warp-seed 2") && line.contains("--wall-seed 7"));
        assert_eq!(line.matches("--weather").count(), 1);
        assert_eq!(line.matches("--wall-seed").count(), 1);
        assert!(!spelt("152 --realistic").contains("-seed"));
        assert!(line.contains(" --avoid"));
        assert!(!spelt("152 --realistic --no-avoid").contains(" --avoid"));
        assert!(line.contains(" --realistic-sensors"));
        assert!(!spelt("152 --realistic --ideal-sensors").contains("--realistic-sensors"));
    }

    #[test]
    #[should_panic(expected = "robot's runs")]
    fn realistic_is_not_for_the_real_drive() {
        spelt("152 --urbannav-lidar scans.bin --realistic");
    }
}
