//! `--learn-map FILE` writes what a run saw of the map's offsets (its
//! matches, RTK fixes and wheels, no true poses); `--learnt-map
//! FILE[,FILE...]` corrects the matches of a later run by what those passes
//! show ([`rne_slam::MapOffsets`]).

use rne_nav::Pose2d;
use rne_slam::{
    AbsolutePositionFix, FixKind, MapOffsets, MapOffsetsConfig, PassMeasurement, PassSample,
    PointCloudMatch,
};

/// A match and a fix are kept every so often along the way.
const EVERY_M: f64 = 2.0;

/// Keeps the samples of a pass as the run goes.
pub(crate) struct PassRecorder {
    path: String,
    samples: Vec<PassSample>,
    travelled_m: f64,
    reckoned_m: [f64; 2],
    last_match_m: f64,
    last_fix_m: f64,
}

impl PassRecorder {
    /// The recorder of `--learn-map FILE`.
    pub(crate) fn from_flag() -> Option<Self> {
        let path = crate::flags::args()
            .skip_while(|a| a != "--learn-map")
            .nth(1)?;
        Some(Self::new(path))
    }

    fn new(path: String) -> Self {
        Self {
            path,
            samples: Vec::new(),
            travelled_m: 0.0,
            reckoned_m: [0.0; 2],
            last_match_m: f64::NEG_INFINITY,
            last_fix_m: f64::NEG_INFINITY,
        }
    }

    /// The wheels moved the robot by `step_m`, headed (as it believes)
    /// `yaw_rad`.
    pub(crate) fn step(&mut self, step_m: f64, yaw_rad: f64) {
        self.travelled_m += step_m.abs();
        self.reckoned_m[0] += step_m * yaw_rad.cos();
        self.reckoned_m[1] += step_m * yaw_rad.sin();
    }

    /// A match as the map gave it, its walls' part of the error worked out.
    pub(crate) fn matched(&mut self, m: &PointCloudMatch) {
        if self.travelled_m - self.last_match_m < EVERY_M {
            return;
        }
        self.last_match_m = self.travelled_m;
        let walls = m
            .map_error
            .map_or([[0.0; 2]; 2], |e| e.position_covariance_m2);
        self.push(
            m.pose,
            PassMeasurement::Match {
                wall_variance_m2: [walls[0][0], walls[1][1]],
            },
        );
    }

    /// A GNSS solution, kept if it is RTK fixed.
    pub(crate) fn fixed(&mut self, fix: Option<&AbsolutePositionFix>) {
        let Some(fix) = fix.filter(|f| f.kind == FixKind::Fixed) else {
            return;
        };
        if self.travelled_m - self.last_fix_m < EVERY_M {
            return;
        }
        self.last_fix_m = self.travelled_m;
        self.push(Pose2d::new(fix.x_m, fix.y_m, 0.0), PassMeasurement::Fix);
    }

    fn push(&mut self, at: Pose2d, by: PassMeasurement) {
        self.samples.push(PassSample {
            travelled_m: self.travelled_m,
            odometry_m: self.reckoned_m,
            measured_m: [at.x_m, at.y_m],
            by,
        });
    }

    /// Writes the pass, its distances scaled by what the run found the
    /// wheels' scale to be.
    pub(crate) fn finish(self, wheel_scale: f64) {
        let text = to_text(&self.samples, wheel_scale);
        std::fs::write(&self.path, text).unwrap_or_else(|e| panic!("{}: {e}", self.path));
        println!("  wrote {} ({} samples)", self.path, self.samples.len());
    }
}

fn to_text(samples: &[PassSample], wheel_scale: f64) -> String {
    let mut text = String::from("travelled_m,odom_x,odom_y,x,y,wall_var_x,wall_var_y\n");
    for s in samples {
        let ([ox, oy], [x, y]) = (s.odometry_m.map(|v| v * wheel_scale), s.measured_m);
        // A fix has no walls.
        let walls = match s.by {
            PassMeasurement::Match {
                wall_variance_m2: [a, b],
            } => format!("{a:.6},{b:.6}"),
            PassMeasurement::Fix => ",".to_string(),
        };
        let travelled = s.travelled_m * wheel_scale;
        text += &format!("{travelled:.4},{ox:.4},{oy:.4},{x:.4},{y:.4},{walls}\n");
    }
    text
}

fn from_text(text: &str) -> Option<Vec<PassSample>> {
    text.lines()
        .skip(1)
        .map(|line| {
            let cells: Vec<&str> = line.split(',').collect();
            let number = |k: usize| cells.get(k)?.parse::<f64>().ok();
            let by = if cells.get(5)?.is_empty() {
                PassMeasurement::Fix
            } else {
                PassMeasurement::Match {
                    wall_variance_m2: [number(5)?, number(6)?],
                }
            };
            Some(PassSample {
                travelled_m: number(0)?,
                odometry_m: [number(1)?, number(2)?],
                measured_m: [number(3)?, number(4)?],
                by,
            })
        })
        .collect()
}

/// What `--learnt-map` learnt, once per process.
fn learnt() -> Option<&'static MapOffsets> {
    static LEARNT: std::sync::OnceLock<Option<MapOffsets>> = std::sync::OnceLock::new();
    LEARNT
        .get_or_init(|| {
            let files = crate::flags::args()
                .skip_while(|a| a != "--learnt-map")
                .nth(1)?;
            let (_, rest_m) = crate::lidar3d::wall_error()
                .expect("--learnt-map needs --wall-error WALLS,REST: how far off the map is");
            let passes: Vec<_> = files
                .split(',')
                .map(|f| {
                    let text = std::fs::read_to_string(f).unwrap_or_else(|e| panic!("{f}: {e}"));
                    from_text(&text).unwrap_or_else(|| panic!("{f}: not from --learn-map"))
                })
                .collect();
            let config = MapOffsetsConfig {
                shift_sigma_m: rest_m,
                ..MapOffsetsConfig::default()
            };
            let learnt = MapOffsets::learn(&passes, config);
            Some(learnt.unwrap_or_else(|e| panic!("--learnt-map {files}: {e}")))
        })
        .as_ref()
}

/// Whether the run corrects its matches by earlier passes.
pub(crate) fn corrects() -> bool {
    crate::flags::args().any(|a| a == "--learnt-map")
}

/// `pose` where the map, off by `offset_m`, would have it: where to begin a
/// match. Where the map holds a match loosely, it stays near its beginning. Begun
/// at the corrected estimate, it would have the offset taken off again with every
/// scan, and the estimate would leave the way by several times the offset.
pub(crate) fn on_the_map(pose: Pose2d, offset_m: [f64; 2]) -> Pose2d {
    Pose2d::new(pose.x_m + offset_m[0], pose.y_m + offset_m[1], pose.yaw_rad)
}

/// `m` less the map's learnt offset, with what is left of it as its map error.
/// `offset_m` becomes that offset, for [`on_the_map`] at the next scan.
pub(crate) fn corrected(mut m: PointCloudMatch, offset_m: &mut [f64; 2]) -> PointCloudMatch {
    if let (Some(learnt), Some(error)) = (learnt(), m.map_error.as_mut()) {
        let walls = error.position_covariance_m2;
        let there = learnt.at([m.pose.x_m, m.pose.y_m], [walls[0][0], walls[1][1]]);
        *offset_m = there.offset_m;
        m.pose.x_m -= there.offset_m[0];
        m.pose.y_m -= there.offset_m[1];
        let [a, b] = there.variance_m2;
        error.position_covariance_m2 = [[a, 0.0], [0.0, b]];
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Where the estimate settles, off by x, when a match keeps to where it
    /// began by `held` (0: pinned by the map) and the map is off by `offset_m`.
    fn settles(offset_m: f64, held: f64, begin: impl Fn(Pose2d) -> Pose2d) -> f64 {
        let mut estimate = Pose2d::IDENTITY;
        for _ in 0..100 {
            let matched = held * begin(estimate).x_m + (1.0 - held) * offset_m;
            estimate.x_m = matched - offset_m;
        }
        estimate.x_m
    }

    #[test]
    fn an_offset_is_not_taken_off_again_with_every_scan() {
        // As in Shibuya: 0.55 m off, matches that go 0.4 of the way.
        let at_the_estimate = settles(-0.55, 0.6, |estimate| estimate);
        let on_the_map = settles(-0.55, 0.6, |estimate| on_the_map(estimate, [-0.55, 0.0]));
        assert!(at_the_estimate > 0.8, "{at_the_estimate}");
        assert!(on_the_map.abs() < 1.0e-9, "{on_the_map}");
    }

    #[test]
    fn a_pass_survives_its_file() {
        let mut pass = PassRecorder::new(String::new());
        for _ in 0..3 {
            pass.step(2.5, 0.0);
            pass.push(
                Pose2d::new(1.0, 2.0, 0.0),
                PassMeasurement::Match {
                    wall_variance_m2: [0.25, 0.5],
                },
            );
            pass.push(Pose2d::new(3.0, 4.0, 0.0), PassMeasurement::Fix);
        }
        let read = from_text(&to_text(&pass.samples, 0.5)).expect("read");
        assert_eq!(read.len(), 6);
        assert_eq!(read[5].by, PassMeasurement::Fix);
        assert_eq!(read[4].by, pass.samples[4].by);
        assert_eq!((read[5].travelled_m, read[5].odometry_m[0]), (3.75, 3.75));
        assert_eq!(read[5].measured_m, [3.0, 4.0]);
        assert!(from_text("header\n1,2,3\n").is_none());
    }
}
