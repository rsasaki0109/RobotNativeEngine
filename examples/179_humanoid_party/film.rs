//! Filming the games.

use crate::look::Scenery;
use crate::play::Match;
use g1_parkour::plant::CONTROL_HZ;
use g1_parkour::stage::{render_film, Recorder, FILM_HZ};
use g1_snowboard::film::{render, Cut};
use std::path::{Path, PathBuf};

fn encode(frames: &Path, gif: &Path) -> std::io::Result<()> {
    let script = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tools/encode_gif.py");
    let status = std::process::Command::new("python3")
        .arg(script)
        .args([frames, gif])
        .args(["--fps", "12", "--colors", "128"])
        .status()?;
    if status.success() {
        Ok(())
    } else {
        Err(std::io::Error::other("encode_gif.py failed"))
    }
}

/// Films a match as it is played.
#[derive(Debug)]
pub struct Camera {
    recorder: Recorder,
    ticks: u64,
    fixed: Option<Scenery>,
}

impl Camera {
    /// Films only if `wanted`.
    pub fn new(wanted: bool) -> Self {
        Self {
            recorder: Recorder::new(wanted),
            ticks: 0,
            fixed: None,
        }
    }

    /// Call after every control step.
    pub fn look(&mut self, game: &Match) {
        let every = (CONTROL_HZ / FILM_HZ) as u64;
        self.ticks += 1;
        let mut scenery = if (self.ticks - 1).is_multiple_of(every) {
            game.rules().scenery()
        } else {
            Scenery::default()
        };
        let plant = game.rules().plant();
        if self.fixed.is_none() {
            self.fixed = Some(Scenery {
                blocks: std::mem::take(&mut scenery.blocks),
                still: std::mem::take(&mut scenery.still),
                slope: scenery.slope.take(),
                ..Scenery::default()
            });
        }
        self.recorder
            .record(plant, scenery.follow, scenery.shot, || scenery.moving);
    }

    /// Draws what was filmed as PNG files, and with a path a GIF.
    ///
    /// # Errors
    ///
    /// When there is no renderer or a file cannot be written.
    pub fn develop(
        &self,
        frames: &Path,
        gif: Option<PathBuf>,
        still: Option<usize>,
    ) -> std::io::Result<()> {
        let Some(fixed) = &self.fixed else {
            return Ok(());
        };
        let moments = &self.recorder.moments;
        let Some(course) = &fixed.slope else {
            return render_film(&fixed.blocks, moments, frames, gif, still);
        };
        let cut = Cut {
            small: gif.is_some(),
            from_s: 0.0,
            to_s: f64::INFINITY,
            still,
        };
        render(course, &fixed.still, moments, frames, &cut)?;
        if let (Some(gif), None) = (gif, still) {
            encode(frames, &gif)?;
        }
        Ok(())
    }
}
