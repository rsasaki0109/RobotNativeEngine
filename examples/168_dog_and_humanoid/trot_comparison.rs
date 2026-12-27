//! The Go2 trotting under whole-body control beside the earlier trot with
//! virtual springs, on flat ground over the same commands: what an eye for
//! gaits looks for, in numbers.
//!
//! ```text
//! cargo run --release -p dog_and_humanoid --example 168_go2_trot_comparison
//! ```

use g1_parkour::plant::{Plant, CONTROL_HZ};
use g1_parkour::trot::{TrotCommand, Trotter, FOOT, FOOT_RADIUS_M, LEGS};
use rne_ai::{UnitreeGo2ModelTrot, UnitreeGo2TrotCommand, UrdfSceneSim};
use rne_math::Vec3;
use rne_world::Transform3;
use std::path::PathBuf;

/// Commands over time: start, forward speed, turning rate.
type Schedule = &'static [(f64, f64, f64)];
/// What the spring trot is used for (example 126), after ten seconds for its
/// trunk to level.
const GENTLE: Schedule = &[(0.0, 0.25, 0.0), (14.0, 0.25, 0.4), (18.0, 0.25, -0.4)];
/// Faster than it can go.
const BRISK: Schedule = &[
    (0.0, 0.5, 0.0),
    (4.0, 1.0, 0.0),
    (8.0, 0.7, 0.8),
    (12.0, 0.7, -0.8),
];

fn scene() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/scenes/unitree_go2_jump.rne.scene.toml")
}

fn command_at(schedule: Schedule, t: f64) -> (f64, f64) {
    schedule
        .iter()
        .rev()
        .find(|(start, _, _)| t >= *start)
        .map_or((0.0, 0.0), |(_, forward, turn)| (*forward, *turn))
}

fn rms(values: &[f64]) -> f64 {
    (values.iter().map(|v| v * v).sum::<f64>() / values.len().max(1) as f64).sqrt()
}

/// The spread of the values about their mean.
fn ripple(values: &[f64]) -> f64 {
    let mean = values.iter().sum::<f64>() / values.len().max(1) as f64;
    rms(&values.iter().map(|v| v - mean).collect::<Vec<_>>())
}

/// Samples of a gait, taken once a command has been followed for a while.
#[derive(Default)]
struct Quality {
    schedule: Schedule,
    settling_s: f64,
    tilt_deg: Vec<f64>,
    height_mm: Vec<f64>,
    speed_error_m_s: Vec<f64>,
    slip_m_s: Vec<f64>,
    before: Option<(Vec3, [Transform3; 4])>,
}

impl Quality {
    fn sample(&mut self, sim: &UrdfSceneSim, t: f64) {
        let base = sim.named_transform("base").expect("base");
        let calves = LEGS.map(|leg| sim.named_transform(&format!("{leg}_calf")).expect("calf"));
        let before = self.before.replace((base.translation, calves));
        let steady = self
            .schedule
            .iter()
            .rev()
            .find(|(start, _, _)| t >= *start)
            .is_some_and(|(start, _, _)| {
                t - start > if *start > 0.0 { 1.5 } else { self.settling_s }
            });
        let Some((place, stood)) = before.filter(|_| steady) else {
            return;
        };
        let up = base.rotation * Vec3::Z;
        self.tilt_deg.push(up.angle_between(Vec3::Y).to_degrees());
        self.height_mm.push(1000.0 * base.translation.y);
        let ahead = base.rotation * Vec3::X;
        let speed = (base.translation - place).dot(ahead) * CONTROL_HZ;
        self.speed_error_m_s
            .push(speed - command_at(self.schedule, t).0);
        for (leg, name) in LEGS.into_iter().enumerate() {
            if sim.link_contact_impulse_ns(&format!("{name}_calf")) > 0.0 {
                // Of the point at the bottom of the ball, which rolls.
                let bottom = FOOT + stood[leg].rotation.inverse() * Vec3::Y * -FOOT_RADIUS_M;
                let at = |calf: &Transform3| calf.translation + calf.rotation * bottom;
                let mut slid = (at(&calves[leg]) - at(&stood[leg])) * CONTROL_HZ;
                slid.y = 0.0;
                self.slip_m_s.push(slid.length());
            }
        }
    }

    /// Tilt, height ripple, speed error and foot slip.
    fn summary(&self) -> [f64; 4] {
        [
            rms(&self.tilt_deg),
            ripple(&self.height_mm),
            rms(&self.speed_error_m_s),
            rms(&self.slip_m_s),
        ]
    }
}

fn whole_body(schedule: Schedule, settling_s: f64, duration_s: f64) -> [f64; 4] {
    let mut plant = Plant::load(&scene());
    let mut trotter = Trotter::set_down(&mut plant, 0, Vec3::ZERO);
    let mut quality = Quality {
        schedule,
        settling_s,
        ..Quality::default()
    };
    for k in 0..(duration_s * CONTROL_HZ) as u64 {
        let t = k as f64 / CONTROL_HZ;
        let (forward_m_s, turn_rad_s) = command_at(schedule, t);
        let command = TrotCommand {
            forward_m_s,
            left_m_s: 0.0,
            turn_rad_s,
        };
        let state = plant.state(0);
        let (torque, _) = trotter.control(
            &plant.bodies[0],
            &state,
            Trotter::touching(&plant),
            command,
            &|_, _| 0.0,
            &[],
        );
        plant.step(&[torque]);
        quality.sample(&plant.sim, t);
    }
    quality.summary()
}

fn springs(schedule: Schedule, settling_s: f64, duration_s: f64) -> [f64; 4] {
    let mut sim = UrdfSceneSim::from_scene_path(&scene()).expect("load the Go2");
    let mut trot = UnitreeGo2ModelTrot::stand_up(&mut sim)
        .with_level_trunk()
        .with_command_ease_in_s(1.0);
    let mut quality = Quality {
        schedule,
        settling_s,
        ..Quality::default()
    };
    for k in 0..(duration_s * CONTROL_HZ) as u64 {
        let t = k as f64 / CONTROL_HZ;
        let (forward_speed_m_s, yaw_rate_rad_s) = command_at(schedule, t);
        trot.step(
            &mut sim,
            UnitreeGo2TrotCommand {
                forward_speed_m_s,
                yaw_rate_rad_s,
            },
        );
        quality.sample(&sim, t);
    }
    quality.summary()
}

fn main() {
    let (old, new, brisk) = std::thread::scope(|scope| {
        let old = scope.spawn(|| springs(GENTLE, 10.0, 22.0));
        let new = scope.spawn(|| whole_body(GENTLE, 10.0, 22.0));
        let brisk = whole_body(BRISK, 1.5, 16.0);
        (
            old.join().expect("the spring trot"),
            new.join().expect("the whole-body trot"),
            brisk,
        )
    });
    println!(
        "{:<26}{:>16}{:>16}{:>16}",
        "", "springs 0.25", "whole body 0.25", "0.5 to 1.0 m/s"
    );
    for (k, name) in [
        "trunk tilt, deg",
        "height ripple, mm",
        "speed error, m/s",
        "standing foot slip, m/s",
    ]
    .into_iter()
    .enumerate()
    {
        println!(
            "{name:<26}{:>16.3}{:>16.3}{:>16.3}",
            old[k], new[k], brisk[k]
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whole_body_control_trots_level_on_speed_and_without_slipping() {
        let [tilt, ripple, speed, slip] = whole_body(BRISK, 1.5, 16.0);
        assert!(tilt < 1.0, "{tilt} deg");
        assert!(ripple < 6.0, "{ripple} mm");
        assert!(speed < 0.1, "{speed} m/s");
        assert!(slip < 0.02, "{slip} m/s");
    }
}
