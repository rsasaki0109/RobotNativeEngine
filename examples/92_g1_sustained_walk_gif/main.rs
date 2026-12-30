//! The Unitree G1 walks a figure of eight, forward all the way, and stops
//! where it began.
//!
//! ```text
//! cargo run --release -p g1_sustained_walk_gif --example 92_g1_sustained_walk_gif -- --smoke
//! cargo run --release -p g1_sustained_walk_gif --example 92_g1_sustained_walk_gif -- --gif
//! ```
//!
//! The robot has the masses and motor limits of its URDF. Its footsteps are
//! laid along the line beforehand; the walk itself is whole-body torque
//! control, as in example 167, which keeps it from tipping. It knows its own
//! state from the simulator.
//!
//! `--smoke` walks two rounds and checks them, `--film` writes frames to
//! `target/g1-figure-of-eight` and `--gif` the demo GIF, both of one round.

use g1_parkour::plant::{upright, Plant, State, CONTROL_HZ};
use g1_parkour::stage::{objects_toml, render_film, tiles, Block, Look, Moment, Recorder};
use g1_parkour::walk::{self, soles, Foothold, Step, WalkPlan, Walker, FEET};
use rne_math::{Quat, Vec3};
use std::f64::consts::TAU;
use std::path::{Path, PathBuf};

const RADIUS_M: f64 = 1.1;
/// Height of the floor over the ground of the hall.
const DECK_M: f64 = 0.8;
const HALF_STANCE_M: f64 = 0.1185;
/// From one footstep to the next of the other foot.
const STRIDE_M: f64 = 0.30;
const DOUBLE_S: f64 = 0.14;
const SWING_S: f64 = 0.46;
const LIFT_M: f64 = 0.05;
const SETTLE_S: f64 = 0.6;
/// Eye and focus from the robot.
const SHOT: (Vec3, Vec3) = (Vec3::new(0.4, 1.0, 2.9), Vec3::new(0.0, -0.15, 0.0));

/// A place on the line after `s_m`, and the heading there: once round to the
/// left, once round to the right, over and over.
fn line(s_m: f64) -> (Vec3, f64) {
    let turned = s_m / RADIUS_M;
    let (round, angle) = ((turned / TAU).floor(), turned.rem_euclid(TAU));
    let left = round.rem_euclid(2.0) < 0.5;
    let aside = RADIUS_M * (1.0 - angle.cos());
    let at = Vec3::new(
        RADIUS_M * angle.sin(),
        DECK_M,
        if left { -aside } else { aside },
    );
    (at, if left { angle } else { TAU - angle })
}

fn foothold(foot: usize, s_m: f64) -> Foothold {
    let (at, yaw) = line(s_m);
    let side = if foot == 0 {
        -HALF_STANCE_M
    } else {
        HALF_STANCE_M
    };
    Foothold {
        sole: at + Quat::from_rotation_y(yaw) * Vec3::Z * side,
        yaw,
    }
}

/// Steps along the line for so many figures of eight, the last beside the
/// one before.
fn steps(rounds: u32) -> Vec<Step> {
    let length_m = f64::from(rounds) * 2.0 * TAU * RADIUS_M;
    let count = (length_m / STRIDE_M).ceil() as usize;
    // Just short of the end, where the next round would begin.
    let stride_m = (length_m - 1.0e-6) / count as f64;
    (1..=count + 1)
        .map(|k| Step {
            foot: k % 2,
            to: foothold(k % 2, stride_m * k.min(count) as f64),
            double_s: DOUBLE_S,
            swing_s: SWING_S,
            lift_m: LIFT_M,
            wait: 0.0,
        })
        .collect()
}

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn floor() -> Block {
    let half = [RADIUS_M + 0.7, 2.0 * RADIUS_M + 0.7];
    Block::new(
        "floor",
        Look::Deck,
        [-half[0], half[0]],
        0.0,
        DECK_M,
        [0.16, 2.0 * half[1]],
    )
}

fn load() -> Plant {
    static SCENES: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    let number = SCENES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let folder = root().join("target/g1-figure-of-eight-scenes");
    std::fs::create_dir_all(&folder).expect("scene directory");
    let scene = folder.join(format!("{}-{number}.rne.scene.toml", std::process::id()));
    let robot = root().join("assets/robots/unitree_g1_fused.rne.robot.toml");
    let text = format!(
        "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 92\n\n[ground]\nenabled = true\n\n[[robots]]\npath = \"{}\"\n{}",
        robot.display(),
        objects_toml(&[floor()])
    );
    std::fs::write(&scene, text).expect("write the scene");
    let mut plant = Plant::load(&scene);
    std::fs::remove_file(&scene).expect("remove the scene");
    for name in FEET {
        assert!(plant.sim.set_named_collider_friction(name, 1.0));
    }
    plant
}

/// How a walk went.
#[derive(Clone, Debug, PartialEq)]
struct Report {
    fell: bool,
    seconds: f64,
    steps: usize,
    mass_kg: f64,
    /// Way of the pelvis along where it faces.
    ahead_m: f64,
    /// Slowest it went ahead over any two steps but the first and last ones,
    /// and the most that its way over them was off where it faced.
    slowest_m_s: f64,
    crabwise_deg: f64,
    /// Furthest a foot came down from its place.
    landing_error_m: f64,
    trunk_tilt_deg: f64,
    /// Worst share of a motor's torque limit in use.
    torque_share: f64,
    /// From where it began to where it stands in the end.
    off_start_m: f64,
}

/// Which way the pelvis faces over the ground.
fn facing(state: &State) -> Vec3 {
    let ahead = state.motions[0].world_transform.rotation * Vec3::X;
    Vec3::new(ahead.x, 0.0, ahead.z).normalize()
}

fn run(rounds: u32, film: bool) -> (Report, Vec<Moment>) {
    let mut plant = load();
    let start = [0, 1].map(|foot| foothold(foot, 0.0));
    walk::set_down(&mut plant, 0, start);
    let steps = steps(rounds);
    let plan = WalkPlan::new(start, walk::HEIGHT_M, steps.clone(), SETTLE_S);
    let mut walker = Walker::new(&plant.bodies[0]);
    let mut recorder = Recorder::new(film);
    let begun = plant.state(0).com;
    let step_s = DOUBLE_S + SWING_S;
    let walked_s = SETTLE_S + step_s * steps.len() as f64;
    let model = &plant.bodies[0].model;
    let mass_kg = (0..plant.state(0).motions.len())
        .filter_map(|link| model.link_inertia(link))
        .map(|inertia| inertia.mass_kg)
        .sum();
    let mut report = Report {
        fell: false,
        seconds: 0.0,
        steps: 0,
        mass_kg,
        ahead_m: 0.0,
        slowest_m_s: f64::INFINITY,
        crabwise_deg: 0.0,
        landing_error_m: 0.0,
        trunk_tilt_deg: 0.0,
        torque_share: 0.0,
        off_start_m: f64::INFINITY,
    };
    // Its way ahead and to the left; over two steps the sway cancels out.
    let two_steps = (2.0 * step_s * CONTROL_HZ) as usize;
    let mut ways = vec![[0.0; 2]];
    let marks: Vec<Vec3> = (0..(2.0 * TAU * RADIUS_M / 0.12) as usize)
        .map(|k| line(0.12 * k as f64).0 + Vec3::Y * 0.010)
        .collect();
    for tick in 0..(plan.duration_s() * CONTROL_HZ) as usize {
        let t = tick as f64 / CONTROL_HZ;
        let state = plant.state(0);
        let (torque, _) = walker.control(&plant.bodies[0], &state, &plan, t);
        for (torque, limit) in torque.iter().zip(&plant.bodies[0].torque_limit_nm) {
            report.torque_share = report.torque_share.max(torque.abs() / limit);
        }
        let ahead = facing(&state);
        let velocity = state.motions[0].linear_velocity_world_m_s;
        let [along, across] = ways[ways.len() - 1];
        let now = [
            along + velocity.dot(ahead) / CONTROL_HZ,
            across + velocity.dot(Vec3::Y.cross(ahead)) / CONTROL_HZ,
        ];
        ways.push(now);
        report.ahead_m = now[0];
        if t > SETTLE_S + 3.0 * step_s && t < walked_s - step_s {
            let then = ways[ways.len() - 1 - two_steps];
            let (along, across) = (now[0] - then[0], now[1] - then[1]);
            report.slowest_m_s = report.slowest_m_s.min(along / (2.0 * step_s));
            let off = across.atan2(along).abs().to_degrees();
            report.crabwise_deg = report.crabwise_deg.max(off);
        }
        let trunk = state.motions[walker.torso].world_transform.rotation * upright().inverse();
        let tilt = (trunk * Vec3::Y).angle_between(Vec3::Y).to_degrees();
        report.trunk_tilt_deg = report.trunk_tilt_deg.max(tilt);
        let landed_s = SETTLE_S + step_s * (report.steps + 1) as f64 + 0.06;
        if report.steps < steps.len() && t > landed_s {
            let step = &steps[report.steps];
            let down = soles(&plant.bodies[0], &state)[step.foot];
            report.landing_error_m = report.landing_error_m.max((down - step.to.sole).length());
            report.steps += 1;
        }
        report.seconds = t;
        report.off_start_m = (state.com - begun).length();
        if state.com.y < DECK_M + 0.4 {
            report.fell = true;
            break;
        }
        recorder.record(&plant, state.com, SHOT, || {
            let mut items = vec![tiles(
                marks.iter().copied(),
                [0.045; 2],
                [1.0, 0.7, 0.1],
                0.8,
            )];
            for (foot, colour) in [[1.0, 0.1, 0.75], [0.1, 1.0, 1.0]].into_iter().enumerate() {
                let down: Vec<Vec3> = steps[..report.steps]
                    .iter()
                    .filter(|step| step.foot == foot)
                    .map(|step| step.to.sole + Vec3::Y * 0.013)
                    .collect();
                if !down.is_empty() {
                    items.push(tiles(down, [0.08; 2], colour, 1.2));
                }
            }
            items
        });
        plant.step(&[torque]);
    }
    (report, recorder.moments)
}

fn check(report: &Report, rounds: u32) {
    let line_m = f64::from(rounds) * 2.0 * TAU * RADIUS_M;
    assert!(!report.fell, "{report:?}");
    assert!(report.mass_kg > 30.0, "not the real robot: {report:?}");
    // Forward all the way, and never sideways instead.
    assert!(report.ahead_m > 0.95 * line_m, "{report:?}");
    assert!(report.crabwise_deg < 12.0, "{report:?}");
    assert!(report.slowest_m_s > 0.3, "{report:?}");
    assert!(report.landing_error_m < 0.03, "{report:?}");
    assert!(report.trunk_tilt_deg < 6.0, "{report:?}");
    assert!(report.torque_share <= 1.0 + 1.0e-9, "{report:?}");
    assert!(report.off_start_m < 0.10, "{report:?}");
}

/// Encodes the GIF anew with more colors, and some kept for the white robot
/// and its small footprints, and saves a still of it.
fn encode(frames: &Path, to: &Path) -> std::io::Result<()> {
    let status = std::process::Command::new("python3")
        .arg(root().join("tools/encode_gif.py"))
        .args([frames, to])
        .args(["--fps", "12.5", "--colors", "128", "--keep"])
        .args([
            "e030b0", "a02080", "20e0e0", "c8c8cc", "a0a0a6", "787880", "d8a030",
        ])
        .status()?;
    if !status.success() {
        return Err(std::io::Error::other("encode_gif.py failed"));
    }
    std::fs::copy(frames.join("frame-175.png"), to.with_extension("png"))?;
    Ok(())
}

fn flag(name: &str) -> bool {
    std::env::args().any(|argument| argument == name)
}

fn main() {
    let (gif, film) = (flag("--gif"), flag("--film"));
    let rounds = if gif || film { 1 } else { 2 };
    let (report, moments) = run(rounds, gif || film);
    println!("{report:?}");
    check(&report, rounds);
    if gif || film {
        let to = gif.then(|| root().join("docs/media/unitree-g1-sustained-walk.gif"));
        let still: Option<usize> = std::env::args()
            .skip_while(|argument| argument != "--still")
            .nth(1)
            .and_then(|value| value.parse().ok());
        let frames = root().join("target/g1-figure-of-eight");
        render_film(&[floor()], &moments, &frames, to.clone(), still).expect("render");
        if let (Some(to), None) = (to, still) {
            encode(&frames, &to).expect("encode");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_line_goes_on_smoothly_and_closes() {
        let length_m = 2.0 * TAU * RADIUS_M;
        for k in 0..1000 {
            let s = length_m * f64::from(k) / 1000.0;
            let (a, yaw) = line(s);
            let (b, _) = line(s + 1.0e-3);
            let ahead = Quat::from_rotation_y(yaw) * Vec3::X;
            assert!(((b - a) / 1.0e-3 - ahead).length() < 2.0e-3, "{s}");
        }
        assert!((line(length_m - 1.0e-6).0 - line(0.0).0).length() < 1.0e-5);
    }

    #[test]
    fn walks_a_figure_of_eight_forward_and_repeats_itself() {
        let (first, again) = std::thread::scope(|scope| {
            let again = scope.spawn(|| run(1, false).0);
            (run(1, false).0, again.join().expect("a run"))
        });
        check(&first, 1);
        assert_eq!(first, again);
    }
}
