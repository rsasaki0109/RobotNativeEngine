//! Unitree G1 on a parkour course over water, under whole-body control.
//!
//! Six uneven stepping posts, a leap over a gap, a jump up onto a block, a
//! jump down, a 22 cm beam, a vault over a 42 cm wall and a button. The robot is simulated with the
//! masses, torque, speed and joint limits of its URDF, and only its motors
//! move it.
//!
//! - Walking plans footsteps and a center-of-mass motion that keeps the
//!   pressure under the standing foot, and corrects where the body tips to.
//! - Jumping tips the body forward and thrusts through the center of mass,
//!   tucks the legs in the air, reaches for where the body will come down and
//!   gives on landing. [`jump::Style`] holds fifteen numbers for how; they
//!   come from a search that simulates every candidate (`--search 1`).
//! - Vaulting jumps at the wall, brings both hands down on it, carries the
//!   body on them while the legs go over between the arms, and lands as
//!   a jump does. [`vault::VaultStyle`] comes from `--search 4`.
//! - Every 2 ms one least-squares problem turns these tasks into joint
//!   torques (`rne_wbc`).
//!
//! ```text
//! cargo run --release -p g1_parkour --example 167_g1_parkour             # run and check
//! cargo run --release -p g1_parkour --example 167_g1_parkour -- --film   # 1280x720 frames
//! cargo run --release -p g1_parkour --example 167_g1_parkour -- --gif    # docs/media GIF
//! cargo run --release -p g1_parkour --example 167_g1_parkour -- --search 2 --rounds 7
//! ```

mod course;
mod search;
mod search_vault;

use course::{Course, Move, Pace};
use g1_parkour::jump::{Jump, JumpGoal, Style};
use g1_parkour::plant::{Plant, State, CONTROL_HZ, PHYSICS_STEPS};
use g1_parkour::stage::{button, render_film, Look, Moment, Recorder};
use g1_parkour::vault::{self, Vault, VaultGoal};
use g1_parkour::walk::{self, soles, standing_on, Foothold, Press, Step, WalkPlan, Walker, FEET};
use rne_math::Vec3;
use std::path::PathBuf;

fn flag(name: &str) -> bool {
    std::env::args().any(|argument| argument == name)
}

fn number(name: &str) -> Option<usize> {
    std::env::args()
        .skip_while(|argument| argument != name)
        .nth(1)
        .and_then(|value| value.parse().ok())
}

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn scene_path() -> PathBuf {
    root().join("assets/scenes/unitree_g1_parkour.rne.scene.toml")
}

/// The robot in its standing posture with its soles on `feet`.
fn standing_plant(course: &Course, feet: [Foothold; 2]) -> Plant {
    let mut plant = Plant::load(&scene_path());
    vault::add_contact_shapes(&mut plant, &vault::GUARDS);
    for name in FEET {
        assert!(plant.sim.set_named_collider_friction(name, 1.0));
    }
    for block in &course.blocks {
        assert!(plant.sim.set_named_collider_friction(&block.name, 1.0));
    }
    walk::set_down(&mut plant, 0, feet);
    // These shapes exist only once the physics has stepped.
    for hand in vault::HANDS {
        assert!(plant.sim.set_named_collider_friction(hand, 1.0));
    }
    plant
}

/// How a run went.
#[derive(Clone, Debug, Default)]
struct Report {
    /// What the robot was doing when it fell, if it did.
    fell: Option<&'static str>,
    /// Name of each finished move, and the worse foot's distance from its
    /// place.
    placed: Vec<(&'static str, f64)>,
    /// Distance of the fingertip from the button's middle as it went down.
    pressed_m: Option<f64>,
    seconds: f64,
    /// Worst share of a motor's torque and speed limits in use, and furthest
    /// any joint went past its range.
    torque_share: f64,
    speed_share: f64,
    /// Share of the speed limit where the ground turns the ankles, in the
    /// 30 ms after a landing, or a block the wrists, as long after a touch, and not their motors.
    contact_speed_share: f64,
    past_range_rad: f64,
    /// How long the hands and nothing else touched the course in a vault, and
    /// their impulse then.
    on_hands_s: f64,
    hand_impulse_ns: f64,
    /// How long a foot touched the block it was to go over.
    feet_on_wall_s: f64,
    /// A link other than hands and feet that touched something.
    bumped: Option<(&'static str, &'static str)>,
}

struct Fallen;

/// A run in progress.
struct Runner {
    plant: Plant,
    walker: Walker,
    /// Where the feet are meant to be.
    meant: [Foothold; 2],
    film: Recorder,
    /// Where the button is mounted.
    button: Vec3,
    report: Report,
    /// Lowest ground of the move under way.
    ground_m: f64,
    /// When the robot last landed, and when a hand last touched a block.
    landed_s: f64,
    leant_s: f64,
}

impl Runner {
    fn new(course: &Course, wanted: bool) -> Self {
        let plant = standing_plant(course, course.start);
        Self {
            walker: Walker::new(&plant.bodies[0]),
            plant,
            meant: course.start,
            film: Recorder::new(wanted),
            button: course
                .blocks
                .iter()
                .find(|block| block.look == Look::Pedestal)
                .expect("a pedestal")
                .top,
            report: Report::default(),
            ground_m: course.start[0].sole.y,
            landed_s: f64::NEG_INFINITY,
            leant_s: f64::NEG_INFINITY,
        }
    }

    fn run(mut self, course: &Course) -> (Report, Vec<Moment>) {
        for step in &course.moves {
            let done = match step {
                Move::Walk { name, paces } => self.walk(name, paces),
                Move::Jump { name, to, style } => self.jump(name, *to, *style),
                Move::Vault {
                    name,
                    hands,
                    to,
                    clear_x_m,
                    style,
                } => {
                    let (hands, to, clear_x_m, style) = (*hands, *to, *clear_x_m, *style);
                    self.vault(
                        name,
                        VaultGoal {
                            hands,
                            to,
                            clear_x_m,
                            carry: None,
                            style,
                        },
                    )
                }
                Move::Press { button } => self.press(*button),
            };
            if done.is_err() {
                break;
            }
        }
        (self.report, self.film.moments)
    }

    /// Films, looks after the limits, and lets the torques act for one step.
    fn act(&mut self, name: &'static str, state: &State, torque: Vec<f64>) -> Result<(), Fallen> {
        let pressed = self.report.pressed_m.is_some();
        let top = self.button;
        self.film.record(&self.plant, state.com, shot(name), || {
            vec![button(top, 0.17, pressed)]
        });
        if self.plant.touching(&vault::HANDS) {
            self.leant_s = self.report.seconds;
        }
        let body = &self.plant.bodies[0];
        let report = &mut self.report;
        for (joint, range) in body.ranges.iter().enumerate() {
            let (q, qd) = (state.q[6 + joint], state.qd[6 + joint]);
            let past = (range.lower - q).max(q - range.upper);
            report.past_range_rad = report.past_range_rad.max(past);
            let speed = qd.abs() / range.speed;
            let wrist = vault::HANDS.contains(&body.joints[joint].as_str());
            let twisted = wrist && report.seconds < self.leant_s + 0.03;
            if twisted || report.seconds < self.landed_s + 0.03 {
                report.contact_speed_share = report.contact_speed_share.max(speed);
            } else {
                report.speed_share = report.speed_share.max(speed);
            }
            let share = torque[joint].abs() / body.torque_limit_nm[joint];
            report.torque_share = report.torque_share.max(share);
        }
        report.seconds += 1.0 / CONTROL_HZ;
        if state.com.y < self.ground_m + 0.3 {
            report.fell = Some(name);
            return Err(Fallen);
        }
        self.plant.step(&[torque]);
        if let Some(link) = vault::bumping(&self.plant) {
            self.report.bumped.get_or_insert((name, link));
        }
        Ok(())
    }

    fn placed(&mut self, name: &'static str) {
        let now = soles(&self.plant.bodies[0], &self.plant.state(0));
        let off = (0..2)
            .map(|foot| (now[foot] - self.meant[foot].sole).length())
            .fold(0.0, f64::max);
        self.report.placed.push((name, off));
    }

    fn walk(&mut self, name: &'static str, paces: &[Pace]) -> Result<(), Fallen> {
        let state = self.plant.state(0);
        let feet = standing_on(&self.plant.bodies[0], &state, self.meant);
        let lowest = paces
            .iter()
            .map(|pace| pace.to.sole.y)
            .fold(f64::INFINITY, f64::min);
        self.ground_m = lowest.min(feet[0].sole.y).min(feet[1].sole.y);
        let steps = paces
            .iter()
            .map(|pace| Step {
                foot: pace.foot,
                to: pace.to,
                double_s: 0.14,
                swing_s: 0.46,
                lift_m: 0.07,
                wait: 0.0,
            })
            .collect();
        let plan = WalkPlan::new(feet, walk::HEIGHT_M, steps, 0.4);
        for k in 0..(plan.duration_s() * CONTROL_HZ) as usize {
            let t = k as f64 / CONTROL_HZ;
            let state = self.plant.state(0);
            let body = &self.plant.bodies[0];
            let (torque, _) = self.walker.control(body, &state, &plan, t);
            self.act(name, &state, torque)?;
        }
        for pace in paces {
            self.meant[pace.foot] = pace.to;
        }
        self.placed(name);
        Ok(())
    }

    fn jump(&mut self, name: &'static str, to: [Foothold; 2], style: Style) -> Result<(), Fallen> {
        let state = self.plant.state(0);
        let feet = standing_on(&self.plant.bodies[0], &state, self.meant);
        self.ground_m = feet[0].sole.y.min(to[0].sole.y);
        let mut jump = Jump::new(
            &state,
            feet,
            JumpGoal {
                to,
                clear_x_m: None,
                style,
            },
        );
        let mut t = 0.0;
        while !jump.done(t) {
            let state = self.plant.state(0);
            let touching = self.plant.touching(&FEET);
            let body = &self.plant.bodies[0];
            let airborne = jump.airborne();
            let (torque, _) = jump.control(&self.walker, body, touching, &state, t);
            if airborne && !jump.airborne() {
                self.landed_s = self.report.seconds;
            }
            self.act(name, &state, torque)?;
            t += 1.0 / CONTROL_HZ;
        }
        self.meant = to;
        self.ground_m = to[0].sole.y;
        self.placed(name);
        Ok(())
    }

    fn vault(&mut self, name: &'static str, goal: VaultGoal) -> Result<(), Fallen> {
        let state = self.plant.state(0);
        self.ground_m = self.meant[0].sole.y.min(goal.to[0].sole.y);
        let mut vault = Vault::new(&self.plant.bodies[0], &state, self.meant, goal);
        let mut t = 0.0;
        while !vault.done(t) {
            let state = self.plant.state(0);
            let touching = self.plant.touching(&FEET);
            let airborne = vault.airborne();
            let body = &self.plant.bodies[0];
            let (torque, _) = vault.control(&self.walker, body, touching, &state, t);
            if airborne && !vault.airborne() {
                self.landed_s = self.report.seconds;
            }
            let high = soles(body, &state)
                .iter()
                .any(|sole| sole.y > self.ground_m + 0.25);
            if vault.airborne() && touching && high {
                self.report.feet_on_wall_s += 1.0 / CONTROL_HZ;
            }
            if vault.airborne() && !touching && self.plant.touching(&vault::HANDS) {
                self.report.on_hands_s += 1.0 / CONTROL_HZ;
                let impulse: f64 = vault::HANDS
                    .iter()
                    .map(|hand| self.plant.sim.link_contact_impulse_ns(hand))
                    .sum();
                // Of the last of the physics steps.
                self.report.hand_impulse_ns += impulse * PHYSICS_STEPS as f64;
            }
            self.act(name, &state, torque)?;
            t += 1.0 / CONTROL_HZ;
        }
        self.meant = goal.to;
        self.placed(name);
        Ok(())
    }

    /// Stands still, brings the right hand over the button, and down.
    fn press(&mut self, button: Vec3) -> Result<(), Fallen> {
        let state = self.plant.state(0);
        let feet = standing_on(&self.plant.bodies[0], &state, self.meant);
        let plan = WalkPlan::new(feet, walk::HEIGHT_M, Vec::new(), 1.6);
        let press = Press::new(&self.plant.bodies[0], &state, button);
        // The film ends with the hand on the button.
        for k in 0..((Press::PRESSED_S + 0.15) * CONTROL_HZ) as usize {
            let t = k as f64 / CONTROL_HZ;
            let state = self.plant.state(0);
            let body = &self.plant.bodies[0];
            self.walker.extra = vec![press.task(body, &state, t.min(Press::PRESSED_S - 1.0e-9))];
            let (torque, _) = self.walker.control(body, &state, &plan, t);
            if self.report.pressed_m.is_none() {
                self.report.pressed_m = press.pressed_m(body, &state);
            }
            self.act("button", &state, torque)?;
        }
        self.walker.extra.clear();
        Ok(())
    }
}

fn main() -> std::process::ExitCode {
    let course = Course::build();
    if flag("--write-scene") {
        std::fs::write(scene_path(), course.scene_toml()).expect("write the scene");
        return std::process::ExitCode::SUCCESS;
    }
    if let Some(jump) = number("--search") {
        let rounds = number("--rounds").unwrap_or(5);
        if jump == 4 {
            search_vault::run(&course, rounds);
        } else {
            search::run(&course, jump, rounds);
        }
        return std::process::ExitCode::SUCCESS;
    }
    let (gif, film) = (flag("--gif"), flag("--film"));
    let (report, moments) = Runner::new(&course, gif || film).run(&course);
    for (name, off) in &report.placed {
        println!("{name}: feet within {:.1} cm of their places", 100.0 * off);
    }
    println!(
        "{:.1} s; at most {:.0}% of a motor's torque and {:.0}% of its speed ({:.0}% where the ground or a block turns a joint); {:.3} rad past a joint's range",
        report.seconds,
        100.0 * report.torque_share,
        100.0 * report.speed_share,
        100.0 * report.contact_speed_share,
        report.past_range_rad.max(0.0),
    );
    println!(
        "{:.2} s on the hands alone, which push {:.0} N s; {:.3} s with a foot on the wall; {}",
        report.on_hands_s,
        report.hand_impulse_ns,
        report.feet_on_wall_s,
        report
            .bumped
            .map_or("nothing bumped".into(), |(name, link)| format!(
                "{link} bumped: {name}"
            )),
    );
    match (report.fell, report.pressed_m) {
        (Some(name), _) => println!("fell: {name}"),
        (None, Some(off)) => println!("button pressed {:.1} cm from its middle", 100.0 * off),
        (None, None) => println!("missed the button"),
    }
    if gif || film {
        let to = gif.then(|| root().join("docs/media/g1-parkour.gif"));
        let frames = root().join("target/g1-parkour");
        render_film(&course.blocks, &moments, &frames, to, number("--still")).expect("render");
    }
    if report.pressed_m.is_some() {
        std::process::ExitCode::SUCCESS
    } else {
        std::process::ExitCode::FAILURE
    }
}

/// Eye and focus from the robot, by move.
fn shot(name: &str) -> (Vec3, Vec3) {
    match name {
        "stepping posts" => (Vec3::new(1.7, 0.45, 2.35), Vec3::new(0.2, -0.2, 0.0)),
        "beam" => (Vec3::new(2.1, 0.45, 1.6), Vec3::new(0.15, -0.2, 0.0)),
        "vault" | "to the button" => (Vec3::new(0.9, 0.35, 2.7), Vec3::new(0.3, -0.25, 0.0)),
        "button" => (Vec3::new(0.9, 0.55, 2.5), Vec3::new(0.2, -0.05, 0.0)),
        _ => (Vec3::new(0.5, 0.25, 2.9), Vec3::new(0.25, -0.2, 0.0)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_scene_file_is_the_course() {
        let file = std::fs::read_to_string(scene_path()).expect("read the scene");
        assert_eq!(file, Course::build().scene_toml(), "run with --write-scene");
    }

    #[test]
    fn every_foothold_lies_on_a_block() {
        let course = Course::build();
        let lies = |foot: &Foothold| {
            course.blocks.iter().any(|block| {
                let off = foot.sole - block.top;
                // The sole reaches 8.5 cm fore and aft and 3 cm aside.
                off.y.abs() < 1.0e-9
                    && off.x.abs() + 0.085 <= 0.5 * block.size.x
                    && off.z.abs() + 0.03 <= 0.5 * block.size.z
            })
        };
        assert!(course.start.iter().all(lies));
        for step in &course.moves {
            match step {
                Move::Walk { paces, .. } => {
                    for pace in paces {
                        assert!(lies(&pace.to), "{pace:?}");
                    }
                }
                Move::Jump { to, .. } | Move::Vault { to, .. } => {
                    assert!(to.iter().all(lies), "{to:?}")
                }
                Move::Press { .. } => {}
            }
        }
    }

    #[test]
    fn the_robot_finishes_the_course_within_its_limits() {
        let course = Course::build();
        let (report, _) = Runner::new(&course, false).run(&course);
        assert_eq!(report.fell, None, "{report:?}");
        assert_eq!(report.placed.len(), 7);
        assert!(
            report.placed.iter().all(|(_, off)| *off < 0.08),
            "{report:?}"
        );
        assert!(report.pressed_m.is_some());
        assert!(report.torque_share <= 1.0 + 1.0e-9);
        assert!(report.speed_share < 1.05, "{report:?}");
        assert!(report.past_range_rad < 0.02, "{report:?}");
        assert_eq!(report.bumped, None);
        assert!(report.on_hands_s > 0.3, "{report:?}");
        assert!(report.hand_impulse_ns > 50.0, "{report:?}");
        assert!(report.feet_on_wall_s < 0.03, "{report:?}");
    }
}
