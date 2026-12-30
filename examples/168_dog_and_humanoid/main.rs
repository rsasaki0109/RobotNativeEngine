//! A Go2 and a G1 cross a course that neither can cross alone.
//!
//! The G1 presses a button that lowers the gate in the dog's way. The dog
//! trots over a narrow hump to a floor plate; only while it stands there do
//! the G1's posts stay above the water. The G1 crosses them and presses the
//! second button, which lets the dog off the plate and through to the finish.
//!
//! Both robots are simulated with their URDFs' masses and limits and moved
//! only by their motors, each under whole-body control. Neither is told what
//! the other does: each waits for the course to change.
//!
//! ```text
//! cargo run --release -p dog_and_humanoid --example 168_dog_and_humanoid            # run and check
//! cargo run --release -p dog_and_humanoid --example 168_dog_and_humanoid -- --film  # 1280x720 frames
//! cargo run --release -p dog_and_humanoid --example 168_dog_and_humanoid -- --gif   # docs/media GIF
//! ```

mod course;

use course::{foothold, Course, Pace, Part, DECK_M, DOG_LANE_M, PLATE_HALF_M, PLATE_X_M, SINK_M};
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::stage::{block_items, button, render_film, Block, Moment, Recorder};
use g1_parkour::trot::{TrotCommand, Trotter, LEGS};
use g1_parkour::walk::{self, Foothold, Press, Step, WalkPlan, Walker, FEET};
use rne_math::Vec3;
use std::path::PathBuf;

const G1: usize = 0;
const DOG: usize = 1;
/// Time a gate or the posts take to move.
const MOVING_S: f64 = 1.6;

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
    root().join("assets/scenes/dog_and_humanoid.rne.scene.toml")
}

/// What the humanoid is doing.
enum Task {
    /// Following a plan, since a time; then it stands.
    Walk {
        plan: Box<WalkPlan>,
        since: f64,
    },
    Press {
        press: Press,
        since: f64,
    },
}

/// The humanoid's side: walk to the first button, press it, wait for the
/// posts, cross them, press the second, and walk to the finish.
struct Humanoid {
    walker: Walker,
    meant: [Foothold; 2],
    task: Task,
    /// Which of the legs of its way it has begun.
    leg: usize,
    pressed_m: [Option<f64>; 2],
}

impl Humanoid {
    fn walk(
        plant: &Plant,
        state: &State,
        meant: &mut [Foothold; 2],
        paces: &[Pace],
        t: f64,
    ) -> Task {
        let feet = walk::standing_on(&plant.bodies[G1], state, *meant);
        let steps = paces
            .iter()
            .map(|(foot, to)| Step {
                foot: *foot,
                to: *to,
                double_s: 0.14,
                swing_s: 0.46,
                lift_m: 0.07,
                wait: 0.0,
            })
            .collect();
        for (foot, to) in paces {
            meant[*foot] = *to;
        }
        Task::Walk {
            plan: Box::new(WalkPlan::new(feet, walk::HEIGHT_M, steps, 0.4)),
            since: t,
        }
    }

    fn control(
        &mut self,
        course: &Course,
        plant: &Plant,
        state: &State,
        up: [f64; 3],
        t: f64,
    ) -> Vec<f64> {
        let body = &plant.bodies[G1];
        let finished = match &self.task {
            Task::Walk { plan, since } => t - since >= plan.duration_s(),
            Task::Press { since, .. } => t - since >= Press::DURATION_S,
        };
        if finished {
            let walked = matches!(self.task, Task::Walk { .. });
            if walked && self.leg < 2 && self.pressed_m[self.leg].is_none() {
                self.task = Task::Press {
                    press: Press::new(body, state, course.buttons[self.leg]),
                    since: t,
                };
            } else {
                // On to the next leg, or stand and wait.
                let ready = self.leg < 2 && (self.leg == 1 || up[Part::Posts as usize] >= 1.0);
                let paces: &[Pace] = if ready {
                    self.leg += 1;
                    &course.paces[self.leg]
                } else {
                    &[]
                };
                if ready || !walked {
                    self.task = Self::walk(plant, state, &mut self.meant, paces, t);
                }
            }
        }
        self.walker.extra.clear();
        match &self.task {
            Task::Walk { plan, since } => self.walker.control(body, state, plan, t - since).0,
            Task::Press { press, since } => {
                if self.pressed_m[self.leg].is_none() {
                    self.pressed_m[self.leg] = press.pressed_m(body, state);
                }
                self.walker.extra.push(press.task(body, state, t - since));
                let feet = walk::standing_on(body, state, self.meant);
                let plan = WalkPlan::new(feet, walk::HEIGHT_M, Vec::new(), 0.4);
                self.walker.control(body, state, &plan, 0.0).0
            }
        }
    }
}

/// Steers the dog to `x` in its lane.
fn trot_to(state: &State, heading_rad: f64, x: f64) -> TrotCommand {
    let (ahead, aside) = (x - state.com.x, state.com.z - DOG_LANE_M);
    if ahead.abs() < 0.03 && aside.abs() < 0.04 {
        return TrotCommand::default();
    }
    TrotCommand {
        forward_m_s: (1.6 * ahead).clamp(-0.3, 0.75),
        left_m_s: (1.5 * aside).clamp(-0.2, 0.2),
        turn_rad_s: (-2.0 * heading_rad).clamp(-0.6, 0.6),
    }
}

/// How a run went.
#[derive(Clone, Debug, Default)]
struct Report {
    fell: Option<&'static str>,
    pressed_m: [Option<f64>; 2],
    /// Both at the finish, standing.
    finished: bool,
    seconds: f64,
    /// Worst tilt of the dog's trunk.
    dog_tilt_deg: f64,
    /// Lowest that the posts stood while the G1 was on its way over them, as
    /// a share of their full height.
    posts_held: f64,
}

/// Eye and focus from the middle of the two robots.
fn shot(leg: usize) -> (Vec3, Vec3) {
    match leg {
        0 => (Vec3::new(1.6, 0.95, 3.1), Vec3::new(0.25, -0.15, 0.0)),
        1 => (Vec3::new(1.0, 1.1, 3.6), Vec3::new(0.2, -0.15, 0.0)),
        _ => (Vec3::new(2.4, 0.9, 2.6), Vec3::new(0.1, -0.15, 0.0)),
    }
}

fn run(course: &Course, film: bool, trace: bool) -> (Report, Vec<Moment>) {
    let mut plant = Plant::load(&scene_path());
    for name in FEET {
        assert!(plant.sim.set_named_collider_friction(name, 1.0));
    }
    let start = [0, 1].map(|foot| foothold(foot, -0.75, DECK_M));
    walk::set_down(&mut plant, G1, start);
    let mut dog = Trotter::set_down(&mut plant, DOG, Vec3::new(-0.75, DECK_M, DOG_LANE_M));
    // How far up each part is: the gates start up, the posts down.
    let mut up = [1.0, 0.0, 1.0];
    for (part, block) in &course.moving {
        assert!(plant.sim.set_named_body_kinematic(&block.name, true));
        if *part == Part::Posts {
            assert!(plant
                .sim
                .displace_named_body_m(&block.name, [0.0, -SINK_M, 0.0]));
        }
    }
    let mut meant = start;
    let state = plant.state(G1);
    let mut humanoid = Humanoid {
        walker: Walker::new(&plant.bodies[G1]),
        task: Humanoid::walk(&plant, &state, &mut meant, &course.paces[0], 0.0),
        meant,
        leg: 0,
        pressed_m: [None; 2],
    };
    let mut report = Report {
        posts_held: 1.0,
        ..Report::default()
    };
    let mut recorder = Recorder::new(film);
    let mut settled = 0.0;
    for tick in 0..(60.0 * CONTROL_HZ) as u64 {
        let t = tick as f64 / CONTROL_HZ;
        report.seconds = t;
        let (g1, go2) = (plant.state(G1), plant.state(DOG));

        // The course: what is pressed decides where its parts go.
        let feet = dog.feet(&go2);
        let on_plate = (0..4).any(|leg| {
            let calf = format!("{}_calf", LEGS[leg]);
            (feet[leg].x - PLATE_X_M).abs() < PLATE_HALF_M
                && (feet[leg].z - DOG_LANE_M).abs() < PLATE_HALF_M
                && plant.touching(&[&calf])
        });
        let wanted = [
            humanoid.pressed_m[0].is_none(),
            on_plate,
            humanoid.pressed_m[1].is_none(),
        ];
        let before = up;
        for (now, wanted) in up.iter_mut().zip(wanted) {
            let step = 1.0 / (MOVING_S * CONTROL_HZ);
            *now = (*now + if wanted { step } else { -step }).clamp(0.0, 1.0);
        }
        let height = |up: f64| SINK_M * walk::smooth(up);
        for (part, block) in &course.moving {
            let by = height(up[*part as usize]) - height(before[*part as usize]);
            if by != 0.0 {
                assert!(plant.sim.displace_named_body_m(&block.name, [0.0, by, 0.0]));
            }
        }

        // The dog waits before a gate until it is down.
        let goal = if up[0] > 0.0 {
            -0.35
        } else if up[2] > 0.0 {
            PLATE_X_M
        } else {
            4.4
        };
        let command = trot_to(&go2, dog.heading_rad, goal);
        let ground = |x: f64, z: f64| course.dog_ground(x, z);
        let (dog_torque, _) = dog.control(
            &plant.bodies[DOG],
            &go2,
            Trotter::touching(&plant),
            command,
            &ground,
            &[],
        );
        let g1_torque = humanoid.control(course, &plant, &g1, up, t);

        let up_axis = go2.motions[0].world_transform.rotation * Vec3::Z;
        report.dog_tilt_deg = report
            .dog_tilt_deg
            .max(up_axis.angle_between(Vec3::Y).to_degrees());
        if humanoid.leg == 1 && g1.com.x < 2.4 {
            report.posts_held = report.posts_held.min(up[Part::Posts as usize]);
        }
        report.pressed_m = humanoid.pressed_m;
        if trace && tick % 250 == 0 {
            println!(
                "{t:5.1} g1 {:.2} {:.2} {:.2} leg {} dog {:.2} {:.2} {:.2} up {up:.2?} plate {on_plate}",
                g1.com.x, g1.com.y, g1.com.z, humanoid.leg, go2.com.x, go2.com.y, go2.com.z
            );
        }
        if g1.com.y < DECK_M + 0.35 {
            report.fell = Some("the G1");
        } else if go2.com.y < DECK_M + 0.12 {
            report.fell = Some("the Go2");
        }
        if report.fell.is_some() {
            break;
        }

        let middle = Vec3::new(
            0.5 * (g1.com.x + go2.com.x),
            DECK_M + 0.5,
            0.5 * (g1.com.z + go2.com.z),
        );
        let pressed = humanoid.pressed_m.map(|off| off.is_some());
        recorder.record(&plant, middle, shot(humanoid.leg), || {
            let mut items = Vec::new();
            for (part, block) in &course.moving {
                let mut block: Block = block.clone();
                block.top.y -= SINK_M - height(up[*part as usize]);
                items.extend(block_items(&block));
            }
            for (at, pressed) in course.buttons.iter().zip(pressed) {
                items.push(button(*at - Vec3::Y * 0.04, 0.15, pressed));
            }
            let plate = Vec3::new(PLATE_X_M, DECK_M - 0.015, DOG_LANE_M);
            items.push(button(plate, 2.0 * PLATE_HALF_M, on_plate));
            items
        });
        plant.step(&[g1_torque, dog_torque]);

        let still = g1.com_velocity.length() < 0.05 && go2.com_velocity.length() < 0.05;
        let there = humanoid.leg == 2 && g1.com.x > 4.2 && go2.com.x > 4.3;
        settled = if there && still {
            settled + 1.0 / CONTROL_HZ
        } else {
            0.0
        };
        if settled > 1.0 {
            report.finished = true;
            break;
        }
    }
    (report, recorder.moments)
}

fn main() -> std::process::ExitCode {
    let course = Course::build();
    if flag("--write-scene") {
        std::fs::write(scene_path(), course.scene_toml()).expect("write the scene");
        return std::process::ExitCode::SUCCESS;
    }
    let (gif, film) = (flag("--gif"), flag("--film"));
    let (report, moments) = run(&course, gif || film, flag("--trace"));
    println!("{report:.3?}");
    if gif || film {
        let to = gif.then(|| root().join("docs/media/dog-and-humanoid.gif"));
        let frames = root().join("target/dog-and-humanoid");
        render_film(&course.fixed, &moments, &frames, to, number("--still")).expect("render");
    }
    if report.finished {
        std::process::ExitCode::SUCCESS
    } else {
        std::process::ExitCode::FAILURE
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
    fn both_robots_finish_and_the_posts_never_sink_under_the_g1() {
        let (report, _) = run(&Course::build(), false, false);
        assert!(report.finished, "{report:?}");
        assert!(report.pressed_m.iter().all(|off| off.is_some()));
        assert!(report.posts_held >= 1.0, "{report:?}");
        assert!(report.dog_tilt_deg < 5.0, "{report:?}");
    }
}
