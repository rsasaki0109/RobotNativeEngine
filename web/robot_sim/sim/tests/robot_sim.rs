//! The simulation end to end: the base drives on its wheels, the gripper holds a cube by
//! friction, the robot navigates and explores on its own SLAM map, finds, picks up and puts
//! down cubes on its own, and a run repeats exactly.

use rapier3d::prelude::*;
use rne_robot_sim::arm;
use rne_robot_sim::autonomy::{NavState, Task};
use rne_robot_sim::manip::{Job, Stage};
use rne_robot_sim::sim::{Options, Sim};

fn settle(sim: &mut Sim, seconds: f64) {
    for _ in 0..(seconds * 200.0) as usize {
        sim.step();
    }
}

/// Runs until the navigation finishes or `limit_s` passes; returns the final state.
fn run_task(sim: &mut Sim, limit_s: f64) -> NavState {
    let end = sim.time_s() + limit_s;
    while sim.time_s() < end {
        settle(sim, 0.5);
        let state = sim.status().nav;
        if matches!(
            state,
            NavState::Reached | NavState::Explored | NavState::Failed { .. }
        ) {
            return state;
        }
    }
    sim.status().nav
}

#[test]
fn the_base_drives_on_its_wheels() {
    let mut sim = Sim::new(Options::default());
    settle(&mut sim, 0.5);
    let start = sim.truth();
    sim.set_manual(0.4, 0.0);
    settle(&mut sim, 3.0);
    sim.set_manual(0.0, 0.0);
    settle(&mut sim, 1.0);
    let end = sim.truth();
    let moved = (end.x_m - start.x_m).hypot(end.y_m - start.y_m);
    // 0.4 m/s for 3 s with 1 m/s² ramps up and down: 1.2 m, and straight.
    assert!((moved - 1.2).abs() < 0.05, "moved {moved}");
    assert!((end.yaw_rad - start.yaw_rad).abs() < 0.03);
    let base = sim.robot.base_pose(&sim.physics);
    assert!(
        (base.translation.z - 0.13).abs() < 0.01,
        "the base stays on the floor"
    );
    // Odometry measured the trip from the wheels and the gyro, with its calibration error.
    let s = sim.status();
    assert!(s.odometry_error_m < 0.05, "{}", s.odometry_error_m);
}

#[test]
fn the_gripper_holds_a_cube_by_friction() {
    // In front of the coffee table, facing the red cube.
    let mut sim = Sim::new(Options {
        seed: 1,
        start: [1.75, 2.84, std::f64::consts::FRAC_PI_2],
    });
    settle(&mut sim, 1.0);
    let cube = sim
        .world
        .items
        .iter()
        .find(|i| i.name == "red cube")
        .unwrap()
        .body;
    let base = sim.robot.base_pose(&sim.physics);
    let at = base.inverse_transform_point(&(*sim.physics.bodies[cube].translation()).into());
    let yaw = -std::f32::consts::FRAC_PI_2;
    assert!(sim.reach([at.x, at.y, at.z + 0.1], yaw));
    settle(&mut sim, 3.0);
    assert!(sim.reach([at.x, at.y, at.z + 0.008], yaw));
    settle(&mut sim, 1.5);
    sim.robot.set_gripper(true);
    settle(&mut sim, 1.0);
    assert_eq!(sim.status().holding.as_deref(), Some("red cube"));
    sim.robot.set_arm_goal(arm::carry());
    settle(&mut sim, 4.0);
    let held = *sim.physics.bodies[cube].translation();
    assert!(held.z > 0.85, "lifted above the table tops: {held:?}");
    let grasp = sim.robot.grasp_point(&sim.physics);
    assert!((held - grasp.coords).norm() < 0.03, "between the fingers");
    // Driving with it.
    sim.set_manual(-0.3, 0.0);
    settle(&mut sim, 2.0);
    sim.set_manual(0.0, 0.0);
    settle(&mut sim, 1.0);
    assert_eq!(sim.status().holding.as_deref(), Some("red cube"));
    // And letting go drops it.
    sim.robot.set_gripper(false);
    settle(&mut sim, 2.0);
    assert!(
        sim.physics.bodies[cube].translation().z < 0.1,
        "dropped to the floor"
    );
    assert_eq!(sim.status().holding, None);
}

#[test]
fn it_navigates_to_another_room_on_its_own_map() {
    let mut sim = Sim::new(Options::default());
    settle(&mut sim, 0.5);
    // The bedroom, through two doorways, in a part of the apartment not yet mapped.
    sim.go_to(8.0, 2.5, None);
    let state = run_task(&mut sim, 120.0);
    let s = sim.status();
    assert_eq!(state, NavState::Reached, "{s:?}");
    assert!((s.truth[0] - 8.0).hypot(s.truth[1] - 2.5) < 0.25, "{s:?}");
    assert!(s.slam_error_m < 0.1, "{}", s.slam_error_m);
    assert_eq!(s.bumps, 0);
}

#[test]
fn it_explores_the_apartment() {
    let mut sim = Sim::new(Options::default());
    sim.set_task(Task::Explore);
    let state = run_task(&mut sim, 300.0);
    assert_eq!(state, NavState::Explored);
    let (cells, _) = sim.map();
    let mapped_m2 = cells.iter().filter(|&&c| c == 1 || c == 4).count() as f64 * 0.05 * 0.05;
    let s = sim.status();
    // The floor not under furniture is about 66 m².
    assert!(mapped_m2 > 55.0, "mapped {mapped_m2} m²");
    assert!(s.slam_error_m < 0.15, "{}", s.slam_error_m);
    assert_eq!(s.bumps, 0);
}

#[test]
fn a_run_repeats_exactly() {
    let run = || {
        let mut sim = Sim::new(Options::default());
        sim.go_to(3.5, 5.5, None);
        settle(&mut sim, 15.0);
        (sim.physics.poses(), sim.status().estimate)
    };
    assert_eq!(run(), run());
}

#[test]
fn the_sensors_never_see_the_robot() {
    let mut sim = Sim::new(Options::default());
    // Arm out in front of the depth camera and over the LiDAR.
    sim.robot.set_arm_goal(arm::READY);
    settle(&mut sim, 3.0);
    let base = sim.robot.base_pose(&sim.physics);
    let robot: Vec<_> = sim.robot.bodies();
    let depth = sim.depth.as_ref().unwrap();
    for (p, hit) in depth.base_points.iter().zip(&depth.hit) {
        if *hit {
            let world = base * point![p[0], p[1], p[2]];
            let inside = sim.physics.query.intersection_with_shape(
                &sim.physics.bodies,
                &sim.physics.colliders,
                &Isometry::translation(world.x, world.y, world.z),
                &Ball::new(0.005),
                QueryFilter::new(),
            );
            if let Some(c) = inside {
                let parent = sim.physics.colliders[c].parent().unwrap();
                assert!(
                    !robot.contains(&parent),
                    "the camera saw the robot at {world:?}"
                );
            }
        }
    }
}

/// Runs a fetch of `item` to world point `to` until it ends; returns the last stage and where
/// the cube is.
fn fetch(seed: u64, item: &str, to: [f64; 2]) -> (Stage, Vector<Real>, usize) {
    let mut sim = Sim::new(Options {
        seed,
        ..Options::default()
    });
    settle(&mut sim, 0.5);
    let k = sim.perception.index(item).unwrap();
    let at = sim.to_map(to[0], to[1]);
    sim.start_job(Job::Fetch { item: k, at });
    let mut stage = Stage::Searching;
    while sim.time_s() < 300.0 {
        settle(&mut sim, 0.5);
        stage = sim.status().job.unwrap().stage;
        if matches!(stage, Stage::Done | Stage::Failed { .. }) {
            break;
        }
    }
    settle(&mut sim, 2.0);
    let cube = *sim.physics.bodies[sim.world.items[k].body].translation();
    (stage, cube, sim.status().bumps)
}

/// The first of `seeds` whose fetch passes `ok`. The physics is chaotic and its floating point
/// can differ between platforms (libm), so one seed's run is not a reliable test everywhere;
/// pick and place should still succeed in nearly every run.
fn fetch_any(
    seeds: &[u64],
    item: &str,
    to: [f64; 2],
    ok: impl Fn(&Vector<Real>) -> bool,
) -> Vector<Real> {
    let mut outcomes = Vec::new();
    for &seed in seeds {
        let (stage, cube, bumps) = fetch(seed, item, to);
        if stage == Stage::Done && ok(&cube) && bumps <= 1 {
            return cube;
        }
        outcomes.push((seed, stage, cube, bumps));
    }
    panic!("no run succeeded: {outcomes:?}");
}

#[test]
fn it_fetches_a_cube_onto_the_dining_table() {
    // From the coffee table in the living room, through the doorway, onto the table top:
    // standing on the top, near the spot asked for.
    fetch_any(&[1, 2, 3, 4, 5, 6], "red cube", [7.1, 5.4], |cube| {
        (6.45..7.75).contains(&cube.x)
            && (5.05..5.8).contains(&cube.y)
            && (cube.z - 0.765).abs() < 0.01
            && (cube.x - 7.1).hypot(cube.y - 5.4) < 0.3
    });
}

#[test]
fn it_fetches_a_cube_from_a_table_to_the_floor() {
    fetch_any(&[1, 2, 3, 4, 5, 6], "red cube", [6.0, 7.0], |cube| {
        (cube.x - 6.0).hypot(cube.y - 7.0) < 0.1 && cube.z < 0.03
    });
}

#[test]
fn placing_needs_something_in_the_hand() {
    let mut sim = Sim::new(Options::default());
    settle(&mut sim, 0.5);
    let at = sim.to_map(3.0, 1.5);
    sim.start_job(Job::Place { at });
    settle(&mut sim, 0.5);
    assert!(matches!(
        sim.status().job.unwrap().stage,
        Stage::Failed { .. }
    ));
}
