//! The simulation end to end: the base drives on its wheels, the gripper holds a cube by
//! friction, the robot navigates and explores on its own SLAM map, finds, picks up and puts
//! down cubes on its own, and a run repeats exactly.

use rapier3d::prelude::*;
use rne_math::Vec3;
use rne_robot_sim::arm;
use rne_robot_sim::autonomy::{Autonomy, NavState, Task};
use rne_robot_sim::manip::{Job, Stage};
use rne_robot_sim::robot::BASE_Z;
use rne_robot_sim::sensors::Depth;
use rne_robot_sim::sim::{Options, Sim};
use rne_robot_sim::things::Things;
use rne_robot_sim::world::Place;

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
        start: Some([1.75, 2.84, std::f64::consts::FRAC_PI_2]),
        ..Options::default()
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
fn round_things_do_not_roll_between_the_fingers() {
    for name in CYLINDERS {
        let mut sim = household(1, [1.4, 1.2, 0.3]);
        let k = (sim.world.items.iter().position(|i| i.name == name)).unwrap();
        let body = sim.world.items[k].body;
        let hand = sim.robot.links[4];
        sim.robot.set_arm_goal(arm::carry());
        settle(&mut sim, 3.0);
        // Its length along the pads, kept there until the fingers have closed on it.
        sim.robot.set_gripper(true);
        for _ in 0..200 {
            let grasp = sim.robot.grasp_point(&sim.physics);
            let turned = *sim.physics.bodies[hand].rotation();
            let thing = &mut sim.physics.bodies[body];
            thing.set_position(Isometry::from_parts(grasp.into(), turned), true);
            thing.set_linvel(Vector::zeros(), true);
            thing.set_angvel(Vector::zeros(), true);
            sim.step();
        }
        let in_hand = |sim: &Sim| {
            let hand = sim.physics.bodies[hand].rotation();
            hand.inverse() * sim.physics.bodies[body].rotation()
        };
        let before = in_hand(&sim);
        // A knock that turns it about its length.
        let spin = sim.physics.bodies[hand].rotation() * vector![0.0, 0.0, 10.0];
        sim.physics.bodies[body].set_angvel(spin, true);
        settle(&mut sim, 1.5);
        assert_eq!(sim.status().holding.as_deref(), Some(name));
        let turned = before.angle_to(&in_hand(&sim));
        assert!(turned < 0.1, "{name} turned by {turned} rad");
    }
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
fn it_drives_off_from_close_beside_a_box() {
    // The cardboard box is right behind it, and the kitchen through the doorway to its left.
    for (x, y, yaw) in [(7.0, 2.9, 0.4), (6.96, 2.96, 0.17)] {
        let mut sim = household(7, [x, y, yaw]);
        sim.go_to(7.35, 4.5, None);
        let state = run_task(&mut sim, 30.0);
        assert_eq!(state, NavState::Reached, "from {x}, {y}");
        assert_eq!(sim.status().bumps, 0, "from {x}, {y}");
    }
}

#[test]
fn it_does_not_drive_in_under_the_edge_of_a_table() {
    // Through the doorway right in front of the dining table, on to the far side of the kitchen.
    for start in [[7.54, 3.63, 1.3], [5.74, 2.58, 1.86]] {
        let mut sim = household(7, start);
        sim.go_to(6.0, 6.7, None);
        let state = run_task(&mut sim, 60.0);
        assert_eq!(state, NavState::Reached, "from {start:?}");
        assert_eq!(sim.status().bumps, 0, "from {start:?}");
    }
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

/// Fetches with four seeds at once, of which three have to pass `ok` with at most one bump (the
/// fingertips can brush the surface as they put the cube down). The physics is
/// chaotic and its floating point can differ between platforms (libm), so no one seed's run is the
/// same everywhere; of many seeds, nearly every run succeeds.
fn fetch_most(item: &str, to: [f64; 2], ok: impl Fn(&Vector<Real>) -> bool) {
    let outcomes: Vec<_> = std::thread::scope(|scope| {
        let runs: Vec<_> = (1..=4)
            .map(|seed| scope.spawn(move || (seed, fetch(seed, item, to))))
            .collect();
        runs.into_iter().map(|r| r.join().unwrap()).collect()
    });
    let passed = outcomes
        .iter()
        .filter(|(_, (stage, cube, bumps))| *stage == Stage::Done && ok(cube) && *bumps <= 1)
        .count();
    assert!(passed >= 3, "{passed} of 4 runs succeeded: {outcomes:?}");
}

#[test]
fn it_fetches_a_cube_onto_the_dining_table() {
    // From the coffee table in the living room, through the doorway, onto the table top:
    // standing on the top, near the spot asked for.
    fetch_most("red cube", [7.1, 5.4], |cube| {
        (6.4..7.8).contains(&cube.x)
            && (5.0..5.85).contains(&cube.y)
            && (cube.z - 0.765).abs() < 0.01
            && (cube.x - 7.1).hypot(cube.y - 5.4) < 0.3
    });
}

#[test]
fn it_fetches_a_cube_from_a_table_to_the_floor() {
    fetch_most("red cube", [6.0, 7.0], |cube| {
        (cube.x - 6.0).hypot(cube.y - 7.0) < 0.1 && cube.z < 0.03
    });
}

#[test]
fn it_fetches_a_cube_from_between_the_chairs() {
    // The green cube on the dining table can be reached from hardly more than one place, between
    // the chairs, which the base has to pull in to.
    fetch_most("green cube", [2.0, 3.3], |cube| {
        (cube.x - 2.0).hypot(cube.y - 3.3) < 0.1 && (cube.z - 0.445).abs() < 0.01
    });
}

#[test]
fn a_held_cube_does_not_creep_through_the_fingers() {
    let mut sim = Sim::new(Options {
        seed: 1,
        start: Some([1.75, 2.84, std::f64::consts::FRAC_PI_2]),
        ..Options::default()
    });
    settle(&mut sim, 1.0);
    let cube = sim.world.items[0].body;
    let base = sim.robot.base_pose(&sim.physics);
    let at = base.inverse_transform_point(&(*sim.physics.bodies[cube].translation()).into());
    let yaw = -std::f32::consts::FRAC_PI_2;
    assert!(sim.reach([at.x, at.y, at.z + 0.1], yaw));
    settle(&mut sim, 3.0);
    assert!(sim.reach([at.x, at.y, at.z + 0.008], yaw));
    settle(&mut sim, 1.5);
    sim.robot.set_gripper(true);
    settle(&mut sim, 1.0);
    sim.robot.set_arm_goal(arm::carry());
    settle(&mut sim, 4.0);
    let in_hand = |sim: &Sim| {
        let hand = sim.physics.bodies[sim.robot.links[4]].position();
        hand.inv_mul(sim.physics.bodies[cube].position())
    };
    let before = in_hand(&sim);
    // Jerked left and right for a minute, longer than any carry across the apartment.
    for k in 0..60 {
        sim.set_manual(0.0, if k % 2 == 0 { 1.2 } else { -1.2 });
        settle(&mut sim, 1.0);
    }
    let after = in_hand(&sim);
    let moved = (after.translation.vector - before.translation.vector).norm();
    assert!(moved < 0.003, "moved {moved} m in the hand");
    let turned = after.rotation.angle_to(&before.rotation);
    assert!(turned < 0.05, "turned {turned} rad in the hand");
}

#[test]
fn the_heading_estimate_holds_while_standing() {
    // The gyro's bias alone would turn it by 0.18 rad in a minute.
    let mut sim = Sim::new(Options::default());
    settle(&mut sim, 60.0);
    let error = (sim.truth().yaw_rad - sim.estimate_world().yaw_rad).abs();
    assert!(error < 0.02, "{error} rad");
}

#[test]
fn a_pose_the_base_cannot_take_fails() {
    // On the coffee table, with a heading to work from: not somewhere near it, and not forever.
    let mut sim = Sim::new(Options::default());
    settle(&mut sim, 0.5);
    sim.go_to(2.0, 3.6, Some(0.0));
    let state = run_task(&mut sim, 90.0);
    assert!(matches!(state, NavState::Failed { .. }), "{state:?}");
    assert_eq!(sim.status().bumps, 0);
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

fn reply(json: serde_json::Value) -> rne_robot_sim::own::Reply {
    serde_json::from_value(json).unwrap()
}

#[test]
fn an_outside_navigation_drives_on_what_the_robot_knows() {
    let mut sim = Sim::new(Options::default());
    sim.use_own(Some(&["goto", "explore"])).unwrap();
    sim.go_to(2.9, 1.2, None);
    let goal = sim.to_map(2.9, 1.2);
    let mut maps = 0;
    let mut done = false;
    for frame in 0..100 {
        for _ in 0..sim.steps_to_scan() {
            sim.step();
        }
        let (info, bytes) = sim.own_frame().unwrap();
        let info: serde_json::Value = serde_json::from_str(&info).unwrap();
        // The arrays are what the JSON says, to the byte.
        let mut size = 0;
        for a in info["arrays"].as_array().unwrap() {
            let n: u64 = a["shape"]
                .as_array()
                .unwrap()
                .iter()
                .map(|n| n.as_u64().unwrap())
                .product();
            size += n * if a["dtype"] == "<f4" { 4 } else { 1 };
            maps += (a["name"] == "map") as u32;
        }
        assert_eq!(size, bytes.len() as u64, "frame {frame}: {info}");
        assert!(!info.to_string().contains("truth"));
        if done {
            // Over: nothing it still answers moves the robot.
            assert_eq!(info["task"], "idle");
            sim.own_reply(reply(
                serde_json::json!({"command": [0.5, 0.0], "pose": info["slam_pose"]}),
            ))
            .unwrap();
            continue;
        }
        assert_eq!(info["task"], "goto");
        // Turn to the goal, then drive to it.
        let at: [f64; 3] = serde_json::from_value(info["slam_pose"].clone()).unwrap();
        let (dx, dy) = (goal[0] - at[0], goal[1] - at[1]);
        let turn = (dy.atan2(dx) - at[2]).sin();
        done = dx.hypot(dy) < 0.1;
        let v = if turn.abs() < 0.2 { 0.4 } else { 0.0 };
        sim.own_reply(reply(serde_json::json!({
            "command": [v, 2.0 * turn], "status": if done { "done" } else { "driving" },
            "path": [[at[0], at[1]], goal], "pose": at,
        })))
        .unwrap();
    }
    let s = sim.status();
    let trial = s.trial.unwrap();
    assert!(done && trial.own && trial.outcome == "done", "{trial:?}");
    assert_eq!(s.nav, NavState::Reached);
    assert!(trial.error_m.unwrap() < 0.2, "{trial:?}");
    assert!(
        (1.2..1.8).contains(&trial.distance_m) && trial.bumps == 0,
        "{trial:?}"
    );
    assert!(s.own_error_m.unwrap() < 0.1);
    // Two a second at most, and the first at once.
    assert!((2..=20).contains(&maps), "{maps} maps");
    // Given back, the built-in navigation takes the next goal.
    sim.use_own(None).unwrap();
    sim.go_to(1.6, 1.4, None);
    assert_eq!(run_task(&mut sim, 60.0), NavState::Reached);
    let trial = sim.status().trial.unwrap();
    assert!(!trial.own && trial.outcome == "done", "{trial:?}");
}

#[test]
fn answers_that_cannot_be_used_are_refused() {
    let mut sim = Sim::new(Options::default());
    sim.use_own(Some(&["goto", "explore"])).unwrap();
    sim.explore();
    let mut say = |json| sim.own_reply(reply(json));
    assert!(say(serde_json::json!({"status": "lost"})).is_err());
    let long = vec![[0.0, 0.0]; 3000];
    assert!(say(serde_json::json!({ "path": long })).is_err());
    // It takes no task for the arm, so the arm is not its to move.
    assert!(say(serde_json::json!({"gripper": "close"})).is_err());
    // Faster than the base goes is as fast as it goes.
    say(serde_json::json!({"command": [9.0, -9.0]})).unwrap();
    assert_eq!(sim.own.as_ref().unwrap().command, (0.5, -1.2));
    sim.own_reply(reply(
        serde_json::json!({"status": "failed", "reason": "no way"}),
    ))
    .unwrap();
    let s = sim.status();
    assert_eq!(s.task, "explore");
    assert_eq!(
        s.nav,
        NavState::Failed {
            reason: "no way".into()
        }
    );
    assert_eq!(s.trial.unwrap().outcome, "failed");
}

#[test]
fn people_walk_clear_of_the_furniture_and_stop_for_the_robot() {
    use rne_robot_sim::physics::ENV;
    // In the middle of a route, where most of them come by.
    let places = [
        (Place::Apartment, [3.4, 3.4, 0.3]),
        (Place::Office, [7.0, 5.0, 0.3]),
    ];
    for (seed, (place, start)) in (1..=2).flat_map(|seed| places.map(|p| (seed, p))) {
        let mut sim = Sim::new(Options {
            seed,
            place,
            people: 3,
            start: Some(start),
            ..Options::default()
        });
        let mut walked = [0.0; 3];
        let mut at = sim.people.positions();
        assert_eq!(at.len(), 3);
        let mut seen = 0;
        for step in 0..200 * 90 {
            sim.step();
            let now = sim.people.positions();
            for k in 0..3 {
                walked[k] += (now[k][0] - at[k][0]).hypot(now[k][1] - at[k][1]);
            }
            at = now;
            if step % 20 != 0 {
                continue;
            }
            for (_, body) in sim.physics.bodies.iter().filter(|(_, b)| b.is_kinematic()) {
                for &c in body.colliders() {
                    let c = &sim.physics.colliders[c];
                    let mut hit = false;
                    sim.physics.query.intersections_with_shape(
                        &sim.physics.bodies,
                        &sim.physics.colliders,
                        c.position(),
                        c.shape(),
                        QueryFilter::new().groups(InteractionGroups::new(Group::ALL, ENV)),
                        |other| {
                            // The soles are 2 cm above the floor.
                            hit |= sim.physics.colliders[other].position().translation.z > 0.0;
                            true
                        },
                    );
                    assert!(!hit, "{place:?}, seed {seed}: someone walks through {at:?}");
                }
            }
            for p in sim.lidar_points.chunks(3) {
                seen += at
                    .iter()
                    .any(|q| (q[0] - p[0] as f64).hypot(q[1] - p[1] as f64) < 0.35)
                    as usize;
            }
        }
        assert!(
            walked.iter().all(|&m| m > 10.0),
            "{place:?}, seed {seed}: {walked:?}"
        );
        assert!(seen > 500, "seed {seed}: the LiDAR saw {seen} points");
        assert_eq!(sim.status().person_bumps, 0, "seed {seed}");
        let t = sim.truth();
        assert!(
            (t.x_m - start[0]).hypot(t.y_m - start[1]) < 0.01,
            "seed {seed}"
        );
    }
}

#[test]
fn driving_into_someone_counts() {
    let mut sim = Sim::new(Options {
        people: 1,
        ..Options::default()
    });
    // Straight at them, wherever they are, until contact.
    for _ in 0..200 * 120 {
        let (t, p) = (sim.truth(), sim.people.positions()[0]);
        let off = (p[1] - t.y_m).atan2(p[0] - t.x_m) - t.yaw_rad;
        let off = off.sin().atan2(off.cos());
        let clear = p[0] < 4.5 && p[1] < 3.0;
        sim.set_manual(if clear && off.abs() < 0.5 { 0.5 } else { 0.0 }, 2.0 * off);
        sim.step();
        if sim.person_bumps > 0 {
            assert_eq!(sim.bumps, 0);
            return;
        }
    }
    panic!("never met");
}

#[test]
fn it_gets_past_people_to_another_room() {
    let reached = (1..=3)
        .filter(|&seed| {
            let mut sim = Sim::new(Options {
                seed,
                people: 3,
                ..Options::default()
            });
            settle(&mut sim, 1.0);
            sim.go_to(8.0, 2.5, None);
            let state = run_task(&mut sim, 90.0);
            let s = sim.status();
            assert_eq!(s.person_bumps + s.bumps, 0, "seed {seed}");
            state == NavState::Reached && s.trial.unwrap().error_m.unwrap() < 0.25
        })
        .count();
    assert!(reached >= 2, "{reached} of 3");
}

#[test]
fn in_the_office_it_waits_for_people_rather_than_go_far_round() {
    // To the cubicle at the other end of the corridor, along which two of the three walk.
    let reached = std::thread::scope(|scope| {
        let runs = [41, 42, 44, 45, 101, 102].map(|seed| {
            scope.spawn(move || {
                let mut sim = Sim::new(Options {
                    seed,
                    place: Place::Office,
                    people: 3,
                    start: Some([12.25, 3.4, 1.57]),
                    ..Options::default()
                });
                settle(&mut sim, 1.0);
                sim.go_to(1.3, 7.2, None);
                let (mut at, mut fastest) = (sim.truth(), 0.0f64);
                while sim.autonomy.state != NavState::Reached && sim.time_s() < 120.0 {
                    sim.step();
                    let now = sim.truth();
                    fastest = fastest.max((now.x_m - at.x_m).hypot(now.y_m - at.y_m) * 200.0);
                    at = now;
                }
                // Nobody kicks it away.
                assert!(fastest < 1.5, "seed {seed}: {fastest} m/s");
                (at.x_m - 1.3).hypot(at.y_m - 7.2) < 0.25
            })
        });
        runs.map(|run| run.join().unwrap() as usize)
            .iter()
            .sum::<usize>()
    });
    assert!(reached >= 5, "{reached} of 6");
}

#[test]
fn in_the_office_it_gets_through_the_passage_to_the_store() {
    // The way there goes by the break room, which is a dead end, or straight up the passage.
    let mut sim = Sim::new(Options {
        place: Place::Office,
        ..Options::default()
    });
    settle(&mut sim, 1.0);
    let t = sim.truth();
    assert!((t.x_m - 1.0).hypot(t.y_m - 5.0) < 0.01, "{t:?}");
    sim.go_to(9.1, 6.4, None);
    assert_eq!(run_task(&mut sim, 120.0), NavState::Reached);
    let s = sim.status();
    assert!(s.trial.unwrap().error_m.unwrap() < 0.25);
    assert!(s.slam_error_m < 0.2, "{}", s.slam_error_m);
    assert_eq!(s.bumps, 0);
}

#[test]
fn an_outside_program_picks_up_a_cube() {
    // In front of the coffee table, as in the_gripper_holds_a_cube_by_friction.
    let mut sim = Sim::new(Options {
        start: Some([1.75, 2.74, std::f64::consts::FRAC_PI_2]),
        ..Options::default()
    });
    assert!(sim.use_own(Some(&["juggle"])).is_err());
    sim.use_own(Some(&["pick"])).unwrap();
    // What it does not take stays with the built-in programs.
    let there = sim.start;
    sim.go_to(there.x_m, there.y_m, None);
    assert!(!sim.status().trial.unwrap().own);
    let item = sim.perception.index("red cube").unwrap();
    sim.start_job(Job::Pick { item });
    let info = sim.own_info();
    assert_eq!(info["items"][item]["name"], "red cube");
    let ask = |sim: &mut Sim, answer: serde_json::Value, frames: usize| {
        let mut last = None;
        for _ in 0..frames {
            for _ in 0..sim.steps_to_scan() {
                sim.step();
            }
            let (info, bytes) = sim.own_frame().unwrap();
            let info: serde_json::Value = serde_json::from_str(&info).unwrap();
            assert!(info["arm"]["joints"].is_array(), "{info}");
            sim.own_reply(reply(answer.clone())).unwrap();
            last = Some((info, bytes));
        }
        last.unwrap()
    };
    // The driving is left to the built-in navigation: up to the table.
    let up = serde_json::json!({"drive_to": [0.1, 0.0, 0.0], "gripper": "open", "note": "driving"});
    let (info, _) = ask(&mut sim, up, 60);
    assert_eq!(
        (&info["task"], &info["item"]),
        (&"pick".into(), &"red cube".into())
    );
    assert_eq!(info["drive"]["state"], "done", "{info}");
    let job = sim.status().job.unwrap();
    assert_eq!(
        job.stage,
        Stage::Own {
            note: "driving".into()
        }
    );
    // Out of reach is said so, and leaves the arm where it is.
    let before = sim.robot.arm_goal();
    let (info, _) = ask(&mut sim, serde_json::json!({"hand": [2.0, 0.0, 0.5]}), 2);
    assert_eq!(info["arm"]["reachable"], false);
    assert_eq!(sim.robot.arm_goal(), before);
    // The cube is about half a metre ahead: a look from above finds it in the hand's image.
    let above = |x: f64, y: f64, z: f64| serde_json::json!({"hand": [x, y, z, 0.0]});
    ask(&mut sim, above(0.5, 0.0, 0.62), 40);
    let (mut info, mut bytes) = ask(&mut sim, above(0.5, 0.0, 0.62), 1);
    if info["arrays"]
        .as_array()
        .unwrap()
        .iter()
        .all(|a| a["name"] != "hand")
    {
        (info, bytes) = ask(&mut sim, above(0.5, 0.0, 0.62), 1);
    }
    let mut arrays = std::collections::HashMap::new();
    let mut at = 0;
    for a in info["arrays"].as_array().unwrap() {
        let n: u64 = (a["shape"].as_array().unwrap().iter())
            .map(|n| n.as_u64().unwrap())
            .product();
        let n = n as usize * if a["dtype"] == "<f4" { 4 } else { 1 };
        arrays.insert(a["name"].as_str().unwrap().to_string(), &bytes[at..at + n]);
        at += n;
    }
    assert_eq!(at, bytes.len());
    let mut top = Vec::new();
    assert_eq!(arrays["hand_rgb"].len(), 3 * arrays["hand_label"].len());
    for (p, &label) in arrays["hand"].chunks(12).zip(arrays["hand_label"]) {
        let v = |i: usize| f32::from_le_bytes(p[4 * i..4 * i + 4].try_into().unwrap()) as f64;
        if label as usize == item + 1 && v(2) > 0.46 {
            top.push([v(0), v(1)]);
        }
    }
    assert!(top.len() > 20, "{} pixels", top.len());
    let mean = |i: usize| top.iter().map(|p| p[i]).sum::<f64>() / top.len() as f64;
    let (x, y) = (mean(0), mean(1));
    ask(&mut sim, above(x, y, 0.453), 25);
    let mut close = above(x, y, 0.453);
    close["gripper"] = "close".into();
    ask(&mut sim, close, 10);
    let (info, _) = ask(&mut sim, above(x, y, 0.7), 20);
    let gap = info["gripper"]["gap_m"].as_f64().unwrap();
    assert!((0.03..0.075).contains(&gap), "{gap}");
    assert_eq!(sim.held_item(), Some("red cube"));
    // Said to be done, it is over; moving the arm by hand is again the page's.
    sim.own_reply(reply(serde_json::json!({"status": "done"})))
        .unwrap();
    assert_eq!(sim.status().job.unwrap().stage, Stage::Done);
    assert_eq!(sim.status().bumps, 0);
    sim.set_gripper(false);
    assert!(sim.status().job.is_none());
}

/// Fetches `item` to world point `at` in a new simulation; how far from it the cube ends, and its
/// height.
fn fetch_off(options: Options, item: &str, at: [f64; 2], limit_s: f64) -> (f64, f64) {
    let mut sim = Sim::new(options);
    settle(&mut sim, 1.0);
    let k = sim.perception.index(item).unwrap();
    let place = sim.to_map(at[0], at[1]);
    sim.start_job(Job::Fetch { item: k, at: place });
    while !sim.manip.as_ref().unwrap().finished() && sim.time_s() < limit_s {
        settle(&mut sim, 0.5);
    }
    assert_eq!(sim.status().job.unwrap().stage, Stage::Done);
    assert_eq!(sim.status().bumps, 0);
    let p = sim.physics.bodies[sim.world.items[k].body].translation();
    let off = (p.x as f64 - at[0]).hypot(p.y as f64 - at[1]);
    (off, p.z as f64)
}

#[test]
fn a_cube_goes_near_its_place_on_a_desk_seen_only_in_part() {
    // The chair hides some of the desk's top, and only from beside the chair does the arm reach.
    let options = Options {
        seed: 2,
        place: rne_robot_sim::world::Place::Office,
        start: Some([4.6, 3.4, -1.57]),
        ..Options::default()
    };
    let (off, z) = fetch_off(options, "yellow cube", [1.6, 0.68], 180.0);
    assert!(off < 0.12 && (z - 0.765).abs() < 0.02, "{off} {z}");
}

#[test]
fn a_place_people_walked_through_is_found_free_again() {
    let options = Options {
        seed: 3,
        people: 3,
        start: Some([1.4, 1.2, 0.3]),
        ..Options::default()
    };
    let (off, z) = fetch_off(options, "red cube", [8.0, 2.5], 180.0);
    assert!(off < 0.12 && z < 0.03, "{off} {z}");
}

fn household(seed: u64, start: [f64; 3]) -> Sim {
    let mut sim = Sim::new(Options {
        seed,
        things: Things::Household,
        start: Some(start),
        ..Options::default()
    });
    settle(&mut sim, 1.0);
    sim
}

/// Where the thing called `name` really is.
fn thing_at(sim: &Sim, name: &str) -> Vector<Real> {
    let k = sim.perception.index(name).unwrap();
    *sim.physics.bodies[sim.world.items[k].body].translation()
}

#[test]
fn it_takes_nothing_for_what_it_is_not() {
    for (things, least) in [(Things::Household, 3), (Things::Cubes, 1)] {
        let mut sim = Sim::new(Options {
            things,
            ..Options::default()
        });
        sim.set_task(Task::Explore);
        let kinds = sim.perception.kinds.len();
        let mut found = vec![false; kinds];
        while sim.time_s() < 80.0 {
            settle(&mut sim, 0.2);
            for (k, found) in found.iter_mut().enumerate() {
                let Some(seen) = sim.perception.memory[k] else {
                    continue;
                };
                let name = sim.perception.kinds[k].name.clone();
                let p = thing_at(&sim, &name);
                let at = sim.to_map(p.x as f64, p.y as f64);
                let off = (seen.x_m - at[0]).hypot(seen.y_m - at[1]);
                assert!(off < 0.25, "{name} {off} m off at {} s", sim.time_s());
                *found = true;
            }
        }
        let n = found.iter().filter(|f| **f).count();
        assert!(n >= least, "{things:?}: {n} found");
    }
}

/// Picks up `name`; whether it is held well above where it stood, and nothing is crushed.
fn takes(sim: &mut Sim, name: &str, limit_s: f64) -> bool {
    let item = sim.perception.index(name).unwrap();
    let before = thing_at(sim, name);
    sim.start_job(Job::Pick { item });
    while !sim.manip.as_ref().unwrap().finished() && sim.time_s() < limit_s {
        settle(sim, 0.5);
    }
    settle(sim, 1.0);
    let s = sim.status();
    println!(
        "{name}: {:?} after {:.0} s, {:.0} N",
        s.job.unwrap().stage,
        s.time_s,
        s.grip_force_n
    );
    sim.held_item() == Some(name) && thing_at(sim, name).z > before.z + 0.05 && s.crushed.is_empty()
}

#[test]
fn it_takes_things_it_does_not_know_the_size_of_without_crushing_them() {
    // Sizes and places are other ones for every seed.
    let near = [1.4, 1.2, 0.3];
    let runs = [
        ("can", near),
        ("paper cup", near),
        ("sponge", near),
        ("ball", near),
        ("banana", [8.0, 2.8, std::f64::consts::PI]),
    ];
    let taken = std::thread::scope(|scope| {
        let runs: Vec<_> = (runs.iter())
            .flat_map(|&run| [51, 52].map(|seed| (run, seed)))
            .map(|((name, start), seed)| {
                scope.spawn(move || takes(&mut household(seed, start), name, 120.0))
            })
            .collect();
        (runs.into_iter())
            .map(|run| run.join().unwrap() as usize)
            .sum::<usize>()
    });
    assert!(taken >= 9, "{taken} of 10");
}

#[test]
fn it_takes_a_bottle_from_the_side() {
    let level = std::thread::scope(|scope| {
        let runs = [51, 52, 53].map(|seed| {
            scope.spawn(move || {
                let mut sim = household(seed, [6.0, 6.4, -1.57]);
                takes(&mut sim, "bottle", 240.0) && sim.manip.as_ref().unwrap().is_level()
            })
        });
        runs.map(|run| run.join().unwrap() as usize)
            .iter()
            .sum::<usize>()
    });
    assert!(level >= 2, "{level} of 3");
}

#[test]
fn it_pushes_a_box_round_whose_narrow_side_it_cannot_get_to() {
    // The box points its narrow sides at the wall behind the desk, and over the desk. It is told
    // where the box is: whether it makes it out from 2 m away at once, or searches the other rooms
    // first, turns on the last digits. So does one push in some; hence one of the four may fail.
    let start = [7.0, 2.7, 0.4];
    let took = std::thread::scope(|scope| {
        let runs = [(7, 0.0), (7, 0.01), (8, 0.0), (8, 0.01)].map(|(seed, dx)| {
            scope.spawn(move || {
                let [x, y, yaw] = [start[0] + dx, start[1], start[2]];
                let mut sim = household(seed, [x, y, yaw]);
                let item = sim.perception.index("snack box").unwrap();
                let at = thing_at(&sim, "snack box");
                // The map's frame is where the robot started.
                let (east, north) = (at.x as f64 - x, at.y as f64 - y);
                let (s, c) = yaw.sin_cos();
                let (time_s, top_m) = (sim.time_s(), at.z as f64 + 0.075);
                sim.perception.put(
                    item,
                    c * east + s * north,
                    c * north - s * east,
                    top_m,
                    time_s,
                );
                takes(&mut sim, "snack box", 240.0)
            })
        });
        runs.map(|run| run.join().unwrap())
    });
    assert!(took.iter().filter(|took| **took).count() >= 3, "{took:?}");
}

#[test]
fn it_does_not_tip_a_box_over_that_it_goes_to_look_at() {
    // From where it starts it sees no more than the lower part of the box at first.
    std::thread::scope(|scope| {
        for seed in [166, 278] {
            scope.spawn(move || {
                let mut sim = Sim::new(Options {
                    seed,
                    things: Things::Household,
                    start: Some([8.0, 2.8, 0.0]),
                    ..Options::default()
                });
                let item = sim.perception.index("snack box").unwrap();
                let body = sim.world.items[item].body;
                sim.start_job(Job::Pick { item });
                while sim.held_item().is_none() {
                    // It takes 35 to 200 s, depending on the last digits, which differ from machine to machine.
                    assert!(sim.time_s() < 300.0, "seed {seed}: not taken");
                    settle(&mut sim, 0.1);
                    // In the hand it may turn a little.
                    let up = sim.physics.bodies[body].rotation() * Vector::z();
                    let at = sim.time_s();
                    assert!(up.z > 0.8, "seed {seed}: tipped over at {at:.0} s");
                }
            });
        }
    });
}

#[test]
fn it_takes_a_box_from_a_desk_it_starts_beside() {
    // In the first run it sees the desk's edge right below the box, in the second it has to push the
    // box round.
    std::thread::scope(|scope| {
        for seed in [98, 150] {
            scope.spawn(move || {
                let mut sim = Sim::new(Options {
                    seed,
                    things: Things::Household,
                    start: Some([8.0, 2.8, 0.0]),
                    ..Options::default()
                });
                let item = sim.perception.index("snack box").unwrap();
                sim.start_job(Job::Pick { item });
                while sim.held_item().is_none() {
                    assert!(sim.time_s() < 200.0, "seed {seed}: not taken");
                    settle(&mut sim, 0.1);
                }
            });
        }
    });
}

#[test]
fn it_takes_a_ball_from_under_a_desk() {
    // All that the map has there is the desk above it, which is not how high the ball is.
    let mut sim = Sim::new(Options {
        seed: 6,
        things: Things::Household,
        place: Place::Office,
        start: Some([4.6, 3.4, -std::f64::consts::FRAC_PI_2]),
        ..Options::default()
    });
    settle(&mut sim, 1.0);
    assert!(takes(&mut sim, "ball", 60.0));
}

/// What a depth camera that looks elsewhere would see at `points` (base frame).
fn seen_at(points: Vec<[f32; 3]>) -> Depth {
    let n = points.len();
    Depth {
        base_points: points,
        hit: vec![true; n],
        colors: vec![0; n],
        labels: vec![0; n],
        ranges: vec![1.0; n],
        world_points: Vec::new(),
        origin: [0.0; 3],
        camera: Isometry::translation(-100.0, 0.0, 0.0),
        size: [n, 1],
        tan: [0.01, 0.01],
    }
}

#[test]
fn a_speck_of_noise_goes_off_the_map_where_the_floor_is_seen() {
    // Points further up than the floor's noise usually goes closed a doorway for good.
    let mut sim = household(7, [7.0, 2.7, 0.4]);
    sim.autonomy = Autonomy::new(20.0);
    let map = &mut sim.autonomy;
    let floor = -BASE_Z;
    let (speck, table) = ([1.0, 0.0], [1.5, 0.5]);
    let on = |at: [f32; 2], height: f32| [at[0], at[1], floor + height];
    let highest =
        |map: &Autonomy, at: [f32; 2]| map.height_map().max_near(at[0] as f64, at[1] as f64, 0.1);
    map.on_depth(&seen_at(vec![on(speck, 0.064), on(table, 0.74)]));
    assert!(highest(map, speck) > 0.06);
    for _ in 0..5 {
        map.on_depth(&seen_at(vec![on(speck, 0.0), on(table, 0.0)]));
    }
    assert_eq!(highest(map, speck), 0.0);
    // The floor under a table does not clear its top.
    assert!(highest(map, table) > 0.73);
}

#[test]
fn it_takes_a_cup_from_a_desk_that_the_map_has_too_high() {
    // It is 0.74 m high. The map keeps the highest of many noisy points, and the arm passes no more
    // than 1 to 2 cm above the desk.
    std::thread::scope(|scope| {
        for seed in [1, 3, 8, 22] {
            scope.spawn(move || {
                let mut sim = Sim::new(Options {
                    seed,
                    things: Things::Household,
                    place: Place::Office,
                    start: Some([1.7, 3.3, -std::f64::consts::FRAC_PI_2]),
                    ..Options::default()
                });
                let item = sim.perception.index("paper cup").unwrap();
                sim.start_job(Job::Pick { item });
                while sim.held_item().is_none() {
                    assert!(sim.time_s() < 200.0, "seed {seed}: not taken");
                    settle(&mut sim, 0.1);
                    let base = sim.truth();
                    let top = (0..29).flat_map(|i| (0..13).map(move |k| (i, k)));
                    let top = top.map(|(i, k)| {
                        let (x, y) = (1.05 + 0.05 * i as f64, 0.15 + 0.05 * k as f64);
                        let p = base.inverse_transform_point(Vec3::new(x, y, 0.0));
                        [p.x as f32, p.y as f32, 0.77 - BASE_Z]
                    });
                    let high = seen_at(top.collect());
                    sim.autonomy.on_depth(&high);
                }
                println!("seed {seed}: taken at {:.0} s", sim.time_s());
            });
        }
    });
}

#[test]
fn it_finds_a_cup_that_it_long_saw_before_a_wall_of_the_same_colour() {
    // From where it starts the cup is a few grey pixels before a grey wall, as if a part of it.
    std::thread::scope(|scope| {
        for seed in [61, 67] {
            scope.spawn(move || {
                let mut sim = Sim::new(Options {
                    seed,
                    things: Things::Household,
                    place: Place::Office,
                    start: Some([1.7, 3.3, -1.57]),
                    ..Options::default()
                });
                assert!(takes(&mut sim, "paper cup", 150.0), "seed {seed}");
            });
        }
    });
}

#[test]
fn it_goes_to_the_narrow_side_of_a_box_at_once() {
    // Before it sets off, the hand camera sees which way the box points. Where it can stand before a
    // narrow side it goes there; before it used what it saw, it had to go on from the first place, or
    // push the box round, in 18 of these 24 runs.
    let again = |seed: u64| {
        let mut sim = household(seed, [8.0, 2.8, 0.0]);
        let item = sim.perception.index("snack box").unwrap();
        sim.start_job(Job::Pick { item });
        while sim.held_item().is_none() {
            assert!(sim.time_s() < 90.0, "seed {seed}: not taken");
            let manip = sim.manip.as_ref().unwrap();
            if manip.attempts > 0 {
                println!("seed {seed}: {}", manip.why);
                return true;
            }
            settle(&mut sim, 0.1);
        }
        false
    };
    let again: usize = std::thread::scope(|scope| {
        let runs = [0, 1, 2, 3].map(|k| {
            let seeds = (57..=80).filter(move |seed| seed % 4 == k);
            scope.spawn(move || seeds.filter(|&seed| again(seed)).count())
        });
        runs.map(|run| run.join().unwrap()).iter().sum()
    });
    assert!(again <= 12, "{again} of 24 had to go on");
}

#[test]
fn it_pushes_a_box_round_rather_than_going_round_it() {
    // One push turns the box far enough to take it from there. When it went round the desk first, and
    // pushed no further than 5 cm, only 3 of the 12 runs took less than 38 s.
    let took_s = |seed: u64| {
        let mut sim = household(seed, [8.1, 3.3, 0.2]);
        let item = sim.perception.index("snack box").unwrap();
        let body = &mut sim.physics.bodies[sim.world.items[item].body];
        let at = vector![9.03, 3.45, body.translation().z];
        let turned = Isometry::rotation(Vector::z() * 155_f32.to_radians());
        body.set_position(Isometry::from(at) * turned, true);
        settle(&mut sim, 1.0);
        sim.start_job(Job::Pick { item });
        while sim.held_item().is_none() && sim.time_s() < 100.0 {
            settle(&mut sim, 0.1);
        }
        sim.time_s()
    };
    let took_s: Vec<f64> = std::thread::scope(|scope| {
        let runs = [0, 1, 2, 3].map(|k| {
            let seeds = (1..=12).filter(move |seed| seed % 4 == k);
            scope.spawn(move || seeds.map(took_s).collect::<Vec<_>>())
        });
        runs.into_iter()
            .flat_map(|run| run.join().unwrap())
            .collect()
    });
    println!("taken after {took_s:.0?} s");
    let soon = took_s.iter().filter(|&&s| s < 38.0).count();
    assert!(soon >= 9, "{soon} of 12: {took_s:.0?}");
}

#[test]
fn it_does_not_set_off_for_where_it_cannot_pull_in() {
    // At the narrow margin, places counted that the base then stopped short of: it did so in 11 of
    // these 16 runs.
    const RUNS: [(u64, [f64; 3]); 16] = {
        let (a, b) = ([8.0, 2.8, 0.0], [6.4, 3.0, 0.0]);
        let (c, d) = ([9.3, 2.5, 1.57], [8.1, 3.3, 0.2]);
        [
            (9, a),
            (11, d),
            (17, b),
            (21, a),
            (21, d),
            (24, b),
            (24, c),
            (24, d),
            (26, b),
            (26, d),
            (27, b),
            (27, d),
            (31, a),
            (55, a),
            (60, b),
            (60, c),
        ]
    };
    let short = |(seed, start): (u64, [f64; 3])| {
        let mut sim = household(seed, start);
        let item = sim.perception.index("snack box").unwrap();
        sim.start_job(Job::Pick { item });
        let mut short = false;
        while sim.held_item().is_none() {
            assert!(sim.time_s() < 200.0, "seed {seed}: not taken");
            settle(&mut sim, 0.1);
            short |= sim.manip.as_ref().unwrap().why.contains("close enough");
        }
        if short {
            println!("seed {seed} from {start:?}: stopped short");
        }
        short
    };
    let short: usize = std::thread::scope(|scope| {
        let runs = [0, 1, 2, 3].map(|k| {
            let runs = RUNS.into_iter().skip(k).step_by(4);
            scope.spawn(move || runs.filter(|&run| short(run)).count())
        });
        runs.map(|run| run.join().unwrap()).iter().sum()
    });
    assert!(short <= 3, "{short} of 16 stopped short");
}

#[test]
fn it_does_not_push_a_box_over_on_a_desk_too_high_on_the_map() {
    // The box's narrow sides are out of reach, and the map has the desk 2.5 cm too high around it. It
    // measures how high the desk is, and pushes it low down. A push may go wrong; when it went by the
    // map, it pushed it 6.5 cm above the desk, and further in from its end 6 of the 20 boxes fell over.
    let fell = |seed: u64| {
        let mut sim = household(seed, [8.0, 2.8, 0.0]);
        let item = sim.perception.index("snack box").unwrap();
        let handle = sim.world.items[item].body;
        let body = &mut sim.physics.bodies[handle];
        let at = vector![9.03, 3.45, body.translation().z];
        let turned = Isometry::rotation(Vector::z() * 150_f32.to_radians());
        body.set_position(Isometry::from(at) * turned, true);
        settle(&mut sim, 0.5);
        sim.start_job(Job::Pick { item });
        while sim.held_item().is_none() && sim.time_s() < 40.0 {
            let base = sim.truth();
            let high = (0..13).flat_map(|i| (0..13).map(move |k| (i, k)));
            let high = high.map(|(i, k)| {
                let (x, y) = (0.05 * i as f64 - 0.3, 0.05 * k as f64 - 0.3);
                let p = Vec3::new(at.x as f64 + x, at.y as f64 + y, 0.0);
                let p = base.inverse_transform_point(p);
                [p.x as f32, p.y as f32, 0.745 - BASE_Z]
            });
            let high = seen_at(high.collect());
            sim.autonomy.on_depth(&high);
            settle(&mut sim, 0.1);
            let up = sim.physics.bodies[handle].rotation() * Vector::z();
            if up.z < 0.8 {
                println!("seed {seed}: over at {:.0} s", sim.time_s());
                return true;
            }
        }
        false
    };
    let fallen: usize = std::thread::scope(|scope| {
        let runs = [0, 1, 2, 3].map(|k| {
            let seeds = (1..=20).filter(move |seed| seed % 4 == k);
            scope.spawn(move || seeds.filter(|&seed| fell(seed)).count())
        });
        runs.map(|run| run.join().unwrap()).iter().sum()
    });
    assert!(fallen <= 2, "{fallen} of 20 fell over");
}

#[test]
fn it_stands_where_it_means_to_to_take_a_cup_from_a_desk() {
    // From there the arm passes about a centimetre above the desk's edge; from 3 cm short of it, it
    // does not. Nor does it reach the cup, 1 to 2 cm further off than it looks from afar, from every
    // place that seems to do. It may have to look for another place now and then; when it stopped
    // short, it did in 18 of these 32 runs, and with places that just seemed to do, in 7.
    let again = |seed: u64| {
        let mut sim = Sim::new(Options {
            seed,
            things: Things::Household,
            place: Place::Office,
            start: Some([1.7, 3.3, -1.57]),
            ..Options::default()
        });
        let item = sim.perception.index("paper cup").unwrap();
        sim.start_job(Job::Pick { item });
        while sim.held_item().is_none() {
            assert!(sim.time_s() < 150.0, "seed {seed}: not taken");
            let manip = sim.manip.as_ref().unwrap();
            if manip.attempts > 0 {
                println!("seed {seed}: {}", manip.why);
                return true;
            }
            settle(&mut sim, 0.1);
        }
        false
    };
    let again: usize = std::thread::scope(|scope| {
        let runs = [0, 1, 2, 3].map(|k| {
            let seeds = (65..=96).filter(move |seed| seed % 4 == k);
            scope.spawn(move || seeds.filter(|&seed| again(seed)).count())
        });
        runs.map(|run| run.join().unwrap()).iter().sum()
    });
    assert!(again <= 3, "{again} of 32 had to try again");
}

/// Lays the thing called `name` on the open floor of the living room, its axis level and turned by
/// `yaw`, moving on at `speed` across it.
fn lay_down(sim: &mut Sim, name: &str, yaw: f32, speed: f32) {
    let k = sim.perception.index(name).unwrap();
    let body = &mut sim.physics.bodies[sim.world.items[k].body];
    let turned = Isometry::rotation(Vector::z() * yaw);
    let lying = Isometry::rotation(Vector::x() * std::f32::consts::FRAC_PI_2);
    let at = Isometry::translation(3.3, 1.2, 0.045);
    body.set_position(at * turned * lying, true);
    body.set_linvel(turned * vector![speed, 0.0, 0.0], true);
    body.set_angvel(turned * vector![0.0, speed / 0.032, 0.0], true);
}

const CYLINDERS: [&str; 4] = ["can", "bottle", "cup", "paper cup"];

#[test]
fn round_things_do_not_roll_off_by_themselves() {
    for name in CYLINDERS {
        for (speed, most_m) in [(0.0, 0.01), (0.3, 0.25)] {
            let mut sim = household(1, [8.0, 2.8, 0.0]);
            lay_down(&mut sim, name, 0.5, speed);
            let from = thing_at(&sim, name);
            settle(&mut sim, 5.0);
            let stopped = thing_at(&sim, name);
            let off = (stopped - from).xy().norm();
            assert!(off < most_m, "{name} at {speed} m/s: {off} m");
            // Pushed, it rolls some way first.
            assert!(speed == 0.0 || off > 0.03, "{name}: {off} m");
            settle(&mut sim, 5.0);
            assert!((thing_at(&sim, name) - stopped).norm() < 0.002, "{name}");
        }
    }
}

#[test]
fn it_picks_up_round_things_that_lie_on_the_floor() {
    let took = std::thread::scope(|scope| {
        let runs = CYLINDERS.map(|name| {
            scope.spawn(move || {
                let mut sim = household(1, [1.4, 1.2, 0.3]);
                lay_down(&mut sim, name, 2.4, 0.0);
                takes(&mut sim, name, 120.0)
            })
        });
        runs.map(|run| run.join().unwrap())
    });
    assert!(took.iter().all(|took| *took), "{took:?}");
}

#[test]
fn it_does_not_knock_a_box_away_that_it_goes_to_take() {
    // Coming to push it round, the hand ran into the near end of the box and shoved it out of reach
    // (seeds 24, 75, 120 and 178); seen only at its foot, the box was knocked over from above (9).
    let took = std::thread::scope(|scope| {
        let runs = [9, 24, 75, 120, 178].map(|seed| {
            scope.spawn(move || takes(&mut household(seed, [8.0, 2.8, 0.0]), "snack box", 200.0))
        });
        runs.map(|run| run.join().unwrap())
    });
    // Whether one gets there in time turns on the last digits.
    assert!(took.iter().filter(|took| **took).count() >= 4, "{took:?}");
}

#[test]
fn it_finds_a_box_on_a_desk_two_metres_ahead_at_once() {
    for seed in [1, 2, 3, 7] {
        let mut sim = household(seed, [7.0, 2.9, 0.4]);
        let item = sim.perception.index("snack box").unwrap();
        sim.start_job(Job::Pick { item });
        while sim.perception.memory[item].is_none() && sim.time_s() < 10.0 {
            sim.step();
        }
        // The map's frame is where the robot started.
        let seen = sim.perception.memory[item].expect("the box is in view");
        let at = thing_at(&sim, "snack box");
        let (s, c) = 0.4f64.sin_cos();
        let off = [
            7.0 + c * seen.x_m - s * seen.y_m - f64::from(at.x),
            2.9 + s * seen.x_m + c * seen.y_m - f64::from(at.y),
        ];
        assert!(off[0].hypot(off[1]) < 0.3, "{off:?}");
    }
}

#[test]
fn it_looks_on_the_whole_of_a_table_seen_only_in_part() {
    // The cup is on the far side of the dining table; what it sees of the floor there, from low
    // down, is under it.
    let found_s = std::thread::scope(|scope| {
        let runs = [15, 21, 30].map(|seed| {
            scope.spawn(move || {
                let mut sim = Sim::new(Options {
                    seed,
                    things: Things::Household,
                    ..Options::default()
                });
                settle(&mut sim, 2.0);
                let item = sim.perception.index("cup").unwrap();
                sim.start_job(Job::Pick { item });
                while sim.manip.as_ref().unwrap().stage == Stage::Searching && sim.time_s() < 250.0
                {
                    sim.step();
                }
                sim.time_s()
            })
        });
        runs.map(|run| run.join().unwrap())
    });
    // Without, it goes all around the apartment first: 183 s to 234 s.
    let quick = found_s.iter().filter(|&&s| s < 100.0).count();
    assert!(quick >= 2, "{found_s:?}");
}

#[test]
fn it_searches_the_office_without_going_back_and_forth() {
    // The paper cup is in a room at the other end.
    let found_s = std::thread::scope(|scope| {
        let runs = [1, 2, 4].map(|seed| {
            scope.spawn(move || {
                let mut sim = Sim::new(Options {
                    seed,
                    place: Place::Office,
                    things: Things::Household,
                    start: Some([4.6, 3.4, -1.57]),
                    ..Options::default()
                });
                settle(&mut sim, 1.0);
                let item = sim.perception.index("paper cup").unwrap();
                sim.start_job(Job::Pick { item });
                while sim.manip.as_ref().unwrap().stage == Stage::Searching && sim.time_s() < 400.0
                {
                    sim.step();
                }
                sim.time_s()
            })
        });
        runs.map(|run| run.join().unwrap())
    });
    // One search takes 50 s to 310 s, by the last digits; without, all took over 380 s.
    let mean_s = found_s.iter().sum::<f64>() / found_s.len() as f64;
    assert!(mean_s < 330.0, "{found_s:?}");
}

#[test]
fn all_the_strength_of_the_fingers_crushes_a_paper_cup() {
    let mut sim = household(51, [1.4, 1.2, 0.3]);
    assert!(takes(&mut sim, "paper cup", 120.0));
    assert!(sim.status().grip_force_n < 8.0);
    sim.set_gripper(true);
    settle(&mut sim, 0.5);
    assert_eq!(sim.status().crushed, ["paper cup"]);
}

#[test]
fn it_tidies_up() {
    let names = ["can", "paper cup", "ball"].map(String::from);
    let at = [3.3, 1.0];
    let tidied = std::thread::scope(|scope| {
        let runs = [51, 52, 53].map(|seed| {
            let names = &names;
            scope.spawn(move || {
                let mut sim = household(seed, [1.4, 1.2, 0.3]);
                let on_map = sim.to_map(at[0], at[1]);
                assert!(!sim.tidy_up(on_map, Some(&["elephant".to_string()])));
                assert!(sim.tidy_up(on_map, Some(names)));
                while sim.tidy.as_ref().unwrap().end.is_none() && sim.time_s() < 400.0 {
                    settle(&mut sim, 0.5);
                }
                let job = sim.status().job.unwrap();
                assert_eq!((job.kind, job.tidy.unwrap().of), ("tidy", 3));
                let there = names.iter().all(|name| {
                    let p = thing_at(&sim, name);
                    (p.x as f64 - at[0]).hypot(p.y as f64 - at[1]) < 0.4 && p.z < 0.15
                });
                println!("seed {seed}: {:?} after {:.0} s", job.stage, sim.time_s());
                there && job.stage == Stage::Done && sim.status().crushed.is_empty()
            })
        });
        runs.map(|run| run.join().unwrap() as usize)
            .iter()
            .sum::<usize>()
    });
    assert!(tidied >= 2, "{tidied} of 3");
}

#[test]
fn it_puts_a_thing_elsewhere_when_it_finds_no_way_to_its_place() {
    // Looking for a way to one place in the area, it drove around it for two minutes. How long all
    // of it takes turns on the last digits, but no way to a place takes that long any more.
    let longest_s = std::thread::scope(|scope| {
        let runs = [(3, 1.2), (6, 1.5)].map(|(seed, start_s)| {
            scope.spawn(move || {
                let mut sim = Sim::new(Options {
                    seed,
                    things: Things::Household,
                    ..Options::default()
                });
                settle(&mut sim, start_s);
                let names = ["can", "paper cup", "sponge", "ball", "banana"].map(String::from);
                let at = sim.to_map(3.3, 1.0);
                assert!(sim.tidy_up(at, Some(&names)));
                let (mut since_s, mut longest_s) = (None, 0.0_f64);
                while sim.tidy.as_ref().unwrap().end.is_none() && sim.time_s() < 500.0 {
                    sim.step();
                    let on_its_way =
                        (sim.manip.as_ref()).is_some_and(|m| m.stage == Stage::PlaceApproaching);
                    let now = sim.time_s();
                    if on_its_way {
                        longest_s = longest_s.max(now - *since_s.get_or_insert(now));
                    } else {
                        since_s = None;
                    }
                }
                longest_s
            })
        });
        runs.map(|run| run.join().unwrap())
    });
    assert!(
        longest_s.iter().all(|&s| s > 0.0 && s < 70.0),
        "{longest_s:?}"
    );
}

#[test]
fn the_brakes_let_go_when_it_drives_off() {
    let mut sim = Sim::new(Options::default());
    sim.set_manual(0.3, 0.0);
    settle(&mut sim, 1.0);
    sim.set_manual(0.0, 0.0);
    settle(&mut sim, 1.0);
    let force = |sim: &Sim| {
        (sim.robot.bodies().into_iter())
            .map(|b| &sim.physics.bodies[b])
            .map(|b| b.user_force().norm() + b.user_torque().norm())
            .sum::<f32>()
    };
    // Shoved, it holds its place.
    let base = sim.robot.bodies()[0];
    sim.physics.bodies[base].apply_impulse(vector![0.0, 1.5, 0.0], true);
    settle(&mut sim, 0.01);
    assert!(force(&sim) > 0.1, "{}", force(&sim));
    sim.set_manual(0.3, 0.0);
    settle(&mut sim, 0.5);
    assert_eq!(force(&sim), 0.0);
}

#[test]
fn an_outside_program_tidies_up_and_squeezes_as_hard_as_it_says() {
    let mut sim = household(51, [1.4, 1.2, 0.3]);
    sim.use_own(Some(&["tidy"])).unwrap();
    let info = sim.own_info();
    // It has to measure them.
    assert!(info["items"][0]["size_m"].is_null(), "{info}");
    let force = &info["gripper"]["force_n"];
    let place = sim.to_map(3.3, 1.0);
    assert!(sim.tidy_up(place, Some(&["can".into(), "ball".into()])));
    let step = |sim: &mut Sim, answer: serde_json::Value| {
        for _ in 0..sim.steps_to_scan() {
            sim.step();
        }
        let (info, _) = sim.own_frame().unwrap();
        sim.own_reply(reply(answer))
            .map(|()| serde_json::from_str::<serde_json::Value>(&info).unwrap())
    };
    let info = step(&mut sim, serde_json::json!({"grip_force_n": 6.0})).unwrap();
    assert_eq!(info["task"], "tidy");
    assert_eq!(info["items"], serde_json::json!(["can", "ball"]));
    assert!((info["place"][0].as_f64().unwrap() - place[0]).abs() < 1e-6);
    // Level, and then down with the fingers closing across one way only.
    let info = step(
        &mut sim,
        serde_json::json!({"hand": [0.55, 0, 0.6], "pitch": 0.0}),
    )
    .unwrap();
    assert_eq!(info["gripper"]["force_n"], 6.0);
    let q = sim.robot.arm_goal();
    assert!((q[1] + q[2] + q[3]).abs() < 1e-3, "{q:?}");
    let mut across = |closing: f64| {
        step(
            &mut sim,
            serde_json::json!({"hand": [0.55, 0, 0.6], "closing": closing}),
        )
        .unwrap();
        sim.robot.arm_goal()[4]
    };
    let turned = across(0.2) - across(0.2 + std::f64::consts::FRAC_PI_2);
    assert!((turned.abs() - std::f32::consts::FRAC_PI_2).abs() < 1e-3);
    let both = serde_json::json!({"hand": [0.55, 0, 0.6], "closing": 0.0, "pitch": 0.0});
    assert!(step(&mut sim, both).is_err());
    // No harder than the fingers can.
    step(&mut sim, serde_json::json!({"grip_force_n": 500.0})).unwrap();
    assert_eq!(sim.robot.grip_force() as f64, force[1].as_f64().unwrap());
    step(&mut sim, serde_json::json!({"status": "done"})).unwrap();
    assert_eq!(sim.status().job.unwrap().stage, Stage::Done);
}

#[test]
fn the_map_stays_where_it_is_on_a_long_run() {
    // Carrying things through the same rooms, most scans show what is on the map already.
    let off = std::thread::scope(|scope| {
        let starts = [3, 4, 5, 9].map(|seed| [(seed, 1.4), (seed, 1.41)]);
        let runs: Vec<_> = starts
            .into_iter()
            .flatten()
            .map(|(seed, x)| {
                scope.spawn(move || {
                    let mut sim = household(seed, [x, 1.2, 0.3]);
                    let place = sim.to_map(3.3, 1.0);
                    assert!(sim.tidy_up(place, None));
                    settle(&mut sim, 300.0);
                    let mut off = 0.0;
                    for _ in 0..100 {
                        settle(&mut sim, 1.0);
                        off += sim.status().slam_error_m / 100.0;
                    }
                    off
                })
            })
            .collect();
        runs.into_iter()
            .map(|run| run.join().unwrap())
            .collect::<Vec<_>>()
    });
    println!("{off:.3?} m off");
    // One run is 1.5 to 7 cm off, depending on the last digits, which differ from machine to
    // machine, and so did the mean of four by 2 cm. Drawn over again and again, it is about 8 cm.
    let mean = off.iter().sum::<f64>() / off.len() as f64;
    assert!(mean < 0.06, "{off:.3?} m off, {mean:.3} on average");
    assert!(off.iter().all(|off| *off < 0.1), "{off:.3?} m off");
}

#[test]
fn it_goes_to_where_it_can_push_a_box_round() {
    // Here the desk keeps the base from the narrow sides, and the box has to be pushed round first.
    // Before the robot made sure that its arm has a way to do that from the place it goes to, it gave
    // up in, or never got done with, the first three of these.
    let runs = [
        (229, [8.0, 2.8, 0.0]),
        (55, [6.4, 3.0, 0.0]),
        (251, [6.4, 3.0, 0.0]),
        (120, [6.4, 3.0, 0.0]),
    ];
    let taken = |(seed, start): (u64, [f64; 3])| {
        let mut sim = Sim::new(Options {
            seed,
            things: Things::Household,
            start: Some(start),
            ..Options::default()
        });
        let item = sim.perception.index("snack box").unwrap();
        sim.start_job(Job::Pick { item });
        while sim.held_item().is_none() {
            let manip = sim.manip.as_ref().unwrap();
            if manip.finished() || sim.time_s() > 180.0 {
                println!("seed {seed}: {:.0} s, {}", sim.time_s(), manip.why);
                return false;
            }
            settle(&mut sim, 0.1);
        }
        println!("seed {seed}: taken after {:.0} s", sim.time_s());
        true
    };
    let taken: usize = std::thread::scope(|scope| {
        let runs = runs.map(|run| scope.spawn(move || usize::from(taken(run))));
        runs.map(|run| run.join().unwrap()).iter().sum()
    });
    // One may still go wrong elsewhere: the last digits differ from machine to machine.
    assert!(taken >= 3, "{taken} of 4 taken");
}
