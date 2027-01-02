use rne_legged_sim::course::{self, Kind};
use rne_legged_sim::fetch;
use rne_legged_sim::nav::State;
use rne_legged_sim::own::{about, ImuSample, Reply, GROUND};
use rne_legged_sim::own_nav::{self, Progress, Task};
use rne_legged_sim::round::{Outcome, Round};
use rne_legged_sim::sim::{Navigator, Options, Phase, Sim, Status};
use rne_locomotion::{go2_learning::terrain_height_m, Quadruped};
use rne_math::{Quat, Vec3};

fn sim(course: Kind, level: f64) -> Sim {
    let options = Options {
        course,
        level: Some(level),
        ..Options::default()
    };
    Sim::new(&options).expect("a simulation")
}

/// Walks to the finish at `speed`, at most `limit_s`.
fn walk(sim: &mut Sim, speed: f64, limit_s: f64) -> Status {
    sim.walk_course(speed);
    loop {
        sim.step(250).unwrap();
        let status = sim.status().unwrap();
        if status.finished_s.is_some() || status.phase != Phase::Up || status.time_s > limit_s {
            return status;
        }
    }
}

#[test]
fn walks_every_course_at_its_usual_level() {
    let kinds = Kind::ALL.into_iter().filter(|kind| kind.goal_m().is_none());
    let runs: Vec<_> = kinds
        .map(|kind| {
            let run = std::thread::spawn(move || walk(&mut sim(kind, kind.levels()[1]), 0.5, 60.0));
            (kind, run)
        })
        .collect();
    for (kind, run) in runs {
        let status = run.join().unwrap();
        // 15 m at 0.5 m/s, and what the ground costs.
        let time = status.finished_s.expect("it reaches the finish");
        assert!((29.0..36.0).contains(&time), "{kind:?}: {time} s");
        assert_eq!(status.falls, 0, "{kind:?}");
        assert!(status.position_m[1].abs() < 0.3, "{kind:?}: off the middle");
    }
}

#[test]
fn falls_where_the_ground_is_too_hard_and_stands_up_again() {
    let mut sim = sim(Kind::Stairs, 12.0);
    sim.set_looks(false);
    let status = walk(&mut sim, 0.5, 60.0);
    assert_eq!((status.phase, status.falls), (Phase::Fallen, 1));
    assert!(!status.on_course && status.finished_s.is_none());
    // Lying on the ground, not sinking into it or thrashing about.
    sim.step(1500).unwrap();
    let lying = sim.status().unwrap();
    assert!(lying.height_m > 0.02, "{}", lying.height_m);
    sim.stand_up().unwrap();
    let up = sim.status().unwrap();
    assert_eq!(up.phase, Phase::Up);
    assert!((up.position_m[0] - lying.position_m[0]).abs() < 1e-9);
    assert!(up.time_s >= lying.time_s);
}

#[test]
fn follows_commands_and_stops_on_four_feet() {
    let commands = [[0.8, 0.0, 0.0], [0.0, 0.4, 0.0], [0.4, 0.0, 0.8]];
    for command in commands {
        let mut sim = sim(Kind::Flat, 0.0);
        sim.step(500).unwrap();
        assert!(!sim.status().unwrap().stepping, "it stands until asked");
        sim.drive(command);
        sim.step(1500).unwrap();
        let status = sim.status().unwrap();
        assert!(status.stepping);
        for (measured, asked) in status.measured.iter().zip(command) {
            assert!(
                (measured - asked).abs() < 0.1,
                "{command:?}: {:?}",
                status.measured
            );
        }
        sim.drive([0.0; 3]);
        sim.step(1500).unwrap();
        let status = sim.status().unwrap();
        assert!(!status.stepping);
        assert!(status.feet.iter().all(|foot| foot.down));
        let weight: f64 = {
            sim.step(500).unwrap();
            let feet = sim.status().unwrap().feet;
            feet.iter().map(|foot| foot.force_n[2]).sum()
        };
        // 16.087 kg on its feet.
        assert!((weight - 157.8).abs() < 3.0, "{weight} N");
    }
}

#[test]
fn a_light_push_is_caught_and_a_hard_one_topples_it() {
    let after = |impulse: f64| {
        let mut sim = sim(Kind::Flat, 0.0);
        sim.drive([0.5, 0.0, 0.0]);
        sim.step(1500).unwrap();
        sim.push([0.0, impulse]);
        sim.step(1500).unwrap();
        sim.status().unwrap().phase
    };
    assert_eq!(after(10.0), Phase::Up);
    assert_eq!(after(40.0), Phase::Fallen);
}

#[test]
fn stops_at_the_edge_of_the_course() {
    let mut sim = sim(Kind::Flat, 0.0);
    sim.drive([-1.0, 0.0, 0.0]);
    sim.step(2500).unwrap();
    let status = sim.status().unwrap();
    assert_eq!(status.phase, Phase::Left);
    sim.step(100).unwrap();
    assert_eq!(sim.status().unwrap().time_s, status.time_s);
}

#[test]
fn the_same_options_give_the_same_run() {
    let run = || {
        let mut sim = sim(Kind::Rough, 10.0);
        sim.walk_course(0.7);
        sim.push([5.0, 5.0]);
        sim.step(3000).unwrap();
        sim.plant().q().to_vec()
    };
    assert_eq!(run(), run());
}

#[test]
fn courses_start_and_finish_on_level_ground() {
    let height = |terrain: &rne_physics::ColliderShape, x: f64| {
        rne_physics::height_field_surface(terrain, x, 0.0)
            .expect("on the course")
            .height_m
    };
    for kind in Kind::ALL.into_iter().filter(|kind| kind.goal_m().is_none()) {
        let terrain = course::terrain(kind, f64::INFINITY, 3);
        for x in [course::START_X_M, -7.2, course::FINISH_X_M, 9.0] {
            assert_eq!(height(&terrain, x), 0.0, "{kind:?} at {x}");
        }
    }
    // The house ends upstairs instead.
    let house = course::terrain(Kind::House, 10.0, 3);
    assert_eq!(height(&house, course::START_X_M), 0.0);
    assert!((height(&house, 9.0) - 0.5).abs() < 1e-9);
    let stairs = course::terrain(Kind::Stairs, 10.0, 1);
    assert!((height(&stairs, 0.0) - 0.5).abs() < 1e-9);
    assert!((height(&stairs, -2.5) - 0.1).abs() < 1e-9);
    let slope = course::terrain(Kind::Slope, 10.0, 1);
    assert!((height(&slope, 0.0) - 4.0 * 10f64.to_radians().tan()).abs() < 1e-9);
}

#[test]
fn the_tally_adds_up_the_walk_and_what_it_costs() {
    let mut sim = Sim::new(&Options {
        start: [0.2, -0.1, 0.03],
        ..Options::default()
    })
    .unwrap();
    let from = sim.status().unwrap();
    assert!((from.position_m[0] - course::START_X_M - 0.2).abs() < 1e-9);
    assert!((from.position_m[1] + 0.1).abs() < 1e-9 && (from.heading_rad - 0.03).abs() < 1e-9);
    // Standing costs next to nothing and gets nowhere.
    sim.step(1000).unwrap();
    let stood = sim.tally();
    assert!(stood.cost.is_none() && stood.work_j < 5.0, "{stood:?}");
    assert!((stood.time_s - 2.0).abs() < 1e-9 && stood.speed_error_m_s < 0.02);

    sim.walk_course(0.5);
    sim.step(1000).unwrap(); // up to speed
    sim.begin_tally();
    let from = sim.status().unwrap().position_m[0];
    sim.step(5000).unwrap();
    let walked = sim.tally();
    let way = sim.status().unwrap().position_m[0] - from;
    assert!(
        (walked.distance_m - way).abs() < 0.05 * way,
        "{walked:?} {way}"
    );
    assert!(walked.speed_error_m_s < 0.05, "{walked:?}");
    let weight = 9.81 * sim.plant().quadruped().mass_kg();
    let cost = walked.work_j / (weight * walked.distance_m);
    assert!((walked.cost.unwrap() - cost).abs() < 1e-9 && (0.05..1.0).contains(&cost));
}

#[test]
fn climbs_the_highest_stairs_nearly_always() {
    let runs = 12;
    let climbs = |seed: u64| {
        let mut sim = Sim::new(&Options {
            course: Kind::Stairs,
            level: Some(12.0),
            seed,
            ..Options::default()
        })
        .unwrap();
        walk(&mut sim, 0.5, 60.0).finished_s.is_some()
    };
    let climbed = (1..=runs).filter(|seed| climbs(*seed)).count();
    assert!(climbed + 2 >= runs as usize, "{climbed} of {runs}");
}

#[test]
fn climbs_what_the_plain_trot_cannot() {
    let courses = [
        (Kind::Slope, 20.0),
        (Kind::Blocks, 8.0),
        (Kind::Stairs, 8.0),
    ];
    for (kind, level) in courses {
        let status = walk(&mut sim(kind, level), 0.5, 60.0);
        assert!(status.finished_s.is_some(), "{kind:?} {level}: {status:?}");
    }
}

#[test]
fn climbs_what_it_only_can_by_looking() {
    for (kind, level) in [(Kind::Blocks, 12.0), (Kind::Stairs, 10.0)] {
        let walk = |looks: bool| {
            let mut sim = sim(kind, level);
            sim.set_looks(looks);
            walk(&mut sim, 0.5, 45.0)
        };
        let status = walk(true);
        assert!(status.finished_s.is_some(), "{kind:?}: {status:?}");
        assert_eq!(status.falls, 0);
        if kind == Kind::Blocks {
            assert!(walk(false).finished_s.is_none());
        }
    }
}

#[test]
fn a_push_while_standing_makes_it_step_and_stand_again() {
    let mut sim = sim(Kind::Flat, 0.0);
    sim.step(1000).unwrap();
    assert!(!sim.status().unwrap().stepping);
    sim.push([0.0, 14.0]);
    sim.step(200).unwrap();
    assert!(sim.status().unwrap().stepping);
    sim.step(1500).unwrap();
    let status = sim.status().unwrap();
    assert!(status.phase == Phase::Up && !status.stepping, "{status:?}");
}

/// Sends it through the house to `goal`: how navigation ended, and the last status.
fn navigate(sim: &mut Sim, goal: [f64; 2], speed: f64) -> (State, Status) {
    assert!(sim.go_to(goal, speed));
    let from = sim.status().unwrap().time_s;
    loop {
        sim.step(100).unwrap();
        let status = sim.status().unwrap();
        let state = status.nav.as_ref().unwrap().state;
        if state != State::Walking || status.phase != Phase::Up || status.time_s > from + 120.0 {
            return (state, status);
        }
    }
}

#[test]
fn finds_its_way_upstairs_and_back() {
    let mut sim = sim(Kind::House, 6.0);
    sim.walk_course(0.6);
    let mut highest: f64 = 0.0;
    let finished_s = loop {
        sim.step(100).unwrap();
        let status = sim.status().unwrap();
        assert_eq!(status.phase, Phase::Up, "{status:?}");
        let nav = status.nav.unwrap();
        let error_m = nav.error_m.unwrap();
        assert!(error_m < 0.1, "off by {error_m} m");
        // The stairs are the short way.
        if (1.6..3.0).contains(&status.position_m[0]) {
            assert!(status.position_m[1] > 0.5, "{:?}", status.position_m);
        }
        highest = highest.max(status.position_m[2] - status.height_m);
        if let Some(time) = status.finished_s {
            break time;
        }
        assert!(status.time_s < 60.0);
    };
    assert!((28.0..45.0).contains(&finished_s), "{finished_s} s");
    assert!((highest - 0.3).abs() < 0.02, "{highest}");
    let (state, status) = navigate(&mut sim, [-8.0, -2.5], 0.6);
    assert_eq!(state, State::Arrived, "{status:?}");
    let [x, y, _] = status.position_m;
    assert!((x + 8.0).hypot(y + 2.5) < 0.6, "{x} {y}");
}

#[test]
fn takes_the_stairs_or_the_ramp_when_they_are_too_high() {
    for (riser_cm, by_stairs) in [(10.0, true), (12.0, false)] {
        let mut sim = sim(Kind::House, riser_cm);
        assert!(sim.go_to(course::HOUSE_GOAL_M, 0.6));
        loop {
            sim.step(100).unwrap();
            let status = sim.status().unwrap();
            let [x, y, _] = status.position_m;
            assert!(
                status.phase == Phase::Up && status.time_s < 90.0,
                "{status:?}"
            );
            if (1.6..3.0).contains(&x) {
                let there = if by_stairs { y > 0.9 } else { y < -1.4 };
                assert!(there, "with stairs of {riser_cm} cm at {x} {y}");
            }
            if status.nav.unwrap().state != State::Walking {
                assert!((x - 8.3).hypot(y - 2.4) < 0.6, "{x} {y}");
                break;
            }
        }
    }
}

#[test]
fn gives_up_on_a_place_without_a_way() {
    // Inside the block between the stairs and the ramp.
    let mut house = sim(Kind::House, 6.0);
    let (state, status) = navigate(&mut house, [1.7, -0.2], 0.6);
    assert_eq!(state, State::NoWay, "{status:?}");
    assert_eq!(status.phase, Phase::Up);
    house.step(1000).unwrap();
    assert!(!house.status().unwrap().stepping);
    // Driving by hand takes over, and other courses have no navigation.
    house.go_to([-8.0, 0.0], 0.5);
    house.drive([0.0, 0.0, 0.5]);
    assert_eq!(house.status().unwrap().nav.unwrap().state, State::Idle);
    assert!(!sim(Kind::Flat, 0.0).go_to([0.0, 0.0], 0.5));
}

#[test]
fn your_own_navigation_gets_every_reading_and_steers() {
    let mut sim = sim(Kind::House, 6.0);
    assert!(sim.own_nav_frame().is_none(), "the built-in one navigates");
    assert!(sim.set_own_nav(true, false));
    assert!(sim.own_nav_frame().is_none(), "nothing was measured yet");
    sim.step(50).unwrap();
    let (info, bytes, imu) = sim.own_nav_frame().unwrap();
    assert_eq!((info.task, info.goal, imu.len()), (Task::Idle, None, 50));
    let shapes: Vec<_> = info.arrays.iter().map(|array| &array.shape[..]).collect();
    assert_eq!(shapes[..4], [[50, 7], [50, 12], [50, 12], [50, 4]]);
    let points = shapes[4][0];
    assert!((3000..6700).contains(&points), "{points} points");
    assert_eq!(
        bytes.len(),
        8 * 50 * 7 + 4 * (50 * (12 + 12 + 4) + 4 * points)
    );
    // The last point was measured in the last step.
    let row = f32::from_le_bytes(bytes[bytes.len() - 4..].try_into().unwrap());
    assert_eq!(row, 49.0);

    // The map starts where the robot stands, not where the course does.
    assert!(sim.go_to([course::START_X_M + 2.0, 1.0], 0.6));
    sim.step(50).unwrap();
    let (info, ..) = sim.own_nav_frame().unwrap();
    let goal = info.goal.unwrap();
    assert!((goal[0] - 2.0).abs() < 0.05 && (goal[1] - 1.0).abs() < 0.05);
    assert_eq!((info.task, info.speed), (Task::Goto, 0.6));
    let ahead = own_nav::Reply {
        command: Some([0.4, 0.0, 0.0]),
        pose: Some([0.1, 0.0, 0.0]),
        path: Some(vec![[0.0, 0.0], goal]),
        ..own_nav::Reply::default()
    };
    sim.own_nav_reply(ahead.clone()).unwrap();
    sim.step(1500).unwrap();
    let status = sim.status().unwrap();
    assert!((status.measured[0] - 0.4).abs() < 0.08, "{status:?}");
    let nav = status.nav.unwrap();
    assert_eq!(nav.state, State::Walking);
    // It believed to be 10 cm further than it was, and the odometry carries that on.
    let error_m = nav.error_m.unwrap();
    assert!((0.05..0.2).contains(&error_m), "{error_m}");

    // An answer to the goal before does not end the new one.
    sim.own_nav_frame().unwrap();
    sim.go_to([-6.0, 1.0], 0.5);
    let done = own_nav::Reply {
        status: Some(Progress::Done),
        ..own_nav::Reply::default()
    };
    sim.own_nav_reply(done.clone()).unwrap();
    assert_eq!(sim.status().unwrap().nav.unwrap().state, State::Walking);
    sim.step(50).unwrap();
    sim.own_nav_frame().unwrap();
    let failed = own_nav::Reply {
        status: Some(Progress::Failed),
        reason: Some("lost".to_owned()),
        ..own_nav::Reply::default()
    };
    sim.own_nav_reply(failed).unwrap();
    let nav = sim.status().unwrap().nav.unwrap();
    assert_eq!(
        (nav.state, nav.reason.as_deref()),
        (State::Failed, Some("lost"))
    );
    sim.step(1500).unwrap();
    assert!(!sim.status().unwrap().stepping, "it stands");

    let wrong = own_nav::Reply {
        command: Some([f64::NAN, 0.0, 0.0]),
        ..own_nav::Reply::default()
    };
    assert!(sim.own_nav_reply(wrong).is_err());
    // The built-in one takes over again, and other courses have none.
    assert!(sim.set_own_nav(false, false));
    assert!(sim.own_nav_frame().is_none());
    assert!(!self::sim(Kind::Flat, 0.0).set_own_nav(true, false));
}

#[test]
fn your_own_navigation_stays_in_charge_after_a_fall() {
    let mut sim = sim(Kind::House, 6.0);
    sim.set_own_nav(true, false);
    sim.push([0.0, 80.0]);
    sim.step(1500).unwrap();
    assert_eq!(sim.status().unwrap().phase, Phase::Fallen);
    assert!(sim.own_nav_frame().is_none());
    sim.stand_up().unwrap();
    sim.step(50).unwrap();
    let (info, _, imu) = sim.own_nav_frame().unwrap();
    assert_eq!((info.resets, imu.len()), (1, 50));
}

/// Stands with your own gait's commands, 100 answers a second, for `seconds`.
fn stand_on_own(sim: &mut Sim, seconds: f64) -> Vec<ImuSample> {
    let stand = about(sim.plant().quadruped())["robot"]["stand_q"].clone();
    let reply = serde_json::json!({ "q": stand, "kp": 100, "kd": 3 });
    let reply = serde_json::from_value(reply).unwrap();
    let mut samples = Vec::new();
    for _ in 0..(seconds * 100.0) as usize {
        let (_, _, new) = sim.own_frame().expect("it is up");
        samples.extend(new);
        sim.own_reply(&reply).unwrap();
        sim.step(5).unwrap();
    }
    samples
}

#[test]
fn own_gait_is_told_what_sensors_would_measure() {
    let mut sim = sim(Kind::Flat, 0.0);
    assert!(sim.own_frame().is_none(), "the built-in gait walks");
    sim.set_own(true, false).unwrap();
    let samples = stand_on_own(&mut sim, 4.0);
    assert_eq!(samples.len(), 4 * 500 - 5);
    let late = &samples[1000..];
    let mean = |part: fn(&ImuSample) -> f64| late.iter().map(part).sum::<f64>() / late.len() as f64;
    // At rest: gravity along z and no turning, but for biases; and noise on every sample.
    assert!((mean(|s| s.accel_m_s2.z) - 9.81).abs() < 0.2);
    assert!(mean(|s| s.gyro_rad_s.x).abs() < 0.02);
    assert!(late
        .windows(2)
        .all(|pair| pair[0].gyro_rad_s != pair[1].gyro_rad_s));
    let (frame, ..) = sim.own_frame().unwrap();
    let weight = 9.81 * sim.plant().quadruped().mass_kg();
    assert!((frame.foot_force.iter().sum::<f64>() - weight).abs() < 25.0);
    // Joints in the order FL, FR, RL, RR; hip, thigh, calf: a calf is bent back.
    assert!((0..4).all(|leg| frame.q[leg * 3 + 2] < -1.0 && frame.q[leg * 3 + 1] > 0.3));
    let told = serde_json::to_value(&frame).unwrap();
    for truth in ["position", "position_m", "velocity", "measured", "height"] {
        assert!(told.get(truth).is_none(), "{truth} is not a sensor's");
    }
}

#[test]
fn own_gait_is_shown_the_ground_as_the_lidar_saw_it() {
    let mut sim = sim(Kind::Blocks, 10.0);
    sim.walk_course(0.5);
    while sim.status().unwrap().position_m[0] < -5.0 {
        sim.step(50).unwrap();
        assert_eq!(sim.status().unwrap().phase, Phase::Up);
    }
    sim.set_own(true, false).unwrap();
    let (frame, bytes, _) = sim.own_frame().unwrap();
    let [rows, columns] = GROUND.shape;
    assert_eq!(frame.arrays[0].name, "ground");
    assert_eq!(frame.arrays[0].shape, [rows, columns]);
    assert_eq!(bytes.len(), 4 * rows * columns);
    let state = sim.plant().base_state();
    let (sin, cos) = state.heading_rad().sin_cos();
    let (mut off, mut heights) = (Vec::new(), Vec::new());
    for (k, bytes) in bytes.chunks(4).enumerate() {
        let z = f64::from(f32::from_le_bytes(bytes.try_into().unwrap()));
        let [i, j] = [k / columns, k % columns].map(|at| at as f64 * GROUND.cell_m);
        let [x, y] = [GROUND.first_m()[0] + i, GROUND.first_m()[1] + j];
        let at = state.position_m + Vec3::new(cos * x - sin * y, sin * x + cos * y, 0.0);
        let ground = terrain_height_m(sim.plant().terrain(), at.x, at.y);
        if z.is_finite() {
            off.push((state.position_m.z + z - ground).abs());
            heights.push(ground);
        }
    }
    // Nearly all of it was seen, among it a step. Beside the edges it is right, but not exactly.
    assert!(off.len() * 10 > rows * columns * 9, "{} seen", off.len());
    let rise = heights
        .iter()
        .fold(0.0_f64, |most, z| most.max(z - heights[0]));
    assert!(rise > 0.09, "{rise}");
    off.sort_by(f64::total_cmp);
    let middle = off[off.len() / 2];
    assert!((1.0e-4..0.02).contains(&middle), "{middle}");
    // Again after 0.05 s, and not at all when it does not look.
    let mut shown = || {
        sim.step(5).unwrap();
        !sim.own_frame().expect("up").0.arrays.is_empty()
    };
    assert_eq!(
        [(); 6].map(|()| shown()),
        [false, false, false, false, true, false]
    );
    sim.set_looks(false);
    sim.step(100).unwrap();
    let (frame, bytes, _) = sim.own_frame().unwrap();
    assert!(frame.arrays.is_empty() && bytes.is_empty());
}

#[test]
fn the_same_seed_gives_your_gait_the_same_noise() {
    let run = |seed| {
        let options = Options {
            seed,
            ..Options::default()
        };
        let mut sim = Sim::new(&options).unwrap();
        sim.set_own(true, false).unwrap();
        stand_on_own(&mut sim, 0.2)
    };
    assert_eq!(run(3), run(3));
    assert_ne!(run(3), run(4));
}

#[test]
fn the_imu_follows_a_lean_and_starts_anew_with_the_robot() {
    let mut sim = sim(Kind::Slope, 12.0);
    sim.walk_course(0.5);
    // On the slope with the built-in gait, handed over while it walks.
    sim.step(6000).unwrap();
    let before = sim.status().unwrap();
    assert!(before.tilt_rad > 0.03, "{}", before.tilt_rad);
    sim.set_own(true, false).unwrap();
    let (frame, ..) = sim.own_frame().unwrap();
    let [x, y, _, w] = frame.attitude;
    let tilt = 2.0 * x.hypot(y).atan2(w);
    assert!((tilt - before.tilt_rad).abs() < 1e-6, "{tilt}");
    // No jolt from being handed over at speed.
    sim.step(1).unwrap();
    let (_, _, samples) = sim.own_frame().unwrap();
    assert!(samples[0].accel_m_s2.length() < 60.0, "{samples:?}");
    let resets = frame.resets;
    sim.stand_up().unwrap();
    let (frame, ..) = sim.own_frame().unwrap();
    assert_eq!(frame.resets, resets + 1);
    assert!((frame.attitude[3] - 1.0).abs() < 1e-9);
}

#[test]
fn own_commands_reach_the_motors_and_wrong_ones_are_refused() {
    let mut sim = sim(Kind::Flat, 0.0);
    sim.set_own(true, false).unwrap();
    let reply = |json: serde_json::Value| serde_json::from_value::<Reply>(json).unwrap();
    // Limp motors: it sinks to the ground and there is nothing more to ask.
    sim.own_reply(&reply(
        serde_json::json!({ "q": vec![0; 12], "kp": 0, "kd": 0 }),
    ))
    .unwrap();
    sim.step(1500).unwrap();
    assert_eq!(sim.status().unwrap().phase, Phase::Fallen);
    assert!(sim.own_frame().is_none());
    sim.stand_up().unwrap();
    // The built-in one takes over again, standing until told to walk.
    sim.set_own(false, false).unwrap();
    assert!(sim.own_frame().is_none());
    assert_eq!(walk(&mut sim, 0.7, 40.0).phase, Phase::Up);

    for (json, why) in [
        (serde_json::json!({ "q": vec![0; 12], "kd": 1 }), "needs kp"),
        (
            serde_json::json!({ "q": vec![0; 12], "kp": 1, "kd": -1 }),
            "kd is not between",
        ),
    ] {
        let error = sim.own_reply(&reply(json)).unwrap_err();
        assert!(error.contains(why), "{error}");
    }
}

#[test]
fn finds_its_way_among_people_without_touching_them() {
    let options = Options {
        course: Kind::House,
        people: 3,
        seed: 6,
        ..Options::default()
    };
    let mut sim = Sim::new(&options).unwrap();
    assert!(sim.go_to(course::HOUSE_GOAL_M, 0.5));
    let mut met = 0.0_f64;
    let status = loop {
        sim.step(50).unwrap();
        let status = sim.status().unwrap();
        assert!(status.phase == Phase::Up && status.time_s < 120.0);
        assert_eq!(status.people.len(), 3);
        for person in &status.people {
            let [x, y, _] = person.position_m;
            let away = (x - status.position_m[0]).hypot(y - status.position_m[1]);
            met = met.max(1.0 / away);
        }
        if status.nav.as_ref().unwrap().state != State::Walking {
            break status;
        }
    };
    let [x, y, _] = status.position_m;
    assert!((x - 8.3).hypot(y - 2.4) < 0.6, "{x} {y}");
    assert_eq!(status.person_bumps, 0);
    // It did meet someone.
    assert!(met > 1.0 / 2.5, "{met}");
}

#[test]
fn walking_into_someone_counts_and_people_are_in_the_house_only() {
    let options = |course| Options {
        course,
        people: 9,
        ..Options::default()
    };
    let flat = Sim::new(&options(Kind::Flat)).unwrap().status().unwrap();
    assert!(flat.people.is_empty());
    let mut sim = Sim::new(&options(Kind::House)).unwrap();
    // Driven after the one in the hall, past all care.
    let mut bumps = 0;
    while bumps == 0 {
        let status = sim.status().unwrap();
        assert!(status.time_s < 90.0, "nobody was met");
        if status.phase != Phase::Up {
            sim.stand_up().unwrap();
        }
        let at = status.position_m;
        let target = if at[0] < -4.6 {
            // Through the doorway first.
            [if at[1] > 1.1 { -4.4 } else { -5.8 }, 1.55]
        } else {
            let [x, y, _] = status.people[0].position_m;
            [x, y]
        };
        let toward = (target[1] - at[1]).atan2(target[0] - at[0]);
        let off = (toward - status.heading_rad)
            .sin()
            .atan2((toward - status.heading_rad).cos());
        sim.drive([0.9 * off.cos().max(0.0), 0.0, 2.0 * off]);
        sim.step(50).unwrap();
        bumps = sim.status().unwrap().person_bumps;
    }
}

/// Goes on until the round is over, or `limit_s` have passed; pushes at `pushes_s`.
fn round_off(sim: &mut Sim, pushes_s: &[f64], limit_s: f64) -> Status {
    let mut pushes = pushes_s.iter().peekable();
    loop {
        sim.step(50).unwrap();
        let status = sim.status().unwrap();
        if pushes.next_if(|&&at_s| status.time_s >= at_s).is_some() {
            sim.push([0.0, 45.0]);
        }
        let is_over = status.round.as_ref().is_some_and(Round::is_over);
        if is_over || status.time_s > limit_s || status.phase == Phase::Left {
            return status;
        }
    }
}

#[test]
fn a_round_goes_on_after_a_fall_and_past_a_place_without_a_way() {
    let mut sim = sim(Kind::House, 6.0);
    assert!(!sim.go_round(&[], 0.5));
    // The first one has room around it, the second one is inside a block.
    assert!(sim.go_round(&[[-2.0, -3.0], [1.7, -0.2]], 0.5));
    assert!(sim.add_place([-8.0, -2.5], 0.5));
    let status = round_off(&mut sim, &[8.0], 150.0);
    let stops = status.round.unwrap().stops;
    let outcomes: Vec<_> = stops.iter().map(|stop| stop.outcome.unwrap()).collect();
    let expected = [Outcome::Arrived, Outcome::NoWay, Outcome::Arrived];
    assert_eq!(outcomes, expected, "{stops:?}");
    assert_eq!([status.falls, stops[0].falls], [1, 1], "{stops:?}");
    assert!(stops[0].off_m.unwrap() < 0.25 && stops[2].off_m.unwrap() < 0.25);
    // It found itself on the map it had, rather than start a new one.
    assert!(status.nav.unwrap().error_m.unwrap() < 0.05);

    // One more starts a new round, and the arrows end it.
    assert!(sim.add_place([-7.0, 2.0], 0.5));
    assert_eq!(sim.status().unwrap().round.unwrap().stops.len(), 1);
    sim.drive([0.0; 3]);
    assert!(sim.status().unwrap().round.is_none());
}

/// The bank and the gully of the field are crossed where they are gentle, and nowhere else.
#[test]
fn crosses_a_field_without_walls_by_the_shape_of_the_ground() {
    let runs = Kind::Field.levels().map(|steepness_deg| {
        std::thread::spawn(move || {
            let mut sim = sim(Kind::Field, steepness_deg);
            sim.walk_course(0.7);
            loop {
                sim.step(50).unwrap();
                let status = sim.status().unwrap();
                let time_s = status.time_s;
                assert!(status.phase == Phase::Up && time_s < 90.0, "{status:?}");
                let lean_deg = status.tilt_rad.to_degrees();
                assert!(lean_deg < steepness_deg + 15.0, "{lean_deg} at {time_s} s");
                let nav = status.nav.unwrap();
                assert!(
                    nav.error_m.unwrap() < 0.4,
                    "{:?} at {time_s} s",
                    nav.error_m
                );
                if nav.state != State::Walking {
                    assert_eq!(nav.state, State::Arrived);
                    let [x, y, _] = status.position_m;
                    let [goal_x, goal_y] = course::FIELD_GOAL_M;
                    assert!((x - goal_x).hypot(y - goal_y) < 0.5, "{x} {y}");
                    break;
                }
            }
        })
    });
    for run in runs {
        run.join().unwrap();
    }
}

/// Drives straight at the bank, beside the gentle way over it, until a step has held the robot up
/// for 5 s: how far off its own place then is, in metres. `None` if it falls or gets over.
fn off_held_up_by_the_bank_m(seed: u64) -> Option<f64> {
    let mut sim = Sim::new(&Options {
        course: Kind::Field,
        level: Some(8.0),
        seed,
        ..Options::default()
    })
    .unwrap();
    sim.step(500).unwrap();
    let aside_m = ((seed * 7) % 13) as f64 * 0.25 - 1.5;
    let mut was_m = sim.status().unwrap().position_m;
    let mut held_s = 0.0;
    while held_s < 5.0 {
        for _ in 0..10 {
            let status = sim.status().unwrap();
            let [x, y, _] = status.position_m;
            let to_rad = if x < -5.0 {
                (aside_m - y).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let off_rad = to_rad - status.heading_rad;
            sim.drive([0.3, 0.0, (2.0 * off_rad).clamp(-0.6, 0.6)]);
            sim.step(50).unwrap();
        }
        let status = sim.status().unwrap();
        if status.phase != Phase::Up || status.time_s >= 40.0 {
            return None;
        }
        let [x, y, _] = status.position_m;
        if (x - was_m[0]).hypot(y - was_m[1]) < 0.1 {
            held_s += 1.0;
        }
        was_m = status.position_m;
    }
    let (navigator, map) = sim.nav().unwrap();
    let Navigator::BuiltIn(nav) = navigator else {
        panic!("its own navigation");
    };
    let own = map.compose(nav.pose());
    Some((own.x_m - was_m[0]).hypot(own.y_m - was_m[1]))
}

/// Driven blindly at the bank it falls in about half of the runs, and which ones hangs on the last
/// digits of the machine's arithmetic: so this asks for the median of those that a step held up.
#[test]
fn held_up_by_a_step_it_sees_that_it_does_not_get_on() {
    let next = std::sync::atomic::AtomicU64::new(1);
    let workers = std::thread::available_parallelism().map_or(2, |n| n.get());
    let mut off_m: Vec<f64> = std::thread::scope(|scope| {
        let runs: Vec<_> = (0..workers)
            .map(|_| {
                scope.spawn(|| {
                    let mut off_m = Vec::new();
                    loop {
                        let seed = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        if seed > 48 {
                            return off_m;
                        }
                        off_m.extend(off_held_up_by_the_bank_m(seed));
                    }
                })
            })
            .collect();
        runs.into_iter()
            .flat_map(|run| run.join().unwrap())
            .collect()
    });
    off_m.sort_by(f64::total_cmp);
    assert!(off_m.len() >= 5, "{off_m:?}");
    // Its feet went on for 1.5 m. Held firmly to the odometry, it was 0.7 m off.
    let median_m = off_m[off_m.len() / 2];
    assert!(median_m < 0.45, "{median_m}: {off_m:?}");
}

#[test]
fn finds_itself_again_on_the_field_after_a_fall() {
    let mut sim = sim(Kind::Field, 14.0);
    assert!(sim.go_round(&[course::FIELD_GOAL_M, [-8.0, 0.0]], 0.5));
    let status = round_off(&mut sim, &[13.0, 58.0], 200.0);
    assert!(status.falls >= 2, "{}", status.falls);
    for stop in status.round.unwrap().stops {
        assert_eq!(stop.outcome, Some(Outcome::Arrived), "{stop:?}");
        assert!(stop.off_m.unwrap() < 0.5, "{stop:?}");
    }
}

#[test]
fn gives_up_on_a_place_beyond_the_hedge() {
    let mut field = sim(Kind::Field, 8.0);
    let (state, status) = navigate(&mut field, [-8.0, 3.95], 0.6);
    assert!(matches!(state, State::NoWay | State::Stuck), "{status:?}");
    assert_eq!(status.phase, Phase::Up);
}

#[test]
fn it_is_never_set_on_its_feet_in_a_wall() {
    let mut sim = sim(Kind::House, 6.0);
    assert!(sim.go_round(&[[-8.0, 2.6]], 0.5));
    round_off(&mut sim, &[], 30.0);
    // Along the wall behind it, and then against it.
    assert!(sim.go_round(&[[-6.0, 2.9]], 0.5));
    let from_s = sim.status().unwrap().time_s;
    let status = round_off(&mut sim, &[from_s + 3.0], from_s + 60.0);
    assert_eq!(status.falls, 1);
    assert_eq!(
        status.round.unwrap().stops[0].outcome,
        Some(Outcome::Arrived)
    );
}

#[test]
fn your_own_navigation_knows_the_whole_round() {
    let mut sim = sim(Kind::House, 6.0);
    sim.set_own_nav(true, false);
    sim.step(50).unwrap();
    let start = sim.status().unwrap().nav.unwrap();
    assert!(sim.go_round(&[[-6.0, 0.0], [-2.5, -3.0]], 0.5));
    let (info, ..) = sim.own_nav_frame().unwrap();
    assert_eq!((info.later.len(), info.resets), (1, 0));
    let first = info.goal.unwrap();
    assert!(start.goal.is_none() && (info.later[0][1] - first[1] + 3.0).abs() < 0.1);
    let failed = own_nav::Reply {
        status: Some(Progress::Failed),
        reason: Some("too far".into()),
        ..own_nav::Reply::default()
    };
    sim.own_nav_reply(failed).unwrap();
    sim.step(50).unwrap();
    let (info, ..) = sim.own_nav_frame().unwrap();
    assert!(info.later.is_empty() && info.goal != Some(first));
    let stops = sim.status().unwrap().round.unwrap().stops;
    assert_eq!(stops[0].reason.as_deref(), Some("too far"));
    // After a fall it is given the place again.
    let task = info.task_id;
    sim.push([0.0, 45.0]);
    sim.step(5000).unwrap();
    let (info, ..) = sim.own_nav_frame().unwrap();
    assert!(info.resets == 1 && info.task_id > task && info.goal.is_some());
}

/// Least distance between the bones of two legs, and between a leg's and the body's box, in metres.
fn between_limbs(go2: &Quadruped, joints: &[f64]) -> f64 {
    const PARTS: usize = 8;
    let legs: [Vec<Vec3>; 4] = std::array::from_fn(|leg| {
        let geometry = go2.legs()[leg];
        let angles = geometry.joints.map(|joint| joints[joint]);
        let (sin, cos) = angles[0].sin_cos();
        let turned = |x: f64, z: f64| {
            let y = geometry.thigh_offset_y_m;
            geometry.hip_offset_m + Vec3::new(x, cos * y - sin * z, sin * y + cos * z)
        };
        let length = geometry.thigh_length_m;
        let shoulder = turned(0.0, 0.0);
        let knee = turned(-length * angles[1].sin(), -length * angles[1].cos());
        let foot = go2.leg_forward_kinematics(leg, angles);
        let along =
            |a: Vec3, b: Vec3| (0..=PARTS).map(move |i| a + (b - a) * (i as f64 / PARTS as f64));
        along(shoulder, knee).chain(along(knee, foot)).collect()
    });
    let half = Vec3::new(0.188, 0.047, 0.057);
    let mut least = f64::INFINITY;
    for (i, leg) in legs.iter().enumerate() {
        for point in leg {
            let out = (point.abs() - half).max(Vec3::ZERO);
            least = least.min(out.length());
            for other in legs[..i].iter().flatten() {
                least = least.min((*point - *other).length());
            }
        }
    }
    least
}

#[test]
fn gets_up_by_its_own_motors_however_it_lies() {
    let runs = [
        (Kind::Flat, 0.0, 0.0),
        (Kind::Rough, 14.0, 8.0),
        (Kind::Slope, 12.0, 5.5),
        (Kind::House, 6.0, 1.0),
    ]
    .map(|(course, level, along)| {
        std::thread::spawn(move || {
            let mut on_its_back = 0;
            for seed in 0..5 {
                let options = Options {
                    course,
                    level: Some(level),
                    start: [along, 0.0, 0.0],
                    ..Options::default()
                };
                let mut sim = Sim::new(&options).unwrap();
                sim.throw_down(seed).unwrap();
                sim.step(750).unwrap();
                let state = sim.plant().base_state();
                on_its_back += u32::from((state.rotation * Vec3::Z).z < -0.5);
                sim.get_up().unwrap();
                // What it is asked while it gets up it does then.
                sim.drive([0.3, 0.0, 0.0]);
                sim.status().unwrap();
                let (mut steps, mut at) = (0, state.position_m);
                while sim.status().unwrap().phase == Phase::GettingUp {
                    sim.step(5).unwrap();
                    steps += 5;
                    let now = sim.plant().base_state().position_m;
                    assert!((now - at).length() < 0.03, "{course:?} {seed}: it is moved");
                    at = now;
                    // Folding, the legs come from any pose.
                    if steps > 400 {
                        let plant = sim.plant();
                        let least = between_limbs(plant.quadruped(), plant.joint_positions_rad());
                        assert!(
                            least > 0.035,
                            "{course:?} {seed}: {least} m between its limbs"
                        );
                    }
                }
                sim.step(1000).unwrap();
                let status = sim.status().unwrap();
                assert_eq!(
                    (status.phase, status.placed, status.falls, status.stepping),
                    (Phase::Up, 0, 1, true),
                    "{course:?} {seed}"
                );
                assert!(status.torque_share <= 1.0 + 1e-9);
            }
            on_its_back
        })
    });
    let on_its_back: u32 = runs.into_iter().map(|run| run.join().unwrap()).sum();
    assert!(on_its_back >= 5, "{on_its_back}");
}

#[test]
fn set_on_its_feet_on_the_side_of_a_bank_it_stays_up() {
    let stays_up = |k: u32| {
        let mut sim = Sim::new(&Options {
            course: Kind::Field,
            level: Some(20.0),
            seed: 1 + u64::from(k) / 4,
            // On either side of the bank, facing any way.
            start: [
                if k.is_multiple_of(2) { 4.0 } else { 6.0 },
                0.5 * f64::from(k % 7) - 1.5,
                1.1 * f64::from(k),
            ],
            ..Options::default()
        })
        .unwrap();
        sim.throw_down(u64::from(k)).unwrap();
        sim.step(1000).unwrap();
        let falls = sim.status().unwrap().falls;
        sim.stand_up().unwrap();
        sim.step(1500).unwrap();
        sim.status().unwrap().falls == falls
    };
    let up = (0..48).filter(|k| stays_up(*k)).count();
    // 47 now; 37 if it is set down level.
    assert!(up >= 44, "{up} of 48");
}

#[test]
fn goes_on_after_any_number_of_falls_as_long_as_it_gets_nearer() {
    let mut sim = Sim::new(&Options {
        course: Kind::Field,
        level: Some(8.0),
        seed: 1,
        ..Options::default()
    })
    .unwrap();
    sim.step(500).unwrap();
    assert!(sim.go_round(&[[8.0, 0.0]], 0.5));
    // Thrown down on the level ground before, between and behind the bank and the gully.
    let mut at_x_m = [-6.5, -0.5, 0.8, 5.5].into_iter().peekable();
    for _ in 0..3000 {
        sim.step(50).unwrap();
        let status = sim.status().unwrap();
        if status.round.as_ref().unwrap().is_over() {
            break;
        }
        if status.phase == Phase::Up && at_x_m.next_if(|x_m| status.position_m[0] > *x_m).is_some()
        {
            sim.throw_down(3).unwrap();
        }
    }
    let round = sim.status().unwrap().round.unwrap();
    assert!(round.stops[0].falls >= 4);
    assert_eq!(round.stops[0].outcome, Some(Outcome::Arrived), "{round:?}");
}

#[test]
fn having_got_up_on_the_side_of_a_bank_it_stands_wider_and_lower_for_a_while() {
    // How far the feet are out to the sides and below the body, in the body's frame, on average.
    let stance = |sim: &Sim| {
        let plant = sim.plant();
        let go2 = plant.quadruped();
        let feet = std::array::from_fn::<_, 4, _>(|leg| {
            let angles = go2.legs()[leg]
                .joints
                .map(|joint| plant.joint_positions_rad()[joint]);
            go2.leg_forward_kinematics(leg, angles)
        });
        let apart_m = (feet[0].y - feet[1].y + feet[2].y - feet[3].y) / 4.0;
        [apart_m, -feet.iter().map(|foot| foot.z).sum::<f64>() / 4.0]
    };
    let mut sim = Sim::new(&Options {
        course: Kind::Field,
        level: Some(14.0),
        seed: 1,
        start: [5.6, -2.6, 0.0],
        ..Options::default()
    })
    .unwrap();
    sim.step(500).unwrap();
    let [apart_m, _] = stance(&sim);
    sim.throw_down(8).unwrap();
    sim.step(750).unwrap();
    sim.get_up().unwrap();
    while sim.status().unwrap().phase == Phase::GettingUp {
        sim.step(10).unwrap();
    }
    sim.step(5000).unwrap();
    let [braced_apart_m, braced_height_m] = stance(&sim);
    assert!(
        braced_apart_m > apart_m + 0.01,
        "{apart_m} {braced_apart_m}"
    );
    // Its feet stay where they stand, but the body rises again.
    sim.step(7000).unwrap();
    let [_, height_m] = stance(&sim);
    assert!(
        height_m > braced_height_m + 0.025,
        "{braced_height_m} {height_m}"
    );
    assert_eq!(sim.status().unwrap().falls, 1);
}

#[test]
fn stretches_the_legs_downhill_to_get_up_on_the_side_of_a_bank() {
    for ahead in [5.6, 5.8] {
        let options = Options {
            course: Kind::Field,
            level: Some(14.0),
            seed: 1,
            start: [ahead, -2.6, 0.0],
            ..Options::default()
        };
        let mut sim = Sim::new(&options).unwrap();
        sim.throw_down(8).unwrap();
        sim.step(750).unwrap();
        sim.get_up().unwrap();
        while sim.status().unwrap().phase == Phase::GettingUp {
            sim.step(10).unwrap();
        }
        sim.step(1000).unwrap();
        let status = sim.status().unwrap();
        let phase_placed_falls = (status.phase, status.placed, status.falls);
        assert_eq!(phase_placed_falls, (Phase::Up, 0, 1), "{ahead}");
    }
}

#[test]
fn steps_away_from_the_hedge_before_it_turns() {
    for seed in 1..=3 {
        let options = Options {
            course: Kind::Field,
            seed,
            // 30 cm from the hedge, which its legs would touch as it turns.
            start: [0.0, 3.4, 0.0],
            ..Options::default()
        };
        let mut sim = Sim::new(&options).unwrap();
        sim.step(500).unwrap();
        sim.go_round(&[[-8.0, -2.5]], 0.5);
        sim.step(500).unwrap();
        let first = sim.status().unwrap();
        assert!(first.position_m[1] < 3.32, "{seed}: {:?}", first.position_m);
        assert!(first.heading_rad.abs() < 0.4, "{seed}: it turns first");
        sim.step(1500).unwrap();
        let then = sim.status().unwrap();
        assert!(then.heading_rad < -1.2 && then.falls == 0, "{seed}");
    }
}

#[test]
fn your_own_gait_gets_up_if_it_says_so_and_is_placed_if_it_cannot() {
    let mut sim = sim(Kind::Flat, 0.0);
    sim.set_own(true, true).unwrap();
    sim.throw_down(3).unwrap();
    sim.step(500).unwrap();
    assert!(sim.own_frame().is_none(), "it lies until it is to get up");
    sim.get_up().unwrap();
    sim.step(5).unwrap();
    let (frame, _, imu) = sim.own_frame().unwrap();
    assert!(frame.getting_up && imu.len() == 5);
    // It never moves a motor.
    let mut waited_s = 0;
    while sim.status().unwrap().phase == Phase::GettingUp {
        assert_eq!(sim.status().unwrap().placed, 0);
        sim.step(500).unwrap();
        waited_s += 1;
    }
    let status = sim.status().unwrap();
    assert_eq!((status.placed, status.phase), (1, Phase::Up));
    assert!((19..=21).contains(&waited_s), "{waited_s}");
    let (frame, ..) = sim.own_frame().unwrap();
    assert!(!frame.getting_up && frame.resets == 1);

    // One that does not say so is not asked: the built-in motion gets it up.
    sim.set_own(true, false).unwrap();
    sim.throw_down(3).unwrap();
    sim.step(500).unwrap();
    sim.get_up().unwrap();
    while sim.status().unwrap().phase == Phase::GettingUp {
        assert!(sim.own_frame().is_none());
        sim.step(50).unwrap();
    }
    assert_eq!(sim.status().unwrap().placed, 1);
    assert_eq!(sim.own_frame().unwrap().0.resets, 2);
}

fn house_with_arm(seed: u64) -> Sim {
    house_with_things(seed, false)
}

fn house_with_things(seed: u64, tables: bool) -> Sim {
    let mut sim = Sim::new(&Options {
        course: Kind::House,
        arm: true,
        tables,
        seed,
        ..Options::default()
    })
    .unwrap();
    sim.step(500).unwrap();
    sim
}

/// Fetches what lies near thing `index`, thrown down once in stage `falls_in`. The errand, and where the
/// thing is then and which way its axis points.
fn fetch_it(
    sim: &mut Sim,
    index: usize,
    falls_in: Option<fetch::Stage>,
) -> (rne_legged_sim::sim::FetchStatus, Vec3, Vec3) {
    fetch_it_seeing(sim, index, falls_in, |_| ())
}

/// The same, and tells of each stage it sees it in.
fn fetch_it_seeing(
    sim: &mut Sim,
    index: usize,
    falls_in: Option<fetch::Stage>,
    mut sees: impl FnMut(fetch::Stage),
) -> (rne_legged_sim::sim::FetchStatus, Vec3, Vec3) {
    let at = sim.things().nth(index).unwrap().1.position_m;
    // Told not quite where it is.
    assert!(sim.fetch([at.x + 0.15, at.y - 0.1], None, 0.5));
    let mut falls = falls_in;
    loop {
        sim.step(100).unwrap();
        let status = sim.status().unwrap();
        let errand = status.arm.unwrap().fetch.unwrap();
        assert!(status.time_s < 240.0, "{errand:?}");
        if errand.outcome.is_some() {
            let is = sim.things().nth(index).unwrap().1;
            return (errand, is.position_m, is.rotation * Vec3::Z);
        }
        errand.stage.into_iter().for_each(&mut sees);
        if falls.is_some() && falls == errand.stage {
            falls = None;
            sim.throw_down(3).unwrap();
        }
    }
}

#[test]
fn fetches_each_thing_from_where_it_stands() {
    let runs: Vec<_> = (0..4)
        .map(|index| {
            std::thread::spawn(move || {
                let mut sim = house_with_arm(1);
                let to = fetch::AHEAD_M;
                let from = sim.status().unwrap().position_m;
                let (errand, at, axis) = fetch_it(&mut sim, index, None);
                (index, errand, [at.x - from[0] - to, at.y - from[1]], axis)
            })
        })
        .collect();
    for run in runs {
        let (index, errand, off, axis) = run.join().unwrap();
        assert_eq!(errand.outcome, Some(fetch::Outcome::Brought), "{index}");
        assert!(off[0].hypot(off[1]) < 0.2, "{index}: {off:?}");
        assert_eq!(errand.brought.unwrap().0, index);
        // It stands again.
        assert!(axis.z > 0.99, "{index}: {axis}");
        let size = errand.size.unwrap();
        let expected = [
            [0.066, 0.066, 0.115],
            [0.038, 0.062, 0.110],
            [0.044; 3],
            [0.060, 0.060, 0.070],
        ][index];
        for (is, expected) in [size.width_m, size.length_m, size.height_m]
            .into_iter()
            .zip(expected)
        {
            assert!((is - expected).abs() < 0.01, "{index}: {size:?}");
        }
    }
}

/// The jar it takes by its ends. The can is too long for that: it draws it away from the box first. Told a place so near to
/// the box it first takes it for a table, but sees meanwhile what lies below.
#[test]
fn takes_what_lies_against_a_box() {
    const CAN: usize = 0;
    const BLOCK: usize = 2;
    const JAR: usize = 3;
    let run = |index: usize, radius_m: f64| {
        let mut sim = house_with_arm(1);
        // On its side along the face of a box, a little way off it.
        let terrain = course::terrain(Kind::House, 6.0, 1);
        let y = -2.65;
        let is_floor = |x: f64| terrain_height_m(&terrain, x, y) < 0.03;
        let face = (0..500)
            .map(|i| -2.4 - 0.002 * f64::from(i))
            .find(|x| !is_floor(*x))
            .unwrap();
        assert!(terrain_height_m(&terrain, face - 0.1, y) > 0.17);
        let lies = Quat::from_rotation_x(std::f64::consts::FRAC_PI_2);
        let at = Vec3::new(face + radius_m + 0.003, y, radius_m + 0.002);
        sim.place_thing(index, at, lies).unwrap();
        sim.step(300).unwrap();
        let (mut drew, mut searched) = (false, 0);
        let (errand, at, axis) = fetch_it_seeing(&mut sim, index, None, |stage| {
            drew |= stage == fetch::Stage::Drawing;
            searched += usize::from(stage == fetch::Stage::Searching);
        });
        assert_eq!(errand.outcome, Some(fetch::Outcome::Brought), "{errand:?}");
        assert_eq!(errand.brought.unwrap().0, index);
        assert!(
            (at.x - errand.to_m[0]).hypot(at.y - errand.to_m[1]) < 0.2,
            "{at}"
        );
        assert!(axis.z.abs() < 0.1, "{axis}");
        assert_eq!(sim.status().unwrap().falls, 0);
        assert_eq!(drew, index == CAN);
        // It need not turn round for it: that takes 11 s, or 55 of these.
        assert!(searched < 40, "{index}: {searched}");
    };
    std::thread::scope(|all| {
        all.spawn(|| run(CAN, 0.033));
        all.spawn(|| run(JAR, 0.030));
        all.spawn(|| run(BLOCK, 0.022));
    });
}

/// Tables of 25 to 40 cm. It is told neither that the thing is on one nor how high that is.
#[test]
fn takes_each_thing_from_its_table() {
    let runs: Vec<_> = (0..4)
        .map(|index| {
            std::thread::spawn(move || {
                let mut sim = house_with_things(3, true);
                let from = sim.status().unwrap().position_m;
                let (item, stood) = sim.things().nth(index).unwrap();
                let half_m = item.half_height_m();
                let on_m = stood.position_m.z - half_m;
                let falls_in = (index == 0).then_some(fetch::Stage::Going);
                let (errand, at, axis) = fetch_it(&mut sim, index, falls_in);
                let off = [at.x - from[0] - fetch::AHEAD_M, at.y - from[1]];
                let stands_m = at.z - half_m;
                (index, on_m - stands_m, errand, off, axis)
            })
        })
        .collect();
    let mut heights_m = Vec::new();
    for run in runs {
        let (index, down_m, errand, off, axis) = run.join().unwrap();
        assert_eq!(errand.outcome, Some(fetch::Outcome::Brought), "{index}");
        assert!(off[0].hypot(off[1]) < 0.15, "{index}: {off:?}");
        assert!(axis.z > 0.99, "{index}: {axis}");
        heights_m.push(down_m);
    }
    heights_m.sort_by(f64::total_cmp);
    assert!(heights_m[0] > 0.2, "{heights_m:?}");
}

/// It hardly sees the walls as it falls over, and must not take itself to be out in the open for that.
#[test]
fn brings_the_thing_to_its_place_after_a_fall() {
    let mut sim = house_with_arm(2);
    let start = sim.status().unwrap().position_m;
    let (errand, at, _) = fetch_it(&mut sim, 3, Some(fetch::Stage::Returning));
    assert_eq!(errand.outcome, Some(fetch::Outcome::Brought), "{errand:?}");
    let off_m = (at.x - start[0] - fetch::AHEAD_M).hypot(at.y - start[1]);
    assert!(off_m < 0.2, "{off_m}");
}

#[test]
fn thrown_down_as_it_lets_go_it_looks_where_the_thing_was_to_be() {
    let mut sim = house_with_arm(1);
    let start = sim.status().unwrap().position_m;
    let (errand, at, _) = fetch_it(&mut sim, 2, Some(fetch::Stage::Leaving));
    assert_eq!(errand.outcome, Some(fetch::Outcome::Brought), "{errand:?}");
    assert!(sim.status().unwrap().falls >= 1);
    let off_m = (at.x - start[0] - fetch::AHEAD_M).hypot(at.y - start[1]);
    assert!(off_m < 0.2, "{off_m}");
}

#[test]
fn takes_no_wall_the_other_way_round_for_the_one_beside_it_after_a_fall() {
    let mut sim = Sim::new(&Options {
        course: Kind::House,
        level: Some(6.0),
        seed: 15,
        people: 3,
        ..Options::default()
    })
    .unwrap();
    sim.step(500).unwrap();
    assert!(sim.go_round(&[[8.0, 2.0], [0.0, -2.0]], 0.5));
    for (push_s, push_n_s) in [(10.5, 45.0), (38.5, -45.0)] {
        while sim.status().unwrap().time_s <= push_s {
            sim.step(50).unwrap();
        }
        sim.push([0.0, push_n_s]);
        sim.step(500).unwrap();
        while sim.status().unwrap().phase != Phase::Up {
            sim.step(50).unwrap();
        }
        // It has looked around, and few walls fit its map well where it fell the second time.
        sim.step(1000).unwrap();
        let error_m = sim.status().unwrap().nav.unwrap().error_m.unwrap();
        assert!(error_m < 0.3, "pushed at {push_s} s: {error_m}");
    }
}

#[test]
fn knows_its_place_after_every_fall_in_the_house() {
    let runs = [5, 13].map(|seed| {
        std::thread::spawn(move || {
            let mut sim = Sim::new(&Options {
                course: Kind::House,
                seed,
                ..Options::default()
            })
            .unwrap();
            sim.step(500).unwrap();
            assert!(sim.go_round(&[[-1.5, 2.5], [4.5, -1.5]], 0.5));
            for fall in 1..=3 {
                sim.step(3500).unwrap();
                sim.throw_down(seed + fall).unwrap();
                while sim.status().unwrap().phase != Phase::Up {
                    sim.step(50).unwrap();
                }
                sim.step(500).unwrap();
                let error_m = sim.status().unwrap().nav.unwrap().error_m.unwrap();
                assert!(error_m < 0.1, "{seed}, fall {fall}: {error_m}");
            }
        })
    });
    for run in runs {
        run.join().unwrap();
    }
}

#[test]
fn picks_the_thing_up_again_after_a_fall() {
    let mut sim = house_with_arm(1);
    let (errand, ..) = fetch_it(&mut sim, 2, Some(fetch::Stage::Returning));
    assert_eq!(errand.outcome, Some(fetch::Outcome::Brought), "{errand:?}");
    assert_eq!(errand.brought.unwrap().0, 2);
    assert!(sim.status().unwrap().falls >= 1);
}

#[test]
fn says_when_there_is_nothing_to_fetch_and_leaves_an_errand_when_told_to() {
    let mut sim = house_with_arm(1);
    assert!(sim.fetch([-6.0, 2.0], None, 0.5));
    let outcome = loop {
        sim.step(500).unwrap();
        let status = sim.status().unwrap();
        assert!(status.time_s < 60.0);
        if let Some(outcome) = status.arm.unwrap().fetch.unwrap().outcome {
            break outcome;
        }
    };
    assert_eq!(outcome, fetch::Outcome::NotFound);
    assert!(sim.fetch([-6.0, 2.0], None, 0.5));
    assert!(sim.go_to([-6.0, 0.8], 0.5));
    assert!(sim.status().unwrap().arm.unwrap().fetch.is_none());
    // Only with the arm, and only where it navigates itself.
    assert!(!self::sim(Kind::House, 6.0).fetch([-6.0, 2.0], None, 0.5));
    assert!(sim.set_own_nav(true, false));
    assert!(!sim.fetch([-6.0, 2.0], None, 0.5));
}

#[test]
fn gets_up_and_walks_the_courses_with_the_arm_on() {
    let runs = [Kind::Stairs, Kind::Rough].map(|course| {
        std::thread::spawn(move || {
            let mut sim = Sim::new(&Options {
                course,
                arm: true,
                ..Options::default()
            })
            .unwrap();
            sim.step(250).unwrap();
            sim.throw_down(2).unwrap();
            sim.step(1500).unwrap();
            sim.get_up().unwrap();
            sim.step(5000).unwrap();
            assert_eq!(sim.status().unwrap().phase, Phase::Up);
            let status = walk(&mut sim, 0.5, 80.0);
            assert!(status.finished_s.is_some(), "{course:?}");
            assert_eq!((status.falls, status.placed), (1, 0), "{course:?}");
        })
    });
    for run in runs {
        run.join().unwrap();
    }
}

#[test]
fn with_the_arm_on_it_gets_up_at_the_first_attempt() {
    let runs = [1, 2, 3, 4].map(|seed| {
        std::thread::spawn(move || {
            let mut sim = house_with_arm(seed);
            sim.throw_down(seed).unwrap();
            sim.step(1000).unwrap();
            sim.get_up().unwrap();
            // A second attempt would take it another five seconds.
            sim.step(3000).unwrap();
            assert_eq!(sim.status().unwrap().phase, Phase::Up, "{seed}");
        })
    });
    for run in runs {
        run.join().unwrap();
    }
}

#[test]
fn it_stands_still_while_it_puts_something_down() {
    // Here its gait stops for a moment only as it gets to the row: with the arm out by then it rocked, kept stepping, and
    // slid back by 27 cm with what it was to put down.
    let mut sim = Sim::new(&Options {
        course: Kind::House,
        level: Some(6.0),
        seed: 38,
        start: [
            -0.017180356755852697,
            0.18163986299186946,
            -0.049269664729945366,
        ],
        people: 3,
        arm: true,
        ..Options::default()
    })
    .unwrap();
    sim.step(500).unwrap();
    let told = [
        [0.169, 0.027],
        [0.097, 0.026],
        [-0.125, 0.189],
        [-0.073, 0.080],
    ];
    let near: Vec<[f64; 2]> = (sim.things().zip(told))
        .map(|((_, thing), off)| [thing.position_m.x + off[0], thing.position_m.y + off[1]])
        .collect();
    assert!(sim.tidy(&near, [-7.0, 0.0], 0.5));
    let mut from = None;
    loop {
        sim.step(50).unwrap();
        let status = sim.status().unwrap();
        assert!(status.time_s < 60.0);
        let at = status.position_m;
        let stage = status.arm.and_then(|arm| arm.fetch?.stage);
        if stage == Some(fetch::Stage::Placing) {
            from.get_or_insert(at);
        }
        if let (Some(from), Some(fetch::Stage::Leaving)) = (from, stage) {
            let off_m = (at[0] - from[0]).hypot(at[1] - from[1]);
            assert!(off_m < 0.06, "{off_m}");
            break;
        }
    }
}

#[test]
fn it_comes_to_the_row_from_straight_before_it() {
    // Here someone stands in its way as it sets out with the last of the things. It used to forget about getting in front
    // of the row for that, and walked over what stood there already.
    let mut sim = Sim::new(&Options {
        course: Kind::House,
        level: Some(6.0),
        seed: 153,
        start: [
            -0.12480513397604226,
            0.13077078126370908,
            0.005803628079593182,
        ],
        people: 3,
        arm: true,
        ..Options::default()
    })
    .unwrap();
    sim.step(500).unwrap();
    let told = [
        [-0.075, 0.181],
        [0.109, 0.002],
        [-0.154, -0.108],
        [0.173, 0.14],
    ];
    let near: Vec<[f64; 2]> = (sim.things().zip(told))
        .map(|((_, thing), off)| [thing.position_m.x + off[0], thing.position_m.y + off[1]])
        .collect();
    assert!(sim.tidy(&near, [-7.0, 0.0], 0.5));
    let (mut stage, mut times) = (None, 0);
    loop {
        sim.step(50).unwrap();
        let status = sim.status().unwrap();
        assert!(status.time_s < 600.0);
        let tidy = status.tidy.unwrap();
        let is = status.arm.and_then(|arm| arm.fetch?.stage);
        if is != stage && is == Some(fetch::Stage::Placing) {
            let [first, last] = [tidy.jobs[0].to_m, tidy.jobs[3].to_m];
            let along_rad = (last[1] - first[1]).atan2(last[0] - first[0]);
            let aslant = (status.heading_rad - along_rad).cos().abs();
            assert!(aslant < 0.2, "{aslant}");
            times += 1;
        }
        stage = is;
        if tidy.took_s.is_some() {
            break;
        }
    }
    assert!(times >= 4);
    let jobs = sim.status().unwrap().tidy.unwrap().jobs;
    for ((item, thing), job) in sim.things().zip(jobs) {
        let off = [0, 1].map(|i| thing.position_m.to_array()[i] - job.to_m[i]);
        assert!(off[0].hypot(off[1]) < 0.1, "{} {off:?}", item.name);
        // All four stand as they stood.
        assert!((thing.rotation * Vec3::Z).z > 0.95, "{}", item.name);
    }
}

#[test]
fn own_gait_has_the_legs_only_and_the_arm_stays_folded() {
    let mut sim = house_with_arm(1);
    sim.set_own(true, false).unwrap();
    let hand = |sim: &mut Sim| {
        let status = sim.status().unwrap();
        let poses = sim.poses().unwrap();
        let [x, y, z, ..] = poses.last_chunk::<7>().unwrap().map(f64::from);
        Vec3::new(x, y, z) - Vec3::from(status.position_m)
    };
    let before = hand(&mut sim);
    stand_on_own(&mut sim, 3.0);
    let (frame, ..) = sim.own_frame().unwrap();
    assert_eq!(frame.q.len(), 12);
    // Nor does it fetch.
    assert!(!sim.fetch([-6.0, 2.0], None, 0.5));
    assert_eq!(sim.status().unwrap().phase, Phase::Up);
    assert!((hand(&mut sim) - before).length() < 0.03);
}

#[test]
fn your_own_program_gets_the_errand_again_after_a_fall_and_keeps_its_grip() {
    let mut sim = house_with_arm(1);
    assert!(sim.set_own_nav(true, false));
    assert!(
        !sim.fetch([-6.0, 2.0], None, 0.5),
        "it does not take the task"
    );
    assert!(sim.set_own_nav(true, true));
    assert!(sim.fetch([-6.0, 2.0], Some([-7.0, 0.0]), 0.5));
    sim.step(50).unwrap();
    let (first, ..) = sim.own_nav_frame().unwrap();
    assert_eq!(first.task, Task::Fetch);
    let from_start = |at: Option<[f64; 2]>, x: f64, y: f64| {
        let [is_x, is_y] = at.unwrap();
        (is_x - x + course::START_X_M).hypot(is_y - y) < 0.1
    };
    assert!(from_start(first.goal, -6.0, 2.0) && from_start(first.to, -7.0, 0.0));
    // The hand keeps to its place while the body turns away under it.
    let at = [0.42, 0.0, -0.05];
    let reply = |command, hand, gripper| own_nav::Reply {
        command,
        hand,
        gripper: Some(gripper),
        ..own_nav::Reply::default()
    };
    let grip = |sim: &Sim| {
        let base = sim.plant().base_state();
        let frames = sim.poses().unwrap();
        let hand = frames.chunks(7).nth(17 + 5).unwrap();
        (
            base,
            Vec3::new(hand[0].into(), hand[1].into(), hand[2].into()),
        )
    };
    sim.own_nav_reply(reply(None, Some(at), own_nav::Gripper::Open))
        .unwrap();
    sim.step(700).unwrap();
    let (before, held_at) = grip(&sim);
    sim.own_nav_frame().unwrap();
    sim.own_nav_reply(reply(Some([0.0, 0.0, 0.3]), None, own_nav::Gripper::Close))
        .unwrap();
    sim.step(600).unwrap();
    let (after, still_at) = grip(&sim);
    assert!((after.heading_rad() - before.heading_rad()).abs() > 0.15);
    assert!((still_at - held_at).length() < 0.05, "{held_at} {still_at}");
    let (info, ..) = sim.own_nav_frame().unwrap();
    let arm = info.arm.unwrap();
    assert!(arm.reachable && arm.gap_m < 0.01, "{arm:?}");

    for falls in 1..=3 {
        sim.throw_down(falls).unwrap();
        assert!(sim.own_nav_frame().is_none());
        while sim.status().unwrap().phase != Phase::Up {
            sim.step(50).unwrap();
        }
        sim.step(50).unwrap();
        let (info, ..) = sim.own_nav_frame().unwrap();
        assert_eq!(info.resets as u64, falls);
        if falls < 3 {
            assert_eq!((info.task, info.goal), (Task::Fetch, first.goal));
            assert!(info.task_id > first.task_id);
        } else {
            assert_eq!(info.task, Task::Idle);
        }
    }
    let errand = sim.status().unwrap().arm.unwrap().fetch.unwrap();
    assert_eq!(errand.outcome, Some(fetch::Outcome::Fell));
    assert!(errand.took_s.is_some());
}

#[test]
fn it_tidies_up_and_leaves_alone_what_it_has_brought() {
    let mut sim = house_with_arm(2);
    let places: Vec<_> = (sim.things())
        .map(|(_, at)| [at.position_m.x + 0.1, at.position_m.y - 0.1])
        .collect();
    // The two nearest to the row.
    let away_m = |at: &[f64; 2]| (at[0] + 7.0).hypot(at[1]);
    let mut near: Vec<usize> = (0..places.len()).collect();
    near.sort_by(|a, b| away_m(&places[*a]).total_cmp(&away_m(&places[*b])));
    near.truncate(2);
    let places: Vec<_> = near.iter().map(|i| places[*i]).collect();
    assert!(!sim.tidy(&[], [-7.0, 0.0], 0.5));
    assert!(!sim.tidy(&places, [-30.0, 0.0], 0.5), "outside");
    assert!(sim.status().unwrap().tidy.is_none());
    assert!(sim.tidy(&places, [-7.0, 0.0], 0.5));
    let tidy = loop {
        sim.step(100).unwrap();
        let tidy = sim.status().unwrap().tidy.unwrap();
        if tidy.is_over() || sim.status().unwrap().time_s > 500.0 {
            break tidy;
        }
    };
    assert!(tidy.is_over());
    for (i, job) in near.into_iter().zip(&tidy.jobs) {
        let (item, at) = sim.things().nth(i).unwrap();
        let off_m = (at.position_m.x - job.to_m[0]).hypot(at.position_m.y - job.to_m[1]);
        assert_eq!(job.outcome, Some(fetch::Outcome::Brought), "{}", item.name);
        assert!(off_m < 0.2, "{} {off_m}", item.name);
    }
    // Driving by hand ends it.
    assert!(sim.tidy(&places[..1], [-7.0, 0.0], 0.5));
    sim.drive([0.0; 3]);
    assert!(sim.status().unwrap().tidy.is_none());
}

#[test]
fn your_own_program_is_told_of_the_row() {
    let mut sim = house_with_arm(1);
    assert!(sim.set_own_nav(true, true));
    let places = [[-4.0, 0.5], [-6.0, 2.0], [8.0, 1.0]];
    assert!(sim.tidy(&places, [-7.0, 0.0], 0.5));
    let answer = |status, reason: Option<&str>| own_nav::Reply {
        status: Some(status),
        reason: reason.map(str::to_owned),
        ..own_nav::Reply::default()
    };
    let mut goals = Vec::new();
    let mut last = 0;
    while !sim.status().unwrap().tidy.unwrap().is_over() {
        sim.step(50).unwrap();
        let Some((info, ..)) = sim.own_nav_frame() else {
            continue;
        };
        if info.task != Task::Fetch {
            continue;
        }
        let row = info.row.unwrap();
        assert!(info.task_id > last && info.to.is_some() && row.facing_rad.is_finite());
        last = info.task_id;
        goals.push((info.goal.unwrap(), row.done.len(), row.others.len()));
        // It gives the second one up at first.
        let gives_up = goals.len() == 2;
        let (status, reason) = if gives_up {
            (own_nav::Progress::Failed, Some("no"))
        } else {
            (own_nav::Progress::Done, None)
        };
        sim.own_nav_reply(answer(status, reason)).unwrap();
    }
    let counts: Vec<_> = goals
        .iter()
        .map(|(_, done, others)| (*done, *others))
        .collect();
    assert_eq!(counts, [(0, 2), (1, 1), (1, 1), (2, 0)]);
    // The nearest to the row first, and what failed again at the end.
    assert_eq!(goals[1].0, goals[3].0);
    assert!(goals[0].0[0] < goals[1].0[0] && goals[1].0[0] < goals[2].0[0]);
}
