use rne_legged_sim::course::{self, Kind};
use rne_legged_sim::sim::{Options, Phase, Sim, Status};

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
    let runs = Kind::ALL
        .map(|kind| std::thread::spawn(move || walk(&mut sim(kind, kind.levels()[1]), 0.5, 60.0)));
    for (kind, run) in Kind::ALL.into_iter().zip(runs) {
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
    let mut sim = sim(Kind::Slope, 20.0);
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
    for kind in Kind::ALL {
        let terrain = course::terrain(kind, f64::INFINITY, 3);
        for x in [course::START_X_M, -7.2, course::FINISH_X_M, 9.0] {
            assert_eq!(height(&terrain, x), 0.0, "{kind:?} at {x}");
        }
    }
    let stairs = course::terrain(Kind::Stairs, 10.0, 1);
    assert!((height(&stairs, 0.0) - 0.5).abs() < 1e-9);
    assert!((height(&stairs, -2.5) - 0.1).abs() < 1e-9);
    let slope = course::terrain(Kind::Slope, 10.0, 1);
    assert!((height(&slope, 0.0) - 4.0 * 10f64.to_radians().tan()).abs() < 1e-9);
}
