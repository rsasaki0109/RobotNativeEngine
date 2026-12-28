//! Looking, choosing the next steps, and taking the first of them, over and
//! over.

use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::stage::Recorder;
use g1_parkour::vault;
use g1_parkour::walk::{self, soles, Foothold, Step, Walker, FEET};
use g1_stepping_stones::eyes::{Eyes, SOLE_HALF_M};
use g1_stepping_stones::field::{self, Field, DECK_M, GOAL_X_M, START_X_M};
use g1_stepping_stones::stride::Walk;
use g1_stepping_stones::{film, route};
use rne_math::Vec3;
use std::path::PathBuf;

const HALF_STANCE_M: f64 = 0.1185;
/// How long it looks before the first step.
const LOOK_S: f64 = 1.6;
/// Looks from one place before giving up, and the time after which it does
/// not try again.
const LOOKS: u32 = 4;
const LIMIT_S: f64 = 25.0;
/// The center of mass this far over the water means that it fell.
const FALLEN_M: f64 = DECK_M + 0.23;

/// How a run ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum End {
    /// Both feet at the goal.
    Arrived,
    /// Saw no way on, and stands.
    Stopped,
    Fell,
}

/// How a run went.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Report {
    pub(crate) end: End,
    pub(crate) steps: usize,
    pub(crate) seconds: f64,
    pub(crate) reached_x_m: f64,
    /// Worst error of the height that a foothold was believed to have.
    pub(crate) height_error_m: f64,
    /// Furthest a foot came down from its place.
    pub(crate) landing_error_m: f64,
    /// Furthest a corner of a sole stood out over an edge.
    pub(crate) overhang_m: f64,
    /// Most that a stone it stepped on leans.
    pub(crate) worst_lean_rad: f64,
    /// Worst share of a motor's torque limit in use.
    pub(crate) torque_share: f64,
    /// A link other than the feet that touched something.
    pub(crate) bumped: Option<&'static str>,
}

/// The robot in its field.
#[allow(missing_debug_implementations)] // It holds a whole simulation.
pub(crate) struct Runner {
    pub(crate) field: Field,
    plant: Plant,
    walker: Walker,
    eyes: Eyes,
    pub(crate) film: Recorder,
    overlay: film::Overlay,
    report: Report,
}

impl Runner {
    pub(crate) fn new(seed: u64, wanted: bool) -> Self {
        let field = Field::new(seed);
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let robot = root.join("assets/robots/unitree_g1_fused.rne.robot.toml");
        let scenes = root.join("target/g1-stepping-stones");
        std::fs::create_dir_all(&scenes).expect("scene directory");
        // Tests may run the same seed at the same time.
        static SCENES: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let number = SCENES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let scene = scenes.join(format!("{}-{number}.rne.scene.toml", std::process::id()));
        std::fs::write(
            &scene,
            field::scene_toml(seed, &field.stones, &robot.display().to_string()),
        )
        .expect("scene");
        let mut plant = Plant::load(&scene);
        std::fs::remove_file(&scene).expect("remove the scene");
        vault::add_contact_shapes(&mut plant, &vault::GUARDS);
        for name in FEET {
            assert!(plant.sim.set_named_collider_friction(name, 1.0));
        }
        walk::set_down(&mut plant, 0, start());
        let mut walker = Walker::new(&plant.bodies[0]);
        walker.over_edges = true;
        Self {
            walker,
            eyes: Eyes::new(&plant, seed, Vec3::new(START_X_M, DECK_M, 0.0), GOAL_X_M),
            field,
            plant,
            film: Recorder::new(wanted),
            overlay: film::Overlay::default(),
            report: Report {
                end: End::Stopped,
                steps: 0,
                seconds: 0.0,
                reached_x_m: START_X_M,
                height_error_m: 0.0,
                landing_error_m: 0.0,
                overhang_m: 0.0,
                worst_lean_rad: 0.0,
                torque_share: 0.0,
                bumped: None,
            },
        }
    }

    /// Walks until the goal, until there is no way on, or until it falls.
    pub(crate) fn run(&mut self) -> Report {
        let mut stance = start();
        let mut looks = 0;
        loop {
            let before = self.report.reached_x_m;
            let end = self.walk(&mut stance);
            looks = if self.report.reached_x_m > before + 0.1 {
                1
            } else {
                looks + 1
            };
            // Another look from here may show a way.
            if end != End::Stopped || looks >= LOOKS || self.report.seconds > LIMIT_S {
                self.report.end = end;
                return self.report.clone();
            }
        }
    }

    /// Looks, and then walks as far as it sees a way.
    fn walk(&mut self, stance: &mut [Foothold; 2]) -> End {
        let state = self.plant.state(0);
        let mut walk = Walk::new(
            walk::standing_on(&self.plant.bodies[0], &state, *stance),
            GOAL_X_M,
            LOOK_S,
        );
        let mut checked = 0;
        for k in 0_u64.. {
            let t = k as f64 / CONTROL_HZ;
            let state = self.plant.state(0);
            if t >= walk.due {
                walk.choose(&self.eyes, t);
            }
            let (torque, _) = self
                .walker
                .control(&self.plant.bodies[0], &state, &walk.plan, t);
            self.act(&state, torque, &walk);
            // Where the last foot came down shows once it bears weight.
            if walk.lands.get(checked).is_some_and(|land| t > land + 0.06) {
                self.check(&walk.begun[checked]);
                checked += 1;
            }
            if state.com.y < FALLEN_M {
                return End::Fell;
            }
            if walk.due.is_infinite() && t > walk.landed() + 1.2 {
                break;
            }
        }
        *stance = walk.stance;
        let there = |foot: &Foothold| route::at_goal(foot.sole.x, GOAL_X_M);
        if stance.iter().all(there) {
            End::Arrived
        } else {
            End::Stopped
        }
    }

    fn act(&mut self, state: &State, torque: Vec<f64>, walk: &Walk) {
        let limits = &self.plant.bodies[0].torque_limit_nm;
        for (torque, limit) in torque.iter().zip(limits) {
            self.report.torque_share = self.report.torque_share.max(torque.abs() / limit);
        }
        self.report.seconds += 1.0 / CONTROL_HZ;
        self.report.reached_x_m = state.com.x;
        self.plant.step(&[torque]);
        self.overlay.stale |= self.eyes.look(&self.plant);
        if let Some(link) = vault::bumping(&self.plant) {
            self.report.bumped.get_or_insert(link);
        }
        let (eyes, overlay) = (&self.eyes, &mut self.overlay);
        self.film.record(&self.plant, state.com, film::SHOT, || {
            overlay.items(eyes, &walk.stance, &walk.meant)
        });
    }

    /// Checks a step just taken against the true field.
    fn check(&mut self, step: &Step) {
        let landed = soles(&self.plant.bodies[0], &self.plant.state(0))[step.foot];
        let to = step.to.sole;
        let report = &mut self.report;
        report.steps += 1;
        report.landing_error_m = report.landing_error_m.max((landed - to).length());
        let Some((height, _, stone)) = field::under(&self.field.stones, to.x, to.z) else {
            report.height_error_m = f64::INFINITY;
            return;
        };
        report.height_error_m = report.height_error_m.max((height - to.y).abs());
        let lean = stone.lean_rad[0].hypot(stone.lean_rad[1]);
        report.worst_lean_rad = report.worst_lean_rad.max(lean);
        for (x, z) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
            let corner = landed + Vec3::new(x * SOLE_HALF_M[0], 0.0, z * SOLE_HALF_M[1]);
            let room = field::room(&self.field.stones, corner.x, corner.z, to.y);
            report.overhang_m = report.overhang_m.max(-room);
        }
    }
}

fn start() -> [Foothold; 2] {
    [-HALF_STANCE_M, HALF_STANCE_M].map(|z| Foothold {
        sole: Vec3::new(START_X_M, DECK_M, z),
        yaw: 0.0,
    })
}
