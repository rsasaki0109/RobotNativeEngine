//! Looking, choosing the next steps, and taking the first of them, over and
//! over.

use crate::eyes::{Eyes, SOLE_HALF_M};
use crate::field::{Field, DECK_M, GOAL_X_M, START_X_M};
use crate::film;
use crate::route;
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::stage::Recorder;
use g1_parkour::vault;
use g1_parkour::walk::{self, soles, Foothold, Step, WalkPlan, Walker, FEET};
use rne_math::Vec3;
use std::path::PathBuf;

const HALF_STANCE_M: f64 = 0.1185;
/// How long it looks before the first step, and when it chooses that.
const LOOK_S: f64 = 1.6;
const CHOOSE_S: f64 = 1.3;
/// How long both feet are down between steps, and a foot is in the air at the
/// least lift.
const DOUBLE_S: f64 = 0.14;
const SWING_S: f64 = 0.46;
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

/// A walk from one stand to the next.
struct Walk {
    /// Where the feet stood at first, and where they are or are going.
    feet: [Foothold; 2],
    stance: [Foothold; 2],
    /// Steps with their foot in the air or down again, and when each lands.
    begun: Vec<Step>,
    lands: Vec<f64>,
    /// Steps to follow.
    meant: Vec<(usize, Foothold)>,
    plan: WalkPlan,
    /// When to choose again.
    due: f64,
}

impl Walk {
    fn new(feet: [Foothold; 2]) -> Self {
        Self {
            feet,
            stance: feet,
            begun: Vec::new(),
            lands: Vec::new(),
            meant: Vec::new(),
            plan: WalkPlan::new(feet, walk::HEIGHT_M, Vec::new(), LOOK_S),
            due: CHOOSE_S,
        }
    }

    /// The foot to stand on: the last put down, or at first the one ahead.
    fn stand(&self) -> usize {
        self.begun.last().map_or_else(
            || usize::from(self.stance[1].sole.x >= self.stance[0].sole.x),
            |step| step.foot,
        )
    }

    /// When the last step landed, or will.
    fn landed(&self) -> f64 {
        self.lands.last().copied().unwrap_or(LOOK_S)
    }

    /// The steps begun and those `ahead`, each high enough for what is seen
    /// on its way.
    fn steps(&self, eyes: &Eyes, ahead: &[(usize, Foothold)]) -> Vec<Step> {
        let mut steps = self.begun.clone();
        let mut then = self.stance;
        for (foot, to) in ahead {
            let (lift_m, wait) = route::clearing(eyes, then[*foot].sole, to.sole);
            steps.push(swinging(*foot, *to, lift_m, wait));
            then[*foot] = *to;
        }
        steps
    }

    /// Chooses the steps ahead at `t`; when a foot is due to leave the
    /// ground, the first of them is begun.
    fn choose(&mut self, eyes: &Eyes, t: f64) {
        let soles = self.stance.map(|foot| foot.sole);
        let mut ahead = route::plan(eyes, self.stand(), soles, &self.meant, GOAL_X_M);
        if ahead.is_empty() {
            ahead.clone_from(&self.meant);
        }
        let steps = self.steps(eyes, &ahead);
        let lift_off = self.landed() + DOUBLE_S;
        if ahead.is_empty() || t < lift_off {
            self.plan = WalkPlan::new(self.feet, walk::HEIGHT_M, steps, LOOK_S);
            self.due = if ahead.is_empty() {
                f64::INFINITY
            } else {
                lift_off
            };
            self.meant = ahead;
            return;
        }
        let step = steps[self.begun.len()];
        self.plan = WalkPlan::new(self.feet, walk::HEIGHT_M, steps, LOOK_S);
        self.begun.push(step);
        self.stance[step.foot] = step.to;
        self.lands.push(lift_off + step.swing_s);
        self.meant = ahead[1..].to_vec();
        self.due = if self.meant.is_empty() {
            f64::INFINITY
        } else {
            self.landed() + DOUBLE_S
        };
    }
}

/// A step with the time that its lift takes.
fn swinging(foot: usize, to: Foothold, lift_m: f64, wait: f64) -> Step {
    Step {
        foot,
        to,
        double_s: DOUBLE_S,
        swing_s: SWING_S + 1.6 * (lift_m - route::LIFT_M[0]) + 0.6 * wait,
        lift_m,
        wait,
    }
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
        std::fs::write(&scene, field.scene_toml(&robot.display().to_string())).expect("scene");
        let mut plant = Plant::load(&scene);
        std::fs::remove_file(&scene).expect("remove the scene");
        vault::add_contact_shapes(&mut plant);
        for name in FEET {
            assert!(plant.sim.set_named_collider_friction(name, 1.0));
        }
        walk::set_down(&mut plant, 0, start());
        let mut walker = Walker::new(&plant.bodies[0]);
        walker.over_edges = true;
        Self {
            walker,
            eyes: Eyes::new(&plant, seed),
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
        let mut walk = Walk::new(walk::standing_on(&self.plant.bodies[0], &state, *stance));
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
        let Some((height, _, stone)) = self.field.under(to.x, to.z) else {
            report.height_error_m = f64::INFINITY;
            return;
        };
        report.height_error_m = report.height_error_m.max((height - to.y).abs());
        let lean = stone.lean_rad[0].hypot(stone.lean_rad[1]);
        report.worst_lean_rad = report.worst_lean_rad.max(lean);
        for (x, z) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
            let corner = landed + Vec3::new(x * SOLE_HALF_M[0], 0.0, z * SOLE_HALF_M[1]);
            let room = self.field.room(corner.x, corner.z, to.y);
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
