//! Looking, walking as far as steps go, and jumping or vaulting where they
//! end.

use crate::leap::{self, Leap};
use crate::wall::{self, Wall};
use crate::{skill, trial};
use g1_parkour::jump::{Jump, JumpGoal};
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::stage::Recorder;
use g1_parkour::vault::{self, Vault};
use g1_parkour::walk::{self, soles, standing_on, Foothold, Step, WalkPlan, Walker, FEET};
use g1_stepping_stones::eyes::Eyes;
use g1_stepping_stones::field::{self, Stone};
use g1_stepping_stones::film::{self, Overlay};
use g1_stepping_stones::route;
use g1_stepping_stones::stride::{swinging, Walk};
use rne_math::Vec3;

/// How long it looks at first, and wherever it stops.
const LOOK_S: [f64; 2] = [1.6, 0.5];
/// The step it likes best. Longer ones, one after the other, tip it over.
const STRIDE_M: f64 = 0.22;
/// Room it leaves before a wall it cannot vault yet.
const ROOM_M: f64 = 0.45;
/// Looks from one place before giving up, and the longest run.
const LOOKS: u32 = 6;
const LIMIT_S: f64 = 80.0;

/// How a run ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    Arrived,
    /// Saw no way on, and stands.
    Stopped,
    FellWalking,
    FellJumping,
    FellVaulting,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub end: End,
    pub steps: usize,
    /// How far and how high each jump went, and how far off the worse foot
    /// came to stand.
    pub jumps: Vec<[f64; 3]>,
    /// How high and how thick each wall was on the map, and how far off the
    /// worse foot came to stand behind it.
    pub vaults: Vec<[f64; 3]>,
    /// How long only the hands touched anything.
    pub on_hands_s: f64,
    pub seconds: f64,
    pub reached_x_m: f64,
    /// Worst error of the height that a foothold was believed to have.
    pub height_error_m: f64,
    /// Most that a platform it stepped on leans.
    pub worst_lean_rad: f64,
    pub torque_share: f64,
    pub bumped: Option<&'static str>,
}

#[allow(missing_debug_implementations)] // It holds a whole simulation.
pub struct Runner {
    blocks: Vec<Stone>,
    goal_x_m: f64,
    plant: Plant,
    walker: Walker,
    eyes: Eyes,
    pub film: Recorder,
    overlay: Overlay,
    stance: [Foothold; 2],
    report: Report,
}

struct Fallen;

/// Something to cross that steps do not.
#[derive(Clone, Copy, Debug)]
enum Over {
    Gap(Leap),
    Wall(Wall),
}

impl Over {
    fn from(&self) -> [Foothold; 2] {
        match self {
            Self::Gap(leap) => leap.from,
            Self::Wall(wall) => wall.from,
        }
    }

    fn to(&self) -> [Foothold; 2] {
        match self {
            Self::Gap(leap) => leap.to,
            Self::Wall(wall) => wall.goal().to,
        }
    }
}

impl Runner {
    /// The robot with its feet around `start`, on ground that goes on level
    /// for a meter, among `blocks`.
    pub fn new(seed: u64, blocks: Vec<Stone>, start: Vec3, goal_x_m: f64, wanted: bool) -> Self {
        let stance = trial::pair(start.x, start.y);
        let plant = trial::plant_on(&blocks, stance);
        let mut walker = Walker::new(&plant.bodies[0]);
        walker.over_edges = true;
        Self {
            eyes: Eyes::new(&plant, seed, start, goal_x_m),
            blocks,
            goal_x_m,
            walker,
            plant,
            film: Recorder::new(wanted),
            overlay: Overlay::default(),
            stance,
            report: Report {
                end: End::Stopped,
                steps: 0,
                jumps: Vec::new(),
                vaults: Vec::new(),
                on_hands_s: 0.0,
                seconds: 0.0,
                reached_x_m: start.x,
                height_error_m: 0.0,
                worst_lean_rad: 0.0,
                torque_share: 0.0,
                bumped: None,
            },
        }
    }

    pub fn run(&mut self) -> Report {
        self.report.end = self.cross();
        self.report.clone()
    }

    fn cross(&mut self) -> End {
        let mut looks = 0;
        let mut look_s = LOOK_S[0];
        while looks < LOOKS && self.report.seconds < LIMIT_S {
            let before = leap::middle(&self.stance).x;
            if self.walk(look_s).is_err() {
                return End::FellWalking;
            }
            look_s = LOOK_S[1];
            let goal = self.goal_x_m;
            if self
                .stance
                .iter()
                .all(|foot| route::at_goal(foot.sole.x, goal))
            {
                return End::Arrived;
            }
            let at = leap::middle(&self.stance);
            let over = self.over(at);
            let way = over.and_then(|over| Some((over, leap::way(&self.eyes, at, over.from())?)));
            if let Some((over, way)) = way {
                if self.pairs(&way, over.to()).is_err() {
                    return End::FellWalking;
                }
                match over {
                    Over::Gap(leap) if self.jump(&leap).is_err() => return End::FellJumping,
                    Over::Wall(wall) if self.vault(&wall).is_err() => return End::FellVaulting,
                    _ => {}
                }
                looks = 0;
            } else if at.x > before + 0.1 {
                looks = 0;
            } else {
                looks += 1;
            }
        }
        End::Stopped
    }

    /// Walks as far toward the goal as it sees footholds.
    fn walk(&mut self, look_s: f64) -> Result<(), Fallen> {
        let state = self.plant.state(0);
        let feet = standing_on(&self.plant.bodies[0], &state, self.stance);
        let mut walk = Walk::new(feet, self.goal_x_m, look_s);
        walk.stride_m = STRIDE_M;
        let mut checked = 0;
        for k in 0_u64.. {
            let t = k as f64 / CONTROL_HZ;
            let state = self.plant.state(0);
            if t >= walk.due {
                walk.goal_x_m = self.aim(&walk);
                walk.choose(&self.eyes, t);
            }
            let (torque, _) = self
                .walker
                .control(&self.plant.bodies[0], &state, &walk.plan, t);
            self.stance = walk.stance;
            self.act(&state, torque, &walk.meant)?;
            if walk.lands.get(checked).is_some_and(|land| t > land + 0.06) {
                self.check(walk.begun[checked].to);
                self.report.steps += 1;
                checked += 1;
            }
            let rest = if walk.begun.is_empty() { 0.0 } else { 0.5 };
            if walk.due.is_infinite() && t > walk.landed() + rest {
                break;
            }
        }
        Ok(())
    }

    /// What to cross next where steps end: the nearer of a gap and a wall.
    fn over(&self, at: Vec3) -> Option<Over> {
        let gap = leap::choose(&self.eyes, at).map(Over::Gap);
        let wall = wall::choose(&self.eyes, at).map(Over::Wall);
        let near = |over: &Over| leap::middle(&over.from()).x;
        gap.into_iter()
            .chain(wall)
            .min_by(|a, b| near(a).total_cmp(&near(b)))
    }

    /// How far to walk: to where a jump begins, if steps do not lead past it.
    fn aim(&self, walk: &Walk) -> f64 {
        // No step leads past a wall.
        let at = leap::middle(&walk.stance);
        let goal = wall::choose(&self.eyes, at).map_or(self.goal_x_m, |wall| {
            leap::middle(&wall.from).x.min(self.goal_x_m)
        });
        let goal = goal.min(wall::free_to(&self.eyes, at) - ROOM_M);
        let soles = walk.stance.map(|foot| foot.sole);
        let steps = route::plan(
            &self.eyes,
            walk.stand(),
            soles,
            &walk.meant,
            goal,
            walk.stride_m,
        );
        let furthest = steps
            .last()
            .map_or(soles[0].x.max(soles[1].x), |(_, foot)| foot.sole.x);
        if steps.len() == route::AHEAD || route::at_goal(furthest, goal) {
            return goal;
        }
        self.over(at)
            .filter(|over| leap::middle(&over.to()).x > furthest + 0.15)
            .map_or(goal, |over| leap::middle(&over.from()).x)
    }

    /// Steps over pairs of footholds to where a jump begins.
    fn pairs(&mut self, way: &[[Foothold; 2]], after: [Foothold; 2]) -> Result<(), Fallen> {
        let state = self.plant.state(0);
        let feet = standing_on(&self.plant.bodies[0], &state, self.stance);
        let mut stance = self.stance;
        let mut steps: Vec<Step> = Vec::new();
        for to in way {
            // The foot on the side it goes to leads, or the one behind.
            let aside = leap::middle(to).z - leap::middle(&stance).z;
            let lead = if aside.abs() > 0.03 {
                usize::from(aside > 0.0)
            } else {
                usize::from(stance[1].sole.x < stance[0].sole.x)
            };
            for foot in [lead, 1 - lead] {
                if (to[foot].sole - stance[foot].sole).length() < 0.01 {
                    continue;
                }
                let (lift_m, wait) = route::clearing(&self.eyes, stance[foot].sole, to[foot].sole);
                steps.push(swinging(foot, to[foot], lift_m, wait));
                stance[foot] = to[foot];
            }
        }
        let meant: Vec<(usize, Foothold)> = steps
            .iter()
            .map(|step| (step.foot, step.to))
            .chain([(0, after[0]), (1, after[1])])
            .collect();
        let count = steps.len();
        let plan = WalkPlan::new(feet, walk::HEIGHT_M, steps.clone(), 0.3);
        for k in 0..(plan.duration_s() * CONTROL_HZ) as usize {
            let t = k as f64 / CONTROL_HZ;
            let state = self.plant.state(0);
            let (torque, _) = self.walker.control(&self.plant.bodies[0], &state, &plan, t);
            self.act(&state, torque, &meant)?;
        }
        for step in &steps {
            self.check(step.to);
        }
        self.report.steps += count;
        self.stance = stance;
        Ok(())
    }

    fn jump(&mut self, leap: &Leap) -> Result<(), Fallen> {
        let state = self.plant.state(0);
        let feet = standing_on(&self.plant.bodies[0], &state, self.stance);
        let (_, up) = leap.size();
        // From where the feet really are.
        let far = leap::middle(&leap.to).x - leap::middle(&feet).x;
        let goal = JumpGoal {
            to: leap.to,
            clear_x_m: None,
            style: skill::style(far, up),
        };
        let mut jump = Jump::new(&state, feet, goal);
        let meant = [(0, leap.to[0]), (1, leap.to[1])];
        let mut t = 0.0;
        while !jump.done(t) {
            let state = self.plant.state(0);
            let touching = self.plant.touching(&FEET);
            let body = &self.plant.bodies[0];
            let (torque, _) = jump.control(&self.walker, body, touching, &state, t);
            self.act(&state, torque, &meant)?;
            t += 1.0 / CONTROL_HZ;
        }
        let off_m = self.landed(leap.to);
        self.report.jumps.push([far, up, off_m]);
        Ok(())
    }

    fn vault(&mut self, wall: &Wall) -> Result<(), Fallen> {
        let goal = wall.goal();
        let state = self.plant.state(0);
        let mut vault = Vault::new(&self.plant.bodies[0], &state, self.stance, goal);
        let meant = [(0, goal.to[0]), (1, goal.to[1])];
        let mut t = 0.0;
        while !vault.done(t) {
            let state = self.plant.state(0);
            let touching = self.plant.touching(&FEET);
            if vault.airborne() && !touching && self.plant.touching(&vault::HANDS) {
                self.report.on_hands_s += 1.0 / CONTROL_HZ;
            }
            let body = &self.plant.bodies[0];
            let (torque, _) = vault.control(&self.walker, body, touching, &state, t);
            self.act(&state, torque, &meant)?;
            t += 1.0 / CONTROL_HZ;
        }
        let (high, thick) = wall.size();
        let off_m = self.landed(goal.to);
        self.report.vaults.push([high, thick, off_m]);
        Ok(())
    }

    /// Takes the feet to stand where they came down, and says how far from
    /// their places `to` that is.
    fn landed(&mut self, to: [Foothold; 2]) -> f64 {
        let landed = soles(&self.plant.bodies[0], &self.plant.state(0));
        for foot in to {
            self.check(foot);
        }
        self.stance = [0, 1].map(|foot| Foothold {
            sole: Vec3::new(landed[foot].x, to[foot].sole.y, landed[foot].z),
            yaw: 0.0,
        });
        let off = [0, 1].map(|foot| (landed[foot] - to[foot].sole).length());
        off[0].max(off[1])
    }

    fn act(
        &mut self,
        state: &State,
        torque: Vec<f64>,
        meant: &[(usize, Foothold)],
    ) -> Result<(), Fallen> {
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
        let (eyes, overlay, stance) = (&self.eyes, &mut self.overlay, &self.stance);
        self.film.record(&self.plant, state.com, film::SHOT, || {
            overlay.items(eyes, stance, meant)
        });
        let up = state.motions[self.walker.torso].world_transform.rotation * Vec3::Z;
        let lowest = self.stance[0].sole.y.min(self.stance[1].sole.y);
        let lowest = meant
            .iter()
            .map(|(_, foot)| foot.sole.y)
            .fold(lowest, f64::min);
        if state.com.y < lowest + 0.30 || up.y < -0.2 {
            return Err(Fallen);
        }
        Ok(())
    }

    /// Checks a foothold just used against the true course.
    fn check(&mut self, to: Foothold) {
        let report = &mut self.report;
        let Some((height, _, stone)) = field::under(&self.blocks, to.sole.x, to.sole.z) else {
            report.height_error_m = f64::INFINITY;
            return;
        };
        report.height_error_m = report.height_error_m.max((height - to.sole.y).abs());
        let lean = stone.lean_rad[0].hypot(stone.lean_rad[1]);
        report.worst_lean_rad = report.worst_lean_rad.max(lean);
    }
}
