//! What the legs can do, one after the other: stand, step somewhere, jump and
//! vault. The games' skills are made of this.

use crate::arena;
use g1_parkour::jump::{Jump, JumpGoal};
use g1_parkour::plant::{Plant, State, CONTROL_HZ};
use g1_parkour::vault::{Vault, VaultGoal};
use g1_parkour::walk::{self, standing_on, Foothold, Step, WalkPlan, Walker, FEET};
use rne_wbc::FrameTask;

/// Both feet are down so long between steps, and one is in the air so long.
const DOUBLE_S: f64 = 0.14;
const SWING_S: f64 = 0.46;
const LIFT_M: f64 = 0.08;
/// It stands so long before the first step, and to rest after the last.
const SETTLE_S: f64 = 0.3;
const REST_S: f64 = 0.5;

/// What they are doing.
#[derive(Clone, Debug)]
enum Doing {
    /// Standing, or stepping by a plan.
    Walk(WalkPlan),
    Jump(Box<Jump>),
    Vault(Box<Vault>),
    /// Nothing: it is down.
    Lie,
}

/// The legs, and the balance over them.
#[allow(missing_debug_implementations)] // It holds a controller.
pub struct Legs {
    /// Whole-body control.
    pub walker: Walker,
    /// Where the feet stand or are going.
    pub stance: [Foothold; 2],
    from: [Foothold; 2],
    begun: Vec<Step>,
    landed_s: f64,
    doing: Doing,
    t: f64,
    height_m: f64,
}

impl Legs {
    /// Standing on `feet`.
    pub fn new(plant: &Plant, feet: [Foothold; 2]) -> Self {
        let mut walker = Walker::new(&plant.bodies[0]);
        walker.over_edges = true;
        Self {
            walker,
            stance: feet,
            from: feet,
            begun: Vec::new(),
            landed_s: SETTLE_S - DOUBLE_S,
            doing: Doing::Walk(WalkPlan::new(feet, walk::HEIGHT_M, Vec::new(), SETTLE_S)),
            t: 0.0,
            height_m: walk::HEIGHT_M,
        }
    }

    /// With the body this high over the feet.
    #[must_use]
    pub fn at_height(mut self, height_m: f64) -> Self {
        self.height_m = height_m;
        self.doing = Doing::Walk(WalkPlan::new(self.stance, height_m, Vec::new(), SETTLE_S));
        self
    }

    /// Whether it stands at rest, and may jump, vault or go.
    pub fn at_rest(&self) -> bool {
        matches!(self.doing, Doing::Walk(_)) && self.t > self.landed_s + REST_S
    }

    /// Whether a step may be chosen in the next few control steps. A player who
    /// sees this and says where to in the same moment is in time.
    pub fn step_is_due(&self, ticks: usize) -> bool {
        let into = self.t - (self.landed_s + DOUBLE_S);
        let soon = !self.begun.is_empty() && (-(ticks as f64) / CONTROL_HZ..0.001).contains(&into);
        matches!(self.doing, Doing::Walk(_)) && (soon || self.at_rest())
    }

    /// Whether the next step may be chosen now: at rest, or at the moment a
    /// foot is to leave the ground.
    pub fn may_step(&self) -> bool {
        matches!(self.doing, Doing::Walk(_))
            && (self.at_rest() || !self.begun.is_empty() && self.at_lift_off())
    }

    fn at_lift_off(&self) -> bool {
        let into = self.t - (self.landed_s + DOUBLE_S);
        (0.0..1.0 / CONTROL_HZ).contains(&into)
    }

    /// The foot to move next: the other one than last, or the one behind.
    pub fn next_foot(&self) -> usize {
        self.begun.last().map_or_else(
            || usize::from(self.stance[1].sole.x < self.stance[0].sole.x),
            |step| 1 - step.foot,
        )
    }

    /// Whether it is off the ground in a jump or a vault.
    pub fn in_air(&self) -> bool {
        match &self.doing {
            Doing::Jump(jump) => jump.airborne(),
            Doing::Vault(vault) => vault.airborne(),
            _ => false,
        }
    }

    /// Whether it jumps or vaults.
    pub fn leaps(&self) -> bool {
        matches!(self.doing, Doing::Jump(_) | Doing::Vault(_))
    }

    /// Begins a step when [`Self::may_step`]; the plan goes on with `then`,
    /// which may still be chosen otherwise.
    pub fn step(&mut self, plant: &Plant, state: &State, to: Foothold, then: &[Foothold]) {
        let foot = self.next_foot();
        let mut steps_from_s = self.landed_s;
        if self.at_rest() {
            self.from = standing_on(&plant.bodies[0], state, self.stance);
            self.begun.clear();
            self.t = 0.0;
            steps_from_s = SETTLE_S;
        }
        let from = self.stance[foot].sole;
        self.begun.push(step(foot, from.y, to));
        self.stance[foot] = to;
        self.landed_s = steps_from_s + DOUBLE_S + self.begun[self.begun.len() - 1].swing_s;
        let mut steps = self.begun.clone();
        let mut next = 1 - foot;
        let mut at = self.stance;
        for to in then {
            steps.push(step(next, at[next].sole.y, *to));
            at[next] = *to;
            next = 1 - next;
        }
        self.doing = Doing::Walk(WalkPlan::new(self.from, self.height_m, steps, SETTLE_S));
    }

    /// Goes on to stand where the feet are, when the plan had meant more.
    fn stay(&mut self) {
        if !self.begun.is_empty() && self.at_lift_off() {
            let steps = self.begun.clone();
            self.doing = Doing::Walk(WalkPlan::new(self.from, self.height_m, steps, SETTLE_S));
        }
    }

    /// Jumps, when at rest.
    pub fn jump(&mut self, plant: &Plant, state: &State, goal: JumpGoal) {
        let feet = standing_on(&plant.bodies[0], state, self.stance);
        self.doing = Doing::Jump(Box::new(Jump::new(state, feet, goal)));
        self.stance = goal.to;
        self.t = 0.0;
    }

    /// Vaults, when at rest.
    pub fn vault(&mut self, plant: &Plant, state: &State, goal: VaultGoal) {
        let vault = Vault::new(&plant.bodies[0], state, self.stance, goal);
        self.doing = Doing::Vault(Box::new(vault));
        self.stance = goal.to;
        self.t = 0.0;
    }

    /// It has fallen.
    pub fn lie(&mut self) {
        self.doing = Doing::Lie;
    }

    /// Torques for the next control step, with tasks for the arms.
    pub fn control(&mut self, plant: &Plant, state: &State, arms: Vec<FrameTask>) -> Vec<f64> {
        // Nobody chose a next step.
        self.stay();
        let body = &plant.bodies[0];
        let t = self.t;
        self.t += 1.0 / CONTROL_HZ;
        let touching = plant.touching(&FEET);
        let (torque, over) = match &mut self.doing {
            Doing::Walk(plan) => {
                self.walker.extra = arms;
                let last = plan.duration_s() - 2.0 / CONTROL_HZ;
                return self.walker.control(body, state, plan, t.min(last)).0;
            }
            Doing::Jump(jump) => (
                jump.control(&self.walker, body, touching, state, t).0,
                jump.done(t),
            ),
            Doing::Vault(vault) => (
                vault.control(&self.walker, body, touching, state, t).0,
                vault.done(t),
            ),
            Doing::Lie => return arena::slack(body, state),
        };
        if over {
            self.stance = standing_on(body, state, self.stance);
            self.from = self.stance;
            self.begun.clear();
            // It has come to rest already.
            self.t = 0.0;
            self.landed_s = -REST_S;
            self.doing = Doing::Walk(WalkPlan::new(
                self.stance,
                self.height_m,
                Vec::new(),
                SETTLE_S,
            ));
        }
        torque
    }
}

fn step(foot: usize, from_m: f64, to: Foothold) -> Step {
    let lift_m = LIFT_M + (to.sole.y - from_m).max(0.0);
    Step {
        foot,
        to,
        double_s: DOUBLE_S,
        swing_s: SWING_S + 1.6 * (lift_m - LIFT_M),
        lift_m,
        wait: 0.0,
    }
}
