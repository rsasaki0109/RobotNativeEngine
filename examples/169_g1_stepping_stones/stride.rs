//! A walk whose steps are chosen anew while it goes on.

use crate::eyes::Eyes;
use crate::route;
use g1_parkour::walk::{self, Foothold, Step, WalkPlan};

/// The first step is chosen this long before it.
const CHOSEN_S: f64 = 0.3;
/// How long both feet are down between steps, and a foot is in the air at the
/// least lift.
const DOUBLE_S: f64 = 0.14;
const SWING_S: f64 = 0.46;

/// A walk from one stand to the next.
#[derive(Debug)]
pub struct Walk {
    /// Where the feet stood at first, and where they are or are going.
    pub feet: [Foothold; 2],
    pub stance: [Foothold; 2],
    /// Steps with their foot in the air or down again, and when each lands.
    pub begun: Vec<Step>,
    pub lands: Vec<f64>,
    /// Steps to follow.
    pub meant: Vec<(usize, Foothold)>,
    pub plan: WalkPlan,
    /// Steps go no further than this; may change on the way.
    pub goal_x_m: f64,
    look_s: f64,
    /// The step it likes best.
    pub stride_m: f64,
    /// When to choose again.
    pub due: f64,
}

impl Walk {
    /// A walk from where the feet stand to `goal_x_m`, or as far toward it as
    /// there is ground, after looking for `look_s`.
    pub fn new(feet: [Foothold; 2], goal_x_m: f64, look_s: f64) -> Self {
        Self {
            feet,
            stance: feet,
            begun: Vec::new(),
            lands: Vec::new(),
            meant: Vec::new(),
            plan: WalkPlan::new(feet, walk::HEIGHT_M, Vec::new(), look_s),
            goal_x_m,
            look_s,
            stride_m: route::STRIDE_M,
            due: look_s - CHOSEN_S,
        }
    }

    /// The foot to stand on: the last put down, or at first the one ahead.
    pub fn stand(&self) -> usize {
        self.begun.last().map_or_else(
            || usize::from(self.stance[1].sole.x >= self.stance[0].sole.x),
            |step| step.foot,
        )
    }

    /// When the last step landed, or will.
    pub fn landed(&self) -> f64 {
        self.lands.last().copied().unwrap_or(self.look_s)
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
    pub fn choose(&mut self, eyes: &Eyes, t: f64) {
        let soles = self.stance.map(|foot| foot.sole);
        let mut ahead = route::plan(
            eyes,
            self.stand(),
            soles,
            &self.meant,
            self.goal_x_m,
            self.stride_m,
        );
        if ahead.is_empty() {
            ahead.clone_from(&self.meant);
        }
        let steps = self.steps(eyes, &ahead);
        let lift_off = self.landed() + DOUBLE_S;
        if ahead.is_empty() || t < lift_off {
            self.plan = WalkPlan::new(self.feet, walk::HEIGHT_M, steps, self.look_s);
            self.due = if ahead.is_empty() {
                f64::INFINITY
            } else {
                lift_off
            };
            self.meant = ahead;
            return;
        }
        let step = steps[self.begun.len()];
        self.plan = WalkPlan::new(self.feet, walk::HEIGHT_M, steps, self.look_s);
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
pub fn swinging(foot: usize, to: Foothold, lift_m: f64, wait: f64) -> Step {
    Step {
        foot,
        to,
        double_s: DOUBLE_S,
        swing_s: SWING_S + 1.6 * (lift_m - route::LIFT_M[0]) + 0.6 * wait,
        lift_m,
        wait,
    }
}
