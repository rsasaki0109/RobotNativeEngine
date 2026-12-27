//! Feeling the floor: what pushes on the soles, from the torques of the legs'
//! motors and how the legs move. The feet have no sensors.

use crate::arm::CONTROL_HZ;
use crate::stance::{Moving, BASE, SOLE};
use rne_dynamics::{mass_matrix, non_linear_effects, ArticulatedModel, DenseMatrix};
use rne_ecs::Entity;

/// Over how long the noisy speeds are smoothed.
const SMOOTH_S: f64 = 0.01;

/// The sense of touch of both legs.
#[derive(Clone, Debug)]
pub(crate) struct Touch {
    feet: [Entity; 2],
    /// Coordinates of each leg's joints.
    legs: [Vec<usize>; 2],
    /// Smoothed speeds, and torques of the motors without what the robot's own
    /// weight and speed take.
    speeds: Vec<f64>,
    torques: Vec<f64>,
}

impl Touch {
    /// Begins at rest, the motors just carrying the robot.
    pub(crate) fn new(feet: [Entity; 2], legs: [Vec<usize>; 2], now: &Moving) -> Self {
        Self {
            feet,
            legs,
            speeds: now.qd.clone(),
            torques: Vec::new(),
        }
    }

    /// How hard the floor pushes each foot up, in newtons, a control step
    /// after the motors were given these torques.
    pub(crate) fn feel(
        &mut self,
        model: &ArticulatedModel,
        now: &Moving,
        torque_nm: &[f64],
    ) -> [f64; 2] {
        let own = non_linear_effects(model, &now.q, &now.qd).expect("own weight");
        let left: Vec<f64> = (0..now.q.len())
            .map(|dof| {
                let given = dof.checked_sub(BASE).map_or(0.0, |joint| torque_nm[joint]);
                given - own[dof]
            })
            .collect();
        if self.torques.is_empty() {
            self.torques = left;
            return [0.0; 2];
        }
        let part = 1.0 / (CONTROL_HZ * SMOOTH_S);
        let mut gains = Vec::with_capacity(now.qd.len());
        for (dof, speed) in now.qd.iter().enumerate() {
            self.torques[dof] += part * (left[dof] - self.torques[dof]);
            // The rate of a smoothed value is how far it lags behind.
            let lag = speed - self.speeds[dof];
            self.speeds[dof] += part * lag;
            gains.push(lag / SMOOTH_S);
        }
        let needed = mass_matrix(model, &now.q).expect("masses").mul_vec(&gains);
        [0, 1].map(|side| {
            let jacobian = model
                .kinematic()
                .jacobian(&now.q, self.feet[side], SOLE)
                .expect("jacobian");
            let mut square = DenseMatrix::zeros(3, 3);
            let mut wanted = [0.0; 3];
            for (row, wanted) in wanted.iter_mut().enumerate() {
                for dof in &self.legs[side] {
                    let across = jacobian.get(row, *dof);
                    *wanted += across * (needed[*dof] - self.torques[*dof]);
                    for column in 0..3 {
                        let sum = square.get(row, column) + across * jacobian.get(column, *dof);
                        square.set(row, column, sum);
                    }
                }
                square.set(row, row, square.get(row, row) + 1.0e-4);
            }
            square.solve(&wanted).expect("solvable")[1]
        })
    }
}

/// What pushes on a sole that stands, and how long a foot has to be in the air
/// before that counts: it scrapes the floor as it leaves.
const STANDS_N: f64 = 60.0;
const LEAVES_S: f64 = 0.25;
/// How long a foot rocks after it came down.
const ROCKS_S: f64 = 0.02;

/// Which feet stand, by touch.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Steps {
    pub(crate) down: [bool; 2],
    /// When each last left the floor and came down.
    left_s: [f64; 2],
    came_s: [f64; 2],
    /// The foot the plan last had in the air.
    was: Option<usize>,
}

impl Default for Steps {
    fn default() -> Self {
        Self {
            down: [true; 2],
            left_s: [0.0; 2],
            came_s: [-1.0; 2],
            was: None,
        }
    }
}

impl Steps {
    /// Goes on to `t`, when the plan has a foot in the air or none.
    pub(crate) fn feel(&mut self, t: f64, in_air: Option<usize>, floor_n: [f64; 2]) {
        if let Some(foot) = in_air.filter(|_| in_air != self.was) {
            // The other one has to stand by now, felt or not.
            self.come_down(1 - foot, t);
            self.down[foot] = false;
            self.left_s[foot] = t;
        }
        self.was = in_air;
        for foot in 0..2 {
            if t - self.left_s[foot] > LEAVES_S && floor_n[foot] > STANDS_N {
                self.come_down(foot, t);
            }
        }
    }

    fn come_down(&mut self, foot: usize, t: f64) {
        if !self.down[foot] {
            self.down[foot] = true;
            self.came_s[foot] = t;
        }
    }

    /// The feet that stand and no longer rock.
    pub(crate) fn steady(&self, t: f64) -> [bool; 2] {
        [0, 1].map(|foot| self.down[foot] && t - self.came_s[foot] > ROCKS_S)
    }
}
