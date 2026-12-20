//! A mobile manipulator in a furnished apartment, simulated with Rapier, that maps and
//! navigates with RNE's 2D SLAM, costmaps and planners; the browser robot simulator's core.

pub mod arm;
pub mod autonomy;
pub mod physics;
pub mod robot;
pub mod sensors;
pub mod sim;
pub mod world;

use autonomy::Task;
use sim::{Options, Sim};
use wasm_bindgen::prelude::*;

/// The simulation as the page's worker drives it.
#[wasm_bindgen]
pub struct RobotSim {
    sim: Sim,
}

#[wasm_bindgen]
impl RobotSim {
    /// A new simulation with options (JSON [`Options`]; `{}` for the defaults).
    #[wasm_bindgen(constructor)]
    pub fn new(options_json: &str) -> Result<RobotSim, JsError> {
        let options: Options = serde_json::from_str(options_json)
            .map_err(|e| JsError::new(&format!("options: {e}")))?;
        Ok(Self {
            sim: Sim::new(options),
        })
    }

    /// Every body and its parts (JSON), in the order of [`RobotSim::poses`].
    pub fn scene(&self) -> String {
        serde_json::to_string(&self.sim.physics.scene()).expect("scene")
    }

    /// The pickable items and the surfaces things can be put on (JSON).
    pub fn layout(&self) -> String {
        let items: Vec<_> = self.sim.world.items.iter().map(|i| &i.name).collect();
        serde_json::json!({ "items": items, "surfaces": self.sim.world.surfaces }).to_string()
    }

    /// Advances `steps` physics steps (1/200 s each).
    pub fn step(&mut self, steps: u32) {
        for _ in 0..steps {
            self.sim.step();
        }
    }

    #[wasm_bindgen(js_name = timeS)]
    pub fn time_s(&self) -> f64 {
        self.sim.time_s()
    }

    /// Every body's pose: x, y, z, qx, qy, qz, qw each.
    pub fn poses(&self) -> Vec<f32> {
        self.sim.physics.poses()
    }

    /// What the page shows (JSON [`sim::Status`]).
    pub fn status(&self) -> String {
        serde_json::to_string(&self.sim.status()).expect("status")
    }

    /// The last LiDAR scan's returns in the world: x, y, z each.
    pub fn lidar(&self) -> Vec<f32> {
        self.sim.lidar_points.clone()
    }

    /// The last depth image's returns in the world: x, y, z each.
    #[wasm_bindgen(js_name = depthPoints)]
    pub fn depth_points(&self) -> Vec<f32> {
        self.sim
            .depth
            .as_ref()
            .map(|d| d.world_points.clone())
            .unwrap_or_default()
    }

    /// The last depth image as RGBA, [`sensors::DEPTH_W`] × [`sensors::DEPTH_H`]: each pixel the
    /// colour of what it hit, darker with distance.
    #[wasm_bindgen(js_name = depthImage)]
    pub fn depth_image(&self) -> Vec<u8> {
        let Some(d) = self.sim.depth.as_ref() else {
            return Vec::new();
        };
        let mut out = Vec::with_capacity(d.colors.len() * 4);
        for ((&c, p), hit) in d.colors.iter().zip(&d.base_points).zip(&d.hit) {
            let range = (p[0] * p[0] + p[1] * p[1]).sqrt();
            let shade = if *hit {
                (1.0 - range / sensors::DEPTH_MAX_M).clamp(0.15, 1.0)
            } else {
                0.0
            };
            for shift in [16, 8, 0] {
                out.push((((c >> shift) & 0xff) as f32 * shade) as u8);
            }
            out.push(255);
        }
        out
    }

    /// The robot's map: one byte per cell (see [`sim::Sim::map`]).
    pub fn map(&mut self) -> Vec<u8> {
        self.sim.map().0
    }

    /// The map's geometry (JSON [`sim::MapInfo`]).
    #[wasm_bindgen(js_name = mapInfo)]
    pub fn map_info(&mut self) -> String {
        serde_json::to_string(&self.sim.map().1).expect("map info")
    }

    /// Drives by hand (m/s, rad/s); takes the base back from the autonomy.
    pub fn drive(&mut self, v: f64, w: f64) {
        if self.sim.autonomous {
            self.sim.set_task(Task::Idle);
        }
        self.sim.set_manual(v, w);
    }

    /// Navigates to a world point.
    #[wasm_bindgen(js_name = goTo)]
    pub fn go_to(&mut self, x: f64, y: f64) {
        self.sim.go_to(x, y, None);
    }

    /// Explores until no frontier is left.
    pub fn explore(&mut self) {
        self.sim.set_task(Task::Explore);
    }

    /// Stops the autonomy and the base.
    pub fn stop(&mut self) {
        self.sim.set_task(Task::Idle);
        self.sim.set_manual(0.0, 0.0);
    }

    /// Moves the arm to joint angles (radians: turret, shoulder, elbow, wrist pitch, roll).
    #[wasm_bindgen(js_name = armJoints)]
    pub fn arm_joints(&mut self, q: Vec<f32>) {
        if q.len() == 5 {
            self.sim.robot.set_arm_goal([q[0], q[1], q[2], q[3], q[4]]);
        }
    }

    /// Moves the arm to a named pose: `stow`, `ready` or `carry`.
    #[wasm_bindgen(js_name = armPreset)]
    pub fn arm_preset(&mut self, name: &str) {
        let q = match name {
            "ready" => arm::READY,
            "carry" => arm::carry(),
            _ => arm::STOW,
        };
        self.sim.robot.set_arm_goal(q);
    }

    /// Puts the grasp point at (x, y, z) in the base frame with the hand down, fingers across
    /// `yaw`; false when out of reach.
    pub fn reach(&mut self, x: f32, y: f32, z: f32, yaw: f32) -> bool {
        self.sim.reach([x, y, z], yaw)
    }

    pub fn gripper(&mut self, closed: bool) {
        self.sim.robot.set_gripper(closed);
    }
}
