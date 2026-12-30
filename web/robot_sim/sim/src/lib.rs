//! A mobile manipulator in a furnished apartment, simulated with Rapier, that maps and
//! navigates with RNE's 2D SLAM, costmaps and planners; the browser robot simulator's core.

pub mod arm;
pub mod autonomy;
pub mod detect;
pub mod grasp;
pub mod look;
pub mod manip;
pub mod office;
pub mod own;
pub mod pads;
pub mod people;
pub mod perception;
pub mod physics;
pub mod robot;
pub mod sensors;
pub mod sim;
pub mod things;
pub mod tidy;
pub mod world;

use autonomy::Task;
use manip::Job;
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

    /// The pickable items, the surfaces things can be put on, the plan's extent and the robot's
    /// usual start in it (JSON).
    pub fn layout(&self) -> String {
        let items: Vec<_> = self.sim.world.items.iter().map(|i| &i.name).collect();
        let world = &self.sim.world;
        serde_json::json!({
            "items": items,
            "surfaces": world.surfaces,
            "size_m": world.size_m,
            "start": world.start,
        })
        .to_string()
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
        self.sim
            .depth
            .as_ref()
            .map(|d| rgba(d, sensors::DEPTH_MAX_M))
            .unwrap_or_default()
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
        self.sim.explore();
    }

    /// Gives tasks to an outside program (see [`own`]): those of the kinds in `takes`, by default
    /// goals and exploration. Or takes them all back.
    #[wasm_bindgen(js_name = useOwn)]
    pub fn use_own(&mut self, on: bool, takes: Option<Vec<String>>) -> Result<(), JsError> {
        let takes = match &takes {
            Some(names) => names.iter().map(String::as_str).collect(),
            None => own::TASKS[..2].to_vec(),
        };
        (self.sim.use_own(on.then_some(&takes[..]))).map_err(|e| JsError::new(&e))
    }

    /// The robot and its sensors as the start message describes them (JSON).
    #[wasm_bindgen(js_name = ownInfo)]
    pub fn own_info(&self) -> String {
        self.sim.own_info().to_string()
    }

    /// Physics steps until the next frame for the outside navigation: the next LiDAR scan.
    #[wasm_bindgen(js_name = stepsToFrame)]
    pub fn steps_to_frame(&self) -> u32 {
        self.sim.steps_to_scan()
    }

    /// The frame just after a scan: a u32 with the length of its JSON part, that part, and the
    /// arrays it describes. Empty when no outside navigation is in use.
    #[wasm_bindgen(js_name = ownFrame)]
    pub fn own_frame(&mut self) -> Vec<u8> {
        let Some((info, arrays)) = self.sim.own_frame() else {
            return Vec::new();
        };
        let mut out = (info.len() as u32).to_le_bytes().to_vec();
        out.extend_from_slice(info.as_bytes());
        out.extend_from_slice(&arrays);
        out
    }

    /// Takes the answer to a frame (JSON [`own::Reply`]).
    #[wasm_bindgen(js_name = ownReply)]
    pub fn own_reply(&mut self, reply_json: &str) -> Result<(), JsError> {
        let reply = serde_json::from_str(reply_json).map_err(|e| JsError::new(&e.to_string()))?;
        self.sim.own_reply(reply).map_err(|e| JsError::new(&e))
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
            self.sim.cancel_job();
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
        self.sim.cancel_job();
        self.sim.robot.set_arm_goal(q);
    }

    /// Puts the grasp point at (x, y, z) in the base frame with the hand down, fingers across
    /// `yaw`; false when out of reach.
    pub fn reach(&mut self, x: f32, y: f32, z: f32, yaw: f32) -> bool {
        self.sim.cancel_job();
        self.sim.reach([x, y, z], yaw)
    }

    pub fn gripper(&mut self, closed: bool) {
        self.sim.set_gripper(closed);
    }

    /// Finds the named item and picks it up; false for an unknown name.
    pub fn pick(&mut self, item: &str) -> bool {
        match self.sim.perception.index(item) {
            Some(item) => {
                self.sim.start_job(Job::Pick { item });
                true
            }
            None => false,
        }
    }

    /// Puts what the robot holds down at a world point (floor or furniture).
    pub fn place(&mut self, x: f64, y: f64) {
        let at = self.sim.to_map(x, y);
        self.sim.start_job(Job::Place { at });
    }

    /// Finds the named item, picks it up and puts it down at a world point.
    pub fn fetch(&mut self, item: &str, x: f64, y: f64) -> bool {
        let at = self.sim.to_map(x, y);
        match self.sim.perception.index(item) {
            Some(item) => {
                self.sim.start_job(Job::Fetch { item, at });
                true
            }
            None => false,
        }
    }

    /// Finds the things in `names`, or all there are, and carries them to around a world point;
    /// false for an unknown name.
    pub fn tidy(&mut self, x: f64, y: f64, names: Option<Vec<String>>) -> bool {
        let at = self.sim.to_map(x, y);
        self.sim.tidy_up(at, names.as_deref())
    }

    /// The last hand-camera image as RGBA, [`sensors::WRIST_W`] × [`sensors::WRIST_H`].
    #[wasm_bindgen(js_name = wristImage)]
    pub fn wrist_image(&self) -> Vec<u8> {
        self.sim
            .wrist
            .as_ref()
            .map(|d| rgba(d, 1.5))
            .unwrap_or_default()
    }
}

/// An image as RGBA: each pixel the colour of what it hit, darker with distance up to `far_m`.
fn rgba(d: &sensors::Depth, far_m: f32) -> Vec<u8> {
    let mut out = Vec::with_capacity(d.colors.len() * 4);
    for ((&c, &range), &hit) in d.colors.iter().zip(&d.ranges).zip(&d.hit) {
        let shade = if hit {
            (1.0 - range / far_m).clamp(0.35, 1.0)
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
