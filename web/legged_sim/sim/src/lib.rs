//! The browser legged robot simulator: a Unitree Go2 on RNE's hard-contact quadruped simulation
//! (`rne_locomotion`), walked by its feedback trot over courses of slopes, steps and bumps, and
//! through a house and over a field by its own LiDAR navigation.

#![deny(missing_docs)]

pub mod arm;
pub mod camera;
pub mod course;
pub mod fetch;
pub mod get_up;
pub mod ground;
pub mod lidar;
pub mod movers;
pub mod nav;
pub mod odometry;
pub mod own;
pub mod own_nav;
pub mod people;
pub mod round;
pub mod sight;
pub mod sim;
pub mod things;
pub mod tidy;
pub mod walls;

use course::Kind;
use rne_locomotion::ThingShape;
use rne_physics::ColliderShape;
use serde::Serialize;
use sim::{Options, Sim};
use wasm_bindgen::prelude::*;

fn js(error: impl std::fmt::Display) -> JsError {
    JsError::new(&error.to_string())
}

/// What the page needs to know once, as JSON: the courses with their levels, the course's size,
/// start and finish, the step and the limits of the command.
#[wasm_bindgen]
pub fn about() -> String {
    #[derive(Serialize)]
    struct Course {
        name: Kind,
        levels: [f64; 3],
        /// Where the robot walks to by its own navigation.
        goal_m: Option<[f64; 2]>,
    }
    #[derive(Serialize)]
    struct About {
        courses: Vec<Course>,
        size_m: [f64; 2],
        start_x_m: f64,
        finish_x_m: f64,
        dt_s: f64,
        max_command: [f64; 3],
        wall_m: f64,
        map: Map,
    }
    /// The navigator's map: its cells, and their size.
    #[derive(Serialize)]
    struct Map {
        cells: [usize; 2],
        cell_m: f64,
    }
    serde_json::to_string(&About {
        courses: Kind::ALL
            .map(|name| Course {
                name,
                levels: name.levels(),
                goal_m: name.goal_m(),
            })
            .into(),
        size_m: course::SIZE_M,
        start_x_m: course::START_X_M,
        finish_x_m: course::FINISH_X_M,
        dt_s: sim::DT_S,
        max_command: sim::MAX_COMMAND,
        wall_m: course::WALL_M,
        map: Map {
            cells: nav::CELLS,
            cell_m: nav::CELL_M,
        },
    })
    .expect("plain data")
}

/// [`Sim`] for JavaScript.
#[wasm_bindgen]
pub struct LeggedSim {
    sim: Sim,
    imu: Vec<f64>,
    arrays: Vec<u8>,
}

#[wasm_bindgen]
impl LeggedSim {
    /// Starts a run from [`Options`] as JSON.
    #[wasm_bindgen(constructor)]
    pub fn new(options: &str) -> Result<LeggedSim, JsError> {
        let options: Options = serde_json::from_str(options).map_err(js)?;
        Ok(Self {
            sim: Sim::new(&options).map_err(js)?,
            imu: Vec::new(),
            arrays: Vec::new(),
        })
    }

    /// See [`Sim::step`].
    pub fn step(&mut self, steps: usize) -> Result<(), JsError> {
        self.sim.step(steps).map_err(js)
    }

    /// See [`Sim::drive`].
    pub fn drive(&mut self, forward_m_s: f64, left_m_s: f64, turn_rad_s: f64) {
        self.sim.drive([forward_m_s, left_m_s, turn_rad_s]);
    }

    /// See [`Sim::walk_course`].
    #[wasm_bindgen(js_name = walkCourse)]
    pub fn walk_course(&mut self, speed_m_s: f64) {
        self.sim.walk_course(speed_m_s);
    }

    /// See [`Sim::go_to`].
    #[wasm_bindgen(js_name = goTo)]
    pub fn go_to(&mut self, x_m: f64, y_m: f64, speed_m_s: f64) -> bool {
        self.sim.go_to([x_m, y_m], speed_m_s)
    }

    /// See [`Sim::fetch`]; it brings the thing to where it stands now.
    pub fn fetch(&mut self, x_m: f64, y_m: f64, speed_m_s: f64) -> bool {
        self.sim.fetch([x_m, y_m], None, speed_m_s)
    }

    /// See [`Sim::fetch`]; it brings the thing to a place.
    #[wasm_bindgen(js_name = fetchTo)]
    pub fn fetch_to(&mut self, from_m: &[f64], to_m: &[f64], speed_m_s: f64) -> bool {
        match (from_m, to_m) {
            (&[x, y], &[to_x, to_y]) => self.sim.fetch([x, y], Some([to_x, to_y]), speed_m_s),
            _ => false,
        }
    }

    /// See [`Sim::tidy`]: x and y of each thing in turn, and of the middle of the row.
    pub fn tidy(&mut self, places_m: &[f64], x_m: f64, y_m: f64, speed_m_s: f64) -> bool {
        let places: Vec<_> = places_m.chunks_exact(2).map(|at| [at[0], at[1]]).collect();
        self.sim.tidy(&places, [x_m, y_m], speed_m_s)
    }

    /// The things to fetch, as JSON: name, color and size of each.
    pub fn things(&self) -> String {
        let things: Vec<_> = (self.sim.things())
            .map(|(item, _)| match item.thing.shape {
                ThingShape::Box { half_m } => serde_json::json!({
                    "name": item.name, "color": item.color, "half_m": half_m.to_array(),
                }),
                ThingShape::Cylinder {
                    radius_m,
                    half_height_m,
                } => serde_json::json!({
                    "name": item.name, "color": item.color,
                    "radius_m": radius_m, "half_height_m": half_height_m,
                }),
            })
            .collect();
        serde_json::to_string(&things).expect("plain data")
    }

    /// Seven numbers for each of [`Self::things`], as [`Self::poses`].
    #[wasm_bindgen(js_name = thingPoses)]
    pub fn thing_poses(&self) -> Vec<f32> {
        (self.sim.things())
            .flat_map(|(_, at)| {
                let (p, r) = (at.position_m, at.rotation);
                [p.x, p.y, p.z, r.x, r.y, r.z, r.w].map(|value| value as f32)
            })
            .collect()
    }

    /// See [`Sim::hand_points`]: x, y and z of each point.
    #[wasm_bindgen(js_name = handPoints)]
    pub fn hand_points(&self) -> Vec<f32> {
        (self.sim.hand_points().iter())
            .flat_map(|at| at.to_array().map(|value| value as f32))
            .collect()
    }

    /// See [`Sim::go_round`]: x and y of each place in turn.
    #[wasm_bindgen(js_name = goRound)]
    pub fn go_round(&mut self, places_m: &[f64], speed_m_s: f64) -> bool {
        let places: Vec<_> = places_m.chunks_exact(2).map(|at| [at[0], at[1]]).collect();
        self.sim.go_round(&places, speed_m_s)
    }

    /// See [`Sim::add_place`].
    #[wasm_bindgen(js_name = addPlace)]
    pub fn add_place(&mut self, x_m: f64, y_m: f64, speed_m_s: f64) -> bool {
        self.sim.add_place([x_m, y_m], speed_m_s)
    }

    /// The navigator's map, a byte for each cell, rows along x from the smallest y: 0 where it has
    /// not seen the ground, 255 for too high to step on, else 100 and its height in cm. Empty on a
    /// course without navigation.
    #[wasm_bindgen(js_name = navMap)]
    pub fn nav_map(&self) -> Vec<u8> {
        self.sim.nav().map_or(Vec::new(), |(nav, _)| nav.picture())
    }

    /// Where the map's middle is in the world: x, y and heading.
    #[wasm_bindgen(js_name = navOrigin)]
    pub fn nav_origin(&self) -> Vec<f64> {
        self.sim
            .nav()
            .map_or(Vec::new(), |(_, map)| vec![map.x_m, map.y_m, map.yaw_rad])
    }

    /// The navigator's path in its map: x and y of each point.
    #[wasm_bindgen(js_name = navPath)]
    pub fn nav_path(&self) -> Vec<f32> {
        self.sim.nav().map_or(Vec::new(), |(nav, _)| {
            let points = nav.path().iter();
            points
                .flat_map(|at| [at.x_m as f32, at.y_m as f32])
                .collect()
        })
    }

    /// The LiDAR's last 0.1 s in the navigator's map: x, y and z of each point.
    #[wasm_bindgen(js_name = navPoints)]
    pub fn nav_points(&self) -> Vec<f32> {
        self.sim.nav().map_or(Vec::new(), |(nav, _)| {
            let points = nav.points().iter();
            points
                .flat_map(|at| at.to_array().map(|value| value as f32))
                .collect()
        })
    }

    /// See [`Sim::push`].
    pub fn push(&mut self, forward_n_s: f64, left_n_s: f64) {
        self.sim.push([forward_n_s, left_n_s]);
    }

    /// See [`Sim::set_friction`].
    #[wasm_bindgen(js_name = setFriction)]
    pub fn set_friction(&mut self, friction: f64) -> Result<(), JsError> {
        self.sim.set_friction(friction).map_err(js)
    }

    /// See [`Sim::set_gait`].
    #[wasm_bindgen(js_name = setGait)]
    pub fn set_gait(&mut self, period_s: f64, lift_m: f64) {
        self.sim.set_gait(period_s, lift_m);
    }

    /// See [`Sim::set_looks`].
    #[wasm_bindgen(js_name = setLooks)]
    pub fn set_looks(&mut self, looks: bool) {
        self.sim.set_looks(looks);
    }

    /// See [`Sim::stand_up`].
    #[wasm_bindgen(js_name = standUp)]
    pub fn stand_up(&mut self) -> Result<(), JsError> {
        self.sim.stand_up().map_err(js)
    }

    /// What your own program is told once ([`own::about`], and [`arm::about`] if it carries the arm), as JSON.
    #[wasm_bindgen(js_name = ownInfo)]
    pub fn own_info(&self) -> String {
        let mut about = own::about(self.sim.plant().quadruped());
        if self.sim.has_arm() {
            about["arm"] = arm::about();
        }
        about.to_string()
    }

    /// See [`Sim::get_up`].
    #[wasm_bindgen(js_name = getUp)]
    pub fn get_up(&mut self) -> Result<(), JsError> {
        self.sim.get_up().map_err(js)
    }

    /// See [`Sim::throw_down`].
    #[wasm_bindgen(js_name = throwDown)]
    pub fn throw_down(&mut self, seed: u32) -> Result<(), JsError> {
        self.sim.throw_down(u64::from(seed)).map_err(js)
    }

    /// See [`Sim::set_own`].
    #[wasm_bindgen(js_name = setOwn)]
    pub fn set_own(&mut self, own: bool, gets_up: bool) -> Result<(), JsError> {
        self.sim.set_own(own, gets_up).map_err(js)
    }

    /// See [`Sim::own_frame`]: `undefined`, or [`own::Frame`] as JSON; its IMU samples are then in
    /// [`Self::own_imu`], and its arrays in [`Self::own_arrays`].
    #[wasm_bindgen(js_name = ownFrame)]
    pub fn own_frame(&mut self) -> Option<String> {
        let (frame, arrays, samples) = self.sim.own_frame()?;
        self.arrays = arrays;
        self.keep_imu(&samples);
        Some(serde_json::to_string(&frame).expect("plain data"))
    }

    /// Seven numbers per IMU sample of the last [`Self::own_frame`]: time in seconds, acceleration
    /// in m/s² and angular velocity in rad/s.
    #[wasm_bindgen(js_name = ownImu)]
    pub fn own_imu(&self) -> Vec<f64> {
        self.imu.clone()
    }

    /// See [`Sim::own_reply`]; `reply` is [`own::Reply`] as JSON.
    #[wasm_bindgen(js_name = ownReply)]
    pub fn own_reply(&mut self, reply: &str) -> Result<(), JsError> {
        let reply = serde_json::from_str(reply).map_err(js)?;
        self.sim.own_reply(&reply).map_err(js)
    }

    /// See [`Sim::set_own_nav`].
    #[wasm_bindgen(js_name = setOwnNav)]
    pub fn set_own_nav(&mut self, own: bool, fetches: bool) -> bool {
        self.sim.set_own_nav(own, fetches)
    }

    /// See [`Sim::own_nav_frame`]: `undefined`, or [`own_nav::Info`] as JSON; its IMU samples are
    /// then in [`Self::own_imu`], and its arrays in [`Self::own_arrays`].
    #[wasm_bindgen(js_name = ownNavFrame)]
    pub fn own_nav_frame(&mut self) -> Option<String> {
        let (info, arrays, samples) = self.sim.own_nav_frame()?;
        self.keep_imu(&samples);
        self.arrays = arrays;
        Some(serde_json::to_string(&info).expect("plain data"))
    }

    /// The bytes of the arrays of the last [`Self::own_frame`] or [`Self::own_nav_frame`], one after the other.
    #[wasm_bindgen(js_name = ownArrays)]
    pub fn own_arrays(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.arrays)
    }

    /// See [`Sim::own_nav_reply`]; `reply` is [`own_nav::Reply`] as JSON.
    #[wasm_bindgen(js_name = ownNavReply)]
    pub fn own_nav_reply(&mut self, reply: &str) -> Result<(), JsError> {
        let reply = serde_json::from_str(reply).map_err(js)?;
        self.sim.own_nav_reply(reply).map_err(js)
    }

    fn keep_imu(&mut self, samples: &[own::ImuSample]) {
        self.imu = samples
            .iter()
            .flat_map(|sample| {
                let (a, g) = (sample.accel_m_s2, sample.gyro_rad_s);
                [sample.time_s, a.x, a.y, a.z, g.x, g.y, g.z]
            })
            .collect();
    }

    /// See [`Sim::begin_tally`].
    #[wasm_bindgen(js_name = beginTally)]
    pub fn begin_tally(&mut self) {
        self.sim.begin_tally();
    }

    /// [`sim::Tally`] as JSON.
    pub fn tally(&self) -> String {
        serde_json::to_string(&self.sim.tally()).expect("plain data")
    }

    /// [`sim::Status`] as JSON.
    pub fn status(&mut self) -> Result<String, JsError> {
        serde_json::to_string(&self.sim.status().map_err(js)?).map_err(js)
    }

    /// See [`Sim::poses`].
    pub fn poses(&self) -> Result<Vec<f32>, JsError> {
        self.sim.poses().map_err(js)
    }

    /// The course's height samples in metres: rows of samples along +x, the first row at the
    /// largest y.
    pub fn heights(&self) -> Vec<f32> {
        match self.sim.plant().terrain() {
            ColliderShape::HeightField { heights_m, .. } => {
                heights_m.iter().map(|height| *height as f32).collect()
            }
            _ => Vec::new(),
        }
    }

    /// Samples in one row of [`Self::heights`].
    pub fn columns(&self) -> usize {
        (course::SIZE_M[0] / course::CELL_M).round() as usize + 1
    }
}
