//! The walk over ground the robot has not been told about.

use g1_parkour::felt::Felt;
use g1_parkour::plant::{upright, Plant, State, CONTROL_HZ};
use g1_parkour::stage::{tiles, Moment, Recorder};
use g1_parkour::vault::{add_contact_shapes, GUARDS};
use g1_parkour::walk::{self, soles, Foothold, FEET, SOLE};
use g1_shoved::footing::Footing;
use g1_shoved::rough::{Lies, Place, Sight};
use g1_shoved::strider::Strider;
use g1_stepping_stones::eyes::{Eyes, CELL_M, SOLE_HALF_M};
use rne_math::{Quat, Transform3, Vec3};
use rne_nav::GridCoord;
use rne_render::{PbrMaterial, RenderSceneItem, VisualShape};
use std::cell::RefCell;
use std::collections::HashMap;
use std::path::PathBuf;

/// Height of the flat ends of the ground over the hall's floor.
pub const LOW_M: f64 = 0.8;
const HALF_STANCE_M: f64 = 0.1185;
const SETTLE_S: f64 = 0.6;
/// Where the walk ends.
pub const GOAL_M: f64 = 11.3;
/// The robot gives up after this long.
const LONGEST_S: f64 = 60.0;
/// A foot this far from where it was going was put elsewhere.
const MOVED_M: f64 = 0.04;
/// A corner of a sole touches when a contact is this close to it.
const PAD_M: f64 = 0.02;
/// How long a robot that fell is filmed.
const LIES_S: f64 = 1.0;
/// Colors of what it sees, and the heights over the ends of the ground of the
/// lowest and the highest.
const COLOURS: [[f32; 3]; 6] = [
    [0.10, 0.15, 0.80],
    [0.0, 0.45, 0.85],
    [0.0, 0.70, 0.60],
    [0.25, 0.80, 0.20],
    [0.90, 0.75, 0.10],
    [0.95, 0.35, 0.05],
];
const HEIGHTS_M: [f64; 2] = [-0.06, 0.42];
/// Where the ground under the corners of a sole differs by more than this, there
/// is an edge.
const EVEN_M: f64 = 0.01;
/// A footprint as drawn, and a step that is meant.
const MEANT: [f32; 3] = [1.0, 1.0, 1.0];
const PRINT_M: Vec3 = Vec3::new(0.16, 0.012, 0.06);
/// The camera stands still until the robot has gone this far.
const STATION_M: f64 = 3.0;
/// Eye and focus from the middle of that stretch.
const SHOT: (Vec3, Vec3) = (Vec3::new(0.7, 0.5, 3.9), Vec3::new(0.0, -0.1, 0.0));

/// Ground to walk over, from its flat start at `LOW_M` to its flat end.
pub trait Ground {
    /// For the noise of the LiDAR.
    fn seed(&self) -> u64;
    /// The ground there and which way is up on it; none beside it.
    fn at(&self, x: f64, z: f64) -> Option<(Vec3, Vec3)>;
    /// The LiDAR does not see the ground at the feet. The robot is told that it
    /// is flat from its heels to this far ahead of them.
    fn told_m(&self) -> f64;
    /// Friction of the soles; a contact has the mean of both sides.
    fn soles_friction(&self) -> f64 {
        1.0
    }
    /// Puts it into the world of the robot.
    fn lay(&self, plant: &mut Plant);
    /// What there is to draw of it now, if it moves.
    fn drawn_now(&self, _plant: &Plant) -> Vec<RenderSceneItem> {
        Vec::new()
    }
}

/// What the robot knows of the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Knows {
    /// It takes it for a floor at the height it starts from.
    Nothing,
    /// What its soles feel.
    Feels,
    /// Also how slippery it is, and whether it is loose, as it finds out.
    Learns,
    /// What its soles feel, and what the LiDAR in its head has seen so far.
    Sees,
    /// The same, and it picks where to step from that.
    Picks,
}

/// How the robot knows its own posture and motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Itself {
    /// As the simulator has it.
    Told,
    /// From an inertial sensor in its pelvis, the angles of its joints and
    /// switches under its soles, taking every foot that touches to stand.
    Trusts,
    /// The same, but it tells the feet that slide from those that stand.
    Doubts,
}

/// The furthest it has been off about itself before it falls.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lost {
    /// Where it is, over the ground.
    pub place_m: f64,
    pub speed_m_s: f64,
    pub tilt_deg: f64,
}

/// What it makes of its sensors, and how good that is.
struct Sensing {
    felt: Option<Felt>,
    lost: Lost,
}

impl Sensing {
    fn new(itself: Itself, seed: u64, plant: &Plant) -> Self {
        Self {
            felt: (itself != Itself::Told)
                .then(|| Felt::new(seed, plant, itself == Itself::Doubts)),
            lost: Lost::default(),
        }
    }

    /// The state as the robot has it, `real` being the one it is in.
    fn state(&mut self, plant: &Plant, real: &State, pads: [[bool; 4]; 2]) -> Option<State> {
        let state = self.felt.as_mut()?.state(plant, pads);
        let [taken, is] = [&state, real].map(|state| state.motions[0].world_transform);
        let off = taken.translation - is.translation;
        let tilt = (taken.rotation * Vec3::Z).angle_between(is.rotation * Vec3::Z);
        let speed = (state.com_velocity - real.com_velocity).length();
        let lost = &mut self.lost;
        lost.place_m = lost.place_m.max(off.x.hypot(off.z));
        lost.speed_m_s = lost.speed_m_s.max(speed);
        lost.tilt_deg = lost.tilt_deg.max(tilt.to_degrees());
        Some(state)
    }
}

/// How a walk went.
#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub fell: bool,
    pub seconds: f64,
    /// How far it came.
    pub reached_m: f64,
    pub steps: usize,
    /// Steps put elsewhere than planned, and the furthest of them.
    pub moved_steps: usize,
    pub furthest_m: f64,
    /// Steps on an edge: the ground under the corners of the sole is not even.
    pub edge_steps: usize,
    /// The least friction it has counted on, if it learns that.
    pub least_grip: f64,
    pub trunk_tilt_deg: f64,
    pub torque_share: f64,
    /// Nothing if it is told how it moves.
    pub lost: Lost,
}

pub fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn load(ground: &dyn Ground) -> Plant {
    static SCENES: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
    let number = SCENES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let folder = root().join("target/g1-rough-ground-scenes");
    std::fs::create_dir_all(&folder).expect("scene directory");
    let scene = folder.join(format!("{}-{number}.rne.scene.toml", std::process::id()));
    let robot = root().join("assets/robots/unitree_g1_fused.rne.robot.toml");
    let text = format!(
        "[world]\ngravity_m_s2 = [0.0, -9.81, 0.0]\nseed = 176\n\n[ground]\nenabled = true\n\n[[robots]]\npath = \"{}\"\n",
        robot.display(),
    );
    std::fs::write(&scene, text).expect("write the scene");
    let mut plant = Plant::load(&scene);
    std::fs::remove_file(&scene).expect("remove the scene");
    add_contact_shapes(&mut plant, &GUARDS);
    ground.lay(&mut plant);
    for name in FEET {
        assert!(plant
            .sim
            .set_named_collider_friction(name, ground.soles_friction()));
    }
    let feet = [-HALF_STANCE_M, HALF_STANCE_M].map(|side| Foothold {
        sole: Vec3::new(0.0, LOW_M, side),
        yaw: 0.0,
    });
    walk::set_down(&mut plant, 0, feet);
    plant
}

/// Which corners of the soles touch something, as pressure pads would tell.
fn pads(plant: &Plant, state: &State) -> [[bool; 4]; 2] {
    FEET.map(|foot| {
        let link = plant.bodies[0].link_index(foot);
        let pose = state.motions[link].world_transform;
        let points = plant.sim.named_body_contact_points_m(foot);
        SOLE.map(|corner| {
            let at = pose.translation + pose.rotation * corner;
            points.iter().any(|point| (*point - at).length() < PAD_M)
        })
    })
}

/// Where the feet came down, and in white where the robot takes that to be.
fn footprints(
    ground: &dyn Ground,
    prints: &[(usize, Vec3)],
    strider: &Strider,
) -> Vec<RenderSceneItem> {
    const COLOURS: [[f32; 3]; 2] = [[1.0, 0.1, 0.75], [0.1, 1.0, 1.0]];
    let print = |place: Vec3, over_m: f64, [r, g, b]: [f32; 3]| {
        let (at, up) = ground.at(place.x, place.z)?;
        Some(RenderSceneItem {
            shape: VisualShape::Box { size_m: PRINT_M },
            transform: Transform3 {
                translation: at + up * over_m,
                rotation: Quat::from_rotation_arc(Vec3::Y, up),
                // The box drawn is one across.
                scale: PRINT_M,
            },
            color_rgba: [r, g, b, 1.0],
            mesh: None,
            base_color_texture: None,
            material: PbrMaterial::new([r, g, b, 1.0], 0.6, 0.0, [r, g, b]),
        })
    };
    let mut items = Vec::new();
    for ((foot, at), landing) in prints.iter().zip(&strider.landings) {
        items.extend(print(*at, 0.012, COLOURS[*foot]));
        if landing.at != *at {
            items.extend(print(landing.at, 0.006, MEANT));
        }
    }
    items
}

/// Where the next steps are to go.
fn meant(strider: &Strider) -> Vec<RenderSceneItem> {
    let places = strider.route().iter().map(|to| *to + Vec3::Y * 0.02);
    let places: Vec<Vec3> = places.collect();
    if places.is_empty() {
        return Vec::new();
    }
    vec![tiles(places, [PRINT_M.x, PRINT_M.z], MEANT, 0.8)]
}

/// Whether a sole there stands over an edge.
fn on_edge(ground: &dyn Ground, sole: Vec3) -> bool {
    let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let heights = corners.map(|(x, z)| {
        let [x, z] = [sole.x + x * SOLE_HALF_M[0], sole.z + z * SOLE_HALF_M[1]];
        ground.at(x, z).map_or(0.0, |(at, _)| at.y)
    });
    let highest = heights.into_iter().fold(f64::NEG_INFINITY, f64::max);
    heights.into_iter().any(|height| height < highest - EVEN_M)
}

/// What it goes by: the LiDAR in its head, with what it made of places since it last looked.
struct Sees(Eyes, RefCell<HashMap<(i64, i64), Place>>);

impl Sight for Sees {
    fn lies(&self, x: f64, z: f64, half_m: [f64; 2]) -> Option<Lies> {
        let [height_m, ahead, aside] = self.0.lies(x, z, half_m)?;
        Some(Lies {
            height_m,
            rises: [ahead, aside],
        })
    }

    fn place(&self, x: f64, z: f64) -> Place {
        let key = [x, z].map(|v| (v / CELL_M).round() as i64);
        let judge = || {
            let highest_m = self.0.highest(x, z);
            let ground = self.0.ground(x, z);
            Place {
                highest_m,
                lowest_m: self.0.lowest(x, z),
                stands: ground.is_some(),
                roomy: ground.is_some_and(|ground| ground.roomy),
            }
        };
        *self
            .1
            .borrow_mut()
            .entry((key[0], key[1]))
            .or_insert_with(judge)
    }
}

/// What the LiDAR has seen, coloured by height, as tiles just over the ground.
fn seen(eyes: &Sees) -> Vec<RenderSceneItem> {
    let map = &eyes.0.map;
    let origin = map.origin();
    let mut places = vec![Vec::new(); COLOURS.len()];
    for y in (0..map.height() as isize).step_by(2) {
        for x in (0..map.width() as isize).step_by(2) {
            let Some(cell) = map.cell(GridCoord { x, y }).filter(|cell| cell.is_known()) else {
                continue;
            };
            // Not the hall beside and below.
            if cell.mean_y_m < LOW_M - 0.15 {
                continue;
            }
            let share = (cell.mean_y_m - LOW_M - HEIGHTS_M[0]) / (HEIGHTS_M[1] - HEIGHTS_M[0]);
            let colour = share.clamp(0.0, 0.999) * COLOURS.len() as f64;
            places[colour as usize].push(Vec3::new(
                origin.x_m + CELL_M * (x as f64 + 0.5),
                cell.mean_y_m + 0.008,
                origin.y_m + CELL_M * (y as f64 + 0.5),
            ));
        }
    }
    let size = [1.1 * CELL_M; 2];
    places
        .into_iter()
        .zip(COLOURS)
        .filter(|(places, _)| !places.is_empty())
        .map(|(places, colour)| tiles(places, size, colour, 0.5))
        .collect()
}

/// Walks to the end and stands there a second.
///
/// # Panics
///
/// When the robot's scene does not load.
pub fn run(ground: &dyn Ground, knows: Knows, film: bool) -> (Report, Vec<Moment>) {
    run_as(ground, knows, Itself::Told, film)
}

/// The same for a robot that knows itself by its own sensors; it has no LiDAR.
///
/// # Panics
///
/// As `run`, and if it is to see the ground but not told how it moves.
pub fn run_as(
    ground: &dyn Ground,
    knows: Knows,
    itself: Itself,
    film: bool,
) -> (Report, Vec<Moment>) {
    let mut plant = load(ground);
    let mut strider = Strider::new(&plant.bodies[0], Vec3::new(GOAL_M, LOW_M, 0.0), true);
    if knows != Knows::Nothing {
        strider = strider.on_rough();
    }
    strider.picks = knows == Knows::Picks;
    let told = itself == Itself::Told;
    strider.footing = (knows == Knows::Learns).then(|| {
        if told {
            Footing::default()
        } else {
            Footing::felt()
        }
    });
    let start = Vec3::new(0.0, LOW_M, 0.0);
    let mut eyes = matches!(knows, Knows::Sees | Knows::Picks).then(|| {
        assert!(told, "the map needs to know where it is");
        Sees(
            Eyes::told(&plant, ground.seed(), start, GOAL_M, ground.told_m()),
            RefCell::default(),
        )
    });
    let mut recorder = Recorder::new(film);
    let mut report = Report {
        fell: false,
        seconds: 0.0,
        reached_m: 0.0,
        steps: 0,
        moved_steps: 0,
        furthest_m: 0.0,
        edge_steps: 0,
        least_grip: f64::INFINITY,
        trunk_tilt_deg: 0.0,
        torque_share: 0.0,
        lost: Lost::default(),
    };
    let height = |at: Vec3| ground.at(at.x, at.z).map_or(0.0, |(ground, _)| ground.y);
    let mut map = Vec::new();
    let mut sensing = Sensing::new(itself, ground.seed(), &plant);
    // Where the feet have come down.
    let mut prints = Vec::new();
    let mut stood_s = 0.0;
    for tick in 0..(LONGEST_S * CONTROL_HZ) as usize {
        let real = plant.state(0);
        let on = pads(&plant, &real);
        let felt = sensing.state(&plant, &real, on);
        let state = felt.as_ref().unwrap_or(&real);
        report.seconds = tick as f64 / CONTROL_HZ;
        report.reached_m = real.com.x;
        if tick == (SETTLE_S * CONTROL_HZ) as usize {
            strider.go(1, soles(&plant.bodies[0], state));
        }
        if let Some(rough) = &mut strider.rough {
            rough.pads = on;
        }
        let touches = FEET.map(|foot| plant.touching(&[foot]));
        let sight = eyes.as_ref().map(|eyes| eyes as &dyn Sight);
        let torque = strider.control(&plant.bodies[0], state, touches, sight);
        if let Some(landing) = strider.landings.get(prints.len()) {
            prints.push((landing.foot, soles(&plant.bodies[0], &real)[landing.foot]));
        }
        if let Some(footing) = &strider.footing {
            report.least_grip = report.least_grip.min(footing.grip);
        }
        for (torque, limit) in torque.iter().zip(&plant.bodies[0].torque_limit_nm) {
            report.torque_share = report.torque_share.max(torque.abs() / limit);
        }
        let trunk = real.motions[strider.torso].world_transform.rotation * upright().inverse();
        let tilt = (trunk * Vec3::Y).angle_between(Vec3::Y).to_degrees();
        report.trunk_tilt_deg = report.trunk_tilt_deg.max(tilt);
        let looked_at = |com: Vec3| {
            let station = (com.x / STATION_M).floor().max(0.0);
            let middle = Vec3::X * ((station + 0.5) * STATION_M);
            middle + Vec3::Y * (height(middle) + 0.66)
        };
        if real.com.y < height(real.com) + 0.4 {
            report.fell = true;
            // The film shows it go down, its motors off.
            let slack = vec![0.0; torque.len()];
            let lies = if film { LIES_S * CONTROL_HZ } else { 0.0 };
            for _ in 0..lies as usize {
                let com = plant.state(0).com;
                recorder.record(&plant, looked_at(com), SHOT, || {
                    let mut items = footprints(ground, &prints, &strider);
                    items.extend(ground.drawn_now(&plant));
                    items
                });
                plant.step(std::slice::from_ref(&slack));
            }
            break;
        }
        if report.seconds > SETTLE_S + 0.1 && strider.stands() {
            stood_s += 1.0 / CONTROL_HZ;
            if stood_s > 1.0 {
                break;
            }
        }
        recorder.record(&plant, looked_at(real.com), SHOT, || {
            let mut items = footprints(ground, &prints, &strider);
            items.extend(map.iter().cloned());
            items.extend(meant(&strider));
            items.extend(ground.drawn_now(&plant));
            items
        });
        plant.step(&[torque]);
        if let Some(eyes) = &mut eyes {
            if eyes.0.look(&plant) {
                eyes.1.borrow_mut().clear();
                if film {
                    map = seen(eyes);
                }
            }
        }
    }
    let landings = &strider.landings;
    report.steps = landings.len();
    report.moved_steps = landings.iter().filter(|l| l.off_m > MOVED_M).count();
    report.furthest_m = landings.iter().map(|l| l.off_m).fold(0.0, f64::max);
    report.edge_steps = prints.iter().filter(|(_, at)| on_edge(ground, *at)).count();
    report.lost = sensing.lost;
    (report, recorder.moments)
}
