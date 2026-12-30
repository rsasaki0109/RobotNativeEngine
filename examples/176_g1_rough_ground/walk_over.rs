//! The walk over ground the robot has not been told about.

use crate::ground::{Ground, LOW_M};
use g1_parkour::plant::{upright, Plant, State, CONTROL_HZ};
use g1_parkour::stage::{Moment, Recorder};
use g1_parkour::vault::{add_contact_shapes, GUARDS};
use g1_parkour::walk::{self, soles, Foothold, FEET, SOLE};
use g1_shoved::strider::Strider;
use rne_math::{Quat, Transform3, Vec3};
use rne_render::{PbrMaterial, RenderSceneItem, VisualShape};
use std::path::PathBuf;

const HALF_STANCE_M: f64 = 0.1185;
const SETTLE_S: f64 = 0.6;
/// Where the walk ends.
pub(crate) const GOAL_M: f64 = 11.3;
/// The robot gives up after this long.
const LONGEST_S: f64 = 60.0;
/// A foot this far from where it was going was put elsewhere.
const MOVED_M: f64 = 0.04;
/// A corner of a sole touches when a contact is this close to it.
const PAD_M: f64 = 0.02;
/// How long a robot that fell is filmed.
const LIES_S: f64 = 1.0;
/// A footprint as drawn.
const PRINT_M: Vec3 = Vec3::new(0.16, 0.012, 0.06);
/// The camera stands still until the robot has gone this far.
const STATION_M: f64 = 3.0;
/// Eye and focus from the middle of that stretch.
const SHOT: (Vec3, Vec3) = (Vec3::new(0.7, 0.5, 3.9), Vec3::new(0.0, -0.1, 0.0));

/// How a walk went.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Report {
    pub(crate) fell: bool,
    pub(crate) seconds: f64,
    /// How far it came.
    pub(crate) reached_m: f64,
    pub(crate) steps: usize,
    /// Steps put elsewhere than planned, and the furthest of them.
    pub(crate) moved_steps: usize,
    pub(crate) furthest_m: f64,
    pub(crate) trunk_tilt_deg: f64,
    pub(crate) torque_share: f64,
}

pub(crate) fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn load(ground: &Ground) -> Plant {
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
        assert!(plant.sim.set_named_collider_friction(name, 1.0));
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

/// Where each foot came down, lying on the ground.
fn footprints(ground: &Ground, strider: &Strider) -> Vec<RenderSceneItem> {
    const COLOURS: [[f32; 3]; 2] = [[1.0, 0.1, 0.75], [0.1, 1.0, 1.0]];
    strider
        .landings
        .iter()
        .filter_map(|landing| {
            let (at, up) = ground.at(landing.at.x, landing.at.z)?;
            let [r, g, b] = COLOURS[landing.foot];
            Some(RenderSceneItem {
                shape: VisualShape::Box { size_m: PRINT_M },
                transform: Transform3 {
                    translation: at + up * 0.012,
                    rotation: Quat::from_rotation_arc(Vec3::Y, up),
                    // The box drawn is one across.
                    scale: PRINT_M,
                },
                color_rgba: [r, g, b, 1.0],
                mesh: None,
                base_color_texture: None,
                material: PbrMaterial::new([r, g, b, 1.0], 0.6, 0.0, [r, g, b]),
            })
        })
        .collect()
}

/// Walks to the end and stands there a second. A robot that does not `feel`
/// takes the ground for a floor at the height it starts from.
pub(crate) fn run(ground: &Ground, feels: bool, film: bool) -> (Report, Vec<Moment>) {
    let mut plant = load(ground);
    let mut strider = Strider::new(&plant.bodies[0], Vec3::new(GOAL_M, LOW_M, 0.0), true);
    if feels {
        strider = strider.on_rough();
    }
    let mut recorder = Recorder::new(film);
    let mut report = Report {
        fell: false,
        seconds: 0.0,
        reached_m: 0.0,
        steps: 0,
        moved_steps: 0,
        furthest_m: 0.0,
        trunk_tilt_deg: 0.0,
        torque_share: 0.0,
    };
    let height = |at: Vec3| ground.at(at.x, at.z).map_or(0.0, |(ground, _)| ground.y);
    let mut stood_s = 0.0;
    for tick in 0..(LONGEST_S * CONTROL_HZ) as usize {
        let state = plant.state(0);
        report.seconds = tick as f64 / CONTROL_HZ;
        report.reached_m = state.com.x;
        if tick == (SETTLE_S * CONTROL_HZ) as usize {
            strider.go(1, soles(&plant.bodies[0], &state));
        }
        if let Some(rough) = &mut strider.rough {
            rough.pads = pads(&plant, &state);
        }
        let touches = FEET.map(|foot| plant.touching(&[foot]));
        let torque = strider.control(&plant.bodies[0], &state, touches);
        for (torque, limit) in torque.iter().zip(&plant.bodies[0].torque_limit_nm) {
            report.torque_share = report.torque_share.max(torque.abs() / limit);
        }
        let trunk = state.motions[strider.torso].world_transform.rotation * upright().inverse();
        let tilt = (trunk * Vec3::Y).angle_between(Vec3::Y).to_degrees();
        report.trunk_tilt_deg = report.trunk_tilt_deg.max(tilt);
        let looked_at = |com: Vec3| {
            let station = (com.x / STATION_M).floor().max(0.0);
            let middle = Vec3::X * ((station + 0.5) * STATION_M);
            middle + Vec3::Y * (height(middle) + 0.66)
        };
        if state.com.y < height(state.com) + 0.4 {
            report.fell = true;
            // The film shows it go down, its motors off.
            let slack = vec![0.0; torque.len()];
            let lies = if film { LIES_S * CONTROL_HZ } else { 0.0 };
            for _ in 0..lies as usize {
                let com = plant.state(0).com;
                recorder.record(&plant, looked_at(com), SHOT, || {
                    footprints(ground, &strider)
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
        recorder.record(&plant, looked_at(state.com), SHOT, || {
            footprints(ground, &strider)
        });
        plant.step(&[torque]);
    }
    let landings = &strider.landings;
    report.steps = landings.len();
    report.moved_steps = landings.iter().filter(|l| l.off_m > MOVED_M).count();
    report.furthest_m = landings.iter().map(|l| l.off_m).fold(0.0, f64::max);
    (report, recorder.moments)
}
