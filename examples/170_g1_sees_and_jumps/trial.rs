//! One jump on its own: from a block to another so far on and so much higher.

use crate::skill;
use g1_parkour::jump::{Jump, JumpGoal};
use g1_parkour::plant::{Plant, CONTROL_HZ};
use g1_parkour::stage::Look;
use g1_parkour::vault;
use g1_parkour::walk::{self, soles, standing_on, Foothold, Walker, FEET};
use g1_stepping_stones::field::{scene_toml, Stone};
use rne_math::Vec3;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

pub(crate) const HALF_STANCE_M: f64 = 0.1185;
/// Height of the block it jumps from.
const FROM_M: f64 = 0.8;

/// Both feet side by side.
pub(crate) fn pair(x: f64, y: f64) -> [Foothold; 2] {
    [-HALF_STANCE_M, HALF_STANCE_M].map(|z| Foothold {
        sole: Vec3::new(x, y, z),
        yaw: 0.0,
    })
}

/// How a jump went.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Outcome {
    pub(crate) stood: bool,
    /// Worse foot's distance from its place.
    pub(crate) miss_m: f64,
    /// Furthest that the trunk leant from upright.
    pub(crate) lean_rad: f64,
}

/// The robot standing on `feet` among `blocks`.
pub(crate) fn plant_on(blocks: &[Stone], feet: [Foothold; 2]) -> Plant {
    static SCENES: AtomicU32 = AtomicU32::new(0);
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let robot = root.join("assets/robots/unitree_g1_fused.rne.robot.toml");
    let scenes = root.join("target/g1-sees-and-jumps");
    std::fs::create_dir_all(&scenes).expect("scene directory");
    let number = SCENES.fetch_add(1, Ordering::Relaxed);
    let scene = scenes.join(format!("{}-{number}.rne.scene.toml", std::process::id()));
    let text = scene_toml(170, blocks, &robot.display().to_string());
    std::fs::write(&scene, text).expect("scene");
    let mut plant = Plant::load(&scene);
    std::fs::remove_file(&scene).expect("remove the scene");
    vault::add_contact_shapes(&mut plant);
    for name in FEET {
        assert!(plant.sim.set_named_collider_friction(name, 1.0));
    }
    walk::set_down(&mut plant, 0, feet);
    plant
}

/// Jumps `far_m` on and `up_m` up, from feet `off_m` behind their place, with
/// `push` times the push it takes.
pub(crate) fn judge([far_m, up_m, push, off_m]: [f64; 4]) -> Outcome {
    let top = FROM_M + up_m;
    let block = |name: &str, x: [f64; 2], top: f64| Stone {
        name: name.into(),
        top: Vec3::new(0.5 * (x[0] + x[1]), top, 0.0),
        size: Vec3::new(x[1] - x[0], top, 1.2),
        yaw_rad: 0.0,
        lean_rad: [0.0; 2],
        look: Look::Deck,
    };
    let blocks = [
        block("from", [-0.8, 0.12], FROM_M),
        block("to", [far_m - 0.14, far_m + 0.9], top),
    ];
    let (from, to) = (pair(-off_m, FROM_M), pair(far_m, top));
    let mut plant = plant_on(&blocks, from);
    let state = plant.state(0);
    let feet = standing_on(&plant.bodies[0], &state, from);
    let walker = Walker::new(&plant.bodies[0]);
    let mut style = skill::style(far_m, up_m);
    style.drive *= push;
    let goal = JumpGoal {
        to,
        clear_x_m: None,
        style,
    };
    let mut jump = Jump::new(&state, feet, goal);
    let mut lean_rad = 0.0_f64;
    for k in 0_u32.. {
        let t = f64::from(k) / CONTROL_HZ;
        let state = plant.state(0);
        let up = state.motions[walker.torso].world_transform.rotation * Vec3::Z;
        lean_rad = lean_rad.max(up.angle_between(Vec3::Y));
        let stood = state.com.y > FROM_M.min(top) + 0.33 && up.y > 0.0;
        if !stood || jump.done(t) {
            let after = soles(&plant.bodies[0], &state);
            let off = [0, 1].map(|foot| (after[foot] - to[foot].sole).length());
            return Outcome {
                stood,
                miss_m: off[0].max(off[1]),
                lean_rad,
            };
        }
        let touching = plant.touching(&FEET);
        let (torque, _) = jump.control(&walker, &plant.bodies[0], touching, &state, t);
        plant.step(&[torque]);
    }
    unreachable!("a jump ends")
}
