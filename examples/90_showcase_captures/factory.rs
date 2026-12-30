//! Unitree G1 factory-inspection showcase source and capture.
//!
//! Parts ride a belt conveyor past the G1's station. For each part the belt
//! stops with the part in front of the robot, the G1 lowers its right hand
//! onto the part's top face until the simulation reports contact between the
//! hand and the part, holds it there, and lifts away; the belt then runs on.
//! A part's lamp turns green only on that measured contact.
//!
//! The belt is a kinematic body driven along the conveyor; the parts are free
//! dynamic bodies that ride it by friction and stop when it stops.
//!
//! The G1 has the URDF's 34 kg and is moved by its motors alone, within the
//! URDF's torque limits: the whole-body control of example 167 solves for the
//! torques that keep it balanced on its feet while its hands follow their
//! paths, 500 times a second.

use super::media::{
    capture_frames, CameraEvidence, CaptureFrame, ShowcaseMetadata, SimulationEvidence,
};
use anyhow::{Context, Result};
use g1_parkour::plant::{Body, Plant, State, CONTROL_HZ, PHYSICS_STEPS};
use g1_parkour::walk::{self, Foothold, WalkPlan, Walker};
use rne_ai::{build_visual_render_scene, UrdfJointEffortTarget, UrdfSceneSim};
use rne_core::SimDuration;
use rne_ecs::{spawn_named, Entity};
use rne_math::{Quat, Vec3};
use rne_physics::{
    hash_physics_state, Collider, ColliderShape, CommandedKinematicPose, PhysicsMaterial,
    RigidBody, RigidBodyType,
};
use rne_render::{MeshRenderCache, RenderScene, VisualShape};
use rne_render_wgpu::CameraOrbit;
use rne_wbc::{FrameReference, FrameTask};
use rne_world::Transform3;
use serde_json::to_vec_pretty;
use std::fs;
use std::path::Path;

const ENVIRONMENT_ID: &str = "factory";
const SUBJECT: &str = "Unitree G1 touch inspection of parts on a belt conveyor";
/// Before the capture the hands rise to rest.
const RAISE_S: f64 = 1.5;
const SETTLE_S: f64 = 1.0;
/// Control steps of 2 ms.
const CAPTURE_STEPS: u64 = 10_400;
const CAPTURE_FRAME_COUNT: usize = 80;
const CAPTURE_STRIDE: u64 = CAPTURE_STEPS / CAPTURE_FRAME_COUNT as u64;
const DT_S: f64 = 1.0 / CONTROL_HZ;
/// The belt moves on with every physics step.
const PHYSICS_DT_S: f64 = DT_S / PHYSICS_STEPS as f64;

/// The conveyor runs along +z in front of the G1, belt top at this height.
const BELT_X_M: f64 = 0.40;
const BELT_TOP_M: f64 = 0.64;
const BELT_HALF_WIDTH_M: f64 = 0.15;
const BELT_HALF_THICKNESS_M: f64 = 0.01;
/// The belt body is long enough that its drawn stretch stays covered over
/// the whole run.
const BELT_HALF_LENGTH_M: f64 = 3.0;
const BELT_START_Z_M: f64 = -1.8;
/// The stretch of conveyor that is drawn.
const CONVEYOR_Z_M: (f64, f64) = (-1.1, 1.6);
const BELT_SPEED_M_S: f64 = 0.16;
const BELT_ACCEL_M_S2: f64 = 0.4;

/// The parts: size, mass, and where they start on the belt.
const PART_HALF_M: Vec3 = Vec3::new(0.045, 0.06, 0.045);
const PART_MASS_KG: f64 = 0.4;
const PART_START_Z_M: [f64; 3] = [-0.32, -0.72, -1.02];
/// Where along the belt a part is stopped for inspection: in front of the
/// right shoulder.
const INSPECT_Z_M: f64 = 0.14;

/// Hand motion: hover this far above the part's top, then descend at this
/// speed until contact, hold, and lift away.
const HOVER_M: f64 = 0.03;
const DESCENT_M_S: f64 = 0.03;
const REACH_S: f64 = 1.0;
const HOLD_S: f64 = 0.5;
const RETRACT_S: f64 = 1.0;
/// How high over the belt the fingertips travel between rest and
/// a part.
const ARC_CLEARANCE_M: f64 = 0.12;
/// The hand never goes further below the part's top than this.
const MAX_PRESS_M: f64 = 0.02;
/// While they rest on the part the fingertips are asked this far into it.
const HOLD_PRESS_M: f64 = 0.004;
/// The link that carries the fingertip contact box: the right forearm.
const TIP_LINK: &str = "right_elbow_link";
/// The links that carry the hands, right and left.
const FOREARMS: [&str; 2] = [TIP_LINK, "left_elbow_link"];
/// A contact box over the fingertips of the right rubber hand, in the
/// forearm's frame: the bounds of the vertices of
/// `right_wrist_roll_rubber_hand.STL` beyond 0.235 m along the hand, shifted
/// by the wrist roll joint's origin 0.100 m along the forearm.
const FINGERTIP_BOX_SIZE_M: [f64; 3] = [0.02, 0.044, 0.079];
const FINGERTIP_BOX_CENTER_M: [f64; 3] = [0.344, 0.018, -0.012];
/// The edge of that box a sloping hand puts down first.
const TIP: Vec3 = Vec3::new(0.354, 0.018, -0.0515);
/// Where each hand rests between inspections: over the near edge of the belt.
const REST_POINT_M: [Vec3; 2] = [Vec3::new(0.27, 0.80, 0.22), Vec3::new(0.27, 0.80, -0.22)];

const CAMERA: CameraEvidence = CameraEvidence {
    fov_y_rad: std::f64::consts::FRAC_PI_4,
    yaw_rad: 1.1,
    pitch_rad: 1.18,
    distance_m: 1.9,
};

/// Stands the G1 at the conveyor and inspects three parts by touch, then
/// optionally renders evenly sampled post-step states with wgpu.
pub fn run(repo_root: &Path, capture: bool) -> Result<ShowcaseMetadata> {
    let (first, replay) = std::thread::scope(|scope| {
        let replay = scope.spawn(|| rollout(false));
        (rollout(capture), replay.join().expect("replay thread"))
    });
    let (first, replay) = (first?, replay?);
    anyhow::ensure!(
        first.final_digest == replay.final_digest,
        "Factory replay digest mismatch: {:#x} != {:#x}",
        first.final_digest,
        replay.final_digest
    );
    for (index, part) in first.parts.iter().enumerate() {
        anyhow::ensure!(
            part.touched_at_step.is_some(),
            "the G1's hand never touched part {index}: {part:?}"
        );
        anyhow::ensure!(
            part.stop_error_m < 0.03,
            "part {index} stopped {:.3} m from the inspection point",
            part.stop_error_m
        );
        anyhow::ensure!(
            part.contact_s >= 0.8 * HOLD_S,
            "the hand stayed on part {index} for only {:.2} of {HOLD_S} s",
            part.contact_s
        );
        anyhow::ensure!(
            part.pushed_m < 0.005,
            "the touch moved part {index} by {:.3} m",
            part.pushed_m
        );
        anyhow::ensure!(
            part.tip_offset_m < 0.02 && part.tip_height_m.abs() < 0.005,
            "the fingertips met part {index} {:.3} m off the centre of its top and {:.3} m above it",
            part.tip_offset_m,
            part.tip_height_m
        );
    }
    anyhow::ensure!(
        first.parts_left_on_belt == first.parts.len(),
        "a part fell off the belt"
    );
    anyhow::ensure!(
        first.foot_slip_m < 0.005,
        "a foot of the G1 slipped {:.4} m",
        first.foot_slip_m
    );
    // The body goes back as the arm goes out, to stay over the feet.
    anyhow::ensure!(
        first.max_sway_m < 0.08,
        "the G1 swayed {:.3} m",
        first.max_sway_m
    );
    anyhow::ensure!(
        first.max_tilt_deg < 8.0,
        "G1 tilted {:.1} deg",
        first.max_tilt_deg
    );
    if capture {
        anyhow::ensure!(
            first.frames.len() == CAPTURE_FRAME_COUNT,
            "factory capture must contain exactly {CAPTURE_FRAME_COUNT} sampled frames"
        );
    }
    let touched = first
        .parts
        .iter()
        .filter(|part| part.touched_at_step.is_some())
        .count();
    let evidence = SimulationEvidence {
        scenario: "G1 conveyor touch inspection (examples/90_showcase_captures/factory.rs)",
        steps: CAPTURE_STEPS,
        initial_state_digest: first.initial_digest,
        final_state_digest: first.final_digest,
        replay_final_state_digest: replay.final_digest,
        replay_match: true,
        outcome: format!(
            "touched_parts={touched}/{}; stop_error_m=[{}]; tip_offset_m=[{}]; tip_height_m=[{}]; touch_push_m=[{}]; hand_contact_s=[{}]; max_foot_slip_m={:.4}; max_sway_m={:.3}; max_tilt_deg={:.1}; max_torque_share={:.2}; official_g1_meshes={}",
            first.parts.len(),
            join(first.parts.iter().map(|part| format!("{:.3}", part.stop_error_m))),
            join(first.parts.iter().map(|part| format!("{:.3}", part.tip_offset_m))),
            join(first.parts.iter().map(|part| format!("{:.4}", part.tip_height_m))),
            join(first.parts.iter().map(|part| format!("{:.4}", part.pushed_m))),
            join(first.parts.iter().map(|part| format!("{:.2}", part.contact_s))),
            first.foot_slip_m,
            first.max_sway_m,
            first.max_tilt_deg,
            first.torque_share,
            first.mesh_items
        ),
    };
    let capture_evidence = if capture {
        let orbit = CameraOrbit {
            focus: Vec3::new(0.3, 0.78, 0.0),
            yaw_rad: CAMERA.yaw_rad,
            pitch_rad: CAMERA.pitch_rad,
            distance_m: CAMERA.distance_m,
        };
        Some(capture_frames(
            repo_root,
            ENVIRONMENT_ID,
            &first.frames,
            orbit,
            [0.040, 0.055, 0.075, 1.0],
            first.frames.len() / 2,
        )?)
    } else {
        None
    };
    let metadata = ShowcaseMetadata {
        kind: "rne_showcase_environment_metadata",
        schema_version: 1,
        environment_id: ENVIRONMENT_ID,
        subject: SUBJECT,
        visual_state_sync: "Official G1 link meshes, the belt and the parts are rebuilt from the simulation world after each fixed step. The belt is a kinematic body and the parts are dynamic bodies riding it; a part's lamp turns green only when the simulation reports contact between the G1's hand and that part.",
        simulation: evidence,
        capture: capture_evidence,
        camera: CAMERA,
        provenance: vec![
            "assets/scenes/unitree_g1_conveyor.rne.scene.toml",
            "assets/environments/factory_cell/PROVENANCE.md",
            "assets/robots/unitree_g1_fused.rne.robot.toml",
            "examples/167_g1_parkour/plant.rs",
            "examples/167_g1_parkour/walk.rs",
            "examples/90_showcase_captures/factory.rs",
        ],
        reproduce_smoke: "cargo run --locked -p showcase_captures --example 90_showcase_captures -- --smoke --environment factory",
        reproduce_capture: "cargo run --release --locked -p showcase_captures --example 90_showcase_captures -- --capture --environment factory",
    };
    if capture {
        let path = repo_root.join("docs/media/showcase-factory.json");
        fs::write(&path, to_vec_pretty(&metadata)?)
            .with_context(|| format!("write {}", path.display()))?;
    }
    Ok(metadata)
}

fn join(items: impl Iterator<Item = String>) -> String {
    items.collect::<Vec<_>>().join(", ")
}

#[derive(Clone, Debug, Default)]
struct PartEvidence {
    /// Distance along the belt from the inspection point when the belt
    /// stopped for this part.
    stop_error_m: f64,
    touched_at_step: Option<u64>,
    /// Where the part stood when the hand set out for it.
    before: Vec3,
    /// How long hand-part contact was reported while the hand was to rest.
    contact_s: f64,
    /// How far the part moved while the hand was on it.
    pushed_m: f64,
    /// Where the fingertips met the part, relative to the centre of its top
    /// face: across the face, and above it.
    tip_offset_m: f64,
    tip_height_m: f64,
}

struct Rollout {
    initial_digest: u64,
    final_digest: u64,
    parts: Vec<PartEvidence>,
    parts_left_on_belt: usize,
    max_sway_m: f64,
    max_tilt_deg: f64,
    /// Farthest a sole moved from where it stood.
    foot_slip_m: f64,
    /// Largest share of any joint's torque limit used.
    torque_share: f64,
    mesh_items: usize,
    frames: Vec<CaptureFrame>,
}

/// The G1 on its two feet, its hands where they are wanted.
struct Operator {
    plant: Plant,
    walker: Walker,
    plan: WalkPlan,
    /// Where the right and the left hand's tip are to be.
    hands: [Vec3; 2],
    /// Largest share of any joint's torque limit used so far.
    torque_share: f64,
}

impl Operator {
    fn new() -> Self {
        let mut plant = Plant::load(Path::new(SCENE_PATH));
        let feet = FEET_M.map(|sole| Foothold { sole, yaw: 0.0 });
        walk::set_down(&mut plant, 0, feet);
        // From here on one physics step at a time.
        plant
            .sim
            .set_fixed_delta(SimDuration::from_ticks((1.0e9 * PHYSICS_DT_S) as u64));
        let walker = Walker::new(&plant.bodies[0]);
        let state = plant.state(0);
        let hands = FOREARMS.map(|link| tip(&plant.bodies[0], &state, link));
        Self {
            plan: WalkPlan::new(feet, walk::HEIGHT_M, Vec::new(), 0.0),
            plant,
            walker,
            hands,
            torque_share: 0.0,
        }
    }

    fn sim(&self) -> &UrdfSceneSim {
        &self.plant.sim
    }

    /// One control step with the hands on their way to `wanted`, the belt
    /// running on under it.
    fn step(&mut self, wanted: [Vec3; 2], belt: &mut Belt, run_m_s: f64) {
        let body = &self.plant.bodies[0];
        let state = self.plant.state(0);
        self.walker.extra = (0..2)
            .map(|side| {
                let reference = FrameReference {
                    position_m: wanted[side],
                    velocity_m_s: (wanted[side] - self.hands[side]) / DT_S,
                    acceleration_m_s2: Vec3::ZERO,
                    rotation: Quat::IDENTITY,
                    angular_velocity_rad_s: Vec3::ZERO,
                };
                let link = FOREARMS[side];
                let motion = &state.motions[body.link_index(link)];
                FrameTask::track(
                    body.link(link),
                    tip_local(side),
                    motion,
                    &reference,
                    400.0,
                    40.0,
                    3.0e2,
                )
                .position_only()
            })
            .collect();
        self.hands = wanted;
        let (torque_nm, _) = self.walker.control(body, &state, &self.plan, 0.0);
        for (torque, limit) in torque_nm.iter().zip(&body.torque_limit_nm) {
            self.torque_share = self.torque_share.max(torque.abs() / limit);
        }
        let targets: Vec<UrdfJointEffortTarget<'_>> = body
            .joints
            .iter()
            .zip(torque_nm)
            .map(|(joint, effort_nm)| UrdfJointEffortTarget {
                link_name: joint,
                effort_nm,
            })
            .collect();
        for _ in 0..PHYSICS_STEPS {
            belt.drive(&mut self.plant.sim, run_m_s);
            self.plant
                .sim
                .step_joint_effort_actuation_targets_substeps(&targets, 1)
                .expect("physics step");
        }
    }

    /// The middle of the right fingertips' lower edge in the simulation.
    fn fingertips(&self) -> Vec3 {
        tip(&self.plant.bodies[0], &self.plant.state(0), TIP_LINK)
    }

    /// Height of the lowest corner of the right fingertips.
    fn lowest_fingertip_m(&self) -> Result<f64> {
        let forearm = self.sim().named_transform(TIP_LINK).context("forearm")?;
        let down = forearm.rotation.inverse() * Vec3::NEG_Y;
        let half = Vec3::from(FINGERTIP_BOX_SIZE_M) * 0.5;
        let corner = Vec3::from(FINGERTIP_BOX_CENTER_M) + half * down.signum();
        Ok((forearm.translation + forearm.rotation * corner).y)
    }

    /// Middles of the soles.
    fn soles(&self) -> [Vec3; 2] {
        walk::soles(&self.plant.bodies[0], &self.plant.state(0))
    }
}

/// The tip of a hand in its forearm's frame; the left one is mirrored.
fn tip_local(side: usize) -> Vec3 {
    if side == 0 {
        TIP
    } else {
        Vec3::new(TIP.x, -TIP.y, TIP.z)
    }
}

/// Where a forearm's hand has its tip.
fn tip(body: &Body, state: &State, link: &str) -> Vec3 {
    let side = usize::from(link != TIP_LINK);
    let pose = state.motions[body.link_index(link)].world_transform;
    pose.translation + pose.rotation * tip_local(side)
}

/// The conveyor belt: a kinematic body commanded along +z, so the solver
/// knows its velocity and carries what rests on it.
struct Belt {
    entity: Entity,
    travelled_m: f64,
    speed_m_s: f64,
}

impl Belt {
    fn spawn(sim: &mut UrdfSceneSim) -> Self {
        let world = sim.world_mut();
        let entity = spawn_named(world, "conveyor_belt");
        world.entity_mut(entity).insert((
            RigidBody {
                body_type: RigidBodyType::Kinematic,
                ..RigidBody::default()
            },
            CommandedKinematicPose,
            Collider {
                shape: ColliderShape::Cuboid {
                    half_extents_m: Vec3::new(
                        BELT_HALF_WIDTH_M,
                        BELT_HALF_THICKNESS_M,
                        BELT_HALF_LENGTH_M,
                    ),
                },
                material: PhysicsMaterial {
                    friction: 0.9,
                    ..PhysicsMaterial::default()
                },
                ..Collider::default()
            },
            Transform3::from_translation_rotation(Belt::center(0.0), Quat::IDENTITY),
        ));
        Self {
            entity,
            travelled_m: 0.0,
            speed_m_s: 0.0,
        }
    }

    fn center(travelled_m: f64) -> Vec3 {
        Vec3::new(
            BELT_X_M,
            BELT_TOP_M - BELT_HALF_THICKNESS_M,
            BELT_START_Z_M + travelled_m,
        )
    }

    /// Accelerates toward `run_m_s` and commands the next pose.
    fn drive(&mut self, sim: &mut UrdfSceneSim, run_m_s: f64) {
        let change = (run_m_s - self.speed_m_s).clamp(
            -BELT_ACCEL_M_S2 * PHYSICS_DT_S,
            BELT_ACCEL_M_S2 * PHYSICS_DT_S,
        );
        self.speed_m_s += change;
        self.travelled_m += self.speed_m_s * PHYSICS_DT_S;
        if let Some(mut transform) = sim.world_mut().get_mut::<Transform3>(self.entity) {
            transform.translation = Belt::center(self.travelled_m);
        }
    }
}

fn spawn_part(sim: &mut UrdfSceneSim, index: usize) -> String {
    let name = format!("conveyor_part_{index}");
    let world = sim.world_mut();
    let entity = spawn_named(world, &name);
    world.entity_mut(entity).insert((
        RigidBody {
            body_type: RigidBodyType::Dynamic,
            mass_kg: PART_MASS_KG,
            ..RigidBody::default()
        },
        Collider {
            shape: ColliderShape::Cuboid {
                half_extents_m: PART_HALF_M,
            },
            material: PhysicsMaterial {
                friction: 0.8,
                ..PhysicsMaterial::default()
            },
            ..Collider::default()
        },
        Transform3::from_translation_rotation(
            Vec3::new(
                BELT_X_M,
                BELT_TOP_M + PART_HALF_M.y + 0.002,
                PART_START_Z_M[index],
            ),
            Quat::IDENTITY,
        ),
    ));
    name
}

/// The way of a hand from one point to another: up over the belt first, then
/// across, then down; `u` runs from 0 to 1.
fn arc(from: Vec3, to: Vec3, u: f64) -> Vec3 {
    let high = from.y.max(to.y).max(BELT_TOP_M + ARC_CLEARANCE_M);
    let across = walk::smooth((u - 0.2) / 0.6);
    let up = walk::smooth(u / 0.5);
    let down = walk::smooth((u - 0.5) / 0.5);
    Vec3::new(
        from.x + (to.x - from.x) * across,
        from.y + (high - from.y) * up + (to.y - high) * down,
        from.z + (to.z - from.z) * across,
    )
}

/// What the inspection cell is doing.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Stage {
    /// The belt runs until part `index` reaches the inspection point.
    Convey { index: usize },
    /// The fingertips move over the part, from the point `from`.
    Reach { index: usize, t: f64, from: Vec3 },
    /// The hand descends until it touches.
    Descend { index: usize, height_m: f64 },
    /// The hand rests on the part.
    Hold { index: usize, t: f64, at: Vec3 },
    /// The fingertips return to rest from the point `from`.
    Retract { index: usize, t: f64, from: Vec3 },
    /// All parts inspected; the belt carries them on.
    Done,
}

impl Stage {
    fn label(self) -> String {
        match self {
            Stage::Convey { index } => format!("convey-part-{index}"),
            Stage::Reach { index, .. } => format!("reach-part-{index}"),
            Stage::Descend { index, .. } => format!("descend-part-{index}"),
            Stage::Hold { index, .. } => format!("touch-part-{index}"),
            Stage::Retract { index, .. } => format!("retract-part-{index}"),
            Stage::Done => "convey-away".into(),
        }
    }
}

fn translation(sim: &UrdfSceneSim, name: &str) -> Result<Vec3> {
    let (x, y, z) = sim
        .named_translation_m(name)
        .with_context(|| format!("missing {name}"))?;
    Ok(Vec3::new(x, y, z))
}

/// Advances the inspection by one control step; returns the next stage and
/// where the right fingertips are to be.
fn advance(
    stage: Stage,
    operator: &Operator,
    belt: &Belt,
    parts: &[String],
    evidence: &mut [PartEvidence],
    step: u64,
) -> Result<(Stage, Vec3)> {
    let sim = operator.sim();
    let aim = operator.hands[0];
    let rest = REST_POINT_M[0];
    // The middle of a part's top.
    let top = |index: usize| -> Result<Vec3> {
        Ok(translation(sim, &parts[index])? + Vec3::Y * PART_HALF_M.y)
    };
    Ok(match stage {
        Stage::Convey { index } => {
            let z = translation(sim, &parts[index])?.z;
            if belt.speed_m_s.abs() < 1e-3 && z >= INSPECT_Z_M - 0.03 {
                evidence[index].stop_error_m = (z - INSPECT_Z_M).abs();
                evidence[index].before = translation(sim, &parts[index])?;
                let from = aim;
                (
                    Stage::Reach {
                        index,
                        t: 0.0,
                        from,
                    },
                    aim,
                )
            } else {
                (stage, rest)
            }
        }
        Stage::Reach { index, t, from } => {
            let t = t + DT_S;
            let at = arc(from, top(index)? + Vec3::Y * HOVER_M, t / REACH_S);
            if t >= REACH_S {
                let height_m = HOVER_M;
                (Stage::Descend { index, height_m }, at)
            } else {
                (Stage::Reach { index, t, from }, at)
            }
        }
        Stage::Descend { index, height_m } => {
            if sim.named_entities_in_contact(TIP_LINK, &parts[index]) {
                let off = operator.fingertips() - top(index)?;
                evidence[index].touched_at_step = Some(step);
                evidence[index].tip_offset_m = off.x.hypot(off.z);
                evidence[index].tip_height_m = operator.lowest_fingertip_m()? - top(index)?.y;
                let at = Vec3::new(aim.x, top(index)?.y - HOLD_PRESS_M, aim.z);
                (Stage::Hold { index, t: 0.0, at }, aim)
            } else if height_m <= -MAX_PRESS_M {
                // Went the full press depth without a reported contact.
                let from = aim;
                (
                    Stage::Retract {
                        index,
                        t: 0.0,
                        from,
                    },
                    aim,
                )
            } else {
                let height_m = height_m - DESCENT_M_S * DT_S;
                let at = top(index)? + Vec3::Y * height_m;
                (Stage::Descend { index, height_m }, at)
            }
        }
        Stage::Hold { index, t, at } => {
            if sim.named_entities_in_contact(TIP_LINK, &parts[index]) {
                evidence[index].contact_s += DT_S;
            }
            let moved = translation(sim, &parts[index])? - evidence[index].before;
            evidence[index].pushed_m = evidence[index].pushed_m.max(moved.length());
            let t = t + DT_S;
            if t >= HOLD_S {
                let from = at;
                (
                    Stage::Retract {
                        index,
                        t: 0.0,
                        from,
                    },
                    at,
                )
            } else {
                let down = (aim.y - DESCENT_M_S * DT_S).max(at.y);
                (Stage::Hold { index, t, at }, Vec3::new(at.x, down, at.z))
            }
        }
        Stage::Retract { index, t, from } => {
            let t = t + DT_S;
            let at = arc(from, rest, t / RETRACT_S);
            if t < RETRACT_S {
                (Stage::Retract { index, t, from }, at)
            } else if index + 1 < parts.len() {
                (Stage::Convey { index: index + 1 }, at)
            } else {
                (Stage::Done, at)
            }
        }
        Stage::Done => (Stage::Done, rest),
    })
}

/// The belt's speed: it runs unless a part is being inspected, and slows to
/// stop the current part at the inspection point.
fn belt_speed(stage: Stage, sim: &UrdfSceneSim, parts: &[String]) -> Result<f64> {
    Ok(match stage {
        Stage::Convey { index } => {
            let remaining = (INSPECT_Z_M - translation(sim, &parts[index])?.z).max(0.0);
            // The speed from which the belt can still stop in that distance.
            BELT_SPEED_M_S.min((2.0 * BELT_ACCEL_M_S2 * remaining).sqrt())
        }
        Stage::Done => BELT_SPEED_M_S,
        _ => 0.0,
    })
}

fn rollout(capture: bool) -> Result<Rollout> {
    let mut operator = Operator::new();
    let mut belt = Belt::spawn(&mut operator.plant.sim);
    let parts: Vec<String> = (0..PART_START_Z_M.len())
        .map(|index| spawn_part(&mut operator.plant.sim, index))
        .collect();
    // The URDF's hand collision is its mesh, and this scene loads the G1
    // without mesh colliders; the fingertips get a box. It rides the forearm:
    // the hand only rolls about the forearm's axis, along which the
    // fingertips lie.
    anyhow::ensure!(
        operator.plant.sim.add_named_box_contact_proxy_at(
            TIP_LINK,
            FINGERTIP_BOX_SIZE_M,
            FINGERTIP_BOX_CENTER_M
        ),
        "could not give the G1's right fingertips a contact box"
    );
    let from = operator.hands;
    for step in 1..=((RAISE_S + SETTLE_S) * CONTROL_HZ) as u64 {
        let u = walk::smooth(step as f64 * DT_S / RAISE_S);
        let hands = [0, 1].map(|side| from[side].lerp(REST_POINT_M[side], u));
        operator.step(hands, &mut belt, 0.0);
    }
    let initial_digest = hash_physics_state(operator.sim().world());
    let start = translation(operator.sim(), "pelvis")?;
    let stood = operator.soles();
    let mut foot_slip_m = 0.0_f64;
    let mut evidence = vec![PartEvidence::default(); parts.len()];
    let mut stage = Stage::Convey { index: 0 };
    let (mut max_sway_m, mut max_tilt_deg) = (0.0_f64, 0.0_f64);
    operator.torque_share = 0.0;
    let mut frames = Vec::new();
    let mut cache = MeshRenderCache::new();
    let mut mesh_items = 0;
    for step in 1..=CAPTURE_STEPS {
        let run_m_s = belt_speed(stage, operator.sim(), &parts)?;
        let (next, hand) = advance(stage, &operator, &belt, &parts, &mut evidence, step)?;
        stage = next;
        operator.step([hand, REST_POINT_M[1]], &mut belt, run_m_s);

        for (now, stood) in operator.soles().iter().zip(&stood) {
            foot_slip_m = foot_slip_m.max((*now - *stood).length());
        }
        let sim = operator.sim();
        let moved = translation(sim, "pelvis")? - start;
        max_sway_m = max_sway_m.max(moved.x.hypot(moved.z));
        let torso = sim.named_transform("torso_link").context("torso")?;
        let up = torso.rotation * Vec3::Z;
        max_tilt_deg = max_tilt_deg.max(up.y.clamp(-1.0, 1.0).acos().to_degrees());
        if capture && step % CAPTURE_STRIDE == 0 && frames.len() < CAPTURE_FRAME_COUNT {
            let lamps: Vec<bool> = evidence
                .iter()
                .map(|part| part.touched_at_step.is_some())
                .collect();
            let (scene, current_mesh_items) =
                render_scene(sim, &mut cache, &belt, &parts, &lamps, stage)?;
            mesh_items = mesh_items.max(current_mesh_items);
            frames.push(CaptureFrame {
                step,
                phase: stage.label(),
                scene,
            });
        }
    }
    let sim = operator.sim();
    if !capture {
        let lamps = vec![false; parts.len()];
        let (_, current_mesh_items) = render_scene(sim, &mut cache, &belt, &parts, &lamps, stage)?;
        mesh_items = current_mesh_items;
    }
    anyhow::ensure!(
        mesh_items >= 20,
        "factory render resolved only {mesh_items} G1 mesh items"
    );
    let parts_left_on_belt = parts
        .iter()
        .filter(|name| {
            translation(sim, name).is_ok_and(|p| {
                (p.x - BELT_X_M).abs() < BELT_HALF_WIDTH_M && p.y > BELT_TOP_M - 0.02
            })
        })
        .count();
    Ok(Rollout {
        initial_digest,
        final_digest: hash_physics_state(sim.world()),
        parts: evidence,
        parts_left_on_belt,
        max_sway_m,
        max_tilt_deg,
        foot_slip_m,
        torque_share: operator.torque_share,
        mesh_items,
        frames,
    })
}

fn render_scene(
    sim: &UrdfSceneSim,
    cache: &mut MeshRenderCache,
    belt: &Belt,
    parts: &[String],
    lamps: &[bool],
    stage: Stage,
) -> Result<(RenderScene, usize)> {
    let mut scene = build_visual_render_scene(sim.world());
    // Only this capture substitutes the cell for the scene's placeholder
    // visuals and the collider fallbacks. Keep the shared world intact.
    let own: Vec<Vec3> = ["conveyor_belt", "ground"]
        .into_iter()
        .chain(parts.iter().map(String::as_str))
        .filter_map(|name| sim.named_transform(name).map(|t| t.translation))
        .collect();
    scene.items.retain(|item| {
        !own.iter()
            .any(|at| (item.transform.translation - *at).length() < 1e-9)
    });
    let roots = sim.mesh_package_roots().to_vec();
    let root_refs = roots
        .iter()
        .map(std::path::PathBuf::as_path)
        .collect::<Vec<_>>();
    cache
        .resolve_scene(&mut scene, &root_refs)
        .map_err(|error| anyhow::anyhow!("resolve official G1/factory meshes: {error}"))?;
    let mesh_items = scene
        .items
        .iter()
        .filter(|item| item.mesh.is_some())
        .count();
    // Resolve separately so the official mesh count still measures the G1.
    let mut cell = RenderScene::new();
    push_asset(&mut cell, "cell", Vec3::ZERO, Quat::IDENTITY);
    push_cleats(&mut cell, belt.travelled_m);
    for (name, finish) in parts.iter().zip(FINISHES) {
        let pose = sim.named_transform(name).context("missing conveyor part")?;
        push_asset(&mut cell, finish, pose.translation, pose.rotation);
    }
    let active = match stage {
        Stage::Reach { index, .. }
        | Stage::Descend { index, .. }
        | Stage::Hold { index, .. }
        | Stage::Retract { index, .. } => Some(index),
        _ => None,
    };
    push_inspection_lamps(&mut cell, lamps, active);
    cache
        .resolve_scene(&mut cell, &[Path::new(CELL_DIR)])
        .context("resolve inspection cell meshes")?;
    scene.items.extend(cell.items);
    Ok((scene, mesh_items))
}

const SCENE_PATH: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../assets/scenes/unitree_g1_conveyor.rne.scene.toml"
);
/// Middles of the left and the right sole.
const FEET_M: [Vec3; 2] = [Vec3::new(0.0, 0.0, -0.12), Vec3::new(0.0, 0.0, 0.12)];
const CELL_DIR: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../assets/environments/factory_cell"
);
const FINISHES: [&str; PART_START_Z_M.len()] = ["alloy", "brass", "anodised"];

fn push_asset(scene: &mut RenderScene, name: &str, at: Vec3, rotation: Quat) {
    scene.items.push(RenderScene::item_from_visual(
        Transform3::from_translation_rotation(at, rotation),
        VisualShape::Mesh {
            path: format!("{name}.glb"),
            scale: Vec3::ONE,
        },
        [1.0; 4],
        Transform3::IDENTITY,
    ));
}

/// Split cleats flank the parts, leaving a flat contact patch down the centre.
fn push_cleats(scene: &mut RenderScene, travelled_m: f64) {
    let (start, end) = CONVEYOR_Z_M;
    let spacing = 0.12;
    let mut z = start + travelled_m.rem_euclid(spacing);
    while z < end {
        push_asset(
            scene,
            "cleat",
            Vec3::new(BELT_X_M, BELT_TOP_M, z),
            Quat::IDENTITY,
        );
        z += spacing;
    }
}

/// The lenses latch green on first contact. The white collar marks the
/// current inspection in the gap below its lens.
fn push_inspection_lamps(scene: &mut RenderScene, lamps: &[bool], active: Option<usize>) {
    let base = Vec3::new(
        BELT_X_M + BELT_HALF_WIDTH_M + 0.12,
        BELT_TOP_M,
        INSPECT_Z_M + 0.6,
    );
    for (index, &touched) in lamps.iter().enumerate() {
        let at = base + Vec3::Y * (0.42 + 0.07 * index as f64);
        push_asset(
            scene,
            if touched { "green" } else { "amber" },
            at,
            Quat::IDENTITY,
        );
        if active == Some(index) {
            push_asset(scene, "opal", at - Vec3::Y * 0.035, Quat::IDENTITY);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rne_render::load_mesh_parts;

    // Conservative triangle bounds also catch faces spanning a keep-out
    // with all three vertices outside it.
    fn check_clearance(lo: Vec3, hi: Vec3) {
        // Standing body, hand sweep, camera sightline and part lane.
        for (lower, upper) in [
            ([-0.27, 0.001, -0.36], [0.18, 1.5, 0.36]),
            ([0.12, 0.69, -0.3], [0.53, 1.21, 0.37]),
            ([0.53, 0.72, 0.0], [1.1, 1.5, 0.55]),
            ([1.1, 0.94, 0.22], [1.87, 1.51, 0.8]),
            (
                [BELT_X_M - 0.055, BELT_TOP_M + 0.0001, CONVEYOR_Z_M.0],
                [BELT_X_M + 0.055, BELT_TOP_M + 0.13, CONVEYOR_Z_M.1],
            ),
        ] {
            assert!(
                hi.cmple(lower.into()).any() || lo.cmpge(upper.into()).any(),
                "obstruction {lo:?} to {hi:?}"
            );
        }
    }

    #[test]
    fn cleats_and_lenses_follow_the_simulation() -> Result<()> {
        let mut scene = RenderScene::new();
        push_cleats(&mut scene, 0.26);
        let first = scene.items[0].transform.translation;
        assert!((first.z - CONVEYOR_Z_M.0 - 0.02).abs() < 1e-9);
        let cleats = scene.items.len();
        push_inspection_lamps(&mut scene, &[true, false, false], Some(1));
        MeshRenderCache::new().resolve_scene(&mut scene, &[Path::new(CELL_DIR)])?;
        let lenses = &scene.items[cleats..];
        assert_eq!(lenses.len(), 4);
        let [r, g, _] = lenses[0].material.emissive_rgb;
        assert!(g > r);
        let [r, g, _] = lenses[1].material.emissive_rgb;
        assert!(r > g);
        let collar = lenses[2].transform.translation.y;
        assert!((lenses[1].transform.translation.y - collar - 0.035).abs() < 1e-9);
        Ok(())
    }

    #[test]
    fn factory_assets_fit_and_leave_working_space() -> Result<()> {
        let mut bytes = 0;
        let mut materials = 0;
        let mut triangles = 0;
        let mut files = std::collections::BTreeSet::new();
        for entry in fs::read_dir(CELL_DIR)? {
            let path = entry?.path();
            if path.extension().is_none_or(|ext| ext != "glb") {
                continue;
            }
            bytes += path.metadata()?.len();
            let name = path.file_stem().unwrap().to_str().unwrap();
            files.insert(name.to_owned());
            let raw = fs::read(&path)?;
            let len = u32::from_le_bytes(raw[12..16].try_into()?);
            let doc: serde_json::Value = serde_json::from_slice(&raw[20..20 + len as usize])?;
            let parts = load_mesh_parts(&path)?;
            assert_eq!(parts.len(), doc["materials"].as_array().unwrap().len());
            assert!(!parts.is_empty());
            materials += parts.len(); // one primitive per material
            let mut min = Vec3::splat(f64::INFINITY);
            let mut max = -min;
            for part in parts {
                let mesh = part.mesh;
                triangles += mesh.triangle_count();
                for face in mesh.indices.chunks_exact(3) {
                    let [a, b, c] = [0, 1, 2]
                        .map(|i| Vec3::from(mesh.positions[face[i] as usize].map(f64::from)));
                    let normal = (b - a).cross(c - a);
                    for &index in face {
                        let n = Vec3::from(mesh.normals[index as usize].map(f64::from));
                        assert!(
                            normal.dot(n) > 0.0 && n.is_normalized(),
                            "{name}: invalid normal"
                        );
                    }
                    let lo = a.min(b).min(c);
                    let hi = a.max(b).max(c);
                    min = min.min(lo);
                    max = max.max(hi);
                    if name == "cell" {
                        check_clearance(lo, hi);
                    } else if name == "cleat" {
                        assert!(hi.x <= -0.055 || lo.x >= 0.055);
                    }
                }
            }
            if FINISHES.contains(&name) {
                assert!((min + PART_HALF_M).length() < 1e-6);
                assert!((max - PART_HALF_M).length() < 1e-6);
            }
        }
        let expected = FINISHES
            .into_iter()
            .chain(["cell", "cleat", "amber", "green", "opal"])
            .map(str::to_owned)
            .collect();
        assert_eq!(files, expected);
        assert!(triangles <= 200_000, "{triangles} triangles");
        assert!(materials <= 30, "{materials} materials");
        assert!(bytes <= 12_000_000, "{bytes} bytes");
        Ok(())
    }
}
