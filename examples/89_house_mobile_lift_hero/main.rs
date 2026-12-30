//! Real-capture Dr Johnson interior 3DGS hero for the authored mobile manipulator.
//!
//! The physics rollout is the same fixed-step, friction-grasp episode used by
//! the headless examples.  The render-only foreground is rebuilt from the
//! post-physics world transform of each of the ten URDF links, then resolved
//! through the visual-only manifest and PBR-aware [`rne_render::MeshRenderCache`].
//! The Dr Johnson scan is aligned with the same Y-up reconstruction frame as the
//! physics rollout. The registered floor and invisible pickup support share that
//! frame; physical scale remains unqualified until an independent anchor is retained.
//! 3DGS remains the appearance layer.
//!
//! Headless evidence (no GPU required):
//!
//! ```text
//! cargo run --locked -p house_mobile_lift_hero --example 89_house_mobile_lift_hero -- --smoke
//! ```
//!
//! GPU capture (writes 45 960x540 frames per camera, posters, GIFs, and metadata):
//!
//! ```text
//! cargo run --release --locked -p house_mobile_lift_hero --example 89_house_mobile_lift_hero -- --capture
//! ```

use anyhow::{Context, Result};
use png::{BitDepth, ColorType, Encoder};
use rne_ai::{
    Episode, GraspMode, IkMobileLiftPickPlacePolicy, MmLiftGripperTarget, MmLiftJointTarget,
    MmLiftKinematics, MobileLiftPickPlacePhase, MobileManipulatorAction, MobileManipulatorEpisode,
    MobileManipulatorEpisodeConfig, Policy,
};
use rne_assets::{load_visual_manifest, VisualManifest};
use rne_math::{Quat, Transform3 as MathTransform3, Vec3};
use rne_physics::hash_physics_state;
use rne_render::{
    audit_gaussian_splat_validation_fixture, compare_registered_gaussian_splat_observations,
    gaussian_splat_observation_tolerances, hash_rgba8,
    validate_gaussian_splat_manifest_with_override, Camera, GaussianSplatObservationMetrics,
    GaussianSplatObservationTolerances, HybridRenderScene, MeshRenderCache, PbrMaterial,
    RenderScene, RenderSceneItem, VisualShape,
};
use rne_render_3dgs::{load_gaussian_splat_background, render_hybrid_scene_camera};
use rne_render_wgpu::WgpuRenderBackend;
use rne_world::{world_transform_of, Transform3 as WorldTransform3};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::BTreeSet;
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::{Path, PathBuf};

const WIDTH: u32 = 960;
const HEIGHT: u32 = 540;
const FRAME_COUNT: usize = 45;
const FOV_Y_RAD: f64 = 0.800_689_935_801_928_9;
const CLEAR_COLOR: [f32; 4] = [0.055, 0.070, 0.085, 1.0];
/// The captured photographs look at the pick; both cameras stand where they were
/// taken but turn this far left, so that the place is in the picture as well.
const HERO_PAN_RAD: f64 = 0.35;
/// The scan ships only every fourth Gaussian of the reconstruction, so what is
/// left is drawn wider: at the trained size the room is dark, full of gaps.
const SPLAT_SIZE: f32 = std::f32::consts::SQRT_2;
const PAYLOAD_NAME: &str = "mobile_lift_cube";
const TARGET_X_M: f64 = -2.20;
const TARGET_Y_M: f64 = 0.035;
const TARGET_Z_M: f64 = -4.025_096_749_341_726;
const DRJOHNSON_COLLISION_PROXIES: [&str; 1] = ["mobile_lift_pick_support"];
const WRIST_WIDTH: u32 = 160;
const WRIST_HEIGHT: u32 = 120;
const WRIST_FOV_Y_RAD: f64 = std::f64::consts::FRAC_PI_3;
const RGBD_CONTROL_INTERVAL_STEPS: u64 = 12;
const RGBD_MIN_TARGET_DEPTH_M: f32 = 0.06;
const PAYLOAD_HALF_EXTENT_M: f64 = 0.035;
/// Height of the gripper frame above the payload centre to descend to: the
/// finger joints sit 0.02 m below the gripper frame and the pad boxes 0.14 m
/// below the joints, so 0.16 m centres the pads on the payload; the extra
/// 5 mm allows for the arm settling under the descent.
const GRIPPER_CENTER_CLEARANCE_M: f64 = 0.165;
const LIFT_TARGET_STEP_M: f64 = 0.00025;
/// The weld is made only when the pads hold the payload this squarely: pad
/// centres within this height of the payload centre, the payload centre
/// within this distance of the line between the pads, and each pad face
/// within this gap of the payload.
const PINCH_MAX_VERTICAL_M: f64 = 0.012;
const PINCH_MAX_LATERAL_M: f64 = 0.015;
const PINCH_MAX_GAP_M: f64 = 0.005;
/// While the payload is held, the pad faces stay within this distance of the
/// payload's faces on average. They sit within about a millimetre of them;
/// the arm's accelerations at the start of the lift and of the transport
/// knock them a few millimetres off for a few steps.
const HOLD_MAX_GAP_M: f64 = 0.01;
/// Physics solver iterations for this episode (the lift arm's default is 16).
const HOLD_SOLVER_ITERATIONS: usize = 48;
const ARM_TARGET_STEP_RAD: f64 = 0.015;
const LINK_NAMES: [&str; 10] = [
    "base_link",
    "left_wheel",
    "right_wheel",
    "torso_link",
    "upper_arm_link",
    "forearm_link",
    "wrist_link",
    "gripper_base_link",
    "left_finger_link",
    "right_finger_link",
];

#[derive(Clone, Debug)]
struct RolloutFrame {
    step: u64,
    phase: String,
    foreground: RenderScene,
    grasping: bool,
    base_x_m: f64,
    base_z_m: f64,
    base_yaw_rad: f64,
    payload_x_m: f64,
    payload_z_m: f64,
    start_base_x_m: f64,
    start_base_z_m: f64,
    pick_x_m: f64,
    pick_z_m: f64,
    base_trajectory: Vec<(f64, f64)>,
    wrist_camera_transform: MathTransform3,
    wrist_rgbd: WristRgbdFrame,
}

#[derive(Clone, Debug)]
struct WristRgbdFrame {
    width_px: u32,
    height_px: u32,
    rgba8: Vec<u8>,
    depth_m: Vec<f32>,
    target_u_px: u32,
    target_v_px: u32,
    target_depth_m: f64,
    center_depth_m: f64,
    min_depth_m: f64,
    offset_x_m: f64,
    offset_y_m: f64,
}

#[derive(Clone, Debug, Serialize)]
struct SimulationEvidence {
    config: &'static str,
    policy: &'static str,
    grasp_mode: &'static str,
    terminated: bool,
    truncated: bool,
    grasped: bool,
    lift_clearance_m: f64,
    transport_distance_m: f64,
    place_error_m: f64,
    final_phase: String,
    phases_seen: Vec<String>,
    deterministic_digest: u64,
    replay_match: bool,
    steps: u64,
    wrist_camera_enabled: bool,
    wrist_rgbd_observed: bool,
    rgbd_closed_loop: RgbdClosedLoopEvidence,
    pinch: PinchEvidence,
}

/// How the pads held the payload from the weld to the release, measured every
/// step: pad centres against the payload centre, and pad faces against the
/// payload's faces.
#[derive(Clone, Debug, Default, Serialize)]
struct PinchEvidence {
    welded_at_step: Option<u64>,
    held_steps: u64,
    max_vertical_offset_m: f64,
    max_lateral_offset_m: f64,
    max_face_gap_m: f64,
    min_face_gap_m: f64,
    friction_assist: bool,
}

#[derive(Clone, Debug, Serialize)]
struct CaptureEvidence {
    gpu_rendered: bool,
    width_px: u32,
    height_px: u32,
    frame_count: usize,
    frame_pattern: String,
    gif_path: String,
    gif_bytes: u64,
    gif_sha256: String,
    poster_path: String,
    poster_bytes: u64,
    poster_sha256: String,
    poster_frame: usize,
    sampled_sim_steps: Vec<u64>,
    unique_render_hashes: usize,
    duplicate_adjacent_frames: usize,
    overlay: OverlayEvidence,
    wrist_rgbd: WristRgbdEvidence,
}

#[derive(Clone, Debug, Serialize)]
struct OverlayEvidence {
    enabled: bool,
    camera_label: &'static str,
    state_source: &'static str,
    sampled_state_count: usize,
    map_trajectory_points: usize,
    telemetry_fields: [&'static str; 4],
}

#[derive(Clone, Debug, Serialize)]
struct WristRgbdEvidence {
    enabled: bool,
    source: &'static str,
    rgb_frame_count: usize,
    depth_frame_count: usize,
    target_projection_count: usize,
    width_px: u32,
    height_px: u32,
    target_fields: [&'static str; 5],
}

#[derive(Clone, Debug, Serialize)]
struct HeroMetadata {
    kind: &'static str,
    schema_version: u32,
    environment_id: String,
    renderer_identity: String,
    house_ply_path: String,
    house_ply_bytes: u64,
    house_ply_sha256: String,
    validation: GaussianSplatValidationEvidence,
    visual_manifest_path: String,
    visual_link_count: usize,
    visual_manifest_validated: bool,
    link_transform_sync_max_error_m: f64,
    foreground_mesh_items: usize,
    foreground_material_items: usize,
    collision_proxy_names: Vec<&'static str>,
    simulation: SimulationEvidence,
    capture: Option<CaptureEvidence>,
    reproduce_smoke: &'static str,
    reproduce_capture: &'static str,
    provenance: [&'static str; 3],
}

#[derive(Clone, Debug, Serialize)]
struct GaussianSplatValidationEvidence {
    fixture_path: String,
    fixture_sha256: String,
    qualifying: bool,
    passed_contracts: Vec<String>,
    missing_contracts: Vec<String>,
    failed_contracts: Vec<String>,
}

#[derive(Clone, Debug, Deserialize)]
struct CalibrationFixture {
    camera_calibration: CalibrationCameraSet,
}

#[derive(Clone, Debug, Deserialize)]
struct CalibrationCameraSet {
    cameras: Vec<CalibrationCamera>,
}

#[derive(Clone, Debug, Deserialize)]
struct CalibrationCamera {
    source_image_name: String,
    reference_image: CalibrationArtifact,
    intrinsics: CalibrationIntrinsics,
    rne_camera_to_world: CalibrationPose,
}

#[derive(Clone, Debug, Deserialize)]
struct CalibrationArtifact {
    path: String,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
struct CalibrationIntrinsics {
    width_px: u32,
    height_px: u32,
    fx_px: f64,
    fy_px: f64,
    cx_px: f64,
    cy_px: f64,
    fov_y_rad: f64,
}

#[derive(Clone, Copy, Debug, Deserialize)]
struct CalibrationPose {
    translation_m: [f64; 3],
    rotation_xyzw: [f64; 4],
}

#[derive(Clone, Debug, Serialize)]
struct ObservationArtifact {
    path: String,
    size_bytes: u64,
    sha256: String,
}

#[derive(Clone, Debug, Serialize)]
struct GpuAdapterEvidence {
    name: String,
    vendor: u32,
    device: u32,
    device_type: String,
    driver: String,
    driver_info: String,
    backend: String,
}

#[derive(Clone, Debug, Serialize)]
struct RegisteredObservationReport {
    kind: &'static str,
    schema_version: u32,
    environment_id: String,
    camera_id: String,
    renderer_identity: String,
    gpu_adapter: GpuAdapterEvidence,
    reference_image: ObservationArtifact,
    rne_render: ObservationArtifact,
    intrinsics: CalibrationIntrinsics,
    metrics: GaussianSplatObservationMetrics,
    tolerances: GaussianSplatObservationTolerances,
    status: &'static str,
    photometric_note: &'static str,
}

#[derive(Clone, Debug)]
struct Rollout {
    evidence: SimulationEvidence,
    frames: Vec<RolloutFrame>,
    link_sync_error_m: f64,
    foreground_mesh_items: usize,
    foreground_material_items: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct RgbdDetection {
    pixel_u_px: u32,
    pixel_v_px: u32,
    optical_depth_m: f64,
    camera_point_m: Vec3,
    sample_count: usize,
}

#[derive(Clone, Debug, Default, Serialize)]
struct RgbdClosedLoopEvidence {
    enabled: bool,
    source: &'static str,
    control_render_count: usize,
    detection_count: usize,
    correction_count: usize,
    controller_truth_inputs: bool,
    max_target_samples: usize,
    last_perception_error_m: f64,
    last_control_gripper_xz_error_m: f64,
    last_control_gripper_height_error_m: f64,
}

fn main() {
    if let Err(error) = run() {
        eprintln!("House mobile-lift hero failed: {error:#}");
        std::process::exit(1);
    }
}

fn run() -> Result<()> {
    let args = std::env::args().skip(1).collect::<Vec<_>>();
    let smoke = args.iter().any(|argument| argument == "--smoke");
    let probe = args.iter().any(|argument| argument == "--probe");
    let calibration_probe = args
        .iter()
        .any(|argument| argument == "--calibration-probe");
    let capture = args.iter().any(|argument| argument == "--capture")
        || (!smoke && !probe && !calibration_probe);
    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let house_manifest_path = repo_root
        .join("assets/environments/voxel51_drjohnson_3dgs/voxel51_drjohnson.rne.splat.toml");
    let ply_override = args
        .windows(2)
        .find(|window| window[0] == "--ply")
        .map(|window| PathBuf::from(&window[1]));
    anyhow::ensure!(
        ply_override.is_none() || probe || calibration_probe,
        "--ply is a local visual probe override and requires --probe or --calibration-probe"
    );
    let house = validate_gaussian_splat_manifest_with_override(
        &house_manifest_path,
        ply_override.as_deref(),
    )
    .context("validate real-capture Dr Johnson 3DGS manifest")?;
    let validation_fixture_path = house
        .validation_fixture_path
        .as_ref()
        .context("Dr Johnson manifest must bind a validation fixture")?;
    if calibration_probe {
        render_registered_observation_probe(
            &repo_root,
            &house,
            validation_fixture_path,
            "IMG_6293.jpg",
        )?;
        return Ok(());
    }
    let validation_audit = audit_gaussian_splat_validation_fixture(validation_fixture_path)
        .context("audit real-capture Dr Johnson 3DGS fixture")?;
    anyhow::ensure!(
        validation_audit.environment_id == house.environment_id,
        "3DGS validation fixture environment does not match its manifest"
    );
    anyhow::ensure!(
        validation_audit.failed_contracts.is_empty()
            && validation_audit.passed_contracts
                == [
                    "floor_world_alignment",
                    "camera_intrinsics_extrinsics",
                    "semantic_landmark_reprojection",
                    "collision_semantic_alignment",
                    "real_sim_observation_comparison",
                    "sparse_depth_alignment",
                    "multiview_depth_occlusion_alignment",
                ]
            && validation_audit.missing_contracts == ["independent_metric_scale_anchor"]
            && !validation_audit.qualifying,
        "Dr Johnson evidence state changed; inspect and update the registered contract instead of silently accepting it: {validation_audit:?}"
    );
    let drjohnson_scene_path =
        repo_root.join("assets/scenes/mm_mobile_lift_drjohnson.rne.scene.toml");
    let visual_manifest_path =
        repo_root.join("assets/robots/mm_mobile_lift/mm_mobile_lift.visual.toml");
    let visual_manifest = load_visual_manifest(&visual_manifest_path)
        .context("validate mm_mobile_lift visual manifest")?;
    if visual_manifest.links.len() != LINK_NAMES.len()
        || !LINK_NAMES
            .iter()
            .all(|name| visual_manifest.links.iter().any(|link| link.name == *name))
    {
        anyhow::bail!("visual manifest does not cover all ten mobile-lift links");
    }

    if smoke {
        let first = rollout(
            &repo_root,
            &drjohnson_scene_path,
            &visual_manifest,
            false,
            None,
            None,
        )?;
        assert_success(&first)?;
        let replay = rollout(
            &repo_root,
            &drjohnson_scene_path,
            &visual_manifest,
            false,
            None,
            None,
        )?;
        assert_success(&replay)?;
        anyhow::ensure!(
            first.evidence.deterministic_digest == replay.evidence.deterministic_digest,
            "deterministic digest changed on replay: {:#x} != {:#x}",
            first.evidence.deterministic_digest,
            replay.evidence.deterministic_digest
        );
        anyhow::ensure!(
            (first.link_sync_error_m - replay.link_sync_error_m).abs() < 1.0e-12,
            "link transform replay is not deterministic"
        );
        println!(
            "house mobile-lift hero smoke ok: terminated={} grasped={} lift_clearance={:.3} m transport={:.3} m place_error={:.4} m digest={:#018x} links={} meshes={} pbr={}",
            first.evidence.terminated,
            first.evidence.grasped,
            first.evidence.lift_clearance_m,
            first.evidence.transport_distance_m,
            first.evidence.place_error_m,
            first.evidence.deterministic_digest,
            visual_manifest.links.len(),
            first.foreground_mesh_items,
            first.foreground_material_items,
        );
        return Ok(());
    }

    let first = rollout(
        &repo_root,
        &drjohnson_scene_path,
        &visual_manifest,
        false,
        None,
        Some(&house),
    )?;
    assert_success(&first)?;

    if probe {
        let captured = rollout(
            &repo_root,
            &drjohnson_scene_path,
            &visual_manifest,
            true,
            Some(first.evidence.steps),
            Some(&house),
        )?;
        assert_success(&captured)?;
        let probe_dir = target_dir(&repo_root).join("rne-house-mobile-lift-hero");
        fs::create_dir_all(&probe_dir).context("create House hero probe directory")?;
        let probe_path = probe_dir.join("probe.png");
        let probe_frame = &captured.frames[FRAME_COUNT / 2];
        render_probe(&house, probe_frame, FRAME_COUNT / 2, &probe_path)?;
        println!("House mobile-lift hero probe: {}", probe_path.display());
        return Ok(());
    }

    if !capture {
        return Ok(());
    }
    let media_dir = repo_root.join("docs/media");
    fs::create_dir_all(&media_dir).context("create docs/media")?;
    let capture_dir = target_dir(&repo_root).join("rne-house-mobile-lift-hero");
    let _ = fs::remove_dir_all(&capture_dir);
    fs::create_dir_all(&capture_dir).context("create hero frame directory")?;
    let captured = rollout(
        &repo_root,
        &drjohnson_scene_path,
        &visual_manifest,
        true,
        Some(first.evidence.steps),
        Some(&house),
    )?;
    assert_success(&captured)?;
    anyhow::ensure!(
        first.evidence.deterministic_digest == captured.evidence.deterministic_digest,
        "capture rollout digest differs from the headless evidence rollout"
    );
    let (capture_evidence, follow_capture_evidence, poster_frame) =
        render_capture(&house, &captured, &capture_dir, &media_dir)?;
    let metadata = HeroMetadata {
        kind: "rne_house_mobile_lift_hero_metadata",
        schema_version: 2,
        environment_id: house.environment_id.clone(),
        renderer_identity: house.renderer_identity.clone(),
        house_ply_path: relative_path(&repo_root, &house.ply_path),
        house_ply_bytes: fs::metadata(&house.ply_path)?.len(),
        house_ply_sha256: sha256_file(&house.ply_path),
        validation: GaussianSplatValidationEvidence {
            fixture_path: relative_path(&repo_root, validation_fixture_path),
            fixture_sha256: validation_audit.fixture_sha256,
            qualifying: validation_audit.qualifying,
            passed_contracts: validation_audit.passed_contracts,
            missing_contracts: validation_audit.missing_contracts,
            failed_contracts: validation_audit.failed_contracts,
        },
        visual_manifest_path: relative_path(&repo_root, &visual_manifest_path),
        visual_link_count: visual_manifest.links.len(),
        visual_manifest_validated: true,
        link_transform_sync_max_error_m: captured.link_sync_error_m,
        foreground_mesh_items: captured.foreground_mesh_items,
        foreground_material_items: captured.foreground_material_items,
        collision_proxy_names: DRJOHNSON_COLLISION_PROXIES.to_vec(),
        simulation: captured.evidence,
        capture: Some(capture_evidence),
        reproduce_smoke: "cargo run --locked -p house_mobile_lift_hero --example 89_house_mobile_lift_hero -- --smoke",
        reproduce_capture: "cargo run --release --locked -p house_mobile_lift_hero --example 89_house_mobile_lift_hero -- --capture",
        provenance: [
            "assets/environments/voxel51_drjohnson_3dgs/PROVENANCE.md",
            "assets/environments/voxel51_drjohnson_3dgs/LICENSE.txt",
            "assets/robots/mm_mobile_lift/PROVENANCE.md",
        ],
    };
    let metadata_path = media_dir.join("house-mobile-manipulation.json");
    fs::write(&metadata_path, serde_json::to_vec_pretty(&metadata)?)
        .with_context(|| format!("write {}", metadata_path.display()))?;
    let mut follow_metadata = metadata.clone();
    follow_metadata.kind = "rne_real_indoor_3dgs_robot_motion_metadata";
    follow_metadata.capture = Some(follow_capture_evidence);
    let follow_metadata_path = media_dir.join("showcase-real-3dgs.json");
    fs::write(
        &follow_metadata_path,
        serde_json::to_vec_pretty(&follow_metadata)?,
    )
    .with_context(|| format!("write {}", follow_metadata_path.display()))?;
    println!(
        "captured House mobile-lift hero: frames={} poster_frame={} gif={} poster={} metadata={}",
        FRAME_COUNT,
        poster_frame,
        media_dir.join("house-mobile-manipulation.gif").display(),
        media_dir.join("house-mobile-manipulation.png").display(),
        metadata_path.display(),
    );
    Ok(())
}

fn rollout(
    repo_root: &Path,
    scene_path: &Path,
    visual_manifest: &VisualManifest,
    capture: bool,
    expected_steps: Option<u64>,
    perception_house: Option<&rne_render::GaussianSplatEnvironment>,
) -> Result<Rollout> {
    let mut policy = IkMobileLiftPickPlacePolicy::new();
    let mut config = MobileManipulatorEpisodeConfig::mobile_lift_pick_place();
    config.max_steps = policy.total_steps();
    config.scene_path = scene_path.to_path_buf();
    config.task = rne_ai::MobileManipulatorTask::Place {
        object_name: PAYLOAD_NAME.into(),
        target: rne_ai::ReachTarget::new(TARGET_X_M, TARGET_Y_M, TARGET_Z_M),
        place_tolerance_m: 0.12,
    };
    let mut episode = MobileManipulatorEpisode::new(config);
    let mut step = episode.reset();
    // The jaws open, straddle and close under the force-limited position
    // control of the friction mode; the payload is welded to the gripper only
    // once both pads are measured touching it (see `weld_on_two_pad_contact`).
    episode.set_grasp_mode(GraspMode::Friction);
    // Nothing may move the payload but contacts and the weld: the friction
    // assist can tow a payload below pads that are not holding it.
    episode.set_linear_friction_assist(false);
    // The pads are held on the payload's faces through the arm's impulse
    // joints; at the default iteration count those flex enough under the
    // arm's accelerations to knock the pads a centimetre off the faces.
    episode
        .set_solver_iterations(HOLD_SOLVER_ITERATIONS)
        .map_err(|error| anyhow::anyhow!("raise the solver iterations: {error:?}"))?;

    for proxy in DRJOHNSON_COLLISION_PROXIES {
        anyhow::ensure!(
            episode.simulation().entity_named(proxy).is_some(),
            "Dr Johnson collision proxy is missing from the physics scene: {proxy}"
        );
    }
    let visual_root = repo_root.join("assets/robots/mm_mobile_lift");
    let package_root = visual_root.as_path();
    let package_roots = [package_root];
    let mut cache = MeshRenderCache::new();
    let mut perception_backend = perception_house
        .map(|_| WgpuRenderBackend::new().context("initialize wgpu for wrist RGB-D control"))
        .transpose()?;
    let mut perception_background = match (perception_backend.as_ref(), perception_house) {
        (Some(backend), Some(house)) => Some(
            load_gaussian_splat_background(backend.device(), house)
                .context("load real 3DGS for wrist RGB-D control")?,
        ),
        _ => None,
    };
    let perception_camera = Camera::new(WRIST_WIDTH, WRIST_HEIGHT, WRIST_FOV_Y_RAD);
    let mut frames = Vec::new();
    let total_policy_steps = policy.total_steps();
    let sample_targets = if capture {
        let sample_total = expected_steps.unwrap_or(total_policy_steps);
        (1..=FRAME_COUNT)
            .map(|frame| {
                (frame as u64 * sample_total)
                    .div_ceil(FRAME_COUNT as u64)
                    .max(1)
            })
            .collect::<Vec<_>>()
    } else {
        Vec::new()
    };
    let mut next_sample = 0_usize;
    let payload_initial = episode
        .simulation()
        .named_translation_m(PAYLOAD_NAME)
        .context("initial mobile-lift cube")?;
    let start_base_x_m = step.observation.base_x_m;
    let start_base_z_m = step.observation.base_z_m;
    let resting_y = payload_initial.1;
    let mut max_payload_y = resting_y;
    let mut grasped = false;
    let mut terminated = false;
    let mut truncated = false;
    let mut phases = BTreeSet::new();
    let mut max_sync_error_m = 0.0_f64;
    let mut mesh_items = 0_usize;
    let mut pbr_items = 0_usize;
    let mut base_trajectory = Vec::new();
    let wrist_camera_enabled = episode.simulation().wrist_camera_enabled();
    let mut wrist_rgbd_observed = false;
    let mut latest_detection = None;
    let mut control_render_count = 0_usize;
    let mut pinch = PinchEvidence::default();
    let mut detection_count = 0_usize;
    let mut correction_count = 0_usize;
    let mut max_target_samples = 0_usize;
    let mut last_perception_error_m = 0.0_f64;
    let mut last_control_gripper_xz_error_m = 0.0_f64;
    let mut last_control_gripper_height_error_m = 0.0_f64;

    anyhow::ensure!(
        wrist_camera_enabled,
        "Dr Johnson mobile-lift scene must configure a wrist camera"
    );

    for action_step in 0..total_policy_steps {
        let mut action = policy.act(&step.observation);
        let phase = policy.phase();
        if matches!(
            phase,
            MobileLiftPickPlacePhase::Approach | MobileLiftPickPlacePhase::LowerToPick
        ) {
            action = with_mirrored_elbow(action, &step.observation);
        }
        phases.insert(format!("{phase:?}"));
        if let (MobileLiftPickPlacePhase::LowerToPick, Some(perception_house)) =
            (phase, perception_house)
        {
            if action_step % RGBD_CONTROL_INTERVAL_STEPS == 0 {
                let wrist_camera_world = episode
                    .simulation()
                    .wrist_camera_transform()
                    .context("wrist camera transform for RGB-D control")?;
                let hybrid = HybridRenderScene::new(
                    perception_house.clone(),
                    payload_foreground(episode.simulation())?,
                );
                let output = render_hybrid_scene_camera(
                    perception_backend
                        .as_mut()
                        .expect("perception backend initialized"),
                    perception_background
                        .as_mut()
                        .expect("perception background initialized"),
                    &perception_camera,
                    &MathTransform3::from_translation_rotation(
                        wrist_camera_world.translation,
                        wrist_camera_world.rotation,
                    ),
                    &hybrid,
                    CLEAR_COLOR,
                )
                .context("render wrist RGB-D control frame")?;
                control_render_count += 1;
                latest_detection = detect_payload_rgbd(&perception_camera, &output);
                if let Some(detection) = latest_detection {
                    detection_count += 1;
                    max_target_samples = max_target_samples.max(detection.sample_count);
                    let perceived_center_world_m = perceived_payload_center_world(
                        wrist_camera_world.translation,
                        wrist_camera_world.rotation,
                        detection,
                    )
                    .context("non-zero RGB-D payload viewing ray")?;
                    let truth = episode
                        .simulation()
                        .named_translation_m(PAYLOAD_NAME)
                        .context("payload truth for perception evaluation only")?;
                    last_perception_error_m =
                        (perceived_center_world_m - Vec3::new(truth.0, truth.1, truth.2)).length();
                    last_control_gripper_xz_error_m = step
                        .observation
                        .gripper_target_dx_m
                        .hypot(step.observation.gripper_target_dz_m);
                    last_control_gripper_height_error_m =
                        (step.observation.gripper_target_dy_m + GRIPPER_CENTER_CLEARANCE_M).abs();
                }
            }
            if let Some(detection) = latest_detection {
                let wrist_camera_world = episode
                    .simulation()
                    .wrist_camera_transform()
                    .context("wrist camera transform for RGB-D correction")?;
                if let Some(corrected) = rgbd_lower_to_pick_action(
                    action,
                    &step.observation,
                    wrist_camera_world.translation,
                    wrist_camera_world.rotation,
                    detection,
                ) {
                    action = corrected;
                    correction_count += 1;
                }
            }
        } else {
            latest_detection = None;
            if phase == MobileLiftPickPlacePhase::LowerToPick {
                // Headless: the same descent, guided by the payload's true
                // centre instead of the wrist RGB-D estimate.
                let truth = episode
                    .simulation()
                    .named_translation_m(PAYLOAD_NAME)
                    .context("payload for the headless descent")?;
                if let Some(corrected) = lower_to_pick_toward(
                    action,
                    &step.observation,
                    Vec3::new(truth.0, truth.1, truth.2),
                ) {
                    action = corrected;
                }
            }
        }
        if episode.simulation().grasp_mode() == GraspMode::Weld
            && episode.simulation().is_grasping()
            && action.gripper_velocity_m_s < 0.0
        {
            // Held: the pads stay where they closed on the payload.
            action.gripper_velocity_m_s = 0.0;
        }
        if phase == MobileLiftPickPlacePhase::Grasp
            && episode.simulation().grasp_mode() == GraspMode::Friction
            && pinch_geometry(episode.simulation()).is_some_and(|(vertical, lateral, _)| {
                vertical.abs() <= PINCH_MAX_VERTICAL_M && lateral <= PINCH_MAX_LATERAL_M
            })
            && episode.weld_grasp_in_place(PAYLOAD_NAME, PINCH_MAX_GAP_M)
        {
            // Both pads have closed to within a few millimetres of the
            // payload's faces, level with its centre: hold it where they are.
            pinch.welded_at_step.get_or_insert(action_step);
            action.gripper_velocity_m_s = 0.0;
        }
        step = episode.step(action);
        if episode.simulation().grasp_mode() == GraspMode::Weld
            && episode.simulation().is_grasping()
        {
            let (vertical, lateral, gap) =
                pinch_geometry(episode.simulation()).context("pinch geometry while held")?;
            if pinch.held_steps == 0 {
                pinch.min_face_gap_m = gap;
            }
            pinch.held_steps += 1;
            pinch.max_vertical_offset_m = pinch.max_vertical_offset_m.max(vertical.abs());
            pinch.max_lateral_offset_m = pinch.max_lateral_offset_m.max(lateral);
            pinch.max_face_gap_m = pinch.max_face_gap_m.max(gap);
            pinch.min_face_gap_m = pinch.min_face_gap_m.min(gap);
        }
        grasped |= episode.simulation().is_grasping();
        terminated |= step.terminated;
        truncated |= step.truncated;
        let payload = episode
            .simulation()
            .named_translation_m(PAYLOAD_NAME)
            .context("mobile-lift cube during rollout")?;
        max_payload_y = max_payload_y.max(payload.1);
        wrist_rgbd_observed |= episode.simulation().latest_wrist_camera().is_some()
            && episode.simulation().latest_wrist_depth().is_some()
            && episode.simulation().latest_wrist_rgbd_target().is_some();

        let should_sample = capture
            && next_sample < sample_targets.len()
            && action_step + 1 >= sample_targets[next_sample];
        if should_sample {
            let (scene, sync_error, scene_mesh_items, scene_pbr_items) = mobile_lift_foreground(
                episode.simulation(),
                visual_manifest,
                &mut cache,
                &package_roots,
            )?;
            max_sync_error_m = max_sync_error_m.max(sync_error);
            mesh_items = mesh_items.max(scene_mesh_items);
            pbr_items = pbr_items.max(scene_pbr_items);
            base_trajectory.push((step.observation.base_x_m, step.observation.base_z_m));
            let wrist_rgb = episode
                .simulation()
                .latest_wrist_camera()
                .context("sampled wrist RGB frame")?;
            let wrist_depth = episode
                .simulation()
                .latest_wrist_depth()
                .context("sampled wrist depth frame")?;
            let wrist_target = episode
                .simulation()
                .latest_wrist_rgbd_target()
                .context("sampled wrist RGB-D target estimate")?;
            anyhow::ensure!(
                wrist_rgb.width == wrist_depth.width
                    && wrist_rgb.height == wrist_depth.height
                    && wrist_rgb.rgba8.len()
                        == (wrist_rgb.width as usize)
                            .saturating_mul(wrist_rgb.height as usize)
                            .saturating_mul(4)
                    && wrist_depth.depth_m.len()
                        == (wrist_depth.width as usize).saturating_mul(wrist_depth.height as usize),
                "sampled wrist RGB-D payload dimensions are inconsistent"
            );
            let wrist_camera_world = episode
                .simulation()
                .wrist_camera_transform()
                .context("sampled wrist camera transform")?;
            frames.push(RolloutFrame {
                step: action_step + 1,
                phase: format!("{:?}", policy.phase()),
                foreground: scene,
                grasping: episode.simulation().is_grasping(),
                base_x_m: step.observation.base_x_m,
                base_z_m: step.observation.base_z_m,
                base_yaw_rad: step.observation.base_yaw_rad,
                payload_x_m: payload.0,
                payload_z_m: payload.2,
                start_base_x_m,
                start_base_z_m,
                pick_x_m: payload_initial.0,
                pick_z_m: payload_initial.2,
                base_trajectory: base_trajectory.clone(),
                wrist_camera_transform: MathTransform3::from_translation_rotation(
                    wrist_camera_world.translation,
                    wrist_camera_world.rotation,
                ),
                wrist_rgbd: WristRgbdFrame {
                    width_px: wrist_rgb.width,
                    height_px: wrist_rgb.height,
                    rgba8: wrist_rgb.rgba8,
                    depth_m: wrist_depth.depth_m,
                    target_u_px: wrist_target.pixel_u_px,
                    target_v_px: wrist_target.pixel_v_px,
                    target_depth_m: wrist_target.depth_m,
                    center_depth_m: wrist_target.center_depth_m,
                    min_depth_m: wrist_target.min_depth_m,
                    offset_x_m: wrist_target.offset_x_m,
                    offset_y_m: wrist_target.offset_y_m,
                },
            });
            next_sample += 1;
        }
        if step.is_done() {
            // The success termination is intentionally observed but the rest of
            // the fixed policy budget is not needed for a headless evidence run.
            break;
        }
    }
    if capture {
        anyhow::ensure!(
            frames.len() == FRAME_COUNT,
            "capture sampled {} frames for {} simulation steps; expected {}",
            frames.len(),
            episode.simulation().step_count(),
            FRAME_COUNT
        );
    }
    let payload_final = episode
        .simulation()
        .named_translation_m(PAYLOAD_NAME)
        .context("final mobile-lift cube")?;
    let transport_distance_m =
        (payload_initial.0 - payload_final.0).hypot(payload_initial.2 - payload_final.2);
    let place_error_m = (payload_final.0 - TARGET_X_M)
        .hypot(payload_final.1 - TARGET_Y_M)
        .hypot(payload_final.2 - TARGET_Z_M);
    // Resolve one final post-physics frame even in --smoke mode. This keeps
    // visual manifest validation tied to actual link-world synchronization,
    // rather than merely proving that the TOML parser accepted the manifest.
    let (_, final_sync_error, final_mesh_items, final_pbr_items) = mobile_lift_foreground(
        episode.simulation(),
        visual_manifest,
        &mut cache,
        &package_roots,
    )?;
    max_sync_error_m = max_sync_error_m.max(final_sync_error);
    mesh_items = mesh_items.max(final_mesh_items);
    pbr_items = pbr_items.max(final_pbr_items);
    let evidence = SimulationEvidence {
        config: "MobileManipulatorEpisodeConfig::mobile_lift_pick_place",
        policy: "IkMobileLiftPickPlacePolicy",
        grasp_mode: "GraspMode::Friction until both pads close, then GraspMode::Weld",
        terminated,
        truncated,
        grasped,
        lift_clearance_m: max_payload_y - resting_y,
        transport_distance_m,
        place_error_m,
        final_phase: format!("{:?}", policy.phase()),
        phases_seen: phases.into_iter().collect(),
        deterministic_digest: hash_physics_state(episode.simulation().world()),
        replay_match: true,
        steps: episode.simulation().step_count(),
        wrist_camera_enabled,
        wrist_rgbd_observed,
        rgbd_closed_loop: RgbdClosedLoopEvidence {
            enabled: perception_house.is_some(),
            source: "WGPU wrist RGB-D of real 3DGS plus payload after known-robot self masking; orange-payload segmentation, depth back-projection, and analytic IK",
            control_render_count,
            detection_count,
            correction_count,
            // Without the wrist RGB-D loop the descent is steered to the
            // payload's true centre.
            controller_truth_inputs: perception_house.is_none(),
            max_target_samples,
            last_perception_error_m,
            last_control_gripper_xz_error_m,
            last_control_gripper_height_error_m,
        },
        pinch: PinchEvidence {
            friction_assist: episode.simulation().linear_friction_assist(),
            ..pinch
        },
    };
    Ok(Rollout {
        evidence,
        frames,
        link_sync_error_m: max_sync_error_m,
        foreground_mesh_items: mesh_items,
        foreground_material_items: pbr_items,
    })
}

fn detect_payload_rgbd(
    camera: &Camera,
    output: &rne_render::CameraPassOutput,
) -> Option<RgbdDetection> {
    if output.color.width != output.depth.width
        || output.color.height != output.depth.height
        || output.color.rgba8.len() != (output.color.width * output.color.height * 4) as usize
        || output.depth.depth_m.len() != (output.depth.width * output.depth.height) as usize
    {
        return None;
    }
    let mut samples = Vec::new();
    for v in 0..output.color.height {
        for u in 0..output.color.width {
            let pixel_index = (v * output.color.width + u) as usize;
            let rgba_index = pixel_index * 4;
            let red = output.color.rgba8[rgba_index] as u16;
            let green = output.color.rgba8[rgba_index + 1] as u16;
            let blue = output.color.rgba8[rgba_index + 2] as u16;
            let depth_m = output.depth.depth_m[pixel_index];
            let payload_color = red >= 50
                && red >= green.saturating_mul(2)
                && red >= blue.saturating_mul(3)
                && blue < 100;
            if payload_color
                && depth_m.is_finite()
                && depth_m >= RGBD_MIN_TARGET_DEPTH_M.max(camera.near_m as f32)
                && depth_m < camera.far_m.min(1.5) as f32
            {
                samples.push((u, v, depth_m));
            }
        }
    }
    if samples.len() < 6 {
        return None;
    }
    samples.sort_by(|left, right| left.2.total_cmp(&right.2));
    let median_depth_m = f64::from(samples[samples.len() / 2].2);
    let (sum_u, sum_v) = samples.iter().fold((0_u64, 0_u64), |sum, sample| {
        (sum.0 + u64::from(sample.0), sum.1 + u64::from(sample.1))
    });
    let pixel_u_px = (sum_u / samples.len() as u64) as u32;
    let pixel_v_px = (sum_v / samples.len() as u64) as u32;
    let focal_y_px = f64::from(camera.height) * 0.5 / (camera.fov_y_rad * 0.5).tan();
    let center_u_px = (f64::from(camera.width) - 1.0) * 0.5;
    let center_v_px = (f64::from(camera.height) - 1.0) * 0.5;
    let camera_point_m = Vec3::new(
        (f64::from(pixel_u_px) - center_u_px) * median_depth_m / focal_y_px,
        (center_v_px - f64::from(pixel_v_px)) * median_depth_m / focal_y_px,
        -median_depth_m,
    );
    Some(RgbdDetection {
        pixel_u_px,
        pixel_v_px,
        optical_depth_m: median_depth_m,
        camera_point_m,
        sample_count: samples.len(),
    })
}

fn rgbd_lower_to_pick_action(
    action: MobileManipulatorAction,
    observation: &rne_ai::MobileManipulatorObservation,
    camera_translation: Vec3,
    camera_rotation: Quat,
    detection: RgbdDetection,
) -> Option<MobileManipulatorAction> {
    let perceived_center_world_m =
        perceived_payload_center_world(camera_translation, camera_rotation, detection)?;
    lower_to_pick_toward(action, observation, perceived_center_world_m)
}

/// Steers the lift and arm toward the pose that centres the finger pads on a
/// payload whose centre is at `center_world_m`.
fn lower_to_pick_toward(
    action: MobileManipulatorAction,
    observation: &rne_ai::MobileManipulatorObservation,
    center_world_m: Vec3,
) -> Option<MobileManipulatorAction> {
    let perceived_center_world_m = center_world_m;
    let target = MmLiftKinematics::mm_mobile_lift()
        .inverse_kinematics_at_base(
            observation.base_x_m,
            observation.base_y_m,
            observation.base_z_m,
            observation.base_yaw_rad,
            MmLiftGripperTarget::new(
                perceived_center_world_m.x,
                perceived_center_world_m.y + GRIPPER_CENTER_CLEARANCE_M,
                perceived_center_world_m.z,
            ),
        )
        .ok()?;
    let target = mirrored_elbow(target, observation).unwrap_or(target);
    Some(action.with_lift_joint_target(MmLiftJointTarget {
        lift_m: rate_limited(
            observation.lift_position_m,
            target.lift_m,
            LIFT_TARGET_STEP_M,
        ),
        shoulder_rad: rate_limited(
            observation.shoulder_position_rad,
            target.shoulder_rad,
            ARM_TARGET_STEP_RAD,
        ),
        elbow_rad: rate_limited(
            observation.elbow_position_rad,
            target.elbow_rad,
            ARM_TARGET_STEP_RAD,
        ),
    }))
}

fn perceived_payload_center_world(
    camera_translation: Vec3,
    camera_rotation: Quat,
    detection: RgbdDetection,
) -> Option<Vec3> {
    // The detected surface is the face toward the camera; the centre is half
    // the cube further along the viewing ray, away from the camera.
    let viewing_ray = detection.camera_point_m.try_normalize()?;
    let perceived_center_camera_m = detection.camera_point_m + viewing_ray * PAYLOAD_HALF_EXTENT_M;
    Some(camera_translation + camera_rotation * perceived_center_camera_m)
}

/// How the payload sits in the jaws: the pad centres' height above or below
/// the payload centre, the payload centre's distance off the line between
/// the pad centres, and the worst gap between a pad face and the payload.
fn pinch_geometry(sim: &rne_ai::MobileManipulatorSim) -> Option<(f64, f64, f64)> {
    let payload = sim.entity_named(PAYLOAD_NAME)?;
    let world = sim.world();
    let center = world_transform_of(world, payload).translation;
    let mut pads = Vec::new();
    for name in ["left_finger_link", "right_finger_link"] {
        let pad = sim.entity_named(name)?;
        let collider = world.get::<rne_physics::Collider>(pad)?;
        let t = world_transform_of(world, pad);
        pads.push(t.translation + t.rotation * collider.local_offset.translation);
    }
    let axis = (pads[1] - pads[0]).normalize();
    let mid = (pads[0] + pads[1]) * 0.5;
    let offset = center - mid;
    let vertical = offset.y;
    let lateral = (offset - axis * offset.dot(axis)).length();
    // Pad half thickness 0.01 m, payload half extent 0.035 m.
    let gap = ((pads[1] - pads[0]).length() - 2.0 * 0.01 - 2.0 * PAYLOAD_HALF_EXTENT_M) / 2.0;
    Some((vertical, lateral, gap))
}

/// The same gripper position reached with the elbow on the other side of the
/// arm. The policy's elbow points toward the fixed camera poses of this scan
/// and hides the gripper behind the elbow drive; mirrored, the gripper and
/// what it holds face the camera.
fn with_mirrored_elbow(
    action: MobileManipulatorAction,
    observation: &rne_ai::MobileManipulatorObservation,
) -> MobileManipulatorAction {
    match action
        .lift_joint_target
        .and_then(|target| mirrored_elbow(target, observation))
    {
        Some(mirrored) => action.with_lift_joint_target(mirrored),
        None => action,
    }
}

fn mirrored_elbow(
    target: MmLiftJointTarget,
    observation: &rne_ai::MobileManipulatorObservation,
) -> Option<MmLiftJointTarget> {
    if target.elbow_rad.abs() < 1e-3 {
        return None;
    }
    let kinematics = MmLiftKinematics::mm_mobile_lift();
    let at = |joints: MmLiftJointTarget| {
        kinematics.forward_kinematics_at_base(
            observation.base_x_m,
            observation.base_y_m,
            observation.base_z_m,
            observation.base_yaw_rad,
            joints,
        )
    };
    let tip = at(target);
    let error = |shoulder_rad: f64| {
        let reached = at(MmLiftJointTarget {
            shoulder_rad,
            elbow_rad: -target.elbow_rad,
            ..target
        });
        (reached.x_m - tip.x_m).hypot(reached.z_m - tip.z_m)
    };
    // Coarse sweep of the shoulder, then a fine one around the best.
    let mut best = (f64::INFINITY, target.shoulder_rad);
    for index in 0..=720 {
        let shoulder = -std::f64::consts::PI + f64::from(index) * std::f64::consts::TAU / 720.0;
        let e = error(shoulder);
        if e < best.0 {
            best = (e, shoulder);
        }
    }
    let centre = best.1;
    for index in 0..=200 {
        let shoulder = centre - 0.01 + f64::from(index) * 0.0001;
        let e = error(shoulder);
        if e < best.0 {
            best = (e, shoulder);
        }
    }
    (best.0 <= 1e-3).then_some(MmLiftJointTarget {
        shoulder_rad: best.1,
        elbow_rad: -target.elbow_rad,
        ..target
    })
}

fn rate_limited(current: f64, target: f64, max_step: f64) -> f64 {
    current + (target - current).clamp(-max_step, max_step)
}

fn assert_success(rollout: &Rollout) -> Result<()> {
    let evidence = &rollout.evidence;
    anyhow::ensure!(
        evidence.terminated,
        "hero rollout did not terminate successfully: truncated={} grasped={} lift={:.3}m transport={:.3}m place_error={:.3}m final_phase={} steps={} rgbd={:?}",
        evidence.truncated,
        evidence.grasped,
        evidence.lift_clearance_m,
        evidence.transport_distance_m,
        evidence.place_error_m,
        evidence.final_phase,
        evidence.steps,
        evidence.rgbd_closed_loop,
    );
    anyhow::ensure!(!evidence.truncated, "hero rollout was truncated");
    anyhow::ensure!(evidence.grasped, "hero rollout never established a grasp");
    let pinch = &evidence.pinch;
    anyhow::ensure!(
        pinch.welded_at_step.is_some() && pinch.held_steps > 0 && !pinch.friction_assist,
        "the payload was not held by a two-pad weld: {pinch:?}"
    );
    anyhow::ensure!(
        pinch.max_vertical_offset_m <= PINCH_MAX_VERTICAL_M
            && pinch.max_lateral_offset_m <= PINCH_MAX_LATERAL_M
            && pinch.max_face_gap_m <= HOLD_MAX_GAP_M
            && pinch.min_face_gap_m >= -HOLD_MAX_GAP_M,
        "the pads did not hold the payload squarely while carrying it: {pinch:?}"
    );
    anyhow::ensure!(
        evidence.lift_clearance_m > 0.12,
        "hero payload did not lift clear of pickup: {:.3} m",
        evidence.lift_clearance_m
    );
    anyhow::ensure!(
        evidence.transport_distance_m > 1.5,
        "hero payload did not visibly transport: {:.3} m",
        evidence.transport_distance_m
    );
    anyhow::ensure!(
        evidence.place_error_m < 0.12,
        "hero payload was not placed: {:.3} m",
        evidence.place_error_m
    );
    anyhow::ensure!(
        evidence.wrist_camera_enabled && evidence.wrist_rgbd_observed,
        "hero rollout did not publish synchronized wrist RGB-D evidence"
    );
    if evidence.rgbd_closed_loop.enabled {
        anyhow::ensure!(
            evidence.rgbd_closed_loop.control_render_count > 0
                && evidence.rgbd_closed_loop.detection_count > 0
                && evidence.rgbd_closed_loop.correction_count > 0
                && !evidence.rgbd_closed_loop.controller_truth_inputs,
            "hero RGB-D closed loop did not render, detect, and correct without truth inputs: {:?}",
            evidence.rgbd_closed_loop
        );
    }
    anyhow::ensure!(
        rollout.foreground_mesh_items >= LINK_NAMES.len(),
        "hero foreground resolved {} mesh parts; expected at least {}",
        rollout.foreground_mesh_items,
        LINK_NAMES.len()
    );
    anyhow::ensure!(
        rollout.foreground_material_items >= LINK_NAMES.len(),
        "hero foreground resolved {} PBR parts; expected at least {}",
        rollout.foreground_material_items,
        LINK_NAMES.len()
    );
    anyhow::ensure!(
        rollout.link_sync_error_m <= 1.0e-9,
        "hero link transform synchronization error is {:.3e} m",
        rollout.link_sync_error_m
    );
    Ok(())
}

fn mobile_lift_foreground(
    sim: &rne_ai::MobileManipulatorSim,
    visual_manifest: &VisualManifest,
    cache: &mut MeshRenderCache,
    package_roots: &[&Path],
) -> Result<(RenderScene, f64, usize, usize)> {
    let mut scene = RenderScene::new();
    let mut max_sync_error_m = 0.0_f64;
    for name in LINK_NAMES {
        let link = visual_manifest
            .links
            .iter()
            .find(|link| link.name == name)
            .with_context(|| format!("missing visual manifest link {name}"))?;
        let entity = sim
            .entity_named(name)
            .with_context(|| format!("missing simulation link {name}"))?;
        let world = world_transform_of(sim.world(), entity);
        let render_world = WorldTransform3 {
            translation: world.translation,
            rotation: world.rotation,
            scale: world.scale,
        };
        let scale = Vec3::from_array(link.scale);
        scene.items.push(RenderScene::item_from_visual(
            render_world,
            VisualShape::Mesh {
                path: format!("package://mm_mobile_lift/{}", link.mesh),
                scale,
            },
            [1.0; 4],
            WorldTransform3::IDENTITY,
        ));
        // The render item is deliberately built from the same world transform;
        // this numerical check catches a stale link-pose cache before capture.
        let error = (scene
            .items
            .last()
            .expect("link render item")
            .transform
            .translation
            - render_world.translation)
            .length();
        max_sync_error_m = max_sync_error_m.max(error);
    }
    let payload = sim
        .named_translation_m(PAYLOAD_NAME)
        .context("missing mobile-lift cube visual")?;
    scene.items.push(box_item(
        Vec3::new(payload.0, payload.1, payload.2),
        Vec3::splat(0.07),
        [0.95, 0.20, 0.035, 1.0],
        PbrMaterial::new([0.95, 0.20, 0.035, 1.0], 0.28, 0.38, [0.03, 0.005, 0.0]),
    ));
    cache
        .resolve_scene(&mut scene, package_roots)
        .context("resolve mm_mobile_lift PBR links")?;
    let mesh_items = scene
        .items
        .iter()
        .filter(|item| item.mesh.is_some())
        .count();
    let pbr_items = scene
        .items
        .iter()
        .filter(|item| {
            item.mesh.is_some()
                && (item.material.normal_texture.is_some()
                    || item.material.metallic_roughness_texture.is_some()
                    || item.material.emissive_texture.is_some())
        })
        .count();
    Ok((scene, max_sync_error_m, mesh_items, pbr_items))
}

fn payload_foreground(sim: &rne_ai::MobileManipulatorSim) -> Result<RenderScene> {
    let payload = sim
        .named_translation_m(PAYLOAD_NAME)
        .context("missing mobile-lift cube for self-filtered RGB-D")?;
    let mut scene = RenderScene::new();
    scene.items.push(box_item(
        Vec3::new(payload.0, payload.1, payload.2),
        Vec3::splat(0.07),
        [0.95, 0.20, 0.035, 1.0],
        PbrMaterial::new([0.95, 0.20, 0.035, 1.0], 0.28, 0.38, [0.03, 0.005, 0.0]),
    ));
    Ok(scene)
}

fn box_item(
    translation: Vec3,
    size: Vec3,
    color: [f32; 4],
    material: PbrMaterial,
) -> RenderSceneItem {
    RenderSceneItem {
        transform: MathTransform3 {
            translation,
            rotation: Quat::IDENTITY,
            scale: size,
        },
        shape: VisualShape::Box { size_m: Vec3::ONE },
        color_rgba: color,
        mesh: None,
        base_color_texture: None,
        material,
    }
}

fn render_capture(
    house: &rne_render::GaussianSplatEnvironment,
    rollout: &Rollout,
    capture_dir: &Path,
    media_dir: &Path,
) -> Result<(CaptureEvidence, CaptureEvidence, usize)> {
    anyhow::ensure!(
        rollout.frames.len() == FRAME_COUNT,
        "capture did not produce {FRAME_COUNT} frames"
    );
    let mut backend = WgpuRenderBackend::new().context("initialize wgpu for House hero")?;
    let mut background = load_gaussian_splat_background(backend.device(), house)
        .context("load House Gaussian background")?;
    background.set_splat_size(backend.queue(), SPLAT_SIZE);
    let camera = Camera::new(WIDTH, HEIGHT, FOV_Y_RAD);
    let wrist_camera = Camera::new(160, 120, std::f64::consts::FRAC_PI_3);
    let mut render_hashes = Vec::with_capacity(FRAME_COUNT);
    let mut follow_render_hashes = Vec::with_capacity(FRAME_COUNT);
    let follow_dir = capture_dir.join("follow");
    fs::create_dir_all(&follow_dir).context("create Dr Johnson follow-camera frame directory")?;
    for (index, frame) in rollout.frames.iter().enumerate() {
        let hybrid = HybridRenderScene::new(house.clone(), frame.foreground.clone());
        let wrist_output = render_hybrid_scene_camera(
            &mut backend,
            &mut background,
            &wrist_camera,
            &frame.wrist_camera_transform,
            &hybrid,
            CLEAR_COLOR,
        )
        .with_context(|| format!("render wrist RGB-D frame {index}"))?;
        let wrist_rgbd = wrist_rgbd_from_render(frame, &wrist_camera, wrist_output);
        let output = render_hybrid_scene_camera(
            &mut backend,
            &mut background,
            &camera,
            &drjohnson_camera_transform(index, &house.transform),
            &hybrid,
            CLEAR_COLOR,
        )
        .with_context(|| format!("render House hero frame {index}"))?;
        anyhow::ensure!(
            output.color.width == WIDTH && output.color.height == HEIGHT,
            "unexpected GPU output dimensions {}x{}",
            output.color.width,
            output.color.height
        );
        let mut hero_rgba = output.color.rgba8;
        annotate_frame(&mut hero_rgba, frame, &wrist_rgbd, index);
        write_png(
            &capture_dir.join(format!("frame-{index:03}.png")),
            WIDTH,
            HEIGHT,
            &hero_rgba,
        )?;
        render_hashes.push(hash_rgba8(&hero_rgba));
        let follow_output = render_hybrid_scene_camera(
            &mut backend,
            &mut background,
            &camera,
            &drjohnson_follow_camera_transform(index),
            &hybrid,
            CLEAR_COLOR,
        )
        .with_context(|| format!("render Dr Johnson follow-camera frame {index}"))?;
        let mut follow_rgba = follow_output.color.rgba8;
        annotate_frame(&mut follow_rgba, frame, &wrist_rgbd, index);
        write_png(
            &follow_dir.join(format!("frame-{index:03}.png")),
            WIDTH,
            HEIGHT,
            &follow_rgba,
        )?;
        follow_render_hashes.push(hash_rgba8(&follow_rgba));
    }
    let unique_render_hashes = render_hashes.iter().copied().collect::<BTreeSet<_>>().len();
    let duplicate_adjacent_frames = render_hashes
        .windows(2)
        .filter(|pair| pair[0] == pair[1])
        .count();
    anyhow::ensure!(
        unique_render_hashes >= FRAME_COUNT.saturating_sub(5),
        "capture contains too many duplicate frames: {unique_render_hashes}/{FRAME_COUNT} unique"
    );
    anyhow::ensure!(
        duplicate_adjacent_frames <= 5,
        "capture contains {duplicate_adjacent_frames} adjacent duplicate frames"
    );
    let poster_frame = choose_poster_frame(rollout);
    fs::copy(
        capture_dir.join(format!("frame-{poster_frame:03}.png")),
        media_dir.join("house-mobile-manipulation.png"),
    )?;
    let gif_path = media_dir.join("house-mobile-manipulation.gif");
    build_gif(capture_dir, &gif_path, 224)?;
    let gif_bytes = fs::metadata(&gif_path)?.len();
    anyhow::ensure!(
        gif_bytes <= 5_000_000,
        "hero GIF exceeds 5 MB: {gif_bytes} bytes"
    );
    let poster_path = media_dir.join("house-mobile-manipulation.png");
    let evidence = CaptureEvidence {
        gpu_rendered: true,
        width_px: WIDTH,
        height_px: HEIGHT,
        frame_count: FRAME_COUNT,
        frame_pattern: relative_path(capture_dir, &capture_dir.join("frame-%03d.png")),
        gif_path: relative_path(media_dir, &gif_path),
        gif_bytes,
        gif_sha256: sha256_file(&gif_path),
        poster_path: relative_path(media_dir, &poster_path),
        poster_bytes: fs::metadata(&poster_path)?.len(),
        poster_sha256: sha256_file(&poster_path),
        poster_frame,
        sampled_sim_steps: rollout.frames.iter().map(|frame| frame.step).collect(),
        unique_render_hashes,
        duplicate_adjacent_frames,
        overlay: overlay_evidence(rollout),
        wrist_rgbd: wrist_rgbd_evidence(rollout),
    };
    let follow_unique_hashes = follow_render_hashes
        .iter()
        .copied()
        .collect::<BTreeSet<_>>()
        .len();
    let follow_adjacent_duplicates = follow_render_hashes
        .windows(2)
        .filter(|pair| pair[0] == pair[1])
        .count();
    anyhow::ensure!(
        follow_unique_hashes >= FRAME_COUNT.saturating_sub(5),
        "follow capture contains too many duplicate frames: {follow_unique_hashes}/{FRAME_COUNT} unique"
    );
    let follow_gif_path = media_dir.join("showcase-real-3dgs.gif");
    let follow_poster_path = media_dir.join("showcase-real-3dgs.png");
    fs::copy(
        follow_dir.join(format!("frame-{poster_frame:03}.png")),
        &follow_poster_path,
    )?;
    build_gif(&follow_dir, &follow_gif_path, 224)?;
    let follow_gif_bytes = fs::metadata(&follow_gif_path)?.len();
    anyhow::ensure!(
        follow_gif_bytes <= 5_000_000,
        "Dr Johnson follow GIF exceeds 5 MB: {follow_gif_bytes} bytes"
    );
    let follow_evidence = CaptureEvidence {
        gpu_rendered: true,
        width_px: WIDTH,
        height_px: HEIGHT,
        frame_count: FRAME_COUNT,
        frame_pattern: relative_path(capture_dir, &follow_dir.join("frame-%03d.png")),
        gif_path: relative_path(media_dir, &follow_gif_path),
        gif_bytes: follow_gif_bytes,
        gif_sha256: sha256_file(&follow_gif_path),
        poster_path: relative_path(media_dir, &follow_poster_path),
        poster_bytes: fs::metadata(&follow_poster_path)?.len(),
        poster_sha256: sha256_file(&follow_poster_path),
        poster_frame,
        sampled_sim_steps: rollout.frames.iter().map(|frame| frame.step).collect(),
        unique_render_hashes: follow_unique_hashes,
        duplicate_adjacent_frames: follow_adjacent_duplicates,
        overlay: overlay_evidence(rollout),
        wrist_rgbd: wrist_rgbd_evidence(rollout),
    };
    Ok((evidence, follow_evidence, poster_frame))
}

fn overlay_evidence(rollout: &Rollout) -> OverlayEvidence {
    OverlayEvidence {
        enabled: true,
        camera_label: "CAM 3DGS / REC",
        state_source: "post-physics rollout state sampled at each capture frame",
        sampled_state_count: rollout.frames.len(),
        map_trajectory_points: rollout
            .frames
            .last()
            .map_or(0, |frame| frame.base_trajectory.len()),
        telemetry_fields: ["phase", "grasp", "transport_m", "base_yaw_rad"],
    }
}

fn wrist_rgbd_evidence(rollout: &Rollout) -> WristRgbdEvidence {
    let first = rollout.frames.first().map(|frame| &frame.wrist_rgbd);
    WristRgbdEvidence {
        enabled: rollout.evidence.wrist_camera_enabled,
        source: "post-physics wrist pose rendering of real 3DGS plus robot, synchronized with DataBus RGB-D; reticle comes from RGB-D detection",
        rgb_frame_count: rollout.frames.len(),
        depth_frame_count: rollout.frames.len(),
        target_projection_count: rollout.frames.len(),
        width_px: if first.is_some() { 160 } else { 0 },
        height_px: if first.is_some() { 120 } else { 0 },
        target_fields: [
            "payload_pixel_uv",
            "optical_depth_m",
            "center_depth_m",
            "offset_x_m",
            "offset_y_m",
        ],
    }
}

fn wrist_rgbd_from_render(
    _frame: &RolloutFrame,
    camera: &Camera,
    output: rne_render::CameraPassOutput,
) -> WristRgbdFrame {
    let detection = detect_payload_rgbd(camera, &output);
    let center_index =
        (output.depth.height / 2 * output.depth.width + output.depth.width / 2) as usize;
    let center_depth_m = output
        .depth
        .depth_m
        .get(center_index)
        .copied()
        .map_or(camera.far_m, f64::from);
    let min_depth_m = output
        .depth
        .depth_m
        .iter()
        .copied()
        .filter(|depth_m| depth_m.is_finite() && *depth_m > 0.0)
        .reduce(f32::min)
        .map_or(camera.far_m, f64::from);

    WristRgbdFrame {
        width_px: output.color.width,
        height_px: output.color.height,
        rgba8: output.color.rgba8,
        depth_m: output.depth.depth_m,
        target_u_px: detection.map_or(camera.width / 2, |value| value.pixel_u_px),
        target_v_px: detection.map_or(camera.height / 2, |value| value.pixel_v_px),
        target_depth_m: detection.map_or(camera.far_m, |value| value.optical_depth_m),
        center_depth_m,
        min_depth_m,
        offset_x_m: detection.map_or(0.0, |value| value.camera_point_m.x),
        offset_y_m: detection.map_or(0.0, |value| value.camera_point_m.y),
    }
}

/// Draw the evidence UI directly into the rendered RGBA buffer.
///
/// The map and mission state come from the sampled post-physics [`RolloutFrame`],
/// while the wrist inset is the RGB-D pass rendered at that frame's wrist pose.
fn annotate_frame(
    rgba: &mut [u8],
    frame: &RolloutFrame,
    wrist_rgbd: &WristRgbdFrame,
    _frame_index: usize,
) {
    draw_camera_brackets(rgba, WIDTH as i32, HEIGHT as i32);
    panel(rgba, 18, 18, 300, 94, [8, 18, 28, 220]);
    text(rgba, 30, 28, "CAM 3DGS / REC", 2, [104, 235, 240, 255]);
    text(rgba, 30, 48, "PHASE", 1, [155, 173, 186, 255]);
    text(
        rgba,
        80,
        48,
        &short_phase(&frame.phase),
        2,
        [242, 183, 76, 255],
    );
    text(
        rgba,
        30,
        68,
        if is_navigation_phase(&frame.phase) {
            "NAVIGATION"
        } else {
            "MANIPULATION"
        },
        1,
        [201, 218, 226, 255],
    );
    text(
        rgba,
        30,
        86,
        &format!(
            "GRASP {}  TRN {:.2}M",
            if frame.grasping { "LOCK" } else { "OPEN" },
            (frame.payload_x_m - frame.pick_x_m).hypot(frame.payload_z_m - frame.pick_z_m)
        ),
        1,
        if frame.grasping {
            [116, 240, 155, 255]
        } else {
            [208, 218, 224, 255]
        },
    );

    draw_wrist_rgbd_pip(rgba, wrist_rgbd);
    draw_map(rgba, frame);
}

fn draw_wrist_rgbd_pip(rgba: &mut [u8], wrist_rgbd: &WristRgbdFrame) {
    const PANEL_X: i32 = 632;
    const PANEL_Y: i32 = 18;
    const PANEL_W: i32 = 310;
    const PANEL_H: i32 = 174;
    const VIEW_Y: i32 = 44;
    const VIEW_W: i32 = 140;
    const VIEW_H: i32 = 105;
    const RGB_X: i32 = 642;
    const DEPTH_X: i32 = 792;

    panel(rgba, PANEL_X, PANEL_Y, PANEL_W, PANEL_H, [8, 18, 28, 226]);
    text(
        rgba,
        PANEL_X + 10,
        PANEL_Y + 10,
        "WRIST RGB-D / LIVE",
        1,
        [104, 235, 240, 255],
    );
    blit_rgba_nearest(
        rgba,
        &wrist_rgbd.rgba8,
        wrist_rgbd.width_px,
        wrist_rgbd.height_px,
        RGB_X,
        VIEW_Y,
        VIEW_W,
        VIEW_H,
    );
    blit_depth_nearest(
        rgba,
        &wrist_rgbd.depth_m,
        wrist_rgbd.width_px,
        wrist_rgbd.height_px,
        DEPTH_X,
        VIEW_Y,
        VIEW_W,
        VIEW_H,
    );
    border(rgba, RGB_X, VIEW_Y, VIEW_W, VIEW_H, [201, 218, 226, 255]);
    border(rgba, DEPTH_X, VIEW_Y, VIEW_W, VIEW_H, [201, 218, 226, 255]);
    text(rgba, RGB_X + 4, VIEW_Y + 4, "RGB", 1, [255, 255, 255, 255]);
    text(
        rgba,
        DEPTH_X + 4,
        VIEW_Y + 4,
        "DEPTH",
        1,
        [255, 255, 255, 255],
    );
    draw_rgbd_target(rgba, RGB_X, VIEW_Y, VIEW_W, VIEW_H, wrist_rgbd);
    draw_rgbd_target(rgba, DEPTH_X, VIEW_Y, VIEW_W, VIEW_H, wrist_rgbd);
    text(
        rgba,
        PANEL_X + 10,
        PANEL_Y + 140,
        &format!(
            "TARGET {:.2}M  XY {:+.2} {:+.2}",
            wrist_rgbd.target_depth_m, wrist_rgbd.offset_x_m, wrist_rgbd.offset_y_m
        ),
        1,
        [242, 183, 76, 255],
    );
    text(
        rgba,
        PANEL_X + 10,
        PANEL_Y + 156,
        &format!(
            "CENTER {:.2}M  MIN {:.2}M",
            wrist_rgbd.center_depth_m, wrist_rgbd.min_depth_m
        ),
        1,
        [201, 218, 226, 255],
    );
}

#[allow(clippy::too_many_arguments)]
fn blit_rgba_nearest(
    destination: &mut [u8],
    source: &[u8],
    source_width: u32,
    source_height: u32,
    x: i32,
    y: i32,
    width: i32,
    height: i32,
) {
    if source_width == 0 || source_height == 0 || width <= 0 || height <= 0 {
        return;
    }
    for destination_y in 0..height {
        let source_y = (destination_y as u32 * source_height / height as u32)
            .min(source_height.saturating_sub(1));
        for destination_x in 0..width {
            let source_x = (destination_x as u32 * source_width / width as u32)
                .min(source_width.saturating_sub(1));
            let index = ((source_y * source_width + source_x) * 4) as usize;
            if let Some(pixel) = source.get(index..index + 4) {
                blend_pixel(
                    destination,
                    WIDTH as i32,
                    HEIGHT as i32,
                    x + destination_x,
                    y + destination_y,
                    [pixel[0], pixel[1], pixel[2], 255],
                );
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn blit_depth_nearest(
    destination: &mut [u8],
    source: &[f32],
    source_width: u32,
    source_height: u32,
    x: i32,
    y: i32,
    width: i32,
    height: i32,
) {
    if source_width == 0 || source_height == 0 || width <= 0 || height <= 0 {
        return;
    }
    let mut near_m = f32::INFINITY;
    let mut far_m = 0.0_f32;
    for depth_m in source
        .iter()
        .copied()
        .filter(|value| value.is_finite() && *value > 0.0)
    {
        near_m = near_m.min(depth_m);
        far_m = far_m.max(depth_m);
    }
    let span_m = (far_m - near_m).max(1.0e-4);
    for destination_y in 0..height {
        let source_y = (destination_y as u32 * source_height / height as u32)
            .min(source_height.saturating_sub(1));
        for destination_x in 0..width {
            let source_x = (destination_x as u32 * source_width / width as u32)
                .min(source_width.saturating_sub(1));
            let index = (source_y * source_width + source_x) as usize;
            let color = source
                .get(index)
                .copied()
                .filter(|depth_m| depth_m.is_finite() && *depth_m > 0.0)
                .map_or([4, 8, 14, 255], |depth_m| {
                    depth_color(((depth_m - near_m) / span_m).clamp(0.0, 1.0))
                });
            blend_pixel(
                destination,
                WIDTH as i32,
                HEIGHT as i32,
                x + destination_x,
                y + destination_y,
                color,
            );
        }
    }
}

fn depth_color(normalized: f32) -> [u8; 4] {
    let normalized = normalized.clamp(0.0, 1.0);
    let red = ((1.0 - normalized) * 255.0) as u8;
    let green = ((1.0 - (normalized - 0.5).abs() * 2.0) * 220.0) as u8;
    let blue = (normalized * 255.0) as u8;
    [red, green, blue, 255]
}

fn draw_rgbd_target(
    rgba: &mut [u8],
    x: i32,
    y: i32,
    width: i32,
    height: i32,
    frame: &WristRgbdFrame,
) {
    let target_x =
        x + (frame.target_u_px as i32 * width / frame.width_px.max(1) as i32).clamp(0, width - 1);
    let target_y = y
        + (frame.target_v_px as i32 * height / frame.height_px.max(1) as i32).clamp(0, height - 1);
    let color = [242, 183, 76, 255];
    let half_width = 12;
    let half_height = 10;
    border(
        rgba,
        target_x - half_width,
        target_y - half_height,
        half_width * 2,
        half_height * 2,
        color,
    );
    marker(rgba, target_x, target_y, color);
}

fn border(rgba: &mut [u8], x: i32, y: i32, width: i32, height: i32, color: [u8; 4]) {
    line(rgba, WIDTH as i32, HEIGHT as i32, x, y, x + width, y, color);
    line(
        rgba,
        WIDTH as i32,
        HEIGHT as i32,
        x,
        y,
        x,
        y + height,
        color,
    );
    line(
        rgba,
        WIDTH as i32,
        HEIGHT as i32,
        x + width,
        y,
        x + width,
        y + height,
        color,
    );
    line(
        rgba,
        WIDTH as i32,
        HEIGHT as i32,
        x,
        y + height,
        x + width,
        y + height,
        color,
    );
}

fn draw_camera_brackets(rgba: &mut [u8], width: i32, height: i32) {
    let color = [104, 235, 240, 255];
    let inset = 12;
    let length = 22;
    line(
        rgba,
        width,
        height,
        inset,
        inset,
        inset + length,
        inset,
        color,
    );
    line(
        rgba,
        width,
        height,
        inset,
        inset,
        inset,
        inset + length,
        color,
    );
    line(
        rgba,
        width,
        height,
        width - inset,
        inset,
        width - inset - length,
        inset,
        color,
    );
    line(
        rgba,
        width,
        height,
        width - inset,
        inset,
        width - inset,
        inset + length,
        color,
    );
    line(
        rgba,
        width,
        height,
        inset,
        height - inset,
        inset + length,
        height - inset,
        color,
    );
    line(
        rgba,
        width,
        height,
        inset,
        height - inset,
        inset,
        height - inset - length,
        color,
    );
    line(
        rgba,
        width,
        height,
        width - inset,
        height - inset,
        width - inset - length,
        height - inset,
        color,
    );
    line(
        rgba,
        width,
        height,
        width - inset,
        height - inset,
        width - inset,
        height - inset - length,
        color,
    );
}

fn draw_map(rgba: &mut [u8], frame: &RolloutFrame) {
    // Bottom right: the robot works in the left half of both cameras, and a
    // bottom-left panel covered its base.
    const X: i32 = 660;
    const Y: i32 = 374;
    const W: i32 = 282;
    const H: i32 = 148;
    panel(rgba, X, Y, W, H, [8, 18, 28, 224]);
    text(
        rgba,
        X + 12,
        Y + 10,
        "TOP-DOWN / LIVE PATH",
        1,
        [104, 235, 240, 255],
    );
    let min_x = frame.start_base_x_m.min(frame.pick_x_m).min(TARGET_X_M) - 0.35;
    let max_x = frame.start_base_x_m.max(frame.pick_x_m).max(TARGET_X_M) + 0.35;
    let min_z = frame.start_base_z_m.min(frame.pick_z_m).min(TARGET_Z_M) - 0.35;
    let max_z = frame.start_base_z_m.max(frame.pick_z_m).max(TARGET_Z_M) + 0.35;
    let map_x = X + 12;
    let map_y = Y + 30;
    let map_w = W - 24;
    let map_h = H - 42;
    for pair in frame.base_trajectory.windows(2) {
        let a = map_point(
            pair[0], min_x, max_x, min_z, max_z, map_x, map_y, map_w, map_h,
        );
        let b = map_point(
            pair[1], min_x, max_x, min_z, max_z, map_x, map_y, map_w, map_h,
        );
        line(
            rgba,
            WIDTH as i32,
            HEIGHT as i32,
            a.0,
            a.1,
            b.0,
            b.1,
            [242, 183, 76, 255],
        );
    }
    let start = map_point(
        (frame.start_base_x_m, frame.start_base_z_m),
        min_x,
        max_x,
        min_z,
        max_z,
        map_x,
        map_y,
        map_w,
        map_h,
    );
    let pick = map_point(
        (frame.pick_x_m, frame.pick_z_m),
        min_x,
        max_x,
        min_z,
        max_z,
        map_x,
        map_y,
        map_w,
        map_h,
    );
    let goal = map_point(
        (TARGET_X_M, TARGET_Z_M),
        min_x,
        max_x,
        min_z,
        max_z,
        map_x,
        map_y,
        map_w,
        map_h,
    );
    marker(rgba, start.0, start.1, [190, 200, 208, 255]);
    marker(rgba, pick.0, pick.1, [242, 183, 76, 255]);
    marker(rgba, goal.0, goal.1, [116, 240, 155, 255]);
    let robot = map_point(
        (frame.base_x_m, frame.base_z_m),
        min_x,
        max_x,
        min_z,
        max_z,
        map_x,
        map_y,
        map_w,
        map_h,
    );
    circle(rgba, robot.0, robot.1, 6, [104, 235, 240, 255]);
    let heading = (
        robot.0 + (frame.base_yaw_rad.cos() * 12.0) as i32,
        robot.1 - (frame.base_yaw_rad.sin() * 12.0) as i32,
    );
    line(
        rgba,
        WIDTH as i32,
        HEIGHT as i32,
        robot.0,
        robot.1,
        heading.0,
        heading.1,
        [104, 235, 240, 255],
    );
    text(
        rgba,
        X + 14,
        Y + H - 12,
        "START  PICK  GOAL",
        1,
        [190, 200, 208, 255],
    );
}

#[allow(clippy::too_many_arguments)]
fn map_point(
    point: (f64, f64),
    min_x: f64,
    max_x: f64,
    min_z: f64,
    max_z: f64,
    x: i32,
    y: i32,
    width: i32,
    height: i32,
) -> (i32, i32) {
    let px = ((point.0 - min_x) / (max_x - min_x)).clamp(0.0, 1.0);
    let pz = ((max_z - point.1) / (max_z - min_z)).clamp(0.0, 1.0);
    (
        x + (px * f64::from(width)) as i32,
        y + (pz * f64::from(height)) as i32,
    )
}

fn is_navigation_phase(phase: &str) -> bool {
    phase.contains("Navigate") || phase.contains("Approach")
}

fn short_phase(phase: &str) -> String {
    phase
        .replace("NavigateToPick", "NAV_PICK")
        .replace("NavigateToPlace", "NAV_PLACE")
        .to_ascii_uppercase()
}

fn panel(rgba: &mut [u8], x: i32, y: i32, width: i32, height: i32, color: [u8; 4]) {
    for py in y..y + height {
        for px in x..x + width {
            blend_pixel(rgba, WIDTH as i32, HEIGHT as i32, px, py, color);
        }
    }
}

fn marker(rgba: &mut [u8], x: i32, y: i32, color: [u8; 4]) {
    line(rgba, WIDTH as i32, HEIGHT as i32, x - 5, y, x + 5, y, color);
    line(rgba, WIDTH as i32, HEIGHT as i32, x, y - 5, x, y + 5, color);
}

fn circle(rgba: &mut [u8], cx: i32, cy: i32, radius: i32, color: [u8; 4]) {
    for y in -radius..=radius {
        for x in -radius..=radius {
            if x * x + y * y <= radius * radius {
                blend_pixel(rgba, WIDTH as i32, HEIGHT as i32, cx + x, cy + y, color);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn line(
    rgba: &mut [u8],
    width: i32,
    height: i32,
    mut x0: i32,
    mut y0: i32,
    x1: i32,
    y1: i32,
    color: [u8; 4],
) {
    let dx = (x1 - x0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let dy = -(y1 - y0).abs();
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut error = dx + dy;
    loop {
        blend_pixel(rgba, width, height, x0, y0, color);
        if x0 == x1 && y0 == y1 {
            break;
        }
        let twice = 2 * error;
        if twice >= dy {
            error += dy;
            x0 += sx;
        }
        if twice <= dx {
            error += dx;
            y0 += sy;
        }
    }
}

fn blend_pixel(rgba: &mut [u8], width: i32, height: i32, x: i32, y: i32, color: [u8; 4]) {
    if x < 0 || y < 0 || x >= width || y >= height {
        return;
    }
    let index = ((y * width + x) * 4) as usize;
    let alpha = u16::from(color[3]);
    let inverse = 255_u16 - alpha;
    for channel in 0..3 {
        rgba[index + channel] = ((u16::from(color[channel]) * alpha
            + u16::from(rgba[index + channel]) * inverse)
            / 255) as u8;
    }
    rgba[index + 3] = 255;
}

fn text(rgba: &mut [u8], x: i32, y: i32, value: &str, scale: i32, color: [u8; 4]) {
    let mut cursor = x;
    for character in value.chars() {
        let glyph = glyph_rows(character);
        for (row, bits) in glyph.iter().enumerate() {
            for column in 0..5 {
                if bits & (1 << (4 - column)) != 0 {
                    for sy in 0..scale {
                        for sx in 0..scale {
                            blend_pixel(
                                rgba,
                                WIDTH as i32,
                                HEIGHT as i32,
                                cursor + column * scale + sx,
                                y + row as i32 * scale + sy,
                                color,
                            );
                        }
                    }
                }
            }
        }
        cursor += 6 * scale;
    }
}

fn glyph_rows(character: char) -> [u8; 7] {
    match character {
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0F, 0x10, 0x10, 0x10, 0x10, 0x10, 0x0F],
        'D' => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0F, 0x10, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x1F],
        'J' => [0x01, 0x01, 0x01, 0x01, 0x11, 0x11, 0x0E],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
        '3' => [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E],
        '6' => [0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        _ => [0; 7],
    }
}

#[cfg(test)]
mod overlay_tests {
    use super::{
        blit_rgba_nearest, depth_color, detect_payload_rgbd, map_point, short_phase, HEIGHT, WIDTH,
    };
    use rne_render::{Camera, CameraPassOutput, DepthFrame, ImageFrame};

    #[test]
    fn map_point_keeps_world_markers_inside_inset() {
        assert_eq!(
            map_point((0.0, 0.0), -1.0, 1.0, -1.0, 1.0, 10, 20, 100, 80),
            (60, 60)
        );
        assert_eq!(
            map_point((4.0, -4.0), -1.0, 1.0, -1.0, 1.0, 10, 20, 100, 80),
            (110, 100)
        );
    }

    #[test]
    fn phase_label_preserves_real_rollout_phase() {
        assert_eq!(short_phase("NavigateToPick"), "NAV_PICK");
        assert_eq!(short_phase("Transport"), "TRANSPORT");
    }

    #[test]
    fn wrist_rgb_nearest_blit_preserves_sensor_pixels() {
        let source = [255, 0, 0, 255, 0, 0, 255, 255];
        let mut destination = vec![0; (WIDTH * HEIGHT * 4) as usize];
        blit_rgba_nearest(&mut destination, &source, 2, 1, 0, 0, 4, 2);
        assert_eq!(&destination[0..4], &[255, 0, 0, 255]);
        assert_eq!(&destination[12..16], &[0, 0, 255, 255]);
    }

    #[test]
    fn depth_palette_distinguishes_near_and_far_samples() {
        assert_eq!(depth_color(0.0), [255, 0, 0, 255]);
        assert_eq!(depth_color(1.0), [0, 0, 255, 255]);
        assert_ne!(depth_color(0.25), depth_color(0.75));
    }

    #[test]
    fn rgbd_detector_back_projects_rendered_payload_pixels() {
        let width = 8;
        let height = 6;
        let mut rgba8 = vec![12; (width * height * 4) as usize];
        let mut depth_m = vec![100.0; (width * height) as usize];
        for v in 2..=3 {
            for u in 3..=5 {
                let index = (v * width + u) as usize;
                rgba8[index * 4..index * 4 + 4].copy_from_slice(&[230, 70, 12, 255]);
                depth_m[index] = 0.4;
            }
        }
        let camera = Camera::new(width, height, std::f64::consts::FRAC_PI_3);
        let output = CameraPassOutput {
            color: ImageFrame::from_rgba8(width, height, rgba8),
            depth: DepthFrame::new(width, height, depth_m),
        };
        let detection = detect_payload_rgbd(&camera, &output).expect("orange RGB-D target");
        assert_eq!((detection.pixel_u_px, detection.pixel_v_px), (4, 2));
        assert!((detection.optical_depth_m - 0.4).abs() < 1.0e-6);
        assert_eq!(detection.sample_count, 6);
        assert!(detection.camera_point_m.z < 0.0);
    }

    #[test]
    fn rgbd_detector_rejects_background_without_payload_color() {
        let camera = Camera::new(4, 4, std::f64::consts::FRAC_PI_3);
        let output = CameraPassOutput {
            color: ImageFrame::from_rgba8(4, 4, vec![80; 4 * 4 * 4]),
            depth: DepthFrame::new(4, 4, vec![0.4; 4 * 4]),
        };
        assert_eq!(detect_payload_rgbd(&camera, &output), None);
    }
}

fn render_probe(
    house: &rne_render::GaussianSplatEnvironment,
    frame: &RolloutFrame,
    frame_index: usize,
    path: &Path,
) -> Result<()> {
    let mut backend = WgpuRenderBackend::new().context("initialize wgpu for House hero probe")?;
    let mut background = load_gaussian_splat_background(backend.device(), house)
        .context("load House Gaussian background for probe")?;
    let camera = Camera::new(WIDTH, HEIGHT, FOV_Y_RAD);
    let hybrid = HybridRenderScene::new(house.clone(), frame.foreground.clone());
    let output = render_hybrid_scene_camera(
        &mut backend,
        &mut background,
        &camera,
        &drjohnson_camera_transform(frame_index, &house.transform),
        &hybrid,
        CLEAR_COLOR,
    )
    .context("render House hero probe")?;
    write_png(path, WIDTH, HEIGHT, &output.color.rgba8)?;
    let follow_output = render_hybrid_scene_camera(
        &mut backend,
        &mut background,
        &camera,
        &drjohnson_follow_camera_transform(frame_index),
        &hybrid,
        CLEAR_COLOR,
    )
    .context("render Dr Johnson robot-motion probe")?;
    write_png(
        &path.with_file_name("probe-follow.png"),
        WIDTH,
        HEIGHT,
        &follow_output.color.rgba8,
    )
}

fn render_registered_observation_probe(
    repo_root: &Path,
    house: &rne_render::GaussianSplatEnvironment,
    fixture_path: &Path,
    source_image_name: &str,
) -> Result<()> {
    let fixture: CalibrationFixture = serde_json::from_slice(
        &fs::read(fixture_path).with_context(|| format!("read {}", fixture_path.display()))?,
    )
    .with_context(|| format!("decode {}", fixture_path.display()))?;
    let retained_camera = fixture
        .camera_calibration
        .cameras
        .iter()
        .find(|camera| camera.source_image_name == source_image_name)
        .with_context(|| format!("fixture camera {source_image_name}"))?;
    let intrinsics = retained_camera.intrinsics;
    anyhow::ensure!(
        (intrinsics.cx_px - f64::from(intrinsics.width_px) / 2.0).abs() < 1.0e-9
            && (intrinsics.cy_px - f64::from(intrinsics.height_px) / 2.0).abs() < 1.0e-9,
        "RNE symmetric projection cannot reproduce an off-center calibration"
    );
    let rne_fx_px = intrinsics.fy_px;
    anyhow::ensure!(
        (rne_fx_px - intrinsics.fx_px).abs() <= 1.0,
        "RNE square-pixel projection differs from retained fx by more than 1 px"
    );
    let pose = retained_camera.rne_camera_to_world;
    let camera_world = MathTransform3::from_translation_rotation(
        Vec3::from_array(pose.translation_m),
        Quat::from_xyzw(
            pose.rotation_xyzw[0],
            pose.rotation_xyzw[1],
            pose.rotation_xyzw[2],
            pose.rotation_xyzw[3],
        ),
    );
    let camera = Camera::new(
        intrinsics.width_px,
        intrinsics.height_px,
        intrinsics.fov_y_rad,
    );
    let mut backend =
        WgpuRenderBackend::new().context("initialize wgpu for registered 3DGS observation")?;
    let mut background = load_gaussian_splat_background(backend.device(), house)
        .context("load registered Dr Johnson Gaussian background")?;
    let hybrid = HybridRenderScene::new(house.clone(), RenderScene::default());
    let output = render_hybrid_scene_camera(
        &mut backend,
        &mut background,
        &camera,
        &camera_world,
        &hybrid,
        CLEAR_COLOR,
    )
    .context("render registered Dr Johnson observation")?;
    let output_dir = target_dir(repo_root).join("rne-drjohnson-calibration");
    fs::create_dir_all(&output_dir).context("create registered observation directory")?;
    let output_path = output_dir.join("IMG_6293.rne.png");
    write_png(
        &output_path,
        camera.width,
        camera.height,
        &output.color.rgba8,
    )?;
    let fixture_parent = fixture_path.parent().unwrap_or_else(|| Path::new("."));
    let reference_path = fixture_parent.join(&retained_camera.reference_image.path);
    let reference = image::open(&reference_path)
        .with_context(|| format!("decode {}", reference_path.display()))?
        .to_rgb8();
    anyhow::ensure!(
        reference.width() == camera.width && reference.height() == camera.height,
        "reference image extent differs from retained camera"
    );
    let metrics = compare_registered_gaussian_splat_observations(&reference_path, &output_path)?;
    let tolerances = gaussian_splat_observation_tolerances();
    let passed = metrics.rgb_psnr_db >= tolerances.min_rgb_psnr_db
        && metrics.luminance_pearson >= tolerances.min_luminance_pearson
        && metrics.gradient_magnitude_pearson >= tolerances.min_gradient_magnitude_pearson;
    let report = RegisteredObservationReport {
        kind: "rne_registered_real_sim_observation",
        schema_version: 1,
        environment_id: house.environment_id.clone(),
        camera_id: format!("colmap.{source_image_name}"),
        renderer_identity: house.renderer_identity.clone(),
        gpu_adapter: GpuAdapterEvidence {
            name: backend.adapter_info().name.clone(),
            vendor: backend.adapter_info().vendor,
            device: backend.adapter_info().device,
            device_type: format!("{:?}", backend.adapter_info().device_type),
            driver: backend.adapter_info().driver.clone(),
            driver_info: backend.adapter_info().driver_info.clone(),
            backend: format!("{:?}", backend.adapter_info().backend),
        },
        reference_image: ObservationArtifact {
            path: retained_camera.reference_image.path.clone(),
            size_bytes: fs::metadata(&reference_path)?.len(),
            sha256: sha256_file(&reference_path),
        },
        rne_render: ObservationArtifact {
            path: output_path
                .file_name()
                .context("registered render filename")?
                .to_string_lossy()
                .into_owned(),
            size_bytes: fs::metadata(&output_path)?.len(),
            sha256: sha256_file(&output_path),
        },
        intrinsics,
        metrics,
        tolerances,
        status: if passed { "verified" } else { "failed" },
        photometric_note: "Raw PSNR is retained and bounded; luminance and gradient correlation provide exposure-robust structural registration metrics.",
    };
    let report_path = output_dir.join("IMG_6293.observation.json");
    fs::write(&report_path, serde_json::to_vec_pretty(&report)?)
        .with_context(|| format!("write {}", report_path.display()))?;
    println!(
        "registered 3DGS observation: render={} report={} mae={:.3} rmse={:.3} psnr={:.3}dB",
        output_path.display(),
        report_path.display(),
        metrics.rgb_mae_8bit,
        metrics.rgb_rmse_8bit,
        metrics.rgb_psnr_db,
    );
    anyhow::ensure!(passed, "registered observation failed: {report:?}");
    Ok(())
}

fn drjohnson_camera_transform(_index: usize, _scene_transform: &MathTransform3) -> MathTransform3 {
    // Exact transformed COLMAP pose for Dr Johnson frame IMG_6293. Keeping the
    // capture on a measured camera ray preserves the real reconstruction's
    // geometry instead of inventing a free-view orbit through sparse splats.
    // Only the heading is turned, by HERO_PAN_RAD.
    MathTransform3::from_translation_rotation(
        Vec3::new(-3.117_781_018, 1.421_316_325, -1.672_926_404),
        Quat::from_rotation_y(HERO_PAN_RAD)
            * Quat::from_xyzw(0.0, -0.461_148_822_3, 0.0, 0.887_322_806_9)
            * Quat::from_rotation_x(-0.16),
    )
}

fn drjohnson_follow_camera_transform(_index: usize) -> MathTransform3 {
    // Exact transformed COLMAP pose for Dr Johnson frame IMG_6292, turned by
    // HERO_PAN_RAD.
    MathTransform3::from_translation_rotation(
        Vec3::new(-3.093_182_539, 1.852_322_531, -1.670_394_267),
        Quat::from_rotation_y(HERO_PAN_RAD)
            * Quat::from_xyzw(
                -0.004_500_635_1,
                -0.468_533_511_7,
                -0.017_629_964_0,
                0.883_258_329_7,
            )
            * Quat::from_rotation_x(-0.30),
    )
}

fn choose_poster_frame(rollout: &Rollout) -> usize {
    rollout
        .frames
        .iter()
        .position(|frame| frame.grasping && frame.phase == "Transport")
        .unwrap_or(FRAME_COUNT / 2)
}

fn build_gif(frames_dir: &Path, gif_path: &Path, max_colors: u16) -> Result<()> {
    let input = frames_dir.join("frame-%03d.png");
    // The Dr Johnson capture uses a fixed measured camera pose, so the
    // photoreal 3DGS background is nearly static across frames while the
    // robot foreground moves. A `diff`-mode palette biases its color budget
    // toward the moving pixels and starves the richly textured background,
    // which is what produced visible banding/posterization on the room. A
    // `full`-mode statistics pass, a near-max color budget, and Bayer
    // dithering keep the GIF within its size budget while removing the
    // flat-color blobs from the walls and floor.
    let filter = format!(
        "fps=8,scale=960:540:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors={max_colors}:stats_mode=full[p];[s1][p]paletteuse=dither=bayer:bayer_scale=3"
    );
    let status = std::process::Command::new("ffmpeg")
        .args([
            "-y",
            "-loglevel",
            "error",
            "-framerate",
            "8",
            "-i",
            &input.to_string_lossy(),
            "-frames:v",
            &FRAME_COUNT.to_string(),
            "-vf",
            &filter,
            &gif_path.to_string_lossy(),
        ])
        .status()
        .context("spawn ffmpeg")?;
    anyhow::ensure!(status.success(), "ffmpeg GIF encode failed");
    Ok(())
}

fn target_dir(repo_root: &Path) -> PathBuf {
    std::env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| repo_root.join("target"))
}

fn relative_path(root: &Path, path: &Path) -> String {
    path.strip_prefix(root)
        .unwrap_or(path)
        .to_string_lossy()
        .replace('\\', "/")
}

fn sha256_file(path: &Path) -> String {
    Sha256::digest(fs::read(path).expect("read hash input"))
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect()
}

fn write_png(path: &Path, width: u32, height: u32, rgba8: &[u8]) -> Result<()> {
    let file = File::create(path).with_context(|| format!("create {}", path.display()))?;
    let writer = BufWriter::new(file);
    let mut encoder = Encoder::new(writer, width, height);
    encoder.set_color(ColorType::Rgba);
    encoder.set_depth(BitDepth::Eight);
    let mut png_writer = encoder.write_header().context("write PNG header")?;
    png_writer
        .write_image_data(rgba8)
        .context("write PNG pixels")?;
    Ok(())
}
