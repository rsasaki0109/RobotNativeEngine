# README showcase acceptance contract

The front-page animations are executable product evidence, not render-only
mockups. Each capture replays the same deterministic scenario used by its
GPU-free smoke command, then builds the visible actors from post-step world or
observation state.

## Common media contract

- Simulation entries use fixed steps and an explicit seed. Dataset-viewer
  entries use fixed indexed camera states. Capture code does not use wall-clock
  time to advance either path.
- Every entry has a headless smoke path, a GPU capture path, a 960 x 540 poster,
  machine-readable metadata, source provenance, and license files.
- GIF and poster bytes, SHA-256 digests, dimensions, README references, metadata
  evidence, provenance paths, and license paths are checked by
  `cargo run -p xtask -- showcase-media-check`.
- Visual-only overlays may improve legibility, but their transforms and task
  state must be rebuilt from the simulation and declared in metadata.

## Catalog and tracked bytes

[`docs/media/showcase.toml`](media/showcase.toml) is the schema-v2 source of
  truth for the first five demos of the README's 2 x 3 grid. The sixth, the
  forty-robot fleet, is documented in [DEMOS.md](DEMOS.md#forty-amr-warehouse-fleet)
  and is outside the catalog.

| Showcase | GIF / poster | GIF bytes | poster bytes | poster size |
| --- | --- | ---: | ---: | ---: |
| Real indoor 3DGS mobile manipulation | `house-mobile-manipulation.gif` / `.png` | 1,317,719 | 782,597 | 960 x 540 |
| OpenArm v2 bimanual control | `showcase-openarm.gif` / `.png` | 3,829,241 | 225,905 | 960 x 540 |
| Factory inspection | `showcase-factory.gif` / `.png` | 3,917,130 | 236,361 | 960 x 540 |
| Go2 turns a door knob | `showcase-go2-door.gif` / `.png` | 1,244,504 | 123,865 | 960 x 540 |
| PLATEAU UAV RGB-D flight | `showcase-uav.gif` / `.png` | 4,451,885 | 585,765 | 960 x 540 |

The current GIF total is **14,760,479 bytes**. There is no size budget (GitHub
serves repository files up to 100 MB), but `showcase-media-check` verifies each
GIF's exact size and hash, so regeneration must update the manifest in the same
change.

## Montage (outside the catalog)

The montage at the top of the README, `rne-montage.webp` / `.mp4` / `.png`, is
cut from captures already in `docs/media` (those in `takes/` are stretches of
`--film` runs of examples 129, 166, 167 and 168) by
[`tools/make_readme_montage.py`](../tools/make_readme_montage.py), which lists
every shot, crop and speed-up. It renders nothing itself. Captures made from
non-commercial data (KITTI, OverMaps360) are kept out of it. The apartment shot
uses [ReplicaCAD](https://aihabitat.org/datasets/replica_cad/) (CC BY 4.0).
Rerun the script after regenerating a capture it uses:

```bash
python3 tools/make_readme_montage.py
```

The `web-*.webp` stills are screenshots of the published browser simulators.

## KITTI street hero (outside the catalog)

The banner at the top of the showcase, `kitti-splat-hero.gif` / `.png`, is a 3DGS
reconstruction of KITTI raw drive 0018 driven by examples 161 and 162. Its
inputs (the KITTI recording, the trained splats and the car assets) cannot be
committed: KITTI is CC BY-NC-SA 3.0, non-commercial only. So it has no headless
smoke path in CI and is not in the catalog. How it is made, the measured
closed-loop results and the asset credits (the ego car is the CarConcept glTF
sample, CC BY 4.0) are in [KITTI_SPLAT_DRIVE.md](KITTI_SPLAT_DRIVE.md).

## Task gates

| Showcase | Required simulation evidence |
| --- | --- |
| Real indoor 3DGS mobile manipulation | Both finger pads closed on the block (each face within 5 mm, level with its centre) before it is held, with the friction assist off; while held, the pads stay within 1 cm of its faces and level with its centre, measured every step; terminated without truncation; lift clearance at least 0.20 m; payload transport at least 1.5 m; placement error at most 0.10 m; all ten authored PBR links synchronized with zero recorded transform error; no synthetic room furniture is rendered; rendered wrist RGB-D performs known-robot self masking, payload segmentation, depth back-projection, and analytic-IK correction without payload-truth controller inputs; all 45 post-physics samples show the detected reticle; task telemetry and the 2D trace use the same samples. |
| OpenArm v2 bimanual control | Both official seven-axis arms and two-finger grippers expose 18 force-limited actuators and declared URDF inertias; a typed 18-axis sensor publishes every control step with exactly one-period latency; delayed state feedback drives explicit PD effort targets over 19 physics substeps; every gripper waypoint is a world position between the fingertips, joined by straight lines and solved by IK against the real URDF chain every control step with the arm's weight fed forward; the right gripper takes hold of a real dynamic canister only once two distinct fingertip sensors touch it, holds it out over the bench until the left gripper has closed on it under the same gate, and the left gripper sets it down on a marked pad, releasing it back to ordinary dynamics; each end effector travels at least 0.16 m; each gripper changes aperture by at least 0.015 m; proximal final tracking error is at most 0.13 rad; at least 45 official visual mesh parts resolve; headless and capture replay digests match. |
| Factory inspection | The belt stops each of three dynamic parts within 3 cm of the inspection point; the G1's right fingertips (a contact box over the hand mesh's fingertip vertices, on the forearm) meet each part within 2 cm of its top-face centre and 5 mm of its height, with contact reported for at least 80% of the hold and the part moved under 5 mm; no part leaves the belt; the G1 drifts under 5 cm and tilts under 8°; at least 20 mesh items are rendered; replay digest matches. |
| Go2 door with an arm | Every robot command comes from the robot's own Mid-360 localization (RMS error below 0.15 m), not simulation truth; the door leaf, a separate articulated body on a damped hinge, opens past 1.4 rad and ends below 0.02 rad (against its stop); the arm's pad touches it and no other robot link ever does; clearance to walls above 0.3 m; body above 0.2 m; headless and capture replay digests match. |
| PLATEAU UAV RGB-D flight | Visible `MultirotorFlight` entity travels at least 70% of the showcase road (56.0 m in the pinned capture); RMS position error at most 1.0 m; altitude error at most 0.6 m; building clearance at least 2.0 m; zero collisions; onboard RGB-D and replay hashes are deterministic. |

The indoor hero uses the photo-derived Voxel51/Graphdeco Dr Johnson capture
under Apache-2.0. Its published COLMAP cameras establish the transform into
RNE's Y-up metric simulation frame. The colour renderer applies that same
manifest transform, and the ground plus a 3 cm collision-only pickup support
share the measured rug/floor frame, so the scan is an executable room rather
than a viewer backdrop. The collision support is never rendered: the robot
picks directly at rug level without inventing furniture absent from the capture.
The wrist RGB-D inset is rendered from each sampled camera pose against that
same 3DGS and robot foreground. Its target reticle comes from RGB-D payload
detection rather than truth projection. During final pickup alignment, the
controller removes the known robot foreground, back-projects detected depth,
and feeds the perceived target to analytic IK; truth is retained only for the
recorded perception error. Task phase, grasp/transport telemetry, and top-down
trace all derive from the same 45 post-physics rollout samples.
The committed derivative keeps every tenth upstream position, DC colour,
opacity, scale, and rotation record byte-for-byte. The UAV view uses official
PLATEAU Sanjo City geometry, a controlled visible airframe, and synchronized
onboard RGB-D rather than a free-flying render camera. OpenArm uses the official
v2.0 description and a pinned Apache-2.0 model derivative, split into two
reduced-coordinate articulations and reassembled at the original pedestal mount
transforms. Its visible control panel is synchronized from the same post-step
typed-feedback age, tracking error, effort utilization, and saturation state
used by the controller. Every commanded keypose is solved offline against the
real URDF chain, so the trajectory actually reaches the block and the pad
instead of an arbitrary joint-space sweep. The carried block is a real
dynamic Rapier body: it switches to a kinematic pose-follower only once two
distinct fingertip sensors report contact, rides parented to whichever
gripper is holding it, and is handed back to ordinary dynamics on release so
it drops and settles under gravity. The workbench frame, floor, partitions,
and props are render-only lab dressing rebuilt each frame from fixed world
constants. Factory uses Unitree G1 meshes under its bundled
BSD-3-Clause notice. The Go2 door uses the official Go2 meshes under the same
notice, a repository-authored arm, door, and scene, and the Mid-360 model
fitted to real Go2 recordings ([LIVOX_MID360.md](LIVOX_MID360.md)). Exact source, conversion, hashes, and licenses are recorded in
the manifest and metadata.

Indoor calibration uses the optional `rotation_xyzw = [x, y, z, w]` splat-
manifest field. The loader rejects non-finite or zero quaternions, normalizes a
valid value, and does not allow it together with a non-zero `rotation_y_rad`.

## Indoor hero validation evidence

A fail-closed fixture binds two real frames, COLMAP cameras, six registered
landmarks, the floor plane, the pickup collision proxy, a same-camera
real-versus-RNE RGB observation, and deterministic single-/multi-view depth
evidence; the proxy projects onto the captured rug instead of arbitrary room
space. The fixture passes 7/8 geometric-sensor contracts. Its RGB observation
records 13.05 dB raw PSNR, 0.927 luminance correlation, and 0.688 gradient
correlation; alpha-composited source-unit depth matches 6/6 semantic
landmarks at 0.148 mean absolute error, and 40/42 two-camera tracks at
0.0353 depth-delta MAE with 0/80 false occlusions. It remains explicitly
non-qualifying -- and does not call reconstruction-unit depths metres --
until an independent physical scale anchor is retained.

- [Validation fixture](../assets/environments/voxel51_drjohnson_3dgs/drjohnson.validation.json)
- [Multi-view depth evidence](../assets/environments/voxel51_drjohnson_3dgs/IMG_6292-IMG_6293.multiview-depth.json)

## Regeneration

Run the renderer-independent gates first:

```bash
cargo run --locked -p house_mobile_lift_hero --example 89_house_mobile_lift_hero -- --smoke
cargo run --locked -p showcase_captures --example 90_showcase_captures -- --smoke --environment all
cargo run --locked -p plateau_drone_gif --example 46_plateau_drone_gif -- --smoke
```

Then regenerate on a machine with wgpu and ffmpeg:

```bash
cargo run --release --locked -p house_mobile_lift_hero --example 89_house_mobile_lift_hero -- --capture
cargo run --release --locked -p showcase_captures --example 90_showcase_captures -- --capture --environment all
cargo run --release --locked -p plateau_drone_gif --example 46_plateau_drone_gif
python tools/prepare_showcase_uav.py
cargo run -p xtask -- showcase-media-check
```

GPU capture remains opt-in so simulation CI stays renderer-independent. The
committed metadata records sampled simulation steps, phase labels, replay
digests, camera parameters, render hashes, and encoding settings needed to
audit each artifact.

## Promotional video

`scripts/make_promo_video.py` cuts the showcase GIFs into one captioned
1280x720 MP4. It opens cold, on five quick full-width cuts, each with a big
tag. Then the title fades in over darkened footage. The closing lines with
the repository come over footage too. Long clips are sped up, and each
caption sits in a band below the picture, so it never covers the GIF's own
labels. The video is not committed. It is
about 17 MB, and it rebuilds from the committed GIFs in about a minute with
ffmpeg and Pillow:

```bash
python3 scripts/make_promo_video.py docs/media target/rne-promo.mp4
python3 scripts/make_promo_video.py docs/media target/rne-promo.mp4 --skip kitti-splat-hero
```

The second command leaves out the KITTI banner, whose data is
CC BY-NC-SA 3.0 (non-commercial only). Use that cut wherever the video may
serve a commercial purpose.

`--preset plateau` is example 152's own video: real Tokyo streets from open
data (PLATEAU, OpenStreetMap, Tokyo's 2023 point cloud), the hard places (the
synthetic suburb and tunnel among them), and the check against the UrbanNav
Tokyo drive. It opens on a flight through the coloured laser survey of
Nishi-Shinjuku. That footage and the full-size robot scenes are not
committed. Render them into one directory first, which needs no GPU but takes
a while: `scripts/render_tokyo_pointcloud.py` for the flights, and example
152's README ("Full-size footage") for the robot. Then:

```bash
python3 scripts/make_promo_video.py docs/media target/plateau-promo.mp4 \
    --preset plateau --footage target/promo
```

`--preset plateau-short` cuts it to a minute: the flights, Shibuya,
Nishi-Shinjuku and the check against the drive, without the GIF scenes.
Add `--lang ja` to either for Japanese captions (needs `fonts-noto-cjk`);
the text inside the GIF scenes stays English.
