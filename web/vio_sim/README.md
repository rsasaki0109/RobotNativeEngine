# Visual-inertial SLAM simulator

A browser page, on Pages at
<https://rsasaki0109.github.io/RobotNativeEngine/vio_sim/>, that flies a
virtual phone camera and IMU through a synthetic scene and runs the
[visloc-rs](https://github.com/rsasaki0109/visloc-rs) monocular-inertial
odometry (Basalt's, ported to Rust and compiled to WebAssembly) on what they
record, against exact ground truth. It needs no phone, camera or dataset.

It moved here from visloc-rs (`bindings/wasm/web/sim/`): the scenes, sensors
and their degradations are simulation, which is RNE's side; visloc-rs keeps
the estimator and its live phone demo.

## Files

- `scenes.js`: the environments, built from textured quads and boxes: a
  living room, a 40 m office corridor, a warehouse with racks, and a city
  street outdoors (plus a test room of random shapes). Each has its lights
  (lamps, or the sun and sky), the camera paths that fit it, and routes for
  people walking through.
- `textures.js`: every texture drawn on a canvas from a seeded generator
  (wood floor, paint, brick, concrete, bookshelves, posters, windows, rack
  bays with labelled boxes, facades, cars, trees, sky, ...), so the page
  loads no images.
- `render.js`: a WebGL2 renderer through the pinhole intrinsics: lamps and
  sun with a light falloff, ambient occlusion where surfaces meet, people
  walking, and the image drawn in bands of rows, each at its own time
  (rolling shutter). `Lens` maps the camera's pixels into that render
  through radial-tangential distortion and adds vignetting; the rig the
  VIO gets carries the same coefficients.
- `world.js`: the camera's poses on a 240 Hz IMU clock (a scene path, or
  driven by the keys) and the IMU readings they produce (central
  differences, so they agree with the poses exactly; then EuRoC-like noise,
  bias and bias random walk). Scripted paths start at rest, as Basalt's
  window does.
- `sim.js`: renders each frame (averaged over the exposure for motion
  blur), applies the lens, auto exposure and pixel noise, hands the grey
  image with the IMU samples to `worker.js`, and draws the estimate against
  ground truth: aligned by yaw and translation at the first tracked frame
  (the drift view), and the ATE after the best 4-DoF alignment over the run.
- `splat.js`: the renderer for captured scenes, 3D Gaussian Splatting in
  WebGL2 with the same interface and pixel conventions: each gaussian's
  covariance projected through the pinhole (EWA splatting), drawn as a quad,
  blended back to front after a 16-bit counting sort by depth on the CPU.
  Rolling-shutter bands, the lens, exposure and noise apply as to the built
  scenes; its lighting is baked, so the lamps only dim it.
- `tools/make_splat.mjs`, `tools/make_scenes.sh`: write `scenes/*.splat` (32
  bytes a gaussian, most visible first) from RNE's splat environments, with
  the manifest's transform and a turn that lines the room up with the
  paths. Generated at build time, not committed.
- `worker.js`: owns the visloc-rs `Vio` session in a Web Worker.
- `vendor/three.js`: three.js r186 plus `OrbitControls`, bundled with esbuild
  (only the classes the page uses), for the map view. MIT, see
  `vendor/three.LICENSE`.

The camera pipeline follows the order of `rne_sensor`'s camera model
(rolling-shutter bands, lens distortion, vignetting, exposure, noise), but is
a separate JavaScript implementation: nothing here is compiled from the RNE
crates yet.

## Captured scenes

**Dr Johnson's room** is RNE's `assets/environments/voxel51_drjohnson_3dgs`:
the Deep Blending *Dr Johnson* capture as 3DGS from Voxel51's
gaussian_splatting dataset (Apache-2.0), every fourth gaussian, DC colour
only (see its `PROVENANCE.md`). Its scale is COLMAP's; a 3.2 m ceiling says
it is close to metres, but nothing measured anchors it. The 769 thousand
gaussians are a 25 MB download and want a GPU; `?splats=N` keeps the N most
visible (the benchmark uses 150 000: at 60 000 the walls thin out and the
estimate's scale goes wrong). Its paths look 50 degrees off the way they
move and not square on to a close wall: where the capture's photos did not
look, it is blurred and blank, and looking straight ahead gives a single
camera too little parallax.

## Timing, latency and noise

- Timestamps: one IMU clock at 240 Hz; frames at 15, 20, 30 or 60 Hz on the
  same clock, stamped at the middle of the exposure. A camera-IMU time offset
  can be added on Start.
- Latency: none; each frame is handed over with every IMU sample up to and
  past its time, as `Vio.ready` requires.
- Noise: seeded (the **Random seed** control). IMU white noise and bias
  random walk scale EuRoC's; gyroscope and accelerometer biases are set
  live. Pixel noise is Gaussian on grey levels after auto exposure.

## Controls

The environment, path, lens, image size, frame rate, field of view, IMU
noise and camera-IMU time offset apply on Start. Speed, image noise,
exposure, rolling shutter, vignetting, auto exposure, the lighting (steady,
flickering, lights off for 2 s in every 12, passing clouds), the number of
people walking, the biases and the watchdog change live; **Shake** and
**Cover the lens** perturb the run for a moment.

## Benchmark

`bench/run.mjs` runs the cases in `bench/cases.json` (each scene's paths,
Dr Johnson's with 150 000 gaussians, and
the room and warehouse with a wide lens, a 20 ms rolling shutter, people
walking or the lights going off) in headless Chromium, 25 s of simulated time
each, and reports each run's 4-DoF ATE, resets and scale (estimated over true
path length). Simulated time does not depend on how fast the machine is, so
a run gives the same numbers every time on the same browser.

```bash
web/vio_sim/build.sh
node web/vio_sim/bench/run.mjs --jobs 4 --baseline web/vio_sim/bench/baseline.json
```

The `VIO simulator benchmark` workflow runs it on every pull request that
touches `web/vio_sim/` (a `VISLOC_REV` bump included) and fails when a gated
case resets more often than in `bench/baseline.json`, or its ATE exceeds
1.5 × the baseline's + 3 cm. `street-drive` is not gated: the estimate is
expected to fail there (far points, fast motion). The workflow passes `--ci`,
which skips the Dr Johnson cases (`"ci": false`): SwiftShader on a hosted
runner draws the splats about 20 × slower than a desktop CPU, over an hour a
case, so run those locally when the splat renderer or that scene changes. To accept new numbers,
copy the workflow's `results.json` into `bench/baseline.json`.

The page exposes what the benchmark reads: `window.simStopAt` (seconds of
simulated time to pause at), `window.simResult` (the summary published
there) and `window.simSummary()` (the summary now).

## Build and run

```bash
web/vio_sim/build.sh                       # visloc-rs's wasm into web/vio_sim/pkg
web/vio_sim/tools/make_scenes.sh           # the captured scenes into web/vio_sim/scenes
python3 -m http.server -d web/vio_sim 8000 # then open http://127.0.0.1:8000/
node web/vio_sim/vio_sim.test.mjs          # headless checks
```

`build.sh` fetches the visloc-rs commit in `VISLOC_REV` (or uses a checkout
in `$VISLOC_DIR`) and builds its single-threaded wasm with visloc-rs's pinned
toolchain and wasm-bindgen. To move to a newer visloc-rs, change
`VISLOC_REV` and check the page still tracks: the `Vio` API is the one in
visloc-rs's `bindings/wasm/src/web.rs`.

## Living room layout

The 10 × 8 × 3 m living room uses warm oak, woven upholstery and limewash
finishes, with a cushioned sofa, media console, open bookshelves, reading
chair and lamp, plants, framed art, curtained windows and a radiator. The
central rug and coffee table include books and ceramics. All new finishes
are seeded canvas materials prefixed `room`; shared materials and other
scenes retain their original appearance.

The original `ROOM_PATHS` are unchanged. Furniture and plant leaves leave
`|x| < 3.3`, `|y| < 2.7`, `0.8 < z < 2.7` clear; the shallow pendant ends
at 2.74 m and the tabletop objects remain below 0.8 m. Manual movement is
bounded inside that clear area. Pedestrians use clear perimeter aisles.
The headless tests check every surface against the camera envelope and
check pedestrian routes with a 0.30 m body margin. Distinct artwork, book
spines, window details, wood grain and irregular plaster provide tracking
features without a repeating whole-wall pattern. The TV shows a static
landscape, so it adds no artificial image motion.


Wall finishes use one 2048 × 2048 seeded image per wall with explicit 0–1 UVs,
no wrapping, and different seeds for all four walls. Limewash patches and bent
scuffs are drawn in metre coordinates (10 × 3 or 8 × 3), keeping their shapes
isotropic in the room. Medium-scale contrast complements the small grain.
At camera height, every wall has at least five distinct pictures, windows,
or other decorative panels, with extra artwork, a clock and a planted shelf.

The floor uses one 2048 × 2048 image with independently varied plank joints,
grain and knots. The ceiling and rug each use a single image; each curtain
pleat has a separately seeded full-height fabric image. UV regression tests
check that none of these surfaces repeat. These are appearance and feature
coverage checks, not a guarantee of VIO accuracy; rerun the 25 s benchmarks
to measure the effect on ATE and scale.


The initialization-facing window wall uses two 1.6 × 1.4 m windows centred
at x = −1.8 and 1.4 m. Each has a distinct static garden view with broken
cloud banks, trees, a neighbouring house, irregular fence boards and flowers;
plants, books and pottery add sill detail. Curtain folds vary in width,
depth and hem height and carry a seeded botanical print. An oak radiator
cover uses a single scattered perforation image instead of identical fins.
Two small photos add detail just above the sofa backs on the east wall.
These changes target the first seconds of orbit initialization; scale and ATE
still need benchmark measurement. Tests lock down window dimensions,
non-repeating UVs, irregular fold widths, and camera/pedestrian clearance.
