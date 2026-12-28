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
  VIO gets carries the same coefficients. The render is antialiased (the
  browser's MSAA): without it edges step by whole pixels, which a real
  camera's do not, and the tracks lagged as the camera set off. That alone
  put the room orbit's scale at 0.86 instead of 0.97.
- `world.js`: the camera's poses on a 240 Hz IMU clock (a scene path, or
  driven by the keys) and the IMU readings they produce (central
  differences, so they agree with the poses exactly; then the IMU grade's noise,
  bias and bias random walk). Scripted paths rest for 1.5 s first: the
  VIO starts after 1 s of stillness, at zero velocity, and setting off just
  as it starts costs it scale (the room's orbit 0.05–0.06 m of ATE more).
- `share.js`: settings links and the results file (below), shared with
  `web/lidar_sim`.
- `euroc.js`: a run as a EuRoC dataset (below): the recorder, and the PNG
  and stored-ZIP writers it needs, with no DOM.
- `codec.js`: JPEG-style compression of the grey frame (8 × 8 DCT with
  JPEG's luminance table at a quality, then decoded).
- `sim.js`: renders each frame (averaged over the exposure for motion
  blur), applies the lens, auto exposure, pixel noise and compression, hands the grey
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
- `worker.js`: owns the visloc-rs `Vio` session, or the connection to your own
  estimator, in a Web Worker.
- `bridge.js`: your own estimator in place of visloc-rs (below), over
  `bridge_client.js`, the connection it shares with `web/lidar_sim`.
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
- Noise: seeded (the **Random seed** control), with separate streams for
  the images, the IMU and the frame stamps, so sampling the IMU further ahead
  does not change the images. IMU white noise and bias
  random walk scale the IMU grade's (EuRoC's ADIS16448 or a phone part); gyroscope and accelerometer biases are set
  live. Pixel noise is Gaussian on grey levels after auto exposure.

## Ideal or realistic

By default the VIO gets an ideal rig: the calibration it is told is the one
the frames are rendered with, the clocks agree, the IMU is an industrial
unit, the shutter is global and frames arrive sharp, uncompressed and on
time. That is why its error looks small. **Realism → Realistic phone** sets
what a phone app gets instead:

| | Ideal | Realistic phone |
|---|---|---|
| IMU | EuRoC's ADIS16448 | phone MEMS: 2 × the noise, 10 × the gyro bias walk, scale up to 1 % off, axes up to 0.3° misaligned |
| Calibration the VIO is told | exact | focal length +0.5 %, principal point 2 px, distortion 10 %, camera-IMU 0.5° and 1 cm off |
| Camera-IMU clock offset (unknown to the VIO) | 0 | 5 ms |
| Shutter, exposure | global, none | 20 ms rolling, 8 ms exposure lengthening in the dark |
| Frames | σ 2 grey levels | σ 4, JPEG quality 80, 1 ms stamp jitter, 2 % dropped |
| Biases | 0.3 °/s, 0.06 m/s² | 0.5 °/s, 0.1 m/s² |

Each is also a control of its own (**Calibration errors** under Scenario,
the rest under Live), and a preset changes to **Custom** when one is moved.
The calibration errors point in fixed directions, so a setting is always the
same rig. What they cost in the room, 25 s at 320 × 240, ATE (median of
seeds 1–3; each error on its own, all else ideal):

| error the VIO is not told | room-orbit | room-walk |
|---|---:|---:|
| none | 0.071 m | 0.019 m |
| focal length +1 % | 0.154 m | 0.047 m |
| principal point 4 px | 0.254 m | 0.081 m |
| clock offset 10 ms | 0.105 m | 0.073 m |
| IMU noise × 5, pixel noise 8, blur 2, 20 ms rolling shutter together | 0.145 m | 0.047 m |

The principal point costs both paths the most.

**IMU noise the VIO is told** is by default the simulated sensor's own. **As
the phone app** tells it what visloc-rs's phone page does (0.0072 rad/s/√Hz
for the gyroscope, about 20 times this phone sensor's): loose enough to cover
what a real phone's timing does to its readings, and so easier for bad
points to pull. It is not part of a preset, but the street's car drive
starts with it (`toldNoise` in `scenes.js`): told the sensor's own noise, the
VIO seems to trust the tilt and accelerometer bias it sets off with too much,
and the speed drifts. Over eight seeds (11-18) the median ATE there is 0.36 m with
the app's noise and 0.75 m with the sensor's. The other paths keep the
sensor's own: loosening the accelerometer's noise alone made the warehouse's
high path worse.

**Hand sway** moves the camera as a hand does all the time, before the first
step too: about 1.5 cm and half a degree, slower than 1 Hz. Not part of a
preset either.

The metrics show **drift**, the position error at the end over the distance
travelled, next to the ATE: the ATE is taken after the best yaw and
translation alignment over the whole run, which hides drift.

## Controls

The environment, path, realism preset, lens, image size, frame rate, field
of view, IMU grade and noise, the noise the VIO is told, the hand's sway, and the calibration errors (camera-IMU time
offset included) apply on Start. Speed, image noise,
exposure (and whether it lengthens in the dark), rolling shutter,
compression, frame stamp jitter, dropped frames, vignetting, auto exposure, the lighting (steady,
flickering, lights off for 2 s in every 12, passing clouds), the number of
people walking, the biases and the watchdog change live; **Shake** and
**Cover the lens** (1.5 s) perturb the run for a moment. **Cover for 3 s**
outlasts the watchdog, which gives up an estimate that has seen no landmark
for 2 s: the new one goes on at the speed from before the lens was covered.

## Run your own estimator

Set **Estimator** to **Your own (WebSocket)**. The page then sends every grey
frame and its IMU samples to a program on your machine and waits for the
camera's pose, in place of visloc-rs. The error, drift, ATE, map view, results
file and EuRoC recording work as before. To try it with the example:

```bash
python3 -m pip install numpy
python3 web/bridge/msckf_vio.py     # listens on ws://127.0.0.1:8765
```

Then press **Start**. [`web/bridge/README.md`](../bridge/README.md) has the
protocol, a template for your own estimator, and what browsers ask before a page
may reach your machine.

- The run is lock-step: the simulation waits for each answer, so a slow
  estimator slows the run and loses no data.
- The truth is never sent. The estimator is told the same rig as visloc-rs:
  with **Calibration errors** or a clock offset it is off, and nothing says so.
- Tracked points, resets and biases are not part of the protocol, so the page
  does not show them.
- A settings link carries the choice of estimator but not its address, so a link
  cannot decide where the data goes.
- In the EuRoC recording the estimate is `estimator_cam0_tum.txt`, in place of
  `visloc_cam0_tum.txt`.

## Download a run as a EuRoC dataset

Tick **Record the run as a EuRoC dataset** before Start, then **Download
EuRoC (.zip)** (it pauses the run). Any VIO or SLAM system that reads EuRoC
can then run on what the in-page estimator got:

| file | contents |
|---|---|
| `mav0/cam0/data.csv`, `data/<t_ns>.png` | every frame the VIO got, 8-bit grey, with its stamp; dropped frames are missing, as for the VIO |
| `mav0/cam0/sensor.yaml` | the calibration the VIO was **told** (pinhole, radial-tangential, `T_BS` = camera in the IMU frame), errors included |
| `mav0/imu0/data.csv`, `sensor.yaml` | every IMU reading as the VIO got it (stamps on the IMU's clock, so a camera-IMU offset stays in), and the noise it was told |
| `mav0/state_groundtruth_estimate0/data.csv` | exact: the IMU body's position, orientation, velocity and biases at every IMU step, on the camera's clock |
| `groundtruth_cam0_tum.txt`, `visloc_cam0_tum.txt` | the camera's true pose and visloc-rs's estimate at each frame, for `evo_ape tum ... --align` |
| `rne_vio_sim.json` | the scenario, the live settings at Start and the true rig |

With the Realistic phone preset the told calibration is not the true one, on
purpose: compare against `trueRig` in `rne_vio_sim.json` to separate the
estimator's error from the calibration's. The world is z up; the IMU frame is
a phone's held upright (x right, y up, z out of the screen). A 480 × 360 frame
is 173 kB raw and about 140 kB as PNG (pixel noise does not compress), so
12 s at 30 fps is a 50 MB download. Recording stops at 20 000 frames or
1.5 GB of frames, and the page says so. `window.simDataset()` returns the ZIP
parts for headless use.

## Share settings and keep results

**Copy settings link** copies a link that opens this page with the same
settings (the scenario and the live controls; not how the map is drawn). The link also stays shown, for copying by hand. The settings
travel in the URL's hash as versioned base64url JSON (`#sim=...`); nothing is
uploaded. Opening a link checks every value against the page's own controls
before it changes any of them: a select's value must be one of its options, and
a slider's or number box's must be within its range and on its step. A select
that depends on an earlier one (a scene's camera paths) is checked against the options the
earlier value gives. An unknown control, version or page rejects the whole link;
the page keeps its defaults and shows why. Opening a link does not start a run.
The same seed and settings give the same run, but a later build of the page or
of visloc-rs can give other numbers.

**Download results (.json)** saves the run so far: its settings link, the summary the metrics panel shows (ATE, drift, resets, path lengths, biases), and the position error and tracked points at every frame.
`window.simResults()` returns the same object.

`share.js` is the same file in `web/vio_sim` and `web/lidar_sim`;
`vio_sim.test.mjs` tests it, and `lidar_sim.test.mjs` checks that the copies
match.

## Benchmark

`bench/run.mjs` runs the cases in `bench/cases.json` (each scene's paths,
the room's quick turns also as a phone app with people walking,
a crowded sidewalk as a phone app in a swaying hand,
Dr Johnson's with 150 000 gaussians, and
the room and warehouse with a wide lens, a 20 ms rolling shutter, people
walking or the lights going off, and the room, corridor and warehouse with
the Realistic phone preset) in headless Chromium, 25 s of simulated time
each, on three seeds (six for the cases that vary most, one for Dr Johnson's): the noise of one seed can move a
run's ATE by 2 ×, so one run says little about a change. A case reports the
median over its seeds of the 4-DoF ATE (with the range), scale (estimated
over true path length) and drift (final error over distance), and its resets
over all seeds. Simulated time does not depend on how fast the machine is,
so a run gives the same numbers every time on the same browser.

```bash
web/vio_sim/build.sh
node web/vio_sim/bench/run.mjs --jobs 4 --baseline web/vio_sim/bench/baseline.json
# one case, other seeds:
node web/vio_sim/bench/run.mjs --only room-walk --seeds 1,2,3,4,5,6
```

The `VIO simulator benchmark` workflow runs it on every pull request that
touches `web/vio_sim/` (a `VISLOC_REV` bump included), split over four jobs
(`--shard K/4`, merged by `--merge`), and fails when a gated case resets more
often than in `bench/baseline.json` (over its seeds), or its median ATE
exceeds 1.5 × the baseline's + 3 cm. A run also fails when no frame comes for
5 min, but not for being slow on a slow runner. `street-drive` is not gated: at a
steady speed past far points the estimate's speed decays, and
the path came out 4–10 % short with the VIO told the sensor's own noise, and
is within about 3 % either way with the phone app's. The page changes three settings
there (`maxSpeed`, `vio` and `toldNoise` in `scenes.js`): the watchdog's speed limit, as it
takes over 3 m/s for a lost phone, 12 keyframes in the window instead of 7, and the noise. Two more cases with the
realistic phone and the app's noise are not gated either, but show whether a change
helps there: `warehouse-high-phone-app` and `street-drive-phone-app` come out
10–20 % short. The workflow passes `--ci`,
which skips the Dr Johnson cases (`"ci": false`): SwiftShader on a hosted
runner draws the splats about 20 × slower than a desktop CPU, over an hour a
case, so run those locally when the splat renderer or that scene changes. To accept new numbers,
copy the workflow's `results.json` into `bench/baseline.json`.

The page exposes what the benchmark reads: `window.simStopAt` (seconds of
simulated time to pause at), `window.simCover` (`[from, seconds]` to cover
the lens for; `cover` in a case), `window.simResult` (the summary published
there) and `window.simSummary()` (the summary now). It sets `window.simMap`
to `false`, which stops drawing the view of the world: without a GPU that
took more time than the camera's images and the VIO.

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

## Living room

The living room (10 × 8 × 3 m) is furnished: sofa and reading chair, media
unit, stocked shelves, plants, framed art, two 1.6 × 1.4 m windows onto a
detailed garden. Its finishes are seeded canvas materials prefixed `room`,
so other scenes keep their look.

What keeps it trackable, and the tests that hold it there:

- The camera paths (`ROOM_PATHS`) fly in `|x| < 3.3`, `|y| < 2.7`,
  `0.8 < z < 2.7`; nothing stands or hangs in that box, and the people's
  routes stay clear by 0.3 m.
- `turns` walks at about 0.3 m/s and turns through 125° at 65°/s every
  5.5 s. Older visloc-rs lost it: the slow walk passed for standing still, and
  in the turns, few landmarks outweighed a loosely trusted gyroscope.
- No large surface repeats: each wall, the floor, the ceiling and the rug is
  one 2048 px image (walls seeded differently), and curtain folds are
  irregular. A wall texture tiled every metre, with streaky strokes, tripled
  the orbit's ATE in an earlier draft.
- Every wall carries at least five distinct items at camera height. The
  window wall, which the orbit sees while it initialises, has busy views and
  sills rather than plain sky; plain windows there got the scale 15% wrong.

These are coverage checks: measure the effect on tracking with the benchmark.
