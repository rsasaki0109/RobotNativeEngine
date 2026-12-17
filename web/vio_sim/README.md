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
- `worker.js`: owns the visloc-rs `Vio` session in a Web Worker.
- `vendor/three.js`: three.js r186 plus `OrbitControls`, bundled with esbuild
  (only the classes the page uses), for the map view. MIT, see
  `vendor/three.LICENSE`.

The camera pipeline follows the order of `rne_sensor`'s camera model
(rolling-shutter bands, lens distortion, vignetting, exposure, noise), but is
a separate JavaScript implementation: nothing here is compiled from the RNE
crates yet.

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

`bench/run.mjs` runs the cases in `bench/cases.json` (each scene's paths, and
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
expected to fail there (far points, fast motion). To accept new numbers,
copy the workflow's `results.json` into `bench/baseline.json`.

The page exposes what the benchmark reads: `window.simStopAt` (seconds of
simulated time to pause at), `window.simResult` (the summary published
there) and `window.simSummary()` (the summary now).

## Build and run

```bash
web/vio_sim/build.sh                       # visloc-rs's wasm into web/vio_sim/pkg
python3 -m http.server -d web/vio_sim 8000 # then open http://127.0.0.1:8000/
node web/vio_sim/vio_sim.test.mjs          # headless checks
```

`build.sh` fetches the visloc-rs commit in `VISLOC_REV` (or uses a checkout
in `$VISLOC_DIR`) and builds its single-threaded wasm with visloc-rs's pinned
toolchain and wasm-bindgen. To move to a newer visloc-rs, change
`VISLOC_REV` and check the page still tracks: the `Vio` API is the one in
visloc-rs's `bindings/wasm/src/web.rs`.
