// The simulation and the odometry (pipeline.js Odometry: RNE's sensors and lidar_slam's RKO-LIO) in
// a Web Worker, paced to the simulated clock or as fast as it goes. Each frame goes to the page;
// each odometry output also goes to the backend worker (backend_worker.js) over a MessagePort,
// which acknowledges it once processed: the odometry stays at most MAX_AHEAD outputs ahead.
//
// In:  start { run, scene, platform, seed, imuNoise, rangeNoise, drift (degrees per 100 m added to
//              the odometry's heading, pipeline.js Drift), movers (how many people and vehicles
//              move in the scene, movers.js), fittings (0 to 1, for the tunnel: the share of its
//              fittings that is there, tunnel.js), skipMoving (bool: keep the points on what moves
//              from RKO-LIO, moving.js), guard (bool: keep from it what contradicts the scans before,
//              guard.js), crate (bool: one across the route, scenes.js withCrate), brake ('', or whether
//              the platform stops for what the scan shows: 'seen' or 'wary', brake.js), backend (bool), manual, laps,
//              speed, estimatorUrl (null for RKO-LIO; else the WebSocket of your own estimator,
//              bridge.js), record (bool: a ROS 2 bag, rosbag.js), port (a MessagePort to the backend
//              worker, with backend), model (optional: { name, buffer (a GLB's ArrayBuffer),
//              keepScene (bool: also keep the scene's boxes and cylinders) }) }
//      bag                     (the recording as an MCAP Blob; ends the recording)
//      sensor { settings }     (the scan window and the spoofer from the next frame on,
//              interference.js; also in start, as interference)
//      brake { mode }          (as in start, from the next frame on)
//      control { v, w }        (manual driving: m/s, rad/s)
//      speed { factor }        (simulated seconds per second; 0: as fast as it goes)
//      pause { paused }, stop
// Out: ready, waiting { run } (the estimator is taking long),
//      started { run, start, sensorHeight, preset, estimator (its name, null for RKO-LIO), model (null, or { name, triangles,
//      materials, bounds, blocked: route points [x, y] the platform cannot pass, blockedCount }) },
//      frame { run, ... see below },
//      done { run }, bag { blob, frames, truncated } | bag { none: true }, error { message }
/* global importScripts, wasm_bindgen, createSlamModule, LidarSimScenes, LidarSimAutopilot,
   LidarSimPipeline, RneBridgeClient, LidarSimBridge, LidarSimGltf, LidarSimBag, LidarSimMovers, LidarSimMoving, LidarSimInterference, LidarSimGuard, LidarSimBrake */
'use strict';
importScripts('pkg/rne_lidar_sim.js', 'pkg/slam_web.js', 'tunnel.js', 'scenes.js', 'autopilot.js', 'pipeline.js', 'bridge_client.js', 'bridge.js', 'rosbag.js', 'gltf.js', 'bodies.js', 'movers.js', 'moving.js', 'interference.js', 'guard.js', 'brake.js');

const MAX_AHEAD = 50;
const SLOW_ANSWER_MS = 2000;
const locateFile = (path) => `pkg/${path}`;
let modules = null;
function loadModules() {
  if (!modules) {
    modules = Promise.all([
      wasm_bindgen({ module_or_path: 'pkg/rne_lidar_sim_bg.wasm' }),
      createSlamModule({ locateFile, print: () => {}, printErr: (m) => console.debug(m) }),
      fetch('pkg/params.json').then((r) => r.json()),
    ]).then(([, odometry, odometryParams]) => ({ odometry, odometryParams }));
  }
  return modules;
}

let run = 0;  // the current run; a newer start or a stop ends the older loop
let paused = false;
let speed = 1;
let manual = [0, 0];
let interference = null;  // settings for the next frame, or null while they hold
let brakeMode = null;     // likewise
let acked = 0;
let wake = null;
let client = null;  // the current run's connection to an estimator
let recorder = null;  // the last run's recording, kept until the next start

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
const text = (v) => (v instanceof Error ? v.message : String(v)).slice(0, 2000);

self.onmessage = (e) => {
  const m = e.data;
  if (m.type === 'start') start(m).catch((err) => self.postMessage({ type: 'error', message: text(err) }));
  else if (m.type === 'control') manual = [m.v, m.w];
  else if (m.type === 'sensor') interference = m.settings;
  else if (m.type === 'brake') brakeMode = m.mode;
  else if (m.type === 'speed') speed = m.factor;
  else if (m.type === 'pause') paused = m.paused;
  else if (m.type === 'bag') {
    if (!recorder) self.postMessage({ type: 'bag', none: true });
    else {
      const blob = new Blob(recorder.finish(), { type: 'application/octet-stream' });
      self.postMessage({ type: 'bag', blob, frames: recorder.frames, truncated: recorder.full });
    }
  }
  else if (m.type === 'stop') {
    run += 1;
    if (client) client.close();
    if (wake) wake();
  }
};

async function start(m) {
  const id = ++run;
  if (client) client.close();
  client = null;
  paused = false;
  speed = m.speed ?? 1;
  manual = [0, 0];
  interference = m.interference;
  brakeMode = m.brake ?? '';
  acked = 0;
  const mods = await loadModules();
  if (id !== run) return;
  const fields = wasm_bindgen.LidarSim.cloudFields();
  let estimator = null;
  if (m.estimatorUrl) {
    const mine = new RneBridgeClient.BridgeClient(m.estimatorUrl, WebSocket);
    client = mine;
    try {
      await mine.start(LidarSimBridge.sensorsOf(fields));
    } catch (err) {
      mine.close();
      if (id !== run) return;
      throw err;
    }
    estimator = mine;
  }
  const { SCENES, PLATFORMS, withFittings, withCrate, crateFor, startOf, sceneJson } = LidarSimScenes;
  const platform = PLATFORMS[m.platform];
  const fitted = withFittings(SCENES[m.scene], m.fittings);
  const scene = m.crate ? withCrate(fitted, crateFor(platform)) : fitted;
  const startPose = startOf(scene);
  const options = Object.assign({}, platform.options, {
    start: startPose,
    seed: m.seed >>> 0,
    imu_noise_scale: m.imuNoise,
    range_noise_m: m.rangeNoise,
  });
  let sim;
  let modelInfo = null;
  if (m.model) {
    const mesh = LidarSimGltf.readGlb(m.model.buffer);
    if (!mesh.triangles) throw new Error(`${m.model.name}: no triangles`);
    const table = mesh.materialTable.map(({ color, ...lidar }) => lidar);
    sim = wasm_bindgen.LidarSim.withMesh(
      sceneJson(m.model.keepScene ? scene : { boxes: scene.crate ? [scene.crate] : [], cylinders: [] }), JSON.stringify(options),
      mesh.positions, mesh.indices, mesh.materials, JSON.stringify(table));
    const blocked = LidarSimScenes.blockedRoute(scene, (x, y, z) => sim.blocked(x, y, z))
      .filter(([x, y]) => !scene.crate || Math.hypot(x - scene.crate.center[0], y - scene.crate.center[1]) > 1.5);
    modelInfo = {
      name: m.model.name,
      triangles: mesh.triangles,
      materials: mesh.materialTable.length,
      bounds: mesh.bounds,
      blocked: blocked.filter((_, i) => i % 5 === 0),
      blockedCount: blocked.length,
    };
  } else {
    sim = LidarSimGltf.sceneSim(wasm_bindgen.LidarSim, scene, sceneJson(scene), JSON.stringify(options));
  }
  const movers = LidarSimMovers.sceneMovers(scene, m.movers, m.seed);
  if (movers) sim.setMovers(JSON.stringify(movers));
  recorder = m.record ? new LidarSimBag.BagRecorder({
    fields,
    estimator: estimator && estimator.name,
    info: {
      scene: m.scene, platform: m.platform, seed: String(m.seed), imu_noise_scale: String(m.imuNoise),
      range_noise_m: String(m.rangeNoise), added_drift_deg_per_100m: `${m.drift || 0} (on the page only: the estimate here is without it)`, manual: String(!!m.manual), laps: String(m.laps || scene.laps),
      rko_lio_preset: estimator ? 'none' : platform.preset, sensor_options: options,
      scan_window_at_start: JSON.stringify(LidarSimInterference.windowOf(m.interference)),
      spoofers_at_start: JSON.stringify(LidarSimInterference.spoofersOf(m.interference)),
      movers: String(movers ? movers.movers.length : 0),
      moving_points_kept_from_rko_lio: String(!estimator && !!m.skipMoving),
      crate_across_the_route: String(!!scene.crate),
      stops_for_the_scan_at_start: (!estimator && m.brake) || 'no',
      distrusted_points_kept_from_rko_lio: String(!estimator && !!m.guard),
      ...(scene.fittings !== undefined && { fittings: String(scene.fittings) }),
      model: m.model ? `${m.model.name}${m.model.keepScene ? ' + scene' : ''}` : 'none',
    },
  }) : null;
  const odometry = estimator ? new LidarSimBridge.BridgeOdometry({ sim, client: estimator, recorder }) : new LidarSimPipeline.Odometry({
    recorder,
    sim,
    odometry: mods.odometry,
    odometryParams: mods.odometryParams,
    preset: platform.preset,
    fields,
    guard: m.guard ? new LidarSimGuard.ScanGuard() : null,
    moving: m.skipMoving ? new LidarSimMoving.MovingPoints() : null,
  });
  const port = m.backend ? m.port : null;
  if (port) {
    port.onmessage = (ev) => {
      if (ev.data.run !== m.run) return;
      acked = ev.data.processed;
      if (wake) wake();
    };
  }
  const drift = new LidarSimPipeline.Drift(m.drift);
  const thinner = port ? null : new LidarSimPipeline.MapThinner();
  const autopilot = new LidarSimAutopilot.Autopilot(scene.route, { laps: m.laps || scene.laps, cruise: platform.cruise });
  self.postMessage({ type: 'started', run: m.run, start: startPose, sensorHeight: platform.options.sensor_height_m, preset: platform.preset, estimator: estimator && estimator.name, model: modelInfo });

  let wallStart = performance.now();
  let simStart = 0;
  let lastSpeed = speed;
  let sent = 0;
  try {
    for (let frame = 0; id === run; frame++) {
      while (paused && id === run) await sleep(100);
      // The backend is far behind: wait for it (the page shows it).
      let waited = false;
      while (port && sent - acked > MAX_AHEAD && id === run) {
        waited = true;
        await new Promise((resolve) => { wake = resolve; });
        wake = null;
      }
      if (id !== run) break;
      if (waited || paused) {
        wallStart = performance.now();
        simStart = frame * 0.1;
      }
      const t = frame * 0.1;
      let command;
      if (m.manual) {
        command = t < 1.5 ? [0, 0] : manual;
      } else {
        const [v, w, done] = autopilot.command(sim.state(), t);
        if (done) break;
        command = [v, w];
      }
      if (brakeMode !== null) {
        odometry.brake = brakeMode && !estimator ? new LidarSimBrake.Brake({
          sensorHeight: platform.options.sensor_height_m, radius: platform.options.radius_m, wary: brakeMode === 'wary',
        }) : null;
        brakeMode = null;
      }
      const { brake } = odometry;
      if (brake) command = brake.limit(...command);
      if (interference) {
        LidarSimInterference.applyTo(sim, interference);
        interference = null;
      }
      const slow = estimator && setTimeout(() => self.postMessage({ type: 'waiting', run: m.run }), SLOW_ANSWER_MS);
      let r;
      try {
        r = await odometry.step(command[0], command[1]);
      } catch (err) {
        if (id !== run) break;  // stopped while it waited for the estimator
        throw err;
      } finally {
        clearTimeout(slow);
      }
      if (id !== run) break;
      r.outputs = r.outputs.map((o) => drift.add(o));
      const outputs = r.outputs.map((o) => ({ index: o.index, t: o.t, pose: o.pose }));
      let map = null;
      const transfer = [r.scan.buffer];
      if (port) {
        port.postMessage({ type: 'outputs', run: m.run, outputs: r.outputs }, r.outputs.map((o) => o.points.buffer));
        sent += r.outputs.length;
      } else {
        map = r.outputs.map((o) => ({ index: o.index, submap: -1, points: thinner.thin(o.points, -1) }));
        for (const x of map) transfer.push(x.points.buffer);
      }
      self.postMessage({
        type: 'frame', run: m.run, frame, t, truth: r.truth, state: sim.state(), collided: r.collided,
        movers: sim.movers(), scan: r.scan, left: r.left || null, doubted: r.doubted || null, spoofed: r.spoofed.length ? r.spoofed : null,
        plain: r.plain.length ? r.plain : null, outputs, map, ms: { sim: r.simMs, odometry: r.odometryMs },
        brake: brake ? { near: brake.near, slow: brake.slow, unseen: brake.unseen() } : null,
        behind: sent - acked, lap: autopilot.lap, warnings: odometry.warnings.splice(0),
        rec: recorder && { frames: recorder.frames, bytes: recorder.bytes, full: recorder.full, finished: !!recorder.finished },
      }, transfer);
      // Pace to the simulated clock.
      if (speed !== lastSpeed) {
        wallStart = performance.now();
        simStart = t;
        lastSpeed = speed;
      }
      const due = speed > 0 ? wallStart + ((t + 0.1 - simStart) / speed) * 1000 - performance.now() : 0;
      await sleep(Math.max(0, due));
    }
    if (id === run) {
      if (port) port.postMessage({ type: 'end', run: m.run });
      self.postMessage({ type: 'done', run: m.run });
    }
  } finally {
    odometry.free();
    sim.free();
  }
}

loadModules().then(() => self.postMessage({ type: 'ready' }),
  (err) => self.postMessage({ type: 'error', message: text(err) }));
