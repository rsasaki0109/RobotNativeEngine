// The simulation (pkg/rne_robot_sim: Rapier physics, the robot's sensors, RNE's SLAM and
// navigation) in a Web Worker, paced to the simulated clock at a chosen speed. Each animation
// tick the page gets the bodies' poses and the robot's status; sensor data and the map when
// they change.
//
// In:  start { options }              (a new simulation; options as sim/src/sim.rs Options)
//      drive { v, w }                 (manual driving, m/s and rad/s; ends any autonomy)
//      goTo { x, y }, explore, stop
//      arm { preset } | arm { q: [5] } | reach { x, y, z, yaw } | gripper { closed }
//      pick { item }, place { x, y }, fetch { item, x, y }  (on its own; x, y a world point)
//      speed { factor }, pause { paused }
// Out: ready, scene { scene, layout },
//      frame { poses, status, lidar?, depth?, depthImage?, wristImage?, map? },
//      reach { ok }, error { message }
/* global importScripts, wasm_bindgen */
'use strict';
importScripts('pkg/rne_robot_sim.js');

const STEP_HZ = 200;
// At most this much simulated time per tick: a slow device drops time instead of falling ever
// further behind.
const MAX_TICK_S = 0.1;
const TICK_MS = 16;
const MAP_EVERY_MS = 400;

let loaded = null;
let sim = null;
let run = 0;
let speed = 1;
let paused = false;
let lastLidar = -1;
let lastDepth = -1;
let lastMapVersion = -1;
let lastMapPost = 0;

function load() {
  if (!loaded) loaded = wasm_bindgen({ module_or_path: 'pkg/rne_robot_sim_bg.wasm' });
  return loaded;
}

function fail(error) {
  postMessage({ type: 'error', message: String(error && error.message ? error.message : error) });
}

async function start(options) {
  await load();
  if (sim) sim.free();
  sim = new wasm_bindgen.RobotSim(JSON.stringify(options || {}));
  run += 1;
  lastLidar = lastDepth = lastMapVersion = -1;
  postMessage({ type: 'scene', scene: JSON.parse(sim.scene()), layout: JSON.parse(sim.layout()) });
  loop(run);
}

function loop(myRun) {
  let owed = 0;
  let last = performance.now();
  let compute = 0;
  let simulated = 0;
  let window0 = last;
  const tick = () => {
    if (myRun !== run) return;
    const now = performance.now();
    const wall = Math.min((now - last) / 1000, 0.25);
    last = now;
    if (!paused) owed = Math.min(owed + wall * speed, MAX_TICK_S);
    const steps = Math.floor(owed * STEP_HZ);
    if (steps > 0) {
      owed -= steps / STEP_HZ;
      const t0 = performance.now();
      try {
        sim.step(steps);
      } catch (e) {
        fail(e);
        return;
      }
      compute += performance.now() - t0;
      simulated += steps / STEP_HZ;
    }
    // Real-time factor and compute load over the last second.
    let rate = null;
    if (now - window0 > 1000) {
      rate = { rtf: simulated / ((now - window0) / 1000), load: compute / (now - window0) };
      compute = 0;
      simulated = 0;
      window0 = now;
    }
    post(rate, now);
    setTimeout(tick, Math.max(0, TICK_MS - (performance.now() - now)));
  };
  tick();
}

function post(rate, now) {
  const poses = sim.poses();
  const status = JSON.parse(sim.status());
  const frame = { type: 'frame', poses, status, rate };
  const transfer = [poses.buffer];
  // The LiDAR runs at 10 Hz and the camera at 5 Hz of simulated time.
  const lidarTick = Math.floor(status.time_s * 10);
  if (lidarTick !== lastLidar) {
    lastLidar = lidarTick;
    frame.lidar = sim.lidar();
    transfer.push(frame.lidar.buffer);
  }
  const depthTick = Math.floor(status.time_s * 5);
  if (depthTick !== lastDepth) {
    lastDepth = depthTick;
    frame.depth = sim.depthPoints();
    frame.depthImage = sim.depthImage();
    frame.wristImage = sim.wristImage();
    transfer.push(frame.depth.buffer, frame.depthImage.buffer, frame.wristImage.buffer);
  }
  if (status.map_version !== lastMapVersion && now - lastMapPost > MAP_EVERY_MS) {
    lastMapVersion = status.map_version;
    lastMapPost = now;
    frame.map = { cells: sim.map(), info: JSON.parse(sim.mapInfo()) };
    transfer.push(frame.map.cells.buffer);
  }
  postMessage(frame, transfer);
}

onmessage = (event) => {
  const m = event.data;
  try {
    switch (m.type) {
      case 'start': start(m.options).catch(fail); return;
      case 'speed': speed = m.factor; return;
      case 'pause': paused = m.paused; return;
    }
    if (!sim) return;
    switch (m.type) {
      case 'drive': sim.drive(m.v, m.w); break;
      case 'goTo': sim.goTo(m.x, m.y); break;
      case 'explore': sim.explore(); break;
      case 'stop': sim.stop(); break;
      case 'arm':
        if (m.preset) sim.armPreset(m.preset);
        else sim.armJoints(Float32Array.from(m.q));
        break;
      case 'reach': postMessage({ type: 'reach', ok: sim.reach(m.x, m.y, m.z, m.yaw) }); break;
      case 'gripper': sim.gripper(m.closed); break;
      case 'pick': sim.pick(m.item); break;
      case 'place': sim.place(m.x, m.y); break;
      case 'fetch': sim.fetch(m.item, m.x, m.y); break;
    }
  } catch (e) {
    fail(e);
  }
};

load().then(() => postMessage({ type: 'ready' }), fail);
