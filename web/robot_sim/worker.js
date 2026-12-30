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
//      tidy { x, y }                  (brings all things there)
//      speed { factor }, pause { paused }
//      bench { seeds, place, kind }   (an evaluation there, bench.js, in place of the simulation; start ends it)
//      own { url }                    (your own program, bridge.js; url null: the built-in ones)
// Out: ready, scene { scene, layout },
//      frame { poses, status, lidar?, depth?, depthImage?, wristImage?, map? },
//      reach { ok }, error { message },
//      bench { index, count, item: { task, seed, own } }, bench { result }, bench { done, error? },
//      own { state: off | connecting | on | waiting, name?, tasks?, error? }
/* global importScripts, wasm_bindgen, RobotSimBridge, RobotSimBench */
'use strict';
importScripts('pkg/rne_robot_sim.js', 'bridge_client.js', 'bridge.js', 'bench.js');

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
let ownUrl = null;  // where your own navigation is, while it is wanted
let own = null;  // the BridgeNavigation in use, once connected
let linking = null;  // the one being connected
let benchLink = null;  // the evaluation's

function closeOwn() {
  for (const link of [own, linking, benchLink]) if (link) link.close();
  own = linking = benchLink = null;
}

/** Hands the base back to the built-in navigation, and says why. */
function dropOwn(error) {
  closeOwn();
  ownUrl = null;
  if (sim) sim.useOwn(false);
  postMessage({ type: 'own', state: 'off', error: error ? String(error.message || error) : null });
}

/** Connects your own navigation at `ownUrl` to the current simulation; the simulation waits. */
async function connectOwn() {
  closeOwn();
  sim.useOwn(false);
  postMessage({ type: 'own', state: 'connecting' });
  let link = null;
  try {
    link = linking = new RobotSimBridge.BridgeNavigation(ownUrl, WebSocket);
    const name = await link.start(JSON.parse(sim.ownInfo()));
    if (linking !== link) return;  // replaced or given up meanwhile
    linking = null;
    own = link;
    sim.useOwn(true, link.tasks);
    postMessage({ type: 'own', state: 'on', name, tasks: link.tasks });
  } catch (e) {
    if (link === linking) dropOwn(e);
  }
}

/** Sends the frame of this moment and applies the answer. */
async function askOwn(myRun) {
  const link = own;
  const slow = setTimeout(() => postMessage({ type: 'own', state: 'waiting', name: link.client.name, tasks: link.tasks }), 2000);
  const t0 = performance.now();
  try {
    const reply = await link.step(sim.ownFrame(), sim.timeS());
    if (myRun === run && own === link) sim.ownReply(JSON.stringify(reply));
    if (performance.now() - t0 > 2000 && own === link) postMessage({ type: 'own', state: 'on', name: link.client.name, tasks: link.tasks });
  } catch (e) {
    if (own === link) dropOwn(e);
  } finally {
    clearTimeout(slow);
  }
}

function load() {
  if (!loaded) loaded = wasm_bindgen({ module_or_path: 'pkg/rne_robot_sim_bg.wasm' });
  return loaded;
}

function fail(error) {
  postMessage({ type: 'error', message: String(error && error.message ? error.message : error) });
}

async function start(options) {
  await load();
  closeOwn();
  if (sim) sim.free();
  sim = new wasm_bindgen.RobotSim(JSON.stringify(options || {}));
  run += 1;
  lastLidar = lastDepth = lastMapVersion = -1;
  postScene(sim);
  if (ownUrl !== null) connectOwn();
  loop(run);
}

function postScene(sim) {
  postMessage({ type: 'scene', scene: JSON.parse(sim.scene()), layout: JSON.parse(sim.layout()) });
}

function loop(myRun) {
  let owed = 0;
  let last = performance.now();
  let compute = 0;
  let simulated = 0;
  let window0 = last;
  const tick = async () => {
    if (myRun !== run) return;
    const now = performance.now();
    const wall = Math.min((now - last) / 1000, 0.25);
    last = now;
    if (!paused && !linking) owed = Math.min(owed + wall * speed, MAX_TICK_S);
    // With your own navigation, up to the next scan at a time, which it then answers.
    let steps;
    while ((steps = Math.floor(owed * STEP_HZ)) > 0) {
      const due = own ? sim.stepsToFrame() : Infinity;
      steps = Math.min(steps, due);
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
      if (steps === due) {
        await askOwn(myRun);
        if (myRun !== run) return;
      }
    }
    // Real-time factor and compute load over the last second.
    let rate = null;
    if (now - window0 > 1000) {
      rate = { rtf: simulated / ((now - window0) / 1000), load: compute / (now - window0) };
      compute = 0;
      simulated = 0;
      window0 = now;
    }
    post(sim, rate, now);
    setTimeout(tick, Math.max(0, TICK_MS - (performance.now() - now)));
  };
  tick();
}

/** Runs the evaluation as fast as it goes, showing about 30 frames a second of it. */
async function bench(seeds, place, kind) {
  await load();
  closeOwn();
  if (sim) sim.free();
  sim = null;  // the page's commands do nothing meanwhile
  const myRun = run += 1;
  const items = RobotSimBench.plan({ seeds, own: ownUrl !== null, tasks: RobotSimBench.tasksIn(place, kind) });
  let shown = 0;
  let shape = null;  // of the scene the page has
  let window0 = performance.now();
  let from = 0;  // the simulated time at window0
  const tick = async (s) => {
    let now = performance.now();
    if (now - shown < 33 && !paused) return myRun === run;
    let rate = null;
    if (now - window0 > 1000) {
      rate = { rtf: (s.timeS() - from) / ((now - window0) / 1000) };
      window0 = now;
      from = s.timeS();
    }
    post(s, rate, now);
    do {
      await new Promise((resolve) => setTimeout(resolve, paused ? 50 : 0));
      now = performance.now();
    } while (paused && myRun === run);
    shown = now;
    return myRun === run;
  };
  try {
    for (const [index, item] of items.entries()) {
      postMessage({ type: 'bench', index, count: items.length, item: { task: item.task.name, seed: item.seed, own: item.own } });
      const result = await RobotSimBench.run({
        RobotSim: wasm_bindgen.RobotSim, WebSocketImpl: WebSocket, url: ownUrl, item, tick,
        onSim(s) {
          lastLidar = lastDepth = lastMapVersion = -1;
          window0 = performance.now();
          from = 0;
          // Household things are of other sizes with each seed.
          const now = `${item.task.people || 0} ${item.task.things ? item.seed : ''}`;
          if (shape !== now) {
            shape = now;
            postScene(s);
          }
          post(s, null, window0);
        },
        onLink(link) { if (myRun === run) benchLink = link; },
      });
      if (myRun !== run) return;
      postMessage({ type: 'bench', result });
    }
    postMessage({ type: 'bench', done: true });
  } catch (e) {
    if (myRun === run) postMessage({ type: 'bench', done: true, error: String(e.message || e) });
  }
}

function post(sim, rate, now) {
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
      case 'bench': bench(m.seeds, m.place, m.kind).catch(fail); return;
      case 'speed': speed = m.factor; return;
      case 'pause': paused = m.paused; return;
      case 'own':
        ownUrl = m.url;
        if (!sim) return;  // connected on start
        if (ownUrl === null) dropOwn(null);
        else connectOwn();
        return;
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
      case 'tidy': sim.tidy(m.x, m.y); break;
    }
  } catch (e) {
    fail(e);
  }
};

load().then(() => postMessage({ type: 'ready' }), fail);
