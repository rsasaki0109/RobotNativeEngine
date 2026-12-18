// Headless checks of the LiDAR SLAM simulator.
//
// Without the WebAssembly modules: every scene builds, every route keeps each of its platforms
// clear of obstacles, the autopilot completes a route on an ideal platform, and the pose
// arithmetic is right.
//
// With them (web/lidar_sim/build.sh --node): RNE's sensors feed lidar_slam's RKO-LIO and
// graph_based_slam exactly as the page does (pipeline.js), and the errors against the ground
// truth stay under the gates below; the same seed gives the same estimates twice.
//
// Run: node --test web/lidar_sim/lidar_sim.test.mjs
// LIDAR_SIM_FULL=1 also runs the warehouse and the office's second lap (several minutes).
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const require = createRequire(import.meta.url);
const { SCENES, PLATFORMS, startOf, sceneJson } = require('./scenes.js');
const { Autopilot } = require('./autopilot.js');
const { Pipeline, compose, inverse, align4, yawPose } = require('./pipeline.js');

const pkg = path.join(here, 'pkg');
const haveModules = ['rne_lidar_sim.js', 'rne_lidar_sim_bg.wasm', 'params.json', 'backend_params.json',
  'node/slam_web_node.js', 'node/slam_backend_node.js'].every((f) => fs.existsSync(path.join(pkg, f)));
const full = process.env.LIDAR_SIM_FULL === '1';

// --- without the modules -----------------------------------------------------------------------

/** Footprint clearance (m) from (x, y) to the obstacles a platform of sensor height h can hit. */
function clearance(scene, x, y, h) {
  let best = Infinity;
  const top = h + 0.3;
  for (const b of scene.boxes) {
    const z0 = b.center[2] - b.size[2] / 2;
    const z1 = b.center[2] + b.size[2] / 2;
    if (z1 <= 0.05 || z0 >= top) continue;
    const c = Math.cos(b.yaw_rad);
    const s = Math.sin(b.yaw_rad);
    const rx = x - b.center[0];
    const ry = y - b.center[1];
    const lx = c * rx + s * ry;
    const ly = -s * rx + c * ry;
    const dx = Math.max(Math.abs(lx) - b.size[0] / 2, 0);
    const dy = Math.max(Math.abs(ly) - b.size[1] / 2, 0);
    best = Math.min(best, Math.hypot(dx, dy));
  }
  for (const cy of scene.cylinders) {
    if (cy.z_m[1] <= 0.05 || cy.z_m[0] >= top) continue;
    best = Math.min(best, Math.hypot(x - cy.center[0], y - cy.center[1]) - cy.radius_m);
  }
  return best;
}

test('every scene builds finite geometry with a closed route', () => {
  for (const [id, scene] of Object.entries(SCENES)) {
    assert.ok(scene.boxes.length > 20, `${id}: ${scene.boxes.length} boxes`);
    for (const b of scene.boxes) {
      assert.ok([...b.center, ...b.size, b.yaw_rad].every(Number.isFinite), `${id}: finite box`);
      assert.ok(b.size.every((v) => v > 0), `${id}: positive box size`);
    }
    for (const c of scene.cylinders) assert.ok(c.radius_m > 0 && c.z_m[1] > c.z_m[0], `${id}: cylinder`);
    assert.ok(scene.route.length >= 4, `${id}: route`);
    assert.ok(scene.platforms.every((p) => PLATFORMS[p]), `${id}: platforms`);
    JSON.parse(sceneJson(scene));
  }
});

test('every route keeps each of its platforms clear of obstacles', () => {
  for (const [id, scene] of Object.entries(SCENES)) {
    const route = scene.route.concat([scene.route[0]]);
    for (const p of scene.platforms) {
      const { sensor_height_m: h, radius_m: r } = PLATFORMS[p].options;
      for (let i = 0; i + 1 < route.length; i++) {
        const [a, b] = [route[i], route[i + 1]];
        const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
        for (let s = 0; s <= len; s += 0.25) {
          const x = a[0] + (b[0] - a[0]) * s / len;
          const y = a[1] + (b[1] - a[1]) * s / len;
          const c = clearance(scene, x, y, h);
          assert.ok(c > r + 0.4, `${id}/${p}: ${c.toFixed(2)} m from an obstacle at (${x.toFixed(1)}, ${y.toFixed(1)})`);
        }
      }
    }
  }
});

test('the autopilot completes each route on an ideal platform without touching anything', () => {
  for (const [id, scene] of Object.entries(SCENES)) {
    for (const p of scene.platforms) {
      const platform = PLATFORMS[p];
      const o = platform.options;
      const ap = new Autopilot(scene.route, { laps: 1, cruise: platform.cruise });
      let [x, y, yaw] = startOf(scene);
      let v = 0;
      let w = 0;
      let t = 0;
      let done = false;
      let closest = Infinity;
      for (; t < 900 && !done; t += 0.1) {
        const [vCmd, wCmd, finished] = ap.command([x, y, yaw, v, w], t);
        done = finished;
        for (let k = 0; k < 20; k++) {
          const dt = 0.005;
          const target = Math.max(-o.max_speed_m_s, Math.min(o.max_speed_m_s, vCmd));
          v += Math.max(-o.max_accel_m_s2 * dt, Math.min(o.max_accel_m_s2 * dt, target - v));
          w = Math.max(-o.max_yaw_rate_rad_s, Math.min(o.max_yaw_rate_rad_s, wCmd));
          yaw += w * dt;
          x += v * dt * Math.cos(yaw);
          y += v * dt * Math.sin(yaw);
        }
        closest = Math.min(closest, clearance(scene, x, y, o.sensor_height_m));
      }
      assert.ok(done, `${id}/${p}: the route did not finish in ${t.toFixed(0)} s`);
      const [sx, sy] = startOf(scene);
      assert.ok(Math.hypot(x - sx, y - sy) < 3, `${id}/${p}: stopped ${Math.hypot(x - sx, y - sy).toFixed(1)} m from the start`);
      assert.ok(closest > o.radius_m + 0.1, `${id}/${p}: came within ${closest.toFixed(2)} m of an obstacle`);
    }
  }
});

test('pose arithmetic: composition, inverse and the 4-DoF alignment', () => {
  const a = [1, 2, 3, ...[0.1, -0.2, 0.3, 0.927].map((v, _, q) => v / Math.hypot(...q))];
  const id = compose(a, inverse(a));
  for (let i = 0; i < 3; i++) assert.ok(Math.abs(id[i]) < 1e-12);
  assert.ok(Math.abs(Math.abs(id[6]) - 1) < 1e-12);
  // Points moved by a yaw and a translation are aligned back exactly.
  const T = yawPose(4, -2, 0.5, 0.7);
  const src = [[0, 0, 0], [5, 1, 0], [3, 7, 1], [-2, 4, 2]];
  const dst = src.map((p) => compose(T, [...p, 0, 0, 0, 1]).slice(0, 3));
  const S = align4(src, dst);
  for (let i = 0; i < 7; i++) assert.ok(Math.abs(S[i] - T[i]) < 1e-9, `${S} vs ${T}`);
});

// --- with the modules --------------------------------------------------------------------------

async function loadModules() {
  const code = fs.readFileSync(path.join(pkg, 'rne_lidar_sim.js'), 'utf8');
  const wasmBindgen = new Function(`${code}\nreturn wasm_bindgen;`)();
  wasmBindgen.initSync({ module: fs.readFileSync(path.join(pkg, 'rne_lidar_sim_bg.wasm')) });
  // Emscripten makes the object given to the factory the module itself: one each.
  const quiet = () => ({ print: () => {}, printErr: () => {} });
  return {
    LidarSim: wasmBindgen.LidarSim,
    odometry: await require(path.join(pkg, 'node/slam_web_node.js'))(quiet()),
    backend: await require(path.join(pkg, 'node/slam_backend_node.js'))(quiet()),
    odometryParams: JSON.parse(fs.readFileSync(path.join(pkg, 'params.json'), 'utf8')),
    backendParams: JSON.parse(fs.readFileSync(path.join(pkg, 'backend_params.json'), 'utf8')),
  };
}
let modules = null;
const getModules = () => (modules ||= loadModules());

/** One run as the page does it (place recognition off, the page's default). */
async function run({ scene: sceneId, platform: platformId, laps, seconds = Infinity, backend = true, seed = 1 }) {
  const m = await getModules();
  const scene = SCENES[sceneId];
  const platform = PLATFORMS[platformId];
  const start = startOf(scene);
  const sim = new m.LidarSim(sceneJson(scene), JSON.stringify({ ...platform.options, start, seed }));
  const pipeline = new Pipeline({
    sim, odometry: m.odometry, backend: backend ? m.backend : null, odometryParams: m.odometryParams,
    preset: platform.preset, backendParams: { ...m.backendParams, use_scan_context: false },
    start, sensorHeight: platform.options.sensor_height_m, fields: m.LidarSim.cloudFields(),
  });
  const autopilot = new Autopilot(scene.route, { laps: laps ?? scene.laps, cruise: platform.cruise });
  let collided = false;
  const poses = [];
  for (let f = 0; f * 0.1 < seconds; f++) {
    const [v, w, done] = autopilot.command(sim.state(), f * 0.1);
    if (done) break;
    const r = pipeline.step(v, w);
    collided ||= r.collided;
    for (const o of r.outputs) poses.push(...o.pose);
  }
  pipeline.odometry.free();
  pipeline.backend?.free();
  sim.free();
  return { errors: pipeline.errors(), collided, poses, warnings: pipeline.odometry.warnings };
}

const report = (name, r) => {
  const e = r.errors;
  const f = (v) => v.toFixed(3);
  console.log(`${name}: ${e.distance.toFixed(0)} m, odometry ATE ${f(e.odometry.ate)} final ${f(e.odometry.final)}, ` +
    `SLAM ATE ${f(e.slam.ate)} final ${f(e.slam.final)}, ${e.loops} loops`);
};

test('the same seed gives the same estimates', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const a = await run({ scene: 'office', platform: 'handheld', seconds: 8 });
  const b = await run({ scene: 'office', platform: 'handheld', seconds: 8 });
  assert.ok(a.poses.length > 7 * 50);
  assert.deepEqual(a.poses, b.poses);
});

test('office, handheld: RKO-LIO tracks a lap within centimetres', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const r = await run({ scene: 'office', platform: 'handheld', laps: full ? 2 : 1 });
  report('office/handheld', r);
  assert.ok(!r.collided);
  assert.ok(r.errors.distance > 100);
  assert.ok(r.errors.odometry.ate < 0.12, `odometry ATE ${r.errors.odometry.ate}`);
  assert.ok(r.errors.slam.ate < 0.15, `SLAM ATE ${r.errors.slam.ate}`);
});

test('campus, cart: the loop closure takes out the drift at the end of the lap', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const r = await run({ scene: 'campus', platform: 'cart' });
  report('campus/cart', r);
  assert.ok(!r.collided);
  assert.ok(r.errors.distance > 300);
  assert.ok(r.errors.loops >= 1, 'no loop closed');
  assert.ok(r.errors.odometry.ate < 1.0, `odometry ATE ${r.errors.odometry.ate}`);
  assert.ok(r.errors.slam.ate < r.errors.odometry.ate, 'the SLAM is not better than the odometry');
  assert.ok(r.errors.slam.final < 0.15 && r.errors.slam.final < r.errors.odometry.final / 3,
    `final error ${r.errors.slam.final} (odometry ${r.errors.odometry.final})`);
});

test('warehouse, wheeled: two laps through the aisles', { skip: (!haveModules && 'run build.sh --node first') || (!full && 'LIDAR_SIM_FULL=1') }, async () => {
  const r = await run({ scene: 'warehouse', platform: 'wheeled' });
  report('warehouse/wheeled', r);
  assert.ok(!r.collided);
  assert.ok(r.errors.odometry.ate < 0.1, `odometry ATE ${r.errors.odometry.ate}`);
  assert.ok(r.errors.slam.ate < 0.15, `SLAM ATE ${r.errors.slam.ate}`);
  assert.ok(r.errors.loops >= 3, `${r.errors.loops} loops`);
});
