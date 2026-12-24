// The built page's parts together: the WebAssembly module, the meshes and the texts.
// The simulation itself is tested in sim/ (cargo test).
//
//   web/legged_sim/build.sh && node --test web/legged_sim/legged_sim.test.mjs
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';
import vm from 'node:vm';
import { haveNumpy, serveCode, withEstimator } from '../bridge/testing.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const read = (file, ...how) => fs.readFileSync(path.join(here, file), ...how);
const { BridgeGait, readReply } = createRequire(import.meta.url)('./bridge.js');
const built = fs.existsSync(path.join(here, 'pkg/rne_legged_sim_bg.wasm'));

let api = null;
if (built) {
  api = vm.runInThisContext(`${read('pkg/rne_legged_sim.js', 'utf8')}\nwasm_bindgen`);
  api.initSync({ module: read('pkg/rne_legged_sim_bg.wasm') });
}

test('the module walks a course as the page runs it', { skip: !built }, () => {
  const about = JSON.parse(api.about());
  assert.deepEqual(about.courses.map((c) => c.name), ['flat', 'rough', 'slope', 'blocks', 'stairs']);
  const sim = new api.LeggedSim(JSON.stringify({ course: 'stairs', level: 4 }));
  const heights = sim.heights();
  assert.equal(heights.length % sim.columns(), 0);
  assert.ok(Math.abs(Math.max(...heights) - 0.2) < 1e-6);
  sim.walkCourse(0.7);
  let status;
  for (let i = 0; i < 6000 && !(status && status.finished_s); i += 1) {
    sim.step(5);
    status = JSON.parse(sim.status());
  }
  assert.ok(status.finished_s > 20 && status.finished_s < 26, `${status.finished_s} s`);
  assert.equal(status.phase, 'up');
  // Position and orientation of the body and four links of each leg.
  const poses = sim.poses();
  assert.equal(poses.length, 17 * 7);
  assert.ok(Math.abs(poses[0] - status.position_m[0]) < 1e-5);
  assert.throws(() => new api.LeggedSim('{"course":"moon"}'), /moon/);
});

/** Runs a program of web/bridge on a course, until `done(status)`: the last status, all frames sent, its name. */
async function walkOwn(url, options, speed, done) {
  const sim = new api.LeggedSim(JSON.stringify(options));
  const gait = new BridgeGait(url, WebSocket);
  const name = await gait.start(JSON.parse(sim.ownInfo()));
  sim.setOwn(true);
  sim.walkCourse(speed);
  let status = JSON.parse(sim.status());
  const estimates = [];
  while (!done(status)) {
    await gait.control(sim, status.time_s);
    sim.step(gait.steps);
    status = JSON.parse(sim.status());
    if (status.estimate) estimates.push(status.estimate[0] - status.measured[0]);
  }
  gait.close();
  return { status, name, steps: gait.steps, estimates };
}

test('trot_gait.py walks up and down stairs over the bridge', { skip: !built || !haveNumpy }, async () => {
  await withEstimator(['trot_gait.py', '--port', '0'], async (url) => {
    const run = await walkOwn(url, { course: 'stairs', level: 4 }, 0.5, (s) => s.finished_s !== null || s.phase !== 'up' || s.time_s > 40);
    assert.equal(run.name, 'trot_gait');
    assert.ok(run.status.finished_s > 28 && run.status.finished_s < 32, `${run.status.finished_s} s, ${run.status.phase}`);
    const rms = Math.sqrt(run.estimates.reduce((a, e) => a + e * e, 0) / run.estimates.length);
    assert.ok(run.estimates.length > 2500 && rms > 1e-4 && rms < 0.1, `speed estimate off by ${rms} m/s`);
  });
});

test('a program gets every sensor sample and commands the motors at its own rate', { skip: !built || !haveNumpy }, async () => {
  const body = `
r = self.start["robot"]
assert len(r["joints"]) == 12 and r["joints"][4] == "FR_thigh", r["joints"]
stamps, accel, gyro = f.imu_array()
assert len(stamps) == (0 if f.seq == 0 else 2) and (stamps[1:] - stamps[:-1] == 2000000).all(), stamps
assert set(f.info) == {"command", "resets", "q", "dq", "tau", "foot_force", "attitude", "arrays"}, f.info.keys()
if f.seq > 200:
    assert abs(sum(f.info["foot_force"]) - 9.81 * r["mass_kg"]) < 25, f.info["foot_force"]
    assert abs(accel[0][2] - 9.81) < 0.8, accel
return {"q": r["stand_q"], "kp": [100] * 12, "kd": 3, "velocity": (0.25, 0)}`;
  const code = serveCode(body);
  code[1] = code[1].replace('class E:', 'class E:\n    rate_hz = 250');
  await withEstimator(code, async (url) => {
    const { status, steps } = await walkOwn(url, { course: 'flat' }, 0.5, (s) => s.time_s > 1.5);
    assert.equal(steps, 2);
    assert.equal(status.phase, 'up');
    assert.deepEqual(status.estimate, [0.25, 0]);
    assert.ok(Math.abs(status.measured[0]) < 0.02);  // it stands, whatever it was asked
  });
});

test('a wrong answer or rate is refused with a reason', { skip: !built || !haveNumpy }, async () => {
  const run = (url) => walkOwn(url, { course: 'flat' }, 0.5, (s) => s.time_s > 1);
  await withEstimator(serveCode('return {"q": [0] * 11, "kp": 1, "kd": 1}'), (url) => assert.rejects(run(url), /q is not twelve/));
  await withEstimator(serveCode('return {"q": [0] * 12, "kp": 1000, "kd": 1}'), (url) => assert.rejects(run(url), /kp is not between 0 and 500/));
  const code = serveCode('return None');
  code[1] = code[1].replace('class E:', 'class E:\n    rate_hz = 60');
  await withEstimator(code, (url) => assert.rejects(run(url), /rate_hz is not one of 50, 100/));
  assert.throws(() => readReply({ seq: 1 }, 0), /answered frame 1, not 0/);
  assert.throws(() => readReply({ seq: 0, tau: 'x' }, 0), /tau is not a finite number or twelve/);
});

test('every mesh the page draws is there', { skip: !built }, () => {
  const names = new Set([...read('app.js', 'utf8').matchAll(/\['([a-z_]+)'(?:, (?:HALF|0), (?:HALF|0))?\]/g)].map((m) => m[1]));
  assert.deepEqual([...names].sort(), ['base', 'calf', 'calf_mirror', 'foot', 'hip', 'thigh', 'thigh_mirror']);
  for (const name of names) assert.equal(read(`pkg/models/${name}.glb`).subarray(0, 4).toString(), 'glTF');
});

test('every text is in Japanese too', () => {
  const app = read('app.js', 'utf8');
  const table = (name) => vm.runInNewContext(`(${app.match(new RegExp(`const ${name} = (\\{[\\s\\S]*?\\n\\});`))[1]})`);
  const [ja, en] = [table('JA'), table('EN')];
  const inPage = [...read('index.html', 'utf8').matchAll(/data-i18n="([^"]+)"/g)].map((m) => m[1]);
  assert.ok(inPage.length > 40);
  for (const key of [...inPage, ...Object.keys(en)]) assert.ok(ja[key], `no Japanese for ${key}`);
});
