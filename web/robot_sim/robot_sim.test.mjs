// The page's side of your own navigation (bridge.js) and the evaluation (bench.js), against real Python programs over a WebSocket.
// The simulation itself is tested in sim/ (cargo test).
//
//   web/robot_sim/build.sh && node --test web/robot_sim/robot_sim.test.mjs
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';
import vm from 'node:vm';
import { haveNumpy, serveCode, withEstimator } from '../bridge/testing.mjs';

const require = createRequire(import.meta.url);
const here = path.dirname(fileURLToPath(import.meta.url));
const { BridgeNavigation, readReply } = require('./bridge.js');
const bench = require('./bench.js');
const wasm = path.join(here, 'pkg/rne_robot_sim_bg.wasm');
const built = fs.existsSync(wasm);

let api = null;
function newSim() {
  if (api) return new api.RobotSim('{}');
  api = vm.runInThisContext(`${fs.readFileSync(path.join(here, 'pkg/rne_robot_sim.js'), 'utf8')}\nwasm_bindgen`);
  api.initSync({ module: fs.readFileSync(wasm) });
  return new api.RobotSim('{}');
}

/** Runs `sim` with `nav` as worker.js does, until the drive ends or `limitS` have passed. */
async function drive(sim, nav, limitS) {
  let status = null;
  for (let i = 0; i < limitS * 10; i++) {
    sim.step(sim.stepsToFrame());
    sim.ownReply(JSON.stringify(await nav.step(sim.ownFrame(), sim.timeS())));
    status = JSON.parse(sim.status());
    if (status.trial && status.trial.outcome !== 'driving') break;
  }
  return status;
}

test('Python reads what the robot knows, and its answer drives the base', { skip: !built && 'run build.sh first' }, async () => {
  const code = `
import json, math
assert self.start["sim"] == "robot_sim" and self.start["base"]["max_speed_m_s"] == 0.5, self.start
assert "truth" not in json.dumps(self.start) + json.dumps(f.info)
scan = f.array("scan")
assert scan.shape == (720,) and 0.12 <= scan.min() < 3, scan
if f.seq == 0:
    m = f.array("map")
    assert m.dtype == "int8" and set(m.ravel().tolist()) <= {-1, 0, 100} and (m == 100).sum() > 50
assert (f.array("depth") is not None) == (f.seq % 2 == 1), f.seq
if f.seq == 1:
    d = f.array("depth")
    assert d.shape == (40, 64, 3) and abs(d[39, 32, 2]) < 0.03, d[39, 32]   # the floor, at height 0
assert f.info["task"] == "goto" and abs(f.info["goal"][0] - 1.0) < 1e-9, f.info
assert f.stamp_ns == (f.seq + 1) * 100_000_000
done = f.info["odometry"][0] > 0.5
return {"command": (0.4, 0), "status": "done" if done else "driving", "path": [[0, 0], f.info["goal"]]}`;
  await withEstimator(serveCode(code), async (url) => {
    const sim = newSim();
    const nav = new BridgeNavigation(url, WebSocket);
    assert.equal(await nav.start(JSON.parse(sim.ownInfo())), 'test');
    sim.useOwn(true);
    // A metre ahead of the start, (1.4, 1.2) at 0.3 rad.
    sim.goTo(1.4 + Math.cos(0.3), 1.2 + Math.sin(0.3));
    const { trial, truth, path: line } = await drive(sim, nav, 5);
    assert.equal(trial.outcome, 'done');
    assert.ok(trial.own && Math.abs(trial.error_m - 0.5) < 0.1, JSON.stringify(trial));
    assert.ok(truth[0] > 1.8);
    assert.equal(line.length, 4);
    nav.close();
  });
});

test('a navigation that fails, or is not there, says so', async () => {
  await withEstimator(serveCode('raise RuntimeError("lost my way")'), async (url) => {
    const nav = new BridgeNavigation(url, WebSocket);
    await nav.start({ sim: 'robot_sim' });
    const info = Buffer.from('{"arrays": []}');
    const frame = new Uint8Array([info.length, 0, 0, 0, ...info]);
    await assert.rejects(nav.step(frame, 0.1), /the navigation failed: RuntimeError: lost my way/);
  });
  await assert.rejects(new BridgeNavigation('ws://127.0.0.1:9', WebSocket).start({}), /cannot connect to the navigation/);
});

test('answers that cannot be used are refused', () => {
  assert.deepEqual(readReply({ seq: 3, command: [0.1, 0], pose: null, other: 1 }, 3), { command: [0.1, 0] });
  assert.throws(() => readReply({ seq: 2 }, 3), /answered frame 2, not 3/);
  assert.throws(() => readReply({ seq: 3, command: [1] }, 3), /command is not two finite numbers/);
  assert.throws(() => readReply({ seq: 3, path: [[1, 2, 3]] }, 3), /path is not a list of points/);
  assert.throws(() => readReply({ seq: 3, status: 1 }, 3), /status is not a string/);
});

test('the example navigation reaches the bedroom through two doorways, then explores the rest', {
  skip: (!built && 'run build.sh first') || (!haveNumpy && 'needs python3 with numpy'),
}, async () => {
  await withEstimator(['dwa_nav.py', '--port', '0'], async (url) => {
    const sim = newSim();
    const nav = new BridgeNavigation(url, WebSocket);
    await nav.start(JSON.parse(sim.ownInfo()));
    sim.useOwn(true);
    sim.goTo(8.0, 2.5);
    const { trial } = await drive(sim, nav, 90);
    console.log(`# dwa_nav.py: ${JSON.stringify(trial)}`);
    assert.equal(trial.outcome, 'done');
    assert.ok(trial.error_m < 0.25 && trial.bumps === 0, JSON.stringify(trial));
    sim.explore();
    const s = await drive(sim, nav, 200);
    const mapped = sim.map().reduce((n, c) => n + (c === 1 || c === 4), 0) * 0.05 * 0.05;
    console.log(`# explored ${mapped.toFixed(1)} m2: ${JSON.stringify(s.trial)}`);
    assert.equal(s.nav, 'explored');
    assert.ok(mapped > 55 && s.trial.bumps === 0, `${mapped} m2, ${s.trial.bumps} bumps`);
    nav.close();
  });
});

test('the evaluation scores a drive by the truth, and survives a navigation that fails', { skip: !built && 'run build.sh first' }, async () => {
  newSim();
  const task = bench.TASKS.find((x) => x.name === 'behind');
  const go = (code, limitS = 3) => withEstimator(serveCode(code), (url) => bench.run({
    RobotSim: api.RobotSim, WebSocketImpl: WebSocket, url, item: { task: { ...task, limitS }, seed: 1, own: true },
  }));
  const rne = await bench.run({ RobotSim: api.RobotSim, item: { task, seed: 1, own: false } });
  assert.ok(rne.success && rne.outcome === 'done' && rne.error_m < 0.25 && rne.time_s < 20, JSON.stringify(rne));
  // Saying "done" where it stands is no success.
  const liar = await go('return {"status": "done"} if f.info["task"] == "goto" else None');
  assert.equal(liar.outcome, 'done');
  assert.ok(!liar.success && liar.error_m > 2, JSON.stringify(liar));
  const slow = await go('return None');
  assert.ok(slow.outcome === 'timeout' && !slow.success && Math.abs(slow.time_s - 3) < 0.11, JSON.stringify(slow));
  // The same drive with someone touched on the way is no success. (Contacts: sim/tests/robot_sim.rs.)
  class Touching {
    constructor(options) {
      const sim = new api.RobotSim(options);
      return new Proxy(sim, { get: (o, k) => (k !== 'status' ? o[k].bind(o) : () => {
        const status = JSON.parse(o.status());
        if (status.trial) status.trial.person_bumps = 1;
        return JSON.stringify(status);
      }) });
    }
  }
  const touched = await bench.run({ RobotSim: Touching, item: { task, seed: 1, own: false } });
  assert.ok(touched.outcome === 'done' && !touched.success && touched.time_s === rne.time_s, JSON.stringify(touched));
  assert.match(bench.markdown([touched]), /touched a person/);
  const broken = await go('return None if f.seq < 20 else [][0]');
  assert.ok(broken.outcome === 'error' && /IndexError/.test(broken.reason) && broken.time_s > 0.5, JSON.stringify(broken));

  const results = [rne, liar, slow, broken];
  assert.deepEqual(bench.summarize(results, 'rne'), { runs: 1, successes: 1, time_s: rne.time_s, distance_m: rne.distance_m, bumps: 0, person_bumps: 0 });
  assert.deepEqual(bench.summarize(results, 'own', 'behind'), { runs: 3, successes: 0, time_s: null, distance_m: null, bumps: 0, person_bumps: 0 });
  assert.match(bench.markdown(results), /\| behind \| 0\/3 · – · – · 0 \| 1\/1 · [\d.]+ s · [\d.]+ m · 0 \|/);
  await assert.rejects(bench.run({
    RobotSim: api.RobotSim, WebSocketImpl: WebSocket, url: 'ws://127.0.0.1:9', item: { task, seed: 1, own: true },
  }), /cannot connect to the navigation/);
});

test('RNE\'s planners succeed in every task of the evaluation without people, from the command line', { skip: !built && 'run build.sh first' }, () => {
  const alone = bench.TASKS.filter((x) => !x.people).map((x) => x.name);
  const r = spawnSync('node', [path.join(here, 'bench/run.mjs'), '--seeds', '1', '--only', alone.join(',')], { encoding: 'utf8' });
  assert.equal(r.status, 0, r.stderr);
  console.log(`# ${r.stdout.trim().replaceAll('\n', '\n# ')}`);
  assert.match(r.stdout, new RegExp(`\\*\\*All\\*\\* \\| ${alone.length}/${alone.length} · .* · 0 \\|`));
  const bad = spawnSync('node', [path.join(here, 'bench/run.mjs'), '--only', 'garage'], { encoding: 'utf8' });
  assert.ok(bad.status === 2 && /no task "garage"/.test(bad.stderr), bad.stderr);
});
