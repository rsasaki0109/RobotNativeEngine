// The built page's parts together: the WebAssembly module, the meshes and the texts.
// The simulation itself is tested in sim/ (cargo test).
//
//   web/legged_sim/build.sh && node --test web/legged_sim/legged_sim.test.mjs
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import os from 'node:os';
import path from 'node:path';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';
import vm from 'node:vm';
import { haveNumpy, serveCode, withEstimator } from '../bridge/testing.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const read = (file, ...how) => fs.readFileSync(path.join(here, file), ...how);
const { BridgeProgram, readReply } = createRequire(import.meta.url)('./bridge.js');
const bench = createRequire(import.meta.url)('./bench.js');
const built = fs.existsSync(path.join(here, 'pkg/rne_legged_sim_bg.wasm'));

let api = null;
if (built) {
  api = vm.runInThisContext(`${read('pkg/rne_legged_sim.js', 'utf8')}\nwasm_bindgen`);
  api.initSync({ module: read('pkg/rne_legged_sim_bg.wasm') });
}

test('the module walks a course as the page runs it', { skip: !built }, () => {
  const about = JSON.parse(api.about());
  assert.deepEqual(about.courses.map((c) => c.name), ['flat', 'rough', 'slope', 'blocks', 'stairs', 'house', 'field']);
  assert.deepEqual(about.courses.map((c) => c.goal_m !== null), [false, false, false, false, false, true, true]);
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

test('the page is a module without mistakes that show when it is loaded', () => {
  // As .mjs: `node --check` lets a name declared twice in app.js pass.
  const copy = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'legged_sim-')), 'app.mjs');
  fs.writeFileSync(copy, read('app.js'));
  const { status, stderr } = spawnSync(process.execPath, ['--check', copy], { encoding: 'utf8' });
  fs.rmSync(path.dirname(copy), { recursive: true });
  assert.equal(status, 0, stderr);
});

test('the module shows the page what navigation sees and plans', { skip: !built }, () => {
  const about = JSON.parse(api.about());
  const goal = about.courses.find((c) => c.name === 'house').goal_m;
  const sim = new api.LeggedSim(JSON.stringify({ course: 'house', level: 6 }));
  assert.ok(Math.abs(Math.max(...sim.heights()) - about.wall_m) < 1e-6);
  assert.ok(sim.goTo(...goal, 0.5));
  sim.step(2500);
  const { nav } = JSON.parse(sim.status());
  assert.equal(nav.state, 'walking');
  assert.ok(Math.hypot(nav.goal[0] - goal[0], nav.goal[1] - goal[1]) < 1e-9);
  assert.ok(nav.error_m < 0.3);
  const origin = sim.navOrigin();
  assert.ok(Math.abs(origin[0] - about.start_x_m) < 0.05 && Math.abs(origin[1]) < 0.05);
  const map = sim.navMap();
  const [columns, rows] = about.map.cells;
  assert.equal(map.length, columns * rows);
  // The floor below the robot, and a wall of the first room.
  const at = (x, y) => {
    const span = [-2, -1, 0, 1, 2];
    const [c, r] = [Math.floor((x - origin[0]) / about.map.cell_m) + columns / 2, Math.floor((y - origin[1]) / about.map.cell_m) + rows / 2];
    return span.flatMap((i) => span.map((k) => map[(r + i) * columns + c + k]));
  };
  assert.ok(at(-7.5, 2).every((byte) => Math.abs(byte - 100) < 4), `${at(-7.5, 2)}`);
  assert.ok(at(-7.5, 3.7).includes(255));
  assert.ok(sim.navPath().length >= 4);
  assert.ok(sim.navPoints().length > 3000);
  const flat = new api.LeggedSim('{}');
  assert.equal(flat.navMap().length + flat.navPath().length + flat.navPoints().length + flat.navOrigin().length, 0);
  assert.equal(JSON.parse(flat.status()).nav, null);
});

/** Runs a program of web/bridge on a course, until `done(status)`: the last status, all frames sent, its name. */
async function walkOwn(url, options, speed, done) {
  const sim = new api.LeggedSim(JSON.stringify(options));
  const gait = new BridgeProgram(url, WebSocket);
  const name = await gait.start(JSON.parse(sim.ownInfo()));
  gait.take(sim);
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

test('with the arm the module fetches a thing, and shows the page the arm, the things and what the camera sees', { skip: !built }, () => {
  const sim = new api.LeggedSim(JSON.stringify({ course: 'house', arm: true }));
  sim.step(500);
  const things = JSON.parse(sim.things());
  assert.deepEqual(things.map((thing) => thing.name), ['can', 'carton', 'block', 'jar']);
  assert.equal(sim.poses().length, (17 + 8) * 7);
  const at = (i) => [...sim.thingPoses().slice(i * 7, i * 7 + 3)];
  const near = things.map((_, i) => i).reduce((a, b) => (at(a)[0] < at(b)[0] ? a : b));
  const from = JSON.parse(sim.status()).position_m;
  assert.ok(sim.fetch(at(near)[0], at(near)[1], 0.5));
  let seen = 0;
  let status;
  do {
    sim.step(100);
    status = JSON.parse(sim.status());
    seen = Math.max(seen, sim.handPoints().length);
  } while (!status.arm.fetch.outcome && status.time_s < 120);
  assert.equal(status.arm.fetch.outcome, 'brought');
  assert.equal(status.arm.fetch.brought[0], near);
  assert.ok(Math.hypot(at(near)[0] - from[0], at(near)[1] - from[1]) < 0.7);
  assert.ok(seen > 1000 && sim.handPoints().length === 0);
  sim.free();
  const plain = new api.LeggedSim(JSON.stringify({ course: 'house' }));
  assert.equal(plain.poses().length, 17 * 7);
  assert.equal(plain.things(), '[]');
  assert.equal(JSON.parse(plain.status()).arm, null);
  plain.free();
});

const fetchTask = (name) => bench.FETCH_TASKS.find((x) => x.name === name);

test('fetch_nav.py fetches a thing over the bridge', { skip: !built || !haveNumpy }, async () => {
  await withEstimator(['fetch_nav.py', '--port', '0'], async (url) => {
    const notes = new Set();
    const own = (name, tick) => evaluate({ task: fetchTask(name), own: true }, { url, WebSocketImpl: WebSocket, tick });
    const run = await own('block', (s) => { if (s.arm.fetch) notes.add(s.arm.fetch.note); return true; });
    assert.ok(run.success && run.outcome === 'finished' && run.name === 'fetch_nav' && run.goal_error_m < 0.2, JSON.stringify(run));
    assert.ok(notes.has('bringing it') && notes.has('taking it: 4 x 4 x 4 cm'), [...notes].join('; '));
    const table = await own('table-jar', (s) => { if (s.arm.fetch) notes.add(s.arm.fetch.note); return true; });
    assert.ok(table.success && table.goal_error_m < 0.2 && notes.has('going round the table'), JSON.stringify([table, ...notes]));
    const nothing = await own('nothing');
    assert.deepEqual([nothing.success, nothing.outcome, nothing.reason], [true, 'gave_up', 'nothing to take there']);
  });
});

test('a program that fetches gets the camera and the arm, and moves it', { skip: !built || !haveNumpy }, async () => {
  const body = `
import numpy as np
about, arm, depth = self.start["arm"], f.info["arm"], f.array("depth")
camera = about["camera"]
assert set(arm) == {"q", "hand", "sent", "gap_m", "moving", "reachable", "depth_row"}, arm.keys()
assert (depth is None) == (arm["depth_row"] is None)
if f.info["task"] != "fetch":
    assert depth is None and "to" not in f.info
    return None
assert np.allclose(f.info["to"], [0.43, 0], atol=0.1), f.info["to"]
self.n = getattr(self, "n", 0) + 1
if depth is not None:
    assert depth.shape == (camera["height"], camera["width"], 3) and 0 <= arm["depth_row"] < 50
    assert np.isfinite(depth).any() or self.n > 18, "it sees nothing"  # folded, it does not
    self.pictures = getattr(self, "pictures", 0) + 1
if self.n <= 15: return {"hand": [0.45, 0.1, -0.1], "closing": 0.3, "gripper": "open", "note": "there"}
if self.n == 16:
    assert abs(np.array(arm["hand"]) - [0.45, 0.1, -0.1]).max() < 0.02 and arm["gap_m"] > 0.07, arm
    assert arm["reachable"] and not arm["moving"] and self.pictures in (7, 8), (arm, self.pictures)
    return {"hand": [2, 0, 0], "gripper": "close"}
if self.n <= 30:
    assert self.n != 18 or not arm["reachable"]
    return {"arm": about["stowed"]} if self.n > 18 else {}
assert abs(np.array(arm["q"]) - about["stowed"]).max() < 0.05 and arm["gap_m"] < 0.01, arm
return {"status": "done"}`;
  const code = serveCode(body);
  code[1] = code[1].replace('class E:', 'class E:\n    tasks = ("goto", "fetch")');
  await withEstimator(code, async (url) => {
    // It says it is done, and the thing still lies where it was.
    const run = await evaluate({ task: fetchTask('jar'), own: true }, { url, WebSocketImpl: WebSocket });
    assert.deepEqual([run.outcome, run.reason, run.success], ['elsewhere', '', false], JSON.stringify(run));
  });
  code[1] = code[1].replace('"goto", "fetch"', '"goto",');
  await withEstimator(code, (url) => assert.rejects(evaluate({ task: fetchTask('jar'), own: true }, { url, WebSocketImpl: WebSocket }), /does not take the task "fetch"/));
  assert.throws(() => readReply({ seq: 0, hand: [1, 2, 3] }, 0, 'navigation'), /has hand, but its tasks have no "fetch"/);
  assert.throws(() => readReply({ seq: 0, gripper: 'half' }, 0, 'navigation', true), /gripper is not one of open, close/);
  assert.equal(readReply({ seq: 0, note: 'x' }, 0, 'navigation', true).note, 'x');
});

test('lidar_nav.py finds the way out of a pocket between furniture', { skip: !haveNumpy }, () => {
  const code = `
import sys
sys.path.insert(0, sys.argv[1])
import numpy as np
from lidar_nav import LidarNavigation
walls = np.zeros((40, 40), bool)
walls[11:20, 11:20] = True
walls[14:17, 14:17] = False  # the pocket, and the robot in it
def way(shut):
    return LidarNavigation.way(None, np.ones(shut.shape), shut, np.array([[30.0, 30.0], [60.0, 60.0]]))
out = way(walls)
assert out is not None and not walls[tuple((out // 2).astype(int).T)].any() and (out[-1] == 60).all(), out
walls[4:27, 4:27] = True  # too far to get out of
walls[14:17, 14:17] = False
assert way(walls) is None`;
  const run = spawnSync('python3', ['-c', code, fileURLToPath(new URL('../bridge', import.meta.url))], { encoding: 'utf8' });
  assert.equal(run.status, 0, run.stderr);
});

test('lidar_nav.py finds its place by the slopes of the ground, and closes steep ones', { skip: !haveNumpy }, () => {
  const code = `
import sys
sys.path.insert(0, sys.argv[1])
import numpy as np
from lidar_nav import CELL_M, CELLS, STEEPEST, Ground, move, slopes_of
def height(x, y):
    return 0.15 * np.sin(1.3 * x) + 0.12 * np.sin(1.7 * y + x) + 0.1 * np.sin(0.6 * y * y / 4 + 0.7 * x)
ground = Ground()
y, x = ((np.arange(n) + 0.5 - n / 2) * CELL_M for n in CELLS)
x, y = np.meshgrid(x, y)
ground.height, near = height(x, y), np.hypot(x, y) < 8
ground.count[near], ground.certain[near] = 10, 1e5
rng = np.random.default_rng(1)
pose = np.array([1.0, 0.5, 0.4])
own = rng.uniform(-3, 3, (6000, 2))
on_map = move(pose, own)
z = height(*on_map.T) - 0.3 + rng.normal(0, 0.01, len(own))  # the odometry's height is off by 0.3 m
def off(at):
    return np.abs(at - pose).max()
guess = pose + [0.04, -0.03, 0.01]
lift = 0.3
for _ in range(30):  # a part of the way with each frame
    moved = ground.lay(np.column_stack([move(guess, own), z]), guess, lift)
    guess, lift = guess + moved[3:], lift + moved[0]
assert off(guess) < 0.01, guess
found, lift, known, bad, here = ground.find(np.column_stack([own, z]), pose + [0.9, -0.7, 0.03])
assert off(found) < 0.02 and abs(lift - 0.3) < 0.01 and known > 0.9 and bad < 0.5 * here, (found, lift, known, bad, here)
# A bank of 30 degrees, and one of 10; the first is closed also where its middle is not seen.
bank = np.clip(x, 0, 2) * np.tan(np.radians(30)) + np.clip(-x, 0, 2) * np.tan(np.radians(10))
count = np.where((x > 0.5) & (x < 1.5), 0, 10)
steep = slopes_of(bank, np.full(CELLS, 1e5), count) > STEEPEST
row = CELLS[0] // 2
assert steep[row, (x[row] > 0.3) & (x[row] < 1.7)].all() and not steep[row, x[row] < -0.3].any()`;
  const run = spawnSync('python3', ['-c', code, fileURLToPath(new URL('../bridge', import.meta.url))], { encoding: 'utf8' });
  assert.equal(run.status, 0, run.stderr);
});

test('lidar_nav.py crosses the field', { skip: !built || !haveNumpy }, async () => {
  await withEstimator(['lidar_nav.py', '--port', '0'], async (url) => {
    const run = await evaluate({ task: bench.NAV_TASKS.find((task) => task.name === 'field-20'), own: true }, { url, WebSocketImpl: WebSocket });
    assert.ok(run.success && run.position_error_m < 0.1, JSON.stringify(run));
  });
});

test('fetch_nav.py tidies up over the bridge', { skip: !built || !haveNumpy }, async () => {
  await withEstimator(['fetch_nav.py', '--port', '0'], async (url) => {
    // The two nearest will do.
    const start = Date.now();
    const seen = [];
    const run = await evaluate({ task: bench.TIDY_TASKS[0], own: true }, { url, WebSocketImpl: WebSocket, tick: (s) => {
      if (s.tidy) seen.push(s.tidy);
      return !s.tidy || s.tidy.jobs.filter((job) => job.outcome).length < 2;
    } });
    assert.equal(run, null);
    const { jobs } = seen.at(-1);
    const done = jobs.filter((job) => job.outcome === 'brought');
    assert.ok(done.length === 2 && done.every((job) => job.brought[1] < 0.15 && job.attempts === 1), JSON.stringify(jobs));
    assert.ok(Date.now() - start < 120e3);
  });
});

test('the evaluation of tidying up counts what stands in the row', { skip: !built }, async () => {
  const run = await evaluate({ task: bench.TIDY_TASKS[0] });
  assert.ok(run.success && run.things === 4 && run.things_stand === 4 && run.goal_error_m < 0.15 && run.reason === '', JSON.stringify(run));
  assert.match(bench.markdown([run]), /\| tidy \| 1\/1 · [\d.]+ s · 0\.\d+ m · 0\.\d+ m · 4\/4 things \|/);
  assert.deepEqual(bench.optionsOf({ task: bench.TIDY_TASKS[0], seed: 1 }).arm, true);
});

test('the evaluation of fetching goes by the truth', { skip: !built }, async () => {
  const run = await evaluate({ task: fetchTask('block') });
  assert.ok(run.success && run.goal_error_m < 0.2 && run.time_s < 40, JSON.stringify(run));
  assert.deepEqual(await evaluate({ task: fetchTask('block') }), run);
  assert.deepEqual([bench.optionsOf({ task: fetchTask('block'), seed: 1 }).tables, bench.optionsOf({ task: fetchTask('table-jar'), seed: 1 }).tables], [false, true]);
  let highest = 0;
  const table = await evaluate({ task: fetchTask('table-jar') }, { onSim: (sim) => { highest = sim.thingPoses()[7 * 3 + 2]; } });
  assert.ok(table.success && table.goal_error_m < 0.2 && highest > 0.28, JSON.stringify([table, highest]));
  const nothing = await evaluate({ task: fetchTask('nothing') });
  assert.deepEqual([nothing.success, nothing.reason, nothing.goal_error_m], [true, 'not_found', null]);
  assert.match(bench.markdown([run, nothing]), /\| block \| 1\/1 · [\d.]+ s · 0\.\d+ m · 0\.\d+ m \|/);
});

test('trot_gait.py walks up and down stairs over the bridge', { skip: !built || !haveNumpy }, async () => {
  await withEstimator(['trot_gait.py', '--port', '0'], async (url) => {
    const run = await walkOwn(url, { course: 'stairs', level: 4 }, 0.5, (s) => s.finished_s !== null || s.phase !== 'up' || s.time_s > 40);
    assert.equal(run.name, 'trot_gait');
    assert.ok(run.status.finished_s > 28 && run.status.finished_s < 32, `${run.status.finished_s} s, ${run.status.phase}`);
    const rms = Math.sqrt(run.estimates.reduce((a, e) => a + e * e, 0) / run.estimates.length);
    assert.ok(run.estimates.length > 2500 && rms > 1e-4 && rms < 0.1, `speed estimate off by ${rms} m/s`);
    // Steps of 10 cm it climbs only when it is shown the ground.
    const steps = (blind) => evaluate({ task: task('steps-10'), own: true, blind }, { url, WebSocketImpl: WebSocket });
    const [seen, felt] = [await steps(false), await steps(true)];
    assert.ok(seen.success, JSON.stringify(seen));
    assert.ok(!felt.success, JSON.stringify(felt));
  });
});

test('a program gets every sensor sample and commands the motors at its own rate', { skip: !built || !haveNumpy }, async () => {
  const body = `
r = self.start["robot"]
assert len(r["joints"]) == 12 and r["joints"][4] == "FR_thigh", r["joints"]
stamps, accel, gyro = f.imu_array()
assert len(stamps) == (0 if f.seq == 0 else 2) and (stamps[1:] - stamps[:-1] == 2000000).all(), stamps
assert set(f.info) == {"command", "resets", "getting_up", "q", "dq", "tau", "foot_force", "attitude", "arrays"}, f.info.keys()
ground, about = f.array("ground"), self.start["ground"]
assert (ground is not None) == (f.seq % 13 == 0), f.seq  # 0.05 s at 250 Hz
if ground is not None:
    import numpy as np
    assert ground.shape == tuple(about["shape"]), ground.shape
    # It stands where it started, and the LiDAR does not see what is below it.
    x = about["first"][0] + about["cell_m"] * np.arange(len(ground))
    assert np.isnan(ground[abs(x) < 0.3]).all()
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

test('lidar_nav.py finds its way upstairs over the bridge', { skip: !built || !haveNumpy }, async () => {
  await withEstimator(['lidar_nav.py', '--port', '0'], async (url) => {
    const run = await evaluate({ task: navTask('up-6'), own: true }, { url, WebSocketImpl: WebSocket });
    assert.ok(run.success && run.outcome === 'finished' && run.name === 'lidar_nav', JSON.stringify(run));
    // With this seed someone is in its way, and without telling people apart it finds none.
    const among = await evaluate({ task: navTask('people-hall'), seed: 3, own: true }, { url, WebSocketImpl: WebSocket });
    assert.ok(among.success && among.person_bumps === 0, JSON.stringify(among));
    assert.ok(run.time_s < 50 && run.goal_error_m < 0.5 && run.position_error_m > 0.001 && run.position_error_m < 0.04, JSON.stringify(run));
    await assert.rejects(evaluate({ task: task('fast'), own: true }, { url, WebSocketImpl: WebSocket }), /is a navigation, and these tasks are for a gait/);
    await assert.rejects(walkOwn(url, { course: 'flat' }, 0.5, () => true), /only the house and the field/);
  });
});

test('a navigation gets the sensors, the odometry and the goal, and never the truth', { skip: !built || !haveNumpy }, async () => {
  const body = `
import numpy as np
odometry, points = f.array("odometry"), f.array("points")
stamps, accel, gyro = f.imu_array()
assert set(f.info) == {"task", "task_id", "goal", "later", "speed", "command", "resets", "arrays"}, f.info.keys()
assert len(stamps) == len(odometry) == 50 and stamps[-1] == f.stamp_ns, (len(stamps), f.stamp_ns)
assert f.array("q").shape == f.array("dq").shape == (50, 12) and f.array("foot_force").shape == (50, 4)
assert abs(f.array("q")[0] - self.start["robot"]["stand_q"]).max() < 0.3, f.array("q")[0]
lidar = self.start["lidar"]
assert 0.4 < len(points) / (0.1 * lidar["shots_per_s"]) < 1.01, len(points)
nearest = np.linalg.norm(points[:, :3] - lidar["position"], axis=1).min()
assert 0.45 < nearest < 1.2, nearest  # the floor, from 0.47 m above it
assert f.seq or abs(odometry[0, :2]).max() < 0.05 and abs(odometry[0, 2] - 0.3) < 0.06, odometry[0]
if f.info["task"] != "goto": return None
assert abs(np.array(f.info["goal"]) - [15.8, 2.4]).max() < 1.2, f.info["goal"]
return {"status": "failed", "reason": "too far", "path": [[0, 0], [1, 1]], "pose": odometry[-1, :3] * [1, 1, 0]}`;
  const code = serveCode(body);
  code[1] = code[1].replace('class E:', 'class E:\n    tasks = ("goto",)');
  await withEstimator(code, async (url) => {
    const run = await evaluate({ task: { ...navTask('up-6'), goals: [[8.3, 2.4]] }, own: true }, { url, WebSocketImpl: WebSocket });
    assert.deepEqual([run.outcome, run.reason, run.success], ['gave_up', 'too far', false], JSON.stringify(run));
  });
  code[1] = code[1].replace('("goto",)', '("pick",)');
  await withEstimator(code, (url) => assert.rejects(evaluate({ task: navTask('up-6'), own: true }, { url, WebSocketImpl: WebSocket }), /none of the tasks here/));
  assert.throws(() => readReply({ seq: 0, command: [1, 2] }, 0, 'navigation'), /command is not three finite numbers/);
  assert.throws(() => readReply({ seq: 0, status: 'x' }, 0, 'navigation'), /status is not one of driving, done, failed/);
});

test('the evaluation of a navigation goes by the truth', { skip: !built || !haveNumpy }, async () => {
  const there = await evaluate({ task: navTask('hall') });
  assert.ok(there.success && there.goal_error_m < 0.5 && there.position_error_m < 0.04, JSON.stringify(there));
  const code = serveCode('return {"status": "done"}');
  code[1] = code[1].replace('class E:', 'class E:\n    tasks = ("goto",)');
  await withEstimator(code, async (url) => {
    const own = (name) => evaluate({ task: navTask(name), own: true }, { url, WebSocketImpl: WebSocket });
    const [elsewhere, wrong] = [await own('hall'), await own('nowhere')];
    assert.deepEqual([elsewhere.success, elsewhere.outcome, elsewhere.position_error_m], [false, 'elsewhere', null]);
    assert.ok(!wrong.success, JSON.stringify(wrong));
    const table = bench.markdown([there, elsewhere]);
    assert.match(table, /\| hall \| 0\/1 · – · – · – \| 1\/1 · [\d.]+ s · 0\.\d+ m · 0\.\d+ m \|/);
    assert.match(table, /- test, hall, seed 1: elsewhere after/);
  });
});

test('a round goes on after falls, and past a place without a way', { skip: !built }, async () => {
  const pushed = await evaluate({ task: navTask('pushed-round') });
  assert.ok(pushed.success && pushed.outcome === 'finished' && pushed.falls >= 1 && pushed.placed === 0, JSON.stringify(pushed));
  assert.ok(pushed.goal_error_m < 0.5 && pushed.position_error_m < 0.3);
  const task = { ...navTask('round'), goals: [[1.7, -0.2], [-6.5, 2.5]] };
  const stops = [];
  const run = await evaluate({ task }, { tick: (s) => { if (s.round) stops.push(s.round.stops); return true; } });
  assert.deepEqual([run.success, run.outcome, run.reason], [false, 'gave_up', '1: no_way']);
  assert.deepEqual(stops.at(-1).map((stop) => stop.outcome), ['no_way', 'arrived']);
});

test('lidar_nav.py finds itself again after it was pushed over', { skip: !built || !haveNumpy }, async () => {
  await withEstimator(['lidar_nav.py', '--port', '0'], async (url) => {
    const run = await evaluate({ task: navTask('pushed-round'), own: true }, { url, WebSocketImpl: WebSocket });
    assert.ok(run.success && run.falls >= 1 && run.position_error_m < 0.06, JSON.stringify(run));
  });
});

test('it crosses a field without walls', { skip: !built }, async () => {
  const run = await evaluate({ task: navTask('field-14') });
  assert.ok(run.success && run.falls === 0 && run.goal_error_m < 0.5 && run.position_error_m < 0.2, JSON.stringify(run));
});

test('people walk around in the house, and touching one fails a run', { skip: !built }, async () => {
  const run = await evaluate({ task: navTask('people-hall') });
  assert.ok(run.success && run.person_bumps === 0, JSON.stringify(run));
  const seen = [];
  await evaluate({ task: navTask('people-hall') }, { tick: (s) => { seen.push(s.people); return s.time_s < 3; } });
  assert.ok(seen.every((people) => people.length === 3 && people.every((p) => p.soles_m.length === 2)));
  assert.notDeepEqual(seen[0], seen.at(-1));
  const table = bench.markdown([{ ...run, success: false, person_bumps: 1 }]);
  assert.match(table, /- RNE, people-hall, seed 1: finished after .* from the goal, walked into someone/);
  const alone = await evaluate({ task: navTask('hall') }, { tick: (s) => { seen.push(s.people); return s.time_s < 1; } });
  assert.ok(alone === null && seen.at(-1).length === 0);
});

const navTask = (name) => bench.NAV_TASKS.find((x) => x.name === name);
const task = (name) => bench.TASKS.find((x) => x.name === name);
const evaluate = (item, more) => bench.run({ LeggedSim: api.LeggedSim, item: { seed: 1, own: false, ...item }, ...more });

test('the evaluation scores the built-in gait by the truth', { skip: !built }, async () => {
  const walked = await evaluate({ task: task('stairs-4') });
  assert.ok(walked.success && walked.outcome === 'finished' && walked.time_s > 28 && walked.time_s < 45, JSON.stringify(walked));
  assert.ok(Math.abs(walked.distance_m - 15) < 1.5 && walked.cost > 0.1 && walked.cost < 0.6, JSON.stringify(walked));
  assert.deepEqual(await evaluate({ task: task('stairs-4') }), walked);
  const other = await evaluate({ task: task('stairs-4'), seed: 2 });
  assert.notEqual(other.time_s, walked.time_s);
  const steep = await evaluate({ task: task('slope-20') });
  assert.ok(steep.success, JSON.stringify(steep));
  // Steps of 12 cm take a look at the ground.
  const seen = await evaluate({ task: task('steps-12') });
  assert.ok(seen.success, JSON.stringify(seen));
  const fell = await evaluate({ task: task('steps-12'), blind: true });
  assert.ok(!fell.success && fell.outcome === 'fallen' && fell.along_m < 0, JSON.stringify(fell));
  const late = await evaluate({ task: { ...task('fast'), speed: 0.9, course: 'blocks', level: 12 }, blind: true });
  assert.ok(!late.success && late.time_s <= 25.1, JSON.stringify(late));
  const pushed = await evaluate({ task: task('push-walking') });
  // The push it fell from came after the ones it withstood, 3 s apart.
  assert.equal(pushed.outcome, 'fallen');
  assert.ok(pushed.withstood_n_s >= 10 && pushed.time_s > 3 * (pushed.withstood_n_s / 5 + 1), JSON.stringify(pushed));
  assert.equal(await evaluate({ task: task('fast') }, { tick: (s) => s.time_s < 2 }), null);

  const results = [walked, other, fell, pushed];
  const sum = bench.summarize(results, 'rne');
  assert.deepEqual([sum.runs, sum.successes, sum.withstood_n_s], [4, 2 + (pushed.success ? 1 : 0), pushed.withstood_n_s]);
  assert.equal(sum.cost, (walked.cost + other.cost) / 2);
  const table = bench.markdown(results);
  assert.match(table, /\| stairs-4 \| 2\/2 · [\d.]+ cm\/s · 0\.\d+ \|/);
  assert.match(table, /\| push-walking \| \d\/1 · [\d.]+ N·s \|/);
  assert.match(table, /- RNE, steps-12, seed 1: fallen after/);
});

test('the evaluation counts how often it gets up by itself', { skip: !built || !haveNumpy }, async () => {
  const rne = await evaluate({ task: task('get-up-slope-12') });
  assert.ok(rne.success && rne.got_up === 3 && rne.falls === undefined && rne.get_up_s < 12, JSON.stringify(rne));
  await withEstimator(['trot_gait.py', '--port', '0'], async (url) => {
    const own = await evaluate({ task: task('get-up'), own: true }, { url, WebSocketImpl: WebSocket });
    assert.ok(own.success && own.got_up === 3 && own.get_up_s < 12, JSON.stringify(own));
    assert.match(bench.markdown([rne, own]), /\| get-up \| 1\/1 · \d\.\d s \| – \|/);
  });
  await withEstimator(serveCode('return {"q": self.start["robot"]["stand_q"], "kp": 100, "kd": 3}'), async (url) => {
    const run = await evaluate({ task: task('get-up'), own: true }, { url, WebSocketImpl: WebSocket });
    assert.deepEqual([run.success, run.outcome, run.got_up], [false, 'gave_up', 0]);
    assert.match(run.reason, /gets_up/);
  });
});

test('the evaluation gives no success for standing still, and a broken gait loses its run', { skip: !built || !haveNumpy }, async () => {
  const own = (body, name, more) => withEstimator(serveCode(body), (url) => evaluate({ task: { ...task(name), ...more }, own: true }, { url, WebSocketImpl: WebSocket }));
  const stand = 'return {"q": self.start["robot"]["stand_q"], "kp": 100, "kd": 3}';
  const still = await own(stand, 'commands');
  assert.ok(still.outcome === 'done' && !still.success && still.speed_error_m_s > 0.2 && still.cost === null, JSON.stringify(still));
  const lazy = await own(stand, 'push-walking');
  assert.ok(!lazy.success, JSON.stringify(lazy));
  const broken = await own(`${stand} if f.seq < 150 else [][0]`, 'fast');
  assert.ok(broken.outcome === 'error' && /IndexError/.test(broken.reason) && Math.abs(broken.time_s - 0.5) < 0.02, JSON.stringify(broken));
  await assert.rejects(evaluate({ task: task('fast'), own: true }, { url: 'ws://127.0.0.1:9', WebSocketImpl: WebSocket }), /cannot connect to the program/);
});

test('the evaluation runs from the command line', { skip: !built }, () => {
  const go = (...args) => spawnSync('node', [path.join(here, 'bench/run.mjs'), ...args], { encoding: 'utf8' });
  const r = go('--seeds', '1,2', '--only', 'commands,fast,slippery,bumps-6,steps-4');
  assert.equal(r.status, 0, r.stderr);
  assert.match(r.stdout, /\*\*All\*\* \| 10\/10 · /);
  const nav = go('--nav', '--seeds', '1', '--only', 'hall');
  assert.match(nav.stdout, /\| hall \| 1\/1 · /, nav.stderr);
  const bad = go('--only', 'moon');
  assert.ok(bad.status === 2 && /no task "moon"/.test(bad.stderr), bad.stderr);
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
  const tasks = bench.TASKS.map((x) => (x.throws ? 'k_get_up' : x.course ? `c_${x.course}` : `k_${x.name}`));
  tasks.push(...bench.NAV_TASKS.map((x) => `n_${x.name}`), ...[...bench.FETCH_TASKS, ...bench.TIDY_TASKS].map((x) => `p_${x.name}`));
  for (const key of tasks) assert.ok(en[key], `no English for ${key}`);
  for (const key of [...inPage, ...Object.keys(en)]) assert.ok(ja[key], `no Japanese for ${key}`);
});
