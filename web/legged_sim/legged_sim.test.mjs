// The built page's parts together: the WebAssembly module, the meshes and the texts.
// The simulation itself is tested in sim/ (cargo test).
//
//   web/legged_sim/build.sh && node --test web/legged_sim/legged_sim.test.mjs
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';
import vm from 'node:vm';

const here = path.dirname(fileURLToPath(import.meta.url));
const read = (file, ...how) => fs.readFileSync(path.join(here, file), ...how);
const built = fs.existsSync(path.join(here, 'pkg/rne_legged_sim_bg.wasm'));

test('the module walks a course as the page runs it', { skip: !built }, () => {
  const api = vm.runInThisContext(`${read('pkg/rne_legged_sim.js', 'utf8')}\nwasm_bindgen`);
  api.initSync({ module: read('pkg/rne_legged_sim_bg.wasm') });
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
