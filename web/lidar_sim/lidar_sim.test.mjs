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
// LIDAR_SIM_PART=1/4 runs the first of four parts of the tests, to run them side by side.
// LIDAR_SIM_FULL=1 also runs the warehouse and the office's second lap (several minutes).
import nodeTest from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';
import { haveNumpy, python, serveCode, withEstimator } from '../bridge/testing.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const require = createRequire(import.meta.url);
const { SCENES, PLATFORMS, withFittings, withCrate, crateFor, startOf, sceneJson, blockedRoute } = require('./scenes.js');
const { FITTINGS } = require('./tunnel.js');
const { readGlb, writeGlb, triangulateScene, sceneSim } = require('./gltf.js');
const { Autopilot } = require('./autopilot.js');
const { SHAPES, MAX_MOVERS, sceneMovers, startStates } = require('./movers.js');
const { KINDS, body } = require('./bodies.js');
const { MovingPoints } = require('./moving.js');
const { ScanGuard } = require('./guard.js');
const { Brake } = require('./brake.js');
const Interference = require('./interference.js');
const { Pipeline, Backend, Drift, Track, compose, inverse, align4, yawPose, sceneBackendParams } = require('./pipeline.js');
const { BagRecorder, START_SEC } = require('./rosbag.js');

const pkg = path.join(here, 'pkg');
const haveModules = ['rne_lidar_sim.js', 'rne_lidar_sim_bg.wasm', 'params.json', 'backend_params.json',
  'node/slam_web_node.js', 'node/slam_backend_node.js'].every((f) => fs.existsSync(path.join(pkg, f)));
const full = process.env.LIDAR_SIM_FULL === '1';
const [part, parts] = (process.env.LIDAR_SIM_PART || '1/1').split('/').map(Number);
assert.ok(part >= 1 && part <= parts, 'LIDAR_SIM_PART is like 1/4');
let tests = 0;
const test = (...args) => { if (tests++ % parts === part - 1) nodeTest(...args); };

// --- without the modules -----------------------------------------------------------------------

/** Footprint clearance (m) from (x, y) on a floor at height `floor` to the obstacles a platform of
 *  sensor height h can hit. */
function clearance(scene, x, y, h, floor = 0) {
  let best = Infinity;
  const top = floor + h + 0.3;
  for (const b of scene.boxes) {
    const z0 = b.center[2] - b.size[2] / 2;
    const z1 = b.center[2] + b.size[2] / 2;
    if (z1 <= floor + 0.05 || z0 >= top) continue;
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
    if (cy.z_m[1] <= floor + 0.05 || cy.z_m[0] >= top) continue;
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
        const [za, zb] = [a[2] ?? 0, b[2] ?? 0];
        const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
        for (let s = 0; s <= len; s += 0.25) {
          const x = a[0] + (b[0] - a[0]) * s / len;
          const y = a[1] + (b[1] - a[1]) * s / len;
          // On a ramp the slab it leads up to is level with it within the footprint, not an obstacle.
          const rise = (Math.abs(zb - za) / len) * (r + 0.5);
          const c = clearance(scene, x, y, h, za + (zb - za) * s / len + rise);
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
        // The driven line's floor: the current segment's, at the platform's place along it.
        const { s, len } = ap.project(ap.segment, x, y);
        const [za, zb] = [ap.point(ap.segment)[2] ?? 0, ap.point(ap.segment + 1)[2] ?? 0];
        const rise = za === zb ? 0 : 0.16;
        closest = Math.min(closest, clearance(scene, x, y, o.sensor_height_m, za + (zb - za) * s / len + rise));
      }
      assert.ok(done, `${id}/${p}: the route did not finish in ${t.toFixed(0)} s`);
      const [sx, sy] = startOf(scene);
      assert.ok(Math.hypot(x - sx, y - sy) < 3, `${id}/${p}: stopped ${Math.hypot(x - sx, y - sy).toFixed(1)} m from the start`);
      assert.ok(closest > o.radius_m + 0.1, `${id}/${p}: came within ${closest.toFixed(2)} m of an obstacle`);
    }
  }
});

test('the tunnel\'s fittings: more of them are the same ones and some others, all along both bores', () => {
  const plain = withFittings(SCENES.tunnel, 0);
  const key = (b) => JSON.stringify(b);
  let last = new Set(plain.boxes.map(key));
  const bare = last.size;
  for (let percent = 10; percent <= 100; percent += 10) {
    const scene = withFittings(SCENES.tunnel, percent / 100);
    const now = new Set(scene.boxes.map(key));
    assert.ok([...last].every((k) => now.has(k)), `${percent} %: one has gone`);
    const share = (now.size - bare) / FITTINGS.length;
    assert.ok(Math.abs(share - percent / 100) < 0.07, `${percent} %: ${share}`);
    // The model is the same tunnel: as many triangles more as there are fittings more.
    assert.ok(scene.mesh().indices.length > plain.mesh().indices.length);
    last = now;
  }
  assert.equal(last.size - bare, FITTINGS.length);
  assert.deepEqual(withFittings(SCENES.tunnel, 1).mesh(), SCENES.tunnel.mesh());
  // Half of them leave no long stretch of a bore bare.
  for (const bore of [0, 1]) {
    const xs = FITTINGS.filter((f) => f.bore === bore && f.share <= 0.5).map((f) => f.x).sort((a, b) => a - b);
    assert.ok(xs.every((x, i) => i === 0 || x - xs[i - 1] < 20), `bore ${bore}: ${xs}`);
  }
  assert.equal(withFittings(SCENES.office, 0.3), SCENES.office);
});

test('the light in the tunnel comes from where its lamps hang', async () => {
  const { LAMP_LIGHT } = await import('./surface.js');
  // The shader's own numbers, read out of it: it finds the lamps by rule, as it cannot be given them.
  const [, first, shift] = LAMP_LIGHT.match(/first = ([\d.]+) \+ ([\d.]+) \* bore/).map(Number);
  const [, last] = LAMP_LIGHT.match(/\* i > ([\d.]+)\) continue/).map(Number);
  const [, least, golden, perBore, kind] = LAMP_LIGHT.match(/max\(([\d.]+), fract\(\(i \+ 1\.0\) \* ([\d.]+) \+ ([\d.]+) \* bore \+ ([\d.]+)\)\)/).map(Number);
  const [, odd, even, z] = LAMP_LIGHT.match(/mod\(i, 2\.0\) > 0\.5 \? ([\d.]+) : (-[\d.]+), ([\d.]+)\)/).map(Number);
  for (const bore of [0, 1]) {
    const lit = [];
    for (let i = 0; first + shift * bore + 4 * i <= last; i++) {
      lit.push([first + shift * bore + 4 * i, i % 2 ? odd : even, Math.max(least, ((i + 1) * golden + perBore * bore + kind) % 1)]);
    }
    const hung = FITTINGS.filter((f) => f.kind === 'lamp' && f.bore === bore);
    assert.equal(lit.length, hung.length);
    hung.forEach(({ box: [x0, x1, y0, y1, z0], share }, i) => {
      const [x, y, s] = lit[i];
      assert.ok(Math.abs(x - (x0 + x1) / 2) < 1e-6 && Math.abs(y - (y0 + y1) / 2) < 1e-6 && Math.abs(z - z0) < 0.1 && Math.abs(s - share) < 1e-6, `lamp ${i} of bore ${bore}`);
    });
  }
});

/** Points every 0.25 m along a closed path. */
function* along(path) {
  for (let i = 0; i < path.length; i++) {
    const [a, b] = [path[i], path[(i + 1) % path.length]];
    const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
    for (let s = 0; s < len; s += 0.25) yield [a[0] + (b[0] - a[0]) * s / len, a[1] + (b[1] - a[1]) * s / len];
  }
}

test('meshes put together for drawing: the same triangles in the same places, in fewer meshes', async () => {
  const THREE = await import('./vendor/three.js');
  const { batch } = await import('./batch.js');
  const material = (name, transparent = false) => new THREE.MeshStandardMaterial({ name, transparent });
  const [steel, oak, glass, tile] = [material('steel'), material('oak'), material('glass', true), material('ceiling')];
  const root = new THREE.Group();
  root.position.set(3, 1, 2);  // the batch is in the root's own frame
  const add = (geometry, mat, place, parent = root) => {
    const mesh = new THREE.Mesh(geometry, mat);
    mesh.position.set(...place);
    parent.add(mesh);
    return mesh;
  };
  const box = new THREE.BoxGeometry(1, 2, 3);  // shared, as the models' cars and trees are
  add(box, steel, [1, 1, 1]);
  add(box, steel, [5, 1, 1]).rotation.y = 0.7;
  const turned = new THREE.Group();
  turned.rotation.x = 0.4;
  root.add(turned);
  add(box, steel, [9, 1, 1], turned).scale.set(-1, 1, 2);  // mirrored
  add(box, steel, [500, 1, 1]);  // too far away to go with them
  add(box, oak, [1, 1, 5]);
  add(box, glass, [2, 1, 1]);
  add(box, glass, [3, 1, 1]);
  add(box, tile, [2, 9, 1]).visible = false;
  // Every drawn triangle: its material, corners and which way it faces.
  const triangles = () => {
    const out = [];
    root.updateMatrixWorld(true);
    root.traverseVisible((o) => {
      if (!o.isMesh) return;
      const { position, normal } = o.geometry.attributes;
      const index = o.geometry.index.array;
      const mirrored = o.matrixWorld.determinant() < 0;
      for (let i = 0; i < index.length; i += 3) {
        const p = [0, 1, 2].map((k) => new THREE.Vector3().fromBufferAttribute(position, index[i + k]).applyMatrix4(o.matrixWorld));
        const face = p[1].clone().sub(p[0]).cross(p[2].clone().sub(p[0])).normalize().multiplyScalar(mirrored ? -1 : 1);
        const n = new THREE.Vector3().fromBufferAttribute(normal, index[i]).transformDirection(o.matrixWorld.clone().invert().transpose());
        assert.ok(face.dot(n) > 0.99, `${o.material.name}: a triangle faces away from its normal`);
        const corners = p.map((v) => v.toArray().map((x) => (Math.round(x * 1000) + 0) / 1000).join(',')).sort();
        out.push(`${o.material.name} ${corners.join(' ')}`);
      }
    });
    return out.sort();
  };
  const before = triangles();
  assert.deepEqual(batch(root), { before: 7, after: 5 });
  assert.deepEqual(triangles(), before);
  assert.ok(root.children.some((o) => o.material === tile && !o.visible), 'what was hidden stays hidden');
});

test('the surfaces drawn on the models: every rule has its shader and finds a material', async () => {
  const { SURFACES, CODE, surfaceOf } = await import('./surface.js');
  const names = new Set();
  for (const scene of Object.values(SCENES)) {
    if (scene.model || scene.mesh) for (const m of bundledModel(scene).materialTable) names.add(m.name);
  }
  const used = new Set([...names].map(surfaceOf));
  for (const rule of SURFACES) {
    assert.ok(rule[1] === null || CODE[rule[1]], `${rule[0]}: no shader ${rule[1]}`);
    assert.ok(used.has(rule), `${rule[0]} finds no material`);
  }
  for (const name of names) if (/glass|lens/i.test(name)) assert.equal(surfaceOf(name)[1], null, name);
});

test('people and vehicles have clear paths, and the seed settles who moves where', () => {
  for (const [id, scene] of Object.entries(SCENES)) {
    const { order, lanes } = scene.traffic;
    assert.deepEqual([...new Set(order)].sort(), Object.keys(lanes).sort(), `${id}: every lane is used`);
    for (const [name, { shape, path: loop }] of Object.entries(lanes)) {
      const r = SHAPES[shape].radius_m;
      for (const [x, y] of along(loop)) {
        const c = clearance(scene, x, y, 1.6);
        assert.ok(c > r + 0.03, `${id}/${name}: ${c.toFixed(2)} m from an obstacle at (${x.toFixed(1)}, ${y.toFixed(1)})`);
      }
    }
    assert.equal(sceneMovers(scene, 0, 1), null);
    const all = sceneMovers(scene, 99, 1);
    assert.equal(all.movers.length, MAX_MOVERS);
    assert.deepEqual(all, sceneMovers(scene, MAX_MOVERS, 1));
    assert.notDeepEqual(all, sceneMovers(scene, MAX_MOVERS, 2));
    // Nobody starts in the platform's way, or in someone else on the same path.
    const [sx, sy] = startOf(scene);
    for (let seed = 0; seed < 20; seed++) {
      for (let n = 1; n <= MAX_MOVERS; n++) {
        const spec = sceneMovers(scene, n, seed);
        const states = startStates(spec, () => 0);
        const reach = (i) => SHAPES[spec.movers[i].kind].radius_m + (SHAPES[spec.movers[i].kind].half_length_m || 0);
        for (let i = 0; i < n; i++) {
          const [x, y] = states.slice(6 * i, 6 * i + 2);
          assert.ok(Math.hypot(x - sx, y - sy) > reach(i) + 0.6, `${id}: mover ${i} of ${n} (seed ${seed}) starts on the platform`);
          for (let k = 0; k < i; k++) {
            if (spec.movers[i].path !== spec.movers[k].path) continue;
            const gap = Math.hypot(x - states[6 * k], y - states[6 * k + 1]) - reach(i) - reach(k);
            assert.ok(gap > 0, `${id}: movers ${k} and ${i} of ${n} (seed ${seed}) start ${gap.toFixed(2)} m apart`);
          }
        }
      }
    }
  }
});

test('the bodies that move are closed surfaces the size of their kind, with a paint for every part', () => {
  const robots = fs.readFileSync(path.join(here, 'robots.js'), 'utf8');
  for (const [kind, all] of Object.entries(KINDS)) {
    const { radius_m: r, half_length_m: half = 0 } = SHAPES[kind];
    for (const name of Object.keys(all)) {
      const { parts, gait } = body(kind, name);
      const edges = new Map();
      let volume = 0;
      for (const part of parts) {
        assert.match(robots, new RegExp(`\\b${part.paint}: \\[`), `${kind} ${name}: no colour for ${part.paint}`);
        assert.ok(part.reflectivity > 0 && part.reflectivity < 1);
        if (part.type !== 'mesh') continue;
        const p = part.positions;
        for (let i = 0; i < p.length; i += 3) {
          // Mirrors and what is carried may stick out a little.
          assert.ok(Math.abs(p[i]) < half + r + 0.4 && Math.abs(p[i + 1]) < r + 0.15 && p[i + 2] > 0.05 && p[i + 2] < 2.25, `${kind} ${name}: ${part.paint} at ${p.slice(i, i + 3)}`);
        }
        for (let i = 0; i < part.indices.length; i += 3) {
          const [a, b, c] = [0, 1, 2].map((k) => p.slice(3 * part.indices[i + k], 3 * part.indices[i + k] + 3));
          volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6;
          for (const [u, v] of [[a, b], [b, c], [c, a]]) {
            // Every edge is there once in either direction: +1 for one, -1 for the other.
            const [x, y] = [u.join(), v.join()];
            const [key, way] = x < y ? [`${x} ${y}`, 1] : [`${y} ${x}`, -1];
            edges.set(key, (edges.get(key) || 0) + way);
          }
        }
      }
      assert.equal([...edges.values()].filter(Boolean).length, 0, `${kind} ${name} has holes`);
      assert.ok(volume > 0.03, `${kind} ${name}: ${volume} m3`);
      if (kind === 'person') assert.equal(gait.legs.length, 2);
    }
  }
});

test('the scan window and the spoofer are off as the page starts, and on only as far as they are set', () => {
  const { OFF, windowOf, spoofersOf } = Interference;
  assert.equal(windowOf(OFF), null);
  assert.deepEqual(spoofersOf(OFF), []);
  const html = fs.readFileSync(path.join(here, 'index.html'), 'utf8');
  const initial = (id) => Number(html.match(new RegExp(`id="${id}"[^>]* value="([^"]+)"`))[1]);
  assert.deepEqual([initial('fov'), initial('fov-low'), initial('fov-high'), initial('max-range')], [OFF.fov, ...OFF.elevation, OFF.maxRange]);
  assert.deepEqual(windowOf({ ...OFF, maxRange: 10 }), { max_range_m: 10 });
  // The two elevations may cross on the page.
  const { min_elevation_rad: low, max_elevation_rad: high } = windowOf({ ...OFF, elevation: [30, 10] });
  assert.ok(low < high);
  assert.deepEqual(spoofersOf({ ...OFF, spoof: 'phantom', spoofRange: 4 }), [{ mode: 'phantom', value_m: 4, bearing_rad: 0 }]);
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

/** A scan [x y z t] of a wall 4 m high across the way, `ahead` m before a sensor, 20 m wide. */
function wallScan(ahead) {
  const out = [];
  for (let a = -60; a <= 60; a += 0.5) for (let e = -6; e <= 40; e += 1) {
    const [s, t] = [Math.tan(a * Math.PI / 180), Math.tan(e * Math.PI / 180) / Math.cos(a * Math.PI / 180)];
    if (Math.abs(ahead * s) < 10 && ahead * t > -0.6 && ahead * t < 3.4) out.push(ahead, ahead * s, ahead * t, 0.05);
  }
  return Float32Array.from(out);
}

test('the brake: stops before what it sees, along the arc it drives, and lets go when there is nothing', () => {
  const at = (x) => [x, 0, 0, 0, 0, 0, 1];
  const brake = new Brake({ sensorHeight: 0.6, radius: 0.35 });
  assert.deepEqual(brake.limit(1, 0.2), [1, 0.2]);
  brake.look(wallScan(10), at(0), at(0));
  assert.deepEqual(brake.limit(1, 0), [1, 0]);
  brake.look(wallScan(1.2), at(0), at(0));
  const [v, w] = brake.limit(1, 0.2);
  assert.ok(v > 0 && v < 1 && Math.abs(w / v - 0.2) < 1e-9, `${v} ${w}`);
  brake.look(wallScan(0.6), at(0), at(0));
  assert.deepEqual(brake.limit(1, 0), [0, 0]);
  assert.ok(brake.near);
  assert.deepEqual(brake.limit(-1, 0), [-1, 0], 'nothing behind it');
  assert.deepEqual(brake.limit(0, 0.5), [0, 0.5], 'it may turn on the spot');
  // A post to the left ahead: in the way of a left turn only.
  const post = Float32Array.from(Array.from({ length: 10 }, (_, i) => [1.2, 0.8, -0.1 + 0.02 * i, 0.05]).flat());
  brake.look(post, at(0), at(0));
  assert.deepEqual(brake.limit(1, 0), [1, 0]);
  assert.ok(brake.limit(1, 1)[0] < 1);
  assert.deepEqual(brake.limit(1, -1), [1, -1]);
});

test('the wary brake: remembers a wall whose returns stop, crawls until they are back, and forgets who steps aside', () => {
  const none = new Float32Array(0);
  for (const [name, wary, after, kept] of [
    ['removed', true, () => none, true],
    ['moved away', true, (x) => wallScan(11 - x), true],
    ['removed, seen only', false, () => none, false],
  ]) {
    const brake = new Brake({ sensorHeight: 0.6, radius: 0.35, wary });
    let x = 0;
    let last = x;
    const go = (scan) => {
      const pose = (v) => [v, 0, 0, 0, 0, 0, 1];
      brake.look(scan, pose(last), pose(x));
      last = x;
      x += 0.1 * brake.limit(1, 0)[0];
    };
    for (let k = 0; k < 20; k++) go(wallScan(6 - x));
    assert.ok(!brake.slow && x > 1.9, name);
    for (let k = 0; k < 300 && x < 7; k++) go(after(x));
    if (!kept) { assert.ok(x > 6, `${name}: ${x}`); continue; }
    assert.ok(brake.slow && x > 4.8 && x < 5.4, `${name}: stopped at ${x}`);
    assert.ok(brake.unseen().length > 0);
    for (let k = 0; k < 10; k++) go(wallScan(6 - x));
    assert.ok(!brake.slow, `${name}: the view is back`);
  }
  // Someone steps aside before a far wall: no alarm, and the place is free once rays go through it.
  const brake = new Brake({ sensorHeight: 0.6, radius: 0.35, wary: true });
  const at = [0, 0, 0, 0, 0, 0, 1];
  const person = [];
  for (let y = -0.2; y <= 0.2; y += 0.05) for (let z = -0.08; z < 0.28; z += 0.05) person.push(0.9, y, z, 0.05);
  const far = Array.from(wallScan(9));
  const behind = far.filter((_, i) => Math.abs(far[i - (i % 4) + 1]) > 2.2);
  for (let k = 0; k < 10; k++) brake.look(Float32Array.from([...person, ...behind]), at, at);
  assert.ok(brake.limit(1, 0)[0] < 0.6);
  for (let k = 0; k < 4; k++) brake.look(Float32Array.from(far), at, at);
  assert.ok(!brake.slow);
  assert.deepEqual(brake.limit(1, 0), [1, 0]);
});

test('a crate across the route: on it, on its floor, and only where asked', () => {
  for (const scene of Object.values(SCENES)) {
    const more = withCrate(scene, crateFor(PLATFORMS.wheeled));
    assert.equal(more.boxes.length, scene.boxes.length + 1);
    const { center: [x, y, z], size } = more.crate;
    const [a, b] = scene.route;
    const t = Math.hypot(x - a[0], y - a[1]);
    assert.ok(t > 5 && t <= 16.001 && Math.abs(t + Math.hypot(b[0] - x, b[1] - y) - Math.hypot(b[0] - a[0], b[1] - a[1])) < 1e-9, scene.id);
    assert.ok(Math.abs(z - size[2] / 2 - (a[2] ?? 0)) < 1e-9);
  }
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

/** One run as the page does it (with place recognition, the page's default). */
async function run({ scene: sceneId, fittings = 1, platform: platformId, laps, seconds = Infinity, backend = true, seed = 1, recorder = null, model = null, drift = 0, movers = 0, moving = null, guard = null, brake = null, crate = false, watch = null, before = null }) {
  const m = await getModules();
  const platform = PLATFORMS[platformId];
  const fitted = withFittings(SCENES[sceneId], fittings);
  const scene = crate ? withCrate(fitted, crateFor(platform)) : fitted;
  const start = startOf(scene);
  const options = JSON.stringify({ ...platform.options, start, seed });
  // A model (readGlb's output) in place of the scene's primitives, as the worker builds it.
  const sim = model
    ? m.LidarSim.withMesh('{}', options, model.positions, model.indices, model.materials,
      JSON.stringify(model.materialTable.map(({ color, ...lidar }) => lidar)))
    : sceneSim(m.LidarSim, scene, sceneJson(scene), options);
  const traffic = sceneMovers(scene, movers, seed);
  if (traffic) sim.setMovers(JSON.stringify(traffic));
  const pipeline = new Pipeline({
    sim, odometry: m.odometry, backend: backend ? m.backend : null, odometryParams: m.odometryParams,
    preset: platform.preset, backendParams: { ...m.backendParams, ...sceneBackendParams(scene) },
    start, sensorHeight: platform.options.sensor_height_m, fields: m.LidarSim.cloudFields(), recorder, drift, moving, guard, brake,
  });
  const autopilot = new Autopilot(scene.route, { laps: laps ?? scene.laps, cruise: platform.cruise });
  let collided = false;
  const poses = [];
  for (let f = 0; f * 0.1 < seconds; f++) {
    const [v, w, done] = autopilot.command(sim.state(), f * 0.1);
    if (done) break;
    if (before) before(sim, f);
    const r = pipeline.step(...(brake ? brake.limit(v, w) : [v, w]));
    collided ||= r.collided;
    if (watch) watch(sim, r, f);
    for (const o of r.outputs) poses.push(...o.pose);
  }
  pipeline.odometry.free();
  pipeline.backend?.free();
  sim.free();
  return { errors: pipeline.errors(), collided, poses, warnings: pipeline.odometry.warnings, truth: pipeline.track };
}

const report = (name, r) => {
  const e = r.errors;
  const f = (v) => v.toFixed(3);
  console.log(`${name}: ${e.distance.toFixed(0)} m, odometry ATE ${f(e.odometry.ate)} final ${f(e.odometry.final)}, ` +
    `SLAM ATE ${f(e.slam.ate)} final ${f(e.slam.final)}, ${e.loops} loops`);
};

// --- world models (gltf.js) --------------------------------------------------------------------

/** A GLB's JSON and binary chunks, and a GLB made from them again. */
function glbChunks(buffer) {
  const view = new DataView(buffer);
  const jsonLength = view.getUint32(12, true);
  const json = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 20, jsonLength)));
  const binLength = view.getUint32(20 + jsonLength, true);
  return { json, bin: new Uint8Array(buffer, 28 + jsonLength, binLength) };
}
function glbFrom(json, bin) {
  const j = Buffer.from(JSON.stringify(json));
  const jp = Buffer.concat([j, Buffer.alloc((4 - (j.length % 4)) % 4, 0x20)]);
  const header = Buffer.alloc(12);
  header.writeUInt32LE(0x46546c67, 0);
  header.writeUInt32LE(2, 4);
  header.writeUInt32LE(12 + 8 + jp.length + 8 + bin.length, 8);
  const chunk = (len, type) => { const b = Buffer.alloc(8); b.writeUInt32LE(len, 0); b.writeUInt32LE(type, 4); return b; };
  const out = Buffer.concat([header, chunk(jp.length, 0x4e4f534a), jp, chunk(bin.length, 0x004e4942), Buffer.from(bin)]);
  return out.buffer.slice(out.byteOffset, out.byteOffset + out.length);
}

test('a scene written as a GLB reads back as the same z-up triangles and materials', () => {
  for (const scene of Object.values(SCENES)) {
    const mesh = triangulateScene(scene, { reflectivity: { floor: 0.3 } });
    const back = readGlb(writeGlb(mesh));
    assert.equal(back.triangles, mesh.indices.length / 3);
    assert.equal(back.materialTable.length, mesh.materialTable.length);
    // Triangles come back grouped by material: compare each triangle's corners.
    const corners = (m) => {
      const out = [];
      for (let t = 0; t < m.indices.length / 3; t++) {
        const v = [0, 1, 2].map((k) => Array.from(m.positions.subarray(3 * m.indices[3 * t + k], 3 * m.indices[3 * t + k] + 3)));
        out.push(`${m.materials[t]}:${v.flat().map((x) => Math.fround(x).toFixed(4)).join(',')}`);
      }
      return out.sort();
    };
    assert.deepEqual(corners(back), corners(mesh));
    const floor = back.materialTable.find((m) => m.name === 'floor');
    if (floor) assert.equal(floor.reflectivity, 0.3);
    // z-up: the floor is at the bottom, walls stand above it.
    assert.ok(back.bounds[2] < 0 && back.bounds[5] > 2, `${scene.id}: ${back.bounds}`);
  }
});

test('the GLB reader follows the node hierarchy and refuses what it cannot use', () => {
  const tri = { positions: Float32Array.from([0, 0, 0, 1, 0, 0, 0, 1, 0]), indices: Uint32Array.from([0, 1, 2]), materials: Uint16Array.from([0]),
    materialTable: [{ name: 'red', color: [1, 0, 0, 1] }] };
  const { json, bin } = glbChunks(writeGlb(tri));
  // A parent moved by (1, 2, 3) (glTF, y-up) and turned 90 degrees about y, the mesh scaled by 2.
  json.nodes = [{ children: [1], translation: [1, 2, 3], rotation: [0, Math.SQRT1_2, 0, Math.SQRT1_2] }, { mesh: 0, scale: [2, 2, 2] }];
  json.scenes = [{ nodes: [0] }];
  const m = readGlb(glbFrom(json, bin));
  const at = (i) => Array.from(m.positions.subarray(3 * i, 3 * i + 3)).map((v) => Math.round(v * 1e5) / 1e5 + 0);
  // z-up (1, 0, 0) is glTF (1, 0, 0): scaled to (2, 0, 0), turned about y to (0, 0, -2), moved to
  // (1, 2, 1), which is z-up (1, -1, 2).
  assert.deepEqual(at(0), [1, -3, 2]);
  assert.deepEqual(at(1), [1, -1, 2]);
  // Without extras, the reflectivity comes from the base colour.
  delete json.materials[0].extras;
  const plain = readGlb(glbFrom(json, bin)).materialTable[0];
  assert.ok(Math.abs(plain.reflectivity - (0.05 + 0.9 * 0.2126)) < 1e-9, plain.reflectivity);
  // Bad files.
  assert.throws(() => readGlb(new ArrayBuffer(40)), /not a GLB/);
  const badIndex = structuredClone(json);
  badIndex.accessors[1].count = 99;
  assert.throws(() => readGlb(glbFrom(badIndex, bin)), /past/);
  const external = structuredClone(json);
  external.bufferViews[0].buffer = 1;
  assert.throws(() => readGlb(glbFrom(external, bin)), /external/);
});

test('share.js and bridge_client.js are the same files in every simulator', () => {
  assert.equal(fs.readFileSync(path.join(here, 'bridge_client.js'), 'utf8'), fs.readFileSync(path.join(here, '../robot_sim/bridge_client.js'), 'utf8'));
  for (const f of ['share.js', 'bridge_client.js']) {
    assert.equal(fs.readFileSync(path.join(here, f), 'utf8'), fs.readFileSync(path.join(here, '../vio_sim', f), 'utf8'), f);
  }
});

// --- the ROS 2 bag (rosbag.js) ------------------------------------------------------------------

/** The records of an MCAP file: [{ op, body }], after checking its magic at both ends. */
function readMcap(bytes) {
  const magic = [0x89, 0x4d, 0x43, 0x41, 0x50, 0x30, 0x0d, 0x0a];
  assert.deepEqual([...bytes.subarray(0, 8)], magic);
  assert.deepEqual([...bytes.subarray(bytes.length - 8)], magic);
  const v = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const out = [];
  for (let o = 8; o < bytes.length - 8;) {
    const op = bytes[o];
    const len = Number(v.getBigUint64(o + 1, true));
    out.push({ op, body: bytes.subarray(o + 9, o + 9 + len) });
    o += 9 + len;
  }
  return out;
}

/** A minimal CDR reader with ROS 2's alignment (from after the 4-byte encapsulation). */
class CdrReader {
  constructor(b) {
    assert.deepEqual([...b.subarray(0, 4)], [0, 1, 0, 0]);
    this.b = b;
    this.v = new DataView(b.buffer, b.byteOffset, b.byteLength);
    this.o = 4;
  }
  align(k) { this.o += (k - ((this.o - 4) % k)) % k; }
  u8() { return this.b[this.o++]; }
  u32() { this.align(4); const x = this.v.getUint32(this.o, true); this.o += 4; return x; }
  i32() { this.align(4); const x = this.v.getInt32(this.o, true); this.o += 4; return x; }
  f64() { this.align(8); const x = this.v.getFloat64(this.o, true); this.o += 8; return x; }
  string() { const n = this.u32(); const s = new TextDecoder().decode(this.b.subarray(this.o, this.o + n - 1)); this.o += n; return s; }
  header() { return { ns: BigInt(this.i32()) * 1000000000n + BigInt(this.u32()), frame: this.string() }; }
}

test('a recording is a ROS 2 MCAP bag that reads back exactly', () => {
  const fields = [{ name: 'x', offset: 0, datatype: 7, count: 1 }, { name: 'y', offset: 4, datatype: 7, count: 1 },
    { name: 'z', offset: 8, datatype: 7, count: 1 }, { name: 'intensity', offset: 12, datatype: 7, count: 1 },
    { name: 'tag', offset: 16, datatype: 2, count: 1 }, { name: 'line', offset: 17, datatype: 2, count: 1 },
    { name: 'timestamp', offset: 18, datatype: 8, count: 1 }];
  const rec = new BagRecorder({ fields: JSON.stringify(fields), info: { scene: 'test', options: { a: 1 } } });
  assert.equal(rec.pointStep, 26);
  const frames = [];
  for (let f = 0; f < 3; f++) {
    const cloud = Uint8Array.from({ length: 26 * (5 + f) }, (_, i) => (i * 13 + f) & 0xff);
    const imu = [];
    const truth = [];
    for (let j = f === 0 ? 0 : 1; j <= 20; j++) {
      const k = f * 20 + j;
      const ns = k * 5000000;
      imu.push(START_SEC + Math.floor(ns / 1e9), ns % 1e9, 0.01 * k, 0.02, 1.0, 0.001 * k, -0.002, 0.003);
      truth.push(ns * 1e-9, k, -k, 1.5, 0, 0, Math.sin(k / 100), Math.cos(k / 100));
    }
    const stampNs = BigInt(START_SEC) * 1000000000n + BigInt(f * 100000000);
    assert.ok(rec.addFrame({ stampNs, cloud, imu: Float64Array.from(imu), truth: Float64Array.from(truth) }));
    rec.addEstimate(f * 0.1, [f, 0, 0, 0, 0, 0, 1]);
    frames.push({ stampNs, cloud, imu, truth });
  }
  const parts = rec.finish();
  const bytes = Buffer.concat(parts.map((p) => Buffer.from(p.buffer, p.byteOffset, p.length)));
  const records = readMcap(bytes);
  const td = new TextDecoder();
  const str = (b, o) => { const n = b.readUInt32LE(o); return [td.decode(b.subarray(o + 4, o + 4 + n)), o + 4 + n]; };
  assert.equal(records[0].op, 0x01);
  assert.equal(str(Buffer.from(records[0].body), 0)[0], 'ros2');
  const schemas = new Map();
  const channels = new Map();
  const messages = new Map();
  let lastLog = 0n;
  let metadata = null;
  for (const { op, body } of records) {
    const b = Buffer.from(body);
    if (op === 0x03) {
      const [name, o1] = str(b, 2);
      const [encoding, o2] = str(b, o1);
      assert.equal(encoding, 'ros2msg');
      const n = b.readUInt32LE(o2);
      assert.equal(o2 + 4 + n, b.length);
      schemas.set(b.readUInt16LE(0), name);
    } else if (op === 0x04) {
      const [topic, o1] = str(b, 4);
      assert.equal(str(b, o1)[0], 'cdr');
      channels.set(b.readUInt16LE(0), { topic, type: schemas.get(b.readUInt16LE(2)) });
      messages.set(topic, []);
    } else if (op === 0x05) {
      const log = b.readBigUInt64LE(6);
      assert.ok(log >= lastLog, 'messages in log-time order');
      lastLog = log;
      messages.get(channels.get(b.readUInt16LE(0)).topic).push(new CdrReader(body.subarray(22)));
    } else if (op === 0x0c) {
      metadata = str(b, 0)[0];
    }
  }
  assert.deepEqual([...channels.values()].map((c) => `${c.topic} ${c.type}`), [
    '/livox/lidar sensor_msgs/msg/PointCloud2', '/livox/imu sensor_msgs/msg/Imu',
    '/ground_truth/pose geometry_msgs/msg/PoseStamped', '/rko_lio/pose geometry_msgs/msg/PoseStamped']);
  assert.equal(metadata, 'rne_lidar_sim');
  assert.equal(records[records.length - 1].op, 0x02, 'footer');

  const clouds = messages.get('/livox/lidar');
  assert.equal(clouds.length, 3);
  for (const [f, r] of clouds.entries()) {
    const h = r.header();
    assert.equal(h.ns, frames[f].stampNs);
    assert.equal(h.frame, 'livox_frame');
    assert.equal(r.u32(), 1);
    const width = r.u32();
    assert.equal(width, 5 + f);
    const n = r.u32();
    const got = [];
    for (let i = 0; i < n; i++) got.push({ name: r.string(), offset: r.u32(), datatype: r.u8(), count: r.u32() });
    assert.deepEqual(got, fields);
    assert.equal(r.u8(), 0);
    assert.equal(r.u32(), 26);
    assert.equal(r.u32(), 26 * width);
    const len = r.u32();
    assert.deepEqual(new Uint8Array(r.b.subarray(r.o, r.o + len)), frames[f].cloud);
    r.o += len;
    assert.equal(r.u8(), 1);
    assert.equal(r.o, r.b.length);
  }
  const imus = messages.get('/livox/imu');
  const allImu = frames.flatMap((f) => { const rows = []; for (let i = 0; i < f.imu.length; i += 8) rows.push(f.imu.slice(i, i + 8)); return rows; });
  assert.equal(imus.length, allImu.length);
  for (const [i, r] of imus.entries()) {
    const row = allImu[i];
    assert.equal(r.header().ns, BigInt(row[0]) * 1000000000n + BigInt(row[1]));
    const q = [r.f64(), r.f64(), r.f64(), r.f64()];
    assert.deepEqual(q, [0, 0, 0, 1]);
    assert.equal(r.f64(), -1, 'no orientation');
    for (let k = 0; k < 8; k++) r.f64();
    assert.deepEqual([r.f64(), r.f64(), r.f64()], row.slice(5, 8), 'angular velocity');
    for (let k = 0; k < 9; k++) r.f64();
    assert.deepEqual([r.f64(), r.f64(), r.f64()], row.slice(2, 5), 'linear acceleration (g)');
  }
  const truths = messages.get('/ground_truth/pose');
  assert.equal(truths.length, allImu.length);
  const r0 = truths[5];
  const h0 = r0.header();
  assert.equal(h0.frame, 'world');
  assert.equal(h0.ns, BigInt(allImu[5][0]) * 1000000000n + BigInt(allImu[5][1]), 'truth on the IMU clock');
  assert.deepEqual(Array.from({ length: 7 }, () => r0.f64()), frames[0].truth.slice(5 * 8 + 1, 5 * 8 + 8));
  const est = messages.get('/rko_lio/pose');
  assert.equal(est.length, 3);
  assert.equal(est[2].header().ns, BigInt(START_SEC) * 1000000000n + 200000000n);
  // Finished: later frames are not taken.
  assert.equal(rec.addFrame(frames[0]), false);
});

test('a recorded simulator run carries the pipeline\'s exact inputs and truth', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const m = await getModules();
  const recorder = new BagRecorder({ fields: m.LidarSim.cloudFields() });
  const r = await run({ scene: 'office', platform: 'handheld', seconds: 3, backend: false, recorder });
  assert.equal(recorder.frames, 30);
  assert.equal(recorder.counts.lidar, 30);
  assert.equal(recorder.counts.imu, 30 * 20 + 1);
  assert.equal(recorder.counts.truth, recorder.counts.imu);
  assert.equal(recorder.counts.estimate, r.poses.length / 7);
  const bytes = Buffer.concat(recorder.finish().map((p) => Buffer.from(p.buffer, p.byteOffset, p.length)));
  assert.ok(bytes.length > 30 * 1000 * 26, `${bytes.length} bytes`);
  readMcap(bytes);
});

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

test('drift added to an odometry turns its path and moves the scans with it', () => {
  const pose = (x) => [x, 0, 1, ...yawPose(0, 0, 0, 0).slice(3)];
  const out = (x) => ({ index: x, t: x, pose: pose(x), points: Float32Array.from([x + 5, 0, 1]) });
  const same = out(3);
  assert.equal(new Drift(0).add(same), same);
  const drift = new Drift(9);
  let last;
  for (let x = 0; x <= 100; x++) last = drift.add(out(x));
  // 9 degrees over 100 m on a straight line is an arc: about 7.8 m to the left at its end.
  const yaw = 2 * Math.atan2(last.pose[5], last.pose[6]);
  assert.ok(Math.abs(yaw - 9 * Math.PI / 180) < 1e-9, `yaw ${yaw}`);
  assert.ok(Math.abs(last.pose[1] - 7.8) < 0.1, `y ${last.pose[1]}`);
  // The point stays 5 m ahead of the sensor.
  transform(inverse(last.pose), Array.from(last.points)).forEach((v, k) => assert.ok(Math.abs(v - [5, 0, 0][k]) < 1e-4));
});

test('campus, cart: the loop also closes when the odometry has drifted by metres', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const r = await run({ scene: 'campus', platform: 'cart', laps: 1, drift: 2 });
  report('campus/cart, 2 deg/100 m of drift added', r);
  assert.ok(r.errors.loops >= 1);
  assert.ok(r.errors.odometry.final > 4, `odometry final ${r.errors.odometry.final}`);
  assert.ok(r.errors.slam.final < 0.1 * r.errors.odometry.final, `SLAM final ${r.errors.slam.final}`);
});

test('warehouse, wheeled: two laps through the aisles', { skip: (!haveModules && 'run build.sh --node first') || (!full && 'LIDAR_SIM_FULL=1') }, async () => {
  const r = await run({ scene: 'warehouse', platform: 'wheeled' });
  report('warehouse/wheeled', r);
  assert.ok(!r.collided);
  assert.ok(r.errors.odometry.ate < 0.1, `odometry ATE ${r.errors.odometry.ate}`);
  assert.ok(r.errors.slam.ate < 0.15, `SLAM ATE ${r.errors.slam.ate}`);
  assert.ok(r.errors.loops >= 3, `${r.errors.loops} loops`);
});

test('a model of the office casts and drives like its boxes, and a blocking model is reported', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const m = await getModules();
  const scene = SCENES.office;
  const model = readGlb(writeGlb(triangulateScene(scene, { segments: 32 })));
  const options = JSON.stringify({ ...PLATFORMS.handheld.options, start: startOf(scene) });
  const table = JSON.stringify(model.materialTable.map(({ color, ...lidar }) => lidar));
  const meshed = m.LidarSim.withMesh('{}', options, model.positions, model.indices, model.materials, table);
  const boxes = new m.LidarSim(sceneJson(scene), options);
  for (let k = 0; k < 360; k += 7) {
    const a = (k * Math.PI) / 180;
    const o = [...startOf(scene).slice(0, 2), 1.3];
    const d = [Math.cos(a), Math.sin(a), Math.sin(3 * a) * 0.3];
    assert.ok(Math.abs(meshed.raycast(o, d, 70) - boxes.raycast(o, d, 70)) < 0.02, `ray ${k}`);
  }
  assert.deepEqual(blockedRoute(scene, (x, y) => meshed.blocked(x, y)), []);
  // A crate dropped on the route's first leg.
  const [a, b] = scene.route;
  const crate = { boxes: [{ center: [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.5], size: [1, 1, 1], kind: 'crate' }], cylinders: [] };
  const withCrate = triangulateScene({ boxes: [...scene.boxes, ...crate.boxes], cylinders: scene.cylinders });
  const blocking = m.LidarSim.withMesh('{}', options, withCrate.positions, withCrate.indices, withCrate.materials, '[]'.replace('[]', JSON.stringify(withCrate.materialTable.map(({ color, ...l }) => l))));
  const blocked = blockedRoute(scene, (x, y) => blocking.blocked(x, y));
  assert.ok(blocked.length > 10 && blocked.length < 25, `${blocked.length} blocked points`);
  for (const s of [meshed, boxes, blocking]) s.free();

  const r = await run({ scene: 'office', platform: 'handheld', laps: 1, model });
  report('office/handheld, as a model', r);
  assert.ok(!r.collided);
  assert.ok(r.errors.odometry.ate < 0.12, `odometry ATE ${r.errors.odometry.ate}`);
  assert.ok(r.errors.slam.ate < 0.15, `SLAM ATE ${r.errors.slam.ate}`);
});

/** A scene's model (models/<scene>.glb, or the one it generates), read as the page reads it. */
function bundledModel(scene) {
  if (scene.mesh) return readGlb(writeGlb(scene.mesh()));
  const b = fs.readFileSync(path.join(here, scene.model));
  return readGlb(b.buffer.slice(b.byteOffset, b.byteOffset + b.length));
}

test('bundled models are within the contract and leave the route clear', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const m = await getModules();
  const scenes = Object.values(SCENES).filter((s) => s.model || s.mesh);
  assert.ok(scenes.length);
  for (const scene of scenes) {
    const model = bundledModel(scene);
    assert.ok(model.triangles <= 300000, `${scene.id}: ${model.triangles} triangles`);
    if (scene.model) assert.ok(fs.statSync(path.join(here, scene.model)).size <= 20e6, `${scene.id}: over 20 MB`);
    const table = JSON.stringify(model.materialTable.map(({ color, ...lidar }) => lidar));
    for (const id of scene.platforms) {
      const options = JSON.stringify({ ...PLATFORMS[id].options, start: startOf(scene) });
      const sim = m.LidarSim.withMesh('{}', options, model.positions, model.indices, model.materials, table);
      assert.deepEqual(blockedRoute(scene, (x, y, z) => sim.blocked(x, y, z)), [], `${scene.id}/${id}`);
      sim.free();
    }
  }
});

test('the office model, handheld', { skip: (!haveModules && 'run build.sh --node first') || (!full && 'LIDAR_SIM_FULL=1') }, async () => {
  const r = await run({ scene: 'office', platform: 'handheld', model: bundledModel(SCENES.office) });
  report('office/handheld, bundled model', r);
  assert.ok(!r.collided);
  assert.ok(r.errors.odometry.ate < 0.1, `odometry ATE ${r.errors.odometry.ate}`);
  // The odometry is good to a few centimetres here: the loops must not spoil it.
  assert.ok(r.errors.slam.ate < 1.2 * r.errors.odometry.ate, `SLAM ATE ${r.errors.slam.ate} (odometry ${r.errors.odometry.ate})`);
  assert.ok(r.errors.loops >= 1, `${r.errors.loops} loops`);
});

test('the campus model, cart', { skip: (!haveModules && 'run build.sh --node first') || (!full && 'LIDAR_SIM_FULL=1') }, async () => {
  const r = await run({ scene: 'campus', platform: 'cart', model: bundledModel(SCENES.campus) });
  report('campus/cart, bundled model', r);
  assert.ok(!r.collided);
  assert.ok(r.errors.odometry.ate < 0.25, `odometry ATE ${r.errors.odometry.ate}`);
  assert.ok(r.errors.slam.ate < 0.25, `SLAM ATE ${r.errors.slam.ate}`);
  assert.ok(r.errors.loops >= 1, `${r.errors.loops} loops`);
});

/**
 * The campus on rolling ground: a 1 m heightfield of amplitude `amp` (slopes up to about 9°), the
 * buildings, trees and cars standing on it (sunk 2 m into it, so nothing floats on a slope).
 */
function hillyCampus(amp) {
  const h = (x, y) => amp * Math.sin(x / 15) * Math.cos(y / 12);
  const scene = SCENES.campus;
  const standing = (z0) => (z0 <= 0.01 ? 2 : 0);
  const shifted = {
    boxes: scene.boxes.filter((b) => b.kind !== 'ground').map((b) => {
      const sink = standing(b.center[2] - b.size[2] / 2);
      return { ...b, center: [b.center[0], b.center[1], b.center[2] + h(b.center[0], b.center[1]) - sink / 2], size: [b.size[0], b.size[1], b.size[2] + sink] };
    }),
    cylinders: scene.cylinders.map((c) => {
      const g = h(c.center[0], c.center[1]);
      return { ...c, z_m: [c.z_m[0] + g - standing(c.z_m[0]), c.z_m[1] + g] };
    }),
  };
  const m = triangulateScene(shifted, { segments: 16 });
  const positions = Array.from(m.positions);
  const indices = Array.from(m.indices);
  const materials = Array.from(m.materials);
  const ground = m.materialTable.length;
  const [x0, y0, x1, y1] = [-25, -15, 125, 100];
  const base = positions.length / 3;
  for (let j = 0; j <= y1 - y0; j++) for (let i = 0; i <= x1 - x0; i++) positions.push(x0 + i, y0 + j, h(x0 + i, y0 + j));
  for (let j = 0; j < y1 - y0; j++) {
    for (let i = 0; i < x1 - x0; i++) {
      const a = base + j * (x1 - x0 + 1) + i;
      const c = a + x1 - x0 + 1;
      indices.push(a, a + 1, c + 1, a, c + 1, c);
      materials.push(ground, ground);
    }
  }
  return {
    positions: Float32Array.from(positions), indices: Uint32Array.from(indices), materials: Uint16Array.from(materials),
    materialTable: [...m.materialTable, { name: 'ground', reflectivity: 0.25 }],
  };
}

test('road tunnel, cart: bare, the odometry slips along it; with its fittings, it holds', { skip: (!haveModules && 'run build.sh --node first') || (!full && 'LIDAR_SIM_FULL=1') }, async () => {
  // Out through the first bore.
  const drive = async (fittings) => {
    const r = await run({ scene: 'tunnel', fittings, platform: 'cart', model: bundledModel(withFittings(SCENES.tunnel, fittings)), seconds: 60, backend: false });
    report(`tunnel/cart, ${100 * fittings} % of the fittings`, r);
    assert.ok(!r.collided);
    assert.ok(r.errors.distance > 160, `${r.errors.distance} m`);
    return r;
  };
  const bare = await drive(0);
  assert.ok(bare.errors.odometry.final > 20, `final error ${bare.errors.odometry.final} in a bare tunnel`);
  // It slips along the tunnel and nowhere else.
  const last = bare.truth.outputs.at(-1);
  const [is, was] = [bare.truth.toWorld(last.pose), bare.truth.truthAt(last.t)];
  assert.ok(Math.abs(is[1] - was[1]) < 3 && Math.abs(is[2] - was[2]) < 3, `at ${is.slice(0, 3)}, truly ${was.slice(0, 3)}`);
  const fitted = await drive(1);
  assert.ok(fitted.errors.odometry.final < 2, `final error ${fitted.errors.odometry.final} with all fittings`);
});

test('parking garage, cart: up two storeys and down again, no loop between floors', { skip: (!haveModules && 'run build.sh --node first') || (!full && 'LIDAR_SIM_FULL=1') }, async () => {
  const r = await run({ scene: 'garage', platform: 'cart', model: bundledModel(SCENES.garage) });
  report('garage/cart, bundled model', r);
  assert.ok(!r.collided);
  const top = Math.max(...r.truth.truth.map((s) => s.pose[2])) - r.truth.truth[0].pose[2];
  assert.ok(Math.abs(top - 2 * SCENES.garage.storey_m) < 0.1, `climbed ${top} m`);
  assert.ok(r.errors.loops >= 1, 'no loop closed');
  const first = [];
  for (const o of r.truth.outputs) if (o && o.submap >= 0) first[o.submap] ??= r.truth.truthAt(o.t);
  for (const [a, b] of r.truth.loops) {
    const dz = Math.abs(first[a][2] - first[b][2]);
    assert.ok(dz < 1.5, `loop ${a}-${b} joins places ${dz.toFixed(1)} m apart in height`);
  }
  assert.ok(r.errors.odometry.ate < 0.3, `odometry ATE ${r.errors.odometry.ate}`);
  assert.ok(r.errors.slam.ate < 0.3, `SLAM ATE ${r.errors.slam.ate}`);
});

test('parking garage, quadruped: loops between parallel aisles do not spoil the odometry', { skip: (!haveModules && 'run build.sh --node first') || (!full && 'LIDAR_SIM_FULL=1') }, async () => {
  const r = await run({ scene: 'garage', platform: 'quadruped', model: bundledModel(SCENES.garage) });
  report('garage/quadruped, bundled model', r);
  assert.ok(!r.collided);
  assert.ok(r.errors.loops >= 1, 'no loop closed');
  // Loops 3 to 4 m off between aisles 8 m apart once took the final error from 0.005 to 0.376 m.
  assert.ok(r.errors.slam.final < 0.1, `final SLAM error ${r.errors.slam.final}`);
  assert.ok(r.errors.slam.ate < 1.1 * r.errors.odometry.ate, `SLAM ATE ${r.errors.slam.ate} (odometry ${r.errors.odometry.ate})`);
});

test('campus on hills, cart: the platform follows the ground and the loop still closes', { skip: (!haveModules && 'run build.sh --node first') || (!full && 'LIDAR_SIM_FULL=1') }, async () => {
  const model = hillyCampus(1.5);
  const r = await run({ scene: 'campus', platform: 'cart', model });
  report('campus/cart on hills', r);
  const z = r.truth.truth.map((s) => s.pose[2]);
  const [lo, hi] = z.reduce(([a, b], v) => [Math.min(a, v), Math.max(b, v)], [Infinity, -Infinity]);
  assert.ok(hi - lo > 2.0, `sensor height ${lo}..${hi}`);
  assert.ok(!r.collided);
  assert.ok(r.errors.loops >= 1, 'no loop closed');
  assert.ok(r.errors.slam.ate < r.errors.odometry.ate && r.errors.slam.ate < 0.5,
    `SLAM ATE ${r.errors.slam.ate} (odometry ${r.errors.odometry.ate})`);
});

// --- your own estimator (bridge.js, web/bridge) ------------------------------------------------

const bridge = { ...require('./bridge_client.js'), ...require('./bridge.js') };
const { qrot, apply: transform } = require('./pipeline.js');
const FIELDS = [{ name: 'x', offset: 0, datatype: 7, count: 1 }];

/** A frame as readSensors gives it: `n` points a millisecond apart, IMU at both ends. */
function fakeFrame(k, n = 5000) {
  const startNs = BigInt(START_SEC) * 1000000000n + BigInt(k) * 100000000n;
  const cloud = new Uint8Array(n * 26);
  const view = new DataView(cloud.buffer);
  for (let i = 0; i < n; i++) {
    view.setFloat32(i * 26, 1 + i, true);
    view.setFloat64(i * 26 + 18, Number(startNs) + i * 1e6, true);
  }
  const ms = 100 * (k + 1);
  const imu = Float64Array.from([START_SEC + Math.floor(ms / 1000), (ms % 1000) * 1e6, 0.5, -0.25, 1, 0.125, 2, -3]);
  return { seq: k, stampNs: startNs, imu, cloud };
}

test('the bridge: Python reads a frame exactly as it was encoded, and its answer comes back', async () => {
  const code = `
import json
s, i = f.stamp_ns, f.imu[0]
import struct
x = struct.unpack_from("<f", f.points, 26 * (f.point_count - 1))[0]
assert f.end_ns == i[0] == s + 100000000, (s, i)
assert i[1:] == (0.5, -0.25, 1.0, 0.125, 2.0, -3.0), i
return None if f.seq == 0 else (s + 50000000, [x, f.point_count, len(f.points), 0, 0, 0, 1])`;
  await withEstimator(serveCode(code), async (url) => {
    const client = new bridge.BridgeClient(url, WebSocket);
    await client.start(bridge.sensorsOf(FIELDS));
    assert.equal(client.name, 'test');
    assert.equal((await client.frame(bridge.encodeFrame(fakeFrame(0)))).pose, null);
    // Payload lengths of one, two and eight bytes.
    for (const [k, n] of [[1, 1], [2, 100], [3, 20000]]) {
      const f = fakeFrame(k, n);
      const r = await client.frame(bridge.encodeFrame(f));
      const est = bridge.readResult(r, { seq: k, startNs: f.stampNs, endNs: f.stampNs + 100000000n, lastT: 0 });
      assert.deepEqual(est.pose, [n, n, 26 * n, 0, 0, 0, 1]);
      assert.ok(Math.abs(est.t - (k * 0.1 + 0.05)) < 1e-6);
    }
    client.close();
  });
});

test('the bridge: an estimator that fails, or is not there, says so', async () => {
  await withEstimator(serveCode('raise ValueError("no planes")'), async (url) => {
    const client = new bridge.BridgeClient(url, WebSocket);
    await client.start(bridge.sensorsOf(FIELDS));
    await assert.rejects(client.frame(bridge.encodeFrame(fakeFrame(0))), /failed: ValueError: no planes/);
    // The server goes on with the next run; a stop ends a wait.
    const next = new bridge.BridgeClient(url, WebSocket);
    await next.start(bridge.sensorsOf(FIELDS));
    const waiting = next.receive('result');
    next.close();
    await assert.rejects(waiting, /the run ended/);
  });
  const gone = new bridge.BridgeClient('ws://127.0.0.1:9', WebSocket);
  await assert.rejects(gone.start(bridge.sensorsOf(FIELDS)), /cannot connect/);
  for (const bad of ['', 'localhost:8765', 'http://localhost:8765']) assert.throws(() => bridge.checkUrl(bad), /must be like/);
});

test('the bridge: only this project\'s pages and local ones may connect', () => {
  const r = python(`
import rne_bridge as b
allowed = {b.PAGES_ORIGIN}
for ok in (None, b.PAGES_ORIGIN, "http://localhost:8000", "http://127.0.0.1:8000"): assert b.origin_allowed(ok, allowed), ok
for no in ("https://example.com", "null", "https://localhost.example.com", "https://rsasaki0109.github.io.example.com"): assert not b.origin_allowed(no, allowed), no
`);
  assert.equal(r.status, 0, String(r.stderr));
});

test('the bridge: answers that cannot be used are refused', () => {
  const at = { seq: 3, startNs: 1700000000300000000n, endNs: 1700000000400000000n, lastT: 0.3 };
  const pose = [1, 2, 3, 0, 0, 0, 1];
  assert.deepEqual(bridge.readResult({ seq: 3, pose }, at), { t: 0.4, pose });
  assert.equal(bridge.readResult({ seq: 3, pose: null }, at), null);
  assert.throws(() => bridge.readResult({ seq: 2, pose }, at), /answered frame 2/);
  assert.throws(() => bridge.readResult({ seq: 3, pose: pose.slice(1) }, at), /seven/);
  assert.throws(() => bridge.readResult({ seq: 3, pose: [1, 2, 3, 0, 0, 0, 2] }, at), /length 2/);
  assert.throws(() => bridge.readResult({ seq: 3, pose, stamp_ns: 1700000000.4 }, at), /outside the frame/);
  assert.throws(() => bridge.readResult({ seq: 3, pose }, { ...at, lastT: 0.4 }), /do not increase/);
});

test('the bridge: a scan is laid into the map by the pose at each point\'s own time', () => {
  // A wall point at (6, 0, 0) seen all through a frame in which the sensor moves and turns.
  const pose = (f) => [2 * f, 1 * f, 0, ...yawPose(0, 0, 0, 0.6 * f).slice(3)];
  const last = { t: 0.1, pose: pose(0) };
  const now = { t: 0.2, pose: pose(1) };
  const { cloud } = fakeFrame(1, 11);
  const view = new DataView(cloud.buffer);
  for (let i = 0; i < 11; i++) {
    transform(inverse(pose(i / 10)), [6, 0, 0]).forEach((v, k) => view.setFloat32(i * 26 + 4 * k, v, true));
    view.setFloat64(i * 26 + 18, (START_SEC + 0.1 + i * 0.01) * 1e9, true);
  }
  const out = bridge.deskew(cloud, now, last);
  for (let i = 0; i < 11; i++) {
    assert.ok(Math.hypot(out[3 * i] - 6, out[3 * i + 1], out[3 * i + 2]) < 1e-3, `point ${i}: ${out.slice(3 * i, 3 * i + 3)}`);
  }
  // With no last estimate: all by this one.
  const rigid = bridge.deskew(cloud, now, null);
  assert.ok(Math.hypot(rigid[30] - 6, rigid[31], rigid[32]) < 1e-3);
  assert.equal(qrot([0, 0, 0, 1], [1, 2, 3])[1], 2);
});

test('the example estimator tracks a lap of the office over the bridge, and the backend builds on it', { skip: (!haveModules && 'run build.sh --node first') || (!haveNumpy && 'needs python3 with numpy') }, async () => {
  const m = await getModules();
  const scene = SCENES.office;
  const platform = PLATFORMS.handheld;
  const start = startOf(scene);
  await withEstimator(['ndt_lio.py', '--port', '0'], async (url) => {
    const client = new bridge.BridgeClient(url, WebSocket);
    await client.start(bridge.sensorsOf(m.LidarSim.cloudFields()));
    const sim = new m.LidarSim(sceneJson(scene), JSON.stringify({ ...platform.options, start, seed: 1 }));
    const recorder = new BagRecorder({ fields: m.LidarSim.cloudFields(), estimator: client.name, maxBytes: 2e7 });
    const odometry = new bridge.BridgeOdometry({ sim, client, recorder });
    const backend = new Backend({ backend: m.backend, backendParams: { ...m.backendParams, ...sceneBackendParams(scene) } });
    const track = new Track(start, platform.options.sensor_height_m);
    const autopilot = new Autopilot(scene.route, { laps: 1, cruise: platform.cruise });
    for (let f = 0; ; f++) {
      const [v, w, done] = autopilot.command(sim.state(), f * 0.1);
      if (done) break;
      const r = await odometry.step(v, w);
      track.addTruth(r.truth);
      for (const o of r.outputs) {
        track.addOutput(o);
        track.addBackend(o.index, backend.add(o));
      }
    }
    odometry.free();
    backend.free();
    sim.free();
    const errors = track.errors();
    report('office/handheld, ndt_lio.py', { errors });
    assert.ok(errors.distance > 100);
    assert.ok(errors.odometry.ate < 0.3, `odometry ATE ${errors.odometry.ate}`);
    assert.ok(errors.slam.ate < 0.3, `SLAM ATE ${errors.slam.ate}`);
    assert.ok(recorder.counts.estimate > 0);
    assert.ok(Buffer.concat(recorder.finish().map((p) => Buffer.from(p))).includes('/estimator/pose'));
  });
});

// --- people and vehicles (movers.js, sensor/src/movers.rs) ----------------------------------------

test('movers start where the page draws them, and their paths are clear in the models too', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const { LidarSim } = await getModules();
  for (const [id, scene] of Object.entries(SCENES)) {
    const mesh = bundledModel(scene);
    const table = JSON.stringify(mesh.materialTable.map(({ color, ...lidar }) => lidar));
    for (const kind of new Set(Object.values(scene.traffic.lanes).map((lane) => lane.shape))) {
      // A platform of the mover's size, to ask where it fits.
      const options = JSON.stringify({ start: startOf(scene), radius_m: SHAPES[kind].radius_m, sensor_height_m: 1.6, max_step_m: 0.3 });
      const sim = LidarSim.withMesh('{}', options, mesh.positions, mesh.indices, mesh.materials, table);
      for (const [name, lane] of Object.entries(scene.traffic.lanes)) {
        if (lane.shape !== kind) continue;
        for (const [x, y] of along(lane.path)) {
          // On the bevelled edge of a kerb there is no floor to ask about: just beside it there is.
          const free = [0, 0.1, -0.1].some((d) => !sim.blocked(x + d, y + d, scene.storey_m ? 0 : undefined));
          assert.ok(free, `${id}/${name}: blocked at (${x.toFixed(1)}, ${y.toFixed(1)})`);
        }
      }
      const spec = sceneMovers(scene, MAX_MOVERS, 3);
      sim.setMovers(JSON.stringify(spec));
      const [mine, theirs] = [startStates(spec, () => 0), sim.movers()];
      for (let i = 0; i < mine.length; i++) {
        if (i % 6 === 2) assert.ok(theirs[i] > -1e-6 && theirs[i] < 0.3, `${id}: on the ground, ${theirs[i]}`);
        else assert.ok(Math.abs(mine[i] - theirs[i]) < 1e-6, `${id}: number ${i}, ${mine[i]} or ${theirs[i]}`);
      }
      sim.free();
    }
  }
});

test('road tunnel: cars overtake the cart in the other lane', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const { LidarSim } = await getModules();
  const scene = SCENES.tunnel;
  const { options, cruise } = PLATFORMS.cart;
  const count = 6;
  const sim = sceneSim(LidarSim, scene, sceneJson(scene), JSON.stringify({ ...options, start: startOf(scene), seed: 1 }));
  sim.setMovers(JSON.stringify(sceneMovers(scene, count, 1)));
  const autopilot = new Autopilot(scene.route, { laps: 1, cruise });
  const behind = new Set();
  let overtaken = 0;
  // Through the first bore; the platform goes along x there.
  for (let f = 0; f < 550; f++) {
    const [v, w] = autopilot.command(sim.state(), f * 0.1);
    sim.step(v, w);
    assert.ok(!sim.collided(), `ran into a car at ${f / 10} s`);
    const [x, y, yaw] = sim.state();
    if (x < 0 || Math.abs(yaw) > 0.1) continue;
    const cars = sim.movers();
    for (let i = 0; i < count; i++) {
      const dx = cars[6 * i] - x;
      if (Math.abs(cars[6 * i + 1] - y) > 5) behind.delete(i);
      else if (dx < -3) behind.add(i);
      else if (dx > 3 && behind.delete(i)) overtaken += 1;
    }
  }
  sim.free();
  assert.ok(overtaken >= 1, 'no car overtook');
});

test('the LiDAR sees the bodies that the page draws', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const { LidarSim } = await getModules();
  for (const [kind, all] of Object.entries(KINDS)) {
    for (const name of Object.keys(all)) {
      // Alone on a plane, waiting as the platform is in its way, 4 m off.
      const scan = (shape) => {
        const sim = new LidarSim(JSON.stringify({ boxes: [], cylinders: [] }), JSON.stringify({ start: [0, 0, 0], seed: 1, range_noise_m: 0, sensor_height_m: 1 }));
        if (shape) sim.setMovers(JSON.stringify({ shapes: { it: shape }, movers: [{ shape: 'it', path: [[4, -30], [4, 30]], start_m: 30, speed_m_s: 0.001 }] }));
        const cloud = (sim.step(0, 0), Array.from(sim.worldPoints()));
        sim.free();
        return cloud;
      };
      const mesh = { ...SHAPES[kind], ...body(kind, name) };
      const points = scan(mesh);
      let on = 0;
      for (let i = 0; i < points.length; i += 3) if (points[i] > 2 && points[i] < 6.5 && Math.abs(points[i + 1]) < 3 && points[i + 2] > 0.1) on += 1;
      assert.ok(on > 40, `${kind} ${name}: ${on} points`);
    }
  }
});

test('office, handheld: people in the corridor are scanned and do not stop the run', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const [alone, among] = [0, MAX_MOVERS].map((movers) => run({ scene: 'office', platform: 'handheld', laps: 1, seconds: 30, movers }));
  const [a, b] = [await alone, await among];
  report('office/handheld among 12 people', b);
  assert.ok(!b.collided, 'ran into someone');
  assert.notDeepEqual(a.poses, b.poses);
  assert.ok(b.errors.odometry.ate < 0.1, `odometry ATE ${b.errors.odometry.ate}`);
});

test('road tunnel: the points on the cars are found and little else, and without cars next to nothing', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const model = bundledModel(SCENES.tunnel);
  const drive = async (movers) => {
    const count = { on: 0, found: 0, off: 0, wrong: 0 };
    let before = null;
    const watch = (sim, r, frame) => {
      const cars = sim.movers();
      for (let i = 0; frame > 30 && i < r.left.length; i++) {
        let on = false;
        for (let c = 0; c < cars.length && !on; c += 6) {
          const [dx, dy, dz] = [0, 1, 2].map((k) => r.scan[3 * i + k] - cars[c + k]);
          const [cos, sin] = [Math.cos(cars[c + 3]), Math.sin(cars[c + 3])];
          const way = Math.hypot(cars[c] - before[c], cars[c + 1] - before[c + 1]);  // over the scan
          const along = cos * dx + sin * dy;
          on = along > -2.5 - way && along < 2.5 && Math.abs(cos * dy - sin * dx) < 1.1 && dz > 0.08 && dz < 2.3;
        }
        count[on ? 'on' : 'off'] += 1;
        if (r.left[i]) count[on ? 'found' : 'wrong'] += 1;
      }
      before = cars;
    };
    const r = await run({ scene: 'tunnel', platform: 'cart', model, seconds: 15, backend: false, movers, moving: new MovingPoints(), watch });
    assert.ok(r.errors.odometry.ate < 0.3, `odometry ATE ${r.errors.odometry.ate}`);
    console.log(`# ${movers} cars: found ${count.found} of ${count.on} points on them, and ${count.wrong} of ${count.off} others`);
    return count;
  };
  const cars = await drive(8);
  assert.ok(cars.on > 10000 && cars.found > 0.85 * cars.on, `found ${cars.found} of ${cars.on} points on cars`);
  assert.ok(cars.wrong < 0.01 * cars.off, `took ${cars.wrong} of ${cars.off} other points for moving`);
  const none = await drive(0);
  assert.ok(none.wrong < 0.005 * none.off, `took ${none.wrong} of ${none.off} points for moving where nothing moves`);
});

test('office, handheld: the scan window and the spoofer change while it runs, and the run goes on', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const { OFF, applyTo } = Interference;
  const at = {
    50: { ...OFF, spoof: 'phantom', spoofRange: 3 },
    80: { ...OFF, fov: 180, maxRange: 12 },
    110: { ...OFF, maxRange: 2, elevation: [51, 52] },  // next to nothing left
    115: OFF,
  };
  const seen = [];
  const plain = [];
  const options = { scene: 'office', platform: 'handheld', laps: 1, seconds: 14, backend: false };
  await run({ ...options, watch: (sim, r) => { plain.push(r.scan.length / 3); assert.equal(r.plain.length, 0); } });
  const r = await run({
    ...options,
    before: (sim, f) => { if (at[f]) applyTo(sim, at[f]); },
    watch: (sim, r) => seen.push({ points: r.scan.length / 3, whole: r.plain.length / 3, fake: r.spoofed.filter((m) => m).length }),
  });
  assert.equal(seen.length, 140);
  seen.forEach(({ points, whole, fake }, f) => {
    assert.equal(whole, f >= 50 && f < 115 ? plain[f] : 0, `frame ${f}: the scan as it would be`);
    assert.equal(fake > 0, f >= 50 && f < 80, `frame ${f}: ${fake} spoofed points`);
    if (f < 50 || f >= 115) assert.equal(points, plain[f], `frame ${f}`);
    if (f >= 80 && f < 110) assert.ok(points > 1000 && points < plain[f] * 0.75, `frame ${f}: ${points} of ${plain[f]}`);
    if (f >= 110 && f < 115) assert.ok(points < 500, `frame ${f}: ${points}`);
  });
  assert.ok(r.poses.every(Number.isFinite));
});

test('office, handheld: the guard finds spoofed returns, spares the others and lets go when they stop', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const { OFF, applyTo } = Interference;
  const [ON_AT, OFF_AT, FRAMES] = [50, 200, 300];
  const drive = async (settings, guard) => {
    const count = { fake: 0, found: 0, real: 0, wrong: 0, last: 0, lastWrong: 0 };
    const r = await run({
      scene: 'office', platform: 'handheld', laps: 1, seconds: FRAMES / 10, backend: false, seed: 4, guard,
      before: (sim, f) => { if (f === ON_AT) applyTo(sim, settings); if (f === OFF_AT) applyTo(sim, OFF); },
      watch: (sim, { spoofed, doubted }, f) => {
        for (let i = 0; doubted && i < doubted.length; i++) {
          count[spoofed[i] ? 'fake' : 'real'] += 1;
          if (doubted[i]) count[spoofed[i] ? 'found' : 'wrong'] += 1;
          if (f >= FRAMES - 20) { count.last += 1; count.lastWrong += doubted[i]; }
        }
      },
    });
    return { ...count, ate: r.errors.odometry.ate };
  };
  const shift = { ...OFF, spoof: 'shift', spoofRange: 3 };
  const bare = await drive(shift, null);
  const guarded = await drive(shift, new ScanGuard());
  const phantom = await drive({ ...OFF, spoof: 'phantom', spoofRange: 3 }, new ScanGuard());
  const none = await drive(OFF, new ScanGuard());
  console.log(`# shift: ATE ${bare.ate.toFixed(3)} -> ${guarded.ate.toFixed(3)} m, found ${guarded.found} of ${guarded.fake}, wrong ${guarded.wrong} of ${guarded.real}; `
    + `phantom: found ${phantom.found} of ${phantom.fake}, wrong ${phantom.wrong} of ${phantom.real}; none: wrong ${none.wrong} of ${none.real}`);
  for (const r of [guarded, phantom]) {
    assert.ok(r.fake > 10000 && r.found > 0.85 * r.fake, `found ${r.found} of ${r.fake}`);
    assert.ok(r.lastWrong < 0.1 * r.last, `${r.lastWrong} of ${r.last} still distrusted 8 s after it stopped`);
  }
  assert.ok(guarded.ate < 0.5 * bare.ate, `ATE ${bare.ate} -> ${guarded.ate}`);
  assert.ok(none.wrong < 0.02 * none.real, `distrusted ${none.wrong} of ${none.real} true points`);
});

test('office, wheeled: the wary brake stops before a crate that a spoofer hides on the way, and does nothing else', { skip: !haveModules && 'run build.sh --node first' }, async () => {
  const { OFF, applyTo } = Interference;
  const { options } = PLATFORMS.wheeled;
  const drive = async (wary, settings, seconds, crate = true) => {
    const brake = new Brake({ sensorHeight: options.sensor_height_m, radius: options.radius_m, wary });
    let slow = 0;
    const r = await run({
      scene: 'office', platform: 'wheeled', laps: 1, seconds, backend: false, seed: 4, brake, crate,
      before: (sim, f) => { if (f === 120) applyTo(sim, settings); },
      watch: () => { slow += brake.slow; },
    });
    const at = r.truth.truth.at(-1).pose;
    const { center, size } = withCrate(SCENES.office, crateFor(PLATFORMS.wheeled)).crate;
    return { collided: r.collided, slow, gap: center[0] - size[0] / 2 - options.radius_m - at[0] };
  };
  const remove = { ...OFF, spoof: 'remove' };
  const shift = { ...OFF, spoof: 'shift', spoofRange: 3 };
  const plain = await drive(true, OFF, 24);
  assert.ok(!plain.collided && plain.slow === 0 && plain.gap > 0.25 && plain.gap < 0.45, JSON.stringify(plain));
  const seen = await drive(false, remove, 24);
  assert.ok(seen.collided, JSON.stringify(seen));
  for (const settings of [remove, shift]) {
    const wary = await drive(true, settings, 50);
    console.log(`# ${settings.spoof}: stopped ${wary.gap.toFixed(2)} m before the crate`);
    assert.ok(!wary.collided && wary.slow > 100 && wary.gap > 0.1 && wary.gap < 0.45, JSON.stringify(wary));
  }
  const open = await drive(true, OFF, 42, false);  // round the first corner
  assert.ok(!open.collided && open.slow === 0 && open.gap < -15, JSON.stringify(open));
});
