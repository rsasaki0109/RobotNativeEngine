// Headless checks of the simulator's world: scenes build, camera paths start
// at rest and stay inside their scene, the true IMU matches gravity at rest,
// lens distortion inverts, and people stay on their routes.
// Run: node web/vio_sim/vio_sim.test.mjs
import test from "node:test";
import assert from "node:assert/strict";
import { Builder, SCENES, personAt } from "./scenes.js";
import { GRAVITY, Motion, mat } from "./world.js";
import { LENSES, Lens } from "./render.js";
import { hasMaterial } from "./textures.js";

const IMU_RATE = 240;

// Materials without a DOM: every known name gets an index.
class StubMaterials {
  constructor() {
    this.index = new Map();
  }
  isTile() {
    return false;
  }
  get(name) {
    assert.ok(hasMaterial(name), `no material ${name}`);
    if (!this.index.has(name)) this.index.set(name, this.index.size);
    return this.index.get(name);
  }
}

const finite = (v) => v.every(Number.isFinite);

test("every scene builds finite, non-empty geometry", () => {
  for (const [key, scene] of Object.entries(SCENES)) {
    if (scene.splat) continue; // a captured scene: its gaussians come from a file
    const b = new Builder(new StubMaterials());
    scene.build(b);
    let n = 0;
    for (const verts of b.batches.values()) {
      assert.equal(verts.length % 8, 0, `${key}: vertex layout`);
      assert.ok(verts.every(Number.isFinite), `${key}: finite vertices`);
      n += verts.length / 8;
    }
    assert.ok(n > 100, `${key}: ${n} vertices`);
  }
});

test("every path starts at rest and stays inside its scene", () => {
  for (const [key, scene] of Object.entries(SCENES)) {
    const [x0, y0, z0, x1, y1, z1] = scene.bounds;
    for (const [name, path] of Object.entries(scene.paths)) {
      const m = new Motion({ path, manual: scene.manual, imuRate: IMU_RATE, controls: { speed: 1, shakeAmp: 1 } });
      const first = m.pose(0);
      for (let k = 1; k < IMU_RATE * 0.9; k++) {
        const q = m.pose(k);
        assert.deepEqual(q.p, first.p, `${key}/${name}: still at step ${k}`);
      }
      for (let k = 0; k < IMU_RATE * 60; k += 4) {
        const { p, R } = m.pose(k);
        assert.ok(finite(p) && finite(R), `${key}/${name}: finite pose at step ${k}`);
        const inside = p[0] > x0 && p[0] < x1 && p[1] > y0 && p[1] < y1 && p[2] > z0 && p[2] < z1;
        assert.ok(inside, `${key}/${name}: camera at ${p.map((v) => v.toFixed(2))} outside the scene at ${(k / IMU_RATE).toFixed(1)} s`);
        m.forget(k - 2);
      }
    }
  }
});

test("the true IMU reads gravity and no rotation at rest", () => {
  const scene = SCENES.room;
  const path = Object.values(scene.paths)[0];
  const m = new Motion({ path, manual: scene.manual, imuRate: IMU_RATE, controls: { speed: 1, shakeAmp: 1 } });
  const { gyro, accel } = m.imuTrue(10);
  assert.ok(Math.hypot(...gyro) < 1e-9, `gyro ${gyro}`);
  assert.ok(Math.abs(Math.hypot(...accel) - GRAVITY) < 1e-9, `accel ${accel}`);
  // Specific force points up in the world.
  const Rb = mat.mul(m.pose(10).R, [1, 0, 0, 0, -1, 0, 0, 0, -1]);
  const up = mat.apply(Rb, accel);
  assert.ok(Math.abs(up[2] - GRAVITY) < 1e-9, `world accel ${up}`);
});

test("lens distortion inverts over the image", () => {
  const k = { fx: 250, fy: 250, cx: 159.5, cy: 119.5 };
  for (const [name, d] of Object.entries(LENSES)) {
    const lens = new Lens(320, 240, k, d);
    for (const [u, v] of [[0, 0], [319, 0], [0, 239], [319, 239], [160, 120], [80, 200]]) {
      const xd = (u - k.cx) / k.fx, yd = (v - k.cy) / k.fy;
      const [xu, yu] = lens.undistort(xd, yd);
      const [xr, yr] = lens.distort(xu, yu);
      assert.ok(Math.hypot(xr - xd, yr - yd) * k.fx < 1e-3, `${name}: pixel (${u}, ${v})`);
    }
  }
});

test("people stay on their routes", () => {
  for (const [key, scene] of Object.entries(SCENES)) {
    for (const route of scene.people ?? []) {
      const L = Math.hypot(route.b[0] - route.a[0], route.b[1] - route.a[1]);
      for (let t = 0; t < 120; t += 0.37) {
        const { p } = personAt(route, t);
        const da = Math.hypot(p[0] - route.a[0], p[1] - route.a[1]);
        const db = Math.hypot(p[0] - route.b[0], p[1] - route.b[1]);
        assert.ok(Math.abs(da + db - L) < 1e-9, `${key}: off the route at ${t} s`);
      }
    }
  }
});
