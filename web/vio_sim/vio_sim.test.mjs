// Headless checks of the simulator's world: scenes build, camera paths start
// at rest and stay inside their scene, the true IMU matches gravity at rest,
// lens distortion inverts, and people stay on their routes.
// Run: node web/vio_sim/vio_sim.test.mjs
import test from "node:test";
import assert from "node:assert/strict";
import { Builder, SCENES, personAt } from "./scenes.js";
import { GRAVITY, Motion, mat } from "./world.js";
import { LENSES, Lens } from "./render.js";
import { hasMaterial, Materials } from "./textures.js";

const IMU_RATE = 240;

// Materials without a DOM: every known name gets an index.
class StubMaterials {
  constructor() {
    this.index = new Map();
  }
  isTile(name) {
    return Materials.prototype.isTile(name);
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

// Inspect every quad, including detail omitted from the map's box outlines.
function roomSurfaces() {
  const b = new Builder(new StubMaterials()), surfaces = [];
  const quad = b.quad.bind(b);
  b.quad = (tl,tr,br,bl,material,tile) => {
    const corners = [tl,tr,br,bl];
    surfaces.push({ material, min: [0,1,2].map(i => Math.min(...corners.map(p => p[i]))), max: [0,1,2].map(i => Math.max(...corners.map(p => p[i]))) });
    quad(tl,tr,br,bl,material,tile);
  };
  SCENES.room.build(b);
  return surfaces;
}

test("living room preserves the full camera clearance volume", () => {
  for (const {material,min,max} of roomSurfaces()) {
    const intrudes = min[0] < 3.3 && max[0] > -3.3 && min[1] < 2.7 && max[1] > -2.7 && min[2] < 2.7 && max[2] > 0.8;
    assert.ok(!intrudes, `${material} enters camera volume: ${min} / ${max}`);
    assert.ok(min[0] >= -5 && max[0] <= 5 && min[1] >= -4 && max[1] <= 4 && min[2] >= 0 && max[2] <= 3, `${material} outside room`);
  }
});

test("living room pedestrian routes have body clearance from furniture", () => {
  const surfaces = roomSurfaces().filter(s => s.max[2] > 0.02 && s.min[2] < 1.85);
  for (const route of SCENES.room.people) for (let i=0;i<=120;i++) {
    const p = route.a.map((a,j) => a+(route.b[j]-a)*i/120);
    for (const {material,min,max} of surfaces) {
      // 0.30 m encloses the person's shoulders and leg motion in any heading.
      const overlaps = p[0]+0.30 > min[0] && p[0]-0.30 < max[0] && p[1]+0.30 > min[1] && p[1]-0.30 < max[1];
      assert.ok(!overlaps, `${material} obstructs pedestrian at ${p}`);
    }
  }
});


test("living room large surfaces use single-image UVs and distinct seeds", () => {
  const materials = new StubMaterials(), b = new Builder(materials);
  SCENES.room.build(b);
  const selected = [...materials.index].filter(([name]) => /^(roomPlaster(?:Side)?#|roomCeiling$|roomFloor$|roomRug$|roomCurtain#|roomGardenWindow#|roomRadiatorCover$)/.test(name));
  assert.equal(selected.filter(([name]) => name.startsWith("roomPlaster")).length, 4);
  assert.equal(selected.filter(([name]) => name.startsWith("roomCurtain#")).length, 20);
  assert.equal(selected.length, 30); // walls, ceiling, floor, rug, pleats, two windows and cover
  const expectedUV = [[0,0], [1,0], [1,1], [0,0], [1,1], [0,1]];
  for (const [name, index] of selected) {
    assert.equal(materials.isTile(name), false, `${name}: material must not repeat`);
    const vertices = b.batches.get(index);
    for (let q = 0; q < vertices.length; q += 48) {
      for (let v = 0; v < 6; v++) {
        assert.deepEqual(vertices.slice(q + v * 8 + 3, q + v * 8 + 5), expectedUV[v], `${name}: full image per quad`);
      }
    }
  }
});

test("living room distributes distinct eye-height wall details on all four walls", () => {
  const walls = [new Set(), new Set(), new Set(), new Set()];
  for (const {material, min, max} of roomSurfaces()) {
    if (!/^(frame#|window#|roomGardenWindow#|door#|roomClock$|roomTV$)/.test(material)) continue;
    const z = (min[2] + max[2]) / 2;
    if (z < 0.9 || z > 2.4) continue;
    if (max[1] < -3.9) walls[0].add(material);
    if (min[0] > 4.9) walls[1].add(material);
    if (min[1] > 3.8) walls[2].add(material);
    if (max[0] < -4.7) walls[3].add(material);
  }
  for (const [i, details] of walls.entries()) assert.ok(details.size >= 5, `wall ${i}: only ${details.size} distinct details`);
});


test("living room initialization wall has compact windows and irregular curtain folds", () => {
  const surfaces = roomSurfaces();
  const windows = surfaces.filter(s => s.material.startsWith("roomGardenWindow#"));
  assert.equal(windows.length, 2);
  for (const [i, {min, max}] of windows.entries()) {
    assert.ok(Math.abs(max[0] - min[0] - 1.6) < 1e-9);
    assert.ok(Math.abs(max[2] - min[2] - 1.4) < 1e-9);
    assert.ok(Math.abs((min[0] + max[0]) / 2 - [-1.8, 1.4][i]) < 1e-9);
  }
  const folds = surfaces.filter(s => s.material.startsWith("roomCurtain#") && s.max[1] === s.min[1]);
  // Front and back faces have equal widths; at least five widths must remain.
  const widths = new Set(folds.map(s => (s.max[0] - s.min[0]).toFixed(4)));
  assert.ok(widths.size >= 5, "curtains must not become identical vertical stripes");
  assert.equal(surfaces.filter(s => s.material === "roomRadiatorCover").length, 1);
  assert.ok(!surfaces.some(s => s.material === "roomTrim#6"), "old repeating radiator fins must stay removed");
});

test("JPEG round trip: near-lossless at quality 100, lossy at 30, flat stays flat", async () => {
  const { jpegRoundTrip } = await import("./codec.js");
  const W = 37, H = 21, img = new Uint8Array(W * H);
  for (let i = 0; i < img.length; i++) img[i] = (i * 37 + ((i / W) | 0) * 11) % 256;
  const hi = jpegRoundTrip(Uint8Array.from(img), W, H, 100);
  const lo = jpegRoundTrip(Uint8Array.from(img), W, H, 30);
  const err = (a) => a.reduce((s, v, i) => s + Math.abs(v - img[i]), 0) / img.length;
  assert.ok(err(hi) < 1, `quality 100 error ${err(hi)}`);
  assert.ok(err(lo) > 5 * err(hi) + 5, `quality 30 error ${err(lo)}`);
  const flat = jpegRoundTrip(new Uint8Array(64).fill(90), 8, 8, 50);
  assert.ok(flat.every((v) => v === 90));
});
