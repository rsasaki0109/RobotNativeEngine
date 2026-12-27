// Headless checks of the simulator's world: scenes build, camera paths start
// at rest and stay inside their scene, the true IMU matches gravity at rest,
// lens distortion inverts, and people stay on their routes.
// Run: node web/vio_sim/vio_sim.test.mjs
import test from "node:test";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { Builder, SCENES, personAt } from "./scenes.js";
import { GRAVITY, IMU_FROM_CAM, IMU_FROM_CAM_POSE, Motion, START_STILL_S, gaussian, mat, rng } from "./world.js";
import { EurocRecorder, crc32, quatFromMat, zlib } from "./euroc.js";
import { inflateSync } from "node:zlib";
import { BridgeVio, encodeFrame, sensorsOf } from "./bridge.js";
import { haveNumpy, serveCode, withEstimator } from "../bridge/testing.mjs";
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
      for (let k = 1; k < IMU_RATE * START_STILL_S; k++) {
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

test("the living room's quick turns are quick, and slow in between", () => {
  const { pose } = SCENES.room.paths.turns, dt = 1 / IMU_RATE;
  const rate = (s) => Math.abs(pose(s + dt).yaw - pose(s).yaw) / dt;
  let quick = 0, top = 0, stepMax = 0;
  for (let s = 0; s < 40; s += dt) {
    top = Math.max(top, rate(s));
    stepMax = Math.max(stepMax, Math.abs(rate(s + dt) - rate(s)) / dt);
    if (rate(s) > 1) quick += dt;
  }
  assert.ok(top > 1.05 && top < 1.3, `turns at ${top.toFixed(2)} rad/s`);
  assert.ok(rate(4) < 0.1 && rate(9) < 0.1, "walks straight between the turns");
  assert.ok(quick > 8 && quick < 16, `${quick.toFixed(1)} s of 40 turning`);
  assert.ok(stepMax < 10, `eases in and out: ${stepMax.toFixed(1)} rad/s²`);
});

test("no path outruns the speed at which the watchdog takes the VIO for lost", () => {
  for (const [id, scene] of Object.entries(SCENES)) {
    for (const [name, path] of Object.entries(scene.paths)) {
      let top = 0;
      const dt = 1 / 30;
      for (let s = 0; s < 60; s += dt) {
        const [a, b] = [path.pose(s).p, path.pose(s + dt).p];
        top = Math.max(top, Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / dt);
      }
      const limit = path.maxSpeed ?? 3; // visloc-rs's Watchdog::max_speed_m_s
      assert.ok(top < limit, `${id}/${name}: ${top.toFixed(1)} m/s of ${limit}`);
    }
  }
});

test("a path's own default for the told noise is one the page offers", async () => {
  const html = await readFile(new URL("./index.html", import.meta.url), "utf8");
  const select = html.match(/<select id="s-toldnoise">[\s\S]*?<\/select>/)[0];
  const options = [...select.matchAll(/value="(\w+)"/g)].map((m) => m[1]);
  assert.deepEqual(options, ["sensor", "app"]);
  for (const [id, scene] of Object.entries(SCENES)) {
    for (const [name, path] of Object.entries(scene.paths)) {
      if (path.toldNoise !== undefined) assert.ok(options.includes(path.toldNoise), `${id} ${name}`);
    }
  }
  assert.equal(SCENES.street.paths.drive.toldNoise, "app");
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

test("a hand sways from the start, by centimetres, and only when asked to", () => {
  const scene = SCENES.street, path = scene.paths.crowd;
  const motion = (sway) => new Motion({ path, manual: scene.manual, imuRate: IMU_RATE, sway, controls: { speed: 1, shakeAmp: 1 } });
  const still = motion(0), hand = motion(1);
  let far = 0, turned = 0, fast = 0;
  for (let k = 1; k < IMU_RATE * 20; k++) {
    const a = still.pose(k), b = hand.pose(k);
    far = Math.max(far, Math.hypot(...b.p.map((v, i) => v - a.p[i])));
    turned = Math.max(turned, Math.hypot(...mat.log(mat.mul(mat.t(a.R), b.R))));
    if (k < IMU_RATE * 0.9) fast = Math.max(fast, Math.hypot(...hand.imuTrue(k).accel) - GRAVITY);
  }
  assert.ok(far > 0.01 && far < 0.04, `${(far * 100).toFixed(1)} cm`);
  assert.ok(turned > 0.005 && turned < 0.04, `${turned.toFixed(3)} rad`);
  // Calm enough to pass for a phone held still.
  assert.ok(fast > 0.01 && fast < 0.8, `${fast.toFixed(2)} m/s² at rest`);
});

test("the crowd crosses in front of the camera and clear of the parked cars", () => {
  const { paths, people } = SCENES.street;
  assert.equal(paths.crowd.people.length, people.length);
  const car = { x: [-37.1, -32.9], y: [-3.95, -2.25] };
  for (const { a, b } of paths.crowd.people) {
    const inY = a[1] + 0.3 > car.y[0] && a[1] - 0.3 < car.y[1];
    const inX = Math.max(a[0], b[0]) + 0.3 > car.x[0] && Math.min(a[0], b[0]) - 0.3 < car.x[1];
    assert.ok(!(inX && inY), `a person walks through a car at y ${a[1]}`);
    assert.ok(a[1] - paths.crowd.pose(0).p[1] > 1.5, "keeps clear of the camera");
  }
});

test("people stay on their routes", () => {
  for (const [key, scene] of Object.entries(SCENES)) {
    for (const route of [...(scene.people ?? []), ...Object.values(scene.paths).flatMap((p) => p.people ?? [])]) {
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

// ------------------------------------------------------------ EuRoC export

/** The entries of a stored ZIP, read back from its central directory. */
function readZip(bytes) {
  const v = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const end = bytes.length - 22;
  assert.equal(v.getUint32(end, true), 0x06054b50, "end of central directory");
  const n = v.getUint16(end + 10, true);
  let o = v.getUint32(end + 16, true);
  const out = new Map();
  for (let i = 0; i < n; i++) {
    assert.equal(v.getUint32(o, true), 0x02014b50, "central directory entry");
    const crc = v.getUint32(o + 16, true), size = v.getUint32(o + 24, true);
    const nameLen = v.getUint16(o + 28, true), local = v.getUint32(o + 42, true);
    const name = new TextDecoder().decode(bytes.subarray(o + 46, o + 46 + nameLen));
    assert.equal(v.getUint32(local, true), 0x04034b50, `${name}: local header`);
    const start = local + 30 + v.getUint16(local + 26, true);
    const data = bytes.subarray(start, start + size);
    assert.equal(crc32(data), crc, `${name}: CRC`);
    out.set(name, data);
    o += 46 + nameLen;
  }
  return out;
}

/** The pixels of an 8-bit greyscale PNG with filter type 0 rows. */
function readPng(png) {
  const v = new DataView(png.buffer, png.byteOffset, png.byteLength);
  const w = v.getUint32(16), h = v.getUint32(20);
  assert.equal(png[24], 8);
  assert.equal(png[25], 0);
  let o = 8, idat = [];
  while (o < png.length) {
    const len = v.getUint32(o), type = String.fromCharCode(...png.subarray(o + 4, o + 8));
    assert.equal(crc32(png.subarray(o + 4, o + 8 + len)), v.getUint32(o + 8 + len), `${type} CRC`);
    if (type === "IDAT") idat.push(png.subarray(o + 8, o + 8 + len));
    o += 12 + len;
  }
  const raw = inflateSync(Buffer.concat(idat));
  const px = new Uint8Array(w * h);
  for (let y = 0; y < h; y++) {
    assert.equal(raw[y * (w + 1)], 0, "filter none");
    px.set(raw.subarray(y * (w + 1) + 1, (y + 1) * (w + 1)), y * w);
  }
  return { w, h, px };
}

test("CRC-32 and the stored zlib fallback match the reference", async () => {
  assert.equal(crc32(new TextEncoder().encode("123456789")), 0xcbf43926);
  const data = Uint8Array.from({ length: 70000 }, (_, i) => (i * 31) & 0xff);
  const saved = globalThis.CompressionStream;
  try {
    globalThis.CompressionStream = undefined; // the fallback: stored blocks
    assert.deepEqual(new Uint8Array(inflateSync(await zlib(data))), data);
  } finally {
    globalThis.CompressionStream = saved;
  }
  assert.deepEqual(new Uint8Array(inflateSync(await zlib(data))), data);
});

test("quaternions from rotation matrices round-trip", () => {
  for (const w of [[0, 0, 0], [0.3, -0.2, 0.1], [3.1, 0, 0], [0, 3.1, 0.05], [0.01, 0.02, -3.13]]) {
    const R = mat.exp(w), q = quatFromMat(R);
    assert.ok(Math.abs(Math.hypot(...q) - 1) < 1e-12);
    assert.ok(q[0] >= 0);
    const back = mat.fromQuat(q);
    assert.ok(back.every((v, i) => Math.abs(v - R[i]) < 1e-9), `${w}`);
  }
});

test("a recording packs as a EuRoC dataset that reads back exactly", async () => {
  const W = 16, H = 12, rate = 240;
  const rig = {
    width: W, height: H, fx: 10, fy: 10, cx: 7.5, cy: 5.5, distortion: [0.05, -0.02, 0.0005, -0.0008],
    imuFromCamera: [0, 1, 0, 0, 0, 0, 0], imuRateHz: rate, frameRateHz: 30,
    accelNoise: 2e-3, gyroNoise: 1.7e-4, accelBiasWalk: 3e-3, gyroBiasWalk: 1.9e-5,
  };
  const rec = new EurocRecorder({ rig, info: { scenario: { scene: "test", seed: 1 } }, maxFrames: 5 });
  const scene = SCENES.room;
  const m = new Motion({ path: Object.values(scene.paths)[0], manual: scene.manual, imuRate: rate, controls: { speed: 1, shakeAmp: 1 } });
  const ns = (k) => Math.round((1 + k / rate) * 1e9);
  const frames = [];
  for (let k = 1; k <= 8 * 10; k++) {
    const t = m.imuTrue(k), b = m.pose(k);
    rec.addImu([ns(k), ...t.gyro, ...t.accel]);
    rec.addTruth(ns(k), b.p, mat.mul(b.R, IMU_FROM_CAM), [0, 0, 0], [1e-3, 0, 0], [0, 0, 0.01]);
    if (k % 8 === 0) {
      const gray = Uint8Array.from({ length: W * H }, (_, i) => (i * 7 + k) & 0xff);
      if (rec.addFrame(ns(k), gray)) {
        frames.push([ns(k), gray]);
        rec.addTruthCam(ns(k), b.p, b.R);
        rec.addEstimate(ns(k), [1, 0, 0, 0, ...b.p]);
      }
    }
  }
  assert.equal(frames.length, 5);
  assert.ok(rec.full, "stops at maxFrames");
  const parts = await rec.zip();
  const files = readZip(Buffer.concat(parts.map((p) => Buffer.from(p.buffer, p.byteOffset, p.length))));
  const txt = (name) => new TextDecoder().decode(files.get(name));
  const rows = (name) => txt(name).trim().split("\n");

  const cam = rows("mav0/cam0/data.csv");
  assert.equal(cam[0], "#timestamp [ns],filename");
  assert.equal(cam.length, 1 + frames.length);
  for (const [i, [t, gray]] of frames.entries()) {
    assert.equal(cam[i + 1], `${t},${t}.png`);
    const png = readPng(files.get(`mav0/cam0/data/${t}.png`));
    assert.deepEqual([png.w, png.h], [W, H]);
    assert.deepEqual(png.px, gray, "frame pixels");
  }

  const imu = rows("mav0/imu0/data.csv");
  assert.ok(imu[0].startsWith("#timestamp [ns],w_RS_S_x"));
  // Recording stops with the frames: IMU up to the frame that no longer fit
  // (step 48, the sixth).
  assert.equal(imu.length - 1, 48);
  const first = imu[1].split(",").map(Number);
  assert.equal(first[0], ns(1));
  assert.ok(Math.abs(Math.hypot(first[4], first[5], first[6]) - GRAVITY) < 1e-6, "at rest the IMU reads g");
  assert.ok(Math.hypot(first[1], first[2], first[3]) < 1e-9, "and no rotation");

  const gt = rows("mav0/state_groundtruth_estimate0/data.csv");
  assert.equal(gt.length, imu.length);
  for (const line of gt.slice(1)) {
    const v = line.split(",").map(Number);
    assert.equal(v.length, 17);
    assert.ok(Math.abs(Math.hypot(v[4], v[5], v[6], v[7]) - 1) < 1e-9, "unit quaternion");
  }

  const yaml = txt("mav0/cam0/sensor.yaml");
  assert.match(yaml, /resolution: \[16, 12\]/);
  assert.match(yaml, /intrinsics: \[10, 10, 7\.5, 5\.5\]/);
  assert.match(yaml, /data: \[1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1\]/, "T_BS = R_imu_cam");
  assert.match(txt("mav0/imu0/sensor.yaml"), /rate_hz: 240/);
  assert.equal(rows("groundtruth_cam0_tum.txt").length, 1 + frames.length);
  assert.equal(rows("visloc_cam0_tum.txt").length, 1 + frames.length);
  const info = JSON.parse(txt("rne_vio_sim.json"));
  assert.equal(info.frames, frames.length);
  assert.equal(info.truncated, true);
  assert.equal(info.scenario.scene, "test");

  // The same recording packs to the same bytes.
  const again = await rec.zip();
  assert.deepEqual(Buffer.concat(again), Buffer.concat(parts));
});

// ------------------------------------------------------------ settings links (share.js)

/** Just enough of a document for share.js: controls by id, with input/change events. */
function fakeDocument(controls) {
  class Event { constructor(type) { this.type = type; } }
  const els = new Map();
  const doc = { defaultView: { Event }, getElementById: (id) => els.get(id) ?? null };
  for (const c of controls) {
    const el = { listeners: [], value: "", checked: false, min: "", max: "", step: "", ...c };
    el.tagName = c.options ? "SELECT" : "INPUT";
    el.dispatchEvent = (e) => { for (const [type, f] of el.listeners) if (type === e.type) f(e); };
    el.addEventListener = (type, f) => el.listeners.push([type, f]);
    els.set(c.id, el);
  }
  return doc;
}
const opts = (...v) => v.map((value) => ({ value }));

function pageDoc() {
  const doc = fakeDocument([
    { id: "s-scene", options: opts("room", "corridor"), value: "room" },
    { id: "s-path", options: opts("orbit", "walk"), value: "orbit" },
    { id: "s-fov", type: "range", min: "50", max: "100", step: "5", value: "70" },
    { id: "s-seed", type: "number", min: "0", max: "999", value: "1" },
    { id: "l-ae", type: "checkbox", checked: true },
  ]);
  // Like the page: each scene has its own paths.
  const paths = { room: ["orbit", "walk"], corridor: ["forward", "side"] };
  doc.getElementById("s-scene").addEventListener("input", () => {
    const el = doc.getElementById("s-path");
    el.options = opts(...paths[doc.getElementById("s-scene").value]);
    el.value = el.options[0].value;
  });
  return doc;
}
const IDS = ["s-scene", "s-path", "s-fov", "s-seed", "l-ae"];

test("a settings link round-trips, setting dependent selects in order", async () => {
  const share = await import("./share.js");
  const a = pageDoc();
  Object.assign(a.getElementById("s-scene"), { value: "corridor" });
  a.getElementById("s-scene").dispatchEvent({ type: "input" });
  a.getElementById("s-path").value = "side";
  a.getElementById("s-fov").value = "85";
  a.getElementById("l-ae").checked = false;
  const url = share.link("https://example.test/vio_sim/?splats=1000#old", a, "vio_sim", IDS);
  assert.match(url, /^https:\/\/example\.test\/vio_sim\/\?splats=1000#sim=[A-Za-z0-9_-]+$/);
  const b = pageDoc();
  share.apply(b, share.decode(new URL(url).hash, "vio_sim"), IDS);
  assert.deepEqual(share.readSettings(b, IDS), share.readSettings(a, IDS));
  assert.equal(b.getElementById("s-path").value, "side", "checked against the corridor's paths");
  assert.equal(share.decode("", "vio_sim"), null);
  assert.equal(share.decode("#other", "vio_sim"), null);
});

test("a settings link with anything unexpected changes nothing", async () => {
  const share = await import("./share.js");
  const hash = (doc) => "#sim=" + Buffer.from(JSON.stringify(doc)).toString("base64url");
  const good = { "s-scene": "corridor", "s-path": "side", "s-fov": "85", "s-seed": "7", "l-ae": false };
  const bad = [
    [{ ...good, "s-path": "orbit" }, /s-path has no option/], // a room path in the corridor
    [{ ...good, "s-fov": "105" }, /within/],
    [{ ...good, "s-fov": "72" }, /step/],
    [{ ...good, "s-seed": "1.5" }, /step/],
    [{ ...good, "s-seed": "" }, /number/],
    [{ ...good, "l-ae": "false" }, /true or false/],
    [{ ...good, "x-unknown": "1" }, /not a shared setting/],
  ];
  for (const [c, why] of bad) {
    const doc = pageDoc();
    const before = share.readSettings(doc, IDS);
    assert.throws(() => share.apply(doc, share.decode(hash({ v: 1, sim: "vio_sim", c }), "vio_sim"), IDS), why);
    assert.deepEqual(share.readSettings(doc, IDS), before, `rolled back after ${why}`);
  }
  for (const [h, why] of [
    [hash({ v: 2, sim: "vio_sim", c: good }), /version/],
    [hash({ v: 1, sim: "lidar_sim", c: good }), /lidar_sim/],
    [hash({ v: 1, sim: "vio_sim", c: good, extra: 1 }), /unexpected/],
    [hash({ v: 1, sim: "vio_sim", c: [] }), /no settings/],
    ["#sim=not+base64", /base64url/],
    ["#sim=" + Buffer.from("{oops").toString("base64url"), /JSON/],
  ]) assert.throws(() => share.decode(h, "vio_sim"), why);
});

// ---------------------------------------------------------------- your own estimator (bridge.js)

const RIG = {
  width: 320, height: 240, fx: 250, fy: 250, cx: 159.5, cy: 119.5, distortion: LENSES.phone,
  imuFromCamera: IMU_FROM_CAM_POSE, imuRateHz: IMU_RATE, frameRateHz: 20,
  accelNoise: 2.0e-3, gyroNoise: 1.7e-4, accelBiasWalk: 3.0e-3, gyroBiasWalk: 1.9e-5,
};

test("the bridge: Python reads an image and its IMU samples exactly, and the pose comes back", async () => {
  const code = `
import json
c = self.start["camera"]
assert (c["width"], c["height"], c["distortion"]) == (4, 3, [0.05, -0.02, 0.0005, -0.0008]), c
assert self.start["camera_to_imu"] == [0.1, 0.2, 0.3, 1, 0, 0, 0], self.start
assert "truth" not in json.dumps(self.start)
assert (f.width, f.height, f.point_count, bytes(f.image)) == (4, 3, 0, bytes(range(12)))
assert f.imu == [(1000000000, 4.0, 5.0, 6.0, 1.0, 2.0, 3.0), (1004166667, 40.0, 50.0, 60.0, 10.0, 20.0, 30.0)], f.imu
return None if f.seq in (0, 2) else [1, 2, 3, 0, 0.6, 0, 0.8]`;
  await withEstimator(serveCode(code), async (url) => {
    const rig = { ...RIG, width: 4, height: 3, imuFromCamera: [0, 1, 0, 0, 0.1, 0.2, 0.3] };
    const vio = new BridgeVio(url, rig);
    assert.equal(await vio.start(), "test");
    const step = (t) => vio.step({
      t, gray: Uint8Array.from({ length: 12 }, (_, i) => i),
      imu: Float64Array.from([1e9, 1, 2, 3, 4, 5, 6, 1004166667, 10, 20, 30, 40, 50, 60]),
    });
    const [a, b, c] = [await step(1e9), await step(1.05e9), await step(1.1e9)];
    assert.deepEqual([a.status, b.status, c.status], ["init", "track", "lost"]);
    assert.deepEqual(b.camera, [0.8, 0, 0.6, 0, 1, 2, 3]);
    assert.equal(c.camera, null);
    vio.close();
  });
});

test("the bridge: a pose for another time than its frame's is refused", async () => {
  await withEstimator(serveCode("return (f.stamp_ns + 50_000_000 * f.seq, [0, 0, 0, 0, 0, 0, 1])"), async (url) => {
    const vio = new BridgeVio(url, RIG);
    await vio.start();
    const frame = { gray: new Uint8Array(320 * 240), imu: new Float64Array(7) };
    assert.equal((await vio.step({ ...frame, t: 1e9 })).status, "track");
    await assert.rejects(vio.step({ ...frame, t: 1.05e9 }), /not the frame's/);
    vio.close();
  });
  assert.equal(sensorsOf(RIG).imu.acceleration_unit, "m/s^2");
  assert.equal(encodeFrame({ seq: 0, tNs: 1, imu: new Float64Array(14), gray: new Uint8Array(6), width: 3 }).byteLength, 32 + 2 * 56 + 6);
});

test("the example estimator tracks the camera through dots on a room's walls", { skip: !haveNumpy && "needs python3 with numpy" }, async () => {
  // The room's walk with the page's motion and IMU; the image is only blurred dots, which need no GPU.
  const scene = SCENES.room;
  const m = new Motion({ path: scene.paths.walk, manual: scene.manual, imuRate: IMU_RATE, controls: { speed: 1, shakeAmp: 1 } });
  const rand = rng(5), lens = new Lens(RIG.width, RIG.height, { fx: RIG.fx, fy: RIG.fy, cx: RIG.cx, cy: RIG.cy }, RIG.distortion);
  const dots = Array.from({ length: 1500 }, () => {
    const p = [0, 1, 2].map((i) => [-4, -4, 0][i] + rand() * [8, 8, 2.8][i]);
    const wall = Math.floor(rand() * 4);
    p[wall >> 1] = wall & 1 ? 4 : -4;
    return { p, level: 60 + 120 * rand() };
  });
  const image = ({ p, R }) => {
    const sum = new Float32Array(RIG.width * RIG.height).fill(40);
    for (const dot of dots) {
      const c = mat.apply(mat.t(R), dot.p.map((v, i) => v - p[i]));
      if (c[2] < 0.3 || Math.abs(c[0] / c[2]) > 1 || Math.abs(c[1] / c[2]) > 1) continue;
      const [x, y] = lens.distort(c[0] / c[2], c[1] / c[2]);
      const u = x * RIG.fx + RIG.cx, v = y * RIG.fy + RIG.cy;
      for (let j = Math.max(0, Math.ceil(v - 5)); j <= Math.min(RIG.height - 1, v + 5); j++) {
        for (let i = Math.max(0, Math.ceil(u - 5)); i <= Math.min(RIG.width - 1, u + 5); i++) {
          sum[j * RIG.width + i] += dot.level * Math.exp(-((i - u) ** 2 + (j - v) ** 2) / 4.5);
        }
      }
    }
    return Uint8Array.from(sum, (v) => Math.max(0, Math.min(255, v + gaussian(rand))));
  };
  const bias = { gyro: [0.003, -0.002, 0.003], accel: [-0.02, 0.04, 0.02] };
  const est = [], truth = [];
  await withEstimator(["msckf_vio.py", "--port", "0"], async (url) => {
    const vio = new BridgeVio(url, RIG);
    await vio.start();
    for (let k = 1, next = 1; k <= 200; k++) {
      const step = 12 * k, imu = [];
      for (; next <= step + 1; next++) {
        const { gyro, accel } = m.imuTrue(next);
        imu.push(Math.round((next / IMU_RATE) * 1e9),
          ...gyro.map((v, i) => v + bias.gyro[i] + RIG.gyroNoise * Math.sqrt(IMU_RATE) * gaussian(rand)),
          ...accel.map((v, i) => v + bias.accel[i] + RIG.accelNoise * Math.sqrt(IMU_RATE) * gaussian(rand)));
      }
      const at = m.pose(step);
      const r = await vio.step({ t: Math.round((step / IMU_RATE) * 1e9), imu: Float64Array.from(imu), gray: image(at) });
      if (r.camera) {
        est.push(r.camera);
        truth.push(at);
      } else assert.ok(k < 30, `no pose at frame ${k}`);
    }
    vio.close();
  });
  // Aligned by the first pose's yaw and position alone.
  const start = mat.mul(truth[0].R, mat.t(mat.fromQuat(est[0].slice(0, 4))));
  const yaw = mat.rz(Math.atan2(start[3], start[0]));
  const p0 = mat.apply(yaw, est[0].slice(4));
  let travelled = 0, sum = 0;
  truth.forEach((g, i) => {
    const e = mat.apply(yaw, est[i].slice(4)).map((v, a) => v - p0[a] + truth[0].p[a]);
    sum += Math.hypot(...e.map((v, a) => v - g.p[a])) ** 2;
    if (i) travelled += Math.hypot(...g.p.map((v, a) => v - truth[i - 1].p[a]));
  });
  const rmse = Math.sqrt(sum / truth.length);
  console.log(`# msckf_vio.py: ${travelled.toFixed(1)} m, RMSE ${rmse.toFixed(3)} m`);
  assert.ok(travelled > 4, `${travelled} m travelled`);
  assert.ok(rmse < 0.25, `RMSE ${rmse}`);
});
