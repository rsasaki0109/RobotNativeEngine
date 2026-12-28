// The platforms as they are drawn: a person holding the LiDAR, a wheeled robot, a quadruped and a
// cart. Each hangs under its sensor, whose true pose the simulation gives; wheels and legs follow
// the distance travelled. Drawing only: the LiDAR does not see them, as if its own robot were masked.
// The people and vehicles that move in a scene (Crowd) are the LiDAR's own: their parts
// come from bodies.js, by way of movers.js.
import * as THREE from './vendor/three.js';
import { addSurface } from './surface.js';

const { Sculptor, trunk, head, arm, gait } = self.LidarSimBodies;

const paint = (color, roughness = 0.5, metalness = 0) => {
  const m = new THREE.MeshStandardMaterial({ color, roughness, metalness });
  addSurface(m);  // for the light of the tunnel's lamps
  return m;
};
const ORANGE = 0xe0753f;
const DARK = 0x23272c;
const PALE = 0xdfe3e2;

const at = (mesh, x, y, z) => { mesh.position.set(x, y, z); return mesh; };
const ball = (r, m) => new THREE.Mesh(new THREE.SphereGeometry(r, 20, 14), m);
const group = (x, y, z, ...parts) => { const g = new THREE.Group(); g.position.set(x, y, z); if (parts.length) g.add(...parts); return g; };

/** The Mid-360: a dark base and the dome, its optical centre at the origin. */
function mid360() {
  const base = new THREE.Mesh(new THREE.CylinderGeometry(0.033, 0.036, 0.035, 24), paint(0x3a4047, 0.4, 0.5));
  base.rotation.x = Math.PI / 2;
  base.position.z = -0.03;
  const dome = ball(0.031, paint(0x0b0d12, 0.08));
  dome.scale.z = 0.95;
  return group(0, 0, 0, base, dome);
}

// The paints of what bodies.js makes: [colour, roughness, metalness]. Some differ from one to the next (Crowd).
const PAINTS = {
  body: [ORANGE, 0.3, 0.05], glass: [0x0d1318, 0.06, 0.2], dark: [DARK, 0.5, 0.1], chrome: [0xb9bfc3, 0.25, 0.85], plate: [0xeceee9, 0.5, 0],
  tyre: [0x17191b, 0.92, 0], rim: [0xaab0b4, 0.32, 0.75], mast: [0x8e969c, 0.4, 0.7], wood: [0xb58b57, 0.8, 0], carton: [0xb3906a, 0.85, 0],
  tape: [0xcdb58d, 0.35, 0], wrap: [0xc9d3d6, 0.18, 0], drum: [0x2c5b8a, 0.4, 0.2], coat: [0x3d6f8f, 0.85, 0], shirt: [0xd8d2c4, 0.85, 0],
  trousers: [0x2f3b4c, 0.9, 0], skin: [0xc99272, 0.65, 0], hair: [0x2b211c, 0.8, 0], shoes: [0x1c1e21, 0.7, 0], helmet: [0xf1f1ec, 0.3, 0],
  vest: [0xe8621f, 0.75, 0], band: [0xdfe6e4, 0.3, 0.3], bag: [0x3a3f45, 0.8, 0], bed: [0xc6cac9, 0.45, 0.3], seat: [0x1b1d20, 0.75, 0],
  lens: [0x8c979d, 0.1, 0.35], pale: [PALE, 0.4, 0], cable: [0x121417, 0.6, 0], stop: [0xc22525, 0.4, 0], screen: [0x0a1a26, 0.12, 0],
};
// Paints that shine: [colour, light, strength].
const LIGHTS = { lamp: [0xffffff, 0xfff2d0, 0.9], tail: [0xa01818, 0xd02020, 0.6], sign: [0xfff3c4, 0xffd977, 0.6], beacon: [0xff9a1f, 0xff8a10, 0.9], status: [0x9fe8ff, 0x35c4ff, 0.9] };

/** Materials by paint, made when asked for; `own` replaces the usual ones. */
function palette(own = {}) {
  const made = {};
  return (name) => {
    if (!made[name]) {
      const light = LIGHTS[name];
      made[name] = light ? new THREE.MeshStandardMaterial({ color: light[0], emissive: light[1], emissiveIntensity: light[2], roughness: 0.3 })
        : paint(...(own[name] || PAINTS[name]));
    }
    return made[name];
  };
}

/** Drawable geometry [paint, geometry] of a Sculptor's parts. A corner's normal is the mean of the
 * faces that meet there at less than 38 degrees, whatever their paint: round is round, and an edge stays one. */
function geometries(parts) {
  const meshes = parts.filter((p) => p.type === 'mesh');
  const at = new Map();
  const faces = meshes.map(({ positions: p, indices }) => {
    const out = [];
    for (let i = 0; i < indices.length; i += 3) {
      const [a, b, c] = [0, 1, 2].map((k) => p.slice(3 * indices[i + k], 3 * indices[i + k] + 3));
      const [u, v] = [b.map((x, k) => x - a[k]), c.map((x, k) => x - a[k])];
      const n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
      const size = Math.hypot(...n) || 1;
      const face = { corners: [a, b, c], n, unit: n.map((x) => x / size) };
      out.push(face);
      for (const q of face.corners) {
        const key = q.join();
        if (!at.has(key)) at.set(key, []);
        at.get(key).push(face);
      }
    }
    return out;
  });
  return meshes.map(({ paint: name }, k) => {
    const position = new Float32Array(9 * faces[k].length);
    const normal = new Float32Array(9 * faces[k].length);
    faces[k].forEach((face, i) => face.corners.forEach((q, j) => {
      const sum = [0, 0, 0];
      for (const f of at.get(q.join())) {
        if (f.unit[0] * face.unit[0] + f.unit[1] * face.unit[1] + f.unit[2] * face.unit[2] < 0.788) continue;
        for (let c = 0; c < 3; c++) sum[c] += f.n[c];
      }
      const size = Math.hypot(...sum) || 1;
      position.set(q, 9 * i + 3 * j);
      normal.set(sum.map((x) => x / size), 9 * i + 3 * j);
    }));
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(position, 3));
    g.setAttribute('normal', new THREE.BufferAttribute(normal, 3));
    return [name, g];
  });
}
/** What `build(sculptor)` makes, as a group in the materials of a palette. */
function sculpt(materials, build) {
  const m = new Sculptor();
  build(m);
  return group(0, 0, 0, ...geometries(m.parts()).map(([name, g]) => new THREE.Mesh(g, materials(name))));
}

/** A wheel in the x-z plane, turned about y by `wheel.rotation.y`: a tyre with shoulders, on a rim
 * of `spokes` spokes (0: a steel one with holes). `lugs`: blocks round the tread. */
function wheel(materials, r, w, spokes = 5, lugs = 0) {
  const h = w / 2;
  const rim = 0.68 * r;
  return sculpt(materials, (m) => {
    const o = [0, 0, 0];
    m.turned('tyre', o, 'y', [[-h * 0.8, rim], [-h, 0.8 * r], [-h * 0.96, 0.92 * r], [-h * 0.75, r], [h * 0.75, r], [h * 0.96, 0.92 * r], [h, 0.8 * r], [h * 0.8, rim]], 32, 'joined');
    m.turned('rim', o, 'y', [[-h * 0.93, rim * 0.93], [-h * 0.95, rim * 1.03], [-h * 0.78, rim * 1.03], [h * 0.78, rim * 1.03], [h * 0.95, rim * 1.03], [h * 0.93, rim * 0.93], [h * 0.55, rim * 0.9], [-h * 0.55, rim * 0.9]], 32, 'joined');
    m.turned('dark', o, 'y', [[-h * 0.56, rim * 0.9], [h * 0.56, rim * 0.9]], 24);
    for (const s of [1, -1]) {
      m.turned('rim', o, 'y', [[s * h * 0.5, 0.24 * rim], [s * h * 0.86, 0.22 * rim], [s * h * 0.9, 0.14 * rim]], 14);
      const n = spokes || 8;
      for (let k = 0; k < n; k++) {
        const a = (2 * Math.PI * k) / n;
        const [c, d] = [Math.cos(a), Math.sin(a)];
        const wide = spokes ? 1.1 / spokes : 0.25;
        const at = (q, side, y) => [rim * (q * c - side * d), y, rim * (q * d + side * c)];
        m.loft([[0.15, wide * 0.8, 0.84], [0.95, wide * (spokes ? 0.7 : 1.3), 0.8]].map(([q, half, y]) => [at(q, -half, s * h * y), at(q, half, s * h * y), at(q, half, s * h * 0.55), at(q, -half, s * h * 0.55)]), 'rim');
      }
    }
    for (let k = 0; k < lugs; k++) {
      const a = (2 * Math.PI * k) / lugs;
      const [c, d] = [Math.cos(a), Math.sin(a)];
      const half = (0.55 * Math.PI * r) / lugs;
      const y0 = k % 2 ? -0.02 * h : -0.9 * h;
      const at = (q, side, y) => [q * c - side * d, y, q * d + side * c];
      m.loft([0.97 * r, 1.03 * r].map((q) => [at(q, -half, y0), at(q, half, y0), at(q, half, y0 + 0.92 * h), at(q, -half, y0 + 0.92 * h)]), 'tyre');
    }
  });
}
const placed = (g, x, y, z) => { g.position.set(x, y, z); return g; };

/** A delivery robot: a rounded shell with a lid, a light band and a face, on four wheels. */
function wheeled(h) {
  const r = 0.11;
  const p = palette();
  const g = group(0, 0, 0);
  g.add(sculpt(p, (m) => {
    const z = -h;
    m.block('dark', [-0.33, 0.33], [-0.19, 0.19], [z + 0.07, z + 0.16], 0.05, 0.02);
    m.block('body', [-0.345, 0.345], [-0.2, 0.2], [z + 0.14, z + 0.32], 0.1, 0.045);
    m.block('dark', [-0.325, 0.325], [-0.182, 0.182], [z + 0.3, z + 0.335], 0.085, 0.01);
    m.block('pale', [-0.3, 0.17], [-0.165, 0.165], [z + 0.33, z + 0.41], 0.07, 0.035);
    m.block('dark', [-0.15, 0.02], [-0.03, 0.03], [z + 0.405, z + 0.418], 0.015, 0.006);
    for (const s of [1, -1]) {
      const side = (a, b) => (s > 0 ? [a, b] : [-b, -a]);
      m.block('status', [-0.2, 0.2], side(0.19, 0.203), [z + 0.225, z + 0.237], 0.005, 0.004);
      // Mudguards over the wheels.
      for (const x of [0.2, -0.2]) {
        m.loft([0.05, 0.2, 0.35, 0.5, 0.65, 0.8, 0.95].map((f) => {
          const [c, d] = [Math.cos(f * Math.PI), Math.sin(f * Math.PI)];
          return [[0.125, 0.18], [0.125, 0.292], [0.138, 0.292], [0.138, 0.18]].map(([q, y]) => [x + q * c, s * y, z + r + q * d]);
        }), 'dark');
      }
      m.block('tail', [-0.352, -0.33], side(0.09, 0.15), [z + 0.21, z + 0.23], 0.006, 0.005);
      m.tube('lamp', [[0.335, s * 0.1, z + 0.225, 0.02], [0.35, s * 0.1, z + 0.225, 0.02]], 14);
    }
    m.block('screen', [0.325, 0.351], [-0.06, 0.06], [z + 0.19, z + 0.26], 0.012, 0.01);
    m.block('dark', [0.32, 0.36], [-0.17, 0.17], [z + 0.12, z + 0.15], 0.012, 0.01);
    m.tube('stop', [[-0.26, 0.09, z + 0.4, 0.018], [-0.26, 0.09, z + 0.425, 0.018]], 12);
    // The post with the LiDAR, on a flange, its cable beside it.
    m.stack('chrome', [[z + 0.33, 0.045, 0.045, 0.0], [z + 0.345, 0.045, 0.045, 0.0], [z + 0.352, 0.019, 0.019], [-0.065, 0.019, 0.019], [-0.062, 0.05, 0.05], [-0.048, 0.05, 0.05]], 20);
    m.cable('cable', [[-0.035, 0, -0.055], [-0.055, 0, -0.1], [-0.028, 0, -0.2], [-0.028, 0, z + 0.4]], 0.0055);
    m.tube('dark', [[-0.28, -0.12, z + 0.38, 0.006], [-0.3, -0.12, z + 0.62, 0.003]], 6);
  }));
  const wheels = [[0.2, 0.25], [0.2, -0.25], [-0.2, 0.25], [-0.2, -0.25]].map(([x, y]) => placed(wheel(p, r, 0.075, 5, 26), x, y, -h + r));
  g.add(...wheels);
  return { g, move: (s) => { for (const w of wheels) w.rotation.y = s / r; } };
}

/** A survey cart: a frame with bumpers and mudguards, a case of electronics, the LiDAR on a rack of tubes. */
function cart(h) {
  const r = 0.17;
  const p = palette();
  const g = group(0, 0, 0);
  g.add(sculpt(p, (m) => {
    const z = -h;
    m.block('dark', [-0.5, 0.5], [-0.27, 0.27], [z + 0.19, z + 0.32], 0.04, 0.02);
    m.block('body', [-0.56, 0.56], [-0.33, 0.33], [z + 0.3, z + 0.41], 0.09, 0.03);
    m.block('dark', [-0.52, 0.52], [-0.3, 0.3], [z + 0.405, z + 0.42], 0.07, 0.006);
    // The case, its cooling slots, latches, a screen and a stop button on it.
    m.block('pale', [-0.5, -0.04], [-0.26, 0.26], [z + 0.42, z + 0.7], 0.04, 0.025);
    m.block('dark', [-0.505, -0.035], [-0.265, 0.265], [z + 0.6, z + 0.608], 0.04, 0.003);
    for (let k = 0; k < 6; k++) for (const s of [1, -1]) m.block('dark', [-0.42, -0.24], s > 0 ? [0.255, 0.263] : [-0.263, -0.255], [z + 0.46 + 0.019 * k, z + 0.469 + 0.019 * k], 0.004, 0.003);
    for (const s of [1, -1]) for (const x of [-0.4, -0.14]) m.block('chrome', [x - 0.02, x + 0.02], s > 0 ? [0.258, 0.272] : [-0.272, -0.258], [z + 0.575, z + 0.632], 0.004, 0.004);
    m.block('dark', [-0.4, -0.2], [-0.14, 0.14], [z + 0.695, z + 0.712], 0.015, 0.006);
    m.block('screen', [-0.385, -0.215], [-0.125, 0.125], [z + 0.71, z + 0.716], 0.01, 0.003);
    m.tube('stop', [[-0.1, 0.17, z + 0.69, 0.026], [-0.1, 0.17, z + 0.725, 0.026]], 14);
    m.block('dark', [0.02, 0.46], [-0.2, 0.2], [z + 0.418, z + 0.47], 0.04, 0.015);      // the battery
    m.block('stop', [0.4, 0.44], [0.09, 0.14], [z + 0.465, z + 0.485], 0.008, 0.005);
    for (const s of [1, -1]) {
      const side = (a, b) => (s > 0 ? [a, b] : [-b, -a]);
      // The rack: two bent tubes that meet under the LiDAR's plate, and a brace.
      m.cable('chrome', [[0.1, s * 0.25, z + 0.41], [0.09, s * 0.25, z + 0.6], [0.06, s * 0.22, z + 0.8], [0.015, s * 0.12, -0.095], [0.0, s * 0.05, -0.075]], 0.017, 10);
      m.tube('chrome', [[-0.06, s * 0.2, z + 0.68, 0.012], [0.055, s * 0.21, z + 0.78, 0.012]], 8);
      m.block('chrome', [0.05, 0.15], side(0.2, 0.3), [z + 0.415, z + 0.428], 0.01, 0.005);
      for (const x of [0.38, -0.38]) {
        m.loft([0.04, 0.18, 0.32, 0.46, 0.6, 0.74, 0.88, 0.97].map((f) => {
          const [c, d] = [Math.cos(f * Math.PI), Math.sin(f * Math.PI)];
          return [[0.195, 0.31], [0.195, 0.445], [0.21, 0.445], [0.21, 0.31]].map(([q, y]) => [x + q * c, s * y, z + r + q * d]);
        }), 'dark');
        m.tube('chrome', [[x, s * 0.2, z + r, 0.022], [x, s * 0.36, z + r, 0.022]], 10);
      }
      m.block('lamp', [0.545, 0.572], side(0.13, 0.27), [z + 0.335, z + 0.38], 0.02, 0.01);
      m.block('tail', [-0.572, -0.545], side(0.17, 0.28), [z + 0.34, z + 0.375], 0.015, 0.01);
      m.block('status', [-0.3, 0.3], side(0.322, 0.334), [z + 0.35, z + 0.36], 0.004, 0.003);
    }
    m.tube('chrome', [[0.05, -0.23, z + 0.76, 0.012], [0.05, 0.23, z + 0.76, 0.012]], 8);
    for (const s of [1, -1]) m.tube('dark', [[s * 0.52, -0.26, z + 0.24, 0.022], [s * 0.62, -0.2, z + 0.25, 0.022], [s * 0.62, 0.2, z + 0.25, 0.022], [s * 0.52, 0.26, z + 0.24, 0.022]], 10);
    m.block('dark', [-0.065, 0.065], [-0.09, 0.09], [-0.065, -0.049], 0.02, 0.005);
    m.cable('cable', [[-0.035, 0.0, -0.055], [-0.09, 0.03, -0.13], [-0.02, 0.17, -0.2], [0.03, 0.225, z + 0.72], [-0.02, 0.2, z + 0.6], [-0.06, 0.15, z + 0.55]], 0.0055);
    // The satellite antenna and the radio's.
    m.tube('dark', [[-0.44, -0.2, z + 0.69, 0.009], [-0.44, -0.2, z + 0.86, 0.009]], 8);
    m.stack('pale', [[z + 0.86, 0.06, 0.06, -0.44, -0.2], [z + 0.875, 0.064, 0.064, -0.44, -0.2], [z + 0.9, 0.045, 0.045, -0.44, -0.2], [z + 0.905, 0.02, 0.02, -0.44, -0.2]], 20);
    m.tube('dark', [[-0.44, 0.2, z + 0.69, 0.008], [-0.46, 0.2, z + 0.98, 0.004]], 6);
  }));
  const wheels = [[0.38, 0.38], [0.38, -0.38], [-0.38, 0.38], [-0.38, -0.38]].map(([x, y]) => placed(wheel(p, r, 0.11, 6, 28), x, y, -h + r));
  g.add(...wheels);
  return { g, move: (s) => { for (const w of wheels) w.rotation.y = s / r; } };
}

/** A leg of two links in the x-z plane that reaches from its hip to (x, z), the knee bent to `bend`. */
function leg(upper, lower, thigh, calf, bend) {
  const shank = group(0, 0, -upper, calf);
  const hip = group(0, 0, 0, thigh, shank);
  const reach = (x, z) => {
    const d = Math.min(Math.hypot(x, z), 0.999 * (upper + lower));
    const knee = Math.acos((upper * upper + lower * lower - d * d) / (2 * upper * lower));
    const lift = Math.acos((upper * upper + d * d - lower * lower) / (2 * upper * d));
    // rotation.y = a turns the leg's -z towards -x sin(a).
    hip.rotation.y = Math.atan2(-x, -z) - bend * lift;
    shank.rotation.y = bend * (Math.PI - knee);
  };
  return { hip, shank, reach };
}

function quadruped(h) {
  const g = group(0, 0, 0);
  const body = -0.13;
  const p = palette();
  g.add(sculpt(p, (m) => {
    // The trunk along x: [x, half width, below, above] the hips' height, its corners cut.
    const hull = (name, list) => m.loft(list.map(([x, w, d, u]) => [[w, -0.3 * d], [w, 0.45 * u], [0.72 * w, u], [-0.72 * w, u], [-w, 0.45 * u], [-w, -0.3 * d], [-0.7 * w, -d], [0.7 * w, -d]].map(([y, z]) => [x, y, body + z])), name);
    hull('body', [[-0.27, 0.06, 0.04, 0.045], [-0.255, 0.085, 0.062, 0.062], [-0.12, 0.1, 0.075, 0.07], [0.12, 0.1, 0.075, 0.07], [0.25, 0.088, 0.062, 0.062], [0.265, 0.065, 0.045, 0.045]]);
    m.block('dark', [-0.17, 0.17], [-0.06, 0.06], [body + 0.06, body + 0.085], 0.02, 0.01);
    m.block('dark', [-0.13, 0.13], [-0.065, 0.065], [body - 0.095, body - 0.06], 0.02, 0.012);
    for (const y of [-0.07, 0.07]) m.block('status', [-0.1, 0.1], [y + Math.sign(y) * 0.028, y + Math.sign(y) * 0.032], [body + 0.0, body + 0.006], 0.002, 0.002);
    // The head: a visor, two cameras and lamps.
    hull('dark', [[0.25, 0.05, 0.035, 0.04], [0.3, 0.068, 0.045, 0.058], [0.37, 0.066, 0.035, 0.056], [0.405, 0.045, 0.012, 0.035]]);
    m.block('screen', [0.375, 0.402], [-0.045, 0.045], [body + 0.008, body + 0.036], 0.01, 0.008);
    for (const y of [-0.026, 0.026]) m.tube('chrome', [[0.395, y, body + 0.022, 0.009], [0.405, y, body + 0.022, 0.008]], 12);
    m.block('lamp', [0.396, 0.41], [-0.02, 0.02], [body - 0.004, body + 0.003], 0.003, 0.002);
    // The LiDAR's bracket on the back.
    for (const y of [-0.035, 0.035]) m.tube('chrome', [[0, y, body + 0.08, 0.007], [0, y, -0.058, 0.007]], 8);
    m.block('dark', [-0.05, 0.05], [-0.05, 0.05], [-0.06, -0.048], 0.014, 0.004);
    m.cable('cable', [[-0.035, 0, -0.055], [-0.08, 0, -0.06], [-0.1, 0, body + 0.08]], 0.0055);
    // The hip motors.
    for (const x of [0.21, -0.21]) for (const s of [1, -1]) {
      m.turned('dark', [x, 0, body], 'x', [[-0.055, 0.03], [-0.05, 0.046], [0.05, 0.046], [0.055, 0.03]].map(([d, q]) => [d, q]), 18);
      m.turned('dark', [x, 0, body], 'y', [[s * 0.075, 0.045], [s * 0.08, 0.052], [s * 0.12, 0.052], [s * 0.125, 0.044]], 20);
    }
  }));
  const drop = h + body;  // from the hips to the ground
  const link = 0.58 * drop;
  const legs = [[0.21, 0.14, 0], [0.21, -0.14, 0.5], [-0.21, 0.14, 0.5], [-0.21, -0.14, 0]].map(([x, y, phase]) => {
    const thigh = sculpt(p, (m) => {
      m.loft([[0.0, 0.042, 0.022], [-0.3, 0.036, 0.021], [-0.75, 0.024, 0.017], [-1, 0.022, 0.016]].map(([f, a, b]) => [[a, 0.5 * b], [0.6 * a, b], [-0.6 * a, b], [-a, 0.5 * b], [-a, -0.5 * b], [-0.6 * a, -b], [0.6 * a, -b], [a, -0.5 * b]].map(([u, v]) => [u, v, f * link])), 'body');
      m.turned('dark', [0, 0, 0], 'y', [[-0.026, 0.04], [-0.022, 0.046], [0.022, 0.046], [0.026, 0.04]], 20);
      m.turned('dark', [0, 0, -link], 'y', [[-0.023, 0.02], [-0.02, 0.026], [0.02, 0.026], [0.023, 0.02]], 18);
    });
    const calf = sculpt(p, (m) => {
      m.tube('dark', [[0, 0, 0, 0.018, 0.013], [0.008, 0, -0.4 * link, 0.014, 0.011], [0, 0, -0.95 * link, 0.011, 0.01]], 10);
      m.tube('tyre', [[0, 0, -link + 0.012, 0.018], [0, 0, -link, 0.025]], 14);
    });
    const l = leg(link, link, thigh, calf, 1);
    l.hip.position.set(x, y, body);
    g.add(l.hip);
    return { ...l, phase };
  });
  const move = (s, speed) => step(legs, s, speed, 0.32, 0.05, drop - 0.026);
  return { g, move };
}

/** Feet on the ground for half of each stride, then lifted forward. */
function step(legs, s, speed, stride, lift, drop) {
  const k = Math.min(1, speed / 0.25);
  for (const l of legs) {
    const u = (((s / (2 * stride) + l.phase) % 1) + 1) % 1;
    const stance = u < 0.5;
    const v = stance ? u * 2 : (u - 0.5) * 2;
    const x = stance ? stride * (0.5 - v) : stride * (v - 0.5);
    l.reach(k * x, -drop + (stance ? 0 : k * lift * Math.sin(Math.PI * v)));
  }
}

/** The legs of a gait of bodies.js: trousers with a crease of slack at the ankle, and shoes. The
 * LiDAR's are round, as wide on average. */
function walkers(gait, materials) {
  return gait.legs.map(({ hip, phase }) => {
    const [a, b] = [gait.upper_m, gait.lower_m];
    const thigh = sculpt(materials, (m) => m.tube('trousers', [[0, 0, 0.0, 0.083, 0.08], [0.006, 0, -0.35 * a, 0.077, 0.072], [0.004, 0, -0.8 * a, 0.061, 0.058], [0, 0, -a, 0.058, 0.055]], 14));
    const calf = sculpt(materials, (m) => {
      m.tube('trousers', [[0, 0, 0, 0.058, 0.055], [-0.008, 0, -0.3 * b, 0.057, 0.053], [-0.002, 0, -0.8 * b, 0.047, 0.045], [0.004, 0, -0.95 * b, 0.05, 0.047]], 14);
      // The shoe: a sole, and an upper that rises to the ankle.
      m.stack('dark', [[-b - 0.05, 0.128, 0.043, 0.05], [-b - 0.048, 0.134, 0.047, 0.05], [-b - 0.026, 0.132, 0.046, 0.05], [-b - 0.024, 0.12, 0.04, 0.05]], 20, 2.6);
      m.stack('shoes', [[-b - 0.028, 0.127, 0.043, 0.05], [-b - 0.012, 0.122, 0.044, 0.045], [-b + 0.008, 0.088, 0.041, 0.015], [-b + 0.03, 0.058, 0.038, -0.008], [-b + 0.05, 0.045, 0.034, -0.008]], 20, 2.3);
    });
    const l = leg(a, b, thigh, calf, 1);
    l.hip.position.set(...hip);
    return { ...l, phase };
  });
}
/** The swinging arms of a gait, as sensor/src/movers.rs has them. */
function swingers(gait, materials) {
  const arms = gait.arms;
  return (arms?.arms || []).map(({ hip, phase }) => {
    const elbow = group(0, 0, -arms.upper_m);
    const [a, b] = [arms.upper_m, arms.lower_m];
    elbow.add(sculpt(materials, (m) => {
      m.tube(arms.sleeve, [[0, 0, 0, 0.043], [0, 0, -0.35 * b, 0.042], [0, 0, -0.7 * b, 0.035]], 12);
      m.tube('skin', [[0, 0, -0.65 * b, 0.026], [0.002, 0, -0.8 * b, 0.031, 0.02], [0.008, 0, -0.93 * b, 0.033, 0.017], [0.012, 0, -1.05 * b, 0.022, 0.014]], 10);
    }));
    const shoulder = group(...hip, sculpt(materials, (m) => m.tube(arms.sleeve, [[0, 0, 0, 0.052], [0, 0, -0.12 * a, 0.055], [0, 0, -0.45 * a, 0.05], [0, 0, -a, 0.043]], 12)), elbow);
    elbow.rotation.y = -arms.bend_rad;
    return { shoulder, phase };
  });
}
/** Swings the arms to the distance walked, against the legs. */
function swing(arms, gait, s, speed) {
  const k = Math.min(1, speed / 0.25);
  // rotation.y = a turns an arm's -z towards -x sin(a).
  for (const a of arms) a.shoulder.rotation.y = k * gait.arms.swing_rad * Math.cos(2 * Math.PI * (s / (2 * gait.stride_m) + a.phase));
}

function handheld(h) {
  // The person stands upright a forearm behind the sensor, whatever the hand does.
  const person = group(-0.42, 0, -h);
  const p = palette({ coat: [ORANGE, 0.8, 0], shoes: [0xd8dad8, 0.6, 0] });
  person.add(sculpt(p, (m) => {
    trunk(m);
    head(m);
    // The backpack with the computer and the battery.
    m.block('dark', [-0.27, -0.12], [-0.15, 0.15], [1.02, 1.43], 0.05, 0.035);
    m.block('bag', [-0.3, -0.24], [-0.11, 0.11], [1.07, 1.28], 0.025, 0.02);
    m.block('status', [-0.273, -0.262], [-0.03, 0.03], [1.36, 1.366], 0.003, 0.002);
    for (const s of [1, -1]) {
      m.tube('dark', [[-0.13, s * 0.1, 1.42, 0.014, 0.026], [0.0, s * 0.11, 1.468, 0.012, 0.026], [0.106, s * 0.105, 1.38, 0.012, 0.026], [0.128, s * 0.1, 1.24, 0.012, 0.024], [0.04, s * 0.172, 1.08, 0.01, 0.018], [-0.12, s * 0.13, 1.04, 0.01, 0.018]], 8);
      arm(m, s, [0.12, s * 0.225, 1.15], [0.405, s * 0.045, h - 0.14], 'coat', 0.72);
    }
    m.cable('cable', [[0.4, 0, h - 0.2], [0.33, 0.03, h - 0.33], [0.16, 0.13, 1.0], [-0.1, 0.17, 1.02], [-0.17, 0.12, 1.06]], 0.0055);
  }));
  const walk = gait();
  const legs = walkers(walk, p);
  person.add(...legs.map((l) => l.hip));
  // A grip in each hand, with a crossbar under the sensor's plate and a telephone as its screen.
  const g = group(0, 0, 0, sculpt(p, (m) => {
    for (const s of [1, -1]) m.tube('tyre', [[0, s * 0.045, -0.075, 0.015], [0, s * 0.045, -0.2, 0.017]], 12);
    m.block('chrome', [-0.018, 0.018], [-0.07, 0.07], [-0.078, -0.062], 0.008, 0.005);
    m.block('dark', [-0.048, 0.048], [-0.048, 0.048], [-0.063, -0.048], 0.012, 0.004);
    m.block('dark', [-0.075, -0.063], [-0.042, 0.042], [-0.13, 0.02], 0.004, 0.003);
    m.block('screen', [-0.078, -0.074], [-0.037, 0.037], [-0.124, 0.014], 0.002, 0.001);
    m.block('chrome', [-0.066, -0.015], [-0.01, 0.01], [-0.076, -0.066], 0.004, 0.003);
  }));
  return { g, person, move: (s, speed) => step(legs, s, speed, walk.stride_m, walk.lift_m, walk.drop_m) };
}

/** A soft shadow under something that moves: the shadow map holds only the world, which stands still. */
function blob(radius, power = 1.5) {
  return new THREE.Mesh(new THREE.CircleGeometry(radius, 32), new THREE.ShaderMaterial({
    transparent: true, depthWrite: false,
    vertexShader: 'varying vec2 u; void main() { u = uv * 2.0 - 1.0; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: `varying vec2 u; void main() { gl_FragColor = vec4(0.0, 0.0, 0.0, 0.55 * pow(max(0.0, 1.0 - dot(u, u)), ${power.toFixed(2)})); }`,
  }));
}

const MAKERS = { handheld, wheeled, quadruped, cart };

/** The platform `id` at the sensor's pose: `robot.group` for the scene, `robot.place(pose)`. */
export class Robot {
  constructor(id, sensorHeight) {
    const made = MAKERS[id](sensorHeight);
    this.group = new THREE.Group();
    this.sensor = made.g;
    this.person = made.person;
    this.moveParts = made.move;
    this.height = sensorHeight;
    this.sensor.add(mid360());
    this.group.add(this.sensor);
    if (this.person) this.group.add(this.person);
    this.blob = blob(id === 'cart' ? 0.95 : 0.6);
    this.group.add(this.blob);
    this.travelled = 0;
    this.speed = 0;
    this.last = null;
    this.floor = null;
    this.moveParts(0, 0);
  }

  /** `t` is the simulated time, for the speed; without it the platform is put down standing. */
  place(pose, t = null) {
    const [x, y, z, qx, qy, qz, qw] = pose;
    const yaw = Math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));
    if (t !== null && this.last && t > this.last.t) {
      const dx = x - this.last.x;
      const dy = y - this.last.y;
      const ds = dx * Math.cos(yaw) + dy * Math.sin(yaw);
      this.travelled += ds;
      this.speed += 0.4 * (Math.abs(ds) / (t - this.last.t) - this.speed);
      this.floor += 0.25 * (z - this.height - this.floor);  // without the gait's bob
    } else {
      this.speed = 0;
      this.floor = z - this.height;
    }
    this.last = { x, y, t: t ?? -1 };
    this.sensor.position.set(x, y, z);
    this.sensor.quaternion.set(qx, qy, qz, qw);
    if (this.person) {
      this.person.position.set(x - 0.42 * Math.cos(yaw), y - 0.42 * Math.sin(yaw), this.floor);
      this.person.rotation.z = yaw;
    }
    const back = this.person ? 0.42 : 0;
    this.blob.position.set(x - back * Math.cos(yaw), y - back * Math.sin(yaw), this.floor + 0.025);
    this.moveParts(this.travelled, this.speed);
  }

  dispose() {
    this.group.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); });
  }
}

// --- the people and vehicles of a scene (movers.js) ------------------------------------------------
const COATS = [0x3d6f8f, 0xb5523b, 0x5d7a4a, 0xc9a43a, 0x7a5b86, 0x4a5058, 0xd8d2c4, 0x2f4a6d];
const SHIRTS = [0xe6e8e6, 0x7fa3c4, 0xc7584a, 0xe0c37a, 0x4e7d74, 0x33383d];
const WORKWEAR = [0x2f4a6d, 0x4a5058, 0x5d6a5a];
const TROUSERS = [0x2f3b4c, 0x4a4038, 0x23272c, 0x6d6a60];
const SKIN = [0xc99272, 0xe0b08e, 0x8d5a3f, 0xb57d5a];
const HAIR = [0x2b211c, 0x4a3324, 0x15130f, 0x7b6a55];
const BAGS = [0x3a3f45, 0x7a3b2e, 0x2f5a52, 0x8a7a4e];
const DRUMS = [0x2c5b8a, 0x8f2f2a];
// The colours a body comes in; those of its kind otherwise.
const COLORS = {
  car: [0xd7dadb, 0x8f2f2a, 0x2c5b8a, 0x33383d, 0x3f6b57, 0xc98a2b], forklift: [0xe0a526, 0xd96c2c],
  'car taxi': [0x1c2c4a, 0xd9a520], 'car van': [0xe4e6e4, 0xa9b3b8], 'car pickup': [0xe9ebe8, 0x5d7f98],
};

const drawn = new WeakMap();  // the geometry of a shape's parts, which several movers share

/** Numbers per mover in LidarSim.movers(). */
const STATE = 6;

/** Everyone that moves: `crowd.group` for the scene, `crowd.place(states)` as LidarSim.movers() gives them. */
export class Crowd {
  /** `spec`: movers.js sceneMovers, or null. */
  constructor(spec) {
    this.group = new THREE.Group();
    this.members = (spec ? spec.movers : []).map((m, i) => {
      const shape = spec.shapes[m.shape];
      const pick = (list, k = 1) => list[(k * i) % list.length];
      const work = /worker|carrier/.test(m.shape) || m.kind === 'forklift';
      const material = palette({
        coat: [pick(work ? WORKWEAR : COATS, 3), 0.85, 0], shirt: [pick(SHIRTS), 0.8, 0], trousers: [pick(TROUSERS), 0.9, 0],
        hair: [pick(HAIR), 0.8, 0], skin: [pick(SKIN), 0.65, 0], bag: [pick(BAGS), 0.8, 0], drum: [pick(DRUMS), 0.4, 0.2],
        body: [pick(COLORS[m.shape] || COLORS[m.kind] || COATS), 0.22, 0.15],
      });
      const g = new THREE.Group();
      if (!drawn.has(shape.parts)) drawn.set(shape.parts, geometries(shape.parts));
      for (const [name, geometry] of drawn.get(shape.parts)) g.add(new THREE.Mesh(geometry, material(name)));
      const wheelsOf = shape.parts.filter((part) => part.type === 'wheel').map((part) => {
        const w = placed(wheel(material, part.radius, part.width, part.rim), ...part.center);
        g.add(w);
        return [w, part.radius];
      });
      const gait = shape.gait;
      const legs = gait ? walkers(gait, material) : null;
      const arms = gait ? swingers(gait, material) : null;
      if (gait) g.add(...legs.map((l) => l.hip), ...arms.map((a) => a.shoulder));
      const half = shape.half_length_m || 0;
      const shadow = blob(1, half ? 0.8 : 1.5);
      shadow.scale.set(1.35 * (half + shape.radius_m) + 0.15, 1.35 * shape.radius_m + 0.15, 1);
      shadow.position.z = 0.03;
      g.add(shadow);
      this.group.add(g);
      return { g, wheels: wheelsOf, legs, arms, gait };
    });
  }

  place(states) {
    this.members.forEach(({ g, wheels: turning, legs, arms, gait }, i) => {
      const [x, y, z, yaw, s, speed] = states.slice(STATE * i, STATE * (i + 1));
      g.position.set(x, y, z);
      g.rotation.z = yaw;
      for (const [w, r] of turning) w.rotation.y = s / r;
      if (!legs) return;
      step(legs, s, speed, gait.stride_m, gait.lift_m, gait.drop_m);
      swing(arms, gait, s, speed);
    });
  }

  dispose() {
    this.group.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); });
  }
}
