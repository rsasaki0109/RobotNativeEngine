// The platforms as they are drawn: a person holding the LiDAR, a wheeled robot, a quadruped and a
// cart. Each hangs under its sensor, whose true pose the simulation gives; wheels and legs follow
// the distance travelled. Drawing only: the LiDAR does not see them, as if its own robot were masked.
// The people and vehicles that move in a scene (Crowd) are the LiDAR's own: the parts of movers.js.
import * as THREE from './vendor/three.js';

const paint = (color, roughness = 0.5, metalness = 0) => new THREE.MeshStandardMaterial({ color, roughness, metalness });
const ORANGE = 0xe0753f;
const DARK = 0x23272c;
const PALE = 0xdfe3e2;

const at = (mesh, x, y, z) => { mesh.position.set(x, y, z); return mesh; };
const box = (sx, sy, sz, m) => new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), m);
const ball = (r, m) => new THREE.Mesh(new THREE.SphereGeometry(r, 20, 14), m);
/** A capsule from a to b. */
function limb(a, b, r, m) {
  const p = new THREE.Vector3(...a);
  const q = new THREE.Vector3(...b);
  const mesh = new THREE.Mesh(new THREE.CapsuleGeometry(r, p.distanceTo(q), 5, 12), m);
  mesh.position.copy(p).add(q).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), q.sub(p).normalize());
  return mesh;
}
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

/** A wheel in the x-z plane, turned about y by `wheel.rotation.y`. */
function wheel(r, w, x, y, z) {
  const g = group(x, y, z);
  const tyre = new THREE.Mesh(new THREE.CylinderGeometry(r, r, w, 28), paint(0x15171a, 0.9));
  const rim = new THREE.Mesh(new THREE.CylinderGeometry(0.62 * r, 0.62 * r, w * 1.04, 20), paint(0xaab0b4, 0.35, 0.7));
  g.add(tyre, rim);
  // Spokes, so that its turning shows.
  for (let k = 0; k < 3; k++) {
    const spoke = box(1.16 * r, w * 1.1, 0.13 * r, paint(DARK, 0.6));
    spoke.rotation.y = (k * Math.PI) / 3;
    g.add(spoke);
  }
  return g;
}

function wheeled(h) {
  const r = 0.11;
  const g = group(0, 0, 0);
  const deck = -h + 0.2;
  g.add(at(box(0.62, 0.42, 0.16, paint(ORANGE, 0.35)), 0, 0, deck));
  g.add(at(box(0.64, 0.3, 0.05, paint(DARK)), 0, 0, deck + 0.1));
  g.add(at(box(0.02, 0.32, 0.05, new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0xfff2d0, emissiveIntensity: 1.5 })), 0.315, 0, deck + 0.02));
  g.add(at(box(0.2, 0.24, 0.14, paint(PALE, 0.45)), -0.16, 0, deck + 0.19));
  g.add(limb([0, 0, deck + 0.1], [0, 0, -0.06], 0.018, paint(0x9aa2a8, 0.35, 0.8)));
  g.add(at(box(0.11, 0.11, 0.012, paint(DARK)), 0, 0, -0.053));
  const wheels = [[0.2, 0.25], [0.2, -0.25], [-0.2, 0.25], [-0.2, -0.25]].map(([x, y]) => wheel(r, 0.07, x, y, -h + r));
  g.add(...wheels);
  return { g, move: (s) => { for (const w of wheels) w.rotation.y = s / r; } };
}

function cart(h) {
  const r = 0.17;
  const g = group(0, 0, 0);
  const deck = -h + 0.36;
  g.add(at(box(1.15, 0.68, 0.12, paint(ORANGE, 0.3)), 0, 0, deck));
  g.add(at(box(1.0, 0.56, 0.1, paint(DARK, 0.5)), 0, 0, deck - 0.1));
  g.add(at(box(0.5, 0.56, 0.3, paint(PALE, 0.4)), -0.28, 0, deck + 0.21));
  g.add(at(box(0.3, 0.5, 0.02, paint(DARK, 0.2)), -0.28, 0, deck + 0.37));
  for (const y of [-0.2, 0.2]) g.add(at(box(0.02, 0.14, 0.05, new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0xfff2d0, emissiveIntensity: 1.5 })), 0.58, y, deck + 0.01));
  for (const y of [-0.24, 0.24]) g.add(at(box(0.02, 0.1, 0.05, new THREE.MeshStandardMaterial({ color: 0xb02020, emissive: 0xd02020, emissiveIntensity: 0.8 })), -0.58, y, deck + 0.01));
  const tube = paint(0x9aa2a8, 0.35, 0.8);
  for (const y of [-0.24, 0.24]) g.add(limb([0.05, y, deck + 0.05], [0, y * 0.35, -0.07], 0.018, tube));
  g.add(limb([0, -0.1, -0.07], [0, 0.1, -0.07], 0.018, tube));
  g.add(at(box(0.13, 0.13, 0.014, paint(DARK)), 0, 0, -0.055));
  const wheels = [[0.38, 0.38], [0.38, -0.38], [-0.38, 0.38], [-0.38, -0.38]].map(([x, y]) => wheel(r, 0.1, x, y, -h + r));
  g.add(...wheels);
  return { g, move: (s) => { for (const w of wheels) w.rotation.y = s / r; } };
}

/** A leg of two links in the x-z plane that reaches from its hip to (x, z), the knee bent to `bend`. */
function leg(upper, lower, r, mu, ml, bend) {
  const shank = group(0, 0, -upper, limb([0, 0, 0], [0, 0, -lower], r * 0.75, ml));
  const hip = group(0, 0, 0, limb([0, 0, 0], [0, 0, -upper], r, mu), shank);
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
  const dark = paint(DARK, 0.45);
  const shell = paint(ORANGE, 0.35);
  const trunk = limb([-0.2, 0, body], [0.2, 0, body], 0.085, shell);
  trunk.scale.z = 1.25;
  g.add(trunk, at(box(0.36, 0.13, 0.03, dark), 0, 0, body + 0.075));
  g.add(at(box(0.1, 0.13, 0.11, dark), 0.31, 0, body + 0.02), at(ball(0.02, paint(0x9fd8ff, 0.1)), 0.36, 0.03, body + 0.03), at(ball(0.02, paint(0x9fd8ff, 0.1)), 0.36, -0.03, body + 0.03));
  g.add(at(box(0.09, 0.09, 0.02, dark), 0, 0, -0.05));
  const drop = h + body;  // from the hips to the ground
  const link = 0.58 * drop;
  const legs = [[0.21, 0.14, 0], [0.21, -0.14, 0.5], [-0.21, 0.14, 0.5], [-0.21, -0.14, 0]].map(([x, y, phase]) => {
    const l = leg(link, link, 0.028, shell, dark, 1);
    l.hip.position.set(x, y, body);
    const foot = at(ball(0.026, paint(0x111315, 0.9)), 0, 0, -link);
    l.shank.add(foot);
    g.add(l.hip, at(ball(0.05, dark), x, y * 0.95, body));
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

function handheld(h) {
  // The person stands upright a forearm behind the sensor, whatever the hand does.
  const person = group(-0.42, 0, -h);
  const shirt = paint(ORANGE, 0.85);
  const trousers = paint(0x2f3b4c, 0.9);
  const skin = paint(0xc99272, 0.7);
  const shoes = paint(0x1c1e21, 0.8);
  const hipZ = 0.9;
  const torso = limb([0, 0, 1.0], [0.02, 0, 1.36], 0.145, shirt);
  torso.scale.x = 0.8;
  person.add(torso, limb([0, -0.075, 0.95], [0, 0.075, 0.95], 0.092, trousers));
  person.add(limb([0.02, 0, 1.45], [0.03, 0, 1.55], 0.05, skin), at(ball(0.105, skin), 0.05, 0, 1.66));
  const hair = at(ball(0.112, paint(0x2b211c, 0.9)), 0.025, 0, 1.685);
  person.add(hair);
  person.add(at(box(0.13, 0.27, 0.36, paint(DARK, 0.8)), -0.17, 0, 1.2));  // the backpack with the computer
  for (const y of [-1, 1]) {
    person.add(limb([0.02, 0.19 * y, 1.4], [0.08, 0.23 * y, 1.14], 0.047, shirt));
    person.add(limb([0.08, 0.23 * y, 1.14], [0.38, 0.05 * y, h - 0.13], 0.036, skin), at(ball(0.045, skin), 0.4, 0.045 * y, h - 0.12));
  }
  const legs = [0, 0.5].map((phase, i) => {
    const l = leg(0.43, 0.43, 0.068, trousers, trousers, 1);
    l.hip.position.set(0, i ? -0.1 : 0.1, hipZ);
    l.shank.add(at(box(0.25, 0.095, 0.07, shoes), 0.05, 0, -0.445));
    person.add(l.hip);
    return { ...l, phase };
  });
  const handle = group(0, 0, 0, limb([0, 0, -0.06], [0, 0, -0.2], 0.018, paint(DARK, 0.6)), at(box(0.09, 0.09, 0.02, paint(DARK)), 0, 0, -0.055));
  const g = group(0, 0, 0, handle);
  return { g, person, move: (s, speed) => step(legs, s, speed, 0.62, 0.11, hipZ - 0.05) };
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
const TROUSERS = [0x2f3b4c, 0x4a4038, 0x23272c, 0x6d6a60];
const BODIES = { car: [0xd7dadb, 0x8f2f2a, 0x2c5b8a, 0x33383d, 0x3f6b57, 0xc98a2b], forklift: [0xe0a526, 0xd96c2c] };
const HAIR = [0x2b211c, 0x4a3324, 0x15130f, 0x7b6a55];
const PAINTS = {
  skin: [0xc99272, 0.7, 0], tyre: [0x15171a, 0.9, 0], glass: [0x10161c, 0.08, 0.1], dark: [0x23272c, 0.5, 0.1],
  mast: [0x8e969c, 0.4, 0.7], wood: [0xb58b57, 0.8, 0], carton: [0xb3906a, 0.85, 0], helmet: [0xf1f1ec, 0.35, 0],
};
const LIGHTS = { lamp: [0xffffff, 0xfff2d0, 0.9], tail: [0xb02020, 0xd02020, 0.7] };

/** The block between two rectangles, z[0] (x0, y0) and z[1] (x1, y1). */
function taperGeometry({ z, x0, y0, x1, y1 }) {
  const g = new THREE.BoxGeometry(1, 1, 1);
  const p = g.getAttribute('position');
  for (let i = 0; i < p.count; i++) {
    const top = p.getZ(i) > 0 ? 1 : 0;
    const [x, y] = top ? [x1, y1] : [x0, y0];
    p.setXYZ(i, x[p.getX(i) > 0 ? 1 : 0], y[p.getY(i) > 0 ? 1 : 0], z[top]);
  }
  g.computeVertexNormals();
  return g;
}

function moverPart(part, material) {
  if (part.type === 'taper') return new THREE.Mesh(taperGeometry(part), material);
  if (part.type === 'capsule') {
    return part.a.every((v, i) => v === part.b[i]) ? at(ball(part.radius, material), ...part.a) : limb(part.a, part.b, part.radius, material);
  }
  const g = group(...part.center);
  const rim = paint(0xaab0b4, 0.35, 0.7);
  g.add(new THREE.Mesh(new THREE.CylinderGeometry(part.radius, part.radius, part.width, 24), material));
  g.add(new THREE.Mesh(new THREE.CylinderGeometry(0.6 * part.radius, 0.6 * part.radius, part.width * 1.03, 5), rim));
  return g;
}

/** Numbers per mover in LidarSim.movers(). */
const STATE = 6;

/** Everyone that moves: `crowd.group` for the scene, `crowd.place(states)` as LidarSim.movers() gives them. */
export class Crowd {
  /** `spec`: movers.js sceneMovers, or null. */
  constructor(spec) {
    this.group = new THREE.Group();
    this.members = (spec ? spec.movers : []).map((m, i) => {
      const shape = spec.shapes[m.shape];
      const own = {
        coat: [COATS[(3 * i) % COATS.length], 0.85, 0], trousers: [TROUSERS[i % TROUSERS.length], 0.9, 0], hair: [HAIR[i % HAIR.length], 0.9, 0],
        body: [(BODIES[m.shape] || COATS)[i % (BODIES[m.shape] || COATS).length], 0.25, 0.1],
      };
      const made = {};
      const material = (name) => {
        if (!made[name]) {
          const light = LIGHTS[name];
          made[name] = light ? new THREE.MeshStandardMaterial({ color: light[0], emissive: light[1], emissiveIntensity: light[2] })
            : paint(...(own[name] || PAINTS[name]));
        }
        return made[name];
      };
      const g = new THREE.Group();
      const wheelsOf = [];
      for (const part of shape.parts) {
        const mesh = moverPart(part, material(part.paint));
        g.add(mesh);
        if (part.type === 'wheel') wheelsOf.push([mesh, part.radius]);
      }
      const gait = shape.gait;
      const legs = gait ? gait.legs.map(({ hip, phase }) => {
        const l = leg(gait.upper_m, gait.lower_m, gait.radius_m, material('trousers'), material('trousers'), 1);
        l.hip.position.set(...hip);
        l.shank.add(at(box(0.25, 0.095, 0.07, material('dark')), 0.05, 0, -gait.lower_m - 0.015));
        g.add(l.hip);
        return { ...l, phase };
      }) : null;
      const half = shape.half_length_m || 0;
      const shadow = blob(1, half ? 0.8 : 1.5);
      shadow.scale.set(1.35 * (half + shape.radius_m) + 0.15, 1.35 * shape.radius_m + 0.15, 1);
      shadow.position.z = 0.03;
      g.add(shadow);
      this.group.add(g);
      return { g, wheels: wheelsOf, legs, gait };
    });
  }

  place(states) {
    this.members.forEach(({ g, wheels: turning, legs, gait }, i) => {
      const [x, y, z, yaw, s, speed] = states.slice(STATE * i, STATE * (i + 1));
      g.position.set(x, y, z);
      g.rotation.z = yaw;
      for (const [w, r] of turning) w.rotation.y = s / r;
      if (legs) step(legs, s, speed, gait.stride_m, gait.lift_m, gait.drop_m);
    });
  }

  dispose() {
    this.group.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); });
  }
}
