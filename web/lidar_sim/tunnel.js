// The road tunnel: two straight bores side by side, driven out through one and back through the
// other, and joined by a turning yard at either end.
//
// A bare tunnel looks the same from everywhere along it: a scan fixes the height, the distance to
// the walls and the heading, but not how far in the platform is. What tells is what sticks out of
// the lining: lamps, jet fans, signs, hydrant cabinets, emergency exits. `fittings` (0 to 1) is
// the share of them that is there. They come in a fixed order that spreads each kind over the
// length, so more is always the same ones and some others.
//
// tunnel(Builder, rng, fittings) makes the scene (scenes.js): its boxes, with rectangular bores,
// and `mesh()`, the detailed model with arched ones, generated here instead of loaded from a file.
// Both hold the same fittings at the same places.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.LidarSimTunnel = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const LENGTH = 160;
  // The bores' centre lines (y): out along +x, back along -x. They look the same, and 16 m apart
  // the SLAM now and then closed a loop from one to the other, within what its drift gate allows
  // after 400 m; 28 m apart (as real twin bores are, for the rock between them) it does not.
  const BORES = [0, 28];
  const BAY = (BORES[1] - BORES[0]) / 2;
  const RADIUS = 5.2;           // the lining's arc and the height of its centre
  const AXIS_Z = 1.6;
  const HALF = Math.sqrt(RADIUS * RADIUS - AXIS_Z * AXIS_Z);  // half the width at the road
  const CROWN = AXIS_Z + RADIUS;
  const WALK = 1.0;             // the walkways' width and height
  const WALK_Z = 0.25;
  const LANE = 1.75;            // the lanes' centres, either side of the bore's
  const PORTAL_Z = 9;
  const CUT_Z = 3.4;            // the hill is cut away above this, to look into the bores
  const YARD = 28;              // how far the yards reach from the portals
  const [Y0, Y1] = [BORES[0] - 9, BORES[1] + 9];

  const arcZ = (y) => AXIS_Z + Math.sqrt(RADIUS * RADIUS - y * y);

  /** Every fitting of a full tunnel as boxes [x0, x1, y0, y1, z0, z1], y from the bore's centre,
   *  and `share`, the setting from which it is there. */
  function fittingsOf() {
    const out = [];
    // The order they come in: evenly spread over the length at any share (the golden ratio's multiples).
    const place = (kind, bore, xs, shape) => xs.forEach((x, i) => {
      const share = ((i + 1) * 0.6180339887 + 0.37 * bore + 0.13 * kind.length) % 1;
      out.push({ kind, bore, x, share: Math.max(0.02, share), ...shape(x, i) });
    });
    const every = (from, step) => Array.from({ length: Math.floor((LENGTH - 5 - from) / step) + 1 }, (_, i) => from + i * step);
    BORES.forEach((_, bore) => {
      const inner = bore ? -1 : 1;  // the side of the other bore: the exits lead there
      const shift = bore ? 3.5 : 0;
      // The lamps, on either side in turn.
      place('lamp', bore, every(5 + shift, 4), (x, i) => {
        const y = i % 2 ? 2.7 : -2.7;
        return { box: [x - 0.65, x + 0.65, y - 0.17, y + 0.17, 5.55, 5.72] };
      });
      const wall = (s, a, b) => (s > 0 ? [a, b] : [-b, -a]);
      place('cabinet', bore, every(14 + shift, 25), (x) => ({ side: -inner, box: [x - 0.8, x + 0.8, ...wall(-inner, 4.6, 5.25), WALK_Z, 1.75] }));
      place('exit', bore, every(27 + shift, 35), (x) => ({ side: inner, box: [x - 1.4, x + 1.4, ...wall(inner, 4.5, 5.25), WALK_Z, 2.9] }));
      place('fan', bore, every(20 + shift, 40), (x) => ({ box: [x - 1.7, x + 1.7, -1.5, 1.5, 5.05, 6.15] }));
      place('sign', bore, every(35 + shift, 40), (x) => ({ box: [x - 0.08, x + 0.08, -1.7, 1.7, 4.7, 5.6] }));
    });
    return out;
  }
  const FITTINGS = fittingsOf();

  // --- the yards ------------------------------------------------------------------------------
  // The same things for the boxes and the model. The two ends differ, so that neither is taken
  // for the other.
  function yards(rng) {
    const rand = rng(71);
    const E = LENGTH;
    const boxes = [  // [x0, x1, y0, y1, z0, z1, kind]
      [-9.5, -2, 9, 18, 0, 3.2, 'hut'],
      [-52, -36, -6, 12, 0, 7.5, 'building'],
      [-46, -38, 20, 34, 0, 4.5, 'building'],
      [E + 2, E + 9.5, 8.2, 10.6, 0, 2.6, 'truck'],
      [E + 36, E + 46, 14, 40, 0, 11, 'building'],
      [E + 3, E + 6.5, 16.4, 17.6, 0, 1.4, 'generator'],
    ];
    const poles = [[-24, -7.6], [-12, -7.6], [-24, Y1 - 1.4], [-9, Y1 - 1.4], [E + 8, -7.6], [E + 24, -7.6], [E + 16, Y1 - 1.4]];
    const trees = [];
    const wood = (x0, x1, y0, y1, n) => {
      for (let i = 0; i < n; i++) trees.push([x0 + rand() * (x1 - x0), y0 + rand() * (y1 - y0), 0.8 + rand() * 0.7, Math.floor(rand() * 1e6)]);
    };
    wood(-58, -4, -32, -13, 12);
    wood(-34, -4, 41, 58, 7);
    wood(E + 4, E + 40, -34, -13, 8);
    wood(E + 4, E + 32, 43, 60, 11);
    // Concrete barriers round the yards, 3.8 m long with gaps between.
    const barriers = [];
    for (const [from, to] of [[-YARD, -1], [E + 1, E + YARD]]) {
      for (let x = from + 2; x < to - 1.5; x += 4) barriers.push([x, Y0 + 2.6, 0], [x, Y1 - 2.6, 0]);
    }
    for (let y = Y0 + 4.6; y < Y1 - 3; y += 4) barriers.push([-YARD + 0.4, y, 1], [E + YARD - 0.4, y, 1]);
    return { boxes, poles, trees, barriers };
  }

  // --- the detailed model -----------------------------------------------------------------------
  // name: [colour (linear), LiDAR reflectivity, roughness, more]
  const MATERIALS = {
    'tunnel lining concrete': [[0.3, 0.29, 0.27], 0.35, 0.9],
    'wall panels': [[0.62, 0.64, 0.62], 0.65, 0.35],
    asphalt: [[0.035, 0.036, 0.04], 0.12, 0.95],
    'road paint': [[0.7, 0.7, 0.66], 0.6, 0.7],
    'walkway concrete': [[0.24, 0.24, 0.23], 0.3, 0.9],
    'portal concrete': [[0.36, 0.34, 0.31], 0.35, 0.9],
    'barrier concrete': [[0.42, 0.41, 0.38], 0.35, 0.85],
    grass: [[0.07, 0.13, 0.035], 0.3, 1],
    'steel grey': [[0.25, 0.27, 0.29], 0.4, 0.5],
    'steel dark': [[0.05, 0.055, 0.06], 0.25, 0.5],
    'lamp diffuser': [[0.9, 0.86, 0.72], 0.6, 0.4, { emissive: [1, 0.88, 0.62] }],
    'cabinet red enamel': [[0.42, 0.025, 0.02], 0.35, 0.4],
    'red lamp': [[0.5, 0.02, 0.02], 0.3, 0.4, { emissive: [1, 0.05, 0.03] }],
    'exit frame': [[0.02, 0.2, 0.08], 0.35, 0.6],
    'exit door': [[0.45, 0.5, 0.46], 0.5, 0.5],
    'exit sign': [[0.05, 0.5, 0.2], 0.6, 0.4, { emissive: [0.05, 0.75, 0.3], retroreflective_gain: 40 }],
    'signs blue sheeting': [[0.02, 0.09, 0.42], 0.5, 0.4, { retroreflective_gain: 60 }],
    'signs white sheeting': [[0.8, 0.8, 0.8], 0.7, 0.4, { retroreflective_gain: 60 }],
    'plaster pale': [[0.5, 0.46, 0.38], 0.55, 0.9],
    'plaster grey': [[0.3, 0.32, 0.34], 0.45, 0.9],
    'window glazing': [[0.04, 0.07, 0.09], 0.1, 0.1],
    'truck yellow coachwork': [[0.6, 0.3, 0.01], 0.45, 0.4],
    'tyre rubber': [[0.015, 0.015, 0.015], 0.05, 1],
    bark: [[0.1, 0.065, 0.04], 0.3, 1],
    'foliage dark': [[0.035, 0.1, 0.025], 0.3, 1],
    'foliage light': [[0.08, 0.17, 0.035], 0.32, 1],
  };

  class Mesh {
    constructor() {
      this.positions = [];
      this.indices = [];
      this.materials = [];
      this.names = Object.keys(MATERIALS);
    }
    /** A polygon, convex, its corners counterclockwise seen from the front. */
    face(name, ...corners) {
      const m = this.names.indexOf(name);
      if (m < 0) throw new Error(`no material ${name}`);
      const at = this.positions.length / 3;
      for (const p of corners) this.positions.push(...p);
      for (let k = 2; k < corners.length; k++) {
        this.indices.push(at, at + k - 1, at + k);
        this.materials.push(m);
      }
    }
    box(name, x0, x1, y0, y1, z0, z1) {
      const p = (i) => [i & 1 ? x1 : x0, i & 2 ? y1 : y0, i & 4 ? z1 : z0];
      for (const f of [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]]) this.face(name, ...f.map(p));
    }
    /** A profile [[u, v]...], counterclockwise, drawn out from `at(u, v, 0)` to `at(u, v, 1)`. */
    prism(name, profile, at) {
      const n = profile.length;
      for (let k = 0; k < n; k++) {
        const [a, b] = [profile[k], profile[(k + 1) % n]];
        this.face(name, at(...a, 0), at(...b, 0), at(...b, 1), at(...a, 1));
      }
      this.face(name, ...profile.map((p) => at(...p, 1)));
      this.face(name, ...profile.slice().reverse().map((p) => at(...p, 0)));
    }
    tube(name, r, n, at) {
      this.prism(name, Array.from({ length: n }, (_, k) => [r * Math.cos((2 * Math.PI * k) / n), r * Math.sin((2 * Math.PI * k) / n)]), at);
    }
    post(name, x, y, r, z0, z1, n = 10) {
      this.tube(name, r, n, (u, v, t) => [x + u, y + v, z0 + t * (z1 - z0)]);
    }
    /** A tree's crown: a rough ball. */
    crown(name, x, y, z, r, rand) {
      const [rows, columns] = [5, 9];
      const grid = Array.from({ length: rows + 1 }, (_, i) => Array.from({ length: columns }, (_, k) => {
        const [a, b] = [(Math.PI * i) / rows - Math.PI / 2, (2 * Math.PI * (k + 0.5 * (i % 2))) / columns];
        const d = r * (i % rows ? 0.82 + 0.34 * rand() : 0.95);
        return [x + d * Math.cos(a) * Math.cos(b), y + d * Math.cos(a) * Math.sin(b), z + 0.85 * d * Math.sin(a)];
      }));
      for (let i = 0; i < rows; i++) {
        for (let k = 0; k < columns; k++) {
          const l = (k + 1) % columns;
          const [a, b, c, d] = [grid[i][k], grid[i][l], grid[i + 1][l], grid[i + 1][k]];
          if (i > 0) this.face(name, a, b, d);
          if (i < rows - 1) this.face(name, b, c, d);
        }
      }
    }
    build() {
      return {
        positions: Float32Array.from(this.positions),
        indices: Uint32Array.from(this.indices),
        materials: Uint16Array.from(this.materials),
        materialTable: this.names.map((name) => {
          const [color, reflectivity, roughness, more = {}] = MATERIALS[name];
          return { name, color: [...color, 1], reflectivity, roughness, ...more };
        }),
      };
    }
  }

  /** The lining's arc from the right side's foot over the crown to the left's, as [y, z]. */
  function arc(segments) {
    const a0 = Math.asin(-AXIS_Z / RADIUS);
    const at = (k) => a0 + ((Math.PI - 2 * a0) * k) / segments;
    return Array.from({ length: segments + 1 }, (_, k) => [RADIUS * Math.cos(at(k)), AXIS_Z + RADIUS * Math.sin(at(k))]);
  }

  function boreMesh(m, c) {
    const curve = arc(28);
    const step = 8;
    for (let x = 0; x < LENGTH; x += step) {
      const x1 = x + step;
      // Seen from inside only: from above, the view looks through the crown.
      for (let k = 0; k + 1 < curve.length; k++) {
        const [[ya, za], [yb, zb]] = [curve[k], curve[k + 1]];
        m.face(Math.max(za, zb) < 3.2 ? 'wall panels' : 'tunnel lining concrete',
          [x, c + ya, za], [x1, c + ya, za], [x1, c + yb, zb], [x, c + yb, zb]);
      }
      m.face('asphalt', [x, c - HALF, 0], [x1, c - HALF, 0], [x1, c + HALF, 0], [x, c + HALF, 0]);
    }
    for (const s of [-1, 1]) {
      const [a, b] = s > 0 ? [HALF - WALK, HALF + 0.12] : [-HALF - 0.12, -HALF + WALK];
      for (let x = 0; x < LENGTH; x += step) m.box('walkway concrete', x, x + step, c + a, c + b, 0, WALK_Z);
      m.face('road paint', ...[[0, 3.55], [LENGTH, 3.55], [LENGTH, 3.7], [0, 3.7]].map(([x, y]) => [x, c + (s > 0 ? y : y - 7.25), 0.006]));
    }
    for (let x = 2; x < LENGTH - 4; x += 10) m.face('road paint', [x, c - 0.07, 0.006], [x + 5, c - 0.07, 0.006], [x + 5, c + 0.07, 0.006], [x, c + 0.07, 0.006]);
  }

  function portalMesh(m, x, out) {
    // The wall round each mouth, from the arc to its bay's edge; `out` is the way out (-1 or 1).
    const curve = arc(28);
    const ring = curve.map(([y, z]) => {
      const [dy, dz] = [y, z - AXIS_Z];
      const k = RADIUS + 0.55;
      return [(dy * k) / RADIUS, Math.max(0, AXIS_Z + (dz * k) / RADIUS)];
    });
    const flat = (name, points, at) => m.face(name, ...(out > 0 ? points : points.slice().reverse()).map(([y, z]) => [at, y, z]));
    BORES.forEach((c, bore) => {
      const [left, right] = [bore ? c + 9 : c + BAY, bore ? c - BAY : c - 9];
      const edge = ([y, z]) => {
        const [dy, dz] = [y, z - AXIS_Z];
        const t = Math.min(...[dy > 1e-9 ? (left - c) / dy : dy < -1e-9 ? (right - c) / dy : Infinity,
          dz > 1e-9 ? (PORTAL_Z - AXIS_Z) / dz : dz < -1e-9 ? -AXIS_Z / dz : Infinity]);
        return [c + dy * t, AXIS_Z + dz * t];
      };
      for (let k = 0; k + 1 < curve.length; k++) {
        const [a, b] = [curve[k], curve[k + 1]];
        const [ea, eb] = [edge(a), edge(b)];
        const corner = ea[0] !== eb[0] && ea[1] !== eb[1] ? [[ea[0] > c ? left : right, PORTAL_Z]] : [];
        // Facing out: counterclockwise seen from outside the +x end.
        flat('portal concrete', [[c + a[0], a[1]], ea, ...corner, eb, [c + b[0], b[1]]], x);
        // The collar, 0.7 m out of the wall.
        const [ra, rb] = [ring[k], ring[k + 1]];
        const x1 = x + out * 0.7;
        flat('barrier concrete', [[c + a[0], a[1]], [c + ra[0], ra[1]], [c + rb[0], rb[1]], [c + b[0], b[1]]], x1);
        const side = (p, q) => m.face('barrier concrete', ...(out > 0 ? [0, 1, 2, 3] : [3, 2, 1, 0]).map((i) => [[x, c + p[0], p[1]], [x1, c + p[0], p[1]], [x1, c + q[0], q[1]], [x, c + q[0], q[1]]][i]));
        side(ra, rb);
        side(b, a);
      }
    });
    // The coping, and wing walls holding the hill.
    m.box('barrier concrete', x + Math.min(0, out * 0.35) - 0.25, x + Math.max(0, out * 0.35) + 0.25, Y0 - 0.2, Y1 + 0.2, PORTAL_Z, PORTAL_Z + 0.35);
    for (const [y, s] of [[Y0, -1], [Y1, 1]]) {
      const [a, b] = [Math.min(y, y + s * 0.6), Math.max(y, y + s * 0.6)];
      m.prism('portal concrete', out > 0 ? [[0, 0], [14, 0], [14, 0.8], [0, PORTAL_Z]] : [[0, 0], [0, PORTAL_Z], [-14, 0.8], [-14, 0]].reverse(),
        (u, v, t) => [x + u, b + t * (a - b), v]);
    }
  }

  function fittingMesh(m, f) {
    const c = BORES[f.bore];
    const [x0, x1, y0, y1, z0, z1] = f.box;
    const box = (name, a, b, p, q, u, v) => m.box(name, a, b, c + p, c + q, u, v);
    if (f.kind === 'lamp') {
      box('lamp diffuser', x0 + 0.04, x1 - 0.04, y0 + 0.03, y1 - 0.03, z0, z0 + 0.04);
      box('steel grey', x0, x1, y0, y1, z0 + 0.04, z1);
      const y = (y0 + y1) / 2;
      for (const x of [x0 + 0.25, x1 - 0.25]) box('steel dark', x - 0.03, x + 0.03, y - 0.03, y + 0.03, z1, arcZ(y) + 0.05);
    } else if (f.kind === 'fan') {
      for (const y of [-0.85, 0.85]) {
        const z = (z0 + z1) / 2;
        const r = (z1 - z0) / 2;
        const ring = (r0, a, b, name) => m.tube(name, r0, 18, (u, v, t) => [a + t * (b - a), c + y + u, z + v]);
        ring(r, x0 + 0.45, x1 - 0.45, 'steel grey');
        ring(r * 0.86, x0, x1, 'steel grey');
        ring(r * 0.3, x0 - 0.12, x1 + 0.12, 'steel dark');
        for (const x of [x0 + 0.8, x1 - 0.8]) box('steel dark', x - 0.05, x + 0.05, y - 0.05, y + 0.05, z1 - 0.03, arcZ(y) + 0.05);
      }
    } else if (f.kind === 'sign') {
      const lit = f.bore ? x1 : x0;  // the drivers' side
      box('steel dark', x0 + 0.01, x1 - 0.01, y0, y1, z0, z1);
      const face = (name, a, b, u, v, d) => box(name, Math.min(lit, lit + d), Math.max(lit, lit + d), a, b, u, v);
      const d = f.bore ? 0.02 : -0.02;
      face('signs white sheeting', y0 + 0.03, y1 - 0.03, z0 + 0.03, z1 - 0.03, d);
      face('signs blue sheeting', y0 + 0.08, y1 - 0.08, z0 + 0.08, z1 - 0.08, 1.6 * d);
      for (const [a, b, u] of [[-1.3, 0.1, 0.55], [-1.3, -0.3, 0.25], [0.5, 1.3, 0.4]]) face('signs white sheeting', a, b, z0 + u, z0 + u + 0.14, 2.2 * d);
      for (const y of [y0 + 0.4, y1 - 0.4]) box('steel dark', (x0 + x1) / 2 - 0.05, (x0 + x1) / 2 + 0.05, y - 0.05, y + 0.05, z1, arcZ(y) + 0.05);
    } else if (f.kind === 'cabinet') {
      const s = f.side;
      const front = s > 0 ? y0 : y1;
      box('cabinet red enamel', x0, x1, y0, y1, z0, z1);
      const skin = (name, a, b, u, v, d) => box(name, a, b, Math.min(front, front - s * d), Math.max(front, front - s * d), u, v);
      skin('steel grey', x0 + 0.08, (x0 + x1) / 2 - 0.03, z0 + 0.12, z1 - 0.1, 0.03);
      skin('steel grey', (x0 + x1) / 2 + 0.03, x1 - 0.08, z0 + 0.12, z1 - 0.1, 0.03);
      const [a, b] = s > 0 ? [4.85, 5.2] : [-5.2, -4.85];
      box('red lamp', (x0 + x1) / 2 - 0.13, (x0 + x1) / 2 + 0.13, a, b, z1 + 0.25, z1 + 0.5);
    } else {
      const s = f.side;
      const front = s > 0 ? y0 : y1;
      const deep = (a, b) => (s > 0 ? [front + a, front + b] : [front - b, front - a]);
      // The frame, the door set back in it, and the sign over it that faces along the road.
      box('exit frame', x0, x0 + 0.35, y0, y1, z0, z1);
      box('exit frame', x1 - 0.35, x1, y0, y1, z0, z1);
      box('exit frame', x0 + 0.35, x1 - 0.35, y0, y1, z1 - 0.45, z1);
      box('exit door', x0 + 0.35, x1 - 0.35, ...deep(0.3, 0.38), z0, z1 - 0.45);
      box('steel dark', x1 - 0.65, x1 - 0.5, ...deep(0.24, 0.3), 1.2, 1.3);
      box('exit sign', (x0 + x1) / 2 - 0.07, (x0 + x1) / 2 + 0.07, ...deep(-0.55, 0.35), z1 + 0.15, z1 + 0.65);
      box('steel dark', (x0 + x1) / 2 - 0.04, (x0 + x1) / 2 + 0.04, ...deep(0.3, 0.7), z1 + 0.35, z1 + 0.45);
    }
  }

  function yardMesh(m, y, rng) {
    const rect = (name, x0, x1, y0, y1, z) => m.face(name, [x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z]);
    const E = LENGTH;
    const [X0, X1, OUT0, OUT1] = [-60, E + 60, -40, 68];
    // The yards' asphalt and the grass round them; the hill's cut beside and between the bores.
    for (const [a, b] of [[-YARD, 0], [E, E + YARD]]) {
      rect('asphalt', a, b, Y0, Y1, 0);
      rect('grass', a, b, OUT0, Y0, 0);
      rect('grass', a, b, Y1, OUT1, 0);
    }
    rect('grass', X0, -YARD, OUT0, OUT1, 0);
    rect('grass', E + YARD, X1, OUT0, OUT1, 0);
    const edge = Math.sqrt(RADIUS * RADIUS - (CUT_Z - AXIS_Z) ** 2);
    for (const [a, b] of [[OUT0, BORES[0] - edge], [BORES[0] + edge, BORES[1] - edge], [BORES[1] + edge, OUT1]]) rect('grass', 0, E, a, b, CUT_Z);
    for (const [x, out] of [[0, -1], [E, 1]]) {
      const bank = (a, b) => m.face('grass', ...(out > 0 ? [[a, 0], [b, 0], [b, CUT_Z], [a, CUT_Z]] : [[b, 0], [a, 0], [a, CUT_Z], [b, CUT_Z]]).map(([p, z]) => [x, p, z]));
      bank(OUT0, Y0);
      bank(Y1, OUT1);
    }
    // The way round the yards, painted.
    for (const [x, out] of [[0, -1], [E, 1]]) {
      const line = (a, b, p, q) => rect('road paint', Math.min(x + out * a, x + out * b), Math.max(x + out * a, x + out * b), p, q, 0.006);
      line(0, 23.5, Y0 + 4.9, Y0 + 5.05);
      line(0, 23.5, Y1 - 5.05, Y1 - 4.9);
      line(23.5, 23.65, Y0 + 4.9, Y1 - 4.9);
      for (let a = 1; a < 16; a += 4) for (const c of BORES) line(a, a + 2, c - 0.07, c + 0.07);
      for (let p = 1; p < BORES[1] - 1; p += 4) line(17, 17.14, p, p + 2);
    }
    for (const [x, p, along] of y.barriers) {
      const profile = [[-0.3, 0], [0.3, 0], [0.3, 0.1], [0.12, 0.35], [0.08, 0.85], [-0.08, 0.85], [-0.12, 0.35], [-0.3, 0.1]];
      m.prism('barrier concrete', profile, along ? (u, v, t) => [x + u, p + 1.9 - 3.8 * t, v] : (u, v, t) => [x - 1.9 + 3.8 * t, p + u, v]);
    }
    for (const [x, p] of y.poles) {
      const s = p > BAY ? -1 : 1;
      m.post('steel grey', x, p, 0.2, 0, 0.5);
      m.post('steel grey', x, p, 0.08, 0.5, 7.5);
      m.box('steel grey', x - 0.05, x + 0.05, Math.min(p, p + s * 1.8), Math.max(p, p + s * 1.8), 7.4, 7.5);
      m.box('lamp diffuser', x - 0.16, x + 0.16, Math.min(p + s * 1.2, p + s * 2), Math.max(p + s * 1.2, p + s * 2), 7.34, 7.4);
    }
    for (const [x, p, size, seed] of y.trees) {
      const rand = rng(seed);
      m.post('bark', x, p, 0.16 * size, 0, 2.6 * size, 7);
      const leaf = rand() < 0.5 ? 'foliage dark' : 'foliage light';
      m.crown(leaf, x, p, 3.7 * size, 1.8 * size, rand);
      m.crown(leaf, x + (rand() - 0.5) * 1.6 * size, p + (rand() - 0.5) * 1.6 * size, 5 * size, 1.3 * size, rand);
    }
    for (const [x0, x1, y0, y1, , z1, kind] of y.boxes) {
      if (kind === 'truck') {
        m.box('steel dark', x0 + 0.1, x1 - 0.1, y0 + 0.25, y1 - 0.25, 0.5, 0.95);
        m.box('truck yellow coachwork', x0, x0 + 2, y0 + 0.05, y1 - 0.05, 0.6, z1);
        m.box('window glazing', x0 - 0.02, x0 + 0.02, y0 + 0.2, y1 - 0.2, 1.55, 2.35);
        m.box('window glazing', x0 + 0.5, x0 + 1.5, y0 + 0.03, y1 - 0.03, 1.55, 2.3);
        m.box('steel grey', x0 + 2.2, x1, y0, y1, 0.95, 1.1);
        for (const [a, b] of [[y0, y0 + 0.06], [y1 - 0.06, y1]]) m.box('truck yellow coachwork', x0 + 2.2, x1, a, b, 1.1, 1.6);
        // A work platform on the bed.
        m.box('steel dark', x0 + 3.4, x0 + 5.4, y0 + 0.4, y1 - 0.4, 1.1, 1.9);
        m.box('truck yellow coachwork', x0 + 2.9, x1 - 0.4, y0 + 0.3, y1 - 0.3, 1.9, 2.1);
        for (const x of [x0 + 2.9, x0 + 5, x1 - 0.4]) for (const p of [y0 + 0.34, y1 - 0.34]) m.box('steel grey', x - 0.03, x + 0.03, p - 0.03, p + 0.03, 2.1, z1);
        for (const x of [x0 + 0.95, x1 - 2.1, x1 - 1.0]) {
          for (const p of [y0 + 0.02, y1 - 0.34]) m.tube('tyre rubber', 0.48, 14, (u, v, t) => [x + v, p + 0.32 * t, 0.48 + u]);
        }
      } else if (kind === 'generator') {
        m.box('steel dark', x0, x1, y0, y1, 0, 0.2);
        m.box('truck yellow coachwork', x0 + 0.05, x1 - 0.05, y0 + 0.05, y1 - 0.05, 0.2, z1);
        for (let x = x0 + 0.3; x < x1 - 0.5; x += 0.45) m.box('steel dark', x, x + 0.3, y0 + 0.02, y1 - 0.02, 0.45, z1 - 0.3);
      } else {
        const hut = kind === 'hut';
        m.box(hut || y0 > 9 ? 'plaster grey' : 'plaster pale', x0, x1, y0, y1, 0, z1);
        m.box('barrier concrete', x0 - 0.15, x1 + 0.15, y0 - 0.15, y1 + 0.15, z1, z1 + 0.25);
        const storeys = hut ? [1.1] : Array.from({ length: Math.floor(z1 / 3.4) }, (_, i) => 1.1 + 3.4 * i);
        for (const z of storeys) {
          for (let x = x0 + 0.9; x + 1.3 < x1; x += 2.4) m.box('window glazing', x, x + 1.4, y0 - 0.03, y1 + 0.03, z, z + 1.3);
          for (let p = y0 + 0.9; p + 1.3 < y1; p += 2.4) m.box('window glazing', x0 - 0.03, x1 + 0.03, p, p + 1.4, z, z + 1.3);
        }
      }
    }
  }

  function tunnel(Builder, rng, fittings = 1) {
    const there = FITTINGS.filter((f) => f.share <= fittings + 1e-9);
    const yard = yards(rng);
    const b = new Builder();
    const slab = (x0, x1, y0, y1, z0, z1, kind, extra) => b.box((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, x1 - x0, y1 - y0, z1 - z0, kind, 0, extra);
    slab(-60, LENGTH + 60, -40, 68, -0.1, 0, 'ground');
    for (const c of BORES) {
      for (const s of [-1, 1]) {
        slab(0, LENGTH, Math.min(c + s * HALF, c + s * (HALF + 0.4)), Math.max(c + s * HALF, c + s * (HALF + 0.4)), 0, CROWN, 'wall');
        slab(0, LENGTH, Math.min(c + s * HALF, c + s * (HALF - WALK)), Math.max(c + s * HALF, c + s * (HALF - WALK)), 0, WALK_Z, 'curb');
      }
      slab(0, LENGTH, c - HALF - 0.4, c + HALF + 0.4, CROWN, CROWN + 0.4, 'ceiling', { hidden: true });
      for (const [x0, x1] of [[-0.6, 0], [LENGTH, LENGTH + 0.6]]) {
        const [l, r] = [c ? c - BAY : c - 9, c ? c + 9 : c + BAY];
        slab(x0, x1, l, c - HALF, 0, PORTAL_Z, 'wall');
        slab(x0, x1, c + HALF, r, 0, PORTAL_Z, 'wall');
        slab(x0, x1, c - HALF, c + HALF, CROWN, PORTAL_Z, 'wall');
      }
    }
    for (const f of there) {
      const [x0, x1, y0, y1, z0, z1] = f.box;
      const c = BORES[f.bore];
      slab(x0, x1, c + y0, c + y1, z0, z1, f.kind);
    }
    for (const v of yard.boxes) slab(...v);
    for (const [x, y, along] of yard.barriers) b.block(x, y, along ? 0.4 : 3.8, along ? 3.8 : 0.4, 0.85, 'curb');
    for (const [x, y] of yard.poles) b.cylinder(x, y, 0.08, 0, 7.5, 'pole');
    for (const [x, y, size] of yard.trees) {
      b.cylinder(x, y, 0.16 * size, 0, 2.6 * size, 'trunk');
      b.cylinder(x, y, 1.6 * size, 2.4 * size, 6 * size, 'crown');
    }
    const [A, B] = BORES;
    const turn = 14;
    const outer = 20.5;
    return {
      id: 'tunnel',
      name: { en: 'Road tunnel', ja: 'トンネル' },
      outdoor: true,
      ...b.build(),
      bounds: [-YARD - 2, Y0 - 2, LENGTH + YARD + 2, Y1 + 2],
      drawBelow: Infinity,
      // From the middle of a yard, in the left lane: out through one bore, back through the other,
      // and round again.
      route: [[-turn, BAY], [-turn, A + LANE], [LENGTH + turn, A + LANE], [LENGTH + turn, B - LANE], [-turn, B - LANE]],
      // Cars overtake in the other lane.
      traffic: {
        order: ['road'],
        lanes: { road: { shape: 'car', path: [[-outer, A - LANE], [LENGTH + outer, A - LANE], [LENGTH + outer, B + LANE], [-outer, B + LANE]] } },
      },
      // The loops close on the second lap.
      laps: 2,
      platforms: ['cart', 'wheeled', 'handheld'],
      fittings,
      mesh() {
        const m = new Mesh();
        for (const c of BORES) boreMesh(m, c);
        portalMesh(m, 0, -1);
        portalMesh(m, LENGTH, 1);
        for (const f of there) fittingMesh(m, f);
        yardMesh(m, yard, rng);
        return m.build();
      },
    };
  }

  return { tunnel, FITTINGS, LENGTH };
});
